# /// script
# requires-python = ">=3.11"
# dependencies = [
#   "numpy",
#   "scipy",
#   "rasterio",
#   "pyproj",
#   "OpenEXR",
# ]
# ///
"""The land around an area, for the horizon: real elevation out to --radius m from the area's centre.

Usage (from the Godot project's root):
  uv run addons/lidar_terrain/python/horizon.py <bundle> [--dem-cache DIR] [--radius 60000] [--azimuths 512]
      [--inner 60]
  <bundle>: the area bundle of lidar_to_heightmap.py (docs/bundle-format.md), e.g. terrain/source/<area>.

Sources (downloaded once into --dem-cache, default <bundle>/../dem/):
  north of 49 N  BC's TRIM DEM (CDED 1:50,000 sheets, 0.75" grid, ~23 m), pub.data.gov.bc.ca/datasets/175624,
                 Open Government Licence - British Columbia
  south of 49 N  USGS 3DEP 1 arc-second (~30 m), prd-tnm.s3.amazonaws.com, public domain
  water          ESA WorldCover 2021 v200 (10 m land cover, class 80 = permanent water bodies: rivers, lakes),
                 esa-worldcover.s3.eu-central-1.amazonaws.com, CC BY 4.0
Both are resampled onto one grid in the area's CRS (<bundle>/meta.json) at GRID_RES m, then
sampled onto a polar grid around the area's centre: `azimuths` directions (clockwise from north, starting
north) by rings whose radius grows geometrically from `inner` to `radius`, so cells stay about square
(spacing ~ r * 2 pi / azimuths). Each sample is the mean elevation over about its own cell (from a box-filtered
pyramid), so far ridges are smoothed rather than aliased. Earth curvature (with standard refraction) is stored
as a drop per ring: what peeks over a nearer ridge 50 km out depends on it.

Where the area's own LiDAR terrain is (<bundle>/height.exr) the horizon takes its heights (averaged
over each cell), and outside it the DEM is shifted by the difference at the nearest edge, fading out over
BLEND_M: the DEM (generalized, a different survey) is up to ~10 m off the LiDAR at the edges, which left the
horizon floating above or sunk below the real ground right outside the area.

Writes <bundle>/horizon.bin (float32 elevations, ring-major: rings x azimuths), horizon_water.bin
(float32 water fraction 0..1, the same layout, averaged like the elevations) and horizon.json (azimuths,
rings, radii, drops, the sources). Then build the mesh:
  godot --headless --path . --script res://addons/lidar_terrain/godot/import_horizon.gd -- <bundle> <out>
"""

import argparse
import json
import math
import sys
import urllib.request
import zipfile
from pathlib import Path

import numpy as np
import rasterio
from pyproj import Transformer
from rasterio.warp import Resampling, reproject
from rasterio.transform import from_origin
from scipy import ndimage

BUNDLE_FORMAT = 1  # docs/bundle-format.md: the meta.json "format" this reads
GRID_RES = 30.0  # m, the merged grid
EARTH_R = 6371000.0
REFRACTION_K = 0.13  # standard atmospheric refraction coefficient
BC_URL = "https://pub.data.gov.bc.ca/datasets/175624/{block}/{sheet}_{half}.dem.zip"
USGS_URL = "https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1/TIFF/current/{name}/USGS_1_{name}.tif"
WORLDCOVER_URL = "https://esa-worldcover.s3.eu-central-1.amazonaws.com/v200/2021/map/ESA_WorldCover_10m_2021_v200_{name}_Map.tif"
WORLDCOVER_WATER = 80
BLEND_M = 600.0  # m outside the area over which the DEM is eased onto the LiDAR terrain's edge
WORLDCOVER_STEP = 3  # read every 3rd 10 m pixel (the tiles' overview): ~30 m, the grid's resolution
# NTS 1:250,000 blocks of map 82 along 49-50 N, west to east (82E Penticton .. 82H Lethbridge).
NTS82_ROW = {"e": -120.0, "f": -118.0, "g": -116.0, "h": -114.0}  # block -> west edge


def log(msg: str) -> None:
    print(msg, flush=True)


def fetch(url: str, dest: Path) -> Path | None:
    """Downloads url to dest once; None if the server has no such file."""
    if dest.exists():
        return dest
    dest.parent.mkdir(parents=True, exist_ok=True)
    log(f"  download {url}")
    try:
        with urllib.request.urlopen(url, timeout=120) as r, open(dest.with_suffix(".part"), "wb") as f:
            while chunk := r.read(1 << 20):
                f.write(chunk)
    except urllib.error.HTTPError as e:
        if e.code in (403, 404):
            return None
        raise
    dest.with_suffix(".part").rename(dest)
    return dest


def bc_sheets(lon0: float, lat0: float, lon1: float, lat1: float) -> list[tuple[str, str, str]]:
    """NTS 1:50,000 half-sheets (block, sheet, e/w) of map 82 between 49 and 50 N overlapping the box.
    In a block the 16 sheets run boustrophedon from the south-east corner: row 0 (south) 1-4 east to west,
    row 1 5-8 west to east, row 2 9-12 east to west, row 3 13-16 west to east; each 15' x 30', split in
    an east and a west half (15' x 15')."""
    out = []
    for block, west in NTS82_ROW.items():
        for row in range(4):
            s0 = 49.0 + row * 0.25
            if s0 >= lat1 or s0 + 0.25 <= lat0:
                continue
            for col in range(4):  # col 0 = westernmost 30'
                w0 = west + col * 0.5
                num = row * 4 + (4 - col if row % 2 == 0 else col + 1)
                for half, hw in (("w", w0), ("e", w0 + 0.25)):
                    if hw < lon1 and hw + 0.25 > lon0:
                        out.append((f"82{block}", f"082{block}{num:02d}", half))
    return out


def usgs_tiles(lon0: float, lat0: float, lon1: float, lat1: float) -> list[str]:
    """USGS 1 arc-second tiles (named by their north-west corner) south of 49 N overlapping the box."""
    out = []
    for lat_n in range(math.floor(lat0) + 1, min(49, math.ceil(lat1)) + 1):
        for lon_w in range(math.floor(lon0), math.ceil(lon1)):
            out.append(f"n{lat_n:02d}w{-lon_w:03d}")
    return out


def worldcover_tiles(lon0: float, lat0: float, lon1: float, lat1: float) -> list[str]:
    """ESA WorldCover 3 x 3 degree tiles (named by their south-west corner) overlapping the box."""
    out = []
    for lat_s in range(math.floor(lat0 / 3) * 3, math.ceil(lat1 / 3) * 3, 3):
        for lon_w in range(math.floor(lon0 / 3) * 3, math.ceil(lon1 / 3) * 3, 3):
            out.append(f"{'N' if lat_s >= 0 else 'S'}{abs(lat_s):02d}{'E' if lon_w >= 0 else 'W'}{abs(lon_w):03d}")
    return out


def water_grid(meta: dict, transform: rasterio.Affine, n: int, box: tuple[float, float, float, float], dem_dir: Path) -> tuple[np.ndarray, list[str]]:
    """Fraction (0..1) of each grid cell that is open water (rivers, lakes), from ESA WorldCover."""
    crs = f"EPSG:{meta['horizontal_epsg']}"
    lon0, lat0, lon1, lat1 = box
    water = np.zeros((n, n), dtype=np.float32)
    sources = []
    for name in worldcover_tiles(lon0, lat0, lon1, lat1):
        path = fetch(WORLDCOVER_URL.format(name=name), dem_dir / f"ESA_WorldCover_10m_2021_v200_{name}_Map.tif")
        if path is None:
            log(f"  no WorldCover tile {name}")
            continue
        with rasterio.open(path) as src:
            win = rasterio.windows.from_bounds(lon0, lat0, lon1, lat1, src.transform)
            win = win.intersection(rasterio.windows.Window(0, 0, src.width, src.height)).round_offsets().round_lengths()
            shape = (max(1, int(win.height) // WORLDCOVER_STEP), max(1, int(win.width) // WORLDCOVER_STEP))
            cls = src.read(1, window=win, out_shape=shape, resampling=Resampling.nearest)
            wt = src.window_transform(win) * rasterio.Affine.scale(win.width / shape[1], win.height / shape[0])
            part = np.zeros((n, n), dtype=np.float32)
            reproject((cls == WORLDCOVER_WATER).astype(np.float32), part, src_transform=wt, src_crs=src.crs,
                      dst_transform=transform, dst_crs=crs, resampling=Resampling.average)
        water = np.maximum(water, part)
        sources.append(f"ESA WorldCover 2021 v200 {name}")
        log(f"  water from {path.name}: {np.count_nonzero(part > 0.5)} cells")
    return water, sources


def merged_grid(meta: dict, radius: float, dem_dir: Path) -> tuple[np.ndarray, rasterio.Affine, list[str], tuple[float, float, float, float]]:
    """Elevation (float32, NaN where no data) on a GRID_RES grid centred on the area, covering radius; and the
    lon/lat box it covers."""
    ce, cn = meta["center_easting"], meta["center_northing"]
    half = radius + 2000.0
    n = int(math.ceil(2 * half / GRID_RES))
    transform = from_origin(ce - half, cn + half, GRID_RES, GRID_RES)
    crs = f"EPSG:{meta['horizontal_epsg']}"
    to_geo = Transformer.from_crs(crs, "EPSG:4326", always_xy=True)
    corners = [to_geo.transform(ce + dx * half, cn + dy * half) for dx in (-1, 1) for dy in (-1, 1)]
    lon0 = min(c[0] for c in corners) - 0.02
    lon1 = max(c[0] for c in corners) + 0.02
    lat0 = min(c[1] for c in corners) - 0.02
    lat1 = max(c[1] for c in corners) + 0.02
    log(f"area {meta['area']}: {n} x {n} grid at {GRID_RES:.0f} m, lon {lon0:.2f}..{lon1:.2f}, lat {lat0:.2f}..{lat1:.2f}")
    grid = np.full((n, n), np.nan, dtype=np.float32)
    sources = []
    files = []
    for block, sheet, half_ in bc_sheets(lon0, lat0, lon1, lat1):
        z = fetch(BC_URL.format(block=block, sheet=sheet, half=half_), dem_dir / f"{sheet}_{half_}.dem.zip")
        if z is None:
            log(f"  no BC sheet {sheet}_{half_}")
            continue
        dem = dem_dir / f"{sheet}_{half_}.dem"
        if not dem.exists():
            with zipfile.ZipFile(z) as zf:
                zf.extract(f"{sheet}_{half_}.dem", dem_dir)
        files.append(dem)
        sources.append(f"BC TRIM DEM {sheet}_{half_}")
    if lat0 < 49.0:
        for name in usgs_tiles(lon0, lat0, lon1, lat1):
            t = fetch(USGS_URL.format(name=name), dem_dir / f"USGS_1_{name}.tif")
            if t is None:
                log(f"  no USGS tile {name}")
                continue
            files.append(t)
            sources.append(f"USGS 3DEP 1 arc-second {name}")
    for path in files:  # BC first: it wins where both have data
        with rasterio.open(path) as src:
            band = src.read(1).astype(np.float32)
            nodata = src.nodata
            if nodata is not None:
                band[band == nodata] = np.nan
            band[band < -500] = np.nan
            part = np.full((n, n), np.nan, dtype=np.float32)
            reproject(band, part, src_transform=src.transform, src_crs=src.crs, src_nodata=np.nan,
                      dst_transform=transform, dst_crs=crs, dst_nodata=np.nan, resampling=Resampling.bilinear)
        fill = np.isnan(grid) & ~np.isnan(part)
        grid[fill] = part[fill]
        log(f"  merged {path.name}: {np.count_nonzero(fill)} cells")
    missing = np.isnan(grid)
    if missing.all():
        sys.exit("no elevation data found")
    if missing.any():  # gaps (none expected inside the sources' coverage): nearest known value
        log(f"  filling {np.count_nonzero(missing)} empty cells from their nearest neighbour")
        idx = ndimage.distance_transform_edt(missing, return_distances=False, return_indices=True)
        grid = grid[tuple(idx)]
    return grid, transform, sources, (lon0, lat0, lon1, lat1)


def blend_lidar(grid: np.ndarray, transform: rasterio.Affine, meta: dict, exr: Path) -> np.ndarray:
    """The grid with the area's LiDAR terrain (cell means, from `exr`) where it has it, and the DEM around it
    eased onto the LiDAR's edge heights (see the header); the grid unchanged without the LiDAR raster."""
    if not exr.exists():
        log(f"  no {exr}: the horizon is not blended into the area's terrain")
        return grid
    import OpenEXR

    with OpenEXR.File(str(exr)) as f:
        lidar = np.asarray(next(iter(f.parts[0].channels.values())).pixels, dtype=np.float32)
    res = float(meta["resolution_m"])
    smooth = ndimage.uniform_filter(lidar, size=max(1, int(round(GRID_RES / res))), mode="nearest")
    n = grid.shape[0]
    east = transform.c + (np.arange(n) + 0.5) * GRID_RES
    north = transform.f - (np.arange(n) + 0.5) * GRID_RES
    cols = (east - meta["origin_easting"]) / res - 0.5
    rows = (meta["origin_northing"] - north) / res - 0.5
    ci = np.nonzero((cols >= 0) & (cols <= lidar.shape[1] - 1))[0]
    ri = np.nonzero((rows >= 0) & (rows <= lidar.shape[0] - 1))[0]
    inside = np.zeros((n, n), dtype=bool)
    inside[np.ix_(ri, ci)] = True
    rr, cc = np.meshgrid(rows[ri], cols[ci], indexing="ij")
    out = grid.copy()
    out[np.ix_(ri, ci)] = ndimage.map_coordinates(smooth, [rr, cc], order=1, mode="nearest")
    diff = np.where(inside, out - grid, 0.0).astype(np.float32)
    dist, idx = ndimage.distance_transform_edt(~inside, return_indices=True)
    fade = np.clip(1.0 - dist * GRID_RES / BLEND_M, 0.0, 1.0)
    out = np.where(inside, out, grid + diff[tuple(idx)] * fade).astype(np.float32)
    edge = diff[inside & (ndimage.binary_erosion(inside) == 0)]
    log(f"  blended onto the LiDAR terrain: {inside.sum()} cells, edge offsets {edge.min():.1f}..{edge.max():.1f} m")
    return out


def pyramid(grid: np.ndarray) -> list[np.ndarray]:
    """Box-filtered levels: level k has cells 2^k * GRID_RES across."""
    levels = [grid]
    while min(levels[-1].shape) > 64:
        g = levels[-1]
        h, w = (g.shape[0] // 2) * 2, (g.shape[1] // 2) * 2
        levels.append(g[:h, :w].reshape(h // 2, 2, w // 2, 2).mean(axis=(1, 3)).astype(np.float32))
    return levels


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bundle", type=Path, help="area bundle folder (meta.json, height.exr)")
    ap.add_argument("--dem-cache", type=Path, default=None, help="downloaded DEM tiles, default <bundle>/../dem")
    ap.add_argument("--radius", type=float, default=60000.0)
    ap.add_argument("--azimuths", type=int, default=512)
    ap.add_argument("--inner", type=float, default=60.0)
    args = ap.parse_args()
    dest = args.bundle
    dem_dir = args.dem_cache if args.dem_cache is not None else dest.resolve().parent / "dem"
    meta = json.loads((dest / "meta.json").read_text())
    if meta.get("format") != BUNDLE_FORMAT:
        sys.exit(f"{dest / 'meta.json'}: bundle format {meta.get('format')}, expected {BUNDLE_FORMAT} (run lidar_to_heightmap.py again)")
    grid, transform, sources, box = merged_grid(meta, args.radius, dem_dir)
    grid = blend_lidar(grid, transform, meta, dest / "height.exr")
    water, water_sources = water_grid(meta, transform, grid.shape[0], box, dem_dir)
    sources += water_sources
    levels = pyramid(grid)
    water_levels = pyramid(water)
    n_az = args.azimuths
    q = 1.0 + 2.0 * math.pi / n_az
    radii = [args.inner]
    while radii[-1] < args.radius:
        radii.append(radii[-1] * q)
    radii = np.array(radii, dtype=np.float64)
    az = np.arange(n_az) * (2.0 * math.pi / n_az)  # clockwise from north
    ce, cn = meta["center_easting"], meta["center_northing"]
    out = np.empty((len(radii), n_az), dtype=np.float32)
    wet = np.empty((len(radii), n_az), dtype=np.float32)
    for i, r in enumerate(radii):
        spacing = r * 2.0 * math.pi / n_az
        k = int(np.clip(math.floor(math.log2(max(spacing / GRID_RES, 1.0))), 0, len(levels) - 1))
        cell = GRID_RES * (1 << k)
        e = ce + r * np.sin(az)
        nn = cn + r * np.cos(az)
        col = (e - transform.c) / cell - 0.5
        row = (transform.f - nn) / cell - 0.5
        out[i] = ndimage.map_coordinates(levels[k], [row, col], order=1, mode="nearest")
        wet[i] = ndimage.map_coordinates(water_levels[k], [row, col], order=1, mode="nearest")
    drops = (radii ** 2) * (1.0 - REFRACTION_K) / (2.0 * EARTH_R)
    out.tofile(dest / "horizon.bin")
    np.clip(wet, 0.0, 1.0).astype(np.float32).tofile(dest / "horizon_water.bin")
    (dest / "horizon.json").write_text(json.dumps({
        "area": meta["area"], "azimuths": n_az, "rings": len(radii), "radii": radii.round(3).tolist(),
        "drops": drops.round(3).tolist(), "grid_res": GRID_RES, "sources": sources,
        "min_elevation": float(out.min()), "max_elevation": float(out.max()),
    }, indent=1))
    log(f"horizon: {len(radii)} rings x {n_az} azimuths, {radii[0]:.0f}..{radii[-1]:.0f} m, "
        f"elevation {out.min():.0f}..{out.max():.0f} m, {np.count_nonzero(wet > 0.5)} water samples -> {dest / 'horizon.bin'}")


if __name__ == "__main__":
    main()
