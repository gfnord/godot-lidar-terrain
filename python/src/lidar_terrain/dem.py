"""Public elevation and water data for the horizon, downloaded once into a cache folder:
  BC TRIM DEM (CDED 1:50,000 sheets, 0.75" grid, ~23 m) for NTS map 82 (49-50 N, 120-112 W),
      pub.data.gov.bc.ca/datasets/175624, Open Government Licence - British Columbia
  USGS 3DEP 1 arc-second (~30 m) south of 49 N, prd-tnm.s3.amazonaws.com, public domain
  ESA WorldCover 2021 v200 (10 m land cover, class 80 = permanent water bodies), CC BY 4.0
resampled onto one GRID_RES grid in the area's CRS."""

from __future__ import annotations

import math
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

import numpy as np
import rasterio
from pyproj import Transformer
from rasterio.transform import from_origin
from rasterio.warp import Resampling, reproject
from scipy import ndimage

from .common import PipelineError, log

GRID_RES = 30.0  # m, the merged grid
BC_URL = "https://pub.data.gov.bc.ca/datasets/175624/{block}/{sheet}_{half}.dem.zip"
USGS_URL = "https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1/TIFF/current/{name}/USGS_1_{name}.tif"
WORLDCOVER_URL = "https://esa-worldcover.s3.eu-central-1.amazonaws.com/v200/2021/map/ESA_WorldCover_10m_2021_v200_{name}_Map.tif"
WORLDCOVER_WATER = 80
WORLDCOVER_STEP = 3  # read every 3rd 10 m pixel (the tiles' overview): ~30 m, the grid's resolution
# NTS 1:250,000 blocks of map 82 along 49-50 N, west to east (82E Penticton .. 82H Lethbridge).
NTS82_ROW = {"e": -120.0, "f": -118.0, "g": -116.0, "h": -114.0}  # block -> west edge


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
        raise PipelineError("no elevation data found for the horizon (dem.py covers NTS map 82 and the US)")
    if missing.any():  # gaps (none expected inside the sources' coverage): nearest known value
        log(f"  filling {np.count_nonzero(missing)} empty cells from their nearest neighbour")
        idx = ndimage.distance_transform_edt(missing, return_distances=False, return_indices=True)
        grid = grid[tuple(idx)]
    return grid, transform, sources, (lon0, lat0, lon1, lat1)
