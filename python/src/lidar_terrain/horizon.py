"""The land around an area, for the horizon: real elevation out to `radius` m from the area's centre.

The DEM (dem.py) is sampled onto a polar grid around the area's centre: `azimuths` directions (clockwise from
north, starting north) by rings whose radius grows geometrically from `inner` to `radius`, so cells stay about
square (spacing ~ r * 2 pi / azimuths). Each sample is the mean elevation over about its own cell (from a
box-filtered pyramid), so far ridges are smoothed rather than aliased. Earth curvature (with standard
refraction) is stored as a drop per ring: what peeks over a nearer ridge 50 km out depends on it.

Where the area's own LiDAR terrain is (<bundle>/height.exr) the horizon takes its heights (averaged over each
cell), and outside it the DEM is shifted by the difference at the nearest edge, fading out over BLEND_M: the
DEM (generalized, a different survey) is up to ~10 m off the LiDAR at the edges, which left the horizon
floating above or sunk below the real ground right outside the area.

Writes <bundle>/horizon.bin (float32 elevations, ring-major: rings x azimuths), horizon_water.bin (float32
water fraction 0..1, the same layout, averaged like the elevations) and horizon.json (azimuths, rings, radii,
drops, the sources)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import rasterio
from scipy import ndimage

from .bundle import read_meta
from .common import log
from .dem import GRID_RES, merged_grid, water_grid

EARTH_R = 6371000.0
REFRACTION_K = 0.13  # standard atmospheric refraction coefficient
BLEND_M = 600.0  # m outside the area over which the DEM is eased onto the LiDAR terrain's edge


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


def build_horizon(bundle: Path, dem_dir: Path, radius: float = 60000.0, azimuths: int = 512, inner: float = 60.0) -> None:
    """Writes the horizon files into `bundle` (see the header), DEM tiles cached in `dem_dir`."""
    dest = bundle
    meta = read_meta(dest)
    grid, transform, sources, box = merged_grid(meta, radius, dem_dir)
    grid = blend_lidar(grid, transform, meta, dest / "height.exr")
    water, water_sources = water_grid(meta, transform, grid.shape[0], box, dem_dir)
    sources += water_sources
    levels = pyramid(grid)
    water_levels = pyramid(water)
    n_az = azimuths
    q = 1.0 + 2.0 * math.pi / n_az
    radii = [inner]
    while radii[-1] < radius:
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
