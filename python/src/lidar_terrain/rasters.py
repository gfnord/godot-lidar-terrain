"""Rasters from the accumulators: DTM (gaps filled), DSM, canopy height, hillshade, EXR writing. numpy-only at
import time (scipy and OpenEXR are imported where used)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from .common import PipelineError
from .grid import Grid


def fill_gaps(arr: np.ndarray) -> np.ndarray:
    """Linear interpolation from the valid cells bordering gaps, then nearest for the rest (edges)."""
    from scipy import ndimage
    from scipy.interpolate import griddata
    from scipy.spatial import QhullError

    nan = np.isnan(arr)
    if not nan.any():
        return arr
    out = arr.copy()
    border = ndimage.binary_dilation(nan, structure=np.ones((3, 3), bool)) & ~nan
    src = np.argwhere(border)
    if len(src) >= 3:
        try:
            out[nan] = griddata(src, arr[border], np.argwhere(nan), method="linear")
        except QhullError:
            pass  # degenerate (collinear) borders: nearest below handles it
    still = np.isnan(out)
    if still.any():
        idx = ndimage.distance_transform_edt(still, return_distances=False, return_indices=True)
        out = out[tuple(idx)]
    return out


def build_dtm(acc, grid: Grid, max_empty: float) -> tuple[np.ndarray, float]:
    shape = (grid.height, grid.width)
    with np.errstate(invalid="ignore", divide="ignore"):
        dtm = np.where(acc["g_cnt"] > 0, acc["g_sum"] / np.maximum(acc["g_cnt"], 1), np.nan)
    fallback = acc["no_ground_cover"] & (acc["g_cnt"] == 0) & np.isfinite(acc["all_min"])
    dtm[fallback] = acc["all_min"][fallback]
    dtm = dtm.reshape(shape)
    empty_pct = float(np.isnan(dtm).mean() * 100.0)
    if empty_pct >= 100.0:
        raise PipelineError("no ground points inside the grid")
    if empty_pct > max_empty:
        raise PipelineError(f"DTM is {empty_pct:.1f}% empty (> {max_empty:.0f}%); not enough ground points")
    return fill_gaps(dtm), empty_pct


def build_dsm(acc, grid: Grid, dtm: np.ndarray) -> np.ndarray:
    dsm = acc["dsm"].reshape(grid.height, grid.width).copy()
    empty = ~np.isfinite(dsm)
    dsm[empty] = dtm[empty]
    return dsm


def build_chm(dsm: np.ndarray, dtm: np.ndarray) -> tuple[np.ndarray, int]:
    raw = dsm - dtm
    noise = raw > 70.0
    chm = np.clip(raw, 0.0, 80.0)
    chm[noise] = 0.0
    return chm, int(noise.sum())


def hillshade(dtm: np.ndarray, res: float, azimuth: float = 315.0, altitude: float = 45.0) -> np.ndarray:
    dz_drow, dz_dcol = np.gradient(dtm, res)
    dz_de, dz_dn = dz_dcol, -dz_drow  # row index grows southwards
    norm = np.sqrt(dz_de**2 + dz_dn**2 + 1.0)
    az, alt = math.radians(azimuth), math.radians(altitude)
    light = (math.sin(az) * math.cos(alt), math.cos(az) * math.cos(alt), math.sin(alt))
    shade = (-dz_de * light[0] - dz_dn * light[1] + light[2]) / norm
    return (np.clip(shade, 0.0, 1.0) * 255.0).astype(np.uint8)


def write_exr(path: Path, arr: np.ndarray) -> None:
    import OpenEXR

    header = {"compression": OpenEXR.ZIP_COMPRESSION, "type": OpenEXR.scanlineimage}
    with OpenEXR.File(header, {"R": np.ascontiguousarray(arr, dtype=np.float32)}) as f:
        f.write(str(path))
