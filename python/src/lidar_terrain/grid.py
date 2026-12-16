"""The raster grid of an area and reading the tiles' headers (extent, point counts, CRS)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .common import PipelineError


@dataclass
class Grid:
    x0: float  # west edge (easting)
    y1: float  # north edge (northing)
    res: float
    width: int
    height: int

    @property
    def center(self) -> tuple[float, float]:
        return self.x0 + self.width * self.res / 2.0, self.y1 - self.height * self.res / 2.0

    def cell_center(self, row: np.ndarray, col: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return self.x0 + (col + 0.5) * self.res, self.y1 - (row + 0.5) * self.res


def read_headers(files: list[Path]):
    import laspy

    crs_ref = None
    mins = np.array([np.inf, np.inf])
    maxs = np.array([-np.inf, -np.inf])
    infos = []
    for f in files:
        if not f.is_file():
            raise PipelineError(f"input not found: {f}")
        try:
            with laspy.open(f) as r:
                h = r.header
                crs = h.parse_crs()
        except Exception as e:  # laspy/pyproj raise many types for broken headers
            raise PipelineError(f"cannot read header of {f.name}: {e}") from None
        if crs is None:
            raise PipelineError(f"{f.name} has no CRS in its header; refusing to guess")
        if crs_ref is None:
            crs_ref = crs
        elif not crs.equals(crs_ref):
            raise PipelineError(f"CRS mismatch: {f.name} is '{crs.name}', {files[0].name} is '{crs_ref.name}'")
        mins = np.minimum(mins, h.mins[:2])
        maxs = np.maximum(maxs, h.maxs[:2])
        infos.append((f, int(h.point_count), h.mins.copy(), h.maxs.copy()))
    return crs_ref, mins, maxs, infos


def horizontal_crs(crs):
    """Projected/geographic part of a (possibly compound and/or bound) CRS."""
    if crs.is_compound:
        for sub in crs.sub_crs_list:
            sub = sub.source_crs if sub.is_bound else sub
            if sub.is_projected or sub.is_geographic:
                return sub
    return crs.source_crs if crs.is_bound else crs


def check_units(crs) -> None:
    h = horizontal_crs(crs)
    if not h.is_projected:
        raise PipelineError(f"CRS '{crs.name}' is not projected; a metric projected CRS is required")
    for ax in h.axis_info:
        if ax.unit_name not in ("metre", "meter"):
            raise PipelineError(f"CRS '{crs.name}' axis unit is '{ax.unit_name}', expected metres")


def make_grid(mins: np.ndarray, maxs: np.ndarray, res: float, bbox) -> Grid:
    xmin, ymin, xmax, ymax = float(mins[0]), float(mins[1]), float(maxs[0]), float(maxs[1])
    if bbox is not None:
        xmin, ymin = max(xmin, bbox[0]), max(ymin, bbox[1])
        xmax, ymax = min(xmax, bbox[2]), min(ymax, bbox[3])
        if xmin >= xmax or ymin >= ymax:
            raise PipelineError(f"--bbox {bbox} does not overlap the tiles' extent")
        x0, y1 = xmin, ymax
    else:
        x0, y1 = math.floor(xmin / res) * res, math.ceil(ymax / res) * res
    width = max(1, math.ceil((xmax - x0) / res - 1e-9))
    height = max(1, math.ceil((y1 - ymin) / res - 1e-9))
    # Odd dimensions put the centre pixel's centre on the world origin, so every pixel centre
    # lands on Terrain3D's vertex grid (multiples of res). Extra column/row grows east/south.
    width += 1 - width % 2
    height += 1 - height % 2
    return Grid(x0, y1, res, width, height)
