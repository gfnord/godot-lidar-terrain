"""Horizon pieces that don't need downloads: which DEM tiles an area needs, the pyramid, and blending the DEM onto
the area's LiDAR ground."""

from __future__ import annotations

import numpy as np
from rasterio.transform import from_origin

from lidar_terrain.dem import GRID_RES, bc_sheets, usgs_tiles, worldcover_tiles
from lidar_terrain.horizon import BLEND_M, blend_lidar, pyramid
from lidar_terrain.rasters import write_exr


def test_bc_sheets_name_the_nts_half_sheets():
    # Castlegar: NTS 82F/05 (row 1 of block 82F runs west to east: 5 at its west end), east half.
    assert bc_sheets(-117.74, 49.28, -117.65, 49.33) == [("82f", "082f05", "e")]
    assert bc_sheets(-117.80, 49.28, -117.70, 49.33) == [("82f", "082f05", "w"), ("82f", "082f05", "e")]
    # Row 0 runs east to west: its westernmost sheet is 4.
    assert bc_sheets(-117.99, 49.05, -117.90, 49.10) == [("82f", "082f04", "w")]
    assert bc_sheets(-117.7, 50.1, -117.6, 50.2) == []  # north of map 82's 49-50 N band


def test_usgs_and_worldcover_tiles():
    assert usgs_tiles(-118.2, 48.5, -117.5, 49.5) == ["n49w119", "n49w118"]
    assert usgs_tiles(-118.2, 49.1, -117.5, 49.5) == []  # all north of 49 N
    assert worldcover_tiles(-118.5, 48.9, -117.2, 49.6) == ["N48W120"]
    assert worldcover_tiles(-118.5, 48.9, -116.8, 49.6) == ["N48W120", "N48W117"]


def test_pyramid_halves_and_keeps_the_mean():
    rng = np.random.default_rng(1)
    grid = rng.uniform(400, 2000, (256, 256)).astype(np.float32)
    levels = pyramid(grid)
    assert [lv.shape for lv in levels] == [(256, 256), (128, 128), (64, 64)]
    assert levels[1][0, 0] == np.float32(grid[:2, :2].mean())
    assert abs(levels[-1].mean() - grid.mean()) < 1e-2


def test_blend_takes_the_lidar_inside_and_eases_the_dem_onto_it(tmp_path):
    # A 301 x 301 m LiDAR area 10 m above a flat DEM at 0 m.
    ce, cn = 500000.0, 5500000.0
    meta = {"area": "t", "resolution_m": 1.0, "origin_easting": ce - 150.5, "origin_northing": cn + 150.5}
    write_exr(tmp_path / "height.exr", np.full((301, 301), 10.0, np.float32))
    n = 80  # 2400 m across
    transform = from_origin(ce - n * GRID_RES / 2, cn + n * GRID_RES / 2, GRID_RES, GRID_RES)
    out = blend_lidar(np.zeros((n, n), np.float32), transform, meta, tmp_path / "height.exr")
    c = n // 2
    assert out[c, c] == np.float32(10.0)  # inside: the LiDAR
    edge = c + int(150 / GRID_RES) + 1  # first cell east of the area
    far = c + int((150 + BLEND_M) / GRID_RES) + 2  # past the blend
    assert 0.0 < out[c, edge + 2] < 10.0 and out[c, edge] > out[c, edge + 4]  # eased down
    assert out[c, far] == 0.0
    assert np.array_equal(blend_lidar(np.zeros((4, 4), np.float32), transform, meta, tmp_path / "none.exr"),
                          np.zeros((4, 4), np.float32))  # no LiDAR raster: unchanged
