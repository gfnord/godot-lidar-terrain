"""Individual trees in the canopy height model: variable-window local maxima as tree tops, watershed crowns,
conifer / broadleaf from the height-to-crown ratio, flat single-return segments set apart as structures."""

from __future__ import annotations

import math

import numpy as np

from .grid import Grid


def detect_trees(chm: np.ndarray, dtm: np.ndarray, multi_ratio: np.ndarray, has_pts: np.ndarray, grid: Grid, a):
    from scipy import ndimage
    from skimage.segmentation import watershed

    res = grid.res
    smooth = ndimage.gaussian_filter(chm, sigma=1.0, truncate=1.0)  # 3x3 kernel

    # Variable-window local maxima: r = clamp(a + b*h, 1, 5) m, one max filter per pixel radius.
    r_m = np.clip(a.window_a + a.window_b * smooth, 1.0, 5.0)
    r_px = np.maximum(1, np.rint(r_m / res)).astype(np.int32)
    candidates = smooth >= a.min_tree_height
    tops = np.zeros_like(candidates)
    for rp in np.unique(r_px[candidates]):
        yy, xx = np.mgrid[-rp : rp + 1, -rp : rp + 1]
        fp = (xx * xx + yy * yy) <= rp * rp
        sel = candidates & (r_px == rp)
        mx = ndimage.maximum_filter(smooth, footprint=fp, mode="nearest")
        tops |= sel & (smooth >= mx)
    # Plateaus give several equal maxima: keep one (highest-index pixel) per connected group.
    lab, n_groups = ndimage.label(tops, structure=np.ones((3, 3), bool))
    flat = lab.ravel()
    order = np.flatnonzero(flat)
    keep = np.zeros(n_groups + 1, np.int64)
    keep[flat[order]] = order
    top_idx = keep[1:]
    top_rows, top_cols = np.divmod(top_idx, grid.width)
    n = len(top_idx)

    markers = np.zeros(chm.shape, np.int32)
    markers[top_rows, top_cols] = np.arange(1, n + 1, dtype=np.int32)
    mask = smooth >= a.crown_min_height
    crowns = watershed(-smooth, markers=markers, mask=mask)

    labels = crowns.ravel()
    ids = np.arange(n + 1)
    cells = np.bincount(labels, minlength=n + 1)
    area = cells * res * res
    height = ndimage.maximum(chm, crowns, ids)
    hstd = ndimage.standard_deviation(chm, crowns, ids)
    w = has_pts.ravel().astype(np.float64)
    mr_sum = np.bincount(labels, weights=multi_ratio.ravel() * w, minlength=n + 1)
    mr_n = np.bincount(labels, weights=w, minlength=n + 1)
    with np.errstate(invalid="ignore", divide="ignore"):
        mr = np.where(mr_n > 0, mr_sum / np.maximum(mr_n, 1e-9), 0.0)
    radius = np.sqrt(area / math.pi)

    area, height, hstd, mr, radius = (np.asarray(v)[1:] for v in (area, height, hstd, mr, radius))
    is_struct = (mr < a.structure_max_multi_return) & (hstd < a.structure_max_height_std) & (area > a.structure_min_area)
    with np.errstate(invalid="ignore", divide="ignore"):
        ratio = np.where(radius > 0, height / np.maximum(radius, 1e-9), np.inf)
    types = np.where(is_struct, "structure", np.where(ratio >= a.conifer_min_ratio, "conifer", "broadleaf"))

    east, north = grid.cell_center(top_rows, top_cols)
    ce, cn = grid.center
    trees = []
    for i in range(n):
        trees.append(
            {
                "id": i + 1,
                "type": str(types[i]),
                "easting": round(float(east[i]), 2),
                "northing": round(float(north[i]), 2),
                "ground_z": round(float(dtm[top_rows[i], top_cols[i]]), 3),
                "height_m": round(float(height[i]), 2),
                "crown_radius_m": round(float(radius[i]), 2),
                "crown_area_m2": round(float(area[i]), 1),
                "multi_return_ratio": round(float(mr[i]), 3),
                "height_std_m": round(float(hstd[i]), 2),
                "world_x": round(float(east[i] - ce), 3),
                "world_z": round(float(-(north[i] - cn)), 3),
            }
        )
    coverage = float((crowns > 0).sum() / max(1, mask.sum()) * 100.0)
    return trees, crowns, smooth, (top_rows, top_cols, types), coverage
