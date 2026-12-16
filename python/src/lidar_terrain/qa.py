"""Review images: canopy with tree tops, crown outlines over the hillshade, three 200 m close-ups."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .common import log
from .grid import Grid

TYPE_COLORS = {"conifer": (40, 230, 60), "broadleaf": (255, 220, 0), "structure": (255, 40, 40)}


def chm_ramp(chm: np.ndarray, vmax: float = 45.0) -> np.ndarray:
    stops = np.array([0.0, 0.05, 0.35, 0.7, 1.0])
    cols = np.array([[0, 0, 0], [20, 20, 70], [40, 90, 170], [120, 190, 230], [255, 255, 255]], float)
    t = np.clip(chm / vmax, 0.0, 1.0)
    rgb = np.stack([np.interp(t, stops, cols[:, c]) for c in range(3)], axis=-1)
    return rgb.astype(np.uint8)


def grey_rgb(img: np.ndarray) -> np.ndarray:
    return np.repeat(img[..., None], 3, axis=-1)


def draw_outlines(rgb: np.ndarray, crowns: np.ndarray, label_type: np.ndarray, alpha: float = 1.0) -> None:
    from skimage.segmentation import find_boundaries

    edge = find_boundaries(crowns, mode="inner") & (crowns > 0)
    lab = crowns[edge]
    for name, color in TYPE_COLORS.items():
        m = label_type[lab] == name
        rr, cc = np.nonzero(edge)
        rr, cc = rr[m], cc[m]
        rgb[rr, cc] = (rgb[rr, cc] * (1 - alpha) + np.array(color) * alpha).astype(np.uint8)


def draw_dots(rgb: np.ndarray, rows: np.ndarray, cols: np.ndarray, types: np.ndarray, radius: int) -> None:
    h, w = rgb.shape[:2]
    yy, xx = np.mgrid[-radius : radius + 1, -radius : radius + 1]
    disk = (xx * xx + yy * yy) <= radius * radius
    offs = np.argwhere(disk) - radius
    for name, color in TYPE_COLORS.items():
        m = types == name
        r = (rows[m][:, None] + offs[:, 0]).ravel()
        c = (cols[m][:, None] + offs[:, 1]).ravel()
        ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        rgb[r[ok], c[ok]] = color


def save_png(path: Path, rgb: np.ndarray) -> None:
    from PIL import Image

    Image.fromarray(rgb).save(path, optimize=True)


def write_qa(out: Path, grid: Grid, chm: np.ndarray, shade: np.ndarray, crowns: np.ndarray, tops, valid: np.ndarray) -> dict:
    from scipy import ndimage

    qa = out / "qa"
    qa.mkdir(exist_ok=True)
    rows, cols, types = tops
    label_type = np.concatenate([np.array(["none"]), types.astype(str)])

    img = chm_ramp(chm)
    draw_dots(img, rows, cols, types, radius=1)
    save_png(qa / "chm_tops.png", img)

    img = grey_rgb(shade)
    draw_outlines(img, crowns, label_type)
    save_png(qa / "crowns_hillshade.png", img)

    # 200 x 200 m windows: densest forest, most structures, most open.
    win = max(1, int(round(200.0 / grid.res)))
    if grid.width < win or grid.height < win:
        log("warning: area smaller than 200 m; zoom QA images skipped")
        return {}
    tree_ct = np.zeros(chm.shape, np.float64)
    struct_ct = np.zeros(chm.shape, np.float64)
    tm = types != "structure"
    np.add.at(tree_ct, (rows[tm], cols[tm]), 1.0)
    np.add.at(struct_ct, (rows[~tm], cols[~tm]), 1.0)
    canopy = (chm >= 2.0).astype(np.float64)
    invalid = (~valid).astype(np.float64)  # gap-filled cells: don't call them "open"

    def box(a: np.ndarray) -> np.ndarray:
        s = ndimage.uniform_filter(a, size=win, mode="constant")
        h = win // 2
        inner = np.full(a.shape, np.nan)
        inner[h : a.shape[0] - (win - h) + 1, h : a.shape[1] - (win - h) + 1] = s[h : a.shape[0] - (win - h) + 1, h : a.shape[1] - (win - h) + 1]
        return inner

    bad = box(invalid) > 0.05  # only for "open": gap-filled cells carry no canopy data
    picks = {}
    for name, score, best, skip_gaps in (
        ("zoom_dense", box(tree_ct), np.nanargmax, False),
        ("zoom_structures", box(struct_ct), np.nanargmax, False),
        ("zoom_open", box(canopy), np.nanargmin, True),
    ):
        s = np.where(bad, np.nan, score) if skip_gaps else score
        if np.all(np.isnan(s)):
            s = score
        r, c = np.unravel_index(best(s), s.shape)
        r0, c0 = int(r - win // 2), int(c - win // 2)
        sl = (slice(r0, r0 + win), slice(c0, c0 + win))
        in_win = (rows >= r0) & (rows < r0 + win) & (cols >= c0) & (cols < c0 + win)
        rr, cc, tt = rows[in_win] - r0, cols[in_win] - c0, types[in_win]
        scale = max(1, 800 // win)
        left = chm_ramp(chm[sl])
        right = grey_rgb(shade[sl])
        draw_outlines(right, crowns[sl], label_type)
        left = np.kron(left, np.ones((scale, scale, 1), np.uint8))
        right = np.kron(right, np.ones((scale, scale, 1), np.uint8))
        rs, cs = rr * scale + scale // 2, cc * scale + scale // 2
        draw_dots(left, rs, cs, tt, radius=max(2, scale - 1))
        draw_dots(right, rs, cs, tt, radius=max(1, scale // 2))
        gap = np.full((left.shape[0], 8, 3), 255, np.uint8)
        save_png(qa / f"{name}.png", np.concatenate([left, gap, right], axis=1))
        e, n = grid.cell_center(np.array([r0]), np.array([c0]))
        picks[name] = {
            "nw_easting": round(float(e[0] - grid.res / 2), 1),
            "nw_northing": round(float(n[0] + grid.res / 2), 1),
            "trees": int(np.sum(tt != "structure")),
            "structures": int(np.sum(tt == "structure")),
            "canopy_pct": round(float(canopy[sl].mean() * 100), 1),
        }
    return picks
