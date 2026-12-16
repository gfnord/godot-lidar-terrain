# /// script
# requires-python = ">=3.11"
# dependencies = [
#   "laspy[lazrs]",
#   "numpy",
#   "scipy",
#   "scikit-image",
#   "pyproj",
#   "OpenEXR",
#   "pillow",
# ]
# ///
"""LiDAR (.las/.laz) -> DTM / DSM / CHM rasters + individual tree detection: an area bundle
(docs/bundle-format.md) for godot/import_terrain.gd and horizon.py.

Usage (from the Godot project's root):
  uv run addons/lidar_terrain/python/lidar_to_heightmap.py <laz files...> --name <area> [--out DIR] [--res 1.0]
      [--bbox minE,minN,maxE,maxN] [--ground-classes 2,9] [--products dtm,dsm,chm,trees]

Outputs go to --out (default terrain/source/<area>/, relative to the current directory), with a .gdignore so
Godot doesn't import them:
  height.exr  dtm, mean Z of ground classes per cell, gaps filled
  dsm.exr     max Z per cell (all classes except noise 7/18), gaps filled from dtm
  chm.exr     dsm - dtm clamped to [0, 80]; > 70 m zeroed as noise
  hillshade.png, meta.json, trees.json, trees.csv, summary.md, qa/*.png, _cache/ (point accumulation)
All rasters share one grid: row 0 = north edge, column 0 = west edge, pixel = cell area.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import hashlib
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

NOISE_CLASSES = (7, 18)
CHUNK_POINTS = 5_000_000
BUNDLE_FORMAT = 1  # docs/bundle-format.md; meta.json "format"
TYPE_COLORS = {"conifer": (40, 230, 60), "broadleaf": (255, 220, 0), "structure": (255, 40, 40)}


class PipelineError(Exception):
    """Expected failure: printed as a one-line message, exit code 1."""


def log(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)


# --------------------------------------------------------------------------- args


def parse_args(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("files", nargs="+", type=Path, help=".las/.laz tiles (same CRS)")
    p.add_argument("--name", required=True, help="area name (snake_case), written into meta.json and trees.json")
    p.add_argument("--out", type=Path, default=None, help="bundle folder, default terrain/source/<name>/")
    p.add_argument("--res", type=float, default=1.0, help="cell size in CRS units (metres), default 1.0")
    p.add_argument("--bbox", type=str, default=None, help="crop: minE,minN,maxE,maxN in the tiles' CRS")
    p.add_argument("--ground-classes", type=str, default="2,9", help="classes averaged into the DTM, default 2,9")
    p.add_argument("--products", type=str, default="dtm,dsm,chm,trees", help="subset of dtm,dsm,chm,trees")
    p.add_argument("--max-empty", type=float, default=30.0, help="fail if more than this %% of DTM cells is empty")
    p.add_argument("--min-tree-height", type=float, default=3.0, help="ignore tree tops below this height (m)")
    p.add_argument("--window-a", type=float, default=0.5, help="tree-top window radius r = a + b*h (m)")
    p.add_argument("--window-b", type=float, default=0.08, help="tree-top window radius r = a + b*h (m)")
    p.add_argument("--crown-min-height", type=float, default=2.0, help="watershed mask: CHM >= this (m)")
    p.add_argument("--structure-max-multi-return", type=float, default=0.15)
    p.add_argument("--structure-max-height-std", type=float, default=1.0)
    p.add_argument("--structure-min-area", type=float, default=20.0)
    p.add_argument("--conifer-min-ratio", type=float, default=3.0, help="height / crown radius >= this -> conifer")
    p.add_argument("--no-cache", action="store_true", help="ignore the cached point accumulation")
    a = p.parse_args(argv)
    a.products = {s.strip() for s in a.products.split(",") if s.strip()}
    bad = a.products - {"dtm", "dsm", "chm", "trees"}
    if bad:
        raise PipelineError(f"unknown product(s): {', '.join(sorted(bad))}")
    try:
        a.ground_classes = tuple(int(s) for s in a.ground_classes.split(",") if s.strip())
    except ValueError as e:
        raise PipelineError(f"--ground-classes must be integers: {e}") from None
    if a.bbox is not None:
        try:
            v = [float(s) for s in a.bbox.split(",")]
        except ValueError:
            raise PipelineError("--bbox must be minE,minN,maxE,maxN") from None
        if len(v) != 4 or v[0] >= v[2] or v[1] >= v[3]:
            raise PipelineError("--bbox must be minE,minN,maxE,maxN with min < max")
        a.bbox = tuple(v)
    if a.res <= 0:
        raise PipelineError("--res must be > 0")
    if not a.name or any(c in a.name for c in "/\\ "):
        raise PipelineError("--name must be a single folder name without spaces")
    if a.out is None:
        a.out = Path("terrain") / "source" / a.name
    return a


# --------------------------------------------------------------------------- grid + reading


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


def accumulate(infos, grid: Grid, ground_classes, use_cache: bool, cache_dir: Path) -> dict[str, np.ndarray]:
    """Single chunked pass over all points -> per-cell accumulators."""
    import laspy

    key_src = json.dumps(
        {
            "files": [[str(f.resolve()), f.stat().st_size, f.stat().st_mtime_ns] for f, *_ in infos],
            "grid": [grid.x0, grid.y1, grid.res, grid.width, grid.height],
            "ground": list(ground_classes),
            "v": 1,
        }
    )
    cache_file = cache_dir / f"accum_{hashlib.sha1(key_src.encode()).hexdigest()[:16]}.npz"
    if use_cache and cache_file.is_file():
        log(f"using cached point accumulation {cache_file}")
        with np.load(cache_file) as z:
            return {k: z[k] for k in z.files}

    n = grid.width * grid.height
    g_sum = np.zeros(n, np.float64)
    g_cnt = np.zeros(n, np.int64)
    all_min = np.full(n, np.inf, np.float64)
    dsm = np.full(n, -np.inf, np.float64)
    count = np.zeros(n, np.int64)
    multi = np.zeros(n, np.int64)
    no_ground_cover = np.zeros(n, bool)  # cells touched by files without class-2 points
    xmax = grid.x0 + grid.width * grid.res
    ymin = grid.y1 - grid.height * grid.res

    backend = laspy.LazBackend.LazrsParallel if laspy.LazBackend.LazrsParallel.is_available() else None
    ground_arr = np.array(ground_classes)
    total = sum(c for _, c, *_ in infos)
    done = 0
    for f, npts, fmin, fmax in infos:
        if fmax[0] < grid.x0 or fmin[0] > xmax or fmax[1] < ymin or fmin[1] > grid.y1:
            log(f"skip {f.name}: outside the grid")
            done += npts
            continue
        file_has_class2 = False
        touched = np.zeros(n, bool)
        try:
            reader = laspy.open(f, laz_backend=backend) if backend else laspy.open(f)
        except Exception as e:
            raise PipelineError(f"cannot open {f.name}: {e}") from None
        with reader:
            for pts in reader.chunk_iterator(CHUNK_POINTS):
                x = np.asarray(pts.x)
                y = np.asarray(pts.y)
                z = np.asarray(pts.z)
                cls = np.asarray(pts.classification)
                nret = np.asarray(pts.number_of_returns)
                inside = (x >= grid.x0) & (x <= xmax) & (y >= ymin) & (y <= grid.y1)
                col = np.clip(((x - grid.x0) / grid.res).astype(np.int64), 0, grid.width - 1)
                row = np.clip(((grid.y1 - y) / grid.res).astype(np.int64), 0, grid.height - 1)
                idx = row * grid.width + col
                if not file_has_class2 and np.any(cls == 2):
                    file_has_class2 = True

                g = inside & np.isin(cls, ground_arr)
                g_sum += np.bincount(idx[g], weights=z[g], minlength=n)
                g_cnt += np.bincount(idx[g], minlength=n)

                ok = inside & ~np.isin(cls, NOISE_CLASSES)
                io, zo = idx[ok], z[ok]
                np.maximum.at(dsm, io, zo)
                np.minimum.at(all_min, io, zo)
                count += np.bincount(io, minlength=n)
                multi += np.bincount(io[nret[ok] > 1], minlength=n)
                touched[io] = True
                done += len(x)
                log(f"  {f.name}: {done / 1e6:6.1f}M / {total / 1e6:.1f}M points")
        if not file_has_class2:
            log(f"warning: {f.name} has no class-2 (ground) points; using min Z per cell for its DTM cells")
            no_ground_cover |= touched

    acc = {
        "g_sum": g_sum,
        "g_cnt": g_cnt,
        "all_min": all_min,
        "dsm": dsm,
        "count": count,
        "multi": multi,
        "no_ground_cover": no_ground_cover,
    }
    cache_dir.mkdir(parents=True, exist_ok=True)
    np.savez(cache_file, **acc)
    return acc


# --------------------------------------------------------------------------- rasters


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


# --------------------------------------------------------------------------- trees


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


# --------------------------------------------------------------------------- QA images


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


# --------------------------------------------------------------------------- summary


def summary_table(grid: Grid, dtm: np.ndarray, empty_pct: float, trees: list[dict] | None, coverage: float | None, extra: list[tuple[str, str]]) -> str:
    w_km, h_km = grid.width * grid.res / 1000, grid.height * grid.res / 1000
    rows = [
        ("Terrain size", f"{w_km:.2f} × {h_km:.2f} km ({grid.width} × {grid.height} px @ {grid.res:g} m)"),
        ("Elevation range", f"{np.min(dtm):.1f} – {np.max(dtm):.1f} m (mean {np.mean(dtm):.1f} m)"),
        ("DTM gap-filled", f"{empty_pct:.2f} %"),
    ]
    rows += extra
    if trees is not None:
        ha = grid.width * grid.height * grid.res**2 / 10_000
        types = np.array([t["type"] for t in trees])
        h = np.array([t["height_m"] for t in trees]) if trees else np.zeros(0)
        r = np.array([t["crown_radius_m"] for t in trees]) if trees else np.zeros(0)
        veg = types != "structure"
        rows += [
            ("Segments (trees + structures)", f"{len(trees)}"),
            ("Trees (conifer + broadleaf)", f"{int(veg.sum())} ({veg.sum() / ha:.1f} /ha over {ha:.1f} ha)"),
        ]
        for t in ("conifer", "broadleaf", "structure"):
            rows.append((f"  {t}", f"{int((types == t).sum())}"))
        if veg.any():
            hv, rv = h[veg], r[veg]
            edges = np.arange(0, max(5.0, math.ceil(hv.max() / 5) * 5) + 5, 5)
            hist, _ = np.histogram(hv, bins=edges)
            rows.append(("Tree height histogram", "; ".join(f"{int(edges[i])}–{int(edges[i + 1])} m: {c}" for i, c in enumerate(hist) if c)))
            rows.append(("Tree height (m)", f"min {hv.min():.1f}, mean {hv.mean():.1f}, median {np.median(hv):.1f}, max {hv.max():.1f}"))
            rows.append(("Crown radius (m)", f"min {rv.min():.2f}, mean {rv.mean():.2f}, median {np.median(rv):.2f}, p95 {np.percentile(rv, 95):.2f}, max {rv.max():.2f}"))
        rows.append(("CHM ≥ 2 m covered by crowns", f"{coverage:.1f} %"))
    out = ["| Metric | Value |", "|---|---|"] + [f"| {k} | {v} |" for k, v in rows]
    return "\n".join(out)


# --------------------------------------------------------------------------- main


def main(argv: list[str]) -> int:
    a = parse_args(argv)
    out = a.out
    out.mkdir(parents=True, exist_ok=True)
    gdignore = out / ".gdignore"  # keep Godot from importing rasters/PNGs
    if not gdignore.exists():
        gdignore.touch()

    crs, mins, maxs, infos = read_headers(a.files)
    check_units(crs)
    grid = make_grid(mins, maxs, a.res, a.bbox)
    hcrs = horizontal_crs(crs)
    log(f"CRS: {crs.name}")
    log(f"grid: {grid.width} x {grid.height} px @ {grid.res:g} m, NW corner E{grid.x0:.2f} N{grid.y1:.2f}")

    acc = accumulate(infos, grid, a.ground_classes, not a.no_cache, out / "_cache")
    dtm, empty_pct = build_dtm(acc, grid, a.max_empty)
    log(f"DTM: {empty_pct:.2f}% of cells gap-filled")
    shape = (grid.height, grid.width)
    valid = (acc["g_cnt"] > 0).reshape(shape) | (acc["no_ground_cover"] & np.isfinite(acc["all_min"])).reshape(shape)

    need = a.products
    dsm = chm = None
    extra: list[tuple[str, str]] = []
    if need & {"dsm", "chm", "trees"}:
        dsm = build_dsm(acc, grid, dtm)
    if need & {"chm", "trees"}:
        chm, noise = build_chm(dsm, dtm)
        extra.append(("CHM cells > 70 m zeroed (likely noise)", f"{noise}"))
        if noise:
            log(f"warning: {noise} CHM cells > 70 m treated as noise and zeroed")

    shade = hillshade(dtm, grid.res)
    if "dtm" in need:
        write_exr(out / "height.exr", dtm)
        save_png(out / "hillshade.png", shade)
    if "dsm" in need:
        write_exr(out / "dsm.exr", dsm)
    if "chm" in need:
        write_exr(out / "chm.exr", chm)

    trees = coverage = None
    if "trees" in need:
        count = acc["count"].reshape(shape)
        with np.errstate(invalid="ignore", divide="ignore"):
            multi_ratio = np.where(count > 0, acc["multi"].reshape(shape) / np.maximum(count, 1), 0.0)
        trees, crowns, _smooth, tops, coverage = detect_trees(chm, dtm, multi_ratio, count > 0, grid, a)
        params = {
            "min_tree_height": a.min_tree_height,
            "window_a": a.window_a,
            "window_b": a.window_b,
            "crown_min_height": a.crown_min_height,
            "structure_max_multi_return": a.structure_max_multi_return,
            "structure_max_height_std": a.structure_max_height_std,
            "structure_min_area": a.structure_min_area,
            "conifer_min_ratio": a.conifer_min_ratio,
        }
        (out / "trees.json").write_text(json.dumps({"area": a.name, "params": params, "count": len(trees), "trees": trees}, separators=(",", ":")))
        with (out / "trees.csv").open("w", newline="") as fh:
            wr = csv.DictWriter(fh, fieldnames=list(trees[0].keys()) if trees else ["id"])
            wr.writeheader()
            wr.writerows(trees)
        picks = write_qa(out, grid, chm, shade, crowns, tops, valid)
        for k, v in picks.items():
            extra.append((f"QA {k}", f"NW E{v['nw_easting']} N{v['nw_northing']}: {v['trees']} trees, {v['structures']} structures, canopy {v['canopy_pct']}%"))

    ce, cn = grid.center
    meta = {
        "format": BUNDLE_FORMAT,
        "area": a.name,
        "crs_wkt": crs.to_wkt(),
        "crs_name": crs.name,
        "epsg": crs.to_epsg() or hcrs.to_epsg(),
        "horizontal_epsg": hcrs.to_epsg(),
        "vertical_crs": next((s.name for s in crs.sub_crs_list if s.is_vertical), None) if crs.is_compound else None,
        "resolution_m": grid.res,
        "width_px": grid.width,
        "height_px": grid.height,
        "origin_easting": grid.x0,
        "origin_northing": grid.y1,
        "origin_note": "NW corner of the grid (outer edge of pixel 0,0); pixel centres are offset by res/2. Width/height are odd so the centre pixel sits on the world origin.",
        "center_easting": ce,
        "center_northing": cn,
        "min_elevation": round(float(dtm.min()), 3),
        "max_elevation": round(float(dtm.max()), 3),
        "mean_elevation": round(float(dtm.mean()), 3),
        "ground_classes": list(a.ground_classes),
        "source_files": [f.name for f, *_ in infos],
        "percent_filled": round(empty_pct, 3),
        "created": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
        "world": {"origin": "center_easting/center_northing", "x": "east", "z": "-north", "y": "elevation (m)"},
    }
    (out / "meta.json").write_text(json.dumps(meta, indent=2))

    table = summary_table(grid, dtm, empty_pct, trees, coverage, extra)
    (out / "summary.md").write_text(f"# {a.name}\n\n{table}\n")
    print(table)
    log(f"outputs: {out}/")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except PipelineError as e:
        print(f"error: {e}", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        print("error: interrupted", file=sys.stderr)
        sys.exit(130)
    except Exception as e:  # any unexpected failure still exits with one line
        print(f"error: {type(e).__name__}: {e}", file=sys.stderr)
        sys.exit(1)
