"""`lidar-terrain build`: LiDAR (.las/.laz) tiles -> an area bundle (docs/bundle-format.md): DTM / DSM / CHM
rasters, detected trees, review images, meta.json and summary.md in --out (default terrain/source/<name>/,
relative to the current directory: run from the Godot project's root), with a .gdignore so Godot doesn't import
them.
  height.exr  dtm, mean Z of ground classes per cell, gaps filled
  dsm.exr     max Z per cell (all classes except noise 7/18), gaps filled from dtm
  chm.exr     dsm - dtm clamped to [0, 80]; > 70 m zeroed as noise
  hillshade.png, meta.json, trees.json, trees.csv, summary.md, qa/*.png, _cache/ (point accumulation)
All rasters share one grid: row 0 = north edge, column 0 = west edge, pixel = cell area."""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
from pathlib import Path

import numpy as np

from .bundle import BUNDLE_FORMAT
from .common import PipelineError, log
from .grid import check_units, horizontal_crs, make_grid, read_headers
from .points import accumulate
from .qa import save_png, write_qa
from .rasters import build_chm, build_dsm, build_dtm, hillshade, write_exr
from .summary import summary_table
from .trees import detect_trees


def add_arguments(p: argparse.ArgumentParser) -> None:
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


def check_arguments(a: argparse.Namespace) -> argparse.Namespace:
    """Normalises and validates the parsed arguments (PipelineError on bad ones)."""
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


def build(a: argparse.Namespace) -> int:
    """Runs the whole build for checked arguments `a` (check_arguments)."""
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
