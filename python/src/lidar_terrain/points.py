"""One chunked pass over every point into per-cell accumulators (ground sum/count, lowest and highest return,
point and multi-return counts), cached in the bundle's _cache/ so re-runs with other tree settings are fast."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from .common import PipelineError, log
from .grid import Grid

NOISE_CLASSES = (7, 18)
CHUNK_POINTS = 5_000_000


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
