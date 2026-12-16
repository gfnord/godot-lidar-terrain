"""The bundle's summary.md table."""

from __future__ import annotations

import math

import numpy as np

from .grid import Grid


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
