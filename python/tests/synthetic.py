"""A small synthetic LiDAR tile with known ground and objects, for the tests.

80 x 60 m in NAD83 / UTM zone 11N (EPSG:26911) from E0, N0: a tilted ground plane (ground(e, n), class 2) sampled
every 0.5 m, three trees (TREES: two narrow cones and one wide dome, class 5, multiple returns) and one flat
roof (ROOF, class 6, single returns). Deterministic.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

E0, N0 = 450000.0, 5460000.0
WIDTH, HEIGHT = 80.0, 60.0
EPSG = 26911
# (east offset, north offset, height m, crown radius m, shape)
TREES = [(15.0, 15.0, 20.0, 3.0, "cone"), (40.0, 22.0, 14.0, 2.5, "cone"), (62.0, 40.0, 12.0, 5.0, "dome")]
ROOF = (20.0, 38.0, 8.0, 8.0, 5.0)  # west offset, south offset, width, depth, height above ground


def ground(e, n):
    return 600.0 + 0.05 * (np.asarray(e) - E0) + 0.02 * (np.asarray(n) - N0)


def write_tile(path: Path) -> Path:
    import laspy
    import pyproj

    rng = np.random.default_rng(20261216)
    xs, ys, zs, cls, nret = [], [], [], [], []

    def add(e, n, z, c, r):
        xs.append(e); ys.append(n); zs.append(z)
        cls.append(np.full(len(e), c, np.uint8)); nret.append(np.full(len(e), r, np.uint8))

    ge, gn = np.meshgrid(np.arange(0.25, WIDTH, 0.5), np.arange(0.25, HEIGHT, 0.5))
    ge = E0 + ge.ravel() + rng.uniform(-0.1, 0.1, ge.size)
    gn = N0 + gn.ravel() + rng.uniform(-0.1, 0.1, gn.size)
    add(ge, gn, ground(ge, gn), 2, 1)

    for de, dn, h, r, shape in TREES:
        te, tn = np.meshgrid(np.arange(-r, r + 0.01, 0.25), np.arange(-r, r + 0.01, 0.25))
        d = np.hypot(te, tn)
        keep = d <= r
        te, tn, d = te[keep], tn[keep], d[keep]
        e, n = E0 + de + te, N0 + dn + tn
        drop = (d / r) * h * 0.7 if shape == "cone" else (d / r) ** 2 * 3.0
        add(e, n, ground(E0 + de, N0 + dn) + h - drop, 5, 3)

    w0, s0, w, dpt, rh = ROOF
    re, rn = np.meshgrid(np.arange(w0 + 0.25, w0 + w, 0.5), np.arange(s0 + 0.25, s0 + dpt, 0.5))
    re, rn = E0 + re.ravel(), N0 + rn.ravel()
    add(re, rn, ground(E0 + w0 + w / 2, N0 + s0 + dpt / 2) + rh + np.zeros(re.size), 6, 1)

    header = laspy.LasHeader(point_format=6, version="1.4")
    header.scales = np.array([0.01, 0.01, 0.01])
    header.offsets = np.array([E0, N0, 0.0])
    header.add_crs(pyproj.CRS.from_epsg(EPSG))
    las = laspy.LasData(header)
    las.x = np.concatenate(xs)
    las.y = np.concatenate(ys)
    las.z = np.concatenate(zs)
    las.classification = np.concatenate(cls)
    las.number_of_returns = np.concatenate(nret)
    las.return_number = np.ones(len(las.x), np.uint8)
    path.parent.mkdir(parents=True, exist_ok=True)
    las.write(path)
    return path


if __name__ == "__main__":
    import sys

    print(write_tile(Path(sys.argv[1])))
