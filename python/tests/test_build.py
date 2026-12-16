"""`lidar-terrain build` on the synthetic tile (synthetic.py): what it should find there, and the bundle contract."""

from __future__ import annotations

import json

import numpy as np
import OpenEXR
import pytest

from lidar_terrain import cli
from lidar_terrain.bundle import BUNDLE_FORMAT, read_meta
from lidar_terrain.common import PipelineError

from synthetic import E0, N0, ROOF, TREES, ground, write_tile


@pytest.fixture(scope="module")
def tile(tmp_path_factory):
    return write_tile(tmp_path_factory.mktemp("tile") / "tile.las")


@pytest.fixture(scope="module")
def bundle(tile, tmp_path_factory):
    out = tmp_path_factory.mktemp("bundle") / "synth"
    assert cli.run(["build", str(tile), "--name", "synth", "--out", str(out)]) == 0
    return out


def read_exr(path):
    with OpenEXR.File(str(path)) as f:
        return np.asarray(next(iter(f.parts[0].channels.values())).pixels, dtype=np.float32)


def test_bundle_files_and_meta(bundle):
    for name in ["height.exr", "dsm.exr", "chm.exr", "hillshade.png", "trees.json", "trees.csv", "summary.md",
                 "qa/chm_tops.png", "qa/crowns_hillshade.png", ".gdignore"]:
        assert (bundle / name).is_file(), name
    meta = read_meta(bundle)
    assert meta["format"] == BUNDLE_FORMAT and meta["area"] == "synth" and meta["epsg"] == 26911
    assert meta["width_px"] % 2 == 1 and meta["height_px"] % 2 == 1  # centre pixel on the world origin
    res = meta["resolution_m"]
    assert meta["center_easting"] == meta["origin_easting"] + meta["width_px"] * res / 2
    assert meta["center_northing"] == meta["origin_northing"] - meta["height_px"] * res / 2
    assert read_exr(bundle / "height.exr").shape == (meta["height_px"], meta["width_px"])


def test_ground_follows_the_surveyed_plane(bundle):
    meta = read_meta(bundle)
    dtm = read_exr(bundle / "height.exr")
    rows, cols = np.mgrid[2:58, 2:78]  # inside the tile, away from its edges
    e = meta["origin_easting"] + cols + 0.5
    n = meta["origin_northing"] - rows - 0.5
    assert np.abs(dtm[rows, cols] - ground(e, n)).max() < 0.1


def test_finds_each_tree_and_the_roof(bundle):
    found = json.loads((bundle / "trees.json").read_text())["trees"]
    meta = read_meta(bundle)
    assert len(found) == len(TREES) + 1
    for de, dn, h, r, shape in TREES:
        t = min(found, key=lambda t: np.hypot(t["easting"] - E0 - de, t["northing"] - N0 - dn))
        assert np.hypot(t["easting"] - E0 - de, t["northing"] - N0 - dn) < 1.0
        assert abs(t["height_m"] - h) < 0.2
        assert abs(t["crown_radius_m"] - r) < 1.2
        assert t["type"] == ("conifer" if shape == "cone" else "broadleaf")
        assert abs(t["ground_z"] - ground(E0 + de, N0 + dn)) < 0.1
        assert t["world_x"] == pytest.approx(t["easting"] - meta["center_easting"], abs=1e-3)
        assert t["world_z"] == pytest.approx(-(t["northing"] - meta["center_northing"]), abs=1e-3)
    w0, s0, w, d, rh = ROOF
    roofs = [t for t in found if t["type"] == "structure"]
    assert len(roofs) == 1
    assert E0 + w0 <= roofs[0]["easting"] <= E0 + w0 + w and N0 + s0 <= roofs[0]["northing"] <= N0 + s0 + d
    assert abs(roofs[0]["height_m"] - rh) < 0.5


def test_rerun_uses_the_point_cache_and_repeats_the_trees(tile, bundle, capsys):
    before = (bundle / "trees.json").read_bytes()
    capsys.readouterr()
    assert cli.run(["build", str(tile), "--name", "synth", "--out", str(bundle)]) == 0
    assert "using cached point accumulation" in capsys.readouterr().err
    assert (bundle / "trees.json").read_bytes() == before


def test_tree_settings_change_the_result(tile, tmp_path):
    out = tmp_path / "tall_only"
    cli.run(["build", str(tile), "--name", "synth", "--out", str(out), "--min-tree-height", "15"])
    trees = json.loads((out / "trees.json").read_text())["trees"]
    assert [round(t["height_m"]) for t in trees if t["type"] != "structure"] == [20]


def test_rejects_a_bundle_of_another_format(bundle, tmp_path):
    meta = json.loads((bundle / "meta.json").read_text())
    (tmp_path / "meta.json").write_text(json.dumps({**meta, "format": BUNDLE_FORMAT + 1}))
    with pytest.raises(PipelineError, match="bundle format"):
        read_meta(tmp_path)
    with pytest.raises(PipelineError, match="not an area bundle"):
        read_meta(tmp_path / "missing")


def test_bad_input_fails_with_one_line(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr("sys.argv", ["lidar-terrain", "build", str(tmp_path / "none.laz"), "--name", "x", "--out", str(tmp_path / "o")])
    with pytest.raises(SystemExit) as e:
        cli.main()
    assert e.value.code == 1
    assert capsys.readouterr().err.strip() == f"error: input not found: {tmp_path / 'none.laz'}"


def test_bbox_outside_the_tiles_is_refused(tile, tmp_path):
    with pytest.raises(PipelineError, match="does not overlap"):
        cli.run(["build", str(tile), "--name", "x", "--out", str(tmp_path / "o"), "--bbox", "0,0,10,10"])
