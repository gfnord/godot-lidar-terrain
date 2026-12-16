"""The `lidar-terrain` command (run from the Godot project's root):

  lidar-terrain build <laz files...> --name <area> [--out DIR] [--res 1.0] [--bbox minE,minN,maxE,maxN] ...
      LiDAR tiles -> area bundle (docs/bundle-format.md), by default in terrain/source/<area>/
  lidar-terrain horizon <bundle> [--dem-cache DIR] [--radius 60000] [--azimuths 512] [--inner 60]
      the land around the area out to --radius m into the bundle (horizon.bin, horizon_water.bin,
      horizon.json); DEM tiles cached in --dem-cache (default <bundle>/../dem)

Then build the Godot scene with godot/import_terrain.gd (and godot/import_horizon.gd).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from . import build as build_cmd
from .common import PipelineError


def parse(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(prog="lidar-terrain", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="command", required=True)
    b = sub.add_parser("build", help="LiDAR tiles -> area bundle", description=build_cmd.__doc__,
                       formatter_class=argparse.RawDescriptionHelpFormatter)
    build_cmd.add_arguments(b)
    h = sub.add_parser("horizon", help="the land around the area, out to --radius m")
    h.add_argument("bundle", type=Path, help="area bundle folder (meta.json, height.exr)")
    h.add_argument("--dem-cache", type=Path, default=None, help="downloaded DEM tiles, default <bundle>/../dem")
    h.add_argument("--radius", type=float, default=60000.0)
    h.add_argument("--azimuths", type=int, default=512)
    h.add_argument("--inner", type=float, default=60.0)
    a = p.parse_args(argv)
    if a.command == "build":
        build_cmd.check_arguments(a)
    return a


def run(argv: list[str]) -> int:
    a = parse(argv)
    if a.command == "build":
        return build_cmd.build(a)
    from .horizon import build_horizon  # rasterio: only needed here

    dem_dir = a.dem_cache if a.dem_cache is not None else a.bundle.resolve().parent / "dem"
    build_horizon(a.bundle, dem_dir, a.radius, a.azimuths, a.inner)
    return 0


def main() -> None:
    try:
        sys.exit(run(sys.argv[1:]))
    except PipelineError as e:
        print(f"error: {e}", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        print("error: interrupted", file=sys.stderr)
        sys.exit(130)
    except Exception as e:  # any unexpected failure still exits with one line
        print(f"error: {type(e).__name__}: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
