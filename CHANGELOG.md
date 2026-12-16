# Changelog

## Unreleased

- The Python half is a package (`python/`, `lidar-terrain` command): `lidar-terrain build` replaces
  `python/lidar_to_heightmap.py` and `lidar-terrain horizon` replaces `python/horizon.py`, with the same options
  and the same output.
- Tests on a synthetic tile (ground plane, cones, a dome, a flat roof), DEM tile naming and horizon blending; CI
  on Python 3.11 and 3.13.

## 0.1.0 (2026-12-16)

First public version: LiDAR tiles to an area bundle (format 1), the horizon from public DEMs, and the Godot
importers (Terrain3D 1.1 regions and instanced forest through a profile, horizon mesh, tree mesh helpers,
GeoRef).
