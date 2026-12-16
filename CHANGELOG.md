# Changelog

## 0.4.0 (2026-12-16)

- Tree colliders (`godot/tree_colliders.gd`, from West Kootenays Legends): streams static bodies for the trees
  around a target, finds trees near a point, fells one (body and Terrain3D instance) and draws crown cover for
  maps. The default profile's `add_nodes` now adds it as `TreeColliders` (physics layer 1, group `trees`;
  `collider_layer` and `group` change them). Profiles that override `add_nodes` without calling it get none.
- Godot import test (`ci/godot_import.sh`, `ci/check_import.gd`, CI job `godot`): the synthetic tile through
  `lidar-terrain build` and `godot/import_terrain.gd` in headless Godot 4.7.2 with Terrain3D 1.1.0, checking the
  ground against the tile's plane, every tree's instance (position, ground, height, species) and the tree
  colliders (one body per tree, felling).

## 0.3.0 (2026-12-16)

- `GeoRef` no longer needs the project setting `terrain/active_area`: game code picks the active area with
  `GeoRef.load_area(name)` (a game with several areas loads the one it needs before building the world). The
  setting still works and is loaded at startup when it is set; without it `GeoRef` starts with no area and no
  error. A failed `load_area` keeps the previous area.

## 0.2.0 (2026-12-16)

- The Python half is a package (`python/`, `lidar-terrain` command): `lidar-terrain build` replaces
  `python/lidar_to_heightmap.py` and `lidar-terrain horizon` replaces `python/horizon.py`, with the same options
  and the same output.
- Tests on a synthetic tile (ground plane, cones, a dome, a flat roof), DEM tile naming and horizon blending; CI
  on Python 3.11 and 3.13 (checked out with plain git: the repository is SHA-256).

## 0.1.0 (2026-12-16)

First public version: LiDAR tiles to an area bundle (format 1), the horizon from public DEMs, and the Godot
importers (Terrain3D 1.1 regions and instanced forest through a profile, horizon mesh, tree mesh helpers,
GeoRef).
