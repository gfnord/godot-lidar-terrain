# godot-lidar-terrain

Real terrain and forests for Godot 4 from airborne LiDAR. It turns LAS/LAZ point-cloud tiles into a
[Terrain3D](https://github.com/TokisanGames/Terrain3D) scene where the ground is the surveyed ground and every
tree stands where a real one stands, at its real height and crown size. Optionally it adds the real land
around the area out to 60 km as a horizon mesh.

Made for [West Kootenays Legends](https://westkootenaylegends.xzmade.ca), a game set on a real hillside in
British Columbia.

## Example: a hillside at Castlegar, BC

A 1.83 × 1.41 km area (631–1093 m) above the Columbia River, from one 2018 LidarBC tile at 1 m: 33,258 trees
found (28,323 conifers, 4,935 broadleaves) and 8 roofs set apart as structures.

<table>
<tr>
<td width="50%"><img src="docs/images/hillshade.jpg" alt="Hillshade of the LiDAR ground model"></td>
<td width="50%"><img src="docs/images/crowns.jpg" alt="Tree crowns outlined over the hillshade"></td>
</tr>
<tr>
<td>The ground model (DTM) as a hillshade: roads, creek gullies and rock outcrops under the forest.</td>
<td>Every tree crown found in the canopy: green conifers, yellow broadleaves.</td>
</tr>
<tr>
<td><img src="docs/images/default_profile.jpg" alt="The area in Godot with the default profile"></td>
<td><img src="docs/images/game_profile.jpg" alt="The area in West Kootenays Legends"></td>
</tr>
<tr>
<td>Imported into Godot with the default profile: each tree at its LiDAR position, height and crown size.</td>
<td>The same trees with a game's own profile (species models, ground shader), in West Kootenays Legends.</td>
</tr>
</table>

![200 m review close-up: canopy height with tree tops, and crown outlines](docs/images/qa_zoom.jpg)

One of the review images `build` writes (`qa/zoom_dense.png`): the densest 200 × 200 m of forest, with the
canopy height model and its tree tops on the left and the crowns over the hillshade on the right. Check these
before importing, and re-run with other settings if trees are missed or merged.

## How it works

1. **`lidar-terrain build`** (the Python package in `python/`) reads the tiles once and writes an **area bundle**
   ([docs/bundle-format.md](docs/bundle-format.md)): a ground model (DTM), surface and canopy-height models, and
   the trees found in the canopy (local maxima, watershed crowns, conifer / broadleaf from the crown's shape,
   flat roofs set apart as structures), plus review images.
2. **`godot/import_terrain.gd`** builds the Godot scene from the bundle: Terrain3D regions from the DTM and
   one instanced mesh per tree species, each tree scaled to its LiDAR height and crown.
3. **`lidar-terrain horizon`** + **`godot/import_horizon.gd`** (optional) build the land around the area from
   public elevation data, blended onto the LiDAR ground at the edges.

Everything project-specific (which species, their models, the ground material, extra nodes such as tree
colliders) comes from a **profile** script you pass to the importer; without one you get two simple
procedural tree types on plain ground.

## Requirements

- Godot 4.7 with Terrain3D 1.1.x
- [uv](https://docs.astral.sh/uv/) (Python 3.11+; the scripts declare their own dependencies)
- LiDAR tiles in a projected CRS in metres, with ground points classified (class 2)

## Install

Copy this folder to `res://addons/lidar_terrain/` (no editor plugin to enable). To work with real-world
coordinates in game code, add `godot/geo_ref.gd` as an autoload named `GeoRef` and set the project setting
`terrain/active_area` to your area's name, or, with several areas, call `GeoRef.load_area("<area>")` before
building the world for one.

## Workflow

Run from the Godot project's root (`uv run --project addons/lidar_terrain/python` sets up the package and its
dependencies on first use; or install it once with `uv tool install ./addons/lidar_terrain/python` and call
`lidar-terrain` directly):

```sh
# 1. Tiles -> bundle (terrain/source/<area>/ by default; --res 2.0 for areas over ~4 km a side)
uv run --project addons/lidar_terrain/python lidar-terrain build tiles/*.laz --name my_area

# 2. Review terrain/source/my_area/hillshade.png and qa/*.png; re-run with other settings if needed
#    (the point cache makes re-runs fast)

# 3. Bundle -> Godot scene (res://terrain/my_area/terrain.tscn)
godot --headless --path . --script res://addons/lidar_terrain/godot/import_terrain.gd -- \
  res://terrain/source/my_area res://terrain/my_area [--profile res://my_profile.gd]

# 4. Optional horizon. Elevation: BC TRIM for NTS map 82 (49–50° N, 120–112° W: the West and East Kootenays,
#    Okanagan, Boundary), USGS 3DEP anywhere south of 49° N; rivers and lakes from ESA WorldCover (worldwide).
#    Areas elsewhere get no elevation data yet.
uv run --project addons/lidar_terrain/python lidar-terrain horizon terrain/source/my_area
godot --headless --path . --script res://addons/lidar_terrain/godot/import_horizon.gd -- \
  res://terrain/source/my_area res://terrain/my_area
```

Then instance `res://terrain/my_area/terrain.tscn` and set the Terrain3D node's clipmap target (or let it find
the active camera). Query ground height with `terrain.data.get_surface_height(pos)`.

### Tuning tree detection

| Setting | Default | Effect |
|---|---|---|
| `--min-tree-height` | 3 m | Ignore canopy below this |
| `--window-a`, `--window-b` | 0.5, 0.08 | Tree-top search radius `a + b × height` (m): larger merges neighbours, smaller splits crowns |
| `--crown-min-height` | 2 m | Canopy counted into crowns |
| `--conifer-min-ratio` | 3.0 | Height / crown radius at or above this → conifer |
| `--structure-*` | | When a flat, single-return segment counts as a roof |

The QA images show tree tops and crown outlines in green (conifer), yellow (broadleaf) and red (structure).

## Profiles

Extend `godot/terrain_profile.gd`; its header documents the four methods (`species`, `pick_species`,
`setup_material`, `add_nodes`) and the species keys. A minimal one:

```gdscript
extends "res://addons/lidar_terrain/godot/terrain_profile.gd"

func species() -> Dictionary:
	return {
		&"pine": {"model": "res://models/pine.glb", "leaf_tint": Color(0.9, 1.0, 0.85)},
		&"birch": {"model": "res://models/birch.glb", "trunk_slim": 0.5},
	}

func pick_species(tree: Dictionary, _elevation: float, _rng: RandomNumberGenerator) -> StringName:
	match tree.type:
		"conifer": return &"pine"
		"broadleaf": return &"birch"
	return &""
```

`godot/tree_mesh.gd` has the mesh helpers the importer uses (foliage vs wood, trunk sections, slimming); game
code can use them too.

## Tree colliders

The default `add_nodes` puts a `TreeColliders` node (`godot/tree_colliders.gd`) next to Terrain3D in the
imported scene. Set its `target` to the player and it streams a pooled static body (trunk cylinder sized from the
rendered trunk, crown capsule) for every tree within 200 m, on `collider_layer` (default 1) and in `group`
(default `trees`). Game code can also ask it for nearby trees (`get_trees_near(pos, radius)`: position, height,
crown and trunk radius, species), fell one (`cut_tree(index)` removes its body and its Terrain3D instance, in
memory, and returns the instance's transform) and draw crown cover for maps (`canopy_image(bounds, px_m)`).
To change the layer or group, call it from your profile and set them:

```gdscript
func add_nodes(scene_root: Node3D, terrain: Terrain3D, area: String) -> void:
	super(scene_root, terrain, area)
	scene_root.get_node("TreeColliders").set("collider_layer", 2)
```

## Development

```sh
cd python && uv run pytest
GODOT=<godot 4.7 binary> TERRAIN3D=<an addons/terrain_3d folder> ci/godot_import.sh
```

The Python tests build a bundle from a small synthetic tile (`tests/synthetic.py`: a ground plane, two cones, a
dome, a flat roof) and check what is found there. `ci/godot_import.sh` takes the same tile through
`lidar-terrain build` and `godot/import_terrain.gd` (default profile) in a throwaway Godot project and checks the
result with `ci/check_import.gd`: the ground follows the tile's plane, and each tree is one instance at its
position, on the ground, at its LiDAR height. CI runs the Python tests on Python 3.11 and 3.13 and the Godot test
with Godot 4.7.2 and Terrain3D 1.1.0.

## Data licences

The outputs are derived from the data you feed in; credit it. The horizon uses GeoBC's TRIM DEM (Open
Government Licence – British Columbia), USGS 3DEP (public domain) and ESA WorldCover 2021 (CC BY 4.0: "© ESA
WorldCover project 2021 / Contains modified Copernicus Sentinel data (2021) processed by ESA WorldCover
consortium").

The example images above are derived from LidarBC data, Province of British Columbia (Open Government Licence –
British Columbia); the in-game picture is from West Kootenays Legends (its own CC0 and CC-BY models, credited in
the game).

## License

Apache-2.0 ([LICENSE](LICENSE)).
