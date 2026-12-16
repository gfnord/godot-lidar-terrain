extends RefCounted
## Terrain profile: what import_terrain.gd needs from the project using it. Extend this script, override what
## you need and pass your script with `--profile res://...`; without one this default is used: two
## procedural trees (a conifer cone, a broadleaf ball), Terrain3D's own material with plain GROUND_COLOR
## ground, tree colliders (tree_colliders.gd).
##
## species()       name -> spec of every tree species, in mesh-asset order (one Terrain3D mesh asset each,
##                 named after it). A spec holds:
##                   model        glTF/scene path whose meshes are baked into one tree, or
##                   mesh         a Mesh (model space, base on the origin)
##                   node         (model only) the one mesh node to use, for a model holding several trees
##                   bare         (default false) leave the foliage (transparent surfaces) out
##                   bark_tint, leaf_tint   (default white) multiply the wood / foliage albedo
##                   trunk_slim, branch_slim (default 1) make trunk / branches that many times as thick
##                                (the instances are widened to the LiDAR crown, so a wide-crowned model
##                                gets a thick trunk)
##                   far_color, profile     the far LOD: a lathe of (height fraction, radius fraction)
##                                points in that colour (defaults: FAR_COLOR, FAR_PROFILE)
##                 Other keys are ignored (keep your own species data in the same table).
## pick_species()  the species of one tree of trees.json (its `type` is conifer / broadleaf / structure) or
##                 &"" to leave it out; `elevation` = its ground height in the area (0 = the conifers' 5th
##                 percentile, 1 = their 95th), `rng` seeded from the tree's id (draws are repeatable).
## setup_material()  after the importer's generic setup (no world background, a placeholder texture asset so
##                 Terrain3D doesn't show its checkered debug view): your shader override, its parameters.
## add_nodes()     extra nodes under the saved scene's root, next to Terrain3D (set their owner to
##                 `scene_root` so they are saved); trees.json is already in the output folder. The default
##                 adds TreeColliders (tree_colliders.gd, physics layer 1, group "trees"); call it from yours
##                 (super(...)) and set its collider_layer / group, or leave it out.

const TreeCollidersScript: GDScript = preload("res://addons/lidar_terrain/godot/tree_colliders.gd")

const FAR_COLOR: Color = Color(0.12, 0.22, 0.11)
const GROUND_COLOR: Color = Color(0.34, 0.33, 0.24)
const FAR_PROFILE: Array = [Vector2(0.12, 0.0), Vector2(0.12, 1.0), Vector2(0.55, 0.6), Vector2(1.0, 0.0)]

var _default_species: Dictionary = {}


func species() -> Dictionary:
	if _default_species.is_empty():
		_default_species = {
			&"conifer": {"mesh": _tree(10.0, 0.25, 2.0, true, Color(0.16, 0.3, 0.14))},
			&"broadleaf": {"mesh": _tree(8.5, 0.2, 2.5, false, Color(0.32, 0.45, 0.16)),
				"far_color": Color(0.28, 0.4, 0.15),
				"profile": [Vector2(0.3, 0.0), Vector2(0.35, 0.7), Vector2(0.6, 1.0), Vector2(0.85, 0.75), Vector2(1.0, 0.0)]},
		}
	return _default_species


func pick_species(tree: Dictionary, _elevation: float, _rng: RandomNumberGenerator) -> StringName:
	var type: String = str(tree.type)
	return StringName(type) if type == "conifer" or type == "broadleaf" else &""


func setup_material(terrain: Terrain3D, _meta: Dictionary) -> void:
	terrain.assets.get_texture_asset(0).albedo_color = GROUND_COLOR


## TreeColliders for the area's trees (it reads res://terrain/<area>/trees.json when it enters the tree).
func add_nodes(scene_root: Node3D, _terrain: Terrain3D, area: String) -> void:
	var colliders: Node3D = Node3D.new()
	colliders.name = "TreeColliders"
	colliders.set_script(TreeCollidersScript)
	colliders.set("area", area)
	scene_root.add_child(colliders)
	colliders.owner = scene_root


## A simple tree `height` m tall: a brown trunk of `trunk_r` and a crown of `crown_r` in `leaf` (a cone from
## a fifth of the height for a conifer, else a ball at the top). The crown is alpha-scissored, so it counts
## as foliage (tree_mesh.gd is_foliage).
static func _tree(height: float, trunk_r: float, crown_r: float, conifer: bool, leaf: Color) -> ArrayMesh:
	var bark: StandardMaterial3D = StandardMaterial3D.new()
	bark.albedo_color = Color(0.36, 0.25, 0.17)
	var crown_mat: StandardMaterial3D = StandardMaterial3D.new()
	crown_mat.albedo_color = leaf
	crown_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA_SCISSOR
	var mesh: ArrayMesh = ArrayMesh.new()
	var trunk: CylinderMesh = CylinderMesh.new()
	trunk.top_radius = trunk_r * 0.6
	trunk.bottom_radius = trunk_r
	trunk.height = height * (0.6 if conifer else 0.75)
	trunk.radial_segments = 8
	_add_part(mesh, trunk, Vector3.UP * trunk.height * 0.5, bark)
	if conifer:
		var cone: CylinderMesh = CylinderMesh.new()
		cone.top_radius = 0.0
		cone.bottom_radius = crown_r
		cone.height = height * 0.8
		cone.radial_segments = 10
		_add_part(mesh, cone, Vector3.UP * (height - cone.height * 0.5), crown_mat)
	else:
		var ball: SphereMesh = SphereMesh.new()
		ball.radius = crown_r
		ball.height = crown_r * 2.0
		ball.radial_segments = 10
		ball.rings = 6
		_add_part(mesh, ball, Vector3.UP * (height - crown_r), crown_mat)
	return mesh


static func _add_part(mesh: ArrayMesh, part: PrimitiveMesh, offset: Vector3, mat: Material) -> void:
	var arrays: Array = part.surface_get_arrays(0)
	var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
	for i: int in verts.size():
		verts[i] += offset
	arrays[Mesh.ARRAY_VERTEX] = verts
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	mesh.surface_set_material(mesh.get_surface_count() - 1, mat)
