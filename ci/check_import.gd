extends SceneTree
## ci/godot_import.sh: checks the import of the synthetic tile (python/tests/synthetic.py) in Godot.
##   godot --headless --path <project> --script res://check_import.gd -- <area>
## The Terrain3D ground follows the tile's surveyed plane; GeoRef round-trips; every tree in the imported
## trees.json is one instance on the ground at its position, scaled to its LiDAR height; the tile's two cones
## and one dome come in as two conifers and one broadleaf (the roof is a structure: no instance); the default
## profile's TreeColliders streams one body per tree and cut_tree removes a tree's body and instance.

# Mirrors python/tests/synthetic.py.
const E0: float = 450000.0
const N0: float = 5460000.0
const WIDTH: float = 80.0
const HEIGHT: float = 60.0
const EXPECTED: Dictionary = {"conifer": 2, "broadleaf": 1}

const GROUND_TOLERANCE_M: float = 0.12
const POSITION_TOLERANCE_M: float = 0.05
const HEIGHT_TOLERANCE_M: float = 0.05

var _failures: int = 0


func _initialize() -> void:
	var args: PackedStringArray = OS.get_cmdline_user_args()
	if args.size() != 1:
		printerr("usage: ... --script res://check_import.gd -- <area>")
		quit(2)
		return
	_check(args[0])


func _check(area: String) -> void:
	var camera: Camera3D = Camera3D.new()  # Terrain3D's clipmap follows the active camera
	root.add_child(camera)
	var scene: PackedScene = load("res://terrain/%s/terrain.tscn" % area) as PackedScene
	_expect(scene != null, "terrain.tscn loads")
	if scene == null:
		quit(1)
		return
	var area_root: Node3D = scene.instantiate() as Node3D
	root.add_child(area_root)
	var terrain: Terrain3D = area_root.get_node("Terrain3D") as Terrain3D
	for i: int in 10:
		if terrain.data != null and terrain.data.get_region_count() > 0:
			break
		await process_frame
	_expect(terrain.data != null and terrain.data.get_region_count() > 0, "Terrain3D regions load")

	var geo: Node = (load("res://addons/lidar_terrain/godot/geo_ref.gd") as GDScript).new() as Node
	_expect(geo.load_area(area), "GeoRef loads the area")
	var back: Dictionary = geo.world_to_utm(geo.utm_to_world(E0 + 10.0, N0 + 20.0, 650.0))
	_expect(absf(float(back.easting) - E0 - 10.0) < 0.001 and absf(float(back.northing) - N0 - 20.0) < 0.001,
		"GeoRef round-trips a point")

	_check_ground(terrain, geo)
	_check_trees(terrain, geo, area)
	_check_colliders(area_root.get_node_or_null("TreeColliders"), terrain)
	geo.free()
	print("%s: %d failure(s)" % ["PASS" if _failures == 0 else "FAIL", _failures])
	quit(1 if _failures > 0 else 0)


## Inside the tile (5 m from its edges), every 5 m: the rendered ground vs the surveyed plane.
func _check_ground(terrain: Terrain3D, geo: Node) -> void:
	var worst: float = 0.0
	var e: float = E0 + 5.0
	while e <= E0 + WIDTH - 5.0:
		var n: float = N0 + 5.0
		while n <= N0 + HEIGHT - 5.0:
			var h: float = terrain.data.get_height(geo.utm_to_world(e, n, 0.0))
			worst = maxf(worst, absf(h - _plane(e, n)) if not is_nan(h) else INF)
			n += 5.0
		e += 5.0
	_expect(worst < GROUND_TOLERANCE_M, "ground within %.2f m of the surveyed plane (worst %.3f m)" % [GROUND_TOLERANCE_M, worst])


func _check_trees(terrain: Terrain3D, geo: Node, area: String) -> void:
	var doc: Variant = JSON.parse_string(FileAccess.get_file_as_string("res://terrain/%s/trees.json" % area))
	_expect(doc is Dictionary, "the imported trees.json reads")
	if not doc is Dictionary:
		return
	var species: Dictionary = {}  # mesh id -> species name
	var heights: Dictionary = {}  # mesh id -> LOD0 height (m)
	for i: int in terrain.assets.get_mesh_count():
		var asset: Terrain3DMeshAsset = terrain.assets.get_mesh_asset(i)
		species[i] = asset.name
		heights[i] = asset.get_mesh(0).get_aabb().size.y
	var instances: Array[Dictionary] = _instances(terrain)

	var trees: Array = (doc as Dictionary).trees
	var counts: Dictionary = {}
	var placed: int = 0
	for t: Dictionary in trees:
		if str(t.get("species", "")).is_empty():
			continue  # structures: no species, no instance
		placed += 1
		counts[t.type] = int(counts.get(t.type, 0)) + 1
		var pos: Vector3 = Vector3(float(t.world_x), float(t.ground_z), float(t.world_z))
		var found: Dictionary = {}
		for inst: Dictionary in instances:
			if (inst.xform as Transform3D).origin.distance_to(pos) < POSITION_TOLERANCE_M:
				found = inst
				break
		if not _expect(not found.is_empty(), "tree %s has an instance at its position" % t.id):
			continue
		var xform: Transform3D = found.xform
		_expect(species[found.mesh] == str(t.species), "tree %s is drawn as %s" % [t.id, t.species])
		var on_ground: float = absf(xform.origin.y - _plane(float(t.easting), float(t.northing)))
		_expect(on_ground < GROUND_TOLERANCE_M, "tree %s stands on the ground (%.3f m off)" % [t.id, on_ground])
		var drawn: float = float(heights[found.mesh]) * xform.basis.y.length()
		_expect(absf(drawn - float(t.height_m)) < HEIGHT_TOLERANCE_M,
			"tree %s is drawn %.2f m tall (LiDAR %.2f m)" % [t.id, drawn, float(t.height_m)])
	_expect(instances.size() == placed, "one instance per tree (%d instances, %d trees)" % [instances.size(), placed])
	_expect(counts == EXPECTED, "conifers and broadleaves %s (expected %s)" % [counts, EXPECTED])


func _check_colliders(colliders: Node, terrain: Terrain3D) -> void:
	if not _expect(colliders != null, "the default profile added TreeColliders"):
		return
	var trees: int = 0
	for n: int in EXPECTED.values():
		trees += n
	_expect(colliders.call("tree_count") == trees, "TreeColliders loaded %d trees" % trees)
	colliders.call("update_colliders", Vector3.ZERO)  # the whole tile is within ACTIVE_RADIUS of the centre
	_expect(colliders.call("active_count") == trees, "one collider body per tree (%d)" % colliders.call("active_count"))
	for body: Node in colliders.get_children():
		var sb: StaticBody3D = body as StaticBody3D
		var trunk: CylinderShape3D = (sb.get_child(0) as CollisionShape3D).shape as CylinderShape3D
		var tree: Array = colliders.call("get_trees_near", sb.position, 0.01)
		_expect(sb.collision_layer == 1 and sb.is_in_group(&"trees"), "collider at %s on layer 1, group trees" % sb.position)
		_expect(tree.size() == 1 and absf(trunk.height - float(tree[0].height_m)) < 0.01 and trunk.radius > 0.05,
			"collider at %s: trunk %.2f m tall, radius %.2f m" % [sb.position, trunk.height, trunk.radius])

	var near: Array = colliders.call("get_trees_near", Vector3.ZERO, 100.0)
	var target: Dictionary = near[0]
	var before: int = _instances(terrain).size()
	var cut: Dictionary = colliders.call("cut_tree", int(target.index))
	_expect(not cut.is_empty() and (cut.transform as Transform3D).origin.distance_to(target.position) < POSITION_TOLERANCE_M,
		"cut_tree returns the felled tree's instance")
	_expect(_instances(terrain).size() == before - 1, "cut_tree removes its rendered instance")
	_expect(colliders.call("active_count") == trees - 1, "cut_tree removes its collider")
	_expect(colliders.call("get_trees_near", target.position, 0.01).is_empty(), "a felled tree is no longer near")


## Every tree instance in the Terrain3D regions: [{mesh, xform (world)}] (stored region-local).
func _instances(terrain: Terrain3D) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	var region_m: float = terrain.region_size * terrain.vertex_spacing
	for region: Terrain3DRegion in terrain.data.get_regions_active():
		var offset: Vector3 = Vector3(region.location.x, 0.0, region.location.y) * region_m
		var by_mesh: Dictionary = region.instances
		for mesh_id: int in by_mesh:
			for cell: Vector2i in by_mesh[mesh_id]:
				for xform: Transform3D in by_mesh[mesh_id][cell][0]:
					out.append({"mesh": mesh_id, "xform": xform.translated(offset)})
	return out


func _plane(e: float, n: float) -> float:
	return 600.0 + 0.05 * (e - E0) + 0.02 * (n - N0)


func _expect(ok: bool, what: String) -> bool:
	print("%s %s" % ["ok  " if ok else "FAIL", what])
	if not ok:
		_failures += 1
	return ok
