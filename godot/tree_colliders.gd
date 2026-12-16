extends Node3D
## Streams StaticBody3D colliders for the LiDAR-detected trees around `target`. The default profile
## (terrain_profile.gd add_nodes) puts one, named TreeColliders, next to Terrain3D in the imported scene.
## Trees come from res://terrain/<area>/trees.json (conifer + broadleaf only; structures skipped), each
## known by its `species` (import_terrain.gd: the name of its Terrain3D mesh asset).
## Every UPDATE_INTERVAL s: trees within ACTIVE_RADIUS get a pooled body (trunk cylinder + crown
## capsule) on `collider_layer` and in `group`, bodies beyond RELEASE_RADIUS go back to the pool.
## Distances are horizontal (XZ).
## The trunk cylinder matches the rendered trunk: the instanced tree mesh (sibling Terrain3D's mesh
## asset named after the species; its trunk base on the origin, import_terrain.gd) is scaled in XZ
## by crown_radius*2 / model width, so its base radius (bark surface, lowest TRUNK_BAND of the height)
## scales the same way.
## Felled trees (cut_tree) lose collider and rendered instance and are skipped from then on.
## Game code also asks it for nearby trees (get_trees_near) and a crown-cover image for maps (canopy_image).

const TreeMesh: GDScript = preload("res://addons/lidar_terrain/godot/tree_mesh.gd")
const CELL_SIZE: float = 50.0
const ACTIVE_RADIUS: float = 200.0
const RELEASE_RADIUS: float = 250.0
const UPDATE_INTERVAL: float = 0.25
const FALLBACK_TRUNK_RADIUS: float = 0.3
const MIN_TRUNK_RADIUS: float = 0.1
## Height fraction of the model measured for the trunk base, and the radius percentile used (flare).
const TRUNK_BAND: float = 0.06
const TRUNK_PERCENTILE: float = 0.9
const CROWN_RADIUS_FACTOR: float = 0.8
const CROWN_BASE_FRACTION: float = 0.3

## The imported area (res://terrain/<area>/; the profile sets it); empty: the GeoRef autoload's active area.
@export var area: String = ""
## Physics layers of the tree bodies (they mask nothing) and the group they join.
@export_flags_3d_physics var collider_layer: int = 1
@export var group: StringName = &"trees"
## Node whose position drives collider streaming (the player). Set by game code.
var target: Node3D = null

var _pos: PackedVector3Array = PackedVector3Array()  # (world_x, ground_z, world_z)
var _height: PackedFloat32Array = PackedFloat32Array()
var _crown: PackedFloat32Array = PackedFloat32Array()
var _trunk: PackedFloat32Array = PackedFloat32Array()
var _trunk_per_crown: Dictionary = {}  # type -> rendered trunk radius per metre of crown radius
var _ids: PackedInt32Array = PackedInt32Array()
var _types: PackedStringArray = PackedStringArray()
var _cells: Dictionary = {}  # Vector2i -> Array[int] (tree indices)
var _active: Dictionary = {}  # tree index -> StaticBody3D
var _pool: Array[StaticBody3D] = []
var _elapsed: float = 0.0
var _cut: PackedByteArray = PackedByteArray()  # 1 = felled (cut_tree)
var _terrain: Terrain3D = null


func _ready() -> void:
	if area.is_empty():
		var geo: Node = get_node_or_null("/root/GeoRef")  # optional autoload (geo_ref.gd)
		if geo != null:
			area = str(geo.get("area"))
	_terrain = get_node_or_null("../Terrain3D") as Terrain3D
	_measure_trunks(_terrain)
	_load_trees("res://terrain/%s/trees.json" % area)


func _exit_tree() -> void:
	for body: StaticBody3D in _pool:
		body.free()
	_pool.clear()


func _physics_process(delta: float) -> void:
	_elapsed += delta
	if _elapsed < UPDATE_INTERVAL or target == null:
		return
	_elapsed = 0.0
	update_colliders(target.global_position)


## Number of trees loaded (conifer + broadleaf).
func tree_count() -> int:
	return _pos.size()


## Number of live collider bodies.
func active_count() -> int:
	return _active.size()


## Crown cover for maps: L8 image over `bounds` (world XZ rect, image row 0 at bounds.position.y)
## at `px_m` metres per pixel; 255 where a standing tree's crown disc (crown_radius_m) covers the pixel centre.
func canopy_image(bounds: Rect2, px_m: float) -> Image:
	var w: int = ceili(bounds.size.x / px_m)
	var h: int = ceili(bounds.size.y / px_m)
	var buf: PackedByteArray = PackedByteArray()
	buf.resize(w * h)
	for i: int in _pos.size():
		if _cut[i] == 1:
			continue
		var cx: float = (_pos[i].x - bounds.position.x) / px_m
		var cz: float = (_pos[i].z - bounds.position.y) / px_m
		var r: float = maxf(_crown[i], px_m * 0.5) / px_m
		for y: int in range(maxi(0, floori(cz - r)), mini(h, ceili(cz + r))):
			var dy: float = y + 0.5 - cz
			var span_sq: float = r * r - dy * dy
			if span_sq < 0.0:
				continue
			var dx: float = sqrt(span_sq)
			var row: int = y * w
			for x: int in range(maxi(0, ceili(cx - dx - 0.5)), mini(w, floori(cx + dx - 0.5) + 1)):
				buf[row + x] = 255
	return Image.create_from_data(w, h, false, Image.FORMAT_L8, buf)


## Standing (not cut) trees whose base lies within `radius` m (horizontal) of `pos`. Each entry:
## {index, id, type (its species), position: Vector3 (base, world), height_m, crown_radius_m, trunk_radius_m,
## distance}.
func get_trees_near(pos: Vector3, radius: float) -> Array:
	var out: Array = []
	for i: int in _indices_near(pos, radius):
		var p: Vector3 = _pos[i]
		out.append({
			"index": i,
			"id": _ids[i],
			"type": _types[i],
			"position": p,
			"height_m": _height[i],
			"crown_radius_m": _crown[i],
			"trunk_radius_m": _trunk[i],
			"distance": Vector2(p.x - pos.x, p.z - pos.z).length(),
		})
	return out


## Fells tree `index`: its collider and its rendered Terrain3D instance go away and it no longer shows
## up in get_trees_near or collider streaming. Returns {transform (world, as instanced), mesh_id, type,
## height_m, crown_radius_m, trunk_radius_m}, or {} if it was already cut or has no instance.
func cut_tree(index: int) -> Dictionary:
	if index < 0 or index >= _pos.size() or _cut[index] == 1:
		return {}
	_cut[index] = 1
	if _active.has(index):
		var body: StaticBody3D = _active[index]
		_active.erase(index)
		remove_child(body)
		_pool.append(body)
	var mesh_id: int = _mesh_id(_types[index])
	var xform: Variant = _remove_instance(mesh_id, _pos[index])
	if mesh_id < 0 or xform == null:
		push_warning("TreeColliders: tree %d has no rendered instance to remove" % _ids[index])
		return {}
	return {
		"transform": xform,
		"mesh_id": mesh_id,
		"type": _types[index],
		"height_m": _height[index],
		"crown_radius_m": _crown[index],
		"trunk_radius_m": _trunk[index],
	}


func _mesh_id(type: String) -> int:
	for id: int in _terrain.assets.get_mesh_count():
		if _terrain.assets.get_mesh_asset(id).name == type:
			return id
	return -1


## Removes the instance of mesh `mesh_id` standing at `pos` (XZ) from its Terrain3D region and rebuilds
## that region's multimesh. Region instance origins are region-local (world minus the region corner).
## Returns the instance's world transform, or null if none is there.
func _remove_instance(mesh_id: int, pos: Vector3) -> Variant:
	var region: Terrain3DRegion = _terrain.data.get_regionp(pos)
	if region == null or mesh_id < 0:
		return null
	var corner: Vector3 = Vector3(region.location.x, 0.0, region.location.y) * _terrain.region_size * _terrain.vertex_spacing
	var instances: Dictionary = region.instances
	var cells: Dictionary = instances.get(mesh_id, {})
	for cell: Vector2i in cells:
		var entry: Array = cells[cell]
		var xforms: Array = entry[0]
		for i: int in xforms.size():
			var x: Transform3D = xforms[i]
			if absf(x.origin.x + corner.x - pos.x) < 0.05 and absf(x.origin.z + corner.z - pos.z) < 0.05:
				xforms.remove_at(i)
				var colors: PackedColorArray = entry[1]
				if i < colors.size():
					colors.remove_at(i)
					entry[1] = colors
				entry[2] = true  # modified
				_terrain.instancer.update_mmis(mesh_id, region.location, true)
				return Transform3D(x.basis, x.origin + corner)
	return null


func update_colliders(center: Vector3) -> void:
	var release_sq: float = RELEASE_RADIUS * RELEASE_RADIUS
	for i: int in _active.keys():
		var p: Vector3 = _pos[i]
		if Vector2(p.x - center.x, p.z - center.z).length_squared() > release_sq:
			var body: StaticBody3D = _active[i]
			_active.erase(i)
			remove_child(body)
			_pool.append(body)
	for i: int in _indices_near(center, ACTIVE_RADIUS):
		if not _active.has(i):
			_active[i] = _spawn(i)


func _indices_near(pos: Vector3, radius: float) -> PackedInt32Array:
	var out: PackedInt32Array = PackedInt32Array()
	var r_sq: float = radius * radius
	var c0: Vector2i = _cell_of(pos.x - radius, pos.z - radius)
	var c1: Vector2i = _cell_of(pos.x + radius, pos.z + radius)
	for cx: int in range(c0.x, c1.x + 1):
		for cz: int in range(c0.y, c1.y + 1):
			var bucket: Variant = _cells.get(Vector2i(cx, cz))
			if bucket == null:
				continue
			for i: int in bucket as Array:
				if _cut[i] == 1:
					continue
				var p: Vector3 = _pos[i]
				if Vector2(p.x - pos.x, p.z - pos.z).length_squared() <= r_sq:
					out.append(i)
	return out


func _cell_of(x: float, z: float) -> Vector2i:
	return Vector2i(floori(x / CELL_SIZE), floori(z / CELL_SIZE))


func _spawn(i: int) -> StaticBody3D:
	var body: StaticBody3D = _pool.pop_back() if not _pool.is_empty() else _new_body()
	var h: float = _height[i]
	var trunk_shape: CylinderShape3D = (body.get_child(0) as CollisionShape3D).shape as CylinderShape3D
	trunk_shape.radius = _trunk[i]
	trunk_shape.height = h
	(body.get_child(0) as CollisionShape3D).position = Vector3(0.0, h * 0.5, 0.0)
	var span: float = h * (1.0 - CROWN_BASE_FRACTION)
	var crown_shape: CapsuleShape3D = (body.get_child(1) as CollisionShape3D).shape as CapsuleShape3D
	crown_shape.radius = minf(_crown[i] * CROWN_RADIUS_FACTOR, span * 0.5)
	crown_shape.height = span
	(body.get_child(1) as CollisionShape3D).position = Vector3(0.0, h * CROWN_BASE_FRACTION + span * 0.5, 0.0)
	body.position = _pos[i]
	add_child(body)
	return body


func _new_body() -> StaticBody3D:
	var body: StaticBody3D = StaticBody3D.new()
	body.name = "TreeCollider"
	body.collision_layer = collider_layer
	body.collision_mask = 0
	body.add_to_group(group)
	var trunk: CollisionShape3D = CollisionShape3D.new()
	trunk.shape = CylinderShape3D.new()
	body.add_child(trunk)
	var crown: CollisionShape3D = CollisionShape3D.new()
	crown.shape = CapsuleShape3D.new()
	body.add_child(crown)
	return body


## Trunk-base radius of each tree model relative to its scaled width (see header).
func _measure_trunks(terrain: Terrain3D) -> void:
	if terrain == null or terrain.assets == null:
		push_warning("TreeColliders: no sibling Terrain3D; trunks use %.2f m" % FALLBACK_TRUNK_RADIUS)
		return
	for id: int in terrain.assets.get_mesh_count():
		var asset: Terrain3DMeshAsset = terrain.assets.get_mesh_asset(id)
		var mesh: Mesh = asset.get_mesh(0)
		if mesh == null:
			continue
		var aabb: AABB = mesh.get_aabb()
		var radii: PackedFloat32Array = PackedFloat32Array()
		for s: int in mesh.get_surface_count():
			if TreeMesh.is_foliage(mesh.surface_get_material(s)):
				continue  # leaf cards, crown
			for v: Vector3 in mesh.surface_get_arrays(s)[Mesh.ARRAY_VERTEX]:
				if v.y - aabb.position.y < aabb.size.y * TRUNK_BAND:
					radii.append(Vector2(v.x, v.z).length())
		if radii.is_empty():
			continue
		radii.sort()
		var model_trunk: float = radii[mini(radii.size() - 1, int(radii.size() * TRUNK_PERCENTILE))]
		var model_width: float = (aabb.size.x + aabb.size.z) * 0.5
		_trunk_per_crown[asset.name] = model_trunk * 2.0 / model_width


func _load_trees(path: String) -> void:
	var text: String = FileAccess.get_file_as_string(path)
	if text.is_empty():
		push_error("TreeColliders: cannot read %s" % path)
		return
	var parsed: Variant = JSON.parse_string(text)
	if not parsed is Dictionary or not (parsed as Dictionary).has("trees"):
		push_error("TreeColliders: %s has no 'trees' array" % path)
		return
	for t: Dictionary in (parsed as Dictionary)["trees"]:
		var lidar_type: String = t["type"]
		if lidar_type != "conifer" and lidar_type != "broadleaf":
			continue
		var kind: String = t.get("species", lidar_type)
		var i: int = _pos.size()
		var p: Vector3 = Vector3(float(t["world_x"]), float(t["ground_z"]), float(t["world_z"]))
		_pos.append(p)
		_height.append(float(t["height_m"]))
		var crown_r: float = float(t["crown_radius_m"])
		_crown.append(crown_r)
		_trunk.append(maxf(MIN_TRUNK_RADIUS, crown_r * float(_trunk_per_crown[kind])) if _trunk_per_crown.has(kind) else FALLBACK_TRUNK_RADIUS)
		_ids.append(int(t["id"]))
		_types.append(kind)
		_cut.append(0)
		var key: Vector2i = _cell_of(p.x, p.z)
		if not _cells.has(key):
			_cells[key] = []
		(_cells[key] as Array).append(i)
