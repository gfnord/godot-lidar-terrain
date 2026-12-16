extends SceneTree
## Builds a playable Terrain3D area from an area bundle (python/lidar_to_heightmap.py, docs/bundle-format.md).
## Run: godot --headless --path . --script res://addons/lidar_terrain/godot/import_terrain.gd --
##        <bundle> <out> [--profile <res://your_profile.gd>]
## e.g. -- res://terrain/source/my_area res://terrain/my_area --profile res://world/terrain_profile.gd
##
## Reads  <bundle>/{height.exr, meta.json, trees.json}.
## Writes <out>/
##   data/terrain3d*.res      Terrain3D regions (heights + tree instances)
##   terrain.tscn             Node3D root -> Terrain3D (+ the profile's add_nodes())
##   terrain_material.tres    Terrain3D material (the profile's setup_material())
##   terrain_assets.tres      one Terrain3DMeshAsset per tree species (the profile's species()), named after it
##   meshes/tree_<species>_lods.scn  LOD0 = the species' model (or its `node`) or mesh baked to one mesh (a
##                            bare species without its foliage; bark/leaf tints, branch_slim and trunk_slim
##                            applied, trunk base moved onto the origin: the tree's LiDAR position), LOD1 =
##                            simplified, LOD2 = procedural far mesh. Instances are scaled from LOD0's size.
##   meta.json                copy (geo_ref.gd reads it)
##   trees.json               the bundle's trees.json plus each tree's `species` (the profile's
##                            pick_species(), seeded by the tree id; trees without one are left out)
## World: area centre at (0, y, 0), +X east, -Z north, Y = real elevation (m), 1 unit = 1 m.
## The profile (terrain_profile.gd, the default when --profile is left out) supplies everything
## project-specific: tree species, terrain material, extra scene nodes.

const TreeMesh: GDScript = preload("tree_mesh.gd")
const TerrainProfile: GDScript = preload("terrain_profile.gd")
const BUNDLE_FORMAT: int = 1  # docs/bundle-format.md: the meta.json "format" this reads
const REGION_SIZES: Array[int] = [256, 512, 1024, 2048]
## LOD0 = full model within NEAR_RANGE m, LOD1 = simplified model within MID_RANGE m, LOD2 = procedural
## low-poly mesh out to FAR_RANGE m (whole area). The mid LOD keeps <= MID_INDEX_RATIO of each opaque
## surface's indices; alpha-tested leaf-card surfaces stay intact (decimating them strips the crowns and
## leaves bare trunk tips sticking out).
const NEAR_RANGE: float = 60.0
const MID_RANGE: float = 200.0
const FAR_RANGE: float = 3000.0
const MID_INDEX_RATIO: float = 0.25
const FAR_SEGMENTS: int = 8
## Elevation range used for species: these percentiles of the conifers' ground heights map to 0 .. 1.
const ELEVATION_LOW_PCT: float = 0.05
const ELEVATION_HIGH_PCT: float = 0.95

var _failed: bool = false
var _profile: RefCounted = null  # terrain_profile.gd or a script extending it


func _initialize() -> void:
	var args: PackedStringArray = OS.get_cmdline_user_args()
	var profile_path: String = (get_script() as Script).resource_path.get_base_dir().path_join("terrain_profile.gd")
	var at: int = args.find("--profile")
	if at >= 0 and at + 1 < args.size():
		profile_path = args[at + 1]
		args.remove_at(at + 1)
		args.remove_at(at)
	if args.size() != 2:
		_fail("usage: godot --headless --path . --script res://addons/lidar_terrain/godot/import_terrain.gd -- <bundle> <out> [--profile <res://profile.gd>]")
		quit(1)
		return
	var script: Script = load(profile_path) as Script
	if script == null:
		_fail("cannot load the profile %s" % profile_path)
		quit(1)
		return
	_profile = script.new() as RefCounted
	_run(args[0], args[1])


func _run(src: String, out: String) -> void:
	await _import(src, out)
	quit(1 if _failed else 0)


func _fail(msg: String) -> void:
	printerr("import_terrain: ERROR: ", msg)
	_failed = true


func _import(src: String, out: String) -> void:
	var meta: Dictionary = _read_json(src.path_join("meta.json"))
	var trees_doc: Dictionary = _read_json(src.path_join("trees.json"))
	if meta.is_empty() or trees_doc.is_empty():
		return
	if int(meta.get("format", 0)) != BUNDLE_FORMAT:
		_fail("%s/meta.json: bundle format %s, expected %d (run lidar_to_heightmap.py again)" % [src, meta.get("format", "none"), BUNDLE_FORMAT])
		return
	var area: String = str(meta["area"])
	var height: Image = Image.load_from_file(ProjectSettings.globalize_path(src.path_join("height.exr")))
	if height == null or height.is_empty():
		_fail("cannot load %s/height.exr" % src)
		return
	if height.get_format() != Image.FORMAT_RF:
		height.convert(Image.FORMAT_RF)
	var res: float = float(meta["resolution_m"])
	var w: int = int(meta["width_px"])
	var h: int = int(meta["height_px"])
	if height.get_width() != w or height.get_height() != h:
		_fail("height.exr is %dx%d but meta.json says %dx%d" % [height.get_width(), height.get_height(), w, h])
		return
	if w % 2 == 0 or h % 2 == 0:
		_fail("raster must have odd width/height (run lidar_to_heightmap.py again)")
		return

	# Pixel (c, r) centre sits at world ((c - (w-1)/2) * res, (r - (h-1)/2) * res): exact vertices.
	var start_vtx: Vector2i = Vector2i(-(w - 1) / 2, -(h - 1) / 2)
	var region_size: int = _pick_region_size(start_vtx, Vector2i(w, h))
	if region_size == 0:
		_fail("area of %dx%d px does not fit Terrain3D's 32x32 region map; use a coarser --res" % [w, h])
		return

	var scene_root: Node3D = Node3D.new()
	scene_root.name = "Terrain_%s" % area
	root.add_child(scene_root)
	var terrain: Terrain3D = Terrain3D.new()
	terrain.name = "Terrain3D"
	terrain.free_editor_textures = false
	terrain.clipmap_target = scene_root  # headless has no camera; cleared before saving
	scene_root.add_child(terrain)
	terrain.owner = scene_root
	if terrain.data == null:
		await process_frame  # Terrain3D finishes initialising after entering the world
	if terrain.data == null:
		_fail("Terrain3D did not initialise (data is null)")
		return
	terrain.region_size = region_size as Terrain3D.RegionSize
	terrain.vertex_spacing = res
	terrain.collision_mode = Terrain3DCollision.DYNAMIC_GAME
	terrain.collision_radius = 128
	if not _make_dir(out.path_join("meshes")):
		return
	_setup_material(terrain, meta, out)

	var origin: Vector3 = Vector3(start_vtx.x * res, 0.0, start_vtx.y * res)
	var images: Array[Image] = [height, null, null]
	terrain.data.import_images(images, origin, 0.0, 1.0)
	var hr: Vector2 = terrain.data.get_height_range()
	print("terrain: %d x %d px @ %.2f m, region_size %d, %d regions" % [w, h, res, region_size, terrain.data.get_region_count()])
	print("terrain extents (world m): X %.1f .. %.1f, Z %.1f .. %.1f, size %.1f x %.1f m" % [
		origin.x, origin.x + (w - 1) * res, origin.z, origin.z + (h - 1) * res, (w - 1) * res, (h - 1) * res])
	print("terrain height range (m): %.2f .. %.2f (meta: %.2f .. %.2f)" % [hr.x, hr.y, float(meta["min_elevation"]), float(meta["max_elevation"])])

	var table: Dictionary = _profile.call("species")
	var species: Array = table.keys()
	var sizes: Dictionary = {}  # species -> its LOD0 mesh size
	for i: int in species.size():
		var sp: StringName = species[i]
		var cfg: Dictionary = table[sp]
		var lods_path: String = out.path_join("meshes/tree_%s_lods.scn" % sp)
		var size: Vector3 = _build_lod_scene(sp, cfg, lods_path)
		if size == Vector3.ZERO:
			return
		sizes[sp] = size
		var asset: Terrain3DMeshAsset = Terrain3DMeshAsset.new()
		asset.name = str(sp)
		asset.set_scene_file(load(lods_path) as PackedScene)
		# set_scene_file resets offsets and LOD ranges, so configure afterwards.
		asset.height_offset = 0.0
		asset.last_lod = 2
		asset.last_shadow_lod = 1
		asset.shadow_impostor = 0
		asset.lod0_range = NEAR_RANGE
		asset.lod1_range = MID_RANGE
		asset.lod2_range = FAR_RANGE
		asset.fade_margin = 0.0
		terrain.assets.set_mesh_asset(i, asset)
		print("mesh asset %d %s: %d LODs, ranges %.0f / %.0f / %.0f m" % [i, sp, asset.get_lod_count(), NEAR_RANGE, MID_RANGE, FAR_RANGE])

	_assign_species(trees_doc["trees"] as Array)
	_place_trees(terrain, trees_doc["trees"] as Array, species, sizes)

	_save(area, out, src, scene_root, terrain, trees_doc)


## Generic material setup, then the profile's setup_material().
func _setup_material(terrain: Terrain3D, meta: Dictionary, out: String) -> void:
	var mat: Terrain3DMaterial = terrain.material
	mat.world_background = Terrain3DMaterial.NONE
	# Terrain3D forces the checkered debug view while the texture list is empty: one placeholder asset (with
	# tiny file-backed textures) keeps it off.
	var placeholder: Terrain3DTextureAsset = Terrain3DTextureAsset.new()
	placeholder.name = "placeholder (keeps the checkered debug view off)"
	placeholder.albedo_texture = _flat_texture(out.path_join("meshes/placeholder_albedo.res"), Color(1.0, 1.0, 1.0, 0.0))
	placeholder.normal_texture = _flat_texture(out.path_join("meshes/placeholder_normal.res"), Color(0.5, 0.5, 1.0, 1.0))
	terrain.assets.set_texture_asset(0, placeholder)
	mat.show_checkered = false
	_profile.call("setup_material", terrain, meta)


## Species of every tree (see header): the profile's pick_species() with the tree's elevation
## (ELEVATION_*_PCT of the conifers' ground heights = 0 .. 1) and an RNG seeded from its id.
func _assign_species(trees: Array) -> void:
	var heights: PackedFloat32Array = PackedFloat32Array()
	for t: Dictionary in trees:
		if t["type"] == "conifer":
			heights.append(float(t["ground_z"]))
	heights.sort()
	var low: float = heights[int(heights.size() * ELEVATION_LOW_PCT)] if heights.size() > 0 else 0.0
	var high: float = heights[int(heights.size() * ELEVATION_HIGH_PCT)] if heights.size() > 0 else 1.0
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	var counts: Dictionary = {}
	for t: Dictionary in trees:
		rng.seed = int(t["id"]) * 7919 + 17
		var e: float = (float(t["ground_z"]) - low) / maxf(high - low, 1.0)
		var sp: StringName = _profile.call("pick_species", t, e, rng)
		if sp != &"":
			t["species"] = str(sp)
			counts[sp] = int(counts.get(sp, 0)) + 1
	print("species (conifer elevation %.0f .. %.0f m -> 0 .. 1): %s" % [low, high, counts])


## Instances of every tree with a species (`species`: mesh-asset order) scaled from its species' LOD0
## `sizes` to its LiDAR height and crown, turned randomly (seeded by its id).
func _place_trees(terrain: Terrain3D, trees: Array, species: Array, sizes: Dictionary) -> void:
	var per_mesh: Array[Array] = []
	for i: int in species.size():
		per_mesh.append([])
	var skipped: Dictionary = {}
	var max_diff: float = 0.0
	var sum_diff: float = 0.0
	var outside: int = 0
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	for t: Dictionary in trees:
		var mesh_id: int = species.find(StringName(str(t.get("species", ""))))
		if mesh_id < 0:
			skipped[t["type"]] = int(skipped.get(t["type"], 0)) + 1
			continue
		var size: Vector3 = sizes[species[mesh_id]]
		var pos: Vector3 = Vector3(float(t["world_x"]), float(t["ground_z"]), float(t["world_z"]))
		var th: float = terrain.data.get_height(pos)
		if is_nan(th):
			outside += 1
			continue
		var diff: float = absf(th - pos.y)
		max_diff = maxf(max_diff, diff)
		sum_diff += diff
		var sy: float = float(t["height_m"]) / size.y
		var sxz: float = float(t["crown_radius_m"]) * 2.0 / ((size.x + size.z) * 0.5)
		rng.seed = int(t["id"])
		var b: Basis = Basis(Vector3.UP, rng.randf() * TAU) * Basis.from_scale(Vector3(sxz, sy, sxz))
		per_mesh[mesh_id].append(Transform3D(b, pos))
	var placed: int = 0
	for i: int in per_mesh.size():
		var xforms: Array[Transform3D] = []
		xforms.assign(per_mesh[i])
		terrain.instancer.add_transforms(i, xforms, PackedColorArray(), false)
		placed += xforms.size()
		print("instances %s: %d" % [species[i], xforms.size()])
	terrain.instancer.update_mmis()
	for kind: String in skipped:
		print("skipped %s: %d (no species)" % [kind, skipped[kind]])
	if outside > 0:
		_fail("%d trees fall outside the terrain regions" % outside)
	print("tree base vs Terrain3D height: max diff %.4f m, mean %.4f m over %d trees" % [max_diff, sum_diff / maxf(1.0, placed), placed])


func _save(area: String, out: String, src: String, scene_root: Node3D, terrain: Terrain3D, trees_doc: Dictionary) -> void:
	var data_dir: String = out.path_join("data")
	if not _make_dir(data_dir):
		return
	# Stale region files would be loaded over the fresh import when data_directory is set.
	var dir: DirAccess = DirAccess.open(data_dir)
	for f: String in dir.get_files():
		if f.begins_with("terrain3d") and (f.ends_with(".res") or f.ends_with(".res.uid")):
			dir.remove(f)
	terrain.data_directory = data_dir
	terrain.data.save_directory(data_dir)
	if terrain.material.save(out.path_join("terrain_material.tres")) != OK:
		_fail("cannot save terrain_material.tres")
	if terrain.assets.save(out.path_join("terrain_assets.tres")) != OK:
		_fail("cannot save terrain_assets.tres")

	# Written before the profile's nodes are added: they may read it.
	var err: Error = DirAccess.copy_absolute(ProjectSettings.globalize_path(src.path_join("meta.json")), ProjectSettings.globalize_path(out.path_join("meta.json")))
	if err != OK:
		_fail("cannot copy meta.json: %s" % error_string(err))
	var trees_file: FileAccess = FileAccess.open(out.path_join("trees.json"), FileAccess.WRITE)
	if trees_file == null:
		_fail("cannot write %s/trees.json" % out)
	else:
		trees_file.store_string(JSON.stringify(trees_doc))
		trees_file.close()
	_profile.call("add_nodes", scene_root, terrain, area)

	terrain.clipmap_target = null  # the project sets its camera or player as target
	var packed: PackedScene = PackedScene.new()
	if packed.pack(scene_root) != OK or ResourceSaver.save(packed, out.path_join("terrain.tscn")) != OK:
		_fail("cannot save %s/terrain.tscn" % out)
	var files: PackedStringArray = DirAccess.get_files_at(data_dir)
	print("saved %s/terrain.tscn, %d region files in %s" % [out, files.size(), data_dir])
	scene_root.queue_free()


func _pick_region_size(start: Vector2i, size: Vector2i) -> int:
	var best: int = 0
	var best_px: int = 0
	for rs: int in REGION_SIZES:
		var end: Vector2i = start + size - Vector2i.ONE
		if start.x < -16 * rs or start.y < -16 * rs or end.x > 16 * rs - 1 or end.y > 16 * rs - 1:
			continue
		var nx: int = floori(float(end.x) / rs) - floori(float(start.x) / rs) + 1
		var nz: int = floori(float(end.y) / rs) - floori(float(start.y) / rs) + 1
		var px: int = nx * nz * rs * rs
		if best == 0 or px < best_px:
			best = rs
			best_px = px
	return best


## Moves `mesh` sideways so its trunk base (TreeMesh.trunk_sections) sits on the origin: the instance
## stands its trunk on the tree's LiDAR position.
func _centre_trunk(mesh: ArrayMesh) -> void:
	var c: Vector2 = TreeMesh.trunk_sections(mesh).c[0]
	var shift: Vector3 = Vector3(-c.x, 0.0, -c.y)
	var surfaces: Array = []
	for s: int in mesh.get_surface_count():
		var arrays: Array = mesh.surface_get_arrays(s)
		var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
		for i: int in verts.size():
			verts[i] += shift
		arrays[Mesh.ARRAY_VERTEX] = verts
		surfaces.append([arrays, mesh.surface_get_material(s)])
	mesh.clear_surfaces()
	for sf: Array in surfaces:
		mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, sf[0])
		mesh.surface_set_material(mesh.get_surface_count() - 1, sf[1])


## Multiplies each surface's albedo colour by `bark` or `leaves` (foliage surfaces: TreeMesh.is_foliage),
## on copies of the model's materials.
func _tint(mesh: ArrayMesh, bark: Color, leaves: Color) -> void:
	for s: int in mesh.get_surface_count():
		var mat: BaseMaterial3D = mesh.surface_get_material(s) as BaseMaterial3D
		if mat == null:
			continue
		var copy: BaseMaterial3D = mat.duplicate() as BaseMaterial3D
		copy.albedo_color *= leaves if TreeMesh.is_foliage(mat) else bark
		mesh.surface_set_material(s, copy)


## LOD scene of species `sp` (spec `cfg`, terrain_profile.gd species()): "Near" = its `mesh`, or its model's
## meshes (or only its `node`, without its place in the model) baked into one ArrayMesh in the scene's local
## space (Terrain3D ignores node transforms), a bare species' without its foliage, with the bark / leaf
## tints, "Far" = low-poly lathe around it. Returns the Near mesh's size (the instances are scaled from it),
## Vector3.ZERO on failure.
func _build_lod_scene(sp: StringName, cfg: Dictionary, path: String) -> Vector3:
	var near_mesh: ArrayMesh = ArrayMesh.new()
	if cfg.has("mesh"):
		var src_mesh: Mesh = cfg.mesh
		for s: int in src_mesh.get_surface_count():
			near_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, src_mesh.surface_get_arrays(s))
			near_mesh.surface_set_material(s, src_mesh.surface_get_material(s))
	else:
		var model: Node = (load(cfg.model) as PackedScene).instantiate()
		if cfg.has("node"):
			var part: Node3D = model.find_child(cfg.node, true, false) as Node3D
			if part == null:
				_fail("%s has no node %s" % [cfg.model, cfg.node])
				model.free()
				return Vector3.ZERO
			part.get_parent().remove_child(part)
			part.position = Vector3.ZERO
			model.free()
			model = Node3D.new()
			model.add_child(part)
		near_mesh = _bake_meshes(model)
		model.free()
	if bool(cfg.get("bare", false)):
		near_mesh = TreeMesh.split_foliage(near_mesh, false)
	if near_mesh.get_surface_count() == 0:
		_fail("species %s has no meshes" % sp)
		return Vector3.ZERO
	_tint(near_mesh, cfg.get("bark_tint", Color.WHITE), cfg.get("leaf_tint", Color.WHITE))
	if float(cfg.get("branch_slim", 1.0)) < 1.0:
		near_mesh = TreeMesh.slim_branches(near_mesh, float(cfg.branch_slim))
	if float(cfg.get("trunk_slim", 1.0)) < 1.0:
		near_mesh = TreeMesh.slim(near_mesh, float(cfg.trunk_slim))
	_centre_trunk(near_mesh)
	var aabb: AABB = near_mesh.get_aabb()
	var mid_mesh: ArrayMesh = _simplified(near_mesh)
	var far_mesh: ArrayMesh = _lathe_mesh(cfg.get("profile", TerrainProfile.FAR_PROFILE), aabb, cfg.get("far_color", TerrainProfile.FAR_COLOR))
	print("%s LOD triangles: near %d, mid %d, far %d" % [sp, _tri_count(near_mesh), _tri_count(mid_mesh), _tri_count(far_mesh)])

	var scene: Node3D = Node3D.new()
	scene.name = "Tree_%s" % sp
	for pair: Array in [["Near", near_mesh], ["Mid", mid_mesh], ["Far", far_mesh]]:
		var mi: MeshInstance3D = MeshInstance3D.new()
		mi.name = pair[0]
		mi.mesh = pair[1]
		scene.add_child(mi)
		mi.owner = scene
	var packed: PackedScene = PackedScene.new()
	var ok: bool = packed.pack(scene) == OK and ResourceSaver.save(packed, path) == OK
	scene.free()
	if not ok:
		_fail("cannot save %s" % path)
		return Vector3.ZERO
	return aabb.size


func _bake_meshes(model: Node) -> ArrayMesh:
	var out: ArrayMesh = ArrayMesh.new()
	var nodes: Array[Node] = model.find_children("*", "MeshInstance3D", true, false)
	if model is MeshInstance3D:
		nodes.push_front(model)
	for node: Node in nodes:
		var mi: MeshInstance3D = node as MeshInstance3D
		if mi.mesh == null:
			continue
		var xf: Transform3D = _to_root(mi, model)
		var nbasis: Basis = xf.basis.inverse().transposed()
		for s: int in mi.mesh.get_surface_count():
			var arrays: Array = mi.mesh.surface_get_arrays(s)
			var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
			for v: int in verts.size():
				verts[v] = xf * verts[v]
			arrays[Mesh.ARRAY_VERTEX] = verts
			if arrays[Mesh.ARRAY_NORMAL] != null:
				var normals: PackedVector3Array = arrays[Mesh.ARRAY_NORMAL]
				for v: int in normals.size():
					normals[v] = (nbasis * normals[v]).normalized()
				arrays[Mesh.ARRAY_NORMAL] = normals
			if arrays[Mesh.ARRAY_TANGENT] != null:
				var tangents: PackedFloat32Array = arrays[Mesh.ARRAY_TANGENT]
				for v: int in range(0, tangents.size(), 4):
					var t: Vector3 = (xf.basis * Vector3(tangents[v], tangents[v + 1], tangents[v + 2])).normalized()
					tangents[v] = t.x
					tangents[v + 1] = t.y
					tangents[v + 2] = t.z
				arrays[Mesh.ARRAY_TANGENT] = tangents
			arrays[Mesh.ARRAY_BONES] = null
			arrays[Mesh.ARRAY_WEIGHTS] = null
			out.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
			out.surface_set_material(out.get_surface_count() - 1, mi.get_active_material(s))
	return out


## Copy of `src`: opaque surfaces use the first auto-generated LOD within MID_INDEX_RATIO of their
## indices, alpha-tested surfaces are kept as they are.
func _simplified(src: ArrayMesh) -> ArrayMesh:
	var im: ImporterMesh = ImporterMesh.new()
	for s: int in src.get_surface_count():
		im.add_surface(src.surface_get_primitive_type(s), src.surface_get_arrays(s), [], {}, src.surface_get_material(s))
	im.generate_lods(25.0, 60.0, [])
	var out: ArrayMesh = ArrayMesh.new()
	for s: int in im.get_surface_count():
		var mat: BaseMaterial3D = im.get_surface_material(s) as BaseMaterial3D
		var arrays: Array = im.get_surface_arrays(s)
		if mat == null or mat.transparency == BaseMaterial3D.TRANSPARENCY_DISABLED:
			var full: int = (arrays[Mesh.ARRAY_INDEX] as PackedInt32Array).size()
			for lod: int in im.get_surface_lod_count(s):
				var indices: PackedInt32Array = im.get_surface_lod_indices(s, lod)
				arrays[Mesh.ARRAY_INDEX] = indices
				if indices.size() <= full * MID_INDEX_RATIO:
					break
		out.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
		out.surface_set_material(s, im.get_surface_material(s))
	return out


func _tri_count(mesh: ArrayMesh) -> int:
	var tris: int = 0
	for s: int in mesh.get_surface_count():
		var arrays: Array = mesh.surface_get_arrays(s)
		var idx: Variant = arrays[Mesh.ARRAY_INDEX]
		tris += ((idx as PackedInt32Array).size() if idx != null else (arrays[Mesh.ARRAY_VERTEX] as PackedVector3Array).size()) / 3
	return tris


func _to_root(node: Node3D, model_root: Node) -> Transform3D:
	var xf: Transform3D = Transform3D.IDENTITY
	var n: Node = node
	while n != null and n != model_root:
		if n is Node3D:
			xf = (n as Node3D).transform * xf
		n = n.get_parent()
	return xf


## Closed lathe around the AABB's vertical axis: profile points are (height fraction, radius fraction).
func _lathe_mesh(profile: Array, aabb: AABB, color: Color) -> ArrayMesh:
	var center: Vector3 = aabb.get_center()
	var radius: float = (aabb.size.x + aabb.size.z) * 0.25
	var st: SurfaceTool = SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var rings: Array[PackedVector3Array] = []
	for p: Vector2 in profile:
		var ring: PackedVector3Array = PackedVector3Array()
		for s: int in FAR_SEGMENTS:
			var a: float = TAU * s / FAR_SEGMENTS
			ring.append(Vector3(center.x + cos(a) * radius * p.y, aabb.position.y + aabb.size.y * p.x, center.z + sin(a) * radius * p.y))
		rings.append(ring)
	for r: int in rings.size() - 1:
		for s: int in FAR_SEGMENTS:
			var s2: int = (s + 1) % FAR_SEGMENTS
			var a0: Vector3 = rings[r][s]
			var a1: Vector3 = rings[r][s2]
			var b0: Vector3 = rings[r + 1][s]
			var b1: Vector3 = rings[r + 1][s2]
			# Clockwise seen from outside: Godot's front-face winding.
			if not a0.is_equal_approx(a1):
				st.add_vertex(a0)
				st.add_vertex(a1)
				st.add_vertex(b0)
			if not b0.is_equal_approx(b1):
				st.add_vertex(a1)
				st.add_vertex(b1)
				st.add_vertex(b0)
	st.generate_normals()
	var mesh: ArrayMesh = st.commit()
	var mat: StandardMaterial3D = StandardMaterial3D.new()
	mat.albedo_color = color
	mat.roughness = 1.0
	mesh.surface_set_material(0, mat)
	return mesh


## 4x4 single-colour texture saved as a resource file (Terrain3D warns about in-scene textures).
func _flat_texture(path: String, color: Color) -> Texture2D:
	var img: Image = Image.create_empty(4, 4, false, Image.FORMAT_RGBA8)
	img.fill(color)
	img.generate_mipmaps()
	if ResourceSaver.save(ImageTexture.create_from_image(img), path) != OK:
		_fail("cannot save %s" % path)
		return null
	return load(path) as Texture2D


func _read_json(path: String) -> Dictionary:
	var text: String = FileAccess.get_file_as_string(path)
	if text.is_empty():
		_fail("cannot read %s (run python/lidar_to_heightmap.py first)" % path)
		return {}
	var parsed: Variant = JSON.parse_string(text)
	if not parsed is Dictionary:
		_fail("%s is not a JSON object" % path)
		return {}
	return parsed


func _make_dir(path: String) -> bool:
	var err: Error = DirAccess.make_dir_recursive_absolute(ProjectSettings.globalize_path(path))
	if err != OK:
		_fail("cannot create %s: %s" % [path, error_string(err)])
		return false
	return true
