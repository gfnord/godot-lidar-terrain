extends SceneTree
## Builds the horizon mesh from `lidar-terrain horizon` output (the land around the area, out to tens of km).
## Run: godot --headless --path . --script res://addons/lidar_terrain/godot/import_horizon.gd -- <bundle> <out>
## e.g. -- res://terrain/source/my_area res://terrain/my_area
##
## Reads  <bundle>/horizon.{bin,json}: elevations on a polar grid around the area's centre
##        (rings x azimuths, azimuth 0 = north, clockwise; ring radii and earth-curvature drops in the json),
##        and horizon_water.bin: the water fraction (0..1) of each sample, the same layout.
## Writes <out>/meshes/horizon.res: one ArrayMesh in world space (area centre at the origin,
## +X east, -Z north), Y = elevation minus the curvature drop at that distance; UV.x = the true
## elevation (for a shader's snow line, treeline, mist), UV.y = the water fraction (rivers and lakes);
## normals from the grid; triangles from the outermost ring in (drawn far to near, for a shader that writes
## no depth).

var _failed: bool = false


func _initialize() -> void:
	var args: PackedStringArray = OS.get_cmdline_user_args()
	if args.size() != 2:
		printerr("usage: godot --headless --path . --script res://addons/lidar_terrain/godot/import_horizon.gd -- <bundle> <out>")
		quit(1)
		return
	quit(0 if _build(args[0], args[1]) else 1)


func _build(bundle: String, out_dir: String) -> bool:
	var src: String = bundle if bundle.ends_with("/") else bundle + "/"
	var meta: Variant = JSON.parse_string(FileAccess.get_file_as_string(src + "horizon.json"))
	if not meta is Dictionary:
		printerr("import_horizon: ERROR: no %shorizon.json (run `lidar-terrain horizon` first)" % src)
		return false
	var n_az: int = int(meta.azimuths)
	var n_rings: int = int(meta.rings)
	var radii: Array = meta.radii
	var drops: Array = meta.drops
	var heights: PackedFloat32Array = FileAccess.get_file_as_bytes(src + "horizon.bin").to_float32_array()
	var water: PackedFloat32Array = FileAccess.get_file_as_bytes(src + "horizon_water.bin").to_float32_array()
	if heights.size() != n_az * n_rings or water.size() != n_az * n_rings:
		printerr("import_horizon: ERROR: horizon.bin / horizon_water.bin hold %d / %d values, expected %d (run `lidar-terrain horizon` again)" % [
			heights.size(), water.size(), n_az * n_rings])
		return false
	var sins: PackedFloat32Array = PackedFloat32Array()
	var coss: PackedFloat32Array = PackedFloat32Array()
	for j: int in n_az:
		var a: float = TAU * j / n_az
		sins.append(sin(a))
		coss.append(cos(a))
	var verts: PackedVector3Array = PackedVector3Array()
	var uvs: PackedVector2Array = PackedVector2Array()
	verts.resize(n_az * n_rings)
	uvs.resize(n_az * n_rings)
	for i: int in n_rings:
		var r: float = radii[i]
		var drop: float = drops[i]
		for j: int in n_az:
			var k: int = i * n_az + j
			var h: float = heights[k]
			verts[k] = Vector3(r * sins[j], h - drop, -r * coss[j])
			uvs[k] = Vector2(h, water[k])
	# Normals: central differences along the ring (azimuth) and across rings.
	var normals: PackedVector3Array = PackedVector3Array()
	normals.resize(verts.size())
	for i: int in n_rings:
		var i0: int = maxi(i - 1, 0)
		var i1: int = mini(i + 1, n_rings - 1)
		for j: int in n_az:
			var along: Vector3 = verts[i * n_az + (j + 1) % n_az] - verts[i * n_az + (j - 1 + n_az) % n_az]
			var out: Vector3 = verts[i1 * n_az + j] - verts[i0 * n_az + j]
			var nrm: Vector3 = along.cross(out).normalized()
			normals[i * n_az + j] = nrm if nrm.y >= 0.0 else -nrm
	# Two triangles per cell, wound clockwise seen from above (Godot's front faces), outermost ring first:
	# the shader writes no depth, so nearer land must be drawn after (over) farther land.
	var idx: PackedInt32Array = PackedInt32Array()
	idx.resize((n_rings - 1) * n_az * 6)
	var w: int = 0
	for i: int in range(n_rings - 2, -1, -1):
		for j: int in n_az:
			var a: int = i * n_az + j
			var b: int = i * n_az + (j + 1) % n_az
			var c: int = (i + 1) * n_az + (j + 1) % n_az
			var d: int = (i + 1) * n_az + j
			for v: int in [a, b, c, a, c, d]:
				idx[w] = v
				w += 1
	# Check the winding once: the first triangle must face up.
	var t0: Vector3 = verts[idx[0]]
	var flip: bool = (verts[idx[1]] - t0).cross(verts[idx[2]] - t0).y > 0.0
	if flip:
		for t: int in range(0, idx.size(), 3):
			var s: int = idx[t + 1]
			idx[t + 1] = idx[t + 2]
			idx[t + 2] = s
	var arrays: Array = []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_NORMAL] = normals
	arrays[Mesh.ARRAY_TEX_UV] = uvs
	arrays[Mesh.ARRAY_INDEX] = idx
	var mesh: ArrayMesh = ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	DirAccess.make_dir_recursive_absolute(out_dir.path_join("meshes"))
	var path: String = out_dir.path_join("meshes/horizon.res")
	if ResourceSaver.save(mesh, path, ResourceSaver.FLAG_COMPRESS) != OK:
		printerr("import_horizon: ERROR: could not save %s" % path)
		return false
	print("import_horizon: %d rings x %d azimuths (%d vertices, %d triangles), out to %.1f km -> %s" % [
		n_rings, n_az, verts.size(), idx.size() / 3, float(radii[-1]) / 1000.0, path])
	return true
