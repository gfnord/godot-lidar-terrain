extends RefCounted
## Tree mesh helpers (model space), for the terrain import (import_terrain.gd) and for game code that needs a
## tree's shape (trunk colliders, felling): is_foliage() / split_foliage() tell the leaves from the wood;
## trunk_sections(): the main trunk's centre and radius at every height, plus the thick limbs of a forked
## trunk; slim(): thinner stems; slim_branches(): thinner branches.

const SECTION_STEP: float = 0.02  # trunk section spacing, fraction of the model height
## Limbs (_limbs): stems at least LIMB_MIN_RADIUS of the base radius and LIMB_MIN_LENGTH of the height;
## points within LIMB_LINK base radii are one stem.
const LIMB_MIN_RADIUS: float = 0.2
const LIMB_MIN_LENGTH: float = 0.15
const LIMB_LINK: float = 0.9
const MAX_LIMBS: int = 4
const LIMB_FORK_REACH: float = 3.0  # a new stem starts within this many (parent + stem) radii of its parent
## slim(): bark within this many stem radii of a stem's axis belongs to that stem.
const SLIM_REACH: float = 2.0
## slim_branches(): a branch's axis is the centre of its bark in this many slices along its length.
const BRANCH_SLICES: int = 8


## Whether a tree-mesh surface with material `mat` is foliage: the leaf cards (transparent). Everything
## opaque is wood.
static func is_foliage(mat: Material) -> bool:
	var m: BaseMaterial3D = mat as BaseMaterial3D
	return m != null and m.transparency != BaseMaterial3D.TRANSPARENCY_DISABLED


## Copy of tree `mesh` with only its foliage surfaces (`foliage`) or only the rest (wood).
static func split_foliage(mesh: Mesh, foliage: bool) -> ArrayMesh:
	var out: ArrayMesh = ArrayMesh.new()
	for s: int in mesh.get_surface_count():
		var mat: Material = mesh.surface_get_material(s)
		if is_foliage(mat) != foliage:
			continue
		out.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, mesh.surface_get_arrays(s))
		out.surface_set_material(out.get_surface_count() - 1, mat)
	return out


## Trunk cross-sections of a tree mesh (model space), tracked up from the base: the bark (opaque)
## triangles are sliced by horizontal planes every SECTION_STEP of the height; at each slice the points
## near the previous centre are the trunk (branches lie further out), their mean is the new centre and
## their median distance from it the radius. Trunks bend (conifer) and fork (broadleaf), so the centre
## is tracked and the radius never grows going up.
## {y: PackedFloat32Array, c: PackedVector2Array (x, z), r: PackedFloat32Array, limbs: _limbs()}.
static func trunk_sections(mesh: Mesh) -> Dictionary:
	var aabb: AABB = mesh.get_aabb()
	var tris: PackedVector3Array = PackedVector3Array()
	for s: int in mesh.get_surface_count():
		if is_foliage(mesh.surface_get_material(s)):
			continue  # leaf cards, crown
		var arrays: Array = mesh.surface_get_arrays(s)
		var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
		var idx: PackedInt32Array = arrays[Mesh.ARRAY_INDEX] if arrays[Mesh.ARRAY_INDEX] != null else PackedInt32Array(range(verts.size()))
		for k: int in idx:
			tris.append(verts[k])
	var ys: PackedFloat32Array = PackedFloat32Array()
	var slices: Array[PackedVector2Array] = []  # every bark point at each slice (for the limbs)
	var cs: PackedVector2Array = PackedVector2Array()
	var rs: PackedFloat32Array = PackedFloat32Array()
	var c: Vector2 = Vector2.ZERO
	var r: float = aabb.size.x * 0.15
	var y: float = aabb.position.y + aabb.size.y * SECTION_STEP * 0.5
	while y < aabb.end.y:
		var near: PackedVector2Array = PackedVector2Array()
		var all: PackedVector2Array = PackedVector2Array()
		for i: int in range(0, tris.size(), 3):
			for e: int in 3:
				var a: Vector3 = tris[i + e]
				var b: Vector3 = tris[i + (e + 1) % 3]
				if (a.y - y) * (b.y - y) < 0.0:
					var t: float = (y - a.y) / (b.y - a.y)
					var p: Vector2 = Vector2(lerpf(a.x, b.x, t), lerpf(a.z, b.z, t))
					all.append(p)
					if p.distance_to(c) < r * 2.0 + aabb.size.x * 0.02:
						near.append(p)
		slices.append(all)
		if near.size() >= 3:
			var sum: Vector2 = Vector2.ZERO
			for p: Vector2 in near:
				sum += p
			c = sum / near.size()
			var ds: PackedFloat32Array = PackedFloat32Array()
			for p: Vector2 in near:
				ds.append(p.distance_to(c))
			ds.sort()
			var median: float = ds[int(ds.size() * 0.5)]
			r = median if rs.is_empty() else minf(r, median)
		ys.append(y)
		cs.append(c)
		rs.append(r)
		y += aabb.size.y * SECTION_STEP
	var sections: Dictionary = {"y": ys, "c": cs, "r": rs}
	sections.limbs = _limbs(sections, slices, aabb)
	return sections


## The thick limbs besides the main trunk (a forked trunk's other stems), from the bark points of each
## slice: they are clustered (points within LIMB_LINK of the base radius of each other); a cluster at least
## LIMB_MIN_RADIUS of the base radius that isn't the main trunk starts a limb if it touches the trunk or a
## limb, and a limb goes on through the nearest cluster above it. Limbs shorter than LIMB_MIN_LENGTH of the
## height (side branches cut across by the slices) are dropped; at most MAX_LIMBS, longest first.
## Each starts where it leaves its parent: [{y, c, r}] (Arrays of model y, Vector2 centre, radius).
static func _limbs(trunk: Dictionary, slices: Array[PackedVector2Array], aabb: AABB) -> Array:
	var rs: PackedFloat32Array = trunk.r
	var cs: PackedVector2Array = trunk.c
	var ys: PackedFloat32Array = trunk.y
	var min_r: float = rs[0] * LIMB_MIN_RADIUS
	var slack: float = aabb.size.x * 0.02
	var active: Array[Dictionary] = []
	var done: Array[Dictionary] = []
	for k: int in range(1, slices.size()):
		var clusters: Array[Dictionary] = _clusters(slices[k], maxf(rs[0] * LIMB_LINK, slack))
		var claimed: Dictionary = {}
		# The main trunk's own cluster.
		for ci: int in clusters.size():
			if (clusters[ci].c as Vector2).distance_to(cs[k]) < rs[k] + slack:
				claimed[ci] = true
		for limb: Dictionary in active:
			var last: Vector2 = (limb.c as Array)[-1]
			var last_r: float = (limb.r as Array)[-1]
			var best: int = -1
			for ci: int in clusters.size():
				var cl: Dictionary = clusters[ci]
				if claimed.has(ci) or float(cl.r) < min_r * 0.5:
					continue
				if (cl.c as Vector2).distance_to(last) < last_r * 2.0 + slack and (best < 0 or (cl.c as Vector2).distance_to(last) < (clusters[best].c as Vector2).distance_to(last)):
					best = ci
			if best < 0:
				limb.ended = true
				continue
			claimed[best] = true
			(limb.y as Array).append(ys[k])
			(limb.c as Array).append(clusters[best].c)
			(limb.r as Array).append(minf(last_r, float(clusters[best].r)))
		for limb: Dictionary in active.duplicate():
			if limb.get("ended", false):
				active.erase(limb)
				done.append(limb)
		for ci: int in clusters.size():
			var cl: Dictionary = clusters[ci]
			if claimed.has(ci) or float(cl.r) < min_r:
				continue
			# A new stem leaves the trunk or a limb here: it starts at the parent's centre one slice down
			# (a leaning stem moves far between slices), the parent whose centre then is nearest relative
			# to their radii; none within LIMB_FORK_REACH of that, it's a stray branch.
			var parent_c: Vector2 = cs[k - 1]
			var parent_r: float = rs[k - 1]
			var ratio: float = (cl.c as Vector2).distance_to(parent_c) / (parent_r + float(cl.r))
			for limb: Dictionary in active:
				var lcs: Array = limb.c
				var lc: Vector2 = lcs[-2] if lcs.size() > 1 else lcs[-1]
				var lr: float = (limb.r as Array)[-1]
				var q: float = (cl.c as Vector2).distance_to(lc) / (lr + float(cl.r))
				if q < ratio:
					ratio = q
					parent_c = lc
					parent_r = lr
			if ratio > LIMB_FORK_REACH:
				continue
			active.append({
				"y": [ys[k - 1], ys[k]],
				"c": [parent_c, cl.c],
				"r": [minf(parent_r, float(cl.r)), float(cl.r)],
			})
	done.append_array(active)
	var kept: Array = []
	for limb: Dictionary in done:
		var span: float = (limb.y as Array)[-1] - (limb.y as Array)[0]
		if span >= aabb.size.y * LIMB_MIN_LENGTH:
			limb.erase("ended")
			kept.append(limb)
	kept.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return (a.y as Array).size() > (b.y as Array).size())
	return kept.slice(0, MAX_LIMBS)


## Single-link clusters of `pts` (points closer than `link` join): [{c: centre, r: median distance}],
## clusters of fewer than 3 points dropped. Points are bucketed in `link`-sized cells, so each is only
## compared with the points of its own and the neighbouring cells.
static func _clusters(pts: PackedVector2Array, link: float) -> Array[Dictionary]:
	var n: int = pts.size()
	var parent: PackedInt32Array = PackedInt32Array()
	parent.resize(n)
	var cells: Dictionary = {}  # Vector2i -> Array of point indices
	for i: int in n:
		parent[i] = i
		var cell: Vector2i = Vector2i((pts[i] / link).floor())
		if not cells.has(cell):
			cells[cell] = []
		(cells[cell] as Array).append(i)
	var link2: float = link * link
	for cell: Vector2i in cells:
		for dx: int in range(-1, 2):
			for dz: int in range(-1, 2):
				var other: Vector2i = cell + Vector2i(dx, dz)
				if not cells.has(other) or other < cell:
					continue  # each pair of cells once
				for i: int in cells[cell]:
					for j: int in cells[other]:
						if j <= i and other == cell:
							continue
						if pts[i].distance_squared_to(pts[j]) >= link2:
							continue
						var a: int = i
						while parent[a] != a:
							a = parent[a]
						var b: int = j
						while parent[b] != b:
							b = parent[b]
						if a != b:
							parent[b] = a
	var groups: Dictionary = {}
	for i: int in n:
		var a: int = i
		while parent[a] != a:
			a = parent[a]
		if not groups.has(a):
			groups[a] = []
		(groups[a] as Array).append(pts[i])
	var out: Array[Dictionary] = []
	for g: Array in groups.values():
		if g.size() < 3:
			continue
		var sum: Vector2 = Vector2.ZERO
		for p: Vector2 in g:
			sum += p
		var c: Vector2 = sum / g.size()
		var ds: PackedFloat32Array = PackedFloat32Array()
		for p: Vector2 in g:
			ds.append(p.distance_to(c))
		ds.sort()
		out.append({"c": c, "r": ds[int(ds.size() * 0.5)]})
	return out


## Section of a stem (the trunk_sections() dictionary or one of its limbs) at model-space height `y`
## (interpolated; clamped to its ends): [centre (Vector2 x, z), radius], model units.
static func section_at(stem: Dictionary, y: float) -> Array:
	var ys: Variant = stem.y
	var cs: Variant = stem.c
	var rs: Variant = stem.r
	if y <= float(ys[0]):
		return [cs[0], rs[0]]
	for i: int in range(1, ys.size()):
		if y <= float(ys[i]):
			var t: float = (y - float(ys[i - 1])) / (float(ys[i]) - float(ys[i - 1]))
			return [(cs[i - 1] as Vector2).lerp(cs[i], t), lerpf(rs[i - 1], rs[i], t)]
	return [cs[-1], rs[-1]]


## Copy of `mesh` with its stems (trunk and limbs of trunk_sections()) `factor` times as thick: bark within
## SLIM_REACH radii of a stem's axis is pulled towards it at its own height. Foliage and the outer branches
## stay where they are.
static func slim(mesh: ArrayMesh, factor: float) -> ArrayMesh:
	var sections: Dictionary = trunk_sections(mesh)
	var stems: Array = [sections]
	stems.append_array(sections.limbs)
	var step: float = mesh.get_aabb().size.y * SECTION_STEP
	var out: ArrayMesh = ArrayMesh.new()
	for s: int in mesh.get_surface_count():
		var arrays: Array = mesh.surface_get_arrays(s)
		var mat: Material = mesh.surface_get_material(s)
		if not is_foliage(mat):
			var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
			for i: int in verts.size():
				var v: Vector3 = verts[i]
				var best_q: float = INF
				var best_c: Vector2 = Vector2.ZERO
				for k: int in stems.size():
					var stem: Dictionary = stems[k]
					if k > 0 and (v.y < float(stem.y[0]) - step or v.y > float(stem.y[-1]) + step):
						continue  # a limb only spans its own heights
					var sec: Array = section_at(stem, v.y)
					var q: float = Vector2(v.x, v.z).distance_to(sec[0]) / maxf(float(sec[1]), 1e-5)
					if q < best_q:
						best_q = q
						best_c = sec[0]
				if best_q <= SLIM_REACH:
					var p: Vector2 = best_c + (Vector2(v.x, v.z) - best_c) * factor
					verts[i] = Vector3(p.x, v.y, p.y)
			arrays[Mesh.ARRAY_VERTEX] = verts
		out.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
		out.surface_set_material(out.get_surface_count() - 1, mat)
	return out


## Copy of `mesh` with its branches `factor` times as thick. A branch is a separate piece of bark (vertices
## joined by triangles, welded by position) other than the trunk's (the piece with the lowest point); its
## axis runs along the piece's longest direction (principal axis) through the centre of its bark in
## BRANCH_SLICES slices, and its bark is pulled towards it across that direction. The trunk and the foliage
## stay as they are.
static func slim_branches(mesh: ArrayMesh, factor: float) -> ArrayMesh:
	var out: ArrayMesh = ArrayMesh.new()
	for s: int in mesh.get_surface_count():
		var arrays: Array = mesh.surface_get_arrays(s)
		var mat: Material = mesh.surface_get_material(s)
		if not is_foliage(mat):
			arrays[Mesh.ARRAY_VERTEX] = _slim_pieces(arrays, factor)
		out.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
		out.surface_set_material(out.get_surface_count() - 1, mat)
	return out


## The vertices of surface `arrays` with every piece but the lowest slimmed (slim_branches).
static func _slim_pieces(arrays: Array, factor: float) -> PackedVector3Array:
	var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
	var idx: PackedInt32Array = arrays[Mesh.ARRAY_INDEX] if arrays[Mesh.ARRAY_INDEX] != null else PackedInt32Array(range(verts.size()))
	# Pieces: union-find over vertices welded by position.
	var welded: Dictionary = {}  # Vector3 -> first vertex there
	var parent: PackedInt32Array = PackedInt32Array()
	parent.resize(verts.size())
	for i: int in verts.size():
		parent[i] = welded.get(verts[i], i)
		welded[verts[i]] = parent[i]
	for t: int in range(0, idx.size(), 3):
		var a: int = _root(parent, idx[t])
		for k: int in [idx[t + 1], idx[t + 2]]:
			var b: int = _root(parent, k)
			if b != a:
				parent[b] = a
	var pieces: Dictionary = {}  # root -> Array of its vertices
	var lowest: int = 0
	for i: int in verts.size():
		(pieces.get_or_add(_root(parent, i), []) as Array).append(i)
		if verts[i].y < verts[lowest].y:
			lowest = i
	var trunk: int = _root(parent, lowest)
	for r: int in pieces:
		if r != trunk:
			verts = _slim_piece(verts, pieces[r], factor)
	return verts


static func _root(parent: PackedInt32Array, i: int) -> int:
	while parent[i] != i:
		parent[i] = parent[parent[i]]
		i = parent[i]
	return i


## `verts` with the vertices `ids` of one branch pulled towards its axis (see slim_branches), across its
## principal axis.
static func _slim_piece(verts: PackedVector3Array, ids: Array, factor: float) -> PackedVector3Array:
	var mean: Vector3 = Vector3.ZERO
	for i: int in ids:
		mean += verts[i]
	mean /= ids.size()
	# Principal axis: power iteration on the covariance.
	var cov: Basis = Basis(Vector3.ZERO, Vector3.ZERO, Vector3.ZERO)
	for i: int in ids:
		var d: Vector3 = verts[i] - mean
		cov.x += d * d.x
		cov.y += d * d.y
		cov.z += d * d.z
	var axis: Vector3 = Vector3(1.0, 1.0, 1.0).normalized()
	for it: int in 16:
		var next: Vector3 = cov * axis
		if next.length_squared() < 1e-12:
			return verts
		axis = next.normalized()
	var lo: float = INF
	var hi: float = -INF
	for i: int in ids:
		var t: float = (verts[i] - mean).dot(axis)
		lo = minf(lo, t)
		hi = maxf(hi, t)
	var span: float = maxf(hi - lo, 1e-5)
	var sums: PackedVector3Array = PackedVector3Array()
	sums.resize(BRANCH_SLICES)
	var counts: PackedInt32Array = PackedInt32Array()
	counts.resize(BRANCH_SLICES)
	for i: int in ids:
		var k: int = mini(int(((verts[i] - mean).dot(axis) - lo) / span * BRANCH_SLICES), BRANCH_SLICES - 1)
		sums[k] += verts[i]
		counts[k] += 1
	var centres: PackedVector3Array = PackedVector3Array()  # slice centres; an empty slice takes the last one
	var last: Vector3 = mean
	for k: int in BRANCH_SLICES:
		if counts[k] > 0:
			last = sums[k] / counts[k]
		centres.append(last)
	for i: int in ids:
		var f: float = clampf(((verts[i] - mean).dot(axis) - lo) / span * BRANCH_SLICES - 0.5, 0.0, BRANCH_SLICES - 1.0)
		var k: int = mini(int(f), BRANCH_SLICES - 2)
		var c: Vector3 = centres[k].lerp(centres[k + 1], f - k)
		var off: Vector3 = verts[i] - c
		var across: Vector3 = off - axis * off.dot(axis)
		verts[i] -= across * (1.0 - factor)
	return verts

