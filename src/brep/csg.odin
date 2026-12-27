package brep

import "core:math"
import "core:mem"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Split convex polygons in f64, sew shared boundaries, then quantize once to f32.
// Wiring: All BSP scratch lives in a call-local dynamic arena; only the output mesh and
// the document records outlive the call.

CSG_Op :: enum u8 {
	Union,
	Subtract,
	Intersect,
}

CSG_Poly :: struct {
	verts:  [][3]f64,
	normal: [3]f64,
	w:      f64,
}

CSG_Plane :: struct {
	normal: [3]f64,
	w:      f64,
}

CSG_Node :: struct {
	plane: CSG_Plane,
	polys: [dynamic]CSG_Poly,
	front: ^CSG_Node,
	back:  ^CSG_Node,
}

csg_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

csg_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return {
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

csg_min3 :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return {min(a[0], b[0]), min(a[1], b[1]), min(a[2], b[2])}
}

csg_max3 :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return {max(a[0], b[0]), max(a[1], b[1]), max(a[2], b[2])}
}

csg_finite :: #force_inline proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

csg_finite3 :: #force_inline proc(v: [3]f64) -> bool {
	return csg_finite(v[0]) && csg_finite(v[1]) && csg_finite(v[2])
}

csg_magnitude :: #force_inline proc(x: f32) -> f64 {
	y := f64(x)
	if !csg_finite(y) {
		return 0
	}
	return math.abs(y)
}

// Quantize to the mesh's own coordinate grid first: a vertex that collapses in f32 must
// never produce a distinct vertex (and therefore a degenerate edge) downstream.
csg_snap :: #force_inline proc(v: [3]f64) -> [3]f64 {
	return {f64(f32(v[0])), f64(f32(v[1])), f64(f32(v[2]))}
}

// Largest coordinate magnitude of an operand AABB; 0 when the mesh carries no usable bounds.
csg_extent :: proc(m: ^mesh.Tri_Mesh) -> f64 {
	if m == nil {
		return 0
	}
	extent: f64 = 0
	for axis in 0 ..< 3 {
		extent = max(extent, csg_magnitude(m.bounds_min[axis]))
		extent = max(extent, csg_magnitude(m.bounds_max[axis]))
	}
	return extent
}

// One working tolerance for classification, splitting and T-junction snapping. Below the f32 grid at
// this scale a millimetre tolerance is meaningless, so the grid wins for far-from-origin
// and large-part inputs.
csg_effective_eps :: proc(a, b: ^mesh.Tri_Mesh, eps: f64) -> f64 {
	scale := max(csg_extent(a), csg_extent(b))
	grid := 8.0 * f64(math.F32_EPSILON) * scale
	if !csg_finite(grid) {
		return eps
	}
	return max(eps, grid)
}

csg_input :: proc(m: ^mesh.Tri_Mesh, allocator: mem.Allocator) -> []CSG_Poly {
	if m == nil || m.tri_count <= 0 || m.tri_count != len(m.idx) / 3 ||
	   len(m.vx) != len(m.vy) || len(m.vx) != len(m.vz) {
		return nil
	}
	polys := make([dynamic]CSG_Poly, 0, m.tri_count, allocator)
	// One flat point slab: accepted triangles take the next three slots, so the slices
	// stored in each CSG_Poly stay stable while the array grows.
	points := make([][3]f64, 3 * m.tri_count, allocator)
	accepted := 0
	for t in 0 ..< m.tri_count {
		v := points[3 * accepted:3 * accepted + 3]
		valid := true
		for k in 0 ..< 3 {
			j := int(m.idx[3 * t + k])
			if j >= len(m.vx) {
				valid = false
				break
			}
			point := [3]f64{f64(m.vx[j]), f64(m.vy[j]), f64(m.vz[j])}
			if !csg_finite3(point) {
				valid = false
				break
			}
			v[k] = point
		}
		// Skip a single degenerate triangle instead of rejecting the whole operand.
		if !valid {
			continue
		}
		e0, e1 := v[1] - v[0], v[2] - v[0]
		n := csg_cross(e0, e1)
		cross := math.sqrt(csg_dot(n, n))
		max_edge_sq := max(csg_dot(e0, e0), max(csg_dot(e1, e1), csg_dot(v[2] - v[1], v[2] - v[1])))
		if !csg_finite(cross) || !(cross > 1e-9 * max_edge_sq) {
			continue
		}
		n /= cross
		append(&polys, CSG_Poly{v, n, csg_dot(n, v[0])})
		accepted += 1
	}
	// Fail only when nothing usable is left; callers report the empty operand.
	return polys[:]
}

CSG_FRONT :: 1
CSG_BACK :: 2
CSG_SPANNING :: CSG_FRONT | CSG_BACK

csg_classify :: proc(plane: CSG_Plane, p: CSG_Poly, eps: f64) -> int {
	side := 0
	for v in p.verts {
		d := csg_dot(plane.normal, v) - plane.w
		if d > eps {
			side |= CSG_FRONT
		} else if d < -eps {
			side |= CSG_BACK
		}
	}
	return side
}

csg_split_poly :: proc(
	plane: CSG_Plane, p: CSG_Poly, eps: f64,
	coplanar_front, coplanar_back, front, back: ^[dynamic]CSG_Poly,
	allocator: mem.Allocator,
) {
	switch csg_classify(plane, p, eps) {
	case 0:
		if csg_dot(plane.normal, p.normal) >= 0 {
			append(coplanar_front, p)
		} else {
			append(coplanar_back, p)
		}
	case CSG_FRONT:
		append(front, p)
	case CSG_BACK:
		append(back, p)
	case CSG_SPANNING:
		f := make([dynamic][3]f64, 0, len(p.verts) + 2, allocator)
		b := make([dynamic][3]f64, 0, len(p.verts) + 2, allocator)
		for v, i in p.verts {
			next := p.verts[(i + 1) % len(p.verts)]
			d := csg_dot(plane.normal, v) - plane.w
			e := csg_dot(plane.normal, next) - plane.w
			if d >= -eps {
				append(&f, v)
			}
			if d <= eps {
				append(&b, v)
			}
			// The crossing point is parameterized once from v; both sides share it exactly.
			if (d > eps && e < -eps) || (d < -eps && e > eps) {
				q := v + (next - v) * (d / (d - e))
				append(&f, q)
				append(&b, q)
			}
		}
		append(front, CSG_Poly{f[:], p.normal, p.w})
		append(back, CSG_Poly{b[:], p.normal, p.w})
	}
}

// Sample a fixed number of candidates. Prefer fewer splits, then smaller subtrees.
csg_choose_plane :: proc(polys: []CSG_Poly, eps: f64) -> CSG_Plane {
	best: CSG_Plane
	score := 6 * len(polys)
	count := min(5, len(polys))
	for i in 0 ..< count {
		p := polys[i * len(polys) / count]
		plane := CSG_Plane{p.normal, p.w}
		balance, splits := 0, 0
		for q in polys {
			switch csg_classify(plane, q, eps) {
			case CSG_FRONT:
				balance += 1
			case CSG_BACK:
				balance -= 1
			case CSG_SPANNING:
				splits += 1
			}
		}
		cost := 4 * splits + max(balance, -balance)
		if cost < score {
			best, score = plane, cost
		}
	}
	return best
}

csg_build :: proc(
	slot: ^^CSG_Node, polys: []CSG_Poly, eps: f64, allocator: mem.Allocator, depth := 0,
) -> bool {
	if len(polys) == 0 {
		return true
	}
	if depth >= 256 {
		return false
	}
	n := slot^
	if n == nil {
		n = new(CSG_Node, allocator)
		n.plane = csg_choose_plane(polys, eps)
		n.polys = make([dynamic]CSG_Poly, allocator)
		slot^ = n
	}
	f := make([dynamic]CSG_Poly, 0, len(polys), allocator)
	b := make([dynamic]CSG_Poly, 0, len(polys), allocator)
	for p in polys {
		csg_split_poly(n.plane, p, eps, &n.polys, &n.polys, &f, &b, allocator)
	}
	return csg_build(&n.front, f[:], eps, allocator, depth + 1) &&
	       csg_build(&n.back, b[:], eps, allocator, depth + 1)
}

csg_invert :: proc(n: ^CSG_Node) {
	if n == nil {
		return
	}
	n.plane.normal = -n.plane.normal
	n.plane.w = -n.plane.w
	for &p in n.polys {
		p.normal = -p.normal
		p.w = -p.w
		for i in 0 ..< len(p.verts) / 2 {
			j := len(p.verts) - 1 - i
			p.verts[i], p.verts[j] = p.verts[j], p.verts[i]
		}
	}
	n.front, n.back = n.back, n.front
	csg_invert(n.front)
	csg_invert(n.back)
}

csg_clip_polys :: proc(
	n: ^CSG_Node, polys: []CSG_Poly, eps: f64, out: ^[dynamic]CSG_Poly,
	allocator: mem.Allocator,
) {
	if len(polys) == 0 {
		return
	}
	if n == nil {
		append(out, ..polys)
		return
	}
	f := make([dynamic]CSG_Poly, 0, len(polys), allocator)
	b := make([dynamic]CSG_Poly, 0, len(polys), allocator)
	for p in polys {
		csg_split_poly(n.plane, p, eps, &f, &b, &f, &b, allocator)
	}
	csg_clip_polys(n.front, f[:], eps, out, allocator)
	if n.back != nil {
		csg_clip_polys(n.back, b[:], eps, out, allocator)
	}
}

csg_clip_to :: proc(n, other: ^CSG_Node, eps: f64, allocator: mem.Allocator) {
	if n == nil {
		return
	}
	// Nothing to clip: skip the scratch allocations but still descend into the children.
	if len(n.polys) > 0 {
		kept := make([dynamic]CSG_Poly, 0, len(n.polys), allocator)
		csg_clip_polys(other, n.polys[:], eps, &kept, allocator)
		n.polys = kept
	}
	csg_clip_to(n.front, other, eps, allocator)
	csg_clip_to(n.back, other, eps, allocator)
}

csg_all_polys :: proc(n: ^CSG_Node, out: ^[dynamic]CSG_Poly) {
	if n == nil {
		return
	}
	append(out, ..n.polys[:])
	csg_all_polys(n.front, out)
	csg_all_polys(n.back, out)
}

CSG_Cell :: [3]i64

// Cap on grid cells walked per edge; a spanning edge falls back to a linear candidate scan.
// Cell size keeps a whole-operand edge under ~17 cells per axis, so the cap is a safety net.
CSG_GRID_CELL_CAP :: 65536

csg_cell :: proc(v: [3]f64, inv: f64) -> CSG_Cell {
	c: CSG_Cell
	for x, axis in v {
		q := math.round(x * inv)
		if !csg_finite(q) {
			q = 0
		}
		c[axis] = i64(clamp(q, -9.0e15, 9.0e15))
	}
	return c
}

// Collect point indices from every grid cell overlapping the edge AABB grown by eps.
// Returns false when the edge spans too many cells, so the caller can scan linearly.
csg_grid_gather :: proc(
	grid: map[CSG_Cell][dynamic]int, a, b: [3]f64, eps, inv_cell: f64, out: ^[dynamic]int,
) -> bool {
	lo := csg_min3(a, b) - [3]f64{eps, eps, eps}
	hi := csg_max3(a, b) + [3]f64{eps, eps, eps}
	i0 := csg_cell(lo, inv_cell)
	i1 := csg_cell(hi, inv_cell)
	for axis in 0 ..< 3 {
		if i1[axis] < i0[axis] {
			return true
		}
	}
	span_x, span_y, span_z := i1[0] - i0[0] + 1, i1[1] - i0[1] + 1, i1[2] - i0[2] + 1
	if span_x > i64(CSG_GRID_CELL_CAP) || span_y > i64(CSG_GRID_CELL_CAP) ||
	   span_z > i64(CSG_GRID_CELL_CAP) {
		return false
	}
	if span_x * span_y * span_z > i64(CSG_GRID_CELL_CAP) {
		return false
	}
	for z in i0[2] ..= i1[2] {
		for y in i0[1] ..= i1[1] {
			for x in i0[0] ..= i1[0] {
				if list, ok := grid[CSG_Cell{x, y, z}]; ok {
					append(out, ..list[:])
				}
			}
		}
	}
	return true
}

// A fan diagonal along a subdivided edge would leave a flat triangle that
// the next Boolean cannot use as a BSP plane. Check the snapped positions.
csg_fan_root :: proc(ring: []int, pts: [][3]f64, normal: [3]f64, eps: f64) -> int {
	if len(ring) == 3 {
		return 0
	}
	for id, k in ring {
		a := pts[id]
		u := pts[ring[(k + 1) % len(ring)]] - a
		valid := true
		for i in 2 ..< len(ring) {
			v := pts[ring[(k + i) % len(ring)]] - a
			area := csg_dot(csg_cross(u, v), normal)
			if area <= 0 || area * area <= eps * eps * max(csg_dot(u, u), csg_dot(v, v)) {
				valid = false
				break
			}
			u = v
		}
		if valid {
			return k
		}
	}
	return -1
}

csg_triangulate :: proc(polys: []CSG_Poly, eps: f64, allocator: mem.Allocator) -> [][3][3]f32 {
	total := 0
	for p in polys {
		total += len(p.verts)
	}
	if total == 0 {
		return nil
	}
	// Weld at least as coarsely as mesh_check_watertight. Keep the representative's
	// actual f32 coordinates so the grid changes connectivity only.
	MESH_QUANT_INV :: 1000.0
	inv := min(MESH_QUANT_INV, 1.0 / eps)
	space := make([dynamic][3]f64, 0, total, allocator)
	cells := make(map[CSG_Cell]int, total, allocator)
	indices := make([]int, total, allocator)
	offsets := make([]int, len(polys) + 1, allocator)
	filled := 0
	for p, pi in polys {
		offsets[pi] = filled
		for v in p.verts {
			w := csg_snap(v)
			if !csg_finite3(w) {
				continue
			}
			key := csg_cell(w, inv)
			if found, ok := cells[key]; ok {
				indices[filled] = found
			} else {
				indices[filled] = len(space)
				cells[key] = len(space)
				append(&space, w)
			}
			if filled == offsets[pi] || indices[filled] != indices[filled - 1] {
				filled += 1
			}
		}
		if filled > offsets[pi] + 1 && indices[filled - 1] == indices[offsets[pi]] {
			filled -= 1
		}
	}
	offsets[len(polys)] = filled
	pts := space[:]
	if len(pts) == 0 {
		return nil
	}

	// Uniform spatial hash over the welded points for sub-edge T-junction lookups.
	lo, hi := pts[0], pts[0]
	for p in pts {
		lo = csg_min3(lo, p)
		hi = csg_max3(hi, p)
	}
	diag := math.sqrt(max(csg_dot(hi - lo, hi - lo), 0))
	cell := max(eps * 8.0, diag / 16.0)
	if !csg_finite(cell) || !(cell > 0) {
		cell = max(eps, 1.0)
	}
	inv_cell := 1.0 / cell
	grid := make(map[CSG_Cell][dynamic]int, len(pts), allocator)
	for p, i in pts {
		key := csg_cell(p, inv_cell)
		list, ok := grid[key]
		if !ok {
			list = make([dynamic]int, allocator)
		}
		append(&list, i)
		grid[key] = list
	}

	tris := make([dynamic][3][3]f32, 0, total, allocator)
	ring := make([dynamic]int, 0, 16, allocator)
	ring_t := make([dynamic]f64, 0, 16, allocator)
	cand := make([dynamic]int, 0, 32, allocator)
	for p, pi in polys {
		clear(&ring)
		clear(&ring_t)
		start := offsets[pi]
		count := offsets[pi + 1] - start
		// A strip welded down to a line must not acquire a ring of its own
		// when we insert the same T-junctions in both directions.
		if count < 3 {
			continue
		}
		// Insert T-junctions in edge order so both faces emit identical segments.
		for i in 0 ..< count {
			ia := indices[start + i]
			ib := indices[start + (i + 1) % count]
			a, b := pts[ia], pts[ib]
			d := b - a
			length_sq := csg_dot(d, d)
			if !(length_sq > 0) {
				continue
			}
			if len(ring) == 0 || ring[len(ring) - 1] != ia {
				append(&ring, ia)
				append(&ring_t, 0)
			}
			first := len(ring)
			clear(&cand)
			if !csg_grid_gather(grid, a, b, eps, inv_cell, &cand) {
				for qi in 0 ..< len(pts) {
					append(&cand, qi)
				}
			}
			for qi in cand {
				if qi == ia || qi == ib {
					continue
				}
				along := csg_dot(pts[qi] - a, d)
				if !(along > 0) || !(along < length_sq) {
					continue
				}
				t := along / length_sq
				offset := pts[qi] - (a + d * t)
				if csg_dot(offset, offset) > eps * eps {
					continue
				}
				j := len(ring)
				append(&ring, qi)
				append(&ring_t, t)
				for j > first && ring_t[j - 1] > t {
					ring[j] = ring[j - 1]
					ring_t[j] = ring_t[j - 1]
					j -= 1
				}
				ring[j] = qi
				ring_t[j] = t
			}
		}
		if len(ring) < 3 {
			continue
		}
		size := len(ring)
		root := csg_fan_root(ring[:], pts, p.normal, eps)
		r0: [3]f64
		first, end := 1, size - 1
		if root >= 0 {
			r0 = pts[ring[root]]
		} else {
			// A convex face with subdivisions on every side needs an interior apex.
			for id in ring {
				r0 += pts[id]
			}
			r0 = csg_snap(r0 / f64(size))
			root, first, end = 0, 0, size
		}
		for i in first ..< end {
			r1, r2 := pts[ring[(root + i) % size]], pts[ring[(root + i + 1) % size]]
			tri := [3][3]f32{
				{f32(r0[0]), f32(r0[1]), f32(r0[2])},
				{f32(r1[0]), f32(r1[1]), f32(r1[2])},
				{f32(r2[0]), f32(r2[1]), f32(r2[2])},
			}
			n := csg_cross(r1 - r0, r2 - r0)
			area4 := csg_dot(n, n)
			if !csg_finite(area4) {
				continue
			}
			max_edge_sq := max(
				csg_dot(r1 - r0, r1 - r0),
				max(csg_dot(r2 - r1, r2 - r1), csg_dot(r0 - r2, r0 - r2)),
			)
			// Relative area gate against the working tolerance instead of a hardcoded
			// 4e-18: only a triangle clearly above the quantization noise floor has a
			// meaningful orientation, and a reversed one is flipped rather than dropped.
			if area4 > 4.0 * eps * eps * max_edge_sq && csg_dot(n, p.normal) < 0 {
				tri[1], tri[2] = tri[2], tri[1]
			}
			append(&tris, tri)
		}
	}
	return tris[:]
}

csg_boolean_mesh :: proc(
	a, b: ^mesh.Tri_Mesh, op: CSG_Op, eps := 1e-7, allocator := context.allocator,
) -> (res: mesh.Tri_Mesh, err: ir.Eval_Error) {
	if !(eps > 0) || math.is_inf(eps, 0) {
		return {}, {kind = .Param_Out_Of_Range, message = "Use a finite positive Boolean tolerance."}
	}
	// Every split, clip, dedup and T-junction buffer dies with this call's arena.
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena)
	defer mem.dynamic_arena_destroy(&arena)
	scratch := mem.dynamic_arena_allocator(&arena)

	// One tolerance for both operands, bounded below by the f32 grid at their scale.
	eps_eff := csg_effective_eps(a, b, eps)
	left, right := csg_input(a, scratch), csg_input(b, scratch)
	if len(left) == 0 || len(right) == 0 {
		return {}, {kind = .Topology_Invalid, message = "Supply two nonempty meshes with valid, nondegenerate triangles."}
	}
	depth_error := ir.Eval_Error{
		kind = .Topology_Invalid, message = "Boolean exceeded 256 BSP levels. Simplify the input meshes.",
	}
	x, y: ^CSG_Node
	if !csg_build(&x, left, eps_eff, scratch) || !csg_build(&y, right, eps_eff, scratch) {
		return {}, depth_error
	}
	if op != .Union {
		csg_invert(x)
	}
	if op == .Intersect {
		csg_clip_to(y, x, eps_eff, scratch)
		csg_invert(y)
		csg_clip_to(x, y, eps_eff, scratch)
		csg_clip_to(y, x, eps_eff, scratch)
	} else {
		csg_clip_to(x, y, eps_eff, scratch)
		csg_clip_to(y, x, eps_eff, scratch)
		csg_invert(y)
		csg_clip_to(y, x, eps_eff, scratch)
		csg_invert(y)
	}
	polys := make([dynamic]CSG_Poly, 0, len(left) + len(right), scratch)
	csg_all_polys(y, &polys)
	if !csg_build(&x, polys[:], eps_eff, scratch) {
		return {}, depth_error
	}
	if op != .Union {
		csg_invert(x)
	}
	clear(&polys)
	csg_all_polys(x, &polys)
	if len(polys) == 0 {
		return {}, {}
	}
	tris := csg_triangulate(polys[:], eps_eff, scratch)
	res = mesh.mesh_from_triangles(tris, allocator, true)
	if !res.watertight || !(res.volume_mm3 > 0) {
		mesh.mesh_destroy(&res)
		return {}, {kind = .Boolean_Non_Manifold, message = "Boolean could not close the result. Check winding and separate near-coincident faces."}
	}
	return res, {}
}

csg_boolean_with_provenance :: proc(
	doc: ^ir.Document, label: string, a, b: ^mesh.Tri_Mesh, op: CSG_Op,
	deps: []ir.Feature_Id = nil, eps := 1e-7, allocator := context.allocator,
) -> (res: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "Pass a document to record Boolean provenance."}
	}
	res, err = csg_boolean_mesh(a, b, op, eps, allocator)
	if err.kind != .None {
		return {}, 0, err
	}
	kinds := [CSG_Op]ir.Feature_Kind{
		.Union = .Boolean_Union, .Subtract = .Boolean_Subtract, .Intersect = .Boolean_Intersect,
	}
	inputs := make([]ir.Entity_Id, len(deps), context.temp_allocator)
	for dep, i in deps {
		inputs[i] = ir.derive_entity_id(dep, ir.ROLE_BODY, 0, 0)
	}
	fid = ir.document_add_feature(doc, label, kinds[op], {eps, 0, 0, 0, 0, 0}, deps)
	if res.tri_count > 0 {
		body := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
		ir.document_record_provenance(doc, fid, .Created, .Body, body, inputs, ir.ROLE_BODY)
	} else {
		ir.document_record_provenance(doc, fid, .Deleted, .Body, 0, inputs, ir.ROLE_BODY)
	}
	return res, fid, {}
}

// Translate in place. Translation preserves normals, signed volume and edge incidence.
csg_translate_mesh :: proc(m: ^mesh.Tri_Mesh, delta: [3]f32) {
	for i in 0 ..< len(m.vx) {
		m.vx[i] += delta[0]
		m.vy[i] += delta[1]
		m.vz[i] += delta[2]
	}
	for i in 0 ..< m.tri_count {
		m.cx[i] += delta[0]
		m.cy[i] += delta[1]
		m.cz[i] += delta[2]
	}
	m.bounds_min += delta
	m.bounds_max += delta
}
