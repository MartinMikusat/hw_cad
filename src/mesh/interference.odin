package mesh

import "core:math"

// Role: Exact triangle-triangle and dual-BVH mesh-mesh interference queries for clash detection.
// Wiring: Consumes Tri_Mesh and BVH from mesh.odin/bvh.odin; used by DFM and assembly checks.
//
// Precision: SAT math runs in f64 so near-parallel edges on mm-scale meshes do not degrade into
// f32 cancellation noise. Degeneracy limits are relative to the participating edge/normal lengths.

Tri_Pair :: struct {
	a: u32,
	b: u32,
}

Interference_Result :: struct {
	intersects: bool,
	pairs:      []Tri_Pair,
	allocator:  type_of(context.allocator),
	truncated:  bool, // true when max_pairs was reached and more clashes may exist
}

// Relative degeneracy limits (squared). Absolute limits are meaningless across model scales.
degen_rel_edge :: 1e-12 // axis = cross(edge_a, edge_b)
degen_rel_normal :: 1e-18 // axis = cross(e1, e2) of a single triangle

interference_destroy :: proc(r: ^Interference_Result) {
	a := r.allocator
	pairs := r.pairs
	r^ = {}
	if a.procedure != nil {
		delete(pairs, a)
	}
}

aabb_overlap :: proc(a_min, a_max, b_min, b_max: [3]f32, tol: f32 = 0.0) -> bool {
	for i in 0 ..< 3 {
		if a_min[i] > b_max[i] + tol || b_min[i] > a_max[i] + tol {
			return false
		}
	}
	return true
}

ivd_sub :: proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

ivd_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

ivd_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

ivd_from_f32 :: proc(v: [3]f32) -> [3]f64 {
	return [3]f64{f64(v[0]), f64(v[1]), f64(v[2])}
}

// axis_separates projects both triangles onto `axis` (not normalized) and reports a strict
// separation. Separation distances are scaled by |axis|, so the tolerance is compared as a square
// to avoid a per-axis sqrt: d > eps * |axis|  <=>  d > 0 && d*d > eps*eps*len_sq.
// `degen_sq` is the relative degeneracy limit for this axis (caller supplies len_a_sq * len_b_sq scale).
axis_separates :: proc(
	axis: [3]f64,
	a0, a1, a2: [3]f64,
	b0, b1, b2: [3]f64,
	eps: f64,
	degen_sq: f64,
) -> bool {
	len_sq := ivd_dot(axis, axis)
	if len_sq <= degen_sq {
		return false
	}

	ad0 := f64(0.0)
	ad1 := ivd_dot(ivd_sub(a1, a0), axis)
	ad2 := ivd_dot(ivd_sub(a2, a0), axis)
	bd0 := ivd_dot(ivd_sub(b0, a0), axis)
	bd1 := ivd_dot(ivd_sub(b1, a0), axis)
	bd2 := ivd_dot(ivd_sub(b2, a0), axis)

	amin := min(ad0, min(ad1, ad2))
	amax := max(ad0, max(ad1, ad2))
	bmin := min(bd0, min(bd1, bd2))
	bmax := max(bd0, max(bd1, bd2))

	tol_sq := eps * eps * len_sq
	d0 := bmin - amax
	if d0 > 0.0 && d0 * d0 > tol_sq {
		return true
	}
	d1 := amin - bmax
	return d1 > 0.0 && d1 * d1 > tol_sq
}

// tri_tri_intersect uses a separating-axis test: 2 face normals + 9 edge-pair cross products,
// with an in-plane edge-normal fallback for coplanar triangles. All SAT math is f64.
tri_tri_intersect :: proc(
	a0_in, a1_in, a2_in, b0_in, b1_in, b2_in: [3]f32,
	eps_in: f32 = 1e-6,
) -> bool {
	a0 := ivd_from_f32(a0_in)
	a1 := ivd_from_f32(a1_in)
	a2 := ivd_from_f32(a2_in)
	b0 := ivd_from_f32(b0_in)
	b1 := ivd_from_f32(b1_in)
	b2 := ivd_from_f32(b2_in)
	eps := f64(eps_in)

	ea := [3][3]f64{ivd_sub(a1, a0), ivd_sub(a2, a1), ivd_sub(a0, a2)}
	eb := [3][3]f64{ivd_sub(b1, b0), ivd_sub(b2, b1), ivd_sub(b0, b2)}
	ea_sq := [3]f64{ivd_dot(ea[0], ea[0]), ivd_dot(ea[1], ea[1]), ivd_dot(ea[2], ea[2])}
	eb_sq := [3]f64{ivd_dot(eb[0], eb[0]), ivd_dot(eb[1], eb[1]), ivd_dot(eb[2], eb[2])}

	na := ivd_cross(ea[0], ea[1])
	nb := ivd_cross(eb[0], eb[1])
	// Relative degeneracy: |e1 x e2|^2 <= 1e-18 * |e1|^2 * |e2|^2 means (near) collinear edges.
	has_na := ivd_dot(na, na) > degen_rel_normal * ea_sq[0] * ea_sq[1]
	has_nb := ivd_dot(nb, nb) > degen_rel_normal * eb_sq[0] * eb_sq[1]
	// A zero-area (collinear) triangle has no surface to cross: skipping its face-normal axis would
	// let every remaining axis report "no separation" and turn the sliver into a false-positive
	// clash with everything its AABB touches, so reject it outright.
	if !has_na || !has_nb {
		return false
	}

	if has_na {
		inv := 1.0 / math.sqrt(ivd_dot(na, na))
		na = [3]f64{na[0] * inv, na[1] * inv, na[2] * inv}
	}
	if has_nb {
		inv := 1.0 / math.sqrt(ivd_dot(nb, nb))
		nb = [3]f64{nb[0] * inv, nb[1] * inv, nb[2] * inv}
	}

	db0 := f64(0.0)
	db1 := f64(0.0)
	db2 := f64(0.0)
	da0 := f64(0.0)
	da1 := f64(0.0)
	da2 := f64(0.0)

	// Face-normal axes: the vertex projections on a triangle's own plane normal are all zero, so
	// the sign tests below are exactly the SAT separation tests for `na` and `nb` (no duplicates).
	if has_na {
		db0 = ivd_dot(ivd_sub(b0, a0), na)
		db1 = ivd_dot(ivd_sub(b1, a0), na)
		db2 = ivd_dot(ivd_sub(b2, a0), na)
		if (db0 > eps && db1 > eps && db2 > eps) || (db0 < -eps && db1 < -eps && db2 < -eps) {
			return false
		}
	}
	if has_nb {
		da0 = ivd_dot(ivd_sub(a0, b0), nb)
		da1 = ivd_dot(ivd_sub(a1, b0), nb)
		da2 = ivd_dot(ivd_sub(a2, b0), nb)
		if (da0 > eps && da1 > eps && da2 > eps) || (da0 < -eps && da1 < -eps && da2 < -eps) {
			return false
		}
	}

	coplanar := has_na && has_nb
	if coplanar {
		if abs(db0) > eps ||
		   abs(db1) > eps ||
		   abs(db2) > eps ||
		   abs(da0) > eps ||
		   abs(da1) > eps ||
		   abs(da2) > eps {
			coplanar = false
		}
	}

	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			axis := ivd_cross(ea[i], eb[j])
			if axis_separates(axis, a0, a1, a2, b0, b1, b2, eps, degen_rel_edge * ea_sq[i] * eb_sq[j]) {
				return false
			}
		}
	}

	if coplanar {
		// `na` is unit length here, so |ea[i] x na|^2 scales with |ea[i]|^2 only.
		for i in 0 ..< 3 {
			axis_a := ivd_cross(ea[i], na)
			if axis_separates(axis_a, a0, a1, a2, b0, b1, b2, eps, degen_rel_edge * ea_sq[i]) {
				return false
			}
			axis_b := ivd_cross(eb[i], na)
			if axis_separates(axis_b, a0, a1, a2, b0, b1, b2, eps, degen_rel_edge * eb_sq[i]) {
				return false
			}
		}
	}
	return true
}

// tri_is_finite reports whether all three vertices are finite. A NaN/Inf vertex would make every
// SAT comparison fall through (NaN compares false everywhere), turning a corrupt triangle into a
// false-positive clash, so such triangles are skipped by the narrow phase.
tri_is_finite :: #force_inline proc(p0, p1, p2: [3]f32) -> bool {
	for i in 0 ..< 3 {
		if !is_finite_f32(p0[i]) || !is_finite_f32(p1[i]) || !is_finite_f32(p2[i]) {
			return false
		}
	}
	return true
}

// mesh_tri_verts_checked resolves one triangle to world-space vertices and reports whether the
// triangle is well formed. H3: every index access is bounds-checked against the *vertex* count
// (min of the three SoA arrays) and against `len(idx)`, so malformed meshes can never read out of
// bounds; an out-of-range index makes the triangle invalid instead of corrupting geometry.
mesh_tri_verts_checked :: proc(
	m: ^Tri_Mesh,
	tri: u32,
	offset: [3]f32,
) -> (
	p0, p1, p2: [3]f32,
	ok: bool,
) {
	if m == nil {
		return {}, {}, {}, false
	}
	vcount := min(len(m.vx), min(len(m.vy), len(m.vz)))
	if vcount <= 0 {
		return {}, {}, {}, false
	}
	base := int(tri) * 3
	if base < 0 || base + 2 >= len(m.idx) {
		return {}, {}, {}, false
	}
	i0 := int(m.idx[base + 0])
	i1 := int(m.idx[base + 1])
	i2 := int(m.idx[base + 2])
	if i0 >= vcount || i1 >= vcount || i2 >= vcount {
		return {}, {}, {}, false // malformed index: skip this triangle
	}
	p0 = [3]f32{m.vx[i0] + offset[0], m.vy[i0] + offset[1], m.vz[i0] + offset[2]}
	p1 = [3]f32{m.vx[i1] + offset[0], m.vy[i1] + offset[1], m.vz[i1] + offset[2]}
	p2 = [3]f32{m.vx[i2] + offset[0], m.vy[i2] + offset[1], m.vz[i2] + offset[2]}
	return p0, p1, p2, true
}

mesh_tri_verts :: proc(
	m: ^Tri_Mesh,
	tri: u32,
	offset := [3]f32{0, 0, 0},
) -> ([3]f32, [3]f32, [3]f32) {
	p0, p1, p2, _ := mesh_tri_verts_checked(m, tri, offset)
	return p0, p1, p2
}

// tri_aabb_reject is the cheap f32 pre-filter in front of the 13-axis f64 SAT: the two triangle
// AABBs (expanded by `tol`) must overlap for the triangles to possibly touch.
tri_aabb_reject :: #force_inline proc(
	a0, a1, a2, b0, b1, b2: [3]f32,
	tol: f32,
) -> bool {
	a_min := [3]f32{min(a0[0], min(a1[0], a2[0])), min(a0[1], min(a1[1], a2[1])), min(a0[2], min(a1[2], a2[2]))}
	a_max := [3]f32{max(a0[0], max(a1[0], a2[0])), max(a0[1], max(a1[1], a2[1])), max(a0[2], max(a1[2], a2[2]))}
	b_min := [3]f32{min(b0[0], min(b1[0], b2[0])), min(b0[1], min(b1[1], b2[1])), min(b0[2], min(b1[2], b2[2]))}
	b_max := [3]f32{max(b0[0], max(b1[0], b2[0])), max(b0[1], max(b1[1], b2[1])), max(b0[2], max(b1[2], b2[2]))}
	return aabb_overlap(a_min, a_max, b_min, b_max, tol)
}

// child_ok validates a descent target before it is pushed: a child must be strictly deeper than its
// parent in the flat node arena (BVH build appends children after the parent) and inside the used
// range. This also stops corrupt trees whose interior node has left_first == 0 from re-pushing the
// root and looping forever.
child_ok :: #force_inline proc(child, parent, nodes_used_count: u32) -> bool {
	return child > parent && child < nodes_used_count
}

// model_extent measures the largest world-space AABB side of both BVH roots (plus the applied
// offset) so the SAT epsilon can scale with the model instead of being a fixed absolute constant.
// It also reports `max_abs`, the largest coordinate magnitude of either root AABB (offset applied
// to B): the epsilon must scale with the *world position* of the geometry too, because f32 loses
// absolute precision as coordinates grow away from the origin.
model_extent :: proc(bvh_a, bvh_b: ^BVH, offset_b: [3]f32) -> (ext: f32, max_abs: f32) {
	ext = 0
	max_abs = 0
	ra := bvh_a.nodes[0]
	rb := bvh_b.nodes[0]
	for i in 0 ..< 3 {
		ext = max(ext, ra.bmax[i] - ra.bmin[i])
		max_abs = max(max_abs, max(abs(ra.bmin[i]), abs(ra.bmax[i])))
	}
	rb_min := [3]f32{
		rb.bmin[0] + offset_b[0],
		rb.bmin[1] + offset_b[1],
		rb.bmin[2] + offset_b[2],
	}
	rb_max := [3]f32{
		rb.bmax[0] + offset_b[0],
		rb.bmax[1] + offset_b[1],
		rb.bmax[2] + offset_b[2],
	}
	for i in 0 ..< 3 {
		ext = max(ext, rb_max[i] - rb_min[i])
		max_abs = max(max_abs, max(abs(rb_min[i]), abs(rb_max[i])))
	}
	// The offset itself can move the whole model far from the origin even for a tiny AABB.
	for i in 0 ..< 3 {
		max_abs = max(max_abs, abs(offset_b[i]))
	}
	return ext, max_abs
}

// Dual-BVH DFS stack depth: each level pushes up to 2 children per tree, so a descent of at most
// BVH_MAX_DEPTH levels needs 2 * BVH_MAX_DEPTH + 2 node pairs (root included).
IVD_PAIR_STACK :: 2 * BVH_MAX_DEPTH + 2

// ivd_stack_push appends a node pair to the fixed DFS stack. The stack is sized to the maximum
// reachable descent depth, so a full stack can only mean a corrupt tree: the pair is dropped
// instead of overflowing the array.
ivd_stack_push :: #force_inline proc(stack: ^[IVD_PAIR_STACK][2]u32, sp: ^int, v: [2]u32) {
	if sp^ < IVD_PAIR_STACK {
		stack[sp^] = v
		sp^ += 1
	}
}

// ivd_share_two_verts reports whether two triangles share at least two vertex indices, i.e. they
// are edge-adjacent (or the same face). Such faces meet along a shared edge by construction and
// must never be reported as a self-collision clash.
ivd_share_two_verts :: proc(m: ^Tri_Mesh, ta, tb: u32) -> bool {
	ba := int(ta) * 3
	bb := int(tb) * 3
	if ba < 0 || bb < 0 || ba + 2 >= len(m.idx) || bb + 2 >= len(m.idx) {
		return false // malformed index range: let the narrow phase decide
	}
	shared := 0
	for k in 0 ..< 3 {
		va := m.idx[ba + k]
		for n in 0 ..< 3 {
			if va == m.idx[bb + n] {
				shared += 1
				break
			}
		}
	}
	return shared >= 2
}

bvh_interference :: proc(
	bvh_a: ^BVH,
	mesh_a: ^Tri_Mesh,
	bvh_b: ^BVH,
	mesh_b: ^Tri_Mesh,
	offset_b := [3]f32{0, 0, 0},
	max_pairs := 1024,
	tol: f32 = 0.0,
	allocator := context.allocator,
) -> Interference_Result {
	r := Interference_Result{allocator = allocator}
	// L1: nil-pointer guard (a nil caller operand must be an empty query, never a crash).
	if bvh_a == nil || bvh_b == nil || mesh_a == nil || mesh_b == nil {
		return r
	}
	if len(bvh_a.nodes) == 0 || len(bvh_b.nodes) == 0 || len(bvh_a.tri_indices) == 0 || len(bvh_b.tri_indices) == 0 || max_pairs <= 0 {
		return r
	}

	// H4: a non-finite offset or tolerance would make every AABB/SAT comparison NaN (always false),
	// silently reporting no separation and therefore false-positive clashes. Reject the query.
	if !is_finite_f32(tol) || !is_finite_f32(offset_b[0]) || !is_finite_f32(offset_b[1]) || !is_finite_f32(offset_b[2]) {
		return r
	}
	// L3: negative clearance tolerance has no meaning; clamp instead of shrinking AABBs.
	tol_clear := tol if tol > 0.0 else f32(0.0)

	// L2: the hit buffer is allocated lazily on the first clash (most queries have zero pairs),
	// with a modest initial capacity so the hot loop still avoids per-hit reallocation.
	pairs: [dynamic]Tri_Pair
	pairs_live := false

	// H4: a poisoned root AABB means the tree geometry is already NaN/Inf; every AABB and SAT test
	// below would compare false and report clashes, so reject the query up front.
	root_a := bvh_a.nodes[0]
	root_b := bvh_b.nodes[0]
	root_ok := true
	for i in 0 ..< 3 {
		if !is_finite_f32(root_a.bmin[i]) ||
		   !is_finite_f32(root_a.bmax[i]) ||
		   !is_finite_f32(root_b.bmin[i]) ||
		   !is_finite_f32(root_b.bmax[i]) {
			root_ok = false
			break
		}
	}
	if !root_ok {
		return r
	}

	// SAT epsilon: scale-aware in both model size and world-position magnitude (f32 ULP at ~1000 mm
	// is ~1e-4, so a fixed 1e-6 is unreliable), kept strictly separate from the AABB clearance
	// tolerance `tol`.
	ext, max_abs := model_extent(bvh_a, bvh_b, offset_b)
	tri_eps := max(f32(1e-6), 1e-8 * (ext + max_abs))
	if !is_finite_f32(tri_eps) {
		tri_eps = f32(1e-6) // H4: a poisoned root AABB must not turn the SAT tolerance into NaN
	}
	// The SAT epsilon must also honour the caller's clearance `tol`: a part closer than `tol` is a
	// clash, and SAT can only see that through a widened separation tolerance (the AABB expansion
	// above and the f32 pre-filter already use `tol_clear`).
	sat_eps := max(tri_eps, tol_clear)

	a_count := u32(len(mesh_a.idx)) / 3
	b_count := u32(len(mesh_b.idx)) / 3
	a_tri_len := u32(len(bvh_a.tri_indices))
	b_tri_len := u32(len(bvh_b.tri_indices))

	// M4: traverse only the *used* prefix of each node arena; len(nodes) may include zeroed tail
	// nodes whose (0, 0, 0) AABBs would look like real hits at the origin. A zero or
	// out-of-range `nodes_used` means the tree was never built (or is corrupt): answer "no
	// interference" instead of widening the range to the whole arena.
	a_nodes := bvh_a.nodes_used
	if a_nodes == 0 || a_nodes > u32(len(bvh_a.nodes)) {
		return r
	}
	b_nodes := bvh_b.nodes_used
	if b_nodes == 0 || b_nodes > u32(len(bvh_b.nodes)) {
		return r
	}

	// M1: a true self-comparison (same BVH, same mesh, zero offset) would otherwise report every
	// triangle as clashing with itself and each ordered pair twice. Only applied for a zero offset:
	// with a non-zero offset_b the ta == tb pair is a real geometric question, not a tautology.
	self_compare := bvh_a == bvh_b && mesh_a == mesh_b && offset_b[0] == 0 && offset_b[1] == 0 && offset_b[2] == 0

	// DFS stack: fixed-size on the call frame (IVD_PAIR_STACK covers the maximum descent depth,
	// 2 child pushes per level + root), so the traversal performs no heap/temp allocation.
	stack: [IVD_PAIR_STACK][2]u32
	sp := 0
	ivd_stack_push(&stack, &sp, [2]u32{0, 0})

	truncated := false
	for sp > 0 && !truncated {
		sp -= 1
		cur := stack[sp]
		na := cur[0]
		nb := cur[1]
		if na >= a_nodes || nb >= b_nodes {
			continue
		}

		node_a := &bvh_a.nodes[na]
		node_b := &bvh_b.nodes[nb]
		b_min := [3]f32{
			node_b.bmin[0] + offset_b[0],
			node_b.bmin[1] + offset_b[1],
			node_b.bmin[2] + offset_b[2],
		}
		b_max := [3]f32{
			node_b.bmax[0] + offset_b[0],
			node_b.bmax[1] + offset_b[1],
			node_b.bmax[2] + offset_b[2],
		}
		if !aabb_overlap(node_a.bmin, node_a.bmax, b_min, b_max, tol_clear) {
			continue
		}

		a_leaf := node_a.tri_count > 0
		b_leaf := node_b.tri_count > 0
		if a_leaf && b_leaf {
			a_start := u32(node_a.left_first)
			a_end := a_start + node_a.tri_count
			b_start := u32(node_b.left_first)
			b_end := b_start + node_b.tri_count
			if a_end > a_tri_len || b_end > b_tri_len {
				continue // malformed leaf range: never slice out of bounds
			}
			for i := a_start; i < a_end && !truncated; i += 1 {
				ta := bvh_a.tri_indices[i]
				if ta >= a_count {
					continue
				}
				a0, a1, a2, a_ok := mesh_tri_verts_checked(mesh_a, ta, [3]f32{0, 0, 0})
				if !a_ok || !tri_is_finite(a0, a1, a2) {
					continue // H4: malformed or non-finite triangle never enters SAT
				}
				for j := b_start; j < b_end; j += 1 {
					tb := bvh_b.tri_indices[j]
					if tb >= b_count {
						continue
					}
					if self_compare {
						if tb <= ta {
							continue // M1: a triangle cannot clash with itself; symmetric pair covered
						}
						if ivd_share_two_verts(mesh_a, ta, tb) {
							continue // M1: edge-adjacent faces share a seam, not a clash
						}
					}
					b0, b1, b2, b_ok := mesh_tri_verts_checked(mesh_b, tb, offset_b)
					if !b_ok || !tri_is_finite(b0, b1, b2) {
						continue // H4
					}
					if !tri_aabb_reject(a0, a1, a2, b0, b1, b2, tol_clear) {
						continue // L6: cheap f32 reject before the 13-axis f64 SAT
					}
					if tri_tri_intersect(a0, a1, a2, b0, b1, b2, sat_eps) {
						if !pairs_live {
							pairs = make([dynamic]Tri_Pair, 0, min(max_pairs, 64), allocator)
							pairs_live = true
						}
						// M5: `truncated` means "a real clash was dropped", not "the buffer is now
						// full": stop only when an *additional* clash cannot be stored.
						if len(pairs) >= max_pairs {
							truncated = true
							break
						}
						append(&pairs, Tri_Pair{a = ta, b = tb})
					}
				}
			}
		} else if a_leaf {
			left := node_b.left_first
			if child_ok(left, nb, b_nodes) && child_ok(left + 1, nb, b_nodes) {
				ivd_stack_push(&stack, &sp, [2]u32{na, left})
				ivd_stack_push(&stack, &sp, [2]u32{na, left + 1})
			}
		} else if b_leaf {
			left := node_a.left_first
			if child_ok(left, na, a_nodes) && child_ok(left + 1, na, a_nodes) {
				ivd_stack_push(&stack, &sp, [2]u32{left, nb})
				ivd_stack_push(&stack, &sp, [2]u32{left + 1, nb})
			}
		} else {
			ax := node_a.bmax[0] - node_a.bmin[0]
			ay := node_a.bmax[1] - node_a.bmin[1]
			az := node_a.bmax[2] - node_a.bmin[2]
			bx := node_b.bmax[0] - node_b.bmin[0]
			by := node_b.bmax[1] - node_b.bmin[1]
			bz := node_b.bmax[2] - node_b.bmin[2]
			area_a := ax * ay + ay * az + az * ax
			area_b := bx * by + by * bz + bz * bx
			if area_a >= area_b {
				left := node_a.left_first
				if child_ok(left, na, a_nodes) && child_ok(left + 1, na, a_nodes) {
					ivd_stack_push(&stack, &sp, [2]u32{left, nb})
					ivd_stack_push(&stack, &sp, [2]u32{left + 1, nb})
				}
			} else {
				left := node_b.left_first
				if child_ok(left, nb, b_nodes) && child_ok(left + 1, nb, b_nodes) {
					ivd_stack_push(&stack, &sp, [2]u32{na, left})
					ivd_stack_push(&stack, &sp, [2]u32{na, left + 1})
				}
			}
		}
	}

	if pairs_live {
		r.pairs = pairs[:]
	}
	r.intersects = len(r.pairs) > 0
	r.truncated = truncated
	return r
}
