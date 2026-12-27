package brep

import "core:math"
import "hwcad:mesh"

// Role: Scalable dual-mesh Boolean foundation: exact f64 point-in-mesh parity, exact
// triangle-triangle intersection segments, and a dual-BVH broad phase that replaces the
// face-plane BSP CSG path (hard 256-level depth ceiling, falls over on dense spheres/gears/gyroids).
// Wiring: Consumes mesh.Tri_Mesh + mesh.BVH (mesh/bvh.odin); feeds future BSP-free CSG
// split-and-classify pipelines. No recursion: both traversals use explicit fixed stacks.
//
// Precision: every predicate (plane side tests, intersection line, interval clip) runs in f64.
// f32 is only the storage format of the input mesh, so mm-scale facets keep full predicate
// accuracy and tangencies degrade to "no clean segment" instead of false crossings.

Tri_Segment_Hit :: struct {
	tri_a: int,
	tri_b: int,
	p0:    [3]f64,
	p1:    [3]f64,
}

// Ray-parity is bounded so a numerically degenerate ray can never spin forever. Reaching the cap
// means the vote is TRUNCATED, not "outside": bvb_ray_parity then reports complete=false and
// point_in_mesh_bvh refuses to count an incomplete ray as a confident verdict in either direction.
BVB_MAX_CROSSINGS :: 256
// Node-pair stack: the dual traversal descends at most BVH_MAX_DEPTH (64) levels per tree, so a
// few hundred slots suffice. The cap is generous and overflow is checked, never assumed.
BVB_PAIR_STACK :: 4096

@(private = "file")
bvb_sub :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

@(private = "file")
bvb_add :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] + b[0], a[1] + b[1], a[2] + b[2]}
}

@(private = "file")
bvb_scale :: #force_inline proc(v: [3]f64, s: f64) -> [3]f64 {
	return [3]f64{v[0] * s, v[1] * s, v[2] * s}
}

@(private = "file")
bvb_dot :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
bvb_cross :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

@(private = "file")
bvb_len :: #force_inline proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
}

@(private = "file")
bvb_to_f32 :: #force_inline proc(v: [3]f64) -> [3]f32 {
	return [3]f32{f32(v[0]), f32(v[1]), f32(v[2])}
}

// Gathers one triangle of the SoA mesh as f64 vertices. Returns ok=false so callers can skip the
// triangle when the index buffer is short or any index falls outside the vertex range, instead of
// silently clamping to vertex 0 and fabricating geometry from a corrupt mesh.
@(private = "file")
bvb_tri_verts :: proc(m: ^mesh.Tri_Mesh, tri: int) -> ([3][3]f64, bool) {
	vcount := min(len(m.vx), min(len(m.vy), len(m.vz)))
	if vcount == 0 || tri < 0 || tri * 3 + 2 >= len(m.idx) {
		return [3][3]f64{}, false
	}
	out: [3][3]f64
	for k in 0 ..< 3 {
		vi := int(m.idx[tri * 3 + k])
		if vi >= vcount {
			return [3][3]f64{}, false
		}
		out[k] = [3]f64{f64(m.vx[vi]), f64(m.vy[vi]), f64(m.vz[vi])}
	}
	return out, true
}

// Arithmetic centroid of one triangle (identical to the mean of the three corners, computed from the
// index buffer so it stays valid when the cached cx/cy/cz arrays are absent). ok=false when the
// triangle's indices are invalid (see bvb_tri_verts).
@(private = "file")
bvb_tri_centroid :: proc(m: ^mesh.Tri_Mesh, tri: int) -> ([3]f64, bool) {
	v, ok := bvb_tri_verts(m, tri)
	if !ok {
		return [3]f64{}, false
	}
	return [3]f64{
		(v[0][0] + v[1][0] + v[2][0]) / 3.0,
		(v[0][1] + v[1][1] + v[2][1]) / 3.0,
		(v[0][2] + v[1][2] + v[2][2]) / 3.0,
	}, true
}

// One parity vote: an odd number of crossings along `dir` means `pt` is inside a closed mesh.
// The ray is advanced past each hit (plus a `skip_tri` guard) so coplanar or grazing facets cannot
// re-report the same triangle and flip the parity. The advance step is scaled by the origin's
// coordinate magnitude: at mm-scale coordinates an eps-sized nudge would be rounded away by the
// f32 narrowing of the next ray origin, re-hitting the same triangle until the cap. `complete` is
// false when the crossing cap was hit, in which case the count is truncated and must not be
// trusted as an inside/outside verdict.
@(private = "file")
bvb_ray_parity :: proc(b: ^mesh.BVH, m: ^mesh.Tri_Mesh, pt, dir: [3]f64, eps: f64) -> (bool, bool) {
	orig := pt
	last_tri := max(u32)
	count := 0
	for _ in 0 ..< BVB_MAX_CROSSINGS {
		hit := mesh.bvh_ray_nearest(
			b,
			m,
			bvb_to_f32(orig),
			bvb_to_f32(dir),
			max_t = f32(1e30),
			skip_tri = last_tri,
		)
		if !hit.hit {
			break
		}
		count += 1
		last_tri = hit.tri
		mag := max(math.abs(orig[0]), max(math.abs(orig[1]), math.abs(orig[2])))
		step := max(eps, mag * 1e-5)
		orig = bvb_add(orig, bvb_scale(dir, f64(hit.t) + step))
	}
	// Reaching the cap means the final iteration still found a hit, so further crossings may
	// exist: the parity count is truncated and the vote is incomplete.
	return count % 2 == 1, count < BVB_MAX_CROSSINGS
}

// Exact f64 ray-parity point-in-mesh classifier using 3 skewed ray directions
// with majority vote (robust against coplanar/grazing rays and silhouette edges).
// Rays that hit the crossing cap (incomplete vote) are skipped rather than counted as a
// confident outside, so a numerically degenerate ray cannot silently flip the result.
point_in_mesh_bvh :: proc(
	b: ^mesh.BVH,
	m: ^mesh.Tri_Mesh,
	pt: [3]f64,
) -> bool {
	if b == nil || m == nil || m.tri_count <= 0 || b.nodes_used == 0 {
		return false
	}
	// Reject truncated or inconsistent meshes up front: traversal must never index past the end
	// of the index buffer or read mismatched vertex streams.
	if len(m.idx) < m.tri_count * 3 || len(m.vx) != len(m.vy) || len(m.vy) != len(m.vz) {
		return false
	}
	// Irrational-slope directions: no shared axis, no rational-ratio pairs, so the three rays cannot
	// all land on the same facet plane or the same silhouette edge of a tessellated primitive.
	dirs := [3][3]f64{
		{0.8923, 0.3117, 0.3264},
		{-0.2719, 0.9142, 0.3005},
		{0.1841, -0.4021, 0.8969},
	}
	votes := 0
	decided := 0
	for dir in dirs {
		inside, complete := bvb_ray_parity(b, m, pt, dir, 1e-9)
		if !complete {
			continue
		}
		decided += 1
		if inside {
			votes += 1
		}
	}
	// Majority of the rays that produced a complete vote (with all 3 complete this is the
	// original votes >= 2 rule).
	return votes * 2 > decided
}

// True when all three vertices sit strictly on one side of the plane (n, p) by more than `eps`.
@(private = "file")
bvb_strictly_one_side :: proc(v: [3][3]f64, n, p: [3]f64, eps: f64) -> bool {
	above := true
	below := true
	for i in 0 ..< 3 {
		d := bvb_dot(n, bvb_sub(v[i], p))
		if d <= eps {
			above = false
		}
		if d >= -eps {
			below = false
		}
		if !above && !below {
			return false
		}
	}
	return above || below
}

// Clips triangle `v` against the plane (n_other, p_other) and returns the parameter interval of the
// resulting (planar) segment mapped onto the intersection line (q, l). Vertices lying on the plane
// within `eps` are included directly; a fully coplanar triangle reports ok=false because its
// "segment" is a 2D area, which callers must handle as an overlap rather than a crossing.
@(private = "file")
bvb_clip_interval :: proc(
	v: [3][3]f64,
	n_other, p_other, q, l: [3]f64,
	eps: f64,
) -> (lo, hi: f64, ok: bool) {
	d: [3]f64
	on_plane := 0
	for i in 0 ..< 3 {
		d[i] = bvb_dot(n_other, bvb_sub(v[i], p_other))
		if math.abs(d[i]) <= eps {
			on_plane += 1
		}
	}
	if on_plane == 3 {
		return 0, 0, false
	}
	us: [6]f64
	cnt := 0
	for i in 0 ..< 3 {
		j := (i + 1) % 3
		// Only true straddles produce an interior point; endpoints on the plane come from the loop below.
		if (d[i] < 0 && d[j] > 0) || (d[i] > 0 && d[j] < 0) {
			s := d[i] / (d[i] - d[j])
			pt := bvb_add(v[i], bvb_scale(bvb_sub(v[j], v[i]), s))
			us[cnt] = bvb_dot(bvb_sub(pt, q), l)
			cnt += 1
		}
	}
	for i in 0 ..< 3 {
		if math.abs(d[i]) <= eps {
			us[cnt] = bvb_dot(bvb_sub(v[i], q), l)
			cnt += 1
		}
	}
	if cnt == 0 {
		return 0, 0, false
	}
	lo = us[0]
	hi = us[0]
	for i in 1 ..< cnt {
		lo = min(lo, us[i])
		hi = max(hi, us[i])
	}
	return lo, hi, true
}

// Exact f64 non-coplanar triangle-triangle intersection segment (returns ok=false
// for disjoint, coplanar, or single-point grazing contacts).
tri_tri_intersection_segment :: proc(
	a0, a1, a2: [3]f64,
	b0, b1, b2: [3]f64,
	eps := 1e-9,
) -> (p0, p1: [3]f64, ok: bool) {
	va := [3][3]f64{a0, a1, a2}
	vb := [3][3]f64{b0, b1, b2}

	// Dimensionless floor for sin^2 of the angle between two unit normals
	// (det = 1 - (ua.ub)^2 = |ua x ub|^2). Explicit and dimensionless: comparing it against a
	// length-typed eps would be dimensionally incoherent.
	SIN_MIN_SQ :: 1e-18

	na := bvb_cross(bvb_sub(a1, a0), bvb_sub(a2, a0))
	nb := bvb_cross(bvb_sub(b1, b0), bvb_sub(b2, b0))
	la := bvb_len(na)
	lb := bvb_len(nb)
	// |n| = |e1| * |e2| * sin(theta) carries units of length^2, so the degeneracy floor must be
	// eps (a length) times the triangle's own edge scale to stay dimensionally coherent.
	ea := max(bvb_len(bvb_sub(a1, a0)), max(bvb_len(bvb_sub(a2, a1)), bvb_len(bvb_sub(a0, a2))))
	eb := max(bvb_len(bvb_sub(b1, b0)), max(bvb_len(bvb_sub(b2, b1)), bvb_len(bvb_sub(b0, b2))))
	if la <= eps * ea || lb <= eps * eb { // degenerate (zero-area) input triangle
		return
	}
	ua := bvb_scale(na, 1.0 / la)
	ub := bvb_scale(nb, 1.0 / lb)

	// Separating-plane rejection: both triangles must straddle the other's plane.
	if bvb_strictly_one_side(vb, ua, a0, eps) {
		return
	}
	if bvb_strictly_one_side(va, ub, b0, eps) {
		return
	}

	lraw := bvb_cross(ua, ub)
	k := bvb_dot(ua, ub)
	// det = |ua x ub|^2 for unit normals: the dimensionless sin^2 of the inter-plane angle.
	det := 1.0 - k * k
	if det <= SIN_MIN_SQ {
		// Parallel planes: coplanar overlap or no contact, never a clean segment.
		return
	}
	ll := bvb_len(lraw)
	l := bvb_scale(lraw, 1.0 / ll)

	// Point on both planes, minimal norm: x = alpha * ua + beta * ub (the line direction is
	// orthogonal to both unit normals, so {ua, ub, l} is an orthogonal basis).
	c1 := bvb_dot(ua, a0)
	c2 := bvb_dot(ub, b0)
	q := bvb_add(
		bvb_scale(ua, (c1 - k * c2) / det),
		bvb_scale(ub, (c2 - k * c1) / det),
	)

	ta0, ta1, ok_a := bvb_clip_interval(va, ub, b0, q, l, eps)
	if !ok_a {
		return
	}
	tb0, tb1, ok_b := bvb_clip_interval(vb, ua, a0, q, l, eps)
	if !ok_b {
		return
	}

	lo := max(ta0, tb0)
	hi := min(ta1, tb1)
	if hi - lo <= eps { // grazing / single-point contact
		return
	}
	return bvb_add(q, bvb_scale(l, lo)), bvb_add(q, bvb_scale(l, hi)), true
}

// Dual-BVH broad-phase + exact f64 segment extraction across arbitrarily large meshes
// (O((N+K) log N), zero BSP depth limit). Caller owns returned slice.
extract_boolean_intersection_segments :: proc(
	a: ^mesh.Tri_Mesh,
	bvh_a: ^mesh.BVH,
	b: ^mesh.Tri_Mesh,
	bvh_b: ^mesh.BVH,
	eps := 1e-9,
	allocator := context.allocator,
) -> []Tri_Segment_Hit {
	if a == nil || b == nil || bvh_a == nil || bvh_b == nil {
		return nil
	}
	ta := a.tri_count
	tb := b.tri_count
	if ta <= 0 || tb <= 0 || bvh_a.nodes_used == 0 || bvh_b.nodes_used == 0 {
		return nil
	}
	if len(a.idx) < ta * 3 || len(b.idx) < tb * 3 ||
	   len(bvh_a.nodes) == 0 || len(bvh_b.nodes) == 0 {
		return nil
	}

	hits := make([dynamic]Tri_Segment_Hit, 0, 64, allocator)

	// f32(eps) rounds away to nothing once node coordinates reach ~1e7 * eps (f32 carries only
	// ~7 decimal digits), silently disabling the broad-phase tolerance at mm scale. Scale the pad
	// with the larger of the two root extents so it survives f32 narrowing.
	ra := bvh_a.nodes[0]
	rb := bvh_b.nodes[0]
	max_extent := max(
		max(ra.bmax[0] - ra.bmin[0], max(ra.bmax[1] - ra.bmin[1], ra.bmax[2] - ra.bmin[2])),
		max(rb.bmax[0] - rb.bmin[0], max(rb.bmax[1] - rb.bmin[1], rb.bmax[2] - rb.bmin[2])),
	)
	pad := f32(max(eps, 1e-6 * f64(max_extent)))

	// Explicit node-pair stack (no recursion): each entry is (node in A, node in B).
	stack: [BVB_PAIR_STACK][2]u32
	sp := 0
	stack[sp] = {0, 0}
	sp += 1
	for sp > 0 {
		sp -= 1
		pa := stack[sp][0]
		pb := stack[sp][1]
		na := &bvh_a.nodes[pa]
		nb := &bvh_b.nodes[pb]
		if !mesh.aabb_overlap(na.bmin, na.bmax, nb.bmin, nb.bmax, pad) {
			continue
		}
		a_leaf := na.tri_count > 0
		b_leaf := nb.tri_count > 0
		if a_leaf && b_leaf {
			for i in 0 ..< int(na.tri_count) {
				tri_a := int(bvh_a.tri_indices[int(na.left_first) + i])
				if tri_a >= ta {
					continue
				}
				va, ok_va := bvb_tri_verts(a, tri_a)
				if !ok_va {
					continue
				}
				for j in 0 ..< int(nb.tri_count) {
					tri_b := int(bvh_b.tri_indices[int(nb.left_first) + j])
					if tri_b >= tb {
						continue
					}
					vb, ok_vb := bvb_tri_verts(b, tri_b)
					if !ok_vb {
						continue
					}
					p0, p1, ok := tri_tri_intersection_segment(
						va[0], va[1], va[2],
						vb[0], vb[1], vb[2],
						eps,
					)
					if ok {
						append(
							&hits,
							Tri_Segment_Hit{tri_a = tri_a, tri_b = tri_b, p0 = p0, p1 = p1},
						)
					}
				}
			}
			continue
		}
		if a_leaf {
			if sp + 2 > BVB_PAIR_STACK {
				continue
			}
			stack[sp] = {pa, nb.left_first}
			sp += 1
			stack[sp] = {pa, nb.left_first + 1}
			sp += 1
			continue
		}
		if b_leaf {
			if sp + 2 > BVB_PAIR_STACK {
				continue
			}
			stack[sp] = {na.left_first, pb}
			sp += 1
			stack[sp] = {na.left_first + 1, pb}
			sp += 1
			continue
		}
		if sp + 4 > BVB_PAIR_STACK {
			continue
		}
		for ca in 0 ..< 2 {
			for cb in 0 ..< 2 {
				stack[sp] = {na.left_first + u32(ca), nb.left_first + u32(cb)}
				sp += 1
			}
		}
	}
	return hits[:]
}

// Classifies every triangle of mesh `a` that does NOT intersect mesh `b` into
// `inside` / `outside` by testing its centroid with point_in_mesh_bvh(bvh_b, b, c).
// Together with `extract_boolean_intersection_segments`, provides the full
// scalable dual-mesh boolean split-and-classify pipeline.
//
// C1 (coplanar overlap) is deliberately NOT marked as crossing here: coplanar pairs are excluded
// from segment extraction (tri_tri_intersection_segment returns ok=false when on_plane == 3) and
// are resolved downstream by the dedicated 2-probe coplanar classification in bvh_bool_split.odin.
// Marking them here would double-handle those pairs and change the inside/outside/crossing
// partition that the chained-coplanar-boxes parity tests depend on. Deferred until a dedicated
// coplanar overlap predicate (e.g. tri_tri_overlaps_coplanar) lands with its own tests.
classify_non_crossing_tris :: proc(
	a: ^mesh.Tri_Mesh,
	b: ^mesh.Tri_Mesh,
	bvh_b: ^mesh.BVH,
	crossing_hits: []Tri_Segment_Hit,
	swap_role := false, // false: use hit.tri_a; true: use hit.tri_b
	allocator := context.allocator,
) -> (inside_tris: []int, outside_tris: []int, crossing_tris: []int) {
	tc := 0
	if a != nil {
		tc = a.tri_count
	}
	if a == nil || b == nil || bvh_b == nil || tc <= 0 || len(a.idx) < tc * 3 {
		return nil, nil, nil
	}

	// Scratch crossing mask shares the caller's allocator (never context.temp_allocator, which the
	// caller may never clear) and is always released before returning.
	mask := make([]bool, tc, allocator)
	defer delete(mask, allocator)

	for h in crossing_hits {
		idx := h.tri_b if swap_role else h.tri_a
		if idx >= 0 && idx < tc {
			mask[idx] = true
		}
	}

	// Small initial caps: sizing all three lists at tc upfront costs 3*tc*size_of(int) bytes even
	// when the classification is heavily skewed (typically almost everything lands in one list).
	init_cap := min(tc, 64)
	inside := make([dynamic]int, 0, init_cap, allocator)
	outside := make([dynamic]int, 0, init_cap, allocator)
	crossing := make([dynamic]int, 0, init_cap, allocator)

	for t in 0 ..< tc {
		if mask[t] {
			append(&crossing, t)
			continue
		}
		c, ok := bvb_tri_centroid(a, t)
		if !ok {
			// Corrupt index entry: keep the partition total (every triangle lands in exactly one
			// list) by taking the conservative outside branch.
			append(&outside, t)
			continue
		}
		if point_in_mesh_bvh(bvh_b, b, c) {
			append(&inside, t)
		} else {
			append(&outside, t)
		}
	}
	return inside[:], outside[:], crossing[:]
}
