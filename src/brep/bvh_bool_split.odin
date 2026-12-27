package brep

import "core:math"
import "core:slice"
import "hwcad:mesh"

// Role: Scalable dual-mesh CSG Boolean with zero BSP depth ceiling. The face-plane BSP path
// (csg.odin) refines every solid against every other plane and dies past 256 levels on dense
// spheres/gears/gyroids. This path only ever splits the triangles that actually cross:
//
//   1. Build both BVHs and extract the exact f64 crossing segments (bvh_bool.odin).
//   2. Classify every NON-crossing triangle once by exact ray-parity centroid tests.
//   3. For each crossing triangle, split it in place against the exact f64 planes of the 1..N
//      facets of the other mesh that actually hit it (a bounded convex clip list, never a tree),
//      then classify each resulting convex fragment by its own centroid parity.
//   4. Weld + heal T-junctions and hand the soup to mesh.mesh_from_triangles.
//
// Complexity: O((N + K) log N + K * m) with K crossing pairs and m opposite facets per crossing
// triangle (a handful), independent of mesh resolution. Precision: every predicate is f64; f32 is
// only the storage format of the inputs and of the emitted mesh.

// Working polygon = one convex fragment. A triangle clipped by k planes keeps at most 3 + k
// vertices; 128 handles dense 96-128 facet bores against a single coarse plate face.
BVSP_MAX_VERTS :: 128
// Upper bound on simultaneously live fragments of one crossing triangle. A triangle grazed by
// many facets cannot exceed this in practice; overflow freezes further splitting.
BVSP_MAX_POLYS :: 4096
// Inserted T-junction vertices per triangle edge (generous for 96-128 facet bores crossing a plate diagonal).
BVSP_MAX_EDGE_SPLITS :: 128
// Emitted polygon (3 corners + up to BVSP_MAX_EDGE_SPLITS inserted vertices per edge).
BVSP_MAX_POLY_IDX :: 400
// Welding grid cells across the joint span diagonal. The grid is span-derived (see grid_scale in
// bvh_csg_boolean), never a fixed absolute scale, so mm and metre parts weld identically.
BVSP_WELD_CELLS :: 1.0e5

@(private = "file")
BVSP_Poly :: struct {
	n: int,
	v: [BVSP_MAX_VERTS][3]f64,
}

@(private = "file")
BVSP_Plane :: struct {
	n: [3]f64,
	d: f64,
}

// CSR adjacency of crossing pairs: for triangle `i` the partners are
// `flat[start[i]:start[i + 1]]`.
@(private = "file")
BVSP_Adj :: struct {
	start: []int,
	flat:  []int,
	alloc: type_of(context.allocator),
}

@(private = "file")
BVSP_QP :: struct {
	x, y, z: i32,
}

@(private = "file")
BVSP_Cell :: struct {
	q:  BVSP_QP,
	vi: int,
}

@(private = "file")
BVSP_Edge_Splits :: struct {
	n: int,
	i: [BVSP_MAX_EDGE_SPLITS]int,
	t: [BVSP_MAX_EDGE_SPLITS]f64,
}

// ---------------------------------------------------------------------------------------------
// Local f64 vector helpers (bvh_bool.odin keeps its own file-private ones)
// ---------------------------------------------------------------------------------------------

@(private = "file")
bvs_sub :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

@(private = "file")
bvs_add :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] + b[0], a[1] + b[1], a[2] + b[2]}
}

@(private = "file")
bvs_scale :: #force_inline proc(v: [3]f64, s: f64) -> [3]f64 {
	return [3]f64{v[0] * s, v[1] * s, v[2] * s}
}

@(private = "file")
bvs_dot :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
bvs_cross :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

@(private = "file")
bvs_len :: #force_inline proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
}

@(private = "file")
bvs_lerp :: #force_inline proc(a, b: [3]f64, s: f64) -> [3]f64 {
	return [3]f64{
		a[0] + (b[0] - a[0]) * s,
		a[1] + (b[1] - a[1]) * s,
		a[2] + (b[2] - a[2]) * s,
	}
}

@(private = "file")
bvs_dist2 :: #force_inline proc(a, b: [3]f64) -> f64 {
	d := bvs_sub(a, b)
	return bvs_dot(d, d)
}

@(private = "file")
bvs_to_f32 :: #force_inline proc(v: [3]f64) -> [3]f32 {
	return [3]f32{f32(v[0]), f32(v[1]), f32(v[2])}
}

// core:math has no is_finite; NaN fails every comparison and the magnitude test catches +-Inf.
@(private = "file")
bvs_finite :: #force_inline proc(x: f64) -> bool {
	return x == x && math.abs(x) < math.INF_F64
}

// Triangle corners as f64, with indices clamped so a partially repaired mesh degrades into a
// degenerate (never a crashing) triangle.
@(private = "file")
bvs_tri_verts :: proc(m: ^mesh.Tri_Mesh, tri: int) -> [3][3]f64 {
	out: [3][3]f64
	if m == nil || tri < 0 || tri * 3 + 2 >= len(m.idx) {
		return out
	}
	vcount := min(len(m.vx), min(len(m.vy), len(m.vz)))
	if vcount == 0 {
		return out
	}
	for k in 0 ..< 3 {
		vi := int(m.idx[tri * 3 + k])
		if vi < 0 || vi >= vcount {
			vi = 0
		}
		out[k] = [3]f64{f64(m.vx[vi]), f64(m.vy[vi]), f64(m.vz[vi])}
	}
	return out
}

// Exact f64 facet plane (unit normal, offset from the origin).
@(private = "file")
bvs_tri_plane :: proc(v: [3][3]f64) -> (plane: BVSP_Plane, ok: bool) {
	c := bvs_cross(bvs_sub(v[1], v[0]), bvs_sub(v[2], v[0]))
	l := bvs_len(c)
	if !(l > 0) || !bvs_finite(l) {
		return {}, false
	}
	plane.n = bvs_scale(c, 1.0 / l)
	plane.d = bvs_dot(plane.n, v[0])
	return plane, true
}

// Diagonal of the joint working volume: every tolerance is expressed relative to it so mm-scale
// and metre-scale parts behave identically. It is a SPAN, not a coordinate magnitude: the same
// 10 mm box must yield the same tolerances at the origin and translated to 1e6 mm.
@(private = "file")
bvs_extent :: proc(a, b: ^mesh.Tri_Mesh) -> f64 {
	span: f64 = 1e-9
	meshes := [2]^mesh.Tri_Mesh{a, b}
	for mp in meshes {
		if mp == nil {
			continue
		}
		d := [3]f64{
			f64(mp.bounds_max[0]) - f64(mp.bounds_min[0]),
			f64(mp.bounds_max[1]) - f64(mp.bounds_min[1]),
			f64(mp.bounds_max[2]) - f64(mp.bounds_min[2]),
		}
		span = max(span, bvs_len(d))
	}
	return span
}

// Largest absolute coordinate of either mesh. Absolute f32 round-off (plane distances, ray probe
// offsets) scales with this, not with the span: at 1e6 mm the f32 storage of one input vertex is
// already ~0.06 mm away from its true position.
@(private = "file")
bvs_coord_mag :: proc(a, b: ^mesh.Tri_Mesh) -> f64 {
	mag: f64 = 0
	meshes := [2]^mesh.Tri_Mesh{a, b}
	for mp in meshes {
		if mp == nil {
			continue
		}
		for k in 0 ..< 3 {
			mag = max(mag, math.abs(f64(mp.bounds_min[k])))
			mag = max(mag, math.abs(f64(mp.bounds_max[k])))
		}
	}
	return mag
}

// Spacing of the f32 storage grid at coordinate magnitude `mag` (2^-23 relative). point_in_mesh_bvh
// casts its probe points to f32, so a probe offset below this spacing collapses both probes onto a
// single f32 point and the coplanar disambiguation degenerates into a plain interior test.
@(private = "file")
bvs_f32_ulp :: #force_inline proc(mag: f64) -> f64 {
	return max(mag, 1.0) * (1.0 / 8388608.0)
}

// Lower bound for the 2-probe offset: 64 f32 ulps of headroom keeps the outward and inward probes
// distinct after the f32 cast, which is the entire point of probing twice.
@(private = "file")
bvs_probe_floor :: proc(mag: f64) -> f64 {
	if !bvs_finite(mag) {
		return 0
	}
	return 64.0 * bvs_f32_ulp(mag)
}

// Emits one triangle unless it is degenerate (zero area loses no volume and would otherwise sew
// its three corners onto edges that no neighbour shares).
@(private = "file")
bvs_append_tri :: proc(
	dst: ^[dynamic][3][3]f64,
	p0, p1, p2: [3]f64,
	min_dbl_area: f64,
) {
	dbl := bvs_len(bvs_cross(bvs_sub(p1, p0), bvs_sub(p2, p0)))
	if !(dbl > min_dbl_area) {
		return
	}
	append(dst, [3][3]f64{p0, p1, p2})
}

// ---------------------------------------------------------------------------------------------
// Crossing-pair adjacency (CSR, one allocation per side, no per-triangle lists)
// ---------------------------------------------------------------------------------------------

@(private = "file")
bvs_build_adj :: proc(
	hits: []Tri_Segment_Hit,
	n_tris: int,
	use_b: bool,
	allocator := context.allocator,
) -> BVSP_Adj {
	adj := BVSP_Adj{alloc = allocator}
	if n_tris <= 0 {
		return adj
	}
	adj.start = make([]int, n_tris + 1, allocator)

	for h in hits {
		key := h.tri_b if use_b else h.tri_a
		if key >= 0 && key < n_tris {
			adj.start[key + 1] += 1
		}
	}
	for i in 1 ..= n_tris {
		adj.start[i] += adj.start[i - 1]
	}
	total := adj.start[n_tris]
	if total <= 0 {
		return adj
	}

	adj.flat = make([]int, total, allocator)
	cursor := make([]int, n_tris, allocator)
	defer delete(cursor, allocator)
	for i in 0 ..< n_tris {
		cursor[i] = adj.start[i]
	}
	for h in hits {
		key := h.tri_b if use_b else h.tri_a
		partner := h.tri_a if use_b else h.tri_b
		if key < 0 || key >= n_tris {
			continue
		}
		slot := cursor[key]
		if slot < adj.start[key] || slot >= adj.start[key + 1] {
			continue
		}
		adj.flat[slot] = partner
		cursor[key] = slot + 1
	}
	return adj
}

@(private = "file")
bvs_adj_destroy :: proc(adj: ^BVSP_Adj) {
	delete(adj.start, adj.alloc)
	delete(adj.flat, adj.alloc)
	adj^ = {}
}

// Splits one side's triangles into crossing and non-crossing sets from the exact crossing-pair
// mask alone. The inside/outside vote is deliberately NOT taken here: the crossing segments are
// already exact, and bvs_keep_face runs its own 2-probe ray vote for every non-crossing triangle,
// so a third 3-ray centroid vote per triangle (classify_non_crossing_tris) is pure waste.
// Both results own their storage: release them with delete(dyn_arr) on the same allocator.
@(private = "file")
bvs_partition_tris :: proc(
	hits: []Tri_Segment_Hit,
	n_tris: int,
	use_b: bool,
	allocator := context.allocator,
) -> (non_crossing: [dynamic]int, crossing: [dynamic]int) {
	if n_tris <= 0 {
		return
	}
	mask := make([]bool, n_tris, allocator)
	defer delete(mask, allocator)
	for h in hits {
		i := h.tri_b if use_b else h.tri_a
		if i >= 0 && i < n_tris {
			mask[i] = true
		}
	}
	non_crossing = make([dynamic]int, 0, n_tris, allocator)
	crossing = make([dynamic]int, 0, min(n_tris, 1024), allocator)
	for t in 0 ..< n_tris {
		if mask[t] {
			append(&crossing, t)
		} else {
			append(&non_crossing, t)
		}
	}
	return
}

// ---------------------------------------------------------------------------------------------
// Exact f64 plane clipping of one convex fragment (Sutherland-Hodgman, both sides kept)
// ---------------------------------------------------------------------------------------------

@(private = "file")
bvs_push_vert :: proc(p: ^BVSP_Poly, v: [3]f64, weld: f64) -> bool {
	if p.n > 0 {
		if bvs_dist2(p.v[p.n - 1], v) <= weld * weld {
			return true
		}
	}
	if p.n >= BVSP_MAX_VERTS {
		return false
	}
	p.v[p.n] = v
	p.n += 1
	return true
}

// Drops a duplicated closing vertex and collapses fragments with no area.
@(private = "file")
bvs_close_poly :: proc(p: ^BVSP_Poly, weld: f64) {
	if p.n >= 2 && bvs_dist2(p.v[0], p.v[p.n - 1]) <= weld * weld {
		p.n -= 1
	}
	if p.n < 3 {
		p.n = 0
	}
}

// Splits `poly` into the two closed half spaces of `plane`. `front` is the >= side, `back` the <=
// side; both keep the exact crossing points, so the fragments stay watertight against each other.
// A polygon lying wholly on one side (or wholly in the plane) is returned exactly once.
// `eps` is the span-relative split tolerance and `round_eps` the absolute f32 cancellation floor of
// a plane distance; both are folded into one snap so a near-plane vertex is never pushed into the
// front and the back fragment with opposite sub-tolerance offsets.
@(private = "file")
bvs_split_poly :: proc(
	poly: ^BVSP_Poly,
	plane: BVSP_Plane,
	eps, round_eps, weld: f64,
	front, back: ^BVSP_Poly,
) -> bool {
	front.n = 0
	back.n = 0
	n := poly.n
	if n < 3 || n > BVSP_MAX_VERTS {
		return false
	}

	tol := max(eps, round_eps)
	dists: [BVSP_MAX_VERTS]f64
	above := false
	below := false
	for i in 0 ..< n {
		d := bvs_dot(plane.n, poly.v[i]) - plane.d
		if math.abs(d) <= tol {
			// Snap once: everything inside the tolerance is exactly coplanar from here on.
			d = 0
		}
		dists[i] = d
		if d > 0 {
			above = true
		}
		if d < 0 {
			below = true
		}
	}
	if !above || !below {
		if below {
			back^ = poly^
			return true
		}
		// Above the plane, or coplanar: keep it once on the front side only, never twice.
		front^ = poly^
		return true
	}

	for i in 0 ..< n {
		j := (i + 1) % n
		di := dists[i]
		dj := dists[j]
		if di >= 0 {
			if !bvs_push_vert(front, poly.v[i], weld) {
				return false
			}
		}
		if di <= 0 {
			if !bvs_push_vert(back, poly.v[i], weld) {
				return false
			}
		}
		if (di > 0 && dj < 0) || (di < 0 && dj > 0) {
			x := bvs_lerp(poly.v[i], poly.v[j], di / (di - dj))
			if !bvs_push_vert(front, x, weld) || !bvs_push_vert(back, x, weld) {
				return false
			}
		}
	}
	return true
}

// Exact 2-probe classification along the triangle's outward unit normal. Disambiguates coplanar
// faces without heuristics:
//   (!in_out && !in_in): strictly outside
//   ( in_out &&  in_in): strictly inside
//   (!in_out &&  in_in): coplanar same normal (keep A on Union/Intersect; drop both on Subtract)
//   ( in_out && !in_in): coplanar opposite normal (drop both on Union/Intersect; keep A on Subtract)
// The ray origins are cast to f32 by point_in_mesh_bvh, so `probe` must already exceed ~64 f32 ulps
// at the working coordinate magnitude (bvs_probe_floor); otherwise both probes land on the same
// stored point and this degenerates into a single interior test.
@(private = "file")
bvs_keep_face :: proc(
	bvh_other: ^mesh.BVH,
	other: ^mesh.Tri_Mesh,
	centroid, unit_normal: [3]f64,
	op: CSG_Op,
	is_b: bool,
	probe: f64,
) -> (keep, flip: bool) {
	p_out := bvs_add(centroid, bvs_scale(unit_normal, probe))
	p_in  := bvs_sub(centroid, bvs_scale(unit_normal, probe))
	in_out := point_in_mesh_bvh(bvh_other, other, p_out)
	in_in  := point_in_mesh_bvh(bvh_other, other, p_in)
	if !in_out && !in_in {
		switch op {
		case .Union:     return true, false
		case .Subtract:  return !is_b, false
		case .Intersect: return false, false
		}
	} else if in_out && in_in {
		switch op {
		case .Union:     return false, false
		case .Subtract:  return is_b, is_b
		case .Intersect: return true, false
		}
	} else if !in_out && in_in {
		// Coplanar, same outward normal.
		switch op {
		case .Union:     return !is_b, false
		case .Subtract:  return false, false
		case .Intersect: return !is_b, false
		}
	} else {
		// Coplanar, opposite outward normal (touching seam).
		switch op {
		case .Union:     return false, false
		case .Subtract:  return !is_b, false
		case .Intersect: return false, false
		}
	}
	return false, false
}

@(private = "file")
bvs_aabb_overlap :: proc(a_lo, a_hi, b_lo, b_hi: [3]f64, pad: f64) -> bool {
	return a_lo[0] <= b_hi[0] + pad && a_hi[0] >= b_lo[0] - pad &&
	       a_lo[1] <= b_hi[1] + pad && a_hi[1] >= b_lo[1] - pad &&
	       a_lo[2] <= b_hi[2] + pad && a_hi[2] >= b_lo[2] - pad
}

@(private = "file")
bvs_tri_aabb :: proc(v: [3][3]f64) -> (lo, hi: [3]f64) {
	lo = v[0]
	hi = v[0]
	for k in 1 ..< 3 {
		for c in 0 ..< 3 {
			lo[c] = min(lo[c], v[k][c])
			hi[c] = max(hi[c], v[k][c])
		}
	}
	return lo, hi
}

@(private = "file")
bvs_poly_aabb :: proc(p: ^BVSP_Poly) -> (lo, hi: [3]f64) {
	lo = p.v[0]
	hi = p.v[0]
	for i in 1 ..< p.n {
		for c in 0 ..< 3 {
			lo[c] = min(lo[c], p.v[i][c])
			hi[c] = max(hi[c], p.v[i][c])
		}
	}
	return lo, hi
}

// Appends a fragment unless the per-triangle fragment cap is already reached. Overflow drops the
// extra fragment instead of abandoning the remaining partner planes, which would leave this
// triangle unsplit against facets it really crosses and punch a hole in the result.
@(private = "file")
bvs_append_frag :: proc(dst: ^[dynamic]BVSP_Poly, p: ^BVSP_Poly) {
	if len(dst^) >= BVSP_MAX_POLYS {
		return
	}
	append(dst, p^)
}

@(private = "file")
BVSP_Partner_Cache :: struct {
	plane: BVSP_Plane,
	lo:    [3]f64,
	hi:    [3]f64,
	state: u8, // 0 = uninitialized, 1 = valid, 2 = degenerate
}

// Splits and classifies every crossing triangle of `m` against the actual facets of `other` that
// hit it using exact 2-probe coplanar classification and partner AABB pruning.
@(private = "file")
bvs_split_crossing_side :: proc(
	m: ^mesh.Tri_Mesh,
	other: ^mesh.Tri_Mesh,
	bvh_other: ^mesh.BVH,
	adj: BVSP_Adj,
	crossing: []int,
	op: CSG_Op,
	is_b: bool,
	eps, round_eps, weld, min_dbl_area, probe: f64,
	out_tris: ^[dynamic][3][3]f64,
	allocator := context.allocator,
) {
	if len(crossing) == 0 || adj.start == nil {
		return
	}

	// Two rotating fragment buffers. The owning variables never move, so both are released
	// exactly once no matter how many times the working/target pointers below swap.
	buf_cur := make([dynamic]BVSP_Poly, 0, 8, allocator)
	buf_nxt := make([dynamic]BVSP_Poly, 0, 8, allocator)
	defer {
		delete(buf_cur)
		delete(buf_nxt)
	}
	// Cache partner facet planes and AABBs lazily so a partner referenced by many crossing
	// triangles is only unpacked and normalized once.
	partner_cache := make([]BVSP_Partner_Cache, max(other.tri_count, 0), allocator)
	defer delete(partner_cache, allocator)
	cur := &buf_cur
	nxt := &buf_nxt
	aabb_pad := max(eps * 16.0, max(round_eps, probe))

	for t in crossing {
		if t < 0 || t >= len(adj.start) - 1 {
			continue
		}
		lo := adj.start[t]
		hi := adj.start[t + 1]
		if hi <= lo {
			continue
		}

		v := bvs_tri_verts(m, t)
		src_plane, has_src_plane := bvs_tri_plane(v)
		if !has_src_plane {
			continue
		}
		seed: BVSP_Poly
		seed.n = 3
		seed.v[0] = v[0]
		seed.v[1] = v[1]
		seed.v[2] = v[2]
		clear(cur)
		clear(nxt)
		append(cur, seed)

		partners := adj.flat[lo:hi]
		for p in partners {
			// Bounded work per crossing triangle: nothing left to split, so stop early.
			if len(cur^) == 0 {
				break
			}
			if p < 0 || p >= len(partner_cache) {
				continue
			}
			pc := &partner_cache[p]
			if pc.state == 0 {
				pv := bvs_tri_verts(other, p)
				pl, has_plane := bvs_tri_plane(pv)
				if has_plane {
					pc.plane = pl
					pc.lo, pc.hi = bvs_tri_aabb(pv)
					pc.state = 1
				} else {
					pc.state = 2
				}
			}
			if pc.state != 1 {
				continue
			}
			plane := pc.plane
			p_lo := pc.lo
			p_hi := pc.hi
			clear(nxt)
			for &frag in cur^ {
				f_lo, f_hi := bvs_poly_aabb(&frag)
				if !bvs_aabb_overlap(f_lo, f_hi, p_lo, p_hi, aabb_pad) {
					bvs_append_frag(nxt, &frag)
					continue
				}
				front, back: BVSP_Poly
				if !bvs_split_poly(&frag, plane, eps, round_eps, weld, &front, &back) {
					// Preserve fragment on vertex-cap overflow instead of punching a hole.
					bvs_append_frag(nxt, &frag)
					continue
				}
				bvs_close_poly(&front, weld)
				bvs_close_poly(&back, weld)
				if front.n >= 3 {
					bvs_append_frag(nxt, &front)
				}
				if back.n >= 3 {
					bvs_append_frag(nxt, &back)
				}
			}
			cur, nxt = nxt, cur
			clear(nxt)
		}

		// Every remaining fragment is convex and crosses no facet of `other`, so a 2-probe
		// parity test along the parent outward normal resolves interior, exterior, and coplanar.
		for &frag in cur^ {
			if frag.n < 3 {
				continue
			}
			centroid: [3]f64
			for i in 0 ..< frag.n {
				centroid = bvs_add(centroid, frag.v[i])
			}
			centroid = bvs_scale(centroid, 1.0 / f64(frag.n))
			keep, flip := bvs_keep_face(bvh_other, other, centroid, src_plane.n, op, is_b, probe)
			if !keep {
				continue
			}
			for k in 1 ..< frag.n - 1 {
				if flip {
					bvs_append_tri(out_tris, frag.v[0], frag.v[k + 1], frag.v[k], min_dbl_area)
				} else {
					bvs_append_tri(out_tris, frag.v[0], frag.v[k], frag.v[k + 1], min_dbl_area)
				}
			}
		}
	}
}

// ---------------------------------------------------------------------------------------------
// Weld + T-junction heal + emit
// ---------------------------------------------------------------------------------------------

@(private = "file")
bvs_qi :: proc(x: f64) -> i32 {
	if !bvs_finite(x) {
		return 0
	}
	if x > 2.0e9 {
		return i32(2.0e9)
	}
	if x < -2.0e9 {
		return i32(-2.0e9)
	}
	return i32(math.round(x))
}

@(private = "file")
bvs_qpt :: proc(p: [3]f64, scale: f64) -> BVSP_QP {
	return BVSP_QP{x = bvs_qi(p[0] * scale), y = bvs_qi(p[1] * scale), z = bvs_qi(p[2] * scale)}
}

@(private = "file")
bvs_qp_less :: proc(a, b: BVSP_QP) -> bool {
	if a.x != b.x {
		return a.x < b.x
	}
	if a.y != b.y {
		return a.y < b.y
	}
	return a.z < b.z
}

@(private = "file")
bvs_cell_less :: proc(a, b: BVSP_Cell) -> bool {
	return bvs_qp_less(a.q, b.q)
}

@(private = "file")
bvs_qp_in_box :: proc(q, lo, hi: BVSP_QP) -> bool {
	return q.x >= lo.x && q.x <= hi.x && q.y >= lo.y && q.y <= hi.y && q.z >= lo.z && q.z <= hi.z
}

@(private = "file")
bvs_lower_bound :: proc(cells: []BVSP_Cell, q: BVSP_QP) -> int {
	lo := 0
	hi := len(cells)
	for lo < hi {
		mid := (lo + hi) / 2
		if bvs_qp_less(cells[mid].q, q) {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	return lo
}

// Collects the welded vertices lying strictly inside the edge (iu, iv), ordered along it. These
// are the T-junctions left behind when a facet of the other mesh split a neighbour but not this
// triangle.
@(private = "file")
bvs_collect_edge_splits :: proc(
	cells: []BVSP_Cell,
	pos: [][3]f64,
	iu, iv: int,
	tol, grid_scale: f64,
	splits: ^BVSP_Edge_Splits,
) {
	splits.n = 0
	if iu < 0 || iv < 0 || iu >= len(pos) || iv >= len(pos) || len(cells) == 0 {
		return
	}
	u := pos[iu]
	v := pos[iv]
	d := bvs_sub(v, u)
	l2 := bvs_dot(d, d)
	if !(l2 > 0) {
		return
	}

	lo := bvs_qpt(u, grid_scale)
	hi := bvs_qpt(v, grid_scale)
	// Componentwise-ordered box corners padded by +/-2 grid cells so a welded vertex rounded
	// slightly past the edge's axis-aligned plane stays inside the search window.
	pad_q := max(i32(2), bvs_qi(tol * grid_scale) + 1)
	box_lo := BVSP_QP{x = min(lo.x, hi.x) - pad_q, y = min(lo.y, hi.y) - pad_q, z = min(lo.z, hi.z) - pad_q}
	box_hi := BVSP_QP{x = max(lo.x, hi.x) + pad_q, y = max(lo.y, hi.y) + pad_q, z = max(lo.z, hi.z) + pad_q}
	tol2 := tol * tol

	// March in narrow X-slabs along long edges so the lexicographic (x,y,z) binary search skips
	// unrelated vertices whose Y/Z are far from the segment at that X slice.
	x_span := i64(box_hi.x) - i64(box_lo.x)
	slabs := 1
	if x_span > i64(pad_q) * 8 {
		slabs = min(16, int(x_span / max(i64(1), i64(pad_q) * 4)))
	}
	for s in 0 ..< slabs {
		sx_lo := i32(i64(box_lo.x) + x_span * i64(s) / i64(slabs))
		sx_hi := i32(i64(box_lo.x) + x_span * i64(s + 1) / i64(slabs))
		if s > 0 {
			sx_lo -= pad_q
		}
		if s + 1 < slabs {
			sx_hi += pad_q
		}
		slab_lo := box_lo
		slab_hi := box_hi
		slab_lo.x = sx_lo
		slab_hi.x = sx_hi
		if slabs > 1 && math.abs(d[0]) > 1e-12 {
			// Clamp Y/Z to the segment's span across this X-slab (+ pad).
			t0 := clamp((f64(sx_lo) / grid_scale - u[0]) / d[0], 0.0, 1.0)
			t1 := clamp((f64(sx_hi) / grid_scale - u[0]) / d[0], 0.0, 1.0)
			if t0 > t1 {
				t0, t1 = t1, t0
			}
			y0 := bvs_qi((u[1] + d[1] * t0) * grid_scale)
			y1 := bvs_qi((u[1] + d[1] * t1) * grid_scale)
			z0 := bvs_qi((u[2] + d[2] * t0) * grid_scale)
			z1 := bvs_qi((u[2] + d[2] * t1) * grid_scale)
			slab_lo.y = min(y0, y1) - pad_q
			slab_hi.y = max(y0, y1) + pad_q
			slab_lo.z = min(z0, z1) - pad_q
			slab_hi.z = max(z0, z1) + pad_q
		}

		i := bvs_lower_bound(cells, slab_lo)
		for i < len(cells) {
			c := cells[i]
			if bvs_qp_less(slab_hi, c.q) {
				break
			}
			i += 1
			if c.vi == iu || c.vi == iv || !bvs_qp_in_box(c.q, slab_lo, slab_hi) {
				continue
			}
			// Avoid duplicate inserts when overlapping slab pads cover the same vertex.
			dup := false
			for prev in 0 ..< splits.n {
				if splits.i[prev] == c.vi {
					dup = true
					break
				}
			}
			if dup {
				continue
			}
			w := pos[c.vi]
			tt := bvs_dot(bvs_sub(w, u), d) / l2
			if tt <= 0 || tt >= 1 {
				continue
			}
			off := bvs_sub(w, bvs_add(u, bvs_scale(d, tt)))
			if bvs_dot(off, off) > tol2 {
				continue
			}
			if splits.n >= BVSP_MAX_EDGE_SPLITS {
				continue
			}
			slot := splits.n
			for slot > 0 && splits.t[slot - 1] > tt {
				splits.i[slot] = splits.i[slot - 1]
				splits.t[slot] = splits.t[slot - 1]
				slot -= 1
			}
			splits.i[slot] = c.vi
			splits.t[slot] = tt
			splits.n += 1
		}
	}
}

// Welds the triangle soup on the watertightness grid, splits every edge that has a welded vertex
// sitting on its interior, then hands the result to mesh_from_triangles.
@(private = "file")
bvs_emit_mesh :: proc(
	tris: [][3][3]f64,
	tol, grid_scale, min_dbl_area: f64,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	// A closed manifold has ~tri_count / 2 vertices before T-junction inserts: `len(tris)` is
	// already generous, one slot per corner (len * 3) was pure over-reservation.
	pos := make([dynamic][3]f64, 0, len(tris), allocator)
	defer delete(pos)
	welded := make([dynamic][3]int, 0, len(tris), allocator)
	defer delete(welded)
	lookup := make(map[BVSP_QP]int, len(tris) * 2, allocator)
	defer delete(lookup)

	for tri in tris {
		keys: [3]BVSP_QP
		for k in 0 ..< 3 {
			keys[k] = bvs_qpt(tri[k], grid_scale)
		}
		// Two corners on one welded vertex means the triangle has no area: drop it BEFORE its
		// vertices enter `pos`, so a dropped sliver cannot inject phantom T-junction splits into
		// the neighbours that survive.
		if keys[0] == keys[1] || keys[1] == keys[2] || keys[0] == keys[2] {
			continue
		}
		ids: [3]int
		for k in 0 ..< 3 {
			if got, found := lookup[keys[k]]; found {
				ids[k] = got
			} else {
				ids[k] = len(pos)
				lookup[keys[k]] = ids[k]
				append(&pos, tri[k])
			}
		}
		append(&welded, ids)
	}

	out_tris := make([dynamic][3][3]f32, 0, len(welded), allocator)
	defer delete(out_tris)

	cells := make([]BVSP_Cell, len(pos), allocator)
	defer delete(cells, allocator)
	for p, i in pos {
		cells[i] = BVSP_Cell{q = bvs_qpt(p, grid_scale), vi = i}
	}
	slice.sort_by(cells, bvs_cell_less)

	// Collect emitted triangles and cancel exact opposite-wound (+T / -T) zero-volume twin fins
	// while deduplicating same-winding copies. Without opposite-wound cancellation, a collinear
	// split on a shared edge can emit both (a,b,c) and (a,c,b), creating count=4 non-manifold seams.
	Tri_Key :: struct { a, b, c: int }
	Emit_Entry :: struct {
		i0, i1, i2: int,
		alive:      bool,
	}
	emitted := make([dynamic]Emit_Entry, 0, len(welded), allocator)
	defer delete(emitted)
	seen_tris := make(map[Tri_Key]int, len(welded), allocator)
	defer delete(seen_tris)

	edge: [3]BVSP_Edge_Splits
	poly: [BVSP_MAX_POLY_IDX]int
	for tri in welded {
		for e in 0 ..< 3 {
			bvs_collect_edge_splits(
				cells,
				pos[:],
				tri[e],
				tri[(e + 1) % 3],
				tol,
				grid_scale,
				&edge[e],
			)
		}
		pn := 0
		for e in 0 ..< 3 {
			if pn >= BVSP_MAX_POLY_IDX {
				break
			}
			poly[pn] = tri[e]
			pn += 1
			for s in 0 ..< edge[e].n {
				if pn >= BVSP_MAX_POLY_IDX {
					break
				}
				poly[pn] = edge[e].i[s]
				pn += 1
			}
		}
		// Exact non-collinear triangulation of a triangle with split boundary edges:
		//   - 0 split edges: emit the triangle directly.
		//   - 1 split edge: fan from the opposite corner (every triangle has full altitude).
		//   - 2 or 3 split edges: fan from the interior centroid (zero collinear edge triples,
		//     every boundary sub-edge covered exactly once).
		split_edges := 0
		single_e := -1
		for e in 0 ..< 3 {
			if edge[e].n > 0 {
				split_edges += 1
				single_e = e
			}
		}

		emit_checked :: proc(
			emitted: ^[dynamic]Emit_Entry,
			seen_tris: ^map[Tri_Key]int,
			pos: [][3]f64,
			i0, i1, i2: int,
			area_floor: f64,
		) {
			if i0 == i1 || i1 == i2 || i0 == i2 {
				return
			}
			// Zero-area facet: emitting it would sew three corners onto edges no neighbour shares.
			dbl := bvs_len(bvs_cross(bvs_sub(pos[i1], pos[i0]), bvs_sub(pos[i2], pos[i0])))
			if !(dbl > area_floor) {
				return
			}
			// Sort vertex ids to match both same-winding and opposite-winding copies.
			ka, kb, kc := i0, i1, i2
			if ka > kb { ka, kb = kb, ka }
			if kb > kc { kb, kc = kc, kb }
			if ka > kb { ka, kb = kb, ka }
			tk := Tri_Key{a = ka, b = kb, c = kc}
			if prev_idx, found := seen_tris^[tk]; found {
				prev := emitted^[prev_idx]
				// Check cyclic orientation parity: same cyclic order is a duplicate (ignore);
				// reversed cyclic order is an exact opposite-wound fin (+T / -T = empty, cancel both).
				same := (prev.i0 == i0 && prev.i1 == i1 && prev.i2 == i2) ||
				        (prev.i0 == i1 && prev.i1 == i2 && prev.i2 == i0) ||
				        (prev.i0 == i2 && prev.i1 == i0 && prev.i2 == i1)
				if !same {
					emitted^[prev_idx].alive = false
					delete_key(seen_tris, tk)
				}
				return
			}
			seen_tris^[tk] = len(emitted^)
			append(emitted, Emit_Entry{i0 = i0, i1 = i1, i2 = i2, alive = true})
		}

		if split_edges == 0 {
			emit_checked(&emitted, &seen_tris, pos[:], tri[0], tri[1], tri[2], min_dbl_area)
		} else if split_edges == 1 {
			// Anchor at the corner opposite the sole split edge `single_e`: the boundary chain
			// runs opp -> a -> s0 -> ... -> b -> opp, so every fan triangle is non-collinear.
			opp := tri[(single_e + 2) % 3]
			ea := tri[single_e]
			eb := tri[(single_e + 1) % 3]
			prev := ea
			for s in 0 ..< edge[single_e].n {
				cur_v := edge[single_e].i[s]
				emit_checked(&emitted, &seen_tris, pos[:], opp, prev, cur_v, min_dbl_area)
				prev = cur_v
			}
			emit_checked(&emitted, &seen_tris, pos[:], opp, prev, eb, min_dbl_area)
		} else {
			// Centroid fan: strictly inside the triangle, preserving outward winding.
			cid := len(pos)
			c_pt := bvs_scale(bvs_add(bvs_add(pos[tri[0]], pos[tri[1]]), pos[tri[2]]), 1.0 / 3.0)
			append(&pos, c_pt)
			for k in 0 ..< pn {
				i1 := poly[k]
				i2 := poly[(k + 1) % pn]
				emit_checked(&emitted, &seen_tris, pos[:], cid, i1, i2, min_dbl_area)
			}
		}
	}
	for entry in emitted {
		if !entry.alive {
			continue
		}
		append(&out_tris, [3][3]f32{
			bvs_to_f32(pos[entry.i0]),
			bvs_to_f32(pos[entry.i1]),
			bvs_to_f32(pos[entry.i2]),
		})
	}
	return mesh.mesh_from_triangles(out_tris[:], allocator, true)
}

// ---------------------------------------------------------------------------------------------
// Public entry point
// ---------------------------------------------------------------------------------------------

// Scalable O((N+K) log N) dual-mesh CSG Boolean using BVH broad-phase, exact f64
// plane-triangle clipping on crossed triangles ONLY, and majority-vote ray-parity
// classification. Works on 1,000+ triangle convex spheres with zero BSP depth limit.
bvh_csg_boolean :: proc(
	a: ^mesh.Tri_Mesh,
	b: ^mesh.Tri_Mesh,
	op: CSG_Op,
	eps := 1e-7,
	allocator := context.allocator,
) -> (out: mesh.Tri_Mesh, ok: bool) {
	if a == nil || b == nil || a.tri_count <= 0 || b.tri_count <= 0 {
		return {}, false
	}
	if len(a.idx) < a.tri_count * 3 || len(b.idx) < b.tri_count * 3 {
		return {}, false
	}
	if math.is_nan(eps) || math.is_inf(eps, 0) || !(eps > 0) {
		return {}, false
	}

	bvh_a := mesh.bvh_build(a, allocator)
	defer mesh.bvh_destroy(&bvh_a)
	bvh_b := mesh.bvh_build(b, allocator)
	defer mesh.bvh_destroy(&bvh_b)
	if bvh_a.nodes_used == 0 || bvh_b.nodes_used == 0 {
		return {}, false
	}

	// Tolerances follow the part SPAN, never scattered constants, and the f32 round-off floors are
	// kept separate because they scale with coordinate magnitude instead: a facet's f32 storage
	// already carries ~1e-7 of its |coordinate|, not of the part's span.
	// Reject non-finite cached mesh bounds before bvs_extent/bvs_coord_mag can swallow NaN via max().
	meshes := [2]^mesh.Tri_Mesh{a, b}
	for mp in meshes {
		for k in 0 ..< 3 {
			if !bvs_finite(f64(mp.bounds_min[k])) || !bvs_finite(f64(mp.bounds_max[k])) {
				return {}, false
			}
		}
	}
	extent := bvs_extent(a, b)
	coord_mag := bvs_coord_mag(a, b)
	if !bvs_finite(extent) || !(extent > 0) || !bvs_finite(coord_mag) {
		return {}, false
	}
	plane_eps := max(eps, extent * 1e-15)
	// Absolute cancellation floor of `dot(unit_normal, v) - d` in f64 at this coordinate magnitude.
	// Using f32 ulp (~1e-7) here over-snaps thin slivers on 100 mm parts; f64 cancellation is ~1e-13.
	round_eps := max(eps, coord_mag * 1e-13)
	weld := extent * 1e-12
	// Welding grid: match mesh.mesh_check_watertight's 1000/mm grid for standard mm CAD parts
	// (10..1000 mm span) so emitted topology aligns with watertight/gap diagnostics; scale by
	// BVSP_WELD_CELLS across the span for metre/µm or huge (>1 m) models.
	quantum := max(extent / BVSP_WELD_CELLS, 1e-9)
	grid_scale := 1.0 / quantum
	if extent >= 10.0 && extent <= 1000.0 {
		grid_scale = 1000.0
	}
	// Keep the welded lattice inside the i32 key range: a fine span-derived grid on a small part
	// that sits far from the origin (|x| >> span) would overflow every quantized key and collapse
	// the weld. Halving bvs_qi's 2e9 clamp leaves rounding headroom.
	if coord_mag > 0 {
		grid_scale = min(grid_scale, 1.0e9 / coord_mag)
	}
	// T-junction detection must cover at least one weld-grid cell so vertices snapped by the grid
	// still register on neighbour edges (never below the grid's own resolution).
	t_junction_tol := max(extent * 1e-6, 1.0 / grid_scale)
	min_dbl_area := extent * extent * 1e-12
	// Must stay well above mesh.bvh_ray_nearest's 1e-5 self-intersection floor even at oblique
	// ray angles (dir component ~0.3 -> t >= probe / 0.3), and above the f32 spacing of the probe
	// coordinates so the two coplanar probes never collapse onto one stored f32 point.
	probe := max(max(extent * 1e-4, 1e-4), bvs_probe_floor(coord_mag))

	// 1. Exact crossing segments (dual-BVH broad phase).
	hits := extract_boolean_intersection_segments(a, &bvh_a, b, &bvh_b, plane_eps, allocator)
	defer delete(hits, allocator)

	// 2a. Crossing/non-crossing partition per side, straight from the exact crossing pairs.
	a_non, a_crossing := bvs_partition_tris(hits, a.tri_count, false, allocator)
	defer delete(a_non)
	defer delete(a_crossing)
	b_non, b_crossing := bvs_partition_tris(hits, b.tri_count, true, allocator)
	defer delete(b_non)
	defer delete(b_crossing)

	out_tris := make([dynamic][3][3]f64, 0, a.tri_count + b.tri_count, allocator)
	defer delete(out_tris)

	// 2b. Whole non-crossing triangles classified with exact 2-probe coplanar disambiguation: one
	// 2-probe vote per triangle, which also supplies the interior/exterior answer.
	for tri in a_non {
		v := bvs_tri_verts(a, tri)
		plane, ok_p := bvs_tri_plane(v)
		if !ok_p {
			continue
		}
		c := bvs_scale(bvs_add(bvs_add(v[0], v[1]), v[2]), 1.0 / 3.0)
		keep, flip := bvs_keep_face(&bvh_b, b, c, plane.n, op, false, probe)
		if !keep {
			continue
		}
		if flip {
			bvs_append_tri(&out_tris, v[0], v[2], v[1], min_dbl_area)
		} else {
			bvs_append_tri(&out_tris, v[0], v[1], v[2], min_dbl_area)
		}
	}
	for tri in b_non {
		v := bvs_tri_verts(b, tri)
		plane, ok_p := bvs_tri_plane(v)
		if !ok_p {
			continue
		}
		c := bvs_scale(bvs_add(bvs_add(v[0], v[1]), v[2]), 1.0 / 3.0)
		keep, flip := bvs_keep_face(&bvh_a, a, c, plane.n, op, true, probe)
		if !keep {
			continue
		}
		if flip {
			bvs_append_tri(&out_tris, v[0], v[2], v[1], min_dbl_area)
		} else {
			bvs_append_tri(&out_tris, v[0], v[1], v[2], min_dbl_area)
		}
	}

	// 3. Crossing triangles of A, split by the exact planes of B's facets that hit them.
	adj_a := bvs_build_adj(hits, a.tri_count, false, allocator)
	defer bvs_adj_destroy(&adj_a)
	adj_b := bvs_build_adj(hits, b.tri_count, true, allocator)
	defer bvs_adj_destroy(&adj_b)

	bvs_split_crossing_side(
		a,
		b,
		&bvh_b,
		adj_a,
		a_crossing[:],
		op,
		false,
		plane_eps,
		round_eps,
		weld,
		min_dbl_area,
		probe,
		&out_tris,
		allocator,
	)
	// 4. Crossing triangles of B, split by A's facets and classified against A.
	bvs_split_crossing_side(
		b,
		a,
		&bvh_a,
		adj_b,
		b_crossing[:],
		op,
		true,
		plane_eps,
		round_eps,
		weld,
		min_dbl_area,
		probe,
		&out_tris,
		allocator,
	)

	// 5. Weld, heal T-junctions, emit.
	out = bvs_emit_mesh(out_tris[:], t_junction_tol, grid_scale, min_dbl_area, allocator)
	return out, out.tri_count > 0
}
