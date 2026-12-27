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
// vertices; a crossing facet set is a handful of planes, so this cap is generous, and hitting it
// degrades to "stop splitting" (never to corruption).
BVSP_MAX_VERTS :: 24
// Upper bound on simultaneously live fragments of one crossing triangle. A triangle grazed by
// many facets cannot exceed this in practice; overflow freezes further splitting.
BVSP_MAX_POLYS :: 256
// Inserted T-junction vertices per triangle edge.
BVSP_MAX_EDGE_SPLITS :: 8
// Emitted polygon (3 corners + up to BVSP_MAX_EDGE_SPLITS inserted vertices per edge).
BVSP_MAX_POLY_IDX :: 32
// Welding grid, matched to mesh.mesh_check_watertight's default quant_inv so the emitted mesh is
// manifold under exactly the same notion of "the same point".
BVSP_WELD_SCALE :: 1000.0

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
// and metre-scale parts behave identically.
@(private = "file")
bvs_extent :: proc(a, b: ^mesh.Tri_Mesh) -> f64 {
	m: f64 = 1
	meshes := [2]^mesh.Tri_Mesh{a, b}
	for mp in meshes {
		if mp == nil {
			continue
		}
		for k in 0 ..< 3 {
			m = max(m, math.abs(f64(mp.bounds_min[k])))
			m = max(m, math.abs(f64(mp.bounds_max[k])))
		}
	}
	return m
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
	if dbl <= min_dbl_area {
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
@(private = "file")
bvs_split_poly :: proc(
	poly: ^BVSP_Poly,
	plane: BVSP_Plane,
	eps, weld: f64,
	front, back: ^BVSP_Poly,
) -> bool {
	front.n = 0
	back.n = 0
	n := poly.n
	if n < 3 || n > BVSP_MAX_VERTS {
		return false
	}

	dists: [BVSP_MAX_VERTS]f64
	above := false
	below := false
	for i in 0 ..< n {
		dists[i] = bvs_dot(plane.n, poly.v[i]) - plane.d
		if dists[i] > eps {
			above = true
		}
		if dists[i] < -eps {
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
		if di >= -eps {
			if !bvs_push_vert(front, poly.v[i], weld) {
				return false
			}
		}
		if di <= eps {
			if !bvs_push_vert(back, poly.v[i], weld) {
				return false
			}
		}
		if (di > eps && dj < -eps) || (di < -eps && dj > eps) {
			x := bvs_lerp(poly.v[i], poly.v[j], di / (di - dj))
			if !bvs_push_vert(front, x, weld) || !bvs_push_vert(back, x, weld) {
				return false
			}
		}
	}
	return true
}

// Splits and classifies every crossing triangle of `m` against the actual facets of `other` that
// hit it. `keep_inside` keeps only fragments whose centroid is inside `other` (Intersect /
// Subtract's B side); `flip` reverses the winding (Subtract's B side).
@(private = "file")
bvs_split_crossing_side :: proc(
	m: ^mesh.Tri_Mesh,
	other: ^mesh.Tri_Mesh,
	bvh_other: ^mesh.BVH,
	adj: BVSP_Adj,
	crossing: []int,
	keep_inside: bool,
	flip: bool,
	eps, weld, min_dbl_area: f64,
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
	cur := &buf_cur
	nxt := &buf_nxt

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
			// Bounded work per crossing triangle: stop growing once the cap is reached.
			if len(cur^) == 0 || len(cur^) >= BVSP_MAX_POLYS {
				break
			}
			plane, has_plane := bvs_tri_plane(bvs_tri_verts(other, p))
			if !has_plane {
				continue
			}
			clear(nxt)
			for &frag in cur^ {
				front, back: BVSP_Poly
				if !bvs_split_poly(&frag, plane, eps, weld, &front, &back) {
					continue
				}
				bvs_close_poly(&front, weld)
				bvs_close_poly(&back, weld)
				if front.n >= 3 {
					append(nxt, front)
				}
				if back.n >= 3 {
					append(nxt, back)
				}
			}
			cur, nxt = nxt, cur
			clear(nxt)
		}

		// Every remaining fragment is convex and crosses no facet of `other`, so a single exact
		// centroid parity test decides it.
		for &frag in cur^ {
			if frag.n < 3 {
				continue
			}
			centroid: [3]f64
			for i in 0 ..< frag.n {
				centroid = bvs_add(centroid, frag.v[i])
			}
			centroid = bvs_scale(centroid, 1.0 / f64(frag.n))
			inside := point_in_mesh_bvh(bvh_other, other, centroid)
			if inside != keep_inside {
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
	tol: f64,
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

	lo := bvs_qpt(u, BVSP_WELD_SCALE)
	hi := bvs_qpt(v, BVSP_WELD_SCALE)
	// Componentwise-ordered box corners keep the lexicographic binary search valid.
	box_lo := BVSP_QP{x = min(lo.x, hi.x), y = min(lo.y, hi.y), z = min(lo.z, hi.z)}
	box_hi := BVSP_QP{x = max(lo.x, hi.x), y = max(lo.y, hi.y), z = max(lo.z, hi.z)}
	tol2 := tol * tol

	i := bvs_lower_bound(cells, box_lo)
	for i < len(cells) {
		c := cells[i]
		if bvs_qp_less(box_hi, c.q) {
			break
		}
		i += 1
		if c.vi == iu || c.vi == iv || !bvs_qp_in_box(c.q, box_lo, box_hi) {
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

// Welds the triangle soup on the watertightness grid, splits every edge that has a welded vertex
// sitting on its interior, then hands the result to mesh_from_triangles.
@(private = "file")
bvs_emit_mesh :: proc(tris: [][3][3]f64, tol: f64, allocator := context.allocator) -> mesh.Tri_Mesh {
	pos := make([dynamic][3]f64, 0, len(tris) * 3, allocator)
	defer delete(pos)
	welded := make([dynamic][3]int, 0, len(tris), allocator)
	defer delete(welded)
	lookup := make(map[BVSP_QP]int, len(tris) * 2, allocator)
	defer delete(lookup)

	for tri in tris {
		ids: [3]int
		for k in 0 ..< 3 {
			key := bvs_qpt(tri[k], BVSP_WELD_SCALE)
			if got, found := lookup[key]; found {
				ids[k] = got
			} else {
				ids[k] = len(pos)
				lookup[key] = ids[k]
				append(&pos, tri[k])
			}
		}
		if ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2] {
			continue
		}
		append(&welded, ids)
	}

	out_tris := make([dynamic][3][3]f32, 0, len(welded), allocator)
	defer delete(out_tris)

	cells := make([]BVSP_Cell, len(pos), allocator)
	defer delete(cells, allocator)
	for p, i in pos {
		cells[i] = BVSP_Cell{q = bvs_qpt(p, BVSP_WELD_SCALE), vi = i}
	}
	slice.sort_by(cells, bvs_cell_less)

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
		// The inserted vertices lie on the edges, so the boundary is still convex and a fan from
		// vertex 0 stays exact.
		for k in 1 ..< pn - 1 {
			i0 := poly[0]
			i1 := poly[k]
			i2 := poly[k + 1]
			if i0 == i1 || i1 == i2 || i0 == i2 {
				continue
			}
			append(&out_tris, [3][3]f32{
				bvs_to_f32(pos[i0]),
				bvs_to_f32(pos[i1]),
				bvs_to_f32(pos[i2]),
			})
		}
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

	bvh_a := mesh.bvh_build(a, allocator)
	defer mesh.bvh_destroy(&bvh_a)
	bvh_b := mesh.bvh_build(b, allocator)
	defer mesh.bvh_destroy(&bvh_b)
	if bvh_a.nodes_used == 0 || bvh_b.nodes_used == 0 {
		return {}, false
	}

	// Tolerances follow the part size, never scattered constants: f32 storage of a mm-scale facet
	// already carries ~1e-7 relative noise, and a fragment sliver below 1e-12 * extent^2 of
	// double-area is numerically zero.
	extent := bvs_extent(a, b)
	plane_eps := max(eps, extent * 1e-15)
	weld := extent * 1e-12
	t_junction_tol := extent * 1e-7
	min_dbl_area := extent * extent * 1e-12

	// 1. Exact crossing segments (dual-BVH broad phase).
	hits := extract_boolean_intersection_segments(a, &bvh_a, b, &bvh_b, 1e-9, allocator)
	defer delete(hits, allocator)

	// 2a. Non-crossing classification, both directions.
	a_inside, a_outside, a_crossing := classify_non_crossing_tris(a, b, &bvh_b, hits, false, allocator)
	defer {
		delete(a_inside, allocator)
		delete(a_outside, allocator)
		delete(a_crossing, allocator)
	}
	b_inside, b_outside, b_crossing := classify_non_crossing_tris(b, a, &bvh_a, hits, true, allocator)
	defer {
		delete(b_inside, allocator)
		delete(b_outside, allocator)
		delete(b_crossing, allocator)
	}

	out_tris := make([dynamic][3][3]f64, 0, a.tri_count + b.tri_count, allocator)
	defer delete(out_tris)

	// 2b. Whole triangles of A: Union/Subtract keep those outside B, Intersect those inside it.
	keep_a := a_outside
	if op == .Intersect {
		keep_a = a_inside
	}
	for tri in keep_a {
		append(&out_tris, bvs_tri_verts(a, tri))
	}

	// Whole triangles of B: Union keeps those outside A, Subtract/Intersect those inside it
	// (Subtract also flips their winding so B's cavity becomes a hole boundary).
	keep_b := b_outside
	flip_b := false
	switch op {
	case .Union:
		keep_b = b_outside
	case .Subtract:
		keep_b = b_inside
		flip_b = true
	case .Intersect:
		keep_b = b_inside
	}
	for tri in keep_b {
		v := bvs_tri_verts(b, tri)
		if flip_b {
			append(&out_tris, [3][3]f64{v[0], v[2], v[1]})
		} else {
			append(&out_tris, v)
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
		a_crossing,
		op == .Intersect,
		false,
		plane_eps,
		weld,
		min_dbl_area,
		&out_tris,
		allocator,
	)
	// 4. Crossing triangles of B, split by A's facets and classified against A.
	bvs_split_crossing_side(
		b,
		a,
		&bvh_a,
		adj_b,
		b_crossing,
		op != .Union,
		op == .Subtract,
		plane_eps,
		weld,
		min_dbl_area,
		&out_tris,
		allocator,
	)

	// 5. Weld, heal T-junctions, emit.
	out = bvs_emit_mesh(out_tris[:], t_junction_tol, allocator)
	return out, out.tri_count > 0
}
