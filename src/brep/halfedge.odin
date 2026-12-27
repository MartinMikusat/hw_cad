package brep

import "core:math"
import "core:mem"
import "hwcad:mesh"

// Role: Relocatable, oriented half-edge topology with one outer loop per face.
// Wiring: Euler construction and grid-welded Tri_Mesh import share the same rings.

HE_NONE :: max(u32)

HE_Vertex :: struct {
	pos:      [3]f64,
	halfedge: u32,
}

HE_Half_Edge :: struct {
	vertex: u32, // Origin. The next half-edge supplies the destination.
	twin:   u32,
	next:   u32,
	prev:   u32,
	edge:   u32,
	loop:   u32,
}

HE_Edge :: struct {
	halfedge: u32,
}

HE_Loop :: struct {
	halfedge: u32,
	face:     u32,
	is_outer: bool,
}

HE_Face :: struct {
	outer_loop:   u32,
	plane_normal: [3]f64,
	area:         f64,
}

HE_BRep :: struct {
	verts:     [dynamic]HE_Vertex,
	halfedges: [dynamic]HE_Half_Edge,
	edges:     [dynamic]HE_Edge,
	loops:     [dynamic]HE_Loop,
	faces:     [dynamic]HE_Face,
	allocator: mem.Allocator,
}

HE_Validation :: struct {
	valid:              bool,
	euler_chi:          int,
	boundary_halfedges: int,
	boundary_loops:     int, // Distinct boundary cycles the open half-edges form.
	non_manifold_edges: int,
	twin_mismatch:      int,
	loop_broken:        int,
	// Geometry defects. Both are zero-defaulted and both fail `valid`.
	bad_geometry:    int, // Vertices with a non-finite coordinate.
	duplicate_edges: int, // Edge pairs joining the same unordered vertex pair.
	genus_hint:      int,
}

he_init :: proc(b: ^HE_BRep, allocator := context.allocator) {
	// A nil allocator would make the container allocations below fault.
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	b^ = HE_BRep{
		verts     = make([dynamic]HE_Vertex, alloc),
		halfedges = make([dynamic]HE_Half_Edge, alloc),
		edges     = make([dynamic]HE_Edge, alloc),
		loops     = make([dynamic]HE_Loop, alloc),
		faces     = make([dynamic]HE_Face, alloc),
		allocator = alloc,
	}
}

he_destroy :: proc(b: ^HE_BRep) {
	delete(b.verts)
	delete(b.halfedges)
	delete(b.edges)
	delete(b.loops)
	delete(b.faces)
	b^ = {}
}

he_clear :: proc(b: ^HE_BRep) {
	clear(&b.verts)
	clear(&b.halfedges)
	clear(&b.edges)
	clear(&b.loops)
	clear(&b.faces)
}

// Ids are u32 with HE_NONE as the ceiling sentinel, so growth must stay clear of it.
he_has_capacity :: proc(
	b: ^HE_BRep,
	verts, halfedges, edges, faces, loops: int,
) -> bool {
	return len(b.verts) + verts <= int(HE_NONE) &&
	       len(b.halfedges) + halfedges <= int(HE_NONE) &&
	       len(b.edges) + edges <= int(HE_NONE) &&
	       len(b.faces) + faces <= int(HE_NONE) &&
	       len(b.loops) + loops <= int(HE_NONE)
}

he_add_face :: proc(b: ^HE_BRep, first: u32) -> (f, l: u32) {
	if !he_has_capacity(b, 0, 0, 0, 1, 1) {
		return HE_NONE, HE_NONE
	}
	f, l = u32(len(b.faces)), u32(len(b.loops))
	append(&b.faces, HE_Face{outer_loop = l})
	append(&b.loops, HE_Loop{first, f, true})
	return
}

he_mvfs :: proc(b: ^HE_BRep, pos: [3]f64) -> (v, f, l: u32) {
	if !he_has_capacity(b, 1, 0, 0, 1, 1) {
		return HE_NONE, HE_NONE, HE_NONE
	}
	v = u32(len(b.verts))
	append(&b.verts, HE_Vertex{pos, HE_NONE})
	f, l = he_add_face(b, HE_NONE)
	return
}

he_link :: proc(b: ^HE_BRep, left, right: u32) {
	b.halfedges[left].next = right
	b.halfedges[right].prev = left
}

he_pair :: proc(b: ^HE_BRep, a, z, l: u32) -> (e, h, k: u32) {
	if !he_has_capacity(b, 0, 2, 1, 0, 0) {
		return HE_NONE, HE_NONE, HE_NONE
	}
	e, h = u32(len(b.edges)), u32(len(b.halfedges))
	k = h + 1
	append(&b.edges, HE_Edge{h})
	append(&b.halfedges, HE_Half_Edge{a, k, k, k, e, l})
	append(&b.halfedges, HE_Half_Edge{z, h, h, h, e, l})
	return
}

// Check the complete ring before edits. For repeated vertices use the first corner.
he_ring :: proc(b: ^HE_BRep, l: u32, target := HE_NONE) -> (count: int, corner: u32) {
	if int(l) >= len(b.loops) {
		return 0, HE_NONE
	}
	first := b.loops[l].halfedge
	h := first
	corner = HE_NONE
	for count < len(b.halfedges) {
		if int(h) >= len(b.halfedges) {
			break
		}
		x := b.halfedges[h]
		if x.loop != l || int(x.vertex) >= len(b.verts) ||
		   int(x.next) >= len(b.halfedges) || b.halfedges[x.next].prev != h {
			break
		}
		if x.vertex == target && corner == HE_NONE {
			corner = h
		}
		count += 1
		h = x.next
		if h == first {
			return
		}
	}
	return 0, HE_NONE
}

he_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]}
}

// Reassign the split ring and sum oriented triangles relative to its first corner.
he_refresh :: proc(b: ^HE_BRep, l: u32) {
	if int(l) >= len(b.loops) {
		return
	}
	first := b.loops[l].halfedge
	if int(first) >= len(b.halfedges) {
		return
	}
	if int(b.halfedges[first].vertex) >= len(b.verts) {
		return
	}
	base := b.verts[b.halfedges[first].vertex].pos
	sum: [3]f64
	h := first
	for n := 0; n < len(b.halfedges); n += 1 {
		x := &b.halfedges[h]
		if int(x.vertex) >= len(b.verts) || int(x.next) >= len(b.halfedges) {
			return
		}
		x.loop = l
		p := b.verts[x.vertex].pos
		next := x.next
		if int(b.halfedges[next].vertex) >= len(b.verts) {
			return
		}
		q := b.verts[b.halfedges[next].vertex].pos
		sum += he_cross(p - base, q - base)
		h = next
		if h == first {
			break
		}
	}
	size := math.sqrt(sum[0]*sum[0] + sum[1]*sum[1] + sum[2]*sum[2])
	if int(b.loops[l].face) >= len(b.faces) {
		return
	}
	face := &b.faces[b.loops[l].face]
	face.area = size * 0.5
	face.plane_normal = {}
	if size > 0 && !math.is_nan(size) && !math.is_inf(size, 0) {
		face.plane_normal = sum / size
	}
}

he_mev :: proc(
	b: ^HE_BRep, loop_idx: u32, v_from: u32, pos_new: [3]f64,
) -> (v_new, e, he_out, he_in: u32, ok: bool) {
	for x in pos_new {
		if math.is_nan(x) || math.is_inf(x, 0) {
			return HE_NONE, HE_NONE, HE_NONE, HE_NONE, false
		}
	}
	if int(loop_idx) >= len(b.loops) || int(v_from) >= len(b.verts) {
		return HE_NONE, HE_NONE, HE_NONE, HE_NONE, false
	}
	empty := b.loops[loop_idx].halfedge == HE_NONE
	_, at := he_ring(b, loop_idx, v_from)
	if empty {
		// The first edge of an isolated vertex/loop pair only needs its own slots free.
		// MVFS pairs may therefore be consumed in any order.
		if b.verts[v_from].halfedge != HE_NONE {
			return HE_NONE, HE_NONE, HE_NONE, HE_NONE, false
		}
	} else if at == HE_NONE {
		return HE_NONE, HE_NONE, HE_NONE, HE_NONE, false
	}
	v_new = u32(len(b.verts))
	if !he_has_capacity(b, 1, 2, 1, 0, 0) {
		return HE_NONE, HE_NONE, HE_NONE, HE_NONE, false
	}
	e, he_out, he_in = he_pair(b, v_from, v_new, loop_idx)
	append(&b.verts, HE_Vertex{pos_new, he_in})
	if empty {
		b.verts[v_from].halfedge = he_out
		b.loops[loop_idx].halfedge = he_out
	} else {
		// Insert a retraced spike. Its two contributions to face area cancel.
		he_link(b, b.halfedges[at].prev, he_out)
		he_link(b, he_in, at)
	}
	ok = true
	return
}

he_mef :: proc(
	b: ^HE_BRep, loop_idx: u32, v1, v2: u32,
) -> (f_new, l_new, e_new: u32, ok: bool) {
	_, a := he_ring(b, loop_idx, v1)
	_, z := he_ring(b, loop_idx, v2)
	if a == HE_NONE || z == HE_NONE || a == z ||
	   b.halfedges[a].next == z || b.halfedges[z].next == a {
		return HE_NONE, HE_NONE, HE_NONE, false
	}
	pa, pz := b.halfedges[a].prev, b.halfedges[z].prev
	if !he_has_capacity(b, 0, 2, 1, 1, 1) {
		return HE_NONE, HE_NONE, HE_NONE, false
	}
	f_new, l_new = he_add_face(b, z)
	if int(l_new) >= len(b.loops) {
		return HE_NONE, HE_NONE, HE_NONE, false
	}
	b.loops[loop_idx].halfedge = a
	forward, reverse: u32
	e_new, forward, reverse = he_pair(b, v1, v2, loop_idx)
	he_link(b, pa, forward)
	he_link(b, forward, z)
	he_link(b, pz, reverse)
	he_link(b, reverse, a)
	he_refresh(b, loop_idx)
	he_refresh(b, l_new)
	ok = true
	return
}

he_make_box :: proc(b: ^HE_BRep, sx, sy, sz: f64, origin: [3]f64 = {}) -> bool {
	// Every failure below empties `b`: callers never observe a half-built B-rep.
	he_clear(b)
	dims := [3]f64{sx, sy, sz}
	for d, i in dims {
		if !(d > 0 && origin[i] + d > origin[i]) || math.is_inf(origin[i] + d, 0) {
			return false
		}
	}
	base := [4][3]f64{{}, {sx, 0, 0}, {sx, sy, 0}, {0, sy, 0}}
	_, _, l := he_mvfs(b, origin)
	for i in 1 ..< 4 {
		_, _, _, _, made := he_mev(b, l, u32(i - 1), origin + base[i])
		if !made {
			he_clear(b)
			return false
		}
	}
	// Keep the counterclockwise ring for the lid. The new bottom faces down.
	_, _, _, closed := he_mef(b, l, 0, 3)
	if !closed {
		he_clear(b)
		return false
	}
	for p, i in base {
		_, _, _, _, made := he_mev(b, l, u32(i), origin + p + [3]f64{0, 0, sz})
		if !made {
			he_clear(b)
			return false
		}
	}
	for i in 0 ..< 4 {
		_, _, _, split := he_mef(b, l, 4 + u32((i + 1) % 4), 4 + u32(i))
		if !split {
			he_clear(b)
			return false
		}
	}
	report := he_validate(b)
	if !report.valid || report.euler_chi != 2 {
		he_clear(b)
		return false
	}
	return true
}

// Success means import produced faces. Open and non-manifold input stays inspectable.
he_from_mesh :: proc(
	b: ^HE_BRep, m: ^mesh.Tri_Mesh, quant_inv := 1000.0,
) -> (ok: bool, open_edges: int, non_manifold: int) {
	if b == nil || b.allocator.procedure == nil {
		return
	}
	// Bounds first: every id derived below is a u32 that must stay below HE_NONE.
	// `tri_count`'s product with 3 is never formed; the corner loop below is driven
	// by `3 * tc`, and a mesh that claims more triangles than indices is rejected.
	if m == nil || !(quant_inv > 0) || math.is_inf(quant_inv, 0) ||
	   len(m.vx) != len(m.vy) || len(m.vx) != len(m.vz) ||
	   len(m.idx) % 3 != 0 || len(m.idx) >= int(HE_NONE) ||
	   len(m.vx) >= int(HE_NONE) || m.tri_count < 0 ||
	   m.tri_count > len(m.idx) / 3 {
		// A failed import must not leave the previous B-rep looking valid.
		he_clear(b)
		return
	}
	// An unset tri_count means "all indices"; a set one wins over an over-allocated
	// index tail so stale capacity never imports garbage triangles.
	tc := m.tri_count
	if tc == 0 {
		tc = len(m.idx) / 3
	}
	corner_count := 3 * tc
	for i in 0 ..< corner_count {
		idx := m.idx[i]
		if int(idx) >= len(m.vx) || !mesh.repair_coord_weldable(m.vx[idx], quant_inv) ||
		   !mesh.repair_coord_weldable(m.vy[idx], quant_inv) ||
		   !mesh.repair_coord_weldable(m.vz[idx], quant_inv) {
			he_clear(b)
			return
		}
	}
	he_clear(b)
	// Quantize each vertex once; triangles index into the shared key table.
	grid := make([]mesh.Repair_Key, len(m.vx), context.temp_allocator)
	// Large imports must not pin this scratch array in the caller's frame.
	defer delete(grid, context.temp_allocator)
	for x, i in m.vx {
		grid[i] = mesh.repair_quantize(x, m.vy[i], m.vz[i], quant_inv)
	}
	vertices := make(map[mesh.Repair_Key]u32, b.allocator)
	defer delete(vertices)
	reserve(&vertices, len(m.vx))
	edges := make(map[[2]u32]u32, b.allocator)
	defer delete(edges)
	// A closed manifold carries roughly half as many edges as corner indices.
	reserve(&edges, len(m.idx) / 2 + 1)
	reserve(&b.verts, len(m.vx))
	reserve(&b.halfedges, len(m.idx))
	reserve(&b.edges, len(m.idx) / 2 + 1)
	reserve(&b.loops, len(m.idx) / 3)
	reserve(&b.faces, len(m.idx) / 3)
	for t := 0; t < corner_count; t += 3 {
		keys: [3]mesh.Repair_Key
		points: [3][3]f64
		for j in 0 ..< 3 {
			keys[j] = grid[m.idx[t + j]]
			for value, axis in keys[j] {
				points[j][axis] = f64(value) / quant_inv
			}
		}
		// Exact degeneracy on the quantized integer corners: coincident or collinear
		// triangles are dropped without the rounding a divided cross product adds.
		d0 := [3]i128{
			i128(keys[1][0]) - i128(keys[0][0]),
			i128(keys[1][1]) - i128(keys[0][1]),
			i128(keys[1][2]) - i128(keys[0][2]),
		}
		d1 := [3]i128{
			i128(keys[2][0]) - i128(keys[0][0]),
			i128(keys[2][1]) - i128(keys[0][1]),
			i128(keys[2][2]) - i128(keys[0][2]),
		}
		exact_degenerate := d0[1]*d1[2] - d0[2]*d1[1] == 0 &&
			d0[2]*d1[0] - d0[0]*d1[2] == 0 &&
			d0[0]*d1[1] - d0[1]*d1[0] == 0
		if exact_degenerate ||
		   he_cross(points[1] - points[0], points[2] - points[0]) == ([3]f64{}) {
			continue
		}
		first := u32(len(b.halfedges))
		_, l := he_add_face(b, first)
		if int(l) >= len(b.loops) {
			// Out of addressable u32 ids; stop rather than emit truncated topology.
			break
		}
		ids: [3]u32
		for key, j in keys {
			id, found := vertices[key]
			if !found {
				id = u32(len(b.verts))
				vertices[key] = id
				append(&b.verts, HE_Vertex{points[j], first + u32(j)})
			}
			ids[j] = id
		}
		for v, j in ids {
			w := ids[(j + 1) % 3]
			key := [2]u32{min(v, w), max(v, w)}
			h := first + u32(j)
			e, found := edges[key]
			twin := HE_NONE
			if !found {
				e = u32(len(b.edges))
				edges[key] = e
				append(&b.edges, HE_Edge{h})
			} else {
				other := b.edges[e].halfedge
				if b.halfedges[other].vertex == w && b.halfedges[other].twin == HE_NONE {
					twin = other
					b.halfedges[other].twin = h
				}
			}
			next := first + u32((j + 1) % 3)
			prev := first + u32((j + 2) % 3)
			append(&b.halfedges, HE_Half_Edge{v, twin, next, prev, e, l})
		}
		he_refresh(b, l)
	}
	report := he_validate(b)
	return len(b.faces) > 0, report.boundary_halfedges, report.non_manifold_edges
}

he_face_vertices :: proc(
	b: ^HE_BRep, face_idx: u32, allocator := context.temp_allocator,
) -> [][3]f64 {
	if int(face_idx) >= len(b.faces) {
		return nil
	}
	l := b.faces[face_idx].outer_loop
	n, _ := he_ring(b, l)
	if n == 0 {
		return nil
	}
	points := make([][3]f64, n, allocator)
	h := b.loops[l].halfedge
	for &p in points {
		p = b.verts[b.halfedges[h].vertex].pos
		h = b.halfedges[h].next
	}
	return points
}

he_vertex_valence :: proc(b: ^HE_BRep, v_idx: u32) -> int {
	if int(v_idx) >= len(b.verts) {
		return 0
	}
	start := b.verts[v_idx].halfedge
	if start == HE_NONE || int(start) >= len(b.halfedges) {
		return 0
	}
	// Rotate around the vertex fan (O(valence) instead of scanning all edges).
	n := 0
	h := start
	closed := false
	for _ in 0 ..= len(b.halfedges) {
		n += 1
		t := b.halfedges[h].twin
		if t == HE_NONE || int(t) >= len(b.halfedges) {
			break
		}
		h = b.halfedges[t].next
		if int(h) >= len(b.halfedges) {
			break
		}
		if h == start {
			closed = true
			break
		}
	}
	// On an open fan, walk backwards via prev->twin as well so incoming boundary edges are counted.
	if !closed {
		h = start
		for _ in 0 ..= len(b.halfedges) {
			p := b.halfedges[h].prev
			if p == HE_NONE || int(p) >= len(b.halfedges) {
				break
			}
			t := b.halfedges[p].twin
			if t == HE_NONE || int(t) >= len(b.halfedges) || t == start {
				break
			}
			n += 1
			h = t
		}
	}
	return n
}

// One step along an open boundary: rotate around the destination vertex until the next
// missing twin. Returns HE_NONE when the fan does not settle inside the array.
he_boundary_step :: proc(b: ^HE_BRep, h: u32) -> u32 {
	if int(h) >= len(b.halfedges) {
		return HE_NONE
	}
	next := b.halfedges[h].next
	for _ in 0 ..= len(b.halfedges) {
		if int(next) >= len(b.halfedges) {
			return HE_NONE
		}
		if b.halfedges[next].twin == HE_NONE {
			return next
		}
		t := b.halfedges[next].twin
		if int(t) >= len(b.halfedges) {
			return HE_NONE
		}
		next = b.halfedges[t].next
	}
	return HE_NONE
}

he_validate :: proc(b: ^HE_BRep) -> HE_Validation {
	r := HE_Validation{euler_chi = len(b.verts) - len(b.edges) + len(b.faces)}
	for v in b.verts {
		finite := true
		for x in v.pos {
			if math.is_nan(x) || math.is_inf(x, 0) {
				finite = false
				break
			}
		}
		if !finite {
			r.bad_geometry += 1
		}
	}
	// A closed face with non-positive area is degenerate, and a positive-area face must
	// carry a unit plane normal so offset/extrude consumers can trust it. Isolated MVFS
	// vertex faces have an empty loop (halfedge == HE_NONE) and legitimately carry area 0.
	for face in b.faces {
		if int(face.outer_loop) < len(b.loops) && b.loops[face.outer_loop].halfedge == HE_NONE {
			continue
		}
		if !(face.area > 0) || math.is_nan(face.area) || math.is_inf(face.area, 0) {
			r.bad_geometry += 1
			continue
		}
		n := face.plane_normal
		magnitude := math.sqrt(n[0]*n[0] + n[1]*n[1] + n[2]*n[2])
		if !(magnitude > 0) || math.is_nan(magnitude) || math.is_inf(magnitude, 0) ||
		   math.abs(magnitude - 1.0) > 1e-6 {
			r.bad_geometry += 1
		}
	}
	total := 0
	for l, i in b.loops {
		n, _ := he_ring(b, u32(i))
		total += n
		if n < 3 || !l.is_outer || int(l.face) >= len(b.faces) ||
		   b.faces[l.face].outer_loop != u32(i) {
			r.loop_broken += 1
		}
	}
	if total != len(b.halfedges) || len(b.loops) != len(b.faces) {
		r.loop_broken += 1
	}
	// Scratch lives in the temp arena and is released here, not with the caller's
	// frame, so validating a large import never pins its working set.
	uses := make([]int, len(b.edges), context.temp_allocator)
	defer delete(uses, context.temp_allocator)
	degree := make([]int, len(b.verts), context.temp_allocator)
	defer delete(degree, context.temp_allocator)
	// A second half-edge leaving the same origin along an edge is a directed duplicate.
	edge_origin := make([]u32, len(b.edges), context.temp_allocator)
	defer delete(edge_origin, context.temp_allocator)
	edge_dup := make([]bool, len(b.edges), context.temp_allocator)
	defer delete(edge_dup, context.temp_allocator)
	for &origin in edge_origin {
		origin = HE_NONE
	}
	for h, i in b.halfedges {
		if int(h.edge) >= len(b.edges) || int(h.vertex) >= len(b.verts) ||
		   int(h.next) >= len(b.halfedges) {
			r.loop_broken += 1
			continue
		}
		uses[h.edge] += 1
		degree[h.vertex] += 1
		if edge_origin[h.edge] == HE_NONE {
			edge_origin[h.edge] = h.vertex
		} else if edge_origin[h.edge] == h.vertex && !edge_dup[h.edge] {
			edge_dup[h.edge] = true
			r.non_manifold_edges += 1
		}
		dest := b.halfedges[h.next].vertex
		if dest == h.vertex || int(dest) >= len(b.verts) {
			r.loop_broken += 1
		}
		if h.twin == HE_NONE {
			r.boundary_halfedges += 1
			continue
		}
		if int(h.twin) >= len(b.halfedges) {
			r.twin_mismatch += 1
			continue
		}
		k := b.halfedges[h.twin]
		if k.twin != u32(i) || k.edge != h.edge || k.vertex != dest ||
		   int(k.next) >= len(b.halfedges) || b.halfedges[k.next].vertex != h.vertex {
			r.twin_mismatch += 1
		}
	}
	// Count the boundary cycles so open input reports loops, not just corner counts.
	// Every step is guarded: a fan that never returns to its first corner cannot spin.
	if r.boundary_halfedges > 0 && len(b.halfedges) > 0 {
		seen := make([]bool, len(b.halfedges), context.temp_allocator)
		defer delete(seen, context.temp_allocator)
		for h, i in b.halfedges {
			if h.twin != HE_NONE || seen[i] {
				continue
			}
			cur := u32(i)
			closed := false
			for _ in 0 ..= len(b.halfedges) {
				if int(cur) >= len(b.halfedges) || seen[cur] {
					break
				}
				seen[cur] = true
				next := he_boundary_step(b, cur)
				if next == u32(i) {
					closed = true
					break
				}
				if int(next) >= len(b.halfedges) || seen[next] {
					break
				}
				cur = next
			}
			// Only a cycle that returns to its own start is a boundary loop; an open
			// fan is a defect, and the remaining candidates are still worth checking.
			if closed {
				r.boundary_loops += 1
			} else {
				r.loop_broken += 1
			}
		}
	}
	for edge, i in b.edges {
		if uses[i] > 2 {
			r.non_manifold_edges += 1
		}
		if uses[i] == 0 || int(edge.halfedge) >= len(b.halfedges) ||
		   b.halfedges[edge.halfedge].edge != u32(i) {
			r.loop_broken += 1
		} else if uses[i] == 2 {
			t := b.halfedges[edge.halfedge].twin
			if t == HE_NONE || int(t) >= len(b.halfedges) {
				r.twin_mismatch += 1
			} else if b.halfedges[t].loop == b.halfedges[edge.halfedge].loop {
				// Dangling / slit edge: both sides lie in the same face loop.
				r.non_manifold_edges += 1
			}
		}
	}
	// Two edges between the same unordered vertex pair are never a valid B-rep edge.
	pairs := make(map[[2]u32]u32, context.temp_allocator)
	defer delete(pairs)
	reserve(&pairs, len(b.edges))
	for edge in b.edges {
		if int(edge.halfedge) >= len(b.halfedges) {
			continue
		}
		h := b.halfedges[edge.halfedge]
		if int(h.vertex) >= len(b.verts) || int(h.next) >= len(b.halfedges) {
			continue
		}
		a, z := h.vertex, b.halfedges[h.next].vertex
		if int(z) >= len(b.verts) {
			continue
		}
		key := [2]u32{min(a, z), max(a, z)}
		if _, found := pairs[key]; found {
			r.duplicate_edges += 1
		} else {
			pairs[key] = edge.halfedge
		}
	}
	if len(b.faces) == 0 || r.bad_geometry != 0 || r.duplicate_edges != 0 ||
	   r.loop_broken + r.twin_mismatch + r.boundary_halfedges + r.non_manifold_edges != 0 {
		return r
	}

	// Each closed vertex must have exactly one fan, even when all twins match.
	parent := make([]u32, len(b.verts), context.temp_allocator)
	defer delete(parent, context.temp_allocator)
	sizes := make([]u32, len(b.verts), context.temp_allocator)
	defer delete(sizes, context.temp_allocator)
	for v, i in b.verts {
		parent[i], sizes[i] = u32(i), 1
		h := v.halfedge
		if int(h) >= len(b.halfedges) || b.halfedges[h].vertex != u32(i) {
			r.loop_broken += 1
			continue
		}
		for j in 0 ..< degree[i] {
			// Both hops were range-checked above, but re-check so a corrupted twin or
			// next can never index past the array while the fan rotates.
			t := b.halfedges[h].twin
			if int(t) >= len(b.halfedges) {
				r.loop_broken += 1
				break
			}
			next := b.halfedges[t].next
			if int(next) >= len(b.halfedges) {
				r.loop_broken += 1
				break
			}
			h = next
			if (h == v.halfedge) != (j + 1 == degree[i]) {
				r.loop_broken += 1
				break
			}
		}
	}
	for edge in b.edges {
		if int(edge.halfedge) >= len(b.halfedges) {
			continue
		}
		h := b.halfedges[edge.halfedge]
		if int(h.vertex) >= len(b.verts) || int(h.next) >= len(b.halfedges) {
			continue
		}
		mesh.repair_uf_union(parent, sizes, h.vertex, b.halfedges[h.next].vertex)
	}
	components := 0
	for size in sizes {
		if size > 0 {
			components += 1
		}
	}
	r.genus_hint = components - r.euler_chi / 2
	r.valid = r.loop_broken == 0 && r.duplicate_edges == 0 && r.bad_geometry == 0 &&
		r.euler_chi % 2 == 0 && r.genus_hint >= 0
	return r
}
