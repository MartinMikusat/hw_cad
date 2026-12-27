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

// Operand AABB in f64. Stored bounds are trusted only when finite and non-empty; a stale,
// zeroed or hand-built mesh falls back to the vertex slab so the extent is never faked.
csg_mesh_bounds :: proc(m: ^mesh.Tri_Mesh) -> (lo, hi: [3]f64, ok: bool) {
	if m == nil {
		return {}, {}, false
	}
	stored_lo := [3]f64{f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}
	stored_hi := [3]f64{f64(m.bounds_max[0]), f64(m.bounds_max[1]), f64(m.bounds_max[2])}
	stored := csg_finite3(stored_lo) && csg_finite3(stored_hi)
	if stored {
		stored = false
		for axis in 0 ..< 3 {
			if stored_hi[axis] > stored_lo[axis] {
				stored = true
				break
			}
		}
	}
	if stored {
		return stored_lo, stored_hi, true
	}
	count := min(len(m.vx), min(len(m.vy), len(m.vz)))
	for i in 0 ..< count {
		p := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
		if !csg_finite3(p) {
			continue
		}
		if !ok {
			lo, hi, ok = p, p, true
			continue
		}
		lo = csg_min3(lo, p)
		hi = csg_max3(hi, p)
	}
	return lo, hi, ok
}

// Largest coordinate magnitude of an operand AABB; 0 when the mesh carries no usable bounds.
csg_extent :: proc(m: ^mesh.Tri_Mesh) -> f64 {
	lo, hi, ok := csg_mesh_bounds(m)
	if !ok {
		return 0
	}
	extent: f64 = 0
	for axis in 0 ..< 3 {
		extent = max(extent, math.abs(lo[axis]))
		extent = max(extent, math.abs(hi[axis]))
	}
	return extent
}

// Shared working frame: both operands are recentred on their common AABB centre before any BSP
// work, so a millimetre part authored kilometres from the origin keeps full f64 (and later
// f32) resolution and the working tolerance tracks part size instead of radius from the world
// origin. `extent` is the local half-extent about that centre.
csg_working_frame :: proc(a, b: ^mesh.Tri_Mesh) -> (center: [3]f64, extent: f64) {
	lo, hi, ok := csg_mesh_bounds(a)
	blo, bhi, bok := csg_mesh_bounds(b)
	if bok {
		if ok {
			lo, hi = csg_min3(lo, blo), csg_max3(hi, bhi)
		} else {
			lo, hi, ok = blo, bhi, true
		}
	}
	if !ok {
		return {}, 0
	}
	center = (lo + hi) * 0.5
	if !csg_finite3(center) {
		return {}, 0
	}
	for axis in 0 ..< 3 {
		extent = max(extent, max(hi[axis] - center[axis], center[axis] - lo[axis]))
	}
	if !csg_finite(extent) {
		return center, 0
	}
	return center, extent
}

// One working tolerance for classification, splitting and T-junction snapping. Below the f32 grid
// at the part's own size a millimetre tolerance is meaningless, so the grid wins for large parts.
// `extent` is the local extent, never the world-space offset of the part.
csg_effective_eps :: proc(extent, eps: f64) -> f64 {
	// extent is half-extent; full diameter matches the f32 quantization span across the part.
	grid := 16.0 * f64(math.F32_EPSILON) * extent
	if !csg_finite(grid) {
		return eps
	}
	return max(eps, grid)
}

// `center` recentres the operand into the local working frame; the default keeps the point
// coordinates untouched for callers that inspect the raw triangles.
csg_input :: proc(
	m: ^mesh.Tri_Mesh, allocator: mem.Allocator, center: [3]f64 = {},
) -> []CSG_Poly {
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
			point := [3]f64{f64(m.vx[j]), f64(m.vy[j]), f64(m.vz[j])} - center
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
		// One arena slab feeds both halves: a split costs a single bump allocation with exact
		// capacity (at most two vertices per input vertex per side) instead of two growing
		// dynamic arrays, and the slices handed to the children stay stable.
		side_cap := 2 * len(p.verts) + 4
		slab := make([][3]f64, 2 * side_cap, allocator)
		fn, bn := 0, 0
		for v, i in p.verts {
			next := p.verts[(i + 1) % len(p.verts)]
			d := csg_dot(plane.normal, v) - plane.w
			e := csg_dot(plane.normal, next) - plane.w
			if d >= -eps && fn < side_cap {
				slab[fn] = v
				fn += 1
			}
			if d <= eps && bn < side_cap {
				slab[side_cap + bn] = v
				bn += 1
			}
			// The crossing point is parameterized once from v; both sides share it exactly.
			if (d > eps && e < -eps) || (d < -eps && e > eps) {
				q := v + (next - v) * (d / (d - e))
				if fn < side_cap {
					slab[fn] = q
					fn += 1
				}
				if bn < side_cap {
					slab[side_cap + bn] = q
					bn += 1
				}
			}
		}
		append(front, CSG_Poly{slab[:fn], p.normal, p.w})
		append(back, CSG_Poly{slab[side_cap:side_cap + bn], p.normal, p.w})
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

// One BSP build may never hold more polygons than this. A widened split can multiply the soup,
// so an adversarial input is rejected as Topology_Invalid before it can exhaust the arena.
CSG_BUILD_POLY_BUDGET :: 2_000_000

csg_build :: proc(
	slot: ^^CSG_Node, polys: []CSG_Poly, eps: f64, allocator: mem.Allocator, depth := 0,
) -> bool {
	if len(polys) == 0 {
		return true
	}
	if depth >= 256 {
		return false
	}
	if len(polys) > CSG_BUILD_POLY_BUDGET {
		return false
	}
	n := slot^
	if n == nil {
		n = new(CSG_Node, allocator)
		n.plane = csg_choose_plane(polys, eps)
		n.polys = make([dynamic]CSG_Poly, allocator)
		slot^ = n
	}
	// A plane split never puts every polygon on one side: half the input is a realistic
	// starting capacity, so the children rarely grow.
	half := max(len(polys) / 2, 1)
	f := make([dynamic]CSG_Poly, 0, half, allocator)
	b := make([dynamic]CSG_Poly, 0, half, allocator)
	for p in polys {
		csg_split_poly(n.plane, p, eps, &n.polys, &n.polys, &f, &b, allocator)
		// A widening plane can multiply the soup: bail out before the children allocate more
		// than the budget allows instead of growing until the arena runs dry.
		if len(f) + len(b) > CSG_BUILD_POLY_BUDGET {
			return false
		}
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
	half := max(len(polys) / 2, 1)
	f := make([dynamic]CSG_Poly, 0, half, allocator)
	b := make([dynamic]CSG_Poly, 0, half, allocator)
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

// Cap on cells walked per edge. Cells are sized from the point density (~cbrt(N) per axis),
// so any non-degenerate edge crosses only a handful of them; hitting the cap means the edge
// spans the whole part, where a linear candidate scan is the cheaper fallback.
CSG_GRID_CELL_CAP :: 4096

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

// The single fan area gate: a triangle is usable only when its squared area clears the
// quantization floor relative to its longest edge. Root selection and the emit loop both call
// this, so a triangle the root approved is never dropped again by a stricter second threshold.
csg_fan_area_ok :: #force_inline proc(area_sq, edge_sq, eps: f64) -> bool {
	return area_sq > eps * eps * max(edge_sq, 0)
}

// Corner test for one fan triangle: positive area, clearly above the quantization floor.
csg_fan_turn_ok :: #force_inline proc(a, b, c, normal: [3]f64, eps: f64) -> bool {
	u, v := b - a, c - a
	area := csg_dot(csg_cross(u, v), normal)
	edge_sq := max(csg_dot(u, u), csg_dot(v, v))
	return area > 0 && csg_fan_area_ok(area * area, edge_sq, eps)
}

// A fan diagonal along a subdivided edge would leave a flat triangle that
// the next Boolean cannot use as a BSP plane. Check the snapped positions.
// A strictly convex ring admits any vertex as the root, so the common case is an O(n) walk
// instead of probing every candidate root against the whole ring.
csg_fan_root :: proc(ring: []int, pts: [][3]f64, normal: [3]f64, eps: f64) -> int {
	count := len(ring)
	if count < 3 {
		return -1
	}
	convex := true
	for id, k in ring {
		if !csg_fan_turn_ok(pts[id], pts[ring[(k + 1) % count]], pts[ring[(k + 2) % count]], normal, eps) {
			convex = false
			break
		}
	}
	if convex {
		return 0
	}
	for id, k in ring {
		a := pts[id]
		valid := true
		for i in 1 ..< count - 1 {
			if !csg_fan_turn_ok(a, pts[ring[(k + i) % count]], pts[ring[(k + i + 1) % count]], normal, eps) {
				valid = false
				break
			}
		}
		if valid {
			return k
		}
	}
	return -1
}

// Working-frame AABB of a polygon soup; used for weld and grid cell sizing.
csg_poly_bounds :: proc(polys: []CSG_Poly) -> (lo, hi: [3]f64) {
	ok := false
	for p in polys {
		for v in p.verts {
			if !ok {
				lo, hi, ok = v, v, true
				continue
			}
			lo = csg_min3(lo, v)
			hi = csg_max3(hi, v)
		}
	}
	return lo, hi
}

// Re-expand a working-frame point to world space before the single quantization to f32.
csg_out_vert :: #force_inline proc(v, center: [3]f64) -> [3]f32 {
	w := v + center
	return {f32(w[0]), f32(w[1]), f32(w[2])}
}

// True when the ring already holds this vertex, adjacent or not: a non-adjacent repeat would
// fold the fan over itself and emit overlapping triangles.
csg_ring_holds :: #force_inline proc(ring: []int, id: int) -> bool {
	for r in ring {
		if r == id {
			return true
		}
	}
	return false
}

csg_triangulate :: proc(
	polys: []CSG_Poly, eps: f64, allocator: mem.Allocator, center: [3]f64 = {},
) -> [][3][3]f32 {
	total := 0
	for p in polys {
		total += len(p.verts)
	}
	if total == 0 {
		return nil
	}
	// Weld at the working tolerance, floored by the f32 spacing at the *part's* own size
	// instead of a hardcoded millimetre cap: vertices within eps collapse, and a seam the f32
	// grid cannot resolve is never re-split by an over-fine weld grid.
	lo, hi := csg_poly_bounds(polys)
	diag := math.sqrt(max(csg_dot(hi - lo, hi - lo), 0))
	weld := max(eps, 8.0 * f64(math.F32_EPSILON) * diag)
	if !csg_finite(weld) || !(weld > 0) {
		weld = max(eps, 1e-12)
	}
	// Match mesh_from_triangles' default 1e-3 mm weld grid when the part is millimetre-scale,
	// while still scaling proportionally for micro-parts (< 10 mm) or large assemblies.
	inv := 1.0 / max(weld, min(1e-3, diag * 1e-4))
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

	// Uniform spatial hash over the welded points for sub-edge T-junction lookups. Cell size
	// follows the point *density* (~cbrt(N) cells per axis, anchored to the welded extent)
	// instead of a fixed 16 per axis: dense soups keep short per-cell lists, sparse ones stop
	// walking mostly empty cells.
	axis_cells: f64 = 4
	for axis_cells * axis_cells * axis_cells < f64(len(pts)) && axis_cells < 128 {
		axis_cells *= 2
	}
	cell := max(eps * 8.0, diag / axis_cells)
	if !csg_finite(cell) || !(cell > 0) {
		cell = max(eps, 1e-12)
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
			// Anchor the edge on `ia`'s existing ring position when it is already there: the split
			// points belong directly after it, not appended at the ring end.
			at := -1
			for r, idx in ring {
				if r == ia {
					at = idx
					break
				}
			}
			if at < 0 {
				append(&ring, ia)
				append(&ring_t, 0)
				at = len(ring) - 1
			}
			first := at + 1
			inserted := 0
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
				if csg_ring_holds(ring[:], qi) {
					continue
				}
				j := len(ring)
				append(&ring, qi)
				append(&ring_t, t)
				// Order this edge's own split points among themselves, starting at `first`.
				pos := first + inserted
				for pos > first && ring_t[pos - 1] > t {
					pos -= 1
				}
				for j > pos {
					ring[j] = ring[j - 1]
					ring_t[j] = ring_t[j - 1]
					j -= 1
				}
				ring[pos] = qi
				ring_t[pos] = t
				inserted += 1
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
			// Verify the centroid fan stays non-inverted before accepting it so concave
			// rings never silently emit self-overlapping geometry.
			for id in ring {
				r0 += pts[id]
			}
			r0 = csg_snap(r0 / f64(size))
			star_ok := true
			for i in 0 ..< size {
				a := pts[ring[i]]
				b := pts[ring[(i + 1) % size]]
				if csg_dot(csg_cross(a - r0, b - r0), p.normal) < -eps {
					star_ok = false
					break
				}
			}
			if !star_ok {
				continue
			}
			root, first, end = 0, 0, size
		}
		for i in first ..< end {
			r1, r2 := pts[ring[(root + i) % size]], pts[ring[(root + i + 1) % size]]
			n := csg_cross(r1 - r0, r2 - r0)
			area4 := csg_dot(n, n)
			if !csg_finite(area4) {
				continue
			}
			max_edge_sq := max(csg_dot(r1 - r0, r1 - r0), csg_dot(r2 - r0, r2 - r0))
			// Relative area gate shared with the fan-root probe (csg_fan_area_ok), on the very
			// same apex-edge basis as csg_fan_turn_ok: a triangle the root approved survives
			// emission. A triangle at or below the quantization floor has no usable
			// orientation: emitting it only adds a zero-area sliver that breaks the
			// watertight check, so drop it rather than flip it. A clearly larger reversed
			// triangle is flipped instead of dropped.
			area := csg_dot(n, p.normal)
			if !csg_fan_area_ok(area * area, max_edge_sq, eps) {
				continue
			}
			tri := [3][3]f32{
				csg_out_vert(r0, center),
				csg_out_vert(r1, center),
				csg_out_vert(r2, center),
			}
			if area < 0 {
				tri[1], tri[2] = tri[2], tri[1]
			}
			append(&tris, tri)
		}
	}
	return tris[:]
}

// Coincidence key for the flush-face cancellation: facing-canonical plane cell, centroid cell,
// area cell and the original facing side (0 or 1). Both sides of one shared plane therefore
// hash to the same cells and differ only in `side`.
CSG_Flush_Key :: struct {
	plane: CSG_Cell,
	spot:  CSG_Cell,
	area:  CSG_Cell,
	side:  int,
}

csg_flush_key :: proc(p: CSG_Poly, inv: f64) -> (key: CSG_Flush_Key, ok: bool) {
	if len(p.verts) < 3 {
		return {}, false
	}
	spot: [3]f64
	acc: [3]f64
	for v, i in p.verts {
		spot += v
		acc += csg_cross(v, p.verts[(i + 1) % len(p.verts)])
	}
	spot = csg_snap(spot / f64(len(p.verts)))
	area := 0.5 * math.sqrt(max(csg_dot(acc, acc), 0))
	if !csg_finite3(spot) || !csg_finite(area) {
		return {}, false
	}
	n := csg_snap(p.normal)
	side := 1
	// Canonicalize the facing so an opposing pair shares one plane bucket.
	for axis in 0 ..< 3 {
		if n[axis] > 0 {
			break
		}
		if n[axis] < 0 {
			n = -n
			side = 0
			break
		}
	}
	key = CSG_Flush_Key{
		plane = csg_cell(n, inv),
		spot  = csg_cell(spot, inv),
		area  = csg_cell({area, 0, 0}, inv),
		side  = side,
	}
	return key, true
}

// Two polygons are one coincident, opposite-facing pair when every vertex of each lies in the
// other's plane and the vertex sets coincide. Used as the exact test behind the hash probe.
csg_flush_pair :: proc(a, b: CSG_Poly, tol: f64) -> bool {
	if csg_dot(a.normal, b.normal) >= 0 {
		return false
	}
	for v in a.verts {
		if math.abs(csg_dot(b.normal, v) - b.w) > tol {
			return false
		}
	}
	for v in b.verts {
		if math.abs(csg_dot(a.normal, v) - a.w) > tol {
			return false
		}
	}
	for va in a.verts {
		found := false
		for vb in b.verts {
			if csg_dot(va - vb, va - vb) <= tol * tol {
				found = true
				break
			}
		}
		if !found {
			return false
		}
	}
	for vb in b.verts {
		found := false
		for va in a.verts {
			if csg_dot(vb - va, vb - va) <= tol * tol {
				found = true
				break
			}
		}
		if !found {
			return false
		}
	}
	return true
}

// Flush coincident faces (two operands meeting exactly on one plane) survive both clips, so a
// union/difference would keep a zero-thickness internal wall. Cancel each opposite-facing
// coincident pair in place; the geometry test above makes the pass exact, so a cancellation
// can never remove a real face. Returns the compacted slice.
csg_cancel_flush :: proc(polys: []CSG_Poly, allocator: mem.Allocator) -> []CSG_Poly {
	if len(polys) < 2 {
		return polys
	}
	lo, hi := csg_poly_bounds(polys)
	diag := math.sqrt(max(csg_dot(hi - lo, hi - lo), 0))
	tol := 32.0 * f64(math.F32_EPSILON) * max(diag, 1.0)
	if !csg_finite(tol) || !(tol > 0) {
		return polys
	}
	inv := 1.0 / tol
	cancelled := make([]bool, len(polys), allocator)
	pending := make(map[CSG_Flush_Key][dynamic]int, 16, allocator)
	for p, i in polys {
		key, ok := csg_flush_key(p, inv)
		if !ok {
			continue
		}
		other := key
		other.side = 1 - key.side
		if list, found := pending[other]; found {
			matched := -1
			for k := len(list) - 1; k >= 0; k -= 1 {
				if csg_flush_pair(p, polys[list[k]], tol) {
					matched = list[k]
					for m := k; m + 1 < len(list); m += 1 {
						list[m] = list[m + 1]
					}
					pop(&list)
					break
				}
			}
			pending[other] = list
			if matched >= 0 {
				// Both sheets are internal walls once they meet, so cancel the partner too:
				// dropping only this poly would leave the opposite sheet behind.
				cancelled[matched] = true
				cancelled[i] = true
				continue
			}
		}
		list, found := pending[key]
		if !found {
			list = make([dynamic]int, allocator)
		}
		append(&list, i)
		pending[key] = list
	}
	kept := 0
	for p, i in polys {
		if cancelled[i] {
			continue
		}
		polys[kept] = p
		kept += 1
	}
	if kept == len(polys) {
		return polys
	}
	return polys[:kept]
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

	// One tolerance for both operands, bounded below by the f32 grid at the *part's* size, and
	// one local frame centred on the shared bounding box so large world offsets cost nothing.
	center, extent := csg_working_frame(a, b)
	eps_eff := csg_effective_eps(extent, eps)
	left, right := csg_input(a, scratch, center), csg_input(b, scratch, center)
	if len(left) == 0 || len(right) == 0 {
		return {}, {kind = .Topology_Invalid, message = "Supply two nonempty meshes with valid, nondegenerate triangles."}
	}
	build_error := ir.Eval_Error{
		kind = .Topology_Invalid,
		message = "Boolean exceeded 256 BSP levels or the polygon budget. Simplify the input meshes.",
	}
	x, y: ^CSG_Node
	if !csg_build(&x, left, eps_eff, scratch) || !csg_build(&y, right, eps_eff, scratch) {
		return {}, build_error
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
	// Clipping into the existing tree `x` keeps operand A's surviving polys while inserting B's
	// clipped polys. Do NOT overwrite `x` with a fresh root built from `polys` alone (that drops A!).
	if !csg_build(&x, polys[:], eps_eff, scratch) {
		return {}, build_error
	}
	if op != .Union {
		csg_invert(x)
	}
	clear(&polys)
	csg_all_polys(x, &polys)
	// Flush coincident faces (two operands meeting exactly on one plane) can leave both sheets
	// in the soup; cancel each opposite-facing coincident pair so the result carries no
	// zero-thickness internal wall.
	final := csg_cancel_flush(polys[:], scratch)
	if len(final) == 0 {
		return {}, {}
	}
	tris := csg_triangulate(final, eps_eff, scratch, center)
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
	// Owned by this call's allocator (not the temp allocator) and released before returning:
	// document_record_provenance copies the ids into the document's own storage.
	inputs := make([]ir.Entity_Id, len(deps), allocator)
	defer delete(inputs, allocator)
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
	nv := min(len(m.vx), min(len(m.vy), len(m.vz)))
	for i in 0 ..< nv {
		m.vx[i] += delta[0]
		m.vy[i] += delta[1]
		m.vz[i] += delta[2]
	}
	nc := min(m.tri_count, min(len(m.cx), min(len(m.cy), len(m.cz))))
	for i in 0 ..< nc {
		m.cx[i] += delta[0]
		m.cy[i] += delta[1]
		m.cz[i] += delta[2]
	}
	m.bounds_min += delta
	m.bounds_max += delta
}
