package sketch2d

import "core:fmt"
import "core:math"
import "core:mem"

// Role: Multi-loop (outer contour + inner holes) extraction from a solved sketch (`Solver_System`).
// Wiring: Reads the `sys.points` / `sys.lines` / `sys.circles` arrays produced by `solve` in
// solver.odin, welds every line endpoint into a degree-2 undirected graph, walks *all* closed rings
// (not just one), keeps the largest-|area| ring as the CCW outer contour and emits every smaller
// ring plus every discretized `Solver_Circle` as a CW hole. The result is the perforated-section
// contract (`outer` + `holes` + `net_area`) a single `.sketch` DSL file needs to extrude a plate or
// bracket with constrained holes in one shot. Feeding `extract_closed_loop` (single ring) with such
// a sketch fails by design, so this file is the multi-loop counterpart to loop_extract.odin.
// Every allocation is explicit, owned by the caller, and released by `multi_loop_destroy`; there is
// no global state and no per-loop heap churn after the walk.
// Only a depth-1 profile is representable: holes must lie strictly inside the outer contour, must not
// cross it, must be pairwise disjoint (no shared material) and must not nest inside one another (a
// depth-2 island). Anything else is rejected with an actionable error that names the sketch entity,
// because silently subtracting such geometry would double-count material loss.

// Outer contour plus inner holes extracted from a solved sketch.
// `outer` is a single CCW polygon (`signed_area > 0`); each `holes[i]` is a CW loop
// (`signed_area < 0`) built either from a closed line ring or from a discretized circle;
// `net_area` is the outer shoelace area minus the summed hole areas and is always > 0 on success.
Multi_Loop_Result :: struct {
	outer:      [][2]f64, // single CCW outer polygon contour (signed area > 0)
	holes:      [][][2]f64, // CW inner hole contours (polygon loops + discretized circles)
	net_area:   f64, // outer area minus sum of hole areas
	hole_count: int, // len(holes)
	// M7: allocator that owns `outer`, `holes` and every hole contour, so `multi_loop_destroy`
	// releases the geometry with the originating allocator even when the caller omits the argument.
	// Zero (procedure == nil) means "unknown": the caller-supplied allocator is used instead.
	allocator: mem.Allocator,
}

// One welded sketch vertex: the ring walk needs exactly two incident neighbours, so the adjacency
// list is a fixed pair and `deg` keeps counting past 2 to report branching errors precisely.
@(private = "file")
ML_Vertex :: struct {
	pos: [2]f64,
	deg: int,
	nbr: [2]int,
}

// False for NaN, +Inf and -Inf so geometry rejection stays a single explicit test.
@(private = "file")
ml_finite_f64 :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

@(private = "file")
ml_finite_pt :: proc(p: [2]f64) -> bool {
	return ml_finite_f64(p[0]) && ml_finite_f64(p[1])
}

@(private = "file")
ml_weld_has_neighbor :: proc(v: ML_Vertex, other: int) -> bool {
	for k in 0 ..< 2 {
		if k < v.deg && v.nbr[k] == other {
			return true
		}
	}
	return false
}

// H4: spatial hash grid that welds line endpoints in expected O(1) per lookup instead of the former
// O(V*E) linear scan. Vertices are bucketed into square cells of side `cell` (the weld tolerance,
// floored at 1e-9) so a lookup only has to probe the 3x3 neighbourhood: any vertex within `tol` of
// the query point must live in the query cell or one of its eight neighbours. Bucket chains are
// stored as an int32 linked list, so inserting a vertex never allocates after `init`.
@(private = "file")
ML_Weld_Grid :: struct {
	cell:     f64,
	inv_cell: f64,
	head:     []i32, // bucket -> first vertex id, -1 when the bucket is empty
	next:     []i32, // vertex id -> next vertex id in the same bucket, -1 when the chain ends
}

// Cell coordinate for one axis. Clamped before the integer cast: welding only needs neighbouring
// cells to agree, and a saturated coordinate merely groups far-apart vertices whose exact distance
// test still rejects them.
@(private = "file")
ml_weld_cell_coord :: proc(x: f64, inv_cell: f64) -> i64 {
	v := x * inv_cell
	if math.is_nan(v) {
		return 0
	}
	if v > 2.0e15 {
		return 2000000000000000
	}
	if v < -2.0e15 {
		return -2000000000000000
	}
	return i64(math.floor(v))
}

@(private = "file")
ml_weld_hash :: proc(cx: i64, cy: i64) -> u64 {
	h := (u64(cx) * 0x9e3779b97f4a7c15) ~ (u64(cy) * 0xc2b2ae3d27d4eb4f)
	h ~= h >> 29
	h *= 0xbf58476d1ce4e5b9
	h ~= h >> 32
	return h
}

@(private = "file")
ml_weld_grid_init :: proc(g: ^ML_Weld_Grid, cap: int, tol: f64, allocator: mem.Allocator) {
	g.cell = tol
	if !(g.cell >= 1e-9) {
		g.cell = 1e-9
	}
	g.inv_cell = 1.0 / g.cell
	buckets := 16
	for buckets < 4 * cap + 16 {
		buckets <<= 1
	}
	g.head = make([]i32, buckets, allocator)
	for i in 0 ..< buckets {
		g.head[i] = -1
	}
	g.next = make([]i32, cap, allocator)
	for i in 0 ..< cap {
		g.next[i] = -1
	}
}

@(private = "file")
ml_weld_grid_destroy :: proc(g: ^ML_Weld_Grid, allocator: mem.Allocator) {
	if g.head != nil {
		delete(g.head, allocator)
	}
	if g.next != nil {
		delete(g.next, allocator)
	}
	g^ = {}
}

@(private = "file")
ml_weld_grid_rehash :: proc(g: ^ML_Weld_Grid, verts: []ML_Vertex, need: int, allocator: mem.Allocator) {
	buckets := 2 * len(g.head)
	next_len := 2 * len(g.next)
	if next_len < need {
		next_len = need
	}
	for buckets < 4 * next_len + 16 {
		buckets <<= 1
	}
	head := make([]i32, buckets, allocator)
	for i in 0 ..< buckets {
		head[i] = -1
	}
	next := make([]i32, next_len, allocator)
	for i in 0 ..< next_len {
		next[i] = -1
	}
	mask := u64(buckets - 1)
	for vi in 0 ..< len(verts) {
		idx := int(ml_weld_hash(
			ml_weld_cell_coord(verts[vi].pos[0], g.inv_cell),
			ml_weld_cell_coord(verts[vi].pos[1], g.inv_cell),
		) & mask)
		next[vi] = head[idx]
		head[idx] = i32(vi)
	}
	if g.head != nil {
		delete(g.head, allocator)
	}
	if g.next != nil {
		delete(g.next, allocator)
	}
	g.head = head
	g.next = next
}

@(private = "file")
ml_weld_grid_insert :: proc(g: ^ML_Weld_Grid, verts: []ML_Vertex, id: int, allocator: mem.Allocator) {
	// Grow instead of dropping the chain entry: a vertex missing from the grid would become
	// invisible to later welding and could duplicate an existing corner.
	if id >= len(g.next) || 4 * len(g.next) + 16 > len(g.head) {
		ml_weld_grid_rehash(g, verts[:id], id + 1, allocator)
		if id >= len(g.next) {
			return
		}
	}
	idx := int(ml_weld_hash(
		ml_weld_cell_coord(verts[id].pos[0], g.inv_cell),
		ml_weld_cell_coord(verts[id].pos[1], g.inv_cell),
	) & u64(len(g.head) - 1))
	g.next[id] = g.head[idx]
	g.head[idx] = i32(id)
}

// Returns the welded vertex id for `p`, creating one when no existing vertex lies within `tol`.
// `tol == 0` degrades to an exact coordinate match instead of welding unrelated points.
@(private = "file")
ml_weld_vertex :: proc(
	verts: ^[dynamic]ML_Vertex,
	grid: ^ML_Weld_Grid,
	p: [2]f64,
	tol: f64,
	allocator: mem.Allocator,
) -> int {
	tol2 := tol * tol
	cx := ml_weld_cell_coord(p[0], grid.inv_cell)
	cy := ml_weld_cell_coord(p[1], grid.inv_cell)
	mask := u64(len(grid.head) - 1)
	for dy in i64(-1) ..= i64(1) {
		for dx in i64(-1) ..= i64(1) {
			head := grid.head[int(ml_weld_hash(cx + dx, cy + dy) & mask)]
			for vi := head; vi >= 0; vi = grid.next[int(vi)] {
				v := verts^[int(vi)]
				ddx := v.pos[0] - p[0]
				ddy := v.pos[1] - p[1]
				if ddx * ddx + ddy * ddy <= tol2 {
					return int(vi)
				}
			}
		}
	}
	append(verts, ML_Vertex{pos = p})
	id := len(verts^) - 1
	ml_weld_grid_insert(grid, verts^[:], id, allocator)
	return id
}

@(private = "file")
ml_weld_add_edge :: proc(v: ^ML_Vertex, other: int) {
	if v.deg < 2 {
		v.nbr[v.deg] = other
	}
	v.deg += 1
}

// Exact shoelace area of a closed polygon: positive is CCW, negative is CW.
// M9: the ring is translated to its first vertex first, so the shoelace products of a small loop far
// from the origin no longer cancel catastrophically (the area is translation invariant).
@(private = "file")
ml_signed_area :: proc(pts: [][2]f64) -> f64 {
	n := len(pts)
	if n < 3 {
		return 0
	}
	ox := pts[0][0]
	oy := pts[0][1]
	area2 := 0.0
	for i in 0 ..< n {
		a := pts[i]
		b := pts[(i + 1) % n]
		ax := a[0] - ox
		ay := a[1] - oy
		bx := b[0] - ox
		by := b[1] - oy
		area2 += ax * by - bx * ay
	}
	return 0.5 * area2
}

// Reverses the vertex order in place (no extra allocation) to flip the winding of a loop.
@(private = "file")
ml_reverse_in_place :: proc(pts: [][2]f64) {
	n := len(pts)
	for i in 0 ..< n / 2 {
		j := n - 1 - i
		tmp := pts[i]
		pts[i] = pts[j]
		pts[j] = tmp
	}
}

// Area-weighted polygon centroid; falls back to the vertex average when the loop is (numerically)
// degenerate, so the inside test still names a meaningful point in error messages.
// M9: the same first-vertex translation as `ml_signed_area` keeps the weighted sums well conditioned
// for loops placed far from the origin.
@(private = "file")
ml_centroid :: proc(pts: [][2]f64) -> [2]f64 {
	n := len(pts)
	if n == 0 {
		return {}
	}
	ox := pts[0][0]
	oy := pts[0][1]
	area2 := 0.0
	cx := 0.0
	cy := 0.0
	for i in 0 ..< n {
		a := pts[i]
		b := pts[(i + 1) % n]
		ax := a[0] - ox
		ay := a[1] - oy
		bx := b[0] - ox
		by := b[1] - oy
		cr := ax * by - bx * ay
		area2 += cr
		cx += (ax + bx) * cr
		cy += (ay + by) * cr
	}
	if math.abs(area2) <= 1e-18 {
		sum := [2]f64{0, 0}
		for p in pts {
			sum[0] += p[0] - ox
			sum[1] += p[1] - oy
		}
		return [2]f64{ox + sum[0] / f64(n), oy + sum[1] / f64(n)}
	}
	// area2 == 2 * area, so the standard 1 / (6 * area) divisor becomes 1 / (3 * area2).
	div := 3.0 * area2
	return [2]f64{ox + cx / div, oy + cy / div}
}

@(private = "file")
ml_dist_to_segment :: proc(p: [2]f64, a: [2]f64, b: [2]f64) -> f64 {
	abx := b[0] - a[0]
	aby := b[1] - a[1]
	apx := p[0] - a[0]
	apy := p[1] - a[1]
	den := abx * abx + aby * aby
	t := 0.0
	if den > 0 {
		t = (apx * abx + apy * aby) / den
	}
	if t < 0 {
		t = 0
	}
	if t > 1 {
		t = 1
	}
	dx := apx - t * abx
	dy := apy - t * aby
	return math.sqrt(dx * dx + dy * dy)
}

@(private = "file")
ml_on_boundary :: proc(p: [2]f64, poly: [][2]f64, tol: f64) -> bool {
	n := len(poly)
	for i in 0 ..< n {
		if ml_dist_to_segment(p, poly[i], poly[(i + 1) % n]) <= tol {
			return true
		}
	}
	return false
}

// Even-odd ray cast along +x: the winding rule the multi-loop inside test demands, so overlapping
// or nested loops are classified by crossing parity rather than by a single winding number.
@(private = "file")
ml_point_in_polygon :: proc(p: [2]f64, poly: [][2]f64) -> bool {
	n := len(poly)
	if n < 3 {
		return false
	}
	inside := false
	for i in 0 ..< n {
		a := poly[i]
		b := poly[(i + 1) % n]
		if (a[1] > p[1]) != (b[1] > p[1]) {
			t := (p[1] - a[1]) / (b[1] - a[1])
			x := a[0] + t * (b[0] - a[0])
			if p[0] < x {
				inside = !inside
			}
		}
	}
	return inside
}

// Strictly inside: `p` must be inside the even-odd test *and* at least `tol` away from the boundary,
// so a hole coincident with (or touching) the outer contour is never mistaken for an interior loop.
@(private = "file")
ml_strictly_inside :: proc(p: [2]f64, poly: [][2]f64, tol: f64) -> bool {
	if !ml_point_in_polygon(p, poly) {
		return false
	}
	return !ml_on_boundary(p, poly, tol)
}

// H2: true only when *every* vertex of `pts` is strictly inside `poly`. Checking all vertices (plus
// the edge-crossing test below) is what keeps a hole that pokes through the outer contour out.
@(private = "file")
ml_all_strictly_inside :: proc(pts: [][2]f64, poly: [][2]f64, tol: f64) -> bool {
	for p in pts {
		if !ml_strictly_inside(p, poly, tol) {
			return false
		}
	}
	return true
}

// Shortest distance from `p` to the closed polygon boundary; used to prove a whole circle fits
// inside the outer contour (`centre clearance >= radius + tol`).
@(private = "file")
ml_min_dist_to_polygon :: proc(p: [2]f64, poly: [][2]f64) -> f64 {
	n := len(poly)
	if n == 0 {
		return 0
	}
	best := ml_dist_to_segment(p, poly[0], poly[1 % n])
	for i in 1 ..< n {
		d := ml_dist_to_segment(p, poly[i], poly[(i + 1) % n])
		if d < best {
			best = d
		}
	}
	return best
}

// Twice the signed area of triangle abc; the sign is the orientation test used by the crossing test.
@(private = "file")
ml_orient :: proc(a: [2]f64, b: [2]f64, c: [2]f64) -> f64 {
	return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

// True when segments ab and cd properly cross *or* touch within `tol`, so two contours that graze or
// overlap at a single point are rejected instead of emitting a self-touching section.
@(private = "file")
ml_segments_cross :: proc(a: [2]f64, b: [2]f64, c: [2]f64, d: [2]f64, tol: f64) -> bool {
	o1 := ml_orient(a, b, c)
	o2 := ml_orient(a, b, d)
	o3 := ml_orient(c, d, a)
	o4 := ml_orient(c, d, b)
	if ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) &&
	   ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)) {
		return true
	}
	if ml_dist_to_segment(c, a, b) <= tol {
		return true
	}
	if ml_dist_to_segment(d, a, b) <= tol {
		return true
	}
	if ml_dist_to_segment(a, c, d) <= tol {
		return true
	}
	if ml_dist_to_segment(b, c, d) <= tol {
		return true
	}
	return false
}

// True when any edge of `a` crosses or grazes any edge of `b`.
@(private = "file")
ml_polys_cross :: proc(a: [][2]f64, b: [][2]f64, tol: f64) -> bool {
	na := len(a)
	nb := len(b)
	if na < 2 || nb < 2 {
		return false
	}
	for i in 0 ..< na {
		a0 := a[i]
		a1 := a[(i + 1) % na]
		for j in 0 ..< nb {
			if ml_segments_cross(a0, a1, b[j], b[(j + 1) % nb], tol) {
				return true
			}
		}
	}
	return false
}

@(private = "file")
ml_poly_bounds :: proc(pts: [][2]f64) -> (lo: [2]f64, hi: [2]f64) {
	if len(pts) == 0 {
		return {}, {}
	}
	lo = pts[0]
	hi = pts[0]
	for p in pts {
		if p[0] < lo[0] {
			lo[0] = p[0]
		}
		if p[1] < lo[1] {
			lo[1] = p[1]
		}
		if p[0] > hi[0] {
			hi[0] = p[0]
		}
		if p[1] > hi[1] {
			hi[1] = p[1]
		}
	}
	return lo, hi
}

@(private = "file")
ML_Hole_Kind :: enum {
	Loop,
	Circle,
}

// Provenance for one emitted hole, so the nesting/overlap diagnostics can name the originating
// sketch entity (loop ring index or `Solver_Circle` index) instead of a bare polygon index.
@(private = "file")
ML_Hole_Ref :: struct {
	kind:   ML_Hole_Kind,
	index:  int, // ring index (loop holes) or `sys.circles` index (circle holes)
	center: [2]f64, // circle centre; zero for loop holes
	radius: f64, // circle radius; zero for loop holes
	point:  [2]f64, // representative vertex of a loop hole
}

// How two hole contours relate to each other.
@(private = "file")
ML_Hole_Relation :: enum {
	Disjoint,
	Overlap,
	Nested,
}

// C1/H3: classifies two hole contours. `Nested` means one ring lies wholly inside the other (a
// depth-2 island that a single outer + holes contract cannot express), `Overlap` means the rings
// share material, `Disjoint` means they are independent holes.
@(private = "file")
ml_hole_relation :: proc(a: [][2]f64, b: [][2]f64, tol: f64) -> ML_Hole_Relation {
	alo, ahi := ml_poly_bounds(a)
	blo, bhi := ml_poly_bounds(b)
	if ahi[0] + tol < blo[0] || bhi[0] + tol < alo[0] ||
	   ahi[1] + tol < blo[1] || bhi[1] + tol < alo[1] {
		return ML_Hole_Relation.Disjoint
	}
	if ml_polys_cross(a, b, tol) {
		return ML_Hole_Relation.Overlap
	}
	if ml_all_strictly_inside(a, b, tol) || ml_all_strictly_inside(b, a, tol) {
		return ML_Hole_Relation.Nested
	}
	return ML_Hole_Relation.Disjoint
}

// Renders a hole reference into `buf`; the returned string aliases the caller's stack buffer, so it
// is only valid for the error message that consumes it.
@(private = "file")
ml_hole_desc :: proc(ref: ML_Hole_Ref, buf: []u8) -> string {
	if ref.kind == ML_Hole_Kind.Circle {
		return fmt.bprintf(
			buf,
			"circle %d (centre %v, %v mm; r=%v mm)",
			ref.index,
			ref.center[0],
			ref.center[1],
			ref.radius,
		)
	}
	return fmt.bprintf(
		buf,
		"loop hole #%d near %v, %v mm",
		ref.index,
		ref.point[0],
		ref.point[1],
	)
}

// Chains `sys.lines` into one or more closed rings, keeps the largest-|area| ring as the CCW outer
// contour, and appends every smaller inside ring plus every `sys.circles` entry as a CW hole.
// Returns ok=false with an actionable error message on open/branching/disconnected topology.
// The caller owns `err_msg` (free it when `!ok`) and the geometry in `res` (free it with
// `multi_loop_destroy` when `ok`).
extract_multi_loop :: proc(
	sys: ^Solver_System,
	weld_tol := 1e-4,
	circle_segs := 32,
	allocator := context.allocator,
) -> (res: Multi_Loop_Result, err_msg: string, ok: bool) {
	// Reject a nil system before touching any device: a partially built sketch would otherwise look
	// like an empty plate instead of a programming error.
	if sys == nil {
		return {}, fmt.aprintf(
			"extract_multi_loop: nil solver system; pass a solved sketch built by the sketch2d API",
			allocator = allocator), false
	}
	if !ml_finite_f64(weld_tol) || weld_tol < 0 {
		return {}, fmt.aprintf(
			"extract_multi_loop: weld_tol must be a finite, non-negative mm distance (got %v)",
			weld_tol, allocator = allocator), false
	}

	edge_count := len(sys.lines)
	point_count := len(sys.points)
	circle_count := len(sys.circles)
	if edge_count < 3 {
		return {}, fmt.aprintf(
			"extract_multi_loop: sketch has %d line(s); a perforated profile needs a closed outer line loop of at least 3 lines (holes may be circles or extra closed loops)",
			edge_count, allocator = allocator), false
	}

	for line, li in sys.lines {
		if line.p0 < 0 || line.p0 >= point_count || line.p1 < 0 || line.p1 >= point_count {
			return {}, fmt.aprintf(
				"extract_multi_loop: line %d references points %d/%d outside 0..<%d; rebuild the solver system",
				li, line.p0, line.p1, point_count, allocator = allocator), false
		}
	}
	for circle, ci in sys.circles {
		if circle.center < 0 || circle.center >= point_count {
			return {}, fmt.aprintf(
				"extract_multi_loop: circle %d references center point %d outside 0..<%d; rebuild the solver system",
				ci, circle.center, point_count, allocator = allocator), false
		}
	}

	verts := make([dynamic]ML_Vertex, 0, 2 * edge_count, allocator)
	defer delete(verts)

	// H4: the vertex weld runs through a spatial hash grid, so the whole chain build is O(V + E).
	weld_grid: ML_Weld_Grid
	ml_weld_grid_init(&weld_grid, 2 * edge_count, weld_tol, allocator)
	defer ml_weld_grid_destroy(&weld_grid, allocator)

	for li in 0 ..< edge_count {
		line := sys.lines[li]
		a := sys.points[line.p0]
		b := sys.points[line.p1]
		pa := [2]f64{a.x, a.y}
		pb := [2]f64{b.x, b.y}
		if !ml_finite_pt(pa) || !ml_finite_pt(pb) {
			return {}, fmt.aprintf(
				"extract_multi_loop: line %d has a non-finite endpoint (%v, %v)-(%v, %v); fix the coordinates or re-solve the sketch",
				li, pa[0], pa[1], pb[0], pb[1], allocator = allocator), false
		}
		v0 := ml_weld_vertex(&verts, &weld_grid, pa, weld_tol, allocator)
		v1 := ml_weld_vertex(&verts, &weld_grid, pb, weld_tol, allocator)
		if v0 == v1 {
			return {}, fmt.aprintf(
				"extract_multi_loop: line %d collapses to a single vertex at (%v, %v); delete the zero-length line",
				li, pa[0], pa[1], allocator = allocator), false
		}
		if ml_weld_has_neighbor(verts[v0], v1) {
			return {}, fmt.aprintf(
				"extract_multi_loop: line %d duplicates the edge between (%v, %v) and (%v, %v); remove the doubled line",
				li, verts[v0].pos[0], verts[v0].pos[1], verts[v1].pos[0], verts[v1].pos[1],
				allocator = allocator), false
		}
		ml_weld_add_edge(&verts[v0], v1)
		ml_weld_add_edge(&verts[v1], v0)
	}

	// Every closed ring means every vertex joins exactly two lines: degree 1 is an open sketch,
	// degree >= 3 branches into two profiles (or a dangling spur) that cannot be a single contour.
	for v in verts {
		if v.deg == 2 {
			continue
		}
		if v.deg == 1 {
			return {}, fmt.aprintf(
				"extract_multi_loop: open sketch: found degree-1 endpoint at (%v, %v); add a closing line or coincident constraint",
				v.pos[0], v.pos[1], allocator = allocator), false
		}
		return {}, fmt.aprintf(
			"extract_multi_loop: branching sketch: vertex at (%v, %v) has degree %d; remove the extra line at that point or split the profile",
			v.pos[0], v.pos[1], v.deg, allocator = allocator), false
	}

	vert_count := len(verts)
	visited := make([]bool, vert_count, allocator)
	defer delete(visited, allocator)

	loops := make([dynamic][][2]f64, 0, 4, allocator)
	keep_loops := false
	defer {
		if !keep_loops {
			for loop in loops {
				if len(loop) > 0 {
					delete(loop, allocator)
				}
			}
		}
		delete(loops)
	}

	order := make([dynamic]int, 0, vert_count, allocator)
	defer delete(order)

	// Walk every ring once: from each unvisited vertex follow the neighbour that is not the one we
	// came from. On a degree-2 graph this is deterministic and closes when we return to the start.
	for start in 0 ..< vert_count {
		if visited[start] {
			continue
		}
		clear(&order)
		cur := start
		prev := -1
		closed := false
		for {
			append(&order, cur)
			visited[cur] = true
			next := -1
			for k in 0 ..< 2 {
				cand := verts[cur].nbr[k]
				if cand != prev {
					next = cand
					break
				}
			}
			if next < 0 {
				break
			}
			prev = cur
			cur = next
			if cur == start {
				closed = true
				break
			}
		}
		if !closed {
			return {}, fmt.aprintf(
				"extract_multi_loop: open sketch loop starting at (%v, %v) never closes; add the missing line or coincident constraint",
				verts[start].pos[0], verts[start].pos[1], allocator = allocator), false
		}
		if len(order) < 3 {
			return {}, fmt.aprintf(
				"extract_multi_loop: sketch loop at (%v, %v) has only %d vertex/vertices; a contour needs at least 3",
				verts[start].pos[0], verts[start].pos[1], len(order), allocator = allocator), false
		}
		pts := make([][2]f64, len(order), allocator)
		for v, i in order {
			pts[i] = verts[v].pos
		}
		// Reject self-intersecting (bowtie) rings before outer selection or shoelace cancellation.
		n_pts := len(pts)
		for i in 0 ..< n_pts {
			a := pts[i]
			b := pts[(i + 1) % n_pts]
			for j := i + 2; j < n_pts; j += 1 {
				if i == 0 && j == n_pts - 1 {
					continue
				}
				c := pts[j]
				d := pts[(j + 1) % n_pts]
				abx, aby := b[0] - a[0], b[1] - a[1]
				cdx, cdy := d[0] - c[0], d[1] - c[1]
				o1 := abx * (c[1] - a[1]) - aby * (c[0] - a[0])
				o2 := abx * (d[1] - a[1]) - aby * (d[0] - a[0])
				o3 := cdx * (a[1] - c[1]) - cdy * (a[0] - c[0])
				o4 := cdx * (b[1] - c[1]) - cdy * (b[0] - c[0])
				if ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) &&
				   ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)) {
					delete(pts, allocator)
					return {}, fmt.aprintf(
						"extract_multi_loop: self-intersecting sketch loop between edges %d and %d near (%v, %v); remove crossing lines",
						i, j, a[0], a[1], allocator = allocator), false
				}
			}
		}
		append(&loops, pts)
	}

	loop_count := len(loops)
	// Degenerate rejection is tied to the weld tolerance: a loop thinner than `weld_tol` is exactly
	// the geometry the welding step was allowed to collapse, so it cannot become a solid section.
	area_eps := 1e-12
	if weld_tol > 0 {
		area_eps = weld_tol * weld_tol
	}
	boundary_tol := weld_tol
	if boundary_tol <= 0 {
		boundary_tol = 1e-9
	}

	areas := make([]f64, loop_count, allocator)
	defer delete(areas, allocator)
	outer_idx := -1
	outer_abs := 0.0
	for li in 0 ..< loop_count {
		a := ml_signed_area(loops[li])
		if !ml_finite_f64(a) {
			return {}, fmt.aprintf(
				"extract_multi_loop: loop %d area overflowed to a non-finite value; check the sketch coordinates",
				li, allocator = allocator), false
		}
		areas[li] = a
		aa := math.abs(a)
		if aa > outer_abs {
			outer_abs = aa
			outer_idx = li
		}
	}
	if outer_idx < 0 || outer_abs <= area_eps {
		return {}, fmt.aprintf(
			"extract_multi_loop: every closed sketch loop is degenerate (largest |area| %v mm^2 is within %v of zero); move the points apart or delete the collinear lines",
			outer_abs, area_eps, allocator = allocator), false
	}

	// Largest absolute area is the outer contour; normalize it to the CCW winding downstream
	// extrude/boolean code expects, then hand ownership over to the result.
	outer := loops[outer_idx]
	if areas[outer_idx] < 0 {
		ml_reverse_in_place(outer)
	}
	loops[outer_idx] = nil
	res.outer = outer
	outer_area := outer_abs

	success := false
	defer {
		if !success {
			// Guard against `return {}, ...` overwriting the named return `res` before defer runs.
			if outer != nil {
				delete(outer, allocator)
			}
		}
	}

	hole_capacity := loop_count - 1 + circle_count
	if hole_capacity < 0 {
		hole_capacity = 0
	}
	holes_dyn := make([dynamic][][2]f64, 0, hole_capacity, allocator)
	keep_holes := false
	defer if !keep_holes {
		for h in holes_dyn {
			if h != nil {
				delete(h, allocator)
			}
		}
		delete(holes_dyn)
	}
	hole_area_sum := 0.0

	// Provenance for every emitted hole, kept parallel to `holes_dyn` so the nested/overlapping hole
	// diagnostics can name the sketch entity that produced each contour.
	hole_refs := make([dynamic]ML_Hole_Ref, 0, hole_capacity, allocator)
	defer delete(hole_refs)

	// Every smaller ring is a hole only if the *whole* ring lies strictly inside the outer contour; a
	// detached profile would otherwise silently vanish from the extruded solid.
	for li in 0 ..< loop_count {
		if li == outer_idx {
			continue
		}
		hole := loops[li]
		v0 := hole[0]
		// M8: a ring whose |area| is inside the weld tolerance cannot describe material removal.
		if math.abs(areas[li]) <= area_eps {
			return {}, fmt.aprintf(
				"extract_multi_loop: inner loop %d near (%v, %v) is degenerate (|area| %v mm^2 is within the %v mm^2 tolerance); delete the collinear lines or move the points apart",
				li, v0[0], v0[1], math.abs(areas[li]), area_eps, allocator = allocator), false
		}
		c := ml_centroid(hole)
		// H2: every vertex must be strictly inside the outer contour and no hole edge may cross an
		// outer edge, so a loop that pokes through the outer ring is rejected instead of subtracted.
		if !ml_all_strictly_inside(hole, res.outer, boundary_tol) {
			return {}, fmt.aprintf(
				"disconnected sketch loop lies outside outer contour: inner loop %d near (%v, %v) with centroid (%v, %v) has at least one vertex on or outside the outer contour; move the whole loop at least %v mm inside the outer loop or merge it into the outer contour",
				li, v0[0], v0[1], c[0], c[1], boundary_tol, allocator = allocator), false
		}
		if ml_polys_cross(hole, res.outer, boundary_tol) {
			return {}, fmt.aprintf(
				"extract_multi_loop: inner loop %d near (%v, %v) crosses the outer contour; an inner loop must lie wholly inside the outer loop, so move or shrink it",
				li, v0[0], v0[1], allocator = allocator), false
		}
		// Holes are normalized to CW (signed area < 0) so the outer/hole windings differ.
		if areas[li] > 0 {
			ml_reverse_in_place(hole)
		}
		loops[li] = nil
		append(&holes_dyn, hole)
		append(&hole_refs, ML_Hole_Ref {
			kind = ML_Hole_Kind.Loop,
			index = li,
			center = c,
			point = v0,
		})
		hole_area_sum += math.abs(areas[li])
	}

	// Circles inside the outer contour become CW polygonal holes: descending angle with a flipped
	// y term yields clockwise vertices directly (no post-hoc reversal needed).
	segs := circle_segs
	if segs < 8 {
		segs = 8
	} else if segs > 4096 {
		segs = 4096
	}
	for circle, ci in sys.circles {
		cp := sys.points[circle.center]
		center := [2]f64{cp.x, cp.y}
		if !ml_finite_pt(center) {
			return {}, fmt.aprintf(
				"extract_multi_loop: circle %d has a non-finite centre (%v, %v); fix the coordinates or re-solve the sketch",
				ci, center[0], center[1], allocator = allocator), false
		}
		if !ml_finite_f64(circle.radius) || circle.radius <= 0 {
			return {}, fmt.aprintf(
				"extract_multi_loop: circle %d at (%v, %v) has a non-positive or non-finite radius %v; set a positive radius or re-solve the sketch",
				ci, center[0], center[1], circle.radius, allocator = allocator), false
		}
		// H2: a circle is a hole only when the *entire* circle is inside the outer contour, i.e. the
		// centre keeps at least `radius + boundary_tol` clearance to every outer segment. A circle that
		// only has its centre inside (and pokes through the boundary) is rejected instead of subtracted.
		clearance := ml_min_dist_to_polygon(center, res.outer)
		if !ml_strictly_inside(center, res.outer, boundary_tol) ||
		   clearance < circle.radius + boundary_tol {
			return {}, fmt.aprintf(
				"disconnected sketch circle lies outside outer contour: circle %d centred at (%v, %v) with radius %v mm has %v mm clearance to the outer contour but needs %v mm; move it inside or enlarge the outer loop",
				ci, center[0], center[1], circle.radius, clearance, circle.radius + boundary_tol,
				allocator = allocator), false
		}
		hole := make([][2]f64, segs, allocator)
		for k in 0 ..< segs {
			t := 2.0 * math.PI * f64(k) / f64(segs)
			hole[k] = [2]f64 {
				center[0] + circle.radius * math.cos(t),
				center[1] - circle.radius * math.sin(t),
			}
		}
		append(&holes_dyn, hole)
		append(&hole_refs, ML_Hole_Ref {
			kind = ML_Hole_Kind.Circle,
			index = ci,
			center = center,
			radius = circle.radius,
			point = hole[0],
		})
		hole_area_sum += math.PI * circle.radius * circle.radius
	}

	// C1/H3: a single outer + holes contract cannot express a depth-2 nest (an island inside a hole)
	// nor two holes that share material, and the former code silently subtracted both, double-counting
	// material loss. Reject them here, naming the two sketch entities involved.
	for i in 0 ..< len(holes_dyn) {
		for j in i + 1 ..< len(holes_dyn) {
			ri := hole_refs[i]
			rj := hole_refs[j]
			rel := ML_Hole_Relation.Disjoint
			if ri.kind == ML_Hole_Kind.Circle && rj.kind == ML_Hole_Kind.Circle {
				// Exact circle test: a hole cannot be trusted to a polygon approximation here.
				dx := ri.center[0] - rj.center[0]
				dy := ri.center[1] - rj.center[1]
				d := math.sqrt(dx * dx + dy * dy)
				if d + min(ri.radius, rj.radius) <= max(ri.radius, rj.radius) {
					rel = ML_Hole_Relation.Nested
				} else if d < ri.radius + rj.radius {
					rel = ML_Hole_Relation.Overlap
				}
			} else {
				rel = ml_hole_relation(holes_dyn[i], holes_dyn[j], boundary_tol)
			}
			if rel == ML_Hole_Relation.Disjoint {
				continue
			}
			desc_a: [160]u8
			desc_b: [160]u8
			name_a := ml_hole_desc(ri, desc_a[:])
			name_b := ml_hole_desc(rj, desc_b[:])
			if rel == ML_Hole_Relation.Nested {
				return {}, fmt.aprintf(
					"extract_multi_loop: nested holes are not supported: %s lies inside %s, which would be a depth-2 island (material inside a hole); every hole must sit directly in the outer contour, so delete or merge one of the two",
					name_a, name_b, allocator = allocator), false
			}
			return {}, fmt.aprintf(
				"extract_multi_loop: overlapping holes: %s overlaps %s; holes must be disjoint so that no material is removed twice, so move or shrink one of them",
				name_a, name_b, allocator = allocator), false
		}
	}

	net_area := outer_area - hole_area_sum
	if !ml_finite_f64(net_area) {
		return {}, fmt.aprintf(
			"extract_multi_loop: net section area overflowed to a non-finite value; check the hole radii and sketch coordinates",
			allocator = allocator), false
	}
	if net_area <= 0 {
		return {}, fmt.aprintf(
			"extract_multi_loop: holes remove the whole section: outer area %v mm^2 minus hole area %v mm^2 leaves %v mm^2; shrink the holes or enlarge the outer contour",
			outer_area, hole_area_sum, net_area, allocator = allocator), false
	}

	// L15: transfer the exact backing slice (`holes_dyn` is pre-sized without spare growth).
	res.holes = holes_dyn[:]
	res.net_area = net_area
	res.hole_count = len(res.holes)
	// M7: remember the originating allocator so `multi_loop_destroy` can free with it.
	res.allocator = allocator
	keep_holes = true
	keep_loops = true // every ring was either transferred into `res` or set to nil above
	success = true
	return res, "", true
}

// Frees the outer contour, every hole contour and the hole slice itself (no-op on a zero result).
// M7: when the result carries its originating allocator, that allocator always wins over the
// caller-supplied default, so omitting the argument can never mismatch the allocation site.
multi_loop_destroy :: proc(res: ^Multi_Loop_Result, allocator := context.allocator) {
	if res == nil {
		return
	}
	alloc := allocator
	if res.allocator.procedure != nil {
		alloc = res.allocator
	}
	if len(res.outer) > 0 {
		delete(res.outer, alloc)
	}
	for hole in res.holes {
		if len(hole) > 0 {
			delete(hole, alloc)
		}
	}
	if res.holes != nil {
		delete(res.holes, alloc)
	}
	res^ = {}
}
