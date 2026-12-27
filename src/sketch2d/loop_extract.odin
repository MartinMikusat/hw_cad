package sketch2d

import "core:fmt"
import "core:math"

// Role: Ordered closed 2D contour extraction from a solved sketch (`Solver_System`).
// Wiring: Reads the `sys.points` / `sys.lines` arrays produced by `solve` in solver.odin, welds
// coincident endpoints into a degree-2 undirected graph, walks the single closed ring and returns
// one CCW `[][2]f64` polygon loop (signed shoelace area > 0) for `brep.make_extrude_solid`,
// `brep.make_revolve_solid` and hw_polygon CSG — the same loop contract `discretize_sketch` emits.
// Every allocation is explicit and owned by the caller (`loop_extract_destroy`); no global state.

// Ordered polygon contour extracted from a solved sketch.
// `signed_area` is the exact shoelace area and is always positive when `ok == true`; `perimeter`
// is the sum of the closed edge lengths; `is_closed` reports that every endpoint matched within
// `weld_tol` (a single ring with no degree-1 or branching vertex survived the walk).
Loop_Extract_Result :: struct {
	pts:         [][2]f64, // ordered CCW polygon contour, owned by allocator
	signed_area: f64, // always >= 0 when ok == true (exact shoelace area)
	perimeter:   f64, // sum of edge lengths
	is_closed:   bool, // true when every endpoint matched cleanly within tol
}

// False for NaN, +Inf and -Inf so geometry rejection stays a single explicit test.
@(private = "file")
loop_finite_f64 :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

@(private = "file")
loop_finite_pt :: proc(p: [2]f64) -> bool {
	return loop_finite_f64(p[0]) && loop_finite_f64(p[1])
}

// One welded sketch vertex: the ring walk needs exactly two incident neighbours, so the adjacency
// list is a fixed pair and `deg` keeps counting past 2 to report branching errors precisely.
@(private = "file")
Loop_Weld_Vertex :: struct {
	pos: [2]f64,
	deg: int,
	nbr: [2]int,
}

@(private = "file")
loop_weld_has_neighbor :: proc(v: Loop_Weld_Vertex, other: int) -> bool {
	for k in 0 ..< 2 {
		if k < v.deg && v.nbr[k] == other {
			return true
		}
	}
	return false
}

// Returns the welded vertex id for `p`, creating one when no existing vertex lies within `tol`.
// `tol == 0` degrades to an exact coordinate match instead of welding unrelated points.
@(private = "file")
loop_weld_vertex :: proc(verts: ^[dynamic]Loop_Weld_Vertex, p: [2]f64, tol: f64) -> int {
	tol2 := tol * tol
	for v, i in verts^ {
		dx := v.pos[0] - p[0]
		dy := v.pos[1] - p[1]
		if dx * dx + dy * dy <= tol2 {
			return i
		}
	}
	append(verts, Loop_Weld_Vertex{pos = p})
	return len(verts^) - 1
}

@(private = "file")
loop_weld_add_edge :: proc(v: ^Loop_Weld_Vertex, other: int) {
	if v.deg < 2 {
		v.nbr[v.deg] = other
	}
	v.deg += 1
}

// Chains `sys.lines` into a single closed simple polygon loop by matching endpoints within
// `weld_tol` mm (handles both shared point indices and coincident-constrained pairs!).
// Returns ok=false with an actionable error message if the lines do not form a single closed loop.
// The caller owns `err_msg` (free it when `!ok`) and `res.pts` (free it with
// `loop_extract_destroy` when `ok`).
extract_closed_loop :: proc(
	sys: ^Solver_System,
	weld_tol := 1e-4,
	allocator := context.allocator,
) -> (res: Loop_Extract_Result, err_msg: string, ok: bool) {
	// Reject a nil system before touching any device: a partially built sketch would otherwise
	// look like an empty loop instead of a programming error.
	if sys == nil {
		return {}, fmt.aprintf(
			"extract_closed_loop: nil solver system; pass a solved sketch built by the sketch2d API",
			allocator = allocator), false
	}
	if !loop_finite_f64(weld_tol) || weld_tol < 0 {
		return {}, fmt.aprintf(
			"extract_closed_loop: weld_tol must be a finite, non-negative mm distance (got %v)",
			weld_tol, allocator = allocator), false
	}

	edge_count := len(sys.lines)
	if edge_count < 3 {
		return {}, fmt.aprintf(
			"extract_closed_loop: sketch has %d line(s); a closed contour needs at least 3 (add lines to close the profile)",
			edge_count, allocator = allocator), false
	}

	point_count := len(sys.points)
	for line, li in sys.lines {
		if line.p0 < 0 || line.p0 >= point_count || line.p1 < 0 || line.p1 >= point_count {
			return {}, fmt.aprintf(
				"extract_closed_loop: line %d references points %d/%d outside 0..<%d; rebuild the solver system",
				li, line.p0, line.p1, point_count, allocator = allocator), false
		}
	}

	verts := make([dynamic]Loop_Weld_Vertex, 0, 2 * edge_count, allocator)
	defer delete(verts)

	// `edge_v[i]` is the welded (vertex, vertex) pair of `sys.lines[i]`, so error messages can name
	// the offending line index and the ring walk can mark every line it consumed.
	edge_v := make([][2]int, edge_count, allocator)
	defer delete(edge_v, allocator)

	for li in 0 ..< edge_count {
		line := sys.lines[li]
		a := sys.points[line.p0]
		b := sys.points[line.p1]
		pa := [2]f64{a.x, a.y}
		pb := [2]f64{b.x, b.y}
		if !loop_finite_pt(pa) || !loop_finite_pt(pb) {
			return {}, fmt.aprintf(
				"extract_closed_loop: line %d has a non-finite endpoint (%v, %v)-(%v, %v); fix the coordinates or re-solve the sketch",
				li, pa[0], pa[1], pb[0], pb[1], allocator = allocator), false
		}
		v0 := loop_weld_vertex(&verts, pa, weld_tol)
		v1 := loop_weld_vertex(&verts, pb, weld_tol)
		if v0 == v1 {
			return {}, fmt.aprintf(
				"extract_closed_loop: line %d collapses to a single vertex at (%v, %v); delete the zero-length line",
				li, pa[0], pa[1], allocator = allocator), false
		}
		if loop_weld_has_neighbor(verts[v0], v1) {
			return {}, fmt.aprintf(
				"extract_closed_loop: line %d duplicates the edge between (%v, %v) and (%v, %v); remove the doubled line",
				li, verts[v0].pos[0], verts[v0].pos[1], verts[v1].pos[0], verts[v1].pos[1],
				allocator = allocator), false
		}
		edge_v[li] = {v0, v1}
		loop_weld_add_edge(&verts[v0], v1)
		loop_weld_add_edge(&verts[v1], v0)
	}

	// A single closed ring means every vertex joins exactly two lines: degree 1 is an open sketch,
	// degree >= 3 branches into two profiles (or a dangling spur) that cannot be one contour.
	for v in verts {
		if v.deg == 2 {
			continue
		}
		if v.deg == 1 {
			return {}, fmt.aprintf(
				"open sketch: found degree-1 endpoint at (%v, %v); add a closing line or coincident constraint",
				v.pos[0], v.pos[1], allocator = allocator), false
		}
		return {}, fmt.aprintf(
			"branching sketch: vertex at (%v, %v) has degree %d; remove the extra line at that point or split the profile",
			v.pos[0], v.pos[1], v.deg, allocator = allocator), false
	}

	vert_count := len(verts)
	order := make([dynamic]int, 0, vert_count, allocator)
	defer delete(order)
	visited := make([]bool, vert_count, allocator)
	defer delete(visited, allocator)

	// Walk the ring: from each vertex follow the neighbour that is not the one we came from. On a
	// degree-2 graph this is deterministic and terminates when the walk returns to the start vertex.
	cur := 0
	prev := -1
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
		if cur == order[0] {
			break
		}
	}

	if len(order) != vert_count {
		return {}, fmt.aprintf(
			"disconnected sketch: the loop from (%v, %v) closes after %d of %d welded vertices; connect the remaining %d line(s) into a single contour",
			verts[order[0]].pos[0], verts[order[0]].pos[1], len(order), vert_count,
			edge_count - len(order), allocator = allocator), false
	}

	// Every line must be consumed by the ring: an unvisited line is a detached profile (or a
	// duplicate edge) that would silently vanish from the extruded solid.
	seen := make([]bool, edge_count, allocator)
	defer delete(seen, allocator)
	for i in 0 ..< len(order) {
		va := order[i]
		vb := order[(i + 1) % len(order)]
		matched := false
		for li in 0 ..< edge_count {
			if seen[li] {
				continue
			}
			if (edge_v[li][0] == va && edge_v[li][1] == vb) ||
			   (edge_v[li][0] == vb && edge_v[li][1] == va) {
				seen[li] = true
				matched = true
				break
			}
		}
		if !matched {
			return {}, fmt.aprintf(
				"extract_closed_loop: internal loop-walk mismatch between (%v, %v) and (%v, %v); the sketch topology is not a single closed ring",
				verts[va].pos[0], verts[va].pos[1], verts[vb].pos[0], verts[vb].pos[1],
				allocator = allocator), false
		}
	}
	for li in 0 ..< edge_count {
		if seen[li] {
			continue
		}
		va := edge_v[li][0]
		vb := edge_v[li][1]
		return {}, fmt.aprintf(
			"disconnected sketch: line %d between (%v, %v) and (%v, %v) is not part of the closed loop; remove it or connect it into the contour",
			li, verts[va].pos[0], verts[va].pos[1], verts[vb].pos[0], verts[vb].pos[1],
			allocator = allocator), false
	}

	pts := make([dynamic][2]f64, 0, len(order), allocator)
	keep_pts := false
	defer {
		if !keep_pts {
			delete(pts)
		}
	}
	for i in 0 ..< len(order) {
		append(&pts, verts[order[i]].pos)
	}

	n := len(pts)
	area2 := 0.0
	perimeter := 0.0
	for i in 0 ..< n {
		pa := pts[i]
		pb := pts[(i + 1) % n]
		area2 += pa[0] * pb[1] - pb[0] * pa[1]
		dx := pb[0] - pa[0]
		dy := pb[1] - pa[1]
		perimeter += math.sqrt(dx * dx + dy * dy)
	}
	area := 0.5 * area2
	if !loop_finite_f64(area) || !loop_finite_f64(perimeter) {
		return {}, fmt.aprintf(
			"extract_closed_loop: loop area/perimeter overflowed to a non-finite value; check the sketch coordinates",
			allocator = allocator), false
	}

	// Degenerate rejection is tied to the weld tolerance: a loop thinner than `weld_tol` is exactly
	// the geometry the welding step was allowed to collapse, so it cannot become a solid section.
	area_eps := 1e-12
	if weld_tol > 0 {
		area_eps = weld_tol * weld_tol
	}
	if math.abs(area) <= area_eps {
		return {}, fmt.aprintf(
			"degenerate sketch: loop area %v mm^2 is within %v of zero; move the points apart or delete the collinear lines",
			area, area_eps, allocator = allocator), false
	}

	// The shoelace sign is the winding: negative means clockwise, so reverse the vertex order once
	// (in place, no extra allocation) to guarantee the CCW contour downstream booleans expect.
	if area < 0 {
		for i in 0 ..< n / 2 {
			j := n - 1 - i
			tmp := pts[i]
			pts[i] = pts[j]
			pts[j] = tmp
		}
		area = -area
	}

	keep_pts = true
	res.pts = pts[:]
	res.signed_area = area
	res.perimeter = perimeter
	res.is_closed = true
	return res, "", true
}

// Frees the contour owned by a successful `extract_closed_loop` result (no-op on a zero result).
loop_extract_destroy :: proc(res: ^Loop_Extract_Result, allocator := context.allocator) {
	if res == nil {
		return
	}
	if len(res.pts) > 0 {
		delete(res.pts, allocator)
	}
	res^ = {}
}
