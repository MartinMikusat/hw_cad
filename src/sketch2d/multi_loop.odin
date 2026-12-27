package sketch2d

import "core:fmt"
import "core:math"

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

// Outer contour plus inner holes extracted from a solved sketch.
// `outer` is a single CCW polygon (`signed_area > 0`); each `holes[i]` is a CW loop
// (`signed_area < 0`) built either from a closed line ring or from a discretized circle;
// `net_area` is the outer shoelace area minus the summed hole areas and is always > 0 on success.
Multi_Loop_Result :: struct {
	outer:      [][2]f64, // single CCW outer polygon contour (signed area > 0)
	holes:      [][][2]f64, // CW inner hole contours (polygon loops + discretized circles)
	net_area:   f64, // outer area minus sum of hole areas
	hole_count: int, // len(holes)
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

// Returns the welded vertex id for `p`, creating one when no existing vertex lies within `tol`.
// `tol == 0` degrades to an exact coordinate match instead of welding unrelated points.
@(private = "file")
ml_weld_vertex :: proc(verts: ^[dynamic]ML_Vertex, p: [2]f64, tol: f64) -> int {
	tol2 := tol * tol
	for v, i in verts^ {
		dx := v.pos[0] - p[0]
		dy := v.pos[1] - p[1]
		if dx * dx + dy * dy <= tol2 {
			return i
		}
	}
	append(verts, ML_Vertex{pos = p})
	return len(verts^) - 1
}

@(private = "file")
ml_weld_add_edge :: proc(v: ^ML_Vertex, other: int) {
	if v.deg < 2 {
		v.nbr[v.deg] = other
	}
	v.deg += 1
}

// Exact shoelace area of a closed polygon: positive is CCW, negative is CW.
@(private = "file")
ml_signed_area :: proc(pts: [][2]f64) -> f64 {
	n := len(pts)
	if n < 3 {
		return 0
	}
	area2 := 0.0
	for i in 0 ..< n {
		a := pts[i]
		b := pts[(i + 1) % n]
		area2 += a[0] * b[1] - b[0] * a[1]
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
@(private = "file")
ml_centroid :: proc(pts: [][2]f64) -> [2]f64 {
	n := len(pts)
	if n == 0 {
		return {}
	}
	area2 := 0.0
	cx := 0.0
	cy := 0.0
	for i in 0 ..< n {
		a := pts[i]
		b := pts[(i + 1) % n]
		cr := a[0] * b[1] - b[0] * a[1]
		area2 += cr
		cx += (a[0] + b[0]) * cr
		cy += (a[1] + b[1]) * cr
	}
	if math.abs(area2) <= 1e-18 {
		sum := [2]f64{0, 0}
		for p in pts {
			sum[0] += p[0]
			sum[1] += p[1]
		}
		return [2]f64{sum[0] / f64(n), sum[1] / f64(n)}
	}
	// area2 == 2 * area, so the standard 1 / (6 * area) divisor becomes 1 / (3 * area2).
	div := 3.0 * area2
	return [2]f64{cx / div, cy / div}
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
		v0 := ml_weld_vertex(&verts, pa, weld_tol)
		v1 := ml_weld_vertex(&verts, pb, weld_tol)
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

	// Every smaller ring is a hole only if it lies strictly inside the outer contour; a detached
	// profile would otherwise silently vanish from the extruded solid.
	for li in 0 ..< loop_count {
		if li == outer_idx {
			continue
		}
		hole := loops[li]
		v0 := hole[0]
		c := ml_centroid(hole)
		if !ml_strictly_inside(v0, res.outer, boundary_tol) ||
		   !ml_strictly_inside(c, res.outer, boundary_tol) {
			return {}, fmt.aprintf(
				"disconnected sketch loop lies outside outer contour: the loop near (%v, %v) with centroid (%v, %v) is not strictly inside the outer contour; move it inside or merge it into the outer loop",
				v0[0], v0[1], c[0], c[1], allocator = allocator), false
		}
		// Holes are normalized to CW (signed area < 0) so the outer/hole windings differ.
		if areas[li] > 0 {
			ml_reverse_in_place(hole)
		}
		loops[li] = nil
		append(&holes_dyn, hole)
		hole_area_sum += math.abs(areas[li])
	}

	// Circles inside the outer contour become CW polygonal holes: descending angle with a flipped
	// y term yields clockwise vertices directly (no post-hoc reversal needed).
	segs := circle_segs
	if segs < 8 {
		segs = 8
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
		if !ml_strictly_inside(center, res.outer, boundary_tol) {
			return {}, fmt.aprintf(
				"disconnected sketch circle lies outside outer contour: circle %d centred at (%v, %v) with radius %v is not strictly inside the outer contour; move it inside or enlarge the outer loop",
				ci, center[0], center[1], circle.radius, allocator = allocator), false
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
		hole_area_sum += math.abs(ml_signed_area(hole))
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

	res.holes = holes_dyn[:]
	res.net_area = net_area
	res.hole_count = len(res.holes)
	keep_holes = true
	keep_loops = true // every ring was either transferred into `res` or set to nil above
	success = true
	return res, "", true
}

// Frees the outer contour, every hole contour and the hole slice itself (no-op on a zero result).
multi_loop_destroy :: proc(res: ^Multi_Loop_Result, allocator := context.allocator) {
	if res == nil {
		return
	}
	if len(res.outer) > 0 {
		delete(res.outer, allocator)
	}
	for hole in res.holes {
		if len(hole) > 0 {
			delete(hole, allocator)
		}
	}
	if res.holes != nil {
		delete(res.holes, allocator)
	}
	res^ = {}
}
