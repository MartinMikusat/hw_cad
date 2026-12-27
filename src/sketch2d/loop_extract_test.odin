package sketch2d

import "core:math"
import "core:mem"
import "core:testing"

// Role: End-to-end checks for ordered closed-loop extraction (src/sketch2d/loop_extract.odin) driven
// through the same front end the CLI and MCP tools use: `parse_sketch_spec` -> `solver_solve` ->
// `extract_closed_loop`.
// Wiring: One solved 3-4-5 right triangle (CCW, area 6, perimeter 12), a clockwise rectangle that
// the extractor must reverse to a strictly positive shoelace area (plus the welded variant whose
// four corners only meet through `coincident` constraints within `weld_tol`), the four rejection
// classes (open chain, T-junction branching, two detached triangles, collinear zero-area loop), and
// a tracking-allocator sweep proving both the success and the failure path return every allocation.

// Asserts the tracker saw no leak and no bad free, then releases it.
@(private = "file")
let_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// Parses `spec` into `sys` without solving: for sketches whose declared coordinates are already the
// geometry under test. Reports a parse rejection through `t` and never leaks the error message.
@(private = "file")
let_build :: proc(
	t: ^testing.T,
	label: string,
	spec: string,
	sys: ^Solver_System,
	alloc: mem.Allocator,
) -> bool {
	err, parsed := parse_sketch_spec(spec, sys, alloc)
	if !parsed {
		testing.expectf(t, false, "%s: spec rejected on line %d: %s", label, err.line, err.message)
	}
	if len(err.message) > 0 {
		delete(err.message, alloc)
	}
	return parsed
}

// Parses `spec`, solves it and requires an exactly constrained (`dof == 0`) converged solution, so
// the loop extractor below only ever sees committed point coordinates.
@(private = "file")
let_build_solved :: proc(
	t: ^testing.T,
	label: string,
	spec: string,
	sys: ^Solver_System,
	alloc: mem.Allocator,
) -> bool {
	if !let_build(t, label, spec, sys, alloc) {
		return false
	}
	res := solver_solve(sys, DEFAULT_SOLVER_OPTIONS, alloc)
	if len(res.err_msg) > 0 {
		delete(res.err_msg, alloc)
	}
	testing.expectf(t, res.converged, "%s: solve did not converge (status %v, residual %.3e)", label, res.status, res.residual_norm)
	testing.expectf(t, res.status == Solver_Status.Solved, "%s: solver status %v is not Solved (dof %d)", label, res.status, res.dof)
	return res.converged && res.status == Solver_Status.Solved
}

// Independent shoelace implementation over the extracted contour: positive means counter-clockwise,
// which is the winding contract every downstream boolean and extrusion relies on.
@(private = "file")
let_shoelace_area :: proc(pts: [][2]f64) -> f64 {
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

// Closed-contour length of the extracted polygon (edges wrap from the last point to the first).
@(private = "file")
let_perimeter :: proc(pts: [][2]f64) -> f64 {
	n := len(pts)
	if n < 2 {
		return 0
	}
	total := 0.0
	for i in 0 ..< n {
		a := pts[i]
		b := pts[(i + 1) % n]
		total += math.hypot(b[0] - a[0], b[1] - a[1])
	}
	return total
}

// Runs the extractor on `sys` and requires a rejected sketch: no loop, no points and a concrete
// message naming the offending geometry. Everything is released on the caller's allocator.
@(private = "file")
let_expect_reject :: proc(t: ^testing.T, label: string, spec: string, alloc: mem.Allocator) {
	sys: Solver_System
	solver_init(&sys, alloc)
	defer solver_destroy(&sys)

	if !let_build(t, label, spec, &sys, alloc) {
		return
	}

	res, err_msg, ok := extract_closed_loop(&sys, 1e-4, alloc)
	testing.expectf(t, !ok, "%s: extract_closed_loop accepted a sketch that is not one closed loop", label)
	testing.expectf(t, len(err_msg) > 0, "%s: rejection carries no actionable message", label)
	testing.expectf(t, len(res.pts) == 0, "%s: rejected result still owns %d point(s)", label, len(res.pts))
	if len(err_msg) > 0 {
		delete(err_msg, alloc)
	}

	// No-op on a zero result, but keeps the ownership contract symmetric with the success path.
	loop_extract_destroy(&res, alloc)
}

// Pinned origin, horizontal base of 4, vertical leg of 3: the only solution is the 3-4-5 triangle
// with CCW winding, shoelace area 6 mm^2 and perimeter 12 mm.
@(test)
test_loop_extract_solved_345_triangle :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	spec := `# 3-4-5 right triangle: p0 pinned at the origin, legs fixed by horizontal/vertical
point p0 0 0 fixed
point p1 4 0
point p2 0 3

line l01 p0 p1
line l02 p0 p2
line l12 p1 p2

horizontal l01
vertical l02
distance p0 p1 4
distance p0 p2 3
`

	sys: Solver_System
	solver_init(&sys, context.temp_allocator)
	defer solver_destroy(&sys)

	if !let_build_solved(t, "3-4-5 triangle", spec, &sys, context.temp_allocator) {
		return
	}

	res, err_msg, ok := extract_closed_loop(&sys, 1e-4, context.temp_allocator)
	if !ok {
		testing.expectf(t, false, "3-4-5 triangle must close into one loop: %s", err_msg)
		if len(err_msg) > 0 {
			delete(err_msg, context.temp_allocator)
		}
		return
	}
	defer loop_extract_destroy(&res, context.temp_allocator)

	testing.expect(t, ok, "a solved triangle must extract a closed loop")
	testing.expect_value(t, len(res.pts), 3)
	testing.expect(t, res.is_closed, "every triangle endpoint matched, so the loop must report closed")
	testing.expectf(t, math.abs(res.signed_area - 6.0) < 1e-4, "signed area %.9f != 6", res.signed_area)
	testing.expectf(t, math.abs(res.perimeter - 12.0) < 1e-4, "perimeter %.9f != 12", res.perimeter)

	// The reported exact shoelace area must agree with an independent recomputation on `res.pts`.
	testing.expectf(t, math.abs(let_shoelace_area(res.pts) - 6.0) < 1e-4, "shoelace area on res.pts %.9f != 6", let_shoelace_area(res.pts))
	testing.expectf(t, math.abs(let_perimeter(res.pts) - 12.0) < 1e-4, "recomputed perimeter %.9f != 12", let_perimeter(res.pts))
}

// A clockwise rectangle (0,0) -> (0,5) -> (10,5) -> (10,0) has shoelace area -50, so the extractor
// must reverse the walk and hand back a strictly positive area 50 / perimeter 30 contour; the second
// half does the same through four point pairs that only meet via `coincident` within `weld_tol`.
@(test)
test_loop_extract_cw_flipped_to_ccw :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// Clockwise authored order; the ring walk keeps it and the shoelace sign must be corrected.
	cw_spec := `point a 0 0 fixed
point b 0 5 fixed
point c 10 5 fixed
point d 10 0 fixed

line ab a b
line bc b c
line cd c d
line da d a
`

	sys: Solver_System
	solver_init(&sys, context.temp_allocator)
	defer solver_destroy(&sys)

	if !let_build(t, "clockwise rectangle", cw_spec, &sys, context.temp_allocator) {
		return
	}

	res, err_msg, ok := extract_closed_loop(&sys, 1e-4, context.temp_allocator)
	if !ok {
		testing.expectf(t, false, "clockwise rectangle must still close into one loop: %s", err_msg)
		if len(err_msg) > 0 {
			delete(err_msg, context.temp_allocator)
		}
		return
	}
	testing.expect(t, ok, "a closed clockwise rectangle must extract a loop")
	testing.expect_value(t, len(res.pts), 4)
	testing.expect(t, res.is_closed, "all four corners matched, so the loop must report closed")
	testing.expectf(t, res.signed_area > 0, "clockwise input must be flipped to CCW (signed area %.9f)", res.signed_area)
	testing.expectf(t, math.abs(res.signed_area - 50.0) < 1e-4, "signed area %.9f != 50", res.signed_area)
	testing.expectf(t, math.abs(res.perimeter - 30.0) < 1e-4, "perimeter %.9f != 30", res.perimeter)

	// Strictly positive shoelace on the emitted points, not just on the reported field.
	area := let_shoelace_area(res.pts)
	testing.expectf(t, area > 0, "emitted contour winds clockwise (shoelace %.9f <= 0)", area)
	testing.expectf(t, math.abs(area - res.signed_area) < 1e-9, "reported area %.9f != shoelace %.9f", res.signed_area, area)
	testing.expectf(t, math.abs(let_perimeter(res.pts) - 30.0) < 1e-4, "recomputed perimeter %.9f != 30", let_perimeter(res.pts))

	loop_extract_destroy(&res, context.temp_allocator)

	// Welded path: each corner is split into an anchor (pinned) and a twin only millimetres/100k
	// apart, so the ring can close only if the endpoints weld within `weld_tol` (1e-4 mm). The four
	// `coincident` rows against 8 free coordinates keep the system exactly constrained.
	welded_spec := `point a0 0 0 fixed
point b0 0 5 fixed
point c0 10 5 fixed
point d0 10 0 fixed

point a1 0.00002 0
point b1 0.00003 5
point c1 10.00002 5
point d1 10 0.00003

line l0 a0 b1
line l1 b0 c1
line l2 c0 d1
line l3 d0 a1

coincident a0 a1
coincident b0 b1
coincident c0 c1
coincident d0 d1
`

	wsys: Solver_System
	solver_init(&wsys, context.temp_allocator)
	defer solver_destroy(&wsys)

	if !let_build_solved(t, "welded rectangle", welded_spec, &wsys, context.temp_allocator) {
		return
	}

	wres, werr, wok := extract_closed_loop(&wsys, 1e-4, context.temp_allocator)
	if !wok {
		testing.expectf(t, false, "welded corners must weld into one loop: %s", werr)
		if len(werr) > 0 {
			delete(werr, context.temp_allocator)
		}
		return
	}
	defer loop_extract_destroy(&wres, context.temp_allocator)

	testing.expect(t, wok, "coincident-constrained corners must weld into a loop")
	testing.expect_value(t, len(wres.pts), 4)
	testing.expect(t, wres.is_closed, "welded corners must report a closed loop")
	// The twins start a few micrometres off the anchors, so the area may differ by ~1e-4 mm^2.
	testing.expectf(t, wres.signed_area > 0, "welded contour must remain CCW (signed area %.9f)", wres.signed_area)
	testing.expectf(t, math.abs(wres.signed_area - 50.0) < 1e-3, "welded signed area %.9f != 50", wres.signed_area)
	testing.expectf(t, math.abs(wres.perimeter - 30.0) < 1e-3, "welded perimeter %.9f != 30", wres.perimeter)

	warea := let_shoelace_area(wres.pts)
	testing.expectf(t, warea > 0, "welded contour winds clockwise (shoelace %.9f <= 0)", warea)
	testing.expectf(t, math.abs(warea - wres.signed_area) < 1e-9, "welded reported area %.9f != shoelace %.9f", wres.signed_area, warea)
}

// Every way a sketch can fail to be exactly one simple closed ring must be rejected with a message
// naming the offending geometry instead of a bare code.
@(test)
test_loop_extract_error_paths :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// Three chained lines: both ends are degree 1, so the profile is open.
	open_chain := `point a 0 0
point b 4 0
point c 4 3
point d 0 3

line ab a b
line bc b c
line cd c d
`

	// A triangle with an extra spur pair meeting at the two base corners: vertices a and b end up
	// with degree 3 (two profiles branch there) and none with degree 1.
	branching := `point a 0 0
point b 4 0
point c 0 3
point d 2 -2

line ab a b
line bc b c
line ca c a
line ad a d
line db d b
`

	// Two disjoint triangles, six lines: every vertex is degree 2, so only the connectivity check
	// can catch that the walk closes after three of six welded vertices.
	two_triangles := `point a0 0 0
point a1 4 0
point a2 0 3

point b0 10 0
point b1 14 0
point b2 10 3

line t0 a0 a1
line t1 a1 a2
line t2 a2 a0
line u0 b0 b1
line u1 b1 b2
line u2 b2 b0
`

	// Three collinear points: the ring closes cleanly but encloses zero area.
	collinear := `point a 0 0
point b 1 0
point c 2 0

line ab a b
line bc b c
line ca c a
`

	let_expect_reject(t, "open chain", open_chain, context.temp_allocator)
	let_expect_reject(t, "branching T-junction", branching, context.temp_allocator)
	let_expect_reject(t, "two disconnected triangles", two_triangles, context.temp_allocator)
	let_expect_reject(t, "collinear zero-area triangle", collinear, context.temp_allocator)
}

// The extractor owns every byte it returns: a successful contour, its own rejection messages and the
// solver/spec scratch buffers must all be returned on the caller's allocator.
@(test)
test_loop_extract_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer let_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	good := `point p0 0 0 fixed
point p1 4 0
point p2 0 3

line l01 p0 p1
line l02 p0 p2
line l12 p1 p2

horizontal l01
vertical l02
distance p0 p1 4
distance p0 p2 3
`

	// Success path: the returned contour must be freed through `loop_extract_destroy`.
	sys: Solver_System
	solver_init(&sys, alloc)
	if let_build_solved(t, "leak-free triangle", good, &sys, alloc) {
		res, err_msg, ok := extract_closed_loop(&sys, 1e-4, alloc)
		testing.expect(t, ok, "solved triangle must extract a loop")
		testing.expect_value(t, len(res.pts), 3)
		if len(err_msg) > 0 {
			delete(err_msg, alloc)
		}
		if ok {
			loop_extract_destroy(&res, alloc)
		}
	}
	solver_destroy(&sys)

	// Failure path: the rejection message is caller owned, and nothing else may survive.
	bad := `point a 0 0
point b 4 0
point c 4 3

line ab a b
line bc b c
line ca c a
line cd c b
`
	bsys: Solver_System
	solver_init(&bsys, alloc)
	if let_build(t, "leak-free rejection", bad, &bsys, alloc) {
		res, err_msg, ok := extract_closed_loop(&bsys, 1e-4, alloc)
		testing.expect(t, !ok, "duplicated edge must be rejected")
		testing.expect(t, len(err_msg) > 0, "rejection must carry a message")
		if len(err_msg) > 0 {
			delete(err_msg, alloc)
		}
		loop_extract_destroy(&res, alloc)
	}
	solver_destroy(&bsys)
}
