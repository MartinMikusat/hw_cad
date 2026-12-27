package sketch2d

import "core:math"
import "core:mem"
import "core:testing"

// Role: Unit coverage for the perforated-section extractor (src/sketch2d/multi_loop.odin) and the
// axisymmetric profile builder (src/sketch2d/revolve_profile.odin).
// Wiring: Each test builds a `Solver_System` directly through `solver_init` / `solver_add_point` /
// `solver_add_line` / `solver_add_circle` (no DSL round-trip needed), then asserts the multi-loop
// contract (one CCW outer contour, every hole CW, `net_area` = outer minus holes) and the revolve
// contract (exact Pappus-Guldinus volume `2*pi*A*r_centroid`, negative-side mirroring, axis-crossing
// rejection), plus a tracking-allocator sweep proving both success and failure paths return every
// allocation. All helpers are `mlt_`-prefixed and file-scoped.

// Independent shoelace implementation (never the production `ml_signed_area`): positive means
// counter-clockwise, which is the winding contract every downstream extrude/boolean relies on.
@(private = "file")
mlt_shoelace_area :: proc(pts: [][2]f64) -> f64 {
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

// Tolerance assertion with the label folded into the message, so a failure names the quantity.
@(private = "file")
mlt_expect_near :: proc(t: ^testing.T, label: string, got, want, tol: f64) {
	testing.expectf(t, math.abs(got - want) <= tol, "%s: got %v, want %v (tol %v)", label, got, want, tol)
}

// Adds a closed 4-line ring through `c` (points then lines), returning nothing: the ring is walked
// out of the solver system like any solved sketch would be.
@(private = "file")
mlt_add_ring :: proc(sys: ^Solver_System, c: [4][2]f64) {
	base := len(sys.points)
	for p in c {
		solver_add_point(sys, p[0], p[1])
	}
	for k in 0 ..< 4 {
		solver_add_line(sys, base + k, base + (k + 1) % 4)
	}
}

// Adds a circle with its own centre point; `extract_multi_loop` discretizes it into a CW hole.
@(private = "file")
mlt_add_circle :: proc(sys: ^Solver_System, center: [2]f64, radius: f64) {
	idx := solver_add_point(sys, center[0], center[1])
	solver_add_circle(sys, idx, radius)
}

// Builds a CCW rectangular `Loop_Extract_Result` directly: the revolve tests need an exact profile
// without going through the sketch parser, and `prepare_revolve_profile` only reads `pts`/`is_closed`.
@(private = "file")
mlt_rect_loop :: proc(r0, r1, z0, z1: f64, alloc: mem.Allocator) -> Loop_Extract_Result {
	pts := make([][2]f64, 4, alloc)
	pts[0] = [2]f64{r0, z0}
	pts[1] = [2]f64{r1, z0}
	pts[2] = [2]f64{r1, z1}
	pts[3] = [2]f64{r0, z1}
	ctx := Loop_Extract_Result {
		pts         = pts,
		signed_area = (r1 - r0) * (z1 - z0),
		perimeter   = 2 * ((r1 - r0) + (z1 - z0)),
		is_closed   = true,
	}
	return ctx
}

// Asserts the tracker saw no leak and no bad free, then releases it.
@(private = "file")
mlt_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// A 40x40 plate with one r=6 bore and four r=2 corner holes: five holes, one CCW outer rectangle,
// every hole CW, and `net_area` equal to the analytic section area within the 32-segment inset.
@(test)
test_multi_loop_perforated_plate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	sys: Solver_System
	solver_init(&sys, context.temp_allocator)
	defer solver_destroy(&sys)

	mlt_add_ring(&sys, [4][2]f64{{0, 0}, {40, 0}, {40, 40}, {0, 40}})
	mlt_add_circle(&sys, [2]f64{20, 20}, 6)
	mlt_add_circle(&sys, [2]f64{6, 6}, 2)
	mlt_add_circle(&sys, [2]f64{34, 6}, 2)
	mlt_add_circle(&sys, [2]f64{6, 34}, 2)
	mlt_add_circle(&sys, [2]f64{34, 34}, 2)

	res, err_msg, ok := extract_multi_loop(&sys, 1e-4, 32, context.temp_allocator)
	testing.expectf(t, ok, "perforated 40x40 plate with 5 circles must extract (err: %s)", err_msg)
	if len(err_msg) > 0 {
		delete(err_msg, context.temp_allocator)
	}
	if !ok {
		return
	}
	defer multi_loop_destroy(&res, context.temp_allocator)

	testing.expect_value(t, res.hole_count, 5)
	testing.expect_value(t, len(res.outer), 4)
	testing.expect_value(t, len(res.holes), 5)
	testing.expect(
		t,
		mlt_shoelace_area(res.outer) > 0,
		"outer contour must be CCW (positive shoelace area)",
	)
	for hole, hi in res.holes {
		testing.expectf(
			t,
			mlt_shoelace_area(hole) < 0,
			"hole %d must be CW (negative shoelace area), got %v",
			hi,
			mlt_shoelace_area(hole),
		)
	}

	// Analytic area: 40*40 minus the bore minus four corner holes. The 32-segment circle holes are
	// inscribed polygons, so allow 2% relative slack for the discretization inset.
	want_net := 1600.0 - math.PI * 36.0 - 4.0 * math.PI * 4.0
	mlt_expect_near(t, "net_area", res.net_area, want_net, 0.02 * want_net)
}

// Nested 6x6 square hole inside a 20x20 square (exact 364.0 net area) plus the two disconnected
// rejection classes: a circle centred outside the outer square and a detached second square.
@(test)
test_multi_loop_nested_polygon_and_rejections :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// (a) 20x20 outer square with a 6x6 inner square hole: no discretization, so the area is exact.
	{
		sys: Solver_System
		solver_init(&sys, context.temp_allocator)
		mlt_add_ring(&sys, [4][2]f64{{0, 0}, {20, 0}, {20, 20}, {0, 20}})
		mlt_add_ring(&sys, [4][2]f64{{7, 7}, {13, 7}, {13, 13}, {7, 13}})

		res, err_msg, ok := extract_multi_loop(&sys, 1e-4, 32, context.temp_allocator)
		testing.expectf(t, ok, "nested squares must extract (err: %s)", err_msg)
		if len(err_msg) > 0 {
			delete(err_msg, context.temp_allocator)
		}
		if ok {
			testing.expect_value(t, res.hole_count, 1)
			testing.expect_value(t, len(res.outer), 4)
			testing.expect_value(t, len(res.holes[0]), 4)
			testing.expect(t, mlt_shoelace_area(res.outer) > 0, "outer contour must be CCW")
			testing.expect(t, mlt_shoelace_area(res.holes[0]) < 0, "inner square must become a CW hole")
			mlt_expect_near(t, "nested net_area", res.net_area, 364.0, 1e-4)
		}
		multi_loop_destroy(&res, context.temp_allocator)
		solver_destroy(&sys)
	}

	// (b) A circle centred outside the outer square is a disconnected profile: reject with a message.
	{
		sys: Solver_System
		solver_init(&sys, context.temp_allocator)
		mlt_add_ring(&sys, [4][2]f64{{0, 0}, {20, 0}, {20, 20}, {0, 20}})
		mlt_add_circle(&sys, [2]f64{30, 10}, 3)

		res, err_msg, ok := extract_multi_loop(&sys, 1e-4, 32, context.temp_allocator)
		testing.expect(t, !ok, "a circle outside the outer contour must be rejected")
		testing.expectf(
			t,
			len(err_msg) > 0,
			"rejection of an outside circle must carry an actionable message",
		)
		if len(err_msg) > 0 {
			delete(err_msg, context.temp_allocator)
		}
		multi_loop_destroy(&res, context.temp_allocator)
		solver_destroy(&sys)
	}

	// (c) A second closed square fully outside the outer square is a detached profile: reject it.
	{
		sys: Solver_System
		solver_init(&sys, context.temp_allocator)
		mlt_add_ring(&sys, [4][2]f64{{0, 0}, {20, 0}, {20, 20}, {0, 20}})
		mlt_add_ring(&sys, [4][2]f64{{24, 0}, {30, 0}, {30, 6}, {24, 6}})

		res, err_msg, ok := extract_multi_loop(&sys, 1e-4, 32, context.temp_allocator)
		testing.expect(t, !ok, "a detached square outside the outer contour must be rejected")
		testing.expectf(
			t,
			len(err_msg) > 0,
			"rejection of a detached loop must carry an actionable message",
		)
		if len(err_msg) > 0 {
			delete(err_msg, context.temp_allocator)
		}
		multi_loop_destroy(&res, context.temp_allocator)
		solver_destroy(&sys)
	}
}

// Pappus-Guldinus bushing: [3, 7] x [0, 10] revolved about the Y axis sweeps exactly 400*pi mm^3.
// The negative-side twin auto-mirrors to the identical volume, and an axis-crossing section rejects.
@(test)
test_revolve_profile_pappus_bushing :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	axis_origin := [2]f64{0, 0}
	axis_dir := [2]f64{0, 1}
	want_volume := 400.0 * math.PI // pi * (7^2 - 3^2) * 10

	// Positive-side annulus: radius 3..7, axial 0..10, centroid radius 5 -> V = 2*pi*40*5.
	{
		loop := mlt_rect_loop(3, 7, 0, 10, context.temp_allocator)
		res, err_msg, ok := prepare_revolve_profile(
			&loop,
			axis_origin,
			axis_dir,
			1e-6,
			context.temp_allocator,
		)
		testing.expectf(t, ok, "bushing profile must be accepted (err: %s)", err_msg)
		if len(err_msg) > 0 {
			delete(err_msg, context.temp_allocator)
		}
		if ok {
			testing.expect_value(t, res.min_r, 3.0)
			testing.expect_value(t, res.max_r, 7.0)
			testing.expect_value(t, res.axial_height, 10.0)
			mlt_expect_near(t, "positive-side pappus_volume", res.pappus_volume, want_volume, 1e-6)
			revolve_profile_destroy(&res, context.temp_allocator)
		}
	}

	// Negative-side twin: [-7, -3] x [0, 10] is the same bushing, mirrored onto r >= 0.
	{
		loop := mlt_rect_loop(-7, -3, 0, 10, context.temp_allocator)
		res, err_msg, ok := prepare_revolve_profile(
			&loop,
			axis_origin,
			axis_dir,
			1e-6,
			context.temp_allocator,
		)
		testing.expectf(t, ok, "negative-side profile must auto-mirror (err: %s)", err_msg)
		if len(err_msg) > 0 {
			delete(err_msg, context.temp_allocator)
		}
		if ok {
			testing.expect_value(t, res.min_r, 3.0)
			testing.expect_value(t, res.max_r, 7.0)
			testing.expect_value(t, res.axial_height, 10.0)
			mlt_expect_near(t, "mirrored pappus_volume", res.pappus_volume, want_volume, 1e-6)
			revolve_profile_destroy(&res, context.temp_allocator)
		}
	}

	// Axis-crossing section: [-2, 2] x [0, 10] would self-intersect when revolved, so it rejects.
	{
		loop := mlt_rect_loop(-2, 2, 0, 10, context.temp_allocator)
		res, err_msg, ok := prepare_revolve_profile(
			&loop,
			axis_origin,
			axis_dir,
			1e-6,
			context.temp_allocator,
		)
		testing.expect(t, !ok, "a profile crossing the revolve axis must be rejected")
		testing.expectf(
			t,
			len(err_msg) > 0,
			"axis-crossing rejection must carry an actionable message",
		)
		if len(err_msg) > 0 {
			delete(err_msg, context.temp_allocator)
		}
		revolve_profile_destroy(&res, context.temp_allocator)
	}
}

// Both extractors own every byte they hand back: the success path frees through the destroy procs,
// the failure path frees the caller-owned message, and no solver/spec buffer may survive.
@(test)
test_multi_loop_and_revolve_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mlt_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	// Success path: outer square plus a nested square hole, all freed by `multi_loop_destroy`.
	{
		sys: Solver_System
		solver_init(&sys, alloc)
		mlt_add_ring(&sys, [4][2]f64{{0, 0}, {20, 0}, {20, 20}, {0, 20}})
		mlt_add_ring(&sys, [4][2]f64{{7, 7}, {13, 7}, {13, 13}, {7, 13}})

		res, err_msg, ok := extract_multi_loop(&sys, 1e-4, 32, alloc)
		testing.expect(t, ok, "leak-free multi-loop success path must extract")
		if len(err_msg) > 0 {
			delete(err_msg, alloc)
		}
		multi_loop_destroy(&res, alloc)
		solver_destroy(&sys)
	}

	// Failure path: the rejection message is caller owned and nothing else may survive.
	{
		sys: Solver_System
		solver_init(&sys, alloc)
		mlt_add_ring(&sys, [4][2]f64{{0, 0}, {20, 0}, {20, 20}, {0, 20}})
		mlt_add_circle(&sys, [2]f64{30, 10}, 3)

		res, err_msg, ok := extract_multi_loop(&sys, 1e-4, 32, alloc)
		testing.expect(t, !ok, "leak-free multi-loop rejection path must fail")
		testing.expect(t, len(err_msg) > 0, "rejection must carry a message")
		if len(err_msg) > 0 {
			delete(err_msg, alloc)
		}
		multi_loop_destroy(&res, alloc)
		solver_destroy(&sys)
	}

	// Success path: the revolve profile is freed through `revolve_profile_destroy`, the source loop
	// polygon through the same allocator it was built with.
	{
		loop := mlt_rect_loop(3, 7, 0, 10, alloc)
		res, err_msg, ok := prepare_revolve_profile(&loop, [2]f64{0, 0}, [2]f64{0, 1}, 1e-6, alloc)
		testing.expect(t, ok, "leak-free revolve success path must project")
		if len(err_msg) > 0 {
			delete(err_msg, alloc)
		}
		revolve_profile_destroy(&res, alloc)
		delete(loop.pts, alloc)
	}

	// Failure path: an axis-crossing profile returns only its caller-owned message.
	{
		loop := mlt_rect_loop(-2, 2, 0, 10, alloc)
		res, err_msg, ok := prepare_revolve_profile(&loop, [2]f64{0, 0}, [2]f64{0, 1}, 1e-6, alloc)
		testing.expect(t, !ok, "leak-free revolve rejection path must fail")
		testing.expect(t, len(err_msg) > 0, "axis-crossing rejection must carry a message")
		if len(err_msg) > 0 {
			delete(err_msg, alloc)
		}
		revolve_profile_destroy(&res, alloc)
		delete(loop.pts, alloc)
	}
}
