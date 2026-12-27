package sketch2d

import "core:math"
import "core:mem"
import "core:testing"

// Role: Analytical parity checks spanning sketch discretization and the 2D constraint solver.
// Wiring: Drives src/sketch2d/discretize.odin (arc sagitta bounds against the closed-form circle,
// Bezier endpoint pinning plus convex-hull containment) and src/sketch2d/solver.odin (exact DOF
// accounting per added constraint, redundant-but-compatible vs. truly conflicting rows) under a
// `mem.Tracking_Allocator`, so every sampled buffer and solver scratch array must be returned
// before the outer test asserts zero outstanding allocations.

// ---------------------------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------------------------

// Runs once per outer test *after* its helper (which owns every `defer`) has returned, so any
// outstanding allocation is a genuine leak rather than an in-flight buffer.
@(private = "file")
dsp_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// Local NaN/Inf predicate: keeps the assertions independent of package internals.
@(private = "file")
dsp_finite :: proc(dsp_x: f64) -> bool {
	return !(math.is_nan(dsp_x) || math.is_inf(dsp_x, 0))
}

// Worst radial gap between the true circle and any chord midpoint: the sagitta of an inscribed
// polygon segment, i.e. exactly what `chordal_mm` is supposed to bound.
@(private = "file")
dsp_worst_sagitta :: proc(dsp_pts: [][2]f64, dsp_center: [2]f64, dsp_radius: f64) -> f64 {
	dsp_worst := 0.0
	if len(dsp_pts) < 2 {
		return dsp_worst
	}
	dsp_hi := len(dsp_pts) - 1
	for dsp_i in 0 ..< dsp_hi {
		dsp_mid := [2]f64 {
			(dsp_pts[dsp_i][0] + dsp_pts[dsp_i + 1][0]) * 0.5,
			(dsp_pts[dsp_i][1] + dsp_pts[dsp_i + 1][1]) * 0.5,
		}
		dsp_d := math.hypot(dsp_mid[0] - dsp_center[0], dsp_mid[1] - dsp_center[1])
		dsp_worst = max(dsp_worst, math.abs(dsp_radius - dsp_d))
	}
	return dsp_worst
}

// ---------------------------------------------------------------------------------------------
// 1. Arc chordal-error bound
// ---------------------------------------------------------------------------------------------

// One sampled arc: endpoints must reproduce the analytic arc ends, every chord midpoint must stay
// within the deflection budget of the true circle, and every sample must sit on the circle.
@(private = "file")
dsp_arc_case :: proc(
	t: ^testing.T,
	dsp_alloc: mem.Allocator,
	dsp_center: [2]f64,
	dsp_radius: f64,
	dsp_start_rad: f64,
	dsp_sweep_rad: f64,
	dsp_chordal_mm: f64,
) {
	dsp_samples := make([dynamic][2]f64, 0, 8, dsp_alloc)
	defer delete(dsp_samples)

	discretize_arc(dsp_center, dsp_radius, dsp_start_rad, dsp_sweep_rad, dsp_chordal_mm, &dsp_samples)
	dsp_count := len(dsp_samples)
	testing.expectf(
		t,
		dsp_count >= 2,
		"arc r=%.3f sweep=%.6f chordal=%.6f produced only %d samples",
		dsp_radius,
		dsp_sweep_rad,
		dsp_chordal_mm,
		dsp_count,
	)
	if dsp_count < 2 {
		return
	}

	// Endpoint parity: the sampler pins `start` and `start + sweep` instead of accumulating steps,
	// so both ends must match the analytic expression far below the tolerance budget.
	dsp_end_rad := dsp_start_rad + dsp_sweep_rad
	dsp_want_start := [2]f64 {
		dsp_center[0] + dsp_radius * math.cos(dsp_start_rad),
		dsp_center[1] + dsp_radius * math.sin(dsp_start_rad),
	}
	dsp_want_end := [2]f64 {
		dsp_center[0] + dsp_radius * math.cos(dsp_end_rad),
		dsp_center[1] + dsp_radius * math.sin(dsp_end_rad),
	}
	dsp_first := dsp_samples[0]
	dsp_last := dsp_samples[len(dsp_samples) - 1]
	testing.expectf(
		t,
		math.abs(dsp_first[0] - dsp_want_start[0]) < 1e-12 &&
			math.abs(dsp_first[1] - dsp_want_start[1]) < 1e-12,
		"arc start (%.15e, %.15e) != (%.15e, %.15e)",
		dsp_first[0],
		dsp_first[1],
		dsp_want_start[0],
		dsp_want_start[1],
	)
	testing.expectf(
		t,
		math.abs(dsp_last[0] - dsp_want_end[0]) < 1e-12 &&
			math.abs(dsp_last[1] - dsp_want_end[1]) < 1e-12,
		"arc end (%.15e, %.15e) != (%.15e, %.15e)",
		dsp_last[0],
		dsp_last[1],
		dsp_want_end[0],
		dsp_want_end[1],
	)

	dsp_worst := dsp_worst_sagitta(dsp_samples[:], dsp_center, dsp_radius)
	testing.expectf(
		t,
		dsp_worst <= dsp_chordal_mm + 1e-9,
		"worst sagitta %.15e exceeds chordal budget %.15e (r=%.3f, start=%.6f, sweep=%.6f)",
		dsp_worst,
		dsp_chordal_mm,
		dsp_radius,
		dsp_start_rad,
		dsp_sweep_rad,
	)

	dsp_off := 0.0
	for dsp_p in dsp_samples {
		dsp_d := math.hypot(dsp_p[0] - dsp_center[0], dsp_p[1] - dsp_center[1])
		dsp_off = max(dsp_off, math.abs(dsp_d - dsp_radius))
	}
	testing.expectf(t, dsp_off <= 1e-9, "arc vertex radius error %.15e", dsp_off)
}

@(private = "file")
dsp_arc_sweep :: proc(t: ^testing.T, dsp_alloc: mem.Allocator) {
	dsp_radii := [3]f64{2.0, 15.0, 100.0}
	dsp_chordals := [3]f64{0.5, 0.05, 0.005}
	dsp_sweeps := [2]f64{0.5 * math.PI, 1.5 * math.PI}
	dsp_starts := [2]f64{0.3, -2.6}
	dsp_center := [2]f64{31.5, -12.25}

	for dsp_radius in dsp_radii {
		for dsp_chordal in dsp_chordals {
			for dsp_sweep in dsp_sweeps {
				for dsp_start in dsp_starts {
					dsp_arc_case(t, dsp_alloc, dsp_center, dsp_radius, dsp_start, dsp_sweep, dsp_chordal)
				}
			}
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Spline endpoints + convex-hull containment
// ---------------------------------------------------------------------------------------------

// One control polygon: the sampled Bezier must start/end exactly on the first/last control point
// and every sample must stay inside the control polygon's axis-aligned bounding box (a weaker but
// exact consequence of the convex-hull property).
@(private = "file")
dsp_spline_case :: proc(
	t: ^testing.T,
	dsp_alloc: mem.Allocator,
	dsp_ctrl: [][2]f64,
	dsp_segs_per_span: int,
) {
	dsp_samples := make([dynamic][2]f64, 0, 8, dsp_alloc)
	defer delete(dsp_samples)

	discretize_spline(dsp_ctrl, dsp_segs_per_span, &dsp_samples)

	if len(dsp_ctrl) <= 1 {
		testing.expect_value(t, len(dsp_samples), len(dsp_ctrl))
		if len(dsp_samples) == 1 {
			testing.expectf(
				t,
				math.abs(dsp_samples[0][0] - dsp_ctrl[0][0]) < 1e-12 &&
					math.abs(dsp_samples[0][1] - dsp_ctrl[0][1]) < 1e-12,
				"single control point was not reproduced exactly",
			)
		}
		return
	}

	if len(dsp_ctrl) == 2 {
		testing.expect_value(t, len(dsp_samples), 2)
		if len(dsp_samples) != 2 {
			return
		}
		testing.expectf(
			t,
			math.abs(dsp_samples[0][0] - dsp_ctrl[0][0]) < 1e-12 &&
				math.abs(dsp_samples[0][1] - dsp_ctrl[0][1]) < 1e-12,
			"degree-1 spline start drifted from the first control point",
		)
		testing.expectf(
			t,
			math.abs(dsp_samples[1][0] - dsp_ctrl[1][0]) < 1e-12 &&
				math.abs(dsp_samples[1][1] - dsp_ctrl[1][1]) < 1e-12,
			"degree-1 spline end drifted from the last control point",
		)
		return
	}

	dsp_degree := len(dsp_ctrl) - 1
	dsp_per_span := clamp(dsp_segs_per_span, 1, SPLINE_MAX_SEGS_PER_SPAN)
	dsp_want_samples := max(dsp_per_span * dsp_degree, 1) + 1
	testing.expect_value(t, len(dsp_samples), dsp_want_samples)
	if len(dsp_samples) != dsp_want_samples {
		return
	}

	dsp_first := dsp_samples[0]
	dsp_last := dsp_samples[len(dsp_samples) - 1]
	dsp_tail := dsp_ctrl[dsp_degree]
	testing.expectf(
		t,
		math.abs(dsp_first[0] - dsp_ctrl[0][0]) < 1e-12 &&
			math.abs(dsp_first[1] - dsp_ctrl[0][1]) < 1e-12,
		"split start (%.15e, %.15e) != first control point (%.15e, %.15e)",
		dsp_first[0],
		dsp_first[1],
		dsp_ctrl[0][0],
		dsp_ctrl[0][1],
	)
	testing.expectf(
		t,
		math.abs(dsp_last[0] - dsp_tail[0]) < 1e-12 && math.abs(dsp_last[1] - dsp_tail[1]) < 1e-12,
		"spline end (%.15e, %.15e) != last control point (%.15e, %.15e)",
		dsp_last[0],
		dsp_last[1],
		dsp_tail[0],
		dsp_tail[1],
	)

	dsp_min_x, dsp_max_x := dsp_ctrl[0][0], dsp_ctrl[0][0]
	dsp_min_y, dsp_max_y := dsp_ctrl[0][1], dsp_ctrl[0][1]
	for dsp_p in dsp_ctrl {
		dsp_min_x = min(dsp_min_x, dsp_p[0])
		dsp_max_x = max(dsp_max_x, dsp_p[0])
		dsp_min_y = min(dsp_min_y, dsp_p[1])
		dsp_max_y = max(dsp_max_y, dsp_p[1])
	}

	dsp_violation := 0.0
	for dsp_p in dsp_samples {
		dsp_violation = max(dsp_violation, dsp_min_x - dsp_p[0])
		dsp_violation = max(dsp_violation, dsp_p[0] - dsp_max_x)
		dsp_violation = max(dsp_violation, dsp_min_y - dsp_p[1])
		dsp_violation = max(dsp_violation, dsp_p[1] - dsp_max_y)
	}
	testing.expectf(
		t,
		dsp_violation <= 1e-12,
		"a spline sample left the control-hull bbox by %.15e",
		dsp_violation,
	)
}

@(private = "file")
dsp_spline_sweep :: proc(t: ^testing.T, dsp_alloc: mem.Allocator) {
	dsp_cubic := [4][2]f64{{0, 0}, {0, 100}, {100, 100}, {100, 0}}
	dsp_quartic := [5][2]f64{{0, 0}, {25, 80}, {50, -40}, {75, 80}, {100, 0}}
	dsp_skew := [6][2]f64{{-20, -10}, {-5, 40}, {10, -30}, {40, 55}, {70, -15}, {95, 20}}
	dsp_two := [2][2]f64{{-4.5, 2.25}, {13.75, -9.5}}
	dsp_one := [1][2]f64{{7.5, -3.25}}

	dsp_spline_case(t, dsp_alloc, dsp_cubic[:], SPLINE_SEGS_PER_SPAN)
	dsp_spline_case(t, dsp_alloc, dsp_quartic[:], SPLINE_SEGS_PER_SPAN)
	dsp_spline_case(t, dsp_alloc, dsp_skew[:], 4)
	dsp_spline_case(t, dsp_alloc, dsp_cubic[:], 1)
	dsp_spline_case(t, dsp_alloc, dsp_two[:], SPLINE_SEGS_PER_SPAN)
	dsp_spline_case(t, dsp_alloc, dsp_one[:], SPLINE_SEGS_PER_SPAN)
}

// ---------------------------------------------------------------------------------------------
// 3. Rectangle: exact DOF ladder + diagonal length
// ---------------------------------------------------------------------------------------------

// One anchored corner, six free coordinates, six shape equations, then a seventh (redundant)
// diagonal equation. Each step is solved so the reported `dof` must follow 5, 4, 3, 2, 1, 0, -1.
@(private = "file")
dsp_rectangle_dof :: proc(t: ^testing.T, dsp_alloc: mem.Allocator) {
	dsp_w := 40.0
	dsp_h := 25.0

	dsp_s: Solver_System
	solver_init(&dsp_s, dsp_alloc)
	defer solver_destroy(&dsp_s)

	dsp_p0 := solver_add_point(&dsp_s, 0, 0, true)
	dsp_p1 := solver_add_point(&dsp_s, 38, 3)
	dsp_p2 := solver_add_point(&dsp_s, 43, 27)
	dsp_p3 := solver_add_point(&dsp_s, -2, 29)
	dsp_bottom := solver_add_line(&dsp_s, dsp_p0, dsp_p1)
	dsp_side := solver_add_line(&dsp_s, dsp_p1, dsp_p2)
	dsp_top := solver_add_line(&dsp_s, dsp_p2, dsp_p3)
	dsp_left := solver_add_line(&dsp_s, dsp_p3, dsp_p0)

	dsp_diag := math.hypot(dsp_w, dsp_h)

	dsp_steps := [7]Solver_Constraint {
		{kind = .Horizontal, line0 = dsp_bottom},
		{kind = .Vertical, line0 = dsp_side},
		{kind = .Horizontal, line0 = dsp_top},
		{kind = .Vertical, line0 = dsp_left},
		{kind = .Distance_PP, p0 = dsp_p0, p1 = dsp_p1, value = dsp_w},
		{kind = .Distance_PP, p0 = dsp_p1, p1 = dsp_p2, value = dsp_h},
		{kind = .Distance_PP, p0 = dsp_p0, p1 = dsp_p2, value = dsp_diag},
	}
	// 6 free coordinates minus the rows added so far; the diagonal row is redundant by Pythagoras.
	dsp_want_dof := [7]int{5, 4, 3, 2, 1, 0, -1}
	dsp_want_status := [7]Solver_Status {
		.Underconstrained,
		.Underconstrained,
		.Underconstrained,
		.Underconstrained,
		.Underconstrained,
		.Solved,
		.Overconstrained,
	}

	for dsp_step, dsp_i in dsp_steps {
		_ = solver_add_constraint(&dsp_s, dsp_step)
		dsp_res := solver_solve(&dsp_s, DEFAULT_SOLVER_OPTIONS, dsp_alloc)
		testing.expect_value(t, dsp_res.dof, dsp_want_dof[dsp_i])
		testing.expect_value(t, dsp_res.status, dsp_want_status[dsp_i])
		testing.expectf(
			t,
			dsp_res.converged,
			"step %d did not converge (residual %.6e): %s",
			dsp_i,
			dsp_res.residual_norm,
			dsp_res.err_msg,
		)
	}

	dsp_c1 := dsp_s.points[dsp_p1]
	dsp_c2 := dsp_s.points[dsp_p2]
	dsp_c3 := dsp_s.points[dsp_p3]
	testing.expectf(
		t,
		math.abs(dsp_c1.x - dsp_w) < 1e-8 && math.abs(dsp_c1.y) < 1e-8,
		"solved p1 = (%.12f, %.12f) != (%.1f, 0)",
		dsp_c1.x,
		dsp_c1.y,
		dsp_w,
	)
	testing.expectf(
		t,
		math.abs(dsp_c2.x - dsp_w) < 1e-8 && math.abs(dsp_c2.y - dsp_h) < 1e-8,
		"solved p2 = (%.12f, %.12f) != (%.1f, %.1f)",
		dsp_c2.x,
		dsp_c2.y,
		dsp_w,
		dsp_h,
	)
	testing.expectf(
		t,
		math.abs(dsp_c3.x) < 1e-8 && math.abs(dsp_c3.y - dsp_h) < 1e-8,
		"solved p3 = (%.12f, %.12f) != (0, %.1f)",
		dsp_c3.x,
		dsp_c3.y,
		dsp_h,
	)

	dsp_found := math.hypot(dsp_c2.x - dsp_s.points[dsp_p0].x, dsp_c2.y - dsp_s.points[dsp_p0].y)
	testing.expectf(
		t,
		math.abs(dsp_found - dsp_diag) < 1e-8,
		"solved diagonal %.15e != sqrt(W^2 + H^2) %.15e",
		dsp_found,
		dsp_diag,
	)
}

// ---------------------------------------------------------------------------------------------
// 4. Tangency then a conflicting distance
// ---------------------------------------------------------------------------------------------

// Radius-fixed circle tangent to a horizontal and a vertical line, followed by a compatible
// redundant distance (must stay `Overconstrained`) and then an unreachable distance (must flip to
// `Inconsistent` without poisoning the geometry with NaN/Inf).
@(private = "file")
dsp_tangent_conflict :: proc(t: ^testing.T, dsp_alloc: mem.Allocator) {
	dsp_s: Solver_System
	solver_init(&dsp_s, dsp_alloc)
	defer solver_destroy(&dsp_s)

	dsp_a := solver_add_point(&dsp_s, 0, 0, true)
	dsp_b := solver_add_point(&dsp_s, 40, 0, true)
	dsp_v0 := solver_add_point(&dsp_s, 20, -10, true)
	dsp_v1 := solver_add_point(&dsp_s, 20, 10, true)
	dsp_center := solver_add_point(&dsp_s, 18, 12)

	dsp_base := solver_add_line(&dsp_s, dsp_a, dsp_b)
	dsp_axis := solver_add_line(&dsp_s, dsp_v0, dsp_v1)
	dsp_circle := solver_add_circle(&dsp_s, dsp_center, 15, true)

	_ = solver_add_constraint(&dsp_s, Solver_Constraint {
		kind = .Tangent_LC,
		line0 = dsp_base,
		circle0 = dsp_circle,
	})
	_ = solver_add_constraint(&dsp_s, Solver_Constraint {
		kind = .Tangent_LC,
		line0 = dsp_axis,
		circle0 = dsp_circle,
	})

	// 2 free coordinates against 2 tangency rows: exactly determined.
	dsp_first := solver_solve(&dsp_s, DEFAULT_SOLVER_OPTIONS, dsp_alloc)
	testing.expect_value(t, dsp_first.status, Solver_Status.Solved)
	testing.expect_value(t, dsp_first.dof, 0)
	testing.expect(t, dsp_first.converged, "circle tangent to two lines should converge")
	testing.expectf(
		t,
		dsp_first.residual_norm <= 1e-8,
		"tangency residual %.6e exceeds tolerance",
		dsp_first.residual_norm,
	)

	dsp_radius := dsp_s.circles[dsp_circle].radius
	testing.expectf(
		t,
		math.abs(dsp_radius - 15.0) < 1e-12,
		"fixed radius drifted: %.15e",
		dsp_radius,
	)

	dsp_c := dsp_s.points[dsp_center]
	dsp_base_y := dsp_s.points[dsp_a].y
	dsp_axis_x := dsp_s.points[dsp_v0].x
	testing.expectf(
		t,
		math.abs(math.abs(dsp_c.y - dsp_base_y) - dsp_radius) < 1e-8,
		"|center.y - line.y| = %.15e != R = %.15e",
		math.abs(dsp_c.y - dsp_base_y),
		dsp_radius,
	)
	testing.expectf(
		t,
		math.abs(math.abs(dsp_c.x - dsp_axis_x) - dsp_radius) < 1e-8,
		"|center.x - line.x| = %.15e != R = %.15e",
		math.abs(dsp_c.x - dsp_axis_x),
		dsp_radius,
	)

	// Redundant but compatible: the distance from the anchored origin already holds, so the solve
	// keeps converging and only the equation count grows (dof becomes negative).
	dsp_dup := math.hypot(dsp_c.x - dsp_s.points[dsp_a].x, dsp_c.y - dsp_s.points[dsp_a].y)
	_ = solver_add_constraint(&dsp_s, Solver_Constraint {
		kind = .Distance_PP,
		p0 = dsp_a,
		p1 = dsp_center,
		value = dsp_dup,
	})
	dsp_second := solver_solve(&dsp_s, DEFAULT_SOLVER_OPTIONS, dsp_alloc)
	testing.expect_value(t, dsp_second.dof, -1)
	testing.expect_value(t, dsp_second.status, Solver_Status.Overconstrained)
	testing.expect(t, dsp_second.converged, "compatible redundant row must still converge")
	testing.expectf(
		t,
		math.abs(dsp_s.points[dsp_center].y - dsp_c.y) < 1e-8,
		"redundant row moved the tangent centre: %.15e -> %.15e",
		dsp_c.y,
		dsp_s.points[dsp_center].y,
	)

	// Unreachable: the centre can only sit ~15.8 mm from the origin while tangent to both lines,
	// so a 1000 mm distance cannot be satisfied by any configuration.
	_ = solver_add_constraint(&dsp_s, Solver_Constraint {
		kind = .Distance_PP,
		p0 = dsp_a,
		p1 = dsp_center,
		value = 1000,
	})
	dsp_third := solver_solve(&dsp_s, DEFAULT_SOLVER_OPTIONS, dsp_alloc)
	testing.expect_value(t, dsp_third.dof, -2)
	testing.expect_value(t, dsp_third.status, Solver_Status.Inconsistent)
	testing.expect(t, !dsp_third.converged, "an unreachable distance must not report convergence")
	testing.expectf(
		t,
		dsp_third.residual_norm > 1e-4,
		"conflict residual %.6e is suspiciously small",
		dsp_third.residual_norm,
	)
	testing.expect(t, len(dsp_third.err_msg) > 0, "inconsistent result should carry an error message")

	for dsp_p, dsp_i in dsp_s.points {
		testing.expectf(
			t,
			dsp_finite(dsp_p.x) && dsp_finite(dsp_p.y),
			"point %d became non-finite: (%.6e, %.6e)",
			dsp_i,
			dsp_p.x,
			dsp_p.y,
		)
	}
	for dsp_cc, dsp_j in dsp_s.circles {
		testing.expectf(
			t,
			dsp_finite(dsp_cc.radius) && dsp_cc.radius >= RADIUS_MIN,
			"circle %d radius degenerated to %.6e",
			dsp_j,
			dsp_cc.radius,
		)
	}
}

// ---------------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------------

@(test)
test_discretize_arc_chordal_error_bound :: proc(t: ^testing.T) {
	dsp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&dsp_tracker, context.allocator)
	defer dsp_check_tracker(t, &dsp_tracker)
	dsp_alloc := mem.tracking_allocator(&dsp_tracker)

	dsp_arc_sweep(t, dsp_alloc)
}

@(test)
test_discretize_spline_endpoints_and_convex_hull :: proc(t: ^testing.T) {
	dsp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&dsp_tracker, context.allocator)
	defer dsp_check_tracker(t, &dsp_tracker)
	dsp_alloc := mem.tracking_allocator(&dsp_tracker)

	dsp_spline_sweep(t, dsp_alloc)
}

@(test)
test_solver_rectangle_diagonal_and_dof :: proc(t: ^testing.T) {
	dsp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&dsp_tracker, context.allocator)
	defer dsp_check_tracker(t, &dsp_tracker)
	dsp_alloc := mem.tracking_allocator(&dsp_tracker)

	dsp_rectangle_dof(t, dsp_alloc)
}

@(test)
test_solver_tangent_and_conflicting_constraints :: proc(t: ^testing.T) {
	dsp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&dsp_tracker, context.allocator)
	defer dsp_check_tracker(t, &dsp_tracker)
	dsp_alloc := mem.tracking_allocator(&dsp_tracker)

	dsp_tangent_conflict(t, dsp_alloc)
}
