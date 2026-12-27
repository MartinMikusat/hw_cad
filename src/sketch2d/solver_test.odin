package sketch2d

import "core:math"
import "core:mem"
import "core:testing"

// Role: Behavioral checks for the 2D constraint solver (LM / damped Gauss-Newton).
// Wiring: Drives src/sketch2d/solver.odin through closed-form sketch geometries (3-4-5 triangle,
// 80x50 rectangle, circle tangent to a line) and asserts status/dof classification, then sweeps a
// tracking allocator to prove solve never leaks its scratch buffers.

@(private = "file")
solver_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// Fixed origin, horizontal 30 mm base, vertical 40 mm leg: the hypotenuse must be exactly 50 mm
// and the 4 free coordinates must be pinned by the 4 residual rows (dof == 0).
@(test)
test_solver_right_triangle :: proc(t: ^testing.T) {
	s: Solver_System
	solver_init(&s)
	defer solver_destroy(&s)

	o := solver_add_point(&s, 0, 0, true)
	a := solver_add_point(&s, 28, 3)
	b := solver_add_point(&s, 33, 37)
	base := solver_add_line(&s, o, a)
	leg := solver_add_line(&s, a, b)

	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Horizontal, line0 = base})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = o, p1 = a, value = 30})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Vertical, line0 = leg})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = a, p1 = b, value = 40})

	res := solver_solve(&s)
	testing.expect_value(t, res.status, Solver_Status.Solved)
	testing.expect(t, res.converged, "right triangle should converge")
	testing.expect_value(t, res.dof, 0)
	testing.expectf(t, res.residual_norm <= 1e-8, "residual norm %.3e exceeds tolerance", res.residual_norm)

	pa := s.points[a]
	pb := s.points[b]
	testing.expectf(t, math.abs(pa.x - 30.0) < 1e-6, "base end x = %.9f != 30", pa.x)
	testing.expectf(t, math.abs(pa.y - 0.0) < 1e-6, "base end y = %.9f != 0", pa.y)
	testing.expectf(t, math.abs(pb.x - 30.0) < 1e-6, "leg end x = %.9f != 30", pb.x)
	testing.expectf(t, math.abs(pb.y - 40.0) < 1e-6, "leg end y = %.9f != 40", pb.y)

	hyp := math.hypot(pb.x - s.points[o].x, pb.y - s.points[o].y)
	testing.expectf(t, math.abs(hyp - 50.0) < 1e-6, "hypotenuse %.9f != 50", hyp)
}

// Closed 80 x 50 rectangle from one anchored corner: horizontal/vertical legs plus a parallel and
// equal-length closing side pin all 6 free coordinates (dof == 0).
@(test)
test_solver_constrained_rectangle :: proc(t: ^testing.T) {
	s: Solver_System
	solver_init(&s)
	defer solver_destroy(&s)

	p0 := solver_add_point(&s, 0, 0, true)
	p1 := solver_add_point(&s, 78, 2)
	p2 := solver_add_point(&s, 81, 49)
	p3 := solver_add_point(&s, 2, 51)
	l0 := solver_add_line(&s, p0, p1)
	l1 := solver_add_line(&s, p1, p2)
	l2 := solver_add_line(&s, p2, p3)

	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Horizontal, line0 = l0})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = p0, p1 = p1, value = 80})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Vertical, line0 = l1})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = p1, p1 = p2, value = 50})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Parallel, line0 = l2, line1 = l0})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Equal_Length, line0 = l2, line1 = l0})

	res := solver_solve(&s)
	testing.expect_value(t, res.status, Solver_Status.Solved)
	testing.expect(t, res.converged, "rectangle should converge")
	testing.expect_value(t, res.dof, 0)

	corners := [4][2]f64{{0, 0}, {80, 0}, {80, 50}, {0, 50}}
	idxs := [4]int{p0, p1, p2, p3}
	for want, i in corners {
		p := s.points[idxs[i]]
		testing.expectf(
			t,
			math.abs(p.x - want[0]) < 1e-6 && math.abs(p.y - want[1]) < 1e-6,
			"corner %d = (%.9f, %.9f) != (%.1f, %.1f)",
			i,
			p.x,
			p.y,
			want[0],
			want[1],
		)
	}
}

// Fixed horizontal line at y = 0 and a vertical line at x = 20: a radius-15 circle tangent to the
// base line must end up centred at (20, 15) on the side it started from.
@(test)
test_solver_tangent_circle_line :: proc(t: ^testing.T) {
	s: Solver_System
	solver_init(&s)
	defer solver_destroy(&s)

	a := solver_add_point(&s, 0, 0, true)
	b := solver_add_point(&s, 40, 0, true)
	v0 := solver_add_point(&s, 20, -10, true)
	v1 := solver_add_point(&s, 20, 10, true)
	center := solver_add_point(&s, 18, 12)

	base := solver_add_line(&s, a, b)
	axis := solver_add_line(&s, v0, v1)
	circle := solver_add_circle(&s, center, 15, true)

	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Tangent_LC, line0 = base, circle0 = circle})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Point_On_Line, p0 = center, line0 = axis})

	res := solver_solve(&s)
	testing.expect_value(t, res.status, Solver_Status.Solved)
	testing.expect(t, res.converged, "tangent circle should converge")
	testing.expect_value(t, res.dof, 0)

	c := s.points[center]
	testing.expectf(t, math.abs(c.x - 20.0) < 1e-6, "centre x = %.9f != 20", c.x)
	testing.expectf(t, math.abs(c.y - 15.0) < 1e-6, "centre y = %.9f != 15", c.y)
	testing.expectf(t, math.abs(s.circles[circle].radius - 15.0) < 1e-12, "fixed radius drifted")
}

// Status classification sweep: too few equations, redundant-but-compatible equations, truly
// conflicting distances, and malformed indices.
@(test)
test_solver_dof_and_inconsistent :: proc(t: ^testing.T) {
	// Underconstrained: one free point, no constraints at all.
	{
		s: Solver_System
		solver_init(&s)
		defer solver_destroy(&s)
		_ = solver_add_point(&s, 3, 4)
		res := solver_solve(&s)
		testing.expect_value(t, res.status, Solver_Status.Underconstrained)
		testing.expect_value(t, res.dof, 2)
		testing.expect(t, res.converged, "vacuously satisfied system should report converged")
		testing.expectf(t, res.residual_norm == 0, "empty residual norm %.3e != 0", res.residual_norm)
	}

	// Overconstrained but compatible: the anchor plus two identical distances and a horizontal
	// direction all agree, so the solve still converges with dof < 0.
	{
		s: Solver_System
		solver_init(&s)
		defer solver_destroy(&s)
		a := solver_add_point(&s, 0, 0, true)
		b := solver_add_point(&s, 9.5, 1)
		line := solver_add_line(&s, a, b)
		_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = a, p1 = b, value = 10})
		_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = a, p1 = b, value = 10})
		_ = solver_add_constraint(&s, Solver_Constraint{kind = .Horizontal, line0 = line})

		res := solver_solve(&s)
		testing.expect_value(t, res.status, Solver_Status.Overconstrained)
		testing.expect_value(t, res.dof, -1)
		testing.expect(t, res.converged, "redundant compatible constraints should still converge")
		testing.expectf(t, math.abs(s.points[b].x - 10.0) < 1e-5, "solution x = %.9f != 10", s.points[b].x)
		testing.expectf(t, math.abs(s.points[b].y) < 1e-5, "solution y = %.9f != 0", s.points[b].y)
	}

	// Inconsistent: the same pair of points cannot sit at both 10 and 25 from the anchor.
	{
		s: Solver_System
		solver_init(&s)
		defer solver_destroy(&s)
		a := solver_add_point(&s, 0, 0, true)
		b := solver_add_point(&s, 12, 0)
		_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = a, p1 = b, value = 10})
		_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = a, p1 = b, value = 25})

		res := solver_solve(&s)
		testing.expect_value(t, res.status, Solver_Status.Inconsistent)
		testing.expect(t, !res.converged, "conflicting distances must not report convergence")
		testing.expectf(t, res.residual_norm > 1e-4, "conflict residual %.3e is suspiciously small", res.residual_norm)
		testing.expect(t, len(res.err_msg) > 0, "inconsistent result should carry an error message")
	}

	// Invalid input: point index out of range, reported without touching the geometry.
	{
		s: Solver_System
		solver_init(&s)
		defer solver_destroy(&s)
		a := solver_add_point(&s, 0, 0)
		_ = solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = a, p1 = 7, value = 5})

		res := solver_solve(&s)
		testing.expect_value(t, res.status, Solver_Status.Invalid_Input)
		testing.expect(t, !res.converged, "invalid input must not report convergence")
		testing.expect(t, len(res.err_msg) > 0, "invalid input should carry an error message")
	}
}

// Every scratch buffer of solver_solve must be returned, including on the failure paths.
@(test)
test_solver_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer solver_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	s: Solver_System
	solver_init(&s, alloc)
	defer solver_destroy(&s)

	// Free centre (2 vars) plus a free radius (1 var) against three rows: exercises both the
	// point-column and the circle-radius-column halves of the variable map.
	a := solver_add_point(&s, 0, 0, true)
	b := solver_add_point(&s, 40, 0, true)
	v0 := solver_add_point(&s, 20, -10, true)
	v1 := solver_add_point(&s, 20, 10, true)
	center := solver_add_point(&s, 18, 12)

	base := solver_add_line(&s, a, b)
	axis := solver_add_line(&s, v0, v1)
	circle := solver_add_circle(&s, center, 10)

	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Tangent_LC, line0 = base, circle0 = circle})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Point_On_Line, p0 = center, line0 = axis})
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Radius, circle0 = circle, value = 15})

	opts := DEFAULT_SOLVER_OPTIONS
	opts.max_iters = 4 // deliberately stop short so the non-converged exit path is exercised
	first := solver_solve(&s, opts, alloc)
	testing.expect(t, first.iters <= 4, "iteration cap was not honoured")

	res := solver_solve(&s, DEFAULT_SOLVER_OPTIONS, alloc)
	testing.expect_value(t, res.status, Solver_Status.Solved)
	testing.expect_value(t, res.dof, 0)
	testing.expect(t, res.converged, "fully constrained geometry should converge")
	testing.expectf(t, math.abs(s.circles[circle].radius - 15.0) < 1e-6, "radius %.9f != 15", s.circles[circle].radius)
	testing.expectf(t, math.abs(s.points[center].y - 15.0) < 1e-6, "centre y %.9f != 15", s.points[center].y)
}
