package sketch2d

import "core:testing"

// Regression tests for Wave 45 solver.odin fixes.

@(test)
test_wave45_tangent_lc_degenerate_line_no_blowup :: proc(t: ^testing.T) {
	s: Solver_System
	solver_init(&s)
	defer solver_destroy(&s)
	// Degenerate zero-length line (p0 == p1) + circle tangency must converge cleanly via fallback.
	p0 := solver_add_point(&s, 0, 0, true)
	p1 := solver_add_point(&s, 0, 0, true)
	pc := solver_add_point(&s, 3, 4, true)
	l0 := solver_add_line(&s, p0, p1)
	c0 := solver_add_circle(&s, pc, 2.0, false)
	_ = solver_add_constraint(&s, Solver_Constraint{kind = .Tangent_LC, line0 = l0, circle0 = c0})

	res := solver_solve(&s)
	testing.expect(t, res.converged, "degenerate Tangent_LC must converge radius to |pc-p0|=5 without NaN/overflow")
	testing.expect(t, s.circles[c0].radius > 4.99 && s.circles[c0].radius < 5.01, "radius must solve to 5.0")
}
