package sketch2d

import "core:math"
import "core:testing"

// Wave 19 regression: huge angle targets (1e12 rad) must wrap in O(1) instead of hanging in a
// subtraction loop, and vacuous self-referential constraints must be rejected cleanly.
@(test)
test_solver_wave19_regressions :: proc(t: ^testing.T) {
	sys: Solver_System
	solver_init(&sys)
	defer solver_destroy(&sys)

	p0 := solver_add_point(&sys, 0, 0, true)
	p1 := solver_add_point(&sys, 10, 0, true)
	p2 := solver_add_point(&sys, 0, 10, false)
	l0 := solver_add_line(&sys, p0, p1)
	l1 := solver_add_line(&sys, p0, p2)
	// 1e12 * 2*PI + PI/2 is equivalent to PI/2.
	_ = solver_add_constraint(&sys, Solver_Constraint{
		kind  = .Angle,
		line0 = l0,
		line1 = l1,
		value = 1.0e12 * 2.0 * math.PI + math.PI * 0.5,
	})
	res := solver_solve(&sys)
	testing.expect(t, res.status != .Invalid_Input)
	testing.expect(t, res.residual_norm < 1e-6, "huge wrapped angle target must converge immediately")

	// Self-referential constraints must be rejected as Invalid_Input.
	bad_cases := []Solver_Constraint{
		{kind = .Coincident, p0 = p0, p1 = p0},
		{kind = .Distance_PP, p0 = p0, p1 = p0, value = 0},
		{kind = .Parallel, line0 = l0, line1 = l0},
		{kind = .Angle, line0 = l0, line1 = l0, value = 0},
	}
	for bc in bad_cases {
		s2: Solver_System
		solver_init(&s2)
		defer solver_destroy(&s2)
		q0 := solver_add_point(&s2, 0, 0)
		q1 := solver_add_point(&s2, 1, 0)
		_ = solver_add_line(&s2, q0, q1)
		_ = solver_add_constraint(&s2, bc)
		br := solver_solve(&s2)
		testing.expect_value(t, br.status, Solver_Status.Invalid_Input)
	}
}
