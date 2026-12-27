package nurbs

import "core:math"
import "core:testing"

// Wave 15 regression: curve_curve_closest_points must reject samples == max(int) cleanly
// instead of wrapping `samples + 1` to negative and panicking on slice bounds.
@(test)
test_project_samples_overflow_rejected :: proc(t: ^testing.T) {
	c1 := Curve{
		degree = 1,
		ctrl   = {{0, 0, 0}, {10, 0, 0}},
		knots  = {0, 0, 1, 1},
	}
	c2 := Curve{
		degree = 1,
		ctrl   = {{0, 5, 0}, {10, 5, 0}},
		knots  = {0, 0, 1, 1},
	}
	_, err := curve_curve_closest_points(&c1, &c2, max(int), 16, 1e-8)
	testing.expect_value(t, err, Basis_Error.Invalid_Knots)
}

// Wave 15 regression: curve_closest_point on a zero-speed cusp/collapsed span at midpoint
// must not fail convergence solely because speed2 == 0.
@(test)
test_project_zero_tangent_converges :: proc(t: ^testing.T) {
	// Degenerate constant curve (all control points identical): speed2 == 0 everywhere, g == 0.
	c := Curve{
		degree = 1,
		ctrl   = {{3, 4, 5}, {3, 4, 5}},
		knots  = {0, 0, 1, 1},
	}
	res, err := curve_closest_point(&c, {3, 4, 5}, 4, 8, 1e-8)
	testing.expect_value(t, err, Basis_Error.None)
	testing.expect(t, res.converged, "exact hit with speed2 == 0 must report converged")
	testing.expect(t, math.abs(res.dist) < 1e-9)
}
