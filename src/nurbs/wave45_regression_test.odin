package nurbs

import "core:math"
import "core:testing"

// Regression tests for Wave 45 surfaces.odin fixes.

@(test)
test_wave45_coons_keeps_rational_weights_on_mixed_degree :: proc(t: ^testing.T) {
	// Two polynomial curves with differing degrees force coons_axis onto its rational refine path.
	ku1 := []f64{0, 0, 1, 1}
	ku2 := []f64{0, 0, 0, 1, 1, 1}
	kv := []f64{0, 0, 1, 1}
	cu0 := Curve{degree = 1, knots = ku1, ctrl = {{0, 0, 0}, {10, 0, 0}}}
	cu1 := Curve{degree = 2, knots = ku2, ctrl = {{0, 10, 0}, {5, 12, 2}, {10, 10, 0}}}
	cv0 := Curve{degree = 1, knots = kv, ctrl = {{0, 0, 0}, {0, 10, 0}}}
	cv1 := Curve{degree = 1, knots = kv, ctrl = {{10, 0, 0}, {10, 10, 0}}}

	s, err := surface_coons_bilinear(&cu0, &cu1, &cv0, &cv1)
	testing.expect_value(t, err, Basis_Error.None)
	defer surface_destroy(&s)

	// Interior midpoint at (0.5, 1.0) must lie on the quadratic top edge cu1(0.5) = (5, 11, 1).
	smp, e := surface_eval_sample(&s, 0.5, 1.0)
	testing.expect_value(t, e, Basis_Error.None)
	p := smp.pos
	testing.expect(t, math.abs(p[0] - 5.0) < 1e-9 && math.abs(p[1] - 11.0) < 1e-9 && math.abs(p[2] - 1.0) < 1e-9,
		"Coons patch v=1 edge must interpolate quadratic boundary exactly")
}

@(test)
test_wave45_revolve_rejects_degree_zero :: proc(t: ^testing.T) {
	k := []f64{0, 1}
	prof := Curve{degree = 0, knots = k, ctrl = {{5, 0, 0}}}
	_, err := surface_revolve(&prof, {0, 0, 0}, {0, 0, 1}, math.PI)
	testing.expect_value(t, err, Basis_Error.Invalid_Degree)
}
