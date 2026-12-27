package nurbs

import "core:math"
import "core:testing"

// Regression tests for Wave 47 offset/ssi/project fixes:
//   - Degree-0 curves & surfaces zero higher derivative rows (no uninitialized stack read).
//   - intersect_ray_sphere/cylinder/cone return 0, 0, 0 (not NaN) on non-finite inputs.
//   - ssi_uv_delta rejects +/-Inf Jacobian area and tangent vectors.
//   - ssi_clamp maps +/-Inf parameters back to lo instead of hi.

@(test)
test_wave47_degree_zero_derivs_zeroed :: proc(t: ^testing.T) {
	k := []f64{0, 1}
	c := Curve{degree = 0, knots = k, ctrl = {{1, 2, 3}}}
	length, err := curve_arc_length(&c, 0, 1)
	testing.expect_value(t, err, Basis_Error.None)
	testing.expect_value(t, length, 0.0)

	s := Surface{deg_u = 0, deg_v = 0, nu = 1, nv = 1, knots_u = k, knots_v = k, ctrl = {{4, 5, 6}}}
	sp, du, dv, duu, duv, dvv, serr := surface_eval_second_derivs_unchecked(&s, 0.5, 0.5)
	testing.expect_value(t, serr, Basis_Error.None)
	testing.expect_value(t, sp, [3]f64{4, 5, 6})
	testing.expect(t, du == [3]f64{} && dv == [3]f64{} && duu == [3]f64{} && duv == [3]f64{} && dvv == [3]f64{},
		"degree-0 surface higher derivatives must be exactly zero")
}

@(test)
test_wave47_ssi_non_finite_guards :: proc(t: ^testing.T) {
	t0, t1, hits := intersect_ray_sphere({0, 0, 0}, {math.nan_f64(), 0, 0}, SSI_Sphere{radius = 1})
	testing.expect(t, hits == 0 && t0 == 0 && t1 == 0, "NaN ray dir must return 0,0,0")

	t0, t1, hits = intersect_ray_cone({0, 0, 0}, {0, 0, math.inf_f64(1)}, SSI_Cone{axis = {0, 0, 1}, half_angle_rad = 0.5})
	testing.expect(t, hits == 0 && t0 == 0 && t1 == 0, "Inf ray dir must return 0,0,0")

	cl := ssi_clamp({math.inf_f64(1), math.nan_f64()}, {0, 0}, {1, 1})
	testing.expect_value(t, cl, [2]f64{0, 0})

	bad_sample := Surface_Sample{du = {math.inf_f64(1), 0, 0}, dv = {0, 1, 0}, normal = {0, 0, 1}}
	_, ok := ssi_uv_delta(bad_sample, {1, 0, 0})
	testing.expect(t, !ok, "Inf tangent vector must be rejected by ssi_uv_delta")
}
