// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, f5aa90d)
// Source: source/SMLib/src/SmNurbsCrv.cpp and source/SMLib/src/SmNurbsSrf.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import la "core:math/linalg"
import "core:testing"

@(test)
test_project_quarter_circle :: proc(t: ^testing.T) {
	c := Curve{
		degree = 2,
		knots = {0, 0, 0, 1, 1, 1},
		ctrl = {{10, 0, 0}, {10, 10, 0}, {0, 10, 0}},
		weights = {1, math.SQRT_TWO * 0.5, 1},
	}
	// An odd interval count keeps the exact midpoint off the seed grid.
	hit, err := curve_closest_point(&c, {20, 20, 0}, samples = 31)
	axis := 10.0 / math.SQRT_TWO
	testing.expect(t, err == .None && hit.converged)
	testing.expect(t, la.length(hit.point - [3]f64{axis, axis, 0}) < 1e-8)
	testing.expect(t, math.abs(hit.dist - (20 * math.SQRT_TWO - 10)) < 1e-8)

	on, u, dist, off_err := point_on_curve(&c, {6, 8, 4})
	testing.expect(t, off_err == .None && !on && math.abs(dist - 4) < 1e-9)
	p, eval_err := curve_eval(&c, u)
	testing.expect(t, eval_err == .None && la.length(p - [3]f64{6, 8, 0}) < 1e-7)
	member, _, _, member_err := point_on_curve(&c, {6, 8, 0})
	testing.expect(t, member_err == .None && member)
}

@(test)
test_project_bilinear_saddle :: proc(t: ^testing.T) {
	// On x in [0,1], y in [-1,0], z = xy is nonpositive. Only the
	// origin attains the lower bound of 5 for distance to (0,0,5).
	s := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 1, 1},
		knots_v = {-1, -1, 0, 0},
		ctrl = {{0, -1, 0}, {0, 0, 0}, {1, -1, -1}, {1, 0, 0}},
	}
	hit, err := surface_closest_point(&s, {0, 0, 5})
	testing.expect(t, err == .None && hit.converged)
	testing.expect(t, la.length(hit.point) < 1e-9 && math.abs(hit.dist - 5) < 1e-9)
	on, u, v, dist, member_err := point_on_surface(&s, {0.4, -0.3, -0.12})
	testing.expect(t, member_err == .None && on && dist < 1e-8)
	testing.expect(t, math.abs(u - 0.4) < 1e-8 && math.abs(v + 0.3) < 1e-8)
}

@(test)
test_project_cylinder :: proc(t: ^testing.T) {
	w := math.SQRT_TWO * 0.5
	s := Surface{
		deg_u = 2, deg_v = 1, nu = 3, nv = 2,
		knots_u = {0, 0, 0, 1, 1, 1},
		knots_v = {2, 2, 7, 7},
		ctrl = {{5, 0, 0}, {5, 0, 10}, {5, 5, 0}, {5, 5, 10}, {0, 5, 0}, {0, 5, 10}},
		weights = {1, 1, w, w, 1, 1},
	}
	hit, err := surface_closest_point(&s, {12, 0, 3})
	testing.expect(t, err == .None && hit.converged)
	testing.expect(t, la.length(hit.point - [3]f64{5, 0, 3}) < 1e-7)
	testing.expect(t, math.abs(hit.dist - 7) < 1e-7)
}

@(test)
test_project_skew_lines :: proc(t: ^testing.T) {
	a := Curve{degree = 1, knots = {2, 2, 7, 7}, ctrl = {{-2, 0, 0}, {3, 0, 0}}}
	b := Curve{degree = 1, knots = {-2, -2, 5, 5}, ctrl = {{-2, -2, 4}, {5, 5, 4}}}
	// The common perpendicular runs along Z at x = y = 0.
	hit, err := curve_curve_closest_points(&a, &b)
	testing.expect(t, err == .None && hit.converged && math.abs(hit.dist - 4) < 1e-9)
	testing.expect(t, math.abs(hit.u1 - 4) < 1e-9 && math.abs(hit.u2) < 1e-9)
	testing.expect(t, la.length(hit.p1) < 1e-9 && la.length(hit.p2 - [3]f64{0, 0, 4}) < 1e-9)
}

@(test)
test_project_intersection :: proc(t: ^testing.T) {
	a := Curve{
		degree = 2,
		knots = {0, 0, 0, 1, 1, 1},
		ctrl = {{0, 0, 0}, {0.5, 0, 0}, {1, 1, 0}},
	}
	b := Curve{degree = 1, knots = {0, 0, 1, 1}, ctrl = {{0.3, -1, 0}, {0.3, 1, 0}}}
	hit, err := curve_curve_closest_points(&a, &b)
	testing.expect(t, err == .None && hit.converged && hit.dist < 1e-7)
	testing.expect(t, la.length(hit.p1 - [3]f64{0.3, 0.09, 0}) < 1e-7)
}

// Non-finite values must be produced at run time: `0.0 / 0.0` written as a
// constant expression is a compile error in Odin.
@(private = "file")
project_test_nonfinite :: proc(want_inf, pad: int) -> f64 {
	zero := f64(pad)
	if want_inf != 0 {
		return 1.0 / zero
	}
	return zero / zero
}

@(private = "file")
project_test_check_curve_rejected :: proc(t: ^testing.T, c: ^Curve) {
	_, closest_err := curve_closest_point(c, {0.5, 1, 0})
	testing.expect(t, closest_err == .Invalid_Knots)
	_, _, _, on_err := point_on_curve(c, {0.5, 0, 0})
	testing.expect(t, on_err == .Invalid_Knots)
	_, pair_err := curve_curve_closest_points(c, c)
	testing.expect(t, pair_err == .Invalid_Knots)
}

@(private = "file")
project_test_check_surface_rejected :: proc(t: ^testing.T, s: ^Surface) {
	_, closest_err := surface_closest_point(s, {0.5, 0.5, 1}, grid_u = 4, grid_v = 4)
	testing.expect(t, closest_err == .Invalid_Knots)
	_, _, _, _, on_err := point_on_surface(s, {0.5, 0.5, 0})
	testing.expect(t, on_err == .Invalid_Knots)
}

@(test)
test_project_rejects_non_finite_queries :: proc(t: ^testing.T) {
	nan := project_test_nonfinite(0, 0)
	inf := project_test_nonfinite(1, 0)
	c := Curve{degree = 1, knots = {0, 0, 1, 1}, ctrl = {{0, 0, 0}, {1, 0, 0}}}
	s := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 1, 1},
		knots_v = {0, 0, 1, 1},
		ctrl = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {1, 1, 0}},
	}
	nan_target := [3]f64{nan, 0, 0}
	inf_target := [3]f64{0, inf, 1}

	// A non-finite target would poison every squared-distance comparison.
	_, nan_curve_target := curve_closest_point(&c, nan_target)
	_, inf_curve_target := curve_closest_point(&c, inf_target)
	testing.expect(t, nan_curve_target == .Invalid_Knots && inf_curve_target == .Invalid_Knots)
	_, nan_srf_target := surface_closest_point(&s, nan_target)
	_, inf_srf_target := surface_closest_point(&s, inf_target)
	testing.expect(t, nan_srf_target == .Invalid_Knots && inf_srf_target == .Invalid_Knots)

	// tol must be finite and positive for the Newton solves.
	_, nan_curve_tol := curve_closest_point(&c, {0.5, 1, 0}, tol = nan)
	_, inf_curve_tol := curve_closest_point(&c, {0.5, 1, 0}, tol = inf)
	_, zero_curve_tol := curve_closest_point(&c, {0.5, 1, 0}, tol = 0)
	testing.expect(t, nan_curve_tol == .Invalid_Knots && inf_curve_tol == .Invalid_Knots)
	testing.expect(t, zero_curve_tol == .Invalid_Knots)
	_, nan_srf_tol := surface_closest_point(&s, {0.5, 0.5, 1}, tol = nan)
	_, inf_srf_tol := surface_closest_point(&s, {0.5, 0.5, 1}, tol = inf)
	_, zero_srf_tol := surface_closest_point(&s, {0.5, 0.5, 1}, tol = 0)
	testing.expect(t, nan_srf_tol == .Invalid_Knots && inf_srf_tol == .Invalid_Knots)
	testing.expect(t, zero_srf_tol == .Invalid_Knots)
	_, nan_pair_tol := curve_curve_closest_points(&c, &c, tol = nan)
	_, inf_pair_tol := curve_curve_closest_points(&c, &c, tol = inf)
	testing.expect(t, nan_pair_tol == .Invalid_Knots && inf_pair_tol == .Invalid_Knots)

	// Membership tests accept tol == 0 but never NaN/Inf or negative tol.
	_, _, _, nan_on_target := point_on_curve(&c, nan_target)
	testing.expect(t, nan_on_target == .Invalid_Knots)
	_, _, _, nan_on_tol := point_on_curve(&c, {0.5, 0, 0}, tol = nan)
	_, _, _, neg_on_tol := point_on_curve(&c, {0.5, 0, 0}, tol = -1)
	testing.expect(t, nan_on_tol == .Invalid_Knots && neg_on_tol == .Invalid_Knots)
	_, _, _, _, inf_srf_on_target := point_on_surface(&s, inf_target)
	testing.expect(t, inf_srf_on_target == .Invalid_Knots)
	_, _, _, _, nan_srf_on_tol := point_on_surface(&s, {0.5, 0.5, 0}, tol = nan)
	testing.expect(t, nan_srf_on_tol == .Invalid_Knots)
}

@(test)
test_project_rejects_non_finite_geometry :: proc(t: ^testing.T) {
	nan := project_test_nonfinite(0, 0)
	inf := project_test_nonfinite(1, 0)

	// Baseline: the same topology with finite data still solves.
	knots := [4]f64{0, 0, 1, 1}
	ctrl := [2][3]f64{{0, 0, 0}, {1, 0, 0}}
	good_w := [2]f64{1, 1}
	good := Curve{degree = 1, knots = knots[:], ctrl = ctrl[:], weights = good_w[:]}
	hit, good_err := curve_closest_point(&good, {0.5, 1, 0})
	testing.expect(t, good_err == .None && hit.converged && math.abs(hit.dist - 1) < 1e-12)

	// Non-finite or descending knots would stall or invert the span walk.
	nan_knots := [4]f64{0, 0, nan, 1}
	inf_knots := [4]f64{0, 0, 1, inf}
	desc_knots := [4]f64{0, 1, 0.5, 1}
	nan_knot_curve := Curve{degree = 1, knots = nan_knots[:], ctrl = ctrl[:]}
	inf_knot_curve := Curve{degree = 1, knots = inf_knots[:], ctrl = ctrl[:]}
	desc_knot_curve := Curve{degree = 1, knots = desc_knots[:], ctrl = ctrl[:]}
	project_test_check_curve_rejected(t, &nan_knot_curve)
	project_test_check_curve_rejected(t, &inf_knot_curve)
	project_test_check_curve_rejected(t, &desc_knot_curve)

	// Non-finite control points cannot define a finite domain.
	nan_ctrl := [2][3]f64{{0, 0, 0}, {nan, 0, 0}}
	inf_ctrl := [2][3]f64{{0, inf, 0}, {1, 0, 0}}
	nan_ctrl_curve := Curve{degree = 1, knots = knots[:], ctrl = nan_ctrl[:]}
	inf_ctrl_curve := Curve{degree = 1, knots = knots[:], ctrl = inf_ctrl[:]}
	project_test_check_curve_rejected(t, &nan_ctrl_curve)
	project_test_check_curve_rejected(t, &inf_ctrl_curve)

	// w <= 0 flips the homogeneous denominator sign; non-finite w poisons it.
	zero_w := [2]f64{1, 0}
	neg_w := [2]f64{1, -1}
	nan_w := [2]f64{1, nan}
	inf_w := [2]f64{1, inf}
	zero_w_curve := Curve{degree = 1, knots = knots[:], ctrl = ctrl[:], weights = zero_w[:]}
	neg_w_curve := Curve{degree = 1, knots = knots[:], ctrl = ctrl[:], weights = neg_w[:]}
	nan_w_curve := Curve{degree = 1, knots = knots[:], ctrl = ctrl[:], weights = nan_w[:]}
	inf_w_curve := Curve{degree = 1, knots = knots[:], ctrl = ctrl[:], weights = inf_w[:]}
	project_test_check_curve_rejected(t, &zero_w_curve)
	project_test_check_curve_rejected(t, &neg_w_curve)
	project_test_check_curve_rejected(t, &nan_w_curve)
	project_test_check_curve_rejected(t, &inf_w_curve)

	knots_u := [4]f64{0, 0, 1, 1}
	knots_v := [4]f64{0, 0, 1, 1}
	srf_ctrl := [4][3]f64{{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {1, 1, 1}}
	srf_w := [4]f64{1, 1, 1, 1}
	good_s := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = knots_u[:], knots_v = knots_v[:],
		ctrl = srf_ctrl[:], weights = srf_w[:],
	}
	_, good_srf_err := surface_closest_point(&good_s, {0.5, 0.5, 2})
	testing.expect(t, good_srf_err == .None)

	nan_knots_u := [4]f64{0, 0, nan, 1}
	inf_knots_v := [4]f64{0, 0, 1, inf}
	nan_srf_ctrl := [4][3]f64{{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {nan, 1, 1}}
	zero_srf_w := [4]f64{1, 1, 0, 1}
	nan_srf_w := [4]f64{1, nan, 1, 1}
	nan_knot_srf := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = nan_knots_u[:], knots_v = knots_v[:], ctrl = srf_ctrl[:],
	}
	inf_knot_srf := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = knots_u[:], knots_v = inf_knots_v[:], ctrl = srf_ctrl[:],
	}
	nan_ctrl_srf := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = knots_u[:], knots_v = knots_v[:], ctrl = nan_srf_ctrl[:],
	}
	zero_w_srf := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = knots_u[:], knots_v = knots_v[:],
		ctrl = srf_ctrl[:], weights = zero_srf_w[:],
	}
	nan_w_srf := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = knots_u[:], knots_v = knots_v[:],
		ctrl = srf_ctrl[:], weights = nan_srf_w[:],
	}
	project_test_check_surface_rejected(t, &nan_knot_srf)
	project_test_check_surface_rejected(t, &inf_knot_srf)
	project_test_check_surface_rejected(t, &nan_ctrl_srf)
	project_test_check_surface_rejected(t, &zero_w_srf)
	project_test_check_surface_rejected(t, &nan_w_srf)
}
