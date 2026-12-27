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
