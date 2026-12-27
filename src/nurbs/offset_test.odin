// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, f5aa90d)
// Source: source/SMLib/src/NL_CrvOffset.cpp and source/SMLib/src/NL_SrfOffset.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import la "core:math/linalg"
import "core:testing"

@(test)
test_offset_quarter_circle :: proc(t: ^testing.T) {
	c := Curve{
		degree = 2,
		knots = {0, 0, 0, 1, 1, 1},
		ctrl = {{10, 0, 0}, {10, 10, 0}, {0, 10, 0}},
		weights = {1, math.SQRT_TWO * 0.5, 1},
	}
	length, length_err := curve_arc_length(&c, 0, 1)
	testing.expect(t, length_err == .None && math.abs(length - 5 * math.PI) < 1e-9)
	u, param_err := curve_param_at_length(&c, 2.5 * math.PI)
	testing.expect(t, param_err == .None && math.abs(u - 0.5) < 1e-7)
	mid, mid_err := curve_eval(&c, u)
	axis := 5.0 * math.SQRT_TWO
	testing.expect(t, mid_err == .None && la.length(mid - [3]f64{axis, axis, 0}) < 1e-7)

	// The arc runs counterclockwise, so -Z cross tangent points outwards.
	pts, err := curve_offset_planar(&c, {0, 0, -1}, 2, allocator = context.allocator)
	defer delete(pts, context.allocator)
	testing.expect(t, err == .None && len(pts) == 64)
	for pt, i in pts {
		param := f64(i) / 63
		k, vec, k_err := curve_curvature(&c, param)
		testing.expect(t, k_err == .None && math.abs(k - 0.1) < 1e-9)
		testing.expect(t, math.abs(la.length(pt) - 12) < 1e-9 && math.abs(pt[2]) < 1e-9)
		testing.expect(t, la.length(vec + pt / 120.0) < 1e-9)
	}
}

@(test)
test_offset_line_and_knot_lengths :: proc(t: ^testing.T) {
	c := Curve{degree = 1, knots = {2, 2, 5, 5}, ctrl = {{0, 0, 0}, {6, 0, 0}}}
	pts, err := curve_offset_planar(&c, {0, 0, 4}, 2, 7, context.allocator)
	defer delete(pts, context.allocator)
	testing.expect(t, err == .None && len(pts) == 7)
	for pt, i in pts {
		testing.expect(t, la.length(pt - [3]f64{f64(i), 2, 0}) < 1e-9)
	}
	_, reversed := curve_arc_length(&c, 5, 2)
	_, empty := curve_arc_length(&c, 2, 5, 0)
	testing.expect(t, reversed != .None && empty != .None)
	bad, zero_err := curve_offset_planar(&c, {}, 2)
	testing.expect(t, bad == nil && zero_err != .None)

	bent := Curve{
		degree = 1,
		knots = {2, 2, 3, 5, 5},
		ctrl = {{0, 0, 0}, {4, 0, 0}, {4, 0, 2}},
	}
	length, len_err := curve_arc_length(&bent, 2, 5, 1)
	testing.expect(t, len_err == .None && math.abs(length - 6) < 1e-9)
	u, inv_err := curve_param_at_length(&bent, 5)
	testing.expect(t, inv_err == .None && math.abs(u - 4) < 1e-9)
	lo, lo_err := curve_param_at_length(&bent, -1)
	hi, hi_err := curve_param_at_length(&bent, 7)
	testing.expect(t, lo_err == .None && hi_err == .None && lo == 2 && hi == 5)
	// The second span is parallel to the normal. Release partially filled output.
	partial, parallel_err := curve_offset_planar(&bent, {0, 0, 1}, 2, 4, context.allocator)
	testing.expect(t, parallel_err == .Degenerate_Span && partial == nil)
}

@(private = "file")
check_offset_patch :: proc(t: ^testing.T, s: ^Surface, u, v, gaussian, mean, k1, k2: f64) {
	sc, err := surface_curvatures(s, u, v)
	testing.expect(t, err == .None && sc.has_value)
	testing.expect(t, math.abs(sc.gaussian - gaussian) < 1e-9)
	testing.expect(t, math.abs(sc.mean - mean) < 1e-9)
	testing.expect(t, math.abs(sc.k1 - k1) < 1e-9)
	testing.expect(t, math.abs(sc.k2 - k2) < 1e-9)

	base, base_err := surface_eval_sample(s, u, v)
	testing.expect(t, base_err == .None && base.has_norm)
	pos, normal, ok, offset_err := surface_offset_sample(s, u, v, 0.5)
	testing.expect(t, offset_err == .None && ok)
	testing.expect(t, math.abs(la.length(pos - base.pos) - 0.5) < 1e-9)
	testing.expect(t, la.length(pos - base.pos - base.normal * 0.5) < 1e-9)
	testing.expect(t, la.length(normal - base.normal) < 1e-9)
}

@(test)
test_offset_cylinder_and_focal_distance :: proc(t: ^testing.T) {
	w := math.SQRT_TWO * 0.5
	s := Surface{
		deg_u = 2, deg_v = 1, nu = 3, nv = 2,
		knots_u = {0, 0, 0, 1, 1, 1},
		knots_v = {0, 0, 1, 1},
		ctrl = {{5, 0, 0}, {5, 0, 3}, {5, 5, 0}, {5, 5, 3}, {0, 5, 0}, {0, 5, 3}},
		weights = {1, 1, w, w, 1, 1},
	}
	check_offset_patch(t, &s, 0.37, 0.6, 0, -0.1, 0, -0.2)
	base, err := surface_eval_sample(&s, 0.37, 0.6)
	testing.expect(t, err == .None && base.has_norm)
	p, n, ok, cusp_err := surface_offset_sample(&s, 0.37, 0.6, -5)
	testing.expect(t, cusp_err == .None && ok && la.length(p - [3]f64{0, 0, 1.8}) < 1e-9)
	testing.expect(t, la.length(n - base.normal) < 1e-9)
	_, flipped, valid, flip_err := surface_offset_sample(&s, 0.37, 0.6, -6)
	testing.expect(t, flip_err == .None && valid && la.length(flipped + base.normal) < 1e-9)
}

@(test)
test_offset_sphere_octant :: proc(t: ^testing.T) {
	w := math.SQRT_TWO * 0.5
	s := Surface{
		deg_u = 2, deg_v = 2, nu = 3, nv = 3,
		knots_u = {0, 0, 0, 1, 1, 1},
		knots_v = {0, 0, 0, 1, 1, 1},
		ctrl = {
			{8, 0, 0}, {8, 0, 8}, {0, 0, 8},
			{8, 8, 0}, {8, 8, 8}, {0, 0, 8},
			{0, 8, 0}, {0, 8, 8}, {0, 0, 8},
		},
		weights = {1, w, 1, w, w * w, w, 1, w, 1},
	}
	check_offset_patch(t, &s, 0.23, 0.61, 1.0 / 64, -0.125, -0.125, -0.125)
	sc, err := surface_curvatures(&s, 0, 1)
	testing.expect(t, err == .None && !sc.has_value)
	_, _, ok, pole_err := surface_offset_sample(&s, 0, 1, 2)
	testing.expect(t, pole_err == .None && !ok)
}

@(test)
test_offset_bilinear_saddle :: proc(t: ^testing.T) {
	s := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {-1, -1, 1, 1},
		knots_v = {-1, -1, 1, 1},
		ctrl = {{-1, -1, 1}, {-1, 1, -1}, {1, -1, -1}, {1, 1, 1}},
	}
	check_offset_patch(t, &s, 0, 0, -1, 0, 1, -1)
	_, _, _, duu, duv, dvv, err := surface_eval_second_derivs(&s, 0, 0)
	testing.expect(t, err == .None && duu == [3]f64{} && dvv == [3]f64{})
	testing.expect(t, duv == [3]f64{0, 0, 1})
}
