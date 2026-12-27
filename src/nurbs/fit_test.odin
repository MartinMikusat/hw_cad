// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, commit f5aa90d)
// Sources: source/SMLib/src/NL_CrvFit.cpp and source/SMLib/src/NL_SrfFit.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:testing"

@(private = "file")
fit_test_distance :: proc(a, b: [3]f64) -> f64 {
	d := a - b
	return math.sqrt(d[0]*d[0] + d[1]*d[1] + d[2]*d[2])
}

@(test)
test_fit_cubic_helix :: proc(t: ^testing.T) {
	// Route scratch through the test runner's tracking allocator as well.
	context.temp_allocator = context.allocator
	pts: [7][3]f64
	for i in 0 ..< len(pts) {
		angle := f64(i) * math.PI / 3
		pts[i] = {math.cos(angle), math.sin(angle), angle / 4}
	}
	c, err := curve_interpolate_global(pts[:])
	defer curve_destroy(&c)
	testing.expect_value(t, err, Basis_Error.None)
	testing.expect_value(t, c.degree, 3)
	for expected, i in pts {
		actual, eval_err := curve_eval(&c, f64(i) / 6)
		testing.expect_value(t, eval_err, Basis_Error.None)
		testing.expect(t, fit_test_distance(actual, expected) < 1e-10)
	}
}

@(private = "file")
fit_test_cubic :: proc(u: f64) -> [3]f64 {
	x := 3*u - 1.5
	return {x, x*x*x - 1.75*x, 2*x + 1}
}

@(test)
test_fit_reproduces_cubic_between_samples :: proc(t: ^testing.T) {
	context.temp_allocator = context.allocator
	// The three chords have identical lengths because delta y alternates
	// between +1.5 and -1.5 while delta x and delta z remain constant.
	pts: [4][3]f64
	for i in 0 ..< len(pts) {
		pts[i] = fit_test_cubic(f64(i) / 3)
	}
	c, err := curve_interpolate_global(pts[:])
	defer curve_destroy(&c)
	testing.expect_value(t, err, Basis_Error.None)
	max_error := 0.0
	for i in 0 ..= 100 {
		u := f64(i) / 100
		actual, eval_err := curve_eval(&c, u)
		testing.expect_value(t, eval_err, Basis_Error.None)
		max_error = max(max_error, fit_test_distance(actual, fit_test_cubic(u)))
	}
	testing.expect(t, max_error < 1e-9)
}

@(test)
test_fit_sine_least_squares :: proc(t: ^testing.T) {
	context.temp_allocator = context.allocator
	pts: [40][3]f64
	lengths: [40]f64
	for i in 0 ..< len(pts) {
		x := 2 * math.PI * f64(i) / 39
		pts[i] = {x, math.sin(x) + 0.01 * math.cos(11*x), 0}
		if i > 0 {
			lengths[i] = lengths[i - 1] + fit_test_distance(pts[i], pts[i - 1])
		}
	}
	c, err := curve_fit_least_squares(pts[:], 8)
	defer curve_destroy(&c)
	testing.expect_value(t, err, Basis_Error.None)
	testing.expect_value(t, len(c.ctrl), 8)
	sum_sq := 0.0
	for expected, i in pts {
		actual, eval_err := curve_eval(&c, lengths[i] / lengths[39])
		testing.expect_value(t, eval_err, Basis_Error.None)
		d := fit_test_distance(actual, expected)
		if i == 0 || i == 39 {
			testing.expect(t, d < 1e-12)
		}
		sum_sq += d*d
	}
	testing.expect(t, math.sqrt(sum_sq / 40) < 0.05)
}

@(test)
test_fit_bicubic_saddle :: proc(t: ^testing.T) {
	context.temp_allocator = context.allocator
	data: [5][5][3]f64
	grid: [5][][3]f64
	for i in 0 ..< 5 {
		grid[i] = data[i][:]
		for j in 0 ..< 5 {
			x := f64(i) * 0.5 - 1
			y := f64(j*j) / 8 - 1
			data[i][j] = {x, y, x*x - 0.5*y*y + 0.3*x*y}
		}
	}
	u, v: [5]f64
	for line in 0 ..< 5 {
		du, dv: [5]f64
		for k in 1 ..< 5 {
			du[k] = du[k - 1] + fit_test_distance(data[k][line], data[k - 1][line])
			dv[k] = dv[k - 1] + fit_test_distance(data[line][k], data[line][k - 1])
		}
		for k in 1 ..< 5 {
			u[k] += du[k] / du[4] / 5
			v[k] += dv[k] / dv[4] / 5
		}
	}
	s, err := surface_interpolate_grid(grid[:])
	defer surface_destroy(&s)
	testing.expect_value(t, err, Basis_Error.None)
	testing.expect_value(t, s.deg_u, 3)
	testing.expect_value(t, s.deg_v, 3)
	for row, i in grid {
		for expected, j in row {
			sample, eval_err := surface_eval_sample(&s, u[i], v[j])
			testing.expect_value(t, eval_err, Basis_Error.None)
			testing.expect(t, fit_test_distance(sample.pos, expected) < 1e-10)
		}
	}
}

@(test)
test_fit_validation_and_cleanup :: proc(t: ^testing.T) {
	context.temp_allocator = context.allocator
	pts := [4][3]f64{{0, 0, 0}, {1, 0, 0}, {1, 0, 0}, {2, 0, 0}}
	line, line_err := curve_interpolate_global(pts[:2])
	defer curve_destroy(&line)
	testing.expect_value(t, line_err, Basis_Error.None)
	testing.expect_value(t, line.degree, 1)
	_, degree_err := curve_interpolate_global(pts[:], 0)
	testing.expect_value(t, degree_err, Basis_Error.Invalid_Degree)
	_, count_err := curve_fit_least_squares(pts[:], 4)
	testing.expect_value(t, count_err, Basis_Error.Invalid_Knots)
	_, repeated_err := curve_interpolate_global(pts[:])
	testing.expect_value(t, repeated_err, Basis_Error.Degenerate_Span)
	grid := [2][][3]f64{pts[:2], pts[:3]}
	_, shape_err := surface_interpolate_grid(grid[:])
	testing.expect_value(t, shape_err, Basis_Error.Invalid_Knots)
	grid[1] = pts[:2]
	_, collapsed_err := surface_interpolate_grid(grid[:])
	testing.expect_value(t, collapsed_err, Basis_Error.Degenerate_Span)
}
