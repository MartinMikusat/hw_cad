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

@(test)
test_fit_rejects_non_finite_input :: proc(t: ^testing.T) {
	context.temp_allocator = context.allocator
	// NaN and either infinity must be refused before they reach chord-length or
	// basis accumulation, where they would silently poison the whole net.
	nan := f64(math.nan_f32())
	inf := f64(math.inf_f32(+1))
	neg_inf := f64(math.inf_f32(-1))
	bad_pts := [3][3]f64{{nan, 0, 0}, {0, inf, 0}, {0, 0, neg_inf}}
	base := [6][3]f64{{0, 0, 0}, {1, 0, 0}, {2, 1, 0}, {3, 1, 0}, {4, 0, 1}, {5, 1, 1}}
	row := [3][3]f64{{0, 0, 0}, {1, 0, 0}, {2, 1, 0}}
	for bad in bad_pts {
		pts := base
		pts[2] = bad
		_, interp_err := curve_interpolate_global(pts[:])
		testing.expect_value(t, interp_err, Basis_Error.Invalid_Knots)
		_, fit_err := curve_fit_least_squares(pts[:], 4)
		testing.expect_value(t, fit_err, Basis_Error.Invalid_Knots)
		data := [3][3][3]f64{row, row, row}
		data[1][1] = bad
		grid := [3][][3]f64{data[0][:], data[1][:], data[2][:]}
		_, grid_err := surface_interpolate_grid(grid[:])
		testing.expect_value(t, grid_err, Basis_Error.Invalid_Knots)
	}
}

@(test)
test_fit_tiny_scale_interpolation :: proc(t: ^testing.T) {
	context.temp_allocator = context.allocator
	// Micrometre-scale geometry must solve exactly like unit geometry: a pivot
	// threshold taken from the matrix magnitude keeps the relative accuracy.
	scale := 1e-9
	pts: [6][3]f64
	for i in 0 ..< len(pts) {
		p := fit_test_cubic(f64(i) / f64(len(pts) - 1))
		pts[i] = {p[0] * scale, p[1] * scale, p[2] * scale}
	}
	c, interp_err := curve_interpolate_global(pts[:])
	testing.expect_value(t, interp_err, Basis_Error.None)
	defer curve_destroy(&c)
	testing.expect_value(t, c.degree, 3)
	// Curve interpolates pts[i] at its chord-length parameter (not uniform i/(n-1)).
	chords: [6]f64
	for i in 1 ..< len(pts) {
		chords[i] = chords[i - 1] + fit_test_distance(pts[i], pts[i - 1])
	}
	for expected, i in pts {
		u := chords[i] / chords[len(pts) - 1]
		actual, eval_err := curve_eval(&c, u)
		testing.expect_value(t, eval_err, Basis_Error.None)
		testing.expect(t, fit_test_distance(actual, expected) / scale < 1e-9)
	}
	samples: [20][3]f64
	for i in 0 ..< len(samples) {
		u := f64(i) / f64(len(samples) - 1)
		p := fit_test_cubic(u)
		samples[i] = {p[0] * scale, p[1] * scale, p[2] * scale}
	}
	ls, ls_err := curve_fit_least_squares(samples[:], 8)
	testing.expect_value(t, ls_err, Basis_Error.None)
	defer curve_destroy(&ls)
	schords: [20]f64
	for i in 1 ..< len(samples) {
		schords[i] = schords[i - 1] + fit_test_distance(samples[i], samples[i - 1])
	}
	samples_unit: [20][3]f64
	for i in 0 ..< len(samples_unit) {
		samples_unit[i] = fit_test_cubic(f64(i) / f64(len(samples_unit) - 1))
	}
	ls_unit, lsu_err := curve_fit_least_squares(samples_unit[:], 8)
	testing.expect_value(t, lsu_err, Basis_Error.None)
	defer curve_destroy(&ls_unit)
	for i in 0 ..< len(samples) {
		u := schords[i] / schords[len(samples) - 1]
		actual, eval_err := curve_eval(&ls, u)
		ref, ref_err := curve_eval(&ls_unit, u)
		testing.expect_value(t, eval_err, Basis_Error.None)
		testing.expect_value(t, ref_err, Basis_Error.None)
		testing.expectf(t, fit_test_distance(actual, ref * scale) / scale < 1e-9, "scale mismatch i=%d err=%e", i, fit_test_distance(actual, ref * scale) / scale)
	}
}

@(test)
test_fit_duplicate_point_degenerate_span :: proc(t: ^testing.T) {
	context.temp_allocator = context.allocator
	// A repeated interior sample yields a zero-length chord, so the averaged
	// parameters stop increasing strictly and the system is rejected.
	pts := [6][3]f64{{0, 0, 0}, {1, 0, 0}, {2, 1, 0}, {2, 1, 0}, {4, 0, 1}, {5, 1, 1}}
	_, interp_err := curve_interpolate_global(pts[:])
	testing.expect_value(t, interp_err, Basis_Error.Degenerate_Span)
	_, fit_err := curve_fit_least_squares(pts[:], 4)
	testing.expect_value(t, fit_err, Basis_Error.Degenerate_Span)
}
