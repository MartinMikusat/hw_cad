// Closed-form accuracy and leak-surface parity tests for A9.1 curve
// interpolation, A9.4 surface interpolation, A9.7 least-squares fitting
// (fit.odin) and bounded closest-point projection (project.odin).
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:mem"
import "core:testing"

@(private = "file")
fpp_len :: proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
}

// Analytic reference curve (t, t^2, t^3): both the samples handed to the fitter
// and the deviation bound of the fitted curve are measured against it.
@(private = "file")
fpp_twisted_cubic :: proc(x: f64) -> [3]f64 {
	return {x, x * x, x * x * x}
}

// Distance from `p` to the densely sampled twisted cubic. The polyline
// overestimate is ~1/(2*samples) of the chord spacing, far below 1e-2 here.
@(private = "file")
fpp_cubic_off_curve :: proc(p: [3]f64, lo, hi: f64, samples: int) -> f64 {
	best := math.F64_MAX
	span := hi - lo
	for i in 0 ..= samples {
		x := lo + span * f64(i) / f64(samples)
		best = min(best, fpp_len(p - fpp_twisted_cubic(x)))
	}
	return best
}

// Mirrors the A9.3 chord-length parameters (average of one line of `pts`) so a
// fitted curve can be evaluated at exactly the parameters the fitter used.
@(private = "file")
fpp_chord_params :: proc(pts: [][3]f64, params: []f64) -> bool {
	if len(pts) < 2 || len(params) != len(pts) {
		return false
	}
	params[0] = 0
	for i in 1 ..< len(pts) {
		params[i] = params[i - 1] + fpp_len(pts[i] - pts[i - 1])
	}
	total := params[len(pts) - 1]
	if !(total > 0) {
		return false
	}
	for i in 1 ..< len(pts) {
		params[i] /= total
	}
	return true
}

@(test)
test_fpp_fit_interp_and_lsq :: proc(t: ^testing.T) {
	prev_temp := context.temp_allocator
	context.temp_allocator = context.allocator
	defer context.temp_allocator = prev_temp

	// A9.1: six samples of a cubic polynomial must be interpolated exactly, and
	// the interpolant must stay on that polynomial between the samples.
	samples := [6]f64{0, 0.2, 0.4, 0.6, 0.8, 1}
	input: [6][3]f64
	for x, i in samples {
		input[i] = fpp_twisted_cubic(x)
	}
	interp, interp_err := curve_interpolate_global(input[:], 3)
	defer curve_destroy(&interp)
	testing.expect_value(t, interp_err, Basis_Error.None)
	testing.expect_value(t, interp.degree, 3)
	testing.expect_value(t, len(interp.ctrl), len(input))
	for p, i in input {
		on, _, dist, hit_err := point_on_curve(&interp, p, 1e-9)
		testing.expectf(t, hit_err == .None && on, "sample %d not hit: err=%v dist=%v", i, hit_err, dist)
		testing.expectf(t, dist <= 1e-9, "sample %d distance %v exceeds 1e-9", i, dist)
	}

	// Off-sample accuracy: the mid-span parameters of the chord-length fit are
	// not the polynomial's own parameters, so the interpolant may bulge, but by
	// well under the 1e-2 tolerance.
	for k in 0 ..< 12 {
		u := (f64(k) + 0.5) / 12
		mid, mid_err := curve_eval(&interp, u)
		testing.expect_value(t, mid_err, Basis_Error.None)
		off := fpp_cubic_off_curve(mid, 0, 1, 8000)
		testing.expectf(t, off <= 1e-2, "mid sample u=%v lies %v off the cubic", u, off)
	}

	// A9.7: 21 samples of a parabola fitted with degree 2 and 5 control points
	// must reproduce the data far below the micrometre level. The data stay in a
	// shallow window so the chord-length parameters stay near-uniform and the
	// quadratic span reproduces the parabola instead of approximating it.
	lsq_pts: [21][3]f64
	for i in 0 ..< len(lsq_pts) {
		x := -0.02 + 0.04 * f64(i) / f64(len(lsq_pts) - 1)
		lsq_pts[i] = {x, x * x, 0}
	}
	lsq, lsq_err := curve_fit_least_squares(lsq_pts[:], 5, 2)
	defer curve_destroy(&lsq)
	testing.expect_value(t, lsq_err, Basis_Error.None)
	testing.expect_value(t, lsq.degree, 2)
	testing.expect_value(t, len(lsq.ctrl), 5)
	lsq_params: [21]f64
	testing.expect(t, fpp_chord_params(lsq_pts[:], lsq_params[:]))
	total := 0.0
	for p, i in lsq_pts {
		got, eval_err := curve_eval(&lsq, lsq_params[i])
		testing.expect_value(t, eval_err, Basis_Error.None)
		d := got - p
		total += d[0]*d[0] + d[1]*d[1] + d[2]*d[2]
	}
	rms := math.sqrt(total / f64(len(lsq_pts)))
	testing.expectf(t, rms < 1e-6, "least-squares RMS %v exceeds 1e-6", rms)
}

@(test)
test_fpp_project_circle_and_skew_lines :: proc(t: ^testing.T) {
	// Exact rational quadratic circle, radius 5, in the z = 0 plane. Stack
	// storage only: the Curve borrows these arrays and never outlives this proc.
	radius := 5.0
	diag := math.SQRT_TWO * 0.5
	circle_knots := [12]f64{0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1}
	circle_weights := [9]f64{1, diag, 1, diag, 1, diag, 1, diag, 1}
	circle_ctrl := [9][3]f64 {
		{radius, 0, 0},
		{radius, radius, 0},
		{0, radius, 0},
		{-radius, radius, 0},
		{-radius, 0, 0},
		{-radius, -radius, 0},
		{0, -radius, 0},
		{radius, -radius, 0},
		{radius, 0, 0},
	}
	circle := Curve {
		degree = 2,
		knots = circle_knots[:],
		ctrl = circle_ctrl[:],
		weights = circle_weights[:],
	}

	// Eight external points given as {angle, radius} polar pairs: the closest
	// point of a circle is the exact radial foot, at radius 5 and height 0.
	targets := [8][2]f64 {
		{0.0, 7.5},
		{0.7, 12},
		{1.9, 9},
		{2.61, 20},
		{3.9, 6.25},
		{4.4, 15},
		{5.31, 8},
		{6.1, 11},
	}
	for polar, i in targets {
		target := [3]f64{polar[1] * math.cos(polar[0]), polar[1] * math.sin(polar[0]), 0}
		hit, hit_err := curve_closest_point(&circle, target, samples = 31)
		testing.expect_value(t, hit_err, Basis_Error.None)
		testing.expectf(t, hit.converged, "circle query %d did not converge", i)
		testing.expectf(t, math.abs(fpp_len(hit.point) - radius) <= 1e-8,
			"circle query %d foot radius %v", i, fpp_len(hit.point))
		// The foot must sit on the exact radial ray through the target, i.e. the
		// 2D cross product of the two in-plane vectors vanishes.
		cross := hit.point[0]*target[1] - hit.point[1]*target[0]
		radial := fpp_len(hit.point) * math.sqrt(target[0]*target[0] + target[1]*target[1])
		testing.expectf(t, math.abs(cross) <= 1e-8 * radial, "circle query %d off radial: %v", i, cross)
		testing.expectf(t, math.abs(hit.dist - (polar[1] - radius)) <= 1e-8,
			"circle query %d distance %v", i, hit.dist)
		testing.expectf(t, math.abs(hit.point[2]) <= 1e-8, "circle query %d left the plane: %v", i, hit.point[2])
	}

	// Skew 3D lines (t, 0, 0) and (0, s, 4.5): the exact minimum distance is
	// 4.5, attained at the two segment endpoints.
	line_knots := [4]f64{0, 0, 1, 1}
	line_a_ctrl := [2][3]f64{{0, 0, 0}, {1, 0, 0}}
	line_b_ctrl := [2][3]f64{{0, 0, 4.5}, {0, 1, 4.5}}
	line_a := Curve{degree = 1, knots = line_knots[:], ctrl = line_a_ctrl[:]}
	line_b := Curve{degree = 1, knots = line_knots[:], ctrl = line_b_ctrl[:]}
	pair, pair_err := curve_curve_closest_points(&line_a, &line_b)
	testing.expect_value(t, pair_err, Basis_Error.None)
	testing.expectf(t, math.abs(pair.dist - 4.5) <= 1e-6, "skew line distance %v", pair.dist)
	testing.expectf(t, fpp_len(pair.p1 - [3]f64{0, 0, 0}) <= 1e-6, "skew line first foot %v", pair.p1)
	testing.expectf(t, fpp_len(pair.p2 - [3]f64{0, 0, 4.5}) <= 1e-6, "skew line second foot %v", pair.p2)
}

// Every builder here allocates on the caller's allocator only. Route the scratch
// arena at the tracker too so any stray temp allocation is attributed and the
// leak surface stays complete.
@(test)
test_fpp_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	prev_temp := context.temp_allocator
	context.temp_allocator = alloc
	defer context.temp_allocator = prev_temp

	// A9.1 curve interpolation.
	interp_pts: [5][3]f64
	for i in 0 ..< len(interp_pts) {
		interp_pts[i] = fpp_twisted_cubic(0.2 * f64(i))
	}
	interp, interp_err := curve_interpolate_global(interp_pts[:], 3, alloc)
	defer curve_destroy(&interp)
	testing.expect_value(t, interp_err, Basis_Error.None)

	// A9.7 least squares.
	lsq_pts: [21][3]f64
	for i in 0 ..< len(lsq_pts) {
		x := -0.02 + 0.04 * f64(i) / f64(len(lsq_pts) - 1)
		lsq_pts[i] = {x, x * x, 0}
	}
	lsq, lsq_err := curve_fit_least_squares(lsq_pts[:], 5, 2, alloc)
	defer curve_destroy(&lsq)
	testing.expect_value(t, lsq_err, Basis_Error.None)

	// A9.4 surface interpolation of a 4x4 grid. The rows borrow `grid`, so the
	// slice array lives on this proc's stack.
	grid: [4][4][3]f64
	grid_rows: [4][][3]f64
	for i in 0 ..< len(grid) {
		for j in 0 ..< len(grid[i]) {
			u := f64(i) / 3
			v := f64(j) / 3
			grid[i][j] = {u, v, u * v}
		}
		grid_rows[i] = grid[i][:]
	}
	surf, surf_err := surface_interpolate_grid(grid_rows[:], 3, 3, alloc)
	defer surface_destroy(&surf)
	testing.expect_value(t, surf_err, Basis_Error.None)

	// Bounded projection queries must not allocate either.
	surf_hit, surf_hit_err := surface_closest_point(&surf, {0.4, 0.7, 1.5})
	testing.expect_value(t, surf_hit_err, Basis_Error.None)
	testing.expectf(t, surf_hit.dist >= 0, "surface query distance %v", surf_hit.dist)

	curve_hit, curve_hit_err := curve_closest_point(&interp, {0.3, 0.4, 0.5})
	testing.expect_value(t, curve_hit_err, Basis_Error.None)
	testing.expectf(t, curve_hit.dist >= 0, "curve query distance %v", curve_hit.dist)

	pair, pair_err := curve_curve_closest_points(&interp, &lsq)
	testing.expect_value(t, pair_err, Basis_Error.None)
	testing.expectf(t, pair.dist >= 0, "curve pair distance %v", pair.dist)
}
