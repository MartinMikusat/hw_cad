// Analytical parity tests for A9.1/A9.7 fitting (fit.odin), closed-form
// differential geometry of offsets (offset.odin) and bounded closest-point
// projection (project.odin).
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Role: compare every measured quantity against a closed-form reference (chord
// residuals, 2*pi*R/4, 1/R, exact offset radius, exact parameter round-trip)
// instead of a regression snapshot, and pin the allocation surface with a
// Tracking_Allocator whose scratch arena is routed through the tracker too.
// Prefix: `fop_` (fit / offset / project) so nothing collides inside package nurbs.

@(private = "file")
fop_len :: proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
}

@(private = "file")
fop_is_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
fop_point_finite :: proc(p: [3]f64) -> bool {
	return fop_is_finite(p[0]) && fop_is_finite(p[1]) && fop_is_finite(p[2])
}

// Three-dimensional helix: non-collinear in every coordinate pair and wound
// enough that a cubic interpolant is a real 3D space curve.
@(private = "file")
fop_helix :: proc(t: f64) -> [3]f64 {
	return {math.cos(t), math.sin(t), 0.35 * t}
}

// Non-planar cubic space curve (x, x^2, x^3) used for the projection round trip.
@(private = "file")
fop_twisted :: proc(x: f64) -> [3]f64 {
	return {x, 0.75 * x * x, 0.5 * x * x * x}
}

// Mirrors the A9.3 chord-length parameters of a single line (`fit_parameters`
// with step = 1, lines = 1), so a fitted curve can be evaluated at exactly the
// parameters the fitter consumed.
@(private = "file")
fop_chord_params :: proc(pts: [][3]f64, params: []f64) -> bool {
	n := len(pts)
	if n < 2 || len(params) != n {
		return false
	}
	params[0] = 0
	acc := 0.0
	for i in 1 ..< n {
		acc += fop_len(pts[i] - pts[i - 1])
		params[i] = acc
	}
	if !(acc > 0) {
		return false
	}
	inv := 1.0 / acc
	for i in 1 ..< n {
		params[i] *= inv
	}
	params[n - 1] = 1
	return true
}

// ---------------------------------------------------------------------------
// 1. A9.1 interpolation residual + A9.7 least-squares deviation.
// ---------------------------------------------------------------------------

@(private = "file")
fop_fit_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	prev_temp := context.temp_allocator
	context.temp_allocator = alloc
	defer context.temp_allocator = prev_temp

	// A9.1: eight helix samples, cubic global interpolation. Every data point
	// must be reproduced exactly because the interpolant solves B(u_i) = P_i.
	helix: [8][3]f64
	params: [8]f64
	for i in 0 ..< len(helix) {
		helix[i] = fop_helix(0.15 + 0.72 * f64(i))
	}
	testing.expect(t, fop_chord_params(helix[:], params[:]), "chord-length parameters")
	testing.expectf(t, math.abs(params[0]) <= 1e-15, "first parameter %v", params[0])
	testing.expectf(t, math.abs(params[len(params) - 1] - 1) <= 1e-15, "last parameter %v", params[len(params) - 1])

	interp, interp_err := curve_interpolate_global(helix[:], 3, alloc)
	defer curve_destroy(&interp)
	testing.expect_value(t, interp_err, Basis_Error.None)
	testing.expect_value(t, interp.degree, 3)
	testing.expect_value(t, len(interp.ctrl), len(helix))
	testing.expect_value(t, len(interp.knots), len(interp.ctrl) + interp.degree + 1)
	if interp_err == .None {
		for p, i in helix {
			on_curve, eval_err := curve_eval(&interp, params[i])
			testing.expect_value(t, eval_err, Basis_Error.None)
			residual := fop_len(on_curve - p)
			testing.expectf(t, fop_is_finite(residual), "sample %d residual is not finite", i)
			testing.expectf(t, residual < 1e-10, "sample %d interpolation residual %v exceeds 1e-10", i, residual)
		}
		// Between the samples the cubic must stay finite and bounded by the
		// sample box (a fit that blows up would still pass the node residual).
		for k in 0 ..< 16 {
			mid, mid_err := curve_eval(&interp, (f64(k) + 0.5) / 16)
			testing.expect_value(t, mid_err, Basis_Error.None)
			testing.expectf(t, fop_point_finite(mid), "mid sample %d is not finite: %v", k, mid)
			testing.expectf(t, fop_len(mid) <= 2 + 0.35 * 6, "mid sample %d left the hull: %v", k, mid)
		}
	}

	// A9.7: twenty samples of a quarter arc fitted with six control points. The
	// approximation error must be far below the 0.1 acceptance bound and the
	// clamped end conditions must reproduce the first and last sample.
	arc_samples: [20][3]f64
	for i in 0 ..< len(arc_samples) {
		theta := (math.PI / 2) * f64(i) / f64(len(arc_samples) - 1)
		arc_samples[i] = {9 * math.cos(theta) + 2, 9 * math.sin(theta) - 1, 0.5}
	}
	lsq, lsq_err := curve_fit_least_squares(arc_samples[:], 6, 3, alloc)
	defer curve_destroy(&lsq)
	testing.expect_value(t, lsq_err, Basis_Error.None)
	testing.expect_value(t, lsq.degree, 3)
	testing.expect_value(t, len(lsq.ctrl), 6)
	testing.expect_value(t, len(lsq.knots), len(lsq.ctrl) + lsq.degree + 1)
	max_dev := 0.0
	if lsq_err == .None {
		for p, i in arc_samples {
			_, _, dist, dev_err := point_on_curve(&lsq, p, 1e-9)
			testing.expect_value(t, dev_err, Basis_Error.None)
			testing.expectf(t, fop_is_finite(dist), "least-squares sample %d distance is not finite", i)
			max_dev = max(max_dev, dist)
		}
		testing.expectf(t, max_dev < 0.1, "least-squares max deviation %v exceeds 0.1", max_dev)
	}
}

@(test)
test_fop_fit_global_interp_zero_residual_and_lsq :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	// The helper owns every `defer`, so the leak check below runs only once all
	// Curve knot/control arrays have been released.
	fop_fit_body(t, alloc)
	testing.expectf(t, len(tracker.allocation_map) == 0, "fit leaked %d allocations", len(tracker.allocation_map))
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)
}

// ---------------------------------------------------------------------------
// 2. Exact arc length, curvature and planar offset of a rational quarter arc.
// ---------------------------------------------------------------------------

@(private = "file")
fop_offset_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	prev_temp := context.temp_allocator
	context.temp_allocator = alloc
	defer context.temp_allocator = prev_temp

	radius := 12.0
	x_axis := [3]f64{1, 0, 0}
	y_axis := [3]f64{0, 1, 0}
	plane_normal := [3]f64{0, 0, 1}
	arc, arc_err := curve_circle_arc({}, x_axis, y_axis, radius, 0, math.PI / 2, alloc)
	defer curve_destroy(&arc)
	testing.expect_value(t, arc_err, Error.None)
	if arc_err != .None {
		return
	}

	// A 90 degree arc of radius 12 has length 2*pi*12 / 4 = 6*pi.
	length, length_err := curve_arc_length(&arc, 0, 1, 96)
	testing.expect_value(t, length_err, Basis_Error.None)
	expected_len := 6 * math.PI
	testing.expectf(t, fop_is_finite(length), "arc length is not finite: %v", length)
	testing.expectf(t, math.abs(length - expected_len) < 1e-10,
		"quarter arc length %v != 6*pi = %v", length, expected_len)
	// Splitting the arc at an interior parameter must be additive.
	half_a, half_a_err := curve_arc_length(&arc, 0, 0.5, 48)
	testing.expect_value(t, half_a_err, Basis_Error.None)
	half_b, half_b_err := curve_arc_length(&arc, 0.5, 1, 48)
	testing.expect_value(t, half_b_err, Basis_Error.None)
	testing.expectf(t, math.abs((half_a + half_b) - length) < 1e-10,
		"split arc length %v + %v != %v", half_a, half_b, length)

	// A rational circle has constant curvature 1/R and its curvature vector is
	// p + k_vec / |k_vec|^2 == center for every parameter.
	for u in ([?]f64{0.07, 0.19, 0.37, 0.5, 0.68, 0.83, 0.95}) {
		kappa, k_vec, curv_err := curve_curvature(&arc, u)
		testing.expect_value(t, curv_err, Basis_Error.None)
		testing.expectf(t, math.abs(kappa - 1.0 / radius) < 1e-10,
			"curvature %v at u=%v differs from 1/%v", kappa, u, radius)
		testing.expectf(t, math.abs(fop_len(k_vec) - kappa) < 1e-9,
			"|k_vec| %v at u=%v differs from kappa %v", fop_len(k_vec), u, kappa)
		center, center_err := curve_eval(&arc, u)
		testing.expect_value(t, center_err, Basis_Error.None)
		k_sq := kappa * kappa
		recovered := center + k_vec / k_sq
		testing.expectf(t, fop_len(recovered) < 1e-8,
			"osculating center at u=%v is %v off the origin", u, fop_len(recovered))
		testing.expectf(t, math.abs(center[2]) <= 1e-9, "arc left the plane at u=%v: %v", u, center[2])
	}

	// Planar offset. `curve_offset_planar` offsets along normal x T, which for a
	// counter-clockwise arc in the +z plane points inward, so the offset radius
	// is exactly R - distance (equivalently R + d with a negative distance, which
	// is covered by the -3.5 case below).
	samples := 33
	for distance in ([?]f64{2.0, -3.5, 0.0}) {
		pts, off_err := curve_offset_planar(&arc, plane_normal, distance, samples, alloc)
		testing.expect_value(t, off_err, Basis_Error.None)
		testing.expect_value(t, len(pts), samples)
		want_radius := radius - distance
		for p, i in pts {
			testing.expectf(t, fop_point_finite(p), "offset d=%v sample %d is not finite: %v", distance, i, p)
			got_radius := fop_len(p)
			testing.expectf(t, math.abs(got_radius - want_radius) < 1e-6,
				"offset d=%v sample %d radius %v != %v", distance, i, got_radius, want_radius)
			testing.expectf(t, math.abs(p[2]) <= 1e-9,
				"offset d=%v sample %d left the plane: %v", distance, i, p[2])
		}
		delete(pts, alloc)
	}
}

@(test)
test_fop_offset_curvature_and_arc_length_circle :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	fop_offset_body(t, alloc)
	testing.expectf(t, len(tracker.allocation_map) == 0, "offset leaked %d allocations", len(tracker.allocation_map))
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)
}

// ---------------------------------------------------------------------------
// 3. Closest-point projection round trip and idempotency.
// ---------------------------------------------------------------------------

@(private = "file")
fop_project_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	prev_temp := context.temp_allocator
	context.temp_allocator = alloc
	defer context.temp_allocator = prev_temp

	// Non-planar cubic space curve: a point sampled on it must project back onto
	// the parameter it came from.
	seed_pts: [6][3]f64
	for i in 0 ..< len(seed_pts) {
		seed_pts[i] = fop_twisted(0.1 + 0.8 * f64(i) / f64(len(seed_pts) - 1))
	}
	cubic, cubic_err := curve_interpolate_global(seed_pts[:], 3, alloc)
	defer curve_destroy(&cubic)
	testing.expect_value(t, cubic_err, Basis_Error.None)
	if cubic_err != .None {
		return
	}
	interior := 15
	for i in 0 ..< interior {
		u := 0.05 + 0.9 * f64(i) / f64(interior - 1)
		p, eval_err := curve_eval(&cubic, u)
		testing.expect_value(t, eval_err, Basis_Error.None)
		hit, hit_err := curve_closest_point(&cubic, p, samples = 64, max_iters = 64, tol = 1e-12)
		testing.expect_value(t, hit_err, Basis_Error.None)
		testing.expectf(t, math.abs(hit.u - u) < 1e-8,
			"curve sample %d recovered u=%v, expected %v", i, hit.u, u)
		testing.expectf(t, fop_len(hit.point - p) < 1e-10,
			"curve sample %d foot moved %v", i, fop_len(hit.point - p))
		testing.expectf(t, hit.dist < 1e-10, "curve sample %d distance %v", i, hit.dist)
		// Idempotency: projecting the foot again must not drift.
		again, again_err := curve_closest_point(&cubic, hit.point, samples = 64, max_iters = 64, tol = 1e-12)
		testing.expect_value(t, again_err, Basis_Error.None)
		testing.expectf(t, math.abs(again.u - hit.u) < 1e-8,
			"curve sample %d drifts %v -> %v", i, hit.u, again.u)
		testing.expectf(t, fop_len(again.point - hit.point) < 1e-10,
			"curve sample %d foot drifts %v", i, fop_len(again.point - hit.point))
	}

	// Rational cylinder: u is the revolve angle, v the straight generator, so an
	// interior (u, v) is the unique closest-point preimage of its surface point.
	cyl, cyl_err := surface_cylinder_rational({1, -2, 0.5}, {0, 0, 1}, {1, 0, 0}, 6, 3, alloc)
	defer surface_destroy(&cyl)
	testing.expect_value(t, cyl_err, Error.None)
	if cyl_err != .None {
		return
	}
	for i in 0 ..< interior {
		u := 0.13 + 0.74 * f64(i) / f64(interior - 1)
		// Vary v out of phase with u so the samples are not a diagonal sweep.
		v := 0.17 + 0.66 * f64((i * 7) % interior) / f64(interior - 1)
		surf_sample, sample_err := surface_eval_sample(&cyl, u, v)
		testing.expect_value(t, sample_err, Basis_Error.None)
		hit, hit_err := surface_closest_point(
			&cyl,
			surf_sample.pos,
			grid_u = 16,
			grid_v = 16,
			max_iters = 64,
			tol = 1e-12,
		)
		testing.expect_value(t, hit_err, Basis_Error.None)
		testing.expectf(t, math.abs(hit.u - u) < 1e-8,
			"surface sample %d recovered u=%v, expected %v", i, hit.u, u)
		testing.expectf(t, math.abs(hit.v - v) < 1e-8,
			"surface sample %d recovered v=%v, expected %v", i, hit.v, v)
		testing.expectf(t, fop_len(hit.point - surf_sample.pos) < 1e-10,
			"surface sample %d foot moved %v", i, fop_len(hit.point - surf_sample.pos))
		testing.expectf(t, hit.dist < 1e-10, "surface sample %d distance %v", i, hit.dist)
		again, again_err := surface_closest_point(
			&cyl,
			hit.point,
			grid_u = 16,
			grid_v = 16,
			max_iters = 64,
			tol = 1e-12,
		)
		testing.expect_value(t, again_err, Basis_Error.None)
		testing.expectf(t, math.abs(again.u - hit.u) < 1e-8 && math.abs(again.v - hit.v) < 1e-8,
			"surface sample %d drifts (%v, %v) -> (%v, %v)", i, hit.u, hit.v, again.u, again.v)
		testing.expectf(t, fop_len(again.point - hit.point) < 1e-10,
			"surface sample %d foot drifts %v", i, fop_len(again.point - hit.point))
	}
}

@(test)
test_fop_project_closest_point_roundtrip_idempotency :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	fop_project_body(t, alloc)
	testing.expectf(t, len(tracker.allocation_map) == 0, "project leaked %d allocations", len(tracker.allocation_map))
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)
}

// ---------------------------------------------------------------------------
// 4. Input guards across all three modules.
// ---------------------------------------------------------------------------

@(private = "file")
fop_guard_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	prev_temp := context.temp_allocator
	context.temp_allocator = alloc
	defer context.temp_allocator = prev_temp

	// fit.odin: fewer than two samples, an out-of-range degree and a poisoned
	// coordinate must all be rejected before any storage is taken.
	one := [1][3]f64{{0.25, -1, 2}}
	short, short_err := curve_interpolate_global(one[:], 3, alloc)
	defer curve_destroy(&short)
	testing.expect_value(t, short_err, Basis_Error.Invalid_Knots)
	testing.expect_value(t, len(short.ctrl), 0)
	testing.expect_value(t, len(short.knots), 0)

	two := [2][3]f64{{0, 0, 0}, {1, 2, 3}}
	low_deg, low_deg_err := curve_interpolate_global(two[:], 0, alloc)
	defer curve_destroy(&low_deg)
	testing.expect_value(t, low_deg_err, Basis_Error.Invalid_Degree)
	high_deg, high_deg_err := curve_interpolate_global(two[:], MAX_DEGREE + 1, alloc)
	defer curve_destroy(&high_deg)
	testing.expect_value(t, high_deg_err, Basis_Error.Invalid_Degree)
	testing.expect_value(t, len(high_deg.ctrl), 0)

	nan_pts := [3][3]f64{{0, 0, 0}, {1, math.nan_f64(), 0}, {2, 0, 1}}
	nan_fit, nan_fit_err := curve_interpolate_global(nan_pts[:], 2, alloc)
	defer curve_destroy(&nan_fit)
	testing.expect_value(t, nan_fit_err, Basis_Error.Invalid_Knots)

	// A9.7 accepts only `num_ctrl > degree` and strictly more samples than
	// control points.
	junk: [10][3]f64
	for i in 0 ..< len(junk) {
		x := f64(i) / f64(len(junk) - 1)
		junk[i] = {x, x * x, 0}
	}
	bad_ctrl, bad_ctrl_err := curve_fit_least_squares(junk[:], 3, 3, alloc)
	defer curve_destroy(&bad_ctrl)
	testing.expect_value(t, bad_ctrl_err, Basis_Error.Invalid_Degree)
	few_pts, few_pts_err := curve_fit_least_squares(junk[:], len(junk), 2, alloc)
	defer curve_destroy(&few_pts)
	testing.expect_value(t, few_pts_err, Basis_Error.Invalid_Knots)

	// offset.odin: panel/parameter guards on a valid arc.
	arc, arc_err := curve_circle_arc({}, {1, 0, 0}, {0, 1, 0}, 12, 0, math.PI / 2, alloc)
	defer curve_destroy(&arc)
	testing.expect_value(t, arc_err, Error.None)
	if arc_err != .None {
		return
	}
	_, no_panels := curve_arc_length(&arc, 0, 1, 0)
	testing.expect_value(t, no_panels, Basis_Error.Invalid_Knots)
	_, inverted := curve_arc_length(&arc, 0.7, 0.3, 16)
	testing.expect_value(t, inverted, Basis_Error.Invalid_Knots)
	_, outside := curve_arc_length(&arc, 0, 1.5, 16)
	testing.expect_value(t, outside, Basis_Error.Invalid_Knots)
	nan_kappa, _, nan_curv := curve_curvature(&arc, math.nan_f64())
	testing.expect_value(t, nan_curv, Basis_Error.Degenerate_Span)
	testing.expectf(t, fop_is_finite(nan_kappa), "NaN parameter produced curvature %v", nan_kappa)

	// Zero offset is a legal query, not a failure: it must return the curve
	// itself, finite and at radius R.
	flat, flat_err := curve_offset_planar(&arc, {0, 0, 1}, 0, 8, alloc)
	if flat_err == .None {
		testing.expect_value(t, len(flat), 8)
		for p, i in flat {
			testing.expectf(t, fop_point_finite(p), "zero offset sample %d is not finite: %v", i, p)
			testing.expectf(t, math.abs(fop_len(p) - 12) <= 1e-6, "zero offset sample %d radius %v", i, fop_len(p))
		}
	}
	delete(flat, alloc)

	// Degenerate offsets are rejected instead of emitting NaN/Inf geometry.
	nan_dist, nan_dist_err := curve_offset_planar(&arc, {0, 0, 1}, math.nan_f64(), 8, alloc)
	testing.expect_value(t, nan_dist_err, Basis_Error.Degenerate_Span)
	testing.expect_value(t, len(nan_dist), 0)
	zero_normal, zero_normal_err := curve_offset_planar(&arc, {0, 0, 0}, 1, 8, alloc)
	testing.expect_value(t, zero_normal_err, Basis_Error.Degenerate_Span)
	testing.expect_value(t, len(zero_normal), 0)
	nan_normal, nan_normal_err := curve_offset_planar(&arc, {math.nan_f64(), 0, 1}, 1, 8, alloc)
	testing.expect_value(t, nan_normal_err, Basis_Error.Degenerate_Span)
	testing.expect_value(t, len(nan_normal), 0)
	one_sample, one_sample_err := curve_offset_planar(&arc, {0, 0, 1}, 1, 1, alloc)
	testing.expect_value(t, one_sample_err, Basis_Error.Degenerate_Span)
	testing.expect_value(t, len(one_sample), 0)
	// An offset past the center of curvature (R = 12) would silently invert.
	inverted_off, inverted_off_err := curve_offset_planar(&arc, {0, 0, 1}, 13, 8, alloc)
	testing.expect_value(t, inverted_off_err, Basis_Error.Degenerate_Span)
	testing.expect_value(t, len(inverted_off), 0)

	// An uninitialised curve owns nothing and is rejected, never dereferenced.
	empty: Curve
	empty_len, empty_len_err := curve_arc_length(&empty, 0, 1, 8)
	testing.expect_value(t, empty_len_err, Basis_Error.Invalid_Knots)
	testing.expectf(t, fop_is_finite(empty_len) && empty_len == 0, "empty curve length %v", empty_len)
	empty_off, empty_off_err := curve_offset_planar(&empty, {0, 0, 1}, 1, 8, alloc)
	testing.expect_value(t, empty_off_err, Basis_Error.Invalid_Knots)
	testing.expect_value(t, len(empty_off), 0)

	// project.odin: non-finite targets, non-positive tolerances and degenerate
	// grid sizes are rejected with a typed error and an empty result.
	nan_target, nan_target_err := curve_closest_point(&arc, {math.nan_f64(), 0, 0})
	testing.expect_value(t, nan_target_err, Basis_Error.Invalid_Knots)
	testing.expectf(t, fop_is_finite(nan_target.dist) && nan_target.dist == 0, "NaN target distance %v", nan_target.dist)
	_, neg_iters_err := curve_closest_point(&arc, {}, max_iters = -1)
	testing.expect_value(t, neg_iters_err, Basis_Error.Invalid_Knots)
	_, no_samples_err := curve_closest_point(&arc, {}, samples = 0)
	testing.expect_value(t, no_samples_err, Basis_Error.Invalid_Knots)
	_, zero_tol_err := curve_closest_point(&arc, {}, tol = 0)
	testing.expect_value(t, zero_tol_err, Basis_Error.Invalid_Knots)

	empty_surface: Surface
	_, empty_surface_err := surface_closest_point(&empty_surface, {})
	testing.expect_value(t, empty_surface_err, Basis_Error.Invalid_Knots)
	_, nil_surface_err := surface_closest_point(nil, {})
	testing.expect_value(t, nil_surface_err, Basis_Error.Invalid_Degree)
	_, no_grid_err := surface_closest_point(&empty_surface, {}, grid_u = 0)
	testing.expect_value(t, no_grid_err, Basis_Error.Invalid_Knots)
	_, nan_grid_target_err := surface_closest_point(&empty_surface, {0, math.nan_f64(), 0})
	testing.expect_value(t, nan_grid_target_err, Basis_Error.Invalid_Knots)
}

@(test)
test_fop_fit_offset_project_invalid_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	fop_guard_body(t, alloc)
	testing.expectf(t, len(tracker.allocation_map) == 0, "guards leaked %d allocations", len(tracker.allocation_map))
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)
}
