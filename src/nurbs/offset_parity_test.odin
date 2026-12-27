// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, f5aa90d)
// Source: source/SMLib/src/NL_CrvOffset.cpp and source/SMLib/src/NL_SrfOffset.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import la "core:math/linalg"
import "core:mem"
import "core:testing"

// Role: Closed-form differential geometry parity for offset.odin.
// Wiring: Exact rational conics from nurbs_primitives.odin provide the analytic
// ground truth (arc length, curvature, principal curvatures) so every check is a
// formula comparison instead of a regression snapshot.

// A full rational circle of radius R has arc length 2*pi*R and constant
// curvature 1/R; offsetting it in-plane by d must land exactly on R + d.
@(test)
test_ofp_circle_arc_length_and_curvature :: proc(t: ^testing.T) {
	radius := 7.5
	x_axis := [3]f64{1, 0, 0}
	y_axis := [3]f64{0, 1, 0}
	c, circle_err := curve_full_circle({}, x_axis, y_axis, radius)
	defer curve_destroy(&c)
	testing.expect_value(t, circle_err, Error.None)
	if circle_err != .None {
		return
	}

	// Total arc length: extra panels keep the Gauss-Legendre error well under the
	// 1e-8 formula tolerance.
	length, length_err := curve_arc_length(&c, 0, 1, 128)
	testing.expect_value(t, length_err, Basis_Error.None)
	expected_len := 2 * math.PI * radius
	testing.expectf(
		t,
		math.abs(length - expected_len) < 1e-8,
		"circle arc length %v != 2*pi*%v = %v",
		length,
		radius,
		expected_len,
	)

	// Curvature is constant, so any interior parameter must return 1/R, and the
	// curvature vector must satisfy its closed form p + k_vec/|k_vec|^2 == center.
	for u in ([?]f64{0.13, 0.37, 0.5, 0.81}) {
		kappa, k_vec, curv_err := curve_curvature(&c, u)
		testing.expect_value(t, curv_err, Basis_Error.None)
		if curv_err != .None {
			continue
		}
		expected_kappa := 1 / radius
		testing.expectf(
			t,
			math.abs(kappa - expected_kappa) < 1e-8,
			"curvature at u=%v is %v != 1/%v = %v",
			u,
			kappa,
			radius,
			expected_kappa,
		)
		testing.expectf(
			t,
			math.abs(la.length(k_vec) - kappa) < 1e-8,
			"curvature vector norm %v != kappa %v at u=%v",
			la.length(k_vec),
			kappa,
			u,
		)
		p, eval_err := curve_eval(&c, u)
		testing.expect_value(t, eval_err, Basis_Error.None)
		if eval_err != .None {
			continue
		}
		center := p + k_vec / (kappa * kappa)
		testing.expectf(
			t,
			la.length(center) < 1e-9,
			"curvature circle center %v at u=%v is not the origin",
			center,
			u,
		)
	}

	// A counterclockwise circle has -Z x T pointing outward, so +2.0 mm of
	// planar offset yields the concentric circle of radius R + 2.
	offset := 2.0
	samples := 64
	pts, offset_err := curve_offset_planar(&c, {0, 0, -1}, offset, samples, context.allocator)
	defer delete(pts, context.allocator)
	testing.expect_value(t, offset_err, Basis_Error.None)
	testing.expect_value(t, len(pts), samples)
	expected_radius := radius + offset
	for p, i in pts {
		r := la.length(p)
		testing.expectf(
			t,
			math.abs(r - expected_radius) < 1e-9,
			"offset sample %v has radius %v != %v",
			i,
			r,
			expected_radius,
		)
	}
}

// A sphere of radius R satisfies K = 1/R^2 and |H| = 1/R everywhere; a cylinder
// keeps K = 0 with principal curvatures {0, 1/R}. Surface offsets shift the
// closed-form radius by exactly the requested distance.
@(test)
test_ofp_sphere_and_cylinder_curvatures :: proc(t: ^testing.T) {
	// Interior samples only: v = 0 and v = 1 sit on the degenerate poles.
	params := [4][2]f64{{0.1, 0.3}, {0.5, 0.5}, {0.73, 0.62}, {0.9, 0.8}}

	sphere_radius := 5.0
	sphere, sphere_err := surface_sphere_rational({}, sphere_radius)
	defer surface_destroy(&sphere)
	testing.expect_value(t, sphere_err, Error.None)
	if sphere_err != .None {
		return
	}
	for uv in params {
		sc, curv_err := surface_curvatures(&sphere, uv[0], uv[1])
		testing.expect_value(t, curv_err, Basis_Error.None)
		testing.expectf(t, sc.has_value, "sphere curvature at %v is singular", uv)
		if curv_err != .None || !sc.has_value {
			continue
		}
		expected_k := 1 / (sphere_radius * sphere_radius)
		expected_h := 1 / sphere_radius
		testing.expectf(
			t,
			math.abs(math.abs(sc.gaussian) - expected_k) < 1e-6,
			"sphere |K| %v != 1/%v^2 = %v at %v",
			math.abs(sc.gaussian),
			sphere_radius,
			expected_k,
			uv,
		)
		testing.expectf(
			t,
			math.abs(math.abs(sc.mean) - expected_h) < 1e-6,
			"sphere |H| %v != 1/%v = %v at %v",
			math.abs(sc.mean),
			sphere_radius,
			expected_h,
			uv,
		)
		// Both principal curvatures equal +-1/R, so K and H follow from them.
		testing.expectf(
			t,
			math.abs(math.abs(sc.k1) - expected_h) < 1e-6 &&
			math.abs(math.abs(sc.k2) - expected_h) < 1e-6,
			"sphere principal curvatures (%v, %v) != (+-1/%v, +-1/%v) at %v",
			sc.k1,
			sc.k2,
			sphere_radius,
			sphere_radius,
			uv,
		)

		// Normal-offset sphere sample keeps the radial distance exactly.
		pos, _, has_norm, off_err := surface_offset_sample(&sphere, uv[0], uv[1], 1.5)
		testing.expect_value(t, off_err, Basis_Error.None)
		testing.expect(t, has_norm)
		if off_err == .None && has_norm {
			shift := math.abs(la.length(pos) - sphere_radius)
			testing.expectf(
				t,
				math.abs(shift - 1.5) < 1e-9,
				"sphere offset sample %v moved %v != 1.5",
				uv,
				shift,
			)
		}
	}

	cylinder_radius := 4.0
	cylinder, cyl_err := surface_cylinder_rational({}, {0, 0, 1}, {1, 0, 0}, cylinder_radius, 10)
	defer surface_destroy(&cylinder)
	testing.expect_value(t, cyl_err, Error.None)
	if cyl_err != .None {
		return
	}
	expected_cyl_k := 1 / cylinder_radius
	for uv in params {
		sc, curv_err := surface_curvatures(&cylinder, uv[0], uv[1])
		testing.expect_value(t, curv_err, Basis_Error.None)
		testing.expectf(t, sc.has_value, "cylinder curvature at %v is singular", uv)
		if curv_err != .None || !sc.has_value {
			continue
		}
		testing.expectf(
			t,
			math.abs(sc.gaussian) <= 1e-8,
			"cylinder |K| %v > 1e-8 at %v",
			sc.gaussian,
			uv,
		)
		// Signed ordering of (0, +-1/R) depends on the normal orientation, so
		// compare the unordered pair against the {0, 1/R} closed form.
		lo := min(math.abs(sc.k1), math.abs(sc.k2))
		hi := max(math.abs(sc.k1), math.abs(sc.k2))
		testing.expectf(t, lo <= 1e-6, "cylinder principal curvature %v != 0 at %v", sc.k1, uv)
		testing.expectf(
			t,
			math.abs(hi - expected_cyl_k) <= 1e-6,
			"cylinder principal curvature %v != 1/%v = %v at %v",
			hi,
			cylinder_radius,
			expected_cyl_k,
			uv,
		)
	}
}

// The differential-geometry path must be allocation-neutral apart from the
// caller-owned planar sample slice: route construction, arc length, curvature,
// offset and surface curvature through a Tracking_Allocator and assert nothing
// is leaked or freed twice.
@(test)
test_ofp_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expectf(
			t,
			len(tracker.allocation_map) == 0,
			"%v allocations leaked",
			len(tracker.allocation_map),
		)
		testing.expectf(
			t,
			len(tracker.bad_free_array) == 0,
			"%v bad frees reported",
			len(tracker.bad_free_array),
		)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	// Scratch slices would otherwise escape the tracker; restore it afterwards.
	previous_temp := context.temp_allocator
	context.temp_allocator = alloc
	defer context.temp_allocator = previous_temp

	c, circle_err := curve_full_circle({}, {1, 0, 0}, {0, 1, 0}, 3.25, alloc)
	defer curve_destroy(&c)
	testing.expect_value(t, circle_err, Error.None)
	if circle_err == .None {
		_, length_err := curve_arc_length(&c, 0, 1, 64)
		testing.expect_value(t, length_err, Basis_Error.None)
		_, _, curv_err := curve_curvature(&c, 0.42)
		testing.expect_value(t, curv_err, Basis_Error.None)

		pts, point_err := curve_offset_planar(&c, {0, 0, -1}, 1, 32, alloc)
		defer delete(pts, alloc)
		testing.expect_value(t, point_err, Basis_Error.None)
		testing.expect_value(t, len(pts), 32)
	}

	sphere, sphere_err := surface_sphere_rational({}, 2.5, alloc)
	defer surface_destroy(&sphere)
	testing.expect_value(t, sphere_err, Error.None)
	if sphere_err == .None {
		sc, sc_err := surface_curvatures(&sphere, 0.25, 0.4)
		testing.expect_value(t, sc_err, Basis_Error.None)
		testing.expect(t, sc.has_value)
		_, _, has_norm, offset_err := surface_offset_sample(&sphere, 0.25, 0.4, 0.75)
		testing.expect_value(t, offset_err, Basis_Error.None)
		testing.expect(t, has_norm)
	}
}
