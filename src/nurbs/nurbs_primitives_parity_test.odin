package nurbs

import "core:math"
import la "core:math/linalg"
import "core:mem"
import "core:testing"

// Role: Analytic parity audit of nurbs_primitives.odin — exact conic radius /
//       ellipse equations, exact quadric implicit equations and unit outward
//       normals on dense parameter grids, and leak-free typed-error rejection.
// Wiring: Every primitive is built with an explicit mem.Tracking_Allocator and
//         read back only through curve_eval / surface_eval_sample.

// Radius / implicit-equation drift budget for curve samples; the conics evaluate
// to ~1e-16 relative error, so this leaves four decades of headroom.
@(private = "file")
NPP_CURVE_TOL :: 1e-11

// Endpoint and seam budget: the first/last control points *are* the arc
// endpoints, so only frame normalization roundoff survives here.
@(private = "file")
NPP_ENDPOINT_TOL :: 1e-12

// Surface implicit-equation and normal budget.
@(private = "file")
NPP_SURFACE_TOL :: 1e-10

// Curve parameter samples per case (41 evaluations, well past the "25+" target).
@(private = "file")
NPP_CURVE_STEPS :: 40

// Surface (u, v) grid steps per axis (13 x 13 = 169 samples per surface).
@(private = "file")
NPP_GRID_STEPS :: 12

@(private = "file")
npp_finite :: proc(p: [3]f64) -> bool {
	for x in p {
		if !(abs(x) <= math.F64_MAX) {
			return false
		}
	}
	return true
}

// Unit-length the way primitive_unit does it (exact for the axis-aligned inputs
// used below); degenerate input yields the zero vector so callers can see it.
@(private = "file")
npp_direction :: proc(v: [3]f64) -> [3]f64 {
	l := math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
	if !(l > 0) || math.is_nan(l) || math.is_inf(l, 0) {
		return {}
	}
	return v / l
}

// Assert `got` is a finite unit vector lying on the line spanned by `want`.
// The revolve frame is free to flip cross(du, dv), so parity is asserted on the
// normal's *line* (|dot| == 1) rather than on its orientation.
@(private = "file")
npp_expect_unit_along :: proc(t: ^testing.T, got, want: [3]f64, tol: f64, what: string) {
	testing.expectf(t, npp_finite(got), "%s: non-finite normal %v", what, got)
	got_len := la.length(got)
	testing.expectf(t, abs(got_len - 1) <= tol, "%s: normal length %v is not unit", what, got_len)
	want_len := math.sqrt(want[0] * want[0] + want[1] * want[1] + want[2] * want[2])
	if !(want_len > 0) || math.is_nan(want_len) || math.is_inf(want_len, 0) {
		testing.expectf(t, false, "%s: degenerate reference direction %v", what, want)
		return
	}
	want_dir := [3]f64{want[0] / want_len, want[1] / want_len, want[2] / want_len}
	if !(got_len > 0) {
		return
	}
	align := abs(la.dot(got / got_len, want_dir))
	testing.expectf(t, abs(align - 1) <= tol, "%s: normal is %v off the outward line", what, 1 - align)
}

@(private = "file")
npp_circle_arc_case :: proc(
	t: ^testing.T,
	center, x_axis, y_axis: [3]f64,
	radius, start, sweep: f64,
	alloc: mem.Allocator,
) {
	arc, err := curve_circle_arc(center, x_axis, y_axis, radius, start, sweep, alloc)
	defer curve_destroy(&arc)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	for i in 0 ..= NPP_CURVE_STEPS {
		u := f64(i) / NPP_CURVE_STEPS
		p, eval_err := curve_eval(&arc, u)
		testing.expect_value(t, eval_err, Error.None)
		if eval_err != .None {
			continue
		}
		testing.expectf(t, npp_finite(p), "arc point at u=%v is not finite: %v", u, p)
		drift := abs(la.length(p - center) - radius)
		testing.expectf(
			t,
			drift <= NPP_CURVE_TOL,
			"arc radius drift %v at u=%v (R=%v, start=%v, sweep=%v)",
			drift, u, radius, start, sweep,
		)
		if i == 0 || i == NPP_CURVE_STEPS {
			theta := start + u * sweep
			want := center + (x_axis * math.cos(theta) + y_axis * math.sin(theta)) * radius
			miss := la.length(p - want)
			testing.expectf(t, miss <= NPP_ENDPOINT_TOL, "arc endpoint off by %v at u=%v", miss, u)
		}
	}
}

@(private = "file")
npp_full_circle_case :: proc(
	t: ^testing.T,
	center, x_axis, y_axis: [3]f64,
	radius: f64,
	alloc: mem.Allocator,
) {
	circle, err := curve_full_circle(center, x_axis, y_axis, radius, alloc)
	defer curve_destroy(&circle)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	seam_a, err_a := curve_eval(&circle, 0)
	seam_b, err_b := curve_eval(&circle, 1)
	testing.expect_value(t, err_a, Error.None)
	testing.expect_value(t, err_b, Error.None)
	if err_a == .None && err_b == .None {
		gap := la.length(seam_b - seam_a)
		testing.expectf(t, gap <= NPP_ENDPOINT_TOL, "closed circle seam gap %v (R=%v)", gap, radius)
		start_want := center + x_axis * radius
		start_miss := la.length(seam_a - start_want)
		testing.expectf(t, start_miss <= NPP_ENDPOINT_TOL, "circle start off by %v (R=%v)", start_miss, radius)
		// The interior double knots sit at the quarter parameters, so each of
		// those evaluations must land exactly on the analytic quarter point.
		for i in 1 ..< 4 {
			u := f64(i) / 4
			quarter, quarter_err := curve_eval(&circle, u)
			testing.expect_value(t, quarter_err, Error.None)
			if quarter_err != .None {
				continue
			}
			theta := 2 * math.PI * u
			want := center + (x_axis * math.cos(theta) + y_axis * math.sin(theta)) * radius
			miss := la.length(quarter - want)
			testing.expectf(t, miss <= NPP_ENDPOINT_TOL, "circle quarter point off by %v at u=%v", miss, u)
		}
	}
	for i in 0 ..= NPP_CURVE_STEPS {
		u := f64(i) / NPP_CURVE_STEPS
		p, eval_err := curve_eval(&circle, u)
		testing.expect_value(t, eval_err, Error.None)
		if eval_err != .None {
			continue
		}
		testing.expectf(t, npp_finite(p), "circle point at u=%v is not finite: %v", u, p)
		drift := abs(la.length(p - center) - radius)
		testing.expectf(t, drift <= NPP_CURVE_TOL, "circle radius drift %v at u=%v (R=%v)", drift, u, radius)
	}
}

@(private = "file")
npp_ellipse_case :: proc(
	t: ^testing.T,
	center, x_axis, y_axis: [3]f64,
	rx, ry: f64,
	alloc: mem.Allocator,
) {
	ellipse, err := curve_ellipse(center, x_axis, y_axis, rx, ry, alloc)
	defer curve_destroy(&ellipse)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	plane_normal := [3]f64{
		x_axis[1] * y_axis[2] - x_axis[2] * y_axis[1],
		x_axis[2] * y_axis[0] - x_axis[0] * y_axis[2],
		x_axis[0] * y_axis[1] - x_axis[1] * y_axis[0],
	}
	for i in 0 ..= NPP_CURVE_STEPS {
		u := f64(i) / NPP_CURVE_STEPS
		p, eval_err := curve_eval(&ellipse, u)
		testing.expect_value(t, eval_err, Error.None)
		if eval_err != .None {
			continue
		}
		testing.expectf(t, npp_finite(p), "ellipse point at u=%v is not finite: %v", u, p)
		d := p - center
		a := la.dot(d, x_axis) / rx
		b := la.dot(d, y_axis) / ry
		residual := abs(a * a + b * b - 1)
		testing.expectf(
			t,
			residual <= NPP_CURVE_TOL,
			"ellipse equation residual %v at u=%v (rx=%v, ry=%v)",
			residual, u, rx, ry,
		)
		out_of_plane := abs(la.dot(d, plane_normal))
		testing.expectf(t, out_of_plane <= NPP_CURVE_TOL, "ellipse point leaves its plane by %v at u=%v", out_of_plane, u)
	}
}

// Cylinder: |radial(p - origin, axis)| == radius and axial(p - origin, axis) == height * v.
@(private = "file")
npp_cylinder_case :: proc(
	t: ^testing.T,
	origin, axis, x_axis: [3]f64,
	radius, height: f64,
	alloc: mem.Allocator,
) {
	cyl, err := surface_cylinder_rational(origin, axis, x_axis, radius, height, alloc)
	defer surface_destroy(&cyl)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	axis_dir := npp_direction(axis)
	if (axis_dir == [3]f64{}) {
		return
	}
	for i in 0 ..= NPP_GRID_STEPS {
		for j in 0 ..= NPP_GRID_STEPS {
			u := f64(i) / NPP_GRID_STEPS
			v := f64(j) / NPP_GRID_STEPS
			sample, s_err := surface_eval_sample(&cyl, u, v)
			testing.expect_value(t, s_err, Error.None)
			if s_err != .None {
				continue
			}
			testing.expectf(t, npp_finite(sample.pos), "cylinder point at (%v, %v) is not finite", u, v)
			d := sample.pos - origin
			axial := la.dot(d, axis_dir)
			radial := d - axis_dir * axial
			r := la.length(radial)
			want_axial := height * v
			testing.expectf(
				t,
				abs(axial - want_axial) <= NPP_SURFACE_TOL,
				"cylinder axial %v != height*v %v at (%v, %v)",
				axial, want_axial, u, v,
			)
			testing.expectf(
				t,
				abs(r - radius) <= NPP_SURFACE_TOL,
				"cylinder r(z)=%v != radius %v at (%v, %v)",
				r, radius, u, v,
			)
			testing.expectf(t, sample.has_norm, "cylinder normal missing at (%v, %v)", u, v)
			npp_expect_unit_along(t, sample.normal, radial, NPP_SURFACE_TOL, "cylinder normal")
		}
	}
}

// Cone: axial(p - apex, axis) == height * v and radial == axial * tan(half_angle).
// The apex row (v == 0) is a singular point, so normals are only asserted above it.
@(private = "file")
npp_cone_case :: proc(
	t: ^testing.T,
	apex, axis, x_axis: [3]f64,
	half_angle, height: f64,
	alloc: mem.Allocator,
) {
	cone, err := surface_cone_rational(apex, axis, x_axis, half_angle, height, alloc)
	defer surface_destroy(&cone)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	axis_dir := npp_direction(axis)
	if (axis_dir == [3]f64{}) {
		return
	}
	slope := math.tan(half_angle)
	cos_a, sin_a := math.cos(half_angle), math.sin(half_angle)
	for i in 0 ..= NPP_GRID_STEPS {
		for j in 0 ..= NPP_GRID_STEPS {
			u := f64(i) / NPP_GRID_STEPS
			v := f64(j) / NPP_GRID_STEPS
			sample, s_err := surface_eval_sample(&cone, u, v)
			testing.expect_value(t, s_err, Error.None)
			if s_err != .None {
				continue
			}
			testing.expectf(t, npp_finite(sample.pos), "cone point at (%v, %v) is not finite", u, v)
			d := sample.pos - apex
			axial := la.dot(d, axis_dir)
			radial := d - axis_dir * axial
			r := la.length(radial)
			want_axial := height * v
			want_r := want_axial * slope
			testing.expectf(
				t,
				abs(axial - want_axial) <= NPP_SURFACE_TOL,
				"cone axial %v != height*v %v at (%v, %v)",
				axial, want_axial, u, v,
			)
			testing.expectf(
				t,
				abs(r - want_r) <= NPP_SURFACE_TOL,
				"cone r(z)=%v != z*tan(alpha)=%v at (%v, %v)",
				r, want_r, u, v,
			)
			if j == 0 || !(r > 0) {
				continue
			}
			testing.expectf(t, sample.has_norm, "cone normal missing at (%v, %v)", u, v)
			outward := npp_direction(radial * (cos_a / r) - axis_dir * sin_a)
			npp_expect_unit_along(t, sample.normal, outward, NPP_SURFACE_TOL, "cone normal")
		}
	}
}

@(private = "file")
npp_sphere_case :: proc(t: ^testing.T, center: [3]f64, radius: f64, alloc: mem.Allocator) {
	sphere, err := surface_sphere_rational(center, radius, alloc)
	defer surface_destroy(&sphere)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	for i in 0 ..= NPP_GRID_STEPS {
		for j in 0 ..= NPP_GRID_STEPS {
			u := f64(i) / NPP_GRID_STEPS
			v := f64(j) / NPP_GRID_STEPS
			sample, s_err := surface_eval_sample(&sphere, u, v)
			testing.expect_value(t, s_err, Error.None)
			if s_err != .None {
				continue
			}
			testing.expectf(t, npp_finite(sample.pos), "sphere point at (%v, %v) is not finite", u, v)
			d := sample.pos - center
			drift := abs(la.length(d) - radius)
			testing.expectf(t, drift <= NPP_SURFACE_TOL, "sphere radius drift %v at (%v, %v) (R=%v)", drift, u, v, radius)
			// Only the two poles are singular (du == 0); everywhere else the
			// normal must exist and point along the radius.
			if j == 0 || j == NPP_GRID_STEPS {
				continue
			}
			testing.expectf(t, sample.has_norm, "sphere normal missing at (%v, %v)", u, v)
			npp_expect_unit_along(t, sample.normal, d, NPP_SURFACE_TOL, "sphere normal")
		}
	}
}

@(private = "file")
npp_torus_case :: proc(
	t: ^testing.T,
	center, axis, x_axis: [3]f64,
	major_r, minor_r: f64,
	alloc: mem.Allocator,
) {
	torus, err := surface_torus_rational(center, axis, x_axis, major_r, minor_r, alloc)
	defer surface_destroy(&torus)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	axis_dir := npp_direction(axis)
	if (axis_dir == [3]f64{}) {
		return
	}
	for i in 0 ..= NPP_GRID_STEPS {
		for j in 0 ..= NPP_GRID_STEPS {
			u := f64(i) / NPP_GRID_STEPS
			v := f64(j) / NPP_GRID_STEPS
			sample, s_err := surface_eval_sample(&torus, u, v)
			testing.expect_value(t, s_err, Error.None)
			if s_err != .None {
				continue
			}
			testing.expectf(t, npp_finite(sample.pos), "torus point at (%v, %v) is not finite", u, v)
			d := sample.pos - center
			axial := la.dot(d, axis_dir)
			tube := la.length(d - axis_dir * axial) - major_r
			residual := abs(tube * tube + axial * axial - minor_r * minor_r)
			testing.expectf(
				t,
				residual <= NPP_SURFACE_TOL,
				"torus implicit residual %v at (%v, %v) (R=%v, r=%v)",
				residual, u, v, major_r, minor_r,
			)
			testing.expectf(t, sample.has_norm, "torus normal missing at (%v, %v)", u, v)
			normal_len := la.length(sample.normal)
			testing.expectf(t, npp_finite(sample.normal), "torus normal not finite at (%v, %v)", u, v)
			testing.expectf(t, abs(normal_len - 1) <= NPP_SURFACE_TOL, "torus normal length %v at (%v, %v)", normal_len, u, v)
		}
	}
}

@(test)
test_nurbs_primitive_conics_exact_radius :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	center := [3]f64{1.5, -2.25, 4.0}
	// Frames are orthonormal so the builders' Gram–Schmidt renaming is a no-op
	// (up to 1e-16) and the analytic expectations below stay exact.
	frames := [?][2][3]f64{
		{{1, 0, 0}, {0, 1, 0}},
		{{0, 1, 0}, {0, 0, 1}},
		{{0.6, 0.8, 0}, {-0.8, 0.6, 0}},
	}
	sweeps := [?]f64{15, 45, 90, 135, 180, 270, 355}
	for frame in frames {
		for degrees in sweeps {
			sweep := degrees * (math.PI / 180)
			npp_circle_arc_case(t, center, frame[0], frame[1], 3.5, 0.41, sweep, alloc)
			npp_circle_arc_case(t, center, frame[0], frame[1], 7.0, 1.0, -sweep, alloc)
		}
		npp_full_circle_case(t, center, frame[0], frame[1], 5.0, alloc)
		npp_full_circle_case(t, center, frame[0], frame[1], 0.125, alloc)
		npp_ellipse_case(t, center, frame[0], frame[1], 7.0, 3.0, alloc)
		npp_ellipse_case(t, center, frame[0], frame[1], 0.5, 2.25, alloc)
	}
}

@(test)
test_nurbs_primitive_cylinder_and_cone_exactness :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	origin := [3]f64{0.5, -1.25, 3.0}
	axes := [?][2][3]f64{
		{{0, 1, 0}, {1, 0, 0}},
		{{0, 0, 1}, {1, 0, 0}},
		{{0.6, 0.8, 0}, {1, 0, 0}},
	}
	for pair in axes {
		npp_cylinder_case(t, origin, pair[0], pair[1], 2.5, 6.0, alloc)
		npp_cylinder_case(t, origin, pair[0], pair[1], 0.75, 1.5, alloc)
		npp_cone_case(t, origin, pair[0], pair[1], math.PI / 6, 4.0, alloc)
		npp_cone_case(t, origin, pair[0], pair[1], math.PI / 3, 2.5, alloc)
	}
}

@(test)
test_nurbs_primitive_sphere_and_torus_exactness :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	center := [3]f64{-2.0, 1.5, 0.25}
	for radius in ([?]f64{0.5, 3.0, 11.0}) {
		npp_sphere_case(t, center, radius, alloc)
	}
	for pair in ([?][2][3]f64{
		{{0, 1, 0}, {1, 0, 0}},
		{{0, 0, 1}, {0, 1, 0}},
		{{0.6, 0.8, 0}, {1, 0, 0}},
	}) {
		npp_torus_case(t, center, pair[0], pair[1], 5.0, 1.5, alloc)
		npp_torus_case(t, center, pair[0], pair[1], 2.0, 0.5, alloc)
	}
}

@(test)
test_nurbs_primitive_invalid_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	origin := [3]f64{1, -2, 3}
	x_axis := [3]f64{1, 0, 0}
	y_axis := [3]f64{0, 1, 0}
	zero_vec := [3]f64{0, 0, 0}
	nan := math.nan_f64()
	inf := math.inf_f64(+1)

	// Conics: zero/negative/NaN/Inf radii, degenerate or parallel frames, NaN
	// center and NaN start angle must all be rejected before any allocation.
	_, arc_zero := curve_circle_arc(origin, x_axis, y_axis, 0, 0, math.PI / 2, alloc)
	_, arc_negative := curve_circle_arc(origin, x_axis, y_axis, -2, 0, math.PI / 2, alloc)
	_, arc_nan := curve_circle_arc(origin, x_axis, y_axis, nan, 0, math.PI / 2, alloc)
	_, arc_inf := curve_circle_arc(origin, x_axis, y_axis, inf, 0, math.PI / 2, alloc)
	_, arc_zero_sweep := curve_circle_arc(origin, x_axis, y_axis, 2, 0, 0, alloc)
	_, arc_nan_start := curve_circle_arc(origin, x_axis, y_axis, 2, nan, math.PI / 2, alloc)
	_, arc_nan_center := curve_circle_arc({nan, 0, 0}, x_axis, y_axis, 2, 0, math.PI / 2, alloc)
	_, arc_zero_axis := curve_circle_arc(origin, zero_vec, y_axis, 2, 0, math.PI / 2, alloc)
	_, arc_parallel := curve_circle_arc(origin, x_axis, x_axis * 3, 2, 0, math.PI / 2, alloc)
	_, arc_nan_axis := curve_circle_arc(origin, {nan, 0, 0}, y_axis, 2, 0, math.PI / 2, alloc)
	_, circle_negative := curve_full_circle(origin, x_axis, y_axis, -0.5, alloc)
	_, circle_inf := curve_full_circle(origin, x_axis, y_axis, inf, alloc)
	_, ellipse_zero_rx := curve_ellipse(origin, x_axis, y_axis, 0, 2, alloc)
	_, ellipse_zero_ry := curve_ellipse(origin, x_axis, y_axis, 2, 0, alloc)
	_, ellipse_nan := curve_ellipse(origin, x_axis, y_axis, 2, nan, alloc)
	_, ellipse_inf := curve_ellipse(origin, x_axis, y_axis, inf, 2, alloc)

	// Cylinder / cone: degenerate axes, non-positive radius/height, NaN angles.
	_, cyl_zero_radius := surface_cylinder_rational(origin, y_axis, x_axis, 0, 3, alloc)
	_, cyl_negative_radius := surface_cylinder_rational(origin, y_axis, x_axis, -1, 3, alloc)
	_, cyl_inf_radius := surface_cylinder_rational(origin, y_axis, x_axis, inf, 3, alloc)
	_, cyl_zero_height := surface_cylinder_rational(origin, y_axis, x_axis, 1, 0, alloc)
	_, cyl_nan_height := surface_cylinder_rational(origin, y_axis, x_axis, 1, nan, alloc)
	_, cyl_zero_axis := surface_cylinder_rational(origin, zero_vec, x_axis, 1, 3, alloc)
	_, cyl_nan_axis := surface_cylinder_rational(origin, {0, nan, 0}, x_axis, 1, 3, alloc)
	_, cyl_parallel := surface_cylinder_rational(origin, y_axis, y_axis * 2, 1, 3, alloc)
	_, cone_zero_angle := surface_cone_rational(origin, y_axis, x_axis, 0, 3, alloc)
	_, cone_flat_angle := surface_cone_rational(origin, y_axis, x_axis, math.PI / 2, 3, alloc)
	_, cone_obtuse := surface_cone_rational(origin, y_axis, x_axis, math.PI * 0.75, 3, alloc)
	_, cone_nan_angle := surface_cone_rational(origin, y_axis, x_axis, nan, 3, alloc)
	_, cone_zero_height := surface_cone_rational(origin, y_axis, x_axis, math.PI / 6, 0, alloc)
	_, cone_inf_height := surface_cone_rational(origin, y_axis, x_axis, math.PI / 6, inf, alloc)

	// Sphere / torus: zero, negative, NaN and Inf lengths, NaN/Inf centers.
	_, sphere_zero := surface_sphere_rational(origin, 0, alloc)
	_, sphere_negative := surface_sphere_rational(origin, -3, alloc)
	_, sphere_nan := surface_sphere_rational(origin, nan, alloc)
	_, sphere_inf := surface_sphere_rational(origin, inf, alloc)
	_, sphere_nan_center := surface_sphere_rational({nan, 0, 0}, 3, alloc)
	_, torus_zero_major := surface_torus_rational(origin, y_axis, x_axis, 0, 1, alloc)
	_, torus_negative_major := surface_torus_rational(origin, y_axis, x_axis, -1, 1, alloc)
	_, torus_zero_minor := surface_torus_rational(origin, y_axis, x_axis, 4, 0, alloc)
	_, torus_nan_minor := surface_torus_rational(origin, y_axis, x_axis, 4, nan, alloc)
	_, torus_inf_major := surface_torus_rational(origin, y_axis, x_axis, inf, 1, alloc)
	_, torus_zero_axis := surface_torus_rational(origin, zero_vec, x_axis, 4, 1, alloc)
	_, torus_inf_center := surface_torus_rational({inf, 0, 0}, y_axis, x_axis, 4, 1, alloc)

	rejected := [?]struct {
		name: string,
		err:  Error,
	}{
		{name = "arc zero radius", err = arc_zero},
		{name = "arc negative radius", err = arc_negative},
		{name = "arc NaN radius", err = arc_nan},
		{name = "arc Inf radius", err = arc_inf},
		{name = "arc zero sweep", err = arc_zero_sweep},
		{name = "arc NaN start", err = arc_nan_start},
		{name = "arc NaN center", err = arc_nan_center},
		{name = "arc zero axis", err = arc_zero_axis},
		{name = "arc parallel axis", err = arc_parallel},
		{name = "arc NaN axis", err = arc_nan_axis},
		{name = "circle negative radius", err = circle_negative},
		{name = "circle Inf radius", err = circle_inf},
		{name = "ellipse zero rx", err = ellipse_zero_rx},
		{name = "ellipse zero ry", err = ellipse_zero_ry},
		{name = "ellipse NaN ry", err = ellipse_nan},
		{name = "ellipse Inf rx", err = ellipse_inf},
		{name = "cylinder zero radius", err = cyl_zero_radius},
		{name = "cylinder negative radius", err = cyl_negative_radius},
		{name = "cylinder Inf radius", err = cyl_inf_radius},
		{name = "cylinder zero height", err = cyl_zero_height},
		{name = "cylinder NaN height", err = cyl_nan_height},
		{name = "cylinder zero axis", err = cyl_zero_axis},
		{name = "cylinder NaN axis", err = cyl_nan_axis},
		{name = "cylinder parallel frame", err = cyl_parallel},
		{name = "cone zero half-angle", err = cone_zero_angle},
		{name = "cone flat half-angle", err = cone_flat_angle},
		{name = "cone obtuse half-angle", err = cone_obtuse},
		{name = "cone NaN half-angle", err = cone_nan_angle},
		{name = "cone zero height", err = cone_zero_height},
		{name = "cone Inf height", err = cone_inf_height},
		{name = "sphere zero radius", err = sphere_zero},
		{name = "sphere negative radius", err = sphere_negative},
		{name = "sphere NaN radius", err = sphere_nan},
		{name = "sphere Inf radius", err = sphere_inf},
		{name = "sphere NaN center", err = sphere_nan_center},
		{name = "torus zero major", err = torus_zero_major},
		{name = "torus negative major", err = torus_negative_major},
		{name = "torus zero minor", err = torus_zero_minor},
		{name = "torus NaN minor", err = torus_nan_minor},
		{name = "torus Inf major", err = torus_inf_major},
		{name = "torus zero axis", err = torus_zero_axis},
		{name = "torus Inf center", err = torus_inf_center},
	}
	for failure in rejected {
		testing.expectf(
			t,
			failure.err == Error.Degenerate_Span,
			"%s: expected Error.Degenerate_Span, got %v",
			failure.name, failure.err,
		)
	}

	// Guards must not poison later valid constructions with the same allocator.
	valid_arc, valid_arc_err := curve_circle_arc(origin, x_axis, y_axis, 2, 0.25, math.PI / 2, alloc)
	defer curve_destroy(&valid_arc)
	valid_cyl, valid_cyl_err := surface_cylinder_rational(origin, y_axis, x_axis, 2, 4, alloc)
	defer surface_destroy(&valid_cyl)
	valid_cone, valid_cone_err := surface_cone_rational(origin, y_axis, x_axis, math.PI / 6, 4, alloc)
	defer surface_destroy(&valid_cone)
	valid_sphere, valid_sphere_err := surface_sphere_rational(origin, 2, alloc)
	defer surface_destroy(&valid_sphere)
	valid_torus, valid_torus_err := surface_torus_rational(origin, y_axis, x_axis, 4, 1, alloc)
	defer surface_destroy(&valid_torus)
	for result in ([?]Error{valid_arc_err, valid_cyl_err, valid_cone_err, valid_sphere_err, valid_torus_err}) {
		testing.expect_value(t, result, Error.None)
	}
}
