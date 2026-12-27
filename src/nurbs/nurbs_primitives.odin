package nurbs

import "core:math"
import la "core:math/linalg"

// Role: Author exact conics and surfaces of revolution on unit parameter domains.
// Wiring: Release owned results with curve_destroy or surface_destroy.

// Angular tolerance for full-circle and arc-count detection, mirroring
// surfaces.odin's TWO_PI_EPS so both builders agree on what a closed sweep is.
@(private = "file")
CONIC_TWO_PI_EPS :: 1e-12

// Reject only frames whose residual after orthogonalization is numerically
// collinear; that is the sine of the angle between the two input axes.
@(private = "file")
PRIMITIVE_FRAME_SIN_TOL :: 1e-8

// Largest accepted tan(half_angle) for a rational cone (about 1e-6 rad short of
// pi/2); beyond this the radius is numerically meaningless downstream.
@(private = "file")
CONE_MAX_TANGENT :: 1e6

// Scale-first normalization keeps huge but finite axes from overflowing while
// still producing an exactly unit-length result.
@(private = "file")
primitive_unit :: proc(v: [3]f64) -> (unit: [3]f64, err: Error) {
	scale := max(abs(v[0]), abs(v[1]), abs(v[2]))
	if !(scale > 0 && scale <= max(f64)) {
		return {}, .Degenerate_Span
	}
	d := v / scale
	size := la.length(d)
	if !(size > 0 && size <= max(f64)) {
		return {}, .Degenerate_Span
	}
	return d / size, .None
}

// Rename an approximate (a, b) frame into an orthonormal one instead of
// rejecting slightly non-unit or slightly non-orthogonal caller input.
// Gram–Schmidt keeps e0 exact and removes its component from b.
@(private = "file")
primitive_frame :: proc(a, b: [3]f64) -> (e0, e1: [3]f64, err: Error) {
	e0 = primitive_unit(a) or_return
	raw := primitive_unit(b) or_return
	residual := raw - e0 * la.dot(e0, raw)
	size := la.length(residual)
	if !(size > PRIMITIVE_FRAME_SIN_TOL && size <= max(f64)) {
		return {}, {}, .Degenerate_Span
	}
	return e0, residual / size, .None
}

@(private = "file")
primitive_length_valid :: proc(x: f64) -> bool {
	return x > 0 && x <= max(f64)
}

@(private = "file")
primitive_point_valid :: proc(p: [3]f64) -> bool {
	for x in p {
		if !(abs(x) <= max(f64)) {
			return false
		}
	}
	return true
}

// Piegl & Tiller A7.1. Affine scaling of the circular control polygon
// produces an ellipse with the same weights and knot multiplicities.
@(private = "file")
primitive_conic :: proc(
	center, x_axis, y_axis: [3]f64,
	rx, ry, start_rad, sweep_rad: f64,
	allocator: type_of(context.allocator),
) -> (c: Curve, err: Error) {
	angle := abs(sweep_rad)
	if !primitive_length_valid(rx) || !primitive_length_valid(ry) ||
	   !(angle > 0 && angle <= 2 * math.PI + CONIC_TWO_PI_EPS && abs(start_rad) <= max(f64)) ||
	   !primitive_point_valid(center) {
		return {}, .Degenerate_Span
	}
	x_dir, y_dir := primitive_frame(x_axis, y_axis) or_return
	segments := max(1, int(math.ceil(angle / (math.PI / 2) - CONIC_TWO_PI_EPS)))
	n := 2 * segments + 1
	c = Curve{
		degree = 2,
		knots = make([]f64, n + 3, allocator),
		ctrl = make([][3]f64, n, allocator),
		weights = make([]f64, n, allocator),
		allocator = allocator,
	}
	for k in 1 ..< segments {
		u := f64(k) / f64(segments)
		c.knots[2*k + 1], c.knots[2*k + 2] = u, u
	}
	for k in n ..< n + 3 {
		c.knots[k] = 1
	}
	half_step := sweep_rad / f64(n - 1)
	middle := math.cos(half_step)
	// Rotate the frame once so a large start angle cannot absorb small steps.
	// Wrapping keeps cos/sin argument reduction cheap and accurate.
	x, y := x_dir * rx, y_dir * ry
	phase := math.remainder(start_rad, 2 * math.PI)
	cs, sn := math.cos(phase), math.sin(phase)
	a, b := x * cs + y * sn, y * cs - x * sn
	for i in 0 ..< n {
		w := middle if i % 2 == 1 else 1.0
		c.weights[i] = w
		theta := f64(i) * half_step
		c.ctrl[i] = center + (a * math.cos(theta) + b * math.sin(theta)) / w
	}
	if abs(angle - 2 * math.PI) <= CONIC_TWO_PI_EPS {
		c.ctrl[n - 1] = c.ctrl[0]
	}
	return
}

// Positive sweeps turn from x_axis toward y_axis in the orthonormal frame.
curve_circle_arc :: proc(
	center, x_axis, y_axis: [3]f64,
	radius, start_rad, sweep_rad: f64,
	allocator := context.allocator,
) -> (c: Curve, err: Error) {
	return primitive_conic(center, x_axis, y_axis, radius, radius, start_rad, sweep_rad, allocator)
}

curve_full_circle :: proc(
	center, x_axis, y_axis: [3]f64,
	radius: f64,
	allocator := context.allocator,
) -> (c: Curve, err: Error) {
	return curve_circle_arc(center, x_axis, y_axis, radius, 0, 2 * math.PI, allocator)
}

curve_ellipse :: proc(
	center, x_axis, y_axis: [3]f64,
	rx, ry: f64,
	allocator := context.allocator,
) -> (c: Curve, err: Error) {
	return primitive_conic(center, x_axis, y_axis, rx, ry, 0, 2 * math.PI, allocator)
}

// U turns around the axis. V follows the straight generator from base to top.
@(private = "file")
primitive_revolve_line :: proc(
	origin, axis, x_axis: [3]f64,
	base_r, top_r, height: f64,
	allocator: type_of(context.allocator),
) -> (s: Surface, err: Error) {
	// base_r may be zero (a cone apex); top_r and height define the generator.
	if !(base_r >= 0 && base_r <= max(f64)) || !primitive_length_valid(top_r) ||
	   !primitive_length_valid(height) || !primitive_point_valid(origin) {
		return {}, .Degenerate_Span
	}
	axis_dir, x_dir := primitive_frame(axis, x_axis) or_return
	knots := [?]f64{0, 0, 1, 1}
	pts := [?][3]f64{origin + x_dir * base_r, origin + axis_dir * height + x_dir * top_r}
	line := Curve{degree = 1, knots = knots[:], ctrl = pts[:]}
	return surface_revolve(&line, origin, axis_dir, 2 * math.PI, allocator)
}

surface_cylinder_rational :: proc(
	origin, axis, x_axis: [3]f64,
	radius, height: f64,
	allocator := context.allocator,
) -> (s: Surface, err: Error) {
	return primitive_revolve_line(origin, axis, x_axis, radius, radius, height, allocator)
}

surface_cone_rational :: proc(
	apex, axis, x_axis: [3]f64,
	half_angle_rad, height: f64,
	allocator := context.allocator,
) -> (s: Surface, err: Error) {
	// Validate the height before tan() so a degenerate axis cut cannot leak a
	// NaN/inf radius into the generator construction below.
	if !(half_angle_rad > 0 && half_angle_rad < math.PI / 2) || !primitive_length_valid(height) {
		return {}, .Degenerate_Span
	}
	r := height * math.tan(half_angle_rad)
	// tan() diverges near pi/2, so bound the radius both absolutely (finite) and
	// relative to the height to reject numerically useless near-flat cones.
	if !(r > 0 && r <= max(f64)) || !(r / height <= CONE_MAX_TANGENT) {
		return {}, .Degenerate_Span
	}
	return primitive_revolve_line(apex, axis, x_axis, 0, r, height, allocator)
}

surface_sphere_rational :: proc(
	center: [3]f64,
	radius: f64,
	allocator := context.allocator,
) -> (s: Surface, err: Error) {
	z := [3]f64{0, 0, 1}
	profile := curve_circle_arc(center, -z, {1, 0, 0}, radius, 0, math.PI, allocator) or_return
	defer curve_destroy(&profile)
	// Pin the north pole to the axis despite roundoff in sin(pi).
	profile.ctrl[len(profile.ctrl) - 1] = center + z * radius
	return surface_revolve(&profile, center, z, 2 * math.PI, allocator)
}

surface_torus_rational :: proc(
	center, axis, x_axis: [3]f64,
	major_r, minor_r: f64,
	allocator := context.allocator,
) -> (s: Surface, err: Error) {
	if !primitive_length_valid(major_r) || !primitive_point_valid(center) {
		return {}, .Degenerate_Span
	}
	// The tube circle must lie in the plane perpendicular to the axis, so build
	// the orthonormal frame before placing the tube center.
	axis_dir, radial := primitive_frame(axis, x_axis) or_return
	tube_center := center + radial * major_r
	profile := curve_full_circle(tube_center, radial, axis_dir, minor_r, allocator) or_return
	defer curve_destroy(&profile)
	return surface_revolve(&profile, center, axis_dir, 2 * math.PI, allocator)
}
