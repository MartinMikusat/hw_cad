package nurbs

import "core:math"
import la "core:math/linalg"

// Role: Author exact conics and surfaces of revolution on unit parameter domains.
// Wiring: Release owned results with curve_destroy or surface_destroy.

@(private = "file")
primitive_frame_valid :: proc(a, b: [3]f64) -> bool {
	FRAME_TOL :: 1e-12
	return abs(la.dot(a, a) - 1) <= FRAME_TOL &&
	       abs(la.dot(b, b) - 1) <= FRAME_TOL &&
	       abs(la.dot(a, b)) <= FRAME_TOL
}

@(private = "file")
primitive_length_valid :: proc(x: f64) -> bool {
	return x > 0 && x <= max(f64)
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
	   !(angle > 0 && angle <= 2 * math.PI && abs(start_rad) <= max(f64)) ||
	   !primitive_frame_valid(x_axis, y_axis) {
		return {}, .Degenerate_Span
	}
	segments := max(1, int(math.ceil(angle / (math.PI / 2))))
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
	x, y := x_axis * rx, y_axis * ry
	cs, sn := math.cos(start_rad), math.sin(start_rad)
	a, b := x * cs + y * sn, y * cs - x * sn
	for i in 0 ..< n {
		w := middle if i % 2 == 1 else 1.0
		c.weights[i] = w
		theta := f64(i) * half_step
		c.ctrl[i] = center + (a * math.cos(theta) + b * math.sin(theta)) / w
	}
	if angle == 2 * math.PI {
		c.ctrl[n - 1] = c.ctrl[0]
	}
	for pt in c.ctrl {
		for v in pt {
			if !(abs(v) <= max(f64)) {
				curve_destroy(&c)
				return {}, .Degenerate_Span
			}
		}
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
	if !primitive_frame_valid(axis, x_axis) || !primitive_length_valid(height) ||
	   !primitive_length_valid(top_r) {
		return {}, .Degenerate_Span
	}
	knots := [?]f64{0, 0, 1, 1}
	pts := [?][3]f64{origin + x_axis * base_r, origin + axis * height + x_axis * top_r}
	line := Curve{degree = 1, knots = knots[:], ctrl = pts[:]}
	return surface_revolve(&line, origin, axis, 2 * math.PI, allocator)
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
	if !(half_angle_rad > 0 && half_angle_rad < math.PI / 2) {
		return {}, .Degenerate_Span
	}
	r := height * math.tan(half_angle_rad)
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
	if !primitive_length_valid(major_r) {
		return {}, .Degenerate_Span
	}
	tube_center := center + x_axis * major_r
	profile := curve_full_circle(tube_center, x_axis, axis, minor_r, allocator) or_return
	defer curve_destroy(&profile)
	return surface_revolve(&profile, center, axis, 2 * math.PI, allocator)
}
