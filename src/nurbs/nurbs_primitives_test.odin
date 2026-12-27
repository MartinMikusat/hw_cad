package nurbs

import "core:math"
import la "core:math/linalg"
import "core:mem"
import "core:testing"

@(test)
test_nurbs_arc_circle_ellipse_exact :: proc(t: ^testing.T) {
	center := [3]f64{2, -3, 5}
	x, y := [3]f64{0, 1, 0}, [3]f64{0, 0, 1}
	start := 0.37
	for degrees in ([?]f64{45, 135, 270, -135}) {
		sweep := degrees * (math.PI / 180)
		arc, err := curve_circle_arc(center, x, y, 4, start, sweep)
		defer curve_destroy(&arc)
		testing.expect_value(t, err, Error.None)
		if err != .None {
			return
		}
		testing.expect_value(t, len(arc.ctrl), 2 * int(math.ceil(abs(degrees) / 90)) + 1)
		for i in 0 ..= 32 {
			u := f64(i) / 32
			p, eval_err := curve_eval(&arc, u)
			testing.expect_value(t, eval_err, Error.None)
			testing.expect(t, abs(la.length(p - center) - 4) < 1e-12)
			if i == 0 || i == 16 || i == 32 {
				theta := start + u * sweep
				want := center + (x * math.cos(theta) + y * math.sin(theta)) * 4
				testing.expect(t, la.length(p - want) < 1e-12)
			}
		}
	}
	circle, ce := curve_full_circle(center, x, y, 5)
	defer curve_destroy(&circle)
	ellipse, ee := curve_ellipse(center, x, y, 7, 3)
	defer curve_destroy(&ellipse)
	testing.expect_value(t, ce, Error.None)
	testing.expect_value(t, ee, Error.None)
	if ce != .None || ee != .None {
		return
	}
	testing.expect_value(t, circle.degree, 2)
	testing.expect_value(t, len(circle.ctrl), 9)
	for i in 0 ..= 32 {
		u := f64(i) / 32
		p, pe := curve_eval(&circle, u)
		q, qe := curve_eval(&ellipse, u)
		testing.expect_value(t, pe, Error.None)
		testing.expect_value(t, qe, Error.None)
		testing.expect(t, abs(la.length(p - center) - 5) < 1e-12)
		a, b := la.dot(q - center, x) / 7, la.dot(q - center, y) / 3
		testing.expect(t, abs(a*a + b*b - 1) < 1e-12)
	}
}

@(test)
test_nurbs_quadrics_and_torus_exact :: proc(t: ^testing.T) {
	center := [3]f64{1, -2, 3}
	axis, x := [3]f64{0, 1, 0}, [3]f64{0, 0, 1}
	cylinder, ce := surface_cylinder_rational(center, axis, x, 3, 6)
	defer surface_destroy(&cylinder)
	cone, ke := surface_cone_rational(center, axis, x, math.PI / 6, 6)
	defer surface_destroy(&cone)
	sphere, se := surface_sphere_rational(center, 4)
	defer surface_destroy(&sphere)
	torus, te := surface_torus_rational(center, axis, x, 7, 2)
	defer surface_destroy(&torus)
	testing.expect_value(t, ce, Error.None)
	testing.expect_value(t, ke, Error.None)
	testing.expect_value(t, se, Error.None)
	testing.expect_value(t, te, Error.None)
	if ce != .None || ke != .None || se != .None || te != .None {
		return
	}
	construction_point :: proc(t: ^testing.T, s: ^Surface, u, v: f64) -> [3]f64 {
		sample, err := surface_eval_sample(s, u, v)
		testing.expect_value(t, err, Error.None)
		return sample.pos
	}
	for i in 0 ..= 8 {
		for j in 0 ..= 8 {
			u, v := f64(i) / 8, f64(j) / 8
			c := construction_point(t, &cylinder, u, v) - center
			k := construction_point(t, &cone, u, v) - center
			s := construction_point(t, &sphere, u, v) - center
			p := construction_point(t, &torus, u, v) - center
			testing.expect(t, abs(c[1] - 6*v) < 1e-12)
			testing.expect(t, abs(c[0]*c[0] + c[2]*c[2] - 9) < 1e-11)
			testing.expect(t, abs(k[1] - 6*v) < 1e-12)
			testing.expect(t, abs(k[0]*k[0] + k[2]*k[2] - k[1]*k[1]/3) < 1e-11)
			testing.expect(t, abs(la.dot(s, s) - 16) < 1e-11)
			d := math.sqrt(p[0]*p[0] + p[2]*p[2]) - 7
			testing.expect(t, abs(d*d + p[1]*p[1] - 4) < 1e-11)
		}
	}
}

@(test)
test_nurbs_primitives_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	x, y := [3]f64{1, 0, 0}, [3]f64{0, 1, 0}
	for sweep in ([?]f64{0, 7, -7}) {
		_, err := curve_circle_arc({}, x, y, 1, 0, sweep, alloc)
		testing.expect_value(t, err, Error.Degenerate_Span)
	}
	_, radius_err := curve_full_circle({}, x, y, -1, alloc)
	_, ellipse_err := curve_ellipse({}, x, y, 2, 0, alloc)
	_, zero_err := curve_full_circle({}, {}, y, 1, alloc)
	_, parallel_err := curve_full_circle({}, x, x, 1, alloc)
	unit_curve, unit_err := curve_full_circle({}, x, y * 2, 1, alloc)
	defer curve_destroy(&unit_curve)
	testing.expect_value(t, unit_err, Error.None)
	_, axis_err := surface_cylinder_rational({}, {}, x, 1, 2, alloc)
	_, height_err := surface_cylinder_rational({}, y, x, 1, 0, alloc)
	_, angle_err := surface_cone_rational({}, y, x, math.PI / 2, 2, alloc)
	_, sphere_err := surface_sphere_rational({}, 0, alloc)
	_, major_err := surface_torus_rational({}, y, x, -1, 1, alloc)
	_, minor_err := surface_torus_rational({}, y, x, 2, 0, alloc)
	invalid := [?]Error{
		radius_err, ellipse_err, zero_err, parallel_err, axis_err,
		height_err, angle_err, sphere_err, major_err, minor_err,
	}
	for failure in invalid {
		testing.expect_value(t, failure, Error.Degenerate_Span)
	}
	ellipse, ee := curve_ellipse({}, x, y, 7, 3, alloc)
	defer curve_destroy(&ellipse)
	sphere, se := surface_sphere_rational({}, 3, alloc)
	defer surface_destroy(&sphere)
	torus, te := surface_torus_rational({}, y, x, 5, 2, alloc)
	defer surface_destroy(&torus)
	cylinder, ce := surface_cylinder_rational({}, y, x, 3, 4, alloc)
	defer surface_destroy(&cylinder)
	cone, ke := surface_cone_rational({}, y, x, 0.5, 4, alloc)
	defer surface_destroy(&cone)
	for result in ([?]Error{ee, se, te, ce, ke}) {
		testing.expect_value(t, result, Error.None)
	}
}
