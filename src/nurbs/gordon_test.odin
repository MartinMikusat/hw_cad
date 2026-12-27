package nurbs

import la "core:math/linalg"
import "core:mem"
import "core:testing"

@(private = "file")
Gordon_Saddle :: struct {
	knots: [6]f64,
	us, vs: [3]f64,
	rows, cols: [3]Curve,
	a, b: [3][3][3]f64,
}

@(private = "file")
gordon_saddle :: proc(f: ^Gordon_Saddle) -> Gordon_Grid {
	f.knots = {0, 0, 0, 1, 1, 1}
	f.us = {0, 0.3, 1}
	f.vs = {0, 0.65, 1}
	for y, j in f.vs {
		f.a[j] = {{0, y, -y*y}, {0.5, y, -y*y}, {1, y, 1 - y*y}}
		f.rows[j] = {degree = 2, knots = f.knots[:], ctrl = f.a[j][:]}
	}
	for x, i in f.us {
		f.b[i] = {{x, 0, x*x}, {x, 0.5, x*x}, {x, 1, x*x - 1}}
		f.cols[i] = {degree = 2, knots = f.knots[:], ctrl = f.b[i][:]}
	}
	return {u_curves = f.rows[:], v_curves = f.cols[:], u_params = f.us[:], v_params = f.vs[:]}
}

@(test)
test_gordon_saddle_network_exact :: proc(t: ^testing.T) {
	f: Gordon_Saddle
	g := gordon_saddle(&f)
	gs, err := gordon_build(&g, 2, 2)
	defer gordon_destroy(&gs)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	for k in 0 ..= 20 {
		u := f64(k)/20
		for &row, j in g.u_curves {
			want, ce := curve_eval(&row, u)
			got, se := gordon_eval(&gs, u, g.v_params[j])
			testing.expect_value(t, ce, Error.None)
			testing.expect_value(t, se, Error.None)
			testing.expect(t, la.length(got - want) < 1e-8)
		}
		for &col, i in g.v_curves {
			want, ce := curve_eval(&col, u)
			got, se := gordon_eval(&gs, g.u_params[i], u)
			testing.expect_value(t, ce, Error.None)
			testing.expect_value(t, se, Error.None)
			testing.expect(t, la.length(got - want) < 1e-8)
		}
		for l in 1 ..< 20 {
			v := f64(l)/20
			got, se := gordon_eval(&gs, u, v)
			testing.expect_value(t, se, Error.None)
			want := [3]f64{u, v, u*u - v*v}
			testing.expect(t, la.length(got - want) < 1e-8)
		}
	}
}

@(test)
test_gordon_compatibility_rejects_gap :: proc(t: ^testing.T) {
	f: Gordon_Saddle
	g := gordon_saddle(&f)
	testing.expect_value(t, gordon_check_compatibility(&g), Error.None)
	for &point in g.v_curves[1].ctrl {
		point[2] += 0.5
	}
	testing.expect_value(t, gordon_check_compatibility(&g), Error.Invalid_Knots)
}

@(test)
test_gordon_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	a := mem.tracking_allocator(&tracker)
	f: Gordon_Saddle
	g := gordon_saddle(&f)
	bad := g
	bad.u_params = f.us[:2]
	testing.expect_value(t, gordon_check_compatibility(&bad), Error.Invalid_Knots)
	bad.v_curves = f.cols[:1]
	bad.u_params = f.us[:1]
	testing.expect_value(t, gordon_check_compatibility(&bad), Error.Invalid_Knots)
	for value in ([?]f64{-0.1, 0, 1, 1.1}) {
		f.vs[1] = value
		testing.expect_value(t, gordon_check_compatibility(&g), Error.Invalid_Knots)
	}
	f.vs[1] = 0.65
	_, degree_err := gordon_build(&g, 0, 2, a)
	testing.expect_value(t, degree_err, Error.Invalid_Degree)

	// A zero control weight leaves the sampled denominator positive but
	// fails the second skin after the first skin has allocated its net.
	weights := [?]f64{1, 0, 1}
	f.cols[1].weights = weights[:]
	g.tol = 1
	_, skin_err := gordon_build(&g, 2, 2, a)
	testing.expect(t, skin_err != .None)
	testing.expect_value(t, len(tracker.allocation_map), 0)
	f.cols[1].weights = nil
	g.tol = 0
	gs, err := gordon_build(&g, 3, 3, a)
	testing.expect_value(t, err, Error.None)
	gordon_destroy(&gs)
	gordon_destroy(&gs)
}
