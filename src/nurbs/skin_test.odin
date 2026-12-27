package nurbs

import "core:math"
import la "core:math/linalg"
import "core:mem"
import "core:testing"

@(test)
test_skin_two_lines_is_ruled_plane :: proc(t: ^testing.T) {
	u := [?]f64{0, 0, 1, 1}
	a := [?][3]f64{{0, 0, 2}, {4, 0, 2}}
	b := [?][3]f64{{0, 6, 2}, {4, 6, 2}}
	rows := [?]Curve{
		{degree = 1, knots = u[:], ctrl = a[:]},
		{degree = 1, knots = u[:], ctrl = b[:]},
	}
	s, err := surface_skin_curves(rows[:], 1)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	testing.expect_value(t, s.deg_v, 1)
	testing.expect_value(t, len(s.weights), 0)
	for i in 1 ..= 3 {
		for j in 1 ..= 3 {
			x, y := f64(i)/4, f64(j)/4
			sample, e := surface_eval_sample(&s, x, y)
			testing.expect_value(t, e, Error.None)
			want := [3]f64{4*x, 6*y, 2}
			testing.expect(t, la.length(sample.pos - want) < 1e-11)
		}
	}
}

@(test)
test_skin_three_arcs_quadratic_v :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 0, 1, 1, 1}
	weights := [?]f64{1, math.sqrt(0.5), 1}
	rows: [3]Curve
	points: [3][3][3]f64
	heights := [?]f64{0, 1, 4}
	for z, j in heights {
		points[j] = {{2, 0, z}, {2, 2, z}, {0, 2, z}}
		rows[j] = {degree = 2, knots = knots[:], ctrl = points[j][:], weights = weights[:]}
	}
	s, err := surface_skin_curves(rows[:], 2)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	testing.expect_value(t, s.deg_v, 2)
	for i in 0 ..= 16 {
		u := f64(i)/16
		for &row, j in rows {
			want, ce := curve_eval(&row, u)
			sample, se := surface_eval_sample(&s, u, heights[j]/4)
			testing.expect_value(t, ce, Error.None)
			testing.expect_value(t, se, Error.None)
			testing.expect(t, la.length(sample.pos - want) < 1e-9)
		}
		base, be := curve_eval(&rows[0], u)
		testing.expect_value(t, be, Error.None)
		for v in ([?]f64{0.125, 0.5, 0.875}) {
			sample, se := surface_eval_sample(&s, u, v)
			testing.expect_value(t, se, Error.None)
			want := base + [3]f64{0, 0, 4*v}
			testing.expect(t, la.length(sample.pos - want) < 1e-9)
			testing.expect(t, la.length(sample.dv - [3]f64{0, 0, 4}) < 1e-9)
		}
	}
}

@(test)
test_skin_different_knots_harmonized :: proc(t: ^testing.T) {
	ka := [?]f64{0, 0, 0.3, 1, 1}
	kb := [?]f64{0, 0, 0, 0.7, 1, 1, 1}
	a := [?][3]f64{{0, 0, 0}, {1, 2, 0}, {3, 0, 0}}
	b := [?][3]f64{{0, 0, 2}, {1, 3, 2}, {2, 1, 2}, {3, 0, 2}}
	w := [?]f64{1, 0.75, 1}
	rows := [?]Curve{
		{degree = 1, knots = ka[:], ctrl = a[:], weights = w[:]},
		{degree = 2, knots = kb[:], ctrl = b[:]},
	}
	s, err := surface_skin_curves(rows[:], 3)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	testing.expect_value(t, s.deg_u, 2)
	testing.expect_value(t, s.deg_v, 1)
	testing.expect_value(t, s.nu, 6)
	for &row, j in rows {
		for i in 0 ..= 20 {
			u := f64(i)/20
			want, ce := curve_eval(&row, u)
			sample, se := surface_eval_sample(&s, u, f64(j))
			testing.expect_value(t, ce, Error.None)
			testing.expect_value(t, se, Error.None)
			testing.expect(t, la.length(sample.pos - want) < 1e-9)
		}
	}
}

@(test)
test_skin_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	knots := [?]f64{0, 0, 1, 1}
	a := [?][3]f64{{0, 0, 0}, {1, 0, 0}}
	b := [?][3]f64{{0, 1, 0}, {1, 1, 0}}
	rows := [?]Curve{
		{degree = 1, knots = knots[:], ctrl = a[:]},
		{degree = 1, knots = knots[:], ctrl = b[:]},
	}
	for n in 0 ..< 2 {
		_, short_err := surface_skin_curves(rows[:n], 1, alloc)
		testing.expect_value(t, short_err, Error.Invalid_Knots)
	}
	_, degree_err := surface_skin_curves(rows[:], 0, alloc)
	testing.expect_value(t, degree_err, Error.Invalid_Degree)
	rows[1].knots = knots[:3]
	_, knot_err := surface_skin_curves(rows[:], 1, alloc)
	testing.expect_value(t, knot_err, Error.Invalid_Knots)
	rows[1].knots = knots[:]
	repeated := [?]Curve{rows[0], rows[0], rows[1]}
	_, span_err := surface_skin_curves(repeated[:], 2, alloc)
	testing.expect_value(t, span_err, Error.Degenerate_Span)
	refined, insert_err := curve_insert_knot(&rows[1], 0.5, 1, alloc)
	defer curve_destroy(&refined)
	testing.expect_value(t, insert_err, Error.None)
	rows[1] = refined
	s, err := surface_skin_curves(rows[:], 1, alloc)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Error.None)
}
