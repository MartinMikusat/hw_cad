// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, f5aa90d)
// Sources: source/SMLib/src/SmFilletCorner.cpp and source/SMLib/src/SmNurbsSrf.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import la "core:math/linalg"
import "core:testing"

@(private = "file")
construction_point :: proc(t: ^testing.T, s: ^Surface, u, v: f64) -> [3]f64 {
	sample, err := surface_eval_sample(s, u, v)
	testing.expect_value(t, err, Basis_Error.None)
	return sample.pos
}

@(test)
test_surface_extrude_quarter_circle :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 0, 1, 1, 1}
	pts := [?][3]f64{{5, 0, 0}, {5, 5, 0}, {0, 5, 0}}
	weights := [?]f64{1, math.sqrt(0.5), 1}
	c := Curve{degree = 2, knots = knots[:], ctrl = pts[:], weights = weights[:]}
	s, err := surface_extrude(&c, {0, 0, 3}, 10)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	for i in 0 ..= 32 {
		for j in 0 ..= 12 {
			v := f64(j) / 12
			p := construction_point(t, &s, f64(i) / 32, v)
			testing.expect(t, abs(math.sqrt(p[0]*p[0] + p[1]*p[1]) - 5) < 1e-12)
			testing.expect(t, abs(p[2] - 10*v) < 1e-12)
		}
	}
	no_dir, dir_err := surface_extrude(&c, {}, 10)
	defer surface_destroy(&no_dir)
	testing.expect_value(t, dir_err, Basis_Error.Degenerate_Span)
	no_depth, depth_err := surface_extrude(&c, {0, 0, 1}, 0)
	defer surface_destroy(&no_depth)
	testing.expect_value(t, depth_err, Basis_Error.Degenerate_Span)
}

@(test)
test_surface_ruled_skew_lines :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 1, 1}
	a := [?][3]f64{{0, 0, 0}, {4, 0, 0}}
	b := [?][3]f64{{1, 1, 3}, {1, 7, 5}}
	c0 := Curve{degree = 1, knots = knots[:], ctrl = a[:]}
	c1 := Curve{degree = 1, knots = knots[:], ctrl = b[:]}
	s, err := surface_ruled(&c0, &c1)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	mid := (a[0] + a[1] + b[0] + b[1]) * 0.25
	testing.expect(t, la.length(construction_point(t, &s, 0.5, 0.5) - mid) < 1e-12)

	x, ex := curve_insert_knot(&c0, 0.25)
	defer curve_destroy(&x)
	y, ey := curve_insert_knot(&c1, 0.75)
	defer curve_destroy(&y)
	testing.expect_value(t, ex, Basis_Error.None)
	testing.expect_value(t, ey, Basis_Error.None)
	refined, refine_err := surface_ruled(&x, &y)
	defer surface_destroy(&refined)
	testing.expect_value(t, refine_err, Basis_Error.None)
	if refine_err != .None {
		return
	}
	testing.expect_value(t, refined.nu, 4)
	for i in 0 ..= 16 {
		u := f64(i) / 16
		p := construction_point(t, &s, u, 0.35)
		q := construction_point(t, &refined, u, 0.35)
		testing.expect(t, la.length(p - q) < 1e-12)
	}
}

@(test)
test_surface_revolve_cylinder :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 1, 1}
	pts := [?][3]f64{{8, 0, 0}, {8, 0, 12}}
	line := Curve{degree = 1, knots = knots[:], ctrl = pts[:]}
	s, err := surface_revolve(&line, {}, {0, 0, 2}, 2 * math.PI)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	testing.expect_value(t, s.deg_u, 2)
	testing.expect_value(t, s.nu, 9)
	for i in 0 ..= 64 {
		for j in 0 ..= 16 {
			v := f64(j) / 16
			p := construction_point(t, &s, f64(i) / 64, v)
			testing.expect(t, abs(math.sqrt(p[0]*p[0] + p[1]*p[1]) - 8) < 1e-12)
			testing.expect(t, abs(p[2] - 12*v) < 1e-12)
		}
	}
	cw, cw_err := surface_revolve(&line, {2, 0, 0}, {0, 0, 1}, -math.PI / 2)
	defer surface_destroy(&cw)
	testing.expect_value(t, cw_err, Basis_Error.None)
	if cw_err == .None {
		end := construction_point(t, &cw, 1, 0.5)
		testing.expect(t, la.length(end - [3]f64{2, -6, 6}) < 1e-12)
	}
	for angle in ([2]f64{0, 3 * math.PI}) {
		bad, bad_err := surface_revolve(&line, {}, {0, 0, 1}, angle)
		defer surface_destroy(&bad)
		testing.expect_value(t, bad_err, Basis_Error.Degenerate_Span)
	}
}

@(test)
test_surface_revolve_sphere :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 0, 0.5, 0.5, 1, 1, 1}
	pts := [?][3]f64{{0, 0, -6}, {6, 0, -6}, {6, 0, 0}, {6, 0, 6}, {0, 0, 6}}
	w := math.sqrt(0.5)
	weights := [?]f64{1, w, 1, w, 1}
	arc := Curve{degree = 2, knots = knots[:], ctrl = pts[:], weights = weights[:]}
	s, err := surface_revolve(&arc, {}, {0, 0, 1}, 2 * math.PI)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	for i in 0 ..= 64 {
		for j in 0 ..= 32 {
			p := construction_point(t, &s, f64(i) / 64, f64(j) / 32)
			testing.expect(t, abs(la.length(p) - 6) < 1e-12)
		}
	}
}

@(test)
test_surface_coons_bilinear_dome :: proc(t: ^testing.T) {
	context.temp_allocator = context.allocator
	linear := [?]f64{0, 0, 1, 1}
	quad := [?]f64{0, 0, 0, 1, 1, 1}
	bottom := [?][3]f64{{0, 0, 0}, {2, 0, 4}, {4, 0, 0}}
	top := [?][3]f64{{0, 3, 0}, {2, 3, 4}, {4, 3, 0}}
	left := [?][3]f64{{0, 0, 0}, {0, 1.5, 2}, {0, 3, 0}}
	right := [?][3]f64{{4, 0, 0}, {4, 3, 0}}
	weights := [?]f64{1, 0.75, 1}
	u0 := Curve{degree = 2, knots = quad[:], ctrl = bottom[:]}
	u1 := Curve{degree = 2, knots = quad[:], ctrl = top[:]}
	v0 := Curve{degree = 2, knots = quad[:], ctrl = left[:], weights = weights[:]}
	v1 := Curve{degree = 1, knots = linear[:], ctrl = right[:]}
	s, err := surface_coons_bilinear(&u0, &u1, &v0, &v1)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	for i in 0 ..= 37 {
		x := f64(i) / 37
		params := [4][2]f64{{x, 0}, {x, 1}, {0, x}, {1, x}}
		for edge, k in ([4]^Curve{&u0, &u1, &v0, &v1}) {
			p, eval_err := curve_eval(edge, x)
			testing.expect_value(t, eval_err, Basis_Error.None)
			q := construction_point(t, &s, params[k][0], params[k][1])
			testing.expect(t, la.length(p - q) < 1e-6)
		}
	}
	center := construction_point(t, &s, 0.5, 0.5)
	testing.expect(t, abs(center[2] - (2.0 + 3.0 / 7.0)) < 1e-12)
	right[1][2] = 0.001
	bad, bad_err := surface_coons_bilinear(&u0, &u1, &v0, &v1)
	defer surface_destroy(&bad)
	testing.expect_value(t, bad_err, Basis_Error.Invalid_Knots)
}

@(test)
test_surface_ruled_identical_non_unit_domain :: proc(t: ^testing.T) {
	knots := [?]f64{0.2, 0.2, 0.8, 0.8}
	a := [?][3]f64{{0, 0, 0}, {4, 0, 0}}
	b := [?][3]f64{{0, 2, 0}, {4, 2, 0}}
	c0 := Curve{degree = 1, knots = knots[:], ctrl = a[:]}
	c1 := Curve{degree = 1, knots = knots[:], ctrl = b[:]}
	s, err := surface_ruled(&c0, &c1)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	// Identical domains outside [0, 1] take the trivial fast path.
	for i in 0 ..= 8 {
		u := 0.2 + 0.6 * f64(i) / 8
		frac := (u - 0.2) / 0.6
		want := [3]f64{4 * frac, 1, 0}
		got := construction_point(t, &s, u, 0.5)
		testing.expect(t, la.length(got - want) < 1e-12)
	}
	// Differing domains still require normalisation and must be rejected.
	unit_knots := [?]f64{0, 0, 1, 1}
	d := Curve{degree = 1, knots = unit_knots[:], ctrl = b[:]}
	bad, bad_err := surface_ruled(&c0, &d)
	defer surface_destroy(&bad)
	testing.expect_value(t, bad_err, Basis_Error.Invalid_Knots)
}

@(test)
test_surface_ruled_reversed_second_curve :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 1, 1}
	a := [?][3]f64{{0, 0, 0}, {4, 0, 0}}
	b := [?][3]f64{{4, 2, 0}, {0, 2, 0}} // stored opposite to `a`
	c0 := Curve{degree = 1, knots = knots[:], ctrl = a[:]}
	c1 := Curve{degree = 1, knots = knots[:], ctrl = b[:]}
	s, err := surface_ruled(&c0, &c1)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	// No bow-tie: matching ends pair up with matching ends.
	testing.expect(t, la.length(construction_point(t, &s, 0, 0)) < 1e-12)
	testing.expect(t, la.length(construction_point(t, &s, 0, 1) - [3]f64{0, 2, 0}) < 1e-12)
	testing.expect(t, la.length(construction_point(t, &s, 1, 0) - [3]f64{4, 0, 0}) < 1e-12)
	testing.expect(t, la.length(construction_point(t, &s, 0.5, 0.5) - [3]f64{2, 1, 0}) < 1e-12)
	// The borrowed curve is never mutated.
	testing.expect(t, la.length(b[0] - [3]f64{4, 2, 0}) == 0)

	// Same through the refinement path, where an interior knot forces matching.
	mid_knots := [?]f64{0, 0, 0.5, 1, 1}
	reversed_mid := [?][3]f64{{4, 2, 0}, {2, 2, 0}, {0, 2, 0}}
	cm := Curve{degree = 1, knots = mid_knots[:], ctrl = reversed_mid[:]}
	r, r_err := surface_ruled(&c0, &cm)
	defer surface_destroy(&r)
	testing.expect_value(t, r_err, Basis_Error.None)
	if r_err != .None {
		return
	}
	testing.expect(t, la.length(construction_point(t, &r, 0, 1) - [3]f64{0, 2, 0}) < 1e-12)
	testing.expect(t, la.length(construction_point(t, &r, 1, 0) - [3]f64{4, 0, 0}) < 1e-12)
}

@(test)
test_surface_coons_non_finite_and_corner_validation :: proc(t: ^testing.T) {
	linear := [?]f64{0, 0, 1, 1}
	quad := [?]f64{0, 0, 0, 1, 1, 1}
	bottom := [?][3]f64{{0, 0, 0}, {2, 0, 0}, {4, 0, 0}}
	top := [?][3]f64{{0, 3, 0}, {2, 3, 0}, {4, 3, 0}}
	left := [?][3]f64{{0, 0, 0}, {0, 1.5, 0}, {0, 3, 0}}
	right := [?][3]f64{{4, 0, 0}, {4, 3, 0}}
	u0 := Curve{degree = 2, knots = quad[:], ctrl = bottom[:]}
	u1 := Curve{degree = 2, knots = quad[:], ctrl = top[:]}
	v0 := Curve{degree = 2, knots = quad[:], ctrl = left[:]}
	v1 := Curve{degree = 1, knots = linear[:], ctrl = right[:]}

	// A properly closed loop still constructs.
	ok, ok_err := surface_coons_bilinear(&u0, &u1, &v0, &v1)
	defer surface_destroy(&ok)
	testing.expect_value(t, ok_err, Basis_Error.None)

	// Non-finite control points are rejected instead of leaking into the net.
	scale := f64(len(quad))
	unbounded := math.exp(scale * 1000) // +Inf
	undefined := unbounded - unbounded // NaN
	inf_top := [?][3]f64{{0, 3, 0}, {2, unbounded, 0}, {4, 3, 0}}
	inf_u1 := Curve{degree = 2, knots = quad[:], ctrl = inf_top[:]}
	_, inf_err := surface_coons_bilinear(&u0, &inf_u1, &v0, &v1)
	testing.expect_value(t, inf_err, Basis_Error.Degenerate_Span)

	nan_left := [?][3]f64{{0, 0, 0}, {0, undefined, 0}, {0, 3, 0}}
	nan_v0 := Curve{degree = 2, knots = quad[:], ctrl = nan_left[:]}
	_, nan_err := surface_coons_bilinear(&u0, &u1, &nan_v0, &v1)
	testing.expect_value(t, nan_err, Basis_Error.Degenerate_Span)

	// Weights must stay finite and strictly positive.
	negative_weights := [?]f64{1, -0.5, 1}
	negative_v0 := Curve{degree = 2, knots = quad[:], ctrl = left[:], weights = negative_weights[:]}
	_, neg_err := surface_coons_bilinear(&u0, &u1, &negative_v0, &v1)
	testing.expect_value(t, neg_err, Basis_Error.Degenerate_Span)

	zero_weights := [?]f64{1, 0, 1}
	zero_v0 := Curve{degree = 2, knots = quad[:], ctrl = left[:], weights = zero_weights[:]}
	_, zero_err := surface_coons_bilinear(&u0, &u1, &zero_v0, &v1)
	testing.expect_value(t, zero_err, Basis_Error.Degenerate_Span)

	// The other surface builders reject the same garbage geometry.
	_, ex_err := surface_extrude(&inf_u1, {0, 0, 1}, 5)
	testing.expect_value(t, ex_err, Basis_Error.Degenerate_Span)
	_, ru_err := surface_ruled(&u0, &inf_u1)
	testing.expect_value(t, ru_err, Basis_Error.Degenerate_Span)
	_, rv_err := surface_revolve(&nan_v0, {}, {0, 0, 1}, math.PI)
	testing.expect_value(t, rv_err, Basis_Error.Degenerate_Span)

	// Corner mismatch beyond the extent-scaled tolerance is still an error.
	open_right := [?][3]f64{{4, 0, 0}, {4, 3, 0.01}}
	open_v1 := Curve{degree = 1, knots = linear[:], ctrl = open_right[:]}
	_, open_err := surface_coons_bilinear(&u0, &u1, &v0, &open_v1)
	testing.expect_value(t, open_err, Basis_Error.Invalid_Knots)
}

@(test)
test_surface_revolve_full_circle_tolerance :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 1, 1}
	pts := [?][3]f64{{6, 0, 0}, {6, 0, 9}}
	line := Curve{degree = 1, knots = knots[:], ctrl = pts[:]}
	// A sweep a hair short of a full turn is still a full circle.
	full, err := surface_revolve(&line, {}, {0, 0, 1}, 2 * math.PI - 1e-13)
	defer surface_destroy(&full)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	testing.expect_value(t, full.nu, 9)
	for j in 0 ..= 16 {
		v := f64(j) / 16
		start := construction_point(t, &full, 0, v)
		end := construction_point(t, &full, 1, v)
		testing.expect(t, la.length(end - start) < 1e-12)
	}
	// Arc counting tolerates a hair above a quarter turn: one arc, not two.
	quarter, quarter_err := surface_revolve(&line, {}, {0, 0, 1}, math.PI / 2 + 1e-13)
	defer surface_destroy(&quarter)
	testing.expect_value(t, quarter_err, Basis_Error.None)
	if quarter_err == .None {
		testing.expect_value(t, quarter.nu, 3)
	}
}
