package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Role: Closed-form accuracy and leak parity for A10.1 skinning (skin.odin) and
// the A10.3 Gordon bidirectional network (gordon.odin).
// Wiring: Every expectation below is analytic, so no external oracle is needed:
// a conical loft must stay on the cone and a bilinear-parabola network must
// reproduce z(u, v) = u^2 - v^2 exactly.

// Rational quarter circle of radius `radius` at height `z`: the classic
// (1, sqrt(1/2), 1) weight pattern keeps the arc exact at degree 2. Reusing the
// same weight vector for every section is what lets the loft stay rational and
// interpolate in homogeneous space without a weight rescale.
@(private = "file")
sgp_circle_section :: proc(ctrl: ^[3][3]f64, radius, z: f64) {
	ctrl[0] = {radius, 0, z}
	ctrl[1] = {radius, radius, z}
	ctrl[2] = {0, radius, z}
}

// Section control nets for the r = 6 - 0.4 z cone: (z, R) = (0, 6), (5, 4), (10, 2).
@(private = "file")
sgp_cone_sections :: proc(points: ^[3][3][3]f64, rows: ^[3]Curve, knots, weights: []f64) {
	heights := [?]f64{0, 5, 10}
	radii := [?]f64{6, 4, 2}
	for z, j in heights {
		sgp_circle_section(&points[j], radii[j], z)
		rows[j] = {
			degree  = 2,
			knots   = knots,
			ctrl    = points[j][:],
			weights = weights,
		}
	}
}

// z(u, v) = u^2 - v^2 on [0, 1]^2 sampled into 3 U-curves (rows, at v_params)
// and 3 V-curves (columns, at u_params). A quadratic Bezier with control values
// (0, 1/4, 1) is exactly t^2, so every network curve is exact, not fitted.
@(private = "file")
sgp_saddle_grid :: proc(
	g: ^Gordon_Grid,
	rows: ^[3]Curve,
	cols: ^[3]Curve,
	row_ctrl: ^[3][3][3]f64,
	col_ctrl: ^[3][3][3]f64,
	knots: []f64,
	u_params, v_params: []f64,
) {
	for v, j in v_params {
		// Quadratic Bezier with control values (0, 0, 1) equals t^2 identically.
		row_ctrl[j] = {{0, v, -v * v}, {0.5, v, -v * v}, {1, v, 1 - v * v}}
		rows[j] = {degree = 2, knots = knots, ctrl = row_ctrl[j][:]}
	}
	for u, i in u_params {
		col_ctrl[i] = {{u, 0, u * u}, {u, 0.5, u * u}, {u, 1, u * u - 1}}
		cols[i] = {degree = 2, knots = knots, ctrl = col_ctrl[i][:]}
	}
	g^ = Gordon_Grid {
		u_curves = rows[:],
		v_curves = cols[:],
		u_params = u_params,
		v_params = v_params,
		tol      = 0,
	}
}

@(private = "file")
sgp_planar_radius :: proc(p: [3]f64) -> f64 {
	return math.sqrt(p[0] * p[0] + p[1] * p[1])
}

// Three exact rational circles lofted into a cone. Because all sections share
// one weight vector and their radii are linear in z, the v-interpolant of the
// homogeneous net reduces to w_i * (R(v) * c_i, Z(v), 1) with partition of unity
// on the interpolation basis; the u-direction is the exact quarter arc, whose
// evaluated points are unit length. Hence every surface point satisfies
// sqrt(x^2 + y^2) == 6 - 0.4 * z with no tolerance slack beyond round-off.
@(test)
test_sgp_skin_conical_loft :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 0, 1, 1, 1}
	weights := [?]f64{1, math.sqrt(0.5), 1}
	points: [3][3][3]f64
	rows: [3]Curve
	sgp_cone_sections(&points, &rows, knots[:], weights[:])

	s, err := surface_skin_curves(rows[:], 2)
	defer surface_destroy(&s)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}
	testing.expect_value(t, s.deg_u, 2)
	testing.expect_value(t, s.deg_v, 2)
	testing.expect_value(t, len(s.weights), s.nu * s.nv)

	for i in 0 ..= 4 {
		u := f64(i) / 4
		for j in 0 ..= 4 {
			v := f64(j) / 4
			sample, se := surface_eval_sample(&s, u, v)
			testing.expect_value(t, se, Error.None)
			if se != .None {
				return
			}
			// Apex-up cone through (z, R) = (0, 6) and (10, 2): R = 6 - 0.4 z.
			got := sgp_planar_radius(sample.pos)
			want := 6 - 0.4 * sample.pos[2]
			testing.expectf(
				t,
				abs(got - want) < 1e-6,
				"conical loft left the cone at (u=%v, v=%v): sqrt(x^2+y^2)=%v want %v",
				u,
				v,
				got,
				want,
			)
		}
	}
}

// A Gordon network whose curves are exact samplings of a separable quadratic.
// Both skins and the tensor product reduce to the same Bezier in each axis, so
// the A10.3 blend S = S_u + S_v - T reproduces z(u, v) pointwise.
@(test)
test_sgp_gordon_quadratic_saddle :: proc(t: ^testing.T) {
	knots := [?]f64{0, 0, 0, 1, 1, 1}
	u_params := [?]f64{0, 0.5, 1}
	v_params := [?]f64{0, 0.4, 1}
	rows: [3]Curve
	cols: [3]Curve
	row_ctrl: [3][3][3]f64
	col_ctrl: [3][3][3]f64
	g: Gordon_Grid
	sgp_saddle_grid(&g, &rows, &cols, &row_ctrl, &col_ctrl, knots[:], u_params[:], v_params[:])

	// The network must close at every intersection (rows and columns agree).
	testing.expect_value(t, gordon_check_compatibility(&g), Error.None)
	gs, err := gordon_build(&g, 2, 2)
	defer gordon_destroy(&gs)
	testing.expect_value(t, err, Error.None)
	if err != .None {
		return
	}

	for i in 0 ..= 6 {
		u := f64(i) / 6
		for j in 0 ..= 6 {
			v := f64(j) / 6
			got, se := gordon_eval(&gs, u, v)
			testing.expect_value(t, se, Error.None)
			if se != .None {
				return
			}
			want := u * u - v * v
			testing.expectf(
				t,
				abs(got[2] - want) < 1e-6,
				"Gordon saddle z off at (u=%v, v=%v): got %v want %v",
				u,
				v,
				got[2],
				want,
			)
		}
	}
}

// Both builders allocate on the caller's allocator only. Route the scratch
// arena at the tracker too so any stray temp allocation is attributed and the
// leak surface is complete.
@(test)
test_sgp_skin_gordon_no_leaks :: proc(t: ^testing.T) {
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

	knots := [?]f64{0, 0, 0, 1, 1, 1}
	weights := [?]f64{1, math.sqrt(0.5), 1}
	points: [3][3][3]f64
	rows: [3]Curve
	sgp_cone_sections(&points, &rows, knots[:], weights[:])

	skin, skin_err := surface_skin_curves(rows[:], 2, alloc)
	defer surface_destroy(&skin)
	testing.expect_value(t, skin_err, Error.None)
	if skin_err == .None {
		sample, eval_err := surface_eval_sample(&skin, 0.5, 0.5)
		testing.expect_value(t, eval_err, Error.None)
		testing.expect(t, abs(sgp_planar_radius(sample.pos) - (6 - 0.4 * sample.pos[2])) < 1e-6)
	}

	u_params := [?]f64{0, 0.5, 1}
	v_params := [?]f64{0, 0.4, 1}
	g_rows: [3]Curve
	g_cols: [3]Curve
	row_ctrl: [3][3][3]f64
	col_ctrl: [3][3][3]f64
	g: Gordon_Grid
	sgp_saddle_grid(&g, &g_rows, &g_cols, &row_ctrl, &col_ctrl, knots[:], u_params[:], v_params[:])

	gs, gordon_err := gordon_build(&g, 2, 2, alloc)
	defer gordon_destroy(&gs)
	testing.expect_value(t, gordon_err, Error.None)
	if gordon_err == .None {
		got, eval_err := gordon_eval(&gs, 0.5, 0.5)
		testing.expect_value(t, eval_err, Error.None)
		testing.expect(t, abs(got[2]) < 1e-6)
	}

	// A rejected build must free its partial network: nothing may survive the
	// failed attempt on the tracked allocator.
	bad_rows := g_rows
	bad_rows[1].ctrl = bad_rows[0].ctrl
	bad := Gordon_Grid {
		u_curves = bad_rows[:],
		v_curves = g_cols[:],
		u_params = u_params[:],
		v_params = v_params[:],
		tol      = 0,
	}
	_, bad_err := gordon_build(&bad, 2, 2, alloc)
	testing.expect(t, bad_err != .None)
}
