// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import la "core:math/linalg"
import "core:mem"
import "core:testing"

// Analytical parity suite for the tensor-product surface builders
// (src/nurbs/surfaces.odin) and the UV trim classifier (src/nurbs/trim.odin).
//
// Every geometric assertion below is a closed-form identity (boundary
// reproduction, linear-in-v interpolation, revolved radius invariants, exact
// inside/outside classification), never a self-comparison against another
// kernel path. Each outer @(test) inspects its Tracking_Allocator *after* the
// helper proc that owns every `defer` cleanup has returned, so a leaked net or
// a mismatched free is reported against the right case.
//
// The `stp_` prefix keeps these symbols distinct from the existing
// surfaces_test.odin / trim_test.odin / trim_parity_test.odin suites.

// Report leaked blocks and mismatched frees. Called from the outer @(test) once
// the helper bodies (and therefore all of their `defer`s) have run.
@(private = "file")
stp_expect_clean :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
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
}

@(private = "file")
stp_curve_point :: proc(t: ^testing.T, c: ^Curve, u: f64) -> [3]f64 {
	stp_p, stp_err := curve_eval(c, u)
	testing.expect_value(t, stp_err, Basis_Error.None)
	return stp_p
}

@(private = "file")
stp_surface_point :: proc(t: ^testing.T, s: ^Surface, u, v: f64) -> [3]f64 {
	stp_sample, stp_err := surface_eval_sample(s, u, v)
	testing.expect_value(t, stp_err, Basis_Error.None)
	return stp_sample.pos
}

// Distance assertion with the case name in the failure message, so a bad
// boundary or blend reports which identity broke.
@(private = "file")
stp_near :: proc(t: ^testing.T, got, want: [3]f64, tol: f64, what: string) {
	stp_d := la.length(got - want)
	testing.expectf(t, stp_d < tol, "%s: got %v want %v (dist %v)", what, got, want, stp_d)
}

@(private = "file")
stp_expect_class :: proc(
	t: ^testing.T,
	ts: ^Trimmed_Surface,
	uv: [2]f64,
	want: Trim_Class,
	what: string,
) {
	stp_got := trimmed_surface_classify(ts, uv)
	testing.expectf(t, stp_got == want, "%s: uv %v -> %v, want %v", what, uv, stp_got, want)
}

// ---------------------------------------------------------------------------
// 1a) Extrusion of a cubic profile: both v boundaries reproduce the profile and
// its exact translate, and every interior row is the exact linear blend.
// ---------------------------------------------------------------------------
@(private = "file")
stp_extrude_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	stp_knots := [8]f64{0, 0, 0, 0, 1, 1, 1, 1}
	stp_ctrl := [4][3]f64{{0, 0, 0}, {1, 3, 0.5}, {3, -2, 1.5}, {4, 0, 2}}
	stp_profile := Curve{degree = 3, knots = stp_knots[:], ctrl = stp_ctrl[:]}

	stp_dir := [3]f64{1, 2, 2} // |dir| = 3, so the unit shift is exact thirds.
	stp_dist := 5.0
	stp_shift := stp_dir * (stp_dist / la.length(stp_dir))

	stp_s, stp_err := surface_extrude(&stp_profile, stp_dir, stp_dist, alloc)
	defer surface_destroy(&stp_s)
	testing.expect_value(t, stp_err, Basis_Error.None)
	if stp_err != .None {
		return
	}
	// A plain extrusion is a 3x1 tensor-product patch: 4 x 2 net, no weights.
	testing.expect_value(t, stp_s.deg_u, 3)
	testing.expect_value(t, stp_s.deg_v, 1)
	testing.expect_value(t, stp_s.nu, 4)
	testing.expect_value(t, stp_s.nv, 2)
	testing.expect_value(t, len(stp_s.weights), 0)
	testing.expect_value(t, len(stp_s.ctrl), 8)

	for i in 0 ..= 16 {
		stp_u := f64(i) / 16
		stp_base := stp_curve_point(t, &stp_profile, stp_u)
		stp_near(
			t,
			stp_surface_point(t, &stp_s, stp_u, 0),
			stp_base,
			1e-11,
			"extrude v=0 boundary",
		)
		stp_near(
			t,
			stp_surface_point(t, &stp_s, stp_u, 1),
			stp_base + stp_shift,
			1e-11,
			"extrude v=1 boundary",
		)
		for j in 0 ..= 8 {
			stp_v := f64(j) / 8
			stp_near(
				t,
				stp_surface_point(t, &stp_s, stp_u, stp_v),
				stp_base + stp_v * stp_shift,
				1e-11,
				"extrude interior v-blend",
			)
		}
	}

	// The borrowed profile must survive construction untouched.
	for stp_pt, stp_i in stp_profile.ctrl {
		testing.expect(t, stp_pt == stp_ctrl[stp_i])
	}
	testing.expect_value(t, len(stp_profile.weights), 0)
}

// ---------------------------------------------------------------------------
// 1b) Ruled surface between two cubic/quartic-degree profiles with mismatched
// knot vectors: refinement promotes both to the union knot vector, and the
// result still rules exactly between the two original curves.
// ---------------------------------------------------------------------------
@(private = "file")
stp_ruled_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	stp_k0 := [6]f64{0, 0, 0, 1, 1, 1}
	stp_k1 := [7]f64{0, 0, 0, 0.5, 1, 1, 1}
	stp_a := [3][3]f64{{0, 0, 0}, {2, 1, 0}, {4, 0, 0}}
	stp_b := [4][3]f64{{0, 2, 3}, {1.5, 3.5, 3}, {3, 2.5, 3}, {4, 2, 3}}
	stp_c0 := Curve{degree = 2, knots = stp_k0[:], ctrl = stp_a[:]}
	stp_c1 := Curve{degree = 2, knots = stp_k1[:], ctrl = stp_b[:]}

	stp_s, stp_err := surface_ruled(&stp_c0, &stp_c1, alloc)
	defer surface_destroy(&stp_s)
	testing.expect_value(t, stp_err, Basis_Error.None)
	if stp_err != .None {
		return
	}
	// Union knot vector: the 0.5 breakpoint of c1 is inserted into c0's row.
	testing.expect_value(t, stp_s.deg_u, 2)
	testing.expect_value(t, stp_s.deg_v, 1)
	testing.expect_value(t, stp_s.nu, 4)
	testing.expect_value(t, stp_s.nv, 2)
	testing.expect(t, abs(stp_s.knots_u[3] - 0.5) <= 1e-15)
	testing.expect(t, stp_s.knots_u[2] == 0 && stp_s.knots_u[4] == 1)

	for i in 0 ..= 16 {
		stp_u := f64(i) / 16
		stp_p0 := stp_curve_point(t, &stp_c0, stp_u)
		stp_p1 := stp_curve_point(t, &stp_c1, stp_u)
		stp_near(t, stp_surface_point(t, &stp_s, stp_u, 0), stp_p0, 1e-11, "ruled v=0 boundary")
		stp_near(t, stp_surface_point(t, &stp_s, stp_u, 1), stp_p1, 1e-11, "ruled v=1 boundary")
		for j in 0 ..= 8 {
			stp_v := f64(j) / 8
			stp_near(
				t,
				stp_surface_point(t, &stp_s, stp_u, stp_v),
				(1 - stp_v) * stp_p0 + stp_v * stp_p1,
				1e-11,
				"ruled interior v-blend",
			)
		}
	}

	// u = 0 / u = 1 are the straight joints between the paired profile ends.
	stp_end_a0 := [3]f64{0, 0, 0}
	stp_end_b0 := [3]f64{0, 2, 3}
	stp_end_a1 := [3]f64{4, 0, 0}
	stp_end_b1 := [3]f64{4, 2, 3}
	for j in 0 ..= 8 {
		stp_v := f64(j) / 8
		stp_near(
			t,
			stp_surface_point(t, &stp_s, 0, stp_v),
			(1 - stp_v) * stp_end_a0 + stp_v * stp_end_b0,
			1e-11,
			"ruled u=0 boundary",
		)
		stp_near(
			t,
			stp_surface_point(t, &stp_s, 1, stp_v),
			(1 - stp_v) * stp_end_a1 + stp_v * stp_end_b1,
			1e-11,
			"ruled u=1 boundary",
		)
	}

	// Refinement must not have mutated either borrowed input curve.
	stp_expected_a1 := [3]f64{2, 1, 0}
	stp_expected_b1 := [3]f64{1.5, 3.5, 3}
	testing.expect(t, stp_c0.ctrl[1] == stp_expected_a1)
	testing.expect(t, stp_c1.ctrl[1] == stp_expected_b1)
	testing.expect_value(t, len(stp_c0.ctrl), 3)
	testing.expect_value(t, len(stp_c1.ctrl), 4)
	testing.expect(t, stp_c1.knots[3] == 0.5)
	testing.expect_value(t, len(stp_c0.weights) + len(stp_c1.weights), 0)
}

@(test)
test_surface_extrude_and_ruled_boundary_exact :: proc(t: ^testing.T) {
	stp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&stp_tracker, context.allocator)
	stp_alloc := mem.tracking_allocator(&stp_tracker)

	stp_extrude_body(t, stp_alloc)
	stp_ruled_body(t, stp_alloc)

	// Both helpers have returned, so every `defer surface_destroy` already ran.
	stp_expect_clean(t, &stp_tracker)
	mem.tracking_allocator_destroy(&stp_tracker)
}

// ---------------------------------------------------------------------------
// 2a) Rational full-turn revolve of a half-circle profile: the result is a
// torus, so (sqrt(x^2+y^2) - R)^2 + z^2 == r^2 on every sample, and the seam
// row reproduces the profile exactly.
// ---------------------------------------------------------------------------
@(private = "file")
stp_revolve_torus_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Two 90-degree rational quadratic arcs: C = (4,0,0), r = 1, in the xz plane.
	stp_knots := [8]f64{0, 0, 0, 0.5, 0.5, 1, 1, 1}
	stp_weights := [5]f64{1, math.sqrt(0.5), 1, math.sqrt(0.5), 1}
	stp_ctrl := [5][3]f64{{5, 0, 0}, {5, 0, 1}, {4, 0, 1}, {3, 0, 1}, {3, 0, 0}}
	stp_profile := Curve {
		degree  = 2,
		knots   = stp_knots[:],
		ctrl    = stp_ctrl[:],
		weights = stp_weights[:],
	}

	stp_s, stp_err := surface_revolve(&stp_profile, {}, {0, 0, 1}, 2 * math.PI, alloc)
	defer surface_destroy(&stp_s)
	testing.expect_value(t, stp_err, Basis_Error.None)
	if stp_err != .None {
		return
	}
	// Four quarter arcs plus the seam row; the profile axis is carried verbatim.
	testing.expect_value(t, stp_s.deg_u, 2)
	testing.expect_value(t, stp_s.nu, 9)
	testing.expect_value(t, stp_s.deg_v, 2)
	testing.expect_value(t, stp_s.nv, 5)
	testing.expect(t, stp_s.weights != nil)
	testing.expect_value(t, len(stp_s.weights), stp_s.nu * stp_s.nv)
	testing.expect(t, stp_s.knots_v[2] == 0 && stp_s.knots_v[5] == 1)

	for i in 0 ..= 48 {
		stp_u := f64(i) / 48
		for j in 0 ..= 8 {
			stp_v := f64(j) / 8
			stp_p := stp_surface_point(t, &stp_s, stp_u, stp_v)
			stp_radial := math.sqrt(stp_p[0] * stp_p[0] + stp_p[1] * stp_p[1])
			stp_dr := stp_radial - 4
			stp_residual := stp_dr * stp_dr + stp_p[2] * stp_p[2] - 1
			testing.expectf(
				t,
				abs(stp_residual) < 1e-10,
				"torus invariant at (%v,%v): p=%v residual=%v",
				stp_u,
				stp_v,
				stp_p,
				stp_residual,
			)
		}
	}

	// A full turn closes: the seam row equals the u = 0 row.
	for j in 0 ..= 8 {
		stp_v := f64(j) / 8
		stp_near(
			t,
			stp_surface_point(t, &stp_s, 1, stp_v),
			stp_surface_point(t, &stp_s, 0, stp_v),
			1e-11,
			"torus seam closure",
		)
	}
}

// ---------------------------------------------------------------------------
// 2b) Rational quarter revolve of a straight cone profile: the radius tracks
// the profile linearly, r == 0.6 * z, and the u = 1 row is the 90-degree image.
// ---------------------------------------------------------------------------
@(private = "file")
stp_revolve_cone_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	stp_knots := [4]f64{0, 0, 1, 1}
	stp_ctrl := [2][3]f64{{0, 0, 0}, {3, 0, 5}}
	stp_profile := Curve{degree = 1, knots = stp_knots[:], ctrl = stp_ctrl[:]}

	stp_s, stp_err := surface_revolve(&stp_profile, {}, {0, 0, 1}, math.PI / 2, alloc)
	defer surface_destroy(&stp_s)
	testing.expect_value(t, stp_err, Basis_Error.None)
	if stp_err != .None {
		return
	}
	testing.expect_value(t, stp_s.deg_u, 2)
	testing.expect_value(t, stp_s.nu, 3)

	for i in 0 ..= 16 {
		stp_u := f64(i) / 16
		for j in 0 ..= 8 {
			stp_v := f64(j) / 8
			stp_p := stp_surface_point(t, &stp_s, stp_u, stp_v)
			stp_radial := math.sqrt(stp_p[0] * stp_p[0] + stp_p[1] * stp_p[1])
			testing.expectf(
				t,
				abs(stp_radial - 0.6 * stp_p[2]) < 1e-10,
				"cone radius at (%v,%v): p=%v r=%v",
				stp_u,
				stp_v,
				stp_p,
				stp_radial,
			)
		}
	}

	// 90 degrees about +z sends (3t, 0, 5t) to (0, 3t, 5t).
	for j in 0 ..= 8 {
		stp_v := f64(j) / 8
		stp_want := [3]f64{0, 3 * stp_v, 5 * stp_v}
		stp_near(t, stp_surface_point(t, &stp_s, 1, stp_v), stp_want, 1e-11, "cone quarter-turn row")
	}
}

// ---------------------------------------------------------------------------
// 2c) Bilinear Coons patches from four matching boundary curves: every boundary
// is reproduced exactly, the interior is the bilinear interpolant of the
// corners, and the same holds when the boundary knots do not match (the exact
// Bernstein-product path instead of the Greville path).
// ---------------------------------------------------------------------------
@(private = "file")
stp_coons_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	stp_lin := [4]f64{0, 0, 1, 1}
	stp_p00 := [3]f64{0, 0, 0}
	stp_p10 := [3]f64{4, 0, 0}
	stp_p01 := [3]f64{0, 3, 1}
	stp_p11 := [3]f64{4, 3, 1}

	// Matching knots: both axes take the Greville (identity) path.
	stp_ub := [2][3]f64{stp_p00, stp_p10}
	stp_ut := [2][3]f64{stp_p01, stp_p11}
	stp_vl := [2][3]f64{stp_p00, stp_p01}
	stp_vr := [2][3]f64{stp_p10, stp_p11}
	stp_u0 := Curve{degree = 1, knots = stp_lin[:], ctrl = stp_ub[:]}
	stp_u1 := Curve{degree = 1, knots = stp_lin[:], ctrl = stp_ut[:]}
	stp_v0 := Curve{degree = 1, knots = stp_lin[:], ctrl = stp_vl[:]}
	stp_v1 := Curve{degree = 1, knots = stp_lin[:], ctrl = stp_vr[:]}

	stp_s, stp_err := surface_coons_bilinear(&stp_u0, &stp_u1, &stp_v0, &stp_v1, alloc)
	defer surface_destroy(&stp_s)
	testing.expect_value(t, stp_err, Basis_Error.None)
	if stp_err == .None {
		for i in 0 ..= 16 {
			stp_u := f64(i) / 16
			stp_near(
				t,
				stp_surface_point(t, &stp_s, stp_u, 0),
				stp_curve_point(t, &stp_u0, stp_u),
				1e-11,
				"coons v=0 boundary",
			)
			stp_near(
				t,
				stp_surface_point(t, &stp_s, stp_u, 1),
				stp_curve_point(t, &stp_u1, stp_u),
				1e-11,
				"coons v=1 boundary",
			)
			for j in 0 ..= 8 {
				stp_v := f64(j) / 8
				stp_want := (1 - stp_u) * (1 - stp_v) * stp_p00 +
					(1 - stp_u) * stp_v * stp_p01 +
					stp_u * (1 - stp_v) * stp_p10 +
					stp_u * stp_v * stp_p11
				stp_near(
					t,
					stp_surface_point(t, &stp_s, stp_u, stp_v),
					stp_want,
					1e-11,
					"coons bilinear interior",
				)
			}
		}
		for j in 0 ..= 8 {
			stp_v := f64(j) / 8
			stp_near(
				t,
				stp_surface_point(t, &stp_s, 0, stp_v),
				stp_curve_point(t, &stp_v0, stp_v),
				1e-11,
				"coons u=0 boundary",
			)
			stp_near(
				t,
				stp_surface_point(t, &stp_s, 1, stp_v),
				stp_curve_point(t, &stp_v1, stp_v),
				1e-11,
				"coons u=1 boundary",
			)
		}
	}

	// Mismatched knots on the right edge: same corners, exact product path.
	stp_kr := [5]f64{0, 0, 0.5, 1, 1}
	stp_mid := [3]f64{4.5, 1.5, 0.5}
	stp_mr := [3][3]f64{stp_p10, stp_mid, stp_p11}
	stp_v1m := Curve{degree = 1, knots = stp_kr[:], ctrl = stp_mr[:]}
	stp_m, stp_m_err := surface_coons_bilinear(&stp_u0, &stp_u1, &stp_v0, &stp_v1m, alloc)
	defer surface_destroy(&stp_m)
	testing.expect_value(t, stp_m_err, Basis_Error.None)
	if stp_m_err != .None {
		return
	}
	// The exact product raises both axes above degree one.
	testing.expect(t, stp_m.deg_u + stp_m.deg_v > 2)
	for i in 0 ..= 16 {
		stp_u := f64(i) / 16
		stp_near(
			t,
			stp_surface_point(t, &stp_m, stp_u, 0),
			stp_curve_point(t, &stp_u0, stp_u),
			1e-11,
			"coons mismatched v=0 boundary",
		)
		stp_near(
			t,
			stp_surface_point(t, &stp_m, stp_u, 1),
			stp_curve_point(t, &stp_u1, stp_u),
			1e-11,
			"coons mismatched v=1 boundary",
		)
	}
	for j in 0 ..= 16 {
		stp_v := f64(j) / 16
		stp_near(
			t,
			stp_surface_point(t, &stp_m, 0, stp_v),
			stp_curve_point(t, &stp_v0, stp_v),
			1e-11,
			"coons mismatched u=0 boundary",
		)
		stp_near(
			t,
			stp_surface_point(t, &stp_m, 1, stp_v),
			stp_curve_point(t, &stp_v1m, stp_v),
			1e-11,
			"coons mismatched u=1 boundary",
		)
	}
	// The piecewise-linear right edge is still reproduced exactly at its kink.
	stp_kink := stp_curve_point(t, &stp_v1m, 0.5)
	testing.expect(t, abs(stp_kink[0] - 4.5) <= 1e-12 && abs(stp_kink[1] - 1.5) <= 1e-12)
}

@(test)
test_surface_revolve_and_coons_exactness :: proc(t: ^testing.T) {
	stp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&stp_tracker, context.allocator)
	stp_alloc := mem.tracking_allocator(&stp_tracker)

	stp_revolve_torus_body(t, stp_alloc)
	stp_revolve_cone_body(t, stp_alloc)
	stp_coons_body(t, stp_alloc)

	stp_expect_clean(t, &stp_tracker)
	mem.tracking_allocator_destroy(&stp_tracker)
}

// ---------------------------------------------------------------------------
// 3) Nested trim topology: outer frame [0,4]^2, square hole [1,3]^2 and an
// island [1.5,2.5]^2 inside that hole. All four regions (outside, outer ring,
// hole moat, island) plus every loop boundary must classify exactly.
// ---------------------------------------------------------------------------
@(private = "file")
stp_trim_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	stp_loops := [3]Trim_Loop_2D {
		trim_loop_make({{0, 0}, {4, 0}, {4, 4}, {0, 4}}, false, alloc),
		trim_loop_make({{1, 1}, {1, 3}, {3, 3}, {3, 1}}, true, alloc),
		trim_loop_make({{1.5, 1.5}, {2.5, 1.5}, {2.5, 2.5}, {1.5, 2.5}}, false, alloc),
	}
	defer {
		for &stp_loop in stp_loops {
			trim_loop_destroy(&stp_loop, alloc)
		}
	}

	// Shoelace areas are exact for axis-aligned squares: +16, -4, +1.
	stp_areas := [3]f64{16, -4, 1}
	for &stp_loop, stp_i in stp_loops {
		testing.expectf(
			t,
			trim_loop_usable(&stp_loop),
			"loop %v must be usable",
			stp_i,
		)
		testing.expectf(
			t,
			abs(stp_loop.signed_area - stp_areas[stp_i]) <= 1e-12,
			"loop %v signed area %v, want %v",
			stp_i,
			stp_loop.signed_area,
			stp_areas[stp_i],
		)
		testing.expect(t, stp_loop.is_hole == (stp_i == 1))
	}
	// bbox bookkeeping of the outer frame.
	testing.expect(t, stp_loops[0].bmin == ([2]f64{0, 0}) && stp_loops[0].bmax == ([2]f64{4, 4}))
	// Extent-relative tolerance floor: max(tol, 4 * 1e-12).
	testing.expect(t, abs(trim_loop_tolerance(&stp_loops[0], 0) - 4 * TRIM_REL_TOL) <= 1e-18)

	stp_ku := [4]f64{0, 0, 4, 4}
	stp_kv := [4]f64{0, 0, 4, 4}
	stp_cp := [4][3]f64{{0, 0, 0}, {0, 4, 0}, {4, 0, 0}, {4, 4, 0}}
	stp_surf := Surface {
		deg_u   = 1,
		deg_v   = 1,
		nu      = 2,
		nv      = 2,
		knots_u = stp_ku[:],
		knots_v = stp_kv[:],
		ctrl    = stp_cp[:],
	}
	stp_ts := Trimmed_Surface {
		surf  = &stp_surf,
		loops = stp_loops[:],
		u_min = 0,
		u_max = 4,
		v_min = 0,
		v_max = 4,
		tol   = 1e-12,
	}

	stp_period, stp_holes := trimmed_surface_state(&stp_ts)
	testing.expect(t, stp_holes)
	testing.expect(t, stp_period[0] == 0 && stp_period[1] == 0)

	// Region 1: outside the outer frame.
	for stp_uv in ([6][2]f64{{5, 2}, {-1, 2}, {2, 5}, {2, -1}, {5, 5}, {-0.25, 4.25}}) {
		stp_expect_class(t, &stp_ts, stp_uv, .Outside, "outside frame")
	}
	// Region 2: outer ring between the frame and the hole.
	for stp_uv in ([6][2]f64{{0.5, 0.5}, {3.5, 0.5}, {2, 0.5}, {0.5, 3.5}, {3.5, 3.5}, {0.5, 2}}) {
		stp_expect_class(t, &stp_ts, stp_uv, .Inside, "outer ring")
	}
	// Region 3: the moat inside the hole but outside the island.
	for stp_uv in ([6][2]f64{{1.25, 2}, {2.75, 2}, {2, 1.25}, {2, 2.75}, {1.1, 2.9}, {2.9, 1.1}}) {
		stp_expect_class(t, &stp_ts, stp_uv, .Outside, "hole moat")
	}
	// Region 4: the island restores interior coverage.
	for stp_uv in ([5][2]f64{{2, 2}, {1.75, 2.25}, {2.25, 1.75}, {2, 2.25}, {1.6, 1.6}}) {
		stp_expect_class(t, &stp_ts, stp_uv, .Inside, "island")
	}

	// Boundaries of all three loops, corners included.
	for stp_uv in ([6][2]f64{{0, 2}, {2, 0}, {4, 2}, {2, 4}, {0, 0}, {4, 4}}) {
		stp_expect_class(t, &stp_ts, stp_uv, .On_Boundary, "outer boundary")
	}
	for stp_uv in ([6][2]f64{{1, 2}, {2, 1}, {3, 2}, {2, 3}, {1, 1}, {3, 3}}) {
		stp_expect_class(t, &stp_ts, stp_uv, .On_Boundary, "hole boundary")
	}
	for stp_uv in ([6][2]f64{{1.5, 2}, {2, 1.5}, {2.5, 2}, {2, 2.5}, {1.5, 1.5}, {2.5, 2.5}}) {
		stp_expect_class(t, &stp_ts, stp_uv, .On_Boundary, "island boundary")
	}

	// Per-loop classification ignores nesting: every loop encloses its own area.
	testing.expect(t, trim_loop_classify(&stp_loops[0], {2, 2}, 1e-12) == .Inside)
	testing.expect(t, trim_loop_classify(&stp_loops[1], {2, 2}, 1e-12) == .Inside)
	testing.expect(t, trim_loop_classify(&stp_loops[2], {2, 2}, 1e-12) == .Inside)
	testing.expect(t, trim_loop_classify(&stp_loops[2], {1.2, 1.2}, 1e-12) == .Outside)

	// Cell acceptance follows the same coverage: island cells kept, moat dropped.
	stp_lo := [2]f64{1.8, 1.8}
	stp_hi := [2]f64{2.2, 2.2}
	testing.expect(t, trim_keep_cell(&stp_ts, stp_lo, stp_hi))
	stp_mo := [2]f64{1.05, 1.05}
	stp_mh := [2]f64{1.45, 1.45}
	testing.expect(t, !trim_keep_cell(&stp_ts, stp_mo, stp_mh))
	stp_ro := [2]f64{0.2, 0.2}
	stp_rh := [2]f64{0.6, 0.6}
	testing.expect(t, trim_keep_cell(&stp_ts, stp_ro, stp_rh))

	// A periodic flag widens the wrap period to the surface knot domain.
	stp_ts.u_periodic = true
	stp_period_wrapped := trimmed_surface_period(&stp_ts)
	testing.expect(t, abs(stp_period_wrapped[0] - 4) <= 1e-12)
	testing.expect(t, stp_period_wrapped[1] == 0)
}

@(test)
test_trim_nested_hole_and_island_classification :: proc(t: ^testing.T) {
	stp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&stp_tracker, context.allocator)
	stp_alloc := mem.tracking_allocator(&stp_tracker)

	stp_trim_body(t, stp_alloc)

	// The loop helper body returned, so all three `trim_loop_destroy` calls ran.
	stp_expect_clean(t, &stp_tracker)
	mem.tracking_allocator_destroy(&stp_tracker)
}

// ---------------------------------------------------------------------------
// 4) Invalid-input guards: open Coons loops, zero-length sweep vectors, and
// degenerate trim loops must return typed errors and allocate nothing.
// ---------------------------------------------------------------------------
@(private = "file")
stp_guards_body :: proc(t: ^testing.T, alloc: mem.Allocator) {
	stp_lin := [4]f64{0, 0, 1, 1}
	stp_quad := [6]f64{0, 0, 0, 1, 1, 1}
	stp_bottom := [3][3]f64{{0, 0, 0}, {2, 0, 0}, {4, 0, 0}}
	stp_top := [3][3]f64{{0, 3, 0}, {2, 3, 0}, {4, 3, 0}}
	stp_left := [3][3]f64{{0, 0, 0}, {0, 1.5, 0}, {0, 3, 0}}
	stp_right := [2][3]f64{{4, 0, 0}, {4, 3, 0}}
	stp_u0 := Curve{degree = 2, knots = stp_quad[:], ctrl = stp_bottom[:]}
	stp_u1 := Curve{degree = 2, knots = stp_quad[:], ctrl = stp_top[:]}
	stp_v0 := Curve{degree = 2, knots = stp_quad[:], ctrl = stp_left[:]}
	stp_v1 := Curve{degree = 1, knots = stp_lin[:], ctrl = stp_right[:]}

	stp_inf := math.exp(1e4) // +Inf without a compile-time division by zero
	stp_nan := stp_inf - stp_inf

	// 4a) A closed quad still builds, so the next case fails for the right
	// reason: the right edge misses the top-right corner by 0.5 (>> corner tol).
	stp_good, stp_good_err := surface_coons_bilinear(&stp_u0, &stp_u1, &stp_v0, &stp_v1, alloc)
	defer surface_destroy(&stp_good)
	testing.expect_value(t, stp_good_err, Basis_Error.None)

	stp_open := [2][3]f64{{4, 0, 0}, {4, 3, 0.5}}
	stp_open_v1 := Curve{degree = 1, knots = stp_lin[:], ctrl = stp_open[:]}
	stp_bad, stp_bad_err := surface_coons_bilinear(&stp_u0, &stp_u1, &stp_v0, &stp_open_v1, alloc)
	defer surface_destroy(&stp_bad)
	testing.expect_value(t, stp_bad_err, Basis_Error.Invalid_Knots)
	testing.expect_value(t, len(stp_bad.ctrl), 0)
	testing.expect(t, stp_bad.knots_u == nil && stp_bad.knots_v == nil)

	// A degree-zero boundary has no span to blend across (its knot vector is
	// still well formed, so the rejection really is about the degree).
	stp_dot_knots := [3]f64{0, 0, 1}
	stp_dot := [2][3]f64{{0, 0, 0}, {0, 0, 0}}
	stp_dot_curve := Curve{degree = 0, knots = stp_dot_knots[:], ctrl = stp_dot[:]}
	stp_deg0, stp_deg0_err := surface_coons_bilinear(&stp_u0, &stp_u1, &stp_dot_curve, &stp_v1, alloc)
	defer surface_destroy(&stp_deg0)
	testing.expect_value(t, stp_deg0_err, Basis_Error.Invalid_Degree)

	// 4b) Extrusion with a zero direction or a zero length.
	stp_zero_dir, stp_zero_dir_err := surface_extrude(&stp_u0, {}, 5, alloc)
	defer surface_destroy(&stp_zero_dir)
	testing.expect_value(t, stp_zero_dir_err, Basis_Error.Degenerate_Span)

	stp_zero_len, stp_zero_len_err := surface_extrude(&stp_u0, {0, 0, 1}, 0, alloc)
	defer surface_destroy(&stp_zero_len)
	testing.expect_value(t, stp_zero_len_err, Basis_Error.Degenerate_Span)

	stp_nan_dir, stp_nan_dir_err := surface_extrude(&stp_u0, {stp_nan, 0, 1}, 1, alloc)
	defer surface_destroy(&stp_nan_dir)
	testing.expect_value(t, stp_nan_dir_err, Basis_Error.Degenerate_Span)

	// 4c) Revolution with a zero/non-finite axis and an out-of-range sweep.
	stp_no_axis, stp_no_axis_err := surface_revolve(&stp_u0, {}, {}, math.PI, alloc)
	defer surface_destroy(&stp_no_axis)
	testing.expect_value(t, stp_no_axis_err, Basis_Error.Degenerate_Span)

	stp_flat, stp_flat_err := surface_revolve(&stp_u0, {}, {0, 0, 1}, 0, alloc)
	defer surface_destroy(&stp_flat)
	testing.expect_value(t, stp_flat_err, Basis_Error.Degenerate_Span)

	stp_over, stp_over_err := surface_revolve(&stp_u0, {}, {0, 0, 1}, 2 * math.PI + 1e-6, alloc)
	defer surface_destroy(&stp_over)
	testing.expect_value(t, stp_over_err, Basis_Error.Degenerate_Span)

	stp_nan_sweep, stp_nan_sweep_err := surface_revolve(&stp_u0, {}, {0, 0, 1}, stp_nan, alloc)
	defer surface_destroy(&stp_nan_sweep)
	testing.expect_value(t, stp_nan_sweep_err, Basis_Error.Degenerate_Span)

	stp_nan_axis := [3]f64{stp_nan, 0, 1}
	stp_bad_axis, stp_bad_axis_err := surface_revolve(&stp_u0, {}, stp_nan_axis, math.PI, alloc)
	defer surface_destroy(&stp_bad_axis)
	testing.expect_value(t, stp_bad_axis_err, Basis_Error.Degenerate_Span)

	// 4d) Degenerate trim loops: empty, two-point, collapsed, non-finite.
	stp_empty := trim_loop_make([][2]f64{}, false, alloc)
	defer trim_loop_destroy(&stp_empty, alloc)
	testing.expect_value(t, len(stp_empty.pts), 0)
	testing.expect(t, !trim_loop_usable(&stp_empty))
	testing.expect(t, trim_loop_classify(&stp_empty, {0, 0}, 1e-12) == .Outside)

	stp_two := trim_loop_make([][2]f64{{0, 0}, {1, 1}}, false, alloc)
	defer trim_loop_destroy(&stp_two, alloc)
	testing.expect(t, !trim_loop_usable(&stp_two))
	testing.expect(t, trim_loop_classify(&stp_two, {0.5, 0.5}, 1e-12) == .Outside)

	stp_collapsed := trim_loop_make([][2]f64{{2, 2}, {2, 2}, {2, 2}}, false, alloc)
	defer trim_loop_destroy(&stp_collapsed, alloc)
	testing.expect(t, !trim_loop_usable(&stp_collapsed))
	testing.expect(t, trim_loop_classify(&stp_collapsed, {2, 2}, 1e-12) == .Outside)
	testing.expect(t, trimmed_surface_classify(nil, {0, 0}) == .Outside)

	stp_bad_pts := trim_loop_make([][2]f64{{0, 0}, {stp_inf, 0}, {0, 1}}, false, alloc)
	defer trim_loop_destroy(&stp_bad_pts, alloc)
	testing.expect_value(t, len(stp_bad_pts.pts), 0)
	testing.expect(t, !trim_loop_usable(&stp_bad_pts))
	// Non-finite probes and tolerances are never guessed at.
	testing.expect(t, trim_loop_classify(&stp_bad_pts, {0, 0}, stp_nan) == .Outside)
	testing.expect(t, trim_loop_classify(&stp_two, {stp_nan, 0}, 1e-12) == .Outside)

	// A trailing duplicate closing vertex is trimmed, and the loop stays usable.
	stp_closed := trim_loop_make([][2]f64{{0, 0}, {2, 0}, {2, 2}, {0, 2}, {0, 0}}, false, alloc)
	defer trim_loop_destroy(&stp_closed, alloc)
	testing.expect_value(t, len(stp_closed.pts), 4)
	testing.expect(t, abs(stp_closed.signed_area - 4) <= 1e-12)
	testing.expect(t, trim_loop_usable(&stp_closed))

	// A nil loop pointer is a no-op instead of a crash.
	trim_loop_destroy(nil, alloc)

	// Malformed knot domains are reported, never returned as a poisoned interval.
	stp_degenerate_knots := [4]f64{0, 0, 0, 0}
	_, _, stp_flat_domain := trim_domain_bounds(stp_degenerate_knots[:], 1, 2)
	testing.expect(t, !stp_flat_domain)
	_, _, stp_neg_degree := trim_domain_bounds(stp_lin[:], -1, 2)
	testing.expect(t, !stp_neg_degree)
	_, _, stp_short_axis := trim_domain_bounds(stp_lin[:], 1, 5)
	testing.expect(t, !stp_short_axis)

	// Tessellation with only degenerate loops keeps the whole face and frees it.
	stp_ku := [4]f64{0, 0, 4, 4}
	stp_kv := [4]f64{0, 0, 4, 4}
	stp_cp := [4][3]f64{{0, 0, 0}, {0, 4, 0}, {4, 0, 0}, {4, 4, 0}}
	stp_surf := Surface {
		deg_u   = 1,
		deg_v   = 1,
		nu      = 2,
		nv      = 2,
		knots_u = stp_ku[:],
		knots_v = stp_kv[:],
		ctrl    = stp_cp[:],
	}
	stp_degenerate_loops := [2]Trim_Loop_2D{stp_collapsed, stp_bad_pts}
	stp_ts := Trimmed_Surface {
		surf  = &stp_surf,
		loops = stp_degenerate_loops[:],
		u_max = 4,
		v_max = 4,
		tol   = 1e-12,
	}
	stp_verts, stp_norms, stp_tris, stp_tess_ok := trimmed_surface_tessellate(&stp_ts, 4, 4, alloc)
	defer delete(stp_verts, alloc)
	defer delete(stp_norms, alloc)
	defer delete(stp_tris, alloc)
	testing.expect(t, stp_tess_ok)
	testing.expect_value(t, len(stp_tris), 0)
	testing.expect_value(t, len(stp_verts), len(stp_norms))

	// A window outside the knot domain is refused without partial allocation.
	stp_outside := Trimmed_Surface {
		surf  = &stp_surf,
		u_max = 5,
		v_max = 4,
		tol   = 1e-12,
	}
	_, _, _, stp_outside_ok := trimmed_surface_tessellate(&stp_outside, 4, 4, alloc)
	testing.expect(t, !stp_outside_ok)

	// A nil trimmed surface is refused as well.
	_, _, _, stp_nil_ok := trimmed_surface_tessellate(nil, 4, 4, alloc)
	testing.expect(t, !stp_nil_ok)
}

@(test)
test_surfaces_and_trim_invalid_guards :: proc(t: ^testing.T) {
	stp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&stp_tracker, context.allocator)
	stp_alloc := mem.tracking_allocator(&stp_tracker)

	stp_guards_body(t, stp_alloc)

	// Rejected work must not leave a partial net or loop array behind.
	stp_expect_clean(t, &stp_tracker)
	mem.tracking_allocator_destroy(&stp_tracker)
}
