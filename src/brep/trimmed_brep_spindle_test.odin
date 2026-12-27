package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"

// Role: Regression tests for the lossless AP242 rotational mechanical primitives
//       (tbrep_make_bearing_housing / tbrep_make_flange_spool and the closed-form volume
//       helpers tbrep_bearing_housing_volume / tbrep_flange_spool_volume): exact face census,
//       structural validity, 32-gon chorded analytic volume, 128-segment convergence, Euler
//       characteristic / genus, lossless AP242 export -> p21.parse -> analyze_step_brep_dfm
//       with exact hole diameters, and the actionable rejection guards.
// Wiring: tbrep_make_bearing_housing / tbrep_make_flange_spool -> tbrep_validate_solid /
//         tbrep_analytic_volume / tbrep_euler_check -> export_tbrep_solid_step -> p21.parse ->
//         analyze_step_brep_dfm.
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its
//         FIRST defer, so all solids, reports and STEP buffers must be released inside the body.

// Half-edge isoline resolution for the Euler checks: matches the 32-segment cap trim loops,
// so the tessellated rims weld exactly onto the cap loops.
TBSP_GRID_RES :: 32

// Cap / wall trim-loop resolution of the reference solids.
TBSP_SEGS :: 32

// Relative volume tolerance for the fine (128-segment) solids: the inscribed cap polygons bias
// the chorded analytic volume by (pi - A_poly_per_r_sq) / (3 pi), which is ~2.14e-3 at 32
// segments and ~1.3e-4 at 128, so a converged solid is pinned well inside this tolerance.
TBSP_VOL_REL_TOL :: 1e-3

@(private = "file")
tbsp_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator, tag: string) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v allocated at %v", tag, entry.memory, entry.location)
	}
}

// Runtime NaN without depending on a specific math helper: inf - inf is NaN, and neither side
// is a compile-time constant, so the guards really see a non-finite value.
@(private = "file")
tbsp_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

@(private = "file")
tbsp_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, label: string) {
	scale := max(math.abs(want), 1.0)
	testing.expectf(
		t,
		math.abs(got - want) <= tol * scale,
		"%s: got %.12f, want %.12f (abs error %.3e, tolerance %.3e relative)",
		label,
		got,
		want,
		math.abs(got - want),
		tol,
	)
}

// Signed-area coefficient of an inscribed regular `segs`-gon of circumradius 1:
// A_poly(r) = tbsp_chord_coeff(segs) * r^2. Every annular PLANE face contributes this chorded
// area while every CYLINDRICAL_SURFACE contributes its exact 2*pi*r^2*h turn, so the
// divergence-theorem volume is W * (chord + 2*pi) / 3, where W is the ideal volume divided
// by pi.
@(private = "file")
tbsp_chord_coeff :: proc(segs: int) -> f64 {
	return 0.5 * f64(segs) * math.sin(2.0 * math.PI / f64(segs))
}

// Serializes `s`, parses the AP242 text back and runs the exact B-rep DFM analyzer on it, so
// every hole/cylinder radius is re-read from the document instead of from memory. The
// returned report is owned by the caller (`defer brep_dfm_report_destroy`); the STEP text and
// the p21.File are released here.
@(private = "file")
tbsp_export_dfm :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	tag: string,
	alloc: mem.Allocator,
) -> (rep: BRep_DFM_Report, ok: bool) {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}
	testing.expectf(t, exported, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !exported {
		return {}, false
	}

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: AP242 parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, false
	}

	return analyze_step_brep_dfm(&f, {0, 0, 1}, alloc), true
}

@(private = "file")
tbsp_expect_housing_reject :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	outer_r, seat_r, bore_r, seat_depth, web_h: f64,
	segs: int,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_bearing_housing(tag, origin, outer_r, seat_r, bore_r, seat_depth, web_h, segs, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_bearing_housing must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: a rejected bearing housing must return an actionable error message", tag)
	if ok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

@(private = "file")
tbsp_expect_spool_reject :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	flange_r, barrel_r, bore_r, flange_h, barrel_h: f64,
	segs: int,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_flange_spool(tag, origin, flange_r, barrel_r, bore_r, flange_h, barrel_h, segs, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_flange_spool must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: a rejected flange spool must return an actionable error message", tag)
	if ok {
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Bearing housing (R30 outer x (14 seat + 10 web), R22 bearing seat, R12 through-bore):
//    6 exact faces (3 PLANE rings + outer wall / seat / bore CYLINDRICAL_SURFACEs), genus 1,
//    chi == 0, chorded analytic volume and 128-segment convergence, and a lossless AP242 export
//    whose DFM pass finds exactly 2 holes (24 mm bore + 44 mm seat).
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsp_bearing_housing_exact_euler_dfm :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbsp_check_leaks(t, &track, "tbsp_housing")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	outer_r := 30.0
	seat_r := 22.0
	bore_r := 12.0
	seat_depth := 14.0
	web_h := 10.0

	s, err, made := tbrep_make_bearing_housing(
		"tbsp_housing",
		{0, 0, 0},
		outer_r,
		seat_r,
		bore_r,
		seat_depth,
		web_h,
		TBSP_SEGS,
		alloc,
	)
	testing.expectf(t, made, "tbsp_housing: tbrep_make_bearing_housing rejected the housing: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 6)
	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 6)
	testing.expect_value(t, counts.plane, 3)
	testing.expect_value(t, counts.cylinder, 3)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbsp_housing: tbrep_validate_solid rejected the housing: %s", report.message)

	// Closed-form helper vs the hand formula: exact to 1e-9.
	w_area := (outer_r * outer_r - seat_r * seat_r) * seat_depth + (outer_r * outer_r - bore_r * bore_r) * web_h
	want_ideal := math.PI * w_area
	helper_vol := tbrep_bearing_housing_volume(outer_r, seat_r, bore_r, seat_depth, web_h)
	testing.expectf(
		t,
		math.abs(helper_vol - want_ideal) <= 1e-9,
		"tbsp_housing: tbrep_bearing_housing_volume = %.12f, want %.12f",
		helper_vol,
		want_ideal,
	)

	// The 32-segment trim loops are inscribed polygons, so the analytic volume must reproduce
	// the exact chorded closed form to round-off.
	chord := tbsp_chord_coeff(TBSP_SEGS)
	want_chorded := w_area * (chord + 2.0 * math.PI) / 3.0
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbsp_housing: tbrep_analytic_volume must accept the housing")
	if vol_ok {
		tbsp_expect_rel(
			t,
			got_vol,
			want_chorded,
			1e-9,
			"tbsp_housing: analytic volume vs chorded 32-gon closed form",
		)
	}

	// A 128-segment housing converges to the exact circular closed form well inside 1e-3.
	fine, fine_err, fine_ok := tbrep_make_bearing_housing(
		"tbsp_housing_fine",
		{0, 0, 0},
		outer_r,
		seat_r,
		bore_r,
		seat_depth,
		web_h,
		128,
		alloc,
	)
	testing.expectf(t, fine_ok, "tbsp_housing: 128-segment housing rejected: %s", fine_err)
	if fine_ok {
		defer tbrep_destroy(&fine)
		fine_vol, fine_vol_ok := tbrep_analytic_volume(&fine)
		testing.expect(t, fine_vol_ok, "tbsp_housing: tbrep_analytic_volume must accept the 128-segment housing")
		if fine_vol_ok {
			tbsp_expect_rel(
				t,
				fine_vol,
				want_ideal,
				TBSP_VOL_REL_TOL,
				"tbsp_housing: 128-segment analytic volume vs ideal closed form",
			)
		}
	}

	// One stepped through-bore: a single handle, so chi = 2 - 2*1 = 0 and genus = 1.
	eu := tbrep_euler_check(&s, TBSP_GRID_RES, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbsp_housing: half-edge check invalid: %s", eu.message)
	testing.expectf(
		t,
		eu.euler_chi == 0,
		"tbsp_housing: Euler characteristic %d, want 0 (V=%d E=%d F=%d; %s)",
		eu.euler_chi,
		eu.vertices,
		eu.edges,
		eu.faces,
		eu.message,
	)
	testing.expectf(t, eu.genus == 1, "tbsp_housing: genus %d, want 1 (chi=%d; %s)", eu.genus, eu.euler_chi, eu.message)

	rep, rep_ok := tbsp_export_dfm(t, &s, "tbsp_housing", alloc)
	if !rep_ok {
		return
	}
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, rep.ok, "tbsp_housing: analyze_step_brep_dfm reported a failure")
	testing.expect_value(t, rep.faces_total, 6)
	testing.expect_value(t, rep.faces_plane, 3)
	testing.expect_value(t, rep.faces_cyl, 3)
	testing.expect_value(t, rep.faces_bspline, 0)
	testing.expect_value(t, rep.faces_swept, 0)
	testing.expect_value(t, rep.hole_count, 2)
	testing.expectf(
		t,
		math.abs(rep.min_hole_diam_mm - 2.0 * bore_r) <= 1e-6,
		"tbsp_housing: min_hole_diam_mm = %v, want %v",
		rep.min_hole_diam_mm,
		2.0 * bore_r,
	)
	testing.expectf(
		t,
		math.abs(rep.max_hole_diam_mm - 2.0 * seat_r) <= 1e-6,
		"tbsp_housing: max_hole_diam_mm = %v, want %v",
		rep.max_hole_diam_mm,
		2.0 * seat_r,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. Flange spool (R32 flanges x 8 thick, R18 barrel x 24 tall, R10 through-bore): 8 exact
//    faces (4 PLANE rings + 2 flange walls / barrel / bore CYLINDRICAL_SURFACEs), genus 1,
//    chi == 0, chorded analytic volume and 128-segment convergence, and a lossless AP242
//    export whose DFM pass finds exactly 1 hole (20 mm bore).
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsp_flange_spool_exact_euler_dfm :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbsp_check_leaks(t, &track, "tbsp_spool")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	flange_r := 32.0
	barrel_r := 18.0
	bore_r := 10.0
	flange_h := 8.0
	barrel_h := 24.0

	s, err, made := tbrep_make_flange_spool(
		"tbsp_spool",
		{0, 0, 0},
		flange_r,
		barrel_r,
		bore_r,
		flange_h,
		barrel_h,
		TBSP_SEGS,
		alloc,
	)
	testing.expectf(t, made, "tbsp_spool: tbrep_make_flange_spool rejected the spool: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 8)
	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 8)
	testing.expect_value(t, counts.plane, 4)
	testing.expect_value(t, counts.cylinder, 4)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbsp_spool: tbrep_validate_solid rejected the spool: %s", report.message)

	// Closed-form helper vs the hand formula: exact to 1e-9.
	w_area := 2.0 * (flange_r * flange_r - bore_r * bore_r) * flange_h +
		(barrel_r * barrel_r - bore_r * bore_r) * barrel_h
	want_ideal := math.PI * w_area
	helper_vol := tbrep_flange_spool_volume(flange_r, barrel_r, bore_r, flange_h, barrel_h)
	testing.expectf(
		t,
		math.abs(helper_vol - want_ideal) <= 1e-9,
		"tbsp_spool: tbrep_flange_spool_volume = %.12f, want %.12f",
		helper_vol,
		want_ideal,
	)

	chord := tbsp_chord_coeff(TBSP_SEGS)
	want_chorded := w_area * (chord + 2.0 * math.PI) / 3.0
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbsp_spool: tbrep_analytic_volume must accept the spool")
	if vol_ok {
		tbsp_expect_rel(
			t,
			got_vol,
			want_chorded,
			1e-9,
			"tbsp_spool: analytic volume vs chorded 32-gon closed form",
		)
	}

	// A 128-segment spool converges to the exact circular closed form well inside 1e-3.
	fine, fine_err, fine_ok := tbrep_make_flange_spool(
		"tbsp_spool_fine",
		{0, 0, 0},
		flange_r,
		barrel_r,
		bore_r,
		flange_h,
		barrel_h,
		128,
		alloc,
	)
	testing.expectf(t, fine_ok, "tbsp_spool: 128-segment spool rejected: %s", fine_err)
	if fine_ok {
		defer tbrep_destroy(&fine)
		fine_vol, fine_vol_ok := tbrep_analytic_volume(&fine)
		testing.expect(t, fine_vol_ok, "tbsp_spool: tbrep_analytic_volume must accept the 128-segment spool")
		if fine_vol_ok {
			tbsp_expect_rel(
				t,
				fine_vol,
				want_ideal,
				TBSP_VOL_REL_TOL,
				"tbsp_spool: 128-segment analytic volume vs ideal closed form",
			)
		}
	}

	eu := tbrep_euler_check(&s, TBSP_GRID_RES, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbsp_spool: half-edge check invalid: %s", eu.message)
	testing.expectf(
		t,
		eu.euler_chi == 0,
		"tbsp_spool: Euler characteristic %d, want 0 (V=%d E=%d F=%d; %s)",
		eu.euler_chi,
		eu.vertices,
		eu.edges,
		eu.faces,
		eu.message,
	)
	testing.expectf(t, eu.genus == 1, "tbsp_spool: genus %d, want 1 (chi=%d; %s)", eu.genus, eu.euler_chi, eu.message)

	rep, rep_ok := tbsp_export_dfm(t, &s, "tbsp_spool", alloc)
	if !rep_ok {
		return
	}
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, rep.ok, "tbsp_spool: analyze_step_brep_dfm reported a failure")
	testing.expect_value(t, rep.faces_total, 8)
	testing.expect_value(t, rep.faces_plane, 4)
	testing.expect_value(t, rep.faces_cyl, 4)
	testing.expect_value(t, rep.faces_bspline, 0)
	testing.expect_value(t, rep.faces_swept, 0)
	testing.expect_value(t, rep.hole_count, 1)
	testing.expectf(
		t,
		math.abs(rep.min_hole_diam_mm - 2.0 * bore_r) <= 1e-6,
		"tbsp_spool: min_hole_diam_mm = %v, want %v",
		rep.min_hole_diam_mm,
		2.0 * bore_r,
	)
	testing.expectf(
		t,
		math.abs(rep.max_hole_diam_mm - 2.0 * bore_r) <= 1e-6,
		"tbsp_spool: max_hole_diam_mm = %v, want %v",
		rep.max_hole_diam_mm,
		2.0 * bore_r,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. Rejection guards: non-nested radii, zero/negative dimensions, NaN / Inf origin and
//    dimensions, and a sub-octagon resolution must all be refused with a non-empty actionable
//    error and zero leaks for both primitives.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsp_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbsp_check_leaks(t, &track, "tbsp_guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	inf := math.inf_f64(1)
	nan := tbsp_nan()
	testing.expectf(t, math.is_nan(nan), "the NaN probe must really produce NaN, got %v", nan)
	origin := [3]f64{0, 0, 0}

	// Bearing housing: valid baseline is 30, 22, 12, 14, 10 at 32 segments.

	// Non-nested radii: bore_r >= seat_r or seat_r >= outer_r.
	tbsp_expect_housing_reject(t, "housing_bore_eq_seat", origin, 30, 22, 22, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_bore_gt_seat", origin, 30, 22, 24, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_seat_eq_outer", origin, 30, 30, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_seat_gt_outer", origin, 30, 34, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_bore_gt_outer", origin, 30, 22, 32, 14, 10, TBSP_SEGS, alloc)

	// Zero / negative radii and axial depths.
	tbsp_expect_housing_reject(t, "housing_zero_outer", origin, 0, 22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_neg_outer", origin, -30, 22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_zero_seat", origin, 30, 0, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_neg_seat", origin, 30, -22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_zero_bore", origin, 30, 22, 0, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_neg_bore", origin, 30, 22, -12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_zero_seat_depth", origin, 30, 22, 12, 0, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_neg_seat_depth", origin, 30, 22, 12, -14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_zero_web_h", origin, 30, 22, 12, 14, 0, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_neg_web_h", origin, 30, 22, 12, 14, -10, TBSP_SEGS, alloc)

	// NaN / Inf origin and dimensions.
	tbsp_expect_housing_reject(t, "housing_nan_origin_x", {nan, 0, 0}, 30, 22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_nan_origin_y", {0, nan, 0}, 30, 22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_nan_origin_z", {0, 0, nan}, 30, 22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_inf_origin_x", {inf, 0, 0}, 30, 22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_nan_outer", origin, nan, 22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_inf_outer", origin, inf, 22, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_nan_seat", origin, 30, nan, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_inf_seat", origin, 30, inf, 12, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_nan_bore", origin, 30, 22, nan, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_inf_bore", origin, 30, 22, inf, 14, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_nan_seat_depth", origin, 30, 22, 12, nan, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_inf_seat_depth", origin, 30, 22, 12, inf, 10, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_nan_web_h", origin, 30, 22, 12, 14, nan, TBSP_SEGS, alloc)
	tbsp_expect_housing_reject(t, "housing_inf_web_h", origin, 30, 22, 12, 14, inf, TBSP_SEGS, alloc)

	// Sub-octagon resolution.
	tbsp_expect_housing_reject(t, "housing_segs_4", origin, 30, 22, 12, 14, 10, 4, alloc)

	// Flange spool: valid baseline is 32, 18, 10, 8, 24 at 32 segments.

	// Non-nested radii: bore_r >= barrel_r or barrel_r >= flange_r.
	tbsp_expect_spool_reject(t, "spool_bore_eq_barrel", origin, 32, 18, 18, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_bore_gt_barrel", origin, 32, 18, 20, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_barrel_eq_flange", origin, 32, 32, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_barrel_gt_flange", origin, 32, 36, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_bore_gt_flange", origin, 32, 18, 34, 8, 24, TBSP_SEGS, alloc)

	// Zero / negative radii and axial heights.
	tbsp_expect_spool_reject(t, "spool_zero_flange", origin, 0, 18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_neg_flange", origin, -32, 18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_zero_barrel", origin, 32, 0, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_neg_barrel", origin, 32, -18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_zero_bore", origin, 32, 18, 0, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_neg_bore", origin, 32, 18, -10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_zero_flange_h", origin, 32, 18, 10, 0, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_neg_flange_h", origin, 32, 18, 10, -8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_zero_barrel_h", origin, 32, 18, 10, 8, 0, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_neg_barrel_h", origin, 32, 18, 10, 8, -24, TBSP_SEGS, alloc)

	// NaN / Inf origin and dimensions.
	tbsp_expect_spool_reject(t, "spool_nan_origin_x", {nan, 0, 0}, 32, 18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_nan_origin_y", {0, nan, 0}, 32, 18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_nan_origin_z", {0, 0, nan}, 32, 18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_inf_origin_x", {inf, 0, 0}, 32, 18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_nan_flange", origin, nan, 18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_inf_flange", origin, inf, 18, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_nan_barrel", origin, 32, nan, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_inf_barrel", origin, 32, inf, 10, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_nan_bore", origin, 32, 18, nan, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_inf_bore", origin, 32, 18, inf, 8, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_nan_flange_h", origin, 32, 18, 10, nan, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_inf_flange_h", origin, 32, 18, 10, inf, 24, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_nan_barrel_h", origin, 32, 18, 10, 8, nan, TBSP_SEGS, alloc)
	tbsp_expect_spool_reject(t, "spool_inf_barrel_h", origin, 32, 18, 10, 8, inf, TBSP_SEGS, alloc)

	// Sub-octagon resolution.
	tbsp_expect_spool_reject(t, "spool_segs_4", origin, 32, 18, 10, 8, 24, 4, alloc)
}
