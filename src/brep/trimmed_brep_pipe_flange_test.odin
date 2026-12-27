package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"

// Role: Regression tests for the exact circular pipe / spindle flange
//       (tbrep_make_pipe_flange and the closed-form tbrep_pipe_flange_volume): exact face census,
//       structural validity, chorded analytic volume against both the hand formula and the exact
//       32-gon closed form, Euler characteristic / genus, lossless AP242 export -> p21.parse ->
//       analyze_step_brep_dfm with the exact bore/bolt diameters, and the rejection guards.
// Wiring: tbrep_make_pipe_flange (trimmed_brep_pipe_flange.odin) -> tbrep_validate_solid /
//         tbrep_analytic_volume / tbrep_euler_check -> export_tbrep_solid_step -> p21.parse ->
//         analyze_step_brep_dfm.
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its FIRST
//         defer, so all solids, reports and STEP buffers must be released inside the body.

// Half-edge isoline resolution for the Euler checks: matches the 32-segment cap trim loops, so the
// tessellated rims weld exactly onto the cap loops.
TBPF_GRID_RES :: 32

// Cap trim-loop resolution of the reference flange.
TBPF_SEGS :: 32

// Relative volume tolerance for the fine (128-segment) flange: the inscribed cap polygons bias the
// chorded analytic volume by (pi - A_poly_per_r_sq) / (3 pi), which is ~2.14e-3 at segs = 32 and
// ~1.3e-4 at segs = 128, so a converged flange is pinned to the exact closed form well inside
// TBPF_VOL_REL_TOL.
TBPF_VOL_REL_TOL :: 1e-3

@(private = "file")
tbpf_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator, tag: string) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v allocated at %v", tag, entry.memory, entry.location)
	}
}

// Runtime NaN without depending on a specific math helper: inf - inf is NaN, and neither operand
// is a compile-time constant, so the guards really see a non-finite value.
@(private = "file")
tbpf_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

@(private = "file")
tbpf_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, label: string) {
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
// A_poly(r) = tbpf_chord_coeff(segs) * r^2. The two annular PLANE caps contribute this chorded
// area while every CYLINDRICAL_SURFACE contributes its exact 2*pi*r^2*h turn, so the
// divergence-theorem volume of the flange is thickness * S * (chord + 2*pi) / 3 with
// S = outer_r^2 - bore_r^2 - bolt_count * bolt_r^2.
@(private = "file")
tbpf_chord_coeff :: proc(segs: int) -> f64 {
	return 0.5 * f64(segs) * math.sin(2.0 * math.PI / f64(segs))
}

// Serializes `s`, parses the AP242 text back and runs the exact B-rep DFM analyzer on it, so every
// bore radius is re-read from the document instead of from memory. The returned report is owned by
// the caller (`defer brep_dfm_report_destroy`); the STEP text and the p21.File are released here.
@(private = "file")
tbpf_export_dfm :: proc(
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

	raw := transmute([]byte)step
	f: p21.File
	perr := p21.parse(raw, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: AP242 parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, false
	}

	return analyze_step_brep_dfm(&f, {0, 0, 1}, alloc), true
}

@(private = "file")
tbpf_expect_reject :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	outer_r, bore_r, thickness: f64,
	bolt_count: int,
	pcd_r, bolt_r: f64,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_pipe_flange(tag, origin, outer_r, bore_r, thickness, bolt_count, pcd_r, bolt_r, TBPF_SEGS, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_pipe_flange must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: a rejected flange must return an actionable error message", tag)
	if ok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Reference 6-bolt flange (R45 x 12 thick, r15 bore, 6 x r4.2 on a 32 mm pitch radius):
//    10 exact faces (2 PLANE caps + outer/bore/6 bolt CYLINDRICAL_SURFACEs), genus 7, chorded
//    analytic volume, and a lossless AP242 export whose DFM pass finds exactly 7 through holes
//    (30 mm bore + 6 x 8.4 mm bolts).
// ---------------------------------------------------------------------------------------------

@(test)
test_tbpf_six_bolt_flange_exact_export_and_dfm :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbpf_check_leaks(t, &track, "tbpf_flange")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	outer_r := 45.0
	bore_r := 15.0
	thickness := 12.0
	bolt_count := 6
	pcd_r := 32.0
	bolt_r := 4.2

	s, err, made := tbrep_make_pipe_flange(
		"tbpf_flange",
		{0, 0, 0},
		outer_r,
		bore_r,
		thickness,
		bolt_count,
		pcd_r,
		bolt_r,
		TBPF_SEGS,
		alloc,
	)
	testing.expectf(t, made, "tbpf_flange: tbrep_make_pipe_flange rejected the 6-bolt flange: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	// Total faces = 4 + bolt_count: 2 PLANE caps + the outer wall + the bore + one wall per bolt.
	testing.expect_value(t, len(s.faces), 10)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 10)
	testing.expect_value(t, counts.plane, 2)
	testing.expect_value(t, counts.cylinder, 8)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbpf_flange: tbrep_validate_solid rejected the flange: %s", report.message)

	// Closed-form helper vs the hand formula: exact to 1e-9.
	area_sum := outer_r * outer_r - bore_r * bore_r - f64(bolt_count) * bolt_r * bolt_r
	want_ideal := math.PI * area_sum * thickness
	helper_vol := tbrep_pipe_flange_volume(outer_r, bore_r, thickness, bolt_count, bolt_r)
	testing.expectf(
		t,
		math.abs(helper_vol - want_ideal) <= 1e-9,
		"tbpf_flange: tbrep_pipe_flange_volume = %.12f, want %.12f",
		helper_vol,
		want_ideal,
	)

	// The 32-segment cap loops are inscribed polygons, so the analytic volume must reproduce the
	// exact chorded closed form to round-off: thickness * S * (chord + 2*pi) / 3.
	chord := tbpf_chord_coeff(TBPF_SEGS)
	want_chorded := thickness * area_sum * (chord + 2.0 * math.PI) / 3.0
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbpf_flange: tbrep_analytic_volume must accept the flange")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_chorded) <= 1e-7,
			"tbpf_flange: analytic volume %.9f != chorded 32-gon volume %.9f",
			got_vol,
			want_chorded,
		)
		// The residual against the ideal disc is exactly the inscribed-polygon bias, so a chord
		// regression cannot hide behind a loose tolerance.
		rel := math.abs(got_vol - want_ideal) / want_ideal
		want_rel := (math.PI - chord) / (3.0 * math.PI)
		testing.expectf(
			t,
			math.abs(rel - want_rel) <= 1e-9,
			"tbpf_flange: relative volume error %v != inscribed 32-gon bias %v",
			rel,
			want_rel,
		)
	}

	// A 128-segment flange converges to the exact circular closed form well inside 1e-3 relative,
	// which is what pins the analytic volume to the ideal closed-form volume.
	fine, fine_err, fine_ok := tbrep_make_pipe_flange(
		"tbpf_flange_fine",
		{0, 0, 0},
		outer_r,
		bore_r,
		thickness,
		bolt_count,
		pcd_r,
		bolt_r,
		128,
		alloc,
	)
	testing.expectf(t, fine_ok, "tbpf_flange: 128-segment flange rejected: %s", fine_err)
	if fine_ok {
		defer tbrep_destroy(&fine)
		fine_vol, fine_vol_ok := tbrep_analytic_volume(&fine)
		testing.expect(t, fine_vol_ok, "tbpf_flange: tbrep_analytic_volume must accept the 128-segment flange")
		if fine_vol_ok {
			tbpf_expect_rel(
				t,
				fine_vol,
				want_ideal,
				TBPF_VOL_REL_TOL,
				"tbpf_flange: 128-segment analytic volume vs ideal closed form",
			)
		}
	}

	// One centre bore plus six bolt holes: every one is a through hole, so chi = 2 - 2*7 = -12.
	eu := tbrep_euler_check(&s, TBPF_GRID_RES, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbpf_flange: half-edge check invalid: %s", eu.message)
	testing.expectf(
		t,
		eu.euler_chi == -12,
		"tbpf_flange: Euler characteristic %d, want -12 (V=%d E=%d F=%d; %s)",
		eu.euler_chi,
		eu.vertices,
		eu.edges,
		eu.faces,
		eu.message,
	)
	testing.expectf(t, eu.genus == 7, "tbpf_flange: genus %d, want 7 (chi=%d; %s)", eu.genus, eu.euler_chi, eu.message)

	rep, rep_ok := tbpf_export_dfm(t, &s, "tbpf_flange", alloc)
	if !rep_ok {
		return
	}
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, rep.ok, "tbpf_flange: analyze_step_brep_dfm reported a failure")
	testing.expect_value(t, rep.faces_total, 10)
	testing.expect_value(t, rep.faces_plane, 2)
	testing.expect_value(t, rep.faces_cyl, 8)
	testing.expect_value(t, rep.faces_bspline, 0)
	testing.expect_value(t, rep.faces_swept, 0)
	testing.expect_value(t, rep.hole_count, 7)
	testing.expectf(
		t,
		math.abs(rep.min_hole_diam_mm - 2.0 * bolt_r) <= 1e-6,
		"tbpf_flange: min_hole_diam_mm = %v, want %v",
		rep.min_hole_diam_mm,
		2.0 * bolt_r,
	)
	testing.expectf(
		t,
		math.abs(rep.max_hole_diam_mm - 2.0 * bore_r) <= 1e-6,
		"tbpf_flange: max_hole_diam_mm = %v, want %v",
		rep.max_hole_diam_mm,
		2.0 * bore_r,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. Rejection guards: bolts grazing the centre bore, bolts past the outer rim, overlapping
//    adjacent bolts, bolt counts outside 2..24, a sub-octagon resolution and NaN / Inf inputs
//    must all be refused with a non-empty actionable message and zero leaks.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbpf_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbpf_check_leaks(t, &track, "tbpf_guard")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	inf := math.inf_f64(1)
	nan := tbpf_nan()

	// 22 - 4.2 = 17.8 < 20 + 4.2: the bolts intersect the centre bore.
	tbpf_expect_reject(t, "tbpf_guard_bore_touch", {0, 0, 0}, 45, 20, 12, 6, 22, 4.2, alloc)

	// 42 + 4.2 = 46.2 > 45: the bolts break through the outer rim.
	tbpf_expect_reject(t, "tbpf_guard_rim_touch", {0, 0, 0}, 45, 15, 12, 6, 42, 4.2, alloc)

	// 24 bolts on a 32 mm pitch radius are only 2*32*sin(pi/24) = 8.354 mm apart, less than the
	// 8.4 mm needed for two r4.2 holes: neighbours overlap.
	tbpf_expect_reject(t, "tbpf_guard_bolt_overlap", {0, 0, 0}, 45, 15, 12, 24, 32, 4.2, alloc)

	// Bolt counts outside 2..24.
	tbpf_expect_reject(t, "tbpf_guard_bolts_low", {0, 0, 0}, 45, 15, 12, 1, 32, 4.2, alloc)
	tbpf_expect_reject(t, "tbpf_guard_bolts_zero", {0, 0, 0}, 45, 15, 12, 0, 32, 4.2, alloc)
	tbpf_expect_reject(t, "tbpf_guard_bolts_high", {0, 0, 0}, 45, 15, 12, 25, 32, 4.2, alloc)

	// Non-finite geometry: NaN / Inf must never reach the face builders.
	tbpf_expect_reject(t, "tbpf_guard_nan_outer", {0, 0, 0}, nan, 15, 12, 6, 32, 4.2, alloc)
	tbpf_expect_reject(t, "tbpf_guard_nan_bore", {0, 0, 0}, 45, nan, 12, 6, 32, 4.2, alloc)
	tbpf_expect_reject(t, "tbpf_guard_inf_thickness", {0, 0, 0}, 45, 15, inf, 6, 32, 4.2, alloc)
	tbpf_expect_reject(t, "tbpf_guard_inf_pcd", {0, 0, 0}, 45, 15, 12, 6, inf, 4.2, alloc)
	tbpf_expect_reject(t, "tbpf_guard_nan_bolt_r", {0, 0, 0}, 45, 15, 12, 6, 32, nan, alloc)
	tbpf_expect_reject(t, "tbpf_guard_nan_origin", {0, nan, 0}, 45, 15, 12, 6, 32, 4.2, alloc)
	tbpf_expect_reject(t, "tbpf_guard_inf_origin", {0, 0, inf}, 45, 15, 12, 6, 32, 4.2, alloc)

	// A bore larger than the rim has no material to cut.
	tbpf_expect_reject(t, "tbpf_guard_bore_over_outer", {0, 0, 0}, 15, 45, 12, 6, 32, 4.2, alloc)

	// A sub-octagon cap resolution cannot close a circle.
	s, segs_err, segs_ok := tbrep_make_pipe_flange("tbpf_guard_segs", {0, 0, 0}, 45, 15, 12, 6, 32, 4.2, 4, alloc)
	testing.expectf(t, !segs_ok, "tbpf_guard_segs: segs=4 must be rejected")
	testing.expectf(t, len(segs_err) > 0, "tbpf_guard_segs: rejection must carry an actionable message")
	if segs_ok {
		tbrep_destroy(&s)
	}
}
