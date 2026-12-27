package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"

// Role: Regression tests for the exact bolted flange hub (tbrep_make_bolted_flange_hub and the
//       closed-form tbrep_bolted_flange_hub_volume): exact face census, structural validity, chorded
//       analytic volume against both the hand formula and the exact 32-gon closed form, Euler
//       characteristic / genus, lossless AP242 export -> p21.parse -> analyze_step_brep_dfm with the
//       exact bore/bolt diameters, and the rejection guards.
// Wiring: tbrep_make_bolted_flange_hub (trimmed_brep_bolted_flange_hub.odin) -> tbrep_validate_solid
//         / tbrep_analytic_volume / tbrep_euler_check -> export_tbrep_solid_step -> p21.parse ->
//         analyze_step_brep_dfm.
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its FIRST
//         defer, so all solids, reports and STEP buffers must be released inside the body.

// Half-edge isoline resolution for the Euler checks: matches the 32-segment cap trim loops, so the
// tessellated rims weld exactly onto the cap loops.
TBPFH_GRID_RES :: 32

// Cap / wall trim-loop resolution of the reference hub.
TBPFH_SEGS :: 32

// Relative volume tolerance for the fine (128-segment) hub: the inscribed cap polygons bias the
// chorded analytic volume by (pi - A_poly_per_r_sq) / (3 pi), which is ~2.14e-3 at segs = 32 and
// ~1.3e-4 at segs = 128, so a converged hub is pinned to the exact closed form well inside
// TBPFH_VOL_REL_TOL.
TBPFH_VOL_REL_TOL :: 1e-3

@(private = "file")
tbpfh_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator, tag: string) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v allocated at %v", tag, entry.memory, entry.location)
	}
}

// Runtime NaN without depending on a specific math helper: inf - inf is NaN, and neither operand is
// a compile-time constant, so the guards really see a non-finite value.
@(private = "file")
tbpfh_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

@(private = "file")
tbpfh_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, label: string) {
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
// A_poly(r) = tbpfh_chord_coeff(segs) * r^2. Every annular PLANE face contributes this chorded area
// on both its outer rim and its holes, while every CYLINDRICAL_SURFACE contributes its exact
// 2*pi*r^2*h turn, so the divergence-theorem volume of the hub is W * (chord + 2*pi) / 3 with
// W = (flange_r^2 - bore_r^2 - bolt_count*bolt_r^2)*flange_h + (hub_r^2 - bore_r^2)*hub_h.
@(private = "file")
tbpfh_chord_coeff :: proc(segs: int) -> f64 {
	return 0.5 * f64(segs) * math.sin(2.0 * math.PI / f64(segs))
}

// Serializes `s`, parses the AP242 text back and runs the exact B-rep DFM analyzer on it, so every
// bore and bolt radius is re-read from the document instead of from memory. The returned report is
// owned by the caller (`defer brep_dfm_report_destroy`); the STEP text and the p21.File are released
// here.
@(private = "file")
tbpfh_export_dfm :: proc(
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
tbpfh_expect_reject :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	flange_r, hub_r, bore_r, flange_h, hub_h: f64,
	bolt_count: int,
	pcd_r, bolt_r: f64,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_bolted_flange_hub(
		tag,
		origin,
		flange_r,
		hub_r,
		bore_r,
		flange_h,
		hub_h,
		bolt_count,
		pcd_r,
		bolt_r,
		TBPFH_SEGS,
		alloc,
	)
	testing.expectf(t, !ok, "%s: tbrep_make_bolted_flange_hub must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: a rejected hub must return an actionable error message", tag)
	if ok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Reference 4-bolt flange hub (R40 flange x 10 thick, R20 hub x 18 tall, r10 bore, 4 x r3.3 on
//    a 30 mm pitch radius): 10 exact faces (3 PLANE rings + flange/hub/bore/4 bolt
//    CYLINDRICAL_SURFACEs), genus 5, chorded analytic volume, and a lossless AP242 export whose DFM
//    pass finds exactly 5 through holes (20 mm bore + 4 x 6.6 mm bolts).
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbfh_four_bolt_hub_exact_export_euler_dfm :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbpfh_check_leaks(t, &track, "tbbfh_hub")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	flange_r := 40.0
	hub_r := 20.0
	bore_r := 10.0
	flange_h := 10.0
	hub_h := 18.0
	bolt_count := 4
	pcd_r := 30.0
	bolt_r := 3.3

	s, err, made := tbrep_make_bolted_flange_hub(
		"tbbfh_hub",
		{0, 0, 0},
		flange_r,
		hub_r,
		bore_r,
		flange_h,
		hub_h,
		bolt_count,
		pcd_r,
		bolt_r,
		TBPFH_SEGS,
		alloc,
	)
	testing.expectf(t, made, "tbbfh_hub: tbrep_make_bolted_flange_hub rejected the 4-bolt hub: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	// Total faces = 6 + bolt_count: 3 PLANE rings + flange wall + hub wall + bore + one wall per bolt.
	testing.expect_value(t, len(s.faces), 10)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 10)
	testing.expect_value(t, counts.plane, 3)
	testing.expect_value(t, counts.cylinder, 7)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbbfh_hub: tbrep_validate_solid rejected the hub: %s", report.message)

	// Closed-form helper vs the hand formula: exact to 1e-9.
	flange_area := flange_r * flange_r - bore_r * bore_r - f64(bolt_count) * bolt_r * bolt_r
	hub_area := hub_r * hub_r - bore_r * bore_r
	w := flange_area * flange_h + hub_area * hub_h
	want_ideal := math.PI * w
	helper_vol := tbrep_bolted_flange_hub_volume(flange_r, hub_r, bore_r, flange_h, hub_h, bolt_count, bolt_r)
	testing.expectf(
		t,
		math.abs(helper_vol - want_ideal) <= 1e-9,
		"tbbfh_hub: tbrep_bolted_flange_hub_volume = %.12f, want %.12f",
		helper_vol,
		want_ideal,
	)

	// The 32-segment trim loops are inscribed polygons, so the analytic volume must reproduce the
	// exact chorded closed form to round-off: W * (chord + 2*pi) / 3.
	chord := tbpfh_chord_coeff(TBPFH_SEGS)
	want_chorded := w * (chord + 2.0 * math.PI) / 3.0
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbbfh_hub: tbrep_analytic_volume must accept the hub")
	if vol_ok {
		tbpfh_expect_rel(
			t,
			got_vol,
			want_chorded,
			1e-9,
			"tbbfh_hub: analytic volume vs chorded 32-gon closed form",
		)
		// The residual against the ideal solid is exactly the inscribed-polygon bias, so a chord
		// regression cannot hide behind a loose tolerance.
		rel := math.abs(got_vol - want_ideal) / want_ideal
		want_rel := (math.PI - chord) / (3.0 * math.PI)
		tbpfh_expect_rel(t, rel, want_rel, 1e-6, "tbbfh_hub: relative volume error vs inscribed 32-gon bias")
	}

	// A 128-segment hub converges to the exact circular closed form well inside 1e-3 relative.
	fine, fine_err, fine_ok := tbrep_make_bolted_flange_hub(
		"tbbfh_hub_fine",
		{0, 0, 0},
		flange_r,
		hub_r,
		bore_r,
		flange_h,
		hub_h,
		bolt_count,
		pcd_r,
		bolt_r,
		128,
		alloc,
	)
	testing.expectf(t, fine_ok, "tbbfh_hub: 128-segment hub rejected: %s", fine_err)
	if fine_ok {
		defer tbrep_destroy(&fine)
		fine_vol, fine_vol_ok := tbrep_analytic_volume(&fine)
		testing.expect(t, fine_vol_ok, "tbbfh_hub: tbrep_analytic_volume must accept the 128-segment hub")
		if fine_vol_ok {
			tbpfh_expect_rel(
				t,
				fine_vol,
				want_ideal,
				TBPFH_VOL_REL_TOL,
				"tbbfh_hub: 128-segment analytic volume vs ideal closed form",
			)
		}
	}

	// One centre bore plus four bolt holes: every one is a through hole, so chi = 2 - 2*5 = -8.
	eu := tbrep_euler_check(&s, TBPFH_GRID_RES, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbbfh_hub: half-edge check invalid: %s", eu.message)
	testing.expectf(
		t,
		eu.euler_chi == -8,
		"tbbfh_hub: Euler characteristic %d, want -8 (V=%d E=%d F=%d; %s)",
		eu.euler_chi,
		eu.vertices,
		eu.edges,
		eu.faces,
		eu.message,
	)
	testing.expectf(t, eu.genus == 5, "tbbfh_hub: genus %d, want 5 (chi=%d; %s)", eu.genus, eu.euler_chi, eu.message)

	rep, rep_ok := tbpfh_export_dfm(t, &s, "tbbfh_hub", alloc)
	if !rep_ok {
		return
	}
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, rep.ok, "tbbfh_hub: analyze_step_brep_dfm reported a failure")
	testing.expect_value(t, rep.faces_total, 10)
	testing.expect_value(t, rep.faces_plane, 3)
	testing.expect_value(t, rep.faces_cyl, 7)
	testing.expect_value(t, rep.faces_bspline, 0)
	testing.expect_value(t, rep.faces_swept, 0)
	testing.expect_value(t, rep.hole_count, 5)
	testing.expectf(
		t,
		math.abs(rep.min_hole_diam_mm - 2.0 * bolt_r) <= 1e-6,
		"tbbfh_hub: min_hole_diam_mm = %v, want %v",
		rep.min_hole_diam_mm,
		2.0 * bolt_r,
	)
	testing.expectf(
		t,
		math.abs(rep.max_hole_diam_mm - 2.0 * bore_r) <= 1e-6,
		"tbbfh_hub: max_hole_diam_mm = %v, want %v",
		rep.max_hole_diam_mm,
		2.0 * bore_r,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. Rejection guards: bolts biting the raised hub, bolts past the flange rim, overlapping adjacent
//    bolts, a hub that does not sit inside the flange, a bore that eats the hub, bolt counts outside
//    2..24, a sub-octagon resolution and NaN / Inf inputs must all be refused with a non-empty
//    actionable message and zero leaks.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbfh_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbpfh_check_leaks(t, &track, "tbbfh_guard")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	inf := math.inf_f64(1)
	nan := tbpfh_nan()

	// 22 - 3.3 = 18.7 < 20 + eps: the bolt holes break into the raised hub.
	tbpfh_expect_reject(t, "tbbfh_guard_hub_touch", {0, 0, 0}, 40, 20, 10, 10, 18, 4, 22, 3.3, alloc)

	// 38 + 3.3 = 41.3 > 40: the bolt holes break through the flange rim.
	tbpfh_expect_reject(t, "tbbfh_guard_rim_touch", {0, 0, 0}, 40, 20, 10, 10, 18, 4, 38, 3.3, alloc)

	// 24 bolts on a 30 mm pitch radius are only 2*30*sin(pi/24) = 7.833 mm apart, less than the
	// 10 mm needed for two r5 holes: neighbours overlap.
	tbpfh_expect_reject(t, "tbbfh_guard_bolt_overlap", {0, 0, 0}, 40, 20, 10, 10, 18, 24, 30, 5, alloc)

	// Radius nesting: the hub has to sit strictly inside the flange, the bore strictly inside the hub.
	tbpfh_expect_reject(t, "tbbfh_guard_hub_over_flange", {0, 0, 0}, 40, 45, 10, 10, 18, 4, 30, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_bore_over_hub", {0, 0, 0}, 40, 20, 25, 10, 18, 4, 30, 3.3, alloc)

	// Bolt counts outside 2..24.
	tbpfh_expect_reject(t, "tbbfh_guard_bolts_low", {0, 0, 0}, 40, 20, 10, 10, 18, 1, 30, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_bolts_zero", {0, 0, 0}, 40, 20, 10, 10, 18, 0, 30, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_bolts_high", {0, 0, 0}, 40, 20, 10, 10, 18, 25, 30, 3.3, alloc)

	// Non-finite geometry: NaN / Inf must never reach the face builders.
	tbpfh_expect_reject(t, "tbbfh_guard_nan_flange_r", {0, 0, 0}, nan, 20, 10, 10, 18, 4, 30, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_nan_hub_r", {0, 0, 0}, 40, nan, 10, 10, 18, 4, 30, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_inf_flange_h", {0, 0, 0}, 40, 20, 10, inf, 18, 4, 30, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_inf_hub_h", {0, 0, 0}, 40, 20, 10, 10, inf, 4, 30, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_nan_pcd", {0, 0, 0}, 40, 20, 10, 10, 18, 4, nan, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_nan_origin", {0, nan, 0}, 40, 20, 10, 10, 18, 4, 30, 3.3, alloc)
	tbpfh_expect_reject(t, "tbbfh_guard_inf_origin", {0, 0, inf}, 40, 20, 10, 10, 18, 4, 30, 3.3, alloc)

	// A sub-octagon resolution cannot close a circle.
	s, segs_err, segs_ok := tbrep_make_bolted_flange_hub(
		"tbbfh_guard_segs",
		{0, 0, 0},
		40,
		20,
		10,
		10,
		18,
		4,
		30,
		3.3,
		4,
		alloc,
	)
	testing.expectf(t, !segs_ok, "tbbfh_guard_segs: segs=4 must be rejected")
	testing.expectf(t, len(segs_err) > 0, "tbbfh_guard_segs: rejection must carry an actionable message")
	if segs_ok {
		tbrep_destroy(&s)
	}
}
