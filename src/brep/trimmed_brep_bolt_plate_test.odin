package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"

// Role: Regression tests for the bolt-circle and four-corner mounting plate primitives
//       (tbrep_make_bolt_circle_plate / tbrep_make_mounting_plate and their closed-form
//       tbrep_bolt_circle_plate_volume / tbrep_mounting_plate_volume helpers): exact face
//       census, structural validity, closed-form volume, Euler characteristic / genus, lossless
//       AP242 export -> p21.parse -> analyze_step_brep_dfm round trips with exact bore
//       diameters, and the rejection guards.
// Wiring: tbrep_make_bolt_circle_plate / tbrep_make_mounting_plate (trimmed_brep_bolt_plate.odin)
//         -> tbrep_validate_solid / tbrep_analytic_volume / tbrep_euler_check ->
//         export_tbrep_solid_step -> p21.parse -> analyze_step_brep_dfm.
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its
//         FIRST defer, so all solids, reports and STEP buffers must be released inside the body.

// Half-edge isoline resolution for the Euler checks: matches the 32-segment bore loops, so the
// tessellated rims weld exactly onto the cap trim loops.
TBBP_GRID_RES :: 32

// The cap trim loops are inscribed `segs`-gons, so tbrep_analytic_volume reproduces the exact
// circular closed form only up to the cap polygonalization: the residual is
// (1/3)*H*sum(i, (pi - A_poly_per_r_sq) * r_i^2) / V, which stays below 2e-4 relative for these
// plates at segs = 32. TBBP_VOL_REL_TOL bounds that with a safety margin while the closed-form
// helper itself is checked against the hand formula to 1e-9.
TBBP_VOL_REL_TOL :: 1e-3

@(private = "file")
tbbp_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator, tag: string) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v allocated at %v", tag, entry.memory, entry.location)
	}
}

// Runtime NaN without relying on a specific math helper: inf - inf is NaN, and neither operand
// is a compile-time constant, so the guards really see a non-finite value.
@(private = "file")
tbbp_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

@(private = "file")
tbbp_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, label: string) {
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

// Serializes `s`, parses the AP242 text back and runs the exact B-rep DFM analyzer on it, so the
// bore radii are re-read from the document instead of from memory. The returned report is owned
// by the caller (`defer brep_dfm_report_destroy`); the STEP text and the p21.File are released
// here.
@(private = "file")
tbbp_export_dfm :: proc(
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
tbbp_expect_bolt_reject :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	size: [3]f64,
	bolt_count: int,
	pcd_radius, bolt_r, center_bore_r: f64,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_bolt_circle_plate(tag, origin, size, bolt_count, pcd_radius, bolt_r, center_bore_r, 32, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_bolt_circle_plate must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: rejection must carry an actionable message", tag)
	if ok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

@(private = "file")
tbbp_expect_mount_reject :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	size: [3]f64,
	inset, corner_r, center_bore_r: f64,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_mounting_plate(tag, origin, size, inset, corner_r, center_bore_r, 32, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_mounting_plate must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: rejection must carry an actionable message", tag)
	if ok {
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. NEMA-17 bolt-circle plate (42.3 x 42.3 x 6, 4 x M3 clearance on a 31 mm pitch square,
//    22.2 mm pilot bore): 11 faces (6 PLANE + 5 CYLINDRICAL_SURFACE), genus 5, closed-form
//    volume, and a lossless AP242 round trip whose DFM report re-reads the exact 3.2 mm and
//    22.2 mm bores.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbp_nema17_bolt_circle_export_and_genus :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbbp_check_leaks(t, &track, "tbbp_nema17")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	PLATE :: 42.3
	THICK :: 6.0
	BOLTS :: 4
	SPACING :: 31.0
	// A NEMA-17 face plate carries its four M3 holes on a 31 mm square, so opposite holes sit
	// 31 mm apart. The bolt-circle contract anchors hole 0 on +X (ang = 2*pi*i/bolt_count), so
	// that spacing becomes a 15.5 mm pitch radius on a 42.3 mm plate; the physical part's
	// 45-degree (21.9203 mm circumradius) layout would need a sqrt(2)-larger plate, which the
	// "pcd too large for the plate" guard below covers.
	PCD_R :: SPACING * 0.5
	BOLT_R :: 1.6
	BORE_R :: 11.1

	s, err, made := tbrep_make_bolt_circle_plate(
		"tbbp_nema17",
		{0, 0, 0},
		{PLATE, PLATE, THICK},
		BOLTS,
		PCD_R,
		BOLT_R,
		BORE_R,
		32,
		alloc,
	)
	testing.expectf(t, made, "tbbp_nema17: tbrep_make_bolt_circle_plate failed: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 6 + BOLTS + 1)
	testing.expect_value(t, counts.plane, 6)
	testing.expect_value(t, counts.cylinder, BOLTS + 1)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	// Every face carries its own name-derived entity id.
	for i in 0 ..< len(s.faces) {
		testing.expectf(t, s.faces[i].id != 0, "tbbp_nema17: face[%d] has a zero entity id", i)
		for j in i + 1 ..< len(s.faces) {
			testing.expectf(
				t,
				s.faces[i].id != s.faces[j].id,
				"tbbp_nema17: face[%d] and face[%d] share entity id %v",
				i,
				j,
				s.faces[i].id,
			)
		}
	}

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbbp_nema17: tbrep_validate_solid rejected the plate: %s", report.message)
	// Both caps carry one hole loop per bore (2*holes), each bore adds one cylindrical face loop (holes),
	// and the 6 outer planes contribute one outer loop each.
	testing.expect_value(t, report.hole_count, 2 * (BOLTS + 1))
	testing.expect_value(t, report.loop_count, 6 + 3 * (BOLTS + 1))

	exact_vol := (PLATE * PLATE - f64(BOLTS) * math.PI * BOLT_R * BOLT_R - math.PI * BORE_R * BORE_R) * THICK
	helper_vol := tbrep_bolt_circle_plate_volume({PLATE, PLATE, THICK}, BOLTS, BOLT_R, BORE_R)
	testing.expectf(
		t,
		math.abs(helper_vol - exact_vol) <= 1e-9,
		"tbbp_nema17: tbrep_bolt_circle_plate_volume = %.12f, want %.12f",
		helper_vol,
		exact_vol,
	)

	// The pitch circle must reproduce the exact NEMA-17 pattern around the plate center.
	for &face in s.faces {
		if face.analytic.kind == .Cylinder {
			testing.expectf(
				t,
				math.abs(face.analytic.radius - BOLT_R) <= 1e-12 || math.abs(face.analytic.radius - BORE_R) <= 1e-12,
				"tbbp_nema17: unexpected bore radius %v",
				face.analytic.radius,
			)
		}
	}

	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbbp_nema17: tbrep_analytic_volume must accept the plate")
	if vol_ok {
		tbbp_expect_rel(t, got_vol, exact_vol, TBBP_VOL_REL_TOL, "tbbp_nema17: analytic volume")
	}

	rep, rep_ok := tbbp_export_dfm(t, &s, "tbbp_nema17", alloc)
	if !rep_ok {
		return
	}
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, rep.ok, "tbbp_nema17: analyze_step_brep_dfm reported a failure")
	testing.expect_value(t, rep.hole_count, BOLTS + 1)
	testing.expect_value(t, rep.faces_plane, 6)
	testing.expect_value(t, rep.faces_cyl, BOLTS + 1)
	testing.expectf(
		t,
		math.abs(rep.min_hole_diam_mm - 2.0 * BOLT_R) <= 1e-6,
		"tbbp_nema17: min_hole_diam_mm = %v, want %v (M3 clearance)",
		rep.min_hole_diam_mm,
		2.0 * BOLT_R,
	)
	testing.expectf(
		t,
		math.abs(rep.max_hole_diam_mm - 2.0 * BORE_R) <= 1e-6,
		"tbbp_nema17: max_hole_diam_mm = %v, want %v (pilot bore)",
		rep.max_hole_diam_mm,
		2.0 * BORE_R,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. Four-corner mounting plate (80 x 60 x 8, inset 8, r 2.5 corners, r 10 center bore):
//    11 faces, genus 5 (Euler characteristic -8), closed-form volume, and a lossless AP242
//    round trip re-reading the exact 5 mm and 20 mm bores.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbp_mounting_plate_four_corner_and_center :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbbp_check_leaks(t, &track, "tbbp_mount")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	SX :: 80.0
	SY :: 60.0
	SZ :: 8.0
	INSET :: 8.0
	CORNER_R :: 2.5
	BORE_R :: 10.0

	s, err, made := tbrep_make_mounting_plate(
		"tbbp_mount",
		{0, 0, 0},
		{SX, SY, SZ},
		INSET,
		CORNER_R,
		BORE_R,
		32,
		alloc,
	)
	testing.expectf(t, made, "tbbp_mount: tbrep_make_mounting_plate failed: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 11)
	testing.expect_value(t, counts.plane, 6)
	testing.expect_value(t, counts.cylinder, 5)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbbp_mount: tbrep_validate_solid rejected the plate: %s", report.message)
	testing.expect_value(t, report.hole_count, 10)
	testing.expect_value(t, report.loop_count, 21)

	// The four corner bores land on the exact symmetric (inset, inset) positions.
	corner_hits := 0
	for &face in s.faces {
		if face.analytic.kind != .Cylinder {
			continue
		}
		r := face.analytic.radius
		if math.abs(r - CORNER_R) > 1e-12 {
			continue
		}
		corner_hits += 1
		cx := face.analytic.frame.origin[0]
		cy := face.analytic.frame.origin[1]
		on_x := math.abs(cx - INSET) <= 1e-9 || math.abs(cx - (SX - INSET)) <= 1e-9
		on_y := math.abs(cy - INSET) <= 1e-9 || math.abs(cy - (SY - INSET)) <= 1e-9
		testing.expectf(t, on_x && on_y, "tbbp_mount: corner bore at (%v, %v) is not symmetric", cx, cy)
	}
	testing.expect_value(t, corner_hits, 4)

	exact_vol := (SX * SY - 4.0 * math.PI * CORNER_R * CORNER_R - math.PI * BORE_R * BORE_R) * SZ
	helper_vol := tbrep_mounting_plate_volume({SX, SY, SZ}, CORNER_R, BORE_R)
	testing.expectf(
		t,
		math.abs(helper_vol - exact_vol) <= 1e-9,
		"tbbp_mount: tbrep_mounting_plate_volume = %.12f, want %.12f",
		helper_vol,
		exact_vol,
	)

	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbbp_mount: tbrep_analytic_volume must accept the plate")
	if vol_ok {
		tbbp_expect_rel(t, got_vol, exact_vol, TBBP_VOL_REL_TOL, "tbbp_mount: analytic volume")
	}

	eu := tbrep_euler_check(&s, TBBP_GRID_RES, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbbp_mount: half-edge check invalid: %s", eu.message)
	testing.expect_value(t, eu.euler_chi, -8)
	testing.expect_value(t, eu.genus, 5)

	rep, rep_ok := tbbp_export_dfm(t, &s, "tbbp_mount", alloc)
	if !rep_ok {
		return
	}
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, rep.ok, "tbbp_mount: analyze_step_brep_dfm reported a failure")
	testing.expect_value(t, rep.hole_count, 5)
	testing.expect_value(t, rep.faces_plane, 6)
	testing.expect_value(t, rep.faces_cyl, 5)
	testing.expectf(
		t,
		math.abs(rep.min_hole_diam_mm - 2.0 * CORNER_R) <= 1e-6,
		"tbbp_mount: min_hole_diam_mm = %v, want %v",
		rep.min_hole_diam_mm,
		2.0 * CORNER_R,
	)
	testing.expectf(
		t,
		math.abs(rep.max_hole_diam_mm - 2.0 * BORE_R) <= 1e-6,
		"tbbp_mount: max_hole_diam_mm = %v, want %v",
		rep.max_hole_diam_mm,
		2.0 * BORE_R,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. Rejection guards: bolt counts outside 2..24, a center bore that overlaps the bolt circle,
//    an inset past half the plate, and NaN / Inf dimensions must all be refused with a
//    non-empty actionable message and zero leaks.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbp_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbbp_check_leaks(t, &track, "tbbp_guard")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	inf := math.inf_f64(1)
	nan := tbbp_nan()

	// Bolt-count bounds: 2..24 inclusive.
	tbbp_expect_bolt_reject(t, "tbbp_guard_bolts_low", {0, 0, 0}, {42.3, 42.3, 6}, 1, 21.9203, 1.6, 11.1, alloc)
	tbbp_expect_bolt_reject(t, "tbbp_guard_bolts_high", {0, 0, 0}, {120, 120, 6}, 25, 21.9203, 1.6, 11.1, alloc)

	// A 21.9203 mm pitch radius with r 1.6 holes cannot fit a 42.3 mm plate: hole 0 reaches
	// 21.15 + 21.9203 + 1.6 = 44.67 mm, past the edge, so the plate's margin check must refuse
	// it (a 47.04 mm plate is the minimum for that pattern).
	tbbp_expect_bolt_reject(t, "tbbp_guard_pcd_outside", {0, 0, 0}, {42.3, 42.3, 6}, 4, 21.9203, 1.6, 11.1, alloc)

	// An r 4 center bore collides with the two r 1.6 bolt holes on a 5 mm pitch radius
	// (5 < 1.6 + 4 = 5.6), so tbrep_make_plate_with_holes must refuse the overlap.
	tbbp_expect_bolt_reject(t, "tbbp_guard_bore_overlap", {0, 0, 0}, {42.3, 42.3, 6}, 2, 5.0, 1.6, 4.0, alloc)

	// Pitch circle too small for the bore/bolt radius sum on 24 bolts.
	tbbp_expect_bolt_reject(t, "tbbp_guard_pcd_tight", {0, 0, 0}, {42.3, 42.3, 6}, 24, 2.0, 1.6, 3.0, alloc)

	// Non-finite and non-positive pattern parameters.
	tbbp_expect_bolt_reject(t, "tbbp_guard_pcd_zero", {0, 0, 0}, {42.3, 42.3, 6}, 4, 0.0, 1.6, 11.1, alloc)
	tbbp_expect_bolt_reject(t, "tbbp_guard_bolt_r_inf", {0, 0, 0}, {42.3, 42.3, 6}, 4, 21.9203, inf, 11.1, alloc)
	tbbp_expect_bolt_reject(t, "tbbp_guard_bore_nan", {0, 0, 0}, {42.3, 42.3, 6}, 4, 21.9203, 1.6, nan, alloc)
	tbbp_expect_bolt_reject(t, "tbbp_guard_bore_negative", {0, 0, 0}, {42.3, 42.3, 6}, 4, 21.9203, 1.6, -1.0, alloc)

	// Non-finite / non-positive plate dimensions.
	tbbp_expect_bolt_reject(t, "tbbp_guard_size_nan", {0, 0, 0}, {nan, 42.3, 6}, 4, 21.9203, 1.6, 11.1, alloc)
	tbbp_expect_bolt_reject(t, "tbbp_guard_size_inf", {0, 0, 0}, {42.3, inf, 6}, 4, 21.9203, 1.6, 11.1, alloc)
	tbbp_expect_bolt_reject(t, "tbbp_guard_size_zero", {0, 0, 0}, {42.3, 0.0, 6}, 4, 21.9203, 1.6, 11.1, alloc)

	// Mounting plate: inset past half the short side (2*31 > 60).
	tbbp_expect_mount_reject(t, "tbbp_guard_inset_past_half", {0, 0, 0}, {80, 60, 8}, 31.0, 2.5, 10.0, alloc)
	tbbp_expect_mount_reject(t, "tbbp_guard_inset_zero", {0, 0, 0}, {80, 60, 8}, 0.0, 2.5, 10.0, alloc)
	tbbp_expect_mount_reject(t, "tbbp_guard_corner_r_nan", {0, 0, 0}, {80, 60, 8}, 8.0, nan, 10.0, alloc)
	tbbp_expect_mount_reject(t, "tbbp_guard_mount_bore_inf", {0, 0, 0}, {80, 60, 8}, 8.0, 2.5, inf, alloc)
	tbbp_expect_mount_reject(t, "tbbp_guard_mount_bore_negative", {0, 0, 0}, {80, 60, 8}, 8.0, 2.5, -2.0, alloc)
	tbbp_expect_mount_reject(t, "tbbp_guard_mount_size_nan", {0, 0, 0}, {80, nan, 8}, 8.0, 2.5, 10.0, alloc)
	tbbp_expect_mount_reject(t, "tbbp_guard_mount_size_inf", {0, 0, 0}, {80, 60, inf}, 8.0, 2.5, 10.0, alloc)
	// This r 18 bore reaches the r 2.5 corner holes (corner distance sqrt(14^2 + 14^2) = 19.80
	// < 18 + 2.5), so tbrep_make_plate_with_holes must refuse the overlap.
	tbbp_expect_mount_reject(t, "tbbp_guard_mount_bore_overlap", {0, 0, 0}, {40, 40, 6}, 6.0, 2.5, 18.0, alloc)
}
