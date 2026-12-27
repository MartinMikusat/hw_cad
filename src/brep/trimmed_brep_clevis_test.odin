package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"

// Role: Regression tests for the U-clevis / double-ear yoke bracket primitive
//       (tbrep_make_clevis and its closed-form tbrep_clevis_volume helper): exact 12-face
//       census (10 PLANE + 2 coaxial inward CYLINDRICAL_SURFACE pin bores), structural
//       validity, CW pin-bore trim loops placed in each ear wall's own UV frame, closed-form
//       and 128-segment converged volume, and a lossless AP242 export -> p21.parse ->
//       analyze_step_brep_dfm round trip re-reading the exact 10 mm pin bore, plus the
//       rejection guards.
// Wiring: tbrep_make_clevis (trimmed_brep_clevis.odin) -> tbrep_validate_solid /
//         tbrep_analytic_volume -> export_tbrep_solid_step -> p21.parse ->
//         analyze_step_brep_dfm.
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its
//         FIRST defer, so all solids, reports and STEP buffers must be released inside the
//         body.

// Relative tolerance for the exact analytic volume of the tessellated trim loops: the pin
// bores are inscribed `segs`-gons, so the residual is second order in the loop sagitta and
// stays far below 1e-3 relative for these brackets.
TBCLEV_VOL_REL_TOL :: 1e-3

@(private = "file")
tbcl_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator, tag: string) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v allocated at %v", tag, entry.memory, entry.location)
	}
}

// Runtime NaN without relying on a specific math helper: inf - inf is NaN, and neither
// operand is a compile-time constant, so the guards really see a non-finite value.
@(private = "file")
tbcl_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

@(private = "file")
tbcl_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, label: string) {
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

// Serializes `s`, parses the AP242 text back and runs the exact B-rep DFM analyzer on it, so
// the pin-bore radii are re-read from the document instead of from memory. The returned
// report is owned by the caller (`defer brep_dfm_report_destroy`); the STEP text and the
// p21.File are released here.
@(private = "file")
tbcl_export_dfm :: proc(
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

// Rejects `origin`/`width`/`depth`/`base_h`/`ear_h`/`wall_t`/`pin_r`/`segs` with a non-empty
// actionable message. A guard regression still destroys the returned solid so the leak check
// reports the real defect instead of a phantom allocation.
@(private = "file")
tbcl_expect_reject :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	width, depth, base_h, ear_h, wall_t, pin_r: f64,
	segs: int,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_clevis(tag, origin, width, depth, base_h, ear_h, wall_t, pin_r, segs, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_clevis must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: rejection must carry an actionable message", tag)
	if ok {
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. U-clevis 30 x 40 x (8 base + 24 ears), 6 mm ear walls, r 5 horizontal pin bores:
//    12 faces (10 PLANE + 2 CYLINDRICAL_SURFACE), genus 2 (one through-bore per ear),
//    closed-form volume, 128-segment convergence, and a lossless AP242 round trip whose DFM
//    report re-reads both exact 10 mm pin bores.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbclev_exact_export_and_dfm :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbcl_check_leaks(t, &track, "tbclev_exact")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	WIDTH :: 30.0
	DEPTH :: 40.0
	BASE_H :: 8.0
	EAR_H :: 24.0
	WALL_T :: 6.0
	PIN_R :: 5.0
	SEGS :: 32

	s, err, made := tbrep_make_clevis(
		"tbclev_exact",
		{0, 0, 0},
		WIDTH,
		DEPTH,
		BASE_H,
		EAR_H,
		WALL_T,
		PIN_R,
		SEGS,
		alloc,
	)
	testing.expectf(t, made, "tbclev_exact: tbrep_make_clevis failed: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 12)
	testing.expect_value(t, counts.plane, 10)
	testing.expect_value(t, counts.cylinder, 2)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	// Every face carries its own name-derived entity id.
	for i in 0 ..< len(s.faces) {
		testing.expectf(t, s.faces[i].id != 0, "tbclev_exact: face[%d] has a zero entity id", i)
		for j in i + 1 ..< len(s.faces) {
			testing.expectf(
				t,
				s.faces[i].id != s.faces[j].id,
				"tbclev_exact: face[%d] and face[%d] share entity id %v",
				i,
				j,
				s.faces[i].id,
			)
		}
	}

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbclev_exact: tbrep_validate_solid rejected the clevis: %s", report.message)
	testing.expect_value(t, report.face_count, 12)
	// One CW pin-bore trim loop on each of the four ear walls.
	testing.expect_value(t, report.hole_count, 4)
	testing.expect_value(t, report.loop_count, 16)

	// The two pin bores are coaxial inward cylinders of radius pin_r along +Y, one through
	// each ear wall.
	bores := 0
	for &face in s.faces {
		if face.analytic.kind != .Cylinder {
			continue
		}
		bores += 1
		fr := face.analytic.frame
		testing.expectf(t, !face.same_sense, "tbclev_exact: pin bore must be an inward (same_sense=false) cylinder")
		testing.expectf(
			t,
			math.abs(face.analytic.radius - PIN_R) <= 1e-12,
			"tbclev_exact: pin bore radius %v, want %v",
			face.analytic.radius,
			PIN_R,
		)
		testing.expectf(
			t,
			math.abs(fr.z_dir[1] - 1.0) <= 1e-12 && math.abs(fr.x_dir[0] - 1.0) <= 1e-12,
			"tbclev_exact: pin bore axis %v / x_dir %v, want {0, 1, 0} / {1, 0, 0}",
			fr.z_dir,
			fr.x_dir,
		)
		testing.expectf(
			t,
			math.abs(fr.origin[0] - WIDTH * 0.5) <= 1e-12 && math.abs(fr.origin[2] - (BASE_H + EAR_H * 0.5)) <= 1e-12,
			"tbclev_exact: pin bore origin %v is not centred on (%v, ., %v)",
			fr.origin,
			WIDTH * 0.5,
			BASE_H + EAR_H * 0.5,
		)
		on_ear := math.abs(fr.origin[1]) <= 1e-12 || math.abs(fr.origin[1] - (DEPTH - WALL_T)) <= 1e-12
		testing.expectf(t, on_ear, "tbclev_exact: pin bore starts at y = %v, want 0 or %v", fr.origin[1], DEPTH - WALL_T)
		testing.expectf(
			t,
			math.abs(face.v_max - face.v_min - WALL_T) <= 1e-12,
			"tbclev_exact: pin bore axial span %v, want the ear wall thickness %v",
			face.v_max - face.v_min,
			WALL_T,
		)
	}
	testing.expect_value(t, bores, 2)

	// Each pin-bore trim loop is CW in its ear wall's exact UV frame and maps back onto the
	// shared pin axis (x = width/2, z = base_h + ear_h/2) on one of the four wall planes.
	hole_loops := 0
	for &face in s.faces {
		if face.analytic.kind != .Plane {
			continue
		}
		fr := face.analytic.frame
		for lp in face.loops {
			if lp.is_outer {
				continue
			}
			hole_loops += 1
			cu, cv, area := f64(0), f64(0), f64(0)
			n := len(lp.uv_pts)
			for i in 0 ..< n {
				p := lp.uv_pts[i]
				q := lp.uv_pts[(i + 1) % n]
				cu += p[0]
				cv += p[1]
				area += p[0] * q[1] - q[0] * p[1]
			}
			cu /= f64(n)
			cv /= f64(n)
			testing.expectf(t, area < 0, "tbclev_exact: pin-bore trim loop is not CW in its face UV frame (signed area %v)", area)
			wx := fr.origin[0] + cu * fr.x_dir[0] + cv * fr.y_dir[0]
			wy := fr.origin[1] + cu * fr.x_dir[1] + cv * fr.y_dir[1]
			wz := fr.origin[2] + cu * fr.x_dir[2] + cv * fr.y_dir[2]
			testing.expectf(
				t,
				math.abs(wx - WIDTH * 0.5) <= 1e-9 && math.abs(wz - (BASE_H + EAR_H * 0.5)) <= 1e-9,
				"tbclev_exact: pin-bore trim loop centre (%v, %v, %v) is not on the pin axis (x=%v, z=%v)",
				wx,
				wy,
				wz,
				WIDTH * 0.5,
				BASE_H + EAR_H * 0.5,
			)
			on_ear := math.abs(wy) <= 1e-9 ||
				math.abs(wy - WALL_T) <= 1e-9 ||
				math.abs(wy - (DEPTH - WALL_T)) <= 1e-9 ||
				math.abs(wy - DEPTH) <= 1e-9
			testing.expectf(t, on_ear, "tbclev_exact: pin-bore trim loop sits at y = %v, outside the four ear walls", wy)
		}
	}
	testing.expect_value(t, hole_loops, 4)

	exact_vol := WIDTH * DEPTH * BASE_H + 2.0 * WIDTH * WALL_T * EAR_H - 2.0 * math.PI * PIN_R * PIN_R * WALL_T
	helper_vol := tbrep_clevis_volume(WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, PIN_R)
	testing.expectf(
		t,
		math.abs(helper_vol - exact_vol) <= 1e-9,
		"tbclev_exact: tbrep_clevis_volume = %.12f, want %.12f",
		helper_vol,
		exact_vol,
	)

	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbclev_exact: tbrep_analytic_volume must accept the clevis")
	if vol_ok {
		tbcl_expect_rel(t, got_vol, exact_vol, TBCLEV_VOL_REL_TOL, "tbclev_exact: 32-segment analytic volume")
	}

	// 128-segment pin-bore loops must converge onto the exact circular closed form.
	hi, hi_err, hi_made := tbrep_make_clevis(
		"tbclev_exact_hi",
		{0, 0, 0},
		WIDTH,
		DEPTH,
		BASE_H,
		EAR_H,
		WALL_T,
		PIN_R,
		128,
		alloc,
	)
	testing.expectf(t, hi_made, "tbclev_exact: 128-segment refinement failed: %s", hi_err)
	if hi_made {
		hi_vol, hi_ok := tbrep_analytic_volume(&hi)
		testing.expect(t, hi_ok, "tbclev_exact: tbrep_analytic_volume must accept the 128-segment clevis")
		if hi_ok {
			tbcl_expect_rel(t, hi_vol, exact_vol, 1e-3, "tbclev_exact: 128-segment analytic volume")
		}
		tbrep_destroy(&hi)
	}

	rep, rep_ok := tbcl_export_dfm(t, &s, "tbclev_exact", alloc)
	if !rep_ok {
		return
	}
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, rep.ok, "tbclev_exact: analyze_step_brep_dfm reported a failure")
	testing.expect_value(t, rep.faces_total, 12)
	testing.expect_value(t, rep.faces_plane, 10)
	testing.expect_value(t, rep.faces_cyl, 2)
	testing.expect_value(t, rep.faces_bspline, 0)
	testing.expect_value(t, rep.hole_count, 2)
	testing.expectf(
		t,
		math.abs(rep.min_hole_diam_mm - 2.0 * PIN_R) <= 1e-6,
		"tbclev_exact: min_hole_diam_mm = %v, want %v (pin bore)",
		rep.min_hole_diam_mm,
		2.0 * PIN_R,
	)
	testing.expectf(
		t,
		math.abs(rep.max_hole_diam_mm - 2.0 * PIN_R) <= 1e-6,
		"tbclev_exact: max_hole_diam_mm = %v, want %v (pin bore)",
		rep.max_hole_diam_mm,
		2.0 * PIN_R,
	)
	// Along the caller's +Z pull axis the four ear walls and both end caps are vertical, so
	// the exact optimal cardinal axis must never be worse than it.
	testing.expectf(
		t,
		rep.best_zero_draft_planes <= rep.zero_draft_planes,
		"tbclev_exact: best_zero_draft_planes=%d exceeds zero_draft_planes=%d along pull axis {0, 0, 1}",
		rep.best_zero_draft_planes,
		rep.zero_draft_planes,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. Rejection guards: an oversized pin bore, ear walls that consume the depth, NaN / Inf
//    dimensions, zero or negative extents, and too few pin-bore segments must all be refused
//    with a non-empty actionable message and zero leaks. The closed-form volume helper must
//    agree with every rejection (returning 0).
// ---------------------------------------------------------------------------------------------

@(test)
test_tbclev_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbcl_check_leaks(t, &track, "tbclev_guard")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	inf := math.inf_f64(1)
	nan := tbcl_nan()

	WIDTH :: 30.0
	DEPTH :: 40.0
	BASE_H :: 8.0
	EAR_H :: 24.0
	WALL_T :: 6.0
	PIN_R :: 5.0
	SEGS :: 32

	// A r 14 pin bore does not fit the 24 mm ears (needs pin_r < 12 with margin).
	tbcl_expect_reject(t, "tbclev_guard_pin_big", {0, 0, 0}, WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, 14.0, SEGS, alloc)
	// 2 * 20 = 40 mm of ear walls consume the 40 mm depth, leaving no channel.
	tbcl_expect_reject(t, "tbclev_guard_walls_deep", {0, 0, 0}, WIDTH, 40.0, BASE_H, EAR_H, 20.0, PIN_R, SEGS, alloc)
	// Ear walls exactly half the depth are still refused (2*wall_t must stay below depth).
	tbcl_expect_reject(t, "tbclev_guard_walls_half", {0, 0, 0}, WIDTH, 12.0, BASE_H, EAR_H, WALL_T, PIN_R, SEGS, alloc)

	// Non-finite dimensions and origins.
	tbcl_expect_reject(t, "tbclev_guard_width_inf", {0, 0, 0}, inf, DEPTH, BASE_H, EAR_H, WALL_T, PIN_R, SEGS, alloc)
	tbcl_expect_reject(t, "tbclev_guard_ear_nan", {0, 0, 0}, WIDTH, DEPTH, BASE_H, nan, WALL_T, PIN_R, SEGS, alloc)
	tbcl_expect_reject(t, "tbclev_guard_pin_inf", {0, 0, 0}, WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, inf, SEGS, alloc)
	tbcl_expect_reject(t, "tbclev_guard_wall_nan", {0, 0, 0}, WIDTH, DEPTH, BASE_H, EAR_H, nan, PIN_R, SEGS, alloc)
	tbcl_expect_reject(t, "tbclev_guard_origin_nan", {nan, 0, 0}, WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, PIN_R, SEGS, alloc)
	tbcl_expect_reject(t, "tbclev_guard_origin_inf", {0, 0, inf}, WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, PIN_R, SEGS, alloc)

	// Zero and negative extents.
	tbcl_expect_reject(t, "tbclev_guard_width_zero", {0, 0, 0}, 0.0, DEPTH, BASE_H, EAR_H, WALL_T, PIN_R, SEGS, alloc)
	tbcl_expect_reject(t, "tbclev_guard_base_negative", {0, 0, 0}, WIDTH, DEPTH, -4.0, EAR_H, WALL_T, PIN_R, SEGS, alloc)
	tbcl_expect_reject(t, "tbclev_guard_pin_zero", {0, 0, 0}, WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, 0.0, SEGS, alloc)
	tbcl_expect_reject(t, "tbclev_guard_depth_negative", {0, 0, 0}, WIDTH, -DEPTH, BASE_H, EAR_H, WALL_T, PIN_R, SEGS, alloc)

	// Pin-bore loop resolution floor is 8 segments.
	tbcl_expect_reject(t, "tbclev_guard_segs_low", {0, 0, 0}, WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, PIN_R, 4, alloc)

	// The closed-form helper agrees with every rejection by returning 0.
	testing.expect_value(t, tbrep_clevis_volume(WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, 14.0), 0.0)
	testing.expect_value(t, tbrep_clevis_volume(WIDTH, DEPTH, BASE_H, EAR_H, 20.0, PIN_R), 0.0)
	testing.expect_value(t, tbrep_clevis_volume(inf, DEPTH, BASE_H, EAR_H, WALL_T, PIN_R), 0.0)
	testing.expect_value(t, tbrep_clevis_volume(WIDTH, DEPTH, BASE_H, nan, WALL_T, PIN_R), 0.0)
	testing.expect_value(t, tbrep_clevis_volume(0.0, DEPTH, BASE_H, EAR_H, WALL_T, PIN_R), 0.0)
	testing.expect_value(t, tbrep_clevis_volume(WIDTH, DEPTH, BASE_H, EAR_H, WALL_T, 0.0), 0.0)
}
