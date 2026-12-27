package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Regression tests for the analytic stepped-shaft and slotted-plate primitives
//       (tbrep_make_stepped_shaft / tbrep_make_slotted_plate and the closed-form
//       tbrep_stepped_shaft_volume helper): exact face census, structural validity, volume
//       against the closed forms, STEP export -> p21.parse -> tessellate_step_file round
//       trips, Euler characteristic / genus, transform invariance, and the rejection guards.
// Wiring: tbrep_make_stepped_shaft / tbrep_make_slotted_plate -> tbrep_validate_solid /
//         tbrep_analytic_volume / tbrep_euler_check / tbrep_translate / tbrep_rotate_z ->
//         export_tbrep_solid_step -> p21.parse -> tessellate_step_file (STEP round trip).
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its
//         FIRST defer, so all solids/meshes/STEP buffers must be released inside the body.

// Isoline resolution for the STEP round trips: keeps the tessellation fast while the
// curved shaft stages still resolve into triangles.
TBSH_GRID_RES :: 16

// Segments of the stepped-shaft caps/shoulders (and the matching Euler half-edge grid).
TBSH_SHAFT_SEGS :: 32

@(private = "file")
tbsh_begin_tracking :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Must stay the first registered defer of a @(test): later defers destroy the solids, meshes
// and STEP documents so the live allocation map is empty when it is inspected.
@(private = "file")
tbsh_check_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) {
	for _, entry in tracker.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
	}
	for entry in tracker.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v allocated at %v", tag, entry.memory, entry.location)
	}
}

// Runtime NaN without depending on a specific math helper: inf - inf is NaN, and neither
// side is a compile-time constant, so the guards really see a non-finite value.
@(private = "file")
tbsh_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

// Serializes `s`, parses the AP242 document back and tessellates every face. The returned
// mesh is owned by the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are
// released here. `stats` is returned even if `ok` is false so callers can inspect counts.
@(private = "file")
tbsh_export_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}
	testing.expectf(t, exported, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !exported {
		return {}, {}, false
	}

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, {}, false
	}

	tess_ok: bool
	m, stats, tess_ok = tessellate_step_file(&f, grid, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		mesh.mesh_destroy(&m)
		return {}, stats, false
	}
	return m, stats, true
}

@(private = "file")
tbsh_expect_shaft_reject :: proc(
	t: ^testing.T,
	tag: string,
	name: string,
	origin: [3]f64,
	r1, h1, r2, h2, r3, h3: f64,
	alloc: mem.Allocator,
) {
	s, ok := tbrep_make_stepped_shaft(name, origin, r1, h1, r2, h2, r3, h3, TBSH_SHAFT_SEGS, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_stepped_shaft must reject this input", tag)
	if ok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

@(private = "file")
tbsh_expect_plate_reject :: proc(
	t: ^testing.T,
	tag: string,
	name: string,
	origin: [3]f64,
	w, d, h: f64,
	sx, sy, sw, sd: f64,
	alloc: mem.Allocator,
) {
	s, ok := tbrep_make_slotted_plate(name, origin, w, d, h, sx, sy, sw, sd, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_slotted_plate must reject this input", tag)
	if ok {
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Stepped shaft: 7 analytic faces (4 PLANE + 3 CYLINDRICAL_SURFACE), exact closed-form
//    volume helper, analytic volume within 0.2% of the ideal formula, STEP round trip with
//    faces_skipped == 0, and a genus-0 (chi = 2) Euler check.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsh_stepped_shaft_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbsh_begin_tracking(&track)
	defer {
		tbsh_check_leaks(t, &track, "tbsh_shaft")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	r1, h1 := 15.0, 10.0
	r2, h2 := 10.0, 20.0
	r3, h3 := 6.0, 12.0

	s, made := tbrep_make_stepped_shaft("tbsh_shaft", {0, 0, 0}, r1, h1, r2, h2, r3, h3, TBSH_SHAFT_SEGS, alloc)
	testing.expect(t, made, "tbrep_make_stepped_shaft must accept r1=15,h1=10, r2=10,h2=20, r3=6,h3=12")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 7)
	testing.expect_value(t, counts.plane, 4)
	testing.expect_value(t, counts.cylinder, 3)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbsh_shaft: tbrep_validate_solid rejected the stepped shaft: %s", report.message)

	exact_vol := math.PI * (r1 * r1 * h1 + r2 * r2 * h2 + r3 * r3 * h3)
	helper_vol := tbrep_stepped_shaft_volume(r1, h1, r2, h2, r3, h3)
	testing.expectf(
		t,
		math.abs(helper_vol - exact_vol) <= 1e-9,
		"tbsh_shaft: tbrep_stepped_shaft_volume = %v, want %v",
		helper_vol,
		exact_vol,
	)

	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbsh_shaft: tbrep_analytic_volume must accept the stepped shaft")
	if vol_ok {
		// The annular caps/shoulders contribute the inscribed 32-gon chord area while the
		// three outward cylinders contribute exact full turns, so the chorded analytic volume
		// is pi * (chord + 2) / 3 * (r1^2*h1 + r2^2*h2 + r3^2*h3) with chord = n/(2*pi)*sin(2*pi/n).
		n := f64(TBSH_SHAFT_SEGS)
		chord := (n / (2.0 * math.PI)) * math.sin(2.0 * math.PI / n)
		want_chorded := math.PI * (chord + 2.0) / 3.0 * (r1 * r1 * h1 + r2 * r2 * h2 + r3 * r3 * h3)
		testing.expectf(
			t,
			math.abs(got_vol - want_chorded) <= 1e-7,
			"tbsh_shaft: analytic volume %.9f != chorded 32-gon volume %.9f",
			got_vol,
			want_chorded,
		)
	}

	// A 32-gon inscribed cap loses 0.2138% of the circular area, just above the 0.2% budget,
	// so the ideal-volume budget is asserted on the same shaft at 64 segments (0.0535% loss).
	s_fine, fine_ok := tbrep_make_stepped_shaft("tbsh_shaft_fine", {0, 0, 0}, r1, h1, r2, h2, r3, h3, 64, alloc)
	testing.expect(t, fine_ok, "tbrep_make_stepped_shaft must accept the 64-segment shaft")
	if fine_ok {
		defer tbrep_destroy(&s_fine)
		testing.expect_value(t, len(s_fine.faces), 7)
		fine_vol, fine_vol_ok := tbrep_analytic_volume(&s_fine)
		testing.expect(t, fine_vol_ok, "tbsh_shaft: tbrep_analytic_volume must accept the 64-segment shaft")
		if fine_vol_ok {
			rel := math.abs(fine_vol - exact_vol) / exact_vol
			testing.expectf(
				t,
				rel < 0.002,
				"tbsh_shaft: 64-segment analytic volume %.6f deviates %v from exact %.6f (limit 0.002)",
				fine_vol,
				rel,
				exact_vol,
			)
		}
	}

	eu := tbrep_euler_check(&s, TBSH_SHAFT_SEGS, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbsh_shaft: euler check invalid: %s", eu.message)
	testing.expect_value(t, eu.euler_chi, 2)
	testing.expect_value(t, eu.genus, 0)

	m, stats, rt_ok := tbsh_export_roundtrip(t, &s, TBSH_GRID_RES, "tbsh_shaft", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 7)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 4)
	testing.expect_value(t, stats.faces_cyl, 3)
	testing.expectf(t, m.tri_count > 0, "tbsh_shaft: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 2. Slotted plate: 60 x 40 x 8 plate with a 30 x 16 through-slot at {15, 12} -> 10 analytic
//    PLANE faces, exact volume within 1e-9, STEP round trip with faces_skipped == 0, and a
//    genus-1 (chi = 0) Euler check.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsh_slotted_plate_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbsh_begin_tracking(&track)
	defer {
		tbsh_check_leaks(t, &track, "tbsh_plate")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	w, d, h := 60.0, 40.0, 8.0
	sx, sy, sw, sd := 15.0, 12.0, 30.0, 16.0

	s, made := tbrep_make_slotted_plate("tbsh_plate", {0, 0, 0}, w, d, h, sx, sy, sw, sd, alloc)
	testing.expect(t, made, "tbrep_make_slotted_plate must accept a 60x40x8 plate with a 30x16 slot at {15, 12}")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 10)
	testing.expect_value(t, counts.plane, 10)
	testing.expect_value(t, counts.cylinder, 0)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbsh_plate: tbrep_validate_solid rejected the slotted plate: %s", report.message)

	exact_vol := (w * d - sw * sd) * h
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbsh_plate: tbrep_analytic_volume must accept the slotted plate")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - exact_vol) <= 1e-9,
			"tbsh_plate: analytic volume %.12f != exact %.12f",
			got_vol,
			exact_vol,
		)
	}

	eu := tbrep_euler_check(&s, 16, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbsh_plate: euler check invalid: %s", eu.message)
	testing.expect_value(t, eu.euler_chi, 0)
	testing.expect_value(t, eu.genus, 1)

	m, stats, rt_ok := tbsh_export_roundtrip(t, &s, TBSH_GRID_RES, "tbsh_plate", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 10)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 10)
	testing.expect_value(t, stats.faces_cyl, 0)
	testing.expectf(t, m.tri_count > 0, "tbsh_plate: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 3. Transform invariance: translating and rotating an offset stepped shaft keeps 7 faces, a
//    valid shell, the analytic volume within 1e-8, and a clean STEP round trip.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsh_offset_and_transformed :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbsh_begin_tracking(&track)
	defer {
		tbsh_check_leaks(t, &track, "tbsh_shaft_xform")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	r1, h1 := 15.0, 10.0
	r2, h2 := 10.0, 20.0
	r3, h3 := 6.0, 12.0

	s, made := tbrep_make_stepped_shaft("tbsh_shaft_xform", {3, -4, 5}, r1, h1, r2, h2, r3, h3, TBSH_SHAFT_SEGS, alloc)
	testing.expect(t, made, "tbrep_make_stepped_shaft must accept the offset shaft before transforming it")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	before_vol, before_ok := tbrep_analytic_volume(&s)
	testing.expect(t, before_ok, "tbsh_shaft_xform: tbrep_analytic_volume must succeed before transforming")

	testing.expect(t, tbrep_translate(&s, {10.0, -5.0, 4.0}), "tbsh_shaft_xform: tbrep_translate must accept the shaft")
	testing.expect(t, tbrep_rotate_z(&s, math.PI * 0.25), "tbsh_shaft_xform: tbrep_rotate_z must accept the shaft")

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 7)
	testing.expect_value(t, counts.plane, 4)
	testing.expect_value(t, counts.cylinder, 3)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbsh_shaft_xform: tbrep_validate_solid rejected the transformed shaft: %s", report.message)

	after_vol, after_ok := tbrep_analytic_volume(&s)
	testing.expect(t, after_ok, "tbsh_shaft_xform: tbrep_analytic_volume must succeed after transforming")
	if before_ok && after_ok {
		testing.expectf(
			t,
			math.abs(after_vol - before_vol) <= 1e-8,
			"tbsh_shaft_xform: transformed volume %.12f != baseline %.12f (+-1e-8)",
			after_vol,
			before_vol,
		)
	}

	m, stats, rt_ok := tbsh_export_roundtrip(t, &s, TBSH_GRID_RES, "tbsh_shaft_xform", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 7)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 4)
	testing.expect_value(t, stats.faces_cyl, 3)
	testing.expectf(t, m.tri_count > 0, "tbsh_shaft_xform: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 4. Guards: non-decreasing shaft radii, a slot protruding past / touching the plate edge,
//    zero/negative dimensions, and non-finite inputs must all be rejected without leaking.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsh_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbsh_begin_tracking(&track)
	defer {
		tbsh_check_leaks(t, &track, "tbsh_guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nan := tbsh_nan()
	testing.expectf(t, math.is_nan(nan), "the NaN probe must really produce NaN, got %v", nan)

	origin := [3]f64{0, 0, 0}

	// Stepped shaft radius ordering: r2 >= r1 and r3 >= r2.
	tbsh_expect_shaft_reject(t, "shaft_r2_eq_r1", "tbsh_bad_r2_eq_r1", origin, 10, 10, 10, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_r2_gt_r1", "tbsh_bad_r2_gt_r1", origin, 10, 10, 12, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_r3_eq_r2", "tbsh_bad_r3_eq_r2", origin, 15, 10, 10, 20, 10, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_r3_gt_r2", "tbsh_bad_r3_gt_r2", origin, 15, 10, 10, 20, 12, 12, alloc)

	// Stepped shaft zero / negative radii and heights.
	tbsh_expect_shaft_reject(t, "shaft_zero_r1", "tbsh_bad_r1_0", origin, 0, 10, 10, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_neg_r2", "tbsh_bad_r2_neg", origin, 15, 10, -10, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_zero_r3", "tbsh_bad_r3_0", origin, 15, 10, 10, 20, 0, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_zero_h1", "tbsh_bad_h1_0", origin, 15, 0, 10, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_neg_h2", "tbsh_bad_h2_neg", origin, 15, 10, 10, -20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_zero_h3", "tbsh_bad_h3_0", origin, 15, 10, 10, 20, 6, 0, alloc)

	// Stepped shaft non-finite origin, radii and heights.
	tbsh_expect_shaft_reject(t, "shaft_nan_origin_x", "tbsh_bad_ox", {nan, 0, 0}, 15, 10, 10, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_nan_origin_z", "tbsh_bad_oz", {0, 0, nan}, 15, 10, 10, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_nan_r1", "tbsh_bad_r1_nan", origin, nan, 10, 10, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_nan_r2", "tbsh_bad_r2_nan", origin, 15, 10, nan, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_nan_r3", "tbsh_bad_r3_nan", origin, 15, 10, 10, 20, nan, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_nan_h1", "tbsh_bad_h1_nan", origin, 15, nan, 10, 20, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_nan_h2", "tbsh_bad_h2_nan", origin, 15, 10, 10, nan, 6, 12, alloc)
	tbsh_expect_shaft_reject(t, "shaft_nan_h3", "tbsh_bad_h3_nan", origin, 15, 10, 10, 20, 6, nan, alloc)

	// Slotted plate: slot touching / protruding past the plate edge on the +X and +Y sides.
	tbsh_expect_plate_reject(t, "plate_slot_touch_plus_x", "tbsh_bad_px_eq", origin, 60, 40, 8, 15, 12, 45, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_slot_past_plus_x", "tbsh_bad_px_gt", origin, 60, 40, 8, 15, 12, 46, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_slot_touch_plus_y", "tbsh_bad_py_eq", origin, 60, 40, 8, 15, 12, 30, 28, alloc)
	tbsh_expect_plate_reject(t, "plate_slot_past_plus_y", "tbsh_bad_py_gt", origin, 60, 40, 8, 15, 12, 30, 29, alloc)
	tbsh_expect_plate_reject(t, "plate_slot_at_zero_x", "tbsh_bad_sx0", origin, 60, 40, 8, 0, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_slot_neg_sx", "tbsh_bad_sxn", origin, 60, 40, 8, -5, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_slot_at_zero_y", "tbsh_bad_sy0", origin, 60, 40, 8, 15, 0, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_slot_neg_sy", "tbsh_bad_syn", origin, 60, 40, 8, 15, -5, 30, 16, alloc)

	// Slotted plate zero / negative slot size and plate dimensions.
	tbsh_expect_plate_reject(t, "plate_zero_sw", "tbsh_bad_sw0", origin, 60, 40, 8, 15, 12, 0, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_neg_sw", "tbsh_bad_swn", origin, 60, 40, 8, 15, 12, -30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_zero_sd", "tbsh_bad_sd0", origin, 60, 40, 8, 15, 12, 30, 0, alloc)
	tbsh_expect_plate_reject(t, "plate_neg_sd", "tbsh_bad_sdn", origin, 60, 40, 8, 15, 12, 30, -16, alloc)
	tbsh_expect_plate_reject(t, "plate_zero_w", "tbsh_bad_w0", origin, 0, 40, 8, 15, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_neg_d", "tbsh_bad_dn", origin, 60, -40, 8, 15, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_zero_h", "tbsh_bad_h0", origin, 60, 40, 0, 15, 12, 30, 16, alloc)

	// Slotted plate non-finite origin, plate dimensions and slot parameters.
	tbsh_expect_plate_reject(t, "plate_nan_origin_y", "tbsh_bad_oy", {0, nan, 0}, 60, 40, 8, 15, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_nan_w", "tbsh_bad_w_nan", origin, nan, 40, 8, 15, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_nan_d", "tbsh_bad_d_nan", origin, 60, nan, 8, 15, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_nan_h", "tbsh_bad_h_nan", origin, 60, 40, nan, 15, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_nan_sx", "tbsh_bad_sx_nan", origin, 60, 40, 8, nan, 12, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_nan_sy", "tbsh_bad_sy_nan", origin, 60, 40, 8, 15, nan, 30, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_nan_sw", "tbsh_bad_sw_nan", origin, 60, 40, 8, 15, 12, nan, 16, alloc)
	tbsh_expect_plate_reject(t, "plate_nan_sd", "tbsh_bad_sd_nan", origin, 60, 40, 8, 15, 12, 30, nan, alloc)
}
