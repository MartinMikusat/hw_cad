package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Regression tests for the multi-slot plate and hollow-sphere primitives
//       (tbrep_make_multi_slot_plate / tbrep_make_hollow_sphere and the closed-form
//       tbrep_multi_slot_plate_volume / tbrep_multi_slot_plate_area /
//       tbrep_hollow_sphere_volume helpers): exact face census, unique face ids, structural
//       validity, exact volume and area against the closed forms, STEP export -> p21.parse ->
//       tessellate_step_file round trips, Euler characteristic / genus, and the rejection
//       guards. Every test tracks leaks so the rejection paths must clean up fully.
// Wiring: tbrep_make_multi_slot_plate / tbrep_make_hollow_sphere -> tbrep_validate_solid /
//         tbrep_analytic_volume / tbrep_analytic_surface_area / tbrep_euler_check ->
//         export_tbrep_solid_step -> p21.parse -> tessellate_step_file (STEP round trip).
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its
//         FIRST defer, so all solids/meshes/STEP buffers must be released inside the body.

// Isoline resolution for the STEP round trips: keeps planar and spherical tessellation fast.
TBMS_GRID_RES :: 16

@(private = "file")
tbms_begin_tracking :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Must stay the first registered defer of a @(test): later defers destroy the solids, meshes
// and STEP documents so the live allocation map is empty when it is inspected.
@(private = "file")
tbms_check_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) {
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
tbms_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

// Serializes `s`, parses the AP242 document back and tessellates every face. The returned
// mesh is owned by the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are
// released here. `stats` is returned even if `ok` is false so callers can inspect counts.
@(private = "file")
tbms_export_roundtrip :: proc(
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
tbms_expect_plate_reject :: proc(
	t: ^testing.T,
	tag: string,
	name: string,
	origin: [3]f64,
	w, d, h: f64,
	slots: []TBRep_Slot,
	alloc: mem.Allocator,
) {
	s, _, ok := tbrep_make_multi_slot_plate(name, origin, w, d, h, slots, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_multi_slot_plate must reject this input", tag)
	if ok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

@(private = "file")
tbms_expect_hollow_reject :: proc(
	t: ^testing.T,
	tag: string,
	name: string,
	center: [3]f64,
	outer_r, inner_r: f64,
	alloc: mem.Allocator,
) {
	s, ok := tbrep_make_hollow_sphere(name, center, outer_r, inner_r, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_hollow_sphere must reject this input", tag)
	if ok {
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Three-slot plate: 80 x 40 x 6 plate with three 10 x 24 vertical slots -> 18 analytic
//    PLANE faces (6 + 4*3), unique name-derived face ids, exact volume and area within 1e-9,
//    STEP round trip with faces_skipped == 0, and a genus-3 (chi = -4) Euler check.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbms_three_slot_plate_exact_export_and_genus_three :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbms_begin_tracking(&track)
	defer {
		tbms_check_leaks(t, &track, "tbms_plate3")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	w, d, h := 80.0, 40.0, 6.0
	slots := [3]TBRep_Slot{
		{10, 8, 10, 24},
		{35, 8, 10, 24},
		{60, 8, 10, 24},
	}

	s, err, made := tbrep_make_multi_slot_plate("tbms_plate3", {0, 0, 0}, w, d, h, slots[:], alloc)
	testing.expectf(t, made, "tbrep_make_multi_slot_plate must accept the 80x40x6 plate with 3 slots: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 18)
	testing.expect_value(t, counts.plane, 18)
	testing.expect_value(t, counts.cylinder, 0)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	// Every face must carry its own name-derived entity id.
	for i in 0 ..< len(s.faces) {
		testing.expectf(t, s.faces[i].id != 0, "tbms_plate3: face[%d] has a zero entity id", i)
		for j in i + 1 ..< len(s.faces) {
			testing.expectf(
				t,
				s.faces[i].id != s.faces[j].id,
				"tbms_plate3: face[%d] and face[%d] share entity id %v",
				i,
				j,
				s.faces[i].id,
			)
		}
	}

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbms_plate3: tbrep_validate_solid rejected the multi-slot plate: %s", report.message)

	exact_vol := w * d * h - 3.0 * 10.0 * 24.0 * h
	helper_vol := tbrep_multi_slot_plate_volume(w, d, h, slots[:])
	testing.expectf(
		t,
		math.abs(helper_vol - exact_vol) <= 1e-9,
		"tbms_plate3: tbrep_multi_slot_plate_volume = %v, want %v",
		helper_vol,
		exact_vol,
	)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbms_plate3: tbrep_analytic_volume must accept the multi-slot plate")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - exact_vol) <= 1e-9,
			"tbms_plate3: analytic volume %.12f != exact %.12f",
			got_vol,
			exact_vol,
		)
	}

	exact_area := 2.0 * (w * d + w * h + d * h) + 3.0 * (2.0 * (10.0 + 24.0) * h - 2.0 * 10.0 * 24.0)
	helper_area := tbrep_multi_slot_plate_area(w, d, h, slots[:])
	testing.expectf(
		t,
		math.abs(helper_area - exact_area) <= 1e-9,
		"tbms_plate3: tbrep_multi_slot_plate_area = %v, want %v",
		helper_area,
		exact_area,
	)
	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, area_ok, "tbms_plate3: tbrep_analytic_surface_area must accept the multi-slot plate")
	if area_ok {
		testing.expectf(
			t,
			math.abs(got_area - exact_area) <= 1e-9,
			"tbms_plate3: analytic surface area %.12f != exact %.12f",
			got_area,
			exact_area,
		)
	}

	eu := tbrep_euler_check(&s, TBMS_GRID_RES, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbms_plate3: euler check invalid: %s", eu.message)
	testing.expect_value(t, eu.euler_chi, -4)
	testing.expect_value(t, eu.genus, 3)

	m, stats, rt_ok := tbms_export_roundtrip(t, &s, TBMS_GRID_RES, "tbms_plate3", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 18)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 18)
	testing.expectf(t, m.tri_count > 0, "tbms_plate3: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 2. Zero slots: the multi-slot builder delegates to tbrep_make_box, yielding 6 PLANE faces
//    and the exact box volume.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbms_zero_slots_matches_box :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbms_begin_tracking(&track)
	defer {
		tbms_check_leaks(t, &track, "tbms_plate0")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	w, d, h := 30.0, 20.0, 5.0
	origin := [3]f64{1, 2, 3}

	s, err, made := tbrep_make_multi_slot_plate("tbms_plate0", origin, w, d, h, nil, alloc)
	testing.expectf(t, made, "tbrep_make_multi_slot_plate must accept a zero-slot 30x20x5 plate: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 6)
	testing.expect_value(t, counts.plane, 6)
	testing.expect_value(t, counts.cylinder, 0)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbms_plate0: tbrep_validate_solid rejected the zero-slot plate: %s", report.message)

	exact_vol := w * d * h
	helper_vol := tbrep_multi_slot_plate_volume(w, d, h, nil)
	testing.expectf(
		t,
		math.abs(helper_vol - exact_vol) <= 1e-9,
		"tbms_plate0: tbrep_multi_slot_plate_volume = %v, want %v",
		helper_vol,
		exact_vol,
	)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbms_plate0: tbrep_analytic_volume must accept the zero-slot plate")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - exact_vol) <= 1e-9,
			"tbms_plate0: analytic volume %.12f != exact %.12f",
			got_vol,
			exact_vol,
		)
	}

	// The zero-slot delegation must match an explicit tbrep_make_box of the same dimensions.
	box, box_ok := tbrep_make_box("tbms_box_ref", origin, [3]f64{w, d, h}, alloc)
	testing.expect(t, box_ok, "tbms_plate0: tbrep_make_box must accept the reference box")
	if box_ok {
		defer tbrep_destroy(&box)
		box_counts := tbrep_face_counts(&box)
		testing.expect_value(t, counts.total, box_counts.total)
		box_vol, box_vol_ok := tbrep_analytic_volume(&box)
		testing.expect(t, box_vol_ok, "tbms_plate0: tbrep_analytic_volume must accept the reference box")
		if vol_ok && box_vol_ok {
			testing.expectf(
				t,
				math.abs(got_vol - box_vol) <= 1e-9,
				"tbms_plate0: zero-slot plate volume %.12f != reference box volume %.12f",
				got_vol,
				box_vol,
			)
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 3. Hollow sphere: outer_r = 15, inner_r = 10 -> 2 concentric SPHERICAL_SURFACE faces
//    (outer same_sense = true, inner same_sense = false), exact hollow volume, STEP round
//    trip with faces_skipped == 0 and faces_sphere == 2.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbms_hollow_sphere_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbms_begin_tracking(&track)
	defer {
		tbms_check_leaks(t, &track, "tbms_hollow")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	outer_r, inner_r := 15.0, 10.0
	s, made := tbrep_make_hollow_sphere("tbms_hollow", {1, -2, 3}, outer_r, inner_r, alloc)
	testing.expect(t, made, "tbrep_make_hollow_sphere must accept outer_r=15, inner_r=10 at (1, -2, 3)")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 2)
	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 2)
	testing.expect_value(t, counts.sphere, 2)
	testing.expect_value(t, counts.plane, 0)
	testing.expect_value(t, counts.cylinder, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	// The outer face keeps the surface normal; the inner void face flips it.
	testing.expect(t, s.faces[0].same_sense, "tbms_hollow: outer spherical face must have same_sense = true")
	testing.expect(t, !s.faces[1].same_sense, "tbms_hollow: inner spherical void face must have same_sense = false")
	testing.expect(t, s.faces[0].id != s.faces[1].id, "tbms_hollow: the two spherical faces must have distinct entity ids")

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbms_hollow: tbrep_validate_solid rejected the hollow sphere: %s", report.message)

	want_vol := tbrep_hollow_sphere_volume(outer_r, inner_r)
	formula_vol := (4.0 / 3.0) * math.PI * (3375.0 - 1000.0)
	testing.expectf(
		t,
		math.abs(want_vol - formula_vol) <= 1e-9,
		"tbms_hollow: tbrep_hollow_sphere_volume = %v, want %v",
		want_vol,
		formula_vol,
	)

	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbms_hollow: tbrep_analytic_volume must accept the hollow sphere")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-6,
			"tbms_hollow: analytic volume %.9f != tbrep_hollow_sphere_volume %.9f",
			got_vol,
			want_vol,
		)
	}

	want_area := 4.0 * math.PI * (outer_r * outer_r + inner_r * inner_r)
	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, area_ok, "tbms_hollow: tbrep_analytic_surface_area must accept the hollow sphere")
	if area_ok {
		testing.expectf(
			t,
			math.abs(got_area - want_area) <= 1e-9,
			"tbms_hollow: analytic surface area %.9f != %.9f",
			got_area,
			want_area,
		)
	}

	m, stats, rt_ok := tbms_export_roundtrip(t, &s, TBMS_GRID_RES, "tbms_hollow", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 2)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_sphere, 2)
	testing.expectf(t, m.tri_count > 0, "tbms_hollow: STEP round trip produced no triangles")
	testing.expectf(
		t,
		m.volume_mm3 > 0,
		"tbms_hollow: STEP round-trip tessellation produced non-positive volume %v",
		m.volume_mm3,
	)
	if want_vol > 0 {
		rel := math.abs(m.volume_mm3 - want_vol) / want_vol
		testing.expectf(
			t,
			rel < 0.25,
			"tbms_hollow: tessellated volume %v deviates %v from %v (limit 0.25)",
			m.volume_mm3,
			rel,
			want_vol,
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Guards: overlapping / touching slots, slots at or past the plate edge, invalid hollow
//    sphere radii, zero/negative dimensions, and NaN inputs must all be rejected without
//    leaking.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbms_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbms_begin_tracking(&track)
	defer {
		tbms_check_leaks(t, &track, "tbms_guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nan := tbms_nan()
	testing.expectf(t, math.is_nan(nan), "the NaN probe must really produce NaN, got %v", nan)

	origin := [3]f64{0, 0, 0}

	// Overlapping and touching slots on an otherwise valid 80x40x6 plate.
	slots_overlap := [2]TBRep_Slot{{10, 10, 20, 10}, {25, 15, 20, 10}}
	tbms_expect_plate_reject(t, "plate_overlap_slots", "tbms_bad_overlap", origin, 80, 40, 6, slots_overlap[:], alloc)
	slots_nested := [2]TBRep_Slot{{10, 10, 40, 20}, {20, 15, 5, 5}}
	tbms_expect_plate_reject(t, "plate_nested_slots", "tbms_bad_nested", origin, 80, 40, 6, slots_nested[:], alloc)
	slots_touch_x := [2]TBRep_Slot{{10, 10, 20, 10}, {30, 10, 20, 10}}
	tbms_expect_plate_reject(t, "plate_touch_slots_x", "tbms_bad_touchx", origin, 80, 40, 6, slots_touch_x[:], alloc)
	slots_touch_y := [2]TBRep_Slot{{10, 10, 20, 10}, {10, 20, 20, 10}}
	tbms_expect_plate_reject(t, "plate_touch_slots_y", "tbms_bad_touchy", origin, 80, 40, 6, slots_touch_y[:], alloc)

	// Slot protruding past or sitting on the plate edge, or inside the TBREP_BOOL_EPS margin.
	slot_past_x := [1]TBRep_Slot{{65, 8, 20, 24}}
	tbms_expect_plate_reject(t, "plate_slot_past_plus_x", "tbms_bad_pastx", origin, 80, 40, 6, slot_past_x[:], alloc)
	slot_past_y := [1]TBRep_Slot{{10, 30, 10, 20}}
	tbms_expect_plate_reject(t, "plate_slot_past_plus_y", "tbms_bad_pasty", origin, 80, 40, 6, slot_past_y[:], alloc)
	slot_at_zero_x := [1]TBRep_Slot{{0, 8, 10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_at_zero_x", "tbms_bad_sx0", origin, 80, 40, 6, slot_at_zero_x[:], alloc)
	slot_at_zero_y := [1]TBRep_Slot{{10, 0, 10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_at_zero_y", "tbms_bad_sy0", origin, 80, 40, 6, slot_at_zero_y[:], alloc)
	slot_in_margin_x := [1]TBRep_Slot{{0.0000001, 8, 10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_in_margin_x", "tbms_bad_marginx", origin, 80, 40, 6, slot_in_margin_x[:], alloc)
	slot_in_margin_y := [1]TBRep_Slot{{10, 0.0000001, 10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_in_margin_y", "tbms_bad_marginy", origin, 80, 40, 6, slot_in_margin_y[:], alloc)
	slot_neg_x := [1]TBRep_Slot{{-5, 8, 10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_neg_x", "tbms_bad_negx", origin, 80, 40, 6, slot_neg_x[:], alloc)
	slot_neg_y := [1]TBRep_Slot{{10, -5, 10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_neg_y", "tbms_bad_negy", origin, 80, 40, 6, slot_neg_y[:], alloc)

	// Zero / negative slot sizes and plate dimensions.
	slot_zero_w := [1]TBRep_Slot{{10, 8, 0, 24}}
	tbms_expect_plate_reject(t, "plate_slot_zero_w", "tbms_bad_sw0", origin, 80, 40, 6, slot_zero_w[:], alloc)
	slot_neg_w := [1]TBRep_Slot{{10, 8, -10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_neg_w", "tbms_bad_swn", origin, 80, 40, 6, slot_neg_w[:], alloc)
	slot_zero_d := [1]TBRep_Slot{{10, 8, 10, 0}}
	tbms_expect_plate_reject(t, "plate_slot_zero_d", "tbms_bad_sd0", origin, 80, 40, 6, slot_zero_d[:], alloc)
	slot_neg_d := [1]TBRep_Slot{{10, 8, 10, -24}}
	tbms_expect_plate_reject(t, "plate_slot_neg_d", "tbms_bad_sdn", origin, 80, 40, 6, slot_neg_d[:], alloc)

	slot_good := [1]TBRep_Slot{{10, 8, 10, 24}}
	tbms_expect_plate_reject(t, "plate_zero_w", "tbms_bad_w0", origin, 0, 40, 6, slot_good[:], alloc)
	tbms_expect_plate_reject(t, "plate_neg_d", "tbms_bad_dn", origin, 80, -40, 6, slot_good[:], alloc)
	tbms_expect_plate_reject(t, "plate_zero_h", "tbms_bad_h0", origin, 80, 40, 0, slot_good[:], alloc)

	// Non-finite plate dimensions, origin and slot parameters (with and without slots).
	tbms_expect_plate_reject(t, "plate_nan_origin_y", "tbms_bad_oy", {0, nan, 0}, 80, 40, 6, slot_good[:], alloc)
	tbms_expect_plate_reject(t, "plate_nan_w", "tbms_bad_wnan", origin, nan, 40, 6, slot_good[:], alloc)
	tbms_expect_plate_reject(t, "plate_nan_w_no_slots", "tbms_bad_wnan0", origin, nan, 40, 6, nil, alloc)
	tbms_expect_plate_reject(t, "plate_nan_d", "tbms_bad_dnan", origin, 80, nan, 6, slot_good[:], alloc)
	tbms_expect_plate_reject(t, "plate_nan_h", "tbms_bad_hnan", origin, 80, 40, nan, slot_good[:], alloc)
	slot_nan_x := [1]TBRep_Slot{{nan, 8, 10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_nan_x", "tbms_bad_sxnan", origin, 80, 40, 6, slot_nan_x[:], alloc)
	slot_nan_y := [1]TBRep_Slot{{10, nan, 10, 24}}
	tbms_expect_plate_reject(t, "plate_slot_nan_y", "tbms_bad_synan", origin, 80, 40, 6, slot_nan_y[:], alloc)
	slot_nan_w := [1]TBRep_Slot{{10, 8, nan, 24}}
	tbms_expect_plate_reject(t, "plate_slot_nan_w", "tbms_bad_swnan", origin, 80, 40, 6, slot_nan_w[:], alloc)
	slot_nan_d := [1]TBRep_Slot{{10, 8, 10, nan}}
	tbms_expect_plate_reject(t, "plate_slot_nan_d", "tbms_bad_sdnan", origin, 80, 40, 6, slot_nan_d[:], alloc)

	// Hollow sphere: radii must satisfy 0 < inner_r < outer_r and stay finite.
	tbms_expect_hollow_reject(t, "hollow_inner_eq_outer", "tbms_bad_heq", origin, 10, 10, alloc)
	tbms_expect_hollow_reject(t, "hollow_inner_gt_outer", "tbms_bad_hgt", origin, 10, 12, alloc)
	tbms_expect_hollow_reject(t, "hollow_zero_inner", "tbms_bad_h0", origin, 10, 0, alloc)
	tbms_expect_hollow_reject(t, "hollow_neg_inner", "tbms_bad_hneg", origin, 10, -5, alloc)
	tbms_expect_hollow_reject(t, "hollow_zero_outer", "tbms_bad_ho0", origin, 0, 0, alloc)
	tbms_expect_hollow_reject(t, "hollow_neg_outer", "tbms_bad_honeg", origin, -10, 5, alloc)
	tbms_expect_hollow_reject(t, "hollow_nan_outer", "tbms_bad_honan", origin, nan, 10, alloc)
	tbms_expect_hollow_reject(t, "hollow_nan_inner", "tbms_bad_hinnan", origin, 15, nan, alloc)
	tbms_expect_hollow_reject(t, "hollow_nan_center_x", "tbms_bad_hcnanx", {nan, 0, 0}, 15, 10, alloc)
	tbms_expect_hollow_reject(t, "hollow_nan_center_z", "tbms_bad_hcnanz", {0, 0, nan}, 15, 10, alloc)
}
