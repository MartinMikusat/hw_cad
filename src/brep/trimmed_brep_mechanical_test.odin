package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

// Role: Regression tests for the mechanical trimmed B-Rep primitives
//       (tbrep_make_tube / tbrep_make_counterbore_plate and the closed-form tube volume
//       and area helpers): exact face census, structural validity, chorded analytic
//       volume, STEP export -> p21.parse -> tessellate_step_file round trips, and the
//       actionable rejection guards.
// Wiring: tbrep_make_tube / tbrep_make_counterbore_plate -> tbrep_validate_solid /
//         tbrep_analytic_volume / export_tbrep_solid_step -> p21.parse ->
//         tessellate_step_file (STEP round trip).
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its
//         FIRST defer, so all solids/meshes/STEP buffers must be released inside the body.

// Isoline resolution for the STEP round trips: keeps the tessellation fast while the
// curved bore/cap faces still resolve into triangles.
TBMECH_GRID_RES :: 16

@(private = "file")
tbmech_begin_tracking :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Must stay the first registered defer of a @(test): later defers destroy the solids, meshes
// and STEP documents so the live allocation map is empty when it is inspected.
@(private = "file")
tbmech_check_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) {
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
tbmech_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

// Signed-area coefficient of an inscribed regular `segs`-gon of circumradius 1:
// A_poly(r) = tbmech_chord_coeff(segs) * r^2. The planar annular loops contribute this
// chorded area while the lateral CYLINDRICAL_SURFACE faces contribute the exact 2*pi*r^2*h
// turn, so the divergence-theorem volume is h * (R^2 - r^2) * (chord + 2*pi) / 3.
@(private = "file")
tbmech_chord_coeff :: proc(segs: int) -> f64 {
	return 0.5 * f64(segs) * math.sin(2.0 * math.PI / f64(segs))
}

// Serializes `s`, parses the AP242 document back and tessellates every face. The returned
// mesh is owned by the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are
// released here. `stats` is returned even if `ok` is false so callers can inspect counts.
@(private = "file")
tbmech_export_roundtrip :: proc(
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
tbmech_expect_tube_reject :: proc(
	t: ^testing.T,
	tag: string,
	name: string,
	origin: [3]f64,
	outer_r, inner_r, h: f64,
	alloc: mem.Allocator,
) {
	s, ok := tbrep_make_tube(name, origin, outer_r, inner_r, h, 32, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_tube must reject this input", tag)
	if ok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

@(private = "file")
tbmech_expect_cb_reject :: proc(
	t: ^testing.T,
	tag: string,
	name: string,
	origin: [3]f64,
	size: [3]f64,
	cbores: []TBRep_Counterbore,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_counterbore_plate(name, origin, size, cbores, 32, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_counterbore_plate must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: a rejected counterbore plate must return an actionable error message", tag)
	if ok {
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Tube: 4 analytic faces (2 annular PLANE caps + 2 CYLINDRICAL_SURFACE walls), exact
//    32-gon chorded analytic volume, closed-form tube helpers, and a STEP round trip with
//    faces_skipped == 0 and 2 plane + 2 cylinder faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbmech_tube_exact_props_and_step_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbmech_begin_tracking(&track)
	defer {
		tbmech_check_leaks(t, &track, "tbmech_tube")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	outer_r := 12.0
	inner_r := 6.0
	h := 20.0
	s, made := tbrep_make_tube("tbmech_tube", {1, -2, 3}, outer_r, inner_r, h, 32, alloc)
	testing.expect(t, made, "tbrep_make_tube must accept outer_r=12, inner_r=6, h=20")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 4)
	testing.expect_value(t, counts.plane, 2)
	testing.expect_value(t, counts.cylinder, 2)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbmech_tube: tbrep_validate_solid rejected the tube: %s", report.message)

	// Exact 32-gon chorded analytic volume: the planar annular caps contribute the inscribed
	// chord polygon area while the outward and inward cylinders contribute exact full turns.
	chord := tbmech_chord_coeff(32)
	want_vol := h * (outer_r * outer_r - inner_r * inner_r) * (chord + 2.0 * math.PI) / 3.0
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbmech_tube: tbrep_analytic_volume must accept the tube")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-7,
			"tbmech_tube: analytic volume %.9f != chorded 32-gon volume %.9f",
			got_vol,
			want_vol,
		)
	}

	// Closed-form helpers match the ideal circular geometry exactly.
	ideal_vol := math.PI * (outer_r * outer_r - inner_r * inner_r) * h
	testing.expectf(
		t,
		math.abs(tbrep_tube_volume(outer_r, inner_r, h) - ideal_vol) <= 1e-9,
		"tbmech_tube: tbrep_tube_volume = %v, want %v",
		tbrep_tube_volume(outer_r, inner_r, h),
		ideal_vol,
	)
	ideal_area := 2.0 * math.PI * (outer_r * outer_r - inner_r * inner_r) + 2.0 * math.PI * (outer_r + inner_r) * h
	testing.expectf(
		t,
		math.abs(tbrep_tube_area(outer_r, inner_r, h) - ideal_area) <= 1e-9,
		"tbmech_tube: tbrep_tube_area = %v, want %v",
		tbrep_tube_area(outer_r, inner_r, h),
		ideal_area,
	)
	if vol_ok {
		rel := math.abs(got_vol - ideal_vol) / ideal_vol
		testing.expectf(
			t,
			rel < 0.01,
			"tbmech_tube: analytic volume %.6f deviates %v from ideal %.6f (limit 0.01)",
			got_vol,
			rel,
			ideal_vol,
		)
	}

	m, stats, rt_ok := tbmech_export_roundtrip(t, &s, TBMECH_GRID_RES, "tbmech_tube", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 4)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 2)
	testing.expect_value(t, stats.faces_cyl, 2)
	testing.expectf(t, m.tri_count > 0, "tbmech_tube: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 2. Counterbore plate: 60 x 40 x 12 with two M5-style counterbores -> 12 faces
//    (6 plate + 3 per counterbore: 8 plane + 4 cylinder), exact chorded analytic volume,
//    closed-form plate volume, and a clean STEP round trip.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbmech_counterbore_plate_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbmech_begin_tracking(&track)
	defer {
		tbmech_check_leaks(t, &track, "tbmech_cbplate")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	w := 60.0
	d := 40.0
	h := 12.0
	cbores := [2]TBRep_Counterbore{
		{center = {25.0, 15.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = 5.4},
		{center = {55.0, 15.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = 5.4},
	}
	s, err, made := tbrep_make_counterbore_plate("tbmech_cbplate", {10, -5, 3}, {w, d, h}, cbores[:], 32, alloc)
	testing.expectf(t, made, "tbrep_make_counterbore_plate rejected the plate: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 12)
	testing.expect_value(t, counts.plane, 8)
	testing.expect_value(t, counts.cylinder, 4)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbmech_cbplate: tbrep_validate_solid rejected the plate: %s", report.message)

	// Exact 32-gon chorded analytic volume: same per-cylinder factor as the tube, applied to
	// each counterbore's upper bore (cb_r over cb_depth) and lower through bore (hole_r over
	// the remaining h - cb_depth).
	k := (tbmech_chord_coeff(32) + 2.0 * math.PI) / 3.0
	want_chord := w * d * h
	ideal_vol := w * d * h
	for cb in cbores {
		want_chord -= k * cb.cb_r * cb.cb_r * cb.cb_depth
		want_chord -= k * cb.hole_r * cb.hole_r * (h - cb.cb_depth)
		ideal_vol -= math.PI * cb.hole_r * cb.hole_r * (h - cb.cb_depth) + math.PI * cb.cb_r * cb.cb_r * cb.cb_depth
	}
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbmech_cbplate: tbrep_analytic_volume must accept the counterbore plate")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_chord) <= 1e-7,
			"tbmech_cbplate: analytic volume %.9f != chorded 32-gon volume %.9f",
			got_vol,
			want_chord,
		)
		rel := math.abs(got_vol - ideal_vol) / ideal_vol
		testing.expectf(
			t,
			rel < 0.01,
			"tbmech_cbplate: analytic volume %.6f deviates %v from ideal %.6f (limit 0.01)",
			got_vol,
			rel,
			ideal_vol,
		)
	}
	helper_vol := tbrep_counterbore_plate_volume(w, d, h, cbores[:])
	testing.expectf(
		t,
		math.abs(helper_vol - ideal_vol) <= 1e-9,
		"tbmech_cbplate: tbrep_counterbore_plate_volume = %v, want %v",
		helper_vol,
		ideal_vol,
	)

	m, stats, rt_ok := tbmech_export_roundtrip(t, &s, TBMECH_GRID_RES, "tbmech_cbplate", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 12)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 8)
	testing.expect_value(t, stats.faces_cyl, 4)
	testing.expectf(t, m.tri_count > 0, "tbmech_cbplate: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 3. Tube guards: inner_r >= outer_r, zero/negative radius or height, and non-finite
//    origin/radii/height must all be rejected without leaking a solid.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbmech_tube_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbmech_begin_tracking(&track)
	defer {
		tbmech_check_leaks(t, &track, "tbmech_tube_guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nan := tbmech_nan()
	testing.expectf(t, math.is_nan(nan), "the NaN probe must really produce NaN, got %v", nan)

	origin := [3]f64{0, 0, 0}

	// inner_r >= outer_r.
	tbmech_expect_tube_reject(t, "tube_equal_radii", "tbmech_bad_tube_eq", origin, 6, 6, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_inner_gt_outer", "tbmech_bad_tube_gt", origin, 6, 8, 20, alloc)

	// Zero / negative outer radius, inner radius and height.
	tbmech_expect_tube_reject(t, "tube_zero_outer", "tbmech_bad_tube_or0", origin, 0, 2, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_neg_outer", "tbmech_bad_tube_orn", origin, -12, 6, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_zero_inner", "tbmech_bad_tube_ir0", origin, 12, 0, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_neg_inner", "tbmech_bad_tube_irn", origin, 12, -6, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_zero_h", "tbmech_bad_tube_h0", origin, 12, 6, 0, alloc)
	tbmech_expect_tube_reject(t, "tube_neg_h", "tbmech_bad_tube_hn", origin, 12, 6, -20, alloc)

	// NaN origin and NaN radii/height.
	tbmech_expect_tube_reject(t, "tube_nan_origin_x", "tbmech_bad_tube_ox", {nan, 0, 0}, 12, 6, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_nan_origin_y", "tbmech_bad_tube_oy", {0, nan, 0}, 12, 6, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_nan_origin_z", "tbmech_bad_tube_oz", {0, 0, nan}, 12, 6, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_nan_outer", "tbmech_bad_tube_or", origin, nan, 6, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_nan_inner", "tbmech_bad_tube_ir", origin, 12, nan, 20, alloc)
	tbmech_expect_tube_reject(t, "tube_nan_h", "tbmech_bad_tube_h", origin, 12, 6, nan, alloc)
}

// ---------------------------------------------------------------------------------------------
// 4. Counterbore plate guards: hole_r >= cb_r, cb_depth outside (0, h), cb_r protruding
//    outside the plate, overlapping counterbores, and non-finite inputs must all be
//    rejected with a non-empty actionable error and no leaked solid.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbmech_counterbore_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbmech_begin_tracking(&track)
	defer {
		tbmech_check_leaks(t, &track, "tbmech_cb_guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nan := tbmech_nan()
	origin := [3]f64{0, 0, 0}
	size := [3]f64{60, 40, 12}

	// cb_r <= hole_r.
	cb_equal := [1]TBRep_Counterbore{{center = {20, 20}, hole_r = 4.0, cb_r = 4.0, cb_depth = 4.0}}
	tbmech_expect_cb_reject(t, "cb_r_eq_hole_r", "tbmech_bad_cb_eq", origin, size, cb_equal[:], alloc)
	cb_smaller := [1]TBRep_Counterbore{{center = {20, 20}, hole_r = 5.0, cb_r = 4.0, cb_depth = 4.0}}
	tbmech_expect_cb_reject(t, "cb_r_lt_hole_r", "tbmech_bad_cb_lt", origin, size, cb_smaller[:], alloc)

	// cb_depth >= h (and zero / negative depth).
	cb_depth_eq := [1]TBRep_Counterbore{{center = {20, 20}, hole_r = 2.75, cb_r = 5.0, cb_depth = 12.0}}
	tbmech_expect_cb_reject(t, "cb_depth_eq_h", "tbmech_bad_cb_dh", origin, size, cb_depth_eq[:], alloc)
	cb_depth_gt := [1]TBRep_Counterbore{{center = {20, 20}, hole_r = 2.75, cb_r = 5.0, cb_depth = 15.0}}
	tbmech_expect_cb_reject(t, "cb_depth_gt_h", "tbmech_bad_cb_dgt", origin, size, cb_depth_gt[:], alloc)
	cb_depth_zero := [1]TBRep_Counterbore{{center = {20, 20}, hole_r = 2.75, cb_r = 5.0, cb_depth = 0.0}}
	tbmech_expect_cb_reject(t, "cb_depth_zero", "tbmech_bad_cb_d0", origin, size, cb_depth_zero[:], alloc)
	cb_depth_neg := [1]TBRep_Counterbore{{center = {20, 20}, hole_r = 2.75, cb_r = 5.0, cb_depth = -3.0}}
	tbmech_expect_cb_reject(t, "cb_depth_neg", "tbmech_bad_cb_dn", origin, size, cb_depth_neg[:], alloc)

	// cb_r protruding outside the plate on the -X and +X edges.
	cb_protrude_left := [1]TBRep_Counterbore{{center = {3.0, 20.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = 5.4}}
	tbmech_expect_cb_reject(t, "cb_r_protrudes_left", "tbmech_bad_cb_left", origin, size, cb_protrude_left[:], alloc)
	cb_protrude_right := [1]TBRep_Counterbore{{center = {58.0, 20.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = 5.4}}
	tbmech_expect_cb_reject(t, "cb_r_protrudes_right", "tbmech_bad_cb_right", origin, size, cb_protrude_right[:], alloc)

	// Two counterbores whose cb_r circles overlap (centre distance 6 <= 5 + 5 + margin).
	cb_overlap := [2]TBRep_Counterbore{
		{center = {20.0, 20.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = 5.4},
		{center = {26.0, 20.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = 5.4},
	}
	tbmech_expect_cb_reject(t, "cb_overlap", "tbmech_bad_cb_overlap", origin, size, cb_overlap[:], alloc)

	// Non-finite centre and non-finite dimensions.
	cb_nan_center := [1]TBRep_Counterbore{{center = {nan, 20.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = 5.4}}
	tbmech_expect_cb_reject(t, "cb_nan_center", "tbmech_bad_cb_nc", origin, size, cb_nan_center[:], alloc)
	cb_nan_depth := [1]TBRep_Counterbore{{center = {20.0, 20.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = nan}}
	tbmech_expect_cb_reject(t, "cb_nan_depth", "tbmech_bad_cb_nd", origin, size, cb_nan_depth[:], alloc)
	cb_valid := [1]TBRep_Counterbore{{center = {20.0, 20.0}, hole_r = 2.75, cb_r = 5.0, cb_depth = 5.4}}
	tbmech_expect_cb_reject(t, "plate_zero_size", "tbmech_bad_plate_size", origin, {0, 40, 12}, cb_valid[:], alloc)
	tbmech_expect_cb_reject(t, "plate_nan_origin", "tbmech_bad_plate_origin", {nan, 0, 0}, size, cb_valid[:], alloc)
}
