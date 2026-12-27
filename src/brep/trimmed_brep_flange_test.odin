package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

// Role: Regression tests for the analytic flange / boss mechanical primitives
//       (tbrep_make_flange_bushing / tbrep_make_boss_plate and the closed-form flanged
//       bushing volume and area helpers): exact face census, structural validity, chorded
//       analytic volume against the exact closed forms, STEP export -> p21.parse ->
//       tessellate_step_file round trips, transform invariance, and the actionable
//       rejection guards.
// Wiring: tbrep_make_flange_bushing / tbrep_make_boss_plate -> tbrep_validate_solid /
//         tbrep_analytic_volume / export_tbrep_solid_step -> p21.parse ->
//         tessellate_step_file (STEP round trip).
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its
//         FIRST defer, so all solids/meshes/STEP buffers must be released inside the body.

// Isoline resolution for the STEP round trips: keeps the tessellation fast while the
// curved boss/bore/cap faces still resolve into triangles.
TBFL_GRID_RES :: 16

@(private = "file")
tbfl_begin_tracking :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Must stay the first registered defer of a @(test): later defers destroy the solids, meshes
// and STEP documents so the live allocation map is empty when it is inspected.
@(private = "file")
tbfl_check_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) {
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
tbfl_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

// Serializes `s`, parses the AP242 document back and tessellates every face. The returned
// mesh is owned by the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are
// released here. `stats` is returned even if `ok` is false so callers can inspect counts.
@(private = "file")
tbfl_export_roundtrip :: proc(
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
tbfl_expect_flange_reject :: proc(
	t: ^testing.T,
	tag: string,
	name: string,
	origin: [3]f64,
	flange_r, boss_r, bore_r, flange_h, boss_h: f64,
	alloc: mem.Allocator,
) {
	s, ok := tbrep_make_flange_bushing(name, origin, flange_r, boss_r, bore_r, flange_h, boss_h, 32, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_flange_bushing must reject this input", tag)
	if ok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

@(private = "file")
tbfl_expect_boss_plate_reject :: proc(
	t: ^testing.T,
	tag: string,
	name: string,
	origin: [3]f64,
	size: [3]f64,
	boss_center: [2]f64,
	boss_r, boss_h, bore_r: f64,
	alloc: mem.Allocator,
) {
	s, err, ok := tbrep_make_boss_plate(name, origin, size, boss_center, boss_r, boss_h, bore_r, 32, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_boss_plate must reject this input", tag)
	testing.expectf(t, len(err) > 0, "%s: a rejected boss plate must return an actionable error message", tag)
	if ok {
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Flange bushing: 6 analytic faces (3 annular PLANE caps + 3 CYLINDRICAL_SURFACE walls),
//    exact closed-form volume and area helpers, analytic volume within 0.2% of the exact
//    formula, and a STEP round trip with faces_skipped == 0.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbfl_flange_bushing_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbfl_begin_tracking(&track)
	defer {
		tbfl_check_leaks(t, &track, "tbfl_bushing")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	flange_r := 20.0
	boss_r := 12.0
	bore_r := 6.0
	flange_h := 5.0
	boss_h := 10.0

	// 64 segments keeps the chorded analytic volume within 0.2% of the exact circular volume.
	s, made := tbrep_make_flange_bushing("tbfl_bushing", {1, -2, 3}, flange_r, boss_r, bore_r, flange_h, boss_h, 64, alloc)
	testing.expect(t, made, "tbrep_make_flange_bushing must accept flange_r=20, boss_r=12, bore_r=6, flange_h=5, boss_h=10")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 6)
	testing.expect_value(t, counts.plane, 3)
	testing.expect_value(t, counts.cylinder, 3)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbfl_bushing: tbrep_validate_solid rejected the flange bushing: %s", report.message)

	exact_vol := math.PI * (flange_r * flange_r * flange_h + boss_r * boss_r * boss_h - bore_r * bore_r * (flange_h + boss_h))
	helper_vol := tbrep_flange_bushing_volume(flange_r, boss_r, bore_r, flange_h, boss_h)
	testing.expectf(
		t,
		math.abs(helper_vol - exact_vol) <= 1e-9,
		"tbfl_bushing: tbrep_flange_bushing_volume = %v, want %v",
		helper_vol,
		exact_vol,
	)
	exact_area := 2.0 * math.PI * (flange_r * flange_r - bore_r * bore_r) +
		2.0 * math.PI * flange_r * flange_h +
		2.0 * math.PI * boss_r * boss_h +
		2.0 * math.PI * bore_r * (flange_h + boss_h)
	helper_area := tbrep_flange_bushing_area(flange_r, boss_r, bore_r, flange_h, boss_h)
	testing.expectf(
		t,
		math.abs(helper_area - exact_area) <= 1e-9,
		"tbfl_bushing: tbrep_flange_bushing_area = %v, want %v",
		helper_area,
		exact_area,
	)

	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbfl_bushing: tbrep_analytic_volume must accept the flange bushing")
	if vol_ok {
		rel := math.abs(got_vol - exact_vol) / exact_vol
		testing.expectf(
			t,
			rel < 0.002,
			"tbfl_bushing: analytic volume %.6f deviates %v from exact %.6f (limit 0.002)",
			got_vol,
			rel,
			exact_vol,
		)
	}

	m, stats, rt_ok := tbfl_export_roundtrip(t, &s, TBFL_GRID_RES, "tbfl_bushing", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 6)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 3)
	testing.expect_value(t, stats.faces_cyl, 3)
	testing.expectf(t, m.tri_count > 0, "tbfl_bushing: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 2. Boss plate: 60 x 40 x 8 plate with a raised boss at {30, 20} (boss_r=10, boss_h=6,
//    bore_r=4) -> 9 analytic faces (7 PLANE + 2 CYLINDRICAL_SURFACE), analytic volume within
//    0.2% of the exact formula, and a clean STEP round trip.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbfl_boss_plate_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbfl_begin_tracking(&track)
	defer {
		tbfl_check_leaks(t, &track, "tbfl_boss_plate")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	w := 60.0
	d := 40.0
	h := 8.0
	boss_r := 10.0
	boss_h := 6.0
	bore_r := 4.0
	origin := [3]f64{0, 0, 0}
	size := [3]f64{w, d, h}
	boss_center := [2]f64{30, 20}

	// 64 segments keeps the chorded analytic volume within 0.2% of the exact circular volume.
	s, err, made := tbrep_make_boss_plate(
		"tbfl_boss_plate",
		origin,
		size,
		boss_center,
		boss_r,
		boss_h,
		bore_r,
		64,
		alloc,
	)
	testing.expectf(t, made, "tbrep_make_boss_plate rejected the plate: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 9)
	testing.expect_value(t, counts.plane, 7)
	testing.expect_value(t, counts.cylinder, 2)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbfl_boss_plate: tbrep_validate_solid rejected the plate: %s", report.message)

	exact_vol := w * d * h + math.PI * (boss_r * boss_r * boss_h - bore_r * bore_r * (h + boss_h))
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbfl_boss_plate: tbrep_analytic_volume must accept the boss plate")
	if vol_ok {
		rel := math.abs(got_vol - exact_vol) / exact_vol
		testing.expectf(
			t,
			rel < 0.002,
			"tbfl_boss_plate: analytic volume %.6f deviates %v from exact %.6f (limit 0.002)",
			got_vol,
			rel,
			exact_vol,
		)
	}

	m, stats, rt_ok := tbfl_export_roundtrip(t, &s, TBFL_GRID_RES, "tbfl_boss_plate", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 9)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 7)
	testing.expect_value(t, stats.faces_cyl, 2)
	testing.expectf(t, m.tri_count > 0, "tbfl_boss_plate: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 3. Guards: bore_r >= boss_r, boss_r >= flange_r, a boss protruding past the plate edge,
//    zero/negative dimensions, and non-finite inputs must all be rejected without leaking.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbfl_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbfl_begin_tracking(&track)
	defer {
		tbfl_check_leaks(t, &track, "tbfl_guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nan := tbfl_nan()
	testing.expectf(t, math.is_nan(nan), "the NaN probe must really produce NaN, got %v", nan)

	origin := [3]f64{0, 0, 0}
	size := [3]f64{60, 40, 8}
	center := [2]f64{30, 20}

	// Flange bushing radius ordering: bore_r >= boss_r and boss_r >= flange_r.
	tbfl_expect_flange_reject(t, "flange_bore_eq_boss", "tbfl_bad_bore_eq", origin, 20, 12, 12, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_bore_gt_boss", "tbfl_bad_bore_gt", origin, 20, 12, 14, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_boss_eq_flange", "tbfl_bad_boss_eq", origin, 20, 20, 6, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_boss_gt_flange", "tbfl_bad_boss_gt", origin, 20, 25, 6, 5, 10, alloc)

	// Flange bushing zero / negative radii and heights.
	tbfl_expect_flange_reject(t, "flange_zero_flange_r", "tbfl_bad_fr0", origin, 0, 12, 6, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_neg_boss_r", "tbfl_bad_brn", origin, 20, -12, 6, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_zero_bore_r", "tbfl_bad_bore0", origin, 20, 12, 0, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_zero_flange_h", "tbfl_bad_fh0", origin, 20, 12, 6, 0, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_neg_boss_h", "tbfl_bad_bhn", origin, 20, 12, 6, 5, -10, alloc)

	// Flange bushing non-finite origin and dimensions.
	tbfl_expect_flange_reject(t, "flange_nan_origin_x", "tbfl_bad_ox", {nan, 0, 0}, 20, 12, 6, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_nan_origin_z", "tbfl_bad_oz", {0, 0, nan}, 20, 12, 6, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_nan_flange_r", "tbfl_bad_fr", origin, nan, 12, 6, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_nan_boss_r", "tbfl_bad_br", origin, 20, nan, 6, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_nan_bore_r", "tbfl_bad_bore", origin, 20, 12, nan, 5, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_nan_flange_h", "tbfl_bad_fh", origin, 20, 12, 6, nan, 10, alloc)
	tbfl_expect_flange_reject(t, "flange_nan_boss_h", "tbfl_bad_bh", origin, 20, 12, 6, 5, nan, alloc)

	// Boss plate radius ordering and boss height.
	tbfl_expect_boss_plate_reject(t, "bp_bore_eq_boss", "tbfl_bad_bp_bore_eq", origin, size, center, 10, 6, 10, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_bore_gt_boss", "tbfl_bad_bp_bore_gt", origin, size, center, 10, 6, 12, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_zero_boss_h", "tbfl_bad_bp_bh0", origin, size, center, 10, 0, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_neg_boss_h", "tbfl_bad_bp_bhn", origin, size, center, 10, -6, 4, alloc)

	// Boss protruding past the plate edge on the +X, -X, +Y and -Y sides.
	tbfl_expect_boss_plate_reject(t, "bp_protrudes_plus_x", "tbfl_bad_bp_px", origin, size, {55, 20}, 10, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_protrudes_minus_x", "tbfl_bad_bp_mx", origin, size, {5, 20}, 10, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_protrudes_plus_y", "tbfl_bad_bp_py", origin, size, {30, 35}, 10, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_protrudes_minus_y", "tbfl_bad_bp_my", origin, size, {30, 5}, 10, 6, 4, alloc)

	// Boss plate non-finite origin, size, center, radii and heights.
	tbfl_expect_boss_plate_reject(t, "bp_nan_origin", "tbfl_bad_bp_ox", {nan, 0, 0}, size, center, 10, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_nan_size", "tbfl_bad_bp_size", origin, {60, nan, 8}, center, 10, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_zero_size", "tbfl_bad_bp_size0", origin, {0, 40, 8}, center, 10, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_nan_center_x", "tbfl_bad_bp_cx", origin, size, {nan, 20}, 10, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_nan_center_y", "tbfl_bad_bp_cy", origin, size, {30, nan}, 10, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_nan_boss_r", "tbfl_bad_bp_br", origin, size, center, nan, 6, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_nan_boss_h", "tbfl_bad_bp_bh", origin, size, center, 10, nan, 4, alloc)
	tbfl_expect_boss_plate_reject(t, "bp_nan_bore_r", "tbfl_bad_bp_bore", origin, size, center, 10, 6, nan, alloc)
}

// ---------------------------------------------------------------------------------------------
// 4. Transform invariance: translating and rotating the flange bushing keeps 6 faces, a
//    valid shell, the analytic volume within 1e-7, and a clean STEP round trip.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbfl_transform_preserves_flange_bushing :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbfl_begin_tracking(&track)
	defer {
		tbfl_check_leaks(t, &track, "tbfl_bushing_xform")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	flange_r := 20.0
	boss_r := 12.0
	bore_r := 6.0
	flange_h := 5.0
	boss_h := 10.0

	s, made := tbrep_make_flange_bushing("tbfl_bushing_xform", {1, -2, 3}, flange_r, boss_r, bore_r, flange_h, boss_h, 32, alloc)
	testing.expect(t, made, "tbrep_make_flange_bushing must accept the flange bushing before transforming it")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	before_vol, before_ok := tbrep_analytic_volume(&s)
	testing.expect(t, before_ok, "tbfl_bushing_xform: tbrep_analytic_volume must succeed before transforming")

	testing.expect(t, tbrep_translate(&s, {10.0, -5.0, 4.0}), "tbfl_bushing_xform: tbrep_translate must accept the flange bushing")
	testing.expect(t, tbrep_rotate_z(&s, math.PI * 0.25), "tbfl_bushing_xform: tbrep_rotate_z must accept the flange bushing")

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 6)
	testing.expect_value(t, counts.plane, 3)
	testing.expect_value(t, counts.cylinder, 3)
	testing.expect_value(t, counts.nurbs, 0)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbfl_bushing_xform: tbrep_validate_solid rejected the transformed bushing: %s", report.message)

	after_vol, after_ok := tbrep_analytic_volume(&s)
	testing.expect(t, after_ok, "tbfl_bushing_xform: tbrep_analytic_volume must succeed after transforming")
	if before_ok && after_ok {
		testing.expectf(
			t,
			math.abs(after_vol - before_vol) <= 1e-7,
			"tbfl_bushing_xform: transformed volume %.12f != baseline %.12f (+-1e-7)",
			after_vol,
			before_vol,
		)
	}

	m, stats, rt_ok := tbfl_export_roundtrip(t, &s, TBFL_GRID_RES, "tbfl_bushing_xform", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, stats.faces_total, 6)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 3)
	testing.expect_value(t, stats.faces_cyl, 3)
	testing.expectf(t, m.tri_count > 0, "tbfl_bushing_xform: STEP round trip produced no triangles")
}
