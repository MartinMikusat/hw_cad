package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role:   Round-trip and guard tests for bilinear NURBS patches carried on a TBRep_Solid:
//         validate -> export_nurbs_patch_step -> p21.parse -> tessellate_step_file, area parity
//         between the bridge tessellator and the STEP mesh, and clean rejection of analytic-only
//         operations on a solid that owns a .NURBS face.
// Wiring: tbrep_make_bilinear_nurbs_solid_patch -> tbrep_validate_solid /
//         export_nurbs_patch_step / tbrep_tessellate_nurbs_face / tbrep_analytic_* /
//         export_tbrep_solid_step / tbrep_to_hwcad_text / tbrep_translate / tbrep_rotate_z /
//         tbrep_scale_uniform / tbrep_mirror_x.

// Reports every surviving allocation and bad free, then destroys the tracker. Runs inside the
// test's single defer (after all later defers have already released their resources).
@(private = "file")
tbnr_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v from %v", entry.memory, entry.location)
	}
}

// Frees an exporter result, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a non-owned pointer.
@(private = "file")
tbnr_free_step :: proc(text: string, alloc: mem.Allocator) {
	if len(text) > 0 {
		delete(text, alloc)
	}
}

// Sum of triangle areas for the bridge tessellator's [3][3]f32 triangle list.
@(private = "file")
tbnr_tris_area :: proc(tris: [][3][3]f32) -> f64 {
	total := 0.0
	for tri in tris {
		e1 := [3]f64{f64(tri[1][0] - tri[0][0]), f64(tri[1][1] - tri[0][1]), f64(tri[1][2] - tri[0][2])}
		e2 := [3]f64{f64(tri[2][0] - tri[0][0]), f64(tri[2][1] - tri[0][1]), f64(tri[2][2] - tri[0][2])}
		cx := e1[1] * e2[2] - e1[2] * e2[1]
		cy := e1[2] * e2[0] - e1[0] * e2[2]
		cz := e1[0] * e2[1] - e1[1] * e2[0]
		total += 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)
	}
	return total
}

// ---------------------------------------------------------------------------------------------
// 1. Bilinear NURBS solid validates, exports as an AP242 B_SPLINE_SURFACE_WITH_KNOTS patch,
//    parses back, and tessellates with exact bounds.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnr_bilinear_solid_validate_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnr_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, s_ok := tbrep_make_bilinear_nurbs_solid_patch("tbnr_q", {0, 0, 0}, {10, 0, 0}, {0, 8, 0}, {10, 8, 3}, alloc)
	testing.expect(t, s_ok, "tbnr_q: bilinear NURBS patch solid must build")
	if !s_ok {
		return
	}
	defer tbrep_destroy(&s)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbnr_q: tbrep_validate_solid rejected the solid: %s", report.message)
	testing.expect_value(t, report.face_count, 1)

	step, export_ok := export_nurbs_patch_step("tbnr_q", &s.nurbs_surfaces[0], alloc)
	defer tbnr_free_step(step, alloc)
	testing.expect(t, export_ok, "tbnr_q: export_nurbs_patch_step rejected the bilinear patch")
	if !export_ok {
		return
	}

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "tbnr_q: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	m, stats, tess_ok := tessellate_step_file(&f, 12, alloc)
	testing.expect(t, tess_ok, "tbnr_q: tessellate_step_file rejected the exported document")
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbnr_q: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_bspline == 1, "tbnr_q: expected 1 B-spline face, got %v", stats.faces_bspline)

	want_min := [3]f64{0, 0, 0}
	want_max := [3]f64{10, 8, 3}
	for axis in 0 ..< 3 {
		got_min := f64(m.bounds_min[axis])
		got_max := f64(m.bounds_max[axis])
		testing.expectf(t, math.abs(got_min - want_min[axis]) <= 0.1, "tbnr_q: bounds_min[%d] = %.4f, expected %.1f within 0.1", axis, got_min, want_min[axis])
		testing.expectf(t, math.abs(got_max - want_max[axis]) <= 0.1, "tbnr_q: bounds_max[%d] = %.4f, expected %.1f within 0.1", axis, got_max, want_max[axis])
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Bridge tessellation area matches the STEP mesh surface area from the exported AP242
//    B_SPLINE_SURFACE_WITH_KNOTS patch within 2%.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnr_nurbs_tessellate_matches_step_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnr_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, s_ok := tbrep_make_bilinear_nurbs_solid_patch("tbnr_area", {0, 0, 0}, {10, 0, 0}, {0, 8, 0}, {10, 8, 3}, alloc)
	testing.expect(t, s_ok, "tbnr_area: bilinear NURBS patch solid must build")
	if !s_ok {
		return
	}
	defer tbrep_destroy(&s)

	tris, tris_ok := tbrep_tessellate_nurbs_face(&s, 0, 12, 12, alloc)
	testing.expect(t, tris_ok, "tbnr_area: tbrep_tessellate_nurbs_face rejected the bilinear NURBS face")
	if !tris_ok {
		return
	}
	defer delete(tris, alloc)
	area_nurbs := tbnr_tris_area(tris)
	testing.expect(t, area_nurbs > 0.0, "tbnr_area: bridge-tessellated NURBS area must be positive")

	step, export_ok := export_nurbs_patch_step("tbnr_area", &s.nurbs_surfaces[0], alloc)
	defer tbnr_free_step(step, alloc)
	testing.expect(t, export_ok, "tbnr_area: export_nurbs_patch_step rejected the bilinear patch")
	if !export_ok {
		return
	}
	testing.expect(t, strings.contains(step, "B_SPLINE_SURFACE_WITH_KNOTS"), "tbnr_area: STEP document has no B_SPLINE_SURFACE_WITH_KNOTS entity")

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "tbnr_area: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	m, _, tess_ok := tessellate_step_file(&f, 12, alloc)
	testing.expect(t, tess_ok, "tbnr_area: tessellate_step_file rejected the exported document")
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	area_step := m.surface_area_mm2
	testing.expect(t, area_step > 0.0, "tbnr_area: STEP-tessellated surface area must be positive")
	if area_step > 0.0 {
		rel := math.abs(area_nurbs - area_step) / area_step
		testing.expectf(t, rel <= 0.02, "tbnr_area: NURBS tessellation area %.4f vs STEP area %.4f is %.2f%% off (must be within 2%%)", area_nurbs, area_step, rel * 100.0)
	}
}

// ---------------------------------------------------------------------------------------------
// 3. Analytic-only operations must cleanly refuse a solid carrying a .NURBS face, leaving the
//    solid intact and the tracking allocator with 0 leaks.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnr_solid_with_nurbs_face_rejects_analytic_ops :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnr_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, s_ok := tbrep_make_bilinear_nurbs_solid_patch("tbnr_guard", {0, 0, 0}, {10, 0, 0}, {0, 8, 0}, {10, 8, 3}, alloc)
	testing.expect(t, s_ok, "tbnr_guard: bilinear NURBS patch solid must build")
	if !s_ok {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect(t, tbrep_validate_solid(&s).valid, "tbnr_guard: the NURBS solid must validate before any analytic op")
	testing.expect_value(t, len(s.faces), 1)
	if len(s.faces) == 1 {
		testing.expect(t, s.faces[0].surf_kind == .NURBS, "tbnr_guard: the single face must be .NURBS")
	}

	_, _, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, !bounds_ok, "tbnr_guard: tbrep_analytic_bounds must reject a .NURBS solid")

	vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, !vol_ok, "tbnr_guard: tbrep_analytic_volume must reject a .NURBS solid")
	testing.expect_value(t, vol, 0.0)

	area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, !area_ok, "tbnr_guard: tbrep_analytic_surface_area must reject a .NURBS solid")
	testing.expect_value(t, area, 0.0)

	step, step_ok := export_tbrep_solid_step(&s, alloc)
	defer tbnr_free_step(step, alloc)
	testing.expect(t, !step_ok, "tbnr_guard: export_tbrep_solid_step must reject a .NURBS solid")
	testing.expect_value(t, len(step), 0)

	text, text_ok := tbrep_to_hwcad_text(&s, true, alloc)
	defer tbnr_free_step(text, alloc)
	testing.expect(t, !text_ok, "tbnr_guard: tbrep_to_hwcad_text must reject a .NURBS solid")
	testing.expect_value(t, len(text), 0)

	testing.expect(t, !tbrep_translate(&s, [3]f64{1, 2, 3}), "tbnr_guard: tbrep_translate must reject a .NURBS solid")
	testing.expect(t, !tbrep_rotate_z(&s, 0.5), "tbnr_guard: tbrep_rotate_z must reject a .NURBS solid")
	testing.expect(t, !tbrep_scale_uniform(&s, 2.0), "tbnr_guard: tbrep_scale_uniform must reject a .NURBS solid")
	testing.expect(t, !tbrep_mirror_x(&s), "tbnr_guard: tbrep_mirror_x must reject a .NURBS solid")

	testing.expect(t, tbrep_validate_solid(&s).valid, "tbnr_guard: rejected analytic ops must leave the NURBS solid valid")
	testing.expect(t, s.faces[0].surf_kind == .NURBS, "tbnr_guard: rejected analytic ops must leave the face .NURBS")
}
