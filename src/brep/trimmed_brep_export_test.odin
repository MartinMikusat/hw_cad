// Role: Round-trip tests for the trimmed B-Rep (tbrep_*) AP242 exporter.
// Wiring: tbrep_make_* / tbrep_add_sphere_face / tbrep_cut_plane -> export_tbrep_solid_step ->
//         p21.parse -> tessellate_step_file -> Tri_Mesh derived volume/area, plus the rejection
//         guards (nil / empty / NURBS-bearing solid) that must hand back ("", false).
// Note:   Every helper owns its `defer`s, so a @(test) only has to check one
//         mem.Tracking_Allocator once the work has returned.
package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

// Isoline resolution for the analytic (plane-only) solids: those tessellate exactly here.
TBX_GRID_RES :: 10

// Coarser-inscribed curved faces (cylinder bore, sphere) need a denser grid to stay inside the
// relative volume limits asserted below.
TBX_CURVED_GRID_RES :: 16

// STEP_Tess_Stats carries no aggregate "ok" counter, so the tessellated-face count is the sum of the
// per-kind counters; `faces_skipped` is asserted separately and must stay 0 for these exports.
@(private = "file")
tbx_faces_ok :: proc(stats: STEP_Tess_Stats) -> int {
	return stats.faces_plane + stats.faces_cyl + stats.faces_cone + stats.faces_sphere + stats.faces_torus + stats.faces_bspline
}

// Frees an exported document, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a non-owned pointer.
@(private = "file")
tbx_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
tbx_begin_tracking :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Diffs the live allocation map after the helpers have returned, so every `defer` in the test has
// already run. Reports each surviving allocation with its source location.
@(private = "file")
tbx_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) -> bool {
	leaks := 0
	for _, entry in tracker.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes from %v", tag, entry.size, entry.location)
		leaks += 1
	}
	for entry in tracker.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v from %v", tag, entry.memory, entry.location)
		leaks += 1
	}
	return leaks == 0
}

// Serializes `s`, parses the document back, and tessellates it. The returned mesh is owned by the
// caller (`defer mesh.mesh_destroy`); the p21.File is released here because the tessellator only
// reads it during the call.
@(private = "file")
tbx_roundtrip :: proc(t: ^testing.T, s: ^TBRep_Solid, grid: int, tag: string, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	step, export_ok := export_tbrep_solid_step(s, alloc)
	defer tbx_free_step(step, alloc)
	testing.expectf(t, export_ok, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !export_ok {
		return {}, {}, false
	}
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "%s: STEP document has no ADVANCED_FACE entity", tag)
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "%s: STEP document has no MANIFOLD_SOLID_BREP entity", tag)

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
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v", tag, stats.faces_skipped)
	if !tess_ok {
		return {}, {}, false
	}
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// Asserts an exporter that must refuse its input hands back exactly ("", false).
@(private = "file")
tbx_expect_reject :: proc(t: ^testing.T, tag: string, step: string, ok: bool, alloc: mem.Allocator) {
	defer tbx_free_step(step, alloc)
	testing.expectf(t, !ok, "%s: export_tbrep_solid_step must reject this solid", tag)
	testing.expectf(t, len(step) == 0, "%s: rejecting exporter must return an empty string, got %v bytes", tag, len(step))
}

@(private = "file")
tbx_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// ---------------------------------------------------------------------------------------------
// 1. Planar box: every face is an exact plane, so volume and area must come back bit-for-bit
//    (up to the tessellation tolerance).
// ---------------------------------------------------------------------------------------------

@(test)
test_tbx_box_export_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	tbx_begin_tracking(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	defer {
		tbx_expect_no_leaks(t, &tracker, "tbx_box")
		mem.tracking_allocator_destroy(&tracker)
	}

	s, made := tbrep_make_box("tbx_box", {0, 0, 0}, {40, 20, 10}, alloc)
	testing.expect(t, made, "tbrep_make_box must build the 40x20x10 box")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	m, stats, ok := tbx_roundtrip(t, &s, TBX_GRID_RES, "tbx_box", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_plane == 6, "tbx_box: expected 6 planar faces, got %v", stats.faces_plane)
	testing.expectf(t, tbx_faces_ok(stats) == 6, "tbx_box: expected 6 tessellated faces, got %v", tbx_faces_ok(stats))
	testing.expectf(t, math.abs(m.volume_mm3 - 8000.0) < 1.0, "tbx_box: volume %v mm^3 should be 8000 within 1.0", m.volume_mm3)
	testing.expectf(t, math.abs(m.surface_area_mm2 - 2800.0) < 1.0, "tbx_box: surface area %v mm^2 should be 2800 within 1.0", m.surface_area_mm2)
}

// ---------------------------------------------------------------------------------------------
// 2. Plate with a through hole: six planar faces plus the cylindrical bore.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbx_box_with_hole_export_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	tbx_begin_tracking(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	defer {
		tbx_expect_no_leaks(t, &tracker, "tbx_plate")
		mem.tracking_allocator_destroy(&tracker)
	}

	s, made := tbrep_make_box_with_through_hole("tbx_plate", {0, 0, 0}, {40, 30, 10}, {20, 15}, 5, 32, alloc)
	testing.expect(t, made, "tbrep_make_box_with_through_hole must build the 40x30x10 plate with an r=5 bore")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	m, stats, ok := tbx_roundtrip(t, &s, TBX_CURVED_GRID_RES, "tbx_plate", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_plane == 6, "tbx_plate: expected 6 planar faces, got %v", stats.faces_plane)
	testing.expectf(t, stats.faces_cyl == 1, "tbx_plate: expected 1 cylindrical face, got %v", stats.faces_cyl)
	testing.expectf(t, tbx_faces_ok(stats) == 7, "tbx_plate: expected 7 tessellated faces (6 plane + 1 cyl), got %v", tbx_faces_ok(stats))

	want_vol := 12000.0 - math.PI * 25.0 * 10.0
	rel := tbx_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.05, "tbx_plate: volume %v mm^3 deviates %v from %v (limit 0.05)", m.volume_mm3, rel, want_vol)
}

// ---------------------------------------------------------------------------------------------
// 3. Lone sphere face: a single SPHERICAL_SURFACE with its seam-slit loop.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbx_sphere_export_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	tbx_begin_tracking(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	defer {
		tbx_expect_no_leaks(t, &tracker, "tbx_sphere")
		mem.tracking_allocator_destroy(&tracker)
	}

	s: TBRep_Solid
	tbrep_init(&s, "tbx_sphere", alloc)
	defer tbrep_destroy(&s)

	added := tbrep_add_sphere_face(&s, {2, -1, 3}, 10)
	testing.expect(t, added, "tbrep_add_sphere_face must accept r=10 at (2, -1, 3)")
	if !added {
		return
	}

	m, stats, ok := tbx_roundtrip(t, &s, TBX_CURVED_GRID_RES, "tbx_sphere", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_sphere == 1, "tbx_sphere: expected 1 spherical face, got %v", stats.faces_sphere)
	testing.expectf(t, tbx_faces_ok(stats) == 1, "tbx_sphere: expected 1 tessellated face, got %v", tbx_faces_ok(stats))

	want_vol := (4.0 / 3.0) * math.PI * 1000.0
	rel := tbx_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.08, "tbx_sphere: volume %v mm^3 deviates %v from %v (limit 0.08)", m.volume_mm3, rel, want_vol)
}

// ---------------------------------------------------------------------------------------------
// 4. Diagonal plane cut: a 20^3 box (8000 mm^3) halved by the x=y plane keeps 4000 mm^3, so the
//    clipped planar faces must export and re-tessellate without skips.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbx_cut_plane_half_export_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	tbx_begin_tracking(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	defer {
		tbx_expect_no_leaks(t, &tracker, "tbx_cut")
		mem.tracking_allocator_destroy(&tracker)
	}

	full, made := tbrep_make_box("tbx_full", {0, 0, 0}, {20, 20, 20}, alloc)
	testing.expect(t, made, "tbrep_make_box must build the 20x20x20 box")
	if !made {
		return
	}
	defer tbrep_destroy(&full)

	half, cut := tbrep_cut_plane(&full, {10, 10, 0}, {1, 1, 0}, true, alloc)
	testing.expect(t, cut, "tbrep_cut_plane must halve the box along the x=y diagonal")
	if !cut {
		return
	}
	defer tbrep_destroy(&half)

	m, stats, ok := tbx_roundtrip(t, &half, TBX_GRID_RES, "tbx_cut", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, tbx_faces_ok(stats) > 0, "tbx_cut: expected at least one tessellated face, got %v", tbx_faces_ok(stats))
	rel := tbx_rel_err(m.volume_mm3, 4000.0)
	testing.expectf(t, rel < 0.02, "tbx_cut: half volume %v mm^3 deviates %v from 4000.0 (limit 0.02)", m.volume_mm3, rel)
}

// ---------------------------------------------------------------------------------------------
// 5. Rejection guards: nil solid, face-less solid, and a NURBS-bearing solid must all hand back
//    ("", false) and leave nothing on the tracking allocator.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbx_invalid_and_nurbs_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	tbx_begin_tracking(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	defer {
		tbx_expect_no_leaks(t, &tracker, "tbx_guards")
		mem.tracking_allocator_destroy(&tracker)
	}

	// Nil solid.
	nil_step, nil_ok := export_tbrep_solid_step(nil, alloc)
	tbx_expect_reject(t, "nil_solid", nil_step, nil_ok, alloc)

	// Initialised but face-less solid.
	empty: TBRep_Solid
	tbrep_init(&empty, "tbx_empty", alloc)
	defer tbrep_destroy(&empty)
	testing.expect(t, len(empty.faces) == 0, "a freshly initialised TBRep_Solid must carry no faces")

	empty_step, empty_ok := export_tbrep_solid_step(&empty, alloc)
	tbx_expect_reject(t, "empty_solid", empty_step, empty_ok, alloc)

	// NURBS-bearing solid: the writer only speaks analytic surfaces, so this must be refused whole.
	nurbs, nurbs_made := tbrep_make_bilinear_nurbs_solid_patch("tbx_nurbs", {0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {10, 10, 0}, alloc)
	testing.expect(t, nurbs_made, "tbrep_make_bilinear_nurbs_solid_patch must build the bilinear patch")
	if !nurbs_made {
		return
	}
	defer tbrep_destroy(&nurbs)
	testing.expect(t, len(nurbs.faces) == 1, "the NURBS patch solid must carry exactly one face")

	nurbs_step, nurbs_ok := export_tbrep_solid_step(&nurbs, alloc)
	tbx_expect_reject(t, "nurbs_solid", nurbs_step, nurbs_ok, alloc)
}
