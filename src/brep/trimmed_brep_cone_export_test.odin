// Role: Round-trip tests for the analytic cone / frustum AP242 exporter (tbcx_* series).
// Wiring: export_analytic_cone_step / export_analytic_frustum_step -> p21.parse ->
//         tessellate_step_file -> mesh.Tri_Mesh derived volume + bbox, plus the rejection guards
//         (non-positive height, negative radius, two zero radii, non-finite inputs).
// Note:   Every helper owns its `defer`s, so a @(test) only has to check one
//         mem.Tracking_Allocator once the work has returned.
package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Isoline resolution for these analytic solids: the lateral face is sampled from the
// CONICAL_SURFACE isolines, so 16 keeps the inscribed volume well inside the limits below.
TCX_GRID_RES :: 16

// Bbox slack for a tessellated rim: the inscribed polygon never exceeds the true circle, so only
// the inscribed shortfall is measured here.
TCX_BOUNDS_TOL :: 0.5

// Diffs the live allocation map after the helpers have returned, so every `defer` in the test has
// already run. Reports each surviving allocation with its source location.
@(private = "file")
tcx_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) -> bool {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "leaked %v bytes from %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	return leaks == 0
}

@(private = "file")
tcx_begin_tracking :: proc(track: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(track, context.allocator)
}

// Frees an exported document, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a non-owned pointer.
@(private = "file")
tcx_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
tcx_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// Asserts the tessellated bbox matches [lo, hi] axis by axis within `tol`.
@(private = "file")
tcx_expect_bounds :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, lo: [3]f64, hi: [3]f64, tol: f64, tag: string) -> bool {
	good := true
	for i in 0 ..< 3 {
		got_lo := f64(m.bounds_min[i])
		got_hi := f64(m.bounds_max[i])
		if !(math.abs(got_lo - lo[i]) <= tol) {
			testing.expectf(t, false, "%s: bounds_min[%d] = %v mm, expected %v mm within %v mm", tag, i, got_lo, lo[i], tol)
			good = false
		}
		if !(math.abs(got_hi - hi[i]) <= tol) {
			testing.expectf(t, false, "%s: bounds_max[%d] = %v mm, expected %v mm within %v mm", tag, i, got_hi, hi[i], tol)
			good = false
		}
	}
	return good
}

// A rejecting exporter must report ok == false and hand back an empty document, leaving nothing
// behind on `alloc` (the deferred free is a no-op for the empty string).
@(private = "file")
tcx_expect_reject :: proc(t: ^testing.T, tag: string, step: string, ok: bool, alloc: mem.Allocator) {
	defer tcx_free_step(step, alloc)
	testing.expectf(t, !ok, "%s: export_analytic_*_step must reject this input", tag)
	testing.expectf(t, len(step) == 0, "%s: rejecting exporter must return an empty string, got %v bytes", tag, len(step))
}

// Parses the exported document and tessellates it. The returned mesh is owned by the caller
// (`defer mesh.mesh_destroy`); the p21.File is released here because the tessellator only reads it
// during the call.
@(private = "file")
tcx_tessellate :: proc(t: ^testing.T, step: string, grid: int, tag: string, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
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
		return {}, stats, false
	}
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// ---------------------------------------------------------------------------------------------
// 1. Pointed cone: one CONICAL_SURFACE lateral face plus the planar base cap, so exactly two
//    ADVANCED_FACEs and a volume of pi*r^2*h/3.
// ---------------------------------------------------------------------------------------------

@(test)
test_tcx_pointed_cone_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tcx_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		tcx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	step, made := export_analytic_cone_step("tcx_cone", {0, 0, 0}, 10, 20, alloc)
	defer tcx_free_step(step, alloc)
	testing.expect(t, made, "tcx_cone: export_analytic_cone_step rejected r=10 h=20 at the origin")
	if !made {
		return
	}
	testing.expectf(t, strings.contains(step, "CONICAL_SURFACE"), "tcx_cone: STEP document has no CONICAL_SURFACE entity")
	faces := strings.count(step, "ADVANCED_FACE")
	testing.expectf(t, faces == 2, "tcx_cone: expected 2 ADVANCED_FACE entities (lateral + base cap), got %v", faces)

	m, stats, ok := tcx_tessellate(t, step, TCX_GRID_RES, "tcx_cone", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tcx_cone: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_cone == 1, "tcx_cone: expected 1 conical face, got %v", stats.faces_cone)
	testing.expectf(t, stats.faces_plane == 1, "tcx_cone: expected 1 planar face (base cap), got %v", stats.faces_plane)

	want_vol := math.PI * 100.0 * 20.0 / 3.0
	rel := tcx_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.08, "tcx_cone: volume %v mm^3 deviates %v from %v (limit 0.08)", m.volume_mm3, rel, want_vol)

	tcx_expect_bounds(t, &m, {-10, -10, 0}, {10, 10, 20}, TCX_BOUNDS_TOL, "tcx_cone")
}

// ---------------------------------------------------------------------------------------------
// 2. Standard frustum: lateral CONICAL_SURFACE plus two disk caps, so three ADVANCED_FACEs.
// ---------------------------------------------------------------------------------------------

@(test)
test_tcx_frustum_standard_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tcx_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		tcx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	step, made := export_analytic_frustum_step("tcx_frustum", {0, 0, 0}, 12, 5, 15, alloc)
	defer tcx_free_step(step, alloc)
	testing.expect(t, made, "tcx_frustum: export_analytic_frustum_step rejected r_bot=12 r_top=5 h=15")
	if !made {
		return
	}
	testing.expectf(t, strings.contains(step, "CONICAL_SURFACE"), "tcx_frustum: STEP document has no CONICAL_SURFACE entity")
	faces := strings.count(step, "ADVANCED_FACE")
	testing.expectf(t, faces == 3, "tcx_frustum: expected 3 ADVANCED_FACE entities (lateral + 2 caps), got %v", faces)

	m, stats, ok := tcx_tessellate(t, step, TCX_GRID_RES, "tcx_frustum", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tcx_frustum: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_cone == 1, "tcx_frustum: expected 1 conical face, got %v", stats.faces_cone)
	testing.expectf(t, stats.faces_plane == 2, "tcx_frustum: expected 2 planar caps, got %v", stats.faces_plane)

	want_vol := tbrep_frustum_volume(12, 5, 15)
	rel := tcx_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.06, "tcx_frustum: volume %v mm^3 deviates %v from %v (limit 0.06)", m.volume_mm3, rel, want_vol)
}

// ---------------------------------------------------------------------------------------------
// 3. Inverted cone: r_bottom == 0 puts the apex on the base plane, so the writer normalizes the
//    frame onto the wide end and the solid must still read back as one cone plus one cap.
// ---------------------------------------------------------------------------------------------

@(test)
test_tcx_frustum_inverted_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tcx_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		tcx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	step, made := export_analytic_frustum_step("tcx_inverted", {0, 0, 0}, 0, 9, 12, alloc)
	defer tcx_free_step(step, alloc)
	testing.expect(t, made, "tcx_inverted: export_analytic_frustum_step rejected the normalized inverted cone r_top=9 h=12")
	if !made {
		return
	}

	m, stats, ok := tcx_tessellate(t, step, TCX_GRID_RES, "tcx_inverted", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tcx_inverted: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_cone == 1, "tcx_inverted: expected 1 conical face, got %v", stats.faces_cone)

	want_vol := math.PI * 81.0 * 12.0 / 3.0
	rel := tcx_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.08, "tcx_inverted: volume %v mm^3 deviates %v from %v (limit 0.08)", m.volume_mm3, rel, want_vol)
}

// ---------------------------------------------------------------------------------------------
// 4. Offset frustum: the axis frame is translated to base_center, so the tessellated bbox must
//    follow the base point on all three axes.
// ---------------------------------------------------------------------------------------------

@(test)
test_tcx_offset_frustum_bounds :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tcx_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		tcx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	step, made := export_analytic_frustum_step("tcx_offset", {5, -4, 3}, 6, 3, 10, alloc)
	defer tcx_free_step(step, alloc)
	testing.expect(t, made, "tcx_offset: export_analytic_frustum_step rejected the base_center={5,-4,3} frustum")
	if !made {
		return
	}

	m, stats, ok := tcx_tessellate(t, step, TCX_GRID_RES, "tcx_offset", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tcx_offset: expected 0 skipped faces, got %v", stats.faces_skipped)
	tcx_expect_bounds(t, &m, {-1, -10, 3}, {11, 2, 13}, TCX_BOUNDS_TOL, "tcx_offset")
}

// ---------------------------------------------------------------------------------------------
// 5. Rejection guards: non-positive height, negative radii, two zero radii, and non-finite
//    center / radius / height must all hand back ("", false) with nothing left on the allocator.
// ---------------------------------------------------------------------------------------------

@(test)
test_tcx_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tcx_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		tcx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nan := math.nan_f64()

	// Non-positive height.
	step, ok := export_analytic_cone_step("tcx_zero_h", {0, 0, 0}, 5, 0, alloc)
	tcx_expect_reject(t, "zero_height", step, ok, alloc)
	step, ok = export_analytic_cone_step("tcx_neg_h", {0, 0, 0}, 5, -3, alloc)
	tcx_expect_reject(t, "negative_height", step, ok, alloc)

	// Negative radii on either end of a frustum.
	step, ok = export_analytic_frustum_step("tcx_neg_rbot", {0, 0, 0}, -2, 4, 10, alloc)
	tcx_expect_reject(t, "negative_rbottom", step, ok, alloc)
	step, ok = export_analytic_frustum_step("tcx_neg_rtop", {0, 0, 0}, 4, -2, 10, alloc)
	tcx_expect_reject(t, "negative_rtop", step, ok, alloc)

	// Both radii zero: no lateral surface is left to emit.
	step, ok = export_analytic_frustum_step("tcx_two_zero", {0, 0, 0}, 0, 0, 10, alloc)
	tcx_expect_reject(t, "two_zero_radii", step, ok, alloc)

	// Non-finite center, radius, and height.
	step, ok = export_analytic_cone_step("tcx_nan_center", {nan, 0, 0}, 5, 10, alloc)
	tcx_expect_reject(t, "nan_center", step, ok, alloc)
	step, ok = export_analytic_cone_step("tcx_nan_radius", {0, 0, 0}, nan, 10, alloc)
	tcx_expect_reject(t, "nan_radius", step, ok, alloc)
	step, ok = export_analytic_cone_step("tcx_nan_height", {0, 0, 0}, 5, nan, alloc)
	tcx_expect_reject(t, "nan_height", step, ok, alloc)
}
