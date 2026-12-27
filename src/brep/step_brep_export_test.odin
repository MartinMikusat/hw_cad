// Role: Round-trip tests for the analytic STEP B-rep exporters (box, cylinder, sphere, box-with-hole).
// Wiring: export_analytic_*_step -> p21.parse -> tessellate_step_file -> Tri_Mesh derived volume/area,
//         plus rejection guards for degenerate/invalid parameters. Every helper owns all of its
//         `defer`s, so each @(test) can check a mem.Tracking_Allocator once the work has returned.
package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

// Grid resolution used for every round-trip here; the analytic exporters only emit planes,
// cylinders and spheres, all of which tessellate exactly at this resolution.
SBE_GRID_RES :: 10

// Absolute tolerance (mm) for tessellated bounding boxes of the planar box case.
SBE_BOX_BOUNDS_TOL :: 1.0e-3
// Absolute tolerance (mm) for the polygonal-inscribed curved cases.
SBE_CURVED_BOUNDS_TOL :: 0.3
// Absolute tolerance (mm) for the single-sphere bbox, whose facets are coarser at the poles.
SBE_SPHERE_BOUNDS_TOL :: 0.5

// STEP_Tess_Stats has no aggregate "ok" counter, so the tessellated-face count is the sum of the
// per-kind counters; `faces_skipped` is asserted separately and must stay 0 for these exports.
@(private = "file")
sbe_faces_ok :: proc(stats: STEP_Tess_Stats) -> int {
	return stats.faces_plane + stats.faces_cyl + stats.faces_cone + stats.faces_sphere + stats.faces_torus + stats.faces_bspline
}

// Frees an exported document, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a non-owned pointer.
@(private = "file")
sbe_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
sbe_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// Asserts the tessellated bbox matches [lo, hi] axis by axis within `tol`.
@(private = "file")
sbe_expect_bounds :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, lo: [3]f64, hi: [3]f64, tol: f64, tag: string) -> bool {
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
	if !sbe_bounds_finite(m) {
		testing.expectf(t, false, "%s: tessellated bounds are not finite", tag)
		good = false
	}
	return good
}

@(private = "file")
sbe_bounds_finite :: proc(m: ^mesh.Tri_Mesh) -> bool {
	for i in 0 ..< 3 {
		if math.is_nan(f64(m.bounds_min[i])) || math.is_nan(f64(m.bounds_max[i])) {
			return false
		}
	}
	return true
}

// A rejecting exporter must report ok == false and hand back an empty document.
@(private = "file")
sbe_expect_reject :: proc(t: ^testing.T, tag: string, step: string, ok: bool, alloc: mem.Allocator) -> bool {
	good := true
	if ok {
		testing.expectf(t, false, "%s: exporter accepted an invalid input", tag)
		good = false
	}
	if step != "" {
		testing.expectf(t, false, "%s: rejecting exporter returned a %v-byte document", tag, len(step))
		good = false
		delete(step, alloc)
	}
	return good
}

@(private = "file")
sbe_reject_box :: proc(t: ^testing.T, tag: string, origin: [3]f64, size: [3]f64, alloc: mem.Allocator) {
	step, ok := export_analytic_box_step(tag, origin, size, alloc)
	sbe_expect_reject(t, tag, step, ok, alloc)
}

@(private = "file")
sbe_reject_cylinder :: proc(t: ^testing.T, tag: string, base_center: [3]f64, radius: f64, height: f64, alloc: mem.Allocator) {
	step, ok := export_analytic_cylinder_step(tag, base_center, radius, height, alloc)
	sbe_expect_reject(t, tag, step, ok, alloc)
}

@(private = "file")
sbe_reject_sphere :: proc(t: ^testing.T, tag: string, center: [3]f64, radius: f64, alloc: mem.Allocator) {
	step, ok := export_analytic_sphere_step(tag, center, radius, alloc)
	sbe_expect_reject(t, tag, step, ok, alloc)
}

@(private = "file")
sbe_reject_box_with_hole :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	size: [3]f64,
	hole_xy: [2]f64,
	hole_r: f64,
	alloc: mem.Allocator,
) {
	step, ok := export_analytic_box_with_hole_step(tag, origin, size, hole_xy, hole_r, alloc)
	sbe_expect_reject(t, tag, step, ok, alloc)
}

// Diffs the live allocation map after the helpers have returned, so every `defer` in this file has
// already run. Reports each surviving allocation with its source location.
@(private = "file")
sbe_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) -> bool {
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

@(private = "file")
sbe_run_box :: proc(t: ^testing.T, alloc: mem.Allocator) {
	step, ok := export_analytic_box_step("sbe_box", {0, 0, 0}, {40, 20, 10}, alloc)
	defer sbe_free_step(step, alloc)
	testing.expectf(t, ok, "export_analytic_box_step rejected a 40x20x10 box at the origin")
	if !ok {
		return
	}
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "box: STEP document has no ADVANCED_FACE entity")
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "box: STEP document has no MANIFOLD_SOLID_BREP entity")

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "box: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	m, stats, tess_ok := tessellate_step_file(&f, SBE_GRID_RES, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, tess_ok, "box: tessellate_step_file rejected the exported document")
	testing.expectf(t, stats.faces_skipped == 0, "box: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, sbe_faces_ok(stats) == 6, "box: expected 6 tessellated faces, got %v", sbe_faces_ok(stats))
	if !tess_ok {
		return
	}
	testing.expectf(t, m.tri_count > 0, "box: tessellated mesh has no triangles")

	sbe_expect_bounds(t, &m, {0, 0, 0}, {40, 20, 10}, SBE_BOX_BOUNDS_TOL, "box")
	testing.expectf(t, math.abs(m.volume_mm3 - 8000.0) < 1.0, "box: volume %v mm^3 should be 8000 within 1.0", m.volume_mm3)
	testing.expectf(t, math.abs(m.surface_area_mm2 - 2800.0) < 1.0, "box: surface area %v mm^2 should be 2800 within 1.0", m.surface_area_mm2)
}

@(private = "file")
sbe_run_cylinder :: proc(t: ^testing.T, alloc: mem.Allocator) {
	step, ok := export_analytic_cylinder_step("sbe_cyl", {5, -3, 2}, 8, 25, alloc)
	defer sbe_free_step(step, alloc)
	testing.expectf(t, ok, "export_analytic_cylinder_step rejected r=8 h=25 cylinder at (5,-3,2)")
	if !ok {
		return
	}
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "cylinder: STEP document has no ADVANCED_FACE entity")
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "cylinder: STEP document has no MANIFOLD_SOLID_BREP entity")

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "cylinder: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	m, stats, tess_ok := tessellate_step_file(&f, SBE_GRID_RES, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, tess_ok, "cylinder: tessellate_step_file rejected the exported document")
	testing.expectf(t, stats.faces_skipped == 0, "cylinder: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, sbe_faces_ok(stats) == 3, "cylinder: expected 3 tessellated faces (2 caps + lateral), got %v", sbe_faces_ok(stats))
	if !tess_ok {
		return
	}
	testing.expectf(t, m.tri_count > 0, "cylinder: tessellated mesh has no triangles")

	sbe_expect_bounds(t, &m, {-3, -11, 2}, {13, 5, 27}, SBE_CURVED_BOUNDS_TOL, "cylinder")

	want_vol := math.PI * 64.0 * 25.0
	rel := sbe_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.05, "cylinder: volume %v mm^3 deviates %v from pi*64*25 = %v (limit 0.05)", m.volume_mm3, rel, want_vol)
}

@(private = "file")
sbe_run_sphere :: proc(t: ^testing.T, alloc: mem.Allocator) {
	step, ok := export_analytic_sphere_step("sbe_sphere", {0, 0, 0}, 10, alloc)
	defer sbe_free_step(step, alloc)
	testing.expectf(t, ok, "export_analytic_sphere_step rejected an r=10 sphere at the origin")
	if !ok {
		return
	}
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "sphere: STEP document has no ADVANCED_FACE entity")
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "sphere: STEP document has no MANIFOLD_SOLID_BREP entity")

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "sphere: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	m, stats, tess_ok := tessellate_step_file(&f, SBE_GRID_RES, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, tess_ok, "sphere: tessellate_step_file rejected the exported document")
	testing.expectf(t, stats.faces_skipped == 0, "sphere: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, sbe_faces_ok(stats) == 1, "sphere: expected 1 tessellated face, got %v", sbe_faces_ok(stats))
	if !tess_ok {
		return
	}
	testing.expectf(t, m.tri_count > 0, "sphere: tessellated mesh has no triangles")

	sbe_expect_bounds(t, &m, {-10, -10, -10}, {10, 10, 10}, SBE_SPHERE_BOUNDS_TOL, "sphere")

	want_vol := (4.0 / 3.0) * math.PI * 1000.0
	rel := sbe_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.08, "sphere: volume %v mm^3 deviates %v from 4/3*pi*1000 = %v (limit 0.08)", m.volume_mm3, rel, want_vol)
}

@(private = "file")
sbe_run_box_with_hole :: proc(t: ^testing.T, alloc: mem.Allocator) {
	step, ok := export_analytic_box_with_hole_step("sbe_hole", {0, 0, 0}, {40, 30, 10}, {20, 15}, 5, alloc)
	defer sbe_free_step(step, alloc)
	testing.expectf(t, ok, "export_analytic_box_with_hole_step rejected 40x30x10 box with r=5 hole at (20,15)")
	if !ok {
		return
	}
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "box_with_hole: STEP document has no ADVANCED_FACE entity")
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "box_with_hole: STEP document has no MANIFOLD_SOLID_BREP entity")

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "box_with_hole: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	m, stats, tess_ok := tessellate_step_file(&f, SBE_GRID_RES, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, tess_ok, "box_with_hole: tessellate_step_file rejected the exported document")
	testing.expectf(t, stats.faces_skipped == 0, "box_with_hole: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, sbe_faces_ok(stats) == 7, "box_with_hole: expected 7 tessellated faces, got %v", sbe_faces_ok(stats))
	if !tess_ok {
		return
	}
	testing.expectf(t, m.tri_count > 0, "box_with_hole: tessellated mesh has no triangles")

	// Prismatic bore: 40*30*10 = 12000 outer minus pi*5^2*10 = 785.398 bore.
	want_vol := 12000.0 - math.PI * 25.0 * 10.0
	rel := sbe_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.05, "box_with_hole: volume %v mm^3 deviates %v from 12000 - pi*25*10 = %v (limit 0.05)", m.volume_mm3, rel, want_vol)
}

@(test)
test_sbe_box_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	sbe_run_box(t, mem.tracking_allocator(&tracker))
	sbe_expect_no_leaks(t, &tracker, "box")
}

@(test)
test_sbe_cylinder_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	sbe_run_cylinder(t, mem.tracking_allocator(&tracker))
	sbe_expect_no_leaks(t, &tracker, "cylinder")
}

@(test)
test_sbe_sphere_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	sbe_run_sphere(t, mem.tracking_allocator(&tracker))
	sbe_expect_no_leaks(t, &tracker, "sphere")
}

@(test)
test_sbe_box_with_hole_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	sbe_run_box_with_hole(t, mem.tracking_allocator(&tracker))
	sbe_expect_no_leaks(t, &tracker, "box_with_hole")
}

@(test)
test_sbe_invalid_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	nan := math.nan_f64()

	// Non-positive box extents.
	sbe_reject_box(t, "box_zero_x", {0, 0, 0}, {0, 20, 10}, alloc)
	sbe_reject_box(t, "box_negative_y", {0, 0, 0}, {40, -20, 10}, alloc)

	// Non-positive cylinder radius / height.
	sbe_reject_cylinder(t, "cyl_zero_r", {0, 0, 0}, 0, 25, alloc)
	sbe_reject_cylinder(t, "cyl_zero_h", {0, 0, 0}, 8, 0, alloc)
	sbe_reject_cylinder(t, "cyl_negative_h", {0, 0, 0}, 8, -25, alloc)

	// Non-positive sphere radius.
	sbe_reject_sphere(t, "sphere_zero_r", {0, 0, 0}, 0, alloc)
	sbe_reject_sphere(t, "sphere_negative_r", {0, 0, 0}, -10, alloc)

	// Non-finite origin / center.
	sbe_reject_box(t, "box_nan_origin", {nan, 0, 0}, {40, 20, 10}, alloc)
	sbe_reject_cylinder(t, "cyl_nan_base", {0, nan, 0}, 8, 25, alloc)
	sbe_reject_sphere(t, "sphere_nan_center", {0, 0, nan}, 10, alloc)

	// Hole that overhangs the 40x30 footprint (r=20 cannot fit around (20,15)).
	sbe_reject_box_with_hole(t, "hole_overhang", {0, 0, 0}, {40, 30, 10}, {20, 15}, 20, alloc)
	// Hole tangent to the x=0 wall: the bore would open the side face.
	sbe_reject_box_with_hole(t, "hole_tangent", {0, 0, 0}, {40, 30, 10}, {5, 15}, 5, alloc)

	sbe_expect_no_leaks(t, &tracker, "invalid_guards")
}
