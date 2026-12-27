// Role: Regression tests for the analytic trimmed B-Rep primitive builders
//       (tbrep_make_cylinder / tbrep_make_sphere / tbrep_make_rounded_plate) plus the
//       face-census and analytic-AABB queries (tbrep_face_counts / tbrep_analytic_bounds).
// Wiring: tbrep_make_* -> tbrep_analytic_bounds (exact conservative AABB) and
//         export_tbrep_solid_step -> p21.parse -> tessellate_step_file (STEP round trip),
//         or tbrep_tessellate directly for the rounded plate volume check.
// Note:   Every @(test) runs under one mem.Tracking_Allocator and asserts 0 outstanding
//         allocations and 0 bad frees from a single defer, so all solids/meshes must be
//         destroyed inside the test body.
package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

// Isoline resolution for the STEP round trips: the analytic curved faces (cylinder wall, sphere)
// are inscribed by this grid, which keeps the volumes inside the relative limits asserted below.
TBP_GRID_RES :: 16

// The rounded plate is a plane-only shell, but its footprint carries 12-segment corner arcs, so a
// denser grid keeps the cap triangulation faithful to the polygon-accurate volume.
TBP_PLATE_GRID_RES :: 24

// ---------------------------------------------------------------------------------------------
// Local helpers (prefix `tbp_`, distinct from the file-private helpers in
// trimmed_brep_primitives.odin).
// ---------------------------------------------------------------------------------------------

@(private = "file")
tbp_track_begin :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Must run only after every solid, mesh and STEP document built with the tracking allocator has
// been released, i.e. from the deferred block that also destroys the tracker.
@(private = "file")
tbp_track_check_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) -> bool {
	clean := true
	for _, entry in tracker.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
		clean = false
	}
	for entry in tracker.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v allocated at %v", tag, entry.memory, entry.location)
		clean = false
	}
	return clean
}

// Frees an exporter result, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length delete of a non-owned pointer.
@(private = "file")
tbp_free_step_buf :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
tbp_near_eq :: proc(got, want, tol: f64) -> bool {
	return math.abs(got - want) <= tol
}

@(private = "file")
tbp_rel_diff :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// Runtime NaN without depending on a specific math helper: inf - inf is NaN, and neither side is
// a compile-time constant, so the guard checks below really see a non-finite value.
@(private = "file")
tbp_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

// Asserts the analytic AABB matches `want_lo..want_hi` on every axis.
@(private = "file")
tbp_bounds_check :: proc(
	t: ^testing.T,
	lo: [3]f64,
	hi: [3]f64,
	want_lo: [3]f64,
	want_hi: [3]f64,
	tol: f64,
	tag: string,
) {
	for i in 0 ..< 3 {
		testing.expectf(
			t,
			tbp_near_eq(lo[i], want_lo[i], tol),
			"%s: bounds lo[%d] = %.6f, want %.6f (+-%v)",
			tag,
			i,
			lo[i],
			want_lo[i],
			tol,
		)
		testing.expectf(
			t,
			tbp_near_eq(hi[i], want_hi[i], tol),
			"%s: bounds hi[%d] = %.6f, want %.6f (+-%v)",
			tag,
			i,
			hi[i],
			want_hi[i],
			tol,
		)
	}
}

// Serializes `s`, parses the document back and tessellates it, asserting that the export is
// complete (0 skipped faces). The returned mesh is owned by the caller (`defer mesh_destroy`);
// the p21.File and the STEP text are released here because nothing outlives the call.
@(private = "file")
tbp_export_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, ok: bool) {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer tbp_free_step_buf(step, alloc)
	testing.expectf(t, exported, "%s: export_tbrep_solid_step rejected the primitive", tag)
	if !exported {
		return {}, false
	}

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, false
	}

	stats: STEP_Tess_Stats
	tess_ok: bool
	m, stats, tess_ok = tessellate_step_file(&f, grid, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v", tag, stats.faces_skipped)
	if !tess_ok {
		mesh.mesh_destroy(&m)
		return {}, false
	}
	if m.tri_count <= 0 {
		testing.expectf(t, false, "%s: tessellated mesh carries no triangles", tag)
		mesh.mesh_destroy(&m)
		return {}, false
	}
	return m, true
}

// ---------------------------------------------------------------------------------------------
// 1. Cylinder: closed 3-face shell (lateral CYLINDRICAL_SURFACE + two PLANE caps), exact analytic
//    AABB, and a STEP round trip whose volume tracks pi * r^2 * h.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbp_cylinder_counts_bounds_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbp_track_begin(&track)
	defer {
		tbp_track_check_leaks(t, &track, "tbp_cyl")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s, made := tbrep_make_cylinder("tbp_cyl", {5, -3, 2}, 8, 25, 32, alloc)
	testing.expect(t, made, "tbrep_make_cylinder must accept r=8, h=25 at (5, -3, 2)")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 3)
	testing.expect_value(t, counts.plane, 2)
	testing.expect_value(t, counts.cylinder, 1)
	testing.expect_value(t, counts.sphere, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	lo, hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, bounds_ok, "tbrep_analytic_bounds must accept the all-analytic cylinder")
	if bounds_ok {
		tbp_bounds_check(t, lo, hi, {-3, -11, 2}, {13, 5, 27}, 1e-4, "tbp_cyl")
	}

	m, roundtrip_ok := tbp_export_roundtrip(t, &s, TBP_GRID_RES, "tbp_cyl", alloc)
	if !roundtrip_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	want_vol := math.PI * 64.0 * 25.0
	got_vol := math.abs(m.volume_mm3)
	rel := tbp_rel_diff(got_vol, want_vol)
	testing.expectf(t, rel < 0.05, "tbp_cyl: volume %.6f mm^3 deviates %v from %.6f (limit 0.05)", got_vol, rel, want_vol)
}

// ---------------------------------------------------------------------------------------------
// 2. Sphere: a single closed SPHERICAL_SURFACE face, exact analytic AABB, and a STEP round trip
//    whose volume tracks 4/3 * pi * r^3.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbp_sphere_counts_bounds_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbp_track_begin(&track)
	defer {
		tbp_track_check_leaks(t, &track, "tbp_sph")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s, made := tbrep_make_sphere("tbp_sph", {1, 2, 3}, 10, alloc)
	testing.expect(t, made, "tbrep_make_sphere must accept r=10 at (1, 2, 3)")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.total, 1)
	testing.expect_value(t, counts.sphere, 1)
	testing.expect_value(t, counts.plane, 0)
	testing.expect_value(t, counts.cylinder, 0)
	testing.expect_value(t, counts.cone, 0)
	testing.expect_value(t, counts.torus, 0)
	testing.expect_value(t, counts.nurbs, 0)

	lo, hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, bounds_ok, "tbrep_analytic_bounds must accept the all-analytic sphere")
	if bounds_ok {
		tbp_bounds_check(t, lo, hi, {-9, -8, -7}, {11, 12, 13}, 1e-4, "tbp_sph")
	}

	m, roundtrip_ok := tbp_export_roundtrip(t, &s, TBP_GRID_RES, "tbp_sph", alloc)
	if !roundtrip_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	want_vol := (4.0 / 3.0) * math.PI * 1000.0
	got_vol := math.abs(m.volume_mm3)
	rel := tbp_rel_diff(got_vol, want_vol)
	testing.expectf(t, rel < 0.08, "tbp_sph: volume %.6f mm^3 deviates %v from %.6f (limit 0.08)", got_vol, rel, want_vol)
}

// ---------------------------------------------------------------------------------------------
// 3. NEMA 17 rounded plate: exact [0..42.3]^2 x [0..5] AABB, tessellated volume equal to the
//    profile area times the height (corners lose r^2 * (1 - pi/4) each), and a clean STEP export.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbp_rounded_plate_nema17_volume_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbp_track_begin(&track)
	defer {
		tbp_track_check_leaks(t, &track, "tbp_nema")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s, made := tbrep_make_rounded_plate("tbp_nema", {0, 0, 0}, 42.3, 42.3, 5.0, 3.0, 12, alloc)
	testing.expect(t, made, "tbrep_make_rounded_plate must accept 42.3 x 42.3 x 5.0 with r=3 corners")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	faces := tbrep_face_counts(&s)
	testing.expectf(t, faces.total >= 4, "tbp_nema: expected at least 4 faces (2 caps + walls), got %v", faces.total)
	testing.expect_value(t, faces.plane, faces.total)
	testing.expect_value(t, faces.cylinder, 0)
	testing.expect_value(t, faces.nurbs, 0)

	lo, hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, bounds_ok, "tbrep_analytic_bounds must accept the all-planar rounded plate")
	if bounds_ok {
		tbp_bounds_check(t, lo, hi, {0, 0, 0}, {42.3, 42.3, 5.0}, 1e-4, "tbp_nema")
	}

	plate_mesh, tess_ok := tbrep_tessellate(&s, TBP_PLATE_GRID_RES, alloc)
	testing.expect(t, tess_ok, "tbrep_tessellate must produce triangles for the rounded plate")
	if tess_ok {
		defer mesh.mesh_destroy(&plate_mesh)

		want_vol := 42.3 * 42.3 * 5.0 - 4.0 * 9.0 * (1.0 - math.PI / 4.0) * 5.0
		got_vol := math.abs(plate_mesh.volume_mm3)
		rel := tbp_rel_diff(got_vol, want_vol)
		testing.expectf(t, rel < 0.01, "tbp_nema: volume %.6f mm^3 deviates %v from %.6f (limit 0.01)", got_vol, rel, want_vol)
	}

	step_mesh, roundtrip_ok := tbp_export_roundtrip(t, &s, TBP_GRID_RES, "tbp_nema", alloc)
	if !roundtrip_ok {
		return
	}
	defer mesh.mesh_destroy(&step_mesh)
	testing.expectf(t, step_mesh.tri_count > 0, "tbp_nema: STEP round trip produced no triangles")
}

// ---------------------------------------------------------------------------------------------
// 4. Query guards: the census of a nil solid is all zeros, and the analytic AABB query refuses a
//    nil solid, a face-less solid and any solid carrying a NURBS face.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbp_face_counts_nil_and_nurbs_bounds_guard :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbp_track_begin(&track)
	defer {
		tbp_track_check_leaks(t, &track, "tbp_guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nil_counts := tbrep_face_counts(nil)
	testing.expect_value(t, nil_counts.total, 0)
	testing.expect_value(t, nil_counts.plane, 0)
	testing.expect_value(t, nil_counts.cylinder, 0)
	testing.expect_value(t, nil_counts.sphere, 0)
	testing.expect_value(t, nil_counts.cone, 0)
	testing.expect_value(t, nil_counts.torus, 0)
	testing.expect_value(t, nil_counts.nurbs, 0)

	nil_lo, nil_hi, nil_ok := tbrep_analytic_bounds(nil)
	testing.expect(t, !nil_ok, "tbrep_analytic_bounds must refuse a nil solid")
	testing.expect_value(t, nil_lo, [3]f64{})
	testing.expect_value(t, nil_hi, [3]f64{})

	empty: TBRep_Solid
	tbrep_init(&empty, "tbp_empty", alloc)
	defer tbrep_destroy(&empty)
	testing.expect(t, len(empty.faces) == 0, "a freshly initialised TBRep_Solid must carry no faces")
	empty_lo, empty_hi, empty_ok := tbrep_analytic_bounds(&empty)
	testing.expect(t, !empty_ok, "tbrep_analytic_bounds must refuse a face-less solid")
	testing.expect_value(t, empty_lo, [3]f64{})
	testing.expect_value(t, empty_hi, [3]f64{})

	nurbs, nurbs_made := tbrep_make_bilinear_nurbs_solid_patch(
		"tbp_nurbs",
		{0, 0, 0},
		{10, 0, 0},
		{0, 10, 0},
		{10, 10, 0},
		alloc,
	)
	testing.expect(t, nurbs_made, "tbrep_make_bilinear_nurbs_solid_patch must build the bilinear patch")
	if !nurbs_made {
		return
	}
	defer tbrep_destroy(&nurbs)

	nurbs_counts := tbrep_face_counts(&nurbs)
	testing.expect_value(t, nurbs_counts.total, 1)
	testing.expect_value(t, nurbs_counts.nurbs, 1)
	testing.expect_value(t, nurbs_counts.plane, 0)

	nurbs_lo, nurbs_hi, nurbs_ok := tbrep_analytic_bounds(&nurbs)
	testing.expect(t, !nurbs_ok, "tbrep_analytic_bounds must refuse a solid carrying a NURBS face")
	testing.expect_value(t, nurbs_lo, [3]f64{})
	testing.expect_value(t, nurbs_hi, [3]f64{})
}

// ---------------------------------------------------------------------------------------------
// 5. Builder guards: non-finite or non-positive radius/height and out-of-range corner radii must
//    all be refused before any allocation is handed to the caller.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbp_invalid_primitive_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbp_track_begin(&track)
	defer {
		tbp_track_check_leaks(t, &track, "tbp_invalid")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nan := tbp_nan()
	testing.expectf(t, math.is_nan(nan), "the NaN probe must really produce NaN, got %v", nan)

	// Cylinder: radius, height and the base centre all have to be finite and positive-sized.
	_, cyl_zero_r := tbrep_make_cylinder("tbp_bad_cyl_r0", {0, 0, 0}, 0, 10, 32, alloc)
	testing.expect(t, !cyl_zero_r, "tbrep_make_cylinder must reject radius = 0")
	_, cyl_neg_r := tbrep_make_cylinder("tbp_bad_cyl_neg", {0, 0, 0}, -4, 10, 32, alloc)
	testing.expect(t, !cyl_neg_r, "tbrep_make_cylinder must reject a negative radius")
	_, cyl_nan_r := tbrep_make_cylinder("tbp_bad_cyl_nan", {0, 0, 0}, nan, 10, 32, alloc)
	testing.expect(t, !cyl_nan_r, "tbrep_make_cylinder must reject a NaN radius")
	_, cyl_zero_h := tbrep_make_cylinder("tbp_bad_cyl_h0", {0, 0, 0}, 5, 0, 32, alloc)
	testing.expect(t, !cyl_zero_h, "tbrep_make_cylinder must reject height = 0")
	_, cyl_neg_h := tbrep_make_cylinder("tbp_bad_cyl_hneg", {0, 0, 0}, 5, -2, 32, alloc)
	testing.expect(t, !cyl_neg_h, "tbrep_make_cylinder must reject a negative height")
	_, cyl_nan_h := tbrep_make_cylinder("tbp_bad_cyl_hnan", {0, 0, 0}, 5, nan, 32, alloc)
	testing.expect(t, !cyl_nan_h, "tbrep_make_cylinder must reject a NaN height")
	_, cyl_nan_c := tbrep_make_cylinder("tbp_bad_cyl_cnan", {nan, 0, 0}, 5, 10, 32, alloc)
	testing.expect(t, !cyl_nan_c, "tbrep_make_cylinder must reject a NaN base centre")

	// Sphere: same radius contract.
	_, sph_zero_r := tbrep_make_sphere("tbp_bad_sph_r0", {0, 0, 0}, 0, alloc)
	testing.expect(t, !sph_zero_r, "tbrep_make_sphere must reject radius = 0")
	_, sph_neg_r := tbrep_make_sphere("tbp_bad_sph_neg", {0, 0, 0}, -2, alloc)
	testing.expect(t, !sph_neg_r, "tbrep_make_sphere must reject a negative radius")
	_, sph_nan_r := tbrep_make_sphere("tbp_bad_sph_nan", {0, 0, 0}, nan, alloc)
	testing.expect(t, !sph_nan_r, "tbrep_make_sphere must reject a NaN radius")

	// Rounded plate: corner_r must be finite and satisfy 2 * corner_r < min(w, d); w/d/h positive.
	_, plate_neg_corner := tbrep_make_rounded_plate("tbp_bad_rp_neg", {0, 0, 0}, 42.3, 42.3, 5.0, -1.0, 12, alloc)
	testing.expect(t, !plate_neg_corner, "tbrep_make_rounded_plate must reject a negative corner radius")
	_, plate_fat_corner := tbrep_make_rounded_plate("tbp_bad_rp_fat", {0, 0, 0}, 42.3, 42.3, 5.0, 21.15, 12, alloc)
	testing.expect(t, !plate_fat_corner, "tbrep_make_rounded_plate must reject 2 * corner_r >= min(w, d)")
	_, plate_wide_corner := tbrep_make_rounded_plate("tbp_bad_rp_wide", {0, 0, 0}, 10, 40, 5.0, 5.0, 12, alloc)
	testing.expect(t, !plate_wide_corner, "tbrep_make_rounded_plate must reject 2 * corner_r >= min(w, d) on a 10x40 footprint")
	_, plate_zero_w := tbrep_make_rounded_plate("tbp_bad_rp_w0", {0, 0, 0}, 0, 42.3, 5.0, 1.0, 12, alloc)
	testing.expect(t, !plate_zero_w, "tbrep_make_rounded_plate must reject w = 0")
	_, plate_nan_h := tbrep_make_rounded_plate("tbp_bad_rp_hnan", {0, 0, 0}, 42.3, 42.3, nan, 1.0, 12, alloc)
	testing.expect(t, !plate_nan_h, "tbrep_make_rounded_plate must reject a NaN height")

	// A rejected builder must never hand back a live solid.
	sph_check, sph_made := tbrep_make_sphere("tbp_bad_sph_check", {0, 0, 0}, 0, alloc)
	testing.expect(t, !sph_made, "tbrep_make_sphere must still reject radius = 0 on a second call")
	testing.expect_value(t, len(sph_check.faces), 0)
}
