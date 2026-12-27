package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

// Role:   Behavioural tests for analytic plane mirroring of TBRep_Solid
//         (tbrep_mirror_plane / tbrep_mirror_x / tbrep_mirror_y / tbrep_mirror_z):
//         axis-aligned bounds and involution, volume/area preservation under an oblique mirror,
//         plate-with-holes export round trip, curved primitives staying valid, and the rejection
//         guards that must not mutate the solid.
// Wiring: tbrep_make_box / tbrep_make_plate_with_holes / tbrep_make_cylinder / tbrep_make_cone /
//         tbrep_make_sphere / tbrep_make_torus / tbrep_make_bilinear_nurbs_solid_patch ->
//         tbrep_mirror_* -> tbrep_analytic_bounds / tbrep_analytic_volume /
//         tbrep_analytic_surface_area / tbrep_validate_solid, and
//         export_tbrep_solid_step -> p21.parse -> tessellate_step_file.
// Note:   Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its FIRST
//         defer, so it runs after the solid defers below it that free the geometry.

@(private = "file")
tbm_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbm: leaked %v bytes allocated at %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbm: bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "tbm: expected 0 leaks/bad frees, got %v", leaks)
}

// Runtime NaN: inf - inf is evaluated at run time, so the guards under test really see a
// non-finite value instead of a folded compile-time constant.
@(private = "file")
tbm_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

@(private = "file")
tbm_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

@(private = "file")
tbm_expect_bounds :: proc(t: ^testing.T, tag: string, got_lo, got_hi, want_lo, want_hi: [3]f64, tol: f64) {
	for i in 0 ..< 3 {
		if !(math.abs(got_lo[i] - want_lo[i]) <= tol) {
			testing.expectf(t, false, "%s: bounds_min[%d] = %.12f, want %.12f (+-%.12g)", tag, i, got_lo[i], want_lo[i], tol)
		}
		if !(math.abs(got_hi[i] - want_hi[i]) <= tol) {
			testing.expectf(t, false, "%s: bounds_max[%d] = %.12f, want %.12f (+-%.12g)", tag, i, got_hi[i], want_hi[i], tol)
		}
	}
}

// Structural equality of two solids, used to prove that a rejected mirror call did not mutate the
// analytic input: ids, surface kinds, frames, UV domains, same_sense flags and trim loops must all
// be bit-identical.
@(private = "file")
tbm_same_geometry :: proc(a, b: ^TBRep_Solid) -> bool {
	if a == nil || b == nil {
		return a == b
	}
	if len(a.faces) != len(b.faces) || len(a.nurbs_surfaces) != len(b.nurbs_surfaces) {
		return false
	}
	for i in 0 ..< len(a.faces) {
		fa := &a.faces[i]
		fb := &b.faces[i]
		if fa.id != fb.id || fa.surf_kind != fb.surf_kind || fa.nurbs_index != fb.nurbs_index {
			return false
		}
		if fa.same_sense != fb.same_sense {
			return false
		}
		if fa.u_min != fb.u_min || fa.u_max != fb.u_max || fa.v_min != fb.v_min || fa.v_max != fb.v_max {
			return false
		}
		ra := fa.analytic.frame
		rb := fb.analytic.frame
		if ra.origin != rb.origin || ra.x_dir != rb.x_dir || ra.y_dir != rb.y_dir || ra.z_dir != rb.z_dir {
			return false
		}
		if len(fa.loops) != len(fb.loops) {
			return false
		}
		for li in 0 ..< len(fa.loops) {
			la := &fa.loops[li]
			lb := &fb.loops[li]
			if la.is_outer != lb.is_outer || la.entity_id != lb.entity_id {
				return false
			}
			if len(la.uv_pts) != len(lb.uv_pts) {
				return false
			}
			for pi in 0 ..< len(la.uv_pts) {
				if la.uv_pts[pi] != lb.uv_pts[pi] {
					return false
				}
			}
		}
	}
	return true
}

// Mirrors `s` across the oblique plane through (10, 10, 0) with normal (1, 1, 0) and asserts the
// solid validates both before and after the reflection.
@(private = "file")
tbm_expect_oblique_mirror_valid :: proc(t: ^testing.T, s: ^TBRep_Solid, tag: string) {
	before := tbrep_validate_solid(s)
	testing.expectf(t, before.valid, "%s: solid must validate before mirroring: %s", tag, before.message)
	mirrored := tbrep_mirror_plane(s, [3]f64{10, 10, 0}, [3]f64{1, 1, 0})
	testing.expectf(t, mirrored, "%s: tbrep_mirror_plane must accept the oblique mirror", tag)
	after := tbrep_validate_solid(s)
	testing.expectf(t, after.valid, "%s: mirrored solid must validate: %s", tag, after.message)
}

// ---------------------------------------------------------------------------------------------
// 1. Axis-aligned mirrors: exact reflected bounds and a second mirror restores the original box.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbm_mirror_xyz_box_bounds_and_involution :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	box, made := tbrep_make_box("tbm_box", {2, 3, 4}, {10, 20, 30}, alloc)
	testing.expect(t, made, "tbrep_make_box must build the 10x20x30 box at (2,3,4)")
	if !made {
		return
	}
	defer tbrep_destroy(&box)

	lo, hi, ok := tbrep_analytic_bounds(&box)
	testing.expect(t, ok, "tbrep_analytic_bounds must succeed before mirroring")
	tbm_expect_bounds(t, "initial", lo, hi, [3]f64{2, 3, 4}, [3]f64{12, 23, 34}, 1e-9)

	// Mirror X across x = 0, then mirror X again to restore.
	testing.expect(t, tbrep_mirror_x(&box), "tbrep_mirror_x must accept the box")
	lo, hi, ok = tbrep_analytic_bounds(&box)
	testing.expect(t, ok, "tbrep_analytic_bounds must succeed after mirror X")
	tbm_expect_bounds(t, "mirror_x", lo, hi, [3]f64{-12, 3, 4}, [3]f64{-2, 23, 34}, 1e-9)
	testing.expect(t, tbrep_mirror_x(&box), "second tbrep_mirror_x must accept the box")
	lo, hi, ok = tbrep_analytic_bounds(&box)
	testing.expect(t, ok, "tbrep_analytic_bounds must succeed after second mirror X")
	tbm_expect_bounds(t, "mirror_x_twice", lo, hi, [3]f64{2, 3, 4}, [3]f64{12, 23, 34}, 1e-9)

	// Mirror Y across y = 0, then mirror Y again to restore.
	testing.expect(t, tbrep_mirror_y(&box), "tbrep_mirror_y must accept the box")
	lo, hi, ok = tbrep_analytic_bounds(&box)
	testing.expect(t, ok, "tbrep_analytic_bounds must succeed after mirror Y")
	tbm_expect_bounds(t, "mirror_y", lo, hi, [3]f64{2, -23, 4}, [3]f64{12, -3, 34}, 1e-9)
	testing.expect(t, tbrep_mirror_y(&box), "second tbrep_mirror_y must accept the box")
	lo, hi, ok = tbrep_analytic_bounds(&box)
	testing.expect(t, ok, "tbrep_analytic_bounds must succeed after second mirror Y")
	tbm_expect_bounds(t, "mirror_y_twice", lo, hi, [3]f64{2, 3, 4}, [3]f64{12, 23, 34}, 1e-9)

	// Mirror Z across z = 0, then mirror Z again to restore.
	testing.expect(t, tbrep_mirror_z(&box), "tbrep_mirror_z must accept the box")
	lo, hi, ok = tbrep_analytic_bounds(&box)
	testing.expect(t, ok, "tbrep_analytic_bounds must succeed after mirror Z")
	tbm_expect_bounds(t, "mirror_z", lo, hi, [3]f64{2, 3, -34}, [3]f64{12, 23, -4}, 1e-9)
	testing.expect(t, tbrep_mirror_z(&box), "second tbrep_mirror_z must accept the box")
	lo, hi, ok = tbrep_analytic_bounds(&box)
	testing.expect(t, ok, "tbrep_analytic_bounds must succeed after second mirror Z")
	tbm_expect_bounds(t, "mirror_z_twice", lo, hi, [3]f64{2, 3, 4}, [3]f64{12, 23, 34}, 1e-9)
}

// ---------------------------------------------------------------------------------------------
// 2. Oblique mirror preserves exact enclosed volume and surface area.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbm_mirror_preserves_volume_and_area :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	box, made := tbrep_make_box("tbm_oblique_box", {0, 0, 0}, {40, 20, 10}, alloc)
	testing.expect(t, made, "tbrep_make_box must build the 40x20x10 box")
	if !made {
		return
	}
	defer tbrep_destroy(&box)

	testing.expect(
		t,
		tbrep_mirror_plane(&box, [3]f64{10, 10, 0}, [3]f64{1, 1, 0}),
		"tbrep_mirror_plane must accept the oblique plane through (10,10,0) with normal (1,1,0)",
	)

	vol, vol_ok := tbrep_analytic_volume(&box)
	testing.expect(t, vol_ok, "tbrep_analytic_volume must succeed after the oblique mirror")
	if vol_ok {
		testing.expectf(t, math.abs(vol - 8000.0) <= 1e-8, "oblique mirror volume %.15f, want 8000.0 (+-1e-8)", vol)
	}

	area, area_ok := tbrep_analytic_surface_area(&box)
	testing.expect(t, area_ok, "tbrep_analytic_surface_area must succeed after the oblique mirror")
	if area_ok {
		testing.expectf(t, math.abs(area - 2800.0) <= 1e-8, "oblique mirror area %.15f, want 2800.0 (+-1e-8)", area)
	}

	report := tbrep_validate_solid(&box)
	testing.expectf(t, report.valid, "obliquely mirrored box must validate: %s", report.message)
}

// ---------------------------------------------------------------------------------------------
// 3. Mirrored plate with two through holes: export -> parse -> tessellate round trip.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbm_mirror_plate_with_holes_export_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	holes := []TBRep_Hole{{center = {10, 15}, radius = 3}, {center = {30, 15}, radius = 3}}
	plate, err, made := tbrep_make_plate_with_holes("tbm_plate", {0, 0, 0}, {40, 30, 6}, holes, 32, alloc)
	testing.expectf(t, made, "tbrep_make_plate_with_holes must build the 40x30x6 plate with 2 holes: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&plate)

	testing.expect(t, tbrep_mirror_x(&plate), "tbrep_mirror_x must accept the plate with holes")
	vol, vol_ok := tbrep_analytic_volume(&plate)
	testing.expect(t, vol_ok, "tbrep_analytic_volume must succeed on the mirrored plate")

	step, export_ok := export_tbrep_solid_step(&plate, alloc)
	testing.expect(t, export_ok, "export_tbrep_solid_step must accept the mirrored plate")
	if !export_ok {
		return
	}
	defer delete(step, alloc)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	m, stats, tess_ok := tessellate_step_file(&f, 16, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, tess_ok, "tessellate_step_file must accept the exported mirrored plate")
	testing.expectf(t, stats.faces_skipped == 0, "expected 0 skipped faces, got %v", stats.faces_skipped)
	if !tess_ok {
		return
	}
	testing.expect(t, m.tri_count > 0, "tessellated mirrored plate mesh has no triangles")

	lo_x := f64(m.bounds_min[0])
	hi_x := f64(m.bounds_max[0])
	testing.expectf(t, math.abs(lo_x - (-40.0)) <= 1e-3, "mirrored plate bounds_min X = %.6f, want -40 (+-1e-3)", lo_x)
	testing.expectf(t, math.abs(hi_x - 0.0) <= 1e-3, "mirrored plate bounds_max X = %.6f, want 0 (+-1e-3)", hi_x)
	testing.expectf(t, lo_x >= -40.0 - 1e-3 && hi_x <= 0.0 + 1e-3, "mirrored plate X bounds [%.6f..%.6f] leave [-40..0]", lo_x, hi_x)

	if vol_ok {
		rel := tbm_rel_err(m.volume_mm3, vol)
		testing.expectf(t, rel <= 0.04, "mirrored plate volume %v mm^3 deviates %.6g from analytic %v (limit 0.04)", m.volume_mm3, rel, vol)
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Curved analytic primitives stay structurally valid after an oblique mirror.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbm_mirror_curved_primitives_valid :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	cyl, cyl_ok := tbrep_make_cylinder("tbm_cyl", {0, 0, 0}, 5, 12, 32, alloc)
	testing.expect(t, cyl_ok, "tbrep_make_cylinder must build the r=5 h=12 cylinder")
	if !cyl_ok {
		return
	}
	defer tbrep_destroy(&cyl)
	tbm_expect_oblique_mirror_valid(t, &cyl, "cylinder")

	cone, cone_ok := tbrep_make_cone("tbm_cone", {0, 0, 0}, 6, 10, 32, alloc)
	testing.expect(t, cone_ok, "tbrep_make_cone must build the r=6 h=10 cone")
	if !cone_ok {
		return
	}
	defer tbrep_destroy(&cone)
	tbm_expect_oblique_mirror_valid(t, &cone, "cone")

	sphere, sphere_ok := tbrep_make_sphere("tbm_sphere", {0, 0, 0}, 7, alloc)
	testing.expect(t, sphere_ok, "tbrep_make_sphere must build the r=7 sphere")
	if !sphere_ok {
		return
	}
	defer tbrep_destroy(&sphere)
	tbm_expect_oblique_mirror_valid(t, &sphere, "sphere")

	torus, torus_ok := tbrep_make_torus("tbm_torus", {0, 0, 0}, 10, 3, alloc)
	testing.expect(t, torus_ok, "tbrep_make_torus must build the R=10 r=3 torus")
	if !torus_ok {
		return
	}
	defer tbrep_destroy(&torus)
	tbm_expect_oblique_mirror_valid(t, &torus, "torus")
}

// ---------------------------------------------------------------------------------------------
// 5. Rejection guards: nil, empty, zero normal, NaN origin/normal and NURBS solids must all
//    return false without mutating the analytic input.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbm_invalid_and_nurbs_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Nil solid.
	testing.expect(t, !tbrep_mirror_plane(nil, [3]f64{0, 0, 0}, [3]f64{1, 0, 0}), "nil solid must be rejected by tbrep_mirror_plane")
	testing.expect(t, !tbrep_mirror_x(nil), "tbrep_mirror_x must reject a nil solid")
	testing.expect(t, !tbrep_mirror_y(nil), "tbrep_mirror_y must reject a nil solid")
	testing.expect(t, !tbrep_mirror_z(nil), "tbrep_mirror_z must reject a nil solid")

	// Initialised but face-less solid.
	empty: TBRep_Solid
	tbrep_init(&empty, "tbm_empty", alloc)
	defer tbrep_destroy(&empty)
	testing.expect(t, len(empty.faces) == 0, "a freshly initialised TBRep_Solid must carry no faces")
	testing.expect(t, !tbrep_mirror_plane(&empty, [3]f64{0, 0, 0}, [3]f64{1, 0, 0}), "empty solid must be rejected")
	testing.expect(t, len(empty.faces) == 0, "rejected empty solid must remain face-less")

	// Analytic box mirrored by invalid plane data: the reference box is built identically, so any
	// partial mutation by a rejected call breaks tbm_same_geometry.
	box, box_ok := tbrep_make_box("tbm_guard_box", {2, 3, 4}, {10, 20, 30}, alloc)
	testing.expect(t, box_ok, "tbrep_make_box must build the guard box")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&box)

	box_ref, box_ref_ok := tbrep_make_box("tbm_guard_box", {2, 3, 4}, {10, 20, 30}, alloc)
	testing.expect(t, box_ref_ok, "tbrep_make_box must build the reference guard box")
	if !box_ref_ok {
		return
	}
	defer tbrep_destroy(&box_ref)
	testing.expect(t, tbm_same_geometry(&box, &box_ref), "reference boxes must match before any guard")

	testing.expect(t, !tbrep_mirror_plane(&box, [3]f64{0, 0, 0}, [3]f64{0, 0, 0}), "zero normal must be rejected")
	testing.expect(t, tbm_same_geometry(&box, &box_ref), "zero-normal rejection must not mutate the analytic solid")

	nan := tbm_nan()
	testing.expect(t, !tbrep_mirror_plane(&box, [3]f64{nan, 0, 0}, [3]f64{1, 0, 0}), "NaN origin must be rejected")
	testing.expect(t, tbm_same_geometry(&box, &box_ref), "NaN-origin rejection must not mutate the analytic solid")
	testing.expect(t, !tbrep_mirror_plane(&box, [3]f64{0, 0, 0}, [3]f64{1, nan, 0}), "NaN normal must be rejected")
	testing.expect(t, tbm_same_geometry(&box, &box_ref), "NaN-normal rejection must not mutate the analytic solid")

	// NURBS-bearing solid: the mirror only speaks analytic surfaces, so this must be refused whole.
	nurbs, nurbs_ok := tbrep_make_bilinear_nurbs_solid_patch("tbm_guard_nurbs", {0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {10, 10, 0}, alloc)
	testing.expect(t, nurbs_ok, "tbrep_make_bilinear_nurbs_solid_patch must build the bilinear patch")
	if !nurbs_ok {
		return
	}
	defer tbrep_destroy(&nurbs)

	nurbs_ref, nurbs_ref_ok := tbrep_make_bilinear_nurbs_solid_patch("tbm_guard_nurbs", {0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {10, 10, 0}, alloc)
	testing.expect(t, nurbs_ref_ok, "tbrep_make_bilinear_nurbs_solid_patch must build the reference bilinear patch")
	if !nurbs_ref_ok {
		return
	}
	defer tbrep_destroy(&nurbs_ref)

	testing.expect(t, len(nurbs.faces) == 1, "the NURBS patch solid must carry exactly one face")
	if len(nurbs.faces) == 1 {
		testing.expect(t, nurbs.faces[0].surf_kind == .NURBS, "the guard solid face must be .NURBS")
	}
	testing.expect(t, !tbrep_mirror_plane(&nurbs, [3]f64{10, 10, 0}, [3]f64{1, 1, 0}), ".NURBS solid must be rejected")
	testing.expect(t, tbm_same_geometry(&nurbs, &nurbs_ref), "NURBS rejection must not mutate the solid")
}
