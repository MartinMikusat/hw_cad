package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

@(private = "file")
tbxf_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "leaked %v bytes from %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "expected 0 leaks/bad frees, got %v", leaks)
}

@(private = "file")
tbxf_near :: proc(a, b, tol: f64) -> bool {
	return math.abs(a - b) <= tol
}

@(private = "file")
tbxf_expect_bounds :: proc(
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
			tbxf_near(lo[i], want_lo[i], tol),
			"%s: lo[%d] = %.12f, want %.12f (+-%v)",
			tag,
			i,
			lo[i],
			want_lo[i],
			tol,
		)
		testing.expectf(
			t,
			tbxf_near(hi[i], want_hi[i], tol),
			"%s: hi[%d] = %.12f, want %.12f (+-%v)",
			tag,
			i,
			hi[i],
			want_hi[i],
			tol,
		)
	}
}

@(private = "file")
tbxf_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	tag: string,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	step, export_ok := export_tbrep_solid_step(s, alloc)
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}
	testing.expectf(t, export_ok, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !export_ok {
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
	m, stats, tess_ok = tessellate_step_file(&f, 16, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		return {}, {}, false
	}
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

@(test)
test_tbxf_translate_box_and_cylinder :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbxf_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	box, box_ok := tbrep_make_box("tbxf_tx_box", {0, 0, 0}, {20, 10, 5}, alloc)
	testing.expect(t, box_ok, "tbrep_make_box must build the 20x10x5 box")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&box)

	delta := [3]f64{5, -3, 12}
	testing.expect(t, tbrep_translate(&box, delta), "tbrep_translate must accept the translated box")
	lo, hi, bounds_ok := tbrep_analytic_bounds(&box)
	testing.expect(t, bounds_ok, "tbrep_analytic_bounds must accept the translated box")
	if bounds_ok {
		tbxf_expect_bounds(t, lo, hi, {5, -3, 12}, {25, 7, 17}, 1e-9, "translated box")
	}

	cyl, cyl_ok := tbrep_make_cylinder("tbxf_tx_cyl", {0, 0, 0}, 4, 10, 32, alloc)
	testing.expect(t, cyl_ok, "tbrep_make_cylinder must build the cylinder")
	if !cyl_ok {
		return
	}
	defer tbrep_destroy(&cyl)

	cyl_lo0, cyl_hi0, cyl_bounds0_ok := tbrep_analytic_bounds(&cyl)
	testing.expect(t, cyl_bounds0_ok, "tbrep_analytic_bounds must accept the original cylinder")
	cyl_delta := [3]f64{1, 2, 3}
	testing.expect(t, tbrep_translate(&cyl, cyl_delta), "tbrep_translate must accept the shifted cylinder")
	cyl_lo1, cyl_hi1, cyl_bounds1_ok := tbrep_analytic_bounds(&cyl)
	testing.expect(t, cyl_bounds1_ok, "tbrep_analytic_bounds must accept the shifted cylinder")
	if cyl_bounds0_ok && cyl_bounds1_ok {
		want_lo := [3]f64{cyl_lo0[0] + 1, cyl_lo0[1] + 2, cyl_lo0[2] + 3}
		want_hi := [3]f64{cyl_hi0[0] + 1, cyl_hi0[1] + 2, cyl_hi0[2] + 3}
		tbxf_expect_bounds(t, cyl_lo1, cyl_hi1, want_lo, want_hi, 1e-9, "shifted cylinder")
	}

	m, stats, rt_ok := tbxf_roundtrip(t, &box, "translated box", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expect(t, stats.faces_skipped == 0, "translated box: expected 0 skipped faces")
	testing.expectf(
		t,
		tbxf_near(m.volume_mm3, 1000.0, 1e-6),
		"translated box: volume %.9f mm^3, want 1000",
		m.volume_mm3,
	)
}

@(test)
test_tbxf_rotate_z_90_swaps_xy :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbxf_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	box, made := tbrep_make_box("tbxf_rot_box", {0, 0, 0}, {40, 20, 10}, alloc)
	testing.expect(t, made, "tbrep_make_box must build the 40x20x10 box")
	if !made {
		return
	}
	defer tbrep_destroy(&box)

	testing.expect(t, tbrep_rotate_z(&box, math.PI * 0.5), "tbrep_rotate_z must accept the 90 degree rotation")
	lo, hi, bounds_ok := tbrep_analytic_bounds(&box)
	testing.expect(t, bounds_ok, "tbrep_analytic_bounds must accept the rotated box")
	if bounds_ok {
		tbxf_expect_bounds(t, lo, hi, {-20, 0, 0}, {0, 40, 10}, 1e-5, "rotated box")
	}

	m, stats, rt_ok := tbxf_roundtrip(t, &box, "rotated box", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expect(t, stats.faces_skipped == 0, "rotated box: expected 0 skipped faces")
	testing.expectf(
		t,
		tbxf_near(m.volume_mm3, 8000.0, 1e-6),
		"rotated box: volume %.9f mm^3, want 8000",
		m.volume_mm3,
	)
}

@(test)
test_tbxf_scale_uniform_preserves_topology_and_angles :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbxf_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	box, box_ok := tbrep_make_box("tbxf_scale_box", {0, 0, 0}, {10, 10, 10}, alloc)
	testing.expect(t, box_ok, "tbrep_make_box must build the 10x10x10 box")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&box)

	testing.expect(t, tbrep_scale_uniform(&box, 2.0), "tbrep_scale_uniform must accept the box scale")
	box_mesh, box_tess_ok := tbrep_tessellate(&box, 10, alloc)
	testing.expect(t, box_tess_ok, "tbrep_tessellate must tessellate the scaled box")
	if box_tess_ok {
		defer mesh.mesh_destroy(&box_mesh)
		testing.expectf(
			t,
			tbxf_near(box_mesh.volume_mm3, 8000.0, 1e-6),
			"scaled box: volume %.9f mm^3, want 8000",
			box_mesh.volume_mm3,
		)
	}

	cyl, cyl_ok := tbrep_make_cylinder("tbxf_scale_cyl", {0, 0, 0}, 5, 10, 32, alloc)
	testing.expect(t, cyl_ok, "tbrep_make_cylinder must build the r=5 h=10 cylinder")
	if !cyl_ok {
		return
	}
	defer tbrep_destroy(&cyl)

	testing.expect(t, tbrep_scale_uniform(&cyl, 2.0), "tbrep_scale_uniform must accept the cylinder scale")
	cyl_found := false
	for &f in cyl.faces {
		if f.analytic.kind == .Cylinder {
			cyl_found = true
			testing.expectf(t, tbxf_near(f.analytic.radius, 10.0, 1e-12), "scaled cylinder: radius %.12f, want 10", f.analytic.radius)
			testing.expectf(t, tbxf_near(f.v_max, 20.0, 1e-12), "scaled cylinder: v_max %.12f, want 20", f.v_max)
		}
	}
	testing.expect(t, cyl_found, "scaled cylinder must keep a cylindrical face")

	cone, cone_ok := tbrep_make_frustum("tbxf_scale_cone", {0, 0, 0}, 6, 3, 10, 32, alloc)
	testing.expect(t, cone_ok, "tbrep_make_frustum must build the r_bot=6 r_top=3 h=10 frustum")
	if !cone_ok {
		return
	}
	defer tbrep_destroy(&cone)

	cone_semi_before := 0.0
	cone_vmax_before := 0.0
	cone_found_before := false
	for &f in cone.faces {
		if f.analytic.kind == .Cone {
			cone_found_before = true
			cone_semi_before = f.analytic.semi_angle
			cone_vmax_before = f.v_max
		}
	}
	testing.expect(t, cone_found_before, "frustum must have a conical face before scaling")

	testing.expect(t, tbrep_scale_uniform(&cone, 2.0), "tbrep_scale_uniform must accept the cone scale")
	cone_found_after := false
	for &f in cone.faces {
		if f.analytic.kind == .Cone {
			cone_found_after = true
			testing.expectf(t, tbxf_near(f.analytic.semi_angle, cone_semi_before, 1e-12), "scaled cone: semi_angle changed")
			testing.expectf(t, tbxf_near(f.analytic.radius, 12.0, 1e-12), "scaled cone: radius %.12f, want 12", f.analytic.radius)
			testing.expectf(t, tbxf_near(f.v_max, cone_vmax_before * 2.0, 1e-12), "scaled cone: v_max %.12f, want %.12f", f.v_max, cone_vmax_before * 2.0)
		}
	}
	testing.expect(t, cone_found_after, "scaled frustum must keep a conical face")

	torus, torus_ok := tbrep_make_torus("tbxf_scale_torus", {0, 0, 0}, 20, 5, alloc)
	testing.expect(t, torus_ok, "tbrep_make_torus must build the R=20 r=5 torus")
	if !torus_ok {
		return
	}
	defer tbrep_destroy(&torus)

	testing.expect(t, tbrep_scale_uniform(&torus, 0.5), "tbrep_scale_uniform must accept the torus scale")
	torus_found := false
	for &f in torus.faces {
		if f.analytic.kind == .Torus {
			torus_found = true
			testing.expectf(t, tbxf_near(f.analytic.radius, 10.0, 1e-12), "scaled torus: R %.12f, want 10", f.analytic.radius)
			testing.expectf(t, tbxf_near(f.analytic.radius_minor, 2.5, 1e-12), "scaled torus: r %.12f, want 2.5", f.analytic.radius_minor)
		}
	}
	testing.expect(t, torus_found, "scaled torus must keep a toroidal face")
}

@(test)
test_tbxf_chain_translate_rotate_scale :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbxf_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	plate, made := tbrep_make_box_with_through_hole("tbxf_chain_plate", {0, 0, 0}, {40, 30, 10}, {20, 15}, 5, 32, alloc)
	testing.expect(t, made, "tbrep_make_box_with_through_hole must build the plate")
	if !made {
		return
	}
	defer tbrep_destroy(&plate)

	face_count_before := len(plate.faces)
	testing.expect(t, face_count_before == 7, "plate must start with 7 faces")
	testing.expect(t, tbrep_translate(&plate, {3, -4, 5}), "chain translate must succeed")
	testing.expect(t, tbrep_rotate_z(&plate, math.PI * 0.25), "chain rotate must succeed")
	testing.expect(t, tbrep_scale_uniform(&plate, 1.5), "chain scale must succeed")
	testing.expect(t, len(plate.faces) == face_count_before, "chain transforms must not change face count")
	testing.expect(t, len(plate.faces) == 7, "plate must still have 7 faces after the chain")
}

@(test)
test_tbxf_atomic_guards_no_partial_mutation :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbxf_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	testing.expect(t, !tbrep_translate(nil, {1, 0, 0}), "translate must reject nil solid")
	testing.expect(t, !tbrep_rotate_z(nil, 0.5), "rotate must reject nil solid")
	testing.expect(t, !tbrep_scale_uniform(nil, 2.0), "scale must reject nil solid")

	s, made := tbrep_make_box("tbxf_guard_box", {0, 0, 0}, {20, 10, 5}, alloc)
	testing.expect(t, made, "tbrep_make_box must build the guard box")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	lo0, hi0, bounds0_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, bounds0_ok, "tbrep_analytic_bounds must accept the analytic guard box")

	nan := math.nan_f64()
	testing.expect(t, !tbrep_translate(&s, {nan, 0, 0}), "translate must reject NaN delta")
	testing.expect(t, !tbrep_rotate_z(&s, nan), "rotate must reject NaN angle")
	testing.expect(t, !tbrep_scale_uniform(&s, nan), "scale must reject NaN factor")
	testing.expect(t, !tbrep_scale_uniform(&s, 0.0), "scale must reject zero factor")
	testing.expect(t, !tbrep_scale_uniform(&s, -2.0), "scale must reject negative factor")

	lo1, hi1, bounds1_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, bounds1_ok, "tbrep_analytic_bounds must accept the untouched analytic box")
	if bounds0_ok && bounds1_ok {
		tbxf_expect_bounds(t, lo1, hi1, lo0, hi0, 1e-12, "guard box untouched")
	}

	nurbs_s, nurbs_ok := tbrep_make_box("tbxf_guard_nurbs", {0, 0, 0}, {20, 10, 5}, alloc)
	testing.expect(t, nurbs_ok, "tbrep_make_box must build the NURBS guard box")
	if !nurbs_ok {
		return
	}
	defer tbrep_destroy(&nurbs_s)
	testing.expect(t, len(nurbs_s.faces) > 0, "NURBS guard box must have faces")
	if len(nurbs_s.faces) > 0 {
		nurbs_s.faces[0].surf_kind = .NURBS
	}

	testing.expect(t, !tbrep_translate(&nurbs_s, {1, 2, 3}), "translate must reject a NURBS-bearing solid")
	testing.expect(t, !tbrep_rotate_z(&nurbs_s, math.PI * 0.5), "rotate must reject a NURBS-bearing solid")
	testing.expect(t, !tbrep_scale_uniform(&nurbs_s, 2.0), "scale must reject a NURBS-bearing solid")
}
