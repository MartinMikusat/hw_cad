package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import ir "hwcad:ir"
import "hwcad:hwcad_text"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

@(private = "file")
tfp_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tfp: leaked %v bytes from %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tfp: bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "tfp: expected 0 leaks/bad frees, got %v", leaks)
}

@(private = "file")
tfp_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

@(private = "file")
tfp_expect_rel :: proc(t: ^testing.T, got, want, max_rel: f64, tag: string) {
	rel := tfp_rel_err(got, want)
	testing.expectf(
		t,
		rel <= max_rel,
		"%s: got %.12f, want %.12f (rel err %.12g, limit %.12g)",
		tag,
		got,
		want,
		rel,
		max_rel,
	)
}

@(private = "file")
tfp_free_string :: proc(s: string, alloc: mem.Allocator) {
	if len(s) > 0 {
		delete(s, alloc)
	}
}

@(private = "file")
tfp_hwcad_text_to_mesh :: proc(
	t: ^testing.T,
	text: string,
	tag: string,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, ok: bool) {
	doc: ir.Document
	parse_err := hwcad_text.parse(text, &doc, alloc)
	testing.expectf(t, parse_err.kind == .None, "%s: emitted .hwcad text must parse, got %q", tag, parse_err.message)
	if parse_err.kind != .None {
		return {}, false
	}
	defer ir.document_destroy(&doc)

	res, eval_err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)
	testing.expectf(t, eval_err.kind == .None, "%s: emitted .hwcad document must evaluate, got %q", tag, eval_err.message)
	if eval_err.kind != .None {
		return {}, false
	}

	testing.expectf(t, len(res.bodies) == 1, "%s: expected exactly one evaluated body, got %d", tag, len(res.bodies))
	if len(res.bodies) != 1 {
		return {}, false
	}

	merged := eval_result_merge_mesh(&res, alloc)
	return merged, true
}

@(private = "file")
tfp_step_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer tfp_free_string(step, alloc)
	testing.expectf(t, exported, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !exported {
		return {}, {}, false
	}
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "%s: STEP document has no ADVANCED_FACE entity", tag)
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "%s: STEP document has no MANIFOLD_SOLID_BREP entity", tag)

	f: p21.File
	parse_err := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, parse_err.message == "", "%s: STEP parse failed at line %v: %v", tag, parse_err.line, parse_err.message)
	if parse_err.message != "" {
		return {}, {}, false
	}

	tess_ok: bool
	m, stats, tess_ok = tessellate_step_file(&f, grid, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		mesh.mesh_destroy(&m)
		return {}, stats, false
	}
	if m.tri_count <= 0 {
		testing.expectf(t, false, "%s: tessellated mesh has no triangles", tag)
		mesh.mesh_destroy(&m)
		return {}, stats, false
	}
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v", tag, stats.faces_skipped)
	return m, stats, true
}

@(private = "file")
tfp_check_analytic_solid :: proc(t: ^testing.T, s: ^TBRep_Solid, tag: string) {
	report := tbrep_validate_solid(s)
	testing.expectf(t, report.valid, "%s: tbrep_validate_solid rejected the solid: %s", tag, report.message)

	lo, hi, bounds_ok := tbrep_analytic_bounds(s)
	testing.expectf(t, bounds_ok, "%s: tbrep_analytic_bounds rejected the solid", tag)
	if bounds_ok {
		non_empty := true
		for i in 0 ..< 3 {
			if !(hi[i] > lo[i]) {
				non_empty = false
			}
		}
		testing.expectf(t, non_empty, "%s: bounds must be non-empty, got lo=%v hi=%v", tag, lo, hi)
	}
}

@(test)
test_tfp_full_triangle_plate_with_holes :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tfp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	PLATE_W :: 50.0
	PLATE_D :: 30.0
	PLATE_H :: 6.0

	holes := [3]TBRep_Hole{
		{center = {11.0, 15.0}, radius = 3.0},
		{center = {25.0, 15.0}, radius = 4.0},
		{center = {39.0, 15.0}, radius = 3.0},
	}

	solid, make_err, made := tbrep_make_plate_with_holes(
		"tfp_plate_3holes",
		{0, 0, 0},
		{PLATE_W, PLATE_D, PLATE_H},
		holes[:],
		32,
		alloc,
	)
	testing.expectf(t, made, "tfp_plate: tbrep_make_plate_with_holes failed: %s", make_err)
	if !made {
		return
	}
	defer tbrep_destroy(&solid)

	report := tbrep_validate_solid(&solid)
	testing.expectf(t, report.valid, "tfp_plate: validator rejected the solid: %s", report.message)
	testing.expectf(t, report.hole_count == 6, "tfp_plate: expected 6 hole trim loops (3 per cap), got %d", report.hole_count)

	hole_area_sum := 0.0
	hole_perimeter_sum := 0.0
	for h in holes {
		hole_area_sum += math.PI * h.radius * h.radius
		hole_perimeter_sum += 2.0 * math.PI * h.radius
	}
	want_vol := (PLATE_W * PLATE_D - hole_area_sum) * PLATE_H
	want_area := 2.0 * (PLATE_W * PLATE_D - hole_area_sum) +
		2.0 * (PLATE_W + PLATE_D) * PLATE_H +
		hole_perimeter_sum * PLATE_H

	analytic_vol, vol_ok := tbrep_analytic_volume(&solid)
	analytic_area, area_ok := tbrep_analytic_surface_area(&solid)
	testing.expect(t, vol_ok, "tfp_plate: tbrep_analytic_volume must succeed")
	testing.expect(t, area_ok, "tfp_plate: tbrep_analytic_surface_area must succeed")
	if vol_ok {
		tfp_expect_rel(t, analytic_vol, want_vol, 0.01, "tfp_plate: analytic volume")
	}
	if area_ok {
		tfp_expect_rel(t, analytic_area, want_area, 0.01, "tfp_plate: analytic surface area")
	}

	hwcad_text_export, hwcad_ok := tbrep_to_hwcad_text(&solid, true, alloc)
	testing.expect(t, hwcad_ok, "tfp_plate: tbrep_to_hwcad_text must serialize the plate")
	if !hwcad_ok {
		return
	}
	defer tfp_free_string(hwcad_text_export, alloc)

	merged, merged_ok := tfp_hwcad_text_to_mesh(t, hwcad_text_export, "tfp_plate", alloc)
	if !merged_ok {
		return
	}
	defer mesh.mesh_destroy(&merged)

	testing.expectf(t, merged.watertight, "tfp_plate: the .hwcad round-tripped mesh must be watertight")
	tfp_expect_rel(t, math.abs(merged.volume_mm3), want_vol, 0.02, "tfp_plate: .hwcad round-trip volume")

	fr := recognize_mesh_features(&merged, allocator = alloc)
	defer feature_recognition_destroy(&fr)
	rev_text, holes_emitted, rev_ok := reverse_features_to_hwcad(
		&merged,
		&fr,
		Reverse_HWCAD_Options{doc_name = "tfp_plate_reversed", stock_pad_mm = 0, emit_params = true, max_holes = 8},
		alloc,
	)
	testing.expectf(t, rev_ok, "tfp_plate: reverse_features_to_hwcad failed on the .hwcad mesh")
	if rev_ok {
		defer tfp_free_string(rev_text, alloc)
		testing.expectf(t, holes_emitted == 3, "tfp_plate: expected 3 reversed through-holes, got %d", holes_emitted)
	}

	step_mesh, step_stats, step_ok := tfp_step_roundtrip(t, &solid, 16, "tfp_plate_step", alloc)
	if !step_ok {
		return
	}
	defer mesh.mesh_destroy(&step_mesh)

	testing.expectf(t, step_stats.faces_skipped == 0, "tfp_plate_step: expected 0 skipped faces, got %v", step_stats.faces_skipped)
	testing.expectf(t, step_stats.faces_plane == 6, "tfp_plate_step: expected 6 planar faces, got %v", step_stats.faces_plane)
	testing.expectf(t, step_stats.faces_cyl == 3, "tfp_plate_step: expected 3 cylindrical faces, got %v", step_stats.faces_cyl)
	tfp_expect_rel(t, math.abs(step_mesh.volume_mm3), want_vol, 0.04, "tfp_plate_step: volume")
}

@(test)
test_tfp_transform_then_export_preserves_volume_and_area :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tfp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	PLATE_W :: 40.0
	PLATE_D :: 25.0
	PLATE_H :: 5.0

	holes := [2]TBRep_Hole{
		{center = {12.0, 12.5}, radius = 3.0},
		{center = {28.0, 12.5}, radius = 3.0},
	}

	solid, make_err, made := tbrep_make_plate_with_holes(
		"tfp_xform_plate",
		{0, 0, 0},
		{PLATE_W, PLATE_D, PLATE_H},
		holes[:],
		32,
		alloc,
	)
	testing.expectf(t, made, "tfp_xform: tbrep_make_plate_with_holes failed: %s", make_err)
	if !made {
		return
	}
	defer tbrep_destroy(&solid)

	base_vol, base_vol_ok := tbrep_analytic_volume(&solid)
	base_area, base_area_ok := tbrep_analytic_surface_area(&solid)
	testing.expect(t, base_vol_ok, "tfp_xform: baseline tbrep_analytic_volume must succeed")
	testing.expect(t, base_area_ok, "tfp_xform: baseline tbrep_analytic_surface_area must succeed")

	translated := tbrep_translate(&solid, {15.0, -10.0, 8.0})
	testing.expect(t, translated, "tfp_xform: tbrep_translate must accept the plate")
	rotated := tbrep_rotate_z(&solid, math.PI / 6.0)
	testing.expect(t, rotated, "tfp_xform: tbrep_rotate_z must accept the plate")

	report := tbrep_validate_solid(&solid)
	testing.expectf(t, report.valid, "tfp_xform: validator rejected the transformed solid: %s", report.message)

	vol, vol_ok := tbrep_analytic_volume(&solid)
	area, area_ok := tbrep_analytic_surface_area(&solid)
	testing.expect(t, vol_ok, "tfp_xform: tbrep_analytic_volume must succeed after transform")
	testing.expect(t, area_ok, "tfp_xform: tbrep_analytic_surface_area must succeed after transform")
	if base_vol_ok && vol_ok {
		testing.expectf(
			t,
			math.abs(vol - base_vol) < 1e-8,
			"tfp_xform: volume %.15f changed from %.15f by %.15f",
			vol,
			base_vol,
			math.abs(vol - base_vol),
		)
	}
	if base_area_ok && area_ok {
		testing.expectf(
			t,
			math.abs(area - base_area) < 1e-8,
			"tfp_xform: area %.15f changed from %.15f by %.15f",
			area,
			base_area,
			math.abs(area - base_area),
		)
	}

	step_mesh, step_stats, step_ok := tfp_step_roundtrip(t, &solid, 16, "tfp_xform_step", alloc)
	if !step_ok {
		return
	}
	defer mesh.mesh_destroy(&step_mesh)

	testing.expectf(t, step_stats.faces_skipped == 0, "tfp_xform_step: expected 0 skipped faces, got %v", step_stats.faces_skipped)
}

@(test)
test_tfp_all_analytic_constructors_pass_validator_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tfp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	box, box_ok := tbrep_make_box("tfp_all_box", {0, 0, 0}, {20.0, 12.0, 6.0}, alloc)
	testing.expect(t, box_ok, "tfp_all: tbrep_make_box must succeed")
	if box_ok {
		defer tbrep_destroy(&box)
		tfp_check_analytic_solid(t, &box, "tfp_all: box")
	}

	cylinder, cylinder_ok := tbrep_make_cylinder("tfp_all_cylinder", {0, 0, 0}, 5.0, 12.0, 32, alloc)
	testing.expect(t, cylinder_ok, "tfp_all: tbrep_make_cylinder must succeed")
	if cylinder_ok {
		defer tbrep_destroy(&cylinder)
		tfp_check_analytic_solid(t, &cylinder, "tfp_all: cylinder")
	}

	sphere, sphere_ok := tbrep_make_sphere("tfp_all_sphere", {1.0, -2.0, 3.0}, 6.0, alloc)
	testing.expect(t, sphere_ok, "tfp_all: tbrep_make_sphere must succeed")
	if sphere_ok {
		defer tbrep_destroy(&sphere)
		tfp_check_analytic_solid(t, &sphere, "tfp_all: sphere")
	}

	cone, cone_ok := tbrep_make_cone("tfp_all_cone", {0, 0, 0}, 5.0, 12.0, 32, alloc)
	testing.expect(t, cone_ok, "tfp_all: tbrep_make_cone must succeed")
	if cone_ok {
		defer tbrep_destroy(&cone)
		tfp_check_analytic_solid(t, &cone, "tfp_all: cone")
	}

	frustum, frustum_ok := tbrep_make_frustum("tfp_all_frustum", {0, 0, 0}, 7.0, 3.0, 10.0, 32, alloc)
	testing.expect(t, frustum_ok, "tfp_all: tbrep_make_frustum must succeed")
	if frustum_ok {
		defer tbrep_destroy(&frustum)
		tfp_check_analytic_solid(t, &frustum, "tfp_all: frustum")
	}

	torus, torus_ok := tbrep_make_torus("tfp_all_torus", {0, 0, 0}, 12.0, 3.0, alloc)
	testing.expect(t, torus_ok, "tfp_all: tbrep_make_torus must succeed")
	if torus_ok {
		defer tbrep_destroy(&torus)
		tfp_check_analytic_solid(t, &torus, "tfp_all: torus")
	}

	rounded_plate, rounded_plate_ok := tbrep_make_rounded_plate(
		"tfp_all_rounded_plate",
		{0, 0, 0},
		40.0,
		25.0,
		5.0,
		3.0,
		12,
		alloc,
	)
	testing.expect(t, rounded_plate_ok, "tfp_all: tbrep_make_rounded_plate must succeed")
	if rounded_plate_ok {
		defer tbrep_destroy(&rounded_plate)
		tfp_check_analytic_solid(t, &rounded_plate, "tfp_all: rounded_plate")
	}

	rounded_holes := [2]TBRep_Hole{
		{center = {12.0, 12.5}, radius = 2.5},
		{center = {28.0, 12.5}, radius = 2.5},
	}
	rounded_plate_with_holes, rounded_holes_err, rounded_plate_with_holes_ok := tbrep_make_rounded_plate_with_holes(
		"tfp_all_rounded_plate_with_holes",
		{0, 0, 0},
		40.0,
		25.0,
		5.0,
		3.0,
		rounded_holes[:],
		12,
		32,
		alloc,
	)
	testing.expectf(
		t,
		rounded_plate_with_holes_ok,
		"tfp_all: tbrep_make_rounded_plate_with_holes must succeed: %s",
		rounded_holes_err,
	)
	if rounded_plate_with_holes_ok {
		defer tbrep_destroy(&rounded_plate_with_holes)
		tfp_check_analytic_solid(t, &rounded_plate_with_holes, "tfp_all: rounded_plate_with_holes")
	}
}
