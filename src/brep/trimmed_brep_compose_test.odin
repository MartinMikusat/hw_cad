package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

@(private = "file")
tbcp_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbcp: leaked %v bytes from %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbcp: bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "tbcp: expected 0 leaks/bad frees, got %v", leaks)
}

@(private = "file")
tbcp_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
tbcp_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

@(private = "file")
tbcp_export_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer tbcp_free_step(step, alloc)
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
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v", tag, stats.faces_skipped)
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

@(test)
test_tbcp_translate_rotate_scale_mirror_ap242_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbcp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	holes := [3]TBRep_Hole{
		{center = {11.0, 15.0}, radius = 3.0},
		{center = {25.0, 15.0}, radius = 4.0},
		{center = {39.0, 15.0}, radius = 3.0},
	}

	solid, make_err, made := tbrep_make_plate_with_holes(
		"tbcp_plate",
		{0, 0, 0},
		{50.0, 30.0, 6.0},
		holes[:],
		32,
		alloc,
	)
	testing.expectf(t, made, "tbcp_plate: tbrep_make_plate_with_holes failed: %s", make_err)
	if !made {
		return
	}
	defer tbrep_destroy(&solid)

	base_vol, base_ok := tbrep_analytic_volume(&solid)
	testing.expect(t, base_ok, "tbcp_plate: baseline tbrep_analytic_volume must succeed")

	testing.expect(t, tbrep_translate(&solid, {10.0, -5.0, 4.0}), "tbcp_plate: tbrep_translate must accept the plate")
	testing.expect(t, tbrep_rotate_z(&solid, math.PI * 0.25), "tbcp_plate: tbrep_rotate_z must accept the plate")
	testing.expect(t, tbrep_scale_uniform(&solid, 2.0), "tbcp_plate: tbrep_scale_uniform must accept the plate")

	scaled_vol, scaled_ok := tbrep_analytic_volume(&solid)
	testing.expect(t, scaled_ok, "tbcp_plate: tbrep_analytic_volume must succeed after scaling")
	if base_ok && scaled_ok {
		rel := tbcp_rel_err(math.abs(scaled_vol), math.abs(base_vol) * 8.0)
		testing.expectf(
			t,
			rel <= 1e-9,
			"tbcp_plate: scaled volume %v should equal 8x baseline %v (rel err %v, limit 1e-9)",
			scaled_vol,
			base_vol * 8.0,
			rel,
		)
	}

	testing.expect(t, tbrep_mirror_x(&solid), "tbcp_plate: tbrep_mirror_x must accept the plate")

	report := tbrep_validate_solid(&solid)
	testing.expectf(t, report.valid, "tbcp_plate: tbrep_validate_solid rejected the transformed solid: %s", report.message)

	after_vol, after_ok := tbrep_analytic_volume(&solid)
	testing.expect(t, after_ok, "tbcp_plate: tbrep_analytic_volume must succeed after mirroring")
	if base_ok && after_ok {
		rel := tbcp_rel_err(math.abs(after_vol), math.abs(base_vol) * 8.0)
		testing.expectf(
			t,
			rel <= 1e-9,
			"tbcp_plate: mirrored volume %v should equal 8x baseline %v (rel err %v, limit 1e-9)",
			after_vol,
			base_vol * 8.0,
			rel,
		)
	}

	m, stats, rt_ok := tbcp_export_roundtrip(t, &solid, 16, "tbcp_plate_step", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbcp_plate_step: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 6, "tbcp_plate_step: expected 6 planar faces, got %v", stats.faces_plane)
	testing.expectf(t, stats.faces_cyl == 3, "tbcp_plate_step: expected 3 cylindrical faces, got %v", stats.faces_cyl)
}

@(test)
test_tbcp_write_analytic_step_file_atomic_and_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbcp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	box, box_ok := tbrep_make_box("tbcp_box", {0, 0, 0}, {20.0, 12.0, 6.0}, alloc)
	testing.expect(t, box_ok, "tbcp_box: tbrep_make_box must succeed")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&box)

	step, exported := export_tbrep_solid_step(&box, alloc)
	defer tbcp_free_step(step, alloc)
	testing.expect(t, exported, "tbcp_box: export_tbrep_solid_step must succeed")
	if !exported {
		return
	}

	path := fmt.tprintf("/tmp/hwcad_tbcp_%d.step", os.get_pid())
	defer _ = os.remove(path)

	werr, wok := write_analytic_step_file(path, step)
	testing.expectf(t, wok, "tbcp_write: write_analytic_step_file failed: %s", werr)
	testing.expectf(t, len(werr) == 0, "tbcp_write: successful write must return an empty error, got %q", werr)
	if !wok {
		return
	}

	data, rerr := os.read_entire_file_from_path(path, alloc)
	testing.expectf(t, rerr == nil, "tbcp_write: reading the written STEP back failed: %v", rerr)
	if rerr != nil {
		return
	}
	defer delete(data, alloc)
	testing.expectf(t, len(data) == len(step), "tbcp_write: on-disk size %d != exported size %d", len(data), len(step))
	testing.expectf(t, string(data) == step, "tbcp_write: on-disk bytes differ from the exported STEP document")

	empty_path_err, empty_path_ok := write_analytic_step_file("", step)
	testing.expect(t, !empty_path_ok, "tbcp_write: empty path must be rejected")
	testing.expectf(t, len(empty_path_err) > 0, "tbcp_write: empty path rejection must carry an error string")

	empty_content_err, empty_content_ok := write_analytic_step_file(path, "")
	testing.expect(t, !empty_content_ok, "tbcp_write: empty content must be rejected")
	testing.expectf(t, len(empty_content_err) > 0, "tbcp_write: empty content rejection must carry an error string")
}

@(test)
test_tbcp_write_tbrep_step_file_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbcp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	holes := [2]TBRep_Hole{
		{center = {16.0, 15.0}, radius = 3.0},
		{center = {34.0, 15.0}, radius = 3.0},
	}

	s, make_err, made := tbrep_make_rounded_plate_with_holes(
		"tbcp_rh",
		{0, 0, 0},
		50.0,
		30.0,
		6.0,
		4.0,
		holes[:],
		12,
		32,
		alloc,
	)
	testing.expectf(t, made, "tbcp_rh: tbrep_make_rounded_plate_with_holes failed: %s", make_err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	path := fmt.tprintf("/tmp/hwcad_tbcp_rh_%d.step", os.get_pid())
	defer _ = os.remove(path)

	werr, wok := write_tbrep_step_file(&s, path, alloc)
	testing.expectf(t, wok, "tbcp_rh: write_tbrep_step_file failed: %s", werr)
	testing.expectf(t, len(werr) == 0, "tbcp_rh: successful write must return an empty error, got %q", werr)
	if !wok {
		return
	}

	data, rerr := os.read_entire_file_from_path(path, alloc)
	testing.expectf(t, rerr == nil, "tbcp_rh: reading the written STEP back failed: %v", rerr)
	if rerr != nil {
		return
	}
	defer delete(data, alloc)

	f: p21.File
	perr := p21.parse(data, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "tbcp_rh: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	m, stats, tess_ok := tessellate_step_file(&f, 16, alloc)
	testing.expectf(t, tess_ok, "tbcp_rh: tessellate_step_file rejected the written document")
	if !tess_ok {
		mesh.mesh_destroy(&m)
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbcp_rh: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_cyl == 2, "tbcp_rh: expected 2 cylindrical faces, got %v", stats.faces_cyl)
}
