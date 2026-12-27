package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

@(private = "file")
tbrt_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbrt: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbrt: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(private = "file")
tbrt_roundtrip_check :: proc(t: ^testing.T, s: ^TBRep_Solid, want_faces: int, tag: string, alloc: mem.Allocator) {
	step, eok := export_tbrep_solid_step(s, alloc)
	testing.expectf(t, eok, "%s: export_tbrep_solid_step failed", tag)
	if !eok { return }
	defer delete(step, alloc)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed: %s", tag, perr.message)
	if perr.message != "" { return }

	m, stats, tok := tessellate_step_file(&f, 16, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, tok, "%s: tessellate_step_file failed", tag)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, want_faces)
	if !tok { return }

	stl := mesh.stl_encode_binary(&m, tag, alloc)
	defer delete(stl, alloc)
	welded, wmsg, wok := mesh.stl_load_bytes(stl, alloc, true)
	defer mesh.mesh_destroy(&welded)
	testing.expectf(t, wok, "%s: welded STL reload failed: %s", tag, wmsg)
	testing.expectf(t, welded.watertight, "%s: welded STL must be watertight", tag)
}

@(test)
test_tbrt_rect_tube_exact_props_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbrt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, ok := tbrep_make_rect_tube("tbrt_main", {0, 0, 0}, 40, 20, 60, 3, alloc)
	testing.expect(t, ok, "tbrep_make_rect_tube failed")
	if !ok { return }
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 10)
	rep := tbrep_validate_solid(&s)
	testing.expectf(t, rep.valid, "tbrt_main: validate failed: %s", rep.message)

	vol, vok := tbrep_analytic_volume(&s)
	want_vol := tbrep_rect_tube_volume(40, 20, 60, 3)
	testing.expect(t, vok && math.abs(vol - want_vol) <= 1e-9, "exact volume")

	area, aok := tbrep_analytic_surface_area(&s)
	want_area := tbrep_rect_tube_area(40, 20, 60, 3)
	testing.expect(t, aok && math.abs(area - want_area) <= 1e-9, "exact area")

	tbrt_roundtrip_check(t, &s, 10, "tbrt_main", alloc)

	eu := tbrep_euler_check(&s, 16, 1e-4, alloc)
	testing.expectf(t, eu.valid, "tbrt_main: euler check invalid: %s", eu.message)
	testing.expect_value(t, eu.euler_chi, 0)
	testing.expect_value(t, eu.genus, 1)
}

@(test)
test_tbrt_square_2020_frame_and_xform :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbrt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, ok := tbrep_make_rect_tube("tbrt_2020", {-10, 5, 2}, 20, 20, 100, 2, alloc)
	testing.expect(t, ok, "2020 tube failed")
	if !ok { return }
	defer tbrep_destroy(&s)

	want_vol := tbrep_rect_tube_volume(20, 20, 100, 2)
	want_area := tbrep_rect_tube_area(20, 20, 100, 2)
	testing.expect(t, tbrep_translate(&s, {7.5, -3.25, 4.0}), "translate")
	testing.expect(t, tbrep_rotate_z(&s, math.PI * 0.25), "rotate_z")

	vol, vok := tbrep_analytic_volume(&s)
	area, aok := tbrep_analytic_surface_area(&s)
	testing.expect(t, vok && math.abs(vol - want_vol) <= 1e-8, "transformed volume")
	testing.expect(t, aok && math.abs(area - want_area) <= 1e-8, "transformed area")
	tbrt_roundtrip_check(t, &s, 10, "tbrt_2020", alloc)
}

@(test)
test_tbrt_thin_wall_plate_frame :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbrt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, ok := tbrep_make_rect_tube("tbrt_frame", {0, 0, 0}, 80, 60, 4, 5, alloc)
	testing.expect(t, ok, "frame failed")
	if !ok { return }
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 10)
	testing.expect(t, tbrep_validate_solid(&s).valid, "frame valid")
	vol, vok := tbrep_analytic_volume(&s)
	area, aok := tbrep_analytic_surface_area(&s)
	testing.expect(t, vok && math.abs(vol - tbrep_rect_tube_volume(80, 60, 4, 5)) <= 1e-9, "frame vol")
	testing.expect(t, aok && math.abs(area - tbrep_rect_tube_area(80, 60, 4, 5)) <= 1e-9, "frame area")
}

@(test)
test_tbrt_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbrt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nan := math.nan_f64()
	_, ok1 := tbrep_make_rect_tube("bad", {0, 0, 0}, 20, 20, 10, 10, alloc)
	_, ok2 := tbrep_make_rect_tube("bad", {0, 0, 0}, 30, 16, 10, 8, alloc)
	_, ok3 := tbrep_make_rect_tube("bad", {0, 0, 0}, 0, 20, 10, 2, alloc)
	_, ok4 := tbrep_make_rect_tube("bad", {0, 0, 0}, 20, -20, 10, 2, alloc)
	_, ok5 := tbrep_make_rect_tube("bad", {0, 0, 0}, 20, 20, 0, 2, alloc)
	_, ok6 := tbrep_make_rect_tube("bad", {0, 0, 0}, 20, 20, 10, -1, alloc)
	_, ok7 := tbrep_make_rect_tube("bad", {nan, 0, 0}, 20, 20, 10, 2, alloc)
	testing.expect(t, !(ok1 || ok2 || ok3 || ok4 || ok5 || ok6 || ok7), "all invalid inputs must be rejected")
}
