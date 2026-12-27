package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

@(private = "file")
tbhx_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbhx: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbhx: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(private = "file")
tbhx_roundtrip :: proc(t: ^testing.T, s: ^TBRep_Solid, want_plane, want_cyl, res: int, tag: string, alloc: mem.Allocator) {
	step, eok := export_tbrep_solid_step(s, alloc)
	testing.expectf(t, eok, "%s: export_tbrep_solid_step failed", tag)
	if !eok { return }
	defer delete(step, alloc)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed: %s", tag, perr.message)
	if perr.message != "" { return }

	m, stats, tok := tessellate_step_file(&f, res, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, tok, "%s: tessellate_step_file failed", tag)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, want_plane)
	testing.expect_value(t, stats.faces_cyl, want_cyl)
	if !tok { return }

	stl := mesh.stl_encode_binary(&m, tag, alloc)
	defer delete(stl, alloc)
	welded, wmsg, wok := mesh.stl_load_bytes(stl, alloc, true)
	defer mesh.mesh_destroy(&welded)
	testing.expectf(t, wok, "%s: welded STL reload failed: %s", tag, wmsg)
	if !welded.watertight {
		topo := mesh.mesh_analyze_topology(&welded, 0.01, alloc)
		testing.expectf(t, topo.boundary_edges == 0 && topo.non_manifold_edges == 0 && topo.inconsistent_edges == 0,
			"%s: not manifold at 0.01mm (open=%v nonman=%v incon=%v tris=%v)",
			tag, topo.boundary_edges, topo.non_manifold_edges, topo.inconsistent_edges, welded.tri_count)
	}
}

@(test)
test_tbhx_hex_prism_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbhx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, ok := tbrep_make_hex_prism("tbhx_prism", {0, 0}, 0, 10, 8, alloc)
	testing.expect(t, ok, "hex prism failed")
	if !ok { return }
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 8)
	testing.expect(t, tbrep_validate_solid(&s).valid, "hex prism valid")
	vol, vok := tbrep_analytic_volume(&s)
	area, aok := tbrep_analytic_surface_area(&s)
	testing.expect(t, vok && math.abs(vol - tbrep_hex_prism_volume(10, 8)) <= 1e-9, "hex vol")
	testing.expect(t, aok && math.abs(area - tbrep_hex_prism_area(10, 8)) <= 1e-9, "hex area")
	tbhx_roundtrip(t, &s, 8, 0, 16, "tbhx_prism", alloc)

	eu := tbrep_euler_check(&s, 16, 1e-4, alloc)
	testing.expect(t, eu.valid, "hex euler valid")
	testing.expect_value(t, eu.euler_chi, 2)
	testing.expect_value(t, eu.genus, 0)
}

@(test)
test_tbhx_hex_standoff_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbhx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, ok := tbrep_make_hex_standoff("tbhx_standoff", {0, 0}, 0, 10, 2.5, 15, 32, alloc)
	testing.expect(t, ok, "hex standoff failed")
	if !ok { return }
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 9)
	testing.expect(t, tbrep_validate_solid(&s).valid, "hex standoff valid")
	vol, vok := tbrep_analytic_volume(&s)
	want_vol := tbrep_hex_standoff_volume(10, 2.5, 15)
	testing.expect(t, vok && math.abs(vol - want_vol) / want_vol < 0.002, "hex standoff vol within 0.2%")
	// res=16 gives ring_segs=32 matching segs=32 on the hex caps.
	tbhx_roundtrip(t, &s, 8, 1, 16, "tbhx_standoff", alloc)

	eu := tbrep_euler_check(&s, 32, 1e-4, alloc)
	testing.expectf(t, eu.valid, "hex standoff euler invalid: %s", eu.message)
	testing.expect_value(t, eu.euler_chi, 0)
	testing.expect_value(t, eu.genus, 1)
}

@(test)
test_tbhx_offset_and_transformed :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbhx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, ok := tbrep_make_hex_prism("tbhx_xf", {12, -8}, 3, 14, 10, alloc)
	testing.expect(t, ok, "offset hex failed")
	if !ok { return }
	defer tbrep_destroy(&s)

	want_vol := tbrep_hex_prism_volume(14, 10)
	testing.expect(t, tbrep_translate(&s, {-5, 6, 2}), "translate")
	testing.expect(t, tbrep_rotate_z(&s, math.PI / 6.0), "rotate_z")
	vol, vok := tbrep_analytic_volume(&s)
	testing.expect(t, vok && math.abs(vol - want_vol) <= 1e-8, "transformed vol")
	tbhx_roundtrip(t, &s, 8, 0, 16, "tbhx_xf", alloc)
}

@(test)
test_tbhx_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbhx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nan := math.nan_f64()
	_, ok1 := tbrep_make_hex_standoff("bad", {0, 0}, 0, 10, 5, 10, 32, alloc)
	_, ok2 := tbrep_make_hex_standoff("bad", {0, 0}, 0, 10, 6, 10, 32, alloc)
	_, ok3 := tbrep_make_hex_prism("bad", {0, 0}, 0, 0, 10, alloc)
	_, ok4 := tbrep_make_hex_prism("bad", {0, 0}, 0, 10, -2, alloc)
	_, ok5 := tbrep_make_hex_prism("bad", {nan, 0}, 0, 10, 5, alloc)
	_, ok6 := tbrep_make_hex_standoff("bad", {0, 0}, 0, 10, 0, 5, 32, alloc)
	testing.expect(t, !(ok1 || ok2 || ok3 || ok4 || ok5 || ok6), "all invalid hex inputs must be rejected")
}
