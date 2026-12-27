package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

@(private = "file")
tbch_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "leaked %v bytes allocated at %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v allocated at %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "expected 0 leaks/bad frees, got %v", leaks)
}

@(private = "file")
tbch_near :: proc(got, want, tol: f64) -> bool {
	return math.abs(got - want) <= tol
}

@(private = "file")
tbch_export_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	tag: string,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}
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
	m, stats, tess_ok = tessellate_step_file(&f, 16, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		mesh.mesh_destroy(&m)
		return {}, {}, false
	}
	return m, stats, true
}

@(private = "file")
tbch_expect_rejected :: proc(
	t: ^testing.T,
	name: string,
	origin: [3]f64,
	w, d, h, chamfer: f64,
	tag: string,
	alloc: mem.Allocator,
) {
	s, ok := tbrep_make_chamfered_plate(name, origin, w, d, h, chamfer, alloc)
	testing.expectf(t, !ok, "%s: tbrep_make_chamfered_plate must reject the input", tag)
	if ok {
		tbrep_destroy(&s)
	}
}

@(test)
test_tbch_chamfered_plate_exact_props_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbch_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s, made := tbrep_make_chamfered_plate("tbch_p", {0, 0, 0}, 40, 30, 6, 4, alloc)
	testing.expect(t, made, "tbrep_make_chamfered_plate must accept 40x30x6 with chamfer 4")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 10)
	report := tbrep_validate_solid(&s)
	testing.expect(t, report.valid, "tbrep_validate_solid must accept the chamfered plate")

	want_vol := tbrep_chamfered_plate_volume(40, 30, 6, 4)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbrep_analytic_volume must accept the chamfered plate")
	if vol_ok {
		testing.expectf(
			t,
			tbch_near(got_vol, want_vol, 1e-9),
			"volume = %.12f, want %.12f (+-1e-9)",
			got_vol,
			want_vol,
		)
	}

	want_area := tbrep_chamfered_plate_area(40, 30, 6, 4)
	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, area_ok, "tbrep_analytic_surface_area must accept the chamfered plate")
	if area_ok {
		testing.expectf(
			t,
			tbch_near(got_area, want_area, 1e-9),
			"area = %.12f, want %.12f (+-1e-9)",
			got_area,
			want_area,
		)
	}

	m, stats, rt_ok := tbch_export_roundtrip(t, &s, "tbch_p", alloc)
	if rt_ok {
		defer mesh.mesh_destroy(&m)
		testing.expect_value(t, stats.faces_skipped, 0)
		testing.expect_value(t, stats.faces_plane, 10)
		// tessellate_step_file returns unwelded face soup; round-trip through welded STL to check closure.
		stl_bytes := mesh.stl_encode_binary(&m, "tbch_p", alloc)
		defer delete(stl_bytes, alloc)
		welded, wmsg, wok := mesh.stl_load_bytes(stl_bytes, alloc, true)
		testing.expectf(t, wok, "tbch_p: welded STL reload failed: %s", wmsg)
		if wok {
			defer mesh.mesh_destroy(&welded)
			testing.expect(t, welded.watertight, "tbch_p: tessellated chamfered plate must be watertight when welded")
			testing.expectf(t, math.abs(welded.volume_mm3 - 7008.0) < 0.1, "tbch_p: volume %v, want 7008.0", welded.volume_mm3)
		}
	}
}

@(test)
test_tbch_zero_chamfer_degrades_to_box :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbch_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s, made := tbrep_make_chamfered_plate("tbch_box", {0, 0, 0}, 40, 30, 6, 0, alloc)
	testing.expect(t, made, "tbrep_make_chamfered_plate must accept chamfer 0")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 6)

	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbrep_analytic_volume must accept the chamfer-0 plate")
	if vol_ok {
		testing.expectf(t, tbch_near(got_vol, 7200.0, 1e-9), "volume = %.12f, want 7200 (+-1e-9)", got_vol)
	}

	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, area_ok, "tbrep_analytic_surface_area must accept the chamfer-0 plate")
	if area_ok {
		testing.expectf(t, tbch_near(got_area, 3240.0, 1e-9), "area = %.12f, want 3240 (+-1e-9)", got_area)
	}
}

@(test)
test_tbch_offset_and_transformed :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbch_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s, made := tbrep_make_chamfered_plate("tbch_xf", {5, -3, 2}, 40, 30, 6, 4, alloc)
	testing.expect(t, made, "tbrep_make_chamfered_plate must accept the offset chamfered plate")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	base_vol, base_vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, base_vol_ok, "tbrep_analytic_volume must accept the offset plate")
	base_area, base_area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, base_area_ok, "tbrep_analytic_surface_area must accept the offset plate")

	testing.expect(t, tbrep_rotate_z(&s, math.PI * 0.5), "tbrep_rotate_z must accept the 90 degree rotation")
	testing.expect(t, tbrep_translate(&s, {10, 0, 0}), "tbrep_translate must accept the {10, 0, 0} delta")

	report := tbrep_validate_solid(&s)
	testing.expect(t, report.valid, "transformed chamfered plate must validate clean")

	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbrep_analytic_volume must accept the transformed plate")
	if base_vol_ok && vol_ok {
		testing.expectf(
			t,
			tbch_near(got_vol, base_vol, 1e-8),
			"transformed volume = %.12f, want %.12f (+-1e-8)",
			got_vol,
			base_vol,
		)
	}

	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, area_ok, "tbrep_analytic_surface_area must accept the transformed plate")
	if base_area_ok && area_ok {
		testing.expectf(
			t,
			tbch_near(got_area, base_area, 1e-8),
			"transformed area = %.12f, want %.12f (+-1e-8)",
			got_area,
			base_area,
		)
	}

	m, stats, rt_ok := tbch_export_roundtrip(t, &s, "tbch_xf", alloc)
	if rt_ok {
		defer mesh.mesh_destroy(&m)
		testing.expect_value(t, stats.faces_skipped, 0)
		testing.expect_value(t, stats.faces_plane, 10)
	}
}

@(test)
test_tbch_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbch_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nan := math.nan_f64()

	tbch_expect_rejected(t, "tbch_neg_chamfer", {0, 0, 0}, 40, 30, 6, -1, "negative chamfer", alloc)
	tbch_expect_rejected(t, "tbch_chamfer_eq_short", {0, 0, 0}, 10, 10, 6, 5, "2*chamfer == min(w, d)", alloc)
	tbch_expect_rejected(t, "tbch_chamfer_gt_short", {0, 0, 0}, 10, 10, 6, 6, "2*chamfer > min(w, d)", alloc)
	tbch_expect_rejected(t, "tbch_zero_w", {0, 0, 0}, 0, 30, 6, 0, "zero width", alloc)
	tbch_expect_rejected(t, "tbch_neg_d", {0, 0, 0}, 40, -30, 6, 0, "negative depth", alloc)
	tbch_expect_rejected(t, "tbch_zero_h", {0, 0, 0}, 40, 30, 0, 0, "zero height", alloc)
	tbch_expect_rejected(t, "tbch_nan_origin", {nan, 0, 0}, 40, 30, 6, 4, "NaN origin", alloc)
}
