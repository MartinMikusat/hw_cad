// Role:   Tests for the exact planar T-slot plate (14 PLANE faces) and staircase block
//         (2 + 2 + 2*steps PLANE faces) builders: exact volume, validator acceptance, STEP
//         export -> p21.parse -> tessellate_step_file parity (0 skipped, 14/10 planes) with
//         welded binary STL watertightness, rigid-transform invariance, and invalid-input
//         guards.
// Wiring: tbrep_make_tslot_plate / tbrep_make_stair_block / tbrep_tslot_plate_volume /
//         tbrep_stair_block_volume -> tbrep_validate_solid / tbrep_analytic_volume /
//         tbrep_translate / tbrep_rotate_z, and export_tbrep_solid_step -> p21.parse ->
//         tessellate_step_file -> binary STL weld round trip.
// Note:   Every helper owns its `defer`s, so each @(test) only checks one
//         mem.Tracking_Allocator once the work has returned.
package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Diffs the live allocation map after the test's own defers have run and reports each survivor.
@(private = "file")
tbsb_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbsb: leaked %v bytes allocated at %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbsb: bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "tbsb: expected 0 leaks/bad frees, got %v", leaks)
}

// Serializes `s`, parses and tessellates the exported document. The returned mesh is owned by
// the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are released here.
@(private = "file")
tbsb_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (
	m: mesh.Tri_Mesh,
	stats: STEP_Tess_Stats,
	ok: bool,
) {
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
	m, stats, tess_ok = tessellate_step_file(&f, grid, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		mesh.mesh_destroy(&m)
		return {}, {}, false
	}
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// Encodes the tessellated mesh as binary STL, reloads it with welding, and checks that the
// welded shell has no open, non-manifold, or inconsistently oriented edges.
@(private = "file")
tbsb_expect_welded_stl_watertight :: proc(
	t: ^testing.T,
	m: ^mesh.Tri_Mesh,
	tag: string,
	alloc: mem.Allocator,
) {
	stl_bytes := mesh.stl_encode_binary(m, tag, alloc)
	defer delete(stl_bytes, alloc)
	welded, wmsg, wok := mesh.stl_load_bytes(stl_bytes, alloc, true)
	testing.expectf(t, wok, "%s: welded STL reload failed: %s", tag, wmsg)
	if !wok {
		return
	}
	defer mesh.mesh_destroy(&welded)
	testing.expectf(t, welded.watertight, "%s: reloaded binary STL must be watertight", tag)
	topo := mesh.mesh_analyze_topology(&welded, 0.01, alloc)
	testing.expectf(
		t,
		topo.boundary_edges == 0 && topo.non_manifold_edges == 0 && topo.inconsistent_edges == 0,
		"%s: block STL not manifold at 1e-2 mm (open=%v nonman=%v incon=%v tris=%v vol=%.3f)",
		tag,
		topo.boundary_edges,
		topo.non_manifold_edges,
		topo.inconsistent_edges,
		welded.tri_count,
		welded.volume_mm3,
	)
}

// ---------------------------------------------------------------------------------------------
// 1. T-slot plate: exact closed-form volume, validation, STEP export/tessellation (0 skipped,
//    14 planes) and welded binary STL watertightness for length=60, width=40, height=20,
//    mouth_w=8, neck_h=4, slot_w=16, slot_h=6.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsb_tslot_plate_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbsb_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	LENGTH :: 60.0
	WIDTH :: 40.0
	HEIGHT :: 20.0
	MOUTH_W :: 8.0
	NECK_H :: 4.0
	SLOT_W :: 16.0
	SLOT_H :: 6.0

	s, made := tbrep_make_tslot_plate("tbsb_tslot", {0, 0, 0}, LENGTH, WIDTH, HEIGHT, MOUTH_W, NECK_H, SLOT_W, SLOT_H, alloc)
	testing.expect(t, made, "tbsb_tslot: tbrep_make_tslot_plate failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 14, "tbsb_tslot: expected 14 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbsb_tslot: validator rejected the solid: %s", report.message)

	want_vol := tbrep_tslot_plate_volume(LENGTH, WIDTH, HEIGHT, MOUTH_W, NECK_H, SLOT_W, SLOT_H)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbsb_tslot: tbrep_analytic_volume must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbsb_tslot: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}

	m, stats, rt_ok := tbsb_roundtrip(t, &s, 16, "tbsb_tslot", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbsb_tslot: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 14, "tbsb_tslot: expected 14 plane faces, got %v", stats.faces_plane)
	tbsb_expect_welded_stl_watertight(t, &m, "tbsb_tslot", alloc)
}

// ---------------------------------------------------------------------------------------------
// 2. Staircase block: exact closed-form volume, validation, STEP export/tessellation (0
//    skipped, 10 planes) and welded binary STL watertightness for 3 steps,
//    width=30, run_x=10, rise_z=5.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsb_stair_block_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbsb_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	WIDTH :: 30.0
	RUN_X :: 10.0
	RISE_Z :: 5.0
	STEPS :: 3

	s, made := tbrep_make_stair_block("tbsb_stair", {0, 0, 0}, WIDTH, RUN_X, RISE_Z, STEPS, alloc)
	testing.expect(t, made, "tbsb_stair: tbrep_make_stair_block failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 4 + 2 * STEPS, "tbsb_stair: expected %v PLANE faces, got %v", 4 + 2 * STEPS, len(s.faces))
	testing.expectf(t, len(s.faces) == 10, "tbsb_stair: expected 10 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbsb_stair: validator rejected the solid: %s", report.message)

	want_vol := tbrep_stair_block_volume(WIDTH, RUN_X, RISE_Z, STEPS)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbsb_stair: tbrep_analytic_volume must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbsb_stair: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}

	m, stats, rt_ok := tbsb_roundtrip(t, &s, 16, "tbsb_stair", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbsb_stair: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 10, "tbsb_stair: expected 10 plane faces, got %v", stats.faces_plane)
	tbsb_expect_welded_stl_watertight(t, &m, "tbsb_stair", alloc)
}

// ---------------------------------------------------------------------------------------------
// 3. Non-zero origin plus translation and rotation Z by pi/4 preserves validity and volume
//    within 1e-8 for the T-slot plate, and the STEP round-trip skips 0 faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsb_offset_and_transformed :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbsb_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	LENGTH :: 60.0
	WIDTH :: 40.0
	HEIGHT :: 20.0
	MOUTH_W :: 8.0
	NECK_H :: 4.0
	SLOT_W :: 16.0
	SLOT_H :: 6.0

	angle := math.PI / 4.0
	delta := [3]f64{7.5, -3.25, 1.5}

	s, made := tbrep_make_tslot_plate("tbsb_tslot_xform", {-10, 5, 2}, LENGTH, WIDTH, HEIGHT, MOUTH_W, NECK_H, SLOT_W, SLOT_H, alloc)
	testing.expect(t, made, "tbsb_tslot_xform: tbrep_make_tslot_plate failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	base_vol, base_vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, base_vol_ok, "tbsb_tslot_xform: baseline tbrep_analytic_volume must succeed")

	testing.expect(t, tbrep_translate(&s, delta), "tbsb_tslot_xform: tbrep_translate must accept the plate")
	testing.expect(t, tbrep_rotate_z(&s, angle), "tbsb_tslot_xform: tbrep_rotate_z must accept the plate")
	testing.expectf(t, len(s.faces) == 14, "tbsb_tslot_xform: expected 14 faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbsb_tslot_xform: transformed plate must validate: %s", report.message)

	if base_vol_ok {
		got_vol, vol_ok := tbrep_analytic_volume(&s)
		testing.expect(t, vol_ok, "tbsb_tslot_xform: tbrep_analytic_volume must accept the transformed plate")
		if vol_ok {
			testing.expectf(
				t,
				math.abs(got_vol - base_vol) <= 1e-8,
				"tbsb_tslot_xform: volume %.15f, want %.15f (+-1e-8)",
				got_vol,
				base_vol,
			)
		}
	}

	m, stats, rt_ok := tbsb_roundtrip(t, &s, 16, "tbsb_tslot_xform", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, stats.faces_skipped == 0, "tbsb_tslot_xform: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 14, "tbsb_tslot_xform: expected 14 plane faces, got %v", stats.faces_plane)
}

// ---------------------------------------------------------------------------------------------
// 4. Invalid-input guards: T-slot mouth/neck/slot relations, slot depth reaching the top,
//    zero/negative extents, out-of-range step counts, and non-finite origins must all be
//    rejected by both builders.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbsb_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbsb_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nan := math.nan_f64()

	TCase :: struct {
		tag:     string,
		origin:  [3]f64,
		length:  f64,
		width:   f64,
		height:  f64,
		mouth_w: f64,
		neck_h:  f64,
		slot_w:  f64,
		slot_h:  f64,
	}
	t_cases := [?]TCase{
		{"ts_mouth_eq_slot", {0, 0, 0}, 60, 40, 20, 16, 4, 16, 6},
		{"ts_mouth_gt_slot", {0, 0, 0}, 60, 40, 20, 20, 4, 16, 6},
		{"ts_slot_eq_width", {0, 0, 0}, 60, 40, 20, 8, 4, 40, 6},
		{"ts_slot_gt_width", {0, 0, 0}, 60, 40, 20, 8, 4, 42, 6},
		{"ts_depth_eq_height", {0, 0, 0}, 60, 40, 20, 8, 14, 16, 6},
		{"ts_depth_gt_height", {0, 0, 0}, 60, 40, 20, 8, 15, 16, 6},
		{"ts_mouth_zero", {0, 0, 0}, 60, 40, 20, 0, 4, 16, 6},
		{"ts_mouth_negative", {0, 0, 0}, 60, 40, 20, -8, 4, 16, 6},
		{"ts_neck_zero", {0, 0, 0}, 60, 40, 20, 8, 0, 16, 6},
		{"ts_neck_negative", {0, 0, 0}, 60, 40, 20, 8, -4, 16, 6},
		{"ts_slot_h_zero", {0, 0, 0}, 60, 40, 20, 8, 4, 16, 0},
		{"ts_slot_h_negative", {0, 0, 0}, 60, 40, 20, 8, 4, 16, -6},
		{"ts_length_zero", {0, 0, 0}, 0, 40, 20, 8, 4, 16, 6},
		{"ts_length_negative", {0, 0, 0}, -60, 40, 20, 8, 4, 16, 6},
		{"ts_width_zero", {0, 0, 0}, 60, 0, 20, 8, 4, 16, 6},
		{"ts_height_zero", {0, 0, 0}, 60, 40, 0, 8, 4, 16, 6},
		{"ts_origin_nan", {nan, 0, 0}, 60, 40, 20, 8, 4, 16, 6},
		{"ts_origin_inf", {0, 0, math.inf_f64(1)}, 60, 40, 20, 8, 4, 16, 6},
		{"ts_length_nan", {0, 0, 0}, nan, 40, 20, 8, 4, 16, 6},
		{"ts_slot_w_inf", {0, 0, 0}, 60, 40, 20, 8, 4, math.inf_f64(1), 6},
	}
	for c in t_cases {
		s, ok := tbrep_make_tslot_plate(c.tag, c.origin, c.length, c.width, c.height, c.mouth_w, c.neck_h, c.slot_w, c.slot_h, alloc)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the T-slot plate", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}

	SCase :: struct {
		tag:    string,
		origin: [3]f64,
		width:  f64,
		run_x:  f64,
		rise_z: f64,
		steps:  int,
	}
	s_cases := [?]SCase{
		{"st_steps_zero", {0, 0, 0}, 30, 10, 5, 0},
		{"st_steps_one", {0, 0, 0}, 30, 10, 5, 1},
		{"st_steps_negative", {0, 0, 0}, 30, 10, 5, -2},
		{"st_steps_nine", {0, 0, 0}, 30, 10, 5, 9},
		{"st_steps_large", {0, 0, 0}, 30, 10, 5, 32},
		{"st_width_zero", {0, 0, 0}, 0, 10, 5, 3},
		{"st_width_negative", {0, 0, 0}, -30, 10, 5, 3},
		{"st_run_zero", {0, 0, 0}, 30, 0, 5, 3},
		{"st_run_negative", {0, 0, 0}, 30, -10, 5, 3},
		{"st_rise_zero", {0, 0, 0}, 30, 10, 0, 3},
		{"st_rise_negative", {0, 0, 0}, 30, 10, -5, 3},
		{"st_origin_nan_x", {nan, 0, 0}, 30, 10, 5, 3},
		{"st_origin_nan_z", {0, 0, nan}, 30, 10, 5, 3},
		{"st_origin_inf_y", {0, math.inf_f64(1), 0}, 30, 10, 5, 3},
		{"st_run_nan", {0, 0, 0}, 30, nan, 5, 3},
		{"st_rise_inf", {0, 0, 0}, 30, 10, math.inf_f64(1), 3},
	}
	for c in s_cases {
		s, ok := tbrep_make_stair_block(c.tag, c.origin, c.width, c.run_x, c.rise_z, c.steps, alloc)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the stair block", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}
}
