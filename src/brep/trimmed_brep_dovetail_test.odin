// Role:   Tests for the exact planar dovetail-slot plate (10 PLANE faces) and ribbed
//         plate (10 PLANE faces) builders: exact volume, validator acceptance, STEP export
//         -> p21.parse -> tessellate_step_file parity (0 skipped, 10 planes) with welded
//         binary STL watertightness, Euler/genus-zero plus rigid-transform invariance, and
//         invalid-input guards.
// Wiring: tbrep_make_dovetail_plate / tbrep_make_rib_plate / tbrep_dovetail_plate_volume /
//         tbrep_rib_plate_volume -> tbrep_validate_solid / tbrep_analytic_volume /
//         tbrep_euler_check / tbrep_translate / tbrep_rotate_z, and export_tbrep_solid_step
//         -> p21.parse -> tessellate_step_file -> binary STL weld round trip.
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
tbdt_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbdt: leaked %v bytes allocated at %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbdt: bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "tbdt: expected 0 leaks/bad frees, got %v", leaks)
}

// Serializes `s`, parses and tessellates the exported document. The returned mesh is owned by
// the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are released here.
@(private = "file")
tbdt_roundtrip :: proc(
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
tbdt_expect_welded_stl_watertight :: proc(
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
		"%s: plate STL not manifold at 1e-2 mm (open=%v nonman=%v incon=%v tris=%v vol=%.3f)",
		tag,
		topo.boundary_edges,
		topo.non_manifold_edges,
		topo.inconsistent_edges,
		welded.tri_count,
		welded.volume_mm3,
	)
}

// Requires a valid closed genus-0 half-edge mesh (Euler characteristic 2).
@(private = "file")
tbdt_expect_euler_genus_zero :: proc(t: ^testing.T, s: ^TBRep_Solid, label: string, alloc: mem.Allocator) {
	summary := tbrep_euler_check(s, 16, 1e-4, alloc)
	testing.expectf(t, summary.valid, "%s: expected a valid half-edge mesh: %s", label, summary.message)
	testing.expectf(
		t,
		summary.euler_chi == 2,
		"%s: Euler characteristic %d, want 2 (V=%d E=%d F=%d; %s)",
		label,
		summary.euler_chi,
		summary.vertices,
		summary.edges,
		summary.faces,
		summary.message,
	)
	testing.expectf(
		t,
		summary.genus == 0,
		"%s: genus %d, want 0 (chi=%d; %s)",
		label,
		summary.genus,
		summary.euler_chi,
		summary.message,
	)
}

// ---------------------------------------------------------------------------------------------
// 1. Dovetail-slot plate: exact closed-form volume, validation, STEP export/tessellation (0
//    skipped, 10 planes) and welded binary STL watertightness for length=60, width=40,
//    height=20, top_w=10, bot_w=18, slot_depth=8.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbdt_dovetail_plate_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbdt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	LENGTH :: 60.0
	WIDTH :: 40.0
	HEIGHT :: 20.0
	TOP_W :: 10.0
	BOT_W :: 18.0
	SLOT_DEPTH :: 8.0

	s, made := tbrep_make_dovetail_plate("tbdt_dovetail", {0, 0, 0}, LENGTH, WIDTH, HEIGHT, TOP_W, BOT_W, SLOT_DEPTH, alloc)
	testing.expect(t, made, "tbdt_dovetail: tbrep_make_dovetail_plate failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 10, "tbdt_dovetail: expected 10 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbdt_dovetail: validator rejected the solid: %s", report.message)

	want_vol := tbrep_dovetail_plate_volume(LENGTH, WIDTH, HEIGHT, TOP_W, BOT_W, SLOT_DEPTH)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbdt_dovetail: tbrep_analytic_volume must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbdt_dovetail: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}

	m, stats, rt_ok := tbdt_roundtrip(t, &s, 16, "tbdt_dovetail", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbdt_dovetail: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 10, "tbdt_dovetail: expected 10 plane faces, got %v", stats.faces_plane)
	tbdt_expect_welded_stl_watertight(t, &m, "tbdt_dovetail", alloc)
}

// ---------------------------------------------------------------------------------------------
// 2. Ribbed plate: exact closed-form volume, validation, STEP export/tessellation (0
//    skipped, 10 planes) and welded binary STL watertightness for w=60, d=40, base_h=4,
//    rib_t=2.5, rib_h=12.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbdt_rib_plate_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbdt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 60.0
	D :: 40.0
	BASE_H :: 4.0
	RIB_T :: 2.5
	RIB_H :: 12.0

	s, made := tbrep_make_rib_plate("tbdt_rib", {0, 0, 0}, W, D, BASE_H, RIB_T, RIB_H, alloc)
	testing.expect(t, made, "tbdt_rib: tbrep_make_rib_plate failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 10, "tbdt_rib: expected 10 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbdt_rib: validator rejected the solid: %s", report.message)

	want_vol := tbrep_rib_plate_volume(W, D, BASE_H, RIB_T, RIB_H)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbdt_rib: tbrep_analytic_volume must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbdt_rib: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}

	m, stats, rt_ok := tbdt_roundtrip(t, &s, 16, "tbdt_rib", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbdt_rib: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 10, "tbdt_rib: expected 10 plane faces, got %v", stats.faces_plane)
	tbdt_expect_welded_stl_watertight(t, &m, "tbdt_rib", alloc)
}

// ---------------------------------------------------------------------------------------------
// 3. Euler characteristic 2 and genus 0 for both plates, and translation + rotation Z by
//    pi/4 preserves validity and volume within 1e-8.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbdt_euler_genus_zero_and_xform :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbdt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	angle := math.PI / 4.0
	delta := [3]f64{7.5, -3.25, 1.5}

	dt, dt_ok := tbrep_make_dovetail_plate("tbdt_dovetail_xform", {-10, 5, 2}, 60, 40, 20, 10, 18, 8, alloc)
	testing.expect(t, dt_ok, "tbdt_dovetail_xform: tbrep_make_dovetail_plate failed")
	if dt_ok {
		defer tbrep_destroy(&dt)
		tbdt_expect_euler_genus_zero(t, &dt, "tbdt_dovetail_xform", alloc)

		base_vol, base_vol_ok := tbrep_analytic_volume(&dt)
		testing.expect(t, base_vol_ok, "tbdt_dovetail_xform: baseline tbrep_analytic_volume must succeed")
		testing.expect(t, tbrep_translate(&dt, delta), "tbdt_dovetail_xform: tbrep_translate must accept the plate")
		testing.expect(t, tbrep_rotate_z(&dt, angle), "tbdt_dovetail_xform: tbrep_rotate_z must accept the plate")
		testing.expectf(t, len(dt.faces) == 10, "tbdt_dovetail_xform: expected 10 faces, got %v", len(dt.faces))
		report := tbrep_validate_solid(&dt)
		testing.expectf(t, report.valid, "tbdt_dovetail_xform: transformed plate must validate: %s", report.message)
		tbdt_expect_euler_genus_zero(t, &dt, "tbdt_dovetail_xform_rotated", alloc)
		if base_vol_ok {
			got_vol, vol_ok := tbrep_analytic_volume(&dt)
			testing.expect(t, vol_ok, "tbdt_dovetail_xform: tbrep_analytic_volume must accept the transformed plate")
			if vol_ok {
				testing.expectf(
					t,
					math.abs(got_vol - base_vol) <= 1e-8,
					"tbdt_dovetail_xform: volume %.15f, want %.15f (+-1e-8)",
					got_vol,
					base_vol,
				)
			}
		}
	}

	rb, rb_ok := tbrep_make_rib_plate("tbdt_rib_xform", {4, -6, 3}, 60, 40, 4, 2.5, 12, alloc)
	testing.expect(t, rb_ok, "tbdt_rib_xform: tbrep_make_rib_plate failed")
	if rb_ok {
		defer tbrep_destroy(&rb)
		tbdt_expect_euler_genus_zero(t, &rb, "tbdt_rib_xform", alloc)

		base_vol, base_vol_ok := tbrep_analytic_volume(&rb)
		testing.expect(t, base_vol_ok, "tbdt_rib_xform: baseline tbrep_analytic_volume must succeed")
		testing.expect(t, tbrep_translate(&rb, delta), "tbdt_rib_xform: tbrep_translate must accept the plate")
		testing.expect(t, tbrep_rotate_z(&rb, angle), "tbdt_rib_xform: tbrep_rotate_z must accept the plate")
		testing.expectf(t, len(rb.faces) == 10, "tbdt_rib_xform: expected 10 faces, got %v", len(rb.faces))
		report := tbrep_validate_solid(&rb)
		testing.expectf(t, report.valid, "tbdt_rib_xform: transformed plate must validate: %s", report.message)
		tbdt_expect_euler_genus_zero(t, &rb, "tbdt_rib_xform_rotated", alloc)
		if base_vol_ok {
			got_vol, vol_ok := tbrep_analytic_volume(&rb)
			testing.expect(t, vol_ok, "tbdt_rib_xform: tbrep_analytic_volume must accept the transformed plate")
			if vol_ok {
				testing.expectf(
					t,
					math.abs(got_vol - base_vol) <= 1e-8,
					"tbdt_rib_xform: volume %.15f, want %.15f (+-1e-8)",
					got_vol,
					base_vol,
				)
			}
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Invalid-input guards: dovetail mouth/floor/width relations and slot depth reaching the
//    top, rib thickness reaching the plate depth, zero/negative extents, and non-finite
//    origins/parameters must all be rejected by both builders.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbdt_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbdt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nan := math.nan_f64()
	inf := math.inf_f64(1)

	DCase :: struct {
		tag:        string,
		origin:     [3]f64,
		length:     f64,
		width:      f64,
		height:     f64,
		top_w:      f64,
		bot_w:      f64,
		slot_depth: f64,
	}
	d_cases := [?]DCase{
		{"dt_top_eq_bot", {0, 0, 0}, 60, 40, 20, 18, 18, 8},
		{"dt_top_gt_bot", {0, 0, 0}, 60, 40, 20, 20, 18, 8},
		{"dt_bot_eq_width", {0, 0, 0}, 60, 40, 20, 10, 40, 8},
		{"dt_bot_gt_width", {0, 0, 0}, 60, 40, 20, 10, 42, 8},
		{"dt_depth_eq_height", {0, 0, 0}, 60, 40, 20, 10, 18, 20},
		{"dt_depth_gt_height", {0, 0, 0}, 60, 40, 20, 10, 18, 22},
		{"dt_top_zero", {0, 0, 0}, 60, 40, 20, 0, 18, 8},
		{"dt_top_negative", {0, 0, 0}, 60, 40, 20, -10, 18, 8},
		{"dt_bot_zero", {0, 0, 0}, 60, 40, 20, 10, 0, 8},
		{"dt_bot_negative", {0, 0, 0}, 60, 40, 20, -20, -10, 8},
		{"dt_depth_zero", {0, 0, 0}, 60, 40, 20, 10, 18, 0},
		{"dt_depth_negative", {0, 0, 0}, 60, 40, 20, 10, 18, -8},
		{"dt_length_zero", {0, 0, 0}, 0, 40, 20, 10, 18, 8},
		{"dt_length_negative", {0, 0, 0}, -60, 40, 20, 10, 18, 8},
		{"dt_width_zero", {0, 0, 0}, 60, 0, 20, 10, 18, 8},
		{"dt_width_negative", {0, 0, 0}, 60, -40, 20, 10, 18, 8},
		{"dt_height_zero", {0, 0, 0}, 60, 40, 0, 10, 18, 8},
		{"dt_height_negative", {0, 0, 0}, 60, 40, -20, 10, 18, 8},
		{"dt_origin_nan", {nan, 0, 0}, 60, 40, 20, 10, 18, 8},
		{"dt_origin_inf", {0, 0, inf}, 60, 40, 20, 10, 18, 8},
		{"dt_length_nan", {0, 0, 0}, nan, 40, 20, 10, 18, 8},
		{"dt_top_nan", {0, 0, 0}, 60, 40, 20, nan, 18, 8},
		{"dt_bot_inf", {0, 0, 0}, 60, 40, 20, 10, inf, 8},
		{"dt_depth_nan", {0, 0, 0}, 60, 40, 20, 10, 18, nan},
	}
	for c in d_cases {
		s, ok := tbrep_make_dovetail_plate(c.tag, c.origin, c.length, c.width, c.height, c.top_w, c.bot_w, c.slot_depth, alloc)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the dovetail plate", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}

	RCase :: struct {
		tag:    string,
		origin: [3]f64,
		w:      f64,
		d:      f64,
		base_h: f64,
		rib_t:  f64,
		rib_h:  f64,
	}
	r_cases := [?]RCase{
		{"rib_t_eq_d", {0, 0, 0}, 60, 40, 4, 40, 12},
		{"rib_t_gt_d", {0, 0, 0}, 60, 40, 4, 42, 12},
		{"rib_w_zero", {0, 0, 0}, 0, 40, 4, 2.5, 12},
		{"rib_w_negative", {0, 0, 0}, -60, 40, 4, 2.5, 12},
		{"rib_d_zero", {0, 0, 0}, 60, 0, 4, 2.5, 12},
		{"rib_d_negative", {0, 0, 0}, 60, -40, 4, 2.5, 12},
		{"rib_base_h_zero", {0, 0, 0}, 60, 40, 0, 2.5, 12},
		{"rib_base_h_negative", {0, 0, 0}, 60, 40, -4, 2.5, 12},
		{"rib_t_zero", {0, 0, 0}, 60, 40, 4, 0, 12},
		{"rib_t_negative", {0, 0, 0}, 60, 40, 4, -2.5, 12},
		{"rib_h_zero", {0, 0, 0}, 60, 40, 4, 2.5, 0},
		{"rib_h_negative", {0, 0, 0}, 60, 40, 4, 2.5, -12},
		{"rib_origin_nan", {0, nan, 0}, 60, 40, 4, 2.5, 12},
		{"rib_origin_inf", {inf, 0, 0}, 60, 40, 4, 2.5, 12},
		{"rib_w_nan", {0, 0, 0}, nan, 40, 4, 2.5, 12},
		{"rib_d_inf", {0, 0, 0}, 60, inf, 4, 2.5, 12},
		{"rib_t_inf", {0, 0, 0}, 60, 40, 4, inf, 12},
		{"rib_h_nan", {0, 0, 0}, 60, 40, 4, 2.5, nan},
	}
	for c in r_cases {
		s, ok := tbrep_make_rib_plate(c.tag, c.origin, c.w, c.d, c.base_h, c.rib_t, c.rib_h, alloc)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the rib plate", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}
}
