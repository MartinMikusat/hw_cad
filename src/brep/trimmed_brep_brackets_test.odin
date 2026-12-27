// Role:   Tests for the analytic L-bracket (8 PLANE faces) and U-channel (10 PLANE faces)
//         builders: exact volume/surface area, validator acceptance, STEP export ->
//         p21.parse -> tessellate_step_file parity (0 skipped, 8/10 planes) with welded
//         binary STL watertightness, rigid-transform invariance, and invalid-input guards.
// Wiring: tbrep_make_l_bracket / tbrep_make_u_channel / tbrep_l_bracket_volume /
//         tbrep_l_bracket_area / tbrep_u_channel_volume -> tbrep_validate_solid /
//         tbrep_analytic_volume / tbrep_analytic_surface_area / tbrep_translate /
//         tbrep_rotate_z, and export_tbrep_solid_step -> p21.parse ->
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
tbbrk_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbbrk: leaked %v bytes allocated at %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbbrk: bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "tbbrk: expected 0 leaks/bad frees, got %v", leaks)
}

// Serializes `s`, parses and tessellates the exported document. The returned mesh is owned by
// the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are released here.
@(private = "file")
tbbrk_roundtrip :: proc(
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
tbbrk_expect_welded_stl_watertight :: proc(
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
		"%s: bracket STL not manifold at 1e-2 mm (open=%v nonman=%v incon=%v tris=%v vol=%.3f)",
		tag,
		topo.boundary_edges,
		topo.non_manifold_edges,
		topo.inconsistent_edges,
		welded.tri_count,
		welded.volume_mm3,
	)
}

// ---------------------------------------------------------------------------------------------
// 1. L-bracket: exact closed-form volume/area, validation, STEP export/tessellation (0 skipped,
//    8 planes) and welded binary STL watertightness for width=40, leg_x=30, leg_z=25, t=4.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbrk_l_bracket_exact_props_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbbrk_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 40.0
	LEG_X :: 30.0
	LEG_Z :: 25.0
	T :: 4.0

	s, made := tbrep_make_l_bracket("tbbrk_l", {0, 0, 0}, W, LEG_X, LEG_Z, T, alloc)
	testing.expect(t, made, "tbbrk_l: tbrep_make_l_bracket failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 8, "tbbrk_l: expected 8 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbbrk_l: validator rejected the solid: %s", report.message)

	want_vol := tbrep_l_bracket_volume(W, LEG_X, LEG_Z, T)
	want_area := tbrep_l_bracket_area(W, LEG_X, LEG_Z, T)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, vol_ok, "tbbrk_l: tbrep_analytic_volume must succeed")
	testing.expect(t, area_ok, "tbbrk_l: tbrep_analytic_surface_area must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbbrk_l: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}
	if area_ok {
		testing.expectf(
			t,
			math.abs(got_area - want_area) <= 1e-9,
			"tbbrk_l: analytic surface area %.15f, want %.15f (delta %.15f)",
			got_area,
			want_area,
			math.abs(got_area - want_area),
		)
	}

	m, stats, rt_ok := tbbrk_roundtrip(t, &s, 16, "tbbrk_l", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbbrk_l: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 8, "tbbrk_l: expected 8 plane faces, got %v", stats.faces_plane)
	tbbrk_expect_welded_stl_watertight(t, &m, "tbbrk_l", alloc)
}

// ---------------------------------------------------------------------------------------------
// 2. U-channel: exact closed-form volume, validation, STEP export/tessellation (0 skipped,
//    10 planes) and welded binary STL watertightness for length=60, width=30, height=20, t=3.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbrk_u_channel_exact_props_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbbrk_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	LENGTH :: 60.0
	WIDTH :: 30.0
	HEIGHT :: 20.0
	T :: 3.0

	s, made := tbrep_make_u_channel("tbbrk_u", {0, 0, 0}, LENGTH, WIDTH, HEIGHT, T, alloc)
	testing.expect(t, made, "tbbrk_u: tbrep_make_u_channel failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 10, "tbbrk_u: expected 10 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbbrk_u: validator rejected the solid: %s", report.message)

	want_vol := tbrep_u_channel_volume(LENGTH, WIDTH, HEIGHT, T)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbbrk_u: tbrep_analytic_volume must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbbrk_u: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}

	m, stats, rt_ok := tbbrk_roundtrip(t, &s, 16, "tbbrk_u", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbbrk_u: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 10, "tbbrk_u: expected 10 plane faces, got %v", stats.faces_plane)
	tbbrk_expect_welded_stl_watertight(t, &m, "tbbrk_u", alloc)
}

// ---------------------------------------------------------------------------------------------
// 3. Non-zero origin plus rotation Z by pi/3 preserves validity, volume and surface area
//    within 1e-8 for both brackets, and the STEP round-trip skips 0 faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbrk_offset_and_transformed :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbbrk_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 40.0
	LEG_X :: 30.0
	LEG_Z :: 25.0
	LT :: 4.0
	LENGTH :: 60.0
	WIDTH :: 30.0
	HEIGHT :: 20.0
	UT :: 3.0

	angle := math.PI / 3.0
	delta := [3]f64{7.5, -3.25, 1.5}

	{
		s, made := tbrep_make_l_bracket("tbbrk_l_xform", {-10, 5, 2}, W, LEG_X, LEG_Z, LT, alloc)
		testing.expect(t, made, "tbbrk_l_xform: tbrep_make_l_bracket failed")
		if !made {
			return
		}
		defer tbrep_destroy(&s)

		base_vol, base_vol_ok := tbrep_analytic_volume(&s)
		base_area, base_area_ok := tbrep_analytic_surface_area(&s)
		testing.expect(t, base_vol_ok, "tbbrk_l_xform: baseline tbrep_analytic_volume must succeed")
		testing.expect(t, base_area_ok, "tbbrk_l_xform: baseline tbrep_analytic_surface_area must succeed")

		testing.expect(t, tbrep_translate(&s, delta), "tbbrk_l_xform: tbrep_translate must accept the bracket")
		testing.expect(t, tbrep_rotate_z(&s, angle), "tbbrk_l_xform: tbrep_rotate_z must accept the bracket")
		testing.expectf(t, len(s.faces) == 8, "tbbrk_l_xform: expected 8 faces, got %v", len(s.faces))
		report := tbrep_validate_solid(&s)
		testing.expectf(t, report.valid, "tbbrk_l_xform: transformed bracket must validate: %s", report.message)

		if base_vol_ok {
			got_vol, vol_ok := tbrep_analytic_volume(&s)
			testing.expect(t, vol_ok, "tbbrk_l_xform: tbrep_analytic_volume must accept the transformed bracket")
			if vol_ok {
				testing.expectf(
					t,
					math.abs(got_vol - base_vol) <= 1e-8,
					"tbbrk_l_xform: volume %.15f, want %.15f (+-1e-8)",
					got_vol,
					base_vol,
				)
			}
		}
		if base_area_ok {
			got_area, area_ok := tbrep_analytic_surface_area(&s)
			testing.expect(t, area_ok, "tbbrk_l_xform: tbrep_analytic_surface_area must accept the transformed bracket")
			if area_ok {
				testing.expectf(
					t,
					math.abs(got_area - base_area) <= 1e-8,
					"tbbrk_l_xform: surface area %.15f, want %.15f (+-1e-8)",
					got_area,
					base_area,
				)
			}
		}

		m, stats, rt_ok := tbbrk_roundtrip(t, &s, 16, "tbbrk_l_xform", alloc)
		if !rt_ok {
			return
		}
		defer mesh.mesh_destroy(&m)
		testing.expectf(t, stats.faces_skipped == 0, "tbbrk_l_xform: expected 0 skipped faces, got %v", stats.faces_skipped)
		testing.expectf(t, stats.faces_plane == 8, "tbbrk_l_xform: expected 8 plane faces, got %v", stats.faces_plane)
	}

	{
		s, made := tbrep_make_u_channel("tbbrk_u_xform", {-10, 5, 2}, LENGTH, WIDTH, HEIGHT, UT, alloc)
		testing.expect(t, made, "tbbrk_u_xform: tbrep_make_u_channel failed")
		if !made {
			return
		}
		defer tbrep_destroy(&s)

		base_vol, base_vol_ok := tbrep_analytic_volume(&s)
		testing.expect(t, base_vol_ok, "tbbrk_u_xform: baseline tbrep_analytic_volume must succeed")

		testing.expect(t, tbrep_translate(&s, delta), "tbbrk_u_xform: tbrep_translate must accept the channel")
		testing.expect(t, tbrep_rotate_z(&s, angle), "tbbrk_u_xform: tbrep_rotate_z must accept the channel")
		testing.expectf(t, len(s.faces) == 10, "tbbrk_u_xform: expected 10 faces, got %v", len(s.faces))
		report := tbrep_validate_solid(&s)
		testing.expectf(t, report.valid, "tbbrk_u_xform: transformed channel must validate: %s", report.message)

		if base_vol_ok {
			got_vol, vol_ok := tbrep_analytic_volume(&s)
			testing.expect(t, vol_ok, "tbbrk_u_xform: tbrep_analytic_volume must accept the transformed channel")
			if vol_ok {
				testing.expectf(
					t,
					math.abs(got_vol - base_vol) <= 1e-8,
					"tbbrk_u_xform: volume %.15f, want %.15f (+-1e-8)",
					got_vol,
					base_vol,
				)
			}
		}

		m, stats, rt_ok := tbbrk_roundtrip(t, &s, 16, "tbbrk_u_xform", alloc)
		if !rt_ok {
			return
		}
		defer mesh.mesh_destroy(&m)
		testing.expectf(t, stats.faces_skipped == 0, "tbbrk_u_xform: expected 0 skipped faces, got %v", stats.faces_skipped)
		testing.expectf(t, stats.faces_plane == 10, "tbbrk_u_xform: expected 10 plane faces, got %v", stats.faces_plane)
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Invalid-input guards: thickness not strictly inside the profile, zero/negative extents,
//    and non-finite origins must all be rejected by both builders.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbbrk_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbbrk_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nan := math.nan_f64()

	LCase :: struct {
		tag:    string,
		origin: [3]f64,
		width:  f64,
		leg_x:  f64,
		leg_z:  f64,
		t:      f64,
	}
	l_cases := [?]LCase{
		{"l_t_eq_leg_x", {0, 0, 0}, 40, 30, 25, 30},
		{"l_t_gt_leg_x", {0, 0, 0}, 40, 30, 25, 31},
		{"l_t_eq_leg_z", {0, 0, 0}, 40, 30, 25, 25},
		{"l_t_gt_leg_z", {0, 0, 0}, 40, 30, 25, 26},
		{"l_width_zero", {0, 0, 0}, 0, 30, 25, 4},
		{"l_width_negative", {0, 0, 0}, -40, 30, 25, 4},
		{"l_leg_x_zero", {0, 0, 0}, 40, 0, 25, 4},
		{"l_leg_z_zero", {0, 0, 0}, 40, 30, 0, 4},
		{"l_leg_x_negative", {0, 0, 0}, 40, -30, 25, 4},
		{"l_leg_z_negative", {0, 0, 0}, 40, 30, -25, 4},
		{"l_t_zero", {0, 0, 0}, 40, 30, 25, 0},
		{"l_t_negative", {0, 0, 0}, 40, 30, 25, -4},
		{"l_origin_nan", {nan, 0, 0}, 40, 30, 25, 4},
		{"l_width_nan", {0, 0, 0}, nan, 30, 25, 4},
		{"l_width_inf", {0, 0, 0}, math.inf_f64(1), 30, 25, 4},
	}
	for c in l_cases {
		s, ok := tbrep_make_l_bracket(c.tag, c.origin, c.width, c.leg_x, c.leg_z, c.t, alloc)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the L-bracket", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}

	UCase :: struct {
		tag:    string,
		origin: [3]f64,
		length: f64,
		width:  f64,
		height: f64,
		t:      f64,
	}
	u_cases := [?]UCase{
		{"u_2t_eq_width", {0, 0, 0}, 60, 30, 20, 15},
		{"u_2t_gt_width", {0, 0, 0}, 60, 30, 20, 16},
		{"u_t_eq_height", {0, 0, 0}, 60, 30, 20, 20},
		{"u_t_gt_height", {0, 0, 0}, 60, 30, 20, 21},
		{"u_length_zero", {0, 0, 0}, 0, 30, 20, 3},
		{"u_length_negative", {0, 0, 0}, -60, 30, 20, 3},
		{"u_width_zero", {0, 0, 0}, 60, 0, 20, 3},
		{"u_width_negative", {0, 0, 0}, 60, -30, 20, 3},
		{"u_height_zero", {0, 0, 0}, 60, 30, 0, 3},
		{"u_height_negative", {0, 0, 0}, 60, 30, -20, 3},
		{"u_t_zero", {0, 0, 0}, 60, 30, 20, 0},
		{"u_t_negative", {0, 0, 0}, 60, 30, 20, -3},
		{"u_origin_nan", {0, nan, 0}, 60, 30, 20, 3},
		{"u_length_nan", {0, 0, 0}, nan, 30, 20, 3},
		{"u_width_inf", {0, 0, 0}, 60, math.inf_f64(1), 20, 3},
	}
	for c in u_cases {
		s, ok := tbrep_make_u_channel(c.tag, c.origin, c.length, c.width, c.height, c.t, alloc)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the U-channel", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}
}
