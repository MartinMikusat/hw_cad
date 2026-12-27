// Role:   Tests for the analytic 11-face rectangular pocket plate builder: exact volume and
//         surface area, validator acceptance, STEP export -> p21.parse -> tessellate_step_file
//         parity (0 skipped, 11 planes) with welded binary STL watertightness, rigid-transform
//         invariance, invalid-input guards, and a deep-pocket DFM case.
// Wiring: tbrep_make_pocket_plate / tbrep_pocket_plate_volume / tbrep_pocket_plate_area ->
//         tbrep_validate_solid / tbrep_analytic_volume / tbrep_analytic_surface_area /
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
tbpk_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbpk: leaked %v bytes allocated at %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbpk: bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "tbpk: expected 0 leaks/bad frees, got %v", leaks)
}

// Serializes `s`, parses and tessellates the exported document. The returned mesh is owned by
// the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are released here.
@(private = "file")
tbpk_roundtrip :: proc(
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
tbpk_expect_welded_stl_watertight :: proc(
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
		"%s: pocket plate STL not manifold at 1e-2 mm (open=%v nonman=%v incon=%v tris=%v vol=%.3f)",
		tag,
		topo.boundary_edges,
		topo.non_manifold_edges,
		topo.inconsistent_edges,
		welded.tri_count,
		welded.volume_mm3,
	)
}

// ---------------------------------------------------------------------------------------------
// 1. Exact closed-form volume/area, validation, STEP export/tessellation (0 skipped, 11 planes)
//    and welded binary STL watertightness for a 60x40x12 plate with a 30x20x6 top pocket.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbpk_pocket_plate_exact_props_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbpk_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 60.0
	D :: 40.0
	H :: 12.0
	PW :: 30.0
	PD :: 20.0
	PDEPTH :: 6.0

	s, make_err, made := tbrep_make_pocket_plate(
		"tbpk_main",
		{0, 0, 0},
		{W, D, H},
		{15, 10},
		{PW, PD},
		PDEPTH,
		alloc,
	)
	testing.expectf(t, made, "tbpk_main: tbrep_make_pocket_plate failed: %s", make_err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 11, "tbpk_main: expected 11 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbpk_main: validator rejected the solid: %s", report.message)
	testing.expectf(t, report.hole_count == 1, "tbpk_main: expected 1 pocket trim hole loop, got %d", report.hole_count)

	want_vol := tbrep_pocket_plate_volume(W, D, H, PW, PD, PDEPTH)
	want_area := tbrep_pocket_plate_area(W, D, H, PW, PD, PDEPTH)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, vol_ok, "tbpk_main: tbrep_analytic_volume must succeed")
	testing.expect(t, area_ok, "tbpk_main: tbrep_analytic_surface_area must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbpk_main: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}
	if area_ok {
		testing.expectf(
			t,
			math.abs(got_area - want_area) <= 1e-9,
			"tbpk_main: analytic surface area %.15f, want %.15f (delta %.15f)",
			got_area,
			want_area,
			math.abs(got_area - want_area),
		)
	}

	m, stats, rt_ok := tbpk_roundtrip(t, &s, 16, "tbpk_main", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbpk_main: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 11, "tbpk_main: expected 11 plane faces, got %v", stats.faces_plane)
	tbpk_expect_welded_stl_watertight(t, &m, "tbpk_main", alloc)
}

// ---------------------------------------------------------------------------------------------
// 2. Non-zero origin and world-space pocket coordinates: translate + rotate Z by pi/4 preserves
//    validity, volume and surface area within 1e-8, and the STEP round-trip skips 0 faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbpk_offset_origin_and_transform :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbpk_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 60.0
	D :: 40.0
	H :: 12.0
	PW :: 20.0
	PD :: 15.0
	PDEPTH :: 4.0

	s, make_err, made := tbrep_make_pocket_plate(
		"tbpk_xform",
		{-10, 5, 2},
		{W, D, H},
		{-2, 12},
		{PW, PD},
		PDEPTH,
		alloc,
	)
	testing.expectf(t, made, "tbpk_xform: tbrep_make_pocket_plate failed: %s", make_err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	base_vol, base_vol_ok := tbrep_analytic_volume(&s)
	base_area, base_area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, base_vol_ok, "tbpk_xform: baseline tbrep_analytic_volume must succeed")
	testing.expect(t, base_area_ok, "tbpk_xform: baseline tbrep_analytic_surface_area must succeed")

	testing.expect(t, tbrep_translate(&s, {7.5, -3.25, 1.5}), "tbpk_xform: tbrep_translate must accept the plate")
	testing.expect(t, tbrep_rotate_z(&s, math.PI / 4.0), "tbpk_xform: tbrep_rotate_z must accept the plate")

	testing.expectf(t, len(s.faces) == 11, "tbpk_xform: expected 11 faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbpk_xform: transformed plate must validate: %s", report.message)

	if base_vol_ok {
		got_vol, vol_ok := tbrep_analytic_volume(&s)
		testing.expect(t, vol_ok, "tbpk_xform: tbrep_analytic_volume must accept the transformed plate")
		if vol_ok {
			testing.expectf(
				t,
				math.abs(got_vol - base_vol) <= 1e-8,
				"tbpk_xform: volume %.15f, want %.15f (+-1e-8)",
				got_vol,
				base_vol,
			)
		}
	}
	if base_area_ok {
		got_area, area_ok := tbrep_analytic_surface_area(&s)
		testing.expect(t, area_ok, "tbpk_xform: tbrep_analytic_surface_area must accept the transformed plate")
		if area_ok {
			testing.expectf(
				t,
				math.abs(got_area - base_area) <= 1e-8,
				"tbpk_xform: surface area %.15f, want %.15f (+-1e-8)",
				got_area,
				base_area,
			)
		}
	}

	m, stats, rt_ok := tbpk_roundtrip(t, &s, 16, "tbpk_xform", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbpk_xform: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 11, "tbpk_xform: expected 11 plane faces, got %v", stats.faces_plane)
}

// ---------------------------------------------------------------------------------------------
// 3. Invalid-input guards: bad pocket depths, pockets protruding past every plate edge, zero or
//    negative pocket sizes, and NaN inputs must all be rejected with actionable errors.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbpk_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbpk_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	Case :: struct {
		tag:           string,
		origin:        [3]f64,
		size:          [3]f64,
		pocket_origin: [2]f64,
		pocket_size:   [2]f64,
		pocket_depth:  f64,
	}

	nan := math.nan_f64()
	cases := [?]Case{
		{"depth_zero", {0, 0, 0}, {60, 40, 12}, {15, 10}, {30, 20}, 0.0},
		{"depth_negative", {0, 0, 0}, {60, 40, 12}, {15, 10}, {30, 20}, -2.0},
		{"depth_equal_height", {0, 0, 0}, {60, 40, 12}, {15, 10}, {30, 20}, 12.0},
		{"depth_exceeds_height", {0, 0, 0}, {60, 40, 12}, {15, 10}, {30, 20}, 13.0},
		{"protrude_west", {0, 0, 0}, {60, 40, 12}, {-1, 10}, {30, 20}, 6.0},
		{"protrude_east", {0, 0, 0}, {60, 40, 12}, {31, 10}, {30, 20}, 6.0},
		{"protrude_south", {0, 0, 0}, {60, 40, 12}, {15, -1}, {30, 20}, 6.0},
		{"protrude_north", {0, 0, 0}, {60, 40, 12}, {15, 21}, {30, 20}, 6.0},
		{"touch_west_no_margin", {0, 0, 0}, {60, 40, 12}, {0, 10}, {30, 20}, 6.0},
		{"size_zero_w", {0, 0, 0}, {60, 40, 12}, {15, 10}, {0, 20}, 6.0},
		{"size_zero_d", {0, 0, 0}, {60, 40, 12}, {15, 10}, {30, 0}, 6.0},
		{"size_negative_w", {0, 0, 0}, {60, 40, 12}, {15, 10}, {-30, 20}, 6.0},
		{"size_negative_d", {0, 0, 0}, {60, 40, 12}, {15, 10}, {30, -20}, 6.0},
		{"origin_nan", {nan, 0, 0}, {60, 40, 12}, {15, 10}, {30, 20}, 6.0},
		{"size_nan", {0, 0, 0}, {nan, 40, 12}, {15, 10}, {30, 20}, 6.0},
		{"pocket_origin_nan", {0, 0, 0}, {60, 40, 12}, {nan, 10}, {30, 20}, 6.0},
		{"pocket_size_nan", {0, 0, 0}, {60, 40, 12}, {15, 10}, {nan, 20}, 6.0},
		{"depth_nan", {0, 0, 0}, {60, 40, 12}, {15, 10}, {30, 20}, nan},
	}

	for c in cases {
		s, err, ok := tbrep_make_pocket_plate(
			c.tag,
			c.origin,
			c.size,
			c.pocket_origin,
			c.pocket_size,
			c.pocket_depth,
			alloc,
		)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the pocket plate", c.tag)
		testing.expectf(t, len(err) > 0, "%s: rejection must carry an actionable error message", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Deep-pocket DFM check: a 40x40x25 plate with a 10x10x20 pocket leaves a 5 mm floor,
//    validates as an 11-face solid, matches the exact volume/area, and exports/tessellates
//    with 0 skipped faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbpk_deep_pocket_dfm_check :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbpk_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 40.0
	D :: 40.0
	H :: 25.0
	PW :: 10.0
	PD :: 10.0
	PDEPTH :: 20.0

	s, make_err, made := tbrep_make_pocket_plate(
		"tbpk_deep",
		{0, 0, 0},
		{W, D, H},
		{15, 15},
		{PW, PD},
		PDEPTH,
		alloc,
	)
	testing.expectf(t, made, "tbpk_deep: tbrep_make_pocket_plate failed: %s", make_err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 11, "tbpk_deep: expected 11 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbpk_deep: validator rejected the solid: %s", report.message)

	want_vol := tbrep_pocket_plate_volume(W, D, H, PW, PD, PDEPTH)
	want_area := tbrep_pocket_plate_area(W, D, H, PW, PD, PDEPTH)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, vol_ok, "tbpk_deep: tbrep_analytic_volume must succeed")
	testing.expect(t, area_ok, "tbpk_deep: tbrep_analytic_surface_area must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbpk_deep: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}
	if area_ok {
		testing.expectf(
			t,
			math.abs(got_area - want_area) <= 1e-9,
			"tbpk_deep: analytic surface area %.15f, want %.15f (delta %.15f)",
			got_area,
			want_area,
			math.abs(got_area - want_area),
		)
	}

	m, stats, rt_ok := tbpk_roundtrip(t, &s, 16, "tbpk_deep", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbpk_deep: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 11, "tbpk_deep: expected 11 plane faces, got %v", stats.faces_plane)
}
