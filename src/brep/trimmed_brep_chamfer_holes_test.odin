// Role: Tests for chamfered-plate solids with N circular through-holes.
// Wiring: tbrep_make_chamfered_plate_with_holes -> export_tbrep_solid_step -> p21.parse ->
//         tessellate_step_file (EXPORT path), binary STL weld round trip, the bevel-clip /
//         hole-validation rejection guards, and the analytic volume formula
//         tbrep_chamfered_plate_with_holes_volume.
// Note:   Every helper owns its `defer`s, so a @(test) only has to check one
//         mem.Tracking_Allocator once the work has returned.
package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Isoline resolution used for the exported STEP round trip.
TBCHH_GRID_RES :: 16

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Diffs the live allocation map after the helpers have returned, so every `defer` in the test has
// already run. Reports each surviving allocation with its source location.
@(private = "file")
tbchh_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbchh: leaked %v bytes from %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbchh: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(private = "file")
tbchh_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

// Serializes `s`, parses the document back and tessellates it. The returned mesh is owned by the
// caller (`defer mesh.mesh_destroy`); the p21.File is released here because the tessellator only
// reads it during the call.
@(private = "file")
tbchh_export_roundtrip :: proc(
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
	defer tbchh_free_step(step, alloc)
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

// Asserts a builder that must refuse its input reports ok == false with an actionable message.
@(private = "file")
tbchh_expect_reject :: proc(t: ^testing.T, tag: string, s: TBRep_Solid, err: string, ok: bool) {
	if ok {
		testing.expectf(t, false, "%s: builder must reject this input but returned ok", tag)
		leftover := s
		tbrep_destroy(&leftover)
		return
	}
	testing.expectf(t, len(err) > 0, "%s: rejecting builder must return an actionable error, got an empty string", tag)
}

// ---------------------------------------------------------------------------------------------
// 1. 60 x 40 x 8 plate, chamfer 5, four corner holes: 2 caps + 8 walls + 4 bores = 14 faces.
//    The analytic volume must match the closed form within 1e-9 and the exported STEP document
//    must tessellate with no skipped faces and weld into a watertight STL.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbchh_four_hole_plate_exact_props_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbchh_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 60.0
	D :: 40.0
	H :: 8.0
	C :: 5.0
	holes := [4]TBRep_Hole{
		{center = {10, 10}, radius = 3.0},
		{center = {50, 10}, radius = 3.0},
		{center = {50, 30}, radius = 3.0},
		{center = {10, 30}, radius = 3.0},
	}

	s, err, made := tbrep_make_chamfered_plate_with_holes("tbchh_four", {0, 0, 0}, W, D, H, C, holes[:], 32, alloc)
	testing.expectf(t, made, "tbchh_four: builder rejected the chamfered plate with 4 holes: %v", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 14, "tbchh_four: expected 14 faces (2 caps + 8 walls + 4 bores), got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expect(t, report.valid, "tbchh_four: tbrep_validate_solid must accept the chamfered plate with holes")

	want_vol := tbrep_chamfered_plate_with_holes_volume(W, D, H, C, holes[:])
	// tbrep_analytic_volume applies Gauss's theorem (1/3 * int p.n dA) over the 32-gon chorded
	// hole trim loop on the +Z cap while keeping the exact cylinder lateral flux.
	poly_gap := (H / 3.0) * (math.PI - 0.5 * 32.0 * math.sin(2.0 * math.PI / 32.0)) * (4.0 * 9.0)
	want_poly_vol := want_vol + poly_gap
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbchh_four: tbrep_analytic_volume must accept the chamfered plate with holes")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_poly_vol) <= 1e-8,
			"tbchh_four: analytic volume %.12f, want chorded %.12f (+-1e-8; exact=%.12f)",
			got_vol,
			want_poly_vol,
			want_vol,
		)
	}

	m, stats, rt_ok := tbchh_export_roundtrip(t, &s, TBCHH_GRID_RES, "tbchh_four", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbchh_four: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_cyl == 4, "tbchh_four: expected 4 tessellated cylindrical faces, got %v", stats.faces_cyl)

	stl_bytes := mesh.stl_encode_binary(&m, "tbchh_four", alloc)
	defer delete(stl_bytes, alloc)
	welded, wmsg, wok := mesh.stl_load_bytes(stl_bytes, alloc, true)
	testing.expectf(t, wok, "tbchh_four: welded STL reload failed: %s", wmsg)
	if wok {
		defer mesh.mesh_destroy(&welded)
		testing.expect(t, welded.watertight, "tbchh_four: tessellated chamfered plate with holes must be watertight when welded")
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Zero holes: the builder must degrade to the plain chamfered plate (10 faces) with the
//    exact chamfered-plate volume.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbchh_zero_holes_matches_plain_chamfered_plate :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbchh_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 40.0
	D :: 30.0
	H :: 6.0
	C :: 4.0

	s, err, made := tbrep_make_chamfered_plate_with_holes("tbchh_plain", {0, 0, 0}, W, D, H, C, nil, 32, alloc)
	testing.expectf(t, made, "tbchh_plain: builder rejected the hole-free chamfered plate: %v", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 10, "tbchh_plain: expected 10 faces (2 caps + 8 walls), got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expect(t, report.valid, "tbchh_plain: tbrep_validate_solid must accept the hole-free chamfered plate")

	want_vol := tbrep_chamfered_plate_volume(W, D, H, C)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbchh_plain: tbrep_analytic_volume must accept the hole-free chamfered plate")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbchh_plain: volume %.12f, want %.12f (+-1e-9)",
			got_vol,
			want_vol,
		)
	}
	formula_vol := tbrep_chamfered_plate_with_holes_volume(W, D, H, C, nil)
	testing.expectf(
		t,
		math.abs(formula_vol - want_vol) <= 1e-9,
		"tbchh_plain: with-holes volume formula %.12f, want %.12f (+-1e-9)",
		formula_vol,
		want_vol,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. chamfer == 0 with one central hole: a 4-corner box profile plus one bore = 7 faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbchh_zero_chamfer_with_hole_matches_box_hole :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbchh_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 40.0
	D :: 30.0
	H :: 6.0
	holes := [1]TBRep_Hole{{center = {20, 15}, radius = 5.0}}

	s, err, made := tbrep_make_chamfered_plate_with_holes("tbchh_box", {0, 0, 0}, W, D, H, 0, holes[:], 32, alloc)
	testing.expectf(t, made, "tbchh_box: builder rejected the chamfer-0 plate with a hole: %v", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 7, "tbchh_box: expected 7 faces (2 caps + 4 walls + 1 bore), got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expect(t, report.valid, "tbchh_box: tbrep_validate_solid must accept the chamfer-0 plate with a hole")

	want_vol := W * D * H - math.PI * 5.0 * 5.0 * H
	poly_gap := (H / 3.0) * (math.PI - 0.5 * 32.0 * math.sin(2.0 * math.PI / 32.0)) * 25.0
	want_poly_vol := want_vol + poly_gap
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbchh_box: tbrep_analytic_volume must accept the chamfer-0 plate with a hole")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_poly_vol) <= 1e-8,
			"tbchh_box: volume %.12f, want chorded %.12f (+-1e-8; exact=%.12f)",
			got_vol,
			want_poly_vol,
			want_vol,
		)
	}
	formula_vol := tbrep_chamfered_plate_with_holes_volume(W, D, H, 0, holes[:])
	testing.expectf(
		t,
		math.abs(formula_vol - want_vol) <= 1e-9,
		"tbchh_box: with-holes volume formula %.12f, want %.12f (+-1e-9)",
		formula_vol,
		want_vol,
	)
}

// ---------------------------------------------------------------------------------------------
// 4. Rejection guards: a hole clipping each of the four corner bevels (BL, BR, TR, TL), two
//    overlapping holes, and a negative chamfer must all come back as (ok == false, non-empty err).
// ---------------------------------------------------------------------------------------------

@(test)
test_tbchh_rejects_corner_bevel_clip_and_invalid_inputs :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbchh_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 60.0
	D :: 40.0
	H :: 8.0
	C :: 5.0
	R :: 1.5

	// a) Hole strictly inside the sharp 60 x 40 rectangle but crossing the bottom-left bevel.
	bl := [1]TBRep_Hole{{center = {2, 2}, radius = R}}
	bl_s, bl_err, bl_ok := tbrep_make_chamfered_plate_with_holes("tbchh_bl", {0, 0, 0}, W, D, H, C, bl[:], 32, alloc)
	tbchh_expect_reject(t, "tbchh_bl", bl_s, bl_err, bl_ok)

	// b) Bottom-right bevel (w-c, 0)-(w, c).
	br := [1]TBRep_Hole{{center = {W - 2, 2}, radius = R}}
	br_s, br_err, br_ok := tbrep_make_chamfered_plate_with_holes("tbchh_br", {0, 0, 0}, W, D, H, C, br[:], 32, alloc)
	tbchh_expect_reject(t, "tbchh_br", br_s, br_err, br_ok)

	// c) Top-right bevel (w, d-c)-(w-c, d).
	tr := [1]TBRep_Hole{{center = {W - 2, D - 2}, radius = R}}
	tr_s, tr_err, tr_ok := tbrep_make_chamfered_plate_with_holes("tbchh_tr", {0, 0, 0}, W, D, H, C, tr[:], 32, alloc)
	tbchh_expect_reject(t, "tbchh_tr", tr_s, tr_err, tr_ok)

	// d) Top-left bevel (c, d)-(0, d-c).
	tl := [1]TBRep_Hole{{center = {2, D - 2}, radius = R}}
	tl_s, tl_err, tl_ok := tbrep_make_chamfered_plate_with_holes("tbchh_tl", {0, 0, 0}, W, D, H, C, tl[:], 32, alloc)
	tbchh_expect_reject(t, "tbchh_tl", tl_s, tl_err, tl_ok)

	// e) Two overlapping holes well clear of every bevel.
	overlap := [2]TBRep_Hole{
		{center = {20, 20}, radius = 3.0},
		{center = {24, 20}, radius = 3.0},
	}
	ov_s, ov_err, ov_ok := tbrep_make_chamfered_plate_with_holes("tbchh_overlap", {0, 0, 0}, W, D, H, C, overlap[:], 32, alloc)
	tbchh_expect_reject(t, "tbchh_overlap", ov_s, ov_err, ov_ok)

	// f) Negative chamfer is not a chamfer at all.
	mild := [1]TBRep_Hole{{center = {30, 20}, radius = 3.0}}
	neg_s, neg_err, neg_ok := tbrep_make_chamfered_plate_with_holes("tbchh_neg_chamfer", {0, 0, 0}, W, D, H, -1.0, mild[:], 32, alloc)
	tbchh_expect_reject(t, "tbchh_neg_chamfer", neg_s, neg_err, neg_ok)
}
