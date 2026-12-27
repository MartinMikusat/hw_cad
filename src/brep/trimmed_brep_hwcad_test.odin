package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:hwcad_text"
import "hwcad:mesh"

// Role:   Round-trip tests for tbrep_to_hwcad_text: boxes, multi-hole NEMA 17
//         plates, inline (no-param) output, and invalid/NURBS guards, all under
//         a mem.Tracking_Allocator that must report zero leaks.
// Wiring: trimmed_brep_hwcad.odin (tbrep_to_hwcad_text), trimmed_brep.odin
//         (tbrep_make_box, tbrep_make_bilinear_nurbs_solid_patch, tbrep_destroy),
//         trimmed_brep_bool.odin (tbrep_make_plate_with_holes), hwcad_text.parse,
//         eval_doc.odin (evaluate_document, eval_result_destroy,
//         eval_result_merge_mesh), mesh.mesh_destroy, ir.document_destroy.

tbhw_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v at %v", entry.memory, entry.location)
	}
	for _, leak in track.allocation_map {
		testing.expectf(t, false, "leaked %v bytes at %v", leak.size, leak)
	}
}

tbhw_roundtrip_volume :: proc(
	t: ^testing.T,
	text: string,
	alloc: mem.Allocator,
	what: string,
) -> (volume: f64, watertight: bool, ok: bool) {
	doc: ir.Document
	parse_err := hwcad_text.parse(text, &doc, alloc)
	testing.expectf(
		t,
		parse_err.kind == .None,
		"%s: emitted .hwcad text must parse, got \"%s\"",
		what,
		parse_err.message,
	)
	if parse_err.kind != .None {
		return 0, false, false
	}
	defer ir.document_destroy(&doc)

	res, eval_err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)
	testing.expectf(
		t,
		eval_err.kind == .None,
		"%s: emitted document must evaluate, got \"%s\"",
		what,
		eval_err.message,
	)
	if eval_err.kind != .None {
		return 0, false, false
	}

	testing.expectf(t, len(res.bodies) == 1, "%s: expected exactly one body, got %d", what, len(res.bodies))
	if len(res.bodies) != 1 {
		return 0, false, false
	}

	merged := eval_result_merge_mesh(&res, alloc)
	defer mesh.mesh_destroy(&merged)

	return merged.volume_mm3, merged.watertight, true
}

@(test)
test_tbhw_box_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbhw_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	solid, made := tbrep_make_box("tbhw_box", {2, -3, 5}, {40, 20, 10}, alloc)
	testing.expectf(t, made, "tbhw_box: tbrep_make_box must build the 40x20x10 box")
	if !made {
		return
	}
	defer tbrep_destroy(&solid)

	text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
	testing.expectf(t, emitted, "tbhw_box: tbrep_to_hwcad_text must serialize the box")
	if !emitted {
		return
	}
	defer delete(text, alloc)

	testing.expectf(
		t,
		strings.contains(text, "stock_w"),
		"tbhw_box: emitted text must declare the stock_w parameter",
	)

	volume, watertight, ok := tbhw_roundtrip_volume(t, text, alloc, "tbhw_box")
	if !ok {
		return
	}
	testing.expectf(t, watertight, "tbhw_box: the round-tripped box must be watertight")
	testing.expectf(
		t,
		math.abs(volume - 8000.0) < 1.0,
		"tbhw_box: volume %.6f mm^3 must match 8000 mm^3 within 1 mm^3",
		volume,
	)
}

@(test)
test_tbhw_nema17_five_hole_plate_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbhw_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	PLATE :: 42.3
	THICK :: 5.0
	CENTER :: PLATE * 0.5
	OFFSET :: 15.5
	M3_R :: 1.6
	BORE_R :: 11.1

	holes := [5]TBRep_Hole{
		{center = {CENTER - OFFSET, CENTER - OFFSET}, radius = M3_R},
		{center = {CENTER + OFFSET, CENTER - OFFSET}, radius = M3_R},
		{center = {CENTER + OFFSET, CENTER + OFFSET}, radius = M3_R},
		{center = {CENTER - OFFSET, CENTER + OFFSET}, radius = M3_R},
		{center = {CENTER, CENTER}, radius = BORE_R},
	}

	solid, err, made := tbrep_make_plate_with_holes(
		"tbhw_nema17",
		{0, 0, 0},
		{PLATE, PLATE, THICK},
		holes[:],
		32,
		alloc,
	)
	testing.expectf(t, made, "tbhw_nema17: tbrep_make_plate_with_holes failed: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&solid)

	text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
	testing.expectf(t, emitted, "tbhw_nema17: tbrep_to_hwcad_text must serialize the plate")
	if !emitted {
		return
	}
	defer delete(text, alloc)

	testing.expectf(
		t,
		strings.contains(text, "hole_r_1"),
		"tbhw_nema17: emitted text must declare hole_r_1",
	)
	testing.expectf(
		t,
		strings.contains(text, "hole_r_2"),
		"tbhw_nema17: emitted text must declare hole_r_2",
	)

	volume, watertight, ok := tbhw_roundtrip_volume(t, text, alloc, "tbhw_nema17")
	if !ok {
		return
	}
	testing.expectf(t, watertight, "tbhw_nema17: the round-tripped plate must be watertight")

	analytic := PLATE * PLATE * THICK -
		(4.0 * math.PI * M3_R * M3_R + math.PI * BORE_R * BORE_R) * THICK
	rel := math.abs(volume - analytic) / analytic
	testing.expectf(
		t,
		rel < 0.02,
		"tbhw_nema17: volume %.3f mm^3 must match analytic %.3f mm^3 within 2%% (off %.4f%%)",
		volume,
		analytic,
		rel * 100.0,
	)
}

@(test)
test_tbhw_no_params_inline :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbhw_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	PLATE_W :: 40.0
	PLATE_D :: 30.0
	THICK :: 6.0
	R1 :: 3.0
	R2 :: 4.0

	holes := [2]TBRep_Hole{
		{center = {12.0, 15.0}, radius = R1},
		{center = {28.0, 15.0}, radius = R2},
	}

	solid, err, made := tbrep_make_plate_with_holes(
		"tbhw_inline",
		{0, 0, 0},
		{PLATE_W, PLATE_D, THICK},
		holes[:],
		32,
		alloc,
	)
	testing.expectf(t, made, "tbhw_inline: tbrep_make_plate_with_holes failed: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&solid)

	text, emitted := tbrep_to_hwcad_text(&solid, false, alloc)
	testing.expectf(t, emitted, "tbhw_inline: tbrep_to_hwcad_text must serialize the plate inline")
	if !emitted {
		return
	}
	defer delete(text, alloc)

	testing.expectf(
		t,
		!strings.contains(text, "param "),
		"tbhw_inline: emit_params=false must not emit any param declarations",
	)

	volume, watertight, ok := tbhw_roundtrip_volume(t, text, alloc, "tbhw_inline")
	if !ok {
		return
	}
	testing.expectf(t, watertight, "tbhw_inline: the round-tripped inline plate must be watertight")

	analytic := PLATE_W * PLATE_D * THICK - math.PI * (R1 * R1 + R2 * R2) * THICK
	rel := math.abs(volume - analytic) / analytic
	testing.expectf(
		t,
		rel < 0.02,
		"tbhw_inline: volume %.3f mm^3 must match analytic %.3f mm^3 within 2%% (off %.4f%%)",
		volume,
		analytic,
		rel * 100.0,
	)
}

@(test)
test_tbhw_invalid_and_nurbs_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbhw_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nil_text, nil_ok := tbrep_to_hwcad_text(nil, true, alloc)
	testing.expectf(t, !nil_ok, "tbhw_guards: a nil solid must be rejected")
	testing.expect_value(t, len(nil_text), 0)

	empty: TBRep_Solid
	empty_text, empty_ok := tbrep_to_hwcad_text(&empty, true, alloc)
	testing.expectf(t, !empty_ok, "tbhw_guards: an empty solid must be rejected")
	testing.expect_value(t, len(empty_text), 0)

	nurbs, made := tbrep_make_bilinear_nurbs_solid_patch(
		"tbhw_nurbs",
		{0, 0, 0},
		{10, 0, 0},
		{0, 10, 0},
		{10, 10, 5},
		alloc,
	)
	testing.expectf(t, made, "tbhw_guards: the bilinear NURBS patch builder must succeed")
	if !made {
		return
	}
	defer tbrep_destroy(&nurbs)

	nurbs_text, nurbs_ok := tbrep_to_hwcad_text(&nurbs, true, alloc)
	testing.expectf(t, !nurbs_ok, "tbhw_guards: a NURBS solid must be rejected")
	testing.expect_value(t, len(nurbs_text), 0)
}
