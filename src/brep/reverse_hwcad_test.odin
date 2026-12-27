package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:hwcad_text"
import "hwcad:mesh"

// Role: End-to-end round-trip proof for reverse_features_to_hwcad: a real NEMA 17 plate is
//       recognized, re-emitted as parametric `.hwcad` text (one stock box + one through-cut cylinder
//       per hole), parsed back with hwcad_text.parse, evaluated and merged, and the rebuilt volume
//       must match the original plate.
// Wiring: pattern_holes.odin (make_bolt_circle_plate_mesh + pattern_holes_nema17_spec),
//         feature_rec.odin, reverse_hwcad.odin, hwcad_text.parse and eval_doc.odin. hwcad_text
//         imports only `hwcad:ir`, so importing it from `brep` cannot create a cycle.

// rht_plate_mesh builds the real-world NEMA 17 face plate (4x M3 clearance holes on the 31 mm bolt
// square plus the 22.2 mm pilot bore, 2 mm corner fillets) owned by `allocator`.
rht_plate_mesh :: proc(t: ^testing.T, allocator := context.allocator) -> (m: mesh.Tri_Mesh, ok: bool) {
	plate, msg, built := make_bolt_circle_plate_mesh(pattern_holes_nema17_spec(), allocator)
	testing.expect(t, built, msg)
	if !built {
		return {}, false
	}
	return plate, true
}

rht_expect_contains :: proc(t: ^testing.T, text, needle: string) {
	testing.expectf(t, strings.contains(text, needle), "emitted .hwcad text must contain \"%s\"", needle)
}

@(test)
test_reverse_hwcad_nema17_plate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	plate, built := rht_plate_mesh(t)
	if !built {
		return
	}
	defer mesh.mesh_destroy(&plate)

	fr := recognize_mesh_features(&plate)
	defer feature_recognition_destroy(&fr)

	text, holes_emitted, ok := reverse_features_to_hwcad(
		&plate,
		&fr,
		Reverse_HWCAD_Options{doc_name = "nema17_plate", emit_params = true},
	)
	testing.expect(t, ok, "reverse_features_to_hwcad must accept a watertight NEMA 17 plate")
	if !ok {
		return
	}
	defer delete(text)

	testing.expectf(
		t,
		holes_emitted >= 5,
		"expected at least 5 emitted holes (4x M3 + centre pilot), got %d",
		holes_emitted,
	)
	for needle in ([]string{"param", "box", "cylinder", "boolean_subtract"}) {
		rht_expect_contains(t, text, needle)
	}

	// The emitted text must round-trip through the real parser and evaluator, not just look right.
	doc: ir.Document
	parse_err := hwcad_text.parse(text, &doc)
	testing.expectf(t, parse_err.kind == .None, "emitted text must parse, got \"%s\"", parse_err.message)
	if parse_err.kind != .None {
		return
	}
	defer ir.document_destroy(&doc)

	res, eval_err := evaluate_document(&doc)
	defer eval_result_destroy(&res)
	testing.expectf(
		t,
		eval_err.kind == .None,
		"emitted document must evaluate, got \"%s\"",
		eval_err.message,
	)
	if eval_err.kind != .None {
		return
	}

	merged := eval_result_merge_mesh(&res)
	defer mesh.mesh_destroy(&merged)

	testing.expectf(
		t,
		len(res.bodies) == 1,
		"the reversed document must merge into exactly one body, got %d",
		len(res.bodies),
	)
	testing.expectf(t, merged.volume_mm3 > 0, "the merged reversed body must enclose a positive volume")

	// The stock box is sharp-cornered, so the reverse-engineered volume is the full prism minus the
	// holes and the original plate is missing the four 2 mm corner fillets: that is a ~0.3% gap, well
	// inside the 10% band this assertion allows.
	orig_vol := plate.volume_mm3
	testing.expectf(t, orig_vol > 0, "the source plate must enclose a positive volume")
	if orig_vol > 0 {
		rel := math.abs(res.total_vol - orig_vol) / orig_vol
		testing.expectf(
			t,
			rel < 0.10,
			"reversed volume %.2f mm^3 must match the original plate %.2f mm^3 within 10%% (off %.3f%%)",
			res.total_vol,
			orig_vol,
			rel * 100.0,
		)
	}
}

@(test)
test_reverse_hwcad_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	// A nil mesh and an empty mesh must both be rejected without allocating a single owned byte.
	nil_text, nil_holes, nil_ok := reverse_features_to_hwcad(nil, nil, allocator = alloc)
	testing.expectf(t, !nil_ok, "a nil mesh must be rejected")
	testing.expect_value(t, len(nil_text), 0)
	testing.expect_value(t, nil_holes, 0)

	empty: mesh.Tri_Mesh
	empty_text, empty_holes, empty_ok := reverse_features_to_hwcad(&empty, nil, allocator = alloc)
	testing.expectf(t, !empty_ok, "an empty mesh must be rejected")
	testing.expect_value(t, len(empty_text), 0)
	testing.expect_value(t, empty_holes, 0)

	testing.expect_value(t, len(tracker.allocation_map), 0)

	plate, built := rht_plate_mesh(t, alloc)
	if built {
		fr := recognize_mesh_features(&plate, allocator = alloc)
		text, holes, ok := reverse_features_to_hwcad(
			&plate,
			&fr,
			Reverse_HWCAD_Options{emit_params = true},
			alloc,
		)
		testing.expectf(t, ok, "the NEMA 17 plate must reverse-engineer")
		testing.expectf(t, holes >= 1, "expected at least one emitted hole, got %d", holes)
		// The returned text is caller-owned: freeing it with the same allocator must leave the
		// tracking allocator with no live block and no bad free.
		delete(text, alloc)
		feature_recognition_destroy(&fr)
		mesh.mesh_destroy(&plate)
	}

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
