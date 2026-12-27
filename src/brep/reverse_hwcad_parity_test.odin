package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:hwcad_text"
import "hwcad:mesh"

// Role: Adversarial parity guards for reverse_features_to_hwcad: unique-radius parameter bucketing
//       (two radii must stay two `hole_r_*` params, never one per hole), blind-vs-through cut spans,
//       doc-name escaping round-tripped through the real hwcad_text.parse, and the empty/nil/holeless
//       guards, all under a core:mem Tracking_Allocator so the returned text is the only owned block.
// Wiring: reverse_hwcad.odin, feature_rec.odin (Rec_Feature / Feature_Recognition), hwcad_text.parse
//         and eval_doc.odin. Every helper frees what it allocates before returning, so the outer
//         @(test) can assert the tracker is empty after the helper (and all of its defers) is gone.

// Box as 12 outward-wound triangles (origin = minimum corner); corners are snapped to the exact f32
// inputs so shared edges stay bit-identical and the mesh is watertight.
rhp_box_mesh :: proc(lo, hi: [3]f32, allocator: mem.Allocator) -> mesh.Tri_Mesh {
	corners := [8][3]f32{
		{lo[0], lo[1], lo[2]},
		{hi[0], lo[1], lo[2]},
		{hi[0], hi[1], lo[2]},
		{lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]},
		{hi[0], lo[1], hi[2]},
		{hi[0], hi[1], hi[2]},
		{lo[0], hi[1], hi[2]},
	}
	faces := [36]int{
		0, 3, 2, 0, 2, 1, // -z
		4, 5, 6, 4, 6, 7, // +z
		0, 1, 5, 0, 5, 4, // -y
		3, 7, 6, 3, 6, 2, // +y
		0, 4, 7, 0, 7, 3, // -x
		1, 2, 6, 1, 6, 5, // +x
	}
	tris := make([][3][3]f32, 12, allocator)
	defer delete(tris, allocator)
	for t in 0 ..< 12 {
		for k in 0 ..< 3 {
			tris[t][k] = corners[faces[t * 3 + k]]
		}
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// One recognized +Z bore: centroid is the axial midpoint, depth the fitted span.
rhp_hole_feature :: proc(cx, cy, cz, radius, depth: f64) -> Rec_Feature {
	return Rec_Feature{
		kind = .Cylinder_Hole,
		area_mm2 = 1.0,
		centroid = [3]f64{cx, cy, cz},
		normal = [3]f64{0, 0, 1},
		radius = radius,
		depth = depth,
		tri_count = 32,
	}
}

// Copies `features` into an owned recognition whose destroy path frees the slice.
rhp_make_fr :: proc(features: []Rec_Feature, allocator: mem.Allocator) -> Feature_Recognition {
	fr := Feature_Recognition{
		allocator = allocator,
	}
	if len(features) > 0 {
		fr.features = make([]Rec_Feature, len(features), allocator)
		copy(fr.features, features)
	}
	return fr
}

rhp_count_needle :: proc(hay, needle: string) -> int {
	if len(needle) == 0 {
		return 0
	}
	n := 0
	rest := hay
	for {
		i := strings.index(rest, needle)
		if i < 0 {
			break
		}
		n += 1
		rest = rest[i + len(needle):]
	}
	return n
}

// Number of `param` keys starting with `prefix`, so `hole_r_*` growth is measured on the parsed
// document rather than on the raw text alone.
rhp_count_param_prefix :: proc(doc: ^ir.Document, prefix: string) -> int {
	n := 0
	for p in doc.params {
		if strings.has_prefix(p.key, prefix) {
			n += 1
		}
	}
	return n
}

// Parses `text` into `doc` (owned by `allocator`) and reports the parse failure verbatim.
rhp_parse :: proc(t: ^testing.T, text: string, doc: ^ir.Document, allocator: mem.Allocator) -> bool {
	err := hwcad_text.parse(text, doc, allocator)
	testing.expectf(t, err.kind == .None, "emitted .hwcad text must parse, got \"%s\"", err.message)
	return err.kind == .None
}

// Cylinder feature whose axis sits at (cx, cy); returns its six inline params
// (radius, height, cx, cy, z0, 0).
rhp_find_cylinder :: proc(doc: ^ir.Document, cx, cy: f64) -> (params: [6]f64, found: bool) {
	for f in doc.features {
		if f.kind != .Cylinder {
			continue
		}
		if math.abs(f.params[2] - cx) < 1.0e-6 && math.abs(f.params[3] - cy) < 1.0e-6 {
			return f.params, true
		}
	}
	return {}, false
}

rhp_expect_near :: proc(t: ^testing.T, actual, expected: f64, what: string) {
	// Relative on the magnitude so a 25 mm dimension and a 3750 mm^3 volume both get a scale-fit band.
	tol := 1.0e-9 * max(1.0, math.abs(expected))
	testing.expectf(
		t,
		math.abs(actual - expected) <= tol,
		"%s: expected %g, got %g (tolerance %g)",
		what,
		expected,
		actual,
		tol,
	)
}

// Evaluates `doc` (parsed by the caller) into one watertight body and returns its merged volume.
rhp_eval_volume :: proc(t: ^testing.T, doc: ^ir.Document, what: string) -> (volume: f64, ok: bool) {
	res, eval_err := evaluate_document(doc)
	defer eval_result_destroy(&res)
	testing.expectf(t, eval_err.kind == .None, "%s must evaluate, got \"%s\"", what, eval_err.message)
	if eval_err.kind != .None {
		return 0, false
	}
	merged := eval_result_merge_mesh(&res)
	defer mesh.mesh_destroy(&merged)

	testing.expectf(t, len(res.bodies) == 1, "%s must merge into exactly one body, got %d", what, len(res.bodies))
	testing.expectf(t, merged.watertight, "%s must evaluate to a watertight solid", what)
	return merged.volume_mm3, true
}

// ---- 1. multi-radius bucketing -----------------------------------------------------------------

rhp_check_multi_radius_bucketing :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	body := rhp_box_mesh({0, 0, 0}, {60, 40, 8}, alloc)
	defer mesh.mesh_destroy(&body)

	// Two 1.6 mm bores and two 4.0 mm bores, each pair drifting by 1e-6 mm as a re-tessellated
	// bore would: four holes, but only two distinct radii.
	features := []Rec_Feature{
		rhp_hole_feature(15, 10, 4, 1.6, 8),
		rhp_hole_feature(45, 10, 4, 1.6 + 1.0e-6, 8),
		rhp_hole_feature(15, 30, 4, 4.0, 8),
		rhp_hole_feature(45, 30, 4, 4.0 - 1.0e-6, 8),
	}
	fr := rhp_make_fr(features[:], alloc)
	defer feature_recognition_destroy(&fr)

	text, holes, ok := reverse_features_to_hwcad(
		&body,
		&fr,
		Reverse_HWCAD_Options{doc_name = "rhp_bucket", emit_params = true},
		alloc,
	)
	testing.expectf(t, ok, "a 60x40x8 plate with four +Z bores must reverse-engineer")
	if !ok {
		return
	}
	defer delete(text, alloc)

	testing.expect_value(t, holes, 4)
	testing.expect_value(t, rhp_count_needle(text, "param \"hole_r_"), 2)
	testing.expectf(
		t,
		!strings.contains(text, "hole_r_3"),
		"four holes of two radii must not emit a third hole radius parameter",
	)

	doc: ir.Document
	if !rhp_parse(t, text, &doc, alloc) {
		return
	}
	defer ir.document_destroy(&doc)

	testing.expect_value(t, rhp_count_param_prefix(&doc, "hole_r_"), 2)
	testing.expect_value(t, rhp_count_param_prefix(&doc, "stock_"), 3)

	have_r16 := false
	have_r40 := false
	for p in doc.params {
		if !strings.has_prefix(p.key, "hole_r_") {
			continue
		}
		if math.abs(p.float_val - 1.6) <= 1.0e-12 {
			have_r16 = true
		}
		if math.abs(p.float_val - 4.0) <= 1.0e-12 {
			have_r40 = true
		}
	}
	testing.expect(t, have_r16, "the shared hole parameters must carry the 1.6 mm radius")
	testing.expect(t, have_r40, "the shared hole parameters must carry the 4.0 mm radius")

	cyl_count := 0
	for f in doc.features {
		if f.kind != .Cylinder {
			continue
		}
		cyl_count += 1
		r := f.params[0]
		// Every hole must resolve through its shared `$hole_r_*` param, so the fitted 1e-6 drift
		// never reaches the emitted geometry.
		testing.expectf(
			t,
			r == 1.6 || r == 4.0,
			"emitted hole radius %g must be one of the two shared bucket values, not a drifted fit",
			r,
		)
	}
	testing.expect_value(t, cyl_count, 4)

	stock_vol := 60.0 * 40.0 * 8.0
	volume, eval_ok := rhp_eval_volume(t, &doc, "the reversed multi-radius plate")
	if eval_ok {
		// The stock is 19200 mm^3 and the four bores remove ~930 mm^3, so anything outside the
		// 90%..100% band means a hole was lost or the plate was cut away.
		testing.expectf(
			t,
			volume > 0.90 * stock_vol && volume < stock_vol,
			"reversed volume %.3f mm^3 must sit just under the %.3f mm^3 stock",
			volume,
			stock_vol,
		)
	}
}

// ---- 2. blind vs through cut span ---------------------------------------------------------------

rhp_check_blind_vs_through_span :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	// Plate spanning z = 0..10: the through bore must overshoot both faces, the blind bore (fitted
	// z = 6..10, drilled from the top face) must never reach the far bottom face.
	body := rhp_box_mesh({0, 0, 0}, {40, 30, 10}, alloc)
	defer mesh.mesh_destroy(&body)

	features := []Rec_Feature{
		rhp_hole_feature(10, 15, 5, 3, 10), // full height -> through
		rhp_hole_feature(30, 15, 8, 2, 4), // partial depth -> blind
	}
	fr := rhp_make_fr(features[:], alloc)
	defer feature_recognition_destroy(&fr)

	text, holes, ok := reverse_features_to_hwcad(
		&body,
		&fr,
		Reverse_HWCAD_Options{doc_name = "rhp_span", emit_params = false},
		alloc,
	)
	testing.expectf(t, ok, "a plate with one through and one blind bore must reverse-engineer")
	if !ok {
		return
	}
	defer delete(text, alloc)

	testing.expect_value(t, holes, 2)

	doc: ir.Document
	if !rhp_parse(t, text, &doc, alloc) {
		return
	}
	defer ir.document_destroy(&doc)

	through_params, have_through := rhp_find_cylinder(&doc, 10, 15)
	testing.expect(t, have_through, "the through bore must be emitted as a cylinder at (10, 15)")
	blind_params, have_blind := rhp_find_cylinder(&doc, 30, 15)
	testing.expect(t, have_blind, "the blind bore must be emitted as a cylinder at (30, 15)")

	if have_through {
		through_z0 := through_params[4]
		through_z1 := through_params[4] + through_params[1]
		testing.expectf(
			t,
			through_z0 < 0.0,
			"the through cut must start below the stock bottom face z0=0, got %.6f",
			through_z0,
		)
		testing.expectf(
			t,
			through_z1 > 10.0,
			"the through cut must end above the stock top face z1=10, got %.6f",
			through_z1,
		)
		testing.expectf(
			t,
			through_params[1] > 10.0,
			"the through cut height %g must exceed the 10 mm stock height",
			through_params[1],
		)
	}

	if have_blind {
		blind_z0 := blind_params[4]
		blind_z1 := blind_params[4] + blind_params[1]
		testing.expectf(
			t,
			blind_z0 >= 6.0 - 1.0e-9,
			"the blind cut must keep its fitted axial start z=6, got %.6f",
			blind_z0,
		)
		testing.expectf(
			t,
			blind_z0 > 0.0,
			"the blind cut must not pierce the far (-z) face at z=0, got z0=%.6f",
			blind_z0,
		)
		testing.expectf(
			t,
			blind_z1 <= 10.5 + 1.0e-9,
			"the blind cut may overshoot only the reached +z face (<= 10.5), got %.6f",
			blind_z1,
		)
		testing.expectf(
			t,
			blind_params[1] <= 5.0,
			"the blind cut height %g must stay near its 4 mm fitted depth, not the full height",
			blind_params[1],
		)
		testing.expectf(
			t,
			blind_params[0] == 2.0,
			"the blind cut radius %g must stay at its fitted 2 mm radius",
			blind_params[0],
		)
	}

	stock_vol := 40.0 * 30.0 * 10.0
	volume, eval_ok := rhp_eval_volume(t, &doc, "the reversed through/blind plate")
	if eval_ok {
		// ~282 mm^3 (through) + ~50 mm^3 (blind) removed; a cut that pierced the far face or ran
		// the full height would drop the volume clearly below this band.
		testing.expectf(
			t,
			volume > 0.90 * stock_vol && volume < stock_vol,
			"reversed volume %.3f mm^3 must be the %.3f mm^3 stock minus the two bores",
			volume,
			stock_vol,
		)
	}
}

// ---- 3. doc-name escaping + param-free emission -------------------------------------------------

rhp_check_doc_name_escaping :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	body := rhp_box_mesh({0, 0, 0}, {20, 10, 5}, alloc)
	defer mesh.mesh_destroy(&body)

	// A name with every escape rv_write_quoted has to encode: quote, backslash and tab.
	name := "rhp \"escaped\" name \\ with a\ttab"
	pad := f64(2.5)
	text, holes, ok := reverse_features_to_hwcad(
		&body,
		nil,
		Reverse_HWCAD_Options{doc_name = name, stock_pad_mm = pad, emit_params = false},
		alloc,
	)
	testing.expectf(t, ok, "a padded holeless stock must reverse-engineer")
	if !ok {
		return
	}
	defer delete(text, alloc)

	testing.expect_value(t, holes, 0)
	testing.expectf(t, !strings.contains(text, "param "), "emit_params=false must not emit param lines")
	testing.expectf(t, !strings.contains(text, "cylinder"), "a holeless stock must not emit a cylinder")

	doc: ir.Document
	if !rhp_parse(t, text, &doc, alloc) {
		return
	}
	defer ir.document_destroy(&doc)

	testing.expectf(t, doc.name == name, "the doc name must round-trip unescaped, got %q", doc.name)
	testing.expect_value(t, len(doc.params), 0)
	testing.expect_value(t, len(doc.features), 1)
	if len(doc.features) != 1 {
		return
	}
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Box)
	testing.expect_value(t, len(doc.nodes), 1)
	if len(doc.nodes) == 1 {
		testing.expectf(
			t,
			doc.nodes[0].label == name,
			"the root node label must round-trip unescaped, got %q",
			doc.nodes[0].label,
		)
	}

	// The padded stock: 20+2*2.5 x 10+2*2.5 x 5+2*2.5, still anchored at the padded minimum corner.
	stock := doc.features[0].params
	rhp_expect_near(t, stock[0], 25.0, "padded stock width")
	rhp_expect_near(t, stock[1], 15.0, "padded stock depth")
	rhp_expect_near(t, stock[2], 10.0, "padded stock height")
	rhp_expect_near(t, stock[3], -2.5, "padded stock origin x")
	rhp_expect_near(t, stock[4], -2.5, "padded stock origin y")
	rhp_expect_near(t, stock[5], -2.5, "padded stock origin z")

	padded_vol := 25.0 * 15.0 * 10.0
	volume, eval_ok := rhp_eval_volume(t, &doc, "the reversed padded stock")
	if eval_ok {
		rhp_expect_near(t, volume, padded_vol, "padded stock volume")
	}
}

// ---- 4. empty / nil / holeless guards -----------------------------------------------------------

rhp_check_empty_and_no_holes :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	// A nil mesh must be rejected without allocating a single owned byte.
	nil_text, nil_holes, nil_ok := reverse_features_to_hwcad(nil, nil, allocator = alloc)
	testing.expectf(t, !nil_ok, "a nil mesh must be rejected")
	testing.expect_value(t, len(nil_text), 0)
	testing.expect_value(t, nil_holes, 0)

	// A mesh with no triangles is rejected the same way (no text, no holes).
	empty: mesh.Tri_Mesh
	empty_text, empty_holes, empty_ok := reverse_features_to_hwcad(&empty, nil, allocator = alloc)
	testing.expectf(t, !empty_ok, "a mesh with no triangles must be rejected")
	testing.expect_value(t, len(empty_text), 0)
	testing.expect_value(t, empty_holes, 0)

	// A plain box with a nil recognition (the "no holes found" path) must emit exactly one feature.
	body := rhp_box_mesh({-10, -5, 0}, {50, 35, 8}, alloc)
	defer mesh.mesh_destroy(&body)

	text, holes, ok := reverse_features_to_hwcad(
		&body,
		nil,
		Reverse_HWCAD_Options{doc_name = "rhp_plain_box", emit_params = true},
		alloc,
	)
	testing.expectf(t, ok, "a plain box must reverse-engineer with a nil recognition")
	if !ok {
		return
	}
	defer delete(text, alloc)

	testing.expect_value(t, holes, 0)
	testing.expect_value(t, rhp_count_needle(text, "feature \""), 1)
	testing.expectf(t, !strings.contains(text, "cylinder"), "a holeless box must not emit a cylinder")
	testing.expectf(t, !strings.contains(text, "boolean_subtract"), "a holeless box must not emit a boolean")
	testing.expectf(t, !strings.contains(text, "deps="), "a holeless box must not emit dependencies")

	doc: ir.Document
	if !rhp_parse(t, text, &doc, alloc) {
		return
	}
	defer ir.document_destroy(&doc)

	testing.expect_value(t, len(doc.features), 1)
	if len(doc.features) != 1 {
		return
	}
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Box)
	testing.expect_value(t, rhp_count_param_prefix(&doc, "stock_"), 3)
	testing.expect_value(t, rhp_count_param_prefix(&doc, "hole_r_"), 0)

	stock_vol := 60.0 * 40.0 * 8.0
	volume, eval_ok := rhp_eval_volume(t, &doc, "the reversed plain box")
	if eval_ok {
		rhp_expect_near(t, volume, stock_vol, "plain box volume")
	}
}

// ---- tracking-allocator guards ------------------------------------------------------------------

// Must be called AFTER the helper (and therefore every defer that frees its allocations) returns.
rhp_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"reverse_features_to_hwcad leaked %d allocations",
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"reverse_features_to_hwcad performed %d bad frees",
		len(tracker.bad_free_array),
	)
}

@(test)
test_rhp_multi_radius_param_bucketing :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rhp_check_multi_radius_bucketing(t, alloc)

	rhp_expect_no_leaks(t, &tracker)
}

@(test)
test_rhp_blind_vs_through_hole_span :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rhp_check_blind_vs_through_span(t, alloc)

	rhp_expect_no_leaks(t, &tracker)
}

@(test)
test_rhp_doc_name_escaping_and_no_params :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rhp_check_doc_name_escaping(t, alloc)

	rhp_expect_no_leaks(t, &tracker)
}

@(test)
test_rhp_empty_and_no_holes_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rhp_check_empty_and_no_holes(t, alloc)

	rhp_expect_no_leaks(t, &tracker)
}
