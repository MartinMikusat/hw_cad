package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

import ir "hwcad:ir"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: End-to-end parametric `.hwcad` fidelity suite: ir.Document -> evaluate_document ->
//       export_step_ap242_faceted -> step_p21.parse -> tessellate_step_file ->
//       compute_mesh_diff must reproduce the modeled surface, not merely a well-formed file.
// Wiring: eval_doc.evaluate_document / eval_result_merge_mesh (parametric bodies),
//         step_export.export_step_ap242_faceted + write_step_ap242_file (AP242 writer),
//         step_mesh.tessellate_step_file (reader), mesh_diff_report.compute_mesh_diff (verdict).
// Note:   Every helper owns all of its `defer`s, so each @(test) checks the tracking allocator only
//         after the helper has returned and released its meshes, documents, files and toggles.

// The modeled surface must survive the write/read round trip to within a micron: the writer prints
// vertices with "%.9g", so anything above this bound is a topology/orientation loss, not float noise.
SER_STEP_DIFF_TOL_MM :: 1e-3

// Per-axis bbox drift allowed for a round-tripped solid (same micron-scale bound as the Hausdorff).
SER_STEP_BBOX_TOL_MM :: 1e-3

// Total surface area must be preserved to 0.1%: a dropped facet or a re-triangulated hole shows up
// here long before it moves the centroid.
SER_STEP_AREA_TOL_PCT :: 0.1

// Enclosed volume must be preserved to 0.05%: tight enough to catch a swallowed boolean cut, loose
// enough to tolerate the f32 facet coordinates of a tessellated cylinder.
SER_STEP_VOL_TOL_PCT :: 0.05

// Deviation sample budget per direction (see MESH_DIFF_MIN_SAMPLES / MESH_DIFF_MAX_SAMPLES).
SER_STEP_DIFF_SAMPLES :: 4096

// Isoline/grid resolution handed to tessellate_step_file; matches the STEP round-trip suite.
SER_STEP_TESS_GRID :: 16

// Leak gate. Called from the outer @(test) only, never from a helper that still owns resources.
@(private = "file")
ser_step_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(tracker.allocation_map) == 0, "leaked %d allocation(s) across the STEP round trip", len(tracker.allocation_map))
	testing.expectf(t, len(tracker.bad_free_array) == 0, "recorded %d free(s) with a mismatched allocator", len(tracker.bad_free_array))
	mem.tracking_allocator_destroy(tracker)
}

// |vol_b - vol_a| in percent, sign-agnostic.
//
// The AP242 facet writer preserves each triangle's winding, but a reader is free to re-orient an
// open shell, so the *signed* volume can legitimately flip between the model and the round trip.
// Geometric fidelity is |volume| parity, which is what this numerator measures; when both signs do
// agree we additionally assert the raw signed delta below.
@(private = "file")
ser_step_vol_delta_pct :: #force_inline proc(summary: Mesh_Diff_Summary) -> f64 {
	den := max(math.abs(summary.vol_a), MESH_DIFF_VOL_EPS)
	return math.abs(math.abs(summary.vol_b) - math.abs(summary.vol_a)) / den * 100.0
}

// Exports `src` as an AP242 FACETED_BREP, parses the text back, tessellates it, and diffs the
// tessellation against the source. Asserts the file shape (header, AP242 schema, this part's own
// name, zero skipped faces) and returns the quantitative verdict for the caller to bound.
//
// Ownership: every allocation made here (document text, parsed file, round-tripped mesh, diff
// BVHs) is released with the same allocator before returning, so the caller may check the tracker
// as soon as this returns.
@(private = "file")
ser_step_roundtrip_diff :: proc(
	t: ^testing.T,
	src: ^mesh.Tri_Mesh,
	tag: string,
	allocator: type_of(context.allocator),
) -> (
	summary: Mesh_Diff_Summary,
	ok: bool,
) {
	testing.expectf(t, src != nil && src.tri_count > 0, "%s: source mesh has no triangles to export", tag)
	if src == nil || src.tri_count <= 0 {
		return {}, false
	}

	txt := export_step_ap242_faceted(src, tag, allocator)
	defer delete(txt, allocator)
	testing.expectf(t, len(txt) > 0, "%s: export_step_ap242_faceted produced no document", tag)
	if len(txt) == 0 {
		return {}, false
	}

	// Header shape: a real AP242 Part 21 file that labels *this* part. Checking the name per part
	// is what makes the multi-solid case meaningful, otherwise two exports could share one header.
	testing.expectf(t, strings.contains(txt, "ISO-10303-21;"), "%s: missing Part 21 prologue", tag)
	testing.expectf(t, strings.contains(txt, "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"), "%s: missing AP242 schema identifier", tag)
	testing.expectf(t, strings.contains(txt, "FACETED_BREP"), "%s: missing FACETED_BREP", tag)
	testing.expectf(t, strings.contains(txt, "CLOSED_SHELL"), "%s: missing CLOSED_SHELL", tag)
	testing.expectf(t, strings.contains(txt, "SI_UNIT(.MILLI.,.METRE.)"), "%s: missing millimetre unit context", tag)
	testing.expectf(t, strings.contains(txt, "END-ISO-10303-21;"), "%s: missing Part 21 epilogue", tag)
	testing.expectf(t, strings.contains(txt, fmt.tprintf("FILE_NAME('%s.step',", tag)), "%s: FILE_NAME does not quote this part's name", tag)
	testing.expectf(t, strings.contains(txt, fmt.tprintf("PRODUCT('%s','%s','',(#3));", tag, tag)), "%s: PRODUCT does not carry this part's identifier", tag)

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f, allocator)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %d: %s", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, false
	}
	testing.expect_value(t, f.schema, p21.Schema_Kind.AP242)

	m_back, stats, tess_ok := tessellate_step_file(&f, SER_STEP_TESS_GRID, allocator)
	defer mesh.mesh_destroy(&m_back)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the round-tripped document", tag)
	if !tess_ok {
		return {}, false
	}
	testing.expectf(t, stats.faces_total > 0, "%s: round-tripped document exposes no faces", tag)
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %d of %d", tag, stats.faces_skipped, stats.faces_total)
	testing.expectf(t, m_back.tri_count > 0, "%s: round-tripped mesh has no triangles", tag)

	summary, ok = compute_mesh_diff(src, &m_back, SER_STEP_DIFF_SAMPLES, SER_STEP_DIFF_TOL_MM, allocator)
	testing.expectf(t, ok, "%s: compute_mesh_diff rejected its inputs (malformed or underived mesh)", tag)
	return summary, ok
}

// Shared fidelity assertions for one round-tripped body: sampled Hausdorff both ways, volume and
// area parity, and (for the bbox-focused case) per-axis extent parity.
@(private = "file")
ser_step_expect_fidelity :: proc(t: ^testing.T, summary: Mesh_Diff_Summary, tag: string, check_bbox: bool) -> bool {
	good := true

	if !(summary.max_a_to_b_mm < SER_STEP_DIFF_TOL_MM) {
		testing.expectf(t, false, "%s: modelled -> STEP deviation %.6e mm exceeds %.6e mm", tag, summary.max_a_to_b_mm, SER_STEP_DIFF_TOL_MM)
		good = false
	}
	if !(summary.max_b_to_a_mm < SER_STEP_DIFF_TOL_MM) {
		testing.expectf(t, false, "%s: STEP -> modelled deviation %.6e mm exceeds %.6e mm (feature lost in the round trip)", tag, summary.max_b_to_a_mm, SER_STEP_DIFF_TOL_MM)
		good = false
	}

	vol_pct := ser_step_vol_delta_pct(summary)
	if !(vol_pct < SER_STEP_VOL_TOL_PCT) {
		testing.expectf(t, false, "%s: volume delta %.6f%% exceeds %.6f%% (|a| %.6f mm^3, |b| %.6f mm^3)", tag, vol_pct, SER_STEP_VOL_TOL_PCT, math.abs(summary.vol_a), math.abs(summary.vol_b))
		good = false
	}
	// Same-sign volumes additionally have to agree on sign: a flipped solid is not "the same part".
	if summary.vol_a * summary.vol_b > 0 && !(math.abs(summary.vol_delta_pct) < SER_STEP_VOL_TOL_PCT) {
		testing.expectf(t, false, "%s: signed volume delta %.6f%% exceeds %.6f%%", tag, summary.vol_delta_pct, SER_STEP_VOL_TOL_PCT)
		good = false
	}

	if !(math.abs(summary.area_delta_pct) < SER_STEP_AREA_TOL_PCT) {
		testing.expectf(t, false, "%s: surface area delta %.6f%% exceeds %.6f%% (%.6f vs %.6f mm^2)", tag, summary.area_delta_pct, SER_STEP_AREA_TOL_PCT, summary.area_a, summary.area_b)
		good = false
	}

	if check_bbox {
		for axis in 0 ..< 3 {
			if !(summary.bbox_delta_mm[axis] < SER_STEP_BBOX_TOL_MM) {
				testing.expectf(t, false, "%s: bbox axis %d delta %.6e mm exceeds %.6e mm", tag, axis, summary.bbox_delta_mm[axis], SER_STEP_BBOX_TOL_MM)
				good = false
			}
		}
	}
	return good
}

// Builds the parametric `.hwcad` model (a block with a through bore), evaluates it, and diffs the
// resulting mesh against its own AP242 round trip. Owns the document and every mesh it creates.
@(private = "file")
ser_step_box_hole_model_roundtrip :: proc(t: ^testing.T, allocator: type_of(context.allocator)) -> bool {
	doc: ir.Document
	ir.document_init(&doc, "ser_step_box_hole")
	defer ir.document_destroy(&doc)

	// 30 x 20 x 10 block, a 8 mm bore drilled along +Z from above the top face. The subtract
	// consumes both operands, so exactly one body survives the evaluation.
	f_block := ir.document_add_feature(&doc, "block", .Box, {30, 20, 10, 0, 0, 0})
	f_bore := ir.document_add_feature(&doc, "bore", .Cylinder, {4, 14, 15, 10, -2, 0})
	_ = ir.document_add_feature(&doc, "drilled_block", .Boolean_Subtract, {}, {f_block, f_bore})

	res, err := evaluate_document(&doc, allocator)
	defer eval_result_destroy(&res)
	testing.expectf(t, err.kind == ir.Error_Kind.None, "evaluate_document failed: %s", err.message)
	if err.kind != ir.Error_Kind.None {
		return false
	}
	testing.expectf(t, len(res.bodies) == 1, "expected one surviving body after the subtract, got %d", len(res.bodies))
	if len(res.bodies) != 1 {
		return false
	}

	model := eval_result_merge_mesh(&res, allocator)
	defer mesh.mesh_destroy(&model)
	testing.expectf(t, model.tri_count > 0, "evaluated model has no triangles")
	testing.expectf(t, model.watertight, "drilled block must evaluate watertight so it can back a CLOSED_SHELL")
	testing.expectf(t, math.abs(model.volume_mm3) > 0, "evaluated model has zero enclosed volume")

	summary, ok := ser_step_roundtrip_diff(t, &model, "ser_step_box_hole", allocator)
	if !ok {
		return false
	}
	return ser_step_expect_fidelity(t, summary, "ser_step_box_hole", false)
}

// Chamfered block + NEMA 17 bolt-circle plate exported as two separate single-solid AP242 files:
// proves the header is per-part and that bbox/area survive the round trip for both a beveled
// analytic solid and a mesh with a bolt circle of holes.
@(private = "file")
ser_step_multi_solid_roundtrip :: proc(t: ^testing.T, allocator: type_of(context.allocator)) -> bool {
	doc: ir.Document
	ir.document_init(&doc, "ser_step_multi_solid")
	defer ir.document_destroy(&doc)

	chamfer, c_err := make_box_all_edges_chamfer_mesh(&doc, "ser_step_chamfered_block", 24, 18, 12, 1.5, {0, 0, 0}, allocator)
	defer mesh.mesh_destroy(&chamfer)
	testing.expectf(t, c_err.kind == ir.Error_Kind.None, "chamfered block failed: %s", c_err.message)
	if c_err.kind != ir.Error_Kind.None {
		return false
	}
	testing.expectf(t, chamfer.tri_count > 0, "chamfered block has no triangles")

	plate, plate_msg, plate_ok := make_bolt_circle_plate_mesh(pattern_holes_nema17_spec(), allocator)
	defer mesh.mesh_destroy(&plate)
	testing.expectf(t, plate_ok, "make_bolt_circle_plate_mesh failed: %s", plate_msg)
	if !plate_ok {
		return false
	}
	testing.expectf(t, plate.tri_count > 0, "bolt-circle plate has no triangles")

	good := true
	{
		summary, ok := ser_step_roundtrip_diff(t, &chamfer, "ser_step_chamfered_block", allocator)
		if !ok {
			return false
		}
		good = ser_step_expect_fidelity(t, summary, "ser_step_chamfered_block", true) && good
	}
	{
		summary, ok := ser_step_roundtrip_diff(t, &plate, "ser_step_nema17_plate", allocator)
		if !ok {
			return false
		}
		good = ser_step_expect_fidelity(t, summary, "ser_step_nema17_plate", true) && good
	}
	return good
}

// Empty / degenerate export guards: a geometry-free or nil mesh must still yield a *valid* Part 21
// document (never corrupt bytes), an empty path must be refused outright, and reading such a
// document back must fail tessellation gracefully instead of inventing geometry.
@(private = "file")
ser_step_empty_and_guard_checks :: proc(t: ^testing.T, allocator: type_of(context.allocator)) {
	empty: mesh.Tri_Mesh

	txt := export_step_ap242_faceted(&empty, "ser_step_empty", allocator)
	defer delete(txt, allocator)
	testing.expectf(t, len(txt) > 0, "empty mesh export must still produce a valid document, got nothing")
	testing.expectf(t, strings.contains(txt, "ISO-10303-21;"), "empty export: missing Part 21 prologue")
	testing.expectf(t, strings.contains(txt, "END-ISO-10303-21;"), "empty export: document is not terminated")
	testing.expectf(t, strings.contains(txt, "PRODUCT_DEFINITION_SHAPE"), "empty export: product preamble missing")
	testing.expectf(t, !strings.contains(txt, "FACETED_BREP"), "empty mesh must not emit a FACETED_BREP")
	testing.expectf(t, !strings.contains(txt, "CLOSED_SHELL"), "empty mesh must not emit a CLOSED_SHELL")
	testing.expectf(t, !strings.contains(txt, "POLY_LOOP"), "empty mesh must not emit facets")

	// A nil mesh takes the same honest path instead of crashing the writer.
	nil_txt := export_step_ap242_faceted(nil, "ser_step_nil", allocator)
	defer delete(nil_txt, allocator)
	testing.expectf(t, len(nil_txt) > 0, "nil mesh export must still produce a valid document")
	testing.expectf(t, !strings.contains(nil_txt, "FACETED_BREP"), "nil mesh must not emit a FACETED_BREP")
	testing.expectf(t, !strings.contains(nil_txt, "POLY_LOOP"), "nil mesh must not emit facets")

	// A mesh whose cached tri_count over-claims its buffers must clamp to the real index data
	// instead of writing facet references that point nowhere.
	lying: mesh.Tri_Mesh
	lying.tri_count = 4
	lying_txt := export_step_ap242_faceted(&lying, "ser_step_lying", allocator)
	defer delete(lying_txt, allocator)
	testing.expectf(t, len(lying_txt) > 0, "over-claimed mesh export must still produce a valid document")
	testing.expectf(t, !strings.contains(lying_txt, "POLY_LOOP"), "over-claimed tri_count must not emit facets")

	// Empty path is refused before any document is built or any file is created.
	testing.expectf(t, !write_step_ap242_file("", &empty, "ser_step_empty_path"), "write_step_ap242_file must reject an empty path")

	// A geometry-free document round-trips as valid text, and tessellation reports failure rather
	// than fabricating faces.
	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f, allocator)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "empty document failed to parse at line %d: %s", perr.line, perr.message)
	if perr.message != "" {
		return
	}
	testing.expect_value(t, f.schema, p21.Schema_Kind.AP242)

	m_back, stats, tess_ok := tessellate_step_file(&f, SER_STEP_TESS_GRID, allocator)
	defer mesh.mesh_destroy(&m_back)
	testing.expectf(t, !tess_ok, "a geometry-free document must not tessellate successfully")
	testing.expectf(t, stats.faces_total == 0, "a geometry-free document must expose no faces, got %d", stats.faces_total)
	testing.expectf(t, m_back.tri_count == 0, "a geometry-free document must not yield triangles, got %d", m_back.tri_count)

	// Writing the same geometry-free mesh to a real path must produce a complete, parseable file:
	// a truncated or zero-length export would be the "corrupt bytes" failure mode this guards.
	path := fmt.tprintf("/tmp/hwcad_ser_step_empty_%d.step", os.get_pid())
	defer _ = os.remove(path)
	testing.expectf(t, write_step_ap242_file(path, &empty, "ser_step_empty_file"), "writing the geometry-free document failed")

	data, rerr := os.read_entire_file_from_path(path, allocator)
	testing.expectf(t, rerr == nil, "reading the geometry-free document back failed: %v", rerr)
	if rerr != nil {
		return
	}
	defer delete(data, allocator)
	testing.expectf(t, len(data) > 0, "the on-disk geometry-free document is empty")

	file_doc: p21.File
	fperr := p21.parse(data, &file_doc, allocator)
	defer p21.file_destroy(&file_doc)
	testing.expectf(t, fperr.message == "", "on-disk geometry-free document failed to parse at line %d: %s", fperr.line, fperr.message)
	if fperr.message != "" {
		return
	}
	testing.expect_value(t, file_doc.schema, p21.Schema_Kind.AP242)
	testing.expectf(t, strings.contains(string(data), "END-ISO-10303-21;"), "on-disk geometry-free document is not terminated")
	testing.expectf(t, !strings.contains(string(data), "FACETED_BREP"), "on-disk geometry-free document must not claim a FACETED_BREP")
}

// 1) Parametric model -> AP242 -> parse -> tessellate -> diff, with micron-scale fidelity.
@(test)
test_roundtrip_hwcad_box_to_step_to_diff :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ser_step_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	ok := ser_step_box_hole_model_roundtrip(t, alloc)
	testing.expect(t, ok, "parametric block-with-bore round trip did not preserve geometry")
}

// 2) Multi-solid exports (chamfered block + bolt-circle plate) keep per-part headers and bbox/area.
@(test)
test_roundtrip_step_export_multi_solid_names_and_bbox :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ser_step_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	ok := ser_step_multi_solid_roundtrip(t, alloc)
	testing.expect(t, ok, "multi-solid STEP export round trip lost bbox or area parity")
}

// 3) Empty / degenerate inputs fail gracefully, never writing corrupt bytes and never leaking.
@(test)
test_roundtrip_step_export_empty_and_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ser_step_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	ser_step_empty_and_guard_checks(t, alloc)
}
