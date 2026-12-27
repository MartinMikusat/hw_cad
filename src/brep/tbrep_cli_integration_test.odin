// Role: End-to-end "CLI pipeline" integration tests that chain the reverse-engineering front end to
//       the trimmed B-Rep (tbrep_*) back end and then round-trip the result through the real AP242
//       writer, the real p21 parser and the real tessellator:
//         mesh -> detect_vertical_corner_radius / recognize_mesh_features -> tbrep_make_* ->
//         export_tbrep_solid_step -> p21.parse -> tessellate_step_file -> Tri_Mesh volume.
//       A second chain proves the parametric `.hwcad` reverse path still evaluates watertight.
// Wiring: pattern_holes.odin (make_bolt_circle_plate_mesh, Bolt_Circle_Plate_Spec),
//         reverse_corners.odin (detect_vertical_corner_radius), feature_rec.odin
//         (recognize_mesh_features, feature_recognition_destroy), trimmed_brep*.odin
//         (tbrep_make_box, tbrep_make_rounded_plate_with_holes, tbrep_cut_plane, tbrep_destroy),
//         trimmed_brep_export.odin (export_tbrep_solid_step), step_p21 (p21.parse/file_destroy),
//         step_mesh.odin (tessellate_step_file), reverse_hwcad.odin + hwcad_text.parse +
//         eval_doc.odin (evaluate_document, eval_result_merge_mesh), mesh.mesh_destroy.
// Note:   Every helper owns its `defer`s, so each @(test) checks one mem.Tracking_Allocator after
//         the work has returned and must report zero leaks and zero bad frees.
package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import ir "hwcad:ir"
import "hwcad:hwcad_text"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Isoline resolution for the re-tessellation of an exported solid: dense enough that the inscribed
// cylinder facets stay well inside the volume bands asserted below.
TCI_GRID_RES :: 16

// Corner-arc fitting tolerance handed to the corner-radius detector (mm).
TCI_CORNER_TOL_MM :: f64(0.05)

// A detected corner radius must come back within this relative distance of the modelled 3 mm.
TCI_CORNER_REL_TOL :: f64(0.05)

// Recognized bore axes are Z-parallel when |nz| is at least this fraction of the unit normal.
TCI_Z_AXIS_MIN :: f64(0.9)

// Volume parity bands for the two chains: the B-Rep round trip inscribes every bore and every corner
// arc, so it loses a hair of volume; the `.hwcad` boolean path is tighter.
TCI_TBREP_REL_TOL :: f64(0.04)
TCI_HWCAD_REL_TOL :: f64(0.01)
TCI_CUT_REL_TOL :: f64(0.02)

// Fails once per surviving allocation and once per bad free, reporting the recorded source location.
tci_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tci: leaked %v bytes from %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tci: bad free of %v bytes from %v", entry.memory, entry.location)
	}
}

// Relative deviation of `got` from `want`, with a zero denominator treated as an infinite error so a
// vanished volume can never pass a relative band.
tci_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// Frees an exported STEP document, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a pointer it does not own.
tci_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

// Collects every recognized bore whose axis is Z-parallel into TBRep_Hole records in absolute XY.
// The cylinder fit reports an unoriented axis, so the axis is normalized to +Z while the centroid
// (which sits on the bore axis) is copied verbatim; tbrep_make_rounded_plate_with_holes subtracts
// its own origin when it turns these into local trim loops.
tci_collect_z_holes :: proc(
	t: ^testing.T,
	fr: ^Feature_Recognition,
	alloc: mem.Allocator,
) -> (holes: [dynamic]TBRep_Hole) {
	for &f in fr.features {
		if f.kind != .Cylinder_Hole {
			continue
		}
		if math.abs(f.normal[2]) < TCI_Z_AXIS_MIN {
			testing.expectf(t, false, "tci: recognized hole at %v has an off-Z axis %v; plate bores must be Z-parallel", f.centroid, f.normal)
			continue
		}
		append(&holes, TBRep_Hole{center = {f.centroid[0], f.centroid[1]}, radius = f.radius})
	}
	return holes
}

// Serializes `s`, parses the AP242 document back with the real p21 reader and tessellates it. The
// returned mesh is owned by the caller (`defer mesh.mesh_destroy`); the p21.File is released here
// because the tessellator only reads it during the call.
tci_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	step, export_ok := export_tbrep_solid_step(s, alloc)
	defer tci_free_step(step, alloc)
	testing.expectf(t, export_ok, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !export_ok {
		return {}, {}, false
	}
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "%s: STEP document has no ADVANCED_FACE entity", tag)
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "%s: STEP document has no MANIFOLD_SOLID_BREP entity", tag)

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
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v (of %v total)", tag, stats.faces_skipped, stats.faces_total)
	if !tess_ok {
		return {}, {}, false
	}
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// ---------------------------------------------------------------------------------------------
// 1. Rounded NEMA-17 plate: recover the corner radius and the 5 through-bores from the mesh, build
//    the exact trimmed B-Rep from those *recovered* numbers, export it as AP242 and re-tessellate.
//    All 5 bores must come back as cylindrical faces with no skipped face, and the enclosed volume
//    must match the source STL within 4%.
// ---------------------------------------------------------------------------------------------

@(test)
test_tci_rounded_plate_reverse_to_tbrep_step :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tci_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// 42.3 mm NEMA-17 face plate: 3 mm corner fillets, 4x M3 clearance holes on a 15.5 mm bolt
	// circle plus the 11.1 mm pilot bore.
	spec := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 3.0,
		bolt_circle_r_mm = 15.5,
		hole_count       = 4,
		hole_r_mm        = 1.7,
		center_bore_r_mm = 5.55,
		start_angle_rad  = math.PI * 0.25,
		segs             = 48,
	}

	plate, msg, built := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expectf(t, built, "rounded plate mesh: %s", msg)
	if !built {
		return
	}
	defer mesh.mesh_destroy(&plate)
	testing.expectf(t, plate.watertight, "the source rounded plate must be watertight")

	corner := detect_vertical_corner_radius(&plate, TCI_CORNER_TOL_MM)
	testing.expect(t, corner.detected, "detect_vertical_corner_radius must find the 3 mm corner fillets")
	if !corner.detected {
		return
	}
	testing.expectf(
		t,
		tci_rel_err(corner.radius_mm, spec.corner_r_mm) < TCI_CORNER_REL_TOL,
		"recovered corner radius %v mm must match the modelled %v mm",
		corner.radius_mm,
		spec.corner_r_mm,
	)

	fr := recognize_mesh_features(&plate, allocator = alloc)
	defer feature_recognition_destroy(&fr)

	holes := tci_collect_z_holes(t, &fr, alloc)
	defer delete(holes)
	testing.expectf(t, len(holes) == 5, "expected 4 M3 holes + the 11.1 mm bore as +Z cylinder holes, got %d", len(holes))
	if len(holes) != 5 {
		return
	}

	// plate mesh is centered on XY with Z in [0, thickness], so the B-Rep origin is the min corner.
	origin := [3]f64{-0.5 * spec.outer_w_mm, -0.5 * spec.outer_h_mm, 0}
	solid, berr, solid_ok := tbrep_make_rounded_plate_with_holes(
		"tci_rounded_plate",
		origin,
		spec.outer_w_mm,
		spec.outer_h_mm,
		spec.thickness_mm,
		corner.radius_mm,
		holes[:],
		24,
		48,
		alloc,
	)
	testing.expectf(t, solid_ok, "tbrep_make_rounded_plate_with_holes: %s", berr)
	if !solid_ok {
		return
	}
	defer tbrep_destroy(&solid)

	m, stats, ok := tci_roundtrip(t, &solid, TCI_GRID_RES, "tci_rounded_plate", alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tci_rounded_plate: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(
		t,
		stats.faces_cyl == 5,
		"tci_rounded_plate: expected 5 cylindrical bore faces, got %v (plane %v, total %v)",
		stats.faces_cyl,
		stats.faces_plane,
		stats.faces_total,
	)

	rel := tci_rel_err(m.volume_mm3, plate.volume_mm3)
	testing.expectf(
		t,
		rel < TCI_TBREP_REL_TOL,
		"tci_rounded_plate: re-tessellated volume %.2f mm^3 deviates %.3f%% from the source plate %.2f mm^3 (limit %.3f%%)",
		m.volume_mm3,
		rel * 100.0,
		plate.volume_mm3,
		TCI_TBREP_REL_TOL * 100.0,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. Sharp rectangular plate: reverse it into parametric `.hwcad` text, parse that text with the
//    real parser, evaluate the document and require a watertight body within 1% of the source.
// ---------------------------------------------------------------------------------------------

@(test)
test_tci_square_plate_reverse_to_hwcad_and_tbrep :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tci_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	spec := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 40.0,
		outer_h_mm       = 30.0,
		thickness_mm     = 6.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 9.0,
		hole_count       = 2,
		hole_r_mm        = 3.0,
		center_bore_r_mm = 0.0,
		start_angle_rad  = 0.0,
		segs             = 48,
	}

	plate, msg, built := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expectf(t, built, "sharp plate mesh: %s", msg)
	if !built {
		return
	}
	defer mesh.mesh_destroy(&plate)
	testing.expectf(t, plate.watertight, "the source sharp plate must be watertight")

	fr := recognize_mesh_features(&plate, allocator = alloc)
	defer feature_recognition_destroy(&fr)

	text, holes_emitted, reversed := reverse_features_to_hwcad(
		&plate,
		&fr,
		Reverse_HWCAD_Options{doc_name = "tci_square_plate", stock_pad_mm = 0, emit_params = true, max_holes = 8},
		alloc,
	)
	testing.expectf(t, reversed, "reverse_features_to_hwcad must accept a watertight 40x30x6 plate")
	if !reversed {
		return
	}
	defer delete(text, alloc)
	testing.expectf(t, holes_emitted == 2, "expected both 6 mm through-holes to be emitted, got %d", holes_emitted)

	doc: ir.Document
	parse_err := hwcad_text.parse(text, &doc)
	testing.expectf(t, parse_err.kind == .None, "emitted .hwcad text must parse, got %q", parse_err.message)
	if parse_err.kind != .None {
		return
	}
	defer ir.document_destroy(&doc)

	res, eval_err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)
	testing.expectf(t, eval_err.kind == .None, "emitted .hwcad document must evaluate, got %q", eval_err.message)
	if eval_err.kind != .None {
		return
	}
	testing.expectf(t, len(res.bodies) == 1, "the reversed plate must evaluate into exactly one body, got %d", len(res.bodies))
	if len(res.bodies) != 1 {
		return
	}
	for &b in res.bodies {
		testing.expectf(t, b.mesh_data.watertight, "evaluated body %q must be watertight", b.label)
	}

	merged := eval_result_merge_mesh(&res, alloc)
	defer mesh.mesh_destroy(&merged)

	testing.expect(t, merged.watertight, "the merged reversed plate must be watertight")
	testing.expectf(t, merged.volume_mm3 > 0, "the merged reversed plate must enclose a positive volume")

	rel := tci_rel_err(merged.volume_mm3, plate.volume_mm3)
	testing.expectf(
		t,
		rel < TCI_HWCAD_REL_TOL,
		"reversed volume %.2f mm^3 deviates %.3f%% from the source plate %.2f mm^3 (limit %.3f%%)",
		merged.volume_mm3,
		rel * 100.0,
		plate.volume_mm3,
		TCI_HWCAD_REL_TOL * 100.0,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. Oblique plane cut of a 30x20x15 box (9000 mm^3): both halves must export, parse and
//    re-tessellate without a single skipped face, and their volumes must add back up to the whole
//    box within 2%.
// ---------------------------------------------------------------------------------------------

@(test)
test_tci_tbrep_cut_plane_volume_conservation :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tci_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	const_box := [3]f64{30, 20, 15}
	want_vol := const_box[0] * const_box[1] * const_box[2]

	full, made := tbrep_make_box("tci_box", {0, 0, 0}, const_box, alloc)
	testing.expect(t, made, "tbrep_make_box must build the 30x20x15 box")
	if !made {
		return
	}
	defer tbrep_destroy(&full)

	cut_origin := [3]f64{15, 10, 7.5}
	cut_normal := [3]f64{1, 0.5, 0.25}

	pos, pos_ok := tbrep_cut_plane(&full, cut_origin, cut_normal, true, alloc)
	testing.expect(t, pos_ok, "tbrep_cut_plane must keep the positive half of the oblique cut")
	if !pos_ok {
		return
	}
	defer tbrep_destroy(&pos)

	neg, neg_ok := tbrep_cut_plane(&full, cut_origin, cut_normal, false, alloc)
	testing.expect(t, neg_ok, "tbrep_cut_plane must keep the negative half of the oblique cut")
	if !neg_ok {
		return
	}
	defer tbrep_destroy(&neg)

	m_pos, pos_stats, pos_tess := tci_roundtrip(t, &pos, TCI_GRID_RES, "tci_cut_pos", alloc)
	if !pos_tess {
		return
	}
	defer mesh.mesh_destroy(&m_pos)

	m_neg, neg_stats, neg_tess := tci_roundtrip(t, &neg, TCI_GRID_RES, "tci_cut_neg", alloc)
	if !neg_tess {
		return
	}
	defer mesh.mesh_destroy(&m_neg)

	testing.expectf(t, pos_stats.faces_skipped == 0, "tci_cut_pos: expected 0 skipped faces, got %v", pos_stats.faces_skipped)
	testing.expectf(t, neg_stats.faces_skipped == 0, "tci_cut_neg: expected 0 skipped faces, got %v", neg_stats.faces_skipped)
	testing.expectf(t, m_pos.volume_mm3 > 0, "tci_cut_pos: the positive half must enclose a positive volume")
	testing.expectf(t, m_neg.volume_mm3 > 0, "tci_cut_neg: the negative half must enclose a positive volume")

	conserved := m_pos.volume_mm3 + m_neg.volume_mm3
	rel := tci_rel_err(conserved, want_vol)
	testing.expectf(
		t,
		rel < TCI_CUT_REL_TOL,
		"cut halves %.2f + %.2f = %.2f mm^3 deviates %.3f%% from the uncut box %.2f mm^3 (limit %.3f%%)",
		m_pos.volume_mm3,
		m_neg.volume_mm3,
		conserved,
		rel * 100.0,
		want_vol,
		TCI_CUT_REL_TOL * 100.0,
	)
}
