package brep

import "core:math"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

// Regression tests for Wave 38 accuracy and performance fixes:
//   - reverse_hwcad.odin: stock_pad_mm > 0 preserves through-hole classification against
//     unpadded mesh faces, emits # notes for skipped Cylinder_Boss features, and rejects
//     hole radii that exceed PRIMITIVE_MAX_COORD_MM.
//   - bvh_bool_split.odin: rejects non-finite mesh bounds/extents without hanging or panicking.
//   - trimmed_brep_export.odin: FILE_NAME originating_system matches the TBRep exporter.

@(private = "file")
w38_box_mesh :: proc(lo, hi: [3]f32) -> mesh.Tri_Mesh {
	p := [8][3]f32{
		{lo[0], lo[1], lo[2]}, {hi[0], lo[1], lo[2]}, {hi[0], hi[1], lo[2]}, {lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]}, {hi[0], lo[1], hi[2]}, {hi[0], hi[1], hi[2]}, {lo[0], hi[1], hi[2]},
	}
	tris := [12][3][3]f32{
		{p[0], p[2], p[1]}, {p[0], p[3], p[2]},
		{p[4], p[5], p[6]}, {p[4], p[6], p[7]},
		{p[0], p[1], p[5]}, {p[0], p[5], p[4]},
		{p[2], p[3], p[7]}, {p[2], p[7], p[6]},
		{p[0], p[4], p[7]}, {p[0], p[7], p[3]},
		{p[1], p[2], p[6]}, {p[1], p[6], p[5]},
	}
	return mesh.mesh_from_triangles(tris[:], context.allocator, true)
}

@(test)
test_wave38_reverse_hwcad_pad_preserves_through_hole :: proc(t: ^testing.T) {
	// 20x20x10 mm box from z=0..10 with a recognized through-hole of depth 10 at z=5.
	box := w38_box_mesh({0, 0, 0}, {20, 20, 10})
	defer mesh.mesh_destroy(&box)

	feats := []Rec_Feature{
		Rec_Feature{
			kind     = .Cylinder_Hole,
			centroid = {10, 10, 5},
			normal   = {0, 0, 1},
			radius   = 3.0,
			depth    = 10.0,
		},
		Rec_Feature{
			kind     = .Cylinder_Boss,
			centroid = {5, 5, 12},
			normal   = {0, 0, 1},
			radius   = 2.0,
			depth    = 4.0,
		},
	}
	fr := Feature_Recognition{features = feats}

	// With stock_pad_mm = 2.0, padded stock spans z=-2..12. Before Wave 38, the reach test
	// compared z0=0/z1=10 against -2..12 and misclassified the through-hole as a blind cavity.
	txt, holes, ok := reverse_features_to_hwcad(&box, &fr, Reverse_HWCAD_Options{
		doc_name     = "w38_pad",
		stock_pad_mm = 2.0,
	})
	testing.expect(t, ok, "reverse_features_to_hwcad must succeed with stock_pad_mm=2")
	testing.expect_value(t, holes, 1)
	defer delete(txt)

	testing.expect(
		t,
		!strings.contains(txt, "blind pocket"),
		"through-hole must stay a through-cut even when stock_pad_mm > 0",
	)
	testing.expect(
		t,
		strings.contains(txt, "skipped 1 Cylinder_Boss"),
		"skipped Cylinder_Boss must emit a diagnostic comment note",
	)
}

@(test)
test_wave38_reverse_hwcad_hole_envelope_checks_radius :: proc(t: ^testing.T) {
	box := w38_box_mesh({0, 0, 0}, {20, 20, 10})
	defer mesh.mesh_destroy(&box)

	// Center is inside PRIMITIVE_MAX_COORD_MM, but cx + radius exceeds it.
	feats := []Rec_Feature{
		Rec_Feature{
			kind     = .Cylinder_Hole,
			centroid = {PRIMITIVE_MAX_COORD_MM - 1.0, 10, 5},
			normal   = {0, 0, 1},
			radius   = 5.0,
			depth    = 10.0,
		},
	}
	fr := Feature_Recognition{features = feats}
	txt, _, ok := reverse_features_to_hwcad(&box, &fr)
	if ok {
		delete(txt)
	}
	testing.expect(t, !ok, "hole whose cx+radius exceeds PRIMITIVE_MAX_COORD_MM must be rejected")
}

@(test)
test_wave38_bvh_csg_rejects_nan_bounds :: proc(t: ^testing.T) {
	a := w38_box_mesh({0, 0, 0}, {10, 10, 10})
	b := w38_box_mesh({0, 0, 0}, {10, 10, 10})
	defer mesh.mesh_destroy(&a)
	defer mesh.mesh_destroy(&b)

	a.bounds_max[0] = f32(math.nan_f64())
	out, ok := bvh_csg_boolean(&a, &b, .Union)
	if ok {
		mesh.mesh_destroy(&out)
	}
	testing.expect(t, !ok, "bvh_csg_boolean must reject meshes with NaN bounds")
}

@(test)
test_wave38_trimmed_brep_export_originating_system :: proc(t: ^testing.T) {
	solid, ok_s := tbrep_make_box("w38_label", {0, 0, 0}, {10, 10, 10})
	testing.expect(t, ok_s, "tbrep_make_box must succeed")
	defer tbrep_destroy(&solid)

	step, ok_e := export_tbrep_solid_step(&solid)
	testing.expect(t, ok_e, "export_tbrep_solid_step must succeed")
	defer delete(step)

	testing.expect(
		t,
		strings.contains(step, "'hw_cad_trimmed_brep_export'"),
		"TBRep STEP FILE_NAME must identify hw_cad_trimmed_brep_export",
	)
	testing.expect(
		t,
		!strings.contains(step, "'hw_cad_step_ab_export'"),
		"TBRep STEP FILE_NAME must not carry the step_ab copy-paste label",
	)
}
