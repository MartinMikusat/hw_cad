package brep

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

csg_test_box :: proc(t: ^testing.T, doc: ^ir.Document, label: string, width: f64 = 10) -> mesh.Tri_Mesh {
	box, err := make_box(doc, label, width, width, 10)
	defer solid_destroy(&box)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	return solid_tessellate(&box, 0.05)
}

@(test)
test_csg_coplanar_boxes :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "overlap")
	defer ir.document_destroy(&doc)
	a := csg_test_box(t, &doc, "left")
	defer mesh.mesh_destroy(&a)
	b := csg_test_box(t, &doc, "right")
	defer mesh.mesh_destroy(&b)
	csg_translate_mesh(&b, {5, 0, 0})

	cases := [3]struct {
		op:     CSG_Op,
		volume: f64,
	}{
		{.Union, 1500},
		{.Subtract, 500},
		{.Intersect, 500},
	}
	for item in cases {
		result, err := csg_boolean_mesh(&a, &b, item.op)
		defer mesh.mesh_destroy(&result)
		testing.expect_value(t, err.kind, ir.Error_Kind.None)
		testing.expect(t, result.watertight)
		testing.expect(t, math.abs(result.volume_mm3 - item.volume) < 1.0)
		// Check edge pairing at a finer resolution than the default millimetre grid.
		testing.expect(t, mesh.mesh_check_watertight(&result, 1e7))
	}
}

@(test)
test_csg_through_hole :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "through hole")
	defer ir.document_destroy(&doc)
	stock := csg_test_box(t, &doc, "stock", 20)
	defer mesh.mesh_destroy(&stock)
	cylinder, cylinder_err := make_cylinder(&doc, "drill", 4, 12, {10, 10, -1})
	defer solid_destroy(&cylinder)
	testing.expect_value(t, cylinder_err.kind, ir.Error_Kind.None)
	tool := solid_tessellate(&cylinder, 0.02)
	defer mesh.mesh_destroy(&tool)
	result, err := csg_boolean_mesh(&stock, &tool, .Subtract)
	defer mesh.mesh_destroy(&result)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	expected := 4000.0 - math.PI * 16.0 * 10.0
	testing.expect(t, result.watertight)
	testing.expect(t, result.volume_mm3 > 0)
	testing.expect(t, math.abs(result.volume_mm3 - expected) < expected * 0.015)
}

@(test)
test_csg_disjoint_boxes :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "disjoint")
	defer ir.document_destroy(&doc)
	a := csg_test_box(t, &doc, "left")
	defer mesh.mesh_destroy(&a)
	b := csg_test_box(t, &doc, "right")
	defer mesh.mesh_destroy(&b)
	csg_translate_mesh(&b, {25, 0, 0})
	both, union_err := csg_boolean_mesh(&a, &b, .Union)
	defer mesh.mesh_destroy(&both)
	testing.expect_value(t, union_err.kind, ir.Error_Kind.None)
	testing.expect(t, both.watertight)
	testing.expect(t, math.abs(both.volume_mm3 - 2000.0) < 1.0)
	empty, err := csg_boolean_mesh(&a, &b, .Intersect)
	defer mesh.mesh_destroy(&empty)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect_value(t, empty.tri_count, 0)
}

@(test)
test_csg_body_provenance :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "history")
	defer ir.document_destroy(&doc)
	a := csg_test_box(t, &doc, "left")
	defer mesh.mesh_destroy(&a)
	b := csg_test_box(t, &doc, "right")
	defer mesh.mesh_destroy(&b)
	csg_translate_mesh(&b, {5, 0, 0})
	before := len(doc.provenance)
	empty: mesh.Tri_Mesh
	failed, _, invalid := csg_boolean_with_provenance(&doc, "invalid", &empty, &b, .Union)
	defer mesh.mesh_destroy(&failed)
	testing.expect_value(t, invalid.kind, ir.Error_Kind.Topology_Invalid)
	testing.expect_value(t, len(doc.features), 2)
	testing.expect_value(t, len(doc.provenance), before)

	deps := []ir.Feature_Id{doc.features[0].id, doc.features[1].id}
	result, fid, err := csg_boolean_with_provenance(&doc, "join", &a, &b, .Union, deps)
	defer mesh.mesh_destroy(&result)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect_value(t, len(doc.features), 3)
	testing.expect_value(t, len(doc.provenance), before + 1)
	if len(doc.features) != 3 || len(doc.provenance) != before + 1 {
		return
	}
	feature := doc.features[2]
	entry := doc.provenance[before]
	testing.expect_value(t, feature.id, fid)
	testing.expect_value(t, feature.kind, ir.Feature_Kind.Boolean_Union)
	testing.expect_value(t, entry.feature_id, fid)
	testing.expect_value(t, entry.kind, ir.Entity_Kind.Body)
	testing.expect_value(t, entry.op, ir.Prov_Op.Created)
	testing.expect_value(t, entry.out_id, ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0))
	testing.expect_value(t, feature.deps.count, u32(2))
	testing.expect_value(t, entry.in_ids.count, u32(2))
	if feature.deps.count == 2 && entry.in_ids.count == 2 {
		for dep, i in deps {
			testing.expect_value(t, doc.feature_deps[int(feature.deps.offset) + i], dep)
			input := doc.prov_in_ids[int(entry.in_ids.offset) + i]
			testing.expect_value(t, input, ir.derive_entity_id(dep, ir.ROLE_BODY, 0, 0))
		}
	}
}
