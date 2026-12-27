package brep

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Unit tests for end-to-end ir.Document -> Tri_Mesh evaluation and merging.
// Wiring: Confirms zero leaks, caller Document immutability, exact combined volumes, and typed errors.

@(test)
test_evaluate_document_multi_primitive :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "assembly_test")
	defer ir.document_destroy(&doc)

	ir.document_add_feature(&doc, "base_plate", .Box, {40, 20, 5, 0, 0, 0})
	ir.document_add_feature(&doc, "pin", .Cylinder, {4, 15, 20, 10, 5, 0})

	res, err := evaluate_document(&doc)
	defer eval_result_destroy(&res)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect_value(t, len(res.bodies), 2)
	testing.expect_value(t, len(doc.features), 2) // caller doc untouched

	expected := 40.0 * 20.0 * 5.0 + math.PI * 16.0 * 15.0
	testing.expectf(t, math.abs(res.total_vol - expected) < expected * 0.01, "got %.2f expected %.2f", res.total_vol, expected)

	merged := eval_result_merge_mesh(&res)
	defer mesh.mesh_destroy(&merged)
	testing.expect_value(t, merged.tri_count, res.bodies[0].mesh_data.tri_count + res.bodies[1].mesh_data.tri_count)
}

@(test)
test_evaluate_document_csg_and_pattern_dag :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "csg_dag")
	defer ir.document_destroy(&doc)

	f_box := ir.document_add_feature(&doc, "block", .Box, {20, 20, 10, 0, 0, 0})
	f_cyl := ir.document_add_feature(&doc, "hole", .Cylinder, {4, 14, 10, 10, -2, 0})
	f_cut := ir.document_add_feature(&doc, "drilled", .Boolean_Subtract, {}, {f_box, f_cyl})
	_ = ir.document_add_feature(&doc, "row", .Linear_Pattern, {30, 0, 0, 2, 0, 0}, {f_cut})

	res, err := evaluate_document(&doc)
	defer eval_result_destroy(&res)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	// Operands consumed, only final `row` survives.
	testing.expect_value(t, len(res.bodies), 1)
	expected := 2.0 * (20.0 * 20.0 * 10.0 - math.PI * 16.0 * 10.0)
	testing.expectf(t, math.abs(res.total_vol - expected) < expected * 0.02, "got %.2f expected %.2f", res.total_vol, expected)
}
