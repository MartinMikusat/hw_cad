package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Check winding, instance placement, gear dimensions and allocation ownership.
// Wiring: Exercise pattern features with tessellated solids and document provenance.

pattern_check_allocations :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

@(test)
test_pattern_offset_axis :: proc(t: ^testing.T) {
	xf, ok := mat4_rotation_axis_angle({1, 2, 3}, {2, 2, 2}, 2.0 * math.PI / 3.0)
	testing.expect(t, ok)
	testing.expect(t, math.abs(mat4_det3(xf) - 1) < 1e-12)
	p := mat4_apply_pt(xf, {2, 2, 3})
	testing.expect(t, math.abs(p[0] - 1) < 1e-5 && math.abs(p[1] - 3) < 1e-5 && math.abs(p[2] - 3) < 1e-5)
	reflection, valid := mat4_mirror_plane({2, 0, 0}, {3, 0, 0})
	testing.expect(t, valid)
	testing.expect_value(t, mat4_det3(reflection), f64(-1))
	testing.expect_value(t, mat4_apply_pt(reflection, {5, 1, 2})[0], f32(-1))
}

@(test)
test_pattern_mirror_and_linear_boxes :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer pattern_check_allocations(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	doc: ir.Document
	ir.document_init(&doc, "boxes", allocator = alloc)
	defer ir.document_destroy(&doc)
	box, box_err := make_box(&doc, "seed", 4, 5, 6, {3, 0, 0}, alloc)
	defer solid_destroy(&box)
	testing.expect_value(t, box_err.kind, ir.Error_Kind.None)
	src := solid_tessellate(&box, allocator = alloc)
	defer mesh.mesh_destroy(&src)

	mirrored, mid, mirror_err := mirror_mesh(&doc, "opposite", &src, {}, {1, 0, 0}, false, alloc)
	defer mesh.mesh_destroy(&mirrored)
	testing.expect_value(t, mirror_err.kind, ir.Error_Kind.None)
	testing.expect(t, mirrored.watertight && mirrored.volume_mm3 > 0)
	testing.expect_value(t, mirrored.volume_mm3, src.volume_mm3)
	testing.expect_value(t, mirrored.bounds_min[0], -src.bounds_max[0])
	testing.expect_value(t, mirrored.bounds_max[0], -src.bounds_min[0])
	if mirror_err.kind != .None {
		return
	}
	testing.expect_value(t, doc.features[1].kind, ir.Feature_Kind.Mirror)
	testing.expect_value(t, doc.features[1].id, mid)

	pair, _, pair_err := mirror_mesh(&doc, "pair", &src, {}, {1, 0, 0}, allocator = alloc)
	defer mesh.mesh_destroy(&pair)
	testing.expect_value(t, pair_err.kind, ir.Error_Kind.None)
	testing.expect(t, pair.watertight && pair.volume_mm3 == 2 * src.volume_mm3)

	before := len(doc.provenance)
	row, fid, err := linear_pattern_mesh(&doc, "row", &src, {20, 0, 0}, 4, alloc)
	defer mesh.mesh_destroy(&row)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, row.watertight)
	testing.expect_value(t, row.volume_mm3, 4 * src.volume_mm3)
	testing.expect_value(t, row.bounds_min[0], f32(3))
	testing.expect_value(t, row.bounds_max[0], f32(67))
	testing.expect_value(t, doc.features[len(doc.features) - 1].kind, ir.Feature_Kind.Linear_Pattern)
	testing.expect_value(t, len(doc.provenance) - before, 4)
	for entry, i in doc.provenance[before:] {
		testing.expect_value(t, entry.feature_id, fid)
		testing.expect_value(t, entry.out_id, ir.derive_entity_id(fid, ir.ROLE_BODY, 0, u32(i)))
	}
}

@(test)
test_pattern_cylinder_ring :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "ring")
	defer ir.document_destroy(&doc)
	cylinder, cyl_err := make_cylinder(&doc, "pin", 2, 5)
	defer solid_destroy(&cylinder)
	testing.expect_value(t, cyl_err.kind, ir.Error_Kind.None)
	base := solid_tessellate(&cylinder, 0.02)
	defer mesh.mesh_destroy(&base)
	src := transform_mesh(&base, mat4_translation(20, 0, 0))
	defer mesh.mesh_destroy(&src)
	ring, _, err := circular_pattern_mesh(&doc, "full", &src, {}, {0, 0, 2}, 6)
	defer mesh.mesh_destroy(&ring)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, ring.watertight)
	testing.expect(t, math.abs(ring.volume_mm3 - 6 * src.volume_mm3) < 1e-5 * src.volume_mm3)
	for k in 0 ..< 2 {
		testing.expect(t, math.abs(ring.bounds_min[k] + ring.bounds_max[k]) < 1e-5)
	}
	if err.kind == .None {
		testing.expect_value(t, doc.features[1].kind, ir.Feature_Kind.Circular_Pattern)
	}
	arc, _, arc_err := circular_pattern_mesh(&doc, "quarter", &src, {}, {0, 0, 1}, 3, 90)
	defer mesh.mesh_destroy(&arc)
	testing.expect_value(t, arc_err.kind, ir.Error_Kind.None)
	testing.expect(t, arc.watertight)
	testing.expect(t, math.abs(arc.bounds_max[1] - src.bounds_max[0]) < 1e-5)
}

@(test)
test_pattern_involute_gear :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer pattern_check_allocations(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	doc: ir.Document
	ir.document_init(&doc, "gears", allocator = alloc)
	defer ir.document_destroy(&doc)
	gear, _, err := make_involute_spur_gear_mesh(&doc, "bored", 20, 2, 8, bore_radius_mm = 5, allocator = alloc)
	defer mesh.mesh_destroy(&gear)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, gear.watertight && gear.volume_mm3 > 0)
	testing.expect(t, gear.volume_mm3 > math.PI * 17.5 * 17.5 * 8)
	testing.expect(t, gear.volume_mm3 < math.PI * (22 * 22 - 5 * 5) * 8)
	testing.expect_value(t, gear.bounds_min[2], f32(0))
	testing.expect_value(t, gear.bounds_max[2], f32(8))

	solid, _, solid_err := make_involute_spur_gear_mesh(&doc, "solid", 20, 2, 8, allocator = alloc)
	defer mesh.mesh_destroy(&solid)
	testing.expect_value(t, solid_err.kind, ir.Error_Kind.None)
	testing.expect(t, solid.watertight)
	bore_volume := math.PI * 5.0 * 5.0 * 8.0
	testing.expect(t, math.abs(solid.volume_mm3 - gear.volume_mm3 - bore_volume) < 0.002 * bore_volume)
}

@(test)
test_pattern_invalid_inputs_preserve_document :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer pattern_check_allocations(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	doc: ir.Document
	ir.document_init(&doc, "invalid", allocator = alloc)
	defer ir.document_destroy(&doc)
	box, box_err := make_box(&doc, "seed", 1, 2, 3, allocator = alloc)
	defer solid_destroy(&box)
	testing.expect_value(t, box_err.kind, ir.Error_Kind.None)
	src := solid_tessellate(&box, allocator = alloc)
	defer mesh.mesh_destroy(&src)
	features, records := len(doc.features), len(doc.provenance)
	empty: mesh.Tri_Mesh
	_, _, a := linear_pattern_mesh(&doc, "count", &src, {1, 0, 0}, 0, alloc)
	_, _, b := linear_pattern_mesh(&doc, "empty", &empty, {1, 0, 0}, 2, alloc)
	_, _, c := circular_pattern_mesh(&doc, "axis", &src, {}, {}, 3, allocator = alloc)
	_, _, d := circular_pattern_mesh(&doc, "copies", &src, {}, {0, 0, 1}, -1, allocator = alloc)
	_, _, e := mirror_mesh(&doc, "normal", &src, {}, {}, allocator = alloc)
	_, _, f := make_involute_spur_gear_mesh(&doc, "bore", 20, 2, 8, bore_radius_mm = 17.3, allocator = alloc)
	_, _, g := make_involute_spur_gear_mesh(&doc, "module", 20, 0, 8, allocator = alloc)
	_, _, h := make_involute_spur_gear_mesh(&doc, "segments", 20, 2, 8, flank_segs = 0, allocator = alloc)
	for failure in ([8]ir.Eval_Error{a, b, c, d, e, f, g, h}) {
		testing.expect_value(t, failure.kind, ir.Error_Kind.Param_Out_Of_Range)
	}
	testing.expect_value(t, len(doc.features), features)
	testing.expect_value(t, len(doc.provenance), records)
	testing.expect_value(t, len(doc.feature_deps), 0)
	testing.expect_value(t, len(doc.prov_in_ids), 0)
}
