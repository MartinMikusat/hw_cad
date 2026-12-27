package brep

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Flat 1 mm 45-degree chamfer (including its midpoint vertex) must NOT be misreported as a 1.707 mm circular fillet.
@(test)
test_wave32_reverse_corners_rejects_1mm_chamfer :: proc(t: ^testing.T) {
	// Build a chamfered 40x40x5 prism directly so collinear midpoint vertices are
	// preserved (hw_polygon would collapse them inside extrude_profile_mesh).
	w, h, z, c := f32(40.0), f32(40.0), f32(5.0), f32(1.0)
	ring := [12][2]f32{
		{c, 0}, {w - c, 0},
		{w - c*0.5, c*0.5}, {w, c},
		{w, h - c}, {w - c*0.5, h - c*0.5},
		{w - c, h}, {c, h},
		{c*0.5, h - c*0.5}, {0, h - c},
		{0, c}, {c*0.5, c*0.5},
	}
	tris := make([dynamic][3][3]f32, 0, 48)
	defer delete(tris)
	cx, cy := w * 0.5, h * 0.5
	for i in 0 ..< len(ring) {
		j := (i + 1) % len(ring)
		a, b := ring[i], ring[j]
		append(&tris, [3][3]f32{{a[0], a[1], 0}, {b[0], b[1], 0}, {b[0], b[1], z}})
		append(&tris, [3][3]f32{{a[0], a[1], 0}, {b[0], b[1], z}, {a[0], a[1], z}})
		append(&tris, [3][3]f32{{cx, cy, z}, {a[0], a[1], z}, {b[0], b[1], z}})
		append(&tris, [3][3]f32{{cx, cy, 0}, {b[0], b[1], 0}, {a[0], a[1], 0}})
	}
	m := mesh.mesh_from_triangles(tris[:])
	defer mesh.mesh_destroy(&m)
	res := detect_vertical_corner_radius(&m)
	testing.expect(t, !res.detected, "flat 1mm chamfer must not detect as circular fillet")
}

// Rounded plate with a concentric corner bolt hole must still detect its true fillet radius.
@(test)
test_wave32_reverse_corners_keeps_concentric_hole :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "wave32 concentric hole")
	defer ir.document_destroy(&doc)

	w, h, r := 40.0, 40.0, 6.0
	outer := reverse_build_rounded_plate_profile(w, h, r, 16)
	defer delete(outer)
	hole := make([][2]f64, 16)
	defer delete(hole)
	for i in 0 ..< 16 {
		ang := -2.0 * math.PI * f64(i) / 16.0
		hole[i] = {r + 1.6*math.cos(ang), r + 1.6*math.sin(ang)}
	}
	profile := [][][2]f64{outer, hole}
	m, _, err := extrude_profile_mesh(&doc, "concentric_plate", profile, 5)
	defer mesh.mesh_destroy(&m)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	res := detect_vertical_corner_radius(&m)
	testing.expect(t, res.detected, "concentric corner bolt hole must not suppress fillet detection")
	testing.expect(t, math.abs(res.radius_mm - r) < 0.15)
}

// eval_doc .Extrude keeps exact [lo_x..lo_x+w] x [lo_y..lo_y+d] bounds and .Transform preserves indexed vertex count.
@(test)
test_wave32_eval_doc_extrude_bbox_and_transform_indexed :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "wave32 eval")
	defer ir.document_destroy(&doc)

	fid := ir.document_add_feature(&doc, "plate", .Extrude, params = {10, 6, 3, 1, 100, -20})
	_ = ir.document_add_feature(&doc, "moved", .Transform, deps = {fid}, params = {5, 10, 2, 0, 0, 0})

	res, err := evaluate_document(&doc)
	defer eval_result_destroy(&res)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	testing.expect_value(t, len(res.bodies), 1)
	m := &res.bodies[0].mesh_data
	testing.expect(t, math.abs(f64(m.bounds_min[0]) - 105.0) < 0.05)
	testing.expect(t, math.abs(f64(m.bounds_max[0]) - 115.0) < 0.05)
	testing.expect(t, math.abs(f64(m.bounds_min[1]) - (-10.0)) < 0.05)
	testing.expect(t, math.abs(f64(m.bounds_max[1]) - (-4.0)) < 0.05)
	testing.expect(t, math.abs(f64(m.bounds_min[2]) - 2.0) < 0.05)
	testing.expect(t, math.abs(f64(m.bounds_max[2]) - 5.0) < 0.05)
	// Indexed transform preserves exact source bounds shifted by (5, 10, 2) and exact vertex count.
	doc2: ir.Document
	ir.document_init(&doc2, "wave32 indexed")
	defer ir.document_destroy(&doc2)
	box_id := ir.document_add_feature(&doc2, "box", .Box, params = {10, 6, 3, 0, 0, 0})
	res_src, err_src := evaluate_document(&doc2)
	defer eval_result_destroy(&res_src)
	if !testing.expect(t, err_src.kind == .None) {
		return
	}
	src_vcount := len(res_src.bodies[0].mesh_data.vx)
	_ = ir.document_add_feature(&doc2, "box_moved", .Transform, deps = {box_id}, params = {5, 10, 2, 0, 0, 0})
	res2, err2 := evaluate_document(&doc2)
	defer eval_result_destroy(&res2)
	if !testing.expect(t, err2.kind == .None) {
		return
	}
	testing.expect_value(t, len(res2.bodies), 1)
	testing.expect_value(t, len(res2.bodies[0].mesh_data.vx), src_vcount)
	bm := &res2.bodies[0].mesh_data
	testing.expect(t, math.abs(f64(bm.bounds_min[0]) - 5.0) < 0.01)
	testing.expect(t, math.abs(f64(bm.bounds_max[0]) - 15.0) < 0.01)
	testing.expect(t, math.abs(f64(bm.bounds_min[1]) - 10.0) < 0.01)
	testing.expect(t, math.abs(f64(bm.bounds_max[1]) - 16.0) < 0.01)
	testing.expect(t, math.abs(f64(bm.bounds_min[2]) - 2.0) < 0.01)
	testing.expect(t, math.abs(f64(bm.bounds_max[2]) - 5.0) < 0.01)
}
