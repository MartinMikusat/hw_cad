package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:ir"
import "hwcad:mesh"

slice_expect_contours :: proc(t: ^testing.T, sr: Slice_Result, count: int, area, tolerance: f64) {
	testing.expect_value(t, len(sr.loops), count)
	testing.expect(t, abs(sr.area_mm2 - area) < tolerance)
	positive := 0
	net: f64
	for loop in sr.loops {
		if !testing.expect(t, len(loop) >= 4) {
			continue
		}
		testing.expect(t, loop[0] == loop[len(loop) - 1])
		twice: f64
		for i in 1 ..< len(loop) {
			a, b := loop[i - 1], loop[i]
			twice += a[0]*b[1] - a[1]*b[0]
		}
		testing.expect(t, twice != 0)
		if twice > 0 {
			positive += 1
		}
		net += twice * 0.5
	}
	testing.expect_value(t, positive, 1)
	testing.expect(t, abs(net - sr.area_mm2) < 1e-8)
}

@(test)
test_slice_box_and_stack :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "box slices")
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 40, 20, 10)
	defer solid_destroy(&box)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	a := mem.tracking_allocator(&tracker)
	{
		sr, ok := slice_mesh_z(&m, 5, allocator = a)
		defer slice_result_destroy(&sr)
		testing.expect(t, ok)
		slice_expect_contours(t, sr, 1, 800, 1e-2)

		outside, hit := slice_mesh_z(&m, 50, allocator = a)
		defer slice_result_destroy(&outside)
		testing.expect(t, !hit && len(outside.loops) == 0)

		stack := slice_stack_z(&m, 2, a)
		defer delete(stack, a)
		testing.expect_value(t, len(stack), 5)
		for &layer, i in stack {
			testing.expect_value(t, layer.z_mm, f64(2*i + 1))
			slice_expect_contours(t, layer, 1, 800, 1e-2)
			slice_result_destroy(&layer)
		}
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_slice_extruded_plate :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "plate slice")
	defer ir.document_destroy(&doc)
	profile := [][][2]f64{
		{{0, 0}, {40, 0}, {40, 20}, {0, 20}},
		{{10, 5}, {30, 5}, {30, 15}, {10, 15}},
	}
	m, _, err := extrude_profile_mesh(&doc, "plate", profile, 12)
	defer mesh.mesh_destroy(&m)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	sr, ok := slice_mesh_z(&m, 6)
	defer slice_result_destroy(&sr)
	testing.expect(t, ok)
	slice_expect_contours(t, sr, 2, 600, 1e-2)
}

@(test)
test_slice_cube_diagonal :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "diagonal slice")
	defer ir.document_destroy(&doc)
	cube, err := make_box(&doc, "cube", 10, 10, 10)
	defer solid_destroy(&cube)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	m := solid_tessellate(&cube, 0.05)
	defer mesh.mesh_destroy(&m)
	// The plane contains two opposite edges and four exact vertex hits.
	sr, ok := slice_mesh_plane(&m, {5, 5, 5}, {1, 0, 1})
	defer slice_result_destroy(&sr)
	testing.expect(t, ok)
	slice_expect_contours(t, sr, 1, 100 * math.sqrt(f64(2)), 1)
}
