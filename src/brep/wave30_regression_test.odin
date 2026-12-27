package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:ir"
import "hwcad:mesh"

// Verify Wave 30 slice_stack_z fast path matches slice_mesh_z per layer with zero leaks.
@(test)
test_wave30_slice_stack_z_parity_and_no_leaks :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "wave30 slice parity")
	defer ir.document_destroy(&doc)
	profile := [][][2]f64{
		{{0, 0}, {30, 0}, {30, 20}, {0, 20}},
		{{8, 5}, {22, 5}, {22, 15}, {8, 15}},
	}
	m, _, err := extrude_profile_mesh(&doc, "plate", profile, 10)
	defer mesh.mesh_destroy(&m)
	if !testing.expect(t, err.kind == .None) {
		return
	}

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	stack := slice_stack_z(&m, 2, alloc)
	defer delete(stack, alloc)
	testing.expect_value(t, len(stack), 5)
	for &layer, k in stack {
		defer slice_result_destroy(&layer)
		z := f64(2*k + 1)
		single, ok := slice_mesh_z(&m, z, allocator = alloc)
		defer slice_result_destroy(&single)
		testing.expect(t, ok)
		testing.expect_value(t, len(layer.loops), len(single.loops))
		testing.expect(t, math.abs(layer.area_mm2 - single.area_mm2) < 1e-9)
		testing.expect(t, math.abs(layer.area_mm2 - 460.0) < 1e-2)
	}
}

// Corrupt vertex in slice_stack_z must return empty layers at original heights (no crash/leak).
@(test)
test_wave30_slice_stack_z_corrupt_mesh :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "wave30 corrupt")
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 10, 10, 10)
	defer solid_destroy(&box)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	saved := m.idx[0]
	m.idx[0] = u32(len(m.vx) + 10)
	stack := slice_stack_z(&m, 5)
	defer {
		for &layer in stack {
			slice_result_destroy(&layer)
		}
		delete(stack)
	}
	testing.expect_value(t, len(stack), 2)
	testing.expect_value(t, len(stack[0].loops), 0)
	testing.expect_value(t, len(stack[1].loops), 0)
	m.idx[0] = saved
}
