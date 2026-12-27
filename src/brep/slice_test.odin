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

// Runtime zeroes keep NaN/Inf out of constant folding (`0.0/0.0` would not compile).
slice_test_nan :: proc() -> f64 {
	zero := f64(0)
	return zero / zero
}

slice_test_inf :: proc() -> f64 {
	zero := f64(0)
	return f64(1) / zero
}

slice_stack_expect_rejected :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, layer_height: f64, label: string) {
	stack := slice_stack_z(m, layer_height)
	if len(stack) == 0 {
		testing.expectf(t, stack == nil, "slice_stack_z must return nil for %s", label)
		return
	}
	count := len(stack)
	for &layer in stack {
		slice_result_destroy(&layer)
	}
	delete(stack)
	testing.expectf(t, false, "slice_stack_z must reject %s, got %d layers", label, count)
}

@(test)
test_slice_rejects_nonfinite_plane :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "nonfinite plane")
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 10, 10, 10)
	defer solid_destroy(&box)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	nan := slice_test_nan()
	inf := slice_test_inf()

	// A NaN origin would quantize into the grid as a silent garbage contour.
	sr, ok := slice_mesh_plane(&m, {nan, 0, 0}, {0, 0, 1})
	defer slice_result_destroy(&sr)
	testing.expect(t, !ok && len(sr.loops) == 0)

	// Non-finite normal components must not reach the basis construction.
	sr_n, ok_n := slice_mesh_plane(&m, {0, 0, 5}, {inf, 0, 1})
	defer slice_result_destroy(&sr_n)
	testing.expect(t, !ok_n && len(sr_n.loops) == 0)

	sr_nan_n, ok_nan_n := slice_mesh_plane(&m, {0, 0, 5}, {nan, 0, 1})
	defer slice_result_destroy(&sr_nan_n)
	testing.expect(t, !ok_nan_n && len(sr_nan_n.loops) == 0)

	// A non-finite tolerance is neither "reject everything" nor "accept all".
	sr_eps, ok_eps := slice_mesh_plane(&m, {0, 0, 5}, {0, 0, 1}, inf)
	defer slice_result_destroy(&sr_eps)
	testing.expect(t, !ok_eps && len(sr_eps.loops) == 0)

	sr_eps_nan, ok_eps_nan := slice_mesh_plane(&m, {0, 0, 5}, {0, 0, 1}, nan)
	defer slice_result_destroy(&sr_eps_nan)
	testing.expect(t, !ok_eps_nan && len(sr_eps_nan.loops) == 0)

	// A z of NaN would come back as a "successful" empty layer otherwise.
	sr_z, ok_z := slice_mesh_z(&m, nan)
	defer slice_result_destroy(&sr_z)
	testing.expect(t, !ok_z && len(sr_z.loops) == 0)
}

@(test)
test_slice_rejects_nonfinite_vertices :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "nonfinite vertex")
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 10, 10, 10)
	defer solid_destroy(&box)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	zero := f32(0)
	nan := zero / zero
	saved: [3]f32
	for k in 0 ..< 3 {
		id := m.idx[k]
		saved[k] = m.vz[id]
		m.vz[id] = nan
	}
	sr, ok := slice_mesh_z(&m, 5)
	testing.expect(t, !ok && len(sr.loops) == 0)
	slice_result_destroy(&sr)
	for k in 0 ..< 3 {
		m.vz[m.idx[k]] = saved[k]
	}

	// Restoring the coordinates must bring the exact same slice back.
	sr_ok, ok_ok := slice_mesh_z(&m, 5)
	defer slice_result_destroy(&sr_ok)
	testing.expect(t, ok_ok)
	slice_expect_contours(t, sr_ok, 1, 100, 1e-2)
}

@(test)
test_slice_stack_rejects_nonfinite_bounds :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "nonfinite bounds")
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 10, 10, 10)
	defer solid_destroy(&box)
	if !testing.expect(t, err.kind == .None) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	zero32 := f32(0)
	nan32 := zero32 / zero32
	inf32 := f32(1) / zero32
	saved_min, saved_max := m.bounds_min[2], m.bounds_max[2]
	defer {
		m.bounds_min[2] = saved_min
		m.bounds_max[2] = saved_max
	}

	for bad in ([?]f32{nan32, inf32, -inf32}) {
		m.bounds_min[2] = saved_min
		m.bounds_max[2] = bad
		slice_stack_expect_rejected(t, &m, 1, "a non-finite top bound")

		m.bounds_min[2] = bad
		m.bounds_max[2] = saved_max
		slice_stack_expect_rejected(t, &m, 1, "a non-finite bottom bound")

		// An inverted span must not become a positive layer count.
		m.bounds_min[2] = saved_max + 1
		m.bounds_max[2] = saved_min
		slice_stack_expect_rejected(t, &m, 1, "an inverted z span")
	}
	m.bounds_min[2] = saved_min
	m.bounds_max[2] = saved_max

	nan := slice_test_nan()
	inf := slice_test_inf()
	slice_stack_expect_rejected(t, &m, nan, "a NaN layer height")
	slice_stack_expect_rejected(t, &m, inf, "an infinite layer height")
	slice_stack_expect_rejected(t, &m, 0, "a zero layer height")
	slice_stack_expect_rejected(t, &m, -2, "a negative layer height")

	// The sane configuration still stacks normally after all rejections.
	stack := slice_stack_z(&m, 2)
	defer delete(stack)
	testing.expect_value(t, len(stack), 5)
	for &layer in stack {
		slice_result_destroy(&layer)
	}
}

// Transient welding buffers belong to the call's scratch arena: a layer may only
// charge the caller's allocator for its returned contours.
@(test)
test_slice_scratch_zero_leak :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "scratch leak")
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

	sr, ok := slice_mesh_z(&m, 5, allocator = a)
	testing.expect(t, ok)
	testing.expect_value(t, len(sr.loops), 1)
	// One loop array plus one loop, never the heads/ends/paths scratch.
	testing.expectf(
		t,
		len(tracker.allocation_map) == 1 + len(sr.loops),
		"expected only the returned contours on the caller allocator, got %d allocations",
		len(tracker.allocation_map),
	)
	slice_result_destroy(&sr)

	stack := slice_stack_z(&m, 2, a)
	testing.expect_value(t, len(stack), 5)
	for &layer in stack {
		slice_result_destroy(&layer)
	}
	delete(stack, a)
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
