package mesh

import "core:mem"
import "core:testing"

// Recomputing derived arrays twice under a tracking allocator must leak 0 bytes,
// clear stale watertight state, and handle a zero-initialized allocator safely.
@(test)
test_wave37_compute_derived_no_leak_and_clears_watertight :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	tris := [1][3][3]f32{{{0, 0, 0}, {10, 0, 0}, {0, 10, 0}}}
	m := mesh_from_triangles(tris[:], alloc, false)
	defer mesh_destroy(&m)
	m.watertight = true
	mesh_compute_derived(&m)
	testing.expect(t, !m.watertight, "mesh_compute_derived must clear stale watertight flag")

	// Zero-value allocator must fall back to context.allocator instead of panicking.
	m2 := Tri_Mesh{
		vx  = []f32{0, 1, 0},
		vy  = []f32{0, 0, 1},
		vz  = []f32{0, 0, 0},
		idx = []u32{0, 1, 2},
	}
	mesh_compute_derived(&m2)
	delete(m2.nx, m2.allocator)
	delete(m2.ny, m2.allocator)
	delete(m2.nz, m2.allocator)
	delete(m2.cx, m2.allocator)
	delete(m2.cy, m2.allocator)
	delete(m2.cz, m2.allocator)
	delete(m2.tri_area, m2.allocator)
	testing.expect_value(t, m2.tri_count, 1)
}
