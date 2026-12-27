package mesh

import "core:mem"
import "core:testing"

@(test)
test_voxel_solid_box :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	{
		m := make_box_mesh(20, 10, 10, alloc)
		defer mesh_destroy(&m)
		b := bvh_build(&m, alloc)
		defer bvh_destroy(&b)
		vg, ok := voxelize_solid_bvh(&m, &b, 2, allocator = alloc)
		defer voxel_grid_destroy(&vg)
		testing.expect(t, ok)
		testing.expect_value(t, vg.nx, 10)
		testing.expect_value(t, vg.ny, 5)
		testing.expect_value(t, vg.nz, 5)
		testing.expect_value(t, vg.solid_count, 250)
		p := f64(vg.pitch_mm)
		testing.expect_value(t, f64(vg.solid_count) * p * p * p, 2000.0)
		testing.expect_value(t, voxel_mark_fdm_supports(&vg), 0.0)
		testing.expect_value(t, vg.support_count, 0)
		out := voxel_to_mesh(&vg, allocator = alloc)
		defer mesh_destroy(&out)
		testing.expect(t, out.watertight)
		testing.expect_value(t, out.tri_count, 500)
		testing.expect_value(t, out.volume_mm3, 2000.0)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_voxel_elevated_bridge :: proc(t: ^testing.T) {
	m := make_box_mesh(20, 10, 4)
	defer mesh_destroy(&m)
	for i in 0 ..< len(m.vz) {
		m.vz[i] += 10
	}
	for i in 0 ..< m.tri_count {
		m.cz[i] += 10
	}
	m.bounds_min[2] += 10
	m.bounds_max[2] += 10
	b := bvh_build(&m)
	defer bvh_destroy(&b)
	vg, ok := voxelize_solid_bvh(&m, &b, 2)
	defer voxel_grid_destroy(&vg)
	testing.expect(t, ok)
	testing.expect_value(t, vg.origin_mm[2], 0.0)
	testing.expect_value(t, vg.nz, 7)
	testing.expect_value(t, vg.solid_count, 100)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 4), 0)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 5), 1)
	testing.expect_value(t, voxel_mark_fdm_supports(&vg), 2000.0)
	testing.expect_value(t, voxel_mark_fdm_supports(&vg), 2000.0)
	testing.expect_value(t, vg.support_count, 250)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 0), 2)
	testing.expect_value(t, voxel_get(&vg, 0, 0, -1), 0)
	part := voxel_to_mesh(&vg)
	defer mesh_destroy(&part)
	testing.expect(t, part.watertight)
	testing.expect_value(t, part.volume_mm3, 800.0)
	combined := voxel_to_mesh(&vg, true)
	defer mesh_destroy(&combined)
	testing.expect(t, combined.watertight)
	testing.expect_value(t, combined.volume_mm3, 2800.0)
}

@(test)
test_voxel_pitch_cap_and_shared_diagonal :: proc(t: ^testing.T) {
	// Centers on the diagonal of each horizontal face must cross it only once.
	m := make_box_mesh(10, 10, 10)
	defer mesh_destroy(&m)
	b := bvh_build(&m)
	defer bvh_destroy(&b)
	vg, ok := voxelize_solid_bvh(&m, &b, 0.01, 5)
	defer voxel_grid_destroy(&vg)
	testing.expect(t, ok)
	testing.expect_value(t, vg.pitch_mm, 2.0)
	testing.expect_value(t, len(vg.solid), 125)
	testing.expect_value(t, vg.solid_count, 125)
}

@(test)
test_voxel_empty_mesh :: proc(t: ^testing.T) {
	m: Tri_Mesh
	b: BVH
	vg, ok := voxelize_solid_bvh(&m, &b, 2)
	defer voxel_grid_destroy(&vg)
	testing.expect(t, !ok)
	testing.expect_value(t, len(vg.solid), 0)
}
