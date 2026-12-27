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
test_voxel_open_mesh_odd_columns :: proc(t: ^testing.T) {
	// A box with its +Z face removed: every column then sees one unpaired crossing.
	s := f32(10)
	p000 := [3]f32{0, 0, 0}
	p100 := [3]f32{s, 0, 0}
	p110 := [3]f32{s, s, 0}
	p010 := [3]f32{0, s, 0}
	p001 := [3]f32{0, 0, s}
	p101 := [3]f32{s, 0, s}
	p111 := [3]f32{s, s, s}
	p011 := [3]f32{0, s, s}
	tris := [10][3][3]f32{
		{p000, p010, p110}, {p000, p110, p100},
		{p000, p100, p101}, {p000, p101, p001},
		{p010, p011, p111}, {p010, p111, p110},
		{p000, p001, p011}, {p000, p011, p010},
		{p100, p110, p111}, {p100, p111, p101},
	}
	m := mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh_destroy(&m)
	testing.expect(t, !m.watertight)

	b := bvh_build(&m)
	defer bvh_destroy(&b)
	vg, ok := voxelize_solid_bvh(&m, &b, 2)
	defer voxel_grid_destroy(&vg)
	testing.expect(t, ok)
	testing.expect_value(t, vg.nx, 5)
	testing.expect_value(t, vg.ny, 5)
	testing.expect_value(t, vg.nz, 5)
	// One crossing per column, no pairs -> nothing is filled, every column is odd.
	testing.expect_value(t, vg.odd_columns, vg.nx * vg.ny)
	testing.expect_value(t, vg.solid_count, 0)

	// A closed box must never report an unpaired crossing.
	closed := make_box_mesh(10, 10, 10)
	defer mesh_destroy(&closed)
	cb := bvh_build(&closed)
	defer bvh_destroy(&cb)
	cvg, cok := voxelize_solid_bvh(&closed, &cb, 2)
	defer voxel_grid_destroy(&cvg)
	testing.expect(t, cok)
	testing.expect_value(t, cvg.odd_columns, 0)
	testing.expect_value(t, cvg.solid_count, 125)
}

@(test)
test_voxel_crossing_sliver_and_non_finite_z :: proc(t: ^testing.T) {
	// Legitimate triangle: the crossing height is interpolated and finite.
	good := Tri_Mesh{
		vx        = []f32{0, 10, 0},
		vy        = []f32{0, 0, 10},
		vz        = []f32{5, 5, 5},
		idx       = []u32{0, 1, 2},
		tri_count = 1,
	}
	good_z, good_hit := voxel_crossing(&good, 0, 1, 1)
	testing.expect(t, good_hit)
	testing.expect_value(t, good_z, 5.0)

	// Sliver: huge XY extent with a vanishing height falls below the relative guard.
	sliver := Tri_Mesh{
		vx        = []f32{0, 1e6, 1e6},
		vy        = []f32{0, 0, 1e-7},
		vz        = []f32{5, 5, 5},
		idx       = []u32{0, 1, 2},
		tri_count = 1,
	}
	_, sliver_hit := voxel_crossing(&sliver, 0, 2.0e5, 1.0e-9)
	testing.expect(t, !sliver_hit, "degenerate sliver must be rejected")

	// Non-finite vertex height must not produce a non-finite crossing z.
	huge := f32(1e30)
	inf_z := huge * huge
	bad := Tri_Mesh{
		vx        = []f32{0, 10, 0},
		vy        = []f32{0, 0, 10},
		vz        = []f32{inf_z, 5, 5},
		idx       = []u32{0, 1, 2},
		tri_count = 1,
	}
	bad_z, bad_hit := voxel_crossing(&bad, 0, 1, 1)
	testing.expect(t, !bad_hit, "non-finite crossing z must be rejected")
	testing.expect_value(t, bad_z, 0.0)
}

@(test)
test_voxel_sub_plate_supports_excluded :: proc(t: ^testing.T) {
	// Grid straddling the build plate: cells 0..1 have centers at z < 0.
	vg := Voxel_Grid{
		nx        = 1,
		ny        = 1,
		nz        = 5,
		pitch_mm  = 2,
		origin_mm = {0, 0, -5},
		solid     = make([]u8, 5),
		allocator = context.allocator,
	}
	defer voxel_grid_destroy(&vg)
	vg.solid[4] = 1 // centers: z0 -4, z1 -2, z2 0, z3 2, z4 4
	// Only the two cells with centers at z >= 0 may become supports.
	testing.expect_value(t, voxel_mark_fdm_supports(&vg), 16.0)
	testing.expect_value(t, vg.support_count, 2)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 3), 2)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 2), 2)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 1), 0)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 0), 0)

	// A support voxel below the plate must not be exported either: it would span
	// [-3, -1) and drag bounds_min[2] down with it.
	vg.solid[1] = 2
	out := voxel_to_mesh(&vg, true)
	defer mesh_destroy(&out)
	testing.expect_value(t, out.bounds_min[2], -1.0)
}

@(test)
test_voxel_pitch_clamped_flag :: proc(t: ^testing.T) {
	m := make_box_mesh(10, 10, 10)
	defer mesh_destroy(&m)
	b := bvh_build(&m)
	defer bvh_destroy(&b)
	coarse, cok := voxelize_solid_bvh(&m, &b, 0.01, 5)
	defer voxel_grid_destroy(&coarse)
	testing.expect(t, cok)
	testing.expect(t, coarse.pitch_clamped)
	testing.expect_value(t, coarse.pitch_mm, 2.0)
	fine, fok := voxelize_solid_bvh(&m, &b, 2)
	defer voxel_grid_destroy(&fine)
	testing.expect(t, fok)
	testing.expect(t, !fine.pitch_clamped)
	testing.expect_value(t, fine.pitch_mm, 2.0)
}

@(test)
test_voxel_out_of_range_index_rejected :: proc(t: ^testing.T) {
	m := make_box_mesh(10, 10, 10)
	defer mesh_destroy(&m)
	// Build the BVH while the mesh is consistent, then corrupt a vertex reference.
	b := bvh_build(&m)
	defer bvh_destroy(&b)
	m.idx[0] = u32(len(m.vx))
	vg, ok := voxelize_solid_bvh(&m, &b, 2)
	defer voxel_grid_destroy(&vg)
	testing.expect(t, !ok)
	testing.expect_value(t, len(vg.solid), 0)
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
