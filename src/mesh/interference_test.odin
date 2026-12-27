package mesh

import "core:testing"

@(test)
test_interference_separated_boxes_gap :: proc(t: ^testing.T) {
	a := make_box_mesh(10, 10, 10, context.allocator)
	defer mesh_destroy(&a)
	b := make_box_mesh(10, 10, 10, context.allocator)
	defer mesh_destroy(&b)
	bvh_a := bvh_build(&a, context.allocator)
	defer bvh_destroy(&bvh_a)
	bvh_b := bvh_build(&b, context.allocator)
	defer bvh_destroy(&bvh_b)

	res := bvh_interference(&bvh_a, &a, &bvh_b, &b, [3]f32{11, 0, 0}, 1024, 0.0, context.allocator)
	defer interference_destroy(&res)

	testing.expect(t, !res.intersects, "boxes separated by 1.0 mm must not intersect")
	testing.expect_value(t, len(res.pairs), 0)
}

@(test)
test_interference_overlapping_boxes_x :: proc(t: ^testing.T) {
	a := make_box_mesh(10, 10, 10, context.allocator)
	defer mesh_destroy(&a)
	b := make_box_mesh(10, 10, 10, context.allocator)
	defer mesh_destroy(&b)
	bvh_a := bvh_build(&a, context.allocator)
	defer bvh_destroy(&bvh_a)
	bvh_b := bvh_build(&b, context.allocator)
	defer bvh_destroy(&bvh_b)

	// Box B spans x in [5, 15]: 5.0 mm penetration into box A.
	res := bvh_interference(&bvh_a, &a, &bvh_b, &b, [3]f32{5, 0, 0}, 1024, 0.0, context.allocator)
	defer interference_destroy(&res)

	testing.expect(t, res.intersects, "boxes overlapping by 5.0 mm must intersect")
	testing.expect(t, len(res.pairs) > 0, "overlapping boxes must report triangle pairs")
}

@(test)
test_interference_self_mesh_offset_b_overlap :: proc(t: ^testing.T) {
	a := make_box_mesh(20, 10, 10, context.allocator)
	defer mesh_destroy(&a)
	bvh_a := bvh_build(&a, context.allocator)
	defer bvh_destroy(&bvh_a)

	// Same mesh and BVH used for both operands; offset_b shifts it into overlap.
	res := bvh_interference(&bvh_a, &a, &bvh_a, &a, [3]f32{5, 0, 0}, 1024, 0.0, context.allocator)
	defer interference_destroy(&res)

	testing.expect(t, res.intersects, "same box shifted by offset_b must intersect")
	testing.expect(t, len(res.pairs) > 0, "offset overlap must report triangle pairs")
}

@(test)
test_interference_early_out_single_pair :: proc(t: ^testing.T) {
	a := make_box_mesh(10, 10, 10, context.allocator)
	defer mesh_destroy(&a)
	b := make_box_mesh(10, 10, 10, context.allocator)
	defer mesh_destroy(&b)
	bvh_a := bvh_build(&a, context.allocator)
	defer bvh_destroy(&bvh_a)
	bvh_b := bvh_build(&b, context.allocator)
	defer bvh_destroy(&bvh_b)

	res := bvh_interference(&bvh_a, &a, &bvh_b, &b, [3]f32{5, 0, 0}, 1, 0.0, context.allocator)
	defer interference_destroy(&res)

	testing.expect(t, res.intersects, "clash query must report intersection")
	testing.expect_value(t, len(res.pairs), 1)
}
