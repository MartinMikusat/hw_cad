package mesh

import "core:math"
import "core:testing"

@(test)
test_sdf_point_to_triangle_regions :: proc(t: ^testing.T) {
	a := [3]f64{0, 0, 0}
	b := [3]f64{4, 0, 0}
	c := [3]f64{0, 4, 0}
	Region :: struct {
		p, q: [3]f64,
		d2:   f64,
	}
	regions := [?]Region{
		{{1, 1, 3}, {1, 1, 0}, 9},
		{{2, -1, 0}, {2, 0, 0}, 1},
		{{-1, 2, 0}, {0, 2, 0}, 1},
		{{3, 3, 0}, {2, 2, 0}, 2},
		{{-1, -1, 0}, a, 2},
		{{5, -1, 0}, b, 2},
		{{-1, 5, 0}, c, 2},
	}
	for r in regions {
		q, d2 := point_to_triangle_closest(r.p, a, b, c)
		testing.expect(t, q == r.q && d2 == r.d2)
	}
	mid := [3]f64{2, 0, 0}
	line, line_d2 := point_to_triangle_closest({2, 3, 0}, a, mid, b)
	testing.expect(t, line == mid && line_d2 == 9)
	single, single_d2 := point_to_triangle_closest(b, a, a, a)
	testing.expect(t, single == a && single_d2 == 16)
}

@(test)
test_sdf_box_inside_outside_on_surface :: proc(t: ^testing.T) {
	m := make_box_mesh(20, 10, 6, context.allocator)
	defer mesh_destroy(&m)
	b := bvh_build(&m, context.allocator)
	defer bvh_destroy(&b)
	inside, inside_ok := bvh_signed_distance(&m, &b, {10, 5, 3})
	testing.expect(t, inside_ok && math.abs(inside + 3) < 1e-4)
	outside, outside_ok := bvh_signed_distance(&m, &b, {24, 5, 3})
	testing.expect(t, outside_ok && math.abs(outside - 4) < 1e-4)
	face, face_ok := bvh_signed_distance(&m, &b, {10, 5, 6})
	testing.expect(t, face_ok && math.abs(face) < 1e-4)
	q, d, id, ok := bvh_closest_point(&m, &b, {24, 5, 3})
	expected := [3]f32{20, 5, 3}
	testing.expect(t, ok && q == expected && d == 4 && int(id) < m.tri_count)
}

@(test)
test_sdf_hausdorff_identical_and_shifted :: proc(t: ^testing.T) {
	a := make_box_mesh(20, 10, 6, context.allocator)
	defer mesh_destroy(&a)
	ba := bvh_build(&a, context.allocator)
	defer bvh_destroy(&ba)
	same, same_ok := mesh_hausdorff_deviation(&a, &ba, &a, &ba)
	testing.expect(t, same_ok && same.max_dist_mm == 0 && same.rms_dist_mm == 0)
	testing.expect(t, same.mean_dist_mm == 0 && same.samples == 2 * (len(a.vx) + a.tri_count))

	b := make_box_mesh(20, 10, 6, context.allocator)
	defer mesh_destroy(&b)
	for &x in b.vx {
		x += 2.5
	}
	for &x in b.cx {
		x += 2.5
	}
	b.bounds_min[0] += 2.5
	b.bounds_max[0] += 2.5
	bb := bvh_build(&b, context.allocator)
	defer bvh_destroy(&bb)
	rep, ok := mesh_hausdorff_deviation(&a, &ba, &b, &bb)
	testing.expect(t, ok && math.abs(rep.max_dist_mm - 2.5) < 1e-6)
	testing.expect(t, rep.a_to_b_max == 2.5 && rep.b_to_a_max == 2.5)
	testing.expect(t, rep.mean_dist_mm > 0 && rep.mean_dist_mm <= rep.rms_dist_mm)
	limited, limited_ok := mesh_hausdorff_deviation(&a, &ba, &b, &bb, 3)
	testing.expect(t, limited_ok && limited.samples == 6)
	_, zero_ok := mesh_hausdorff_deviation(&a, &ba, &b, &bb, 0)
	testing.expect(t, !zero_ok)
}

@(test)
test_sdf_invalid_inputs :: proc(t: ^testing.T) {
	m: Tri_Mesh
	b: BVH
	_, _, _, nil_ok := bvh_closest_point(nil, nil, {})
	_, _, _, empty_ok := bvh_closest_point(&m, &b, {})
	_, mesh_ok := bvh_signed_distance(nil, &b, {})
	_, tree_ok := bvh_signed_distance(&m, nil, {})
	_, report_ok := mesh_hausdorff_deviation(&m, &b, &m, &b)
	_, nil_report_ok := mesh_hausdorff_deviation(nil, nil, nil, nil)
	testing.expect(t, !nil_ok && !empty_ok && !mesh_ok && !tree_ok)
	testing.expect(t, !report_ok && !nil_report_ok)
}
