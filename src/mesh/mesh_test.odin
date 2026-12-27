package mesh

import "core:math"
import "core:testing"

make_box_mesh :: proc(sx, sy, sz: f32, allocator := context.allocator) -> Tri_Mesh {
	// 12 outward-wound triangles covering [0,sx] x [0,sy] x [0,sz].
	p000 := [3]f32{0, 0, 0}
	p100 := [3]f32{sx, 0, 0}
	p110 := [3]f32{sx, sy, 0}
	p010 := [3]f32{0, sy, 0}
	p001 := [3]f32{0, 0, sz}
	p101 := [3]f32{sx, 0, sz}
	p111 := [3]f32{sx, sy, sz}
	p011 := [3]f32{0, sy, sz}
	tris := [12][3][3]f32{
		// -Z
		{p000, p010, p110}, {p000, p110, p100},
		// +Z
		{p001, p101, p111}, {p001, p111, p011},
		// -Y
		{p000, p100, p101}, {p000, p101, p001},
		// +Y
		{p010, p011, p111}, {p010, p111, p110},
		// -X
		{p000, p001, p011}, {p000, p011, p010},
		// +X
		{p100, p110, p111}, {p100, p111, p101},
	}
	return mesh_from_triangles(tris[:], allocator, true)
}

@(test)
test_box_volume_area_watertight_and_stl_roundtrip :: proc(t: ^testing.T) {
	m := make_box_mesh(40, 20, 4)
	defer mesh_destroy(&m)

	testing.expect(t, m.watertight, "closed box must be watertight")
	testing.expect(t, math.abs(m.volume_mm3 - 3200.0) < 1e-3, "box volume mismatch")
	testing.expect(t, math.abs(m.surface_area_mm2 - 2080.0) < 1e-3, "box area mismatch")

	bin := stl_encode_binary(&m)
	defer delete(bin)

	m2, err_msg, ok := stl_load_bytes(bin)
	testing.expect(t, ok, err_msg)
	defer mesh_destroy(&m2)

	testing.expect_value(t, m2.tri_count, 12)
	testing.expect(t, m2.watertight, "round-tripped STL must remain watertight")
	testing.expect(t, math.abs(m2.volume_mm3 - 3200.0) < 1e-3, "round-tripped volume mismatch")
}

@(test)
test_bvh_ray_matches_exact_thickness :: proc(t: ^testing.T) {
	m := make_box_mesh(40, 20, 4)
	defer mesh_destroy(&m)
	b := bvh_build(&m)
	defer bvh_destroy(&b)

	// Cast ray downward from center of top face (+Z -> -Z): must hit bottom at distance 4.0 mm.
	hit := bvh_ray_nearest(&b, &m, {20, 10, 4.0 - 1e-4}, {0, 0, -1}, 100.0)
	testing.expect(t, hit.hit, "downward ray inside box must hit bottom face")
	testing.expect(t, math.abs(hit.t - 4.0) < 1e-2, "measured thickness must be ~4.0 mm")
	testing.expect(t, bvh_ray_occluded(&b, &m, {20, 10, 4.0 - 1e-4}, {0, 0, -1}, 5.0), "occlusion expected within 5 mm")
	testing.expect(t, !bvh_ray_occluded(&b, &m, {20, 10, 4.0 - 1e-4}, {0, 0, -1}, 3.0), "no occlusion expected within 3 mm")
}
