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
	testing.expect(t, bvh_ray_occluded_z(&b, &m, {20, 10, 4.0 - 1e-4}, -1.0, 5.0), "Z-occlusion expected within 5 mm")
	testing.expect(t, !bvh_ray_occluded_z(&b, &m, {20, 10, 4.0 - 1e-4}, -1.0, 3.0), "no Z-occlusion expected within 3 mm")
}

@(test)
test_watertight_rejects_inverted_triangle_and_shifted_volume :: proc(t: ^testing.T) {
	// Closed box translated far from origin: volume must stay exact (no cancellation).
	m := make_box_mesh(40, 20, 4)
	defer mesh_destroy(&m)
	for i := 0; i < len(m.vx); i += 1 {
		m.vx[i] += 10000.0
		m.vy[i] += 10000.0
		m.vz[i] += 10000.0
	}
	// Recompute derived in a fresh mesh so we don't leak old derived slices.
	tris := make([][3][3]f32, m.tri_count, context.temp_allocator)
	for ti := 0; ti < m.tri_count; ti += 1 {
		for k := 0; k < 3; k += 1 {
			vi := m.idx[ti * 3 + k]
			tris[ti][k] = {m.vx[vi], m.vy[vi], m.vz[vi]}
		}
	}
	ms := mesh_from_triangles(tris, context.allocator, true)
	defer mesh_destroy(&ms)
	testing.expect(t, ms.watertight, "shifted closed box must be watertight")
	testing.expect(t, math.abs(ms.volume_mm3 - 3200.0) < 1e-1, "shifted box volume must remain ~3200.0")

	// Flip triangle 0 winding: edge counts stay 2, but directed net != 0.
	tris[0][1], tris[0][2] = tris[0][2], tris[0][1]
	mf := mesh_from_triangles(tris, context.allocator, true)
	defer mesh_destroy(&mf)
	testing.expect(t, !mf.watertight, "mesh with inverted triangle winding must NOT be watertight")
}
