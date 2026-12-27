package brep

import "core:testing"

// Wave 17 regression: he_make_box must empty `b` on invalid dimensions so callers never observe
// stale prior geometry, he_vertex_valence must match expected corner valence on closed and open
// meshes, and he_validate must flag a dangling/slit edge whose twin sits in the same face loop.
@(test)
test_halfedge_wave17_regressions :: proc(t: ^testing.T) {
	b: HE_BRep
	he_init(&b)
	defer he_destroy(&b)

	// Valid box: all 8 corners have valence 3.
	testing.expect(t, he_make_box(&b, 10, 10, 10))
	for v := u32(0); v < u32(len(b.verts)); v += 1 {
		testing.expect_value(t, he_vertex_valence(&b, v), 3)
	}

	// Bad dimension must clear `b` instead of leaving the previous box alive.
	testing.expect(t, !he_make_box(&b, 0, 10, 10))
	testing.expect_value(t, len(b.verts), 0)
	testing.expect_value(t, len(b.faces), 0)

	// Slit / dangling edge inside a single face loop must be rejected by he_validate.
	_, _, l := he_mvfs(&b, {0, 0, 0})
	_, _, _, _, ok1 := he_mev(&b, l, 0, {5, 0, 0})
	testing.expect(t, ok1)
	r := he_validate(&b)
	testing.expect(t, r.non_manifold_edges > 0, "slit edge in single face loop must be flagged non-manifold")
	testing.expect(t, !r.valid)

	// Open triangle mesh corner valence must be 2.
	tri_v, _, tri_l := he_mvfs(&b, {0, 0, 0})
	v1, _, _, _, _ := he_mev(&b, tri_l, tri_v, {1, 0, 0})
	v2, _, _, _, _ := he_mev(&b, tri_l, v1, {0, 1, 0})
	_, _, _, _ = he_mef(&b, tri_l, v2, tri_v)
	testing.expect_value(t, he_vertex_valence(&b, tri_v), 2)
	testing.expect_value(t, he_vertex_valence(&b, v1), 2)
	testing.expect_value(t, he_vertex_valence(&b, v2), 2)
}
