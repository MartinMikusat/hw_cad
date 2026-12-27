package mesh

import "core:testing"

// Regression tests for Wave 49 mesh/simplify & mesh/repair fixes.

@(test)
test_wave49_simplify_and_repair_guards :: proc(t: ^testing.T) {
	// simplify_cluster_cells rejects nil mesh and cell <= 0 without returning ok=true empty mesh.
	_, _, ok_nil := simplify_cluster_cells(nil, 1.0, nil)
	testing.expect(t, !ok_nil, "simplify_cluster_cells must reject nil mesh")

	w := []f64{1, 1, 1}
	m := Tri_Mesh{vx = {0, 1, 0}, vy = {0, 0, 1}, vz = {0, 0, 0}, idx = {0, 1, 2}, tri_count = 1}
	_, _, ok_zero := simplify_cluster_cells(&m, 0.0, w)
	testing.expect(t, !ok_zero, "simplify_cluster_cells must reject cell == 0")

	// Short vy must be rejected rather than causing an OOB panic.
	bad := Tri_Mesh{vx = {0, 1, 0}, vy = {0, 0}, vz = {0, 0, 0}, idx = {0, 1, 2}, tri_count = 1}
	_, _, ok_short := simplify_cluster_cells(&bad, 1.0, w)
	testing.expect(t, !ok_short, "simplify_cluster_cells must reject mismatched SoA lengths")
	testing.expect(t, simplify_vertex_weights(&bad) == nil, "simplify_vertex_weights must reject mismatched SoA lengths")

	// mesh_flip_winding must negate cached volume_mm3 even when allocator is nil.
	m_vol := Tri_Mesh{idx = {0, 1, 2}, tri_count = 1, volume_mm3 = 42.5}
	mesh_flip_winding(&m_vol)
	testing.expect_value(t, m_vol.volume_mm3, -42.5)
}
