package mesh

import "core:testing"

// Wave 11 regression: two diagonally adjacent voxels share an edge with 4 incident faces
// (non-manifold), so voxel_to_mesh must report watertight == false instead of asserting true.
@(test)
test_voxel_diagonal_touch_reports_non_watertight :: proc(t: ^testing.T) {
	solid := [4]u8{1, 0, 0, 1}
	vg := Voxel_Grid{
		nx          = 2,
		ny          = 2,
		nz          = 1,
		pitch_mm    = 1.0,
		origin_mm   = {0, 0, 0},
		solid       = solid[:],
		solid_count = 2,
	}
	out := voxel_to_mesh(&vg, allocator = context.allocator)
	defer mesh_destroy(&out)
	testing.expect_value(t, out.tri_count, 24)
	testing.expect(t, !out.watertight, "edge-touching diagonal voxels are non-manifold and must not report watertight")
}
