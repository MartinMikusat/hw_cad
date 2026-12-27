package brep

import "core:math"
import "core:testing"
import "hwcad:mesh"

// Wave 21 regression: a NaN vertex must stay unwelded instead of aliasing {0,0,0} (abs(NaN) > limit
// is false), and NaN normal/centroid triangles must never enter planar flood-fill regions.
@(test)
test_feature_rec_nan_vertex_isolated :: proc(t: ^testing.T) {
	m := mesh.make_box_mesh(10, 10, 10)
	defer mesh.mesh_destroy(&m)
	// Append one detached degenerate triangle with a NaN vertex near the origin.
	old_v := len(m.vx)
	nan_v := f32(math.nan_f32())
	new_vx := make([]f32, old_v + 3, m.allocator)
	new_vy := make([]f32, old_v + 3, m.allocator)
	new_vz := make([]f32, old_v + 3, m.allocator)
	copy(new_vx, m.vx)
	copy(new_vy, m.vy)
	copy(new_vz, m.vz)
	new_vx[old_v + 0] = nan_v
	new_vy[old_v + 0] = 0
	new_vz[old_v + 0] = 0
	new_vx[old_v + 1] = 1
	new_vy[old_v + 1] = 0
	new_vz[old_v + 1] = 0
	new_vx[old_v + 2] = 0
	new_vy[old_v + 2] = 1
	new_vz[old_v + 2] = 0

	new_idx := make([]u32, len(m.idx) + 3, m.allocator)
	copy(new_idx, m.idx)
	new_idx[len(m.idx) + 0] = u32(old_v + 0)
	new_idx[len(m.idx) + 1] = u32(old_v + 1)
	new_idx[len(m.idx) + 2] = u32(old_v + 2)

	delete(m.vx, m.allocator)
	delete(m.vy, m.allocator)
	delete(m.vz, m.allocator)
	delete(m.idx, m.allocator)
	m.vx = new_vx
	m.vy = new_vy
	m.vz = new_vz
	m.idx = new_idx
	m.tri_count += 1

	fr := recognize_mesh_features(&m, 2.0, 30.0)
	defer feature_recognition_destroy(&fr)
	planes := 0
	for f in fr.features {
		if f.kind == .Plane { planes += 1 }
	}
	// All 6 faces of the 10x10x10 box must survive intact without being poisoned by the NaN tri.
	testing.expect_value(t, planes, 6)
}
