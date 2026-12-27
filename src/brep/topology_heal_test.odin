package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Differential-free unit coverage for the hairline-gap healers in
//       topology_heal.odin: crack closure, clean diagnostics, intentional-gap respect,
//       argument validation, and allocator balance.
// Wiring: Feeds welded triangle soups (a 12-triangle box) through mesh_from_triangles,
//         then through diagnose_mesh_gaps / heal_mesh_gaps and mesh_destroy.

// A 20-ish box as a triangle soup. `crack_mm` pushes the -y face's own vertices
// outward, which tears every seam of that face open by exactly `crack_mm`.
th_box_tris :: proc(w, h, d: f32, crack_mm: f32) -> [12][3][3]f32 {
	corners := [8][3]f32{
		{0, 0, 0},
		{w, 0, 0},
		{w, h, 0},
		{0, h, 0},
		{0, 0, d},
		{w, 0, d},
		{w, h, d},
		{0, h, d},
	}
	// Outward CCW winding for every face, so the box has a positive signed volume.
	quads := [12][3]int{
		{0, 3, 2},
		{0, 2, 1}, // z = 0
		{4, 5, 6},
		{4, 6, 7}, // z = d
		{0, 1, 5},
		{0, 5, 4}, // y = 0
		{3, 7, 6},
		{3, 6, 2}, // y = h
		{0, 4, 7},
		{0, 7, 3}, // x = 0
		{1, 2, 6},
		{1, 6, 5}, // x = w
	}
	out: [12][3][3]f32
	for tri, t in quads {
		face_shift := [3]f32{0, -crack_mm, 0} if (crack_mm != 0 && (t == 4 || t == 5)) else [3]f32{}
		for k in 0 ..< 3 {
			c := tri[k]
			out[t][k] = corners[c] + face_shift
		}
	}
	return out
}

@(test)
test_heal_cracked_box_closes_gap :: proc(t: ^testing.T) {
	clean_tris := th_box_tris(20, 20, 20, 0)
	clean := mesh.mesh_from_triangles(clean_tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&clean)
	testing.expect(t, clean.watertight)
	vol_ref := clean.volume_mm3
	testing.expect(t, vol_ref > 7900 && vol_ref < 8100)

	cracked_tris := th_box_tris(20, 20, 20, 0.02)
	cracked := mesh.mesh_from_triangles(cracked_tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&cracked)

	before := diagnose_mesh_gaps(&cracked, 1.0)
	testing.expect(t, !before.watertight, "a torn seam must not read as watertight")
	testing.expect(t, before.open_edges > 0)
	testing.expect(t, before.non_manifold_edges == 0)
	testing.expect(t, before.paired_gaps > 0)
	testing.expect(t, before.max_gap_mm > 0.0 && before.max_gap_mm <= 0.05)

	res, err, ok := heal_mesh_gaps(&cracked, 0.05)
	defer mesh.mesh_destroy(&res.mesh_data)
	testing.expect(t, ok, err)
	testing.expect_value(t, res.before.open_edges, before.open_edges)
	testing.expect(t, res.after.watertight, "healed box must be watertight")
	testing.expect_value(t, res.after.open_edges, 0)
	testing.expect_value(t, res.after.non_manifold_edges, 0)
	testing.expect(t, res.vertices_merged > 0)
	testing.expect_value(t, res.dropped_slivers, 0)
	testing.expect(t, res.healed)
	testing.expect(t, res.mesh_data.watertight)

	vol_after := res.mesh_data.volume_mm3
	testing.expect(t, math.abs(vol_after - vol_ref) / vol_ref < 0.01)
	testing.expect_value(t, res.mesh_data.tri_count, 12)
}

@(test)
test_diagnose_clean_box :: proc(t: ^testing.T) {
	tris := th_box_tris(20, 20, 20, 0)
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, m.watertight)

	d := diagnose_mesh_gaps(&m, 1.0)
	testing.expect_value(t, d.open_edges, 0)
	testing.expect_value(t, d.non_manifold_edges, 0)
	testing.expect_value(t, d.paired_gaps, 0)
	testing.expect_value(t, d.max_gap_mm, 0.0)
	testing.expect_value(t, d.mean_gap_mm, 0.0)
	testing.expect(t, d.watertight)

	// Healing a clean mesh is a no-op: nothing merges and nothing is dropped.
	res, err, ok := heal_mesh_gaps(&m, 0.05)
	defer mesh.mesh_destroy(&res.mesh_data)
	testing.expect(t, ok, err)
	testing.expect(t, res.before.watertight && res.after.watertight)
	testing.expect_value(t, res.vertices_merged, 0)
	testing.expect_value(t, res.dropped_slivers, 0)
	testing.expect_value(t, res.mesh_data.tri_count, 12)
	testing.expect(t, res.healed)
}

@(test)
test_heal_preserves_intentional_gap :: proc(t: ^testing.T) {
	// A 2.0 mm tear is far wider than tol_mm, so the welder must not bridge it.
	tris := th_box_tris(20, 20, 20, 2.0)
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)

	before := diagnose_mesh_gaps(&m, 1.0)
	testing.expect(t, !before.watertight)
	testing.expect(t, before.open_edges > 0)
	testing.expect_value(t, before.paired_gaps, 0)

	res, err, ok := heal_mesh_gaps(&m, 0.05)
	defer mesh.mesh_destroy(&res.mesh_data)
	testing.expect(t, ok, err)
	testing.expect(t, !res.after.watertight, "a 2 mm tear must survive a 0.05 mm weld")
	testing.expect(t, res.after.open_edges > 0)
	testing.expect_value(t, res.after.open_edges, res.before.open_edges)
	testing.expect_value(t, res.after.open_edges, before.open_edges)
	testing.expect_value(t, res.after.paired_gaps, 0)
	testing.expect(t, !res.healed)
	testing.expect_value(t, res.dropped_slivers, 0)
	testing.expect_value(t, res.mesh_data.tri_count, 12)
}

@(test)
test_heal_validation_and_no_leaks :: proc(t: ^testing.T) {
	_, nil_err, nil_ok := heal_mesh_gaps(nil, 0.05)
	testing.expect(t, !nil_ok)
	testing.expect(t, len(nil_err) > 0)

	tris := th_box_tris(20, 20, 20, 0.02)
	m := mesh.mesh_from_triangles(tris[:], context.allocator)
	defer mesh.mesh_destroy(&m)

	_, neg_err, neg_ok := heal_mesh_gaps(&m, -0.5)
	testing.expect(t, !neg_ok, "negative tol_mm must be rejected")
	testing.expect(t, len(neg_err) > 0)

	_, nan_err, nan_ok := heal_mesh_gaps(&m, math.nan_f64())
	testing.expect(t, !nan_ok, "NaN tol_mm must be rejected")
	testing.expect(t, len(nan_err) > 0)

	one, zero := f64(1), f64(0)
	_, inf_err, inf_ok := heal_mesh_gaps(&m, one / zero)
	testing.expect(t, !inf_ok, "infinite tol_mm must be rejected")
	testing.expect(t, len(inf_err) > 0)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	leak_tris := th_box_tris(30, 20, 10, 0.02)
	leak_mesh := mesh.mesh_from_triangles(leak_tris[:], alloc, true)
	defer mesh.mesh_destroy(&leak_mesh)

	_ = diagnose_mesh_gaps(&leak_mesh, 1.0, alloc)

	{
		res, err, ok := heal_mesh_gaps(&leak_mesh, 0.05, alloc)
		testing.expect(t, ok, err)
		testing.expect(t, res.after.watertight)
		testing.expect(t, res.healed)
		mesh.mesh_destroy(&res.mesh_data)
	}

	// Rejected calls must not allocate anything that survives.
	{
		_, _, bad_ok := heal_mesh_gaps(&leak_mesh, -1.0, alloc)
		testing.expect(t, !bad_ok)
	}

	// An empty mesh is handled cleanly and leaves an empty, destroyable result.
	{
		empty: mesh.Tri_Mesh
		res, err, ok := heal_mesh_gaps(&empty, 0.05, alloc)
		testing.expect(t, ok, err)
		testing.expect_value(t, res.after.open_edges, 0)
		testing.expect(t, !res.after.watertight)
		testing.expect(t, !res.healed)
		testing.expect_value(t, res.vertices_merged, 0)
		mesh.mesh_destroy(&res.mesh_data)
	}
}
