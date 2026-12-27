package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

@(test)
test_he_box_euler_ops :: proc(t: ^testing.T) {
	b: HE_BRep
	he_init(&b)
	defer he_destroy(&b)
	testing.expect(t, he_make_box(&b, 2, 3, 4, {10, 20, 30}))
	testing.expect_value(t, len(b.verts), 8)
	testing.expect_value(t, len(b.edges), 12)
	testing.expect_value(t, len(b.faces), 6)
	testing.expect_value(t, len(b.halfedges), 24)
	r := he_validate(&b)
	testing.expect(t, r.valid)
	testing.expect_value(t, r.euler_chi, 2)
	for _, i in b.verts {
		testing.expect_value(t, he_vertex_valence(&b, u32(i)), 3)
	}
	area: f64
	for face, i in b.faces {
		points := he_face_vertices(&b, u32(i), b.allocator)
		defer delete(points, b.allocator)
		testing.expect_value(t, len(points), 4)
		area += face.area
		center := [3]f64{11, 21.5, 32}
		for p in points {
			d := (p - center) * face.plane_normal
			testing.expect(t, d[0] + d[1] + d[2] > 0)
		}
	}
	testing.expect_value(t, area, 52.0)
}

@(test)
test_he_from_mesh_box_and_torus :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "he_mesh")
	defer ir.document_destroy(&doc)
	box, box_err := make_box(&doc, "box", 4, 5, 6)
	defer solid_destroy(&box)
	testing.expect_value(t, box_err.kind, ir.Error_Kind.None)
	torus, torus_err := make_torus(&doc, "torus", 20, 5)
	defer solid_destroy(&torus)
	testing.expect_value(t, torus_err.kind, ir.Error_Kind.None)
	b: HE_BRep
	he_init(&b)
	defer he_destroy(&b)
	for solid, i in ([2]^Solid{&box, &torus}) {
		m := solid_tessellate(solid, 0.05)
		defer mesh.mesh_destroy(&m)
		ok, open_edges, non_manifold := he_from_mesh(&b, &m)
		testing.expect(t, ok)
		testing.expect_value(t, open_edges, 0)
		testing.expect_value(t, non_manifold, 0)
		r := he_validate(&b)
		testing.expect(t, r.valid)
		testing.expect_value(t, r.euler_chi, 2 - 2*i)
		testing.expect_value(t, r.genus_hint, i)
	}
}

@(test)
test_he_open_mesh_detected :: proc(t: ^testing.T) {
	x := [3]f32{0, 1, 0}
	y := [3]f32{0, 0, 1}
	z := [3]f32{}
	indices := [3]u32{0, 1, 2}
	m := mesh.Tri_Mesh{vx = x[:], vy = y[:], vz = z[:], idx = indices[:], tri_count = 1}
	b: HE_BRep
	he_init(&b)
	defer he_destroy(&b)
	ok, open_edges, non_manifold := he_from_mesh(&b, &m)
	testing.expect(t, ok)
	testing.expect_value(t, open_edges, 3)
	testing.expect_value(t, non_manifold, 0)
	r := he_validate(&b)
	testing.expect_value(t, r.boundary_halfedges, 3)
	testing.expect(t, !r.valid)
	testing.expect_value(t, b.faces[0].area, 0.5)
	testing.expect_value(t, b.faces[0].plane_normal[2], 1.0)
}

@(test)
test_he_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	b: HE_BRep
	he_init(&b, alloc)
	defer he_destroy(&b)
	testing.expect(t, he_make_box(&b, 1, 2, 3))
	doc: ir.Document
	ir.document_init(&doc, "he_leaks", allocator = alloc)
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 1, 2, 3, allocator = alloc)
	defer solid_destroy(&box)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	m := solid_tessellate(&box, 0.05, alloc)
	defer mesh.mesh_destroy(&m)
	ok, _, _ := he_from_mesh(&b, &m)
	testing.expect(t, ok && he_validate(&b).valid)
}

@(test)
test_he_mev_rejects_non_finite :: proc(t: ^testing.T) {
	b: HE_BRep
	he_init(&b)
	defer he_destroy(&b)
	_, _, l := he_mvfs(&b, {0, 0, 0})
	one, zero := f64(1), f64(0)
	inf := one / zero
	_, _, _, _, nan_ok := he_mev(&b, l, 0, {math.nan_f64(), 1, 0})
	testing.expect(t, !nan_ok, "a NaN position must not build topology")
	_, _, _, _, inf_ok := he_mev(&b, l, 0, {0, inf, 0})
	testing.expect(t, !inf_ok, "an infinite position must not build topology")
	testing.expect_value(t, len(b.verts), 1)
	testing.expect_value(t, len(b.halfedges), 0)
	testing.expect_value(t, len(b.edges), 0)
	testing.expect_value(t, b.loops[l].halfedge, HE_NONE)
	// A poisoned position that slipped in anyway must fail validation, not pass it.
	b.verts[0].pos = {0, math.nan_f64(), 0}
	r := he_validate(&b)
	testing.expect_value(t, r.bad_geometry, 1)
	testing.expect(t, !r.valid)
}

@(test)
test_he_mev_mvfs_pairs_need_no_lockstep :: proc(t: ^testing.T) {
	b: HE_BRep
	he_init(&b)
	defer he_destroy(&b)
	// Two isolated vertex/loop pairs. The newer pair is consumed first, which the
	// removed rank scan used to reject.
	_, _, l_old := he_mvfs(&b, {0, 0, 0})
	_, _, l_new := he_mvfs(&b, {10, 0, 0})
	_, _, _, _, new_ok := he_mev(&b, l_new, 1, {11, 0, 0})
	testing.expect(t, new_ok, "the newer MVFS pair must be usable before the older one")
	_, _, _, _, old_ok := he_mev(&b, l_old, 0, {1, 0, 0})
	testing.expect(t, old_ok)
	testing.expect_value(t, len(b.verts), 4)
	testing.expect_value(t, len(b.edges), 2)
	testing.expect_value(t, len(b.halfedges), 4)
	// Bounds and pairing are still enforced.
	_, _, _, _, out_of_range := he_mev(&b, l_new, u32(len(b.verts)), {12, 0, 0})
	testing.expect(t, !out_of_range)
	_, _, _, _, not_in_ring := he_mev(&b, l_new, 0, {12, 0, 0})
	testing.expect(t, !not_in_ring, "a vertex outside the loop ring cannot source the edge")
	testing.expect_value(t, len(b.edges), 2)
}

@(test)
test_he_from_mesh_failure_clears_previous :: proc(t: ^testing.T) {
	b: HE_BRep
	he_init(&b)
	defer he_destroy(&b)
	testing.expect(t, he_make_box(&b, 1, 1, 1))
	testing.expect(t, he_validate(&b).valid)
	x := [3]f32{0, 1, 0}
	y := [3]f32{0, 0, 1}
	z := [3]f32{}
	// Index 7 is outside the vertex arrays, so the import must fail.
	indices := [3]u32{0, 1, 7}
	bad := mesh.Tri_Mesh{vx = x[:], vy = y[:], vz = z[:], idx = indices[:], tri_count = 1}
	ok, _, _ := he_from_mesh(&b, &bad)
	testing.expect(t, !ok, "an out of range index must fail the import")
	testing.expect_value(t, len(b.verts), 0)
	testing.expect_value(t, len(b.halfedges), 0)
	testing.expect_value(t, len(b.edges), 0)
	testing.expect_value(t, len(b.faces), 0)
	testing.expect(t, !he_validate(&b).valid, "a failed import must not leave a valid B-rep behind")
	// A rejected quantizer clears the stale B-rep as well.
	good := [3]u32{0, 1, 2}
	tri := mesh.Tri_Mesh{vx = x[:], vy = y[:], vz = z[:], idx = good[:], tri_count = 1}
	bad_quant, _, _ := he_from_mesh(&b, &tri, 0)
	testing.expect(t, !bad_quant)
	testing.expect_value(t, len(b.verts), 0)
	testing.expect(t, !he_validate(&b).valid)
}

@(test)
test_he_duplicate_edges_detected :: proc(t: ^testing.T) {
	b: HE_BRep
	he_init(&b)
	defer he_destroy(&b)
	testing.expect(t, he_make_box(&b, 1, 1, 1))
	r := he_validate(&b)
	testing.expect_value(t, r.duplicate_edges, 0)
	testing.expect(t, r.valid)
	// A second edge on the same unordered vertex pair {0, 1} is never valid.
	_, _, _ = he_pair(&b, 0, 1, 0)
	dup := he_validate(&b)
	testing.expect_value(t, dup.duplicate_edges, 1)
	testing.expect(t, !dup.valid)
}
