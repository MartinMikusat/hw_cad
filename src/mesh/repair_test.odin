package mesh

import "core:math"
import "core:mem"
import "core:testing"

// Outward-wound 12-triangle box covering [ox,ox+sx] x [oy,oy+sy] x [oz,oz+sz].
repair_test_box_tris :: proc(ox, oy, oz, sx, sy, sz: f32) -> [12][3][3]f32 {
	x0, y0, z0 := ox, oy, oz
	x1, y1, z1 := ox + sx, oy + sy, oz + sz
	p000 := [3]f32{x0, y0, z0}
	p100 := [3]f32{x1, y0, z0}
	p110 := [3]f32{x1, y1, z0}
	p010 := [3]f32{x0, y1, z0}
	p001 := [3]f32{x0, y0, z1}
	p101 := [3]f32{x1, y0, z1}
	p111 := [3]f32{x1, y1, z1}
	p011 := [3]f32{x0, y1, z1}
	return [12][3][3]f32{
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
}

// Builds a watertight-checked mesh, optionally reversing every triangle's winding.
repair_test_mesh :: proc(tris: [][3][3]f32, reversed := false) -> Tri_Mesh {
	if !reversed {
		return mesh_from_triangles(tris, context.allocator, true)
	}
	rev := make([][3][3]f32, len(tris), context.temp_allocator)
	for tri, t in tris {
		rev[t] = [3][3]f32{tri[0], tri[2], tri[1]}
	}
	return mesh_from_triangles(rev, context.allocator, true)
}

@(test)
test_repair_weld_and_topology_box :: proc(t: ^testing.T) {
	src := make_box_mesh(40, 20, 4)
	defer mesh_destroy(&src)
	testing.expect_value(t, len(src.vx), 36)
	testing.expect_value(t, len(src.idx) / 3, 12)

	w := mesh_weld_vertices(&src)
	defer mesh_destroy(&w)

	testing.expect_value(t, len(w.vx), 8)
	testing.expect_value(t, len(w.idx) / 3, 12)
	testing.expect(t, w.watertight, "welded box must be watertight")
	testing.expect(t, math.abs(w.volume_mm3 - 3200.0) < 1e-3, "welded box must preserve volume")

	rep := mesh_analyze_topology(&w)
	testing.expect_value(t, rep.vertex_count, 8)
	testing.expect_value(t, rep.unique_edge_count, 18)
	testing.expect_value(t, rep.face_count, 12)
	testing.expect_value(t, rep.boundary_edges, 0)
	testing.expect_value(t, rep.non_manifold_edges, 0)
	testing.expect_value(t, rep.degenerate_tris, 0)
	testing.expect_value(t, rep.components, 1)
	testing.expect_value(t, rep.euler_chi, 2)
	testing.expect(t, rep.is_closed_manifold, "welded box must report a closed manifold")
}

@(test)
test_repair_two_disjoint_boxes :: proc(t: ^testing.T) {
	first := repair_test_box_tris(0, 0, 0, 10, 10, 10)
	second := repair_test_box_tris(50, 0, 0, 10, 10, 10)
	both := make([][3][3]f32, 24, context.temp_allocator)
	for tri, i in first {
		both[i] = tri
	}
	for tri, i in second {
		both[12 + i] = tri
	}

	m := repair_test_mesh(both[:])
	defer mesh_destroy(&m)

	rep := mesh_analyze_topology(&m)
	testing.expect_value(t, rep.face_count, 24)
	testing.expect_value(t, rep.vertex_count, 16)
	testing.expect_value(t, rep.unique_edge_count, 36)
	testing.expect_value(t, rep.components, 2)
	testing.expect_value(t, rep.euler_chi, 4)
	testing.expect_value(t, rep.boundary_edges, 0)
	testing.expect(t, rep.is_closed_manifold, "two closed boxes must each stay closed")
}

@(test)
test_repair_open_box_boundary :: proc(t: ^testing.T) {
	full := repair_test_box_tris(0, 0, 0, 10, 10, 10)
	// Drop the +X face (last two triangles): its 4 rim edges become boundary edges.
	open_tris := make([][3][3]f32, 10, context.temp_allocator)
	for i := 0; i < 10; i += 1 {
		open_tris[i] = full[i]
	}

	m := repair_test_mesh(open_tris[:])
	defer mesh_destroy(&m)
	testing.expect_value(t, len(m.idx) / 3, 10)

	rep := mesh_analyze_topology(&m)
	testing.expect_value(t, rep.face_count, 10)
	testing.expect_value(t, rep.boundary_edges, 4)
	testing.expect_value(t, rep.non_manifold_edges, 0)
	testing.expect_value(t, rep.components, 1)
	testing.expect(t, !rep.is_closed_manifold, "open box must not report a closed manifold")
	testing.expect(t, !m.watertight, "open box must not be watertight")
}

@(test)
test_repair_inverted_winding :: proc(t: ^testing.T) {
	tris := repair_test_box_tris(0, 0, 0, 40, 20, 4)
	m := repair_test_mesh(tris[:], true)
	defer mesh_destroy(&m)

	testing.expect(t, m.watertight, "inverted box is still watertight")
	testing.expect(t, m.volume_mm3 < 0.0, "inverted winding must yield negative volume")

	testing.expect(t, mesh_ensure_outward_winding(&m), "ensure_outward_winding must flip an inverted box")
	testing.expect(t, m.volume_mm3 > 0.0, "flipped box must have positive volume")
	testing.expect(t, math.abs(m.volume_mm3 - 3200.0) < 1e-3, "flipped box must match the expected volume")
	testing.expect(t, !mesh_ensure_outward_winding(&m), "outward box must not be flipped again")
}

@(test)
test_repair_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	src := make_box_mesh(40, 20, 4, alloc)
	w := mesh_weld_vertices(&src, f64(1e-4), alloc)
	mesh_destroy(&src)

	testing.expect_value(t, len(w.vx), 8)
	rep := mesh_analyze_topology(&w)
	testing.expect_value(t, rep.components, 1)
	testing.expect(t, !mesh_ensure_outward_winding(&w), "welded box is already outward")
	mesh_destroy(&w)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// Portable non-finite f32 values without depending on library bit-pattern constants:
// float overflow yields +Inf, and Inf - Inf yields NaN.
repair_test_non_finite :: proc() -> (nan_v: f32, inf_v: f32) {
	huge: f32 = 3.0e38
	inf_v = huge * huge
	nan_v = inf_v - inf_v
	return
}

// Regression: NaN/Inf coordinates used to be rounded into the weld grid, minting bogus welded
// classes (and an out-of-range f64 -> i64 round). They must be rejected at the source instead.
@(test)
test_repair_non_finite_vertices_rejected :: proc(t: ^testing.T) {
	box := repair_test_box_tris(0, 0, 0, 10, 10, 10)
	nan_v, inf_v := repair_test_non_finite()

	src := make([][3][3]f32, 14, context.temp_allocator)
	for tri, i in box {
		src[i] = tri
	}
	nan_tri := box[0]
	nan_tri[1] = [3]f32{nan_v, 0, 0}
	src[12] = nan_tri
	inf_tri := box[1]
	inf_tri[2] = [3]f32{inf_v, inf_v, inf_v}
	src[13] = inf_tri

	m := mesh_from_triangles(src[:], context.allocator, false)
	defer mesh_destroy(&m)

	// The weld table must mark both poisoned vertices with the invalid sentinel.
	remap, uniq := repair_weld_indices(&m, f64(1e-4), context.temp_allocator)
	defer delete(remap, context.temp_allocator)
	testing.expect_value(t, uniq, 8)
	testing.expect_value(t, remap[12 * 3 + 1], REPAIR_INVALID_INDEX)
	testing.expect_value(t, remap[13 * 3 + 2], REPAIR_INVALID_INDEX)

	w := mesh_weld_vertices(&m)
	defer mesh_destroy(&w)

	// Both poisoned triangles (indices 12 and 13 of 14) are dropped; all 12 valid box faces survive.
	testing.expect_value(t, len(w.idx) / 3, 12)
	testing.expect_value(t, len(w.vx), 8)
	testing.expect(t, w.watertight, "dropping only the 2 extra poisoned triangles preserves the closed box")
	for i := 0; i < len(w.vx); i += 1 {
		px, py, pz := f64(w.vx[i]), f64(w.vy[i]), f64(w.vz[i])
		testing.expect(t, !math.is_nan(px) && !math.is_inf(px, 0), "welded positions must stay finite")
		testing.expect(t, !math.is_nan(py) && !math.is_inf(py, 0), "welded positions must stay finite")
		testing.expect(t, !math.is_nan(pz) && !math.is_inf(pz, 0), "welded positions must stay finite")
	}

	rep := mesh_analyze_topology(&w)
	testing.expect_value(t, rep.face_count, 12)
	testing.expect_value(t, rep.degenerate_tris, 0)
	testing.expect_value(t, rep.components, 1)
	testing.expect_value(t, rep.vertex_count, 8)
}

// Regression: a triangle that collapses to a point used to be counted as a face with zero edges,
// emitting a phantom extra component.
@(test)
test_repair_collapsed_triangle_no_phantom_component :: proc(t: ^testing.T) {
	box := repair_test_box_tris(0, 0, 0, 10, 10, 10)
	src := make([][3][3]f32, 13, context.temp_allocator)
	for tri, i in box {
		src[i] = tri
	}
	collapsed := [3]f32{0, 0, 0}
	src[12] = [3][3]f32{collapsed, collapsed, collapsed}

	m := mesh_from_triangles(src[:], context.allocator, false)
	defer mesh_destroy(&m)

	rep := mesh_analyze_topology(&m)
	testing.expect_value(t, rep.face_count, 12)
	testing.expect_value(t, rep.degenerate_tris, 1)
	testing.expect_value(t, rep.components, 1)
	testing.expect_value(t, rep.boundary_edges, 0)
	testing.expect_value(t, rep.non_manifold_edges, 0)
	testing.expect_value(t, rep.vertex_count, 8)
	testing.expect_value(t, rep.euler_chi, 2)
	testing.expect(t, rep.is_closed_manifold, "a collapsed triangle must not break the closed box")

	w := mesh_weld_vertices(&m)
	defer mesh_destroy(&w)
	testing.expect_value(t, len(w.idx) / 3, 12)
	testing.expect(t, w.watertight, "the collapsed triangle is dropped, not counted")
}

// Regression: winding parity was ignored, so a box with one reversed triangle still reported a
// closed manifold. Its three incident edges now land in `inconsistent_edges`.
@(test)
test_repair_single_reversed_triangle_parity :: proc(t: ^testing.T) {
	src := make_box_mesh(40, 20, 4)
	defer mesh_destroy(&src)
	w := mesh_weld_vertices(&src)
	defer mesh_destroy(&w)
	testing.expect(t, w.watertight, "pristine welded box must be watertight")

	pristine := mesh_analyze_topology(&w)
	testing.expect_value(t, pristine.inconsistent_edges, 0)
	testing.expect(t, pristine.is_closed_manifold, "pristine welded box must be a closed manifold")

	w.idx[1], w.idx[2] = w.idx[2], w.idx[1]
	rep := mesh_analyze_topology(&w)
	testing.expect_value(t, rep.face_count, 12)
	testing.expect_value(t, rep.unique_edge_count, 18)
	testing.expect_value(t, rep.boundary_edges, 0)
	testing.expect_value(t, rep.non_manifold_edges, 0)
	testing.expect_value(t, rep.inconsistent_edges, 3)
	testing.expect(t, !rep.is_closed_manifold, "one reversed triangle must break the manifold claim")

	ew := mesh_weld_vertices(&w)
	defer mesh_destroy(&ew)
	testing.expect(t, !ew.watertight, "inconsistent winding must not be watertight")
}

// Regression: coincident/duplicate faces survived welding and doubled edge counts.
@(test)
test_repair_duplicate_face_dedup :: proc(t: ^testing.T) {
	box := repair_test_box_tris(0, 0, 0, 10, 10, 10)
	src := make([][3][3]f32, 14, context.temp_allocator)
	for tri, i in box {
		src[i] = tri
	}
	src[12] = box[0] // exact duplicate
	src[13] = [3][3]f32{box[1][0], box[1][2], box[1][1]} // reversed duplicate

	m := mesh_from_triangles(src[:], context.allocator, false)
	defer mesh_destroy(&m)

	w := mesh_weld_vertices(&m)
	defer mesh_destroy(&w)
	testing.expect_value(t, len(w.idx) / 3, 12)
	testing.expect_value(t, len(w.vx), 8)
	testing.expect(t, w.watertight, "deduplicated box must stay watertight")
	testing.expect(t, math.abs(w.volume_mm3 - 1000.0) < 1e-3, "deduplicated box volume must be 1000 mm^3")

	rep := mesh_analyze_topology(&w)
	testing.expect_value(t, rep.face_count, 12)
	testing.expect_value(t, rep.unique_edge_count, 18)
	testing.expect_value(t, rep.components, 1)
	testing.expect(t, rep.is_closed_manifold, "deduplicated box must be a closed manifold")
}

// Regression: faces around a non-manifold edge were not all unioned into one component once the
// incidence count exceeded two.
@(test)
test_repair_non_manifold_three_face_union :: proc(t: ^testing.T) {
	e0 := [3]f32{0, 0, 0}
	e1 := [3]f32{10, 0, 0}
	fan := [3][3][3]f32{
		{e0, e1, [3]f32{0, 10, 0}},
		{e0, e1, [3]f32{0, -10, 0}},
		{e0, e1, [3]f32{0, 0, 10}},
	}

	m := mesh_from_triangles(fan[:], context.allocator, false)
	defer mesh_destroy(&m)

	rep := mesh_analyze_topology(&m)
	testing.expect_value(t, rep.face_count, 3)
	testing.expect_value(t, rep.vertex_count, 5)
	testing.expect_value(t, rep.unique_edge_count, 7)
	testing.expect_value(t, rep.non_manifold_edges, 1)
	testing.expect_value(t, rep.boundary_edges, 6)
	testing.expect_value(t, rep.components, 1)
	testing.expect(t, !rep.is_closed_manifold, "a 3-face fan is not a closed manifold")
}

// Regression: the whole mesh was flipped (or not flipped at all) based on one global signed
// volume, so two shells with opposite winding cancelled and were left broken.
@(test)
test_repair_multi_shell_opposite_winding :: proc(t: ^testing.T) {
	inverted := repair_test_box_tris(0, 0, 0, 10, 10, 10)
	upright := repair_test_box_tris(50, 0, 0, 10, 10, 10)
	both := make([][3][3]f32, 24, context.temp_allocator)
	for tri, i in inverted {
		both[i] = [3][3]f32{tri[0], tri[2], tri[1]}
	}
	for tri, i in upright {
		both[12 + i] = tri
	}

	m := mesh_from_triangles(both[:], context.allocator, true)
	defer mesh_destroy(&m)
	testing.expect(t, math.abs(m.volume_mm3) < 1e-6, "opposed shells must cancel before repair")

	testing.expect(t, mesh_ensure_outward_winding(&m), "the inverted shell must be flipped")
	testing.expect(t, math.abs(m.volume_mm3 - 2000.0) < 1e-3, "both shells must end up outward")

	rep := mesh_analyze_topology(&m)
	testing.expect_value(t, rep.components, 2)
	testing.expect_value(t, rep.inconsistent_edges, 0)
	testing.expect(t, rep.is_closed_manifold, "both shells stay closed after the per-shell flip")
	testing.expect(t, !mesh_ensure_outward_winding(&m), "already-outward shells must not flip again")
}
