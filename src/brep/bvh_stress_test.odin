package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Stress and differential regression suite for the two scalable solid kernels:
//   * bvh_csg_boolean (bvh_bool_split.odin)   -- nested-cavity classification and a chained
//                                                 union/subtract pipeline under a tracking allocator.
//   * split_mesh_by_plane (bvh_plane_split.odin) -- a concave L-bracket sliced mid-height and a
//                                                  cylinder sliced by a 45-degree oblique plane.
// Wiring: Every case builds its own triangle mesh with the bvs_st_ helpers below, so the suite
// never touches the document/solid layer. All analytic targets are re-derived from the exact
// input geometry, never copied from a previous run.

// ---------------------------------------------------------------------------------------------
// Local helpers (bvs_st_-prefixed, file private)
// ---------------------------------------------------------------------------------------------

// Axis-aligned box `lo`..`hi`, outward wound, two triangles per face.
@(private = "file")
bvs_st_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
	corners := [8][3]f32{
		{lo[0], lo[1], lo[2]},
		{hi[0], lo[1], lo[2]},
		{hi[0], hi[1], lo[2]},
		{lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]},
		{hi[0], lo[1], hi[2]},
		{hi[0], hi[1], hi[2]},
		{lo[0], hi[1], hi[2]},
	}
	faces := [36]int{
		0, 3, 2, 0, 2, 1, // -z
		4, 5, 6, 4, 6, 7, // +z
		0, 1, 5, 0, 5, 4, // -y
		3, 7, 6, 3, 6, 2, // +y
		0, 4, 7, 0, 7, 3, // -x
		1, 2, 6, 1, 6, 5, // +x
	}
	tris := make([][3][3]f32, 12, allocator)
	defer delete(tris, allocator)
	for t in 0 ..< 12 {
		for k in 0 ..< 3 {
			tris[t][k] = corners[faces[t * 3 + k]]
		}
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// Right circular prism around the +Z axis with Z in [z0, z1], `segs` side facets, outward wound
// with a triangle fan on each cap. The facet ring is closed by construction, so the result is
// watertight and its volume is the inscribed polygon area times the height.
@(private = "file")
bvs_st_cyl_mesh :: proc(
	segs: int,
	radius, z0, z1: f64,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	n := max(segs, 3)
	fz0 := f32(z0)
	fz1 := f32(z1)
	center_lo := [3]f32{0, 0, fz0}
	center_hi := [3]f32{0, 0, fz1}
	tris := make([dynamic][3][3]f32, 0, 4 * n, allocator)
	defer delete(tris)
	for i in 0 ..< n {
		a0 := 2.0 * math.PI * f64(i) / f64(n)
		a1 := 2.0 * math.PI * f64(i + 1) / f64(n)
		p0 := [3]f32{f32(radius * math.cos(a0)), f32(radius * math.sin(a0)), fz0}
		p1 := [3]f32{f32(radius * math.cos(a1)), f32(radius * math.sin(a1)), fz0}
		q0 := [3]f32{p0[0], p0[1], fz1}
		q1 := [3]f32{p1[0], p1[1], fz1}
		append(&tris, [3][3]f32{p0, p1, q1}) // side, outward normal
		append(&tris, [3][3]f32{p0, q1, q0})
		append(&tris, [3][3]f32{center_lo, p1, p0}) // bottom cap, -Z
		append(&tris, [3][3]f32{center_hi, q0, q1}) // top cap, +Z
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// CCW L-bracket profile [(0,0),(60,0),(60,15),(15,15),(15,40),(0,40)] extruded from z = 0 to
// `height`. The concave hexagon (area 1275 mm^2) is partitioned into two CCW rectangles so the
// caps need no ear clipping, while the side walls follow the six profile edges.
@(private = "file")
bvs_st_lbracket_mesh :: proc(height: f64, allocator := context.allocator) -> mesh.Tri_Mesh {
	doc: ir.Document
	ir.document_init(&doc, "bvs_st_lbracket")
	defer ir.document_destroy(&doc)

	pts := [6][2]f64{{0, 0}, {60, 0}, {60, 15}, {15, 15}, {15, 40}, {0, 40}}
	loops := [1][][2]f64{pts[:]}
	m, _, err := extrude_profile_mesh(&doc, "lbracket", loops[:], height, 0.0, ir.DEFAULT_TOLERANCE, allocator)
	if err.kind != .None {
		return {}
	}
	return m
}

// Relative-error assertion that names the offending quantity on failure.
@(private = "file")
bvs_st_expect_rel :: proc(t: ^testing.T, got, want, rel_tol: f64, what: string) {
	rel := math.abs(got - want)
	if want != 0 {
		rel /= math.abs(want)
	}
	testing.expectf(
		t,
		rel <= rel_tol,
		"%s: got %.9f expected %.9f (rel err %.3e > %.3e)",
		what,
		got,
		want,
		rel,
		rel_tol,
	)
}

// ---------------------------------------------------------------------------------------------
// 1. Nested hollow shell: the 10-cube [0,10]^3 minus the fully contained 6-cube [2,8]^3. No pair
//    of triangles crosses, so the operator must classify purely by inside/outside: volume
//    1000 - 216 = 784 mm^3, area 600 + 216 = 816 mm^2, and the cavity keeps the solid closed.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_stress_nested_hollow_shell :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	outer := bvs_st_box_mesh({0, 0, 0}, {10, 10, 10})
	defer mesh.mesh_destroy(&outer)
	cavity := bvs_st_box_mesh({2, 2, 2}, {8, 8, 8})
	defer mesh.mesh_destroy(&cavity)

	testing.expectf(t, outer.watertight, "outer 10-cube must be watertight (%d tris)", outer.tri_count)
	testing.expectf(t, cavity.watertight, "inner 6-cube must be watertight (%d tris)", cavity.tri_count)
	bvs_st_expect_rel(t, outer.volume_mm3, 1000.0, 1e-6, "outer cube volume")
	bvs_st_expect_rel(t, cavity.volume_mm3, 216.0, 1e-6, "inner cube volume")

	res, ok := bvh_csg_boolean(&outer, &cavity, .Subtract)
	defer mesh.mesh_destroy(&res)
	testing.expect(t, ok, "nested hollow-shell Subtract must succeed")
	if !ok {
		return
	}

	vol := math.abs(res.volume_mm3)
	area := res.surface_area_mm2
	bvs_st_expect_rel(t, vol, 784.0, 1e-3, "hollow shell volume (1000 - 216)")
	bvs_st_expect_rel(t, area, 816.0, 1e-3, "hollow shell area (600 + 216)")
	testing.expectf(
		t,
		res.watertight,
		"nested cavity result must stay watertight (%d triangles, %v mm^3)",
		res.tri_count,
		vol,
	)
	testing.expectf(
		t,
		res.tri_count >= 24,
		"hollow shell must keep both shells, got %d triangles",
		res.tri_count,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. Concave L-bracket (area 1275, volume 12750) sliced at z = 5. The reflex corner at (15,15)
//    forces the cap loop to be a non-convex hexagon: one loop of 1275 mm^2 and two halves of
//    6375 mm^3 each, both closed.
// ---------------------------------------------------------------------------------------------
@(test)
test_plane_split_concave_l_bracket :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	lbr := bvs_st_lbracket_mesh(10.0)
	defer mesh.mesh_destroy(&lbr)

	testing.expectf(t, lbr.watertight, "L-bracket tessellation must be watertight (%d tris)", lbr.tri_count)
	bvs_st_expect_rel(t, lbr.volume_mm3, 12750.0, 1e-6, "L-bracket volume (1275 x 10)")

	res, ok := split_mesh_by_plane(&lbr, {0, 0, 5}, {0, 0, 1})
	defer plane_split_result_destroy(&res)
	testing.expect(t, ok, "mid-height split of the L-bracket must succeed")
	if !ok {
		return
	}

	bvs_st_expect_rel(t, res.cut_area, 1275.0, 1e-3, "L-shaped cut area")
	bvs_st_expect_rel(t, math.abs(res.pos.volume_mm3), 6375.0, 1e-3, "L-bracket pos half volume")
	bvs_st_expect_rel(t, math.abs(res.neg.volume_mm3), 6375.0, 1e-3, "L-bracket neg half volume")
	testing.expectf(t, res.cap_loops == 1, "L-shaped cut must yield 1 cap loop, got %d", res.cap_loops)
	testing.expectf(
		t,
		res.pos.watertight,
		"pos half of the L-bracket must be watertight (%d triangles)",
		res.pos.tri_count,
	)
	testing.expectf(
		t,
		res.neg.watertight,
		"neg half of the L-bracket must be watertight (%d triangles)",
		res.neg.tri_count,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. Cylinder R=5, H=20 (z = -10..10, 64 facets) sliced by the 45-degree plane y + z = 0 through
//    its centre. The cross-section is an ellipse with semi-axes 5 and 5*sqrt(2), so the exact
//    offset area is sqrt(2) * 25 * pi = 111.072 mm^2, and the halves must sum back to the solid.
// ---------------------------------------------------------------------------------------------
@(test)
test_plane_split_cylinder_45deg_ellipse :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cyl := bvs_st_cyl_mesh(64, 5.0, -10.0, 10.0)
	defer mesh.mesh_destroy(&cyl)

	testing.expectf(t, cyl.watertight, "cylinder tessellation must be watertight (%d tris)", cyl.tri_count)
	testing.expectf(t, cyl.tri_count == 256, "64-facet cylinder must have 256 triangles, got %d", cyl.tri_count)

	res, ok := split_mesh_by_plane(&cyl, {0, 0, 0}, {0, 1, 1})
	defer plane_split_result_destroy(&res)
	testing.expect(t, ok, "45-degree split of the cylinder must succeed")
	if !ok {
		return
	}

	// Exact smooth-cylinder ellipse area; the 64-facet ring inscribes it with a ~0.16% deficit.
	ellipse_area := math.sqrt(2.0) * 25.0 * math.PI
	bvs_st_expect_rel(t, res.cut_area, ellipse_area, 2e-2, "45-degree elliptical cut area")

	pos_vol := math.abs(res.pos.volume_mm3)
	neg_vol := math.abs(res.neg.volume_mm3)
	half_vol := math.abs(cyl.volume_mm3) * 0.5
	bvs_st_expect_rel(t, pos_vol, half_vol, 2e-2, "pos half cylinder volume")
	bvs_st_expect_rel(t, neg_vol, half_vol, 2e-2, "neg half cylinder volume")
	bvs_st_expect_rel(t, pos_vol + neg_vol, math.abs(cyl.volume_mm3), 1e-2, "half volume sum")
	testing.expectf(
		t,
		res.pos.watertight,
		"pos half of the cylinder must be watertight (%d triangles)",
		res.pos.tri_count,
	)
	testing.expectf(
		t,
		res.neg.watertight,
		"neg half of the cylinder must be watertight (%d triangles)",
		res.neg.tri_count,
	)
}

// ---------------------------------------------------------------------------------------------
// 4. Chained pipeline A + B + C - D on four overlapping boxes under a tracking allocator.
//    A = [0,4]x[0,2]x[0,2], B = [2,6]x[0,2]x[0,2], C = [0,2]x[0,4]x[0,2], D = [1,3]x[0.5,1.5]x[-1,3].
//    A + B spans [0,6]x[0,2]x[0,2] (24), adding C contributes only [0,2]x[2,4]x[0,2] (+8 -> 32),
//    and D removes [1,3]x[0.5,1.5]x[0,2] entirely (-4 -> 28). Every intermediate is checked so a
//    failing stage is named instead of hiding inside the final number.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_stress_chain_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expectf(
			t,
			len(tracker.allocation_map) == 0,
			"bvh stress chain leaked %d allocations",
			len(tracker.allocation_map),
		)
		testing.expectf(
			t,
			len(tracker.bad_free_array) == 0,
			"bvh stress chain saw %d bad frees",
			len(tracker.bad_free_array),
		)
		mem.tracking_allocator_destroy(&tracker)
		free_all(context.temp_allocator)
	}
	alloc := mem.tracking_allocator(&tracker)

	box_a := bvs_st_box_mesh({0, 0, 0}, {4, 2, 2}, alloc)
	defer mesh.mesh_destroy(&box_a)
	box_b := bvs_st_box_mesh({2, 0, 0}, {6, 2, 2}, alloc)
	defer mesh.mesh_destroy(&box_b)
	box_c := bvs_st_box_mesh({0, 0, 0}, {2, 4, 2}, alloc)
	defer mesh.mesh_destroy(&box_c)
	box_d := bvs_st_box_mesh({1, 0.5, -1}, {3, 1.5, 3}, alloc)
	defer mesh.mesh_destroy(&box_d)

	ab, ok_ab := bvh_csg_boolean(&box_a, &box_b, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&ab)
	testing.expect(t, ok_ab, "A + B must succeed")
	if !ok_ab {
		return
	}
	bvs_st_expect_rel(t, math.abs(ab.volume_mm3), 24.0, 1e-2, "A + B volume")

	abc, ok_abc := bvh_csg_boolean(&ab, &box_c, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&abc)
	testing.expect(t, ok_abc, "A + B + C must succeed")
	if !ok_abc {
		return
	}
	bvs_st_expect_rel(t, math.abs(abc.volume_mm3), 32.0, 1e-2, "A + B + C volume")

	abcd, ok_abcd := bvh_csg_boolean(&abc, &box_d, .Subtract, 1e-7, alloc)
	defer mesh.mesh_destroy(&abcd)
	testing.expect(t, ok_abcd, "A + B + C - D must succeed")
	if !ok_abcd {
		return
	}

	final_vol := math.abs(abcd.volume_mm3)
	bvs_st_expect_rel(t, final_vol, 28.0, 5e-3, "chain volume (32 - 4)")
	testing.expectf(
		t,
		abcd.watertight,
		"chained result must stay watertight (%d triangles, %v mm^3)",
		abcd.tri_count,
		final_vol,
	)
}
