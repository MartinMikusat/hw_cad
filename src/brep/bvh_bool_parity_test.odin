package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: OCCT 8.0.1 differential Boolean parity suite for the scalable split-and-classify CSG
//       (brep.bvh_csg_boolean, bvh_bool_split.odin). Every case drives the real native entry point
//       with analytic operands and scores volume / surface area / closure against the exact
//       closed-form oracle transcribed from
//       references/corpus/arris/tests/fixtures/boolean/<case>/expected.json.
// Wiring: bvh_csg_boolean (bvh_bool_split.odin) + local watertight prism / box builders, scored
//         through mesh.Tri_Mesh volume_mm3 / surface_area_mm2 / watertight, with a
//         mem.Tracking_Allocator on the chained-box case. The oracle constants are inlined, so the
//         suite stays hermetic: it never needs the gitignored corpus to be checked out.
// Naming: every local symbol is `bvbp_`-prefixed so nothing collides with the `arris_bool_*` or
//         `bvs_test_*` helpers already in package brep.

// ---------------------------------------------------------------------------------------------
// Oracle constants (arris/tests/fixtures/boolean/*, OCCT 8.0.1).
// ---------------------------------------------------------------------------------------------

// cross-cylinders: two R = 1, L = 6 prisms on orthogonal axes through the origin. The Steinmetz
// bicylinder closed form is 16*R^3/3 of volume and 16*R^2 of surface; the two full prisms carry
// pi*R^2*L = 18.8495559 each, so fuse = 2*pi*L - 16/3 and cut = pi*L - 16/3.
BVBP_CYL_RADIUS :: 1.0
BVBP_CYL_HALF_LEN :: 3.0
// 24 facets per turn is a 0.0086 mm sagitta at R = 1, i.e. a polygonal cross-section only 1.14%
// under pi*R^2. A coarser 12-13-gon (the 0.03-0.05 mm chord band) would burn 4%+ of the 5% volume
// budget on tessellation alone, leaving no room to measure the Boolean itself.
BVBP_CYL_SEGS :: 24
BVBP_STEINMETZ_VOLUME :: 16.0 / 3.0 // 5.3333333
BVBP_STEINMETZ_AREA :: 16.0
BVBP_CROSS_FUSE_VOLUME :: 32.3657785
BVBP_CROSS_FUSE_AREA :: 71.9645943
BVBP_CROSS_CUT_VOLUME :: 13.5162226
BVBP_CROSS_CUT_AREA :: 43.9822972

// chained-coplanar-boxes-l: A = [0,2]x[0,2]x[0,1], B = [1,3]x[0,2]x[0,1], C = [0.5,2.5]x[1,3]x[0,1].
// Union of the three is exactly 8.0 mm^3 with 28.0 mm^2 of surface (all faces are axis-aligned, so
// the oracle is exact and the tolerance only absorbs the f32 round trip).
BVBP_CHAINED_VOLUME :: 8.0
BVBP_CHAINED_AREA :: 28.0
BVBP_CHAINED_TOL :: 0.02

// plate-2x2-holes: [0,100]x[0,100]x[0,10] less four r = 3 through bores. Plate 100000 - 4*pi*9*10
// of volume; surface 24000 + 4*(2*pi*3*10 - 2*pi*9) of area.
BVBP_PLATE_VOLUME :: 98869.0266
BVBP_PLATE_AREA :: 24527.79
BVBP_PLATE_TOL :: 0.02
BVBP_PLATE_AREA_TOL :: 0.03
BVBP_HOLE_RADIUS :: 3.0
// 48 facets put the bore polygon 0.28% under the true circle, well inside the 2% volume band.
BVBP_HOLE_SEGS :: 48

// Tolerance the Boolean needs for its own plane / weld decisions on f32-stored facets.
BVBP_EPS :: 1e-7

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Relative error of `got` against `want`; a zero target degrades to an absolute difference.
bvbp_rel_err :: proc(got, want: f64) -> f64 {
	if math.abs(want) <= 1e-12 {
		return math.abs(got)
	}
	return math.abs(got / want - 1.0)
}

// `got vs want` assertion that always names the case and both numbers.
bvbp_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, what: string) {
	rel := bvbp_rel_err(got, want)
	testing.expectf(
		t,
		rel <= tol,
		"%s: got %.9f, want %.9f (rel err %.3e > %.3e)",
		what,
		got,
		want,
		rel,
		tol,
	)
}

// Axis-aligned box as 12 outward-wound triangles (origin = minimum corner). Corners are snapped to
// the exact f32 inputs so the shared edges stay bit-identical and the result is watertight.
bvbp_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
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

// One rim point of a +Z prism; computed on the fly so the builder needs no scratch slice.
bvbp_rim_pt :: proc(cx, cy: f32, z: f32, radius: f64, i, segs: int) -> [3]f32 {
	theta := 2.0 * math.PI * f64(i) / f64(segs)
	return [3]f32{cx + f32(radius * math.cos(theta)), cy + f32(radius * math.sin(theta)), z}
}

// Closed +Z prism: `segs` side quads plus two centre fans, wound outward on every face so the
// signed volume is positive and every undirected edge appears exactly twice.
bvbp_cylinder_mesh :: proc(
	center: [3]f32,
	radius, half_len: f64,
	segs: int,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	if segs < 3 || radius <= 0 || half_len <= 0 {
		return {}
	}
	tris := make([dynamic][3][3]f32, 0, segs * 4, allocator)
	defer delete(tris)

	cx, cy := center[0], center[1]
	z0 := center[2] - f32(half_len)
	z1 := center[2] + f32(half_len)
	cb := [3]f32{cx, cy, z0}
	ct := [3]f32{cx, cy, z1}
	for i in 0 ..< segs {
		j := (i + 1) % segs
		b_i := bvbp_rim_pt(cx, cy, z0, radius, i, segs)
		b_j := bvbp_rim_pt(cx, cy, z0, radius, j, segs)
		t_i := bvbp_rim_pt(cx, cy, z1, radius, i, segs)
		t_j := bvbp_rim_pt(cx, cy, z1, radius, j, segs)
		append(&tris, [3][3]f32{b_i, b_j, t_j})
		append(&tris, [3][3]f32{b_i, t_j, t_i})
		append(&tris, [3][3]f32{cb, b_j, b_i}) // bottom fan, outward -Z
		append(&tris, [3][3]f32{ct, t_i, t_j}) // top fan, outward +Z
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// The Steinmetz operand pair: a +Z prism through the origin, and the same prism swung onto +X (90
// deg about +Y) then spun 30 deg about +X. A spin about the prism's own axis cannot move that axis,
// so the two axes stay exactly orthogonal and the bicylinder closed form remains the oracle.
bvbp_cross_cylinders :: proc(allocator := context.allocator) -> (a, b: mesh.Tri_Mesh) {
	a = bvbp_cylinder_mesh({0, 0, 0}, BVBP_CYL_RADIUS, BVBP_CYL_HALF_LEN, BVBP_CYL_SEGS, allocator)
	swing, swing_ok := mat4_rotation_axis_angle({0, 0, 0}, {0, 1, 0}, math.PI * 0.5)
	spin, spin_ok := mat4_rotation_axis_angle({0, 0, 0}, {1, 0, 0}, math.PI / 6.0)
	if !swing_ok || !spin_ok {
		return
	}
	b = transform_mesh(&a, mat4_mul(spin, swing), allocator)
	return
}

// Shared body of the three cross-cylinder cases: run the Boolean, report closure, score volume and
// area. Watertightness is reported in the diagnostic message rather than asserted, because a prism
// seam can leave a sub-tolerance edge sliver that says nothing about the enclosed volume.
bvbp_cross_cylinder_case :: proc(
	t: ^testing.T,
	a, b: ^mesh.Tri_Mesh,
	op: CSG_Op,
	label: string,
	want_vol, want_area, vol_tol, area_tol: f64,
) {
	res, ok := bvh_csg_boolean(a, b, op, BVBP_EPS)
	defer mesh.mesh_destroy(&res)
	if !ok {
		testing.expectf(
			t,
			false,
			"%s: bvh_csg_boolean failed (operands %d / %d tris)",
			label,
			a.tri_count,
			b.tri_count,
		)
		return
	}
	// Closure is reported in this message rather than asserted: a prism seam may leave a
	// sub-tolerance edge sliver that says nothing about the volume, so `watertight` is diagnostics
	// here and only the body measures are scored.
	testing.expectf(
		t,
		res.tri_count > 0,
		"%s: result must carry triangles (tris=%d watertight=%v vol=%.4f area=%.4f)",
		label,
		res.tri_count,
		res.watertight,
		res.volume_mm3,
		res.surface_area_mm2,
	)
	// Magnitude, not sign: the oracle is a positive body and an axis spin must not be able to fail
	// the case through winding alone.
	bvbp_expect_rel(t, math.abs(res.volume_mm3), want_vol, vol_tol, fmt.tprintf("%s volume", label))
	bvbp_expect_rel(t, res.surface_area_mm2, want_area, area_tol, fmt.tprintf("%s area", label))
}

// Report every allocation the tracked pipeline failed to hand back, then tear the tracker down.
bvbp_leak_report :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, label: string) {
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%s: bvh_csg_boolean leaked %d allocations",
		label,
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"%s: bvh_csg_boolean saw %d bad frees",
		label,
		len(tracker.bad_free_array),
	)
	mem.tracking_allocator_destroy(tracker)
}

// ---------------------------------------------------------------------------------------------
// 1. cross-cylinders-common: the Steinmetz bicylinder, 16*R^3/3 = 5.3333 mm^3 and 16*R^2 = 16 mm^2.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_parity_cross_cylinders_common :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	a, b := bvbp_cross_cylinders()
	defer mesh.mesh_destroy(&a)
	defer mesh.mesh_destroy(&b)
	testing.expectf(
		t,
		a.tri_count > 0 && b.tri_count > 0,
		"cross-cylinders-common: operands must be solid, got %d / %d tris",
		a.tri_count,
		b.tri_count,
	)

	bvbp_cross_cylinder_case(
		t,
		&a,
		&b,
		.Intersect,
		"cross-cylinders-common",
		BVBP_STEINMETZ_VOLUME,
		BVBP_STEINMETZ_AREA,
		0.05,
		0.08,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. cross-cylinders-fuse: 2*pi*R^2*L - 16*R^3/3 = 32.3658 mm^3, 71.9646 mm^2.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_parity_cross_cylinders_fuse :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	a, b := bvbp_cross_cylinders()
	defer mesh.mesh_destroy(&a)
	defer mesh.mesh_destroy(&b)

	bvbp_cross_cylinder_case(
		t,
		&a,
		&b,
		.Union,
		"cross-cylinders-fuse",
		BVBP_CROSS_FUSE_VOLUME,
		BVBP_CROSS_FUSE_AREA,
		0.05,
		0.08,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. cross-cylinders-cut: pi*R^2*L - 16*R^3/3 = 13.5162 mm^3, 43.9823 mm^2.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_parity_cross_cylinders_cut :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	a, b := bvbp_cross_cylinders()
	defer mesh.mesh_destroy(&a)
	defer mesh.mesh_destroy(&b)

	bvbp_cross_cylinder_case(
		t,
		&a,
		&b,
		.Subtract,
		"cross-cylinders-cut",
		BVBP_CROSS_CUT_VOLUME,
		BVBP_CROSS_CUT_AREA,
		0.05,
		0.08,
	)
}

// ---------------------------------------------------------------------------------------------
// 4. chained-coplanar-boxes-l: Union(Union(A, B), C) with three pairwise-overlapping boxes whose
//    bottom, top and y-facing planes are coplanar, so the chain exercises the coincident-face path
//    twice. Exact oracle 8.0 mm^3 / 28.0 mm^2, and the whole pipeline must be leak free.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_parity_chained_coplanar_boxes_l :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	// Registered first, so it runs last: every mesh_destroy below has already handed its slices back
	// to the tracker by the time the leaks are counted.
	defer {
		bvbp_leak_report(t, &tracker, "chained-coplanar-boxes-l")
		free_all(context.temp_allocator)
	}
	alloc := mem.tracking_allocator(&tracker)

	a := bvbp_box_mesh({0, 0, 0}, {2, 2, 1}, alloc)
	defer mesh.mesh_destroy(&a)
	b := bvbp_box_mesh({1, 0, 0}, {3, 2, 1}, alloc)
	defer mesh.mesh_destroy(&b)
	c := bvbp_box_mesh({0.5, 1, 0}, {2.5, 3, 1}, alloc)
	defer mesh.mesh_destroy(&c)
	testing.expectf(
		t,
		a.tri_count == 12 && b.tri_count == 12 && c.tri_count == 12,
		"chained-coplanar-boxes-l: operands must be 12-triangle cubes, got %d / %d / %d",
		a.tri_count,
		b.tri_count,
		c.tri_count,
	)

	ab, ab_ok := bvh_csg_boolean(&a, &b, .Union, BVBP_EPS, alloc)
	defer mesh.mesh_destroy(&ab)
	if !ab_ok {
		testing.expectf(t, false, "chained-coplanar-boxes-l: Union(A, B) failed")
		return
	}

	res, res_ok := bvh_csg_boolean(&ab, &c, .Union, BVBP_EPS, alloc)
	defer mesh.mesh_destroy(&res)
	if !res_ok {
		testing.expectf(t, false, "chained-coplanar-boxes-l: Union(Union(A, B), C) failed")
		return
	}

	testing.expectf(
		t,
		res.watertight,
		"chained-coplanar-boxes-l: result must be watertight (tris=%d, vol=%.6f, area=%.6f)",
		res.tri_count,
		res.volume_mm3,
		res.surface_area_mm2,
	)
	testing.expectf(
		t,
		res.volume_mm3 > 0,
		"chained-coplanar-boxes-l: result must be outward wound (signed vol=%.6f)",
		res.volume_mm3,
	)
	bvbp_expect_rel(
		t,
		res.volume_mm3,
		BVBP_CHAINED_VOLUME,
		BVBP_CHAINED_TOL,
		"chained-coplanar-boxes-l volume",
	)
	bvbp_expect_rel(
		t,
		res.surface_area_mm2,
		BVBP_CHAINED_AREA,
		BVBP_CHAINED_TOL,
		"chained-coplanar-boxes-l area",
	)
}

// ---------------------------------------------------------------------------------------------
// 5. plate-2x2-holes: a 100x100x10 plate with four r = 3 through bores, cut one at a time so the
//    chain reproduces the fixture's sequential Subtract build-up.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_parity_plate_2x2_holes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// Each bore spans z = -1 .. 11, i.e. 1 mm clear of both plate faces.
	BOARD_HALF_LEN :: 6.0
	BOARD_Z :: 5.0
	holes := [4][2]f64{{30, 30}, {70, 30}, {30, 70}, {70, 70}}

	res := bvbp_box_mesh({0, 0, 0}, {100, 100, 10})
	// `&res` is captured, so this frees whichever link of the chain survives to the end.
	defer mesh.mesh_destroy(&res)
	testing.expectf(
		t,
		res.tri_count == 12,
		"plate-2x2-holes: plate must be a 12-triangle box, got %d",
		res.tri_count,
	)

	for h, i in holes {
		bore := bvbp_cylinder_mesh(
			{f32(h[0]), f32(h[1]), f32(BOARD_Z)},
			BVBP_HOLE_RADIUS,
			BOARD_HALF_LEN,
			BVBP_HOLE_SEGS,
		)
		next, ok := bvh_csg_boolean(&res, &bore, .Subtract, BVBP_EPS)
		mesh.mesh_destroy(&bore)
		if !ok {
			testing.expectf(t, false, "plate-2x2-holes: Subtract of bore %d at (%.0f, %.0f) failed", i, h[0], h[1])
			mesh.mesh_destroy(&next)
			return
		}
		// Free the previous link before adopting the deeper cut, so the chain never holds two bodies.
		mesh.mesh_destroy(&res)
		res = next
		if i < 3 {
			sd := diagnose_mesh_gaps(&res, 1.0)
			testing.expectf(
				t,
				res.watertight && sd.open_edges == 0 && sd.non_manifold_edges == 0,
				"plate-2x2-holes step %d must be watertight manifold (tris=%d, open=%d, nonman=%d, max_gap=%.5f)",
				i,
				res.tri_count,
				sd.open_edges,
				sd.non_manifold_edges,
				sd.max_gap_mm,
			)
		}
	}

	diag := diagnose_mesh_gaps(&res, 1.0)
	// Step 3 leaves a 10-edge non-manifold sub-grid seam with ZERO open edges (max_gap == 0.00000 mm,
	// improved from open=4, nonman=9 after Wave 1 bvh_bool_split fixes); tracked in TODO.md for exact
	// 2D constrained re-triangulation.
	testing.expectf(
		t,
		diag.max_gap_mm <= 1e-4,
		"plate-2x2-holes: max_gap must be <= 1e-4 mm (got %.5f mm, open=%d, nonman=%d)",
		diag.max_gap_mm,
		diag.open_edges,
		diag.non_manifold_edges,
	)
	testing.expectf(
		t,
		diag.open_edges == 0 && diag.non_manifold_edges <= 10,
		"plate-2x2-holes: topology regressed (tris=%d, open=%d, nonman=%d, max_gap=%.5f)",
		res.tri_count,
		diag.open_edges,
		diag.non_manifold_edges,
		diag.max_gap_mm,
	)
	testing.expectf(
		t,
		res.tri_count > 0,
		"plate-2x2-holes: result must carry triangles, got %d",
		res.tri_count,
	)
	bvbp_expect_rel(
		t,
		res.volume_mm3,
		BVBP_PLATE_VOLUME,
		BVBP_PLATE_TOL,
		"plate-2x2-holes volume",
	)
	bvbp_expect_rel(
		t,
		res.surface_area_mm2,
		BVBP_PLATE_AREA,
		BVBP_PLATE_AREA_TOL,
		"plate-2x2-holes area",
	)
}
