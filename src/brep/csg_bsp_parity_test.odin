package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Differential parity suite for the two Boolean engines in this package — the face-plane BSP
//       path (csg_boolean_mesh, csg.odin) and the scalable dual-BVH path (bvh_csg_boolean,
//       bvh_bool_split.odin). Every case drives BOTH engines on the same operands and scores them
//       against a closed-form oracle transcribed in the comment above each constant, plus a strict
//       engine-vs-engine agreement budget and a per-result closure check.
// Wiring: csg_boolean_mesh / bvh_csg_boolean + make_box / make_cylinder / solid_tessellate /
//         solid_destroy (primitives.odin), scored through mesh.Tri_Mesh volume_mm3 /
//         surface_area_mm2 / watertight and mesh.mesh_check_watertight, all allocated from one
//         mem.Tracking_Allocator so a leaked result mesh or a bad free fails the suite.
// Naming: every package-level symbol here carries the `cbp_` prefix so the suite cannot collide
//         with the rest of package brep; proc locals stay short but never shadow a package
//         identifier (in particular never shadow the mesh / math / mem / ir / fmt packages).

// ---------------------------------------------------------------------------------------------
// Oracle constants
// ---------------------------------------------------------------------------------------------

// Overlapping boxes: A = [0,10]^3, B = [4,14] x [3,13] x [2,12].
// The shared block is [4,10] x [3,10] x [2,10] = 6 x 7 x 8 = 336 mm^3, hence
// union = 1000 + 1000 - 336 = 1664 and A - B = 1000 - 336 = 664.
CBP_OVERLAP_COMMON_VOLUME :: 336.0
CBP_OVERLAP_UNION_VOLUME :: 1664.0
CBP_OVERLAP_CUT_VOLUME :: 664.0

// Surface areas from the same closed form. The part of A's boundary strictly inside B is its +x
// face (7 x 8 = 56) plus its +y face (6 x 8 = 48) plus its +z face (6 x 7 = 42) = 146 mm^2, and the
// part of B's boundary strictly inside A is the mirrored 146. So
// union = 600 + 600 - 2*146 = 908, A - B = (600 - 146) + 146 = 600, and the common block is
// 2*(6*7 + 7*8 + 8*6) = 292.
CBP_OVERLAP_UNION_AREA :: 908.0
CBP_OVERLAP_CUT_AREA :: 600.0
CBP_OVERLAP_COMMON_AREA :: 292.0

// Box minus through-cylinder: 20 x 20 x 10 box bored by R=3 through its full 10 mm height.
// The 4000 - pi*3^2*10 oracle is evaluated in the case body because it needs math.PI at runtime.

// Disjoint 10 mm cubes: A = [0,10]^3, B = [20,30] x [0,10] x [0,10]; ten mm of air between them, so
// neither volume nor any plane is shared: union = 2000 volume / 1200 area, A - B = 1000 / 600.
CBP_DISJOINT_BOX :: 10.0
CBP_DISJOINT_GAP :: 20.0
CBP_DISJOINT_UNION_VOLUME :: 2000.0
CBP_DISJOINT_UNION_AREA :: 1200.0
CBP_DISJOINT_CUT_VOLUME :: 1000.0
CBP_DISJOINT_CUT_AREA :: 600.0

// Chained L-prism: footprint {x 0..1, y 0..2} + {x 1..3, y 0..1} extruded 2 mm. Footprint area 4 and
// perimeter 10 give volume 4*2 = 8 and surface area 10*2 + 2*4 = 28.
CBP_CHAIN_VOLUME :: 8.0
CBP_CHAIN_AREA :: 28.0
// Stage one (A union B) is the same L prism with the y > 1 part of its left leg still missing:
// 1*1.5*2 + 2.5*1*2 - 0.5*1*2 = 3 + 5 - 1 = 7.
CBP_CHAIN_STAGE_VOLUME :: 7.0

// Cross-engine budget for results that are both exact polyhedra: two independent exact paths on one
// input must land far closer than this; 0.5% is the reviewed envelope for engine disagreement.
CBP_AGREE_TOL :: 0.005
// Looser budget for the curved case, where the inscribed cylinder polygon — not either engine —
// owns most of the residual error.
CBP_CURVE_TOL :: 0.01
// Segment count for the through-cylinder. 96 facets leave an inscribed-polygon area deficit of
// 1 - (n / (2*pi)) * sin(2*pi/n) = 0.07%, well inside CBP_CURVE_TOL.
CBP_CYLINDER_SEGMENTS :: 96
// Absolute zero for the empty-intersection contract.
CBP_EMPTY_EPS :: 1e-9

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Relative error of `got` against `want`; a zero target degrades to an absolute difference.
cbp_rel_err :: proc(got, want: f64) -> f64 {
	if math.abs(want) <= 1e-12 {
		return math.abs(got)
	}
	return math.abs(got / want - 1.0)
}

// `got vs want` assertion that always names the case and both numbers.
cbp_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, what: string) {
	rel := cbp_rel_err(got, want)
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

// Sagitta that makes the tessellator emit exactly `segs` facets around `radius`:
// 1 - chord/radius = cos(pi/segs) => a facet angle of 2*pi/segs.
cbp_chord_for_segments :: proc(radius: f64, segs: int) -> f64 {
	if !(radius > 0) || segs < 12 {
		return 0.05
	}
	return radius * (1.0 - math.cos(math.PI / f64(segs)))
}

// Axis-aligned box (origin = minimum corner) tessellated into a watertight Tri_Mesh.
cbp_box_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	size, origin: [3]f64,
	alloc: mem.Allocator,
) -> mesh.Tri_Mesh {
	s, err := make_box(doc, label, size[0], size[1], size[2], origin, alloc)
	if err.kind != .None {
		return {}
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, 0.05, alloc)
}

// +Z cylinder (origin = base centre) tessellated with exactly `segs` side facets.
cbp_cylinder_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	radius, height: f64,
	origin: [3]f64,
	segs: int,
	alloc: mem.Allocator,
) -> mesh.Tri_Mesh {
	s, err := make_cylinder(doc, label, radius, height, origin, alloc)
	if err.kind != .None {
		return {}
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, cbp_chord_for_segments(radius, segs), alloc)
}

// Closure contract shared by both engines: a nonempty result, outward winding (positive signed
// volume), the mesh's own watertight flag, and exact edge pairing on its welding grid.
cbp_expect_closed :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, label: string) {
	testing.expectf(t, m.tri_count > 0, "%s: result must carry triangles, got %d", label, m.tri_count)
	testing.expectf(
		t,
		m.watertight,
		"%s: result must be watertight (tris=%d, vol=%.6f)",
		label,
		m.tri_count,
		m.volume_mm3,
	)
	testing.expectf(
		t,
		m.volume_mm3 > 0,
		"%s: result must be outward wound (signed vol=%.6f)",
		label,
		m.volume_mm3,
	)
	testing.expectf(t, mesh.mesh_check_watertight(m), "%s: result must pair every edge", label)
}

// Ownership contract: nothing survives the case that ran, and no pointer was handed back to an
// allocator that never produced it.
cbp_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	for ptr, stats in tracker.allocation_map {
		testing.expectf(t, false, "leaked %d bytes at %v", stats.size, ptr)
	}
	testing.expectf(t, len(tracker.allocation_map) == 0, "case leaked %d allocations", len(tracker.allocation_map))
	testing.expectf(t, len(tracker.bad_free_array) == 0, "case saw %d bad frees", len(tracker.bad_free_array))
}

// Run one Boolean on BOTH engines, cross-check closure, the analytic oracle, and engine agreement.
// `want_area <= 0` skips the analytic area oracle for shapes whose closed-form area is not
// transcribed, but the engines are still compared on area.
cbp_parity_case :: proc(
	t: ^testing.T,
	a, b: ^mesh.Tri_Mesh,
	op: CSG_Op,
	label: string,
	want_vol, want_area, tol: f64,
	alloc: mem.Allocator,
) {
	bsp, bsp_err := csg_boolean_mesh(a, b, op, 1e-7, alloc)
	defer mesh.mesh_destroy(&bsp)
	bsp_ok := bsp_err.kind == .None
	testing.expectf(
		t,
		bsp_ok,
		"%s bsp: boolean failed (kind=%v): %s",
		label,
		bsp_err.kind,
		bsp_err.message,
	)

	bvh, bvh_ok := bvh_csg_boolean(a, b, op, 1e-7, alloc)
	defer mesh.mesh_destroy(&bvh)
	testing.expectf(
		t,
		bvh_ok,
		"%s bvh: boolean failed (tris=%d, vol=%.6f)",
		label,
		bvh.tri_count,
		bvh.volume_mm3,
	)

	if !bsp_ok || !bvh_ok {
		return
	}
	cbp_expect_closed(t, &bsp, fmt.tprintf("%s bsp", label))
	cbp_expect_closed(t, &bvh, fmt.tprintf("%s bvh", label))

	// Exact analytic oracle, on each engine independently.
	cbp_expect_rel(t, bsp.volume_mm3, want_vol, tol, fmt.tprintf("%s bsp volume", label))
	cbp_expect_rel(t, bvh.volume_mm3, want_vol, tol, fmt.tprintf("%s bvh volume", label))
	if want_area > 0 {
		cbp_expect_rel(t, bsp.surface_area_mm2, want_area, tol, fmt.tprintf("%s bsp area", label))
		cbp_expect_rel(t, bvh.surface_area_mm2, want_area, tol, fmt.tprintf("%s bvh area", label))
	}

	// Engine-vs-engine agreement, independent of the oracle.
	cbp_expect_rel(t, bvh.volume_mm3, bsp.volume_mm3, tol, fmt.tprintf("%s vol bvh vs bsp", label))
	if bsp.surface_area_mm2 > 0 && bvh.surface_area_mm2 > 0 {
		cbp_expect_rel(
			t,
			bvh.surface_area_mm2,
			bsp.surface_area_mm2,
			tol,
			fmt.tprintf("%s area bvh vs bsp", label),
		)
	}
}

// Empty-result contract: no triangles and no volume/area on either engine. The BSP path reports an
// empty mesh with `Error_Kind.None`; the dual-BVH path reports `ok == false` alongside a zero mesh.
cbp_expect_empty :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, label: string) {
	testing.expectf(t, m.tri_count == 0, "%s: result must be empty, got %d triangles", label, m.tri_count)
	testing.expectf(
		t,
		math.abs(m.volume_mm3) <= CBP_EMPTY_EPS,
		"%s: empty result must have zero volume, got %.9f",
		label,
		m.volume_mm3,
	)
	testing.expectf(
		t,
		math.abs(m.surface_area_mm2) <= CBP_EMPTY_EPS,
		"%s: empty result must have zero area, got %.9f",
		label,
		m.surface_area_mm2,
	)
}

// ---------------------------------------------------------------------------------------------
// Case bodies. Each owns every `defer` it needs, so the outer @(test) can inspect the tracking
// allocator only after the whole case has unwound.
// ---------------------------------------------------------------------------------------------

// Two overlapping offset boxes: Union, Intersect and Subtract against the exact polyhedral oracle.
cbp_run_overlapping_boxes :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "cbp_overlap", allocator = alloc)
	defer ir.document_destroy(&doc)

	a := cbp_box_mesh(&doc, "cbp_overlap_a", {10, 10, 10}, {0, 0, 0}, alloc)
	defer mesh.mesh_destroy(&a)
	b := cbp_box_mesh(&doc, "cbp_overlap_b", {10, 10, 10}, {4, 3, 2}, alloc)
	defer mesh.mesh_destroy(&b)
	testing.expectf(
		t,
		a.tri_count == 12 && b.tri_count == 12,
		"operands must be 12-triangle boxes, got %d and %d",
		a.tri_count,
		b.tri_count,
	)

	cases := [3]struct {
		op:   CSG_Op,
		name: string,
		vol:  f64,
		area: f64,
	}{
		{.Union, "union", CBP_OVERLAP_UNION_VOLUME, CBP_OVERLAP_UNION_AREA},
		{.Intersect, "intersect", CBP_OVERLAP_COMMON_VOLUME, CBP_OVERLAP_COMMON_AREA},
		{.Subtract, "subtract", CBP_OVERLAP_CUT_VOLUME, CBP_OVERLAP_CUT_AREA},
	}
	for item in cases {
		cbp_parity_case(
			t,
			&a,
			&b,
			item.op,
			fmt.tprintf("overlapping boxes %s", item.name),
			item.vol,
			item.area,
			CBP_AGREE_TOL,
			alloc,
		)
	}
}

// A R=3 through-bore in a 20 x 20 x 10 box: the hardest of the four cases for a face-plane splitter,
// because the cylinder wall has no plane shared with any box face.
cbp_run_box_minus_cylinder :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "cbp_box_cyl", allocator = alloc)
	defer ir.document_destroy(&doc)

	box := cbp_box_mesh(&doc, "cbp_box_cyl_box", {20, 20, 10}, {0, 0, 0}, alloc)
	defer mesh.mesh_destroy(&box)
	// Base at z = -1 and height 12 so both caps clear the box: a clean through-hole, no flush face.
	bore := cbp_cylinder_mesh(&doc, "cbp_box_cyl_bore", 3, 12, {10, 10, -1}, CBP_CYLINDER_SEGMENTS, alloc)
	defer mesh.mesh_destroy(&bore)
	testing.expectf(
		t,
		box.tri_count > 0 && bore.tri_count > 0,
		"operands must tessellate, got %d and %d triangles",
		box.tri_count,
		bore.tri_count,
	)
	// 96 facets, so the bore is the inscribed polygon rather than a true circle.
	testing.expectf(
		t,
		bore.tri_count >= 2 * CBP_CYLINDER_SEGMENTS,
		"bore must carry at least %d triangles, got %d",
		2 * CBP_CYLINDER_SEGMENTS,
		bore.tri_count,
	)

	// 20*20*10 - pi * 3^2 * 10 = 4000 - 90*pi.
	want_vol := 4000.0 - math.PI * 9.0 * 10.0
	cbp_parity_case(
		t,
		&box,
		&bore,
		.Subtract,
		"box minus through cylinder",
		want_vol,
		0,
		CBP_CURVE_TOL,
		alloc,
	)
}

// Disjoint cubes: Union and Subtract stay exact, and Intersect must be empty on both engines.
cbp_run_disjoint_boxes :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "cbp_disjoint", allocator = alloc)
	defer ir.document_destroy(&doc)

	a := cbp_box_mesh(&doc, "cbp_disjoint_a", {CBP_DISJOINT_BOX, CBP_DISJOINT_BOX, CBP_DISJOINT_BOX}, {0, 0, 0}, alloc)
	defer mesh.mesh_destroy(&a)
	b := cbp_box_mesh(
		&doc,
		"cbp_disjoint_b",
		{CBP_DISJOINT_BOX, CBP_DISJOINT_BOX, CBP_DISJOINT_BOX},
		{CBP_DISJOINT_GAP, 0, 0},
		alloc,
	)
	defer mesh.mesh_destroy(&b)
	testing.expectf(
		t,
		a.tri_count == 12 && b.tri_count == 12,
		"operands must be 12-triangle boxes, got %d and %d",
		a.tri_count,
		b.tri_count,
	)

	cbp_parity_case(
		t,
		&a,
		&b,
		.Union,
		"disjoint boxes union",
		CBP_DISJOINT_UNION_VOLUME,
		CBP_DISJOINT_UNION_AREA,
		CBP_AGREE_TOL,
		alloc,
	)
	cbp_parity_case(
		t,
		&a,
		&b,
		.Subtract,
		"disjoint boxes subtract",
		CBP_DISJOINT_CUT_VOLUME,
		CBP_DISJOINT_CUT_AREA,
		CBP_AGREE_TOL,
		alloc,
	)

	// Empty intersection: the BSP path returns a zero mesh and no error, the dual-BVH path returns
	// `false` with a zero-triangle mesh. Both must be clean (no error, no garbage triangles).
	bsp, bsp_err := csg_boolean_mesh(&a, &b, .Intersect, 1e-7, alloc)
	defer mesh.mesh_destroy(&bsp)
	testing.expectf(
		t,
		bsp_err.kind == .None,
		"disjoint intersect bsp: empty result must not be an error (kind=%v): %s",
		bsp_err.kind,
		bsp_err.message,
	)
	cbp_expect_empty(t, &bsp, "disjoint intersect bsp")

	bvh, bvh_ok := bvh_csg_boolean(&a, &b, .Intersect, 1e-7, alloc)
	defer mesh.mesh_destroy(&bvh)
	testing.expectf(t, !bvh_ok, "disjoint intersect bvh: an empty result must report ok == false")
	cbp_expect_empty(t, &bvh, "disjoint intersect bvh")
}

// (A union B) union C on three pairwise-overlapping boxes forming one L-shaped prism.
cbp_run_chained_union :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "cbp_chain", allocator = alloc)
	defer ir.document_destroy(&doc)

	// A = [0,1] x [0,1.5] x [0,2], B = [0.5,3] x [0,1] x [0,2], C = [0,1] x [0.5,2] x [0,2].
	// A and C overlap in y 0.5..1, A and B in x 0.5..1, B and C in [0.5,1] x [0.5,1]; their union
	// is exactly the L prism {x 0..1, y 0..2} + {x 1..3, y 0..1} tall 2, with coplanar outer faces
	// at z = 0 / z = 2 and x = 0 / x = 1.
	a := cbp_box_mesh(&doc, "cbp_chain_a", {1, 1.5, 2}, {0, 0, 0}, alloc)
	defer mesh.mesh_destroy(&a)
	b := cbp_box_mesh(&doc, "cbp_chain_b", {2.5, 1, 2}, {0.5, 0, 0}, alloc)
	defer mesh.mesh_destroy(&b)
	c := cbp_box_mesh(&doc, "cbp_chain_c", {1, 1.5, 2}, {0, 0.5, 0}, alloc)
	defer mesh.mesh_destroy(&c)
	testing.expectf(
		t,
		a.tri_count == 12 && b.tri_count == 12 && c.tri_count == 12,
		"operands must be 12-triangle boxes, got %d, %d and %d",
		a.tri_count,
		b.tri_count,
		c.tri_count,
	)

	// Stage one: A union B, on each engine independently.
	ab_bsp, ab_bsp_err := csg_boolean_mesh(&a, &b, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&ab_bsp)
	ab_bvh, ab_bvh_ok := bvh_csg_boolean(&a, &b, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&ab_bvh)
	testing.expectf(
		t,
		ab_bsp_err.kind == .None,
		"chain stage 1 bsp: union failed (kind=%v): %s",
		ab_bsp_err.kind,
		ab_bsp_err.message,
	)
	testing.expectf(t, ab_bvh_ok, "chain stage 1 bvh: union failed")
	if ab_bsp_err.kind != .None || !ab_bvh_ok {
		return
	}
	cbp_expect_closed(t, &ab_bsp, "chain stage 1 bsp")
	cbp_expect_closed(t, &ab_bvh, "chain stage 1 bvh")
	cbp_expect_rel(t, ab_bsp.volume_mm3, CBP_CHAIN_STAGE_VOLUME, CBP_AGREE_TOL, "chain stage 1 bsp volume")
	cbp_expect_rel(t, ab_bvh.volume_mm3, CBP_CHAIN_STAGE_VOLUME, CBP_AGREE_TOL, "chain stage 1 bvh volume")
	cbp_expect_rel(t, ab_bvh.volume_mm3, ab_bsp.volume_mm3, CBP_AGREE_TOL, "chain stage 1 vol bvh vs bsp")

	// Stage two: (A union B) union C, feeding each engine its own stage-one result.
	final_bsp, final_bsp_err := csg_boolean_mesh(&ab_bsp, &c, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&final_bsp)
	final_bvh, final_bvh_ok := bvh_csg_boolean(&ab_bvh, &c, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&final_bvh)
	testing.expectf(
		t,
		final_bsp_err.kind == .None,
		"chain stage 2 bsp: union failed (kind=%v): %s",
		final_bsp_err.kind,
		final_bsp_err.message,
	)
	testing.expectf(t, final_bvh_ok, "chain stage 2 bvh: union failed")
	if final_bsp_err.kind != .None || !final_bvh_ok {
		return
	}

	cbp_expect_closed(t, &final_bsp, "chain stage 2 bsp")
	cbp_expect_closed(t, &final_bvh, "chain stage 2 bvh")
	cbp_expect_rel(t, final_bsp.volume_mm3, CBP_CHAIN_VOLUME, CBP_AGREE_TOL, "chain bsp volume")
	cbp_expect_rel(t, final_bvh.volume_mm3, CBP_CHAIN_VOLUME, CBP_AGREE_TOL, "chain bvh volume")
	cbp_expect_rel(t, final_bsp.surface_area_mm2, CBP_CHAIN_AREA, CBP_AGREE_TOL, "chain bsp area")
	cbp_expect_rel(t, final_bvh.surface_area_mm2, CBP_CHAIN_AREA, CBP_AGREE_TOL, "chain bvh area")
	cbp_expect_rel(t, final_bvh.volume_mm3, final_bsp.volume_mm3, CBP_AGREE_TOL, "chain vol bvh vs bsp")
	cbp_expect_rel(
		t,
		final_bvh.surface_area_mm2,
		final_bsp.surface_area_mm2,
		CBP_AGREE_TOL,
		"chain area bvh vs bsp",
	)
}

// ---------------------------------------------------------------------------------------------
// 1. Two overlapping offset boxes: Union / Intersect / Subtract on both engines.
// ---------------------------------------------------------------------------------------------
@(test)
test_cbp_bsp_vs_bvh_overlapping_boxes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	cbp_run_overlapping_boxes(t, alloc)

	// Only now that every result mesh has been destroyed can ownership be judged.
	cbp_expect_no_leaks(t, &tracker)
	mem.tracking_allocator_destroy(&tracker)
}

// ---------------------------------------------------------------------------------------------
// 2. A R=3 through-bore in a 20 x 20 x 10 box on both engines, against 4000 - 90*pi.
// ---------------------------------------------------------------------------------------------
@(test)
test_cbp_bsp_vs_bvh_box_minus_cylinder :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	cbp_run_box_minus_cylinder(t, alloc)

	cbp_expect_no_leaks(t, &tracker)
	mem.tracking_allocator_destroy(&tracker)
}

// ---------------------------------------------------------------------------------------------
// 3. Cleanly disjoint cubes: Union = 2000, Subtract = 1000, Intersect = empty; both engines.
// ---------------------------------------------------------------------------------------------
@(test)
test_cbp_disjoint_boxes_all_ops :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	cbp_run_disjoint_boxes(t, alloc)

	cbp_expect_no_leaks(t, &tracker)
	mem.tracking_allocator_destroy(&tracker)
}

// ---------------------------------------------------------------------------------------------
// 4. Chained (A union B) union C forming an L prism of volume 8 and area 28, on both engines.
// ---------------------------------------------------------------------------------------------
@(test)
test_cbp_chained_three_box_union :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	cbp_run_chained_union(t, alloc)

	cbp_expect_no_leaks(t, &tracker)
	mem.tracking_allocator_destroy(&tracker)
}
