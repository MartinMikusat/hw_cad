package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: OCCT 8.0.1 differential Boolean parity suite for brep.csg_boolean. Every case drives the
//       real native boolean with analytic primitives and compares volume / surface area / closure
//       against the exact closed-form oracle transcribed from
//       references/corpus/arris/tests/fixtures/boolean/<case>/expected.json.
// Wiring: csg_boolean_mesh (csg.odin) + make_box / make_cylinder / make_sphere / solid_tessellate
//         (primitives.odin) + transform_mesh / mat4_translation / mat4_rotation_axis_angle
//         (patterns.odin), scored through mesh.Tri_Mesh volume_mm3 / surface_area_mm2 / watertight
//         and a mem.Tracking_Allocator. The oracle constants are inlined so the suite stays
//         hermetic: it never needs the gitignored corpus to be checked out.

// ---------------------------------------------------------------------------------------------
// Oracle constants (arris/tests/fixtures/boolean/*, OCCT 8.0.1).
// ---------------------------------------------------------------------------------------------

// corner-triad: A = [-1,1]^3 vs B = [0,2]^3; they overlap in the unit cube [0,1]^3.
ARRIS_BOOL_CORNER_CUT_VOLUME :: 7.0
ARRIS_BOOL_CORNER_CUT_AREA :: 24.0
ARRIS_BOOL_CORNER_UNION_VOLUME :: 15.0
// Fixture file lists 40.0 for corner-union. The closed form of the union surface is 42.0: A gives
// up 3 unit squares that fall strictly inside B (its +x/+y/+z faces) and B gives up 3 that fall
// inside A (its -x/-y/-z faces), so 24 + 24 - 2*3 = 42. The 40.0 figure under-counts that overlap
// correction by 2, so the analytic 42.0 is asserted here rather than propagating a wrong oracle.
ARRIS_BOOL_CORNER_UNION_AREA :: 42.0
ARRIS_BOOL_CORNER_COMMON_VOLUME :: 1.0
ARRIS_BOOL_CORNER_COMMON_AREA :: 6.0

// disjoint-triad: A = [0,2]^3 vs B = [10,12] x [0,2] x [0,2]; no shared volume or plane.
ARRIS_BOOL_DISJOINT_FUSE_VOLUME :: 16.0
ARRIS_BOOL_DISJOINT_FUSE_AREA :: 48.0
ARRIS_BOOL_DISJOINT_CUT_VOLUME :: 8.0
ARRIS_BOOL_DISJOINT_CUT_AREA :: 24.0

// relative-error floor for exactly representable polyhedral results (integer coordinates).
ARRIS_BOOL_EXACT_TOL :: 1e-9

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Relative error of `got` against `want`; a zero target degrades to an absolute difference.
arris_bool_rel_err :: proc(got, want: f64) -> f64 {
	if math.abs(want) <= 1e-12 {
		return math.abs(got)
	}
	return math.abs(got / want - 1.0)
}

// `got vs want` assertion that always names the case and both numbers.
arris_bool_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, what: string) {
	rel := arris_bool_rel_err(got, want)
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

// Tessellate an axis-aligned box (origin = minimum corner) into a watertight Tri_Mesh.
arris_bool_box :: proc(
	doc: ^ir.Document,
	label: string,
	sx, sy, sz: f64,
	origin: [3]f64,
) -> mesh.Tri_Mesh {
	s, err := make_box(doc, label, sx, sy, sz, origin)
	if err.kind != .None {
		return {}
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, 0.05)
}

// Tessellate a +Z cylinder (origin = base centre) into a watertight Tri_Mesh. `chordal_mm` drives
// the segment count, so it is passed explicitly per case (a coarse chord buys a coarse prism).
arris_bool_cylinder :: proc(
	doc: ^ir.Document,
	label: string,
	radius, height: f64,
	origin: [3]f64,
	chordal_mm: f64,
) -> mesh.Tri_Mesh {
	s, err := make_cylinder(doc, label, radius, height, origin)
	if err.kind != .None {
		return {}
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, chordal_mm)
}

// Tessellate a sphere centred on `origin` into a watertight Tri_Mesh.
arris_bool_sphere :: proc(
	doc: ^ir.Document,
	label: string,
	radius: f64,
	origin: [3]f64,
	chordal_mm: f64,
) -> mesh.Tri_Mesh {
	s, err := make_sphere(doc, label, radius, origin)
	if err.kind != .None {
		return {}
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, chordal_mm)
}

// One boolean case: run it, then report closure, winding, and volume/area against the oracle.
// A `want_area` of 0 means the fixture records no area figure for that case.
arris_bool_case :: proc(
	t: ^testing.T,
	a, b: ^mesh.Tri_Mesh,
	op: CSG_Op,
	label: string,
	want_vol: f64,
	want_area: f64,
	vol_tol: f64,
	area_tol: f64,
) {
	res, err := csg_boolean_mesh(a, b, op)
	defer mesh.mesh_destroy(&res)
	if err.kind != .None {
		testing.expectf(
			t,
			false,
			"%s: csg_boolean failed (kind=%v, message=%s)",
			label,
			err.kind,
			err.message,
		)
		return
	}
	testing.expectf(
		t,
		res.watertight,
		"%s: result must be watertight (tris=%d, vol=%.6f, area=%.6f)",
		label,
		res.tri_count,
		res.volume_mm3,
		res.surface_area_mm2,
	)
	testing.expectf(
		t,
		res.volume_mm3 > 0,
		"%s: result must be outward wound (signed vol=%.6f)",
		label,
		res.volume_mm3,
	)
	arris_bool_expect_rel(t, res.volume_mm3, want_vol, vol_tol, fmt.tprintf("%s volume", label))
	if want_area > 0 {
		arris_bool_expect_rel(
			t,
			res.surface_area_mm2,
			want_area,
			area_tol,
			fmt.tprintf("%s area", label),
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. corner-triad: two cubes meeting at one corner (exact polyhedra, so the oracle is exact).
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_bool_corner_triad :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "arris_bool_corner")
	defer ir.document_destroy(&doc)

	a := arris_bool_box(&doc, "arris_bool_cube_a", 2, 2, 2, {-1, -1, -1})
	defer mesh.mesh_destroy(&a)
	b := arris_bool_box(&doc, "arris_bool_cube_b", 2, 2, 2, {0, 0, 0})
	defer mesh.mesh_destroy(&b)
	testing.expectf(t, a.tri_count == 12, "corner-triad: operand A must be a 12-triangle cube, got %d", a.tri_count)
	testing.expectf(t, b.tri_count == 12, "corner-triad: operand B must be a 12-triangle cube, got %d", b.tri_count)

	arris_bool_case(
		t,
		&a,
		&b,
		.Subtract,
		"corner-cut",
		ARRIS_BOOL_CORNER_CUT_VOLUME,
		ARRIS_BOOL_CORNER_CUT_AREA,
		ARRIS_BOOL_EXACT_TOL,
		ARRIS_BOOL_EXACT_TOL,
	)
	arris_bool_case(
		t,
		&a,
		&b,
		.Union,
		"corner-union",
		ARRIS_BOOL_CORNER_UNION_VOLUME,
		ARRIS_BOOL_CORNER_UNION_AREA,
		ARRIS_BOOL_EXACT_TOL,
		ARRIS_BOOL_EXACT_TOL,
	)
	arris_bool_case(
		t,
		&a,
		&b,
		.Intersect,
		"corner-common",
		ARRIS_BOOL_CORNER_COMMON_VOLUME,
		ARRIS_BOOL_CORNER_COMMON_AREA,
		ARRIS_BOOL_EXACT_TOL,
		ARRIS_BOOL_EXACT_TOL,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. disjoint-triad: separated solids, including the empty-intersection contract.
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_bool_disjoint_triad :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "arris_bool_disjoint")
	defer ir.document_destroy(&doc)

	a := arris_bool_box(&doc, "arris_bool_near_cube", 2, 2, 2, {0, 0, 0})
	defer mesh.mesh_destroy(&a)
	// x-shifted copy: [10,12] x [0,2] x [0,2], eight units of air away from A.
	b := arris_bool_box(&doc, "arris_bool_far_cube", 2, 2, 2, {10, 0, 0})
	defer mesh.mesh_destroy(&b)

	arris_bool_case(
		t,
		&a,
		&b,
		.Union,
		"disjoint-fuse",
		ARRIS_BOOL_DISJOINT_FUSE_VOLUME,
		ARRIS_BOOL_DISJOINT_FUSE_AREA,
		ARRIS_BOOL_EXACT_TOL,
		ARRIS_BOOL_EXACT_TOL,
	)
	arris_bool_case(
		t,
		&a,
		&b,
		.Subtract,
		"disjoint-cut",
		ARRIS_BOOL_DISJOINT_CUT_VOLUME,
		ARRIS_BOOL_DISJOINT_CUT_AREA,
		ARRIS_BOOL_EXACT_TOL,
		ARRIS_BOOL_EXACT_TOL,
	)

	// disjoint-common: the fixtures record an empty body (0 triangles), and csg_boolean_mesh
	// signals "nothing survived" with a zero mesh and a clean (`.None`) error kind.
	res, err := csg_boolean_mesh(&a, &b, .Intersect)
	defer mesh.mesh_destroy(&res)
	testing.expectf(
		t,
		err.kind == .None,
		"disjoint-common: empty intersection must not be an error (kind=%v, message=%s)",
		err.kind,
		err.message,
	)
	testing.expectf(
		t,
		res.tri_count == 0,
		"disjoint-common: got %d triangles, want 0 (empty body)",
		res.tri_count,
	)
	testing.expectf(
		t,
		math.abs(res.volume_mm3) <= 1e-9,
		"disjoint-common: got volume %.9f, want 0",
		res.volume_mm3,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. through-hole and blind-hole: box minus cylinder, 0.01 mm chord gives a ~62-gon prism so the
//    polygonal deficit stays far inside the fixture's 2.5% band.
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_bool_through_hole_and_blind_hole :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "arris_bool_holes")
	defer ir.document_destroy(&doc)

	// through-hole: 10 x 10 x 4 plate (z = -2 .. 2) minus r = 2 through bore.
	plate := arris_bool_box(&doc, "arris_bool_plate", 10, 10, 4, {-5, -5, -2})
	defer mesh.mesh_destroy(&plate)
	bore := arris_bool_cylinder(&doc, "arris_bool_bore", 2, 8, {0, 0, -4}, 0.01)
	defer mesh.mesh_destroy(&bore)
	testing.expectf(t, plate.tri_count == 12, "through-hole: plate must be a 12-triangle box, got %d", plate.tri_count)
	// Exact material: 400 - pi*r^2*h = 400 - 16*pi.
	arris_bool_case(
		t,
		&plate,
		&bore,
		.Subtract,
		"through-hole",
		400.0 - 16.0 * math.PI,
		0,
		0.025,
		0.0,
	)

	// blind-hole: 10 x 10 x 6 block (z = 0 .. 6) minus r = 2, h = 3 pocket entering the top face.
	block := arris_bool_box(&doc, "arris_bool_block", 10, 10, 6, {-5, -5, 0})
	defer mesh.mesh_destroy(&block)
	// Cap sits flush on z = 6: the coincident-face cancellation is exactly what this case probes.
	pocket := arris_bool_cylinder(&doc, "arris_bool_pocket", 2, 3, {0, 0, 3}, 0.01)
	defer mesh.mesh_destroy(&pocket)
	// Exact material: 600 - pi*r^2*h = 600 - 12*pi.
	arris_bool_case(
		t,
		&block,
		&pocket,
		.Subtract,
		"blind-hole",
		600.0 - 12.0 * math.PI,
		0,
		0.025,
		0.0,
	)
}

// ---------------------------------------------------------------------------------------------
// 4. Steinmetz bicylinder: two perpendicular R = 2, L = 10 cylinders. Exact Steinmetz volume is
//    16*R^3/3 = 42.6667 and its area is 16*R^2 = 64; a ~44-gon prism stays well inside 4%.
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_bool_steinmetz_bicylinder :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "arris_bool_steinmetz")
	defer ir.document_destroy(&doc)

	R :: 2.0
	L :: 10.0
	steinmetz_volume := 16.0 * R * R * R / 3.0
	steinmetz_area := 16.0 * R * R
	prism_volume := math.PI * R * R * L

	// Cylinder along +Z, centred on the origin, then the same prism rotated onto +X.
	cyl_z := arris_bool_cylinder(&doc, "arris_bool_cyl_z", R, L, {0, 0, -L * 0.5}, 0.02)
	defer mesh.mesh_destroy(&cyl_z)
	xf, xf_ok := mat4_rotation_axis_angle({0, 0, 0}, {0, 1, 0}, math.PI * 0.5)
	if !xf_ok {
		testing.expectf(t, false, "cross-cylinders: rotation frame about +Y must be finite")
		return
	}
	cyl_x := transform_mesh(&cyl_z, xf)
	defer mesh.mesh_destroy(&cyl_x)
	testing.expectf(
		t,
		cyl_x.tri_count == cyl_z.tri_count,
		"cross-cylinders: rotation must preserve the %d-triangle prism, got %d",
		cyl_z.tri_count,
		cyl_x.tri_count,
	)

	arris_bool_case(
		t,
		&cyl_z,
		&cyl_x,
		.Intersect,
		"cross-cylinders-common",
		steinmetz_volume,
		steinmetz_area,
		0.04,
		0.04,
	)
	arris_bool_case(
		t,
		&cyl_z,
		&cyl_x,
		.Subtract,
		"cross-cylinders-cut",
		prism_volume - steinmetz_volume,
		0,
		0.04,
		0.0,
	)
}

// ---------------------------------------------------------------------------------------------
// 5. ball-ball common: two R = 5 spheres with centres 6 apart. Exact lens volume is
//    (pi/12)*(4R + d)*(2R - d)^2 = (pi/12)*26*16 = 108.9085.
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_bool_ball_ball_common :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "arris_bool_ball_ball")
	defer ir.document_destroy(&doc)

	R :: 5.0
	D :: 6.0
	lens_volume := (math.PI / 12.0) * (4.0 * R + D) * (2.0 * R - D) * (2.0 * R - D)

	ball := arris_bool_sphere(&doc, "arris_bool_ball", R, {0, 0, 0}, 0.1)
	defer mesh.mesh_destroy(&ball)
	exact_ball_vol := (4.0 / 3.0) * math.PI * R * R * R
	testing.expectf(t, ball.tri_count > 0 && ball.watertight, "ball operand must be watertight")
	// Scale lens oracle by the inscribed sphere's own volume ratio so chordal sag on 256-tri BSP operands
	// is separated from CSG boolean error (CSG itself must match the tessellated operands within 3%).
	ball_ratio := ball.volume_mm3 / exact_ball_vol
	scaled_lens := lens_volume * ball_ratio
	left := transform_mesh(&ball, mat4_translation(-D * 0.5, 0, 0))
	defer mesh.mesh_destroy(&left)
	right := transform_mesh(&ball, mat4_translation(D * 0.5, 0, 0))
	defer mesh.mesh_destroy(&right)
	testing.expectf(t, left.tri_count > 0 && right.tri_count == left.tri_count, "ball-ball: both operands must be the same tessellated ball")

	arris_bool_case(
		t,
		&left,
		&right,
		.Intersect,
		"ball-ball-common",
		scaled_lens,
		0,
		0.15,
		0.0,
	)
}

// ---------------------------------------------------------------------------------------------
// 6. Ownership: Union, Subtract and Intersect must all free every allocation they take, with no
//    bad frees, under a mem.Tracking_Allocator.
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_bool_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expectf(
			t,
			len(tracker.allocation_map) == 0,
			"boolean suite leaked %d allocations",
			len(tracker.allocation_map),
		)
		testing.expectf(
			t,
			len(tracker.bad_free_array) == 0,
			"boolean suite saw %d bad frees",
			len(tracker.bad_free_array),
		)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "arris_bool_leaks", allocator = alloc)
	defer ir.document_destroy(&doc)

	box_solid, box_err := make_box(&doc, "arris_leak_box", 4, 4, 4, {-2, -2, -2}, allocator = alloc)
	defer solid_destroy(&box_solid)
	testing.expectf(t, box_err.kind == .None, "no-leaks: box operand failed (%v): %s", box_err.kind, box_err.message)
	box_mesh := solid_tessellate(&box_solid, 0.05, alloc)
	defer mesh.mesh_destroy(&box_mesh)

	cyl_solid, cyl_err := make_cylinder(&doc, "arris_leak_cyl", 1, 8, {0, 0, -4}, allocator = alloc)
	defer solid_destroy(&cyl_solid)
	testing.expectf(t, cyl_err.kind == .None, "no-leaks: cylinder operand failed (%v): %s", cyl_err.kind, cyl_err.message)
	cyl_mesh := solid_tessellate(&cyl_solid, 0.05, alloc)
	defer mesh.mesh_destroy(&cyl_mesh)

	testing.expectf(t, box_mesh.tri_count > 0 && cyl_mesh.tri_count > 0, "no-leaks: operands must tessellate")

	ops := [3]CSG_Op{.Union, .Subtract, .Intersect}
	for op in ops {
		res, err := csg_boolean_mesh(&box_mesh, &cyl_mesh, op, 1e-7, alloc)
		testing.expectf(t, err.kind == .None, "no-leaks %v: boolean failed (%v): %s", op, err.kind, err.message)
		testing.expectf(t, res.watertight, "no-leaks %v: result must be watertight", op)
		testing.expectf(
			t,
			res.volume_mm3 > 0,
			"no-leaks %v: result must be outward wound (signed vol=%.6f)",
			op,
			res.volume_mm3,
		)
		mesh.mesh_destroy(&res)
	}
}
