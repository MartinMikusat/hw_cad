package brep

import "core:fmt"
import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Extend the OCCT 8.0.1 differential Boolean parity suite to hard CURVED-surface
//       intersections by driving brep.bvh_csg_boolean (bvh_bool_split.odin) instead of the
//       face-plane BSP path: a rotated-box corner cut on a high-resolution sphere, a tee junction
//       of two unequal cylinders, and the adversarial case of a sphere tangent to the inner wall of
//       a bore. The split-and-classify pipeline has no BSP depth limit, so 1,000+ triangle operands
//       are in scope.
// Wiring: bvh_csg_boolean (bvh_bool_split.odin) + make_box / make_cylinder / make_sphere /
//         solid_tessellate / circle_segments_for_chord (primitives.odin) + transform_mesh /
//         mat4_rotation_axis_angle (patterns.odin), scored through mesh.Tri_Mesh volume_mm3 /
//         surface_area_mm2 / tri_count. Oracle constants are inlined so the suite stays hermetic:
//         it never reads references/ or any other corpus file.

// ---------------------------------------------------------------------------------------------
// Oracle constants (arris/tests/fixtures/boolean/*, OCCT 8.0.1 + closed form).
// ---------------------------------------------------------------------------------------------

// ball-corner-cut: R=2 sphere at the origin minus the rotated box [0.6,-0.7,0.3]..[5,5,5].
ABE_BALL_CORNER_VOLUME :: 30.71598614
ABE_BALL_CORNER_AREA :: 52.57252075

// tee-unequal-cut: R=1 L=6 main cylinder minus the r=0.6 H=3 +X branch.
ABE_TEE_VOLUME :: 17.77207461
ABE_TEE_AREA :: 47.32626682

// ball-in-bore-cut: R=2 H=6 cylinder minus the R=2 sphere at (0,0,3), tangent along the equator.
// Closed form: pi*R^2*H - (4/3)*pi*R^3 = 41.88790205 and 2*pi*R*(R+H) + 4*pi*R^2 = 150.79644737.
ABE_BORE_VOLUME :: 41.88790205
ABE_BORE_AREA :: 150.79644737

// Facet densities. A primitive takes a sagitta, not a segment count, so the requested facet
// density is converted back into the chord that reproduces it exactly.
ABE_BALL_CORNER_CHORD :: 0.008
ABE_TEE_SEGMENTS :: 48
ABE_BORE_SEGMENTS :: 64
ABE_BORE_CHORD :: 0.02

// ---------------------------------------------------------------------------------------------
// Helpers (owned by this file: the `abe_` prefix keeps the shared brep package collision free)
// ---------------------------------------------------------------------------------------------

// Relative error of `got` against `want`; a zero target degrades to an absolute difference.
abe_rel_err :: proc(got, want: f64) -> f64 {
	if math.abs(want) <= 1e-12 {
		return math.abs(got)
	}
	return math.abs(got / want - 1.0)
}

// `got vs want` assertion that always names the case and both numbers.
abe_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, what: string) {
	rel := abe_rel_err(got, want)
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

// Sagitta that makes circle_segments_for_chord() return exactly `segs` facets on `radius`:
// ratio = 1 - chord/R = cos(pi/segs) => theta = 2*pi/segs => n = ceil(2*pi/theta) = segs.
abe_chord_for_segments :: proc(radius: f64, segs: int) -> f64 {
	if !(radius > 0) || segs < 12 {
		return 0.05
	}
	return radius * (1.0 - math.cos(math.PI / f64(segs)))
}

// Tessellate an axis-aligned box (origin = minimum corner) into a watertight Tri_Mesh.
abe_box_mesh :: proc(doc: ^ir.Document, label: string, size, origin: [3]f64) -> mesh.Tri_Mesh {
	s, err := make_box(doc, label, size[0], size[1], size[2], origin)
	if err.kind != .None {
		return {}
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s)
}

// Tessellate a +Z cylinder (origin = base centre) with a `segs`-facet cross-section.
abe_cylinder_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	radius, height: f64,
	origin: [3]f64,
	segs: int,
) -> mesh.Tri_Mesh {
	s, err := make_cylinder(doc, label, radius, height, origin)
	if err.kind != .None {
		return {}
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, abe_chord_for_segments(radius, segs))
}

// Tessellate a sphere centred on `origin` with the given chordal sagitta.
abe_sphere_mesh :: proc(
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

// Rigid copy of `src` rotated by `angle_rad` about `axis` through `origin`. The source mesh stays
// with the caller (it keeps its own defer), so chained rotations never alias one allocation.
abe_rotate :: proc(
	src: ^mesh.Tri_Mesh,
	origin, axis: [3]f64,
	angle_rad: f64,
) -> mesh.Tri_Mesh {
	xf, ok := mat4_rotation_axis_angle(origin, axis, angle_rad)
	if !ok {
		return {}
	}
	return transform_mesh(src, xf)
}

// ---------------------------------------------------------------------------------------------
// 1. ball-corner-cut: R=2 sphere minus a box spanning one octant, rotated 12 deg about (1,1,1).
//    The box only clips a corner cap, so the result must stay close in area and lose ~2.8 mm^3.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_parity_ball_corner_cut :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "abe_ball_corner_cut")
	defer ir.document_destroy(&doc)

	ball := abe_sphere_mesh(&doc, "abe_ball_corner_sphere", 2.0, {0, 0, 0}, ABE_BALL_CORNER_CHORD)
	defer mesh.mesh_destroy(&ball)
	testing.expectf(
		t,
		ball.tri_count > 300,
		"ball-corner-cut: R=2 sphere at chord %v must be finely tessellated, got %d triangles",
		ABE_BALL_CORNER_CHORD,
		ball.tri_count,
	)
	if ball.tri_count == 0 {
		return
	}

	raw_box := abe_box_mesh(&doc, "abe_ball_corner_box", {4.4, 5.7, 4.7}, {0.6, -0.7, 0.3})
	defer mesh.mesh_destroy(&raw_box)
	cut_box := abe_rotate(&raw_box, {0, 0, 0}, {1, 1, 1}, math.to_radians(12.0))
	defer mesh.mesh_destroy(&cut_box)
	testing.expectf(
		t,
		cut_box.tri_count == 12,
		"ball-corner-cut: rotated cutter must stay a 12-triangle box, got %d",
		cut_box.tri_count,
	)
	if cut_box.tri_count == 0 {
		return
	}

	res, ok := bvh_csg_boolean(&ball, &cut_box, .Subtract)
	defer mesh.mesh_destroy(&res)
	testing.expect(t, ok, "ball-corner-cut: bvh_csg_boolean Subtract must succeed")
	if !ok {
		return
	}
	testing.expectf(
		t,
		res.tri_count > 0,
		"ball-corner-cut: result must emit triangles, got %d",
		res.tri_count,
	)
	vol := math.abs(res.volume_mm3)
	testing.expectf(
		t,
		vol > 0,
		"ball-corner-cut: result must carry positive volume, got %v mm^3",
		vol,
	)
	abe_expect_rel(t, vol, ABE_BALL_CORNER_VOLUME, 0.03, "ball-corner-cut volume")
	abe_expect_rel(
		t,
		res.surface_area_mm2,
		ABE_BALL_CORNER_AREA,
		0.05,
		"ball-corner-cut area",
	)
}

// ---------------------------------------------------------------------------------------------
// 2. tee-unequal-cut: R=1 L=6 main cylinder along Z minus an r=0.6 H=3 branch pointing +X, tilted
//    30 deg about (1,0,0). The branch crosses the main wall, so the cut is a curved saddle.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_parity_tee_unequal_cut :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "abe_tee_unequal_cut")
	defer ir.document_destroy(&doc)

	// R=1, L=6 centred on the origin: the primitive is base-origin +Z, so it starts at z=-3.
	main := abe_cylinder_mesh(&doc, "abe_tee_main", 1.0, 6.0, {0, 0, -3}, ABE_TEE_SEGMENTS)
	defer mesh.mesh_destroy(&main)
	testing.expectf(
		t,
		main.tri_count > 0,
		"tee-unequal-cut: main cylinder must tessellate, got %d triangles",
		main.tri_count,
	)
	if main.tri_count == 0 {
		return
	}

	// Branch: r=0.6, H=3 from the origin along +Z, then Y+90 turns +Z into +X, then the +X-axis
	// rotation of the case specification.
	raw_branch := abe_cylinder_mesh(&doc, "abe_tee_branch", 0.6, 3.0, {0, 0, 0}, ABE_TEE_SEGMENTS)
	defer mesh.mesh_destroy(&raw_branch)
	along_x := abe_rotate(&raw_branch, {0, 0, 0}, {0, 1, 0}, math.PI / 2.0)
	defer mesh.mesh_destroy(&along_x)
	branch := abe_rotate(&along_x, {0, 0, 0}, {1, 0, 0}, math.to_radians(30.0))
	defer mesh.mesh_destroy(&branch)
	testing.expectf(
		t,
		branch.tri_count > 0,
		"tee-unequal-cut: branch cylinder must survive its two rotations, got %d triangles",
		branch.tri_count,
	)
	if branch.tri_count == 0 {
		return
	}

	res, ok := bvh_csg_boolean(&main, &branch, .Subtract)
	defer mesh.mesh_destroy(&res)
	testing.expect(t, ok, "tee-unequal-cut: bvh_csg_boolean Subtract must succeed")
	if !ok {
		return
	}
	testing.expectf(
		t,
		res.tri_count > 0,
		"tee-unequal-cut: result must emit triangles, got %d",
		res.tri_count,
	)
	vol := math.abs(res.volume_mm3)
	testing.expectf(
		t,
		vol > 0,
		"tee-unequal-cut: result must carry positive volume, got %v mm^3",
		vol,
	)
	abe_expect_rel(t, vol, ABE_TEE_VOLUME, 0.04, "tee-unequal-cut volume")
	abe_expect_rel(t, res.surface_area_mm2, ABE_TEE_AREA, 0.06, "tee-unequal-cut area")
}

// ---------------------------------------------------------------------------------------------
// 3. ball-in-bore-cut: R=2 H=6 cylinder minus an R=2 sphere at (0,0,3). The sphere is inscribed
//    and tangent to the bore wall along its whole equator, which is the worst case for
//    classification (the two surfaces touch without crossing). The pipeline must terminate with a
//    positive-volume mesh, not crash, hang or emit a degenerate shell.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_parity_ball_in_bore_cut :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "abe_ball_in_bore_cut")
	defer ir.document_destroy(&doc)

	bore := abe_cylinder_mesh(&doc, "abe_bore_cylinder", 2.0, 6.0, {0, 0, 0}, ABE_BORE_SEGMENTS)
	defer mesh.mesh_destroy(&bore)
	testing.expectf(
		t,
		bore.tri_count > 0,
		"ball-in-bore-cut: bore cylinder must tessellate, got %d triangles",
		bore.tri_count,
	)
	if bore.tri_count == 0 {
		return
	}

	ball := abe_sphere_mesh(&doc, "abe_bore_sphere", 2.0, {0, 0, 3}, ABE_BORE_CHORD)
	defer mesh.mesh_destroy(&ball)
	testing.expectf(
		t,
		ball.tri_count > 0,
		"ball-in-bore-cut: R=2 sphere must tessellate, got %d triangles",
		ball.tri_count,
	)
	if ball.tri_count == 0 {
		return
	}

	res, ok := bvh_csg_boolean(&bore, &ball, .Subtract)
	defer mesh.mesh_destroy(&res)
	testing.expect(t, ok, "ball-in-bore-cut: bvh_csg_boolean Subtract must succeed")
	if !ok {
		return
	}
	testing.expectf(
		t,
		res.tri_count > 0,
		"ball-in-bore-cut: tangent cut must still emit triangles, got %d",
		res.tri_count,
	)
	vol := math.abs(res.volume_mm3)
	area := math.abs(res.surface_area_mm2)
	vol_rel := abe_rel_err(vol, ABE_BORE_VOLUME)
	area_rel := abe_rel_err(area, ABE_BORE_AREA)
	fmt.printfln(
		"ball-in-bore-cut: tris=%d vol=%.9f (oracle %.9f, rel err %.6e) area=%.9f (oracle %.9f, rel err %.6e)",
		res.tri_count,
		vol,
		ABE_BORE_VOLUME,
		vol_rel,
		area,
		ABE_BORE_AREA,
		area_rel,
	)
	testing.expectf(
		t,
		vol > 0,
		"ball-in-bore-cut: result must carry positive volume, got %v mm^3",
		vol,
	)
	testing.expectf(
		t,
		vol_rel <= 0.08,
		"ball-in-bore-cut volume: got %.9f, want %.9f (rel err %.6e > 8%%), tris=%d",
		vol,
		ABE_BORE_VOLUME,
		vol_rel,
		res.tri_count,
	)
	testing.expectf(
		t,
		area > 0,
		"ball-in-bore-cut: result must carry positive surface area, got %v mm^2",
		area,
	)
}
