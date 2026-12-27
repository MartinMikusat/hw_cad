package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Differential parity tests for the exact f64 plane-solid splitter (bvh_plane_split.odin):
// axis-aligned cube bisection, an oblique plane that slices a corner tetrahedron, a 64-segment
// cylinder cut straight across its axis, and a plate with a centered through hole that must yield
// two cap loops (outer square plus inner circular hole) without leaking.
// Wiring: Exercises only split_mesh_by_plane / plane_split_result_destroy against meshes built by
// the local helpers below (plus make_bolt_circle_plate_mesh), so the suite has no document or
// solid dependency.

// ---------------------------------------------------------------------------------------------
// Local helpers (bpst_-prefixed, file private)
// ---------------------------------------------------------------------------------------------

// Axis-aligned box from `lo` to `hi`, outward wound, two triangles per face.
@(private = "file")
bpst_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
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

// Right circular prism around the +Z axis, `segs` side facets, Z in [0, height], outward wound
// with a fan on each cap. The flat facet ring is closed by construction, so the tessellation is
// watertight and its volume is the inscribed polygon area times the height.
@(private = "file")
bpst_prism_mesh :: proc(
	segs: int,
	radius, height: f64,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	n := max(segs, 3)
	fh := f32(height)
	center_lo := [3]f32{0, 0, 0}
	center_hi := [3]f32{0, 0, fh}
	tris := make([dynamic][3][3]f32, 0, 4 * n, allocator)
	defer delete(tris)
	for i in 0 ..< n {
		a0 := 2.0 * math.PI * f64(i) / f64(n)
		a1 := 2.0 * math.PI * f64(i + 1) / f64(n)
		p0 := [3]f32{f32(radius * math.cos(a0)), f32(radius * math.sin(a0)), 0}
		p1 := [3]f32{f32(radius * math.cos(a1)), f32(radius * math.sin(a1)), 0}
		q0 := [3]f32{p0[0], p0[1], fh}
		q1 := [3]f32{p1[0], p1[1], fh}
		append(&tris, [3][3]f32{p0, p1, q1}) // side, outward normal
		append(&tris, [3][3]f32{p0, q1, q0})
		append(&tris, [3][3]f32{center_lo, p1, p0}) // bottom cap, -Z
		append(&tris, [3][3]f32{center_hi, q0, q1}) // top cap, +Z
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// Relative-error assertion that names the offending quantity on failure.
@(private = "file")
bpst_expect_rel :: proc(t: ^testing.T, got, want, rel_tol: f64, what: string) {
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
// 1. Bisect the 10-cube [0,10]^3 at z = 5: both halves must be closed 500 mm^3 prisms with one
//    100 mm^2 cap loop each.
// ---------------------------------------------------------------------------------------------
@(test)
test_plane_split_box_mid :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box := bpst_box_mesh({0, 0, 0}, {10, 10, 10})
	defer mesh.mesh_destroy(&box)
	testing.expectf(t, box.tri_count == 12, "box must have 12 triangles, got %d", box.tri_count)
	testing.expect(t, box.watertight, "input box must be watertight")

	res, ok := split_mesh_by_plane(&box, {0, 0, 5}, {0, 0, 1})
	defer plane_split_result_destroy(&res)
	testing.expect(t, ok, "mid-plane split of the 10-cube must succeed")
	if !ok {
		return
	}

	pos_vol := math.abs(res.pos.volume_mm3)
	neg_vol := math.abs(res.neg.volume_mm3)
	bpst_expect_rel(t, pos_vol, 500.0, 1e-3, "pos half volume")
	bpst_expect_rel(t, neg_vol, 500.0, 1e-3, "neg half volume")
	bpst_expect_rel(t, res.cut_area, 100.0, 1e-3, "cut area")
	testing.expectf(t, res.cap_loops == 1, "mid-plane cut must yield 1 cap loop, got %d", res.cap_loops)
	testing.expectf(
		t,
		res.pos.watertight,
		"pos half must be watertight (%d triangles)",
		res.pos.tri_count,
	)
	testing.expectf(
		t,
		res.neg.watertight,
		"neg half must be watertight (%d triangles)",
		res.neg.tri_count,
	)
}

// ---------------------------------------------------------------------------------------------
// 2. Oblique corner slice: the plane x + y + z = 26 (origin {10,10,6}, normal {1,1,1}) cuts a
//    right tetrahedron of legs 4,4,4 off the (10,10,10) corner, so the two volumes are exactly
//    4^3/6 = 10.666667 and 1000 - 10.666667.
// ---------------------------------------------------------------------------------------------
@(test)
test_plane_split_box_corner :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box := bpst_box_mesh({0, 0, 0}, {10, 10, 10})
	defer mesh.mesh_destroy(&box)
	testing.expect(t, box.watertight, "input cube must be watertight")

	res, ok := split_mesh_by_plane(&box, {10, 10, 6}, {1, 1, 1})
	defer plane_split_result_destroy(&res)
	testing.expect(t, ok, "oblique corner split of the 10-cube must succeed")
	if !ok {
		return
	}

	tetra := 4.0 * 4.0 * 4.0 / 6.0
	rest := 1000.0 - tetra
	pos_vol := math.abs(res.pos.volume_mm3)
	neg_vol := math.abs(res.neg.volume_mm3)

	// The plane's outward side faces the (10,10,10) corner, so pos is the tetrahedron.
	bpst_expect_rel(t, pos_vol, tetra, 1e-2, "corner tetrahedron volume")
	bpst_expect_rel(t, neg_vol, rest, 1e-2, "complement volume")
	bpst_expect_rel(t, pos_vol + neg_vol, 1000.0, 1e-3, "half volume sum")
	testing.expectf(
		t,
		res.pos.watertight,
		"tetrahedron half must be watertight (%d triangles)",
		res.pos.tri_count,
	)
	testing.expectf(
		t,
		res.neg.watertight,
		"complement half must be watertight (%d triangles)",
		res.neg.tri_count,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. Cylinder R=2, H=10 cut across its axis at z = 4: volumes 4*pi*4 and 4*pi*6, cap 4*pi, both
//    halves closed. The 64-facet prism inscribes the circle, so 2% covers the chordal deficit.
// ---------------------------------------------------------------------------------------------
@(test)
test_plane_split_cylinder_across :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cyl := bpst_prism_mesh(64, 2.0, 10.0)
	defer mesh.mesh_destroy(&cyl)
	testing.expectf(t, cyl.tri_count == 256, "64-segment prism must have 256 triangles, got %d", cyl.tri_count)
	testing.expect(t, cyl.watertight, "prism tessellation must be watertight")

	res, ok := split_mesh_by_plane(&cyl, {0, 0, 4}, {0, 0, 1})
	defer plane_split_result_destroy(&res)
	testing.expect(t, ok, "across-axis split of the cylinder must succeed")
	if !ok {
		return
	}

	pos_vol := math.abs(res.pos.volume_mm3)
	neg_vol := math.abs(res.neg.volume_mm3)
	bpst_expect_rel(t, neg_vol, 4.0 * math.PI * 4.0, 2e-2, "lower cylinder volume")
	bpst_expect_rel(t, pos_vol, 4.0 * math.PI * 6.0, 2e-2, "upper cylinder volume")
	bpst_expect_rel(t, res.cut_area, 4.0 * math.PI, 2e-2, "cylinder cut area")
	testing.expectf(t, res.cap_loops == 1, "cylinder cut must yield 1 cap loop, got %d", res.cap_loops)
	testing.expectf(
		t,
		res.pos.watertight,
		"upper half must be watertight (%d triangles)",
		res.pos.tri_count,
	)
	testing.expectf(
		t,
		res.neg.watertight,
		"lower half must be watertight (%d triangles)",
		res.neg.tri_count,
	)
}

// ---------------------------------------------------------------------------------------------
// 4. 20 x 20 x 10 plate with a centered r=3 through hole split at z = 5: the cap carries the
//    outer square and the inner circular hole as two loops, area 400 - pi*9, both halves stay
//    closed, and the whole pipeline is leak free under a tracking allocator.
// ---------------------------------------------------------------------------------------------
@(test)
test_plane_split_plate_with_hole_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expectf(
			t,
			len(tracker.allocation_map) == 0,
			"plane split of the plate leaked %d allocations",
			len(tracker.allocation_map),
		)
		testing.expectf(
			t,
			len(tracker.bad_free_array) == 0,
			"plane split of the plate saw %d bad frees",
			len(tracker.bad_free_array),
		)
		mem.tracking_allocator_destroy(&tracker)
		free_all(context.temp_allocator)
	}
	alloc := mem.tracking_allocator(&tracker)

	spec := Bolt_Circle_Plate_Spec {
		outer_w_mm       = 20.0,
		outer_h_mm       = 20.0,
		thickness_mm     = 10.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 0.0,
		hole_count       = 0,
		hole_r_mm        = 0.0,
		center_bore_r_mm = 3.0,
		start_angle_rad  = 0.0,
		segs             = 64,
	}
	plate, plate_err, plate_ok := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expectf(t, plate_ok, "20 x 20 x 10 plate with an r=3 bore must build: %s", plate_err)
	if !plate_ok {
		return
	}
	defer mesh.mesh_destroy(&plate)
	testing.expect(t, plate.watertight, "input plate must be watertight")

	res, ok := split_mesh_by_plane(&plate, {0, 0, 5}, {0, 0, 1}, 1e-7, alloc)
	defer plane_split_result_destroy(&res)
	testing.expect(t, ok, "mid-plane split of the holed plate must succeed")
	if !ok {
		return
	}

	// Outer square wall plus the inner bore wall are two disjoint contours on the cut plane.
	testing.expectf(
		t,
		res.cap_loops == 2,
		"holed plate cut must yield 2 cap loops (outer square + bore), got %d",
		res.cap_loops,
	)
	bpst_expect_rel(t, res.cut_area, 400.0 - math.PI * 9.0, 2e-2, "holed plate cut area")
	testing.expectf(
		t,
		res.pos.watertight,
		"upper plate half must be watertight (%d triangles)",
		res.pos.tri_count,
	)
	testing.expectf(
		t,
		res.neg.watertight,
		"lower plate half must be watertight (%d triangles)",
		res.neg.tri_count,
	)
}
