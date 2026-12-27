package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Second-wave analytical parity tests for the exact f64 plane-solid splitter
// (bvh_plane_split.odin): oblique (30 deg / 60 deg) bisection of a vertical cylinder whose
// cross-section is an ellipse, volume conservation of a closed hollow box shell cut through the
// wall (outer square minus inner cavity, two cap loops), a plane that misses the solid entirely in
// both directions, and the edge-coincident diagonal slice x + y = 10 of the 10-cube whose plane
// runs exactly through two vertical box edges.
// Wiring: Exercises only split_mesh_by_plane / plane_split_result_destroy against meshes built by
// the psp2_ helpers below, so nothing here depends on a document, a solid, or a sibling splitter.
// Every case runs under a core:mem Tracking_Allocator to prove the splitter leaks nothing.

// ---------------------------------------------------------------------------------------------
// Local helpers (psp2_-prefixed, file private)
// ---------------------------------------------------------------------------------------------

// The 12 triangles of the axis-aligned box [lo, hi], outward wound, two per face. `flip` reverses
// every triangle so the same box can describe a cavity whose normals point into the void.
@(private = "file")
psp2_box_faces :: proc(lo, hi: [3]f32, flip: bool) -> [12][3][3]f32 {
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
	out: [12][3][3]f32
	for t in 0 ..< 12 {
		a := corners[faces[t * 3 + 0]]
		b := corners[faces[t * 3 + 1]]
		c := corners[faces[t * 3 + 2]]
		if flip {
			out[t] = [3][3]f32{a, c, b}
		} else {
			out[t] = [3][3]f32{a, b, c}
		}
	}
	return out
}

// Plain solid box [lo, hi].
@(private = "file")
psp2_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
	tris := psp2_box_faces(lo, hi, false)
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// Closed hollow shell: the outward outer box plus the reversed inner cavity box. Both shells are
// individually closed and manifold, so the result is watertight and its signed volume is the wall
// volume (outer minus cavity).
@(private = "file")
psp2_hollow_box_mesh :: proc(
	outer_lo, outer_hi, inner_lo, inner_hi: [3]f32,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 24, allocator)
	defer delete(tris)
	outer := psp2_box_faces(outer_lo, outer_hi, false)
	inner := psp2_box_faces(inner_lo, inner_hi, true)
	for tri in outer {
		append(&tris, tri)
	}
	for tri in inner {
		append(&tris, tri)
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// Right circular prism around the +Z axis, `segs` side facets, Z in [0, height], outward wound with
// a fan on each cap. The flat facet ring closes exactly, so the tessellation is watertight and its
// volume is the inscribed polygon area times the height.
@(private = "file")
psp2_cylinder_mesh :: proc(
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
psp2_expect_rel :: proc(t: ^testing.T, got, want, rel_tol: f64, what: string) {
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

// A half that the plane never touched must be reported as an empty, non-watertight mesh.
@(private = "file")
psp2_expect_empty_half :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, what: string) {
	testing.expectf(t, m.tri_count == 0, "%s must be empty, got %d triangles", what, m.tri_count)
	testing.expectf(t, len(m.idx) == 0, "%s must own no indices, got %d", what, len(m.idx))
	testing.expectf(t, m.volume_mm3 == 0.0, "%s must report zero volume, got %.9f", what, m.volume_mm3)
	testing.expectf(t, !m.watertight, "%s is empty, so it must not claim watertight", what)
}

// Wall volume below `z` for the 30-cube shell whose 20-cube cavity spans z in [5, 25]: full 900 per
// unit height outside the cavity, 500 per unit height where the cavity is open.
@(private = "file")
psp2_hollow_volume_below :: proc(z: f64) -> f64 {
	out: f64 = 900.0 * z
	if z > 5.0 {
		out -= 400.0 * (min(z, 25.0) - 5.0)
	}
	return out
}

// Leak gate for every case: called by the outer @(test) only after the case helper (and therefore
// all of its defers) has returned.
@(private = "file")
psp2_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, what: string) {
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%s leaked %d allocations",
		what,
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"%s saw %d bad frees",
		what,
		len(tracker.bad_free_array),
	)
}

// ---------------------------------------------------------------------------------------------
// 1. R=10, H=40 vertical cylinder cut by a plane tilted 30 deg and 60 deg from horizontal through
//    mid-height. Each section is an ellipse with semi-axes R and R / cos(angle), so the cap area is
//    pi * R * (R / cos(angle)). The plane stays inside the lateral surface for both tilts
//    (max |z - 20| = 10 * tan(60 deg) = 17.32 < 20), so no cap facet is clipped.
// ---------------------------------------------------------------------------------------------
@(private = "file")
psp2_oblique_cylinder_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	radius: f64 = 10.0
	height: f64 = 40.0
	segs: int = 128

	cyl := psp2_cylinder_mesh(segs, radius, height, alloc)
	defer mesh.mesh_destroy(&cyl)
	testing.expectf(
		t,
		cyl.tri_count == 4 * segs,
		"%d-segment cylinder must have %d triangles, got %d",
		segs,
		4 * segs,
		cyl.tri_count,
	)
	testing.expect(t, cyl.watertight, "cylinder tessellation must be watertight")

	// Two reference volumes: the smooth cylinder and the exact inscribed prism the splitter sees.
	cyl_vol := math.PI * radius * radius * height
	prism_vol := 0.5 * f64(segs) * radius * radius * math.sin(2.0 * math.PI / f64(segs)) * height

	for angle in ([2]f64{math.PI / 6.0, math.PI / 3.0}) {
		// Plane tilted `angle` from horizontal: its unit normal tilts the same angle off +Z.
		n := [3]f64{math.sin(angle), 0.0, math.cos(angle)}
		origin := [3]f64{0.0, 0.0, height * 0.5}
		res, ok := split_mesh_by_plane(&cyl, origin, n, 1e-7, alloc)
		deg := angle * 180.0 / math.PI
		testing.expectf(t, ok, "%.0f deg oblique cylinder split must succeed", deg)
		if ok {
			pos_vol := math.abs(res.pos.volume_mm3)
			neg_vol := math.abs(res.neg.volume_mm3)

			// Conservation against the analytic cylinder (chordal deficit is ~0.04% at 128 segs)
			// and bit-level agreement with the tessellation the splitter actually consumed.
			psp2_expect_rel(
				t,
				pos_vol + neg_vol,
				cyl_vol,
				5e-3,
				fmt.tprintf("%.0f deg half volume sum vs pi*R^2*H", deg),
			)
			psp2_expect_rel(
				t,
				pos_vol + neg_vol,
				prism_vol,
				1e-5,
				fmt.tprintf("%.0f deg half volume sum vs tessellated prism", deg),
			)
			// The plane passes through the axis midpoint, so the halves are mirror images.
			psp2_expect_rel(
				t,
				pos_vol,
				cyl_vol * 0.5,
				2e-2,
				fmt.tprintf("%.0f deg pos half volume", deg),
			)
			psp2_expect_rel(
				t,
				neg_vol,
				cyl_vol * 0.5,
				2e-2,
				fmt.tprintf("%.0f deg neg half volume", deg),
			)
			psp2_expect_rel(
				t,
				res.cut_area,
				math.PI * radius * (radius / math.cos(angle)),
				1.5e-2,
				fmt.tprintf("%.0f deg elliptic cap area", deg),
			)
			testing.expectf(
				t,
				res.cap_loops == 1,
				"%.0f deg elliptic cut must yield 1 cap loop, got %d",
				deg,
				res.cap_loops,
			)
			testing.expectf(
				t,
				res.pos.watertight,
				"%.0f deg pos half must be watertight (%d triangles)",
				deg,
				res.pos.tri_count,
			)
			testing.expectf(
				t,
				res.neg.watertight,
				"%.0f deg neg half must be watertight (%d triangles)",
				deg,
				res.neg.tri_count,
			)
		}
		plane_split_result_destroy(&res)
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Watertight 30-cube shell with a 20-cube cavity (wall volume 900*5 + 500*20 + 900*5 = 19000),
//    cut at mid-Z and at z = 8 where the cavity is already open. Both caps are an outer square with
//    a square hole: 900 - 400 = 500 mm^2 and two cap loops.
// ---------------------------------------------------------------------------------------------
@(private = "file")
psp2_hollow_shell_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	shell := psp2_hollow_box_mesh({0, 0, 0}, {30, 30, 30}, {5, 5, 5}, {25, 25, 25}, alloc)
	defer mesh.mesh_destroy(&shell)
	testing.expectf(t, shell.tri_count == 24, "hollow shell must have 24 triangles, got %d", shell.tri_count)
	testing.expect(t, shell.watertight, "hollow shell must be watertight")

	wall_vol := 30.0 * 30.0 * 30.0 - 20.0 * 20.0 * 20.0 // 19000
	cap_area := 30.0 * 30.0 - 20.0 * 20.0 // 500
	psp2_expect_rel(t, math.abs(shell.volume_mm3), wall_vol, 1e-6, "input hollow shell wall volume")

	n := [3]f64{0.0, 0.0, 1.0}
	for cut_z in ([2]f64{15.0, 8.0}) {
		origin := [3]f64{0.0, 0.0, cut_z}
		res, ok := split_mesh_by_plane(&shell, origin, n, 1e-7, alloc)
		testing.expectf(t, ok, "hollow shell split at z = %.1f must succeed", cut_z)
		if ok {
			pos_vol := math.abs(res.pos.volume_mm3)
			neg_vol := math.abs(res.neg.volume_mm3)
			// pos faces +Z (above the plane), neg faces -Z (below it).
			want_neg := psp2_hollow_volume_below(cut_z)
			want_pos := wall_vol - want_neg

			psp2_expect_rel(
				t,
				pos_vol + neg_vol,
				wall_vol,
				5e-3,
				fmt.tprintf("z = %.1f hollow half volume sum", cut_z),
			)
			psp2_expect_rel(
				t,
				pos_vol,
				want_pos,
				1e-6,
				fmt.tprintf("z = %.1f hollow pos half volume", cut_z),
			)
			psp2_expect_rel(
				t,
				neg_vol,
				want_neg,
				1e-6,
				fmt.tprintf("z = %.1f hollow neg half volume", cut_z),
			)
			psp2_expect_rel(
				t,
				res.cut_area,
				cap_area,
				1e-6,
				fmt.tprintf("z = %.1f hollow annulus cap area", cut_z),
			)
			testing.expectf(
				t,
				res.cap_loops == 2,
				"z = %.1f hollow cut must yield 2 cap loops (outer wall + cavity), got %d",
				cut_z,
				res.cap_loops,
			)
			testing.expectf(
				t,
				res.pos.watertight,
				"z = %.1f hollow pos half must be watertight (%d triangles)",
				cut_z,
				res.pos.tri_count,
			)
			testing.expectf(
				t,
				res.neg.watertight,
				"z = %.1f hollow neg half must be watertight (%d triangles)",
				cut_z,
				res.neg.tri_count,
			)
		}
		plane_split_result_destroy(&res)
	}
}

// ---------------------------------------------------------------------------------------------
// 3. A plane 10 mm above and 10 mm below the 10-cube must hand the entire mesh to one half and
//    leave the other empty, with no cut segments and no cap.
// ---------------------------------------------------------------------------------------------
@(private = "file")
psp2_passthrough_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	box := psp2_box_mesh({0, 0, 0}, {10, 10, 10}, alloc)
	defer mesh.mesh_destroy(&box)
	psp2_expect_rel(t, math.abs(box.volume_mm3), 1000.0, 1e-9, "input 10-cube volume")
	testing.expect(t, box.watertight, "input 10-cube must be watertight")

	n := [3]f64{0.0, 0.0, 1.0}

	// Plane above the cube: everything is below it, so pos must be empty.
	above_origin := [3]f64{0.0, 0.0, 20.0}
	above, above_ok := split_mesh_by_plane(&box, above_origin, n, 1e-7, alloc)
	testing.expect(t, above_ok, "plane 10 mm above the cube must split cleanly")
	psp2_expect_empty_half(t, &above.pos, "pos half of an above-the-cube plane")
	psp2_expect_rel(t, math.abs(above.neg.volume_mm3), 1000.0, 1e-9, "neg half keeps the whole cube")
	testing.expectf(
		t,
		above.neg.tri_count == 12,
		"neg half must keep all 12 triangles, got %d",
		above.neg.tri_count,
	)
	testing.expect(t, above.neg.watertight, "untouched neg half must stay watertight")
	testing.expect(t, above.cut_area == 0.0, "missed plane must report a zero cut area")
	testing.expectf(t, above.cut_segs == 0, "missed plane must find 0 cut segments, got %d", above.cut_segs)
	testing.expectf(t, above.cap_loops == 0, "missed plane must find 0 cap loops, got %d", above.cap_loops)
	plane_split_result_destroy(&above)

	// Plane below the cube: everything is above it, so neg must be empty.
	below_origin := [3]f64{0.0, 0.0, -20.0}
	below, below_ok := split_mesh_by_plane(&box, below_origin, n, 1e-7, alloc)
	testing.expect(t, below_ok, "plane 10 mm below the cube must split cleanly")
	psp2_expect_empty_half(t, &below.neg, "neg half of a below-the-cube plane")
	psp2_expect_rel(t, math.abs(below.pos.volume_mm3), 1000.0, 1e-9, "pos half keeps the whole cube")
	testing.expectf(
		t,
		below.pos.tri_count == 12,
		"pos half must keep all 12 triangles, got %d",
		below.pos.tri_count,
	)
	testing.expect(t, below.pos.watertight, "untouched pos half must stay watertight")
	testing.expect(t, below.cut_area == 0.0, "missed plane must report a zero cut area")
	testing.expectf(t, below.cut_segs == 0, "missed plane must find 0 cut segments, got %d", below.cut_segs)
	testing.expectf(t, below.cap_loops == 0, "missed plane must find 0 cap loops, got %d", below.cap_loops)
	plane_split_result_destroy(&below)
}

// ---------------------------------------------------------------------------------------------
// 4. Diagonal slice x + y = 10 of the 10-cube (origin {10,0,0}, normal {1,1,0}). The section is the
//    rectangle 10 wide by 10*sqrt(2) tall, so the cap area is 100*sqrt(2) and each half is exactly
//    500 mm^3. Note the plane runs exactly through the two vertical edges at (10,0,*) and (0,10,*),
//    which is the hardest coincidence for the segment chaining.
// ---------------------------------------------------------------------------------------------
@(private = "file")
psp2_diagonal_box_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	cube := psp2_box_mesh({0, 0, 0}, {10, 10, 10}, alloc)
	defer mesh.mesh_destroy(&cube)
	psp2_expect_rel(t, math.abs(cube.volume_mm3), 1000.0, 1e-9, "input 10-cube volume")
	testing.expect(t, cube.watertight, "input 10-cube must be watertight")

	origin := [3]f64{10.0, 0.0, 0.0}
	n := [3]f64{1.0, 1.0, 0.0}
	res, ok := split_mesh_by_plane(&cube, origin, n, 1e-7, alloc)
	defer plane_split_result_destroy(&res)
	testing.expect(t, ok, "diagonal x + y = 10 split of the 10-cube must succeed")
	if !ok {
		return
	}

	pos_vol := math.abs(res.pos.volume_mm3)
	neg_vol := math.abs(res.neg.volume_mm3)
	psp2_expect_rel(t, pos_vol, 500.0, 1e-6, "diagonal pos half volume")
	psp2_expect_rel(t, neg_vol, 500.0, 1e-6, "diagonal neg half volume")
	psp2_expect_rel(t, pos_vol + neg_vol, 1000.0, 1e-6, "diagonal half volume sum")
	psp2_expect_rel(
		t,
		res.cut_area,
		100.0 * math.sqrt(f64(2.0)),
		1e-6,
		"diagonal cap area (10 x 10*sqrt2)",
	)
	testing.expectf(t, res.cap_loops == 1, "diagonal cut must yield 1 cap loop, got %d", res.cap_loops)
	testing.expectf(
		t,
		res.pos.watertight,
		"diagonal pos half must be watertight (%d triangles)",
		res.pos.tri_count,
	)
	testing.expectf(
		t,
		res.neg.watertight,
		"diagonal neg half must be watertight (%d triangles)",
		res.neg.tri_count,
	)
}

// ---------------------------------------------------------------------------------------------
// Test entry points: each one owns the tracker, runs a case helper, and only then inspects the
// tracker, so every defer inside the helper has already released its allocation.
// ---------------------------------------------------------------------------------------------
@(test)
test_plane_split_oblique_cylinder_ellipse :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	psp2_oblique_cylinder_case(t, mem.tracking_allocator(&tracker))
	psp2_expect_no_leaks(t, &tracker, "oblique cylinder split")
	mem.tracking_allocator_destroy(&tracker)
	free_all(context.temp_allocator)
}

@(test)
test_plane_split_hollow_shell_conservation :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	psp2_hollow_shell_case(t, mem.tracking_allocator(&tracker))
	psp2_expect_no_leaks(t, &tracker, "hollow shell split")
	mem.tracking_allocator_destroy(&tracker)
	free_all(context.temp_allocator)
}

@(test)
test_plane_split_non_intersecting_passthrough :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	psp2_passthrough_case(t, mem.tracking_allocator(&tracker))
	psp2_expect_no_leaks(t, &tracker, "non-intersecting passthrough split")
	mem.tracking_allocator_destroy(&tracker)
	free_all(context.temp_allocator)
}

@(test)
test_plane_split_diagonal_box_symmetry :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	psp2_diagonal_box_case(t, mem.tracking_allocator(&tracker))
	psp2_expect_no_leaks(t, &tracker, "diagonal box split")
	mem.tracking_allocator_destroy(&tracker)
	free_all(context.temp_allocator)
}
