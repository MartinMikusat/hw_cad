package mesh

import "core:fmt"
import "core:math"
import "core:mem"
import "core:testing"

// Role: Analytical parity, symmetry and zero-leak coverage for the dual-BVH clash detector
//       (interference.odin) and the nearest-surface / sampled-deviation queries (sdf.odin).
// Wiring: Complements interference_test.odin and sdf_test.odin. Every package-level helper is
//         `isp_`-prefixed so nothing can collide inside package mesh, and every owning `defer`
//         lives inside a helper proc: the outer @(test) bodies own no storage of their own, so the
//         Tracking_Allocator assertions run strictly after all meshes, trees and hit buffers are
//         released.

// ---------------------------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------------------------

// Leak-free reduction of an Interference_Result: the hit buffer is the only owned storage, so the
// snapshot only needs the flag, the pair count and the truncation state.
isp_clash :: struct {
	intersects: bool,
	pairs:      int,
	truncated:  bool,
}

isp_clash_snapshot :: proc(r: Interference_Result) -> isp_clash {
	return isp_clash {
		intersects = r.intersects,
		pairs = len(r.pairs),
		truncated = r.truncated,
	}
}

// One interference query, released with the exact allocator the result was created with before the
// snapshot is handed back. `a` and `b` are never translated; only `b` sits at `offset_b`.
isp_query :: proc(
	a: ^Tri_Mesh,
	ba: ^BVH,
	b: ^Tri_Mesh,
	bb: ^BVH,
	offset_b: [3]f32,
	max_pairs: int,
	tol: f32,
	alloc: mem.Allocator,
) -> isp_clash {
	res := bvh_interference(ba, a, bb, b, offset_b, max_pairs, tol, alloc)
	out := isp_clash_snapshot(res)
	interference_destroy(&res)
	return out
}

// Same relative placement in both operand orders: `b` sits at `offset_b` forward, and `a` sits at
// `-offset_b` in reverse (a rigid translation of the whole scene, so the answer must be identical).
// A disagreement is a genuine symmetry bug rather than a different configuration.
isp_query_both :: proc(
	a: ^Tri_Mesh,
	ba: ^BVH,
	b: ^Tri_Mesh,
	bb: ^BVH,
	offset_b: [3]f32,
	max_pairs: int,
	tol: f32,
	alloc: mem.Allocator,
) -> (
	fwd: isp_clash,
	rev: isp_clash,
) {
	fwd = isp_query(a, ba, b, bb, offset_b, max_pairs, tol, alloc)
	flipped := [3]f32{-offset_b[0], -offset_b[1], -offset_b[2]}
	rev = isp_query(b, bb, a, ba, flipped, max_pairs, tol, alloc)
	return
}

isp_expect_clash :: proc(t: ^testing.T, got: isp_clash, want: bool, label: string) {
	testing.expectf(t, got.intersects == want, "%s: intersects must be %v", label, want)
	// `pairs` and `intersects` are derived from the same buffer, so they can never disagree.
	testing.expectf(t, (got.pairs > 0) == want, "%s: %d reported pairs must agree with intersects=%v", label, got.pairs, want)
	testing.expectf(t, !got.truncated, "%s: a generous max_pairs must never truncate", label)
}

isp_expect_near :: proc(t: ^testing.T, got, want, tol: f64, label: string) {
	testing.expectf(
		t,
		math.abs(got - want) <= tol,
		"%s: got %.9f mm, want %.9f mm (tol %.9f mm)",
		label,
		got,
		want,
		tol,
	)
}

isp_finite_f64 :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

isp_finite_report :: proc(r: Hausdorff_Report) -> bool {
	return isp_finite_f64(r.max_dist_mm) &&
	       isp_finite_f64(r.rms_dist_mm) &&
	       isp_finite_f64(r.mean_dist_mm) &&
	       isp_finite_f64(r.a_to_b_max) &&
	       isp_finite_f64(r.b_to_a_max)
}

// Rigidly moves a mesh: rotate about +Z by `deg` around the mesh's own AABB centre, then translate by
// `shift` (mm). Vertices, cached centroids and bounds are all kept consistent, because `bvh_build`
// and `mesh_*` consumers read different parts of the cache. Rotation about Z leaves Z untouched.
isp_rotate_shift :: proc(m: ^Tri_Mesh, deg: f64, shift: [3]f32) {
	if m == nil || len(m.vx) == 0 {
		return
	}
	ccx := f64(m.bounds_min[0] + m.bounds_max[0]) * 0.5
	ccy := f64(m.bounds_min[1] + m.bounds_max[1]) * 0.5
	r := deg * math.PI / 180.0
	co, si := math.cos(r), math.sin(r)

	for i in 0 ..< len(m.vx) {
		dx := f64(m.vx[i]) - ccx
		dy := f64(m.vy[i]) - ccy
		m.vx[i] = f32(ccx + co * dx - si * dy) + shift[0]
		m.vy[i] = f32(ccy + si * dx + co * dy) + shift[1]
		m.vz[i] = m.vz[i] + shift[2]
	}
	for i in 0 ..< len(m.cx) {
		dx := f64(m.cx[i]) - ccx
		dy := f64(m.cy[i]) - ccy
		m.cx[i] = f32(ccx + co * dx - si * dy) + shift[0]
		m.cy[i] = f32(ccy + si * dx + co * dy) + shift[1]
		m.cz[i] = m.cz[i] + shift[2]
	}

	if len(m.vx) == 0 {
		return
	}
	bmin := [3]f32{m.vx[0], m.vy[0], m.vz[0]}
	bmax := bmin
	for i in 1 ..< len(m.vx) {
		bmin = [3]f32{min(bmin[0], m.vx[i]), min(bmin[1], m.vy[i]), min(bmin[2], m.vz[i])}
		bmax = [3]f32{max(bmax[0], m.vx[i]), max(bmax[1], m.vy[i]), max(bmax[2], m.vz[i])}
	}
	m.bounds_min, m.bounds_max = bmin, bmax
}

// Translates a mesh so its AABB centre lands on the origin (used to build the origin-centred SDF box).
isp_center_at_origin :: proc(m: ^Tri_Mesh) {
	if m == nil || len(m.vx) == 0 {
		return
	}
	ccx := (m.bounds_min[0] + m.bounds_max[0]) * 0.5
	ccy := (m.bounds_min[1] + m.bounds_max[1]) * 0.5
	ccz := (m.bounds_min[2] + m.bounds_max[2]) * 0.5
	isp_rotate_shift(m, 0.0, [3]f32{-ccx, -ccy, -ccz})
}

// Closed triangular prism (8 triangles: two caps + three quads) over [0,w] x [0,h] x [0,depth],
// outward wound on every face so it is watertight and usable as a clash fixture.
isp_prism_mesh :: proc(w, h, depth: f32, alloc: mem.Allocator) -> Tri_Mesh {
	tris := [8][3][3]f32{
		// -Z cap
		{{0, 0, 0}, {0, h, 0}, {w, 0, 0}},
		// +Z cap
		{{0, 0, depth}, {w, 0, depth}, {0, h, depth}},
		// side on y = 0 (outward -Y)
		{{0, 0, 0}, {w, 0, 0}, {w, 0, depth}},
		{{0, 0, 0}, {w, 0, depth}, {0, 0, depth}},
		// side on the hypotenuse (outward +X/+Y)
		{{w, 0, 0}, {0, h, 0}, {0, h, depth}},
		{{w, 0, 0}, {0, h, depth}, {w, 0, depth}},
		// side on x = 0 (outward -X)
		{{0, h, 0}, {0, 0, 0}, {0, 0, depth}},
		{{0, h, 0}, {0, 0, depth}, {0, h, depth}},
	}
	return mesh_from_triangles(tris[:], alloc, true)
}

// Coarse closed UV sphere centred on the origin, outward wound: `bands * seg * 2 - 2 * seg` triangles
// (the degenerate triangles at the two pole rings are never emitted).
isp_sphere_mesh :: proc(radius: f32, seg, rings: int, alloc: mem.Allocator) -> Tri_Mesh {
	sides := max(seg, 3)
	bands := max(rings, 2)
	r := f64(radius)
	grid := make([][3]f32, (bands + 1) * sides, context.temp_allocator)
	defer delete(grid, context.temp_allocator)
	for i := 0; i <= bands; i += 1 {
		theta := math.PI * f64(i) / f64(bands) // 0 at the +Z pole, PI at the -Z pole
		st, ct := math.sin(theta), math.cos(theta)
		for j := 0; j < sides; j += 1 {
			phi := 2.0 * math.PI * f64(j) / f64(sides)
			grid[i * sides + j] = [3]f32{f32(r * st * math.cos(phi)), f32(r * st * math.sin(phi)), f32(r * ct)}
		}
	}
	tris := make([dynamic][3][3]f32, 0, bands * sides * 2, context.temp_allocator)
	defer delete(tris)
	for i := 0; i < bands; i += 1 {
		for j := 0; j < sides; j += 1 {
			j1 := (j + 1) % sides
			a := grid[i * sides + j]
			d := grid[i * sides + j1]
			b := grid[(i + 1) * sides + j]
			c := grid[(i + 1) * sides + j1]
			// (a,b,c) collapses on the south pole ring, (a,c,d) on the north pole ring.
			if i != bands - 1 {
				append(&tris, [3][3]f32{a, b, c})
			}
			if i != 0 {
				append(&tris, [3][3]f32{a, c, d})
			}
		}
	}
	return mesh_from_triangles(tris[:], alloc, false)
}

// Exact Euclidean signed distance of an axis-aligned box with the given half extents. Used as an
// independent oracle for `bvh_signed_distance`.
isp_box_sdf :: proc(p: [3]f64, half: [3]f64) -> f64 {
	q := [3]f64{math.abs(p[0]) - half[0], math.abs(p[1]) - half[1], math.abs(p[2]) - half[2]}
	ox := max(q[0], 0.0)
	oy := max(q[1], 0.0)
	oz := max(q[2], 0.0)
	outside := math.sqrt(ox * ox + oy * oy + oz * oz)
	inside := min(max(q[0], max(q[1], q[2])), 0.0)
	return outside + inside
}

// ---------------------------------------------------------------------------------------------
// 1) Overlap, 1e-2 mm clearance, disjoint, operand symmetry
// ---------------------------------------------------------------------------------------------

isp_interference_guard_checks :: proc(
	t: ^testing.T,
	a: ^Tri_Mesh,
	ba: ^BVH,
	b: ^Tri_Mesh,
	bb: ^BVH,
	alloc: mem.Allocator,
) {
	overlapping := [3]f32{5, 0, 0}

	// L2: a zero hit budget is an empty query, not a crash.
	zero_budget := isp_query(a, ba, b, bb, overlapping, 0, 0.0, alloc)
	testing.expect(t, !zero_budget.intersects && zero_budget.pairs == 0, "a zero pair budget must return an empty query")

	// L1: any nil caller operand degrades to an empty query.
	nil_tree := isp_query(a, nil, b, bb, overlapping, 1024, 0.0, alloc)
	testing.expect(t, !nil_tree.intersects && nil_tree.pairs == 0, "a nil operand BVH must return an empty query")
	nil_mesh := isp_query(nil, ba, b, bb, overlapping, 1024, 0.0, alloc)
	testing.expect(t, !nil_mesh.intersects && nil_mesh.pairs == 0, "a nil operand mesh must return an empty query")
	nil_other_tree := isp_query(a, ba, b, nil, overlapping, 1024, 0.0, alloc)
	testing.expect(t, !nil_other_tree.intersects, "a nil second BVH must return an empty query")
	nil_other_mesh := isp_query(a, ba, nil, bb, overlapping, 1024, 0.0, alloc)
	testing.expect(t, !nil_other_mesh.intersects, "a nil second mesh must return an empty query")

	// H4: non-finite offsets/tolerances are rejected instead of silently reporting no separation.
	nan_offset := isp_query(a, ba, b, bb, {math.nan_f32(), 0, 0}, 1024, 0.0, alloc)
	testing.expect(t, !nan_offset.intersects && nan_offset.pairs == 0, "a NaN offset must be rejected")
	inf_offset := isp_query(a, ba, b, bb, {0, math.inf_f32(+1), 0}, 1024, 0.0, alloc)
	testing.expect(t, !inf_offset.intersects && inf_offset.pairs == 0, "an Inf offset must be rejected")
	nan_tol := isp_query(a, ba, b, bb, overlapping, 1024, math.nan_f32(), alloc)
	testing.expect(t, !nan_tol.intersects && nan_tol.pairs == 0, "a NaN tolerance must be rejected")

	// L3: a negative clearance has no meaning; it clamps to zero and keeps the genuine clash.
	negative_tol := isp_query(a, ba, b, bb, overlapping, 1024, -1.0, alloc)
	testing.expect(t, negative_tol.intersects, "a negative tolerance must clamp to zero, never silence a clash")

	// Truncation is reported explicitly so callers can distinguish "one pair" from "many".
	trunc := isp_query(a, ba, b, bb, overlapping, 1, 0.0, alloc)
	testing.expect(t, trunc.intersects, "a one-pair budget must still report a clash")
	testing.expect(t, trunc.pairs == 1, "a one-pair budget must return exactly one pair")
	testing.expect(t, trunc.truncated, "a one-pair budget on an overlapping pair must set truncated")
}

isp_interference_pair_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Two identical 10 mm cubes over [0,10]^3; only `offset_b` moves B.
	a := make_box_mesh(10, 10, 10, alloc)
	defer mesh_destroy(&a)
	ba := bvh_build(&a, alloc)
	defer bvh_destroy(&ba)

	b := make_box_mesh(10, 10, 10, alloc)
	defer mesh_destroy(&b)
	bb := bvh_build(&b, alloc)
	defer bvh_destroy(&bb)

	// (1) Clear 5 mm penetration along each axis: interference in both operand orders.
	penetrating := [3][3]f32{{5, 0, 0}, {0, 5, 0}, {0, 0, 5}}
	for shift in penetrating {
		fwd, rev := isp_query_both(&a, &ba, &b, &bb, shift, 1024, 0.0, alloc)
		isp_expect_clash(t, fwd, true, fmt.tprintf("5 mm penetration %v", shift))
		isp_expect_clash(t, rev, true, fmt.tprintf("5 mm penetration %v (reverse)", shift))
		testing.expectf(t, fwd.intersects == rev.intersects, "A,B vs B,A must agree for %v", shift)
	}

	// (2) 1e-2 mm face clearance along each axis: below the AABB overlap phase, far above the
	//     scale-aware SAT epsilon, so no clash can be reported.
	clearance := [3][3]f32{{10.01, 0, 0}, {0, 10.01, 0}, {0, 0, 10.01}}
	for shift in clearance {
		fwd, rev := isp_query_both(&a, &ba, &b, &bb, shift, 1024, 0.0, alloc)
		isp_expect_clash(t, fwd, false, fmt.tprintf("1e-2 mm face clearance %v", shift))
		isp_expect_clash(t, rev, false, fmt.tprintf("1e-2 mm face clearance %v (reverse)", shift))
		testing.expectf(t, fwd.intersects == rev.intersects, "A,B vs B,A must agree for clearance %v", shift)
	}

	// (3) Edge case: the +X face of A abuts the -X face of B exactly while Y is still 1e-2 mm short
	//     of contact. The abutting faces alone are coplanar, but the Y face normals separate the pair.
	fwd_edge, rev_edge := isp_query_both(&a, &ba, &b, &bb, {10.0, 10.01, 0}, 1024, 0.0, alloc)
	isp_expect_clash(t, fwd_edge, false, "edge clearance (x abutting, y 1e-2 mm short)")
	isp_expect_clash(t, rev_edge, false, "edge clearance (reverse)")

	// (4) Cleanly disjoint in one axis and diagonally: the AABB phase alone must reject these.
	disjoint := [3][3]f32{{50, 0, 0}, {-50, 0, 0}, {-50, -50, -50}}
	for shift in disjoint {
		fwd, rev := isp_query_both(&a, &ba, &b, &bb, shift, 1024, 0.0, alloc)
		isp_expect_clash(t, fwd, false, fmt.tprintf("disjoint %v", shift))
		isp_expect_clash(t, rev, false, fmt.tprintf("disjoint %v (reverse)", shift))
	}

	// (5) Exact abutment is contact: A's +X face and B's -X face become the same plane, so the
	//     coplanar SAT fallback must report the two coincident faces as touching.
	fwd_touch, rev_touch := isp_query_both(&a, &ba, &b, &bb, {10, 0, 0}, 1024, 0.0, alloc)
	isp_expect_clash(t, fwd_touch, true, "coplanar abutment is contact")
	isp_expect_clash(t, rev_touch, true, "coplanar abutment is contact (reverse)")

	// (6) Rotated box: rotating B by 45 deg about Z inflates its footprint to ~14.14 mm, so a 2 mm
	//     nudge keeps it deeply engaged with A.
	rot := make_box_mesh(10, 10, 10, alloc)
	defer mesh_destroy(&rot)
	isp_rotate_shift(&rot, 45.0, {2, 0, 0})
	brot := bvh_build(&rot, alloc)
	defer bvh_destroy(&brot)
	fwd_rot, rev_rot := isp_query_both(&a, &ba, &rot, &brot, {0, 0, 0}, 1024, 0.0, alloc)
	isp_expect_clash(t, fwd_rot, true, "rotated box overlapping")
	isp_expect_clash(t, rev_rot, true, "rotated box overlapping (reverse)")

	// The same rotated box moved 20 mm along X clears A's [0,10] span entirely.
	rot_far := make_box_mesh(10, 10, 10, alloc)
	defer mesh_destroy(&rot_far)
	isp_rotate_shift(&rot_far, 45.0, {20, 0, 0})
	brot_far := bvh_build(&rot_far, alloc)
	defer bvh_destroy(&brot_far)
	fwd_rot_far, rev_rot_far := isp_query_both(&a, &ba, &rot_far, &brot_far, {0, 0, 0}, 1024, 0.0, alloc)
	isp_expect_clash(t, fwd_rot_far, false, "rotated box 20 mm clear")
	isp_expect_clash(t, rev_rot_far, false, "rotated box 20 mm clear (reverse)")

	// (7) `tol` sets the minimum separation clearance: a 0.02 mm gap violates tol = 0.05 mm.
	fwd_tol := isp_query(&a, &ba, &b, &bb, {10.02, 0, 0}, 1024, 0.05, alloc)
	isp_expect_clash(t, fwd_tol, true, "0.02 mm gap violates 0.05 mm clearance tolerance")

	isp_interference_guard_checks(t, &a, &ba, &b, &bb, alloc)
}

@(test)
test_interference_overlap_touch_and_separate :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	isp_interference_pair_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 2) Concentric / enclosed bodies and disjoint prisms
// ---------------------------------------------------------------------------------------------

isp_containment_and_prism_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	outer := make_box_mesh(40, 40, 40, alloc)
	defer mesh_destroy(&outer)
	bouter := bvh_build(&outer, alloc)
	defer bvh_destroy(&bouter)

	cube := make_box_mesh(10, 10, 10, alloc)
	defer mesh_destroy(&cube)
	bcube := bvh_build(&cube, alloc)
	defer bvh_destroy(&bcube)

	// (1) A 10 mm cube concentric with the 40 mm outer box: no triangle of either shell crosses the
	//     other, so the narrow-phase query must stay silent. `bvh_interference` answers "do these
	//     surfaces cross", not "is one body inside another"; containment is decided by parity/volume
	//     queries, which the checks below pin down.
	centered, centered_rev := isp_query_both(&outer, &bouter, &cube, &bcube, {15, 15, 15}, 1024, 0.0, alloc)
	isp_expect_clash(t, centered, false, "concentric enclosed cube crosses no outer triangle")
	isp_expect_clash(t, centered_rev, false, "concentric enclosed cube (reverse)")

	// The enclosure is real: the cube centre is 20 mm inside the outer shell and the cube corner is
	// 15 mm inside it, so `bvh_signed_distance` sees the containment the clash query cannot.
	center_sd, center_ok := bvh_signed_distance(&outer, &bouter, {20, 20, 20})
	testing.expect(t, center_ok, "the outer shell must answer signed-distance queries")
	isp_expect_near(t, f64(center_sd), -20.0, 1e-3, "outer shell centre signed distance")
	corner_sd, corner_ok := bvh_signed_distance(&outer, &bouter, {15, 15, 15})
	testing.expect(t, corner_ok, "the inner cube corner must resolve against the outer shell")
	isp_expect_near(t, f64(corner_sd), -15.0, 1e-3, "inner cube corner signed distance")

	// (2) The same cube punched through the outer corner does cross three outer faces.
	pierce, pierce_rev := isp_query_both(&outer, &bouter, &cube, &bcube, {35, 35, 35}, 1024, 0.0, alloc)
	isp_expect_clash(t, pierce, true, "cube poking out of the outer corner")
	isp_expect_clash(t, pierce_rev, true, "cube poking out of the outer corner (reverse)")

	// (3) A cube crossing exactly one outer face (x = 40) is still a clash.
	one_face := isp_query(&outer, &bouter, &cube, &bcube, {35, 15, 15}, 1024, 0.0, alloc)
	isp_expect_clash(t, one_face, true, "cube crossing the +X outer face only")

	// (4) Concentric spheres r=5 inside r=10: nested shells, so no crossing in either order.
	inner_sphere := isp_sphere_mesh(5, 16, 8, alloc)
	defer mesh_destroy(&inner_sphere)
	binner_sphere := bvh_build(&inner_sphere, alloc)
	defer bvh_destroy(&binner_sphere)
	outer_sphere := isp_sphere_mesh(10, 16, 8, alloc)
	defer mesh_destroy(&outer_sphere)
	bouter_sphere := bvh_build(&outer_sphere, alloc)
	defer bvh_destroy(&bouter_sphere)

	testing.expect(t, inner_sphere.tri_count > 0 && outer_sphere.tri_count > 0, "the sphere fixture must produce triangles")
	nested, nested_rev := isp_query_both(&outer_sphere, &bouter_sphere, &inner_sphere, &binner_sphere, {0, 0, 0}, 1024, 0.0, alloc)
	isp_expect_clash(t, nested, false, "concentric spheres are nested, never crossing")
	isp_expect_clash(t, nested_rev, false, "concentric spheres (reverse)")

	// Centres 8 mm apart with radii 5 and 10 (|10-5| < 8 < 15) intersect for certain.
	crossing, crossing_rev := isp_query_both(
		&outer_sphere,
		&bouter_sphere,
		&inner_sphere,
		&binner_sphere,
		{8, 0, 0},
		1024,
		0.0,
		alloc,
	)
	isp_expect_clash(t, crossing, true, "sphere shells 8 mm apart must cross")
	isp_expect_clash(t, crossing_rev, true, "sphere shells 8 mm apart must cross (reverse)")

	// (5) Two identical prisms 500 mm apart: disjoint, zero pairs, both orders.
	p1 := isp_prism_mesh(10, 8, 6, alloc)
	defer mesh_destroy(&p1)
	bp1 := bvh_build(&p1, alloc)
	defer bvh_destroy(&bp1)

	p2 := isp_prism_mesh(10, 8, 6, alloc)
	defer mesh_destroy(&p2)
	isp_rotate_shift(&p2, 0.0, {500, 0, 0})
	bp2 := bvh_build(&p2, alloc)
	defer bvh_destroy(&bp2)

	far, far_rev := isp_query_both(&p1, &bp1, &p2, &bp2, {0, 0, 0}, 1024, 0.0, alloc)
	isp_expect_clash(t, far, false, "prisms 500 mm apart")
	isp_expect_clash(t, far_rev, false, "prisms 500 mm apart (reverse)")

	// Sanity: the prism fixture is not degenerate - a 30 deg rotation nudged by 1 mm shares interior
	// volume with p1, so the shells must cross.
	p3 := isp_prism_mesh(10, 8, 6, alloc)
	defer mesh_destroy(&p3)
	isp_rotate_shift(&p3, 30.0, {1, 1, 0})
	bp3 := bvh_build(&p3, alloc)
	defer bvh_destroy(&bp3)
	near := isp_query(&p1, &bp1, &p3, &bp3, {0, 0, 0}, 1024, 0.0, alloc)
	isp_expect_clash(t, near, true, "rotated overlapping prisms")
}

@(test)
test_interference_sphere_concentric_and_disjoint :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	isp_containment_and_prism_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 3) Exact SDF of an origin-centred 20 x 10 x 6 mm box
// ---------------------------------------------------------------------------------------------

isp_point_case :: struct {
	p:    [3]f32,
	want: f64,
	note: string,
}

isp_sdf_box_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	m := make_box_mesh(20, 10, 6, alloc)
	defer mesh_destroy(&m)
	isp_center_at_origin(&m)
	b := bvh_build(&m, alloc)
	defer bvh_destroy(&b)

	// The fixture must be exactly [-10,10] x [-5,5] x [-3,3] in f32, not merely close to it.
	testing.expect(t, m.bounds_min == ([3]f32{-10, -5, -3}), "centred box must start at (-10,-5,-3)")
	testing.expect(t, m.bounds_max == ([3]f32{10, 5, 3}), "centred box must end at (10,5,3)")
	testing.expect_value(t, m.tri_count, 12)

	half := [3]f64{10.0, 5.0, 3.0}
	cases := [?]isp_point_case{
		{{0, 0, 0}, -3.0, "origin is 3 mm inside both z faces"},
		{{10, 0, 0}, 0.0, "+X face centre"},
		{{-10, 0, 0}, 0.0, "-X face centre"},
		{{0, 5, 0}, 0.0, "+Y face centre"},
		{{0, -5, 0}, 0.0, "-Y face centre"},
		{{0, 0, 3}, 0.0, "+Z face centre"},
		{{0, 0, -3}, 0.0, "-Z face centre"},
		{{15, 0, 0}, 5.0, "exterior +X axis point"},
		{{-15, 0, 0}, 5.0, "exterior -X axis point"},
		{{0, 7.5, 0}, 2.5, "exterior +Y axis point"},
		{{0, -7.5, 0}, 2.5, "exterior -Y axis point"},
		{{0, 0, 5.5}, 2.5, "exterior +Z axis point"},
		{{0, 0, -5.5}, 2.5, "exterior -Z axis point"},
		{{11, 6, 4}, 1.7320508075688772, "corner diagonal is sqrt(3)"},
		{{-11, -6, -4}, 1.7320508075688772, "opposite corner diagonal is sqrt(3)"},
		{{5, 0, 0}, -3.0, "interior 3 mm from both z faces"},
		{{9, 4, 2}, -1.0, "interior 1 mm from every face"},
	}
	for c in cases {
		sd, ok := bvh_signed_distance(&m, &b, c.p)
		testing.expectf(t, ok, "%s: bvh_signed_distance must report ok", c.note)
		testing.expectf(t, math.abs(f64(sd) - c.want) < 1e-3, "%s: got %.6f mm, want %.6f mm", c.note, sd, c.want)
		// Independent analytic oracle: the box mesh is exactly the box surface, so the sampled
		// nearest-distance must match the closed-form SDF to well below the query tolerance.
		analytic := isp_box_sdf([3]f64{f64(c.p[0]), f64(c.p[1]), f64(c.p[2])}, half)
		testing.expectf(t, math.abs(analytic - c.want) < 1e-9, "%s: analytic box SDF disagrees with %.6f", c.note, c.want)
		testing.expectf(t, math.abs(f64(sd) - analytic) < 1e-3, "%s: sampled %.6f mm vs analytic %.6f mm", c.note, sd, analytic)
	}

	// Corner distance is sqrt(1+1+1) from the nearest corner, which is not any face plane distance.
	sd_corner, ok_corner := bvh_signed_distance(&m, &b, {11, 6, 4})
	testing.expect(t, ok_corner, "the corner diagonal must resolve")
	isp_expect_near(t, f64(sd_corner), math.sqrt(3.0), 1e-3, "(11,6,4) corner diagonal")

	// Unsigned nearest-surface queries agree on the same points.
	q_out, d_out, tri_out, ok_out := bvh_closest_point(&m, &b, {15, 0, 0})
	testing.expect(t, ok_out, "exterior closest-point query must succeed")
	testing.expect(t, q_out == ([3]f32{10, 0, 0}), "closest point to (15,0,0) is the +X face centre")
	isp_expect_near(t, f64(d_out), 5.0, 1e-4, "closest-point distance to (15,0,0)")
	testing.expect(t, int(tri_out) < m.tri_count, "closest triangle must be a valid triangle id")

	_, d_in, tri_in, ok_in := bvh_closest_point(&m, &b, {0, 0, 0})
	testing.expect(t, ok_in, "interior closest-point query must succeed")
	isp_expect_near(t, f64(d_in), 3.0, 1e-4, "closest-point distance from the origin")
	testing.expect(t, int(tri_in) < m.tri_count, "closest interior triangle must be a valid id")

	// A point 0.5 mm above the +Z face is inside by 2.5 mm, exercising the odd-parity interior path.
	sd_shallow, ok_shallow := bvh_signed_distance(&m, &b, {0, 0, 2.5})
	testing.expect(t, ok_shallow, "shallow interior point must resolve")
	isp_expect_near(t, f64(sd_shallow), -0.5, 1e-3, "0.5 mm below the +Z face")
}

@(test)
test_sdf_box_interior_surface_exterior_exact :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	isp_sdf_box_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 4) Symmetric Hausdorff shift parity and empty/nil guards
// ---------------------------------------------------------------------------------------------

isp_hausdorff_guard_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	a := make_box_mesh(20, 10, 6, alloc)
	defer mesh_destroy(&a)
	ba := bvh_build(&a, alloc)
	defer bvh_destroy(&ba)

	// (1) A copy of A shifted by +2.5 mm in X: every vertex and face centre is then 2.5 mm from the
	//     nearest point of the other box, so both one-sided peaks and the symmetric maximum are 2.5.
	b := make_box_mesh(20, 10, 6, alloc)
	defer mesh_destroy(&b)
	isp_rotate_shift(&b, 0.0, {2.5, 0, 0})
	bb := bvh_build(&b, alloc)
	defer bvh_destroy(&bb)

	rep, ok := mesh_hausdorff_deviation(&a, &ba, &b, &bb)
	testing.expect(t, ok, "a shifted box pair must produce a deviation report")
	testing.expect(t, isp_finite_report(rep), "the deviation report must be finite")
	isp_expect_near(t, rep.a_to_b_max, 2.5, 0.05, "a->b peak deviation")
	isp_expect_near(t, rep.b_to_a_max, 2.5, 0.05, "b->a peak deviation")
	isp_expect_near(t, rep.max_dist_mm, 2.5, 0.05, "symmetric max deviation")
	isp_expect_near(t, rep.max_dist_mm, max(rep.a_to_b_max, rep.b_to_a_max), 1e-12, "max is the larger one-sided peak")
	testing.expect(t, rep.samples > 0, "a real comparison must sample something")
	testing.expect(t, rep.mean_dist_mm >= 0.0 && rep.mean_dist_mm <= rep.rms_dist_mm, "mean must lie within [0, rms]")
	testing.expect(t, rep.rms_dist_mm <= rep.max_dist_mm + 1e-12, "rms can never exceed the maximum")

	// (2) Swapping the operands only swaps the one-sided peaks: the symmetric maximum is invariant.
	swapped, swapped_ok := mesh_hausdorff_deviation(&b, &bb, &a, &ba)
	testing.expect(t, swapped_ok, "the reversed comparison must succeed")
	isp_expect_near(t, swapped.a_to_b_max, rep.b_to_a_max, 1e-12, "swapped a->b peak")
	isp_expect_near(t, swapped.b_to_a_max, rep.a_to_b_max, 1e-12, "swapped b->a peak")
	isp_expect_near(t, swapped.max_dist_mm, rep.max_dist_mm, 1e-12, "swapped symmetric max")
	isp_expect_near(t, swapped.rms_dist_mm, rep.rms_dist_mm, 1e-12, "swapped rms")

	// (3) A mesh against itself is exactly zero deviation in both directions.
	zero_rep, zero_ok := mesh_hausdorff_deviation(&a, &ba, &a, &ba)
	testing.expect(t, zero_ok, "self comparison must succeed")
	testing.expect(t, zero_rep.max_dist_mm == 0.0 && zero_rep.rms_dist_mm == 0.0 && zero_rep.mean_dist_mm == 0.0, "self deviation must be exactly zero")
	testing.expect(t, zero_rep.samples > 0, "self deviation must still sample")

	// (4) Guards: nil operands, empty payloads and a zero sample budget all fail cleanly, with no
	//     NaN/Inf leaking into the returned report.
	empty_mesh: Tri_Mesh
	empty_bvh: BVH

	nil_nil_rep, nil_nil_ok := mesh_hausdorff_deviation(nil, nil, nil, nil)
	testing.expect(t, !nil_nil_ok, "nil operands must not produce a report")
	testing.expect(t, nil_nil_rep.samples == 0 && isp_finite_report(nil_nil_rep), "a nil-operand report must be zeroed, never NaN/Inf")

	empty_rep, empty_ok := mesh_hausdorff_deviation(&empty_mesh, &empty_bvh, &empty_mesh, &empty_bvh)
	testing.expect(t, !empty_ok, "an empty mesh/BVH pair must not produce a report")
	testing.expect(t, empty_rep.max_dist_mm == 0.0 && empty_rep.rms_dist_mm == 0.0, "an empty-payload report must be zeroed")
	testing.expect(t, isp_finite_report(empty_rep), "an empty-payload report must be finite")

	_, nil_tree_ok := mesh_hausdorff_deviation(&a, &ba, &a, nil)
	testing.expect(t, !nil_tree_ok, "a nil second BVH must not produce a report")

	_, zero_budget_ok := mesh_hausdorff_deviation(&a, &ba, &a, &ba, 0)
	testing.expect(t, !zero_budget_ok, "a zero sample budget must not produce a report")
	_, negative_budget_ok := mesh_hausdorff_deviation(&a, &ba, &a, &ba, -8)
	testing.expect(t, !negative_budget_ok, "a negative sample budget must not produce a report")

	// Signed/unsigned distance guards return a zeroed value with ok=false rather than a NaN.
	nil_sd, nil_sd_ok := bvh_signed_distance(nil, nil, {0, 0, 0})
	testing.expect(t, !nil_sd_ok && nil_sd == 0.0, "nil signed-distance operands must return 0/false")
	empty_sd, empty_sd_ok := bvh_signed_distance(&empty_mesh, &empty_bvh, {0, 0, 0})
	testing.expect(t, !empty_sd_ok && empty_sd == 0.0, "an empty signed-distance payload must return 0/false")

	nan_p := math.nan_f32()
	nan_sd, nan_sd_ok := bvh_signed_distance(&a, &ba, {nan_p, 0, 0})
	testing.expect(t, !nan_sd_ok && nan_sd == 0.0, "a NaN query point must be rejected, not turned into NaN")
	inf_p := math.inf_f32(+1)
	inf_sd, inf_sd_ok := bvh_signed_distance(&a, &ba, {0, inf_p, 0})
	testing.expect(t, !inf_sd_ok && inf_sd == 0.0, "an Inf query point must be rejected")

	nan_q, nan_d, nan_tri, nan_cp_ok := bvh_closest_point(&a, &ba, {nan_p, nan_p, nan_p})
	testing.expect(t, !nan_cp_ok, "a NaN closest-point query must be rejected")
	testing.expect(t, nan_d == 0.0 && nan_tri == 0, "a rejected closest-point query must return zeroed outputs")
	testing.expect(t, nan_q == ([3]f32{0, 0, 0}), "a rejected closest-point query must return a zeroed point")

	_, _, _, nil_cp_ok := bvh_closest_point(nil, nil, {})
	testing.expect(t, !nil_cp_ok, "nil closest-point operands must be rejected")

	_, _, _, empty_nearest_ok := sdf_nearest(&empty_mesh, &empty_bvh, {0, 0, 0})
	testing.expect(t, !empty_nearest_ok, "an empty sdf_nearest payload must be rejected")

	// The valid payload still answers normally after all of the above guards.
	valid_sd, valid_ok := bvh_signed_distance(&a, &ba, {10, 5, 3})
	testing.expect(t, valid_ok, "the valid payload must keep answering after the guard cases")
	isp_expect_near(t, f64(valid_sd), -3.0, 1e-3, "box [0,20]x[0,10]x[0,6] centre")
}

@(test)
test_sdf_hausdorff_shift_and_empty_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	isp_hausdorff_guard_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
