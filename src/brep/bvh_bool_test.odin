package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Verify the BVH-accelerated dual-mesh boolean foundation: exact point-in-mesh parity on
// primitives the 256-level BSP path cannot represent, exact triangle-triangle segment geometry,
// dual-BVH extraction on >1,000-triangle spheres, crossing classification, and zero leaks.
// Wiring: Exercises bvh_bool.odin against locally built meshes so the suite has no document or
// solid dependency.

// ---------------------------------------------------------------------------------------------
// Local mesh builders (outward-wound, fully owned by the test allocator)
// ---------------------------------------------------------------------------------------------

@(private = "file")
bvb_test_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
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
	return mesh.mesh_from_triangles(tris[:], allocator)
}

// Exact pole snapping keeps both degenerate band corners bit-identical, so the pole rings collapse
// to a single triangle each instead of a sliver with a numerically meaningless normal.
@(private = "file")
bvb_test_sphere_pt :: proc(center: [3]f32, radius: f32, lat, lon: f64) -> [3]f32 {
	cl := math.cos(lat)
	if math.abs(math.abs(lat) - math.PI / 2.0) <= 1e-12 {
		cl = 0
	}
	r := f64(radius)
	return [3]f32{
		center[0] + f32(r * cl * math.cos(lon)),
		center[1] + f32(r * cl * math.sin(lon)),
		center[2] + f32(r * math.sin(lat)),
	}
}

@(private = "file")
bvb_test_push_tri :: proc(tris: ^[dynamic][3][3]f32, a, b, c: [3]f32) {
	if a == b || b == c || a == c {
		return
	}
	append(tris, [3][3]f32{a, b, c})
}

// High-resolution UV sphere. `chord` is the maximum chordal deviation (sagitta) of a facet; the
// resulting triangle count is n_lon^2, so chord=0.01 at R=5 yields 2,500 triangles (far beyond what
// a 256-level face-plane BSP can split before exhausting depth) and chord=0.025 yields 1,024.
@(private = "file")
bvb_test_uv_sphere :: proc(
	center: [3]f32,
	radius: f32,
	chord: f32,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	r := f64(radius)
	// Sagitta = R * (1 - cos(theta)) for a facet subtending 2*theta.
	cos_theta := 1.0 - f64(chord) / r
	if cos_theta < -1.0 {
		cos_theta = -1.0
	}
	if cos_theta > 1.0 {
		cos_theta = 1.0
	}
	step := math.acos(cos_theta)
	if step <= 1e-6 {
		step = 1e-6
	}
	n_lon := max(6, int(math.ceil(math.PI / step)))
	n_lat := n_lon / 2 + 1

	tris := make([dynamic][3][3]f32, 0, n_lon * n_lon, allocator)
	defer delete(tris)

	for i in 0 ..< n_lat {
		lat0 := -math.PI / 2.0 + f64(i) * (math.PI / f64(n_lat))
		lat1 := -math.PI / 2.0 + f64(i + 1) * (math.PI / f64(n_lat))
		for j in 0 ..< n_lon {
			lon0 := f64(j) * (2.0 * math.PI / f64(n_lon))
			lon1 := f64(j + 1) * (2.0 * math.PI / f64(n_lon))
			p00 := bvb_test_sphere_pt(center, radius, lat0, lon0)
			p10 := bvb_test_sphere_pt(center, radius, lat1, lon0)
			p11 := bvb_test_sphere_pt(center, radius, lat1, lon1)
			p01 := bvb_test_sphere_pt(center, radius, lat0, lon1)
			// (p00, p11, p10) / (p00, p01, p11) wound outward.
			bvb_test_push_tri(&tris, p00, p11, p10)
			bvb_test_push_tri(&tris, p00, p01, p11)
		}
	}
	return mesh.mesh_from_triangles(tris[:], allocator)
}

@(private = "file")
bvb_test_pt_near :: proc(a, b: [3]f64, tol: f64) -> bool {
	return math.abs(a[0] - b[0]) <= tol && math.abs(a[1] - b[1]) <= tol && math.abs(a[2] - b[2]) <= tol
}

@(private = "file")
bvb_test_radius :: proc(p, center: [3]f64) -> f64 {
	dx, dy, dz := p[0] - center[0], p[1] - center[1], p[2] - center[2]
	return math.sqrt(dx * dx + dy * dy + dz * dz)
}

// ---------------------------------------------------------------------------------------------
// 1. Point-in-mesh parity on a box and on a 2,500-triangle sphere (which would crash a
//    256-level face-plane BSP).
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_bool_point_in_box_and_sphere :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box := bvb_test_box_mesh({-1, -1, -1}, {1, 1, 1})
	defer mesh.mesh_destroy(&box)
	box_bvh := mesh.bvh_build(&box)
	defer mesh.bvh_destroy(&box_bvh)

	testing.expect(t, box.tri_count == 12, "box mesh should have 12 triangles")
	testing.expect(t, point_in_mesh_bvh(&box_bvh, &box, {0, 0, 0}), "box center must be inside")
	testing.expect(t, point_in_mesh_bvh(&box_bvh, &box, {0.9, 0.9, 0.9}), "box near-corner must be inside")
	testing.expect(t, point_in_mesh_bvh(&box_bvh, &box, {0.5, -0.5, 0.5}), "box octant point must be inside")
	testing.expect(t, !point_in_mesh_bvh(&box_bvh, &box, {1.5, 0, 0}), "point past +x face must be outside")
	testing.expect(t, !point_in_mesh_bvh(&box_bvh, &box, {0, -2, 0}), "point past -y face must be outside")
	testing.expect(t, !point_in_mesh_bvh(&box_bvh, &box, {2.5, 2.5, 2.5}), "corner far point must be outside")

	// R=5, chord=0.01 -> 50 x 50 = 2,500 triangles: a BSP CSG at this density blows past 256 levels.
	sphere := bvb_test_uv_sphere({0, 0, 0}, 5, 0.01)
	defer mesh.mesh_destroy(&sphere)
	testing.expectf(
		t,
		sphere.tri_count >= 2000,
		"high-res sphere should carry >= 2000 triangles, got %d",
		sphere.tri_count,
	)
	sphere_bvh := mesh.bvh_build(&sphere)
	defer mesh.bvh_destroy(&sphere_bvh)

	testing.expect(t, sphere_bvh.nodes_used > 1, "sphere BVH must actually be built")
	testing.expect(t, point_in_mesh_bvh(&sphere_bvh, &sphere, {0, 0, 0}), "sphere center must be inside")
	testing.expect(t, point_in_mesh_bvh(&sphere_bvh, &sphere, {3, 0, 0}), "point at r=3 must be inside")
	testing.expect(t, point_in_mesh_bvh(&sphere_bvh, &sphere, {0, -4.5, 0}), "point at r=4.5 must be inside")
	testing.expect(t, !point_in_mesh_bvh(&sphere_bvh, &sphere, {0, 0, 6.5}), "point at r=6.5 must be outside")
	testing.expect(t, !point_in_mesh_bvh(&sphere_bvh, &sphere, {5.5, 0, 0}), "point at r=5.5 must be outside")
	testing.expect(t, !point_in_mesh_bvh(&sphere_bvh, &sphere, {-4, 4, -4}), "corner point must be outside")
}

// ---------------------------------------------------------------------------------------------
// 2. Exact triangle-triangle segment: two perpendicular triangles clip to the z axis on [-1, 1].
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_bool_tri_tri_segment_exact :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// Triangle A lies in the plane x=0; its y=0 cross-section spans z in [-1, 2].
	a0 := [3]f64{0, -2, -1}
	a1 := [3]f64{0, 2, -1}
	a2 := [3]f64{0, 0, 2}
	// Triangle B lies in the plane y=0; its x=0 cross-section spans z in [-2, 1].
	b0 := [3]f64{-2, 0, 1}
	b1 := [3]f64{2, 0, 1}
	b2 := [3]f64{0, 0, -2}

	p0, p1, ok := tri_tri_intersection_segment(a0, a1, a2, b0, b1, b2)
	testing.expect(t, ok, "perpendicular overlapping triangles must produce a segment")

	neg := [3]f64{0, 0, -1}
	pos := [3]f64{0, 0, 1}
	// The line direction sign is arbitrary, so accept either endpoint order.
	ordered := bvb_test_pt_near(p0, neg, 1e-9) && bvb_test_pt_near(p1, pos, 1e-9)
	reversed := bvb_test_pt_near(p0, pos, 1e-9) && bvb_test_pt_near(p1, neg, 1e-9)
	testing.expectf(
		t,
		ordered || reversed,
		"segment must be [0,0,-1]..[0,0,1], got (%.17f,%.17f,%.17f)-(%.17f,%.17f,%.17f)",
		p0[0], p0[1], p0[2], p1[0], p1[1], p1[2],
	)

	// Disjoint: translate B far along +x.
	far0 := [3]f64{40, 0, 1}
	far1 := [3]f64{44, 0, 1}
	far2 := [3]f64{42, 0, -2}
	_, _, disjoint_ok := tri_tri_intersection_segment(a0, a1, a2, far0, far1, far2)
	testing.expect(t, !disjoint_ok, "disjoint triangles must report ok=false")

	// Coplanar overlap must also report ok=false (a 2D overlap is not a clean crossing segment).
	cn0 := [3]f64{0, -2, 0}
	cn1 := [3]f64{0, 2, 0}
	cn2 := [3]f64{0, 0, 2}
	_, _, coplanar_ok := tri_tri_intersection_segment(a0, a1, a2, cn0, cn1, cn2)
	testing.expect(t, !coplanar_ok, "coplanar triangles must report ok=false")

	// Grazing: B meets A exactly at A's apex (0,0,2), so the clipped intervals share one endpoint and
	// the contact is a single point, not a segment.
	gz0 := [3]f64{0, 0, 2}
	gz1 := [3]f64{1, 0, 3}
	gz2 := [3]f64{-1, 0, 3}
	_, _, grazing_ok := tri_tri_intersection_segment(a0, a1, a2, gz0, gz1, gz2)
	testing.expect(t, !grazing_ok, "single-point contact must report ok=false")
}

// ---------------------------------------------------------------------------------------------
// 3. Two high-resolution R=5 spheres at d=6: every extracted segment endpoint must lie on BOTH
//    spheres, and the whole pipeline must be leak free.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_bool_high_res_sphere_sphere_segments :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expectf(
			t,
			len(tracker.allocation_map) == 0,
			"bvh boolean pipeline leaked %d allocations",
			len(tracker.allocation_map),
		)
		testing.expectf(
			t,
			len(tracker.bad_free_array) == 0,
			"bvh boolean pipeline saw %d bad frees",
			len(tracker.bad_free_array),
		)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	ca := [3]f64{0, 0, 0}
	cb := [3]f64{6, 0, 0}
	radius := f64(5)

	sphere_a := bvb_test_uv_sphere({0, 0, 0}, 5, 0.025, alloc)
	defer mesh.mesh_destroy(&sphere_a)
	sphere_b := bvb_test_uv_sphere({6, 0, 0}, 5, 0.025, alloc)
	defer mesh.mesh_destroy(&sphere_b)

	testing.expectf(
		t,
		sphere_a.tri_count > 1000 && sphere_b.tri_count > 1000,
		"both spheres must exceed 1000 triangles, got %d and %d",
		sphere_a.tri_count,
		sphere_b.tri_count,
	)

	bvh_a := mesh.bvh_build(&sphere_a, alloc)
	defer mesh.bvh_destroy(&bvh_a)
	bvh_b := mesh.bvh_build(&sphere_b, alloc)
	defer mesh.bvh_destroy(&bvh_b)

	segs := extract_boolean_intersection_segments(&sphere_a, &bvh_a, &sphere_b, &bvh_b, 1e-9, alloc)
	defer delete(segs, alloc)

	testing.expectf(t, len(segs) > 0, "two overlapping spheres must yield an intersection ring")

	tol := 0.05 // 0.05 mm
	off_a := 0
	off_b := 0
	for s in segs {
		ends := [2][3]f64{s.p0, s.p1}
		for p in ends {
			if math.abs(bvb_test_radius(p, ca) - radius) > tol {
				off_a += 1
			}
			if math.abs(bvb_test_radius(p, cb) - radius) > tol {
				off_b += 1
			}
		}
	}
	testing.expectf(
		t,
		off_a == 0,
		"%d of %d segment endpoints are not on sphere A within %v mm",
		off_a,
		len(segs) * 2,
		tol,
	)
	testing.expectf(
		t,
		off_b == 0,
		"%d of %d segment endpoints are not on sphere B within %v mm",
		off_b,
		len(segs) * 2,
		tol,
	)

	// The ring is closed and centred on the plane x=3 (the perpendicular bisector of the centres).
	// The bound is looser than the on-sphere bound because a facet's plane offset (<= one sagitta)
	// maps to an x offset scaled by 1 / (normal . x) = 5/3 near the ring.
	ring_tol := 0.1
	lo_x := math.INF_F64
	hi_x := -math.INF_F64
	for s in segs {
		lo_x = min(lo_x, min(s.p0[0], s.p1[0]))
		hi_x = max(hi_x, max(s.p0[0], s.p1[0]))
	}
	testing.expectf(
		t,
		math.abs(lo_x - 3) <= ring_tol && math.abs(hi_x - 3) <= ring_tol,
		"ring x-extent must stay on the x=3 bisector plane, got [%v, %v]",
		lo_x,
		hi_x,
	)

	// Every hit must reference a live triangle of each input mesh.
	for s in segs {
		if s.tri_a < 0 || s.tri_a >= sphere_a.tri_count {
			testing.expectf(t, false, "segment tri_a out of range: %d", s.tri_a)
			break
		}
		if s.tri_b < 0 || s.tri_b >= sphere_b.tri_count {
			testing.expectf(t, false, "segment tri_b out of range: %d", s.tri_b)
			break
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Classification of non-crossing triangles on overlapping boxes: the three sets must partition
//    every triangle of mesh A with no overlap and no omission.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_bool_classify_non_crossing :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// A is a bar along +x that pokes into B; B's x=0.5 face slices A's side walls (crossing) while
	// A's +x end cap sits wholly inside B (inside) and its -x end cap wholly outside it (outside).
	box_a := bvb_test_box_mesh({-2, -0.5, -0.5}, {2, 0.5, 0.5})
	defer mesh.mesh_destroy(&box_a)
	box_b := bvb_test_box_mesh({0.5, -2, -2}, {3, 2, 2})
	defer mesh.mesh_destroy(&box_b)

	bvh_a := mesh.bvh_build(&box_a)
	defer mesh.bvh_destroy(&bvh_a)
	bvh_b := mesh.bvh_build(&box_b)
	defer mesh.bvh_destroy(&bvh_b)

	segs := extract_boolean_intersection_segments(&box_a, &bvh_a, &box_b, &bvh_b)
	defer delete(segs)

	inside, outside, crossing := classify_non_crossing_tris(&box_a, &box_b, &bvh_b, segs)
	defer {
		delete(inside)
		delete(outside)
		delete(crossing)
	}

	testing.expectf(
		t,
		len(inside) + len(outside) + len(crossing) == box_a.tri_count,
		"raw boolean element sets must equal tri_count: %d + %d + %d != %d",
		len(inside),
		len(outside),
		len(crossing),
		box_a.tri_count,
	)
	testing.expect(t, len(crossing) > 0, "box A must have triangles crossing box B")
	testing.expect(t, len(inside) > 0, "box A must have triangles fully inside box B")
	testing.expect(t, len(outside) > 0, "box A must have triangles outside box B")

	// The sets must be pairwise disjoint and cover every triangle exactly once.
	seen := make([]int, box_a.tri_count)
	defer delete(seen)
	for idx in inside {
		if idx >= 0 && idx < len(seen) {
			seen[idx] += 1
		}
	}
	for idx in outside {
		if idx >= 0 && idx < len(seen) {
			seen[idx] += 1
		}
	}
	for idx in crossing {
		if idx >= 0 && idx < len(seen) {
			seen[idx] += 1
		}
	}
	dupes := 0
	missing := 0
	for c in seen {
		if c > 1 {
			dupes += 1
		}
		if c == 0 {
			missing += 1
		}
	}
	testing.expectf(t, dupes == 0, "%d triangles classified more than once", dupes)
	testing.expectf(t, missing == 0, "%d triangles left unclassified", missing)

	// Sanity on semantics: the -x end cap of A (x=-2) is wholly outside B, the +x end cap (x=2) is
	// wholly inside B. Face-triangle order in the builder: 8..9 are the -x face, 10..11 the +x face.
	outside_mask := make([]bool, box_a.tri_count)
	defer delete(outside_mask)
	for idx in outside {
		if idx >= 0 && idx < len(outside_mask) {
			outside_mask[idx] = true
		}
	}
	testing.expectf(
		t,
		len(outside_mask) == 12,
		"box A must be the expected 12-triangle mesh, got %d",
		len(outside_mask),
	)
	if len(outside_mask) == 12 {
		testing.expect(t, outside_mask[8] && outside_mask[9], "-x end cap of A must classify as outside B")
		testing.expect(
			t,
			!outside_mask[10] && !outside_mask[11],
			"+x end cap of A must not classify as outside B",
		)
	}
}
