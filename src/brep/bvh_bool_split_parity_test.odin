package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Focused parity checks for brep.bvh_csg_boolean on overlapping axis-aligned boxes,
//       a through-cylinder pocket, and invalid-input guards under a mem.Tracking_Allocator.
// Wiring: bvh_csg_boolean (bvh_bool_split.odin) + local outward-wound box and cylinder builders.

@(private = "file")
bbp_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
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

@(private = "file")
bbp_rim_pt :: proc(cx, cy, z: f32, radius: f64, i, segs: int) -> [3]f32 {
	theta := 2.0 * math.PI * f64(i) / f64(segs)
	return [3]f32{cx + f32(radius * math.cos(theta)), cy + f32(radius * math.sin(theta)), z}
}

// Closed +Z cylinder with base centre `base_center`, outward-wound sides and cap fans.
@(private = "file")
bbp_cylinder_mesh :: proc(
	base_center: [3]f32,
	radius, height: f64,
	segs: int,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	if segs < 3 || radius <= 0 || height <= 0 {
		return {}
	}
	tris := make([dynamic][3][3]f32, 0, segs * 4, allocator)
	defer delete(tris)

	cx, cy := base_center[0], base_center[1]
	z0 := base_center[2]
	z1 := base_center[2] + f32(height)
	cb := [3]f32{cx, cy, z0}
	ct := [3]f32{cx, cy, z1}
	for i in 0 ..< segs {
		j := (i + 1) % segs
		b_i := bbp_rim_pt(cx, cy, z0, radius, i, segs)
		b_j := bbp_rim_pt(cx, cy, z0, radius, j, segs)
		t_i := bbp_rim_pt(cx, cy, z1, radius, i, segs)
		t_j := bbp_rim_pt(cx, cy, z1, radius, j, segs)
		append(&tris, [3][3]f32{b_i, b_j, t_j})
		append(&tris, [3][3]f32{b_i, t_j, t_i})
		append(&tris, [3][3]f32{cb, b_j, b_i})
		append(&tris, [3][3]f32{ct, t_i, t_j})
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

@(private = "file")
bbp_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for ptr, stats in track.allocation_map {
		testing.expectf(t, false, "bbp leaked %d bytes at %v", stats.size, ptr)
	}
	testing.expectf(
		t,
		len(track.allocation_map) == 0,
		"bbp leaked %d allocations",
		len(track.allocation_map),
	)
	for entry in track.bad_free_array {
		testing.expectf(
			t,
			false,
			"bbp bad free at %v of %v",
			entry.location,
			entry.memory,
		)
	}
	testing.expectf(
		t,
		len(track.bad_free_array) == 0,
		"bbp saw %d bad frees",
		len(track.bad_free_array),
	)
}

@(test)
test_bbp_overlapping_boxes_union_intersect_subtract :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		bbp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	a := bbp_box_mesh({0, 0, 0}, {20, 20, 20}, alloc)
	defer mesh.mesh_destroy(&a)
	b := bbp_box_mesh({10, 0, 0}, {30, 20, 20}, alloc)
	defer mesh.mesh_destroy(&b)

	ops := [3]CSG_Op{.Union, .Intersect, .Subtract}
	want := [3]f64{12000.0, 4000.0, 4000.0}
	names := [3]string{"Union", "Intersect", "Subtract"}
	for op, i in ops {
		res, ok := bvh_csg_boolean(&a, &b, op, 1e-7, alloc)
		testing.expectf(t, ok, "%s must succeed", names[i])
		if ok {
			testing.expectf(t, res.watertight, "%s result must be watertight", names[i])
			testing.expectf(
				t,
				math.abs(res.volume_mm3 - want[i]) <= 1.0,
				"%s volume: got %.6f, want %.6f (tol 1.0)",
				names[i],
				res.volume_mm3,
				want[i],
			)
		}
		mesh.mesh_destroy(&res)
	}
}

@(test)
test_bbp_box_minus_through_cylinder_watertight :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		bbp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	box := bbp_box_mesh({0, 0, 0}, {40, 30, 10}, alloc)
	defer mesh.mesh_destroy(&box)
	cyl := bbp_cylinder_mesh({20, 15, -5}, 6.0, 20.0, 64, alloc)
	defer mesh.mesh_destroy(&cyl)

	cut, ok := bvh_csg_boolean(&box, &cyl, .Subtract, 1e-7, alloc)
	defer mesh.mesh_destroy(&cut)
	testing.expect(t, ok, "box minus through-cylinder Subtract must succeed")
	if !ok {
		return
	}
	testing.expect(t, cut.watertight, "box minus through-cylinder must be watertight")
	exact := 12000.0 - math.PI * 36.0 * 10.0
	testing.expectf(
		t,
		math.abs(cut.volume_mm3 - exact) <= exact * 0.02,
		"box minus through-cylinder volume: got %.6f, want %.6f within 2%%",
		cut.volume_mm3,
		exact,
	)
}

@(test)
test_bbp_invalid_and_nil_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		bbp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	a := bbp_box_mesh({0, 0, 0}, {10, 10, 10}, alloc)
	defer mesh.mesh_destroy(&a)
	b := bbp_box_mesh({5, 0, 0}, {15, 10, 10}, alloc)
	defer mesh.mesh_destroy(&b)
	empty: mesh.Tri_Mesh

	r1, ok1 := bvh_csg_boolean(nil, &b, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&r1)
	testing.expect(t, !ok1, "nil A must return ok == false")

	r2, ok2 := bvh_csg_boolean(&a, nil, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&r2)
	testing.expect(t, !ok2, "nil B must return ok == false")

	r3, ok3 := bvh_csg_boolean(&empty, &b, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&r3)
	testing.expect(t, !ok3, "empty A must return ok == false")

	r4, ok4 := bvh_csg_boolean(&a, &empty, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&r4)
	testing.expect(t, !ok4, "empty B must return ok == false")

	r5, ok5 := bvh_csg_boolean(&a, &b, .Subtract, math.nan_f64(), alloc)
	defer mesh.mesh_destroy(&r5)
	testing.expect(t, !ok5, "NaN eps must return ok == false")
}
