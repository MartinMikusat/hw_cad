package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Verify the scalable split-and-classify Boolean (bvh_bool_split.odin): exact corner triad
// volumes on boxes, a 1,024-triangle sphere pair whose chord density overruns any 256-level BSP,
// and disjoint-input / leak behaviour.
// Wiring: Exercises only the public bvh_csg_boolean entry point against locally built meshes, so
// the suite has no document or solid dependency.

// ---------------------------------------------------------------------------------------------
// Local mesh builders (outward-wound, owned by the caller's allocator)
// ---------------------------------------------------------------------------------------------

@(private = "file")
bvs_test_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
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
// to a single triangle each instead of a numerically meaningless sliver.
@(private = "file")
bvs_test_sphere_pt :: proc(center: [3]f32, radius: f32, lat, lon: f64) -> [3]f32 {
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
bvs_test_push_tri :: proc(tris: ^[dynamic][3][3]f32, a, b, c: [3]f32) {
	if a == b || b == c || a == c {
		return
	}
	append(tris, [3][3]f32{a, b, c})
}

// UV sphere with n_lon^2 triangles, `chord` being the maximum facet sagitta: chord=0.025 at R=5
// yields exactly 1,024 triangles, the density that overruns a 256-level face-plane BSP.
@(private = "file")
bvs_test_uv_sphere :: proc(
	center: [3]f32,
	radius: f32,
	chord: f32,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	r := f64(radius)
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
			p00 := bvs_test_sphere_pt(center, radius, lat0, lon0)
			p10 := bvs_test_sphere_pt(center, radius, lat1, lon0)
			p11 := bvs_test_sphere_pt(center, radius, lat1, lon1)
			p01 := bvs_test_sphere_pt(center, radius, lat0, lon1)
			bvs_test_push_tri(&tris, p00, p11, p10)
			bvs_test_push_tri(&tris, p00, p01, p11)
		}
	}
	return mesh.mesh_from_triangles(tris[:], allocator)
}

// ---------------------------------------------------------------------------------------------
// 1. Corner triad: cube [-1,1]^3 minus/plus/intersected with [0,2]^3 sharing one corner cell.
//    Exact volumes 7 / 15 / 1 and a watertight result for all three operators.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_csg_corner_triad :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_a := bvs_test_box_mesh({-1, -1, -1}, {1, 1, 1})
	defer mesh.mesh_destroy(&box_a)
	box_b := bvs_test_box_mesh({0, 0, 0}, {2, 2, 2})
	defer mesh.mesh_destroy(&box_b)

	testing.expectf(t, box_a.tri_count == 12, "box A must have 12 triangles, got %d", box_a.tri_count)
	testing.expectf(t, box_b.tri_count == 12, "box B must have 12 triangles, got %d", box_b.tri_count)

	ops := [3]CSG_Op{.Subtract, .Union, .Intersect}
	want := [3]f64{7.0, 15.0, 1.0}
	names := [3]string{"Subtract", "Union", "Intersect"}

	for op, i in ops {
		res, ok := bvh_csg_boolean(&box_a, &box_b, op)
		testing.expectf(t, ok, "%s must succeed", names[i])
		if !ok {
			mesh.mesh_destroy(&res)
			continue
		}
		vol := math.abs(res.volume_mm3)
		testing.expectf(
			t,
			math.abs(vol - want[i]) <= want[i] * 0.01,
			"%s volume must be ~%v mm^3 (1%%), got %v mm^3 from %d triangles",
			names[i],
			want[i],
			vol,
			res.tri_count,
		)
		testing.expectf(
			t,
			res.watertight,
			"%s result must be watertight (%d triangles)",
			names[i],
			res.tri_count,
		)
		mesh.mesh_destroy(&res)
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Two 1,024-triangle R=5 spheres at centre distance 6: the lens volume (pi/12)*26*16 = 108.91
//    must come back positive and within 5%. A 256-level face-plane BSP cannot even build here.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_csg_high_res_ball_ball :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	ball_a := bvs_test_uv_sphere({0, 0, 0}, 5, 0.025)
	defer mesh.mesh_destroy(&ball_a)
	ball_b := bvs_test_uv_sphere({6, 0, 0}, 5, 0.025)
	defer mesh.mesh_destroy(&ball_b)

	testing.expectf(
		t,
		ball_a.tri_count >= 1000 && ball_b.tri_count >= 1000,
		"both balls must exceed 1000 triangles, got %d and %d",
		ball_a.tri_count,
		ball_b.tri_count,
	)

	res, ok := bvh_csg_boolean(&ball_a, &ball_b, .Intersect)
	defer mesh.mesh_destroy(&res)
	testing.expect(t, ok, "high-resolution ball/ball Intersect must succeed")
	if !ok {
		return
	}
	testing.expectf(
		t,
		res.tri_count > 0,
		"ball/ball Intersect must emit triangles, got %d",
		res.tri_count,
	)

	// Exact lens volume of two equal spheres: V = pi * (4R + d) * (2R - d)^2 / 12.
	lens := (math.PI / 12.0) * 26.0 * 16.0
	vol := math.abs(res.volume_mm3)
	testing.expectf(
		t,
		vol > 0,
		"closed lens must carry positive volume, got %v (lens target %v)",
		vol,
		lens,
	)
	testing.expectf(
		t,
		math.abs(vol - lens) <= lens * 0.05,
		"lens volume must be within 5%% of %v mm^3, got %v mm^3",
		lens,
		vol,
	)
}

// ---------------------------------------------------------------------------------------------
// 3. Disjoint boxes: Intersect is empty, Union is the sum of both volumes, and the whole pipeline
//    (BVHs, adjacency, fragments, weld/heal, output mesh) is leak free.
// ---------------------------------------------------------------------------------------------
@(test)
test_bvh_csg_disjoint_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expectf(
			t,
			len(tracker.allocation_map) == 0,
			"bvh split boolean leaked %d allocations",
			len(tracker.allocation_map),
		)
		testing.expectf(
			t,
			len(tracker.bad_free_array) == 0,
			"bvh split boolean saw %d bad frees",
			len(tracker.bad_free_array),
		)
		mem.tracking_allocator_destroy(&tracker)
		free_all(context.temp_allocator)
	}
	alloc := mem.tracking_allocator(&tracker)

	box_a := bvs_test_box_mesh({-1, -1, -1}, {1, 1, 1}, alloc)
	defer mesh.mesh_destroy(&box_a)
	box_b := bvs_test_box_mesh({5, 5, 5}, {7, 7, 7}, alloc)
	defer mesh.mesh_destroy(&box_b)

	inter, inter_ok := bvh_csg_boolean(&box_a, &box_b, .Intersect, 1e-7, alloc)
	defer mesh.mesh_destroy(&inter)
	testing.expectf(
		t,
		inter.tri_count == 0,
		"disjoint Intersect must emit no triangles, got %d",
		inter.tri_count,
	)
	testing.expect(t, !inter_ok, "disjoint Intersect must report ok=false")

	union_res, union_ok := bvh_csg_boolean(&box_a, &box_b, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&union_res)
	testing.expect(t, union_ok, "disjoint Union must succeed")
	vol := math.abs(union_res.volume_mm3)
	testing.expectf(
		t,
		math.abs(vol - 16.0) <= 0.01,
		"disjoint Union volume must be 16.0 mm^3, got %v mm^3",
		vol,
	)
	testing.expect(t, union_res.watertight, "disjoint Union of two closed boxes must stay watertight")
}
