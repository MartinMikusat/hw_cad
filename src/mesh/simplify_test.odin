package mesh

import "core:math"
import "core:mem"
import "core:testing"

// Latitude/longitude sphere grid (radius in mm) built inside the tests so the simplifier suite
// needs no external asset. `lat` bands x `lon` segments, each quad split into two triangles; the
// degenerate pole fans are skipped so every emitted triangle has a real area.
simplify_test_sphere :: proc(radius: f32, lat, lon: int, allocator := context.allocator) -> Tri_Mesh {
	rings := make([][3]f32, (lat + 1) * lon, context.temp_allocator)
	r := f64(radius)
	for i := 0; i <= lat; i += 1 {
		theta := math.PI * f64(i) / f64(lat)
		st := math.sin(theta)
		ct := math.cos(theta)
		for j := 0; j < lon; j += 1 {
			phi := 2.0 * math.PI * f64(j) / f64(lon)
			rings[i * lon + j] = [3]f32{
				f32(r * st * math.cos(phi)),
				f32(r * ct),
				f32(r * st * math.sin(phi)),
			}
		}
	}
	tris := make([dynamic][3][3]f32, 0, lat * lon * 2, context.temp_allocator)
	for i := 0; i < lat; i += 1 {
		for j := 0; j < lon; j += 1 {
			j1 := (j + 1) % lon
			a := rings[i * lon + j]
			b := rings[(i + 1) * lon + j]
			c := rings[(i + 1) * lon + j1]
			d := rings[i * lon + j1]
			// North pole band: `a == d` sits on the pole, south pole band: `b == c`.
			if i != lat - 1 {
				append(&tris, [3][3]f32{a, b, c})
			}
			if i != 0 {
				append(&tris, [3][3]f32{a, c, d})
			}
		}
	}
	return mesh_from_triangles(tris[:], allocator, false)
}

@(test)
test_simplify_sphere_reduction :: proc(t: ^testing.T) {
	src := simplify_test_sphere(10.0, 24, 48)
	defer mesh_destroy(&src)
	testing.expectf(t, src.tri_count > 1000, "test sphere must be dense, got %v tris", src.tri_count)
	testing.expect(t, src.volume_mm3 != 0.0, "test sphere must enclose a volume")

	cell: f32 = 3.0
	res, ok := mesh_simplify_cluster(&src, cell)
	defer mesh_destroy(&res.mesh)
	if !testing.expect(t, ok, "cluster simplify must accept a normal mesh") {
		return
	}

	testing.expect_value(t, res.src_tris, src.tri_count)
	testing.expect_value(t, res.dst_tris, res.mesh.tri_count)
	testing.expect_value(t, res.cell_mm, cell)
	testing.expectf(t, res.dst_tris > 0, "simplified sphere must keep triangles, got %v", res.dst_tris)
	testing.expectf(
		t,
		res.dst_tris * 2 <= res.src_tris,
		"expected at least a 2x reduction, got %v -> %v",
		res.src_tris,
		res.dst_tris,
	)
	want_ratio := f64(res.dst_tris) / f64(res.src_tris)
	testing.expectf(
		t,
		math.abs(res.reduction_ratio - want_ratio) < 1e-12,
		"reduction_ratio must be dst/src: got %v want %v",
		res.reduction_ratio,
		want_ratio,
	)

	// Cluster representatives stay inside their own cell, so the box may shrink but never grow, and
	// it can only shrink by the extent of the cells whose extreme vertices disappear.
	tol := 2.0 * f64(cell)
	for axis in 0 ..< 3 {
		dmin := f64(res.mesh.bounds_min[axis]) - f64(src.bounds_min[axis])
		dmax := f64(res.mesh.bounds_max[axis]) - f64(src.bounds_max[axis])
		testing.expectf(t, dmin >= -1e-4 && dmin <= tol, "axis %v min drifted by %v (tol %v)", axis, dmin, tol)
		testing.expectf(t, dmax <= 1e-4 && dmax >= -tol, "axis %v max drifted by %v (tol %v)", axis, dmax, tol)
	}

	// Volume magnitude survives (clustering is a resampling, not a carving) and the winding is not
	// flipped: the sphere handedness is whatever the grid produces, so compare magnitudes + sign.
	src_vol := math.abs(src.volume_mm3)
	dst_vol := math.abs(res.mesh.volume_mm3)
	testing.expectf(t, dst_vol > 0.5 * src_vol, "volume collapsed: %v vs source %v", dst_vol, src_vol)
	testing.expectf(
		t,
		(res.mesh.volume_mm3 > 0.0) == (src.volume_mm3 > 0.0),
		"clustering must not flip the winding",
	)
}

@(test)
test_simplify_target_respects_budget :: proc(t: ^testing.T) {
	dense := simplify_test_sphere(10.0, 40, 80)
	defer mesh_destroy(&dense)
	testing.expectf(t, dense.tri_count > 4000, "test sphere must be dense, got %v tris", dense.tri_count)

	target := 700
	res, ok := mesh_simplify_target(&dense, target)
	defer mesh_destroy(&res.mesh)
	if !testing.expect(t, ok, "target simplify must succeed") {
		return
	}
	testing.expect_value(t, res.src_tris, dense.tri_count)
	testing.expect_value(t, res.dst_tris, res.mesh.tri_count)
	testing.expectf(t, res.dst_tris > 0, "target simplify must not return an empty mesh")
	testing.expectf(
		t,
		res.dst_tris <= target,
		"budget of %v triangles violated: got %v",
		target,
		res.dst_tris,
	)
	testing.expectf(t, res.cell_mm > 0.0, "search must settle on a positive cell, got %v", res.cell_mm)
	testing.expectf(t, res.reduction_ratio < 1.0, "reduction_ratio must drop below 1, got %v", res.reduction_ratio)

	// A mesh already inside the budget is cloned at full detail instead of being simplified.
	box := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&box)

	clone, clone_ok := mesh_simplify_target(&box, box.tri_count + 100)
	defer mesh_destroy(&clone.mesh)
	if !testing.expect(t, clone_ok, "full-detail clone path must succeed") {
		return
	}
	testing.expect_value(t, clone.src_tris, box.tri_count)
	testing.expect_value(t, clone.dst_tris, box.tri_count)
	testing.expect_value(t, clone.cell_mm, f32(0.0))
	testing.expect_value(t, clone.reduction_ratio, 1.0)
	testing.expect_value(t, clone.mesh.volume_mm3, box.volume_mm3)
	testing.expect(
		t,
		raw_data(clone.mesh.vx) != raw_data(box.vx),
		"the clone must own its own vertex storage",
	)
}

@(test)
test_simplify_rejects_invalid :: proc(t: ^testing.T) {
	// nil mesh.
	_, nil_ok := mesh_simplify_cluster(nil, 1.0)
	testing.expect(t, !nil_ok, "nil mesh must be rejected by the cluster simplifier")
	_, nil_target_ok := mesh_simplify_target(nil, 10)
	testing.expect(t, !nil_target_ok, "nil mesh must be rejected by the target simplifier")

	// Empty mesh (no triangles).
	empty: Tri_Mesh
	_, empty_ok := mesh_simplify_cluster(&empty, 1.0)
	testing.expect(t, !empty_ok, "empty mesh must be rejected by the cluster simplifier")
	_, empty_ok = mesh_simplify_target(&empty, 10)
	testing.expect(t, !empty_ok, "empty mesh must be rejected by the target simplifier")

	src := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&src)

	zero: f32 = 0.0
	bad_cells := [5]f32{0.0, -1.0, -0.25, zero / zero, 1.0 / zero}
	for bad in bad_cells {
		_, ok := mesh_simplify_cluster(&src, bad)
		testing.expectf(t, !ok, "cell_mm %v must be rejected", bad)
	}

	// Non-positive triangle budgets.
	for bad_target in ([3]int{0, -1, -1000}) {
		_, ok := mesh_simplify_target(&src, bad_target)
		testing.expectf(t, !ok, "target_tris %v must be rejected", bad_target)
	}
}

@(test)
test_simplify_rejects_out_of_range_index :: proc(t: ^testing.T) {
	// One index pointing one past the last vertex used to walk off `vcell[...]` / the SoA arrays.
	src := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&src)
	last := u32(len(src.vx))
	for bad in ([2]u32{last, last + 4096}) {
		src.idx[0] = bad
		cluster, cluster_ok := mesh_simplify_cluster(&src, 1.0)
		defer mesh_destroy(&cluster.mesh)
		testing.expectf(t, !cluster_ok, "index %v out of range must be rejected by the cluster simplifier", bad)

		target, target_ok := mesh_simplify_target(&src, 2)
		defer mesh_destroy(&target.mesh)
		testing.expectf(t, !target_ok, "index %v out of range must be rejected by the target simplifier", bad)
	}

	// The same mesh with in-range indices still simplifies.
	src.idx[0] = 0
	repaired, repaired_ok := mesh_simplify_cluster(&src, 1.0)
	defer mesh_destroy(&repaired.mesh)
	testing.expect(t, repaired_ok, "repaired indices must simplify again")
}

@(test)
test_simplify_welded_box_keeps_watertight :: proc(t: ^testing.T) {
	src := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&src)
	testing.expect(t, src.watertight, "test box must be watertight")
	testing.expect_value(t, src.tri_count, 12)
	testing.expect_value(t, len(src.vx), 36) // triangle soup before welding

	// A cell far smaller than the box keeps every corner in its own cell, so only the duplicated
	// soup vertices are welded: 36 -> 8 vertices, still 12 watertight triangles.
	res, ok := mesh_simplify_cluster(&src, 0.5)
	defer mesh_destroy(&res.mesh)
	if !testing.expect(t, ok, "cluster simplify must accept the box") {
		return
	}
	testing.expect_value(t, res.dst_tris, src.tri_count)
	testing.expect_value(t, res.mesh.tri_count, 12)
	testing.expect_value(t, len(res.mesh.vx), 8)
	testing.expect_value(t, len(res.mesh.idx), 36)
	testing.expectf(t, len(res.mesh.vx) < len(src.vx), "welded output must use fewer vertices than the soup")
	for i in res.mesh.idx {
		testing.expectf(t, int(i) < len(res.mesh.vx), "welded index %v out of range", i)
	}
	testing.expect(t, res.mesh.watertight, "welded closed box must stay watertight")
	testing.expectf(
		t,
		math.abs(res.mesh.volume_mm3 - src.volume_mm3) < 1e-6 * math.abs(src.volume_mm3),
		"welding must not change the box volume: got %v want %v",
		res.mesh.volume_mm3,
		src.volume_mm3,
	)
}

@(test)
test_simplify_drops_duplicate_and_collinear_faces :: proc(t: ^testing.T) {
	a := [3]f32{0, 0, 0}
	b := [3]f32{10, 0, 0}
	c := [3]f32{0, 10, 0}
	d := [3]f32{5, 0, 0} // lies on edge a-b, so {a,d,b} is collinear (zero area)
	tris := [3][3][3]f32{
		{a, b, c},
		{b, c, a}, // same face, rotated: must deduplicate to one triangle
		{a, d, b}, // collinear: must be dropped
	}
	src := mesh_from_triangles(tris[:], context.allocator, false)
	defer mesh_destroy(&src)

	res, ok := mesh_simplify_cluster(&src, 1.0)
	defer mesh_destroy(&res.mesh)
	if !testing.expect(t, ok, "cluster simplify must accept a soup with duplicates") {
		return
	}
	testing.expect_value(t, res.src_tris, 3)
	testing.expect_value(t, res.dst_tris, 1)
	testing.expect_value(t, res.mesh.tri_count, 1)
	testing.expect_value(t, len(res.mesh.vx), 3) // only referenced cells are kept
	testing.expectf(
		t,
		math.abs(res.mesh.surface_area_mm2 - 50.0) < 1e-4,
		"the single surviving face must keep its area, got %v",
		res.mesh.surface_area_mm2,
	)
}

@(test)
test_simplify_target_high_ratio_stays_accurate :: proc(t: ^testing.T) {
	dense := simplify_test_sphere(10.0, 16, 32)
	defer mesh_destroy(&dense)
	src_tris := dense.tri_count
	testing.expectf(t, src_tris > 900, "test sphere must be dense, got %v tris", src_tris)

	// 80% of the source: a high ratio needs the geometric bracket to resolve finely instead of
	// collapsing the whole range in a couple of probes.
	target := src_tris * 4 / 5
	res, ok := mesh_simplify_target(&dense, target)
	defer mesh_destroy(&res.mesh)
	if !testing.expect(t, ok, "high-ratio target simplify must succeed") {
		return
	}
	testing.expect_value(t, res.src_tris, src_tris)
	testing.expect_value(t, res.dst_tris, res.mesh.tri_count)
	testing.expectf(t, res.dst_tris <= target, "budget of %v triangles violated: got %v", target, res.dst_tris)
	testing.expectf(
		t,
		res.dst_tris * 10 >= target * 6,
		"high-ratio result is too coarse: got %v of the %v budget",
		res.dst_tris,
		target,
	)
	testing.expectf(t, res.reduction_ratio > 0.5 && res.reduction_ratio < 1.0, "ratio out of range: %v", res.reduction_ratio)
}

@(test)
test_simplify_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	{
		src := simplify_test_sphere(10.0, 12, 24, alloc)
		defer mesh_destroy(&src)

		cluster, cluster_ok := mesh_simplify_cluster(&src, 2.5, alloc)
		defer mesh_destroy(&cluster.mesh)
		testing.expect(t, cluster_ok, "cluster simplify must succeed under a tracking allocator")
		testing.expectf(t, cluster.dst_tris > 0, "cluster simplify must keep triangles")

		target, target_ok := mesh_simplify_target(&src, 300, alloc)
		defer mesh_destroy(&target.mesh)
		testing.expect(t, target_ok, "target simplify must succeed under a tracking allocator")
		testing.expectf(t, target.dst_tris <= 300, "budget violated: got %v", target.dst_tris)

		clone, clone_ok := mesh_simplify_target(&src, src.tri_count + 10, alloc)
		defer mesh_destroy(&clone.mesh)
		testing.expect(t, clone_ok, "clone path must succeed under a tracking allocator")
		testing.expect_value(t, clone.dst_tris, src.tri_count)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
