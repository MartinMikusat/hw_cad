package mesh

import "core:math"
import "core:mem"
import "core:testing"

// Role: Analytical parity, invariance and zero-leak coverage for the LOD simplifier
//       (simplify.odin) and the PCA OBB / 6-axis FDM orienter (orient.odin).
// Wiring: Complements the sibling simplify_test.odin / orient_test.odin suites. Every local
//         symbol is `sop_`-prefixed so nothing can collide, and every owning `defer` lives inside
//         a helper proc so the tracking-allocator assertions only run after all storage is
//         released (the outer @(test) body owns no allocation of its own).

// ---------------------------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------------------------

// Closed cylinder (side bands + both caps, outward wound) with `seg` radial segments and
// `rings` vertical bands: seg*rings*2 + seg*2 triangles (24x16 => 816, i.e. a dense LOD input).
sop_cylinder_mesh :: proc(radius, height: f32, seg, rings: int, allocator := context.allocator) -> Tri_Mesh {
	sides := max(seg, 3)
	bands := max(rings, 1)
	r := f64(radius)
	h := f64(height)
	ring := make([][3]f32, (bands + 1) * sides, context.temp_allocator)
	defer delete(ring, context.temp_allocator)
	for i := 0; i <= bands; i += 1 {
		z := h * f64(i) / f64(bands)
		for j := 0; j < sides; j += 1 {
			ang := 2.0 * math.PI * f64(j) / f64(sides)
			ring[i * sides + j] = [3]f32{f32(r * math.cos(ang)), f32(r * math.sin(ang)), f32(z)}
		}
	}
	bottom := [3]f32{0, 0, 0}
	top := [3]f32{0, 0, f32(h)}
	top_ring := bands * sides
	tris := make([dynamic][3][3]f32, 0, sides * bands * 2 + sides * 2, context.temp_allocator)
	defer delete(tris)
	for i := 0; i < bands; i += 1 {
		for j := 0; j < sides; j += 1 {
			j1 := (j + 1) % sides
			a := ring[i * sides + j]
			b := ring[i * sides + j1]
			c := ring[(i + 1) * sides + j1]
			d := ring[(i + 1) * sides + j]
			append(&tris, [3][3]f32{a, b, c})
			append(&tris, [3][3]f32{a, c, d})
		}
	}
	for j := 0; j < sides; j += 1 {
		j1 := (j + 1) % sides
		// +Z cap keeps the side-band winding, -Z cap is reversed so both normals point outwards.
		append(&tris, [3][3]f32{top, ring[top_ring + j], ring[top_ring + j1]})
		append(&tris, [3][3]f32{bottom, ring[j1], ring[j]})
	}
	return mesh_from_triangles(tris[:], allocator, false)
}

sop_finite3 :: proc(x, y, z: f32) -> bool {
	for v in ([3]f32{x, y, z}) {
		w := f64(v)
		if math.is_nan(w) || math.is_inf(w, 0) {
			return false
		}
	}
	return true
}

// Number of vertices with a NaN/Inf coordinate; a clustered mesh must always report 0.
sop_nonfinite_vertex_count :: proc(m: ^Tri_Mesh) -> int {
	n := 0
	for i := 0; i < len(m.vx); i += 1 {
		if !sop_finite3(m.vx[i], m.vy[i], m.vz[i]) {
			n += 1
		}
	}
	return n
}

sop_dot3 :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

sop_cross3 :: proc(a, b: [3]f64) -> [3]f64 {
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}
}

// Proper rotation: `ax_deg` about +X, then `ay_deg` about +Y (winding and volume sign preserved).
sop_rotate_point :: proc(p: [3]f64, ax_deg, ay_deg: f64) -> [3]f64 {
	ax := ax_deg * math.PI / 180.0
	ay := ay_deg * math.PI / 180.0
	ca, sa := math.cos(ax), math.sin(ax)
	cb, sb := math.cos(ay), math.sin(ay)
	y1 := ca * p[1] - sa * p[2]
	z1 := sa * p[1] + ca * p[2]
	x2 := cb * p[0] + sb * z1
	z2 := -sb * p[0] + cb * z1
	return {x2, y1, z2}
}

// The closed box from make_box_mesh, but every corner is rotated before the triangles are built,
// so the derived slices are allocated exactly once (calling mesh_compute_derived on an already
// built mesh would orphan its previous derived arrays and show up as a tracking-allocator leak).
sop_rotated_box_mesh :: proc(sx, sy, sz: f32, ax_deg, ay_deg: f64, allocator := context.allocator) -> Tri_Mesh {
	corner := [8][3]f64{
		{0, 0, 0},
		{f64(sx), 0, 0},
		{f64(sx), f64(sy), 0},
		{0, f64(sy), 0},
		{0, 0, f64(sz)},
		{f64(sx), 0, f64(sz)},
		{f64(sx), f64(sy), f64(sz)},
		{0, f64(sy), f64(sz)},
	}
	for &c in corner {
		c = sop_rotate_point(c, ax_deg, ay_deg)
	}
	// Same outward-wound 12-triangle layout as make_box_mesh (corner order matches p000..p011).
	wired := [12][3]int{
		{0, 3, 2},
		{0, 2, 1},
		{4, 5, 6},
		{4, 6, 7},
		{0, 1, 5},
		{0, 5, 4},
		{3, 7, 6},
		{3, 6, 2},
		{0, 4, 7},
		{0, 7, 3},
		{1, 2, 6},
		{1, 6, 5},
	}
	tris := [12][3][3]f32{}
	for tri, i in wired {
		a := [3]f32{f32(corner[tri[0]][0]), f32(corner[tri[0]][1]), f32(corner[tri[0]][2])}
		b := [3]f32{f32(corner[tri[1]][0]), f32(corner[tri[1]][1]), f32(corner[tri[1]][2])}
		c := [3]f32{f32(corner[tri[2]][0]), f32(corner[tri[2]][1]), f32(corner[tri[2]][2])}
		tris[i] = [3][3]f32{a, b, c}
	}
	return mesh_from_triangles(tris[:], allocator, true)
}

// ---------------------------------------------------------------------------------------------
// 1) Monotone LOD ladder: count, bounds, finiteness
// ---------------------------------------------------------------------------------------------

sop_simplify_ladder_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := sop_cylinder_mesh(10.0, 30.0, 24, 16, alloc)
	defer mesh_destroy(&src)
	if !testing.expectf(t, src.tri_count >= 700, "test cylinder must be dense, got %v tris", src.tri_count) {
		return
	}
	testing.expect_value(t, sop_nonfinite_vertex_count(&src), 0)

	// Progressively coarser clustering cells over a r=10 / h=30 cylinder.
	cells := [4]f32{1.5, 3.0, 6.0, 12.0}
	prev_tris := src.tri_count
	coarsest := src.tri_count
	strict_steps := 0

	for cell in cells {
		res, ok := mesh_simplify_cluster(&src, cell, alloc)
		defer mesh_destroy(&res.mesh)
		if !testing.expectf(t, ok, "cell %v mm must be accepted", cell) {
			return
		}
		testing.expect_value(t, res.cell_mm, cell)
		testing.expect_value(t, res.src_tris, src.tri_count)
		testing.expect_value(t, res.dst_tris, res.mesh.tri_count)
		testing.expectf(
			t,
			res.dst_tris > 0,
			"cell %v mm collapsed the whole cylinder to nothing",
			cell,
		)
		// Clustering is a resampling, never a random walk: no NaN/Inf may reach the output.
		testing.expect_value(t, sop_nonfinite_vertex_count(&res.mesh), 0)
		testing.expect_value(t, len(res.mesh.idx), res.mesh.tri_count * 3)

		// Monotone reduction: a coarser cell can never emit more triangles than a finer one.
		testing.expectf(
			t,
			res.dst_tris <= prev_tris,
			"triangle count grew from %v to %v at cell %v mm",
			prev_tris,
			res.dst_tris,
			cell,
		)
		if res.dst_tris < prev_tris {
			strict_steps += 1
		}
		prev_tris = res.dst_tris
		coarsest = res.dst_tris

		// Every representative stays inside its own cell, so the box can shrink by at most the
		// cells whose extreme vertices were folded, and it can never grow.
		tol := 2.0 * f64(cell)
		for axis in 0 ..< 3 {
			dmin := f64(res.mesh.bounds_min[axis]) - f64(src.bounds_min[axis])
			dmax := f64(res.mesh.bounds_max[axis]) - f64(src.bounds_max[axis])
			testing.expectf(
				t,
				dmin >= -1e-4 && dmin <= tol,
				"cell %v mm axis %v lost too much min extent: %v (tol %v)",
				cell,
				axis,
				dmin,
				tol,
			)
			testing.expectf(
				t,
				dmax <= 1e-4 && dmax >= -tol,
				"cell %v mm axis %v lost too much max extent: %v (tol %v)",
				cell,
				axis,
				dmax,
				tol,
			)
		}

		// Winding must survive clustering: a flipped normal would flip the signed volume.
		testing.expectf(
			t,
			(res.mesh.volume_mm3 > 0.0) == (src.volume_mm3 > 0.0),
			"cell %v mm flipped the winding (volume %v vs source %v)",
			cell,
			res.mesh.volume_mm3,
			src.volume_mm3,
		)
	}

	testing.expectf(t, strict_steps >= 2, "expected at least two strict reductions, got %v", strict_steps)
	testing.expectf(
		t,
		coarsest * 4 <= src.tri_count,
		"coarsest pass must cut the source by 4x: %v of %v triangles",
		coarsest,
		src.tri_count,
	)
}

@(test)
test_sop_simplify_monotonic_reduction_and_bounds :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	sop_simplify_ladder_checks(t, alloc)

	// Every defer above has run: nothing may still be owned by the tracking allocator.
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 2) Empty / invalid / already-in-budget guards
// ---------------------------------------------------------------------------------------------

sop_simplify_guard_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// nil mesh: both entry points must refuse instead of dereferencing.
	_, nil_cluster_ok := mesh_simplify_cluster(nil, 1.0, alloc)
	testing.expect(t, !nil_cluster_ok, "nil mesh must be rejected by mesh_simplify_cluster")
	_, nil_target_ok := mesh_simplify_target(nil, 16, alloc)
	testing.expect(t, !nil_target_ok, "nil mesh must be rejected by mesh_simplify_target")

	// Structurally empty mesh (no vertices, no triangles).
	empty: Tri_Mesh
	_, empty_cluster_ok := mesh_simplify_cluster(&empty, 1.0, alloc)
	testing.expect(t, !empty_cluster_ok, "empty mesh must be rejected by mesh_simplify_cluster")
	_, empty_target_ok := mesh_simplify_target(&empty, 16, alloc)
	testing.expect(t, !empty_target_ok, "empty mesh must be rejected by mesh_simplify_target")
	mesh_destroy(&empty)

	box := make_box_mesh(10, 20, 30, alloc)
	defer mesh_destroy(&box)
	testing.expect_value(t, box.tri_count, 12)

	// Non-positive / non-finite clustering cells: no allocation, no crash, ok = false.
	zero_cell: f32 = 0.0
	neg_cell: f32 = -2.5
	nan_cell := f32(zero_cell / zero_cell)
	inf_cell := f32(1.0 / zero_cell)
	for bad_cell in ([5]f32{zero_cell, neg_cell, f32(-0.0), nan_cell, inf_cell}) {
		res, ok := mesh_simplify_cluster(&box, bad_cell, alloc)
		testing.expectf(t, !ok, "cell_mm %v must be rejected", bad_cell)
		testing.expectf(t, res.dst_tris == 0 && len(res.mesh.vx) == 0, "rejected cell_mm %v must not emit a mesh", bad_cell)
		mesh_destroy(&res.mesh)
	}

	// Non-positive triangle budgets.
	for bad_target in ([3]int{0, -1, -4096}) {
		res, ok := mesh_simplify_target(&box, bad_target, alloc)
		testing.expectf(t, !ok, "target_tris %v must be rejected", bad_target)
		testing.expectf(t, res.dst_tris == 0 && len(res.mesh.vx) == 0, "rejected target %v must not emit a mesh", bad_target)
		mesh_destroy(&res.mesh)
	}

	// Inconsistent SoA (truncated `vy`) must be refused before any index is followed.
	mismatched := box
	mismatched.vy = mismatched.vy[:len(mismatched.vy) - 1]
	_, mismatched_cluster_ok := mesh_simplify_cluster(&mismatched, 1.0, alloc)
	testing.expect(t, !mismatched_cluster_ok, "truncated SoA must be rejected by mesh_simplify_cluster")
	_, mismatched_target_ok := mesh_simplify_target(&mismatched, 4, alloc)
	testing.expect(t, !mismatched_target_ok, "truncated SoA must be rejected by mesh_simplify_target")

	// Budget at or above the current triangle count: full-detail clone, never a lost mesh.
	for target in ([2]int{box.tri_count, box.tri_count + 1000}) {
		res, ok := mesh_simplify_target(&box, target, alloc)
		defer mesh_destroy(&res.mesh)
		if !testing.expectf(t, ok, "budget %v >= tri_count must succeed", target) {
			continue
		}
		testing.expect_value(t, res.src_tris, box.tri_count)
		testing.expect_value(t, res.dst_tris, box.tri_count)
		testing.expect_value(t, res.mesh.tri_count, box.tri_count)
		testing.expect_value(t, res.cell_mm, f32(0.0))
		testing.expect_value(t, res.reduction_ratio, 1.0)
		testing.expect_value(t, res.mesh.volume_mm3, box.volume_mm3)
		testing.expect_value(t, len(res.mesh.vx), len(box.vx))
		testing.expectf(
			t,
			raw_data(res.mesh.vx) != raw_data(box.vx),
			"the full-detail clone must own its own vertex storage",
		)
	}
}

@(test)
test_sop_simplify_invalid_and_empty_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	sop_simplify_guard_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 3) PCA OBB is rotation invariant (40 x 20 x 10 box, 30 deg about X then 45 deg about Y)
// ---------------------------------------------------------------------------------------------

sop_obb_rotation_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := sop_rotated_box_mesh(40, 20, 10, 30.0, 45.0, alloc)
	defer mesh_destroy(&src)
	testing.expect_value(t, src.tri_count, 12)
	testing.expect_value(t, sop_nonfinite_vertex_count(&src), 0)

	obb, ok := mesh_compute_obb(&src)
	if !testing.expect(t, ok, "rotated box must produce an OBB") {
		return
	}

	// half_ext is sorted descending, so the recovered dimensions must sort to (40, 20, 10).
	want := [3]f64{40.0, 20.0, 10.0}
	for axis in 0 ..< 3 {
		got := 2.0 * obb.half_ext[axis]
		testing.expectf(
			t,
			math.abs(got - want[axis]) < 0.5,
			"OBB extent %v must recover %.1f mm, got %.6f mm",
			axis,
			want[axis],
			got,
		)
		testing.expectf(t, obb.half_ext[axis] >= obb.half_ext[min(axis + 1, 2)], "OBB half extents must stay sorted descending")
	}

	// The AABB of the rotated box has ballooned, yet the OBB volume stays the authored 8000 mm^3.
	aabb_vol := f64(src.bounds_max[0] - src.bounds_min[0]) *
		f64(src.bounds_max[1] - src.bounds_min[1]) *
		f64(src.bounds_max[2] - src.bounds_min[2])
	testing.expectf(t, aabb_vol > 16000.0, "the rotated AABB must be badly inflated, got %.4f mm^3", aabb_vol)
	testing.expectf(
		t,
		math.abs(obb.volume - 8000.0) < 80.0,
		"OBB volume %.6f mm^3 must match 8000 mm^3 within 1%%",
		obb.volume,
	)

	// Axis frame: orthonormal and right-handed, whatever the rotation was.
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			d := sop_dot3(obb.axes[i], obb.axes[j])
			if i == j {
				testing.expectf(t, math.abs(d - 1.0) < 1e-9, "OBB axis %v must be unit length, got %.12f", i, d)
			} else {
				testing.expectf(t, math.abs(d) < 1e-9, "OBB axes %v/%v must be orthogonal, got %.12f", i, j, d)
			}
		}
	}
	det := sop_dot3(sop_cross3(obb.axes[0], obb.axes[1]), obb.axes[2])
	testing.expectf(t, det > 0.0, "OBB basis must be right-handed, got %.12f", det)

	// The OBB center is the rotated box center, independent of the axis frame choice.
	want_center := sop_rotate_point([3]f64{20.0, 10.0, 5.0}, 30.0, 45.0)
	for axis in 0 ..< 3 {
		testing.expectf(
			t,
			math.abs(obb.center[axis] - want_center[axis]) < 0.5,
			"OBB center axis %v must recover %.6f mm, got %.6f mm",
			axis,
			want_center[axis],
			obb.center[axis],
		)
	}
}

@(test)
test_sop_orient_pca_obb_rotation_invariance :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	sop_obb_rotation_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 4) 6-axis FDM orienter puts the largest flat face down (5 mm thin plate stood on its edge)
// ---------------------------------------------------------------------------------------------

sop_fdm_plate_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// 40 x 40 x 5 plate stood vertically: it currently rests on a 5 x 40 = 200 mm^2 edge sliver
	// with a 40 mm build height, while each of its two 40 x 40 = 1600 mm^2 flat faces is vertical.
	plate := make_box_mesh(5, 40, 40, alloc)
	defer mesh_destroy(&plate)
	testing.expect_value(t, plate.tri_count, 12)

	rep, ok := mesh_suggest_fdm_orientation(&plate, 45.0)
	if !testing.expect(t, ok, "6-axis FDM orientation must succeed on a flat plate") {
		return
	}
	if !testing.expectf(t, rep.best_idx >= 0 && rep.best_idx < 6, "best_idx %v out of range", rep.best_idx) {
		return
	}

	names := [6]string{"+Z", "-Z", "+X", "-X", "+Y", "-Y"}
	for cand, i in rep.candidates {
		testing.expectf(t, cand.name == names[i], "candidate %v must be %s, got %s", i, names[i], cand.name)
		testing.expectf(t, !math.is_nan(cand.score), "candidate %s score must be finite", cand.name)
	}

	best := rep.candidates[rep.best_idx]
	testing.expectf(
		t,
		(best.name == "+X") || (best.name == "-X"),
		"expected a flat +/-X build orientation, got %s (score %.4f)",
		best.name,
		best.score,
	)
	// +/-X tie exactly on bed contact, overhang and height, so the earliest candidate wins.
	testing.expectf(t, best.name == "+X", "deterministic tie-break must pick +X, got %s", best.name)

	// The largest flat face is down: full 40 x 40 contact, 5 mm tall, nothing overhanging.
	testing.expectf(t, math.abs(best.bed_contact_area - 1600.0) < 1e-2, "flat base contact %.6f mm^2, want 1600", best.bed_contact_area)
	testing.expectf(t, math.abs(best.support_height - 5.0) < 1e-3, "flat build height %.6f mm, want 5", best.support_height)
	testing.expectf(t, best.overhang_area < 1e-6, "flat base must not overhang, got %.9f mm^2", best.overhang_area)

	// up_dir must agree with the reported name.
	sign: f64 = 1.0
	if best.name == "-X" {
		sign = -1.0
	}
	testing.expectf(t, best.up_dir[0] == sign && best.up_dir[1] == 0.0 && best.up_dir[2] == 0.0, "up_dir %v does not match %s", best.up_dir, best.name)

	// The winner is the global score minimum over all six candidates.
	for cand in rep.candidates {
		testing.expectf(
			t,
			cand.score >= best.score - 1e-9,
			"candidate %s (%.6f) scores below the winner %s (%.6f)",
			cand.name,
			cand.score,
			best.name,
			best.score,
		)
	}

	// The as-authored standing build (+Z up) is the losing alternative: sliver contact and 40 mm tall.
	standing := rep.candidates[0]
	testing.expectf(t, standing.name == "+Z", "candidate 0 must be +Z, got %s", standing.name)
	testing.expectf(t, math.abs(standing.bed_contact_area - 200.0) < 1e-2, "standing contact %.6f mm^2, want 200", standing.bed_contact_area)
	testing.expectf(t, math.abs(standing.support_height - 40.0) < 1e-3, "standing height %.6f mm, want 40", standing.support_height)
	testing.expectf(t, best.score < standing.score, "scores must be ordered: flat %.6f < standing %.6f", best.score, standing.score)

	// Mirrored candidates must score identically (the +/- projection shares |c| and |n|).
	for pair in ([3][2]int{{2, 3}, {4, 5}, {0, 1}}) {
		plus := rep.candidates[pair[0]]
		minus := rep.candidates[pair[1]]
		testing.expectf(
			t,
			math.abs(plus.score - minus.score) < 1e-9,
			"candidates %s/%s must score identically: %.9f vs %.9f",
			plus.name,
			minus.name,
			plus.score,
			minus.score,
		)
		testing.expectf(
			t,
			math.abs(plus.bed_contact_area - minus.bed_contact_area) < 1e-9,
			"candidates %s/%s bed contact must match: %.9f vs %.9f",
			plus.name,
			minus.name,
			plus.bed_contact_area,
			minus.bed_contact_area,
		)
	}

	// Structural guards: no mesh, and an out-of-range support angle.
	_, empty_ok := mesh_suggest_fdm_orientation(nil, 45.0)
	testing.expect(t, !empty_ok, "nil mesh must be rejected by mesh_suggest_fdm_orientation")
	// Runtime (not constant) zero so the two non-finite angles are computed, not folded.
	zero_deg: f64 = 0.0
	nan_deg := zero_deg / zero_deg
	inf_deg := 45.0 / zero_deg
	for bad_deg in ([5]f64{zero_deg, -45.0, 180.0, nan_deg, inf_deg}) {
		_, bad_ok := mesh_suggest_fdm_orientation(&plate, bad_deg)
		testing.expectf(t, !bad_ok, "overhang_deg %v must be rejected", bad_deg)
	}
}

@(test)
test_sop_orient_fdm_six_axis_selects_flat_base :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	sop_fdm_plate_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 5) Target-budget ladder: monotone, inside budget, and bit-deterministic across runs
// ---------------------------------------------------------------------------------------------

sop_target_ladder_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := sop_cylinder_mesh(10.0, 30.0, 24, 16, alloc)
	defer mesh_destroy(&src)
	if !testing.expectf(t, src.tri_count > 400, "test cylinder must be dense, got %v tris", src.tri_count) {
		return
	}

	// The first budget is above the source count (clone path); the rest must shrink monotonically.
	targets := [3]int{src.tri_count + 500, 400, 120}
	prev_tris := src.tri_count + 1
	for target in targets {
		res, ok := mesh_simplify_target(&src, target, alloc)
		defer mesh_destroy(&res.mesh)
		if !testing.expectf(t, ok, "budget %v must be reachable", target) {
			return
		}
		testing.expect_value(t, res.src_tris, src.tri_count)
		testing.expect_value(t, res.dst_tris, res.mesh.tri_count)
		testing.expectf(
			t,
			res.dst_tris > 0 && res.dst_tris <= target,
			"budget %v violated: %v triangles",
			target,
			res.dst_tris,
		)
		testing.expectf(
			t,
			res.dst_tris <= prev_tris,
			"coarser budgets must not grow the count: %v -> %v (budget %v)",
			prev_tris,
			res.dst_tris,
			target,
		)
		testing.expect_value(t, sop_nonfinite_vertex_count(&res.mesh), 0)
		prev_tris = res.dst_tris
	}

	// Two identical calls must produce bit-identical geometry (deterministic clustering).
	first, first_ok := mesh_simplify_target(&src, 250, alloc)
	defer mesh_destroy(&first.mesh)
	second, second_ok := mesh_simplify_target(&src, 250, alloc)
	defer mesh_destroy(&second.mesh)
	if !testing.expect(t, first_ok && second_ok, "repeated target simplify must succeed") {
		return
	}
	testing.expect_value(t, first.dst_tris, second.dst_tris)
	testing.expect_value(t, first.cell_mm, second.cell_mm)
	testing.expect_value(t, len(first.mesh.vx), len(second.mesh.vx))
	testing.expect_value(t, len(first.mesh.idx), len(second.mesh.idx))

	verts_equal := true
	for i := 0; i < min(len(first.mesh.vx), len(second.mesh.vx)); i += 1 {
		if first.mesh.vx[i] != second.mesh.vx[i] ||
		   first.mesh.vy[i] != second.mesh.vy[i] ||
		   first.mesh.vz[i] != second.mesh.vz[i] {
			verts_equal = false
			break
		}
	}
	testing.expect(t, verts_equal, "clustered positions must be bit-identical across runs")

	idx_equal := true
	for i := 0; i < min(len(first.mesh.idx), len(second.mesh.idx)); i += 1 {
		if first.mesh.idx[i] != second.mesh.idx[i] {
			idx_equal = false
			break
		}
	}
	testing.expect(t, idx_equal, "clustered indices must be bit-identical across runs")
	testing.expect_value(t, first.mesh.watertight, second.mesh.watertight)
}

@(test)
test_sop_simplify_target_ladder_deterministic :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	sop_target_ladder_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
