package mesh

import "core:math"
import "core:mem"
import "core:testing"

// Role: Analytical parity, watertightness and zero-leak coverage for the voxel
// solid sampler (voxelize.odin) and the marching-tetrahedra isosurface
// (marching_cubes.odin).
// Wiring: Every helper owns its `defer`s, so the tracking-allocator assertions
// can only run in the outer @(test) *after* the helper returned and released
// every allocation it made.

// 10 x 8 x 6 mm axis-aligned box: a 1 mm pitch divides it exactly on all axes,
// so the voxel volume is analytically 480 mm^3 with no aliasing slack.
VMP_BOX_MM3 :: 10.0 * 8.0 * 6.0

// Box SDF probe. Half extents are deliberately off the sampling grid so no
// sample lands exactly on a face: exact level hits collapse a tet cut to a
// degenerate triangle, which mt_emit (correctly) drops.
VMP_SDF_BOX_CENTER :: [3]f64{0.11, -0.07, 0.13}
VMP_SDF_BOX_HALF :: [3]f64{3.05, 2.45, 1.95}
VMP_SDF_BOX_EXTENT :: 4.0
VMP_SDF_BOX_RES :: 32
VMP_SPHERE_RADIUS :: 5.0
VMP_SPHERE_EXTENT :: 7.0
VMP_SPHERE_RES :: 28

// Gyroid shell clipped to a cube. The clip keeps the periodic sheet bounded and
// closed; `sdf_gyroid_shell` is only an approximation of a signed distance, so
// the parity tolerance below is measured against the field, not against |x|.
VMP_GYROID_CELL_MM :: 10.0
VMP_GYROID_THICK_MM :: 0.8
VMP_GYROID_CLIP_MM :: 5.0
VMP_GYROID_EXTENT_MM :: 6.0
VMP_GYROID_RES :: 32

@(private = "file")
vmp_sphere_sdf :: proc(p: [3]f64, user: rawptr) -> f64 {
	return sdf_sphere(p, {}, VMP_SPHERE_RADIUS)
}

@(private = "file")
vmp_box_sdf :: proc(p: [3]f64, user: rawptr) -> f64 {
	return sdf_box(p, VMP_SDF_BOX_CENTER, VMP_SDF_BOX_HALF)
}

@(private = "file")
vmp_gyroid_sdf :: proc(p: [3]f64, user: rawptr) -> f64 {
	return max(
		sdf_gyroid_shell(p, VMP_GYROID_CELL_MM, VMP_GYROID_THICK_MM),
		sdf_box(p, {}, {VMP_GYROID_CLIP_MM, VMP_GYROID_CLIP_MM, VMP_GYROID_CLIP_MM}),
	)
}

// 1 mm pitch on a 10 x 8 x 6 box: 480 filled cells, and the exposed-face mesh
// must reproduce that voxel volume bit-for-bit (every face is axis aligned).
@(private = "file")
vmp_check_voxel_box :: proc(t: ^testing.T, alloc: mem.Allocator) {
	m := make_box_mesh(10, 8, 6, alloc)
	defer mesh_destroy(&m)
	b := bvh_build(&m, alloc)
	defer bvh_destroy(&b)

	vg, ok := voxelize_solid_bvh(&m, &b, 1.0, allocator = alloc)
	defer voxel_grid_destroy(&vg)
	testing.expect(t, ok, "a closed 10x8x6 box must voxelize at 1 mm")
	if !ok {
		return
	}

	// Aligned pitch: the grid is exactly 10 x 8 x 6 cells with no clamping.
	testing.expect_value(t, vg.nx, 10)
	testing.expect_value(t, vg.ny, 8)
	testing.expect_value(t, vg.nz, 6)
	testing.expect(t, !vg.pitch_clamped, "1 mm pitch must not be coarsened for max_dim")
	testing.expect_value(t, vg.pitch_mm, 1.0)
	testing.expect_value(t, len(vg.solid), 480)
	// A closed mesh never leaves an unpaired column crossing.
	testing.expect_value(t, vg.odd_columns, 0)
	testing.expect_value(t, vg.solid_count, 480)

	pitch := f64(vg.pitch_mm)
	voxel_volume := f64(vg.solid_count) * pitch * pitch * pitch
	testing.expectf(
		t,
		abs(voxel_volume - VMP_BOX_MM3) < 0.15 * VMP_BOX_MM3,
		"voxel volume %v must approximate 480 mm^3",
		voxel_volume,
	)
	// The pitch divides every extent exactly, so the count is not merely close.
	testing.expect_value(t, voxel_volume, VMP_BOX_MM3)

	out := voxel_to_mesh(&vg, allocator = alloc)
	defer mesh_destroy(&out)
	testing.expect(t, out.watertight, "the exposed-face voxel mesh must be watertight")
	testing.expect(t, out.tri_count > 0, "the exposed-face voxel mesh must not be empty")
	testing.expect(t, out.volume_mm3 > 0, "the voxel mesh must enclose positive volume")
	testing.expectf(
		t,
		abs(out.volume_mm3 - voxel_volume) < 1e-3,
		"voxel mesh volume %v must match the voxel volume %v",
		out.volume_mm3,
		voxel_volume,
	)
	// 6 faces x 2 tris x 2 offsets: 10x8 (2), 10x6 (2), 8x6 (2).
	testing.expect_value(t, out.tri_count, 4 * (10 * 8 + 10 * 6 + 8 * 6))
}

// A slab floating in z in [4, 8]: every column needs exactly 4 mm of vertical
// drop support, so the support volume is footprint * clearance.
@(private = "file")
vmp_check_voxel_supports :: proc(t: ^testing.T, alloc: mem.Allocator) {
	clearance :: 4.0
	m := make_box_mesh(10, 8, 4, alloc)
	defer mesh_destroy(&m)
	for i in 0 ..< len(m.vz) {
		m.vz[i] += 4
	}
	for i in 0 ..< m.tri_count {
		m.cz[i] += 4
	}
	m.bounds_min[2] += 4
	m.bounds_max[2] += 4

	b := bvh_build(&m, alloc)
	defer bvh_destroy(&b)
	vg, ok := voxelize_solid_bvh(&m, &b, 1.0, allocator = alloc)
	defer voxel_grid_destroy(&vg)
	testing.expect(t, ok, "a floating slab must voxelize")
	if !ok {
		return
	}

	// The grid starts at the build plate, not at the part, so z spans 0..8.
	testing.expect_value(t, vg.origin_mm[2], 0.0)
	testing.expect_value(t, vg.nz, 8)
	testing.expect_value(t, vg.solid_count, 10 * 8 * 4)
	testing.expect_value(t, vg.odd_columns, 0)

	support := voxel_mark_fdm_supports(&vg)
	footprint := 10.0 * 8.0
	expected := footprint * clearance
	testing.expect(t, support > 0, "a floating slab must produce support material")
	testing.expectf(
		t,
		abs(support - expected) < 0.20 * expected,
		"support volume %v must approximate footprint * clearance = %v",
		support,
		expected,
	)
	testing.expect_value(t, support, expected)
	testing.expect_value(t, vg.support_count, 10 * 8 * 4)
	// Every cell under the slab (centers 0.5 .. 3.5) is support.
	testing.expect_value(t, voxel_get(&vg, 0, 0, 0), 2)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 3), 2)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 4), 1)
	testing.expect_value(t, voxel_get(&vg, 0, 0, 7), 1)
	// Re-running the drop analysis is idempotent.
	testing.expect_value(t, voxel_mark_fdm_supports(&vg), support)

	part := voxel_to_mesh(&vg, allocator = alloc)
	defer mesh_destroy(&part)
	testing.expect(t, part.watertight, "the part-only voxel mesh must be watertight")
	testing.expect_value(t, part.volume_mm3, footprint * 4.0)

	// Supports only exist above the plate, so the combined mesh stays closed
	// and adds exactly the support volume.
	combined := voxel_to_mesh(&vg, true, alloc)
	defer mesh_destroy(&combined)
	testing.expect(t, combined.watertight, "the part + support voxel mesh must be watertight")
	testing.expectf(
		t,
		abs(combined.volume_mm3 - (footprint * 4.0 + support)) < 1e-3,
		"combined volume %v must be part + support = %v",
		combined.volume_mm3,
		footprint * 4.0 + support,
	)
	testing.expect(t, combined.bounds_min[2] >= 0, "no support geometry may dip below the plate")
}

// Both analytic primitives must be reproduced to sub-cell accuracy, stay
// watertight, and enclose the analytic volume (up to chordal error).
@(private = "file")
vmp_check_marching_sphere_box :: proc(t: ^testing.T, alloc: mem.Allocator) {
	lo := [3]f64{-VMP_SPHERE_EXTENT, -VMP_SPHERE_EXTENT, -VMP_SPHERE_EXTENT}
	hi := [3]f64{VMP_SPHERE_EXTENT, VMP_SPHERE_EXTENT, VMP_SPHERE_EXTENT}
	sphere_cell := (hi[0] - lo[0]) / f64(VMP_SPHERE_RES)

	sphere, sphere_ok := marching_tet_isosurface(
		vmp_sphere_sdf,
		nil,
		lo,
		hi,
		VMP_SPHERE_RES,
		VMP_SPHERE_RES,
		VMP_SPHERE_RES,
		allocator = alloc,
	)
	defer mesh_destroy(&sphere)
	testing.expect(t, sphere_ok, "an R = 5 sphere must extract an isosurface")
	if sphere_ok {
		sphere_err: f64
		for i in 0 ..< len(sphere.vx) {
			p := [3]f64{f64(sphere.vx[i]), f64(sphere.vy[i]), f64(sphere.vz[i])}
			sphere_err = max(sphere_err, abs(sdf_sphere(p, {}, VMP_SPHERE_RADIUS)))
		}
		testing.expectf(
			t,
			sphere_err < sphere_cell * 0.5,
			"every sphere vertex must sit on the zero level set, max |sdf| = %v (cell %v)",
			sphere_err,
			sphere_cell,
		)
		testing.expect(t, sphere.watertight, "the sphere isosurface must be watertight")
		testing.expect(t, sphere.volume_mm3 > 0, "the sphere isosurface must enclose positive volume")
		analytic := 4.0 * math.PI * VMP_SPHERE_RADIUS * VMP_SPHERE_RADIUS * VMP_SPHERE_RADIUS / 3.0
		testing.expectf(
			t,
			abs(sphere.volume_mm3 - analytic) < 0.05 * analytic,
			"sphere volume %v must be within 5%% of %v",
			sphere.volume_mm3,
			analytic,
		)
		// A closed R = 5 surface cannot leave its own bounds.
		bound := VMP_SPHERE_RADIUS + sphere_cell
		testing.expect(
			t,
			f64(sphere.bounds_min[0]) >= -bound && f64(sphere.bounds_max[0]) <= bound,
			"the sphere isosurface must stay inside its analytic bounds",
		)
	}

	box_lo := [3]f64{-VMP_SDF_BOX_EXTENT, -VMP_SDF_BOX_EXTENT, -VMP_SDF_BOX_EXTENT}
	box_hi := [3]f64{VMP_SDF_BOX_EXTENT, VMP_SDF_BOX_EXTENT, VMP_SDF_BOX_EXTENT}
	box_cell := (box_hi[0] - box_lo[0]) / f64(VMP_SDF_BOX_RES)
	box, box_ok := marching_tet_isosurface(
		vmp_box_sdf,
		nil,
		box_lo,
		box_hi,
		VMP_SDF_BOX_RES,
		VMP_SDF_BOX_RES,
		VMP_SDF_BOX_RES,
		allocator = alloc,
	)
	defer mesh_destroy(&box)
	testing.expect(t, box_ok, "an offset box SDF must extract an isosurface")
	if box_ok {
		box_err: f64
		for i in 0 ..< len(box.vx) {
			p := [3]f64{f64(box.vx[i]), f64(box.vy[i]), f64(box.vz[i])}
			box_err = max(box_err, abs(sdf_box(p, VMP_SDF_BOX_CENTER, VMP_SDF_BOX_HALF)))
		}
		testing.expectf(
			t,
			box_err < box_cell * 0.5,
			"every box vertex must sit on the zero level set, max |sdf| = %v (cell %v)",
			box_err,
			box_cell,
		)
		testing.expect(t, box.watertight, "the box isosurface must be watertight")
		testing.expect(t, box.volume_mm3 > 0, "the box isosurface must enclose positive volume")
		analytic := 8.0 * VMP_SDF_BOX_HALF[0] * VMP_SDF_BOX_HALF[1] * VMP_SDF_BOX_HALF[2]
		testing.expectf(
			t,
			abs(box.volume_mm3 - analytic) < 0.03 * analytic,
			"box volume %v must be within 3%% of %v",
			box.volume_mm3,
			analytic,
		)
	}
}

// A bounded gyroid sheet must stay finite and inside the clip box, with every
// interior vertex on the periodic zero level set. Rejections must be clean.
@(private = "file")
vmp_check_marching_gyroid_and_guards :: proc(t: ^testing.T, alloc: mem.Allocator) {
	lo := [3]f64{-VMP_GYROID_EXTENT_MM, -VMP_GYROID_EXTENT_MM, -VMP_GYROID_EXTENT_MM}
	hi := [3]f64{VMP_GYROID_EXTENT_MM, VMP_GYROID_EXTENT_MM, VMP_GYROID_EXTENT_MM}
	cell := (hi[0] - lo[0]) / f64(VMP_GYROID_RES)

	// Voxel guards run first: they need a live temp allocator for the internal
	// watertightness pass, and the marching extraction below installs its own
	// temp arena. Empty input and non-positive pitches must be rejected flat.
	empty: Tri_Mesh
	empty_b: BVH
	empty_vg, empty_vox_ok := voxelize_solid_bvh(&empty, &empty_b, 1.0, allocator = alloc)
	defer voxel_grid_destroy(&empty_vg)
	testing.expect(t, !empty_vox_ok, "an empty mesh must not voxelize")
	testing.expect_value(t, len(empty_vg.solid), 0)

	probe := make_box_mesh(4, 4, 4, alloc)
	defer mesh_destroy(&probe)
	probe_b := bvh_build(&probe, alloc)
	defer bvh_destroy(&probe_b)
	_, zero_pitch_ok := voxelize_solid_bvh(&probe, &probe_b, 0, allocator = alloc)
	_, negative_pitch_ok := voxelize_solid_bvh(&probe, &probe_b, -2.0, allocator = alloc)
	testing.expect(t, !zero_pitch_ok, "a zero pitch must be rejected")
	testing.expect(t, !negative_pitch_ok, "a negative pitch must be rejected")

	gyroid, ok := marching_tet_isosurface(
		vmp_gyroid_sdf,
		nil,
		lo,
		hi,
		VMP_GYROID_RES,
		VMP_GYROID_RES,
		VMP_GYROID_RES,
		allocator = alloc,
	)
	defer mesh_destroy(&gyroid)
	testing.expect(t, ok, "a clipped gyroid shell must extract a non-empty isosurface")
	if ok {
		testing.expect(t, gyroid.tri_count > 0, "the gyroid isosurface must contain triangles")
		testing.expect(t, len(gyroid.vx) == gyroid.tri_count * 3)
		inside := true
		finite := true
		level_err: f64
		sheet_err: f64
		limit := VMP_GYROID_CLIP_MM + cell
		for i in 0 ..< len(gyroid.vx) {
			x, y, z := f64(gyroid.vx[i]), f64(gyroid.vy[i]), f64(gyroid.vz[i])
			if math.is_nan(x) || math.is_inf(x, 0) ||
			   math.is_nan(y) || math.is_inf(y, 0) ||
			   math.is_nan(z) || math.is_inf(z, 0) {
				finite = false
				continue
			}
			if abs(x) > limit || abs(y) > limit || abs(z) > limit {
				inside = false
			}
			p := [3]f64{x, y, z}
			// The clipped field is what the extraction zeroes; it is zero on the
			// clip walls too, where the pure gyroid sheet does not reach.
			level_err = max(level_err, abs(vmp_gyroid_sdf(p, nil)))
			face_gap := VMP_GYROID_CLIP_MM - max(abs(x), max(abs(y), abs(z)))
			if face_gap > cell {
				sheet_err = max(sheet_err, abs(sdf_gyroid_shell(p, VMP_GYROID_CELL_MM, VMP_GYROID_THICK_MM)))
			}
		}
		testing.expect(t, finite, "gyroid vertices must be finite")
		testing.expect(t, inside, "gyroid vertices must stay inside the clip bounds")
		testing.expectf(
			t,
			level_err < cell,
			"gyroid vertices must sit on the clipped zero level set, max %v (cell %v)",
			level_err,
			cell,
		)
		testing.expectf(
			t,
			sheet_err < cell,
			"interior gyroid vertices must sit on the shell, max %v (cell %v)",
			sheet_err,
			cell,
		)
		testing.expect(t, gyroid.surface_area_mm2 > 0 && !math.is_inf(gyroid.surface_area_mm2, 0))
	}

	// Guards: every rejected marching-tet input returns ok = false and allocates
	// nothing, so the tracking allocator must stay empty.
	_, nil_fn_ok := marching_tet_isosurface(nil, nil, lo, hi, 8, 8, 8, allocator = alloc)
	_, zero_res_ok := marching_tet_isosurface(vmp_gyroid_sdf, nil, lo, hi, 8, 0, 8, allocator = alloc)
	_, negative_res_ok := marching_tet_isosurface(vmp_gyroid_sdf, nil, lo, hi, 8, 8, -4, allocator = alloc)
	_, flat_ok := marching_tet_isosurface(vmp_gyroid_sdf, nil, lo, lo, 8, 8, 8, allocator = alloc)
	_, inverted_ok := marching_tet_isosurface(vmp_gyroid_sdf, nil, hi, lo, 8, 8, 8, allocator = alloc)
	_, huge_ok := marching_tet_isosurface(vmp_gyroid_sdf, nil, lo, hi, 4_000_000, 1, 1, allocator = alloc)
	testing.expect(
		t,
		!nil_fn_ok && !zero_res_ok && !negative_res_ok && !flat_ok && !inverted_ok && !huge_ok,
		"invalid marching-tet inputs must be rejected",
	)
}

@(test)
test_voxelize_box_volume_and_exposed_mesh :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	vmp_check_voxel_box(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_voxelize_support_volume_overhang :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	vmp_check_voxel_supports(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_marching_tets_sphere_and_box_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	vmp_check_marching_sphere_box(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_marching_tets_gyroid_and_invalid_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	vmp_check_marching_gyroid_and_guards(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
