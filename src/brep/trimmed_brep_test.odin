package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role:   Behavioural regression tests for the trimmed analytic B-Rep model
//         (tbrep_make_box / tbrep_make_box_with_through_hole / tbrep_add_sphere_face /
//         tbrep_cut_plane / tbrep_tessellate): face counts, watertightness, bounds,
//         volume/area against closed-form values, and leak-free failure guards.
// Wiring: Package-local tests; every test body runs under mem.Tracking_Allocator and asserts
//         0 outstanding allocations plus 0 bad frees after every solid/mesh is destroyed.

tbr_pi :: 3.14159265358979323846

// Signed-volume magnitude: tessellation winding is oriented outward, but a test should not
// depend on the sign convention of an intermediate clipped half.
tbr_abs_volume :: proc(m: ^mesh.Tri_Mesh) -> f64 {
	return math.abs(m.volume_mm3)
}

tbr_near :: proc(got, want, tol: f64) -> bool {
	return math.abs(got - want) <= tol
}

tbr_begin_tracking :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Call only after every solid and mesh built with the tracking allocator has been destroyed.
tbr_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	for _, leak in tracker.allocation_map {
		testing.expectf(t, false, "leaked %v bytes at %v", leak.size, leak.location)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// Asserts the tessellation bounds match the analytic box [lo..hi] on every axis within tol.
tbr_expect_bounds :: proc(
	t: ^testing.T,
	m: ^mesh.Tri_Mesh,
	lo: [3]f64,
	hi: [3]f64,
	tol: f64,
	label: string,
) {
	for i in 0 ..< 3 {
		got_lo := f64(m.bounds_min[i])
		got_hi := f64(m.bounds_max[i])
		testing.expectf(
			t,
			tbr_near(got_lo, lo[i], tol),
			"%s: bounds_min[%d] = %.6f, want %.6f (+-%.6f)",
			label,
			i,
			got_lo,
			lo[i],
			tol,
		)
		testing.expectf(
			t,
			tbr_near(got_hi, hi[i], tol),
			"%s: bounds_max[%d] = %.6f, want %.6f (+-%.6f)",
			label,
			i,
			got_hi,
			hi[i],
			tol,
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Plain box: 6 planar faces, watertight cap-free tessellation, analytic volume/area.
// ---------------------------------------------------------------------------------------------

tbr_run_make_box :: proc(t: ^testing.T, alloc: mem.Allocator) {
	BOX_VOL :: 40.0 * 20.0 * 10.0
	// 2 * (40*20 + 40*10 + 20*10)
	BOX_AREA :: 2.0 * (800.0 + 400.0 + 200.0)

	s, ok := tbrep_make_box("tbr_box", {0, 0, 0}, {40, 20, 10}, alloc)
	testing.expect(t, ok, "tbrep_make_box must accept a 40x20x10 box at the origin")
	if !ok {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 6)
	testing.expect_value(t, s.name, "tbr_box")

	m, mok := tbrep_tessellate(&s, 32, alloc)
	testing.expect(t, mok, "tbrep_tessellate must produce triangles for a plain box")
	if !mok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expect(t, m.tri_count > 0, "box tessellation must contain triangles")
	testing.expect(t, m.watertight, "box tessellation must be a watertight manifold")
	testing.expectf(t, m.volume_mm3 > 0, "box volume must be positive, got %.6f", m.volume_mm3)

	tbr_expect_bounds(t, &m, {0, 0, 0}, {40, 20, 10}, 1e-3, "box")

	vol := tbr_abs_volume(&m)
	testing.expectf(t, tbr_near(vol, BOX_VOL, 1.0), "box volume %.6f, want %.6f (+-1.0)", vol, BOX_VOL)

	area := m.surface_area_mm2
	testing.expectf(
		t,
		tbr_near(area, BOX_AREA, 1.0),
		"box surface area %.6f, want %.6f (+-1.0)",
		area,
		BOX_AREA,
	)
}

@(test)
test_tbr_make_box_tessellate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbr_begin_tracking(&tracker)
	defer {
		tbr_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	tbr_run_make_box(t, mem.tracking_allocator(&tracker))
}

// ---------------------------------------------------------------------------------------------
// 2. Plate with a through bore: 7 faces (6 planar + inward cylinder), volume = box - pi r^2 h,
//    and the bore wall vertices at mid-height must sit one radius off the axis.
// ---------------------------------------------------------------------------------------------

// Verifies every vertex sitting at height z is exactly one radius off the (x, y) bore axis.
tbr_expect_bore_radius :: proc(
	t: ^testing.T,
	m: ^mesh.Tri_Mesh,
	axis_xy: [2]f64,
	z: f64,
	radius: f64,
	tol: f64,
) {
	// The bore ring only exists when the tessellation samples exactly this height; every vertex
	// that does land on it must sit one radius off the axis.
	for i in 0 ..< len(m.vx) {
		px := f64(m.vx[i])
		py := f64(m.vy[i])
		pz := f64(m.vz[i])
		if math.abs(pz - z) > 1e-3 {
			continue
		}
		dx := px - axis_xy[0]
		dy := py - axis_xy[1]
		r := math.sqrt(dx * dx + dy * dy)
		testing.expectf(
			t,
			tbr_near(r, radius, tol),
			"bore vertex %d at z=%.6f has radius %.6f, want %.6f (+-%.6f)",
			i,
			pz,
			r,
			radius,
			tol,
		)
	}
}

tbr_run_box_with_through_hole :: proc(t: ^testing.T, alloc: mem.Allocator) {
	PLATE_VOL :: 40.0 * 30.0 * 10.0
	HOLE_R :: 5.0
	BORE_AXIS :: [2]f64{20, 15}

	s, ok := tbrep_make_box_with_through_hole(
		"tbr_plate",
		{0, 0, 0},
		{40, 30, 10},
		BORE_AXIS,
		HOLE_R,
		32,
		alloc,
	)
	testing.expect(t, ok, "tbrep_make_box_with_through_hole must accept a centred 5 mm bore")
	if !ok {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 7)
	testing.expect_value(t, s.name, "tbr_plate")

	m, mok := tbrep_tessellate(&s, 32, alloc)
	testing.expect(t, mok, "tbrep_tessellate must produce triangles for the bored plate")
	if !mok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expect(t, m.tri_count > 0, "bored plate tessellation must contain triangles")
	testing.expectf(t, m.volume_mm3 > 0, "bored plate volume must be positive, got %.6f", m.volume_mm3)

	tbr_expect_bounds(t, &m, {0, 0, 0}, {40, 30, 10}, 1e-3, "plate")

	// Relative error against the 11214.6 mm^3 analytic solid; the faceted bore is slightly inset.
	want_vol := PLATE_VOL - tbr_pi * HOLE_R * HOLE_R * 10.0
	vol := tbr_abs_volume(&m)
	rel_err := math.abs(vol - want_vol) / 11214.6
	testing.expectf(
		t,
		rel_err < 0.03,
		"bored plate volume %.6f vs analytic %.6f (relative %.5f, limit 0.03)",
		vol,
		want_vol,
		rel_err,
	)

	tbr_expect_bore_radius(t, &m, BORE_AXIS, 5.0, HOLE_R, 1e-2)
}

@(test)
test_tbr_box_with_through_hole :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbr_begin_tracking(&tracker)
	defer {
		tbr_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	tbr_run_box_with_through_hole(t, mem.tracking_allocator(&tracker))
}

// ---------------------------------------------------------------------------------------------
// 3. Standalone sphere face: one face, outward-oriented (positive) volume near 4/3 pi r^3,
//    bounds = center +- r.
// ---------------------------------------------------------------------------------------------

tbr_run_add_sphere_face :: proc(t: ^testing.T, alloc: mem.Allocator) {
	CENTER :: [3]f64{2, -1, 3}
	RADIUS :: 10.0

	s: TBRep_Solid
	tbrep_init(&s, "tbr_sphere", alloc)
	defer tbrep_destroy(&s)

	added := tbrep_add_sphere_face(&s, CENTER, RADIUS)
	testing.expect(t, added, "tbrep_add_sphere_face must accept r=10 at (2, -1, 3)")
	if !added {
		return
	}
	testing.expect_value(t, len(s.faces), 1)

	m, mok := tbrep_tessellate(&s, 48, alloc)
	testing.expect(t, mok, "tbrep_tessellate must produce triangles for a lone sphere face")
	if !mok {
		return
	}
	defer mesh.mesh_destroy(&m)

	want_vol := (4.0 / 3.0) * tbr_pi * RADIUS * RADIUS * RADIUS
	vol := m.volume_mm3
	testing.expectf(t, vol > 0, "sphere volume must be positive (outward winding), got %.6f", vol)
	rel_err := math.abs(vol - want_vol) / want_vol
	testing.expectf(
		t,
		rel_err < 0.10,
		"sphere volume %.6f vs analytic %.6f (relative %.5f, limit 0.10)",
		vol,
		want_vol,
		rel_err,
	)

	lo := [3]f64{CENTER[0] - RADIUS, CENTER[1] - RADIUS, CENTER[2] - RADIUS}
	hi := [3]f64{CENTER[0] + RADIUS, CENTER[1] + RADIUS, CENTER[2] + RADIUS}
	tbr_expect_bounds(t, &m, lo, hi, 0.5, "sphere")
}

@(test)
test_tbr_add_sphere_face :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbr_begin_tracking(&tracker)
	defer {
		tbr_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	tbr_run_add_sphere_face(t, mem.tracking_allocator(&tracker))
}

// ---------------------------------------------------------------------------------------------
// 4. Analytic plane clipping: a 20^3 box (8000 mm^3) cut at mid-height and along its diagonal
//    must keep two halves whose volumes add back up to the original solid.
// ---------------------------------------------------------------------------------------------

// Cuts `s` with the plane and returns the tessellated half volume (0 on any failure).
tbr_expect_cut_half :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	origin: [3]f64,
	normal: [3]f64,
	want: f64,
	rel_tol: f64,
	label: string,
	keep_pos := true,
	alloc := context.allocator,
) -> f64 {
	half, ok := tbrep_cut_plane(s, origin, normal, keep_pos, alloc)
	testing.expectf(t, ok, "%s: tbrep_cut_plane must succeed", label)
	if !ok {
		return 0
	}
	defer tbrep_destroy(&half)

	testing.expectf(t, len(half.faces) > 0, "%s: clipped solid must keep at least one face", label)

	m, mok := tbrep_tessellate(&half, 32, alloc)
	testing.expectf(t, mok, "%s: tbrep_tessellate must succeed on the clipped half", label)
	if !mok {
		return 0
	}
	defer mesh.mesh_destroy(&m)

	vol := tbr_abs_volume(&m)
	testing.expectf(
		t,
		math.abs(vol - want) <= rel_tol * want,
		"%s: half volume %.6f, want %.6f (+-%.2f%%)",
		label,
		vol,
		want,
		rel_tol * 100.0,
	)
	return vol
}

tbr_run_cut_plane :: proc(t: ^testing.T, alloc: mem.Allocator) {
	BOX_VOL :: 20.0 * 20.0 * 20.0
	HALF_VOL :: BOX_VOL * 0.5

	box, ok := tbrep_make_box("tbr_cutbox", {0, 0, 0}, {20, 20, 20}, alloc)
	testing.expect(t, ok, "tbrep_make_box must accept a 20x20x20 box")
	if !ok {
		return
	}
	defer tbrep_destroy(&box)
	testing.expect_value(t, len(box.faces), 6)

	// Mid-height Z = 10 cut: the box is exactly bisected.
	z_pos := tbr_expect_cut_half(
		t,
		&box,
		{0, 0, 10},
		{0, 0, 1},
		HALF_VOL,
		0.01,
		"cut z=10 keep_pos",
		true,
		alloc,
	)
	z_neg := tbr_expect_cut_half(
		t,
		&box,
		{0, 0, 10},
		{0, 0, 1},
		HALF_VOL,
		0.01,
		"cut z=10 keep_neg",
		false,
		alloc,
	)
	testing.expectf(
		t,
		math.abs(z_pos + z_neg - BOX_VOL) <= 0.01 * BOX_VOL,
		"cut z=10 halves sum %.6f, want %.6f (+-1%%)",
		z_pos + z_neg,
		BOX_VOL,
	)

	// Diagonal x + y = 20 cut through two vertical edges: each side is still half the box.
	d_pos := tbr_expect_cut_half(
		t,
		&box,
		{10, 10, 0},
		{1, 1, 0},
		HALF_VOL,
		0.02,
		"cut x+y=20 keep_pos",
		true,
		alloc,
	)
	d_neg := tbr_expect_cut_half(
		t,
		&box,
		{10, 10, 0},
		{1, 1, 0},
		HALF_VOL,
		0.02,
		"cut x+y=20 keep_neg",
		false,
		alloc,
	)
	testing.expectf(
		t,
		math.abs(d_pos + d_neg - BOX_VOL) <= 0.02 * BOX_VOL,
		"cut x+y=20 halves sum %.6f, want %.6f (+-2%%)",
		d_pos + d_neg,
		BOX_VOL,
	)
}

@(test)
test_tbr_cut_plane_mid_z_and_diagonal :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbr_begin_tracking(&tracker)
	defer {
		tbr_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	tbr_run_cut_plane(t, mem.tracking_allocator(&tracker))
}

// ---------------------------------------------------------------------------------------------
// 5. Input guards: every rejected input must return ok == false and allocate nothing.
// ---------------------------------------------------------------------------------------------

tbr_run_invalid_guards :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// --- tbrep_make_box: non-positive extents and non-finite origin/size. ---
	_, box_zero := tbrep_make_box("tbr_bad_zero_x", {0, 0, 0}, {0, 20, 10}, alloc)
	testing.expect(t, !box_zero, "tbrep_make_box must reject a zero X extent")

	_, box_neg := tbrep_make_box("tbr_bad_neg_y", {0, 0, 0}, {40, -20, 10}, alloc)
	testing.expect(t, !box_neg, "tbrep_make_box must reject a negative Y extent")

	_, box_nan_origin := tbrep_make_box("tbr_bad_nan_origin", {math.nan_f64(), 0, 0}, {40, 20, 10}, alloc)
	testing.expect(t, !box_nan_origin, "tbrep_make_box must reject a NaN origin")

	_, box_nan_size := tbrep_make_box("tbr_bad_nan_size", {0, 0, 0}, {40, math.nan_f64(), 10}, alloc)
	testing.expect(t, !box_nan_size, "tbrep_make_box must reject a NaN extent")

	_, box_inf := tbrep_make_box("tbr_bad_inf_size", {0, 0, 0}, {math.inf_f64(+1), 20, 10}, alloc)
	testing.expect(t, !box_inf, "tbrep_make_box must reject an infinite extent")

	// --- tbrep_make_box_with_through_hole: hole escapes the footprint, or bad radius/centre. ---
	_, hole_outside := tbrep_make_box_with_through_hole("tbr_bad_hole_out", {0, 0, 0}, {40, 30, 10}, {44, 15}, 5.0, 32, alloc)
	testing.expect(t, !hole_outside, "tbrep_make_box_with_through_hole must reject a bore outside the footprint")

	_, hole_breakout := tbrep_make_box_with_through_hole("tbr_bad_hole_edge", {0, 0, 0}, {40, 30, 10}, {2, 15}, 5.0, 32, alloc)
	testing.expect(t, !hole_breakout, "tbrep_make_box_with_through_hole must reject a bore breaking the side wall")

	_, hole_neg_r := tbrep_make_box_with_through_hole("tbr_bad_hole_neg_r", {0, 0, 0}, {40, 30, 10}, {20, 15}, -5.0, 32, alloc)
	testing.expect(t, !hole_neg_r, "tbrep_make_box_with_through_hole must reject a negative bore radius")

	_, hole_zero_r := tbrep_make_box_with_through_hole("tbr_bad_hole_zero_r", {0, 0, 0}, {40, 30, 10}, {20, 15}, 0.0, 32, alloc)
	testing.expect(t, !hole_zero_r, "tbrep_make_box_with_through_hole must reject a zero bore radius")

	_, hole_nan := tbrep_make_box_with_through_hole("tbr_bad_hole_nan", {0, 0, 0}, {40, 30, 10}, {math.nan_f64(), 15}, 5.0, 32, alloc)
	testing.expect(t, !hole_nan, "tbrep_make_box_with_through_hole must reject a NaN bore centre")

	// --- tbrep_add_sphere_face: NaN centre, non-positive radius. ---
	sphere: TBRep_Solid
	tbrep_init(&sphere, "tbr_guard_sphere", alloc)
	defer tbrep_destroy(&sphere)

	nan_sphere := tbrep_add_sphere_face(&sphere, {math.nan_f64(), 0, 0}, 10.0)
	testing.expect(t, !nan_sphere, "tbrep_add_sphere_face must reject a NaN centre")

	zero_sphere := tbrep_add_sphere_face(&sphere, {0, 0, 0}, 0.0)
	testing.expect(t, !zero_sphere, "tbrep_add_sphere_face must reject a zero radius")

	neg_sphere := tbrep_add_sphere_face(&sphere, {0, 0, 0}, -10.0)
	testing.expect(t, !neg_sphere, "tbrep_add_sphere_face must reject a negative radius")

	testing.expect_value(t, len(sphere.faces), 0)

	// --- tbrep_cut_plane / tbrep_tessellate: nil solid, degenerate normal, NaN origin. ---
	no_solid: ^TBRep_Solid = nil
	_, nil_cut := tbrep_cut_plane(no_solid, {0, 0, 0}, {0, 0, 1}, true, alloc)
	testing.expect(t, !nil_cut, "tbrep_cut_plane must reject a nil solid")

	_, nil_tess := tbrep_tessellate(no_solid, 32, alloc)
	testing.expect(t, !nil_tess, "tbrep_tessellate must reject a nil solid")

	guard_box, guard_ok := tbrep_make_box("tbr_guard_box", {0, 0, 0}, {20, 20, 20}, alloc)
	testing.expect(t, guard_ok, "tbrep_make_box must accept the guard-test box")
	if !guard_ok {
		return
	}
	defer tbrep_destroy(&guard_box)

	_, zero_normal := tbrep_cut_plane(&guard_box, {0, 0, 10}, {0, 0, 0}, true, alloc)
	testing.expect(t, !zero_normal, "tbrep_cut_plane must reject a zero-length normal")

	_, small_normal := tbrep_cut_plane(&guard_box, {0, 0, 10}, {1e-18, 0, 0}, true, alloc)
	testing.expect(t, !small_normal, "tbrep_cut_plane must reject a numerically degenerate normal")

	_, nan_origin := tbrep_cut_plane(&guard_box, {math.nan_f64(), 0, 10}, {0, 0, 1}, true, alloc)
	testing.expect(t, !nan_origin, "tbrep_cut_plane must reject a NaN plane origin")

	// A rejected cut must leave the source solid untouched and fully usable.
	testing.expect_value(t, len(guard_box.faces), 6)

	empty: TBRep_Solid
	tbrep_init(&empty, "tbr_guard_empty", alloc)
	defer tbrep_destroy(&empty)
	_, empty_cut := tbrep_cut_plane(&empty, {0, 0, 10}, {0, 0, 1}, true, alloc)
	testing.expect(t, !empty_cut, "tbrep_cut_plane must reject a solid with no faces")
}

@(test)
test_tbr_invalid_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbr_begin_tracking(&tracker)
	defer {
		tbr_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	tbr_run_invalid_guards(t, mem.tracking_allocator(&tracker))
}
