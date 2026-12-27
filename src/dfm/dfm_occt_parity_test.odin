package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: OCCT-oracle parity tests for dfm.odin — clean-box baseline, thin-wall rib detection,
//       analytically known cantilever overhang area, draft-angle discrimination on vertical vs
//       drafted walls, and 1T vs 4T determinism on a multi-feature bracket.
// Wiring: Local `dop_` mesh builders -> mesh.bvh_build -> check / check_all under
//         mem.Tracking_Allocator; every `dop_` run proc owns its defers so the outer `@(test)`
//         only sees a drained tracking allocator (0 leaks, 0 bad frees).

@(private = "file")
dop_expect_clean :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator, tag: string) {
	testing.expectf(t, len(tr.allocation_map) == 0, "%s: leaked %d allocations", tag, len(tr.allocation_map))
	testing.expectf(t, len(tr.bad_free_array) == 0, "%s: saw %d bad frees", tag, len(tr.bad_free_array))
}

@(private = "file")
dop_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Axis-aligned box with outward-facing winding for all twelve triangles.
@(private = "file")
dop_append_box :: proc(tris: ^[dynamic][3][3]f32, lo, hi: [3]f32) {
	c := [8][3]f32{
		{lo[0], lo[1], lo[2]},
		{hi[0], lo[1], lo[2]},
		{hi[0], hi[1], lo[2]},
		{lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]},
		{hi[0], lo[1], hi[2]},
		{hi[0], hi[1], hi[2]},
		{lo[0], hi[1], hi[2]},
	}
	f := [36]int{
		0, 3, 2, 0, 2, 1, // -Z
		4, 5, 6, 4, 6, 7, // +Z
		0, 1, 5, 0, 5, 4, // -Y
		3, 7, 6, 3, 6, 2, // +Y
		0, 4, 7, 0, 7, 3, // -X
		1, 2, 6, 1, 6, 5, // +X
	}
	for i in 0 ..< 12 {
		append(tris, [3][3]f32{c[f[i * 3]], c[f[i * 3 + 1]], c[f[i * 3 + 2]]})
	}
}

@(private = "file")
dop_box_mesh :: proc(lo, hi: [3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(tris)
	dop_append_box(&tris, lo, hi)
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

@(private = "file")
dop_face_point :: #force_inline proc(o, u, v: [3]f32, s, t: f32) -> [3]f32 {
	return [3]f32{o[0] + u[0] * s + v[0] * t, o[1] + u[1] * s + v[1] * t, o[2] + u[2] * s + v[2] * t}
}

// One planar face as an `n` x `n` triangle grid. `u` x `v` must point along the outward normal so
// the emitted winding is CCW seen from outside.
@(private = "file")
dop_append_face_grid :: proc(tris: ^[dynamic][3][3]f32, o, u, v: [3]f32, n: int) {
	inv := 1.0 / f32(n)
	for i in 0 ..< n {
		s0 := f32(i) * inv
		s1 := f32(i + 1) * inv
		for j in 0 ..< n {
			t0 := f32(j) * inv
			t1 := f32(j + 1) * inv
			p00 := dop_face_point(o, u, v, s0, t0)
			p10 := dop_face_point(o, u, v, s1, t0)
			p11 := dop_face_point(o, u, v, s1, t1)
			p01 := dop_face_point(o, u, v, s0, t1)
			append(tris, [3][3]f32{p00, p10, p11})
			append(tris, [3][3]f32{p00, p11, p01})
		}
	}
}

// Subdivided box: six faces of `subdiv` x `subdiv` quads (12 * subdiv^2 triangles).
@(private = "file")
dop_append_grid_box :: proc(tris: ^[dynamic][3][3]f32, lo, hi: [3]f32, subdiv: int) {
	n := clamp(subdiv, 1, 32)
	dx := hi[0] - lo[0]
	dy := hi[1] - lo[1]
	dz := hi[2] - lo[2]
	// -Z and +Z
	dop_append_face_grid(tris, [3]f32{lo[0], lo[1], lo[2]}, [3]f32{0, dy, 0}, [3]f32{dx, 0, 0}, n)
	dop_append_face_grid(tris, [3]f32{lo[0], lo[1], hi[2]}, [3]f32{dx, 0, 0}, [3]f32{0, dy, 0}, n)
	// -Y and +Y
	dop_append_face_grid(tris, [3]f32{lo[0], lo[1], lo[2]}, [3]f32{dx, 0, 0}, [3]f32{0, 0, dz}, n)
	dop_append_face_grid(tris, [3]f32{lo[0], hi[1], lo[2]}, [3]f32{0, 0, dz}, [3]f32{dx, 0, 0}, n)
	// -X and +X
	dop_append_face_grid(tris, [3]f32{lo[0], lo[1], lo[2]}, [3]f32{0, 0, dz}, [3]f32{0, dy, 0}, n)
	dop_append_face_grid(tris, [3]f32{hi[0], lo[1], lo[2]}, [3]f32{0, dy, 0}, [3]f32{0, 0, dz}, n)
}

@(private = "file")
dop_grid_box_mesh :: proc(lo, hi: [3]f32, subdiv: int, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	n := clamp(subdiv, 1, 32)
	tris := make([dynamic][3][3]f32, 0, 12 * n * n, alloc)
	defer delete(tris)
	dop_append_grid_box(&tris, lo, hi, n)
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

// Square frustum around the Z axis: bottom half-size `hb`, top half-size `ht`, extruded to `h`.
// The side faces therefore carry a draft angle of atan((hb - ht) / h) from vertical.
@(private = "file")
dop_frustum_mesh :: proc(hb, ht, h: f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	b0 := [3]f32{-hb, -hb, 0}
	b1 := [3]f32{hb, -hb, 0}
	b2 := [3]f32{hb, hb, 0}
	b3 := [3]f32{-hb, hb, 0}
	t0 := [3]f32{-ht, -ht, h}
	t1 := [3]f32{ht, -ht, h}
	t2 := [3]f32{ht, ht, h}
	t3 := [3]f32{-ht, ht, h}
	tris := [12][3][3]f32{
		{b0, b3, b2}, {b0, b2, b1}, // -Z
		{t0, t1, t2}, {t0, t2, t3}, // +Z
		{b0, b1, t1}, {b0, t1, t0}, // -Y
		{b1, b2, t2}, {b1, t2, t1}, // +X
		{b2, b3, t3}, {b2, t3, t2}, // +Y
		{b3, b0, t0}, {b3, t0, t3}, // -X
	}
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

@(private = "file")
dop_run_clean_box :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// 40 x 30 x 20 box sitting on the bed plane Z = 0.
	m := dop_box_mesh({0, 0, 0}, {40, 30, 20}, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	rp := check(&m, &b, .Printing, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rp)
	testing.expect(t, rp.ok, "clean box must pass the printing check")
	testing.expect_value(t, rp.overhang_tris, 0)
	testing.expect(t, rp.overhang_area_mm2 == 0.0, "clean box has no overhang area")
	testing.expect_value(t, rp.thin_wall_hits, 0)
	testing.expectf(t, math.abs(f64(rp.thickness_min_mm) - 20.0) <= 0.05,
		"box min thickness got %.4f, want 20.0 mm", rp.thickness_min_mm)
	testing.expectf(t, rp.thickness_p95_mm >= 20.0,
		"box p95 thickness got %.4f, want >= 20.0 mm", rp.thickness_p95_mm)

	// Undercuts are produced by the molding/CNC passes; a convex box occludes nothing.
	rc := check(&m, &b, .CNC, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rc)
	testing.expect(t, rc.ok, "clean box must pass the CNC check")
	testing.expect_value(t, rc.undercut_tris, 0)
	testing.expect_value(t, rc.thin_wall_hits, 0)
}

@(test)
test_dop_clean_box_baseline :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dop_run_clean_box(t, mem.tracking_allocator(&tr))
	dop_expect_clean(t, &tr, "clean_box_baseline")
}

@(private = "file")
dop_run_thin_rib :: proc(t: ^testing.T, alloc: mem.Allocator) {
	cfg := DEFAULT_CONFIG
	cfg.min_wall_mm = 1.2

	// Thin vertical rib: 0.8 mm thick x 20 mm wide x 15 mm tall.
	thin := dop_box_mesh({0, 0, 0}, {0.8, 20, 15}, alloc)
	defer mesh.mesh_destroy(&thin)
	bt := mesh.bvh_build(&thin, alloc)
	defer mesh.bvh_destroy(&bt)

	rt := check(&thin, &bt, .Printing, cfg, alloc)
	defer report_destroy(&rt)
	testing.expectf(t, rt.thin_wall_hits > 0, "0.8 mm rib must trip the 1.2 mm wall limit (hits=%d)", rt.thin_wall_hits)
	testing.expectf(t, rt.thickness_min_mm < 1.2,
		"0.8 mm rib min thickness got %.4f, want < 1.2 mm", rt.thickness_min_mm)

	// Same footprint, 4.0 mm wall: clearly above the 1.2 mm threshold.
	chunky := dop_box_mesh({0, 0, 0}, {4.0, 20, 15}, alloc)
	defer mesh.mesh_destroy(&chunky)
	bc := mesh.bvh_build(&chunky, alloc)
	defer mesh.bvh_destroy(&bc)

	rc := check(&chunky, &bc, .Printing, cfg, alloc)
	defer report_destroy(&rc)
	testing.expect_value(t, rc.thin_wall_hits, 0)
	testing.expectf(t, math.abs(f64(rc.thickness_min_mm) - 4.0) <= 0.05,
		"4.0 mm wall min thickness got %.4f, want 4.0 mm", rc.thickness_min_mm)
}

@(test)
test_dop_thin_wall_rib_detection :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dop_run_thin_rib(t, mem.tracking_allocator(&tr))
	dop_expect_clean(t, &tr, "thin_wall_rib_detection")
}

@(private = "file")
dop_run_cantilever :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Pedestal 10 x 10 footprint, 0..10 mm. Slab 40 x 20 x 4 mm floats at Z = 10 above it, split
	// into four cantilever arms whose undersides never cross the pedestal footprint.
	// Analytical downward area = 40*20 - 10*10 = 700 mm^2.
	want_area := 40.0 * 20.0 - 10.0 * 10.0
	tris := make([dynamic][3][3]f32, 0, 5 * 12, alloc)
	defer delete(tris)
	dop_append_box(&tris, {-5, -5, 0}, {5, 5, 10})
	dop_append_box(&tris, {-20, -10, 10}, {-5, 10, 14})
	dop_append_box(&tris, {5, -10, 10}, {20, 10, 14})
	dop_append_box(&tris, {-5, -10, 10}, {5, -5, 14})
	dop_append_box(&tris, {-5, 5, 10}, {5, 10, 14})

	m := mesh.mesh_from_triangles(tris[:], alloc, false)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	rp := check(&m, &b, .Printing, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rp)
	testing.expectf(t, rp.overhang_tris > 0, "cantilever slab must report overhang triangles (got %d)", rp.overhang_tris)
	testing.expectf(t, dop_finite(rp.overhang_area_mm2), "overhang area must be finite")
	rel := math.abs(rp.overhang_area_mm2 - want_area) / want_area
	testing.expectf(t, rel <= 0.02,
		"cantilever overhang area got %.3f mm^2, want %.3f mm^2 (rel=%.4f)", rp.overhang_area_mm2, want_area, rel)
}

@(test)
test_dop_overhang_slab_and_bridge :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dop_run_cantilever(t, mem.tracking_allocator(&tr))
	dop_expect_clean(t, &tr, "overhang_slab_and_bridge")
}

@(private = "file")
dop_run_draft :: proc(t: ^testing.T, alloc: mem.Allocator) {
	cfg := DEFAULT_CONFIG
	cfg.min_draft_deg = 1.0

	// Extruded (vertical-wall) box: eight side triangles sit exactly at zero draft.
	box := dop_box_mesh({0, 0, 0}, {20, 20, 10}, alloc)
	defer mesh.mesh_destroy(&box)
	bb := mesh.bvh_build(&box, alloc)
	defer mesh.bvh_destroy(&bb)
	rv := check(&box, &bb, .Molding, cfg, alloc)
	defer report_destroy(&rv)
	testing.expectf(t, rv.zero_draft_tris > 0, "vertical box must report zero-draft triangles (got %d)", rv.zero_draft_tris)

	// 1 deg draft frustum: no face is exactly vertical any more (still below the 15 deg case).
	h := f32(10.0)
	hb := f32(10.0)
	f1 := dop_frustum_mesh(hb, hb - h * f32(math.tan(f64(1.0 * math.PI / 180.0))), h, alloc)
	defer mesh.mesh_destroy(&f1)
	b1 := mesh.bvh_build(&f1, alloc)
	defer mesh.bvh_destroy(&b1)
	r1 := check(&f1, &b1, .Molding, cfg, alloc)
	defer report_destroy(&r1)
	testing.expect_value(t, r1.zero_draft_tris, 0)

	// 15 deg draft frustum: generously drafted, no zero-draft and no low-draft faces.
	f15 := dop_frustum_mesh(hb, hb - h * f32(math.tan(f64(15.0 * math.PI / 180.0))), h, alloc)
	defer mesh.mesh_destroy(&f15)
	b15 := mesh.bvh_build(&f15, alloc)
	defer mesh.bvh_destroy(&b15)
	r15 := check(&f15, &b15, .Molding, cfg, alloc)
	defer report_destroy(&r15)
	testing.expect_value(t, r15.zero_draft_tris, 0)
	testing.expectf(t, r15.low_draft_tris == 0,
		"15 deg drafted walls must clear the 1 deg draft limit (got %d low-draft tris)", r15.low_draft_tris)
	testing.expectf(t, r15.zero_draft_tris + r15.low_draft_tris < rv.zero_draft_tris + rv.low_draft_tris,
		"drafted frustum must flag fewer draft violations than the vertical box")
}

@(test)
test_dop_draft_angle_wall :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dop_run_draft(t, mem.tracking_allocator(&tr))
	dop_expect_clean(t, &tr, "draft_angle_wall")
}

@(private = "file")
dop_bracket_mesh :: proc(alloc: mem.Allocator, subdiv: int) -> mesh.Tri_Mesh {
	// Base plate + 0.8 mm vertical rib + floating cantilever arm, all subdivided so the mesh
	// comfortably exceeds the PARALLEL_MIN_TRIS / PARALLEL_MIN_SAMPLES gates.
	tris := make([dynamic][3][3]f32, 0, 3 * 12 * subdiv * subdiv, alloc)
	defer delete(tris)
	dop_append_grid_box(&tris, {-20, -10, 0}, {20, 10, 4}, subdiv)
	dop_append_grid_box(&tris, {-20, -10, 4}, {-19.2, 10, 19}, subdiv)
	dop_append_grid_box(&tris, {5, -10, 10}, {20, 10, 14}, subdiv)
	return mesh.mesh_from_triangles(tris[:], alloc, false)
}

@(private = "file")
dop_run_1t_vs_4t :: proc(t: ^testing.T, alloc: mem.Allocator) {
	m := dop_bracket_mesh(alloc, 8)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)
	testing.expectf(t, m.tri_count > 2000, "bracket mesh must exceed 2000 triangles, got %d", m.tri_count)

	a1 := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&a1)
	a4 := check_all(&m, &b, DEFAULT_CONFIG, 4, alloc)
	defer all_reports_destroy(&a4)

	testing.expect_value(t, a4.printing.tri_count, a1.printing.tri_count)
	testing.expect_value(t, a4.printing.overhang_tris, a1.printing.overhang_tris)
	testing.expect_value(t, a4.molding.undercut_tris, a1.molding.undercut_tris)
	testing.expect_value(t, a4.cnc.undercut_tris, a1.cnc.undercut_tris)
	testing.expect_value(t, a4.printing.thin_wall_hits, a1.printing.thin_wall_hits)
	testing.expectf(t, math.abs(f64(a4.printing.thickness_min_mm) - f64(a1.printing.thickness_min_mm)) <= 1e-4,
		"thickness_min drift: 1T=%.6f 4T=%.6f", a1.printing.thickness_min_mm, a4.printing.thickness_min_mm)
	testing.expectf(t, math.abs(f64(a4.printing.overhang_area_mm2) - f64(a1.printing.overhang_area_mm2)) <= 1e-6,
		"overhang_area drift: 1T=%.6f 4T=%.6f", a1.printing.overhang_area_mm2, a4.printing.overhang_area_mm2)
}

@(test)
test_dop_1t_vs_4t_determinism_on_multi_feature :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dop_run_1t_vs_4t(t, mem.tracking_allocator(&tr))
	dop_expect_clean(t, &tr, "1t_vs_4t_determinism")
}
