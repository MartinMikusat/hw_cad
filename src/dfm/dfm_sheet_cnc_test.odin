package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Unit tests for the DFM sheet/CNC/printing envelope checks — build-volume gating for
//       printing, CNC tall-feature aspect ratio, sheet uniform vs non-uniform thickness, and the
//       bounded `max_thickness_rays` sampling cap.
// Wiring: Local `dsc_` box/grid-box builders -> mesh.mesh_from_triangles -> mesh.bvh_build ->
//         check / sample_wall_thickness_stats under mem.Tracking_Allocator; every `@(test)` proc
//         owns the mesh, BVH, and report defers so only the tracker defer runs last.

@(private = "file")
dsc_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Reports leaks and bad frees; runs inside the test's first `defer` before the tracking allocator
// is destroyed so the counters are still valid.
@(private = "file")
dsc_check_leaks :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator) {
	for ptr, info in tr.allocation_map {
		testing.expectf(t, false, "leaked %d bytes at %v (allocated at %s:%d)",
			info.size, ptr, info.location.file_path, info.location.line)
	}
	testing.expectf(t, len(tr.allocation_map) == 0, "leaked %d allocations", len(tr.allocation_map))
	for e in tr.bad_free_array {
		testing.expectf(t, false, "bad free at %s:%d (memory %p)",
			e.location.file_path, e.location.line, e.memory)
	}
	testing.expectf(t, len(tr.bad_free_array) == 0, "saw %d bad frees", len(tr.bad_free_array))
}

@(private = "file")
dsc_expect_metrics_finite :: proc(t: ^testing.T, tag: string, r: ^Report) {
	testing.expectf(t, dsc_finite(r.volume_mm3) && r.volume_mm3 >= 0,
		"%s: volume_mm3 is not finite non-negative (%v)", tag, r.volume_mm3)
	testing.expectf(t, dsc_finite(f64(r.thickness_min_mm)) && r.thickness_min_mm >= 0,
		"%s: thickness_min_mm is not finite non-negative (%v)", tag, r.thickness_min_mm)
	testing.expectf(t, dsc_finite(f64(r.thickness_med_mm)) && r.thickness_med_mm >= 0,
		"%s: thickness_med_mm is not finite non-negative (%v)", tag, r.thickness_med_mm)
	testing.expectf(t, dsc_finite(f64(r.thickness_p95_mm)) && r.thickness_p95_mm >= 0,
		"%s: thickness_p95_mm is not finite non-negative (%v)", tag, r.thickness_p95_mm)
	testing.expectf(t, dsc_finite(f64(r.thickness_max_mm)) && r.thickness_max_mm >= 0,
		"%s: thickness_max_mm is not finite non-negative (%v)", tag, r.thickness_max_mm)
	testing.expectf(t, r.thickness_samples >= 0, "%s: thickness_samples is negative (%d)", tag, r.thickness_samples)
	for f in r.findings {
		testing.expectf(t, dsc_finite(f.measured) && dsc_finite(f.limit),
			"%s: finding %s carries non-finite measured/limit (%v/%v)", tag, f.code, f.measured, f.limit)
	}
}

@(private = "file")
dsc_expect_stats_finite :: proc(t: ^testing.T, tag: string, ts: ^Thickness_Stats) {
	testing.expectf(t, dsc_finite(f64(ts.min_mm)) && ts.min_mm >= 0,
		"%s: stats min_mm is not finite non-negative (%v)", tag, ts.min_mm)
	testing.expectf(t, dsc_finite(f64(ts.med_mm)) && ts.med_mm >= 0,
		"%s: stats med_mm is not finite non-negative (%v)", tag, ts.med_mm)
	testing.expectf(t, dsc_finite(f64(ts.p95_mm)) && ts.p95_mm >= 0,
		"%s: stats p95_mm is not finite non-negative (%v)", tag, ts.p95_mm)
	testing.expectf(t, dsc_finite(f64(ts.max_mm)) && ts.max_mm >= 0,
		"%s: stats max_mm is not finite non-negative (%v)", tag, ts.max_mm)
}

@(private = "file")
dsc_find :: proc(r: ^Report, code: string) -> (Finding, bool) {
	for f in r.findings {
		if f.code == code {
			return f, true
		}
	}
	return {}, false
}

@(private = "file")
dsc_count_samples_near :: proc(samples: []f32, target: f32, tol: f32) -> int {
	n := 0
	for s in samples {
		if math.abs(f64(s) - f64(target)) <= f64(tol) {
			n += 1
		}
	}
	return n
}

// Axis-aligned box with outward-facing winding for all twelve triangles.
@(private = "file")
dsc_append_box :: proc(tris: ^[dynamic][3][3]f32, lo, hi: [3]f32) {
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
dsc_soup_mesh :: proc(tris: ^[dynamic][3][3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

@(private = "file")
dsc_box_mesh :: proc(lo, hi: [3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(tris)
	dsc_append_box(&tris, lo, hi)
	return dsc_soup_mesh(&tris, alloc)
}

@(private = "file")
dsc_face_point :: #force_inline proc(o, u, v: [3]f32, s, t: f32) -> [3]f32 {
	return [3]f32{o[0] + u[0] * s + v[0] * t, o[1] + u[1] * s + v[1] * t, o[2] + u[2] * s + v[2] * t}
}

// One planar face as an `n` x `n` triangle grid; `u` x `v` points along the outward normal so the
// emitted winding is CCW seen from outside.
@(private = "file")
dsc_append_face_grid :: proc(tris: ^[dynamic][3][3]f32, o, u, v: [3]f32, n: int) {
	inv := 1.0 / f32(n)
	for i in 0 ..< n {
		s0 := f32(i) * inv
		s1 := f32(i + 1) * inv
		for j in 0 ..< n {
			t0 := f32(j) * inv
			t1 := f32(j + 1) * inv
			p00 := dsc_face_point(o, u, v, s0, t0)
			p10 := dsc_face_point(o, u, v, s1, t0)
			p11 := dsc_face_point(o, u, v, s1, t1)
			p01 := dsc_face_point(o, u, v, s0, t1)
			append(tris, [3][3]f32{p00, p10, p11})
			append(tris, [3][3]f32{p00, p11, p01})
		}
	}
}

// Subdivided box: six faces of `subdiv` x `subdiv` quads (12 * subdiv^2 triangles).
@(private = "file")
dsc_append_grid_box :: proc(tris: ^[dynamic][3][3]f32, lo, hi: [3]f32, subdiv: int) {
	n := clamp(subdiv, 1, 32)
	dx := hi[0] - lo[0]
	dy := hi[1] - lo[1]
	dz := hi[2] - lo[2]
	// -Z and +Z
	dsc_append_face_grid(tris, [3]f32{lo[0], lo[1], lo[2]}, [3]f32{0, dy, 0}, [3]f32{dx, 0, 0}, n)
	dsc_append_face_grid(tris, [3]f32{lo[0], lo[1], hi[2]}, [3]f32{dx, 0, 0}, [3]f32{0, dy, 0}, n)
	// -Y and +Y
	dsc_append_face_grid(tris, [3]f32{lo[0], lo[1], lo[2]}, [3]f32{dx, 0, 0}, [3]f32{0, 0, dz}, n)
	dsc_append_face_grid(tris, [3]f32{lo[0], hi[1], lo[2]}, [3]f32{0, 0, dz}, [3]f32{dx, 0, 0}, n)
	// -X and +X
	dsc_append_face_grid(tris, [3]f32{lo[0], lo[1], lo[2]}, [3]f32{0, 0, dz}, [3]f32{0, dy, 0}, n)
	dsc_append_face_grid(tris, [3]f32{hi[0], lo[1], lo[2]}, [3]f32{0, dy, 0}, [3]f32{0, 0, dz}, n)
}

@(private = "file")
dsc_grid_box_mesh :: proc(lo, hi: [3]f32, subdiv: int, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	n := clamp(subdiv, 1, 32)
	tris := make([dynamic][3][3]f32, 0, 12 * n * n, alloc)
	defer delete(tris)
	dsc_append_grid_box(&tris, lo, hi, n)
	return dsc_soup_mesh(&tris, alloc)
}

// 1. Printing build volume: a 200 mm cube sits inside the default 256 mm envelope and passes with
// no build-volume finding; a 300 x 100 x 100 mm part overflows X and must be rejected with the
// typed `printing.build_volume` error carrying the measured extent and the 256 mm limit.
@(test)
test_dsc_printing_build_volume_envelope :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dsc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	fits := dsc_box_mesh({0, 0, 0}, {200, 200, 200}, alloc)
	defer mesh.mesh_destroy(&fits)
	fits_bvh := mesh.bvh_build(&fits, alloc)
	defer mesh.bvh_destroy(&fits_bvh)
	rf := check(&fits, &fits_bvh, .Printing, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rf)
	dsc_expect_metrics_finite(t, "fits_200", &rf)
	_, fits_overflow := dsc_find(&rf, "printing.build_volume")
	testing.expectf(t, !fits_overflow, "200 mm cube must not trigger printing.build_volume")
	testing.expect(t, rf.ok, "200 mm cube must pass the printing check inside the 256 mm envelope")

	over := dsc_box_mesh({0, 0, 0}, {300, 100, 100}, alloc)
	defer mesh.mesh_destroy(&over)
	over_bvh := mesh.bvh_build(&over, alloc)
	defer mesh.bvh_destroy(&over_bvh)
	ro := check(&over, &over_bvh, .Printing, DEFAULT_CONFIG, alloc)
	defer report_destroy(&ro)
	dsc_expect_metrics_finite(t, "over_300", &ro)
	testing.expect(t, !ro.ok, "300 mm part must fail the printing check")
	f, found := dsc_find(&ro, "printing.build_volume")
	testing.expectf(t, found, "300 mm part must report printing.build_volume, got %d findings", len(ro.findings))
	if found {
		testing.expect_value(t, f.severity, Severity.Error)
		testing.expectf(t, math.abs(f.measured - 300.0) <= 0.1,
			"build-volume measured extent got %.3f, want 300 mm", f.measured)
		testing.expectf(t, math.abs(f.limit - 256.0) <= 0.1,
			"build-volume limit got %.3f, want 256 mm", f.limit)
		testing.expect(t, len(f.message) > 0, "build-volume finding must carry an actionable message")
	}
}

// 2. CNC tall-feature aspect ratio: the 40 x 40 x 10 squat block reads z / min_xy = 0.25 and stays
// clean, while the 5 x 5 x 40 column reads 8.0 > max_aspect_ratio 4.0 and warns; both reports must
// keep finite metrics.
@(test)
test_dsc_cnc_tall_feature_aspect_ratio :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dsc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	squat := dsc_box_mesh({0, 0, 0}, {40, 40, 10}, alloc)
	defer mesh.mesh_destroy(&squat)
	squat_bvh := mesh.bvh_build(&squat, alloc)
	defer mesh.bvh_destroy(&squat_bvh)
	rs := check(&squat, &squat_bvh, .CNC, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rs)
	dsc_expect_metrics_finite(t, "squat_40x40x10", &rs)
	_, squat_tall := dsc_find(&rs, "cnc.tall_feature")
	testing.expectf(t, !squat_tall, "0.25 aspect block must not trip cnc.tall_feature (findings=%d)", len(rs.findings))
	testing.expect(t, rs.ok, "squat CNC block must pass")

	tall := dsc_box_mesh({0, 0, 0}, {5, 5, 40}, alloc)
	defer mesh.mesh_destroy(&tall)
	tall_bvh := mesh.bvh_build(&tall, alloc)
	defer mesh.bvh_destroy(&tall_bvh)
	rt := check(&tall, &tall_bvh, .CNC, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rt)
	dsc_expect_metrics_finite(t, "tall_5x5x40", &rt)
	tf, tall_found := dsc_find(&rt, "cnc.tall_feature")
	testing.expectf(t, tall_found, "8.0 aspect column must report cnc.tall_feature (findings=%d)", len(rt.findings))
	if tall_found {
		testing.expect_value(t, tf.severity, Severity.Warning)
		testing.expectf(t, math.abs(tf.measured - 8.0) <= 0.05,
			"tall-feature aspect measured %.4f, want 8.0", tf.measured)
		testing.expectf(t, math.abs(tf.limit - f64(DEFAULT_CONFIG.max_aspect_ratio)) <= 1e-6,
			"tall-feature aspect limit %.4f, want %.4f", tf.limit, DEFAULT_CONFIG.max_aspect_ratio)
	}
	testing.expectf(t, len(rt.findings) == 1,
		"tall column should only report the aspect warning, got %d findings", len(rt.findings))
}

// 3. Sheet thickness: a uniform 40 x 30 x 2 mm plate has a single 2.0 mm gauge, while a stepped
// block (8 x 8 x 2 mm base plus a 4 x 8 x 8 mm upper half) carries both a 2.0 mm and an 8.0 mm
// gauge. Inward rays measure the chord along each face normal, so the sampler's min is the sheet
// gauge and its p95/max tail is the largest span present.
@(test)
test_dsc_sheet_uniform_vs_nonuniform_thickness :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dsc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	uniform_tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(uniform_tris)
	dsc_append_box(&uniform_tris, {0, 0, 0}, {40, 30, 2})
	uniform := dsc_soup_mesh(&uniform_tris, alloc)
	defer mesh.mesh_destroy(&uniform)
	uniform_bvh := mesh.bvh_build(&uniform, alloc)
	defer mesh.bvh_destroy(&uniform_bvh)
	ru := check(&uniform, &uniform_bvh, .Sheet, DEFAULT_CONFIG, alloc)
	defer report_destroy(&ru)
	dsc_expect_metrics_finite(t, "uniform_plate", &ru)
	testing.expectf(t, math.abs(f64(ru.thickness_min_mm) - 2.0) <= 0.05,
		"uniform 2.0 mm plate min thickness got %.4f, want 2.0 mm", ru.thickness_min_mm)
	testing.expectf(t, ru.thickness_p95_mm >= ru.thickness_min_mm,
		"uniform plate p95 %.4f must be at least its min %.4f", ru.thickness_p95_mm, ru.thickness_min_mm)
	// The plate's only chord longer than its 2.0 mm gauge is its 40 mm in-plane span, which sits in
	// the p95 tail; no 8 mm gauge samples exist.
	testing.expectf(t, math.abs(f64(ru.thickness_p95_mm) - 40.0) <= 0.1,
		"uniform plate p95 chord got %.4f, want 40.0 mm (largest span)", ru.thickness_p95_mm)
	u_ts := sample_wall_thickness_stats(&uniform, &uniform_bvh, DEFAULT_CONFIG.max_thickness_rays, context.temp_allocator)
	dsc_expect_stats_finite(t, "uniform_plate", &u_ts)
	testing.expectf(t, math.abs(f64(u_ts.min_mm - ru.thickness_min_mm)) <= 1e-5,
		"uniform stats min %.5f disagrees with report min %.5f", u_ts.min_mm, ru.thickness_min_mm)
	testing.expectf(t, math.abs(f64(u_ts.p95_mm - ru.thickness_p95_mm)) <= 1e-5,
		"uniform stats p95 %.5f disagrees with report p95 %.5f", u_ts.p95_mm, ru.thickness_p95_mm)
	testing.expect_value(t, dsc_count_samples_near(u_ts.samples, 2.0, 0.05), 4)
	testing.expect_value(t, dsc_count_samples_near(u_ts.samples, 8.0, 0.05), 0)

	stepped_tris := make([dynamic][3][3]f32, 0, 24, alloc)
	defer delete(stepped_tris)
	dsc_append_box(&stepped_tris, {0, 0, 0}, {8, 8, 2}) // 2.0 mm base gauge
	dsc_append_box(&stepped_tris, {0, 0, 2}, {4, 8, 10}) // 8.0 mm upper half
	stepped := dsc_soup_mesh(&stepped_tris, alloc)
	defer mesh.mesh_destroy(&stepped)
	stepped_bvh := mesh.bvh_build(&stepped, alloc)
	defer mesh.bvh_destroy(&stepped_bvh)
	rs := check(&stepped, &stepped_bvh, .Sheet, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rs)
	dsc_expect_metrics_finite(t, "stepped_block", &rs)
	testing.expectf(t, math.abs(f64(rs.thickness_min_mm) - 2.0) <= 0.05,
		"stepped block min thickness got %.4f, want 2.0 mm", rs.thickness_min_mm)
	testing.expectf(t, math.abs(f64(rs.thickness_p95_mm) - 8.0) <= 0.05,
		"stepped block p95 thickness got %.4f, want 8.0 mm", rs.thickness_p95_mm)
	testing.expectf(t, math.abs(f64(rs.thickness_max_mm) - 8.0) <= 0.05,
		"stepped block max thickness got %.4f, want 8.0 mm", rs.thickness_max_mm)
	s_ts := sample_wall_thickness_stats(&stepped, &stepped_bvh, DEFAULT_CONFIG.max_thickness_rays, context.temp_allocator)
	dsc_expect_stats_finite(t, "stepped_block", &s_ts)
	testing.expectf(t, math.abs(f64(s_ts.min_mm - rs.thickness_min_mm)) <= 1e-5,
		"stepped stats min %.5f disagrees with report min %.5f", s_ts.min_mm, rs.thickness_min_mm)
	testing.expectf(t, math.abs(f64(s_ts.p95_mm - rs.thickness_p95_mm)) <= 1e-5,
		"stepped stats p95 %.5f disagrees with report p95 %.5f", s_ts.p95_mm, rs.thickness_p95_mm)
	testing.expectf(t, dsc_count_samples_near(s_ts.samples, 2.0, 0.05) >= 2,
		"stepped block should sample the 2.0 mm gauge at least twice, got %d", dsc_count_samples_near(s_ts.samples, 2.0, 0.05))
	testing.expect_value(t, dsc_count_samples_near(s_ts.samples, 8.0, 0.05), 16)
	// The stepped block spans both nominal gauges (2.0 .. 8.0 mm) and therefore reads a far wider
	// spread than the single-gauge plate.
	testing.expectf(t, rs.thickness_max_mm > ru.thickness_min_mm * 3.0,
		"stepped block must expose the 8.0 mm gauge above the 2.0 mm plate gauge (max %.4f)", rs.thickness_max_mm)
}

// 4. max_thickness_rays cap: a 768-triangle subdivided box is checked with the cap disabled (0 =
// every triangle) and with max_thickness_rays = 64. Both passes must succeed with finite positive
// thickness metrics and the capped pass must stay within its 64-sample budget.
@(test)
test_dsc_max_thickness_rays_cap_bounded :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dsc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// 8 x 8 quads per face -> 12 * 64 = 768 triangles.
	m := dsc_grid_box_mesh({0, 0, 0}, {20, 20, 20}, 8, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, m.tri_count > 500, "subdivided box must exceed 500 triangles, got %d", m.tri_count)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	all_cfg := DEFAULT_CONFIG
	all_cfg.max_thickness_rays = 0
	r_all := check(&m, &b, .Printing, all_cfg, alloc)
	defer report_destroy(&r_all)
	dsc_expect_metrics_finite(t, "rays_all", &r_all)
	testing.expect(t, r_all.ok, "uncapped thickness sampling must succeed")
	testing.expectf(t, r_all.thickness_samples > 500,
		"uncapped pass must sample every triangle, got %d samples", r_all.thickness_samples)
	testing.expectf(t, r_all.thickness_min_mm > 0 && r_all.thickness_p95_mm > 0 && r_all.thickness_max_mm > 0,
		"uncapped pass must report positive thickness (min %.4f p95 %.4f max %.4f)",
		r_all.thickness_min_mm, r_all.thickness_p95_mm, r_all.thickness_max_mm)

	cap_cfg := DEFAULT_CONFIG
	cap_cfg.max_thickness_rays = 64
	r_cap := check(&m, &b, .Printing, cap_cfg, alloc)
	defer report_destroy(&r_cap)
	dsc_expect_metrics_finite(t, "rays_64", &r_cap)
	testing.expect(t, r_cap.ok, "capped thickness sampling must succeed")
	testing.expectf(t, r_cap.thickness_samples > 0 && r_cap.thickness_samples <= 64,
		"capped pass must stay within 64 samples, got %d", r_cap.thickness_samples)
	testing.expectf(t, r_cap.thickness_samples <= r_all.thickness_samples,
		"capped pass sampled %d triangles, more than the uncapped %d", r_cap.thickness_samples, r_all.thickness_samples)
	testing.expectf(t, r_cap.thickness_min_mm > 0 && r_cap.thickness_p95_mm > 0 && r_cap.thickness_max_mm > 0,
		"capped pass must report positive thickness (min %.4f p95 %.4f max %.4f)",
		r_cap.thickness_min_mm, r_cap.thickness_p95_mm, r_cap.thickness_max_mm)

	// Plan sanity: 0 selects every triangle; 64 strides 12 triangles at a time across 768.
	step_all, reserve_all := thickness_ray_plan(m.tri_count, 0)
	testing.expect_value(t, step_all, 1)
	testing.expect_value(t, reserve_all, m.tri_count)
	step_cap, reserve_cap := thickness_ray_plan(m.tri_count, 64)
	testing.expect_value(t, step_cap, 12)
	testing.expect_value(t, reserve_cap, 64)
}
