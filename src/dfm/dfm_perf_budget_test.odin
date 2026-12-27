package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "core:time"
import "hwcad:mesh"

// Role: Performance-budget and repeatability tests for dfm.check_all: a subdivided
//       multi-feature bracket under a 1000 ms 4T budget, exact 1T parity, and
//       bit-identical repeated single-thread runs under mem.Tracking_Allocator.
// Wiring: Local dpb_ grid mesh builders -> mesh.bvh_build -> check_all -> exact
//         report comparisons. Every helper owns its defers so each @(test) only
//         asserts the tracking allocator after all owned objects are released.

DPB_PERF_BUDGET_MS :: f64(1000.0)

@(private = "file")
dpb_check_leaks :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator) {
	for ptr, info in tr.allocation_map {
		testing.expectf(t, false, "dpb: leaked %d bytes at %v (allocated at %s:%d)",
			info.size, ptr, info.location.file_path, info.location.line)
	}
	testing.expectf(t, len(tr.allocation_map) == 0, "dpb: leaked %d allocations", len(tr.allocation_map))
	for e in tr.bad_free_array {
		testing.expectf(t, false, "dpb: bad free at %s:%d (memory %v)",
			e.location.file_path, e.location.line, e.memory)
	}
	testing.expectf(t, len(tr.bad_free_array) == 0, "dpb: saw %d bad frees", len(tr.bad_free_array))
}

@(private = "file")
dpb_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

@(private = "file")
dpb_push_tri :: proc(tris: ^[dynamic][3][3]f32, a, b, c: [3]f32, flip: bool) {
	if flip {
		append(tris, [3][3]f32{a, c, b})
	} else {
		append(tris, [3][3]f32{a, b, c})
	}
}

// Appends an axis-aligned closed box whose six faces are subdivided into nx-by-ny-by-nz grids.
// Winding is outward when flip is false; flip reverses it for inner cavity shells.
@(private = "file")
dpb_append_box_grid :: proc(
	tris: ^[dynamic][3][3]f32,
	lo: [3]f32,
	hi: [3]f32,
	nx: int,
	ny: int,
	nz: int,
	flip: bool,
) {
	if nx < 1 || ny < 1 || nz < 1 {
		return
	}
	// -Z / +Z faces: grid over X and Y.
	for j in 0 ..< ny {
		y0 := lo[1] + (hi[1] - lo[1]) * f32(j) / f32(ny)
		y1 := lo[1] + (hi[1] - lo[1]) * f32(j + 1) / f32(ny)
		for i in 0 ..< nx {
			x0 := lo[0] + (hi[0] - lo[0]) * f32(i) / f32(nx)
			x1 := lo[0] + (hi[0] - lo[0]) * f32(i + 1) / f32(nx)
			a0 := [3]f32{x0, y0, lo[2]}
			b0 := [3]f32{x1, y0, lo[2]}
			c0 := [3]f32{x1, y1, lo[2]}
			d0 := [3]f32{x0, y1, lo[2]}
			dpb_push_tri(tris, a0, d0, c0, flip)
			dpb_push_tri(tris, a0, c0, b0, flip)
			a1 := [3]f32{x0, y0, hi[2]}
			b1 := [3]f32{x1, y0, hi[2]}
			c1 := [3]f32{x1, y1, hi[2]}
			d1 := [3]f32{x0, y1, hi[2]}
			dpb_push_tri(tris, a1, b1, c1, flip)
			dpb_push_tri(tris, a1, c1, d1, flip)
		}
	}
	// -Y / +Y faces: grid over X and Z.
	for k in 0 ..< nz {
		z0 := lo[2] + (hi[2] - lo[2]) * f32(k) / f32(nz)
		z1 := lo[2] + (hi[2] - lo[2]) * f32(k + 1) / f32(nz)
		for i in 0 ..< nx {
			x0 := lo[0] + (hi[0] - lo[0]) * f32(i) / f32(nx)
			x1 := lo[0] + (hi[0] - lo[0]) * f32(i + 1) / f32(nx)
			a := [3]f32{x0, lo[1], z0}
			b := [3]f32{x1, lo[1], z0}
			c := [3]f32{x1, lo[1], z1}
			d := [3]f32{x0, lo[1], z1}
			dpb_push_tri(tris, a, b, c, flip)
			dpb_push_tri(tris, a, c, d, flip)
			e := [3]f32{x0, hi[1], z0}
			f := [3]f32{x1, hi[1], z0}
			g := [3]f32{x1, hi[1], z1}
			h := [3]f32{x0, hi[1], z1}
			dpb_push_tri(tris, e, h, g, flip)
			dpb_push_tri(tris, e, g, f, flip)
		}
	}
	// -X / +X faces: grid over Y and Z.
	for k in 0 ..< nz {
		z0 := lo[2] + (hi[2] - lo[2]) * f32(k) / f32(nz)
		z1 := lo[2] + (hi[2] - lo[2]) * f32(k + 1) / f32(nz)
		for j in 0 ..< ny {
			y0 := lo[1] + (hi[1] - lo[1]) * f32(j) / f32(ny)
			y1 := lo[1] + (hi[1] - lo[1]) * f32(j + 1) / f32(ny)
			a := [3]f32{lo[0], y0, z0}
			b := [3]f32{lo[0], y1, z0}
			c := [3]f32{lo[0], y1, z1}
			d := [3]f32{lo[0], y0, z1}
			dpb_push_tri(tris, a, d, c, flip)
			dpb_push_tri(tris, a, c, b, flip)
			e := [3]f32{hi[0], y0, z0}
			f := [3]f32{hi[0], y1, z0}
			g := [3]f32{hi[0], y1, z1}
			h := [3]f32{hi[0], y0, z1}
			dpb_push_tri(tris, e, f, g, flip)
			dpb_push_tri(tris, e, g, h, flip)
		}
	}
}

// Subdivided bracket: base plate (1856 tris) + 0.6 mm thin rib (744 tris) +
// cantilever arm (656 tris), 3256 triangles total.
@(private = "file")
dpb_make_bracket :: proc(alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 4096, alloc)
	defer delete(tris)
	dpb_append_box_grid(&tris, [3]f32{0, 0, 0}, [3]f32{60, 40, 4}, 24, 16, 2, false)
	dpb_append_box_grid(&tris, [3]f32{10, 16, 4}, [3]f32{50, 16.6, 28}, 16, 1, 10, false)
	dpb_append_box_grid(&tris, [3]f32{42, 8, 20}, [3]f32{80, 24, 25}, 14, 10, 1, false)
	return mesh.mesh_from_triangles(tris[:], alloc, false)
}

@(private = "file")
dpb_check_report_finite :: proc(t: ^testing.T, label: string, r: Report) {
	testing.expectf(t, dpb_finite(r.volume_mm3), "%s %v: volume_mm3 is not finite (%.17g)",
		label, r.process, r.volume_mm3)
	testing.expectf(t, dpb_finite(r.overhang_area_mm2), "%s %v: overhang_area_mm2 is not finite (%.17g)",
		label, r.process, r.overhang_area_mm2)
	testing.expectf(t, dpb_finite(f64(r.thickness_min_mm)), "%s %v: thickness_min_mm is not finite (%.9g)",
		label, r.process, r.thickness_min_mm)
	testing.expectf(t, dpb_finite(f64(r.thickness_med_mm)), "%s %v: thickness_med_mm is not finite (%.9g)",
		label, r.process, r.thickness_med_mm)
	testing.expectf(t, dpb_finite(f64(r.thickness_p95_mm)), "%s %v: thickness_p95_mm is not finite (%.9g)",
		label, r.process, r.thickness_p95_mm)
	testing.expectf(t, dpb_finite(f64(r.thickness_max_mm)), "%s %v: thickness_max_mm is not finite (%.9g)",
		label, r.process, r.thickness_max_mm)
	testing.expectf(t, r.tri_count >= 0, "%s %v: negative tri_count %d", label, r.process, r.tri_count)
	testing.expectf(t, r.overhang_tris >= 0, "%s %v: negative overhang_tris %d", label, r.process, r.overhang_tris)
	testing.expectf(t, r.low_draft_tris >= 0, "%s %v: negative low_draft_tris %d", label, r.process, r.low_draft_tris)
	testing.expectf(t, r.zero_draft_tris >= 0, "%s %v: negative zero_draft_tris %d", label, r.process, r.zero_draft_tris)
	testing.expectf(t, r.undercut_tris >= 0, "%s %v: negative undercut_tris %d", label, r.process, r.undercut_tris)
	testing.expectf(t, r.thin_wall_hits >= 0, "%s %v: negative thin_wall_hits %d", label, r.process, r.thin_wall_hits)
	testing.expectf(t, r.thickness_samples >= 0, "%s %v: negative thickness_samples %d",
		label, r.process, r.thickness_samples)
}

@(private = "file")
dpb_check_counters_exact :: proc(t: ^testing.T, label: string, got: Report, want: Report) {
	testing.expectf(t, got.tri_count == want.tri_count, "%s %v: tri_count got %d want %d",
		label, got.process, got.tri_count, want.tri_count)
	testing.expectf(t, got.overhang_tris == want.overhang_tris, "%s %v: overhang_tris got %d want %d",
		label, got.process, got.overhang_tris, want.overhang_tris)
	testing.expectf(t, got.low_draft_tris == want.low_draft_tris, "%s %v: low_draft_tris got %d want %d",
		label, got.process, got.low_draft_tris, want.low_draft_tris)
	testing.expectf(t, got.zero_draft_tris == want.zero_draft_tris, "%s %v: zero_draft_tris got %d want %d",
		label, got.process, got.zero_draft_tris, want.zero_draft_tris)
	testing.expectf(t, got.undercut_tris == want.undercut_tris, "%s %v: undercut_tris got %d want %d",
		label, got.process, got.undercut_tris, want.undercut_tris)
	testing.expectf(t, got.thin_wall_hits == want.thin_wall_hits, "%s %v: thin_wall_hits got %d want %d",
		label, got.process, got.thin_wall_hits, want.thin_wall_hits)
	testing.expectf(t, got.thickness_samples == want.thickness_samples,
		"%s %v: thickness_samples got %d want %d",
		label, got.process, got.thickness_samples, want.thickness_samples)
}

@(private = "file")
dpb_check_report_exact :: proc(t: ^testing.T, label: string, got: Report, want: Report) {
	dpb_check_counters_exact(t, label, got, want)
	testing.expectf(t, got.process == want.process, "%s: process got %v want %v",
		label, got.process, want.process)
	testing.expectf(t, got.ok == want.ok, "%s %v: ok got %v want %v",
		label, got.process, got.ok, want.ok)
	testing.expectf(t, got.watertight == want.watertight, "%s %v: watertight got %v want %v",
		label, got.process, got.watertight, want.watertight)
	testing.expectf(t, got.volume_mm3 == want.volume_mm3, "%s %v: volume_mm3 got %.17g want %.17g",
		label, got.process, got.volume_mm3, want.volume_mm3)
	testing.expectf(t, got.overhang_area_mm2 == want.overhang_area_mm2,
		"%s %v: overhang_area_mm2 got %.17g want %.17g",
		label, got.process, got.overhang_area_mm2, want.overhang_area_mm2)
	testing.expectf(t, got.thickness_min_mm == want.thickness_min_mm,
		"%s %v: thickness_min_mm got %.9g want %.9g",
		label, got.process, got.thickness_min_mm, want.thickness_min_mm)
	testing.expectf(t, got.thickness_med_mm == want.thickness_med_mm,
		"%s %v: thickness_med_mm got %.9g want %.9g",
		label, got.process, got.thickness_med_mm, want.thickness_med_mm)
	testing.expectf(t, got.thickness_p95_mm == want.thickness_p95_mm,
		"%s %v: thickness_p95_mm got %.9g want %.9g",
		label, got.process, got.thickness_p95_mm, want.thickness_p95_mm)
	testing.expectf(t, got.thickness_max_mm == want.thickness_max_mm,
		"%s %v: thickness_max_mm got %.9g want %.9g",
		label, got.process, got.thickness_max_mm, want.thickness_max_mm)
	testing.expectf(t, len(got.findings) == len(want.findings),
		"%s %v: findings got %d want %d",
		label, got.process, len(got.findings), len(want.findings))
	n_findings := min(len(got.findings), len(want.findings))
	for i in 0 ..< n_findings {
		gf := got.findings[i]
		wf := want.findings[i]
		testing.expectf(t, gf.severity == wf.severity,
			"%s %v finding %d: severity got %v want %v",
			label, got.process, i, gf.severity, wf.severity)
		testing.expectf(t, gf.code == wf.code,
			"%s %v finding %d: code got %q want %q",
			label, got.process, i, gf.code, wf.code)
		testing.expectf(t, gf.measured == wf.measured,
			"%s %v finding %d: measured got %.17g want %.17g",
			label, got.process, i, gf.measured, wf.measured)
		testing.expectf(t, gf.limit == wf.limit,
			"%s %v finding %d: limit got %.17g want %.17g",
			label, got.process, i, gf.limit, wf.limit)
		testing.expectf(t, gf.message == wf.message,
			"%s %v finding %d: message got %q want %q",
			label, got.process, i, gf.message, wf.message)
	}
}

@(private = "file")
dpb_check_bundle_exact :: proc(t: ^testing.T, label: string, got: ^All_Reports, want: ^All_Reports) {
	for i in 0 ..< MAX_PROCESS_WORKERS {
		dpb_check_report_exact(t, label, report_slot(got, i)^, report_slot(want, i)^)
	}
}

@(private = "file")
dpb_check_bundle_finite :: proc(t: ^testing.T, label: string, ar: ^All_Reports) {
	for i in 0 ..< MAX_PROCESS_WORKERS {
		dpb_check_report_finite(t, label, report_slot(ar, i)^)
	}
}

@(test)
test_dpb_4k_tri_bracket_4t_under_budget :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dpb_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m := dpb_make_bracket(alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)
	testing.expectf(t, m.tri_count >= 3000 && m.tri_count <= 4000,
		"bracket must have 3000-4000 tris, got %d", m.tri_count)

	start_4t := time.now()
	a4 := check_all(&m, &b, DEFAULT_CONFIG, 4, alloc)
	elapsed_4t_ms := time.duration_milliseconds(time.since(start_4t))
	defer all_reports_destroy(&a4)
	testing.expectf(t, elapsed_4t_ms < DPB_PERF_BUDGET_MS,
		"4T check_all took %.3f ms, exceeds %.0f ms budget", elapsed_4t_ms, DPB_PERF_BUDGET_MS)

	a1 := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&a1)

	dpb_check_bundle_finite(t, "4T bracket", &a4)
	dpb_check_bundle_finite(t, "1T bracket", &a1)
	dpb_check_bundle_exact(t, "bracket 4T vs 1T", &a4, &a1)
}

@(test)
test_dpb_single_thread_repeatability :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dpb_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m := dpb_make_bracket(alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	first := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&first)
	second := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&second)

	dpb_check_bundle_finite(t, "repeat 1T", &first)
	dpb_check_bundle_finite(t, "repeat 1T", &second)
	dpb_check_bundle_exact(t, "single-thread repeat", &second, &first)
}
