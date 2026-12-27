package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Thread-count determinism tests for dfm.check_all: subdivided multi-feature
//       bracket (1T/2T/4T), subdivided hollow enclosure (1T/4T), and zero/negative
//       num_threads clamping, all under mem.Tracking_Allocator with zero leaks.
// Wiring: Local dpd_ grid mesh builders -> mesh.bvh_build -> check_all -> pairwise
//         report parity checks. Every helper owns its defers so each @(test) only
//         asserts the tracking allocator after all owned objects are released.

DPD_THICKNESS_EPS :: f64(1e-4)

@(private = "file")
dpd_check_leaks :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator) {
	for ptr, info in tr.allocation_map {
		testing.expectf(t, false, "dpd: leaked %d bytes at %v (allocated at %s:%d)",
			info.size, ptr, info.location.file_path, info.location.line)
	}
	testing.expectf(t, len(tr.allocation_map) == 0, "dpd: leaked %d allocations", len(tr.allocation_map))
	for e in tr.bad_free_array {
		testing.expectf(t, false, "dpd: bad free at %s:%d (memory %v)",
			e.location.file_path, e.location.line, e.memory)
	}
	testing.expectf(t, len(tr.bad_free_array) == 0, "dpd: saw %d bad frees", len(tr.bad_free_array))
}

@(private = "file")
dpd_push_tri :: proc(tris: ^[dynamic][3][3]f32, a, b, c: [3]f32, flip: bool) {
	if flip {
		append(tris, [3][3]f32{a, c, b})
	} else {
		append(tris, [3][3]f32{a, b, c})
	}
}

// Appends an axis-aligned closed box whose six faces are subdivided into nx-by-ny-by-nz grids.
// Winding is outward when flip is false; flip reverses it for inner cavity shells.
@(private = "file")
dpd_append_box_grid :: proc(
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
			dpd_push_tri(tris, a0, d0, c0, flip)
			dpd_push_tri(tris, a0, c0, b0, flip)
			a1 := [3]f32{x0, y0, hi[2]}
			b1 := [3]f32{x1, y0, hi[2]}
			c1 := [3]f32{x1, y1, hi[2]}
			d1 := [3]f32{x0, y1, hi[2]}
			dpd_push_tri(tris, a1, b1, c1, flip)
			dpd_push_tri(tris, a1, c1, d1, flip)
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
			dpd_push_tri(tris, a, b, c, flip)
			dpd_push_tri(tris, a, c, d, flip)
			e := [3]f32{x0, hi[1], z0}
			f := [3]f32{x1, hi[1], z0}
			g := [3]f32{x1, hi[1], z1}
			h := [3]f32{x0, hi[1], z1}
			dpd_push_tri(tris, e, h, g, flip)
			dpd_push_tri(tris, e, g, f, flip)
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
			dpd_push_tri(tris, a, d, c, flip)
			dpd_push_tri(tris, a, c, b, flip)
			e := [3]f32{hi[0], y0, z0}
			f := [3]f32{hi[0], y1, z0}
			g := [3]f32{hi[0], y1, z1}
			h := [3]f32{hi[0], y0, z1}
			dpd_push_tri(tris, e, f, g, flip)
			dpd_push_tri(tris, e, g, h, flip)
		}
	}
}

// Subdivided bracket: base plate (1856 tris) + 0.6 mm thin rib (744 tris) +
// cantilever arm (656 tris), 3256 triangles total.
@(private = "file")
dpd_make_bracket :: proc(alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 4096, alloc)
	defer delete(tris)
	dpd_append_box_grid(&tris, [3]f32{0, 0, 0}, [3]f32{60, 40, 4}, 24, 16, 2, false)
	dpd_append_box_grid(&tris, [3]f32{10, 16, 4}, [3]f32{50, 16.6, 28}, 16, 1, 10, false)
	dpd_append_box_grid(&tris, [3]f32{42, 8, 20}, [3]f32{80, 24, 25}, 14, 10, 1, false)
	return mesh.mesh_from_triangles(tris[:], alloc, false)
}

// Subdivided hollow enclosure: outward outer shell (2032 tris) plus reversed inner
// cavity shell (1008 tris) leaving 4 mm walls, 3040 triangles total.
@(private = "file")
dpd_make_hollow_enclosure :: proc(alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 4096, alloc)
	defer delete(tris)
	dpd_append_box_grid(&tris, [3]f32{0, 0, 0}, [3]f32{60, 45, 30}, 18, 14, 8, false)
	dpd_append_box_grid(&tris, [3]f32{4, 4, 4}, [3]f32{56, 41, 26}, 12, 10, 6, true)
	return mesh.mesh_from_triangles(tris[:], alloc, false)
}

@(private = "file")
dpd_check_report_parity :: proc(t: ^testing.T, label: string, process: Process, got: Report, want: Report) {
	testing.expectf(t, got.process == want.process, "%s %v: process mismatch", label, process)
	testing.expectf(t, got.tri_count == want.tri_count, "%s %v: tri_count got %d want %d", label, process, got.tri_count, want.tri_count)
	testing.expectf(t, got.overhang_tris == want.overhang_tris, "%s %v: overhang_tris got %d want %d", label, process, got.overhang_tris, want.overhang_tris)
	testing.expectf(t, got.low_draft_tris == want.low_draft_tris, "%s %v: low_draft_tris got %d want %d", label, process, got.low_draft_tris, want.low_draft_tris)
	testing.expectf(t, got.zero_draft_tris == want.zero_draft_tris, "%s %v: zero_draft_tris got %d want %d", label, process, got.zero_draft_tris, want.zero_draft_tris)
	testing.expectf(t, got.undercut_tris == want.undercut_tris, "%s %v: undercut_tris got %d want %d", label, process, got.undercut_tris, want.undercut_tris)
	testing.expectf(t, got.thin_wall_hits == want.thin_wall_hits, "%s %v: thin_wall_hits got %d want %d", label, process, got.thin_wall_hits, want.thin_wall_hits)
	testing.expectf(t, got.thickness_samples == want.thickness_samples, "%s %v: thickness_samples got %d want %d", label, process, got.thickness_samples, want.thickness_samples)
	testing.expectf(t, len(got.findings) == len(want.findings), "%s %v: findings got %d want %d", label, process, len(got.findings), len(want.findings))
	min_diff := math.abs(f64(got.thickness_min_mm) - f64(want.thickness_min_mm))
	testing.expectf(t, min_diff <= DPD_THICKNESS_EPS, "%s %v: thickness_min_mm got %.9f want %.9f diff %.9g",
		label, process, got.thickness_min_mm, want.thickness_min_mm, min_diff)
	med_diff := math.abs(f64(got.thickness_med_mm) - f64(want.thickness_med_mm))
	testing.expectf(t, med_diff <= DPD_THICKNESS_EPS, "%s %v: thickness_med_mm got %.9f want %.9f diff %.9g",
		label, process, got.thickness_med_mm, want.thickness_med_mm, med_diff)
	p95_diff := math.abs(f64(got.thickness_p95_mm) - f64(want.thickness_p95_mm))
	testing.expectf(t, p95_diff <= DPD_THICKNESS_EPS, "%s %v: thickness_p95_mm got %.9f want %.9f diff %.9g",
		label, process, got.thickness_p95_mm, want.thickness_p95_mm, p95_diff)
	max_diff := math.abs(f64(got.thickness_max_mm) - f64(want.thickness_max_mm))
	testing.expectf(t, max_diff <= DPD_THICKNESS_EPS, "%s %v: thickness_max_mm got %.9f want %.9f diff %.9g",
		label, process, got.thickness_max_mm, want.thickness_max_mm, max_diff)
	area_diff := math.abs(got.overhang_area_mm2 - want.overhang_area_mm2)
	testing.expectf(t, area_diff <= DPD_THICKNESS_EPS, "%s %v: overhang_area_mm2 got %.9f want %.9f diff %.9g",
		label, process, got.overhang_area_mm2, want.overhang_area_mm2, area_diff)
}

@(private = "file")
dpd_check_bundle_parity :: proc(t: ^testing.T, label: string, got: ^All_Reports, want: ^All_Reports) {
	for i in 0 ..< MAX_PROCESS_WORKERS {
		g := report_slot(got, i)
		w := report_slot(want, i)
		dpd_check_report_parity(t, label, w.process, g^, w^)
	}
}

@(test)
test_dpd_1t_vs_4t_multi_process_exact :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dpd_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m := dpd_make_bracket(alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)
	testing.expectf(t, m.tri_count > 2500, "bracket must exceed 2500 tris, got %d", m.tri_count)

	a1 := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&a1)
	a2 := check_all(&m, &b, DEFAULT_CONFIG, 2, alloc)
	defer all_reports_destroy(&a2)
	a4 := check_all(&m, &b, DEFAULT_CONFIG, 4, alloc)
	defer all_reports_destroy(&a4)

	dpd_check_bundle_parity(t, "bracket 2T vs 1T", &a2, &a1)
	dpd_check_bundle_parity(t, "bracket 4T vs 1T", &a4, &a1)
	dpd_check_bundle_parity(t, "bracket 4T vs 2T", &a4, &a2)
}

@(test)
test_dpd_1t_vs_4t_hollow_box_exact :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dpd_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m := dpd_make_hollow_enclosure(alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)
	testing.expectf(t, m.tri_count > 2000, "hollow enclosure must exceed 2000 tris, got %d", m.tri_count)

	a1 := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&a1)
	a4 := check_all(&m, &b, DEFAULT_CONFIG, 4, alloc)
	defer all_reports_destroy(&a4)

	dpd_check_bundle_parity(t, "hollow 4T vs 1T", &a4, &a1)
}

@(test)
test_dpd_zero_thread_count_safe :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dpd_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m := dpd_make_bracket(alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)
	testing.expectf(t, m.tri_count >= PARALLEL_MIN_TRIS,
		"bracket must reach parallel threshold %d, got %d", PARALLEL_MIN_TRIS, m.tri_count)

	a1 := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&a1)
	a0 := check_all(&m, &b, DEFAULT_CONFIG, 0, alloc)
	defer all_reports_destroy(&a0)
	an := check_all(&m, &b, DEFAULT_CONFIG, -1, alloc)
	defer all_reports_destroy(&an)

	dpd_check_bundle_parity(t, "bracket 0T vs 1T", &a0, &a1)
	dpd_check_bundle_parity(t, "bracket -1T vs 1T", &an, &a1)
	dpd_check_bundle_parity(t, "bracket -1T vs 0T", &an, &a0)
}
