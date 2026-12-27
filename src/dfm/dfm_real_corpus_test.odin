package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Corpus-shaped DFM regression tests — degenerate inputs, a hollow thin-shell enclosure, an
//       inverted-T undercut, one L-bracket swept through all four processes, and wall-thickness
//       resolution on a ladder of nominal wall sizes.
// Wiring: Local `drc_` mesh builders -> mesh.bvh_build -> check / check_all under
//         mem.Tracking_Allocator; every `drc_` helper owns its own defers so the `@(test)` procs
//         only see a drained tracking allocator (0 leaks, 0 bad frees).

// Reports leaks and bad frees; called from the single `defer` of every test before the tracking
// allocator itself is destroyed, so the counters are still valid.
@(private = "file")
drc_check_leaks :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(tr.allocation_map) == 0, "leaked %d allocations", len(tr.allocation_map))
	testing.expectf(t, len(tr.bad_free_array) == 0, "saw %d bad frees", len(tr.bad_free_array))
	for e in tr.bad_free_array {
		testing.expectf(t, false, "bad free at %s:%d (memory %p)",
			e.location.file_path, e.location.line, e.memory)
	}
}

@(private = "file")
drc_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

@(private = "file")
drc_sane_mm :: proc(v: f32) -> bool {
	return drc_finite(f64(v)) && v >= 0
}

// Every metric a report exposes must be finite and non-negative: a NaN/Inf/negative reading is a
// silently corrupt measurement, never a real one.
@(private = "file")
drc_expect_report_sane :: proc(t: ^testing.T, tag: string, r: ^Report) {
	testing.expectf(t, drc_finite(r.volume_mm3), "%s: volume_mm3 is not finite (%v)", tag, r.volume_mm3)
	testing.expectf(t, r.volume_mm3 >= 0, "%s: volume_mm3 is negative (%v)", tag, r.volume_mm3)
	testing.expectf(t, drc_finite(r.overhang_area_mm2), "%s: overhang_area_mm2 is not finite (%v)", tag, r.overhang_area_mm2)
	testing.expectf(t, r.overhang_area_mm2 >= 0, "%s: overhang_area_mm2 is negative (%v)", tag, r.overhang_area_mm2)
	testing.expectf(t, drc_sane_mm(r.thickness_min_mm), "%s: thickness_min_mm is not a sane length (%v)", tag, r.thickness_min_mm)
	testing.expectf(t, drc_sane_mm(r.thickness_med_mm), "%s: thickness_med_mm is not a sane length (%v)", tag, r.thickness_med_mm)
	testing.expectf(t, drc_sane_mm(r.thickness_p95_mm), "%s: thickness_p95_mm is not a sane length (%v)", tag, r.thickness_p95_mm)
	testing.expectf(t, drc_sane_mm(r.thickness_max_mm), "%s: thickness_max_mm is not a sane length (%v)", tag, r.thickness_max_mm)
	testing.expectf(t, r.tri_count >= 0, "%s: tri_count is negative (%d)", tag, r.tri_count)
	testing.expectf(t, r.overhang_tris >= 0, "%s: overhang_tris is negative (%d)", tag, r.overhang_tris)
	testing.expectf(t, r.low_draft_tris >= 0, "%s: low_draft_tris is negative (%d)", tag, r.low_draft_tris)
	testing.expectf(t, r.zero_draft_tris >= 0, "%s: zero_draft_tris is negative (%d)", tag, r.zero_draft_tris)
	testing.expectf(t, r.undercut_tris >= 0, "%s: undercut_tris is negative (%d)", tag, r.undercut_tris)
	testing.expectf(t, r.thin_wall_hits >= 0, "%s: thin_wall_hits is negative (%d)", tag, r.thin_wall_hits)
	testing.expectf(t, r.thickness_samples >= 0, "%s: thickness_samples is negative (%d)", tag, r.thickness_samples)
}

// Axis-aligned box with outward-facing winding for all twelve triangles.
@(private = "file")
drc_append_box :: proc(tris: ^[dynamic][3][3]f32, lo, hi: [3]f32) {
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

// Single-box part; the triangle soup is consumed by `mesh_from_triangles`, so the scratch array is
// released here and only the mesh outlives this proc.
@(private = "file")
drc_box_mesh :: proc(lo, hi: [3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(tris)
	drc_append_box(&tris, lo, hi)
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

// Multi-box part (boxes may overlap; the DFM scans are ray based and never need a boolean union).
@(private = "file")
drc_soup_mesh :: proc(tris: ^[dynamic][3][3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

// 1. Degenerate corpus: an empty mesh and a single sub-tolerance triangle must not crash the scans
// and must not emit a poisoned metric.
@(test)
test_drc_empty_and_single_tri_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		drc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// Empty mesh: zero triangles, so every derived array is empty.
	empty_tris := make([dynamic][3][3]f32, 0, alloc)
	defer delete(empty_tris)
	empty := drc_soup_mesh(&empty_tris, alloc)
	defer mesh.mesh_destroy(&empty)
	empty_bvh := mesh.bvh_build(&empty, alloc)
	defer mesh.bvh_destroy(&empty_bvh)

	testing.expect_value(t, empty.tri_count, 0)

	for p in PROCESS_ORDER {
		r := check(&empty, &empty_bvh, p, DEFAULT_CONFIG, alloc)
		drc_expect_report_sane(t, "empty_mesh", &r)
		testing.expect_value(t, r.tri_count, 0)
		testing.expect_value(t, r.thin_wall_hits, 0)
		report_destroy(&r)
	}

	ar_empty := check_all(&empty, &empty_bvh, DEFAULT_CONFIG, 1, alloc)
	for i in 0 ..< MAX_PROCESS_WORKERS {
		slot := report_slot(&ar_empty, i)
		if slot != nil {
			drc_expect_report_sane(t, "empty_mesh_all", slot)
		}
	}
	all_reports_destroy(&ar_empty)

	// One triangle whose area (5e-11 mm^2) is far below MIN_TRI_AREA_MM2: never a usable sample.
	base := [3]f32{1e-5, 1e-5, 1e-5}
	tiny := [1][3][3]f32{
		{base, [3]f32{base[0] + 1e-5, base[1], base[2]}, [3]f32{base[0], base[1] + 1e-5, base[2]}},
	}
	single := mesh.mesh_from_triangles(tiny[:], alloc, false)
	defer mesh.mesh_destroy(&single)
	single_bvh := mesh.bvh_build(&single, alloc)
	defer mesh.bvh_destroy(&single_bvh)

	for p in PROCESS_ORDER {
		r := check(&single, &single_bvh, p, DEFAULT_CONFIG, alloc)
		drc_expect_report_sane(t, "single_tri", &r)
		testing.expect_value(t, r.thin_wall_hits, 0)
		testing.expect_value(t, r.overhang_tris, 0)
		testing.expect_value(t, r.undercut_tris, 0)
		report_destroy(&r)
	}

	ar_single := check_all(&single, &single_bvh, DEFAULT_CONFIG, 1, alloc)
	for i in 0 ..< MAX_PROCESS_WORKERS {
		slot := report_slot(&ar_single, i)
		if slot != nil {
			drc_expect_report_sane(t, "single_tri_all", slot)
		}
	}
	all_reports_destroy(&ar_single)
}

// 2. Open-top 40 x 30 x 20 enclosure: 2.0 mm floor plus four 0.9 mm walls, checked against a
// 1.2 mm wall limit. Every box bottom sits on Z = 0, so no face above the bed plane is an overhang.
@(test)
test_drc_hollow_thin_shell_enclosure :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		drc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	cfg := DEFAULT_CONFIG
	cfg.min_wall_mm = 1.2

	wall := f32(0.9)
	tris := make([dynamic][3][3]f32, 0, 5 * 12, alloc)
	defer delete(tris)
	// Floor: 2.0 mm thick, full 40 x 30 footprint on the bed plane.
	drc_append_box(&tris, {0, 0, 0}, {40, 30, 2.0})
	// Four walls: 0.9 mm thick, 20 mm tall, all bottoms on Z = 0 (they swallow the floor edge).
	drc_append_box(&tris, {0, 0, 0}, {40, wall, 20})
	drc_append_box(&tris, {0, 30 - wall, 0}, {40, 30, 20})
	drc_append_box(&tris, {0, 0, 0}, {wall, 30, 20})
	drc_append_box(&tris, {40 - wall, 0, 0}, {40, 30, 20})

	m := drc_soup_mesh(&tris, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	r := check(&m, &b, .Printing, cfg, alloc)
	defer report_destroy(&r)
	drc_expect_report_sane(t, "hollow_thin_shell", &r)

	testing.expectf(t, r.thin_wall_hits > 0,
		"0.9 mm walls must trip the 1.2 mm limit (hits=%d, samples=%d)", r.thin_wall_hits, r.thickness_samples)
	testing.expectf(t, r.thickness_min_mm < 1.2,
		"wall min thickness got %.4f mm, want < 1.2 mm", r.thickness_min_mm)
	testing.expectf(t, r.overhang_tris == 0,
		"open-top enclosure exposes no overhangs above the bed plane (got %d tris, %.3f mm^2)",
		r.overhang_tris, r.overhang_area_mm2)
}

// 3. Inverted-T T-slot: narrow 10 x 20 x 10 stem on the bed plane carrying a wide 40 x 20 x 5 top
// slab at Z = 10..15. The slab's exposed underside is (40 - 10) * 20 = 600 mm^2, and the stem side
// faces are blocked in both +/-Z pulls by the slab above and the root web below (an undercut).
@(test)
test_drc_undercut_t_slot :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		drc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	want_area := (40.0 - 10.0) * 20.0

	tris := make([dynamic][3][3]f32, 0, 4 * 12, alloc)
	defer delete(tris)
	// Narrow stem: 10 x 20 x 10 standing on Z = 0.
	drc_append_box(&tris, {15, 0, 0}, {25, 20, 10})
	// Wide top slab, emitted as the two overhanging arms only: the 10 x 20 patch that sits directly
	// on the stem is interior material, not a mold surface, so it must not be counted as overhang.
	drc_append_box(&tris, {0, 0, 10}, {15, 20, 15})
	drc_append_box(&tris, {25, 0, 10}, {40, 20, 15})
	// Root web 20 x 20 x 3 under the stem: gives the stem side faces a floor, so the under-slab
	// void is blocked along -Z as well as +Z. Its own bottom lies on the bed plane, so it adds no
	// overhang area.
	drc_append_box(&tris, {10, 0, 0}, {30, 20, 3})

	m := drc_soup_mesh(&tris, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	rp := check(&m, &b, .Printing, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rp)
	drc_expect_report_sane(t, "tslot_printing", &rp)
	rel := math.abs(rp.overhang_area_mm2 - want_area) / want_area
	testing.expectf(t, rel <= 0.02,
		"T-slot overhang area got %.3f mm^2, want %.3f mm^2 (rel=%.4f)",
		rp.overhang_area_mm2, want_area, rel)
	testing.expectf(t, rp.overhang_tris > 0,
		"T-slot slab underside must report overhang triangles (got %d)", rp.overhang_tris)

	rm := check(&m, &b, .Molding, DEFAULT_CONFIG, alloc)
	defer report_destroy(&rm)
	drc_expect_report_sane(t, "tslot_molding", &rm)
	testing.expectf(t, rm.undercut_tris > 0,
		"T-slot stem must be occluded from both +/-Z pull directions (got %d undercut tris)",
		rm.undercut_tris)
}

// 4. L-bracket swept through all four processes with a single worker: every returned metric must be
// finite and non-negative, and the bundle must release everything it owns.
@(test)
test_drc_multi_process_consistency :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		drc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	tris := make([dynamic][3][3]f32, 0, 2 * 12, alloc)
	defer delete(tris)
	// L-bracket: 40 x 30 x 5 foot plus a 5 x 30 x 40 upright, both standing on the bed plane.
	drc_append_box(&tris, {0, 0, 0}, {40, 30, 5})
	drc_append_box(&tris, {0, 0, 0}, {5, 30, 40})

	m := drc_soup_mesh(&tris, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	ar := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&ar)

	for i in 0 ..< MAX_PROCESS_WORKERS {
		slot := report_slot(&ar, i)
		if slot == nil {
			continue
		}
		drc_expect_report_sane(t, "l_bracket", slot)
		testing.expect_value(t, slot.process, PROCESS_ORDER[i])
		testing.expectf(t, slot.tri_count == m.tri_count,
			"process %d reported %d triangles, mesh has %d", i, slot.tri_count, m.tri_count)
		testing.expectf(t, slot.thickness_samples > 0,
			"process %d produced no wall-thickness samples", i)
	}
}

// 5. Wall-thickness resolution: 2.4 / 1.2 / 0.6 mm walls against a 1.0 mm limit. The reported
// minimum must track the nominal thickness, and only the 0.6 mm wall may trip the limit.
@(test)
test_drc_high_aspect_wall_scaling :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		drc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	cfg := DEFAULT_CONFIG
	cfg.min_wall_mm = 1.0

	// Thickness runs along X; each wall keeps the same 20 x 15 mm face.
	drc_expect_wall(t, alloc, 2.4, cfg, false)
	drc_expect_wall(t, alloc, 1.2, cfg, false)
	drc_expect_wall(t, alloc, 0.6, cfg, true)
}

@(private = "file")
drc_expect_wall :: proc(t: ^testing.T, alloc: mem.Allocator, thick: f32, cfg: Config, want_thin: bool) {
	m := drc_box_mesh({0, 0, 0}, {thick, 15, 20}, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	r := check(&m, &b, .Printing, cfg, alloc)
	defer report_destroy(&r)
	drc_expect_report_sane(t, "wall_scaling", &r)

	testing.expectf(t, math.abs(f64(r.thickness_min_mm - thick)) <= 0.05,
		"%.2f mm wall measured %.4f mm (want within 0.05 mm)", thick, r.thickness_min_mm)
	if want_thin {
		testing.expectf(t, r.thin_wall_hits > 0,
			"%.2f mm wall must trip the %.2f mm limit (hits=%d)", thick, cfg.min_wall_mm, r.thin_wall_hits)
	} else {
		testing.expectf(t, r.thin_wall_hits == 0,
			"%.2f mm wall must not trip the %.2f mm limit (hits=%d)", thick, cfg.min_wall_mm, r.thin_wall_hits)
	}
}
