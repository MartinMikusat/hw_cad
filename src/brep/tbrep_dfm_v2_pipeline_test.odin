package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:dfm"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role:   End-to-end regression tests for the analytic TBRep -> AP242 STEP -> tessellation ->
//         welded binary STL -> BVH -> DFM v2 pipeline over the CNC-style block/bracket shapes.
// Wiring: tbrep_make_*(tslot/dovetail/rib/pocket/flange_bushing/l_bracket) ->
//         export_tbrep_solid_step -> p21.parse -> tessellate_step_file -> mesh.stl_encode_binary
//         -> mesh.stl_load_bytes -> mesh.bvh_build -> dfm.sample_wall_thickness_stats ->
//         dfm.check_v1_metrics + dfm.check_v2 under mem.Tracking_Allocator. Every test frees its
//         solid, report, mesh, BVH, thickness samples and STEP text before the leak check runs.

// Non-finite guard (NaN or +-Inf); core:math has no is_finite.
@(private = "file")
td2p_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Reports outstanding allocations and bad frees; runs from each test's single `defer` before the
// tracking allocator itself is destroyed so the counters and recorded locations are still valid.
@(private = "file")
td2p_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "td2p: leaked %v bytes from %v", entry.size, entry.location)
	}
	testing.expectf(t, len(track.allocation_map) == 0, "td2p: leaked %d allocations", len(track.allocation_map))
	for entry in track.bad_free_array {
		testing.expectf(t, false, "td2p: bad free of %v from %v", entry.memory, entry.location)
	}
	testing.expectf(t, len(track.bad_free_array) == 0, "td2p: saw %d bad frees", len(track.bad_free_array))
}

// Every reported v2 metric and finding must be finite and actionable: a NaN/Inf reading or an
// empty rule code/message is a silently corrupt report, never a valid one.
@(private = "file")
td2p_expect_report_sane :: proc(t: ^testing.T, process: dfm.Process, r: ^dfm.V2_Report) {
	testing.expectf(t, r.tri_count > 0, "td2p (%v): v2 report has no triangles", process)
	testing.expectf(t, td2p_finite(r.volume_mm3), "td2p (%v): volume_mm3 is not finite: %v", process, r.volume_mm3)
	for i in 0 ..< 3 {
		testing.expectf(t, td2p_finite(r.bbox_mm[i]),
			"td2p (%v): bbox_mm[%d] is not finite: %v", process, i, r.bbox_mm[i])
		testing.expectf(t, td2p_finite(r.pull.best_axis[i]),
			"td2p (%v): pull.best_axis[%d] is not finite: %v", process, i, r.pull.best_axis[i])
	}
	for i in 0 ..< 6 {
		testing.expectf(t, td2p_finite(r.pull.undercut_area_mm2[i]),
			"td2p (%v): pull.undercut_area_mm2[%d] is not finite: %v",
			process, i, r.pull.undercut_area_mm2[i])
	}
	scalars := [?]struct {
		name: string
		val:  f64
	}{
		{"wall_transition_ratio", r.wall_transition_ratio},
		{"warp_diag_xy_mm", r.warp_diag_xy_mm},
		{"est_clamp_tons", r.est_clamp_tons},
		{"est_clamp_kn", r.est_clamp_kn},
		{"cnc_unreachable_area_mm2", r.cnc_unreachable_area_mm2},
		{"pull.best_undercut_area_mm2", r.pull.best_undercut_area_mm2},
		{"pull.best_projected_area_mm2", r.pull.best_projected_area_mm2},
	}
	for s in scalars {
		testing.expectf(t, td2p_finite(s.val), "td2p (%v): %s is not finite: %v", process, s.name, s.val)
	}
	testing.expectf(t, r.pull.best_axis_index >= 0 && r.pull.best_axis_index <= 5,
		"td2p (%v): pull.best_axis_index=%d is outside 0..=5", process, r.pull.best_axis_index)
	testing.expectf(t, r.cnc_setups_needed >= 0 && r.cnc_setups_needed <= 6,
		"td2p (%v): cnc_setups_needed=%d is outside 0..=6", process, r.cnc_setups_needed)
	for f in r.findings {
		testing.expectf(t, len(f.code) > 0, "td2p (%v): finding has an empty code", process)
		testing.expectf(t, len(f.message) > 0, "td2p (%v): finding %q has an empty message", process, f.code)
		testing.expectf(t, td2p_finite(f.measured),
			"td2p (%v): finding %q measured is not finite: %v", process, f.code, f.measured)
		testing.expectf(t, td2p_finite(f.limit),
			"td2p (%v): finding %q limit is not finite: %v", process, f.code, f.limit)
	}
}

// Runs the full TBRep -> STEP -> parse -> tessellate -> welded STL -> BVH -> DFM v2 pipeline for
// one process. All intermediate geometry is released before returning; the caller owns the
// returned V2_Report and must release it with dfm.v2_report_destroy. `stats` is the STEP
// tessellation census (e.g. faces_skipped).
@(private = "file")
td2p_run_step_dfm_v2 :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	process: dfm.Process,
	alloc: mem.Allocator,
) -> (rep: dfm.V2_Report, stats: STEP_Tess_Stats) {
	step, export_ok := export_tbrep_solid_step(s, alloc)
	testing.expectf(t, export_ok, "td2p (%v): export_tbrep_solid_step rejected the solid", process)
	if !export_ok {
		if len(step) > 0 {
			delete(step, alloc)
		}
		return
	}
	// p21.File borrows `step` as its source buffer, so the STEP text must outlive file_destroy:
	// the later `defer p21.file_destroy` runs first (LIFO), then this delete releases the text.
	defer delete(step, alloc)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "",
		"td2p (%v): STEP parse failed at line %v: %v", process, perr.line, perr.message)
	if perr.message != "" {
		return
	}

	// grid_res=16 produces ring_segs=2*16=32 in step_mesh.odin, matching the 32-segment cap loops.
	tess_m, tess_stats, tess_ok := tessellate_step_file(&f, 16, alloc)
	stats = tess_stats
	testing.expectf(t, tess_ok, "td2p (%v): tessellate_step_file rejected the exported document", process)
	if !tess_ok {
		mesh.mesh_destroy(&tess_m)
		return
	}
	defer mesh.mesh_destroy(&tess_m)
	testing.expectf(t, tess_m.tri_count > 0, "td2p (%v): tessellated mesh has no triangles", process)
	if tess_m.tri_count <= 0 {
		return
	}

	// Round-trip through binary STL so vertex welding, face normals and watertightness are clean
	// before the DFM ray/BVH passes consume the mesh.
	stl_bytes := mesh.stl_encode_binary(&tess_m, "td2p", alloc)
	defer delete(stl_bytes, alloc)
	welded, weld_msg, weld_ok := mesh.stl_load_bytes(stl_bytes, alloc, true)
	testing.expectf(t, weld_ok, "td2p (%v): welded STL reload failed: %s", process, weld_msg)
	if !weld_ok {
		mesh.mesh_destroy(&welded)
		return
	}
	defer mesh.mesh_destroy(&welded)
	testing.expectf(t, welded.tri_count > 0, "td2p (%v): welded mesh has no triangles", process)
	if !welded.watertight {
		topo := mesh.mesh_analyze_topology(&welded, 0.01, alloc)
		testing.expectf(t, topo.boundary_edges == 0 && topo.non_manifold_edges == 0 && topo.inconsistent_edges == 0,
			"td2p (%v): welded STL not manifold at 0.01mm (open=%v nonman=%v incon=%v tris=%v)",
			process, topo.boundary_edges, topo.non_manifold_edges, topo.inconsistent_edges, welded.tri_count)
	}
	if welded.tri_count <= 0 {
		return
	}

	bvh := mesh.bvh_build(&welded, alloc)
	defer mesh.bvh_destroy(&bvh)

	thick := dfm.sample_wall_thickness_stats(
		&welded,
		&bvh,
		dfm.DEFAULT_CONFIG.max_thickness_rays,
		alloc,
	)
	defer delete(thick.samples, alloc)

	v1_report, v1_metrics := dfm.check_v1_metrics(
		&welded,
		&bvh,
		process,
		dfm.DEFAULT_CONFIG,
		dfm.DEFAULT_V1_CONFIG,
		alloc,
	)
	defer dfm.destroy_v1_report(&v1_report)

	rep = dfm.check_v2(&welded, &bvh, process, thick, v1_metrics, dfm.DEFAULT_V2_CONFIG, alloc)
	td2p_expect_report_sane(t, process, &rep)
	return
}

// 1. T-slot and dovetail plates are extruded along +X, so the minimal-undercut pull must be along
//    the X axis (+X/-X, index 0 or 1): zero undercut area, finite clamp tonnage, and a lossless
//    AP242 round trip (0 skipped faces) through the DFM v2 molding path.
@(test)
test_td2p_tslot_and_dovetail_prefer_x_pull :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		td2p_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	tslot, tslot_ok := tbrep_make_tslot_plate(
		"td2p_tslot",
		{0, 0, 0},
		60,
		40,
		20,
		8,
		4,
		16,
		6,
		alloc,
	)
	testing.expect(t, tslot_ok, "td2p_tslot: tbrep_make_tslot_plate failed")
	if tslot_ok {
		defer tbrep_destroy(&tslot)
		rep, stats := td2p_run_step_dfm_v2(t, &tslot, .Molding, alloc)
		defer dfm.v2_report_destroy(&rep)
		testing.expectf(t, stats.faces_skipped == 0,
			"td2p_tslot: expected 0 skipped faces, got %d", stats.faces_skipped)
		testing.expectf(t, rep.pull.best_undercut_area_mm2 == 0,
			"td2p_tslot: best_undercut_area_mm2 = %v, want 0", rep.pull.best_undercut_area_mm2)
		testing.expectf(t, rep.pull.best_axis_index == 0 || rep.pull.best_axis_index == 1,
			"td2p_tslot: best_axis_index = %d, want 0 or 1", rep.pull.best_axis_index)
		testing.expectf(t, td2p_finite(rep.est_clamp_tons) && rep.est_clamp_tons > 0,
			"td2p_tslot: est_clamp_tons = %v, want finite and > 0", rep.est_clamp_tons)
	}

	dovetail, dovetail_ok := tbrep_make_dovetail_plate(
		"td2p_dovetail",
		{0, 0, 0},
		60,
		40,
		20,
		10,
		18,
		8,
		alloc,
	)
	testing.expect(t, dovetail_ok, "td2p_dovetail: tbrep_make_dovetail_plate failed")
	if dovetail_ok {
		defer tbrep_destroy(&dovetail)
		rep, stats := td2p_run_step_dfm_v2(t, &dovetail, .Molding, alloc)
		defer dfm.v2_report_destroy(&rep)
		testing.expectf(t, stats.faces_skipped == 0,
			"td2p_dovetail: expected 0 skipped faces, got %d", stats.faces_skipped)
		testing.expectf(t, rep.pull.best_undercut_area_mm2 == 0,
			"td2p_dovetail: best_undercut_area_mm2 = %v, want 0", rep.pull.best_undercut_area_mm2)
		testing.expectf(t, rep.pull.best_axis_index == 0 || rep.pull.best_axis_index == 1,
			"td2p_dovetail: best_axis_index = %d, want 0 or 1", rep.pull.best_axis_index)
		testing.expectf(t, td2p_finite(rep.est_clamp_tons) && rep.est_clamp_tons > 0,
			"td2p_dovetail: est_clamp_tons = %v, want finite and > 0", rep.est_clamp_tons)
	}
}

// 2. Rib and pocket plates run cleanly through the full STEP -> DFM v2 pipeline for all four
//    processes: every metric finite, every finding code/message non-empty, and CNC setup counts
//    bounded in 1..=6.
@(test)
test_td2p_rib_plate_and_pocket_plate_all_four_procs :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		td2p_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	rib, rib_ok := tbrep_make_rib_plate("td2p_rib", {0, 0, 0}, 60, 40, 4, 2.5, 12, alloc)
	testing.expect(t, rib_ok, "td2p_rib: tbrep_make_rib_plate failed")

	pocket, pocket_err, pocket_ok := tbrep_make_pocket_plate(
		"td2p_pocket",
		{0, 0, 0},
		{60, 40, 12},
		{15, 10},
		{30, 20},
		6,
		alloc,
	)
	testing.expectf(t, pocket_ok, "td2p_pocket: tbrep_make_pocket_plate failed: %s", pocket_err)

	processes := [4]dfm.Process{.CNC, .Sheet, .Molding, .Printing}

	if rib_ok {
		defer tbrep_destroy(&rib)
		for process in processes {
			rep, _ := td2p_run_step_dfm_v2(t, &rib, process, alloc)
			if process == .CNC {
				testing.expectf(t, rep.cnc_setups_needed >= 1 && rep.cnc_setups_needed <= 6,
					"td2p_rib (CNC): cnc_setups_needed=%d is outside 1..=6", rep.cnc_setups_needed)
			}
			dfm.v2_report_destroy(&rep)
		}
	}

	if pocket_ok {
		defer tbrep_destroy(&pocket)
		for process in processes {
			rep, _ := td2p_run_step_dfm_v2(t, &pocket, process, alloc)
			if process == .CNC {
				testing.expectf(t, rep.cnc_setups_needed >= 1 && rep.cnc_setups_needed <= 6,
					"td2p_pocket (CNC): cnc_setups_needed=%d is outside 1..=6", rep.cnc_setups_needed)
			}
			dfm.v2_report_destroy(&rep)
		}
	}
}

// 3. Flange bushing (20/12/6/5/10) is a closed genus-1 solid (Euler characteristic 0 via the
//    through-bore) and round-trips cleanly through STEP -> DFM v2 for CNC and molding with zero
//    leaks.
@(test)
test_td2p_flange_bushing_euler_and_dfm_v2 :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		td2p_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// 32 segments matches tessellate_step_file(&f, 32) so cap and cylinder rims weld closed.
	flange, flange_ok := tbrep_make_flange_bushing(
		"td2p_flange",
		{0, 0, 0},
		20,
		12,
		6,
		5,
		10,
		32,
		alloc,
	)
	testing.expect(t, flange_ok, "td2p_flange: tbrep_make_flange_bushing failed")
	if !flange_ok {
		return
	}
	defer tbrep_destroy(&flange)

	summary := tbrep_euler_check(&flange, 32, 1e-4, alloc)
	testing.expectf(t, summary.valid, "td2p_flange: expected a valid half-edge mesh: %s", summary.message)
	testing.expectf(t, summary.euler_chi == 0,
		"td2p_flange: Euler characteristic %d, want 0 (V=%d E=%d F=%d; %s)",
		summary.euler_chi, summary.vertices, summary.edges, summary.faces, summary.message)
	testing.expectf(t, summary.genus == 1,
		"td2p_flange: genus %d, want 1 (chi=%d; %s)", summary.genus, summary.euler_chi, summary.message)

	processes := [2]dfm.Process{.CNC, .Molding}
	for process in processes {
		rep, stats := td2p_run_step_dfm_v2(t, &flange, process, alloc)
		testing.expectf(t, stats.faces_skipped == 0,
			"td2p_flange (%v): expected 0 skipped faces, got %d", process, stats.faces_skipped)
		testing.expectf(t, td2p_finite(rep.est_clamp_tons),
			"td2p_flange (%v): est_clamp_tons is not finite: %v", process, rep.est_clamp_tons)
		dfm.v2_report_destroy(&rep)
	}
}

// 4. Deep blind pocket (40x40x25 plate, 10x10 pocket 20 deep) and L-bracket (40x30x25, t=4) pass
//    the complete TBRep -> STEP -> parse -> tessellate -> weld -> BVH -> check_v2 pipeline with
//    zero leaks, zero skipped faces and no NaN/Inf metrics.
@(test)
test_td2p_deep_pocket_and_l_bracket_valid_pipeline :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		td2p_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	deep, deep_err, deep_ok := tbrep_make_pocket_plate(
		"td2p_deep_pocket",
		{0, 0, 0},
		{40, 40, 25},
		{15, 15},
		{10, 10},
		20,
		alloc,
	)
	testing.expectf(t, deep_ok, "td2p_deep_pocket: tbrep_make_pocket_plate failed: %s", deep_err)
	if deep_ok {
		defer tbrep_destroy(&deep)
		rep, stats := td2p_run_step_dfm_v2(t, &deep, .CNC, alloc)
		testing.expectf(t, stats.faces_skipped == 0,
			"td2p_deep_pocket: expected 0 skipped faces, got %d", stats.faces_skipped)
		testing.expectf(t, td2p_finite(rep.volume_mm3) && td2p_finite(rep.warp_diag_xy_mm),
			"td2p_deep_pocket: pipeline produced non-finite metrics")
		dfm.v2_report_destroy(&rep)
	}

	bracket, bracket_ok := tbrep_make_l_bracket("td2p_l_bracket", {0, 0, 0}, 40, 30, 25, 4, alloc)
	testing.expect(t, bracket_ok, "td2p_l_bracket: tbrep_make_l_bracket failed")
	if bracket_ok {
		defer tbrep_destroy(&bracket)
		rep, stats := td2p_run_step_dfm_v2(t, &bracket, .Molding, alloc)
		testing.expectf(t, stats.faces_skipped == 0,
			"td2p_l_bracket: expected 0 skipped faces, got %d", stats.faces_skipped)
		testing.expectf(t, td2p_finite(rep.volume_mm3) && td2p_finite(rep.warp_diag_xy_mm),
			"td2p_l_bracket: pipeline produced non-finite metrics")
		dfm.v2_report_destroy(&rep)
	}
}
