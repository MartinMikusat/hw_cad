package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Unit tests for the DFM v2 rule engine over synthetic watertight boxes.
// Wiring: Local `dfmv2_make_box` builder -> mesh.mesh_from_triangles + mesh.bvh_build ->
//         check_v2 / dfm_optimal_pull_axis under mem.Tracking_Allocator; each `@(test)`
//         proc owns a single defer that checks leaks before destroying the tracker.

@(private = "file")
dfmv2_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Reports leaks and bad frees; runs inside the test's first `defer` before the tracking
// allocator is destroyed so the counters and recorded locations are still valid.
@(private = "file")
dfmv2_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(track.allocation_map) == 0, "leaked %d allocations", len(track.allocation_map))
	testing.expectf(t, len(track.bad_free_array) == 0, "saw %d bad frees", len(track.bad_free_array))
	for e in track.bad_free_array {
		testing.expectf(t, false, "bad free at %s:%d (memory %p)",
			e.location.file_path, e.location.line, e.memory)
	}
}

// Builds a watertight box spanning [0, sx] x [0, sy] x [0, sz] as 12 outward-CCW triangles,
// then returns the mesh and its BVH. Release both with mesh_destroy + bvh_destroy.
@(private = "file")
dfmv2_make_box :: proc(sx, sy, sz: f32, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, b: mesh.BVH) {
	p000 := [3]f32{0, 0, 0}
	p100 := [3]f32{sx, 0, 0}
	p110 := [3]f32{sx, sy, 0}
	p010 := [3]f32{0, sy, 0}
	p001 := [3]f32{0, 0, sz}
	p101 := [3]f32{sx, 0, sz}
	p111 := [3]f32{sx, sy, sz}
	p011 := [3]f32{0, sy, sz}
	tris := [12][3][3]f32{
		{p000, p010, p110}, {p000, p110, p100}, // bottom -Z
		{p001, p101, p111}, {p001, p111, p011}, // top +Z
		{p000, p100, p101}, {p000, p101, p001}, // front -Y
		{p110, p010, p011}, {p110, p011, p111}, // back +Y
		{p010, p000, p001}, {p010, p001, p011}, // left -X
		{p100, p110, p111}, {p100, p111, p101}, // right +X
	}
	test_tris := tris[:]
	m = mesh.mesh_from_triangles(test_tris, alloc, true)
	b = mesh.bvh_build(&m, alloc)
	return
}

@(private = "file")
dfmv2_has_finding :: proc(rep: ^V2_Report, code: string, severity: Severity) -> bool {
	for f in rep.findings {
		if f.code == code && f.severity == severity {
			return true
		}
	}
	return false
}

// 1. A 60 x 40 x 6 plate passes both CNC and molding checks (no undercuts, no errors),
//    clamp force matches the explicit formula, and CNC needs at least one setup.
@(test)
test_dfmv2_cnc_and_molding_on_plate :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2_make_box(60, 40, 6, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	thick := Thickness_Stats{}
	v1 := V1_Metrics{}

	cnc := check_v2(&m, &b, .CNC, thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&cnc)
	testing.expect(t, cnc.ok, "60x40x6 plate should pass CNC checks")
	testing.expect_value(t, cnc.pull.best_undercut_area_mm2, 0.0)
	testing.expect(t, cnc.cnc_setups_needed >= 1, "CNC should need at least one setup")
	expect_tons, _, expect_ok := dfm_clamp_force_tons(cnc.pull.best_projected_area_mm2, 3.25, 1, 0.15)
	testing.expect(t, expect_ok, "reference clamp force computation should succeed")
	testing.expect(t, math.abs(cnc.est_clamp_tons - expect_tons) <= 1e-6, "CNC clamp force mismatch")

	molding := check_v2(&m, &b, .Molding, thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&molding)
	testing.expect(t, molding.ok, "60x40x6 plate should pass molding checks")
	testing.expect_value(t, molding.pull.best_undercut_area_mm2, 0.0)
	mold_tons, _, mold_ok := dfm_clamp_force_tons(molding.pull.best_projected_area_mm2, 3.25, 1, 0.15)
	testing.expect(t, mold_ok, "reference molding clamp force computation should succeed")
	testing.expect(t, math.abs(molding.est_clamp_tons - mold_tons) <= 1e-6, "molding clamp force mismatch")
}

// 2. Molding triggers: a huge flat plate exceeds 1000 tons of clamp force, a 0.2 mm minimum
//    wall is an error, and a p95/p25 spread above 2.0 warns on wall transition.
@(test)
test_dfmv2_molding_clamp_and_thin_wall_triggers :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	v1 := V1_Metrics{}

	big_m, big_b := dfmv2_make_box(1000, 1000, 2, alloc)
	defer mesh.mesh_destroy(&big_m)
	defer mesh.bvh_destroy(&big_b)

	clamp_rep := check_v2(&big_m, &big_b, .Molding, Thickness_Stats{}, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&clamp_rep)
	testing.expect(t, dfmv2_has_finding(&clamp_rep, "molding.clamp_large_press", .Warning),
		"1000x1000x2 plate should trigger molding.clamp_large_press")

	thin_m, thin_b := dfmv2_make_box(60, 40, 6, alloc)
	defer mesh.mesh_destroy(&thin_m)
	defer mesh.bvh_destroy(&thin_b)

	thin_thick := Thickness_Stats{min_mm = 0.2}
	thin_rep := check_v2(&thin_m, &thin_b, .Molding, thin_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&thin_rep)
	testing.expect(t, dfmv2_has_finding(&thin_rep, "molding.wall_too_thin", .Error),
		"min_mm 0.2 should trigger molding.wall_too_thin")
	testing.expect(t, !thin_rep.ok, "molding.wall_too_thin is an Error so ok must be false")

	trans_thick := Thickness_Stats{min_mm = 2.0, p25_mm = 2.0, max_mm = 2.0, p95_mm = 10.0}
	trans_rep := check_v2(&thin_m, &thin_b, .Molding, trans_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&trans_rep)
	testing.expect(t, dfmv2_has_finding(&trans_rep, "molding.wall_transition", .Warning),
		"p95/p25 = 5.0 should trigger molding.wall_transition")
}

// 3. Printing triggers: a 250 x 250 x 10 plate exceeds the FDM build volume and warp
//    diagonal, while SLS must never emit the overhang warning even with overhang ratio 0.4.
@(test)
test_dfmv2_printing_tech_and_warp :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2_make_box(250, 250, 10, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	thick := Thickness_Stats{}
	v1 := V1_Metrics{}

	fdm_rep := check_v2(&m, &b, .Printing, thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&fdm_rep)
	testing.expect(t, dfmv2_has_finding(&fdm_rep, "printing.build_volume", .Error),
		"250 mm extent should exceed the FDM build volume")
	testing.expect(t, dfmv2_has_finding(&fdm_rep, "printing.warp_length", .Warning),
		"250x250 XY diagonal should exceed the FDM warp threshold")

	sls_cfg := DEFAULT_V2_CONFIG
	sls_cfg.tech = .SLS
	sls_v1 := V1_Metrics{overhang_area_ratio = 0.4}
	sls_rep := check_v2(&m, &b, .Printing, thick, sls_v1, sls_cfg, alloc)
	defer v2_report_destroy(&sls_rep)
	testing.expect(t, !dfmv2_has_finding(&sls_rep, "printing.overhang_angle", .Warning),
		"SLS powder bed must not emit printing.overhang_angle")
}

// 4. Sheet-metal triggers: median 30 mm is an error-level not_sheet, 8 mm is a bendable
//    thickness warning, and a 4000 x 2000 x 2 sheet exceeds the flat-size envelope.
@(test)
test_dfmv2_sheet_thickness_and_flat_size :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	v1 := V1_Metrics{sheet_planar_area_ratio = 1.0}

	small_m, small_b := dfmv2_make_box(60, 40, 2, alloc)
	defer mesh.mesh_destroy(&small_m)
	defer mesh.bvh_destroy(&small_b)

	plate_thick := Thickness_Stats{med_mm = 30.0}
	plate_rep := check_v2(&small_m, &small_b, .Sheet, plate_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&plate_rep)
	testing.expect(t, dfmv2_has_finding(&plate_rep, "sheet.not_sheet", .Error),
		"med_mm 30 should trigger sheet.not_sheet Error")
	testing.expect(t, !plate_rep.ok, "sheet.not_sheet Error must set ok to false")

	thick_thick := Thickness_Stats{med_mm = 8.0}
	thick_rep := check_v2(&small_m, &small_b, .Sheet, thick_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&thick_rep)
	testing.expect(t, dfmv2_has_finding(&thick_rep, "sheet.thickness_max", .Warning),
		"med_mm 8.0 should trigger sheet.thickness_max Warning")

	flat_m, flat_b := dfmv2_make_box(4000, 2000, 2, alloc)
	defer mesh.mesh_destroy(&flat_m)
	defer mesh.bvh_destroy(&flat_b)

	flat_thick := Thickness_Stats{med_mm = 2.0}
	flat_rep := check_v2(&flat_m, &flat_b, .Sheet, flat_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&flat_rep)
	testing.expect(t, dfmv2_has_finding(&flat_rep, "sheet.flat_size", .Error),
		"4000x2000 sheet should trigger sheet.flat_size")
}

// 5. Guard paths: nil mesh, nil BVH, and an empty mesh return cleanly with zero leaks;
//    dfm_optimal_pull_axis on a clean box finds zero undercut and a positive projected area.
@(test)
test_dfmv2_guards_and_optimal_pull_axis :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	thick := Thickness_Stats{}
	v1 := V1_Metrics{}

	nil_rep := check_v2(nil, nil, .CNC, thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&nil_rep)
	testing.expect_value(t, nil_rep.tri_count, 0)
	testing.expect_value(t, len(nil_rep.findings), 0)
	v2_report_destroy(nil)

	m, b := dfmv2_make_box(60, 40, 6, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	nil_bvh_rep := check_v2(&m, nil, .Molding, thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&nil_bvh_rep)
	testing.expect_value(t, nil_bvh_rep.tri_count, 12)
	testing.expect_value(t, nil_bvh_rep.pull.best_undercut_area_mm2, 0.0)

	empty_tris := make([dynamic][3][3]f32, 0, 0, alloc)
	defer delete(empty_tris)
	empty := mesh.mesh_from_triangles(empty_tris[:], alloc, true)
	defer mesh.mesh_destroy(&empty)
	empty_b := mesh.bvh_build(&empty, alloc)
	defer mesh.bvh_destroy(&empty_b)
	empty_rep := check_v2(&empty, &empty_b, .Sheet, thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&empty_rep)
	testing.expect_value(t, empty_rep.tri_count, 0)
	testing.expect_value(t, len(empty_rep.findings), 0)

	pull := dfm_optimal_pull_axis(&m, &b, DEFAULT_V2_CONFIG.max_access_rays)
	testing.expect_value(t, pull.best_undercut_area_mm2, 0.0)
	testing.expect(t, dfmv2_finite(pull.best_projected_area_mm2), "projected area must be finite")
	testing.expect(t, pull.best_projected_area_mm2 > 0, "projected area must be positive")
}

// Regression test: tri_n=2348 with max_access_rays=512 (step=5) previously stepped to
// t=470*5=2350 and panicked with a bounds check in both dfm_optimal_pull_axis and v2_access_stats.
@(test)
test_dfmv2_ray_plan_stride_no_oob :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		dfmv2_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	step, sample_n := thickness_ray_plan(2348, 512)
	testing.expect(t, (sample_n - 1) * step < 2348, "last sample index must stay in bounds")
	testing.expect(t, sample_n * step >= 2348, "sample plan must cover full range")

	// Build a 2348-triangle mesh (195 boxes + 8 tris) and exercise both pull-axis and CNC access.
	tris := make([][3][3]f32, 2348, alloc)
	defer delete(tris, alloc)
	for i in 0 ..< 2348 {
		z := f32(i) * 0.1
		tris[i] = {{0, 0, z}, {10, 0, z}, {0, 10, z}}
	}
	m := mesh.mesh_from_triangles(tris, alloc, false)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	pull := dfm_optimal_pull_axis(&m, &b, 512)
	testing.expect(t, pull.best_axis_index >= 0 && pull.best_axis_index < 6, "valid pull axis index")
	testing.expect(t, dfmv2_finite(pull.best_projected_area_mm2), "finite projected area")

	cfg := DEFAULT_V2_CONFIG
	cfg.max_access_rays = 512
	rep := check_v2(&m, &b, .CNC, Thickness_Stats{}, V1_Metrics{}, cfg, alloc)
	defer v2_report_destroy(&rep)
	testing.expect(t, rep.cnc_setups_needed >= 0 && rep.cnc_setups_needed <= 6, "valid CNC setup count")
}
