package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Edge-case tests for DFM v2 rule emission: CNC wall thresholds, the molding press
//   ceiling, sheet thickness spread, printing bed/section warnings, and config sanitization.
// Wiring: Local `dfmv2e_make_box` builder -> mesh.mesh_from_triangles + mesh.bvh_build ->
//   check_v2 under mem.Tracking_Allocator; each `@(test)` proc owns leak-checking defers
//   before the tracker is destroyed.

@(private = "file")
dfmv2e_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Reports leaks and bad frees; runs inside the test's first `defer` before the tracking
// allocator is destroyed so the counters and recorded locations are still valid.
@(private = "file")
dfmv2e_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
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
dfmv2e_make_box :: proc(sx, sy, sz: f32, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, b: mesh.BVH) {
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
dfmv2e_has_finding :: proc(rep: ^V2_Report, code: string, severity: Severity) -> bool {
	for f in rep.findings {
		if f.code == code && f.severity == severity {
			return true
		}
	}
	return false
}

@(private = "file")
dfmv2e_has_code :: proc(rep: ^V2_Report, code: string) -> bool {
	for f in rep.findings {
		if f.code == code {
			return true
		}
	}
	return false
}

// Every numeric field of the report and each finding must be finite; catches NaN/Inf leaking
// out of unsanitized config values.
@(private = "file")
dfmv2e_report_finite :: proc(rep: ^V2_Report) -> bool {
	if !dfmv2e_finite(rep.volume_mm3) || !dfmv2e_finite(rep.wall_transition_ratio) ||
	   !dfmv2e_finite(rep.warp_diag_xy_mm) || !dfmv2e_finite(rep.est_clamp_tons) ||
	   !dfmv2e_finite(rep.est_clamp_kn) || !dfmv2e_finite(rep.cnc_unreachable_area_mm2) ||
	   !dfmv2e_finite(rep.pull.best_undercut_area_mm2) ||
	   !dfmv2e_finite(rep.pull.best_projected_area_mm2) {
		return false
	}
	for i in 0 ..< 3 {
		if !dfmv2e_finite(rep.bbox_mm[i]) {
			return false
		}
	}
	for i in 0 ..< 6 {
		if !dfmv2e_finite(rep.pull.undercut_area_mm2[i]) {
			return false
		}
	}
	for f in rep.findings {
		if !dfmv2e_finite(f.measured) || !dfmv2e_finite(f.limit) {
			return false
		}
	}
	return true
}

// 1. CNC wall thresholds: 0.3 mm is below the 0.5 mm error limit (Error, ok false), 0.65 mm
//    sits between the 0.5 mm error and 0.8 mm recommended limits (Warning, ok true), and
//    2.0 mm emits no cnc.wall_thickness finding at all.
@(test)
test_dfmv2e_cnc_wall_error_vs_warning :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2e_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2e_make_box(60, 40, 6, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	v1 := V1_Metrics{}

	err_thick := Thickness_Stats{min_mm = 0.3}
	err_rep := check_v2(&m, &b, .CNC, err_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&err_rep)
	testing.expect(t, dfmv2e_has_finding(&err_rep, "cnc.wall_thickness", .Error),
		"min_mm 0.3 should trigger cnc.wall_thickness Error")
	testing.expect(t, !err_rep.ok, "cnc.wall_thickness Error must set ok to false")

	warn_thick := Thickness_Stats{min_mm = 0.65}
	warn_rep := check_v2(&m, &b, .CNC, warn_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&warn_rep)
	testing.expect(t, dfmv2e_has_finding(&warn_rep, "cnc.wall_thickness", .Warning),
		"min_mm 0.65 should trigger cnc.wall_thickness Warning")
	testing.expect(t, !dfmv2e_has_finding(&warn_rep, "cnc.wall_thickness", .Error),
		"min_mm 0.65 must not trigger cnc.wall_thickness Error")
	testing.expect(t, warn_rep.ok, "Warning-only cnc.wall_thickness must keep ok true")

	ok_thick := Thickness_Stats{min_mm = 2.0}
	ok_rep := check_v2(&m, &b, .CNC, ok_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&ok_rep)
	testing.expect(t, !dfmv2e_has_code(&ok_rep, "cnc.wall_thickness"),
		"min_mm 2.0 must emit no cnc.wall_thickness finding")
	testing.expect(t, ok_rep.ok, "min_mm 2.0 should pass CNC checks")
}

// 2. Molding press ceiling: a 3000 x 3000 x 10 plate has 9e6 mm^2 projected area
//    (~13,950 in^2), requiring ~13,950 US tons at 1.0 ton/in^2 -- beyond the 10,000 ton
//    press ceiling -- so molding.clamp_beyond_press must fire as an Error.
@(test)
test_dfmv2e_molding_clamp_beyond_press_error :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2e_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2e_make_box(3000, 3000, 10, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	rep := check_v2(&m, &b, .Molding, Thickness_Stats{}, V1_Metrics{}, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&rep)
	testing.expect(t, dfmv2e_has_finding(&rep, "molding.clamp_beyond_press", .Error),
		"3000x3000 plate should exceed the 10,000 ton press ceiling")
	testing.expect(t, !rep.ok, "molding.clamp_beyond_press Error must set ok to false")
}

// 3. Sheet thickness spread: 16 bimodal samples (half 1.0, half 8.0; median 4.5, IQR 7.0,
//    IQR/median 1.56 > 0.20) warn sheet.thickness_unknown; uniform 2.0 samples do not.
@(test)
test_dfmv2e_sheet_thickness_unknown_non_uniform :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2e_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2e_make_box(60, 40, 2, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	v1 := V1_Metrics{sheet_planar_area_ratio = 1.0}

	bimodal_samples: [16]f32
	for i in 0 ..< 16 {
		bimodal_samples[i] = 1.0 if i < 8 else 8.0
	}
	bimodal_thick := Thickness_Stats{
		min_mm  = 1.0,
		p25_mm  = 1.0,
		med_mm  = 4.5,
		p75_mm  = 8.0,
		p95_mm  = 8.0,
		max_mm  = 8.0,
		samples = bimodal_samples[:],
	}
	bimodal_rep := check_v2(&m, &b, .Sheet, bimodal_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&bimodal_rep)
	testing.expect(t, dfmv2e_has_finding(&bimodal_rep, "sheet.thickness_unknown", .Warning),
		"bimodal thickness samples should trigger sheet.thickness_unknown Warning")

	uniform_samples: [16]f32
	for i in 0 ..< 16 {
		uniform_samples[i] = 2.0
	}
	uniform_thick := Thickness_Stats{
		min_mm  = 2.0,
		p25_mm  = 2.0,
		med_mm  = 2.0,
		p75_mm  = 2.0,
		p95_mm  = 2.0,
		max_mm  = 2.0,
		samples = uniform_samples[:],
	}
	uniform_rep := check_v2(&m, &b, .Sheet, uniform_thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&uniform_rep)
	testing.expect(t, !dfmv2e_has_code(&uniform_rep, "sheet.thickness_unknown"),
		"uniform thickness samples must not trigger sheet.thickness_unknown")
}

// 4. Printing warnings and config hardening: 5.0 mm^2 bed contact warns, p95 25.0 mm warns,
//    and NaN nozzle_mm / negative cavities / NaN warp_length_mm sanitize to finite defaults.
@(test)
test_dfmv2e_printing_bed_contact_and_section_thickness_and_nan_cfg :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2e_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2e_make_box(60, 40, 6, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	bed_rep := check_v2(&m, &b, .Printing, Thickness_Stats{},
		V1_Metrics{bed_contact_area_mm2 = 5.0}, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&bed_rep)
	testing.expect(t, dfmv2e_has_finding(&bed_rep, "printing.bed_contact_area", .Warning),
		"bed contact area 5.0 mm^2 should trigger printing.bed_contact_area Warning")

	thick_p95 := Thickness_Stats{min_mm = 2.0, p95_mm = 25.0}
	p95_rep := check_v2(&m, &b, .Printing, thick_p95, V1_Metrics{}, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&p95_rep)
	testing.expect(t, dfmv2e_has_finding(&p95_rep, "printing.section_thickness", .Warning),
		"p95 25.0 mm should trigger printing.section_thickness Warning")

	bad_cfg := DEFAULT_V2_CONFIG
	bad_cfg.nozzle_mm = math.nan_f64()
	bad_cfg.cavities = -3
	bad_cfg.warp_length_mm = math.nan_f64()

	// NaN nozzle_mm sanitizes to 0.4 -> FDM wall limit max(0.8, 0.8) = 0.8, so 0.6 mm walls error.
	nan_wall_thick := Thickness_Stats{min_mm = 0.6, p25_mm = 0.6, p95_mm = 0.6}
	nan_wall_rep := check_v2(&m, &b, .Printing, nan_wall_thick, V1_Metrics{}, bad_cfg, alloc)
	defer v2_report_destroy(&nan_wall_rep)
	testing.expect(t, dfmv2e_report_finite(&nan_wall_rep),
		"NaN nozzle_mm must not leak NaN into printing findings")
	testing.expect(t, dfmv2e_has_finding(&nan_wall_rep, "printing.wall", .Error),
		"sanitized nozzle_mm 0.4 should give an 0.8 mm FDM wall limit and flag 0.6 mm walls")

	// NaN warp_length_mm sanitizes to 150 mm, so a 250 x 250 plate's 353.6 mm diagonal warns.
	warp_m, warp_b := dfmv2e_make_box(250, 250, 10, alloc)
	defer mesh.mesh_destroy(&warp_m)
	defer mesh.bvh_destroy(&warp_b)
	nan_warp_rep := check_v2(&warp_m, &warp_b, .Printing, Thickness_Stats{}, V1_Metrics{}, bad_cfg, alloc)
	defer v2_report_destroy(&nan_warp_rep)
	testing.expect(t, dfmv2e_report_finite(&nan_warp_rep),
		"NaN warp_length_mm must not leak NaN into printing findings")
	testing.expect(t, dfmv2e_has_finding(&nan_warp_rep, "printing.warp_length", .Warning),
		"sanitized warp_length_mm 150 should flag the 353.6 mm XY diagonal")

	// Negative cavities sanitizes to 1, so the molding clamp estimate stays positive and finite.
	nan_mold := check_v2(&m, &b, .Molding, Thickness_Stats{}, V1_Metrics{}, bad_cfg, alloc)
	defer v2_report_destroy(&nan_mold)
	testing.expect(t, dfmv2e_report_finite(&nan_mold),
		"negative cavities must not leak NaN into molding findings")
	testing.expect(t, nan_mold.est_clamp_tons > 0,
		"sanitized cavities should yield a positive molding clamp estimate")
	testing.expect(t, nan_mold.ok, "sanitized molding config on a clean box should pass")
}
