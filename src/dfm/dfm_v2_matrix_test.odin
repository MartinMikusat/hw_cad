package dfm

import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Matrix tests for DFM v2 print-tech, nozzle, resin, and CNC limits.
// Wiring: Local `dfmv2x_make_box` builder -> check_v2 under mem.Tracking_Allocator;
//         each `@(test)` proc owns one defer that checks leaks before destroying the tracker.

@(private = "file")
dfmv2x_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(track.allocation_map) == 0, "leaked %d allocations", len(track.allocation_map))
	for ptr, e in track.allocation_map {
		testing.expectf(t, false, "leak of %d bytes at %s:%d (memory %p)",
			e.size, e.location.file_path, e.location.line, ptr)
	}
	testing.expectf(t, len(track.bad_free_array) == 0, "saw %d bad frees", len(track.bad_free_array))
	for e in track.bad_free_array {
		testing.expectf(t, false, "bad free at %s:%d (memory %p)",
			e.location.file_path, e.location.line, e.memory)
	}
}

@(private = "file")
dfmv2x_make_box :: proc(sx, sy, sz: f32, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, b: mesh.BVH) {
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
dfmv2x_has_code :: proc(rep: ^V2_Report, code: string) -> bool {
	for f in rep.findings {
		if f.code == code {
			return true
		}
	}
	return false
}

@(private = "file")
dfmv2x_has_code_sev :: proc(rep: ^V2_Report, code: string, sev: Severity) -> bool {
	for f in rep.findings {
		if f.code == code && f.severity == sev {
			return true
		}
	}
	return false
}

// 1. Overhang area above the limit warns for beam/laser/vat printers (FDM, SLA, PBF)
//    but not for powder-bed fusion techs with full support (SLS, MJF).
@(test)
test_dfmv2x_all_five_print_techs_overhang_rule :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2x_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2x_make_box(100, 100, 10, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	thick := Thickness_Stats{}
	v1 := V1_Metrics{}
	v1.overhang_area_ratio = 0.35

	techs := [5]V2_Print_Tech{.FDM, .SLA, .SLS, .MJF, .PBF}
	for tech in techs {
		cfg := DEFAULT_V2_CONFIG
		cfg.tech = tech
		rep := check_v2(&m, &b, .Printing, thick, v1, cfg, alloc)
		defer v2_report_destroy(&rep)

		got := dfmv2x_has_code(&rep, "printing.overhang_angle")
		expected := tech == .FDM || tech == .SLA || tech == .PBF
		testing.expectf(t, got == expected,
			"print tech %v: printing.overhang_angle emitted=%v, expected=%v", tech, got, expected)
	}
}

// 2. FDM minimum wall is derived from nozzle diameter (2 * nozzle): a 0.4 mm nozzle
//    allows a 1.0 mm wall, while a 0.8 mm nozzle requires 1.6 mm and errors here.
@(test)
test_dfmv2x_fdm_nozzle_scales_min_wall :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2x_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2x_make_box(60, 40, 2, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	thick := Thickness_Stats{}
	thick.min_mm = 1.0
	v1 := V1_Metrics{}

	cfg_small := DEFAULT_V2_CONFIG
	cfg_small.tech = .FDM
	cfg_small.nozzle_mm = 0.4
	rep_small := check_v2(&m, &b, .Printing, thick, v1, cfg_small, alloc)
	defer v2_report_destroy(&rep_small)
	testing.expect(t, !dfmv2x_has_code(&rep_small, "printing.wall"),
		"0.4 mm nozzle (0.8 mm min wall) should not trigger printing.wall on a 1.0 mm wall")

	cfg_large := DEFAULT_V2_CONFIG
	cfg_large.tech = .FDM
	cfg_large.nozzle_mm = 0.8
	rep_large := check_v2(&m, &b, .Printing, thick, v1, cfg_large, alloc)
	defer v2_report_destroy(&rep_large)
	testing.expect(t, dfmv2x_has_code(&rep_large, "printing.wall"),
		"0.8 mm nozzle (1.6 mm min wall) should trigger printing.wall on a 1.0 mm wall")
	testing.expect(t, dfmv2x_has_code_sev(&rep_large, "printing.wall", .Error),
		"printing.wall should be reported as an Error")
	testing.expect(t, !rep_large.ok, "0.8 mm nozzle wall violation should set ok == false")
}

// 3. Molding wall limits come from the resin datasheet: ABS needs a 0.5715 mm
//    half-min wall (0.40 mm fails), while PPS needs only 0.254 mm (0.40 mm passes).
@(test)
test_dfmv2x_resin_wall_limits_differ_abs_vs_pps :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2x_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b := dfmv2x_make_box(60, 40, 2, alloc)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	thick := Thickness_Stats{}
	thick.min_mm = 0.40
	v1 := V1_Metrics{}

	cfg_abs := DEFAULT_V2_CONFIG
	cfg_abs.resin = "abs"
	rep_abs := check_v2(&m, &b, .Molding, thick, v1, cfg_abs, alloc)
	defer v2_report_destroy(&rep_abs)
	testing.expect(t, dfmv2x_has_code_sev(&rep_abs, "molding.wall_too_thin", .Error),
		"abs resin should trigger molding.wall_too_thin Error for a 0.40 mm wall")
	testing.expect(t, !rep_abs.ok, "abs resin wall violation should set ok == false")

	cfg_pps := DEFAULT_V2_CONFIG
	cfg_pps.resin = "pps"
	rep_pps := check_v2(&m, &b, .Molding, thick, v1, cfg_pps, alloc)
	defer v2_report_destroy(&rep_pps)
	testing.expect(t, !dfmv2x_has_code(&rep_pps, "molding.wall_too_thin"),
		"pps resin should not trigger molding.wall_too_thin for a 0.40 mm wall")
}

// 4. CNC envelope and aspect-ratio limits: a 1200 x 600 x 10 part exceeds the machine
//    envelope, and a 10 x 10 x 80 part at aspect ratio 8.0 trips the tall-feature rule.
@(test)
test_dfmv2x_cnc_large_part_and_tall_aspect :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2x_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	thick := Thickness_Stats{}
	v1 := V1_Metrics{}

	m_large, b_large := dfmv2x_make_box(1200, 600, 10, alloc)
	defer mesh.mesh_destroy(&m_large)
	defer mesh.bvh_destroy(&b_large)
	rep_large := check_v2(&m_large, &b_large, .CNC, thick, v1, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&rep_large)
	testing.expect(t, dfmv2x_has_code(&rep_large, "cnc.part_size"),
		"1200 x 600 x 10 part should trigger cnc.part_size")

	v1_tall := V1_Metrics{}
	v1_tall.bbox_aspect_ratio = 8.0
	m_tall, b_tall := dfmv2x_make_box(10, 10, 80, alloc)
	defer mesh.mesh_destroy(&m_tall)
	defer mesh.bvh_destroy(&b_tall)
	rep_tall := check_v2(&m_tall, &b_tall, .CNC, thick, v1_tall, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&rep_tall)
	testing.expect(t, dfmv2x_has_code(&rep_tall, "cnc.tall_feature"),
		"10 x 10 x 80 part with bbox_aspect_ratio 8.0 should trigger cnc.tall_feature")
}
