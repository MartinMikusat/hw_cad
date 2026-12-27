package dfm

import "core:math"
import "core:testing"
import "hwcad:mesh"

// Regression tests for Wave 41 DFM v2 & material-table fixes:
//   - Nominal sheet thickness fallback sets median only (no phantom t_min == 0 hard errors).
//   - cnc.tall_feature ignores flat sheets whose minimum extent is below 0.01 mm.
//   - dfm_clamp_force_tons rejects zero clamp factor, safety > 1.0, cavities > 4096, and overflow.
//   - Common resin aliases (polypropylene, polyethylene, pa12, nylon-gf) resolve cleanly.

@(private = "file")
w41_make_box :: proc(sx, sy, sz: f32) -> (m: mesh.Tri_Mesh, b: mesh.BVH) {
	p000 := [3]f32{0, 0, 0}
	p100 := [3]f32{sx, 0, 0}
	p110 := [3]f32{sx, sy, 0}
	p010 := [3]f32{0, sy, 0}
	p001 := [3]f32{0, 0, sz}
	p101 := [3]f32{sx, 0, sz}
	p111 := [3]f32{sx, sy, sz}
	p011 := [3]f32{0, sy, sz}
	tris := [12][3][3]f32{
		{p000, p010, p110}, {p000, p110, p100},
		{p001, p101, p111}, {p001, p111, p011},
		{p000, p100, p101}, {p000, p101, p001},
		{p110, p010, p011}, {p110, p011, p111},
		{p010, p000, p001}, {p010, p001, p011},
		{p100, p110, p111}, {p100, p111, p101},
	}
	m = mesh.mesh_from_triangles(tris[:], context.allocator, true)
	b = mesh.bvh_build(&m, context.allocator)
	return
}

@(private = "file")
w41_has_finding :: proc(rep: ^V2_Report, code: string, severity: Severity) -> bool {
	for f in rep.findings {
		if f.code == code && f.severity == severity {
			return true
		}
	}
	return false
}

@(test)
test_wave41_nominal_sheet_thickness_no_phantom_wall_error :: proc(t: ^testing.T) {
	m, b := w41_make_box(100, 80, 1.5)
	defer mesh.mesh_destroy(&m)
	defer mesh.bvh_destroy(&b)

	v1 := V1_Metrics{
		sheet_nominal_thickness_mm = 1.5,
		sheet_planar_area_ratio    = 1.0,
		bbox_aspect_ratio          = 1000.0,
	}
	rep := check_v2(&m, &b, .CNC, Thickness_Stats{}, v1, DEFAULT_V2_CONFIG, context.allocator)
	defer v2_report_destroy(&rep)
	testing.expect(t, !w41_has_finding(&rep, "cnc.wall_thickness", .Error),
		"nominal sheet thickness fallback must not emit phantom 0.00 mm cnc.wall_thickness error")

	// Flat sheet with min_ext < 0.01 mm must not warn as a tall CNC feature.
	thin_m, thin_b := w41_make_box(200, 200, 0.005)
	defer mesh.mesh_destroy(&thin_m)
	defer mesh.bvh_destroy(&thin_b)

	thin_rep := check_v2(&thin_m, &thin_b, .CNC, Thickness_Stats{}, v1, DEFAULT_V2_CONFIG, context.allocator)
	defer v2_report_destroy(&thin_rep)
	testing.expect(t, !w41_has_finding(&thin_rep, "cnc.tall_feature", .Warning),
		"flat sheet with min_ext < 0.01 mm must not emit cnc.tall_feature warning")
}

@(test)
test_wave41_clamp_force_bounds_and_resin_aliases :: proc(t: ^testing.T) {
	dfmv2m_expect_clamp_rejected(t, 645.16, 0.0, 0.15, 1, "zero clamp factor must be rejected")
	dfmv2m_expect_clamp_rejected(t, 645.16, 3.0, 1.5, 1, "safety > 1.0 (e.g. 15%) must be rejected")
	dfmv2m_expect_clamp_rejected(t, 645.16, 3.0, 0.15, 5000, "cavities > 4096 must be rejected")
	dfmv2m_expect_clamp_rejected(t, math.max(f64), 1000.0, 0.15, 2, "overflowing clamp force must be rejected")

	pp, pp_ok := dfm_lookup_resin("polypropylene")
	testing.expect(t, pp_ok && pp.name == "pp", "polypropylene must alias to pp")
	pa12, pa12_ok := dfm_lookup_resin("PA12")
	testing.expect(t, pa12_ok && pa12.name == "nylon", "PA12 must alias to nylon")
	ngf, ngf_ok := dfm_lookup_resin("nylon-gf")
	testing.expect(t, ngf_ok && ngf.name == "nylon_gf", "nylon-gf must alias to nylon_gf")
}
