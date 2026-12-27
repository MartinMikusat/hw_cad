package dfm

import "core:math"
import "core:testing"

// Role: Unit tests for DFM v2 material/technology lookup tables, clamp force math, and
//   CNC reach interpolation.
// Wiring: Exercises only the pure procedures in dfm_v2_materials.odin; zero allocations.

dfmv2m_expect_near :: proc(t: ^testing.T, got, want, eps: f64, msg: string) {
	testing.expect(t, math.abs(got - want) <= eps, msg)
}

dfmv2m_expect_resin :: proc(t: ^testing.T, query, canonical: string, wall_min, wall_max, clamp: f64) {
	spec, ok := dfm_lookup_resin(query)
	if !ok {
		testing.expect(t, false, "resin lookup should succeed")
		return
	}
	testing.expect_value(t, spec.name, canonical)
	testing.expect(t, spec.wall_min_mm == wall_min, "wall_min_mm mismatch")
	testing.expect(t, spec.wall_max_mm == wall_max, "wall_max_mm mismatch")
	testing.expect(t, spec.clamp_factor_tons_in2 == clamp, "clamp_factor_tons_in2 mismatch")
}

dfmv2m_expect_tech :: proc(
	t: ^testing.T,
	query, canonical: string,
	build_vol, largest_vol: [3]f64,
	overhang, layer, min_wall: f64,
	needs_supports: bool,
) {
	spec, ok := dfm_lookup_print_tech(query)
	if !ok {
		testing.expect(t, false, "print tech lookup should succeed")
		return
	}
	testing.expect_value(t, spec.name, canonical)
	testing.expect(t, spec.build_vol_mm == build_vol, "build_vol_mm mismatch")
	testing.expect(t, spec.largest_vol_mm == largest_vol, "largest_vol_mm mismatch")
	testing.expect(t, spec.overhang_deg == overhang, "overhang_deg mismatch")
	testing.expect(t, spec.default_layer_mm == layer, "default_layer_mm mismatch")
	testing.expect(t, spec.min_wall_mm == min_wall, "min_wall_mm mismatch")
	testing.expect(t, spec.needs_supports == needs_supports, "needs_supports mismatch")
}

dfmv2m_expect_clamp_rejected :: proc(t: ^testing.T, area, factor, safety: f64, cavities: int, msg: string) {
	tons, kn, ok := dfm_clamp_force_tons(area, factor, cavities, safety)
	testing.expect(t, !ok, msg)
	testing.expect(t, tons == 0 && kn == 0, msg)
}

@(test)
test_dfmv2m_resin_lookup_and_aliases :: proc(t: ^testing.T) {
	// Exact table values for ABS, PC, PP, and glass-filled nylon.
	dfmv2m_expect_resin(t, "abs", "abs", 1.143, 3.556, 3.25)
	dfmv2m_expect_resin(t, "pc", "pc", 1.016, 3.810, 4.0)
	dfmv2m_expect_resin(t, "pp", "pp", 0.889, 3.810, 2.0)
	dfmv2m_expect_resin(t, "nylon_gf", "nylon_gf", 0.762, 2.921, 5.0)

	// Case-insensitive ASCII lookup.
	dfmv2m_expect_resin(t, "ABS", "abs", 1.143, 3.556, 3.25)
	dfmv2m_expect_resin(t, "Pc", "pc", 1.016, 3.810, 4.0)
	dfmv2m_expect_resin(t, "NYLON_GF", "nylon_gf", 0.762, 2.921, 5.0)

	// Aliases resolve to their canonical resin rows.
	dfmv2m_expect_resin(t, "delrin", "pom", 0.762, 3.048, 3.5)
	dfmv2m_expect_resin(t, "pa66", "nylon", 0.762, 2.921, 4.5)
	dfmv2m_expect_resin(t, "acrylic", "pmma", 0.635, 12.700, 3.0)
	dfmv2m_expect_resin(t, "polycarbonate", "pc", 1.016, 3.810, 4.0)

	// Additional aliases accepted by the lookup.
	dfmv2m_expect_resin(t, "pa6", "nylon", 0.762, 2.921, 4.5)
	dfmv2m_expect_resin(t, "acetal", "pom", 0.762, 3.048, 3.5)

	// Unknown and empty names are rejected.
	unknown_spec, unknown_ok := dfm_lookup_resin("unobtainium")
	testing.expect(t, !unknown_ok, "unknown resin must be rejected")
	testing.expect_value(t, unknown_spec.name, "")
	_, empty_ok := dfm_lookup_resin("")
	testing.expect(t, !empty_ok, "empty resin name must be rejected")
}

@(test)
test_dfmv2m_print_tech_lookup_and_aliases :: proc(t: ^testing.T) {
	dfmv2m_expect_tech(t, "fdm", "fdm", [3]f64{200, 200, 200}, [3]f64{900, 600, 900}, 45.0, 0.20, 0.8, true)
	dfmv2m_expect_tech(t, "sla", "sla", [3]f64{145, 145, 175}, [3]f64{1500, 750, 500}, 19.0, 0.10, 0.5, true)
	dfmv2m_expect_tech(t, "sls", "sls", [3]f64{300, 300, 300}, [3]f64{750, 550, 550}, 0.0, 0.10, 0.7, false)
	dfmv2m_expect_tech(t, "mjf", "mjf", [3]f64{380, 285, 380}, [3]f64{380, 285, 380}, 0.0, 0.08, 0.5, false)
	dfmv2m_expect_tech(t, "pbf", "pbf", [3]f64{250, 150, 150}, [3]f64{500, 280, 360}, 45.0, 0.03, 0.5, true)

	// Powder-bed processes need no supports.
	sls_spec, sls_ok := dfm_lookup_print_tech("sls")
	testing.expect(t, sls_ok && !sls_spec.needs_supports, "sls must not need supports")
	mjf_spec, mjf_ok := dfm_lookup_print_tech("mjf")
	testing.expect(t, mjf_ok && !mjf_spec.needs_supports, "mjf must not need supports")

	// Case-insensitive lookup.
	dfmv2m_expect_tech(t, "FDM", "fdm", [3]f64{200, 200, 200}, [3]f64{900, 600, 900}, 45.0, 0.20, 0.8, true)
	dfmv2m_expect_tech(t, "Sla", "sla", [3]f64{145, 145, 175}, [3]f64{1500, 750, 500}, 19.0, 0.10, 0.5, true)

	// Aliases resolve to their canonical technology rows.
	dfmv2m_expect_tech(t, "dmls", "pbf", [3]f64{250, 150, 150}, [3]f64{500, 280, 360}, 45.0, 0.03, 0.5, true)
	dfmv2m_expect_tech(t, "slm", "pbf", [3]f64{250, 150, 150}, [3]f64{500, 280, 360}, 45.0, 0.03, 0.5, true)
	dfmv2m_expect_tech(t, "dlp", "sla", [3]f64{145, 145, 175}, [3]f64{1500, 750, 500}, 19.0, 0.10, 0.5, true)
	dfmv2m_expect_tech(t, "resin", "sla", [3]f64{145, 145, 175}, [3]f64{1500, 750, 500}, 19.0, 0.10, 0.5, true)

	// Unknown and empty names are rejected.
	unknown_spec, unknown_ok := dfm_lookup_print_tech("unknown_process")
	testing.expect(t, !unknown_ok, "unknown print tech must be rejected")
	testing.expect_value(t, unknown_spec.name, "")
	_, empty_ok := dfm_lookup_print_tech("")
	testing.expect(t, !empty_ok, "empty print tech name must be rejected")
}

@(test)
test_dfmv2m_clamp_force_math_and_guards :: proc(t: ^testing.T) {
	testing.expect(t, DFM_CLAMP_DEFAULT_FACTOR == 3.0, "default clamp factor should be 3.0")

	// 645.16 mm^2 == 1 in^2: 1 in^2 * 3.25 tons/in^2 * 2 cavities * 1.15 = 7.475 tons.
	tons, kn, ok := dfm_clamp_force_tons(645.16, 3.25, 2, 0.15)
	testing.expect(t, ok, "valid clamp force should succeed")
	dfmv2m_expect_near(t, tons, 7.475, 1e-4, "clamp tons mismatch")
	dfmv2m_expect_near(t, kn, 66.501, 1e-4, "clamp kN mismatch")

	// Invalid inputs return zeros and ok == false.
	dfmv2m_expect_clamp_rejected(t, -645.16, 3.25, 0.15, 1, "negative area must be rejected")
	dfmv2m_expect_clamp_rejected(t, 645.16, -3.25, 0.15, 1, "negative clamp factor must be rejected")
	dfmv2m_expect_clamp_rejected(t, 645.16, 3.25, -0.15, 1, "negative safety must be rejected")
	dfmv2m_expect_clamp_rejected(t, 645.16, 3.25, 0.15, 0, "zero cavities must be rejected")
	dfmv2m_expect_clamp_rejected(t, 645.16, 3.25, 0.15, -2, "negative cavities must be rejected")
	dfmv2m_expect_clamp_rejected(t, math.nan_f64(), 3.25, 0.15, 1, "NaN area must be rejected")
	dfmv2m_expect_clamp_rejected(t, 645.16, math.nan_f64(), 0.15, 1, "NaN clamp factor must be rejected")
	dfmv2m_expect_clamp_rejected(t, 645.16, 3.25, math.nan_f64(), 1, "NaN safety must be rejected")
	dfmv2m_expect_clamp_rejected(t, math.inf_f64(1), 3.25, 0.15, 1, "infinite area must be rejected")
}

@(test)
test_dfmv2m_cnc_reach_interpolation :: proc(t: ^testing.T) {
	// Below the 0.5 mm floor both end mills and drills clamp to 25.
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(0.25), 25.0, 1e-9, "0.25 mm end mill reach")
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(0.25, true), 25.0, 1e-9, "0.25 mm drill reach")
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(0.5), 25.0, 1e-9, "0.5 mm end mill reach")
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(0.5, true), 25.0, 1e-9, "0.5 mm drill reach")

	// Linear interpolation between 0.5 mm (25) and 1.0 mm (30 end mill / 40 drill).
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(0.75), 27.5, 1e-9, "0.75 mm end mill reach")
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(0.75, true), 32.5, 1e-9, "0.75 mm drill reach")

	// At and above 1.0 mm, the full reach limit applies.
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(1.0), 30.0, 1e-9, "1.0 mm end mill reach")
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(1.0, true), 40.0, 1e-9, "1.0 mm drill reach")
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(6.0), 30.0, 1e-9, "6.0 mm end mill reach")
	dfmv2m_expect_near(t, dfm_cnc_reach_ratio(6.0, true), 40.0, 1e-9, "6.0 mm drill reach")

	// Non-positive and non-finite diameters return 0.
	testing.expect(t, dfm_cnc_reach_ratio(0) == 0, "zero diameter end mill reach")
	testing.expect(t, dfm_cnc_reach_ratio(0, true) == 0, "zero diameter drill reach")
	testing.expect(t, dfm_cnc_reach_ratio(-1) == 0, "negative diameter end mill reach")
	testing.expect(t, dfm_cnc_reach_ratio(-1, true) == 0, "negative diameter drill reach")
	testing.expect(t, dfm_cnc_reach_ratio(math.nan_f64()) == 0, "NaN diameter end mill reach")
	testing.expect(t, dfm_cnc_reach_ratio(math.nan_f64(), true) == 0, "NaN diameter drill reach")
}
