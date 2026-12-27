package dfm

import "core:math"

// Role: Zero-allocation engineering lookup tables for DFM v2 (injection resin wall/clamp
//   factors, additive print technologies, clamp force, CNC reach ratio).
// Wiring: Pure functions and package-level constants ported from Protolabs / Hubs /
//   Moldminds data. No dependencies on other dfm files; all lookups are case-insensitive.

// Table values below are converted from inches using 1 in = 25.4 mm and stored as the
// exact decimal mm values listed by the source tables.
DFM_MM2_PER_IN2 :: 645.16
DFM_KN_PER_US_TON :: 8.896443
DFM_CLAMP_DEFAULT_FACTOR :: 3.0

Resin_Spec :: struct {
	name: string,
	wall_min_mm: f64,
	wall_max_mm: f64,
	// 0 means unspecified; callers should fall back to DFM_CLAMP_DEFAULT_FACTOR.
	clamp_factor_tons_in2: f64,
}

RESIN_TABLE :: [18]Resin_Spec{
	{name = "abs", wall_min_mm = 1.143, wall_max_mm = 3.556, clamp_factor_tons_in2 = 3.25},
	{name = "pom", wall_min_mm = 0.762, wall_max_mm = 3.048, clamp_factor_tons_in2 = 3.5},
	{name = "pmma", wall_min_mm = 0.635, wall_max_mm = 12.700, clamp_factor_tons_in2 = 3.0},
	{name = "lcp", wall_min_mm = 0.762, wall_max_mm = 3.048, clamp_factor_tons_in2 = 3.0},
	{name = "nylon", wall_min_mm = 0.762, wall_max_mm = 2.921, clamp_factor_tons_in2 = 4.5},
	{name = "nylon_gf", wall_min_mm = 0.762, wall_max_mm = 2.921, clamp_factor_tons_in2 = 5.0},
	{name = "pc", wall_min_mm = 1.016, wall_max_mm = 3.810, clamp_factor_tons_in2 = 4.0},
	{name = "pbt", wall_min_mm = 0.635, wall_max_mm = 3.175, clamp_factor_tons_in2 = 3.0},
	{name = "petg", wall_min_mm = 0.635, wall_max_mm = 3.175, clamp_factor_tons_in2 = 3.0},
	{name = "pe", wall_min_mm = 0.762, wall_max_mm = 5.080, clamp_factor_tons_in2 = 2.0},
	{name = "hdpe", wall_min_mm = 0.762, wall_max_mm = 5.080, clamp_factor_tons_in2 = 2.0},
	{name = "ldpe", wall_min_mm = 0.762, wall_max_mm = 5.080, clamp_factor_tons_in2 = 1.5},
	{name = "pp", wall_min_mm = 0.889, wall_max_mm = 3.810, clamp_factor_tons_in2 = 2.0},
	{name = "ps", wall_min_mm = 0.889, wall_max_mm = 3.810, clamp_factor_tons_in2 = 1.5},
	{name = "pps", wall_min_mm = 0.508, wall_max_mm = 4.572, clamp_factor_tons_in2 = 3.0},
	{name = "tpu", wall_min_mm = 1.016, wall_max_mm = 3.810, clamp_factor_tons_in2 = 2.5},
	{name = "pu", wall_min_mm = 2.032, wall_max_mm = 19.050, clamp_factor_tons_in2 = 3.0},
	{name = "lft", wall_min_mm = 1.905, wall_max_mm = 25.400, clamp_factor_tons_in2 = 3.0},
}

Print_Tech_Spec :: struct {
	name: string,
	build_vol_mm: [3]f64,
	largest_vol_mm: [3]f64,
	// 0 means powder-supported with no overhang limit.
	overhang_deg: f64,
	default_layer_mm: f64,
	min_wall_mm: f64,
	needs_supports: bool,
}

PRINT_TECH_TABLE :: [5]Print_Tech_Spec{
	{
		name = "fdm",
		build_vol_mm = [3]f64{200, 200, 200},
		largest_vol_mm = [3]f64{900, 600, 900},
		overhang_deg = 45.0,
		default_layer_mm = 0.20,
		min_wall_mm = 0.8,
		needs_supports = true,
	},
	{
		name = "sla",
		build_vol_mm = [3]f64{145, 145, 175},
		largest_vol_mm = [3]f64{1500, 750, 500},
		overhang_deg = 19.0,
		default_layer_mm = 0.10,
		min_wall_mm = 0.5,
		needs_supports = true,
	},
	{
		name = "sls",
		build_vol_mm = [3]f64{300, 300, 300},
		largest_vol_mm = [3]f64{750, 550, 550},
		overhang_deg = 0.0,
		default_layer_mm = 0.10,
		min_wall_mm = 0.7,
		needs_supports = false,
	},
	{
		name = "mjf",
		build_vol_mm = [3]f64{380, 285, 380},
		largest_vol_mm = [3]f64{380, 285, 380},
		overhang_deg = 0.0,
		default_layer_mm = 0.08,
		min_wall_mm = 0.5,
		needs_supports = false,
	},
	{
		name = "pbf",
		build_vol_mm = [3]f64{250, 150, 150},
		largest_vol_mm = [3]f64{500, 280, 360},
		overhang_deg = 45.0,
		default_layer_mm = 0.03,
		min_wall_mm = 0.5,
		needs_supports = true,
	},
}

dfmv2m_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x)
}

dfmv2m_ascii_lower :: proc(c: byte) -> byte {
	if c >= 'A' && c <= 'Z' {
		return c + 32
	}
	return c
}

dfmv2m_ascii_eq_ignore_case :: proc(a, b: string) -> bool {
	if len(a) != len(b) {
		return false
	}
	for i := 0; i < len(a); i += 1 {
		if dfmv2m_ascii_lower(a[i]) != dfmv2m_ascii_lower(b[i]) {
			return false
		}
	}
	return true
}

dfmv2m_resin_canonical_name :: proc(name: string) -> string {
	if dfmv2m_ascii_eq_ignore_case(name, "pa6") || dfmv2m_ascii_eq_ignore_case(name, "pa66") || dfmv2m_ascii_eq_ignore_case(name, "pa12") ||
	   dfmv2m_ascii_eq_ignore_case(name, "nylon6") || dfmv2m_ascii_eq_ignore_case(name, "nylon66") {
		return "nylon"
	}
	if dfmv2m_ascii_eq_ignore_case(name, "nylon-gf") || dfmv2m_ascii_eq_ignore_case(name, "pa6-gf") || dfmv2m_ascii_eq_ignore_case(name, "pa66-gf") {
		return "nylon_gf"
	}
	if dfmv2m_ascii_eq_ignore_case(name, "polycarbonate") {
		return "pc"
	}
	if dfmv2m_ascii_eq_ignore_case(name, "polypropylene") {
		return "pp"
	}
	if dfmv2m_ascii_eq_ignore_case(name, "polyethylene") {
		return "pe"
	}
	if dfmv2m_ascii_eq_ignore_case(name, "polystyrene") {
		return "ps"
	}
	if dfmv2m_ascii_eq_ignore_case(name, "acetal") || dfmv2m_ascii_eq_ignore_case(name, "delrin") {
		return "pom"
	}
	if dfmv2m_ascii_eq_ignore_case(name, "acrylic") {
		return "pmma"
	}
	return name
}

dfm_lookup_resin :: proc(name: string) -> (spec: Resin_Spec, ok: bool) {
	canonical := dfmv2m_resin_canonical_name(name)
	for entry in RESIN_TABLE {
		if dfmv2m_ascii_eq_ignore_case(canonical, entry.name) {
			return entry, true
		}
	}
	return spec, false
}

dfmv2m_print_canonical_name :: proc(name: string) -> string {
	if dfmv2m_ascii_eq_ignore_case(name, "dmls") || dfmv2m_ascii_eq_ignore_case(name, "slm") {
		return "pbf"
	}
	if dfmv2m_ascii_eq_ignore_case(name, "dlp") || dfmv2m_ascii_eq_ignore_case(name, "resin") {
		return "sla"
	}
	return name
}

dfm_lookup_print_tech :: proc(name: string) -> (spec: Print_Tech_Spec, ok: bool) {
	canonical := dfmv2m_print_canonical_name(name)
	for entry in PRINT_TECH_TABLE {
		if dfmv2m_ascii_eq_ignore_case(canonical, entry.name) {
			return entry, true
		}
	}
	return spec, false
}

DFM_CLAMP_MAX_SAFETY :: 1.0
DFM_CLAMP_MAX_CAVITIES :: 4096

dfm_clamp_force_tons :: proc(projected_area_mm2, clamp_factor_tons_in2: f64, cavities := 1, safety := 0.15) -> (tons: f64, kn: f64, ok: bool) {
	if !dfmv2m_finite(projected_area_mm2) || !dfmv2m_finite(clamp_factor_tons_in2) || !dfmv2m_finite(safety) {
		return 0, 0, false
	}
	if projected_area_mm2 < 0 || clamp_factor_tons_in2 <= 0 || safety < 0 || safety > DFM_CLAMP_MAX_SAFETY || cavities <= 0 || cavities > DFM_CLAMP_MAX_CAVITIES {
		return 0, 0, false
	}
	projected_area_in2 := projected_area_mm2 / DFM_MM2_PER_IN2
	tons = projected_area_in2 * clamp_factor_tons_in2 * f64(cavities) * (1.0 + safety)
	kn = tons * DFM_KN_PER_US_TON
	if !dfmv2m_finite(tons) || !dfmv2m_finite(kn) {
		return 0, 0, false
	}
	return tons, kn, true
}

dfm_cnc_reach_ratio :: proc(tool_diam_mm: f64, is_drill := false) -> f64 {
	if !dfmv2m_finite(tool_diam_mm) || tool_diam_mm <= 0 {
		return 0
	}
	full: f64 = 40.0 if is_drill else 30.0
	if tool_diam_mm >= 1.0 {
		return full
	}
	if tool_diam_mm <= 0.5 {
		return 25.0
	}
	t := (tool_diam_mm - 0.5) / 0.5
	return 25.0 + (full - 25.0) * t
}
