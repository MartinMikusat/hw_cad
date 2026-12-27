package step_brep

import "core:fmt"
import "core:math"
import "core:strings"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

// Role: Semantic STEP AP203/AP214/AP242 extractor built on src/step_p21 and src/nurbs.
// Wiring: Extracts unit scale, topology counts, analytic surface counts, and full rational/non-rational NURBS surfaces.

// Caps applied before any allocation sized by counts that come from the file itself.
SURF_MAX_CTRL_POINTS :: 1 << 20 // nu * nv control points of one NURBS surface
SURF_MAX_KNOTS       :: 1 << 21 // one expanded knot vector (nu + deg_u + 1)
UNIT_SCALE_MAX_DEPTH :: 8       // CONVERSION_BASED_UNIT chains are shallow by construction

Summary :: struct {
	length_scale_mm: f64, // Multiplier converting STEP file coordinates to millimeters (default 1.0)
	angle_scale_rad: f64, // Multiplier converting STEP plane angles to radians (default 1.0)
	advanced_faces:  int,
	closed_shells:   int,
	open_shells:     int,
	manifold_solids: int,
	occurrences:     int,
	planes:          int,
	cylinders:       int,
	cones:           int,
	spheres:         int,
	tori:            int,
	bspline_surfs:   int,
	bspline_curves:  int,
}

// core:math has no is_finite; NaN fails every ordered comparison and infinities are caught explicitly.
@(private = "file")
is_finite_val :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

// True when `span` addresses a sub-range that actually exists inside a buffer of `n` values.
@(private = "file")
span_in_bounds :: proc(span: p21.Span_U32, n: int) -> bool {
	if n <= 0 { return false }
	off := int(span.offset)
	cnt := int(span.count)
	return off <= n && cnt <= n - off
}

// Resolve a `.List` value into the slice of parsed argument values it spans.
@(private = "file")
list_slice :: proc(values: []p21.Value, v: p21.Value) -> ([]p21.Value, bool) {
	if v.kind != .List || !span_in_bounds(v.list, len(values)) {
		return nil, false
	}
	return values[v.list.offset:v.list.offset + v.list.count], true
}

// Top-level argument slice of a parsed set, bounded against the backing value buffer.
@(private = "file")
top_args :: proc(pa: ^p21.Parsed_Args) -> ([]p21.Value, bool) {
	if !span_in_bounds(pa.top, len(pa.values)) {
		return nil, false
	}
	return pa.values[pa.top.offset:pa.top.offset + pa.top.count], true
}

// STEP numbers are written as `.Int` or `.Real`; accept both and reject non-finite reals.
@(private = "file")
value_as_real :: proc(v: p21.Value) -> (f64, bool) {
	#partial switch v.kind {
	case .Int:
		return f64(v.int_val), true
	case .Real:
		if !is_finite_val(v.real_val) { return 0, false }
		return v.real_val, true
	case:
		return 0, false
	}
}

// Integer-valued arguments (degrees, knot multiplicities) tolerate `3` and `3.0`, never `3.7`.
@(private = "file")
value_as_int :: proc(v: p21.Value) -> (int, bool) {
	#partial switch v.kind {
	case .Int:
		if v.int_val < i64(min(int)) || v.int_val > i64(max(int)) { return 0, false }
		return int(v.int_val), true
	case .Real:
		if !is_finite_val(v.real_val) { return 0, false }
		r := math.round(v.real_val)
		// `2^63` converts to `min(int)` under two's complement; compare against the exclusive bound.
		if math.abs(r - v.real_val) > 1e-9 || r < f64(min(int)) || r >= 9223372036854775808.0 { return 0, false }
		return int(r), true
	case:
		return 0, false
	}
}

// Parse one raw argument set into the next free slot so every buffer is destroyed exactly once.
@(private = "file")
push_args :: proc(slots: []p21.Parsed_Args, count: ^int, args_raw: string) -> (int, bool) {
	if count^ < 0 || count^ >= len(slots) || len(args_raw) == 0 {
		return 0, false
	}
	slots[count^] = p21.parse_args(args_raw, context.temp_allocator)
	count^ += 1
	return count^ - 1, true
}

summarize :: proc(f: ^p21.File) -> Summary {
	if f == nil {
		return Summary{length_scale_mm = 1.0, angle_scale_rad = 1.0}
	}
	len_s, ang_s := detect_unit_scales(f)
	s := Summary{length_scale_mm = len_s, angle_scale_rad = ang_s}
	// One pass, no per-entity copy: `Entity` is 56 bytes and files carry millions of them.
	for &ent in f.entities {
		if ent.is_complex {
			// A dangling part span would read past `complex_parts`; skip the entity instead.
			if !span_in_bounds(ent.parts, len(f.complex_parts)) { continue }
			has_surf := false
			has_crv := false
			for &part in f.complex_parts[ent.parts.offset:ent.parts.offset + ent.parts.count] {
				switch part.type_name {
				case "B_SPLINE_SURFACE", "B_SPLINE_SURFACE_WITH_KNOTS", "BEZIER_SURFACE":
					has_surf = true
				case "B_SPLINE_CURVE", "B_SPLINE_CURVE_WITH_KNOTS", "BEZIER_CURVE":
					has_crv = true
				}
			}
			if has_surf { s.bspline_surfs += 1 }
			if has_crv { s.bspline_curves += 1 }
			continue
		}
		switch ent.type_name {
		case "ADVANCED_FACE":                 s.advanced_faces += 1
		case "CLOSED_SHELL":                  s.closed_shells += 1
		case "OPEN_SHELL":                    s.open_shells += 1
		case "MANIFOLD_SOLID_BREP",
		     "BREP_WITH_VOIDS",
		     "FACETED_BREP",
		     "SHELL_BASED_SURFACE_MODEL":
			s.manifold_solids += 1
		case "NEXT_ASSEMBLY_USAGE_OCCURRENCE": s.occurrences += 1
		case "PLANE":                         s.planes += 1
		case "CYLINDRICAL_SURFACE":           s.cylinders += 1
		case "CONICAL_SURFACE":               s.cones += 1
		case "SPHERICAL_SURFACE":             s.spheres += 1
		case "TOROIDAL_SURFACE":              s.tori += 1
		case "B_SPLINE_SURFACE",
		     "B_SPLINE_SURFACE_WITH_KNOTS",
		     "BEZIER_SURFACE":
			s.bspline_surfs += 1
		case "B_SPLINE_CURVE",
		     "B_SPLINE_CURVE_WITH_KNOTS",
		     "BEZIER_CURVE":
			s.bspline_curves += 1
		}
	}
	return s
}

// Exact `prefix` and `name` enum tokens of an `SI_UNIT(prefix, name)` argument list.
// Parsed token equality keeps `.STERADIAN.` from matching a `.RADIAN.` substring test.
@(private = "file")
si_unit_tokens :: proc(args_raw: string) -> (prefix: string, has_prefix: bool, name: string, ok: bool) {
	pa := p21.parse_args(args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	args, ok_args := top_args(&pa)
	if !ok_args || len(args) < 2 || args[1].kind != .Enum {
		return "", false, "", false
	}
	#partial switch args[0].kind {
	case .Null:
		// `SI_UNIT($,.METRE.)` is the unprefixed base unit.
		return "", false, args[1].str_val, true
	case .Enum:
		return args[0].str_val, true, args[1].str_val, true
	}
	return "", false, "", false
}

si_unit_factor :: proc(args_raw: string, is_angle: bool) -> (f64, bool) {
	prefix, has_prefix, name, ok_tokens := si_unit_tokens(args_raw)
	if !ok_tokens { return 0, false }
	if is_angle {
		if name == "RADIAN" { return 1.0, true }
		if name == "DEGREE" { return math.PI / 180.0, true }
		return 0, false
	}
	if name != "METRE" { return 0, false }
	if !has_prefix { return 1000.0, true }
	switch prefix {
	case "MILLI": return 1.0, true
	case "CENTI": return 10.0, true
	case "DECI":  return 100.0, true
	case "MICRO": return 0.001, true
	case "NANO":  return 1.0e-6, true
	case "DECA":  return 1.0e4, true
	case "HECTO": return 1.0e5, true
	case "KILO":  return 1.0e6, true
	case "MEGA":  return 1.0e9, true
	}
	// An unknown prefix must not silently become millimetres; the caller falls back explicitly.
	return 0, false
}

// Magnitude × base-unit factor of a `*_MEASURE_WITH_UNIT(value, unit_ref)` argument list.
@(private = "file")
measure_with_unit_factor :: proc(f: ^p21.File, args_raw: string, is_angle: bool, depth: int) -> (f64, bool) {
	pa := p21.parse_args(args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	args, ok_args := top_args(&pa)
	if !ok_args || len(args) < 2 || args[1].kind != .Ref {
		return 0, false
	}
	factor: f64
	#partial switch args[0].kind {
	case .Typed:
		// `LENGTH_MEASURE(1.0)`-style wrapper: the magnitude lives in the inner list.
		if !span_in_bounds(args[0].list, len(pa.values)) || args[0].list.count < 1 {
			return 0, false
		}
		inner, ok_inner := value_as_real(pa.values[args[0].list.offset])
		if !ok_inner { return 0, false }
		factor = inner
	case .Int, .Real:
		mag, ok_mag := value_as_real(args[0])
		if !ok_mag { return 0, false }
		factor = mag
	case:
		return 0, false
	}
	if !(factor > 0) || !is_finite_val(factor) { return 0, false }
	base, ok_base := resolve_unit_scale(f, args[1].ref_id, is_angle, depth + 1)
	if !ok_base { return 0, false }
	total := factor * base
	if !(total > 0) || !is_finite_val(total) { return 0, false }
	return total, true
}

resolve_unit_scale :: proc(f: ^p21.File, id: u32, is_angle: bool, depth := 0) -> (f64, bool) {
	if f == nil || depth < 0 || depth > UNIT_SCALE_MAX_DEPTH {
		return 0, false
	}
	ent, found := p21.file_find_entity(f, id)
	if !found { return 0, false }

	if !ent.is_complex {
		if (is_angle && ent.type_name == "PLANE_ANGLE_MEASURE_WITH_UNIT") ||
		   (!is_angle && ent.type_name == "LENGTH_MEASURE_WITH_UNIT") {
			return measure_with_unit_factor(f, ent.args_raw, is_angle, depth)
		}
		return 0, false
	}

	if !span_in_bounds(ent.parts, len(f.complex_parts)) { return 0, false }
	has_kind := false
	conv_ref: u32 = 0
	si_factor: f64 = 0
	has_si := false
	measure_factor: f64 = 0
	has_measure := false
	for &part in f.complex_parts[ent.parts.offset:ent.parts.offset + ent.parts.count] {
		if (is_angle && part.type_name == "PLANE_ANGLE_UNIT") ||
		   (!is_angle && part.type_name == "LENGTH_UNIT") {
			has_kind = true
		} else if part.type_name == "CONVERSION_BASED_UNIT" {
			pa := p21.parse_args(part.args_raw, context.temp_allocator)
			args, ok_args := top_args(&pa)
			if ok_args && len(args) >= 2 && args[1].kind == .Ref {
				conv_ref = args[1].ref_id
			}
			p21.parsed_args_destroy(&pa)
		} else if part.type_name == "SI_UNIT" {
			if fs, fok := si_unit_factor(part.args_raw, is_angle); fok {
				si_factor = fs
				has_si = true
			}
		} else if part.type_name == "MEASURE_WITH_UNIT" ||
		          part.type_name == "LENGTH_MEASURE_WITH_UNIT" ||
		          part.type_name == "PLANE_ANGLE_MEASURE_WITH_UNIT" {
			// AP242 may inline the measure part instead of referencing a separate entity.
			if mf, mok := measure_with_unit_factor(f, part.args_raw, is_angle, depth); mok {
				measure_factor = mf
				has_measure = true
			}
		}
	}
	if !has_kind { return 0, false }
	if conv_ref != 0 {
		base, ok_base := resolve_unit_scale(f, conv_ref, is_angle, depth + 1)
		if !ok_base { return 0, false }
		if !has_measure { return base, true }
		total := measure_factor * base
		if !(total > 0) || !is_finite_val(total) { return 0, false }
		return total, true
	}
	if has_si && has_measure {
		total := measure_factor * si_factor
		if !(total > 0) || !is_finite_val(total) { return 0, false }
		return total, true
	}
	if has_si { return si_factor, true }
	if has_measure { return measure_factor, true }
	return 0, false
}

detect_unit_scales :: proc(f: ^p21.File) -> (length_scale_mm: f64, angle_scale_rad: f64) {
	length_scale_mm = 1.0
	angle_scale_rad = 1.0
	if f == nil {
		return length_scale_mm, angle_scale_rad
	}
	found_len := false
	found_ang := false

	// Prefer explicit GLOBAL_UNIT_ASSIGNED_CONTEXT so conversion-based units (inches, degrees)
	// take precedence over underlying SI unit definitions.
	for &ent in f.entities {
		if !ent.is_complex { continue }
		if !span_in_bounds(ent.parts, len(f.complex_parts)) { continue }
		for part in f.complex_parts[ent.parts.offset:ent.parts.offset + ent.parts.count] {
			if part.type_name != "GLOBAL_UNIT_ASSIGNED_CONTEXT" { continue }
			pa := p21.parse_args(part.args_raw, context.temp_allocator)
			args, ok_args := top_args(&pa)
			if !ok_args || len(args) < 1 {
				p21.parsed_args_destroy(&pa)
				continue
			}
			units, ok_units := list_slice(pa.values[:], args[0])
			if !ok_units {
				p21.parsed_args_destroy(&pa)
				continue
			}
			for uv in units {
				if uv.kind != .Ref { continue }
				if !found_len {
					if ls, ok_l := resolve_unit_scale(f, uv.ref_id, false); ok_l {
						length_scale_mm = ls
						found_len = true
					}
				}
				if !found_ang {
					if as, ok_a := resolve_unit_scale(f, uv.ref_id, true); ok_a {
						angle_scale_rad = as
						found_ang = true
					}
				}
			}
			p21.parsed_args_destroy(&pa)
			if found_len && found_ang {
				return length_scale_mm, angle_scale_rad
			}
		}
	}

	if !found_len {
		for &ent in f.entities {
			if !ent.is_complex { continue }
			if !span_in_bounds(ent.parts, len(f.complex_parts)) { continue }
			for part in f.complex_parts[ent.parts.offset:ent.parts.offset + ent.parts.count] {
				// A bare SI_UNIT is `SI_UNIT(prefix, .METRE.)`; require an actual length unit.
				if part.type_name != "SI_UNIT" { continue }
				if !strings.contains(part.args_raw, ".METRE.") { continue }
				if fs, ok_s := si_unit_factor(part.args_raw, false); ok_s {
					length_scale_mm = fs
					found_len = true
					break
				}
			}
			if found_len { break }
		}
	}
	// A non-finite or non-positive scale would corrupt every coordinate; fall back to millimetres.
	if !(length_scale_mm > 0) || !is_finite_val(length_scale_mm) {
		length_scale_mm = 1.0
	}
	if !(angle_scale_rad > 0) || !is_finite_val(angle_scale_rad) {
		angle_scale_rad = 1.0
	}
	return length_scale_mm, angle_scale_rad
}

detect_length_scale_mm :: proc(f: ^p21.File) -> f64 {
	ls, _ := detect_unit_scales(f)
	if !(ls > 0) || !is_finite_val(ls) {
		return 1.0
	}
	return ls
}

resolve_cartesian_point :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> ([3]f64, bool) {
	if f == nil || !(scale_mm > 0) || !is_finite_val(scale_mm) {
		return {}, false
	}
	ent, found := p21.file_find_entity(f, id)
	if !found || ent.type_name != "CARTESIAN_POINT" {
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	args, ok_args := top_args(&pa)
	if !ok_args || len(args) < 2 {
		return {}, false
	}
	coords, ok_coords := list_slice(pa.values[:], args[1])
	if !ok_coords || len(coords) < 3 {
		return {}, false
	}
	pt: [3]f64
	for i in 0..<3 {
		c, ok_c := value_as_real(coords[i])
		if !ok_c { return {}, false }
		pt[i] = c * scale_mm
		if !is_finite_val(pt[i]) { return {}, false }
	}
	return pt, true
}

// `max_mult` (0 = unchecked) bounds a single knot multiplicity, normally to `degree + 1`.
expand_knots :: proc(
	mults: []p21.Value,
	knots: []p21.Value,
	expected_total: int,
	allocator := context.allocator,
	max_mult := 0,
) -> ([]f64, bool) {
	if expected_total <= 0 || expected_total > SURF_MAX_KNOTS {
		return nil, false
	}
	if len(mults) == 0 || len(mults) != len(knots) {
		return nil, false
	}
	total := 0
	for m in mults {
		mv, ok_m := value_as_int(m)
		if !ok_m || mv <= 0 || mv > expected_total - total {
			return nil, false
		}
		if max_mult > 0 && mv > max_mult {
			return nil, false
		}
		total += mv
	}
	if total != expected_total {
		return nil, false
	}
	out := make([]f64, total, allocator)
	prev: f64
	has_prev := false
	k := 0
	for m, i in mults {
		// Distinct knot values must be finite and strictly increasing before they are expanded.
		val, ok_v := value_as_real(knots[i])
		if !ok_v || math.is_nan(val) || math.is_inf(val, 0) {
			delete(out, allocator)
			return nil, false
		}
		if has_prev && !(val > prev) {
			delete(out, allocator)
			return nil, false
		}
		prev = val
		has_prev = true
		mv, _ := value_as_int(m) // validated above; cannot fail here
		for _ in 0..<mv {
			out[k] = val
			k += 1
		}
	}
	return out, true
}

// Extract a single standalone B_SPLINE_SURFACE_WITH_KNOTS or complex
// (B_SPLINE_SURFACE + B_SPLINE_SURFACE_WITH_KNOTS [+ RATIONAL_B_SPLINE_SURFACE]) entity into nurbs.Surface.
extract_bspline_surface :: proc(
	f: ^p21.File,
	ent: ^p21.Entity,
	scale_mm := 1.0,
	allocator := context.allocator,
) -> (surf: nurbs.Surface, err: string, ok: bool) {
	if f == nil || ent == nil {
		return {}, "nil STEP file or entity", false
	}
	// Reject a bad unit scale before it can reach any control point.
	if !(scale_mm > 0) || !is_finite_val(scale_mm) {
		return {}, fmt.tprintf("B-spline surface requires a positive finite length scale, got %v", scale_mm), false
	}

	// Every parsed argument buffer lives in `args`; a single deferred destroy frees each exactly once.
	// The spans below alias into those buffers, so they must outlive validation and extraction.
	args: [4]p21.Parsed_Args
	n_args := 0
	defer {
		for i in 0..<n_args {
			p21.parsed_args_destroy(&args[i])
		}
	}

	deg_u, deg_v: int
	has_base := false
	has_knots := false
	has_weights := false
	base_values: []p21.Value   // root value buffer of the base (degree + control net) argument set
	weight_values: []p21.Value // root value buffer of the rational weight argument set
	ctrl_rows: []p21.Value
	u_mults, v_mults, u_knots, v_knots: []p21.Value
	weight_rows: []p21.Value

	if !ent.is_complex {
		if ent.type_name != "B_SPLINE_SURFACE_WITH_KNOTS" {
			return {}, "entity is not B_SPLINE_SURFACE_WITH_KNOTS", false
		}
		slot, pushed := push_args(args[:], &n_args, ent.args_raw)
		if !pushed {
			return {}, "B_SPLINE_SURFACE_WITH_KNOTS has no arguments", false
		}
		values := args[slot].values[:]
		// (name, u_deg, v_deg, ctrl_pts_list, surface_form, u_closed, v_closed, self_intersect, u_mults, v_mults, u_knots, v_knots, knot_spec)
		top, ok_top := top_args(&args[slot])
		if !ok_top || len(top) < 12 {
			return {}, "B_SPLINE_SURFACE_WITH_KNOTS has fewer than 12 arguments", false
		}
		du, ok_du := value_as_int(top[1])
		dv, ok_dv := value_as_int(top[2])
		rows, ok_rows := list_slice(values, top[3])
		um, ok_um := list_slice(values, top[8])
		vm, ok_vm := list_slice(values, top[9])
		uk, ok_uk := list_slice(values, top[10])
		vk, ok_vk := list_slice(values, top[11])
		if !ok_du || !ok_dv {
			return {}, "B_SPLINE_SURFACE_WITH_KNOTS degrees must be integers", false
		}
		if !ok_rows || !ok_um || !ok_vm || !ok_uk || !ok_vk {
			return {}, "B_SPLINE_SURFACE_WITH_KNOTS has a malformed control point or knot list", false
		}
		deg_u, deg_v = du, dv
		base_values = values
		ctrl_rows = rows
		u_mults, v_mults, u_knots, v_knots = um, vm, uk, vk
		has_base = true
		has_knots = true
	} else {
		if !span_in_bounds(ent.parts, len(f.complex_parts)) {
			return {}, "complex entity part span out of bounds", false
		}
		parts := f.complex_parts[ent.parts.offset:ent.parts.offset + ent.parts.count]
		for &part in parts {
			switch part.type_name {
			case "B_SPLINE_SURFACE":
				if n_args >= len(args) {
					return {}, "too many B_SPLINE_SURFACE complex parts", false
				}
				slot, pushed := push_args(args[:], &n_args, part.args_raw)
				if !pushed {
					return {}, "complex B_SPLINE_SURFACE has no arguments", false
				}
				values := args[slot].values[:]
				// (u_deg, v_deg, ctrl_pts_list, surface_form, u_closed, v_closed, self_intersect)
				top, ok_top := top_args(&args[slot])
				if !ok_top || len(top) < 3 {
					return {}, "complex B_SPLINE_SURFACE has fewer than 3 arguments", false
				}
				du, ok_du := value_as_int(top[0])
				dv, ok_dv := value_as_int(top[1])
				rows, ok_rows := list_slice(values, top[2])
				if !ok_du || !ok_dv || !ok_rows {
					return {}, "complex B_SPLINE_SURFACE has a malformed degree or control point list", false
				}
				deg_u, deg_v = du, dv
				base_values = values
				ctrl_rows = rows
				has_base = true
			case "B_SPLINE_SURFACE_WITH_KNOTS":
				if n_args >= len(args) {
					return {}, "too many B_SPLINE_SURFACE_WITH_KNOTS complex parts", false
				}
				slot, pushed := push_args(args[:], &n_args, part.args_raw)
				if !pushed {
					return {}, "complex B_SPLINE_SURFACE_WITH_KNOTS has no arguments", false
				}
				values := args[slot].values[:]
				// (u_mults, v_mults, u_knots, v_knots, knot_spec)
				top, ok_top := top_args(&args[slot])
				if !ok_top || len(top) < 4 {
					return {}, "complex B_SPLINE_SURFACE_WITH_KNOTS has fewer than 4 arguments", false
				}
				um, ok_um := list_slice(values, top[0])
				vm, ok_vm := list_slice(values, top[1])
				uk, ok_uk := list_slice(values, top[2])
				vk, ok_vk := list_slice(values, top[3])
				if !ok_um || !ok_vm || !ok_uk || !ok_vk {
					return {}, "complex B_SPLINE_SURFACE_WITH_KNOTS has a malformed knot list", false
				}
				u_mults, v_mults, u_knots, v_knots = um, vm, uk, vk
				has_knots = true
			case "RATIONAL_B_SPLINE_SURFACE":
				if n_args >= len(args) {
					return {}, "too many RATIONAL_B_SPLINE_SURFACE complex parts", false
				}
				slot, pushed := push_args(args[:], &n_args, part.args_raw)
				if !pushed {
					return {}, "complex RATIONAL_B_SPLINE_SURFACE has no arguments", false
				}
				values := args[slot].values[:]
				top, ok_top := top_args(&args[slot])
				if !ok_top || len(top) < 1 {
					return {}, "RATIONAL_B_SPLINE_SURFACE has no weight list", false
				}
				rows, ok_rows := list_slice(values, top[0])
				if !ok_rows || len(rows) == 0 {
					return {}, "RATIONAL_B_SPLINE_SURFACE requires a nonempty weight grid", false
				}
				weight_values = values
				weight_rows = rows
				has_weights = true
			}
		}
	}

	if !has_base || !has_knots {
		return {}, "surface missing B_SPLINE_SURFACE base or knot vectors", false
	}
	if deg_u < 0 || deg_u > nurbs.MAX_DEGREE || deg_v < 0 || deg_v > nurbs.MAX_DEGREE {
		return {}, "invalid B-spline degree", false
	}
	nu := len(ctrl_rows)
	if nu <= deg_u {
		return {}, "insufficient U control points for degree", false
	}
	first_row, ok_first := list_slice(base_values, ctrl_rows[0])
	if !ok_first || len(first_row) <= deg_v {
		return {}, "insufficient V control points for degree", false
	}
	nv := len(first_row)
	if i64(nu) * i64(nv) > i64(SURF_MAX_CTRL_POINTS) {
		return {}, fmt.tprintf("control net %dx%d exceeds the %d control point cap", nu, nv, SURF_MAX_CTRL_POINTS), false
	}
	if has_weights && len(weight_rows) != nu {
		return {}, "rational weight row count mismatch", false
	}
	if len(u_mults) != len(u_knots) || len(v_mults) != len(v_knots) {
		return {}, "provide one multiplicity per distinct knot in each direction", false
	}

	// Everything allocated below is handed to the caller on success; on any failure this frees the partials.
	ku: []f64
	kv: []f64
	ctrl: [][3]f64
	weights: []f64
	cleanup := true
	defer {
		if cleanup {
			delete(ku, allocator)
			delete(kv, allocator)
			delete(ctrl, allocator)
			delete(weights, allocator)
		}
	}

	ku_new, ok_ku := expand_knots(u_mults, u_knots, nu + deg_u + 1, allocator, deg_u + 1)
	if !ok_ku {
		return {}, "invalid U knot/multiplicity list", false
	}
	ku = ku_new
	kv_new, ok_kv := expand_knots(v_mults, v_knots, nv + deg_v + 1, allocator, deg_v + 1)
	if !ok_kv {
		return {}, "invalid V knot/multiplicity list", false
	}
	kv = kv_new
	if !(ku[nu] > ku[deg_u]) || !(kv[nv] > kv[deg_v]) {
		return {}, "empty B-spline parameter domain", false
	}

	ctrl = make([][3]f64, nu * nv, allocator)
	// Control points are shared between adjacent surfaces far more often than they are unique;
	// memoizing the parse per surface avoids re-destroying/re-parsing the same #ref nu*nv times.
	pt_cache: map[u32][3]f64
	defer delete(pt_cache)
	for i in 0..<nu {
		row, ok_row := list_slice(base_values, ctrl_rows[i])
		if !ok_row || len(row) != nv {
			return {}, fmt.tprintf("ragged control net at row %d", i), false
		}
		for j in 0..<nv {
			ref := row[j]
			if ref.kind != .Ref {
				return {}, "control point entry is not a #ref", false
			}
			pt: [3]f64
			if cached, hit := pt_cache[ref.ref_id]; hit {
				pt = cached
			} else {
				resolved, ok_pt := resolve_cartesian_point(f, ref.ref_id, scale_mm)
				if !ok_pt {
					return {}, fmt.tprintf("unresolved CARTESIAN_POINT #%d", ref.ref_id), false
				}
				pt = resolved
				pt_cache[ref.ref_id] = pt
			}
			ctrl[i * nv + j] = pt
		}
	}

	if has_weights {
		weights = make([]f64, nu * nv, allocator)
		for i in 0..<nu {
			wrow, ok_wrow := list_slice(weight_values, weight_rows[i])
			if !ok_wrow || len(wrow) != nv {
				return {}, "rational weight column count mismatch", false
			}
			for j in 0..<nv {
				w, ok_w := value_as_real(wrow[j])
				// A zero or negative weight collapses the rational surface; refuse it.
				if !ok_w || !(w > 0) {
					return {}, "rational weight must be finite and > 0", false
				}
				weights[i * nv + j] = w
			}
		}
	}

	cleanup = false
	return nurbs.Surface{
		deg_u     = deg_u,
		deg_v     = deg_v,
		nu        = nu,
		nv        = nv,
		knots_u   = ku,
		knots_v   = kv,
		ctrl      = ctrl,
		weights   = weights,
		allocator = allocator,
	}, "", true
}
