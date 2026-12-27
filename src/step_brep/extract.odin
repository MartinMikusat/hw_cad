package step_brep

import "core:fmt"
import "core:strings"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

// Role: Semantic STEP AP203/AP214/AP242 extractor built on src/step_p21 and src/nurbs.
// Wiring: Extracts unit scale, topology counts, analytic surface counts, and full rational/non-rational NURBS surfaces.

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

summarize :: proc(f: ^p21.File) -> Summary {
	len_s, ang_s := detect_unit_scales(f)
	s := Summary{length_scale_mm = len_s, angle_scale_rad = ang_s}
	for ent in f.entities {
		if ent.is_complex {
			for i := u32(0); i < ent.parts.count; i += 1 {
				tname := f.complex_parts[ent.parts.offset + i].type_name
				if tname == "B_SPLINE_SURFACE" || tname == "B_SPLINE_SURFACE_WITH_KNOTS" {
					s.bspline_surfs += 1
					break
				}
			}
			for i := u32(0); i < ent.parts.count; i += 1 {
				tname := f.complex_parts[ent.parts.offset + i].type_name
				if tname == "B_SPLINE_CURVE" || tname == "B_SPLINE_CURVE_WITH_KNOTS" {
					s.bspline_curves += 1
					break
				}
			}
			continue
		}
		switch ent.type_name {
		case "ADVANCED_FACE":                 s.advanced_faces += 1
		case "CLOSED_SHELL":                  s.closed_shells += 1
		case "OPEN_SHELL":                    s.open_shells += 1
		case "MANIFOLD_SOLID_BREP":           s.manifold_solids += 1
		case "NEXT_ASSEMBLY_USAGE_OCCURRENCE": s.occurrences += 1
		case "PLANE":                         s.planes += 1
		case "CYLINDRICAL_SURFACE":           s.cylinders += 1
		case "CONICAL_SURFACE":               s.cones += 1
		case "SPHERICAL_SURFACE":             s.spheres += 1
		case "TOROIDAL_SURFACE":              s.tori += 1
		case "B_SPLINE_SURFACE_WITH_KNOTS":   s.bspline_surfs += 1
		case "B_SPLINE_CURVE_WITH_KNOTS":     s.bspline_curves += 1
		}
	}
	return s
}

si_unit_factor :: proc(args_raw: string, is_angle: bool) -> (f64, bool) {
	if is_angle {
		if strings.contains(args_raw, ".RADIAN.") {
			return 1.0, true
		}
		return 0, false
	}
	if strings.contains(args_raw, ".METRE.") {
		if strings.contains(args_raw, ".MILLI.") { return 1.0, true }
		if strings.contains(args_raw, ".CENTI.") { return 10.0, true }
		if strings.contains(args_raw, ".MICRO.") { return 0.001, true }
		return 1000.0, true
	}
	return 0, false
}

resolve_unit_scale :: proc(f: ^p21.File, id: u32, is_angle: bool, depth := 0) -> (f64, bool) {
	if depth > 8 { return 0, false }
	ent, ok := p21.file_find_entity(f, id)
	if !ok { return 0, false }

	if !ent.is_complex {
		if (is_angle && ent.type_name == "PLANE_ANGLE_MEASURE_WITH_UNIT") ||
		   (!is_angle && ent.type_name == "LENGTH_MEASURE_WITH_UNIT") {
			pa := p21.parse_args(ent.args_raw, context.temp_allocator)
			if pa.top.count < 2 || pa.values[pa.top.offset + 1].kind != .Ref {
				return 0, false
			}
			mv := pa.values[pa.top.offset]
			factor := mv.real_val
			if mv.kind == .Typed {
				if mv.list.count >= 1 {
					factor = pa.values[mv.list.offset].real_val
				} else {
					factor = 0
				}
			}
			if !(factor > 0) { return 0, false }
			base_s, base_ok := resolve_unit_scale(f, pa.values[pa.top.offset + 1].ref_id, is_angle, depth + 1)
			if !base_ok { return 0, false }
			return factor * base_s, true
		}
		return 0, false
	}

	has_kind := false
	conv_ref: u32 = 0
	si_factor: f64 = 0
	has_si := false
	for i := u32(0); i < ent.parts.count; i += 1 {
		part := &f.complex_parts[ent.parts.offset + i]
		if (is_angle && part.type_name == "PLANE_ANGLE_UNIT") ||
		   (!is_angle && part.type_name == "LENGTH_UNIT") {
			has_kind = true
		} else if part.type_name == "CONVERSION_BASED_UNIT" {
			pa := p21.parse_args(part.args_raw, context.temp_allocator)
			if pa.top.count >= 2 && pa.values[pa.top.offset + 1].kind == .Ref {
				conv_ref = pa.values[pa.top.offset + 1].ref_id
			}
		} else if part.type_name == "SI_UNIT" {
			if fs, fok := si_unit_factor(part.args_raw, is_angle); fok {
				si_factor = fs
				has_si = true
			}
		}
	}
	if !has_kind { return 0, false }
	if conv_ref != 0 {
		return resolve_unit_scale(f, conv_ref, is_angle, depth + 1)
	}
	if has_si {
		return si_factor, true
	}
	return 0, false
}

detect_unit_scales :: proc(f: ^p21.File) -> (length_scale_mm: f64, angle_scale_rad: f64) {
	length_scale_mm = 1.0
	angle_scale_rad = 1.0
	found_len := false
	found_ang := false

	// Prefer explicit GLOBAL_UNIT_ASSIGNED_CONTEXT so conversion-based units (inches, degrees)
	// take precedence over underlying SI unit definitions.
	for &ent in f.entities {
		if !ent.is_complex { continue }
		for i := u32(0); i < ent.parts.count; i += 1 {
			part := &f.complex_parts[ent.parts.offset + i]
			if part.type_name != "GLOBAL_UNIT_ASSIGNED_CONTEXT" { continue }
			pa := p21.parse_args(part.args_raw, context.temp_allocator)
			if pa.top.count < 1 || pa.values[pa.top.offset].kind != .List { continue }
			ul := pa.values[pa.top.offset].list
			for j := u32(0); j < ul.count; j += 1 {
				uv := pa.values[ul.offset + j]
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
			if found_len && found_ang {
				return length_scale_mm, angle_scale_rad
			}
		}
	}

	if !found_len {
		for &ent in f.entities {
			if !ent.is_complex { continue }
			for i := u32(0); i < ent.parts.count; i += 1 {
				part := &f.complex_parts[ent.parts.offset + i]
				if part.type_name == "SI_UNIT" {
					if fs, ok_s := si_unit_factor(part.args_raw, false); ok_s {
						length_scale_mm = fs
						found_len = true
						break
					}
				}
			}
			if found_len { break }
		}
	}
	return length_scale_mm, angle_scale_rad
}

detect_length_scale_mm :: proc(f: ^p21.File) -> f64 {
	ls, _ := detect_unit_scales(f)
	return ls
}

resolve_cartesian_point :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> ([3]f64, bool) {
	ent, ok := p21.file_find_entity(f, id)
	if !ok || ent.type_name != "CARTESIAN_POINT" {
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	if pa.top.count < 2 {
		return {}, false
	}
	list := pa.values[pa.top.offset + 1]
	if list.kind != .List || list.list.count < 3 {
		return {}, false
	}
	return {
		pa.values[list.list.offset + 0].real_val * scale_mm,
		pa.values[list.list.offset + 1].real_val * scale_mm,
		pa.values[list.list.offset + 2].real_val * scale_mm,
	}, true
}

expand_knots :: proc(mults: []p21.Value, knots: []p21.Value, expected_total: int, allocator := context.allocator) -> ([]f64, bool) {
	if expected_total <= 0 || len(mults) == 0 || len(mults) != len(knots) {
		return nil, false
	}
	total := 0
	for &m in mults {
		if m.kind != .Int || m.int_val <= 0 || m.int_val > i64(expected_total - total) {
			return nil, false
		}
		total += int(m.int_val)
	}
	if total != expected_total {
		return nil, false
	}
	out := make([]f64, total, allocator)
	k := 0
	prev := -1e308
	for &m, i in mults {
		kv := &knots[i]
		if kv.kind != .Real && kv.kind != .Int {
			delete(out, allocator)
			return nil, false
		}
		val := kv.real_val
		if val != val || val * 0.0 != 0.0 || val < prev {
			delete(out, allocator)
			return nil, false
		}
		prev = val
		for _ in 0..<m.int_val {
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
	deg_u, deg_v: int
	ctrl_rows_pa: p21.Parsed_Args
	ctrl_span: p21.Span_U32
	u_mults_pa, u_knots_pa, v_mults_pa, v_knots_pa: p21.Parsed_Args
	u_mults_sp, u_knots_sp, v_mults_sp, v_knots_sp: p21.Span_U32
	weights_pa: p21.Parsed_Args
	has_base := false
	has_knots := false
	has_weights := false

	if !ent.is_complex {
		if ent.type_name != "B_SPLINE_SURFACE_WITH_KNOTS" {
			return {}, "entity is not B_SPLINE_SURFACE_WITH_KNOTS", false
		}
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		// (name, u_deg, v_deg, ctrl_pts_list, surface_form, u_closed, v_closed, self_intersect, u_mults, v_mults, u_knots, v_knots, knot_spec)
		if pa.top.count < 12 {
			return {}, "B_SPLINE_SURFACE_WITH_KNOTS has fewer than 12 arguments", false
		}
		deg_u = int(pa.values[pa.top.offset + 1].int_val)
		deg_v = int(pa.values[pa.top.offset + 2].int_val)
		ctrl_rows_pa = pa
		ctrl_span = pa.values[pa.top.offset + 3].list
		u_mults_pa = pa; u_mults_sp = pa.values[pa.top.offset + 8].list
		v_mults_pa = pa; v_mults_sp = pa.values[pa.top.offset + 9].list
		u_knots_pa = pa; u_knots_sp = pa.values[pa.top.offset + 10].list
		v_knots_pa = pa; v_knots_sp = pa.values[pa.top.offset + 11].list
		has_base = true
		has_knots = true
	} else {
		for i := u32(0); i < ent.parts.count; i += 1 {
			part := f.complex_parts[ent.parts.offset + i]
			switch part.type_name {
			case "B_SPLINE_SURFACE":
				pa := p21.parse_args(part.args_raw, context.temp_allocator)
				// (u_deg, v_deg, ctrl_pts_list, surface_form, u_closed, v_closed, self_intersect)
				if pa.top.count < 3 {
					return {}, "complex B_SPLINE_SURFACE has fewer than 3 arguments", false
				}
				deg_u = int(pa.values[pa.top.offset + 0].int_val)
				deg_v = int(pa.values[pa.top.offset + 1].int_val)
				ctrl_rows_pa = pa
				ctrl_span = pa.values[pa.top.offset + 2].list
				has_base = true
			case "B_SPLINE_SURFACE_WITH_KNOTS":
				pa := p21.parse_args(part.args_raw, context.temp_allocator)
				// (u_mults, v_mults, u_knots, v_knots, knot_spec)
				if pa.top.count < 4 {
					return {}, "complex B_SPLINE_SURFACE_WITH_KNOTS has fewer than 4 arguments", false
				}
				u_mults_pa = pa; u_mults_sp = pa.values[pa.top.offset + 0].list
				v_mults_pa = pa; v_mults_sp = pa.values[pa.top.offset + 1].list
				u_knots_pa = pa; u_knots_sp = pa.values[pa.top.offset + 2].list
				v_knots_pa = pa; v_knots_sp = pa.values[pa.top.offset + 3].list
				has_knots = true
			case "RATIONAL_B_SPLINE_SURFACE":
				weights_pa = p21.parse_args(part.args_raw, context.temp_allocator)
				has_weights = true
			}
		}
	}

	if !has_base || !has_knots {
		return {}, "surface missing B_SPLINE_SURFACE base or knot vectors", false
	}

	nu := int(ctrl_span.count)
	if deg_u < 0 || deg_u > nurbs.MAX_DEGREE || deg_v < 0 || deg_v > nurbs.MAX_DEGREE {
		return {}, "invalid B-spline degree", false
	}
	if nu <= deg_u {
		return {}, "insufficient U control points for degree", false
	}
	first_row := &ctrl_rows_pa.values[ctrl_span.offset]
	if first_row.kind != .List || int(first_row.list.count) <= deg_v {
		return {}, "insufficient V control points for degree", false
	}
	nv := int(first_row.list.count)

	expected_ku := nu + deg_u + 1
	expected_kv := nv + deg_v + 1
	ku, ok_ku := expand_knots(
		u_mults_pa.values[u_mults_sp.offset:u_mults_sp.offset + u_mults_sp.count],
		u_knots_pa.values[u_knots_sp.offset:u_knots_sp.offset + u_knots_sp.count],
		expected_ku,
		allocator,
	)
	if !ok_ku {
		return {}, "invalid U knot/multiplicity list", false
	}
	kv, ok_kv := expand_knots(
		v_mults_pa.values[v_mults_sp.offset:v_mults_sp.offset + v_mults_sp.count],
		v_knots_pa.values[v_knots_sp.offset:v_knots_sp.offset + v_knots_sp.count],
		expected_kv,
		allocator,
	)
	if !ok_kv {
		delete(ku, allocator)
		return {}, "invalid V knot/multiplicity list", false
	}
	if !(ku[nu] > ku[deg_u]) || !(kv[nv] > kv[deg_v]) {
		delete(ku, allocator); delete(kv, allocator)
		return {}, "empty B-spline parameter domain", false
	}

	ctrl := make([][3]f64, nu * nv, allocator)
	for i := 0; i < nu; i += 1 {
		row := ctrl_rows_pa.values[int(ctrl_span.offset) + i]
		if row.kind != .List || int(row.list.count) != nv {
			delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator)
			return {}, fmt.tprintf("ragged control net at row %d", i), false
		}
		for j := 0; j < nv; j += 1 {
			ref := ctrl_rows_pa.values[int(row.list.offset) + j]
			if ref.kind != .Ref {
				delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator)
				return {}, "control point entry is not a #ref", false
			}
			pt, ok_pt := resolve_cartesian_point(f, ref.ref_id, scale_mm)
			if !ok_pt {
				delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator)
				return {}, fmt.tprintf("unresolved CARTESIAN_POINT #%d", ref.ref_id), false
			}
			ctrl[i * nv + j] = pt
		}
	}

	var_weights: []f64
	if has_weights {
		if weights_pa.top.count < 1 || weights_pa.values[weights_pa.top.offset].kind != .List {
			delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator)
			return {}, "RATIONAL_B_SPLINE_SURFACE missing weight grid", false
		}
		wrows := weights_pa.values[weights_pa.top.offset].list
		if int(wrows.count) != nu {
			delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator)
			return {}, "rational weight row count mismatch", false
		}
		var_weights = make([]f64, nu * nv, allocator)
		for i := 0; i < nu; i += 1 {
			wrow := &weights_pa.values[int(wrows.offset) + i]
			if wrow.kind != .List || int(wrow.list.count) != nv {
				delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator); delete(var_weights, allocator)
				return {}, "rational weight column count mismatch", false
			}
			for j := 0; j < nv; j += 1 {
				wv := &weights_pa.values[int(wrow.list.offset) + j]
				w := wv.real_val
				if (wv.kind != .Real && wv.kind != .Int) || !(w > 0) || w * 0.0 != 0.0 {
					delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator); delete(var_weights, allocator)
					return {}, "rational weight must be finite and > 0", false
				}
				var_weights[i * nv + j] = w
			}
		}
	}

	return nurbs.Surface{
		deg_u     = deg_u,
		deg_v     = deg_v,
		nu        = nu,
		nv        = nv,
		knots_u   = ku,
		knots_v   = kv,
		ctrl      = ctrl,
		weights   = var_weights,
		allocator = allocator,
	}, "", true
}
