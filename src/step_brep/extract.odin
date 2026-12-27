package step_brep

import "core:fmt"
import "core:strings"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

// Role: Semantic STEP AP203/AP214/AP242 extractor built on src/step_p21 and src/nurbs.
// Wiring: Extracts unit scale, topology counts, analytic surface counts, and full rational/non-rational NURBS surfaces.

Summary :: struct {
	length_scale_mm: f64, // Multiplier converting STEP file coordinates to millimeters (default 1.0)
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
	s := Summary{length_scale_mm = detect_length_scale_mm(f)}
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

detect_length_scale_mm :: proc(f: ^p21.File) -> f64 {
	for ent in f.entities {
		if !ent.is_complex { continue }
		for i := u32(0); i < ent.parts.count; i += 1 {
			part := f.complex_parts[ent.parts.offset + i]
			if part.type_name == "SI_UNIT" {
				if strings.contains(part.args_raw, ".METRE.") {
					if strings.contains(part.args_raw, ".MILLI.") {
						return 1.0
					}
					if strings.contains(part.args_raw, ".CENTI.") {
						return 10.0
					}
					if strings.contains(part.args_raw, ".MICRO.") {
						return 0.001
					}
					return 1000.0
				}
			}
		}
	}
	return 1.0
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

expand_knots :: proc(mults: []p21.Value, knots: []p21.Value, allocator := context.allocator) -> ([]f64, bool) {
	if len(mults) == 0 || len(mults) != len(knots) {
		return nil, false
	}
	total := 0
	for m in mults {
		if m.int_val <= 0 { return nil, false }
		total += int(m.int_val)
	}
	out := make([]f64, total, allocator)
	k := 0
	for m, i in mults {
		val := knots[i].real_val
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
	if nu == 0 {
		return {}, "empty U control-point list", false
	}
	first_row := ctrl_rows_pa.values[ctrl_span.offset]
	if first_row.kind != .List || first_row.list.count == 0 {
		return {}, "empty V control-point row", false
	}
	nv := int(first_row.list.count)

	ku, ok_ku := expand_knots(
		u_mults_pa.values[u_mults_sp.offset:u_mults_sp.offset + u_mults_sp.count],
		u_knots_pa.values[u_knots_sp.offset:u_knots_sp.offset + u_knots_sp.count],
		allocator,
	)
	if !ok_ku {
		return {}, "invalid U knot/multiplicity list", false
	}
	kv, ok_kv := expand_knots(
		v_mults_pa.values[v_mults_sp.offset:v_mults_sp.offset + v_mults_sp.count],
		v_knots_pa.values[v_knots_sp.offset:v_knots_sp.offset + v_knots_sp.count],
		allocator,
	)
	if !ok_kv {
		delete(ku, allocator)
		return {}, "invalid V knot/multiplicity list", false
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
	if has_weights && weights_pa.top.count >= 1 && weights_pa.values[weights_pa.top.offset].kind == .List {
		wrows := weights_pa.values[weights_pa.top.offset].list
		if int(wrows.count) != nu {
			delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator)
			return {}, "rational weight row count mismatch", false
		}
		var_weights = make([]f64, nu * nv, allocator)
		for i := 0; i < nu; i += 1 {
			wrow := weights_pa.values[int(wrows.offset) + i]
			if wrow.kind != .List || int(wrow.list.count) != nv {
				delete(ku, allocator); delete(kv, allocator); delete(ctrl, allocator); delete(var_weights, allocator)
				return {}, "rational weight column count mismatch", false
			}
			for j := 0; j < nv; j += 1 {
				var_weights[i * nv + j] = weights_pa.values[int(wrow.list.offset) + j].real_val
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
