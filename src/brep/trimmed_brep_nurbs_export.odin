package brep

import "core:math"
import "core:strings"
import "hwcad:nurbs"

// Role: Export a freeform nurbs.Surface patch as lossless ISO 10303-21 AP242
//       B_SPLINE_SURFACE_WITH_KNOTS (or complex RATIONAL_B_SPLINE_SURFACE when
//       weighted) wrapped in an ADVANCED_FACE / OPEN_SHELL / SHELL_BASED_SURFACE_MODEL.
// Wiring: Completes lossless AP242 STEP export for both analytic and freeform NURBS
//         patches inside hw_cad. Caller owns the returned string (delete with allocator).

@(private = "file")
tbnx_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbnx_compress_knots :: proc(knots: []f64, max_mult: int, mults: ^[dynamic]int, uniq: ^[dynamic]f64) -> bool {
	if len(knots) == 0 {
		return false
	}
	span := math.abs(knots[len(knots) - 1] - knots[0])
	// Match step_ap242_write_real's %.9g print quantum so distinct knots never print identically.
	tol := max(1e-9, span * 1e-9)
	cur := knots[0]
	count := 1
	for i := 1; i < len(knots); i += 1 {
		if math.abs(knots[i] - cur) <= tol {
			count += 1
		} else {
			if count > max_mult {
				return false
			}
			append(uniq, cur)
			append(mults, count)
			cur = knots[i]
			count = 1
		}
	}
	if count > max_mult {
		return false
	}
	append(uniq, cur)
	append(mults, count)
	return true
}

@(private = "file")
tbnx_write_int_list :: proc(sb: ^strings.Builder, vals: []int) {
	strings.write_byte(sb, '(')
	for v, i in vals {
		if i > 0 {
			strings.write_byte(sb, ',')
		}
		step_ap242_write_u32(sb, u32(v))
	}
	strings.write_byte(sb, ')')
}

@(private = "file")
tbnx_write_real_list :: proc(sb: ^strings.Builder, vals: []f64) {
	strings.write_byte(sb, '(')
	for v, i in vals {
		if i > 0 {
			strings.write_byte(sb, ',')
		}
		step_ap242_write_real(sb, v)
	}
	strings.write_byte(sb, ')')
}

@(private = "file")
tbnx_cartesian :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CARTESIAN_POINT('',")
	step_ap242_write_vec3(sb, p)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbnx_line_edge :: proc(sb: ^strings.Builder, next_id: ^u32, v0, v1: u32, p0, p1: [3]f64) -> u32 {
	d := [3]f64{p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]}
	length := math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
	dir := [3]f64{1, 0, 0}
	if length > 1e-12 {
		dir = {d[0] / length, d[1] / length, d[2] / length}
	} else {
		length = 1.0
	}
	cp := tbnx_cartesian(sb, next_id, p0)
	did := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "DIRECTION('',")
	step_ap242_write_vec3(sb, dir)
	strings.write_string(sb, ");\n")
	vid := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "VECTOR('',")
	step_ap242_write_ref(sb, did)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, length)
	strings.write_string(sb, ");\n")
	lid := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "LINE('',")
	step_ap242_write_ref(sb, cp)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, vid)
	strings.write_string(sb, ");\n")
	eid := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "EDGE_CURVE('',")
	step_ap242_write_ref(sb, v0)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, v1)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, lid)
	strings.write_string(sb, ",.T.);\n")
	return eid
}

export_nurbs_patch_step :: proc(
	name: string,
	surf: ^nurbs.Surface,
	allocator := context.allocator,
) -> (step: string, ok: bool) {
	if surf == nil {
		return "", false
	}
	if surf.deg_u < 1 || surf.deg_v < 1 || surf.deg_u > nurbs.MAX_DEGREE || surf.deg_v > nurbs.MAX_DEGREE ||
	   surf.nu <= surf.deg_u || surf.nv <= surf.deg_v {
		return "", false
	}
	total_ctrl := surf.nu * surf.nv
	if len(surf.ctrl) != total_ctrl {
		return "", false
	}
	if len(surf.knots_u) != surf.nu + surf.deg_u + 1 || len(surf.knots_v) != surf.nv + surf.deg_v + 1 {
		return "", false
	}
	for p in surf.ctrl {
		if !tbnx_finite(p[0]) || !tbnx_finite(p[1]) || !tbnx_finite(p[2]) {
			return "", false
		}
	}
	for k, i in surf.knots_u {
		if !tbnx_finite(k) || (i > 0 && k < surf.knots_u[i - 1]) {
			return "", false
		}
	}
	for k, i in surf.knots_v {
		if !tbnx_finite(k) || (i > 0 && k < surf.knots_v[i - 1]) {
			return "", false
		}
	}
	rational := false
	if len(surf.weights) > 0 {
		if len(surf.weights) != total_ctrl {
			return "", false
		}
		for w in surf.weights {
			if !tbnx_finite(w) || !(w > 0) {
				return "", false
			}
			if math.abs(w - 1.0) > 1e-12 {
				rational = true
			}
		}
	}

	u_mults := make([dynamic]int, 0, min(len(surf.knots_u), 16), context.temp_allocator)
	u_uniq := make([dynamic]f64, 0, min(len(surf.knots_u), 16), context.temp_allocator)
	v_mults := make([dynamic]int, 0, min(len(surf.knots_v), 16), context.temp_allocator)
	v_uniq := make([dynamic]f64, 0, min(len(surf.knots_v), 16), context.temp_allocator)
	if !tbnx_compress_knots(surf.knots_u, surf.deg_u + 1, &u_mults, &u_uniq) ||
	   !tbnx_compress_knots(surf.knots_v, surf.deg_v + 1, &v_mults, &v_uniq) {
		return "", false
	}

	// Evaluate and validate the four patch corners before allocating the output builder.
	u0 := surf.knots_u[surf.deg_u]
	u1 := surf.knots_u[surf.nu]
	v0 := surf.knots_v[surf.deg_v]
	v1 := surf.knots_v[surf.nv]
	s00, e00 := nurbs.surface_eval_sample(surf, u0, v0)
	s10, e10 := nurbs.surface_eval_sample(surf, u1, v0)
	s11, e11 := nurbs.surface_eval_sample(surf, u1, v1)
	s01, e01 := nurbs.surface_eval_sample(surf, u0, v1)
	if e00 != .None || e10 != .None || e11 != .None || e01 != .None {
		return "", false
	}
	corners := [4][3]f64{s00.pos, s10.pos, s11.pos, s01.pos}
	for c in corners {
		if !tbnx_finite(c[0]) || !tbnx_finite(c[1]) || !tbnx_finite(c[2]) {
			return "", false
		}
	}
	for i in 0 ..< 4 {
		j := (i + 1) % 4
		dx := corners[j][0] - corners[i][0]
		dy := corners[j][1] - corners[i][1]
		dz := corners[j][2] - corners[i][2]
		if dx*dx + dy*dy + dz*dz <= 1e-24 {
			return "", false // Reject closed/singular patches with collapsed corner edges.
		}
	}

	part := name if len(name) > 0 else "hw_cad_nurbs"
	init_cap := max(2048, 1024 + total_ctrl * 96)
	sb := strings.builder_make_len_cap(0, init_cap, allocator)
	next_id := u32(0)
	strings.write_string(&sb, "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('hw_cad AP242 NURBS patch'),'2;1');\n")
	strings.write_string(&sb, "FILE_NAME('")
	step_ap242_write_escaped_body(&sb, part)
	strings.write_string(&sb, ".step',")
	step_ap242_write_escaped(&sb, STEP_AP242_TIMESTAMP)
	strings.write_string(&sb, ",(''),(''),'hw_cad','hw_cad_nurbs_export','');\n")
	strings.write_string(&sb, "FILE_SCHEMA(('")
	strings.write_string(&sb, STEP_AP242_SCHEMA)
	strings.write_string(&sb, "'));\nENDSEC;\nDATA;\n")
	if !step_ap242_write_preamble(&sb, part, &next_id) {
		strings.builder_destroy(&sb)
		return "", false
	}
	ctx_id := u32(STEP_AP242_GEOMETRIC_CONTEXT_ID)
	pds_id := u32(STEP_AP242_PRODUCT_DEFINITION_SHAPE_ID)

	// Emit control point CARTESIAN_POINTs in row-major [u][v] order.
	ctrl_ids := make([]u32, total_ctrl, context.temp_allocator)
	for i in 0 ..< total_ctrl {
		ctrl_ids[i] = tbnx_cartesian(&sb, &next_id, surf.ctrl[i])
	}

	// Emit B_SPLINE_SURFACE_WITH_KNOTS (complex with RATIONAL_B_SPLINE_SURFACE when weighted).
	surf_id := next_id
	step_ap242_entity_begin(&sb, &next_id)
	if rational {
		strings.write_string(&sb, "( BOUNDED_SURFACE() B_SPLINE_SURFACE(")
		step_ap242_write_u32(&sb, u32(surf.deg_u))
		strings.write_byte(&sb, ',')
		step_ap242_write_u32(&sb, u32(surf.deg_v))
		strings.write_string(&sb, ",(")
	} else {
		strings.write_string(&sb, "B_SPLINE_SURFACE_WITH_KNOTS('',")
		step_ap242_write_u32(&sb, u32(surf.deg_u))
		strings.write_byte(&sb, ',')
		step_ap242_write_u32(&sb, u32(surf.deg_v))
		strings.write_string(&sb, ",(")
	}
	for iu in 0 ..< surf.nu {
		if iu > 0 {
			strings.write_byte(&sb, ',')
		}
		strings.write_byte(&sb, '(')
		for iv in 0 ..< surf.nv {
			if iv > 0 {
				strings.write_byte(&sb, ',')
			}
			step_ap242_write_ref(&sb, ctrl_ids[iu * surf.nv + iv])
		}
		strings.write_byte(&sb, ')')
	}
	if rational {
		strings.write_string(&sb, "),.UNSPECIFIED.,.F.,.F.,.F.) B_SPLINE_SURFACE_WITH_KNOTS(")
		tbnx_write_int_list(&sb, u_mults[:])
		strings.write_byte(&sb, ',')
		tbnx_write_int_list(&sb, v_mults[:])
		strings.write_byte(&sb, ',')
		tbnx_write_real_list(&sb, u_uniq[:])
		strings.write_byte(&sb, ',')
		tbnx_write_real_list(&sb, v_uniq[:])
		strings.write_string(&sb, ",.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE((")
		for iu in 0 ..< surf.nu {
			if iu > 0 {
				strings.write_byte(&sb, ',')
			}
			strings.write_byte(&sb, '(')
			for iv in 0 ..< surf.nv {
				if iv > 0 {
					strings.write_byte(&sb, ',')
				}
				step_ap242_write_real(&sb, surf.weights[iu * surf.nv + iv])
			}
			strings.write_byte(&sb, ')')
		}
		strings.write_string(&sb, ")) REPRESENTATION_ITEM('') SURFACE() );\n")
	} else {
		strings.write_string(&sb, "),.UNSPECIFIED.,.F.,.F.,.F.,")
		tbnx_write_int_list(&sb, u_mults[:])
		strings.write_byte(&sb, ',')
		tbnx_write_int_list(&sb, v_mults[:])
		strings.write_byte(&sb, ',')
		tbnx_write_real_list(&sb, u_uniq[:])
		strings.write_byte(&sb, ',')
		tbnx_write_real_list(&sb, v_uniq[:])
		strings.write_string(&sb, ",.UNSPECIFIED.);\n")
	}

	// Emit outer boundary loop from the pre-validated four corner surface evaluations.
	vids: [4]u32
	for i in 0 ..< 4 {
		cp := tbnx_cartesian(&sb, &next_id, corners[i])
		vids[i] = next_id
		step_ap242_entity_begin(&sb, &next_id)
		strings.write_string(&sb, "VERTEX_POINT('',")
		step_ap242_write_ref(&sb, cp)
		strings.write_string(&sb, ");\n")
	}
	eids: [4]u32
	for i in 0 ..< 4 {
		j := (i + 1) % 4
		eids[i] = tbnx_line_edge(&sb, &next_id, vids[i], vids[j], corners[i], corners[j])
	}
	oeids: [4]u32
	for i in 0 ..< 4 {
		oeids[i] = next_id
		step_ap242_entity_begin(&sb, &next_id)
		strings.write_string(&sb, "ORIENTED_EDGE('',*,*,")
		step_ap242_write_ref(&sb, eids[i])
		strings.write_string(&sb, ",.T.);\n")
	}
	loop_id := next_id
	step_ap242_entity_begin(&sb, &next_id)
	strings.write_string(&sb, "EDGE_LOOP('',(")
	for i in 0 ..< 4 {
		if i > 0 { strings.write_byte(&sb, ',') }
		step_ap242_write_ref(&sb, oeids[i])
	}
	strings.write_string(&sb, "));\n")
	bound_id := next_id
	step_ap242_entity_begin(&sb, &next_id)
	strings.write_string(&sb, "FACE_OUTER_BOUND('',")
	step_ap242_write_ref(&sb, loop_id)
	strings.write_string(&sb, ",.T.);\n")
	face_id := next_id
	step_ap242_entity_begin(&sb, &next_id)
	strings.write_string(&sb, "ADVANCED_FACE('',(")
	step_ap242_write_ref(&sb, bound_id)
	strings.write_string(&sb, "),")
	step_ap242_write_ref(&sb, surf_id)
	strings.write_string(&sb, ",.T.);\n")
	shell_id := next_id
	step_ap242_entity_begin(&sb, &next_id)
	strings.write_string(&sb, "OPEN_SHELL('',(")
	step_ap242_write_ref(&sb, face_id)
	strings.write_string(&sb, "));\n")
	sbsm_id := next_id
	step_ap242_entity_begin(&sb, &next_id)
	strings.write_string(&sb, "SHELL_BASED_SURFACE_MODEL(")
	step_ap242_write_escaped(&sb, part)
	strings.write_string(&sb, ",(")
	step_ap242_write_ref(&sb, shell_id)
	strings.write_string(&sb, "));\n")
	sr_id := next_id
	step_ap242_entity_begin(&sb, &next_id)
	strings.write_string(&sb, "SHAPE_REPRESENTATION(")
	step_ap242_write_escaped(&sb, part)
	strings.write_string(&sb, ",(")
	step_ap242_write_ref(&sb, sbsm_id)
	strings.write_string(&sb, "),")
	step_ap242_write_ref(&sb, ctx_id)
	strings.write_string(&sb, ");\n")
	step_ap242_entity_begin(&sb, &next_id)
	strings.write_string(&sb, "SHAPE_DEFINITION_REPRESENTATION(")
	step_ap242_write_ref(&sb, pds_id)
	strings.write_byte(&sb, ',')
	step_ap242_write_ref(&sb, sr_id)
	strings.write_string(&sb, ");\nENDSEC;\nEND-ISO-10303-21;\n")

	return strings.to_string(sb), true
}
