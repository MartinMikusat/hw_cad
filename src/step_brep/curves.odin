package step_brep

import "core:fmt"
import "core:math"
import p21 "hwcad:step_p21"
import "hwcad:nurbs"

// Role: Extract STEP spline curves, face boundaries and assembly occurrences.
// Wiring: Part 21 spans borrow temporary storage. Returned arrays use the caller's allocator.

step_values :: proc(pa: ^p21.Parsed_Args, span: p21.Span_U32) -> []p21.Value {
	if pa == nil || !span_in_bounds(span, len(pa.values)) {
		return nil
	}
	return pa.values[span.offset:span.offset + span.count]
}

// `is_pcurve` marks a curve that lives in the parametric (u,v) space of a
// surrounding surface. Such control points are UV coordinates, not lengths, so
// they must never receive the file's `length_scale_mm` factor. Passing this flag
// also resolves them at unit scale so no multiply-then-divide rounding is applied.
extract_bspline_curve :: proc(
	f: ^p21.File,
	ent: ^p21.Entity,
	scale_mm := 1.0,
	allocator := context.allocator,
	is_pcurve := false,
) -> (crv: nurbs.Curve, err: string, ok: bool) {
	// Reject a bad unit scale before it can reach any control point.
	if !is_pcurve && (!(scale_mm > 0) || math.is_nan(scale_mm) || math.is_inf(scale_mm, 0)) {
		return {}, fmt.tprintf("B-spline curve requires a positive finite length scale, got %v", scale_mm), false
	}
	base_pa, knot_pa, weights_pa: p21.Parsed_Args
	defer {
		p21.parsed_args_destroy(&base_pa)
		if ent.is_complex {
			p21.parsed_args_destroy(&knot_pa)
		}
		p21.parsed_args_destroy(&weights_pa)
	}
	base, knot_args, weights: []p21.Value
	if ent.is_complex {
		if !span_in_bounds(ent.parts, len(f.complex_parts)) {
			return {}, "complex entity part span out of bounds", false
		}
		for part in f.complex_parts[ent.parts.offset:ent.parts.offset + ent.parts.count] {
			switch part.type_name {
			case "B_SPLINE_CURVE":
				p21.parsed_args_destroy(&base_pa)
				base_pa = p21.parse_args(part.args_raw, context.temp_allocator)
				base = step_values(&base_pa, base_pa.top)
			case "B_SPLINE_CURVE_WITH_KNOTS":
				p21.parsed_args_destroy(&knot_pa)
				knot_pa = p21.parse_args(part.args_raw, context.temp_allocator)
				knot_args = step_values(&knot_pa, knot_pa.top)
			case "RATIONAL_B_SPLINE_CURVE":
				p21.parsed_args_destroy(&weights_pa)
				weights_pa = p21.parse_args(part.args_raw, context.temp_allocator)
				if weights_pa.top.count < 1 || !span_in_bounds(weights_pa.top, len(weights_pa.values)) {
					return {}, "RATIONAL_B_SPLINE_CURVE requires a weight list", false
				}
				list := weights_pa.values[weights_pa.top.offset]
				if list.kind != .List || list.list.count == 0 {
					return {}, "expected a nonempty rational weight list", false
				}
				weights = step_values(&weights_pa, list.list)
			}
		}
	} else {
		if ent.type_name != "B_SPLINE_CURVE_WITH_KNOTS" {
			return {}, "expected B_SPLINE_CURVE_WITH_KNOTS", false
		}
		base_pa = p21.parse_args(ent.args_raw, context.temp_allocator)
		args := step_values(&base_pa, base_pa.top)
		if len(args) < 9 {
			return {}, "B_SPLINE_CURVE_WITH_KNOTS requires nine arguments", false
		}
		base = args[1:6]
		knot_pa = base_pa
		knot_args = args[6:]
	}
	// A complex entity that carries neither B_SPLINE_CURVE nor
	// B_SPLINE_CURVE_WITH_KNOTS leaves both parsed arg sets empty.
	if base_pa.top.count == 0 || knot_pa.top.count == 0 {
		return {}, "missing B_SPLINE_CURVE or B_SPLINE_CURVE_WITH_KNOTS arguments", false
	}
	if len(base) < 5 || len(knot_args) < 3 {
		return {}, "missing B_SPLINE_CURVE or B_SPLINE_CURVE_WITH_KNOTS arguments", false
	}
	if base[0].kind != .Int || base[1].kind != .List {
		return {}, "expected integer curve degree and control point list", false
	}
	degree := int(base[0].int_val)
	points := step_values(&base_pa, base[1].list)
	if degree < 1 || degree > nurbs.MAX_DEGREE || degree >= len(points) {
		return {}, fmt.tprintf("unsupported degree %d for %d control points", degree, len(points)), false
	}
	if len(weights) > 0 && len(weights) != len(points) {
		return {}, "provide one rational weight per control point", false
	}
	if knot_args[0].kind != .List || knot_args[1].kind != .List {
		return {}, "expected curve multiplicity and knot lists", false
	}
	mults := step_values(&knot_pa, knot_args[0].list)
	knots := step_values(&knot_pa, knot_args[1].list)
	if len(mults) != len(knots) || len(knots) < 2 {
		return {}, "provide one multiplicity per distinct curve knot", false
	}
	// Bound the expanded allocation before accepting multiplicities from the file.
	remaining := len(points) + degree + 1
	prev_knot: f64
	for m, i in mults {
		if m.kind != .Int || m.int_val < 1 || m.int_val > i64(degree + 1) {
			return {}, "invalid curve knot multiplicity", false
		}
		remaining -= int(m.int_val)
		kv, kv_ok := value_as_real(knots[i])
		if !kv_ok || math.is_nan(kv) || math.is_inf(kv, 0) || (i > 0 && kv <= prev_knot) {
			return {}, "curve knots must be finite and strictly increasing", false
		}
		prev_knot = kv
	}
	if remaining != 0 {
		return {}, "expanded knot count must equal control point count plus degree plus one", false
	}

	result := nurbs.Curve{degree = degree, allocator = allocator}
	defer {
		if !ok {
			nurbs.curve_destroy(&result)
		}
	}
	expanded, valid := expand_knots(mults, knots, len(points) + degree + 1, allocator)
	if !valid {
		return {}, "invalid curve knot vector", false
	}
	result.knots = expanded
	if expanded[degree] >= expanded[len(points)] {
		return {}, "empty B-spline parameter domain", false
	}
	result.ctrl = make([][3]f64, len(points), allocator)
	// pcurve control points are UV values: resolve them at unit scale so the
	// point never picks up (and then has to divide out) the file's length unit.
	point_scale := 1.0 if is_pcurve else scale_mm
	for &ref, i in points {
		if ref.kind != .Ref {
			return {}, fmt.tprintf("expected CARTESIAN_POINT reference at index %d", i), false
		}
		pt, is_2d, resolved := resolve_cartesian_point_any(f, ref.ref_id, point_scale)
		if !resolved {
			return {}, fmt.tprintf("unresolved CARTESIAN_POINT #%d", ref.ref_id), false
		}
		// Keep 2D UV pcurve control points in their unscaled parametric space.
		if is_2d {
			inv_s := 1.0 if is_pcurve else (1.0 / scale_mm if scale_mm != 0 else 1.0)
			result.ctrl[i] = {pt[0] * inv_s, pt[1] * inv_s, 0.0}
		} else {
			result.ctrl[i] = pt
		}
	}
	if len(weights) > 0 {
		result.weights = make([]f64, len(weights), allocator)
		for &w, i in weights {
			wv, w_ok := value_as_real(w)
			if !w_ok || !(wv > 0) || math.is_nan(wv) || math.is_inf(wv, 0) {
				return {}, fmt.tprintf("expected positive finite weight at index %d", i), false
			}
			result.weights[i] = wv
		}
	}
	crv = result
	ok = true
	return
}

Face_Bound_Info :: struct {
	is_outer:    bool,
	orientation: bool,
	loop_id:     u32,
	edge_count:  int,
}

Face_Info :: struct {
	face_id:    u32,
	surface_id: u32,
	same_sense: bool,
	bounds:     []Face_Bound_Info,
	allocator:  type_of(context.allocator),
}

face_info_destroy :: proc(fi: ^Face_Info) {
	if fi.allocator.procedure != nil {
		delete(fi.bounds, fi.allocator)
	}
	fi^ = {}
}

step_boolean :: proc(v: p21.Value) -> (bool, bool) {
	if v.kind != .Enum {
		return false, false
	}
	return v.str_val == "T", v.str_val == "T" || v.str_val == "F"
}

extract_face_bound :: proc(f: ^p21.File, ref: p21.Value) -> (Face_Bound_Info, bool) {
	if ref.kind != .Ref {
		return {}, false
	}
	bound, found := p21.file_find_entity(f, ref.ref_id)
	if !found || (bound.type_name != "FACE_OUTER_BOUND" && bound.type_name != "FACE_BOUND") {
		return {}, false
	}
	pa := p21.parse_args(bound.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	args := step_values(&pa, pa.top)
	if len(args) < 3 || args[1].kind != .Ref {
		return {}, false
	}
	orientation, valid := step_boolean(args[2])
	loop, resolved := p21.file_find_entity(f, args[1].ref_id)
	if !valid || !resolved {
		return {}, false
	}
	info := Face_Bound_Info{
		is_outer    = bound.type_name == "FACE_OUTER_BOUND",
		orientation = orientation,
		loop_id     = loop.id,
	}
	loop_pa := p21.parse_args(loop.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&loop_pa)
	fields := step_values(&loop_pa, loop_pa.top)
	if len(fields) < 2 {
		return {}, false
	}
	// A face can also close at a single vertex, as in the NIST PMI fixture.
	if loop.type_name == "VERTEX_LOOP" {
		return info, fields[1].kind == .Ref
	}
	if loop.type_name != "EDGE_LOOP" || fields[1].kind != .List || fields[1].list.count == 0 {
		return {}, false
	}
	for edge_ref in step_values(&loop_pa, fields[1].list) {
		if edge_ref.kind != .Ref {
			return {}, false
		}
		edge, exists := p21.file_find_entity(f, edge_ref.ref_id)
		if !exists || edge.type_name != "ORIENTED_EDGE" {
			return {}, false
		}
		info.edge_count += 1
	}
	return info, true
}

extract_face_topology :: proc(
	f: ^p21.File,
	ent: ^p21.Entity,
	allocator := context.allocator,
) -> (fi: Face_Info, ok: bool) {
	if ent.type_name != "ADVANCED_FACE" {
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	args := step_values(&pa, pa.top)
	if len(args) < 4 || args[1].kind != .List || args[1].list.count == 0 || args[2].kind != .Ref {
		return {}, false
	}
	sense, valid := step_boolean(args[3])
	_, found := p21.file_find_entity(f, args[2].ref_id)
	if !valid || !found {
		return {}, false
	}
	refs := step_values(&pa, args[1].list)
	if len(refs) == 0 {
		return {}, false
	}
	bounds := make([dynamic]Face_Bound_Info, 0, len(refs), allocator)
	for ref in refs {
		bound, resolved := extract_face_bound(f, ref)
		if !resolved {
			continue
		}
		append(&bounds, bound)
	}
	if len(bounds) == 0 {
		delete(bounds)
		return {}, false
	}
	return Face_Info{
		face_id    = ent.id,
		surface_id = args[2].ref_id,
		same_sense = sense,
		bounds     = bounds[:],
		allocator  = allocator,
	}, true
}

Assembly_Instance :: struct {
	occ_id:      u32,
	name:        string, // Borrows the Part 21 source buffer.
	relating_pd: u32,
	related_pd:  u32,
}

// The caller owns the slice. Occurrence links contain no lengths to scale.
extract_assembly_transforms :: proc(
	f: ^p21.File,
	scale_mm := 1.0,
	allocator := context.allocator,
) -> []Assembly_Instance {
	_ = scale_mm
	instances := make([dynamic]Assembly_Instance, 0, 64, allocator)
	for &ent in f.entities {
		if ent.type_name != "NEXT_ASSEMBLY_USAGE_OCCURRENCE" {
			continue
		}
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&pa)
		args := step_values(&pa, pa.top)
		if len(args) < 5 || (args[1].kind != .String && args[1].kind != .Null) || args[3].kind != .Ref || args[4].kind != .Ref {
			continue
		}
		name := args[1].str_val if args[1].kind == .String else ""
		append(&instances, Assembly_Instance{
			occ_id      = ent.id,
			name        = name,
			relating_pd = args[3].ref_id,
			related_pd  = args[4].ref_id,
		})
	}
	return instances[:]
}
