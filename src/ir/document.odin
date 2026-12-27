package ir

import "core:fmt"
import "core:math"
import "core:strings"

// Role: Document lifecycle, RPN expression evaluator, provenance tracking, cache hashing, and selector resolution.
// Wiring: Operates strictly over Document's explicit-allocator dynamic arrays (zero hidden global state).

document_init :: proc(doc: ^Document, name: string, tolerance := DEFAULT_TOLERANCE, allocator := context.allocator) {
	doc^ = Document{
		name         = strings.clone(name, allocator),
		tolerance    = tolerance,
		params       = make([dynamic]Param, allocator),
		expr_ops     = make([dynamic]Expr_Op, allocator),
		pts_2d       = make([dynamic][2]f64, allocator),
		sketch_segs  = make([dynamic]Sketch_Seg, allocator),
		sketch_ops   = make([dynamic]Sketch_Op, allocator),
		sketches     = make([dynamic]Sketch, allocator),
		feature_deps = make([dynamic]Feature_Id, allocator),
		features     = make([dynamic]Feature, allocator),
		prov_in_ids  = make([dynamic]Entity_Id, allocator),
		provenance   = make([dynamic]Provenance_Entry, allocator),
		materials    = make([dynamic]Material_Spec, allocator),
		nodes        = make([dynamic]Assembly_Node, allocator),
	}
}

document_destroy :: proc(doc: ^Document) {
	// Each field is freed with the allocator that owns it, so a partially initialized document
	// (some allocators nil) still releases everything it actually allocated.
	if alloc := doc.params.allocator; alloc.procedure != nil {
		delete(doc.name, alloc)
		for p in doc.params {
			delete(p.key, alloc)
			delete(p.str_val, alloc)
			delete(p.unit, alloc)
		}
		delete(doc.params)
	}
	if alloc := doc.expr_ops.allocator; alloc.procedure != nil {
		delete(doc.expr_ops)
	}
	if alloc := doc.pts_2d.allocator; alloc.procedure != nil {
		delete(doc.pts_2d)
	}
	if alloc := doc.sketch_segs.allocator; alloc.procedure != nil {
		delete(doc.sketch_segs)
	}
	if alloc := doc.sketch_ops.allocator; alloc.procedure != nil {
		delete(doc.sketch_ops)
	}
	if alloc := doc.sketches.allocator; alloc.procedure != nil {
		for sk in doc.sketches {
			delete(sk.name, alloc)
		}
		delete(doc.sketches)
	}
	if alloc := doc.feature_deps.allocator; alloc.procedure != nil {
		delete(doc.feature_deps)
	}
	if alloc := doc.features.allocator; alloc.procedure != nil {
		for f in doc.features {
			delete(f.label, alloc)
			delete(f.ref_path, alloc)
		}
		delete(doc.features)
	}
	if alloc := doc.prov_in_ids.allocator; alloc.procedure != nil {
		delete(doc.prov_in_ids)
	}
	if alloc := doc.provenance.allocator; alloc.procedure != nil {
		delete(doc.provenance)
	}
	if alloc := doc.materials.allocator; alloc.procedure != nil {
		for m in doc.materials {
			delete(m.key, alloc)
			delete(m.process_hint, alloc)
		}
		delete(doc.materials)
	}
	if alloc := doc.nodes.allocator; alloc.procedure != nil {
		for n in doc.nodes {
			delete(n.label, alloc)
		}
		delete(doc.nodes)
	}
	doc^ = {}
}

UNSET_F64 :: transmute(f64)u64(0x7ff8_0000_0000_0000)

document_add_param_float :: proc(
	doc: ^Document,
	key: string,
	val: f64,
	min_val := UNSET_F64,
	max_val := UNSET_F64,
	unit := "mm",
) -> (Param_Id, Eval_Error) {
	if math.is_nan(val) || math.is_inf(val, 0) {
		return 0, Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = val,
			message  = fmt.tprintf("param '%s' value must be finite", key),
		}
	}
	// Bounds must be finite when authored (NaN marks "unset"); Inf would silently disable clamping.
	if !math.is_nan(min_val) && math.is_inf(min_val, 0) {
		return 0, Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = min_val,
			message  = fmt.tprintf("param '%s' minimum bound must be finite", key),
		}
	}
	if !math.is_nan(max_val) && math.is_inf(max_val, 0) {
		return 0, Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = max_val,
			message  = fmt.tprintf("param '%s' maximum bound must be finite", key),
		}
	}
	if !math.is_nan(min_val) && !math.is_nan(max_val) && min_val > max_val {
		return 0, Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = min_val,
			limit    = max_val,
			message  = fmt.tprintf("param '%s' minimum %.4f exceeds maximum %.4f %s", key, min_val, max_val, unit),
		}
	}
	// Duplicate keys would make Dense Param_Id resolution ambiguous; reject deterministically.
	for p in doc.params {
		if p.key == key {
			return 0, Eval_Error{
				kind     = .Param_Out_Of_Range,
				measured = val,
				message  = fmt.tprintf("param key '%s' is already defined", key),
			}
		}
	}
	if !math.is_nan(min_val) && val < min_val {
		return 0, Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = val,
			limit    = min_val,
			message  = fmt.tprintf("param '%s' value %.4f is below minimum %.4f %s", key, val, min_val, unit),
		}
	}
	if !math.is_nan(max_val) && val > max_val {
		return 0, Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = val,
			limit    = max_val,
			message  = fmt.tprintf("param '%s' value %.4f exceeds maximum %.4f %s", key, val, max_val, unit),
		}
	}
	alloc := doc.params.allocator
	id := Param_Id(len(doc.params))
	append(&doc.params, Param{
		key       = strings.clone(key, alloc),
		kind      = .Float,
		float_val = val,
		min_val   = min_val,
		max_val   = max_val,
		unit      = strings.clone(unit, alloc),
	})
	return id, {}
}

document_find_param :: proc(doc: ^Document, key: string) -> (Param_Id, bool) {
	for p, i in doc.params {
		if p.key == key {
			return Param_Id(i), true
		}
	}
	return 0, false
}

document_push_expr_ops :: proc(doc: ^Document, ops: []Expr_Op) -> Span_U32 {
	offset := u32(len(doc.expr_ops))
	for op in ops {
		append(&doc.expr_ops, op)
	}
	return Span_U32{offset = offset, count = u32(len(ops))}
}

// Evaluates a linear RPN bytecode span with zero heap allocation (fixed stack of 64 f64 values).
document_eval_expr :: proc(doc: ^Document, span: Span_U32) -> (f64, Eval_Error) {
	stack: [64]f64
	sp := 0
	end := int(span.offset) + int(span.count)
	if span.count == 0 || end > len(doc.expr_ops) {
		return 0, Eval_Error{kind = .Expr_Invalid, message = "expression span is empty or out of bounds"}
	}
	for i := int(span.offset); i < end; i += 1 {
		op := doc.expr_ops[i]
		switch op.kind {
		case .Push_Lit:
			if sp >= len(stack) {
				return 0, Eval_Error{kind = .Expr_Invalid, message = "expression stack overflow"}
			}
			if math.is_nan(op.lit) || math.is_inf(op.lit, 0) {
				return 0, Eval_Error{kind = .Expr_Invalid, measured = op.lit, message = "expression literal must be finite"}
			}
			stack[sp] = op.lit
			sp += 1
		case .Push_Param:
			idx := int(op.param_id)
			if idx < 0 || idx >= len(doc.params) || sp >= len(stack) {
				return 0, Eval_Error{kind = .Expr_Invalid, message = "expression references invalid param"}
			}
			p := &doc.params[idx]
			#partial switch p.kind {
			case .Float:
				stack[sp] = p.float_val
			case .Int:
				stack[sp] = f64(p.int_val)
			case .Bool:
				stack[sp] = 1.0 if p.bool_val else 0.0
			case:
				return 0, Eval_Error{kind = .Expr_Invalid, message = "expression references non-numeric param"}
			}
			sp += 1
		case .Add:
			if sp < 2 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in add"} }
			sp -= 1
			stack[sp - 1] += stack[sp]
		case .Sub:
			if sp < 2 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in sub"} }
			sp -= 1
			stack[sp - 1] -= stack[sp]
		case .Mul:
			if sp < 2 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in mul"} }
			sp -= 1
			stack[sp - 1] *= stack[sp]
		case .Div:
			if sp < 2 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in div"} }
			sp -= 1
			if stack[sp] == 0 {
				return 0, Eval_Error{kind = .Expr_Invalid, message = "division by zero in expression"}
			}
			stack[sp - 1] /= stack[sp]
			if math.is_nan(stack[sp - 1]) || math.is_inf(stack[sp - 1], 0) {
				return 0, Eval_Error{kind = .Expr_Invalid, measured = stack[sp - 1], message = "division produced a non-finite result"}
			}
		case .Neg:
			if sp < 1 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in neg"} }
			stack[sp - 1] = -stack[sp - 1]
		case .Abs:
			if sp < 1 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in abs"} }
			stack[sp - 1] = math.abs(stack[sp - 1])
		case .Min:
			if sp < 2 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in min"} }
			sp -= 1
			stack[sp - 1] = min(stack[sp - 1], stack[sp])
		case .Max:
			if sp < 2 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in max"} }
			sp -= 1
			stack[sp - 1] = max(stack[sp - 1], stack[sp])
		case .Sqrt:
			if sp < 1 || stack[sp - 1] < 0 {
				return 0, Eval_Error{kind = .Expr_Invalid, message = "invalid sqrt operand"}
			}
			stack[sp - 1] = math.sqrt(stack[sp - 1])
		case .Sin:
			if sp < 1 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in sin"} }
			stack[sp - 1] = math.sin(stack[sp - 1])
		case .Cos:
			if sp < 1 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in cos"} }
			stack[sp - 1] = math.cos(stack[sp - 1])
		case .Tan:
			if sp < 1 { return 0, Eval_Error{kind = .Expr_Invalid, message = "stack underflow in tan"} }
			stack[sp - 1] = math.tan(stack[sp - 1])
		}
	}
	if sp != 1 {
		return 0, Eval_Error{kind = .Expr_Invalid, message = "expression did not reduce to a single value"}
	}
	// Overflow/NaN through any operator (Tan near singularity, huge mul, ...) must not escape as a value.
	if math.is_nan(stack[0]) || math.is_inf(stack[0], 0) {
		return 0, Eval_Error{kind = .Expr_Invalid, measured = stack[0], message = "expression result is not finite"}
	}
	return stack[0], {}
}

document_add_pts_2d :: proc(doc: ^Document, pts: [][2]f64) -> Span_U32 {
	offset := u32(len(doc.pts_2d))
	for p in pts {
		append(&doc.pts_2d, p)
	}
	return Span_U32{offset = offset, count = u32(len(pts))}
}

document_add_sketch :: proc(doc: ^Document, name: string, plane: Plane_Ref, closed: bool, segs: []Sketch_Seg, ops: []Sketch_Op = nil) -> Sketch_Id {
	seg_off := u32(len(doc.sketch_segs))
	for s in segs {
		append(&doc.sketch_segs, s)
	}
	op_off := u32(len(doc.sketch_ops))
	for o in ops {
		append(&doc.sketch_ops, o)
	}
	alloc := doc.sketches.allocator
	id := Sketch_Id(len(doc.sketches))
	append(&doc.sketches, Sketch{
		name   = strings.clone(name, alloc),
		plane  = plane,
		closed = closed,
		segs   = Span_U32{offset = seg_off, count = u32(len(segs))},
		ops    = Span_U32{offset = op_off, count = u32(len(ops))},
	})
	return id
}

document_tolerance_hash :: proc(tol: Tolerance_Config) -> u64 {
	h := hash64_f64(HASH_TAG_CACHE, tol.linear_mm)
	h = hash64_f64(h, tol.angular_rad)
	h = hash64_f64(h, tol.chordal_mm)
	h = hash64_combine(h, u64(tol.polygon_scale_inv))
	return h
}

document_find_feature :: proc(doc: ^Document, id: Feature_Id) -> (int, bool) {
	for f, i in doc.features {
		if f.id == id {
			return i, true
		}
	}
	return -1, false
}

document_sketch_hash :: proc(doc: ^Document, sk_id: Sketch_Id) -> u64 {
	if int(sk_id) >= len(doc.sketches) {
		return u64(sk_id)
	}
	sk := &doc.sketches[int(sk_id)]
	h := hash64_combine(HASH_TAG_CACHE, u64(sk_id))
	h = hash64_combine(h, 1 if sk.closed else 0)
	for v in sk.plane.origin { h = hash64_f64(h, v) }
	for v in sk.plane.x_dir  { h = hash64_f64(h, v) }
	for v in sk.plane.y_dir  { h = hash64_f64(h, v) }
	for v in sk.plane.z_dir  { h = hash64_f64(h, v) }
	h = hash64_combine(h, u64(sk.plane.anchor))
	seg_end := min(len(doc.sketch_segs), int(sk.segs.offset) + int(sk.segs.count))
	for si := int(sk.segs.offset); si < seg_end; si += 1 {
		seg := &doc.sketch_segs[si]
		h = hash64_combine(h, u64(seg.local_id))
		h = hash64_combine(h, u64(seg.kind))
		for v in seg.params { h = hash64_f64(h, v) }
		pt_end := min(len(doc.pts_2d), int(seg.pts.offset) + int(seg.pts.count))
		for pi := int(seg.pts.offset); pi < pt_end; pi += 1 {
			h = hash64_f64(h, doc.pts_2d[pi][0])
			h = hash64_f64(h, doc.pts_2d[pi][1])
		}
		tan_end := min(len(doc.pts_2d), int(seg.tangents.offset) + int(seg.tangents.count))
		for ti := int(seg.tangents.offset); ti < tan_end; ti += 1 {
			h = hash64_f64(h, doc.pts_2d[ti][0])
			h = hash64_f64(h, doc.pts_2d[ti][1])
		}
	}
	op_end := min(len(doc.sketch_ops), int(sk.ops.offset) + int(sk.ops.count))
	for oi := int(sk.ops.offset); oi < op_end; oi += 1 {
		op := &doc.sketch_ops[oi]
		h = hash64_combine(h, u64(op.kind))
		h = hash64_combine(h, u64(op.target_id))
		h = hash64_f64(h, op.amount)
		h = hash64_combine(h, u64(op.other_index))
	}
	return h
}

// Mixed into a feature cache key when a declared dependency does not resolve to a known feature.
MISSING_DEP_TAG :: u64(0x4D49_5353_494E_4744) // "MISSINGD"

document_compute_feature_cache_key :: proc(doc: ^Document, f: Feature) -> u64 {
	h := hash64_combine(HASH_TAG_CACHE, u64(f.id))
	h = hash64_combine(h, u64(f.kind))
	h = hash64_combine(h, document_tolerance_hash(doc.tolerance))
	for v in f.params {
		h = hash64_f64(h, v)
	}
	h = hash64_combine(h, u64(f.sketch))
	// Out-of-range sketch indices are already tolerated by document_sketch_hash, but mixing its
	// bare-id fallback into the cache key would make an invalid document hash like a valid one.
	if (f.sketch > 0 || (len(doc.sketches) > 0 && f.kind == .Extrude)) && int(f.sketch) < len(doc.sketches) {
		h = hash64_combine(h, document_sketch_hash(doc, f.sketch))
	}
	h = hash64_combine(h, hash64_string(f.ref_path))
	dep_end := int(f.deps.offset) + int(f.deps.count)
	for i := int(f.deps.offset); i < dep_end && i < len(doc.feature_deps); i += 1 {
		dep_id := doc.feature_deps[i]
		h = hash64_combine(h, u64(dep_id))
		if idx, ok := document_find_feature(doc, dep_id); ok {
			h = hash64_combine(h, doc.features[idx].cache_key)
		} else {
			h = hash64_combine(h, MISSING_DEP_TAG)
		}
	}
	return h
}

document_add_feature :: proc(
	doc: ^Document,
	label: string,
	kind: Feature_Kind,
	params: [6]f64,
	deps: []Feature_Id = nil,
	sketch := Sketch_Id(0),
	ref_path := "",
	scope_id: u64 = 0,
) -> Feature_Id {
	alloc := doc.features.allocator
	dep_off := u32(len(doc.feature_deps))
	for d in deps {
		append(&doc.feature_deps, d)
	}
	id := derive_feature_id(scope_id, label)
	f := Feature{
		id       = id,
		label    = strings.clone(label, alloc),
		kind     = kind,
		deps     = Span_U32{offset = dep_off, count = u32(len(deps))},
		params   = params,
		sketch   = sketch,
		ref_path = strings.clone(ref_path, alloc),
	}
	f.cache_key = document_compute_feature_cache_key(doc, f)
	append(&doc.features, f)
	return id
}

document_record_provenance :: proc(
	doc: ^Document,
	feature_id: Feature_Id,
	op: Prov_Op,
	kind: Entity_Kind,
	out_id: Entity_Id,
	in_ids: []Entity_Id = nil,
	role_tag := ROLE_NONE,
) {
	in_off := u32(len(doc.prov_in_ids))
	for id in in_ids {
		append(&doc.prov_in_ids, id)
	}
	append(&doc.provenance, Provenance_Entry{
		feature_id = feature_id,
		op         = op,
		kind       = kind,
		out_id     = out_id,
		in_ids     = Span_U32{offset = in_off, count = u32(len(in_ids))},
		role_tag   = role_tag,
	})
}

// Resolves deterministic provenance or ID selectors into caller-provided/allocated output slice.
document_resolve_selector :: proc(
	doc: ^Document,
	sel: Selector,
	allocator := context.temp_allocator,
) -> ([]Entity_Id, Eval_Error) {
	out := make([dynamic]Entity_Id, allocator)
	switch sel.kind {
	case .By_Entity_Id:
		if sel.entity_id == 0 {
			delete(out) // free before returning nil so caller-owned allocators do not leak
			return nil, Eval_Error{kind = .Selector_Empty, message = "selector entity_id is 0"}
		}
		append(&out, sel.entity_id)
	case .By_Provenance:
		// Single forward pass: deletions retire ids, later non-deleted entries re-add them (recreate),
		// and matched outputs are deduplicated so Created + Modified on one id resolve once.
		active := make(map[Entity_Id]bool, 0, allocator)
		defer delete(active)
		seen_out := make(map[Entity_Id]bool, 0, allocator)
		defer delete(seen_out)
		dead_out := make(map[Entity_Id]bool, 0, allocator)
		defer delete(dead_out)
		for &entry in doc.provenance {
			if entry.op == .Deleted {
				if entry.out_id != 0 {
					delete_key(&active, entry.out_id)
					if seen_out[entry.out_id] {
						dead_out[entry.out_id] = true
					}
				} else {
					// out_id == 0 marks consumed inputs only; retire each named input from active.
					in_end := min(len(doc.prov_in_ids), int(entry.in_ids.offset) + int(entry.in_ids.count))
					for ii := int(entry.in_ids.offset); ii < in_end; ii += 1 {
						delete_key(&active, doc.prov_in_ids[ii])
					}
				}
				continue
			}
			if entry.out_id == 0 {
				continue
			}
			active[entry.out_id] = true
			if seen_out[entry.out_id] {
				// A recreated id stays matched once; undelete it.
				delete_key(&dead_out, entry.out_id)
				continue
			}
			if entry.feature_id == sel.feature_id && entry.role_tag == sel.role_tag {
				seen_out[entry.out_id] = true
				append(&out, entry.out_id)
			}
		}
		// Drop outputs whose out_id was deleted and never recreated (consumed inputs stay selectable).
		if len(dead_out) > 0 {
			write := 0
			for id in out {
				if !dead_out[id] {
					out[write] = id
					write += 1
				}
			}
			resize(&out, write)
		}
	}
	if len(out) == 0 {
		delete(out) // free before returning nil so caller-owned allocators do not leak
		return nil, Eval_Error{
			kind       = .Selector_Empty,
			feature_id = sel.feature_id,
			message    = fmt.tprintf("selector matched 0 entities (feature=0x%x role=%d)", u64(sel.feature_id), sel.role_tag),
		}
	}
	if sel.expect_one && len(out) > 1 {
		return out[:], Eval_Error{
			kind       = .Selector_Ambiguous,
			feature_id = sel.feature_id,
			measured   = f64(len(out)),
			limit      = 1,
			message    = fmt.tprintf("selector expected 1 entity but matched %d (feature=0x%x role=%d)", len(out), u64(sel.feature_id), sel.role_tag),
		}
	}
	return out[:], {}
}

document_add_material :: proc(doc: ^Document, key: string, color_rgba: [4]f32, density_kg_m3: f64, process_hint: string) -> u32 {
	alloc := doc.materials.allocator
	idx := u32(len(doc.materials))
	append(&doc.materials, Material_Spec{
		key           = strings.clone(key, alloc),
		color_rgba    = color_rgba,
		density_kg_m3 = density_kg_m3,
		process_hint  = strings.clone(process_hint, alloc),
	})
	return idx
}

document_add_node :: proc(
	doc: ^Document,
	label: string,
	parent: u32 = 0,
	body_feature := Feature_Id(0),
	transform := IDENTITY_MAT4,
	material_idx: u32 = 0,
	explode_vec := [3]f64{0, 0, 0},
) -> Node_Id {
	alloc := doc.nodes.allocator
	if parent > 0 && int(parent) > len(doc.nodes) {
		return 0
	}
	parent_id := doc.nodes[parent - 1].id if parent > 0 else Node_Id(0)
	id := derive_node_id(parent_id, label, u32(len(doc.nodes)))
	append(&doc.nodes, Assembly_Node{
		id           = id,
		label        = strings.clone(label, alloc),
		parent       = parent,
		body_feature = body_feature,
		transform    = transform,
		material_idx = material_idx,
		explode_vec  = explode_vec,
	})
	return id
}

// Sanity helper: verify document spans, uniqueness, and cross-references stay strictly valid.
document_validate_spans :: proc(doc: ^Document) -> Eval_Error {
	if math.is_nan(doc.tolerance.linear_mm) || math.is_inf(doc.tolerance.linear_mm, 0) || doc.tolerance.linear_mm <= 0 {
		return Eval_Error{kind = .Topology_Invalid, measured = doc.tolerance.linear_mm, message = "document tolerance linear_mm must be finite and > 0"}
	}
	if math.is_nan(doc.tolerance.angular_rad) || math.is_inf(doc.tolerance.angular_rad, 0) || doc.tolerance.angular_rad <= 0 {
		return Eval_Error{kind = .Topology_Invalid, measured = doc.tolerance.angular_rad, message = "document tolerance angular_rad must be finite and > 0"}
	}
	if math.is_nan(doc.tolerance.chordal_mm) || math.is_inf(doc.tolerance.chordal_mm, 0) || doc.tolerance.chordal_mm <= 0 {
		return Eval_Error{kind = .Topology_Invalid, measured = doc.tolerance.chordal_mm, message = "document tolerance chordal_mm must be finite and > 0"}
	}
	if doc.tolerance.polygon_scale_inv <= 0 {
		return Eval_Error{kind = .Topology_Invalid, measured = f64(doc.tolerance.polygon_scale_inv), message = "document tolerance polygon_scale_inv must be > 0"}
	}
	for &sk in doc.sketches {
		if u64(sk.segs.offset) + u64(sk.segs.count) > u64(len(doc.sketch_segs)) {
			return Eval_Error{kind = .Topology_Invalid, message = "sketch segs span out of bounds"}
		}
		if u64(sk.ops.offset) + u64(sk.ops.count) > u64(len(doc.sketch_ops)) {
			return Eval_Error{kind = .Topology_Invalid, message = "sketch ops span out of bounds"}
		}
	}
	for &seg in doc.sketch_segs {
		if u64(seg.pts.offset) + u64(seg.pts.count) > u64(len(doc.pts_2d)) {
			return Eval_Error{kind = .Topology_Invalid, message = "segment pts span out of bounds"}
		}
		if u64(seg.tangents.offset) + u64(seg.tangents.count) > u64(len(doc.pts_2d)) {
			return Eval_Error{kind = .Topology_Invalid, message = "segment tangents span out of bounds"}
		}
	}
	seen_feats := make(map[Feature_Id]bool, len(doc.features), context.temp_allocator)
	for &f in doc.features {
		if u64(f.deps.offset) + u64(f.deps.count) > u64(len(doc.feature_deps)) {
			return Eval_Error{kind = .Topology_Invalid, message = "feature deps span out of bounds"}
		}
		if seen_feats[f.id] {
			return Eval_Error{kind = .Topology_Invalid, feature_id = f.id, message = "duplicate feature id"}
		}
		seen_feats[f.id] = true
		if f.sketch != 0 && int(f.sketch) >= len(doc.sketches) {
			return Eval_Error{kind = .Topology_Invalid, feature_id = f.id, message = "feature sketch index out of bounds"}
		}
		deps_end := int(f.deps.offset) + int(f.deps.count)
		for di := int(f.deps.offset); di < deps_end; di += 1 {
			dep_id := doc.feature_deps[di]
			if dep_id == 0 {
				return Eval_Error{kind = .Topology_Invalid, feature_id = f.id, message = "feature dependency id is 0"}
			}
			if dep_id == f.id {
				return Eval_Error{kind = .Topology_Invalid, feature_id = f.id, message = "feature depends on itself"}
			}
		}
	}
	// Second pass: every dependency and every assembly body link must name an existing feature.
	for &f in doc.features {
		deps_end := int(f.deps.offset) + int(f.deps.count)
		for di := int(f.deps.offset); di < deps_end; di += 1 {
			if !seen_feats[doc.feature_deps[di]] {
				return Eval_Error{kind = .Topology_Invalid, feature_id = f.id, message = "feature dependency does not resolve to a known feature"}
			}
		}
	}
	// Third pass: reject dependency cycles via a Kahn topological sort over the resolved graph.
	n_feats := len(doc.features)
	feat_index := make(map[Feature_Id]int, n_feats, context.temp_allocator)
	defer delete(feat_index)
	for f, fi in doc.features {
		feat_index[f.id] = fi
	}
	indeg := make([]int, n_feats, context.temp_allocator)
	defer delete(indeg, context.temp_allocator)
	dependents := make([dynamic][dynamic]int, 0, context.temp_allocator)
	defer {
		for d in dependents {
			delete(d)
		}
		delete(dependents)
	}
	for _ in 0 ..< n_feats {
		append(&dependents, make([dynamic]int, 0, context.temp_allocator))
	}
	for f, fi in doc.features {
		deps_end := int(f.deps.offset) + int(f.deps.count)
		for di := int(f.deps.offset); di < deps_end; di += 1 {
			dep_idx := feat_index[doc.feature_deps[di]]
			append(&dependents[dep_idx], fi)
			indeg[fi] += 1
		}
	}
	queue := make([dynamic]int, 0, context.temp_allocator)
	defer delete(queue)
	for i in 0 ..< n_feats {
		if indeg[i] == 0 {
			append(&queue, i)
		}
	}
	visited := 0
	head := 0
	for head < len(queue) {
		u := queue[head]
		head += 1
		visited += 1
		for v in dependents[u] {
			indeg[v] -= 1
			if indeg[v] == 0 {
				append(&queue, v)
			}
		}
	}
	if visited != n_feats {
		return Eval_Error{kind = .Topology_Invalid, message = "feature dependency graph contains a cycle"}
	}
	for &p in doc.provenance {
		if u64(p.in_ids.offset) + u64(p.in_ids.count) > u64(len(doc.prov_in_ids)) {
			return Eval_Error{kind = .Topology_Invalid, message = "provenance in_ids span out of bounds"}
		}
	}
	for &n, ni in doc.nodes {
		if n.parent > 0 {
			if int(n.parent) > len(doc.nodes) {
				return Eval_Error{kind = .Topology_Invalid, message = "assembly node parent index out of bounds"}
			}
			if int(n.parent) - 1 >= ni {
				return Eval_Error{kind = .Topology_Invalid, message = "assembly node parent must reference an earlier node"}
			}
		}
		if n.material_idx != 0 && int(n.material_idx) >= len(doc.materials) {
			return Eval_Error{kind = .Topology_Invalid, message = "assembly node material index out of bounds"}
		}
		if n.body_feature != 0 && !seen_feats[n.body_feature] {
			return Eval_Error{kind = .Topology_Invalid, feature_id = n.body_feature, message = "assembly node body_feature does not resolve to a known feature"}
		}
	}
	return {}
}
