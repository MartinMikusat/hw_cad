package hwcad_text

import "core:fmt"
import "core:math"
import "core:strconv"
import "core:strings"
import ir "hwcad:ir"

// Role: Pure native .hwcad IR text parser and canonical formatter (zero Python).
// Wiring: Converts between human/LLM-authored .hwcad text files and ir.Document.

// Format example:
//   doc "wall_cleat"
//   tolerance linear=0.0001 angular=1e-06 chordal=0.05 scale=1000000
//   param "cleat_length" float 40 min=20 max=80 unit="mm"
//   material "pla_fdm" color=0.92,0.91,0.89,1 density=1240 process="fdm"
//   feature "base" extrude p=4,0,0,0,0,0 sketch=0
//   node "wall_cleat" parent=0 feature="base" mat=0

parse_feature_kind :: proc(s: string) -> (ir.Feature_Kind, bool) {
	switch s {
	case "box":               return .Box, true
	case "cylinder":          return .Cylinder, true
	case "cone":              return .Cone, true
	case "sphere":            return .Sphere, true
	case "torus":             return .Torus, true
	case "extrude":           return .Extrude, true
	case "revolve":           return .Revolve, true
	case "sweep":             return .Sweep, true
	case "loft":              return .Loft, true
	case "boolean_union":     return .Boolean_Union, true
	case "boolean_subtract":  return .Boolean_Subtract, true
	case "boolean_intersect": return .Boolean_Intersect, true
	case "fillet":            return .Fillet, true
	case "chamfer":           return .Chamfer, true
	case "shell":             return .Shell, true
	case "transform":         return .Transform, true
	case "linear_pattern":    return .Linear_Pattern, true
	case "circular_pattern":  return .Circular_Pattern, true
	case "mirror":            return .Mirror, true
	case "import_ref":        return .Import_Ref, true
	}
	return .Box, false
}

format_feature_kind :: proc(k: ir.Feature_Kind) -> string {
	switch k {
	case .Box:               return "box"
	case .Cylinder:          return "cylinder"
	case .Cone:              return "cone"
	case .Sphere:            return "sphere"
	case .Torus:             return "torus"
	case .Extrude:           return "extrude"
	case .Revolve:           return "revolve"
	case .Sweep:             return "sweep"
	case .Loft:              return "loft"
	case .Boolean_Union:     return "boolean_union"
	case .Boolean_Subtract:  return "boolean_subtract"
	case .Boolean_Intersect: return "boolean_intersect"
	case .Fillet:            return "fillet"
	case .Chamfer:           return "chamfer"
	case .Shell:             return "shell"
	case .Transform:         return "transform"
	case .Linear_Pattern:    return "linear_pattern"
	case .Circular_Pattern:  return "circular_pattern"
	case .Mirror:            return "mirror"
	case .Import_Ref:        return "import_ref"
	}
	return "box"
}

format :: proc(doc: ^ir.Document, allocator := context.allocator) -> string {
	b := strings.builder_make(allocator)
	fmt.sbprintf(&b, "doc \"%s\"\n", doc.name)
	fmt.sbprintf(&b, "tolerance linear=%g angular=%g chordal=%g scale=%d\n",
		doc.tolerance.linear_mm, doc.tolerance.angular_rad, doc.tolerance.chordal_mm, doc.tolerance.polygon_scale_inv)
	for p in doc.params {
		if p.kind == .Float {
			fmt.sbprintf(&b, "param \"%s\" float %g", p.key, p.float_val)
			if !math.is_nan(p.min_val) { fmt.sbprintf(&b, " min=%g", p.min_val) }
			if !math.is_nan(p.max_val) { fmt.sbprintf(&b, " max=%g", p.max_val) }
			if len(p.unit) > 0 { fmt.sbprintf(&b, " unit=\"%s\"", p.unit) }
			strings.write_byte(&b, '\n')
		}
	}
	for m in doc.materials {
		fmt.sbprintf(&b, "material \"%s\" color=%g,%g,%g,%g density=%g process=\"%s\"\n",
			m.key, m.color_rgba[0], m.color_rgba[1], m.color_rgba[2], m.color_rgba[3], m.density_kg_m3, m.process_hint)
	}
	for f in doc.features {
		fmt.sbprintf(&b, "feature \"%s\" %s p=%g,%g,%g,%g,%g,%g sketch=%d",
			f.label, format_feature_kind(f.kind),
			f.params[0], f.params[1], f.params[2], f.params[3], f.params[4], f.params[5], u32(f.sketch))
		if len(f.ref_path) > 0 {
			fmt.sbprintf(&b, " ref=\"%s\"", f.ref_path)
		}
		if f.deps.count > 0 {
			strings.write_string(&b, " deps=")
			for i := u32(0); i < f.deps.count; i += 1 {
				if i > 0 { strings.write_byte(&b, ',') }
				dep_id := doc.feature_deps[f.deps.offset + i]
				if idx, ok := ir.document_find_feature(doc, dep_id); ok {
					strings.write_string(&b, doc.features[idx].label)
				}
			}
		}
		strings.write_byte(&b, '\n')
	}
	for n in doc.nodes {
		feat_label := ""
		if n.body_feature != 0 {
			if idx, ok := ir.document_find_feature(doc, n.body_feature); ok {
				feat_label = doc.features[idx].label
			}
		}
		fmt.sbprintf(&b, "node \"%s\" parent=%d feature=\"%s\" mat=%d\n", n.label, n.parent, feat_label, n.material_idx)
	}
	return strings.to_string(b)
}

tokenize_line :: proc(line: string, allocator := context.temp_allocator) -> []string {
	toks := make([dynamic]string, allocator)
	i := 0
	n := len(line)
	for i < n {
		for i < n && (line[i] == ' ' || line[i] == '\t' || line[i] == '\r') { i += 1 }
		if i >= n || line[i] == '#' { break }
		if line[i] == '"' {
			start := i + 1
			i += 1
			for i < n && line[i] != '"' { i += 1 }
			append(&toks, line[start:i])
			if i < n { i += 1 }
		} else {
			start := i
			for i < n && line[i] != ' ' && line[i] != '\t' && line[i] != '\r' { i += 1 }
			append(&toks, line[start:i])
		}
	}
	return toks[:]
}

strip_quotes :: proc(s: string) -> string {
	if len(s) >= 2 && s[0] == '"' && s[len(s) - 1] == '"' {
		return s[1:len(s) - 1]
	}
	return s
}

parse :: proc(src: string, out: ^ir.Document, allocator := context.allocator) -> ir.Eval_Error {
	doc: ir.Document
	ir.document_init(&doc, "untitled", ir.DEFAULT_TOLERANCE, allocator)

	fail :: proc(doc: ^ir.Document, line_no: u32, msg: string) -> ir.Eval_Error {
		ir.document_destroy(doc)
		return ir.Eval_Error{kind = .Parse_Failed, line = line_no, message = fmt.tprintf("line %d: %s", line_no, msg)}
	}

	line_no: u32 = 0
	rest := src
	for len(rest) > 0 {
		line_no += 1
		nl := strings.index_byte(rest, '\n')
		line: string
		if nl < 0 {
			line = rest
			rest = ""
		} else {
			line = rest[:nl]
			rest = rest[nl + 1:]
		}
		toks := tokenize_line(line, context.temp_allocator)
		if len(toks) == 0 {
			continue
		}
		switch toks[0] {
		case "doc":
			if len(toks) < 2 { return fail(&doc, line_no, "doc requires a name") }
			delete(doc.name, allocator)
			doc.name = strings.clone(toks[1], allocator)
		case "tolerance":
			for tok in toks[1:] {
				if strings.has_prefix(tok, "linear=") {
					v, ok := strconv.parse_f64(tok[7:]); if !ok { return fail(&doc, line_no, "invalid linear tolerance") }
					doc.tolerance.linear_mm = v
				} else if strings.has_prefix(tok, "angular=") {
					v, ok := strconv.parse_f64(tok[8:]); if !ok { return fail(&doc, line_no, "invalid angular tolerance") }
					doc.tolerance.angular_rad = v
				} else if strings.has_prefix(tok, "chordal=") {
					v, ok := strconv.parse_f64(tok[8:]); if !ok { return fail(&doc, line_no, "invalid chordal tolerance") }
					doc.tolerance.chordal_mm = v
				} else if strings.has_prefix(tok, "scale=") {
					v, ok := strconv.parse_i64(tok[6:]); if !ok { return fail(&doc, line_no, "invalid polygon scale") }
					doc.tolerance.polygon_scale_inv = v
				}
			}
		case "param":
			if len(toks) < 4 || toks[2] != "float" {
				return fail(&doc, line_no, "expected: param \"key\" float <val> [min=..] [max=..] [unit=\"..\"]")
			}
			val, ok := strconv.parse_f64(toks[3]); if !ok { return fail(&doc, line_no, "invalid float param value") }
			min_v := math.nan_f64()
			max_v := math.nan_f64()
			unit := ""
			for tok in toks[4:] {
				if strings.has_prefix(tok, "min=") {
					min_v, ok = strconv.parse_f64(tok[4:]); if !ok { return fail(&doc, line_no, "invalid min bound") }
				} else if strings.has_prefix(tok, "max=") {
					max_v, ok = strconv.parse_f64(tok[4:]); if !ok { return fail(&doc, line_no, "invalid max bound") }
				} else if strings.has_prefix(tok, "unit=") {
					unit = strip_quotes(tok[5:])
				}
			}
			if _, p_err := ir.document_add_param_float(&doc, toks[1], val, min_v, max_v, unit); p_err.kind != .None {
				ir.document_destroy(&doc)
				p_err.line = line_no
				return p_err
			}
		case "material":
			if len(toks) < 2 { return fail(&doc, line_no, "material requires a key") }
			color := [4]f32{0.8, 0.8, 0.8, 1.0}
			density := 1000.0
			proc_hint := ""
			for tok in toks[2:] {
				if strings.has_prefix(tok, "color=") {
					parts := strings.split(tok[6:], ",", context.temp_allocator)
					if len(parts) != 4 { return fail(&doc, line_no, "material color requires r,g,b,a") }
					for c, ci in parts {
						fv, ok := strconv.parse_f32(c); if !ok { return fail(&doc, line_no, "invalid color component") }
						color[ci] = fv
					}
				} else if strings.has_prefix(tok, "density=") {
					dv, ok := strconv.parse_f64(tok[8:]); if !ok { return fail(&doc, line_no, "invalid density") }
					density = dv
				} else if strings.has_prefix(tok, "process=") {
					proc_hint = strip_quotes(tok[8:])
				}
			}
			_ = ir.document_add_material(&doc, toks[1], color, density, proc_hint)
		case "feature":
			if len(toks) < 3 { return fail(&doc, line_no, "feature requires label and kind") }
			fk, okk := parse_feature_kind(toks[2])
			if !okk { return fail(&doc, line_no, fmt.tprintf("unknown feature kind '%s'", toks[2])) }
			params: [6]f64
			sketch_id := ir.Sketch_Id(0)
			ref_path := ""
			deps := make([dynamic]ir.Feature_Id, context.temp_allocator)
			for tok in toks[3:] {
				if strings.has_prefix(tok, "p=") {
					parts := strings.split(tok[2:], ",", context.temp_allocator)
					for p, pi in parts {
						if pi >= len(params) { break }
						if strings.has_prefix(p, "$") {
							pkey := p[1:]
							pid, found := ir.document_find_param(&doc, pkey)
							if !found { return fail(&doc, line_no, fmt.tprintf("unknown param '$%s'", pkey)) }
							params[pi] = doc.params[int(pid)].float_val
						} else {
							fv, ok := strconv.parse_f64(p); if !ok { return fail(&doc, line_no, "invalid feature param") }
							params[pi] = fv
						}
					}
				} else if strings.has_prefix(tok, "sketch=") {
					sv, ok := strconv.parse_u64(tok[7:]); if !ok { return fail(&doc, line_no, "invalid sketch index") }
					sketch_id = ir.Sketch_Id(sv)
				} else if strings.has_prefix(tok, "ref=") {
					ref_path = strip_quotes(tok[4:])
				} else if strings.has_prefix(tok, "deps=") {
					for dname in strings.split(tok[5:], ",", context.temp_allocator) {
						append(&deps, ir.derive_feature_id(0, dname))
					}
				}
			}
			_ = ir.document_add_feature(&doc, toks[1], fk, params, deps[:], sketch_id, ref_path)
		case "node":
			if len(toks) < 2 { return fail(&doc, line_no, "node requires a label") }
			parent: u32 = 0
			feat_id := ir.Feature_Id(0)
			mat_idx: u32 = 0
			for tok in toks[2:] {
				if strings.has_prefix(tok, "parent=") {
					v, ok := strconv.parse_u64(tok[7:]); if !ok { return fail(&doc, line_no, "invalid node parent") }
					parent = u32(v)
				} else if strings.has_prefix(tok, "feature=") {
					fl := strip_quotes(tok[8:])
					if len(fl) > 0 { feat_id = ir.derive_feature_id(0, fl) }
				} else if strings.has_prefix(tok, "mat=") {
					v, ok := strconv.parse_u64(tok[4:]); if !ok { return fail(&doc, line_no, "invalid node mat") }
					mat_idx = u32(v)
				}
			}
			_ = ir.document_add_node(&doc, toks[1], parent, feat_id, ir.IDENTITY_MAT4, mat_idx)
		case:
			return fail(&doc, line_no, fmt.tprintf("unknown directive '%s'", toks[0]))
		}
	}
	out^ = doc
	return {}
}
