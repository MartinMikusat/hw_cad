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
//
// Quoted scalars may contain spaces; the escapes `\"`, `\\`, `\n` and `\t` are decoded by the
// parser and produced by the formatter, so `ref="my file.step"` round-trips byte-exactly.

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
	#partial switch k {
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

// Boolean operations are fully described by `deps=` and `import_ref` by `ref=`, so `p=` is only
// mandatory for kinds that consume geometric arguments.
feature_kind_requires_params :: proc(k: ir.Feature_Kind) -> bool {
	#partial switch k {
	case .Boolean_Union, .Boolean_Subtract, .Boolean_Intersect:
		return false
	case .Import_Ref:
		return false
	}
	return true
}

is_finite_f64 :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

MAX_U32 :: u64(0xFFFF_FFFF)

// Emits one double-quoted scalar, escaping exactly what `tokenize_line`/`unquote` decode, so
// parse(format(doc)) reproduces the original string (spaces, quotes, backslashes, tabs).
write_quoted :: proc(b: ^strings.Builder, s: string) {
	strings.write_byte(b, '"')
	for i := 0; i < len(s); i += 1 {
		switch s[i] {
		case '"':  strings.write_string(b, "\\\"")
		case '\\': strings.write_string(b, "\\\\")
		case '\n': strings.write_string(b, "\\n")
		case '\t': strings.write_string(b, "\\t")
		case:      strings.write_byte(b, s[i])
		}
	}
	strings.write_byte(b, '"')
}

write_f64 :: proc(b: ^strings.Builder, v: f64) {
	fmt.sbprintf(b, "%g", v)
}

write_f32 :: proc(b: ^strings.Builder, v: f32) {
	fmt.sbprintf(b, "%g", v)
}

write_uint :: proc(b: ^strings.Builder, v: u64) {
	fmt.sbprintf(b, "%d", v)
}

format :: proc(doc: ^ir.Document, allocator := context.allocator) -> string {
	b := strings.builder_make(allocator)

	// One id->label index keeps dependency and node-name resolution O(N + refs) instead of
	// rescanning doc.features (linear `document_find_feature`) for every reference.
	label_by_id := make(map[ir.Feature_Id]string, len(doc.features), context.temp_allocator)
	defer delete(label_by_id)
	// Feature index per id: dependency labels only resolve to earlier-declared features, so
	// forward/self dependencies must be emitted as `#<id>` to round-trip through `parse`.
	feature_index_by_id := make(map[ir.Feature_Id]int, len(doc.features), context.temp_allocator)
	defer delete(feature_index_by_id)
	for f, fi in doc.features {
		label_by_id[f.id] = f.label
		feature_index_by_id[f.id] = fi
	}

	strings.write_string(&b, "doc ")
	write_quoted(&b, doc.name)
	strings.write_byte(&b, '\n')

	strings.write_string(&b, "tolerance linear=")
	write_f64(&b, doc.tolerance.linear_mm)
	strings.write_string(&b, " angular=")
	write_f64(&b, doc.tolerance.angular_rad)
	strings.write_string(&b, " chordal=")
	write_f64(&b, doc.tolerance.chordal_mm)
	strings.write_string(&b, " scale=")
	fmt.sbprintf(&b, "%d", doc.tolerance.polygon_scale_inv)
	strings.write_byte(&b, '\n')

	for p in doc.params {
		if p.kind != .Float {
			continue
		}
		strings.write_string(&b, "param ")
		write_quoted(&b, p.key)
		strings.write_string(&b, " float ")
		write_f64(&b, p.float_val)
		if !math.is_nan(p.min_val) {
			strings.write_string(&b, " min=")
			write_f64(&b, p.min_val)
		}
		if !math.is_nan(p.max_val) {
			strings.write_string(&b, " max=")
			write_f64(&b, p.max_val)
		}
		if len(p.unit) > 0 {
			strings.write_string(&b, " unit=")
			write_quoted(&b, p.unit)
		}
		strings.write_byte(&b, '\n')
	}

	for m in doc.materials {
		strings.write_string(&b, "material ")
		write_quoted(&b, m.key)
		strings.write_string(&b, " color=")
		write_f32(&b, m.color_rgba[0])
		strings.write_byte(&b, ',')
		write_f32(&b, m.color_rgba[1])
		strings.write_byte(&b, ',')
		write_f32(&b, m.color_rgba[2])
		strings.write_byte(&b, ',')
		write_f32(&b, m.color_rgba[3])
		strings.write_string(&b, " density=")
		write_f64(&b, m.density_kg_m3)
		strings.write_string(&b, " process=")
		write_quoted(&b, m.process_hint)
		strings.write_byte(&b, '\n')
	}

	for f, fi in doc.features {
		strings.write_string(&b, "feature ")
		write_quoted(&b, f.label)
		strings.write_byte(&b, ' ')
		strings.write_string(&b, format_feature_kind(f.kind))
		strings.write_string(&b, " p=")
		for v, vi in f.params {
			if vi > 0 {
				strings.write_byte(&b, ',')
			}
			write_f64(&b, v)
		}
		strings.write_string(&b, " sketch=")
		write_uint(&b, u64(f.sketch))
		if len(f.ref_path) > 0 {
			strings.write_string(&b, " ref=")
			write_quoted(&b, f.ref_path)
		}
		if f.deps.count > 0 {
			strings.write_string(&b, " deps=")
			// Bounds-check the span: a malformed span must not panic while formatting, and the
			// entry is preserved (as `#0`) instead of being silently dropped.
			dep_lo := u64(f.deps.offset)
			dep_hi := dep_lo + u64(f.deps.count)
			for i := dep_lo; i < dep_hi; i += 1 {
				if i > dep_lo {
					strings.write_byte(&b, ',')
				}
				if i >= u64(len(doc.feature_deps)) {
					strings.write_string(&b, "#0")
					continue
				}
				dep_id := doc.feature_deps[int(i)]
				dep_label, has_label := label_by_id[dep_id]
				dep_index, has_index := feature_index_by_id[dep_id]
				if has_label && has_index && dep_index < fi {
					write_quoted(&b, dep_label)
				} else {
					// Unresolvable, self or forward id: keep it verbatim instead of fabricating a
					// label, because `parse` only resolves labels declared earlier.
					strings.write_byte(&b, '#')
					write_uint(&b, u64(dep_id))
				}
			}
		}
		strings.write_byte(&b, '\n')
	}

	for n in doc.nodes {
		strings.write_string(&b, "node ")
		write_quoted(&b, n.label)
		strings.write_string(&b, " parent=")
		write_uint(&b, u64(n.parent))
		strings.write_string(&b, " feature=")
		if n.body_feature == 0 {
			write_quoted(&b, "")
		} else if feat_label, ok := label_by_id[n.body_feature]; ok {
			write_quoted(&b, feat_label)
		} else {
			// Unresolvable feature id: keep it verbatim so parse(format(doc)) preserves it.
			strings.write_byte(&b, '#')
			write_uint(&b, u64(n.body_feature))
		}
		strings.write_string(&b, " mat=")
		write_uint(&b, u64(n.material_idx))
		strings.write_byte(&b, '\n')
	}
	return strings.to_string(b)
}

// Advances past one raw token body: everything up to unquoted whitespace, skipping quoted
// regions (with escapes) so `ref="my file.step"` stays a single token. `closed` is false when a
// quoted region has no closing quote.
scan_field :: proc(line: string, start: int) -> (end: int, closed: bool) {
	i := start
	n := len(line)
	for i < n && line[i] != ' ' && line[i] != '\t' && line[i] != '\r' {
		if line[i] == '"' {
			next, ok := scan_quoted(line, i)
			if !ok {
				return n, false
			}
			i = next
			continue
		}
		i += 1
	}
	return i, true
}

scan_quoted :: proc(line: string, start: int) -> (end: int, closed: bool) {
	i := start + 1
	n := len(line)
	for i < n && line[i] != '"' {
		if line[i] == '\\' && i + 1 < n {
			i += 1
		}
		i += 1
	}
	if i < n {
		return i + 1, true
	}
	return n, false
}

// Splits one .hwcad line into raw field tokens, reusing `toks` (cleared first). Quotes stay in
// the token text so quoted scalars survive embedded spaces and escapes; values are decoded with
// `unquote` at the use site. Returns `unterminated = true` when a quoted region has no closing
// quote; the raw token is still emitted so structural errors can be reported first.
tokenize_line :: proc(line: string, toks: ^[dynamic]string) -> (unterminated: bool) {
	clear(toks)
	i := 0
	n := len(line)
	for i < n {
		for i < n && (line[i] == ' ' || line[i] == '\t' || line[i] == '\r') { i += 1 }
		if i >= n || line[i] == '#' { break }
		start := i
		if line[i] == '"' {
			next, closed := scan_quoted(line, i)
			if !closed { unterminated = true }
			i = next
		} else {
			next, closed := scan_field(line, i)
			if !closed { unterminated = true }
			i = next
		}
		// Keep spaced expressions in one source slice up to the next field.
		is_param := len(toks^) == 3 && toks^[0] == "param"
		is_args := len(toks^) >= 3 && toks^[0] == "feature" && strings.has_prefix(line[start:i], "p=")
		if is_param || is_args {
			for i < n {
				next := i
				for next < n && (line[next] == ' ' || line[next] == '\t' || line[next] == '\r') { next += 1 }
				if next == n || line[next] == '#' { break }
				field := line[next:]
				if is_param {
					if strings.has_prefix(field, "min=") || strings.has_prefix(field, "max=") ||
					   strings.has_prefix(field, "unit=") { break }
				} else if strings.has_prefix(field, "sketch=") || strings.has_prefix(field, "ref=") ||
				          strings.has_prefix(field, "deps=") { break }
				fend, fclosed := scan_field(line, next)
				if !fclosed { unterminated = true }
				i = fend
			}
		}
		append(toks, line[start:i])
	}
	return unterminated
}

strip_quotes :: proc(s: string) -> string {
	if len(s) >= 2 && s[0] == '"' && s[len(s) - 1] == '"' {
		return s[1:len(s) - 1]
	}
	return s
}

is_quoted :: proc(s: string) -> bool {
	return len(s) >= 2 && s[0] == '"' && s[len(s) - 1] == '"'
}

// Decodes a raw token value: strips one level of surrounding quotes and resolves the escapes
// emitted by `write_quoted`. Returns a slice of `s` when no escape is present (no allocation).
unquote :: proc(s: string, allocator := context.temp_allocator) -> string {
	v := strip_quotes(s)
	if strings.index_byte(v, '\\') < 0 {
		return v
	}
	b := strings.builder_make(allocator)
	for i := 0; i < len(v); i += 1 {
		c := v[i]
		if c == '\\' && i + 1 < len(v) {
			i += 1
			switch v[i] {
			case 'n': strings.write_byte(&b, '\n')
			case 't': strings.write_byte(&b, '\t')
			case:     strings.write_byte(&b, v[i])
			}
			continue
		}
		strings.write_byte(&b, c)
	}
	return strings.to_string(b)
}

// Splits a comma-separated list, honouring double quotes so `deps="a b",c` keeps `a b` intact.
split_fields :: proc(s: string, allocator := context.temp_allocator) -> [dynamic]string {
	out := make([dynamic]string, allocator)
	n := len(s)
	i := 0
	for {
		start := i
		in_quote := false
		for i < n {
			c := s[i]
			if in_quote {
				if c == '\\' && i + 1 < n {
					i += 2
					continue
				}
				if c == '"' {
					in_quote = false
				}
			} else if c == '"' {
				in_quote = true
			} else if c == ',' {
				break
			}
			i += 1
		}
		append(&out, strings.trim_space(s[start:i]))
		if i >= n { break }
		i += 1
	}
	return out
}

Expr_Parser :: struct {
	doc: ^ir.Document,
	// Optional `$param` lookup accelerator; nil falls back to a linear document_find_param scan.
	params: ^map[string]ir.Param_Id,
	src: string,
	pos: int,
}

expr_peek :: proc(p: ^Expr_Parser) -> u8 {
	for p.pos < len(p.src) {
		c := p.src[p.pos]
		if c != ' ' && c != '\t' && c != '\r' { return c }
		p.pos += 1
	}
	return 0
}

expr_digits :: proc(p: ^Expr_Parser) -> int {
	start := p.pos
	for p.pos < len(p.src) && p.src[p.pos] >= '0' && p.src[p.pos] <= '9' {
		p.pos += 1
	}
	return p.pos - start
}

expr_factor :: proc(p: ^Expr_Parser, depth: int) -> (f64, string) {
	negative := false
	c := expr_peek(p)
	for c == '+' || c == '-' {
		if c == '-' { negative = !negative }
		p.pos += 1
		c = expr_peek(p)
	}
	value: f64
	switch c {
	case '(':
		if depth >= 32 { return 0, "expression exceeds 32 nested parentheses" }
		p.pos += 1
		msg: string
		value, msg = expr_sum(p, depth + 1)
		if msg != "" { return 0, msg }
		if expr_peek(p) != ')' { return 0, "expected ')' in expression" }
		p.pos += 1
	case '$':
		p.pos += 1
		start := p.pos
		for p.pos < len(p.src) {
			ch := p.src[p.pos]
			if !(ch >= 'a' && ch <= 'z' || ch >= 'A' && ch <= 'Z' ||
			     ch >= '0' && ch <= '9' || ch == '_') { break }
			p.pos += 1
		}
		if start == p.pos { return 0, "expected parameter name after '$'" }
		key := p.src[start:p.pos]
		id: ir.Param_Id
		found: bool
		if p.params != nil {
			id, found = p.params^[key]
		} else {
			id, found = ir.document_find_param(p.doc, key)
		}
		if !found { return 0, "unknown parameter, declare it before use" }
		if int(id) >= len(p.doc.params) { return 0, "stale parameter reference" }
		value = p.doc.params[int(id)].float_val
	case:
		start := p.pos
		digits := expr_digits(p)
		if p.pos < len(p.src) && p.src[p.pos] == '.' {
			p.pos += 1
			digits += expr_digits(p)
		}
		if digits == 0 { return 0, "expected a number, parameter or '(' in expression" }
		if p.pos < len(p.src) && (p.src[p.pos] == 'e' || p.src[p.pos] == 'E') {
			p.pos += 1
			if p.pos < len(p.src) && (p.src[p.pos] == '+' || p.src[p.pos] == '-') {
				p.pos += 1
			}
			if expr_digits(p) == 0 { return 0, "expected exponent digits" }
		}
		ok: bool
		value, ok = strconv.parse_f64(p.src[start:p.pos])
		if !ok { return 0, "invalid number in expression" }
	}
	if math.is_nan(value) || math.is_inf(value, 0) { return 0, "non-finite operand" }
	if negative { value = -value }
	return value, ""
}

expr_product :: proc(p: ^Expr_Parser, depth: int) -> (f64, string) {
	value, msg := expr_factor(p, depth)
	if msg != "" { return 0, msg }
	for {
		op := expr_peek(p)
		if op != '*' && op != '/' { return value, "" }
		p.pos += 1
		rhs, err := expr_factor(p, depth)
		if err != "" { return 0, err }
		if op == '*' {
			value *= rhs
		} else {
			// Explicit near-zero guard: 1/1e-320 would otherwise overflow to +Inf.
			if abs(rhs) < 1e-15 { return 0, "division by zero or near-zero denominator" }
			value /= rhs
		}
		if math.is_nan(value) || math.is_inf(value, 0) { return 0, "non-finite product or quotient" }
	}
}

expr_sum :: proc(p: ^Expr_Parser, depth: int) -> (f64, string) {
	value, msg := expr_product(p, depth)
	if msg != "" { return 0, msg }
	for {
		op := expr_peek(p)
		if op != '+' && op != '-' { return value, "" }
		p.pos += 1
		rhs, err := expr_product(p, depth)
		if err != "" { return 0, err }
		if op == '+' {
			value += rhs
		} else {
			value -= rhs
		}
		if math.is_nan(value) || math.is_inf(value, 0) { return 0, "non-finite sum or difference" }
	}
}

// Shared evaluator: `param_idx` (when non-nil) turns every `$ref` into an O(1) lookup instead of
// a linear document_find_param scan per reference.
eval_expr_indexed :: proc(doc: ^ir.Document, param_idx: ^map[string]ir.Param_Id, expr_src: string) -> (f64, string) {
	p := Expr_Parser{doc = doc, params = param_idx, src = expr_src}
	value, msg := expr_sum(&p, 0)
	if msg != "" { return 0, msg }
	if p.pos != len(expr_src) { return 0, "unexpected trailing input in expression" }
	return value, ""
}

eval_expr :: proc(doc: ^ir.Document, expr_src: string) -> (f64, string) {
	return eval_expr_indexed(doc, nil, expr_src)
}

// Parses exactly one non-empty, non-comment line into `doc`. On failure the caller owns
// `doc` destruction; on success all strings are cloned into the document allocator.
parse_statement :: proc(
	doc: ^ir.Document,
	toks: []string,
	line_no: u32,
	param_idx: ^map[string]ir.Param_Id,
	feature_by_label: ^map[string]ir.Feature_Id,
) -> ir.Eval_Error {
	perr :: proc(line_no: u32, msg: string) -> ir.Eval_Error {
		return ir.Eval_Error{kind = .Parse_Failed, line = line_no, message = fmt.tprintf("line %d: %s", line_no, msg)}
	}

	switch toks[0] {
	case "doc":
		if len(toks) < 2 { return perr(line_no, "doc requires a name") }
		if len(toks) > 2 { return perr(line_no, fmt.tprintf("unexpected field '%s' on 'doc'", toks[2])) }
		name := unquote(toks[1])
		// document_init allocated the placeholder name with the document allocator.
		delete(doc.name, doc.params.allocator)
		doc.name = strings.clone(name, doc.params.allocator)
	case "tolerance":
		if len(toks) < 2 { return perr(line_no, "tolerance requires at least one field") }
		seen_linear := false
		seen_angular := false
		seen_chordal := false
		seen_scale := false
		for tok in toks[1:] {
			if strings.has_prefix(tok, "linear=") {
				if seen_linear { return perr(line_no, "duplicate tolerance field 'linear='") }
				seen_linear = true
				v, ok := strconv.parse_f64(tok[len("linear="):])
				if !ok || !is_finite_f64(v) || v <= 0 {
					return perr(line_no, "linear tolerance must be finite and > 0")
				}
				doc.tolerance.linear_mm = v
			} else if strings.has_prefix(tok, "angular=") {
				if seen_angular { return perr(line_no, "duplicate tolerance field 'angular='") }
				seen_angular = true
				v, ok := strconv.parse_f64(tok[len("angular="):])
				if !ok || !is_finite_f64(v) || v <= 0 {
					return perr(line_no, "angular tolerance must be finite and > 0")
				}
				doc.tolerance.angular_rad = v
			} else if strings.has_prefix(tok, "chordal=") {
				if seen_chordal { return perr(line_no, "duplicate tolerance field 'chordal='") }
				seen_chordal = true
				v, ok := strconv.parse_f64(tok[len("chordal="):])
				if !ok || !is_finite_f64(v) || v <= 0 {
					return perr(line_no, "chordal tolerance must be finite and > 0")
				}
				doc.tolerance.chordal_mm = v
			} else if strings.has_prefix(tok, "scale=") {
				if seen_scale { return perr(line_no, "duplicate tolerance field 'scale='") }
				seen_scale = true
				v, ok := strconv.parse_i64(tok[len("scale="):])
				if !ok || v <= 0 { return perr(line_no, "polygon scale must be a positive integer") }
				doc.tolerance.polygon_scale_inv = v
			} else {
				return perr(line_no, fmt.tprintf("unknown tolerance field '%s'", tok))
			}
		}
	case "param":
		if len(toks) < 4 {
			return perr(line_no, "expected: param \"key\" float <val> [min=..] [max=..] [unit=\"..\"]")
		}
		if toks[2] != "float" {
			return perr(line_no, fmt.tprintf("unsupported param type '%s' (only 'float')", toks[2]))
		}
		val, msg := eval_expr_indexed(doc, param_idx, toks[3])
		if msg != "" { return perr(line_no, fmt.tprintf("%s in '%s'", msg, toks[3])) }
		min_v := math.nan_f64()
		max_v := math.nan_f64()
		unit := ""
		for tok in toks[4:] {
			if strings.has_prefix(tok, "min=") {
				v, ok := strconv.parse_f64(tok[len("min="):])
				if !ok || !is_finite_f64(v) { return perr(line_no, "invalid min bound") }
				min_v = v
			} else if strings.has_prefix(tok, "max=") {
				v, ok := strconv.parse_f64(tok[len("max="):])
				if !ok || !is_finite_f64(v) { return perr(line_no, "invalid max bound") }
				max_v = v
			} else if strings.has_prefix(tok, "unit=") {
				unit = unquote(tok[len("unit="):])
			} else {
				return perr(line_no, fmt.tprintf("unknown param field '%s'", tok))
			}
		}
		id, p_err := ir.document_add_param_float(doc, unquote(toks[1]), val, min_v, max_v, unit)
		if p_err.kind != .None {
			p_err.line = line_no
			return p_err
		}
		if int(id) < len(doc.params) {
			param_idx^[doc.params[int(id)].key] = id
		}
	case "material":
		if len(toks) < 2 { return perr(line_no, "material requires a key") }
		color := [4]f32{0.8, 0.8, 0.8, 1.0}
		density := 1000.0
		proc_hint := ""
		for tok in toks[2:] {
			if strings.has_prefix(tok, "color=") {
				parts := split_fields(tok[len("color="):])
				if len(parts) != 4 {
					delete(parts)
					return perr(line_no, "material color requires r,g,b,a")
				}
				for c, ci in parts {
					fv, ok := strconv.parse_f64(c)
					if !ok || !is_finite_f64(fv) || fv < 0 || fv > 1 {
						delete(parts)
						return perr(line_no, fmt.tprintf("color component '%s' must be finite and in 0..1", c))
					}
					color[ci] = f32(fv)
				}
				delete(parts)
			} else if strings.has_prefix(tok, "density=") {
				dv, ok := strconv.parse_f64(tok[len("density="):])
				if !ok || !is_finite_f64(dv) || dv <= 0 {
					return perr(line_no, "density must be finite and > 0")
				}
				density = dv
			} else if strings.has_prefix(tok, "process=") {
				proc_hint = unquote(tok[len("process="):])
			} else {
				return perr(line_no, fmt.tprintf("unknown material field '%s'", tok))
			}
		}
		mat_key := unquote(toks[1])
		for m in doc.materials {
			if m.key == mat_key {
				return perr(line_no, fmt.tprintf("duplicate material key '%s'", mat_key))
			}
		}
		_ = ir.document_add_material(doc, mat_key, color, density, proc_hint)
	case "feature":
		if len(toks) < 3 { return perr(line_no, "feature requires label and kind") }
		label := unquote(toks[1])
		if _, exists := feature_by_label^[label]; exists {
			return perr(line_no, fmt.tprintf("duplicate feature label '%s'", label))
		}
		fk, okk := parse_feature_kind(toks[2])
		if !okk { return perr(line_no, fmt.tprintf("unknown feature kind '%s'", toks[2])) }

		params: [6]f64
		have_params := false
		have_deps := false
		sketch_id := ir.Sketch_Id(0)
		ref_path := ""
		deps := make([dynamic]ir.Feature_Id, context.temp_allocator)
		defer delete(deps)
		for tok in toks[3:] {
			if strings.has_prefix(tok, "p=") {
				if have_params { return perr(line_no, "duplicate p= argument list") }
				have_params = true
				args := tok[len("p="):]
				for pi := 0; ; pi += 1 {
					if pi >= len(params) { return perr(line_no, "expected at most six feature arguments") }
					comma := strings.index_byte(args, ',')
					arg := args
					if comma >= 0 { arg = args[:comma] }
					if len(strings.trim_space(arg)) == 0 {
						return perr(line_no, "empty argument in p= (expected six comma-separated values)")
					}
					value, msg := eval_expr_indexed(doc, param_idx, arg)
					if msg != "" { return perr(line_no, fmt.tprintf("%s in '%s'", msg, arg)) }
					params[pi] = value
					if comma < 0 { break }
					args = args[comma + 1:]
				}
			} else if strings.has_prefix(tok, "sketch=") {
				sv, ok := strconv.parse_u64(tok[len("sketch="):])
				if !ok || sv > MAX_U32 { return perr(line_no, "invalid sketch index (must fit u32)") }
				sketch_id = ir.Sketch_Id(u32(sv))
			} else if strings.has_prefix(tok, "ref=") {
				ref_path = unquote(tok[len("ref="):])
			} else if strings.has_prefix(tok, "deps=") {
				if have_deps { return perr(line_no, "duplicate deps= list") }
				have_deps = true
				elems := split_fields(tok[len("deps="):])
				for elem in elems {
					dep_id: ir.Feature_Id
					if !is_quoted(elem) && strings.has_prefix(elem, "#") {
						// Formatter fallback for an id that no longer resolves to a label.
						dv, ok := strconv.parse_u64(elem[1:])
						if !ok || dv == 0 {
							delete(elems)
							return perr(line_no, fmt.tprintf("invalid dependency id '%s' in deps=", elem))
						}
						dep_id = ir.Feature_Id(dv)
					} else {
						dep_label := unquote(elem)
						if len(dep_label) == 0 {
							delete(elems)
							return perr(line_no, "empty dependency label in deps=")
						}
						found_id, found := feature_by_label^[dep_label]
						if !found {
							delete(elems)
							return perr(line_no, fmt.tprintf("deps= references unknown feature '%s' (declare it first)", dep_label))
						}
						dep_id = found_id
					}
					append(&deps, dep_id)
				}
				delete(elems)
			} else {
				return perr(line_no, fmt.tprintf("unknown feature field '%s'", tok))
			}
		}
		if !have_params && feature_kind_requires_params(fk) {
			return perr(line_no, fmt.tprintf("feature '%s' (%s) requires p=<six comma-separated values>", label, toks[2]))
		}
		f_id := ir.document_add_feature(doc, label, fk, params, deps[:], sketch_id, ref_path)
		if len(doc.features) > 0 {
			feature_by_label^[doc.features[len(doc.features) - 1].label] = f_id
		}
	case "node":
		if len(toks) < 2 { return perr(line_no, "node requires a label") }
		parent: u32 = 0
		feat_id := ir.Feature_Id(0)
		mat_idx: u32 = 0
		for tok in toks[2:] {
			if strings.has_prefix(tok, "parent=") {
				v, ok := strconv.parse_u64(tok[len("parent="):])
				if !ok || v > MAX_U32 { return perr(line_no, "invalid node parent (must fit u32)") }
				if v > u64(len(doc.nodes)) {
					return perr(line_no, fmt.tprintf("node parent %d must be 0 or an earlier node index (<= %d)", v, len(doc.nodes)))
				}
				parent = u32(v)
			} else if strings.has_prefix(tok, "feature=") {
				raw_feature := tok[len("feature="):]
				if !is_quoted(raw_feature) && strings.has_prefix(raw_feature, "#") {
					// Formatter fallback for a body feature id that no longer resolves to a label.
					fv, ok := strconv.parse_u64(raw_feature[1:])
					if !ok || fv == 0 {
						return perr(line_no, fmt.tprintf("invalid feature id '%s' in feature=", raw_feature))
					}
					feat_id = ir.Feature_Id(fv)
				} else {
					fl := unquote(raw_feature)
					if len(fl) == 0 {
						feat_id = ir.Feature_Id(0)
					} else if found_id, found := feature_by_label^[fl]; found {
						feat_id = found_id
					} else {
						// Left unresolved on purpose: document_validate_spans reports it with context.
						feat_id = ir.derive_feature_id(0, fl)
					}
				}
			} else if strings.has_prefix(tok, "mat=") {
				v, ok := strconv.parse_u64(tok[len("mat="):])
				if !ok || v > MAX_U32 { return perr(line_no, "invalid node material index (must fit u32)") }
				mat_idx = u32(v)
			} else {
				return perr(line_no, fmt.tprintf("unknown node field '%s'", tok))
			}
		}
		_ = ir.document_add_node(doc, unquote(toks[1]), parent, feat_id, ir.IDENTITY_MAT4, mat_idx)
	case:
		return perr(line_no, fmt.tprintf("unknown directive '%s'", toks[0]))
	}
	return {}
}

parse :: proc(src: string, out: ^ir.Document, allocator := context.allocator) -> ir.Eval_Error {
	if out == nil {
		return ir.Eval_Error{kind = .Parse_Failed, message = "hwcad_text.parse requires a non-nil output document"}
	}
	doc: ir.Document
	ir.document_init(&doc, "untitled", ir.DEFAULT_TOLERANCE, allocator)

	// Scratch indexes for the whole parse: O(1) `$param` and dependency resolution, and
	// duplicate-label detection. Both live in the temp arena and are freed on every exit path.
	param_idx := make(map[string]ir.Param_Id, 16, context.temp_allocator)
	defer delete(param_idx)
	feature_by_label := make(map[string]ir.Feature_Id, 16, context.temp_allocator)
	defer delete(feature_by_label)

	unterminated_err :: proc(line_no: u32) -> ir.Eval_Error {
		return ir.Eval_Error{
			kind = .Parse_Failed,
			line = line_no,
			message = fmt.tprintf("line %d: unterminated quoted string", line_no),
		}
	}
	// One reusable token buffer for the whole parse; `tokenize_line` clears it per line.
	toks := make([dynamic]string, context.temp_allocator)
	defer delete(toks)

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
		unterminated := tokenize_line(line, &toks)
		if len(toks) == 0 {
			if unterminated {
				ir.document_destroy(&doc)
				return unterminated_err(line_no)
			}
			continue
		}
		if unterminated && strings.has_prefix(toks[0], "\"") {
			ir.document_destroy(&doc)
			return unterminated_err(line_no)
		}
		line_err := parse_statement(&doc, toks[:], line_no, &param_idx, &feature_by_label)
		if line_err.kind != .None {
			ir.document_destroy(&doc)
			return line_err
		}
		// Structural errors win (e.g. `feature "a box p=1,2,3` reports the missing label/kind);
		// otherwise a line whose only defect is an unterminated quote must not pass silently.
		if unterminated {
			ir.document_destroy(&doc)
			return unterminated_err(line_no)
		}
	}

	// Final gate: span bounds, tolerance ranges, and cross references must all hold before the
	// document is handed back to the caller.
	if validate_err := ir.document_validate_spans(&doc); validate_err.kind != .None {
		ir.document_destroy(&doc)
		return validate_err
	}

	out^ = doc
	return {}
}
