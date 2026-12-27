package step_p21

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strconv"

// Role: Streaming zero-copy ISO-10303-21 lexer, HEADER/DATA parser, and lazy argument-list decoder.
// Wiring: Handles comments, escaped strings, complex entities, AP242 DATA(...) sections, and SwSTEP spacing.

// Hard ceiling for nested `((((...` argument lists; deeper input is reported as malformed
// instead of overflowing the stack on adversarial files.
MAX_LIST_DEPTH :: 64

// Initial scratch capacity for one argument list (values only live until the list closes).
LIST_SCRATCH_CAP :: 16

// Hard ceiling for values materialized by one `parse_args` call (top level plus all nested
// lists). A crafted entity with a multi-megabyte argument run otherwise forces a `Value`
// array in the hundreds of megabytes; past this bound the run is reported malformed.
MAX_ARGS_VALUES :: 1 << 20

// Byte-wise `strings.has_prefix` for a fixed literal at a known position: avoids building a
// temporary string from the whole remaining file just to test a 16-byte keyword.
@(private = "file")
has_literal_at :: proc(src: []byte, pos: int, lit: string) -> bool {
	if pos < 0 || pos + len(lit) > len(src) {
		return false
	}
	for i := 0; i < len(lit); i += 1 {
		if src[pos + i] != lit[i] {
			return false
		}
	}
	return true
}

is_ws :: proc(b: byte) -> bool {
	return b == ' ' || b == '\t' || b == '\r' || b == '\n'
}

is_digit :: proc(b: byte) -> bool {
	return b >= '0' && b <= '9'
}

is_ident :: proc(b: byte) -> bool {
	return (b >= 'A' && b <= 'Z') || (b >= 'a' && b <= 'z') || (b >= '0' && b <= '9') || b == '_'
}

skip_ws_and_comments :: proc(src: []byte, pos: ^int) {
	n := len(src)
	p := pos^
	for p < n {
		b := src[p]
		if is_ws(b) {
			p += 1
			continue
		}
		if b == '/' && p + 1 < n && src[p + 1] == '*' {
			p += 2
			for p + 1 < n && !(src[p] == '*' && src[p + 1] == '/') {
				p += 1
			}
			if p + 1 < n {
				p += 2
			} else {
				p = n
			}
			continue
		}
		break
	}
	pos^ = p
}

count_line :: proc(src: []byte, offset: int) -> u32 {
	line: u32 = 1
	end := min(offset, len(src))
	for i := 0; i < end; i += 1 {
		if src[i] == '\n' {
			line += 1
		}
	}
	return line
}

// Advances past a balanced (...) starting at src[pos^] == '('.
// Returns inner slice (excluding outer parens) and positions pos^ right after ')'.
scan_balanced_parens :: proc(src: []byte, pos: ^int) -> (inner: string, ok: bool) {
	n := len(src)
	if pos^ >= n || src[pos^] != '(' {
		return "", false
	}
	start := pos^ + 1
	p := start
	depth := 1
	for p < n && depth > 0 {
		b := src[p]
		if b == '\'' {
			p += 1
			for p < n {
				if src[p] == '\'' {
					p += 1
					if p < n && src[p] == '\'' {
						p += 1
						continue
					}
					break
				}
				p += 1
			}
			continue
		}
		if b == '/' && p + 1 < n && src[p + 1] == '*' {
			p += 2
			for p + 1 < n && !(src[p] == '*' && src[p + 1] == '/') {
				p += 1
			}
			p = min(n, p + 2)
			continue
		}
		if b == '(' {
			depth += 1
		} else if b == ')' {
			depth -= 1
			if depth == 0 {
				inner = string(src[start:p])
				pos^ = p + 1
				return inner, true
			}
		}
		p += 1
	}
	return "", false
}

// Scans forward until ';' outside strings/comments.
skip_to_semi :: proc(src: []byte, pos: ^int) -> bool {
	n := len(src)
	p := pos^
	for p < n {
		b := src[p]
		if b == '\'' {
			p += 1
			for p < n {
				if src[p] == '\'' {
					p += 1
					if p < n && src[p] == '\'' {
						p += 1
						continue
					}
					break
				}
				p += 1
			}
			continue
		}
		if b == '/' && p + 1 < n && src[p + 1] == '*' {
			p += 2
			for p + 1 < n && !(src[p] == '*' && src[p + 1] == '/') {
				p += 1
			}
			p = min(n, p + 2)
			continue
		}
		if b == ';' {
			pos^ = p + 1
			return true
		}
		p += 1
	}
	pos^ = p
	return false
}

// Allocation-free ASCII case-insensitive substring test: classifying the schema of every file in
// a large sweep must not grow `context.temp_allocator` with a full-string uppercase copy.
@(private = "file")
p21_contains_fold :: proc(haystack: string, needle: string) -> bool {
	n := len(needle)
	if n == 0 {
		return true
	}
	if n > len(haystack) {
		return false
	}
	for i in 0 ..= len(haystack) - n {
		matched := true
		for j in 0 ..< n {
			a := haystack[i + j]
			b := needle[j]
			if a >= 'A' && a <= 'Z' {
				a += 'a' - 'A'
			}
			if b >= 'A' && b <= 'Z' {
				b += 'a' - 'A'
			}
			if a != b {
				matched = false
				break
			}
		}
		if matched {
			return true
		}
	}
	return false
}

classify_schema :: proc(raw: string) -> Schema_Kind {
	if p21_contains_fold(raw, "AP242") || p21_contains_fold(raw, "MANAGED_MODEL_BASED_3D_ENGINEERING") {
		return .AP242
	}
	if p21_contains_fold(raw, "AUTOMOTIVE_DESIGN") || p21_contains_fold(raw, "AP214") {
		return .AP214
	}
	if p21_contains_fold(raw, "CONFIG_CONTROL_DESIGN") || p21_contains_fold(raw, "AP203") {
		return .AP203
	}
	return .Unknown
}

parse_ident :: proc(src: []byte, pos: ^int) -> string {
	start := pos^
	n := len(src)
	for pos^ < n && is_ident(src[pos^]) {
		pos^ += 1
	}
	return string(src[start:pos^])
}

// Consumes every digit, reporting failure on an empty run or on u32 overflow.
// The cursor always advances past the whole digit run so callers never re-lex mid-number.
parse_u32 :: proc(src: []byte, pos: ^int) -> (u32, bool) {
	start := pos^
	n := len(src)
	val: u64 = 0
	overflow := false
	for pos^ < n && is_digit(src[pos^]) {
		if !overflow {
			val = val * 10 + u64(src[pos^] - '0')
			if val > u64(max(u32)) {
				overflow = true
			}
		}
		pos^ += 1
	}
	if pos^ == start || overflow {
		return 0, false
	}
	return u32(val), true
}

// Powers of ten that f64 represents exactly. Because both operands of the fast-path scale are
// exact, `mant * / 10^exp10` rounds exactly once and therefore matches `strconv.parse_f64` bit
// for bit. Kept as a package-level var so runtime indexing emits zero stack copy.
@(private = "file")
POW10_EXACT_F64 := [23]f64{
	1.0, 1.0e1, 1.0e2, 1.0e3, 1.0e4, 1.0e5, 1.0e6, 1.0e7, 1.0e8, 1.0e9, 1.0e10, 1.0e11,
	1.0e12, 1.0e13, 1.0e14, 1.0e15, 1.0e16, 1.0e17, 1.0e18, 1.0e19, 1.0e20, 1.0e21, 1.0e22,
}

// Mantissas up to 2^53 convert to f64 exactly; beyond that the fast path bails to `strconv`.
@(private = "file")
MAX_EXACT_MANT :: 1 << 53

// Largest exact power-of-ten scale in `POW10_EXACT_F64`.
@(private = "file")
MAX_EXACT_EXP10 :: 22

// Guard rails that keep the accumulator far away from u64 overflow on pathological digit runs.
@(private = "file")
MAX_FAST_DIGITS :: 30
@(private = "file")
MAX_FAST_EXP_DIGITS :: 3

// Allocation-free exact decimal scan: `[-] digits [. [digits]] [(e|E) [+|-] digits]`.
// Handles trailing-dot STEP reals (`0.`, `-12.`) directly. Anything the exact path cannot
// reproduce (plus-signed tokens, extra trailing bytes, more digits than the limits above, or
// |exp10| > 22) returns `false` so the caller keeps the original `strconv.parse_f64` behaviour.
@(private = "file")
parse_real_fast :: #force_inline proc(tok: string) -> (value: f64, ok: bool) {
	n := len(tok)
	if n == 0 {
		return 0, false
	}
	p := 0
	negative := false
	if tok[0] == '-' {
		negative = true
		p = 1
	}
	mant: u64 = 0
	digits := 0
	frac_digits := 0
	saw_dot := false
	for p < n {
		c := tok[p]
		if c >= '0' && c <= '9' {
			if mant > MAX_EXACT_MANT || digits >= MAX_FAST_DIGITS {
				return 0, false
			}
			mant = mant * 10 + u64(c - '0')
			digits += 1
			if saw_dot {
				frac_digits += 1
			}
			p += 1
			continue
		}
		if c == '.' {
			if saw_dot {
				return 0, false
			}
			saw_dot = true
			p += 1
			continue
		}
		break
	}
	// Allow trailing-dot STEP reals (`0.`, `-12.`, `1.E-3`) on the fast path too.
	if digits == 0 {
		return 0, false
	}
	exp10 := -frac_digits
	if p < n && (tok[p] == 'e' || tok[p] == 'E') {
		p += 1
		esign := 1
		if p < n {
			if tok[p] == '+' {
				p += 1
			} else if tok[p] == '-' {
				esign = -1
				p += 1
			}
		}
		edigits := 0
		eval := 0
		for p < n && tok[p] >= '0' && tok[p] <= '9' {
			edigits += 1
			if edigits > MAX_FAST_EXP_DIGITS {
				return 0, false
			}
			eval = eval * 10 + int(tok[p] - '0')
			p += 1
		}
		if edigits == 0 {
			return 0, false
		}
		exp10 += esign * eval
	}
	if p != n || mant > MAX_EXACT_MANT {
		return 0, false
	}
	if exp10 < -MAX_EXACT_EXP10 || exp10 > MAX_EXACT_EXP10 {
		return 0, false
	}
	v := f64(mant)
	if exp10 > 0 {
		v = v * POW10_EXACT_F64[exp10]
	} else if exp10 < 0 {
		v = v / POW10_EXACT_F64[-exp10]
	}
	if negative {
		v = -v
	}
	return v, true
}

// Decimal real token produced by the value lexer. The inline exact scan above covers the
// overwhelming majority of tokens; `strconv.parse_f64` remains the fallback (and its verbatim
// behaviour, including the trailing-dot forms `0.` / `-12.` recovered from the integer part,
// is unchanged).
@(private = "file")
parse_real_tok :: proc(tok: string) -> (value: f64, ok: bool) {
	if v, fast := parse_real_fast(tok); fast {
		return v, true
	}
	if v, good := strconv.parse_f64(tok); good {
		// Out-of-range exponents (`1E400`) parse "successfully" as +/-Inf. Report them as
		// unparsable so callers set `bad` instead of leaking non-finite coordinates into geometry.
		if math.is_nan(v) || math.is_inf(v, 0) {
			return 0, false
		}
		return v, true
	}
	if len(tok) < 2 || tok[len(tok) - 1] != '.' {
		return 0, false
	}
	iv, ok_int := strconv.parse_i64(tok[:len(tok) - 1])
	if !ok_int {
		return 0, false
	}
	return f64(iv), true
}

parse_header_entity :: proc(f: ^File, name: string, args_raw: string) {
	switch name {
	case "FILE_SCHEMA":
		pa := parse_args(args_raw, context.temp_allocator)
		defer parsed_args_destroy(&pa)
		if pa.top.count >= 1 {
			first := pa.values[pa.top.offset]
			if first.kind == .List && first.list.count >= 1 {
				sv := pa.values[first.list.offset]
				if sv.kind == .String {
					f.raw_schema = sv.str_val
					f.schema = classify_schema(sv.str_val)
				}
			}
		}
	case "FILE_NAME":
		pa := parse_args(args_raw, context.temp_allocator)
		defer parsed_args_destroy(&pa)
		if pa.top.count >= 1 && pa.values[pa.top.offset].kind == .String {
			f.file_name = pa.values[pa.top.offset].str_val
		}
		if pa.top.count >= 6 && pa.values[pa.top.offset + 5].kind == .String {
			f.originating_system = pa.values[pa.top.offset + 5].str_val
		}
	}
}

parse_complex_parts :: proc(f: ^File, inner: string, base_offset: int, src: []byte) -> (Span_U32, Parse_Error) {
	bytes := transmute([]byte)inner
	p := 0
	n := len(bytes)
	start_idx := u32(len(f.complex_parts))
	for p < n {
		skip_ws_and_comments(bytes, &p)
		if p >= n {
			break
		}
		tname := parse_ident(bytes, &p)
		if len(tname) == 0 {
			return {}, Parse_Error{
				byte_offset = base_offset + p,
				line        = count_line(src, base_offset + p),
				message     = "expected entity type name inside complex entity",
			}
		}
		skip_ws_and_comments(bytes, &p)
		args_raw := ""
		if p < n && bytes[p] == '(' {
			var_args, ok := scan_balanced_parens(bytes, &p)
			if !ok {
				return {}, Parse_Error{
					byte_offset = base_offset + p,
					line        = count_line(src, base_offset + p),
					message     = fmt.tprintf("unclosed parens in complex part '%s'", tname),
				}
			}
			args_raw = var_args
		}
		append(&f.complex_parts, Complex_Part{type_name = tname, args_raw = args_raw})
	}
	return Span_U32{offset = start_idx, count = u32(len(f.complex_parts)) - start_idx}, {}
}

// The dense id table is filled bytewise with 0xFF, which is only the absent sentinel while
// DENSE_ABSENT is all-ones; fail the build rather than corrupting lookups if it ever changes.
#assert(DENSE_ABSENT == max(u32))

parse :: proc(src: []byte, out: ^File, allocator := context.allocator, build_id_map := true) -> Parse_Error {
	// Pre-estimate entity count (~80 source bytes/entity, ~56 B per Entity in memory) clamped to
	// [16, 1 << 20]: avoids repeated regrowth on large files without over-reserving on comment- or
	// string-heavy inputs.
	est := min(max(len(src) / 80, 16), 1 << 20)
	f := File{
		source        = src,
		entities      = make([dynamic]Entity, 0, est, allocator),
		complex_parts = make([dynamic]Complex_Part, 0, max(16, est / 32), allocator),
		allocator     = allocator,
	}
	// The id -> entity index is built in one linear pass after the DATA sections close, when both
	// `max_id` and the final entity count are known: a dense table needs no hashing at all, and
	// the sparse fallback is sized exactly instead of by a rough pre-estimate.

	fail :: proc(f: ^File, src: []byte, off: int, msg: string) -> Parse_Error {
		file_destroy(f)
		return Parse_Error{byte_offset = off, line = count_line(src, off), message = msg}
	}

	p := 0
	n := len(src)
	// Tolerate a UTF-8 BOM written by Windows tools in front of the magic line.
	if n >= 3 && src[0] == 0xEF && src[1] == 0xBB && src[2] == 0xBF {
		p = 3
	}
	skip_ws_and_comments(src, &p)
	if !has_literal_at(src, p, "ISO-10303-21;") {
		return fail(&f, src, p, "missing ISO-10303-21; header")
	}
	p += len("ISO-10303-21;")

	// Parse HEADER; ... ENDSEC;
	skip_ws_and_comments(src, &p)
	kw := parse_ident(src, &p)
	if kw != "HEADER" {
		return fail(&f, src, p, fmt.tprintf("expected HEADER, got '%s'", kw))
	}
	skip_ws_and_comments(src, &p)
	if p >= n || src[p] != ';' {
		return fail(&f, src, p, "expected ';' after HEADER")
	}
	p += 1

	for p < n {
		skip_ws_and_comments(src, &p)
		if p >= n {
			return fail(&f, src, p, "unexpected EOF inside HEADER")
		}
		hname := parse_ident(src, &p)
		if hname == "ENDSEC" {
			skip_ws_and_comments(src, &p)
			if p >= n || src[p] != ';' {
				return fail(&f, src, p, "expected ';' after HEADER ENDSEC")
			}
			p += 1
			break
		}
		skip_ws_and_comments(src, &p)
		if p < n && src[p] == '(' {
			args_raw, ok := scan_balanced_parens(src, &p)
			if !ok {
				return fail(&f, src, p, fmt.tprintf("unclosed parens in HEADER '%s'", hname))
			}
			parse_header_entity(&f, hname, args_raw)
		}
		if !skip_to_semi(src, &p) {
			return fail(&f, src, p, fmt.tprintf("missing ';' after HEADER '%s'", hname))
		}
	}

	// Parse zero or more DATA [ (...) ] ; ... ENDSEC; sections until END-ISO-10303-21;
	saw_end := false
	for p < n {
		skip_ws_and_comments(src, &p)
		if p >= n {
			break
		}
		if has_literal_at(src, p, "END-ISO-10303-21;") {
			saw_end = true
			break
		}
		// Some files include optional ANCHOR/REFERENCE/SIGNATURE sections; skip unknown sections cleanly.
		sec_kw := parse_ident(src, &p)
		if sec_kw == "" {
			return fail(&f, src, p, fmt.tprintf("unexpected character '%c' between sections", src[p]))
		}
		skip_ws_and_comments(src, &p)
		if p < n && src[p] == '(' {
			if _, ok := scan_balanced_parens(src, &p); !ok {
				return fail(&f, src, p, fmt.tprintf("unclosed parens in section header '%s'", sec_kw))
			}
			skip_ws_and_comments(src, &p)
		}
		if p >= n || src[p] != ';' {
			return fail(&f, src, p, fmt.tprintf("expected ';' after section '%s'", sec_kw))
		}
		p += 1

		if sec_kw != "DATA" {
			// Skip non-DATA section until ENDSEC;
			for p < n {
				skip_ws_and_comments(src, &p)
				tok := parse_ident(src, &p)
				if tok == "ENDSEC" {
					skip_ws_and_comments(src, &p)
					if p < n && src[p] == ';' { p += 1 }
					break
				}
				if !skip_to_semi(src, &p) {
					return fail(&f, src, p, "unterminated non-DATA section")
				}
			}
			continue
		}

		// Parse DATA entities
		for p < n {
			skip_ws_and_comments(src, &p)
			if p >= n {
				return fail(&f, src, p, "unexpected EOF inside DATA section (missing ENDSEC;)")
			}
			if src[p] != '#' {
				if has_literal_at(src, p, "END-ISO-10303-21;") {
					return fail(&f, src, p, "found END-ISO-10303-21; inside DATA before ENDSEC; (missing ENDSEC;)")
				}
				tok := parse_ident(src, &p)
				if tok == "ENDSEC" {
					skip_ws_and_comments(src, &p)
					if p >= n || src[p] != ';' {
						return fail(&f, src, p, "expected ';' after DATA ENDSEC")
					}
					p += 1
					break
				}
				if tok == "" {
					return fail(&f, src, p, fmt.tprintf("expected '#' or ENDSEC in DATA, got '%c'", src[p]))
				}
				return fail(&f, src, p, fmt.tprintf("expected '#' or ENDSEC in DATA, got '%s'", tok))
			}
			p += 1
			eid, ok_id := parse_u32(src, &p)
			if !ok_id {
				return fail(&f, src, p, "invalid entity id after '#'")
			}
			if eid == 0 {
				return fail(&f, src, p, "entity id #0 is invalid (P21 instance ids start at #1)")
			}
			skip_ws_and_comments(src, &p)
			if p >= n || src[p] != '=' {
				return fail(&f, src, p, fmt.tprintf("expected '=' after #%d", eid))
			}
			p += 1
			skip_ws_and_comments(src, &p)
			if p >= n {
				return fail(&f, src, p, fmt.tprintf("unexpected EOF in entity #%d", eid))
			}

			ent := Entity{id = eid}
			if src[p] == '(' {
				ent.is_complex = true
				inner_off := p + 1
				inner, ok := scan_balanced_parens(src, &p)
				if !ok {
					return fail(&f, src, p, fmt.tprintf("unclosed complex entity #%d", eid))
				}
				ent.args_raw = inner
				parts, perr := parse_complex_parts(&f, inner, inner_off, src)
				if perr.message != "" {
					file_destroy(&f)
					return perr
				}
				ent.parts = parts
			} else {
				tname := parse_ident(src, &p)
				if len(tname) == 0 {
					return fail(&f, src, p, fmt.tprintf("missing entity type name in #%d", eid))
				}
				ent.type_name = tname
				skip_ws_and_comments(src, &p)
				if p >= n || src[p] != '(' {
					return fail(&f, src, p, fmt.tprintf("expected '(' after %s in #%d", tname, eid))
				}
				args_raw, ok := scan_balanced_parens(src, &p)
				if !ok {
					return fail(&f, src, p, fmt.tprintf("unclosed args in #%d (%s)", eid, tname))
				}
				ent.args_raw = args_raw
			}

			skip_ws_and_comments(src, &p)
			if p >= n || src[p] != ';' {
				return fail(&f, src, p, fmt.tprintf("expected ';' at end of #%d", eid))
			}
			p += 1

			// Duplicate ids are reported while the index is built below, so the hot loop keeps no
			// hash probe (and no hash-table allocation) per entity.
			append(&f.entities, ent)
			if eid > f.max_id {
				f.max_id = eid
			}
		}
	}

	if !saw_end {
		return fail(&f, src, p, "missing END-ISO-10303-21; terminator")
	}

	// Build the id -> entity index once `max_id` and the entity count are final. A dense table is
	// authoritative whenever the id range is not wildly sparse: no hashing, no rehashing, one
	// linear fill. Ids that are too sparse (or too large to materialize) keep the hash fallback.
	if build_id_map && len(f.entities) > 0 {
		dense_limit := max(u64(len(f.entities)) * 4, u64(1024))
		// Cap dense index table at 16M entries (64 MB) so sparse adversarial ids fall back to the map.
		if u64(f.max_id) + 1 <= min(dense_limit, u64(1) << 24) {
			f.dense_index = make([]u32, int(f.max_id) + 1, allocator)
			// DENSE_ABSENT is all-ones u32 (pinned by the #assert above), so one bytewise fill
			// replaces the per-element sentinel loop.
			if len(f.dense_index) > 0 {
				mem.set(raw_data(f.dense_index), 0xFF, len(f.dense_index) * size_of(u32))
			}
			for i in 0 ..< len(f.entities) {
				eid := f.entities[i].id
				if f.dense_index[eid] != DENSE_ABSENT {
					return fail(&f, src, p, fmt.tprintf("duplicate entity id #%d in DATA section", eid))
				}
				f.dense_index[eid] = u32(i)
			}
		} else {
			f.id_to_index = make(map[u32]u32, len(f.entities), allocator)
			for i in 0 ..< len(f.entities) {
				eid := f.entities[i].id
				if _, dup := f.id_to_index[eid]; dup {
					return fail(&f, src, p, fmt.tprintf("duplicate entity id #%d in DATA section", eid))
				}
				f.id_to_index[eid] = u32(i)
			}
		}
	}

	// Never leak a previously populated `out` when the same File is reused across parses.
	if out.allocator.procedure != nil {
		file_destroy(out)
	}
	out^ = f
	return {}
}

// Parses a comma-separated value run starting at src[pos^] up to the closing ')'.
// Values are buffered on the caller-owned `scratch` stack and only copied into `out` when the
// list closes, so a nested list costs zero allocations instead of one temp array per level.
// `top_level` marks the outermost run, whose input slice stops at the list's own end (the
// caller already cut the closing ')'), so EOF there is a clean terminator rather than an error.
// `bad^` reports that the run hit a malformed token, an unterminated string, or too much nesting.
parse_list_into :: proc(
	src: []byte,
	pos: ^int,
	out: ^[dynamic]Value,
	scratch: ^[dynamic]Value,
	depth: int,
	top_level: bool,
	bad: ^bool,
) -> Span_U32 {
	if depth > MAX_LIST_DEPTH {
		bad^ = true
		return Span_U32{}
	}
	mark := len(scratch^)
	n := len(src)
	outer: for {
		skip_ws_and_comments(src, pos)
		if pos^ >= n {
			// EOF closes the outer run cleanly; inside a nested list it means a missing ')'.
			if !top_level {
				bad^ = true // unterminated list
			}
			break
		}
		if src[pos^] == ')' {
			break
		}
		b := src[pos^]
		val: Value
		switch {
		case b == '$':
			val.kind = .Null
			pos^ += 1
		case b == '*':
			val.kind = .Derived
			pos^ += 1
		case b == '\'':
			pos^ += 1
			s_start := pos^
			closed := false
			for pos^ < n {
				if src[pos^] == '\'' {
					if pos^ + 1 < n && src[pos^ + 1] == '\'' {
						pos^ += 2
						continue
					}
					closed = true
					break
				}
				pos^ += 1
			}
			if !closed {
				bad^ = true // unterminated string at EOF
				break outer
			}
			val.kind = .String
			val.str_val = string(src[s_start:pos^])
			pos^ += 1
		case b == '"':
			// Part 21 binary literal ("0F1A..."): kept as a raw string payload.
			pos^ += 1
			bin_start := pos^
			closed := false
			for pos^ < n {
				if src[pos^] == '"' {
					closed = true
					break
				}
				pos^ += 1
			}
			if !closed {
				bad^ = true
				break outer
			}
			val.kind = .String
			val.str_val = string(src[bin_start:pos^])
			pos^ += 1
		case b == '.':
			pos^ += 1
			e_start := pos^
			for pos^ < n && is_ident(src[pos^]) {
				pos^ += 1
			}
			if pos^ == e_start || pos^ >= n || src[pos^] != '.' {
				bad^ = true // malformed enumeration
				break outer
			}
			val.kind = .Enum
			val.str_val = string(src[e_start:pos^])
			pos^ += 1
		case b == '#':
			pos^ += 1
			rid, ok_ref := parse_u32(src, pos)
			if !ok_ref || rid == 0 {
				bad^ = true // missing/overflowing/zero reference
				break outer
			}
			val.kind = .Ref
			val.ref_id = rid
		case b == '(':
			pos^ += 1
			val.kind = .List
			val.list = parse_list_into(src, pos, out, scratch, depth + 1, false, bad)
			if bad^ {
				break outer
			}
			skip_ws_and_comments(src, pos)
			if pos^ >= n || src[pos^] != ')' {
				bad^ = true
				break outer
			}
			pos^ += 1
		case is_digit(b) || b == '-' || b == '+':
			num_start := pos^
			if b == '-' || b == '+' {
				pos^ += 1
			}
			dig_start := pos^
			for pos^ < n && is_digit(src[pos^]) {
				pos^ += 1
			}
			if pos^ == dig_start {
				bad^ = true
				break outer
			}
			is_real := false
			if pos^ < n && src[pos^] == '.' {
				is_real = true
				pos^ += 1
				for pos^ < n && is_digit(src[pos^]) {
					pos^ += 1
				}
			}
			if pos^ < n && (src[pos^] == 'E' || src[pos^] == 'e') {
				ep := pos^ + 1
				if ep < n && (src[ep] == '+' || src[ep] == '-') {
					ep += 1
				}
				if ep < n && is_digit(src[ep]) {
					is_real = true
					for ep < n && is_digit(src[ep]) {
						ep += 1
					}
					pos^ = ep
				}
			}
			tok := string(src[num_start:pos^])
			ok_num := false
			if is_real {
				val.kind = .Real
				val.real_val, ok_num = parse_real_tok(tok)
			} else {
				val.kind = .Int
				iv, ok_int := strconv.parse_i64(tok)
				if ok_int {
					val.int_val = iv
					val.real_val = f64(iv)
					ok_num = true
				} else {
					// Beyond i64: keep the magnitude as a real instead of truncating to 0.
					val.kind = .Real
					val.real_val, ok_num = parse_real_tok(tok)
				}
			}
			if !ok_num {
				bad^ = true // unparsable numeric token: report instead of emitting 0 / 0.0
				break outer
			}
		case:
			kw := parse_ident(src, pos)
			if len(kw) == 0 {
				bad^ = true // unrecognized byte: report instead of silently truncating the list
				break outer
			}
			val.kind = .Typed
			val.str_val = kw
			skip_ws_and_comments(src, pos)
			if pos^ < n && src[pos^] == '(' {
				pos^ += 1
				val.list = parse_list_into(src, pos, out, scratch, depth + 1, false, bad)
				if bad^ {
					break outer
				}
				skip_ws_and_comments(src, pos)
				if pos^ >= n || src[pos^] != ')' {
					bad^ = true
					break outer
				}
				pos^ += 1
			}
		}
		append(scratch, val)
		if len(out^) + len(scratch^) > MAX_ARGS_VALUES {
			bad^ = true // crafted argument run: refuse to materialize more values
			break outer
		}
		skip_ws_and_comments(src, pos)
		if pos^ >= n {
			if !top_level {
				bad^ = true
			}
			break
		}
		if src[pos^] == ',' {
			pos^ += 1
			continue
		}
		if src[pos^] == ')' {
			break
		}
		bad^ = true // trailing garbage between values
		break
	}

	count := len(scratch^) - mark
	if count > 0 && len(out^) + count > MAX_ARGS_VALUES {
		bad^ = true
		resize(scratch, mark)
		return Span_U32{}
	}
	offset := u32(len(out^))
	if count > 0 {
		tail := scratch^[mark:]
		append(out, ..tail)
	}
	resize(scratch, mark)
	return Span_U32{offset = offset, count = u32(count)}
}

// Lazily parse a single entity's raw argument string into a flat contiguous Parsed_Args buffer.
parse_args :: proc(args_raw: string, allocator := context.allocator) -> Parsed_Args {
	// Pre-size from the raw length (~6 bytes per value) so the common entity needs no regrowth,
	// but never reserve more than a few thousand slots for a single outlier record.
	cap_hint := clamp(len(args_raw) / 6, 4, 4096)
	pa := Parsed_Args{values = make([dynamic]Value, 0, cap_hint, allocator)}
	if len(args_raw) == 0 {
		return pa
	}
	// One reusable stack for every nesting level of this argument string; freed on return so
	// repeated parse_args calls cannot accumulate temporaries.
	scratch := make([dynamic]Value, 0, LIST_SCRATCH_CAP, context.temp_allocator)
	defer delete(scratch)
	p := 0
	bad := false
	// The caller's slice already stops at the list's closing ')', so this run is top level.
	pa.top = parse_list_into(transmute([]byte)args_raw, &p, &pa.values, &scratch, 1, true, &bad)
	return pa
}
