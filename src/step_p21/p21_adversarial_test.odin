package step_p21

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// Role: Adversarial / edge-case suite for the zero-copy ISO-10303-21 reader.
// Wiring: Exercises complex entity records, nested lists, typed parameters, doubled-quote
// literals, comments (incl. CRLF), scientific reals, truncation/malformed inputs, oversized and
// duplicate instance ids — every case under a `core:mem` Tracking_Allocator so a single leaked
// allocation or a mismatched `delete` fails the suite.

// Absolute-ish tolerance for parsed reals: STEP reals in this suite are short decimal literals,
// so 1e-12 (relative-floor 1.0) accepts only bit-level agreement or a genuine regression.
P21A_EPS :: 1e-12

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Reports leaked allocations / bad frees, then tears the tracker down. Registered with `defer`
// first in each `@(test)` so it runs after every helper (and its defers) has released memory.
p21a_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, what: string) {
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%s: leaked %d allocations",
		what,
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"%s: saw %d bad frees",
		what,
		len(tracker.bad_free_array),
	)
	mem.tracking_allocator_destroy(tracker)
}

// Relative-floor closeness test so both tiny (1.5E-03) and large (-2.E+4) STEP reals are checked
// without hand-tuned per-case epsilons.
p21a_close :: proc(a: f64, b: f64) -> bool {
	scale := max(math.abs(a), math.abs(b))
	return math.abs(a - b) <= P21A_EPS * max(1.0, scale)
}

p21a_append_str :: proc(buf: ^[dynamic]byte, s: string) {
	for i in 0 ..< len(s) {
		append(buf, s[i])
	}
}

p21a_append_u32 :: proc(buf: ^[dynamic]byte, v: u32) {
	digits: [10]byte
	n := 0
	x := v
	for {
		digits[n] = byte('0' + x % 10)
		n += 1
		x /= 10
		if x == 0 {
			break
		}
	}
	for i := n - 1; i >= 0; i -= 1 {
		append(buf, digits[i])
	}
}

// Rewrites every LF as CRLF so the same fixture can be exercised with the Windows line endings
// that real SolidWorks/Windows STEP writers emit.
p21a_crlf :: proc(src: string, alloc: mem.Allocator) -> []byte {
	extra := 0
	for i in 0 ..< len(src) {
		if src[i] == '\n' {
			extra += 1
		}
	}
	out := make([]byte, len(src) + extra, alloc)
	j := 0
	for i in 0 ..< len(src) {
		c := src[i]
		if c == '\n' {
			out[j] = '\r'
			out[j + 1] = '\n'
			j += 2
		} else {
			out[j] = c
			j += 1
		}
	}
	return out
}

// `#1 = DEEP(` + `open` '(' + `1.0` + `open` ')' + `);` inside a minimal P21 envelope.
p21a_deep_src :: proc(alloc: mem.Allocator, open: int) -> [dynamic]byte {
	head := "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = DEEP("
	tail := ");\nENDSEC;\nEND-ISO-10303-21;\n"
	mid := "1.0"
	out := make([dynamic]byte, 0, len(head) + 2 * open + len(mid) + len(tail), alloc)
	p21a_append_str(&out, head)
	for _ in 0 ..< open {
		append(&out, byte('('))
	}
	p21a_append_str(&out, mid)
	for _ in 0 ..< open {
		append(&out, byte(')'))
	}
	p21a_append_str(&out, tail)
	return out
}

// One trivial entity per id 1..count, so the dense id table (and its absent-id sentinel) is
// exercised at a size that no longer fits "one entity, one slot".
p21a_many_src :: proc(alloc: mem.Allocator, count: u32) -> [dynamic]byte {
	body := " = CARTESIAN_POINT ( '', ( 1.0, 2.0, 3.0 ) );\n"
	out := make([dynamic]byte, 0, 64 + int(count) * (len(body) + 8), alloc)
	p21a_append_str(&out, "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n")
	for id in u32(1) ..= count {
		append(&out, byte('#'))
		p21a_append_u32(&out, id)
		p21a_append_str(&out, body)
	}
	p21a_append_str(&out, "ENDSEC;\nEND-ISO-10303-21;\n")
	return out
}

// Rejects `src`, asserting a typed error with in-range provenance and no crash. A file that
// unexpectedly parses cleanly is destroyed here so the leak check stays authoritative.
p21a_reject :: proc(t: ^testing.T, src: []byte, alloc: mem.Allocator, what: string) {
	f: File
	err := parse(src, &f, alloc)
	if err.message == "" {
		file_destroy(&f)
	}
	testing.expectf(t, err.message != "", "%s: malformed input must be rejected", what)
	testing.expectf(
		t,
		err.byte_offset >= 0 && err.byte_offset <= len(src),
		"%s: byte_offset %d outside [0, %d]",
		what,
		err.byte_offset,
		len(src),
	)
	testing.expectf(t, err.line >= 1, "%s: error line must be 1-based, got %d", what, err.line)
}

// ---------------------------------------------------------------------------------------------
// 1. Complex entities, nested lists, typed parameters, enums, derived/null, doubled quotes.
// ---------------------------------------------------------------------------------------------

P21A_COMPLEX_SRC :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('STEP AP242'), '2;1');
FILE_NAME('adv.stp', '2026-01-02T03:04:05', (''), (''), 'proc', 'adv-sys', '');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2 = ADV_MATRIX ( ( ( 1.0, 2.0 ), ( 3.0, 4.0 ) ) );
#3 = MEASURE ( LENGTH_MEASURE(2.5), .T., .F., $, 'it''s /* not comment */', * );
ENDSEC;
END-ISO-10303-21;
`

p21a_complex_entities_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := P21A_COMPLEX_SRC
	f: File
	err := parse(transmute([]byte)src, &f, alloc)
	defer file_destroy(&f)
	testing.expect_value(t, err.message, "")
	if err.message != "" {
		return
	}
	testing.expect_value(t, f.schema, Schema_Kind.AP242)
	testing.expect_value(t, f.originating_system, "adv-sys")
	testing.expect_value(t, f.file_name, "adv.stp")
	testing.expect_value(t, len(f.entities), 3)
	testing.expect_value(t, len(f.complex_parts), 3)
	testing.expect_value(t, f.max_id, u32(3))

	// --- complex record: three parts, each with its own raw argument slice.
	e1, ok1 := file_find_entity(&f, 1)
	testing.expect(t, ok1, "#1 must exist")
	if !ok1 {
		return
	}
	testing.expect(t, e1.is_complex, "#1 must be flagged complex")
	testing.expect_value(t, e1.type_name, "")
	testing.expect_value(t, e1.parts.count, u32(3))
	p1 := e1.parts.offset
	testing.expect_value(t, f.complex_parts[p1 + 0].type_name, "LENGTH_UNIT")
	testing.expect_value(t, f.complex_parts[p1 + 0].args_raw, "")
	testing.expect_value(t, f.complex_parts[p1 + 1].type_name, "NAMED_UNIT")
	testing.expect_value(t, f.complex_parts[p1 + 1].args_raw, "*")
	testing.expect_value(t, f.complex_parts[p1 + 2].type_name, "SI_UNIT")

	pa1 := parse_args(f.complex_parts[p1 + 2].args_raw, alloc)
	defer parsed_args_destroy(&pa1)
	testing.expect_value(t, pa1.top.count, u32(2))
	testing.expect_value(t, pa1.values[pa1.top.offset + 0].kind, Value_Kind.Enum)
	testing.expect_value(t, pa1.values[pa1.top.offset + 0].str_val, "MILLI")
	testing.expect_value(t, pa1.values[pa1.top.offset + 1].kind, Value_Kind.Enum)
	testing.expect_value(t, pa1.values[pa1.top.offset + 1].str_val, "METRE")

	// --- nested lists ((1.0,2.0),(3.0,4.0)): one top-level list of two lists.
	e2, ok2 := file_find_entity(&f, 2)
	testing.expect(t, ok2, "#2 must exist")
	if !ok2 {
		return
	}
	testing.expect(t, !e2.is_complex, "#2 must be a simple entity")
	testing.expect_value(t, e2.type_name, "ADV_MATRIX")
	pa2 := parse_args(e2.args_raw, alloc)
	defer parsed_args_destroy(&pa2)
	testing.expect_value(t, pa2.top.count, u32(1))
	outer := pa2.values[pa2.top.offset]
	testing.expect_value(t, outer.kind, Value_Kind.List)
	testing.expect_value(t, outer.list.count, u32(2))
	row0 := pa2.values[outer.list.offset + 0]
	row1 := pa2.values[outer.list.offset + 1]
	testing.expect_value(t, row0.kind, Value_Kind.List)
	testing.expect_value(t, row1.kind, Value_Kind.List)
	testing.expect_value(t, row0.list.count, u32(2))
	testing.expect_value(t, row1.list.count, u32(2))
	testing.expect_value(t, pa2.values[row0.list.offset + 0].kind, Value_Kind.Real)
	testing.expect(t, p21a_close(pa2.values[row0.list.offset + 0].real_val, 1.0), "#2 row0[0]")
	testing.expect(t, p21a_close(pa2.values[row0.list.offset + 1].real_val, 2.0), "#2 row0[1]")
	testing.expect(t, p21a_close(pa2.values[row1.list.offset + 0].real_val, 3.0), "#2 row1[0]")
	testing.expect(t, p21a_close(pa2.values[row1.list.offset + 1].real_val, 4.0), "#2 row1[1]")
	// Flat storage contract: children are emitted before the list value that spans them.
	testing.expect(
		t,
		row0.list.offset + row0.list.count <= outer.list.offset,
		"nested list values must precede their enclosing list values",
	)

	// --- typed parameter, booleans, null, doubled-quote string, derived marker.
	e3, ok3 := file_find_entity(&f, 3)
	testing.expect(t, ok3, "#3 must exist")
	if !ok3 {
		return
	}
	pa3 := parse_args(e3.args_raw, alloc)
	defer parsed_args_destroy(&pa3)
	testing.expect_value(t, pa3.top.count, u32(6))
	base := pa3.top.offset
	typed := pa3.values[base + 0]
	testing.expect_value(t, typed.kind, Value_Kind.Typed)
	testing.expect_value(t, typed.str_val, "LENGTH_MEASURE")
	testing.expect_value(t, typed.list.count, u32(1))
	testing.expect(
		t,
		p21a_close(pa3.values[typed.list.offset].real_val, 2.5),
		"LENGTH_MEASURE(2.5) payload",
	)
	testing.expect_value(t, pa3.values[base + 1].kind, Value_Kind.Enum)
	testing.expect_value(t, pa3.values[base + 1].str_val, "T")
	testing.expect_value(t, pa3.values[base + 2].kind, Value_Kind.Enum)
	testing.expect_value(t, pa3.values[base + 2].str_val, "F")
	testing.expect_value(t, pa3.values[base + 3].kind, Value_Kind.Null)
	testing.expect_value(t, pa3.values[base + 4].kind, Value_Kind.String)
	// Doubled quotes stay verbatim (un-escaping is the caller's job) and the `/*` inside the
	// literal must not be mistaken for a block comment.
	testing.expect_value(t, pa3.values[base + 4].str_val, "it''s /* not comment */")
	testing.expect_value(t, pa3.values[base + 5].kind, Value_Kind.Derived)
}

@(test)
test_p21a_complex_entities_and_nested_lists :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer p21a_expect_no_leaks(t, &tracker, "complex entities / nested lists")
	alloc := mem.tracking_allocator(&tracker)

	p21a_complex_entities_case(t, alloc)
}

// ---------------------------------------------------------------------------------------------
// 2. Multi-line / in-list comments, CRLF line endings, scientific and trailing-dot reals.
// ---------------------------------------------------------------------------------------------

P21A_COMMENTS_SRC :: `ISO-10303-21;
HEADER;
/* header block
   comment spanning
   three lines */
FILE_DESCRIPTION(('STEP AP203'), '2;1');
FILE_NAME('crlf.stp', '2026-01-02T03:04:05', (''), (''), 'proc', 'crlf-sys', '');
FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));
ENDSEC;
DATA;
/* entity-leading comment */ #1 = CARTESIAN_POINT ( 'cm' /* unit */ , ( 1.5E-03, /* mid */ -2.E+4, 0. ) ) ; /* trailing */
#2
=
/* comment between id and type */ LINE ( #1, ( 0., 1.2E-1 ) );
ENDSEC;
/* tail comment */
END-ISO-10303-21;
`

p21a_comments_and_floats_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := p21a_crlf(P21A_COMMENTS_SRC, alloc)
	defer delete(src, alloc)

	f: File
	err := parse(src, &f, alloc)
	defer file_destroy(&f)
	testing.expect_value(t, err.message, "")
	if err.message != "" {
		return
	}
	testing.expect_value(t, f.schema, Schema_Kind.AP203)
	testing.expect_value(t, f.file_name, "crlf.stp")
	testing.expect_value(t, len(f.entities), 2)
	testing.expect_value(t, f.max_id, u32(2))

	e1, ok1 := file_find_entity(&f, 1)
	testing.expect(t, ok1, "#1 must exist across CRLF line endings")
	if !ok1 {
		return
	}
	testing.expect_value(t, e1.type_name, "CARTESIAN_POINT")
	pa1 := parse_args(e1.args_raw, alloc)
	defer parsed_args_destroy(&pa1)
	testing.expect_value(t, pa1.top.count, u32(2))
	testing.expect_value(t, pa1.values[pa1.top.offset + 0].kind, Value_Kind.String)
	testing.expect_value(t, pa1.values[pa1.top.offset + 0].str_val, "cm")
	coords := pa1.values[pa1.top.offset + 1]
	testing.expect_value(t, coords.kind, Value_Kind.List)
	testing.expect_value(t, coords.list.count, u32(3))
	c0 := pa1.values[coords.list.offset + 0]
	c1 := pa1.values[coords.list.offset + 1]
	c2 := pa1.values[coords.list.offset + 2]
	testing.expect_value(t, c0.kind, Value_Kind.Real)
	testing.expectf(t, p21a_close(c0.real_val, 1.5e-03), "1.5E-03 must parse, got %.17g", c0.real_val)
	testing.expectf(t, p21a_close(c1.real_val, -2.0e4), "-2.E+4 must parse, got %.17g", c1.real_val)
	testing.expect_value(t, c2.kind, Value_Kind.Real)
	testing.expectf(t, p21a_close(c2.real_val, 0.0), "0. must parse to 0.0, got %.17g", c2.real_val)
	zero_bits := transmute(u64)c2.real_val
	testing.expect(t, zero_bits >> 63 == 0, "0. must be +0.0, not -0.0")

	e2, ok2 := file_find_entity(&f, 2)
	testing.expect(t, ok2, "#2 must exist after an interleaved comment block")
	if !ok2 {
		return
	}
	testing.expect_value(t, e2.type_name, "LINE")
	pa2 := parse_args(e2.args_raw, alloc)
	defer parsed_args_destroy(&pa2)
	testing.expect_value(t, pa2.top.count, u32(2))
	ref := pa2.values[pa2.top.offset + 0]
	testing.expect_value(t, ref.kind, Value_Kind.Ref)
	testing.expect_value(t, ref.ref_id, u32(1))
	dir := pa2.values[pa2.top.offset + 1]
	testing.expect_value(t, dir.kind, Value_Kind.List)
	testing.expect_value(t, dir.list.count, u32(2))
	d1 := pa2.values[dir.list.offset + 1]
	testing.expectf(t, p21a_close(d1.real_val, 1.2e-1), "1.2E-1 must parse, got %.17g", d1.real_val)
}

@(test)
test_p21a_comments_and_scientific_floats :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer p21a_expect_no_leaks(t, &tracker, "comments / scientific floats / CRLF")
	alloc := mem.tracking_allocator(&tracker)

	p21a_comments_and_floats_case(t, alloc)
}

// ---------------------------------------------------------------------------------------------
// 3. Truncation, malformed records, hostile bytes: never crash, always typed error, no leaks.
// ---------------------------------------------------------------------------------------------

P21A_VALID_SRC :: `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#1 = CARTESIAN_POINT ( '', ( 1., 2., 3. ) );
ENDSEC;
END-ISO-10303-21;
`

p21a_malformed_table_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	cases := [?]struct {
		what: string,
		src:  string,
	}{
		{"empty input", ""},
		{"only whitespace", "   \r\n\t\r\n"},
		{"only a comment", "/* nothing here */"},
		{"unterminated comment only", "/* nothing here"},
		{"missing ISO magic", "HEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"missing HEADER", "ISO-10303-21;\nDATA;\n#1 = X();\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"missing semicolon after HEADER", "ISO-10303-21;\nHEADER\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"missing ENDSEC in HEADER", "ISO-10303-21;\nHEADER;\nFILE_NAME('a');\nDATA;\n#1 = X();\nENDSEC;\n"},
		{"missing END-ISO-10303-21 terminator", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = X();\nENDSEC;\n"},
		{"unclosed string literal", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = X('abc);\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"unclosed block comment in args", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = X(/* oops );\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"unclosed args parens", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = X(( 1.0, 2.0 );\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"missing semicolon after entity", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = X()\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"missing ENDSEC in DATA", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = X();\n"},
		{"END-ISO inside DATA before ENDSEC", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = X();\nEND-ISO-10303-21;\n"},
		{"invalid #id (letters)", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#abc = X();\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"invalid #id (empty)", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n# = X();\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"invalid #id (u32 overflow)", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#4294967296 = X();\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"missing '='", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 X();\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"missing type name", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = ( 1.0 );\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"missing args paren", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = CARTESIAN_POINT;\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"garbage between sections", "ISO-10303-21;\nHEADER;\nENDSEC;\n%%%\n"},
		{"no DATA section but terminator", "ISO-10303-21;\nHEADER;\nENDSEC;\n"},

	}

	for entry in cases {
		src := entry.src
		p21a_reject(t, transmute([]byte)src, alloc, entry.what)
	}

	// Hostile bytes: NUL, 0xFF, DEL, high-bit runs and a mangled magic line.
	garbage := "\x00\xff\xfe\x01\x02ISO-10303-21;\x00\xc3\x28\x80\x7f\x1b[0m"
	gbytes := garbage
	p21a_reject(t, transmute([]byte)gbytes, alloc, "garbage binary bytes")

	// Adversarial id replaced by a byte-level id: `#` followed by a NUL must be reported.
	nul_id := "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#\x001 = X();\nENDSEC;\nEND-ISO-10303-21;\n"
	nul_src := nul_id
	p21a_reject(t, transmute([]byte)nul_src, alloc, "NUL byte inside entity id")
}

p21a_truncation_prefix_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	full := strings.trim_right(P21A_VALID_SRC, "\r\n")
	full_bytes := transmute([]byte)full
	// Every proper prefix must be rejected (the only clean parse is the whole file); the check
	// doubles as a fuzz pass over every lexer cursor position, including mid-token truncations.
	for cut in 0 ..= len(full_bytes) {
		f: File
		err := parse(full_bytes[:cut], &f, alloc)
		if err.message == "" {
			file_destroy(&f)
		}
		testing.expectf(
			t,
			cut == len(full_bytes) || err.message != "",
			"prefix of %d/%d bytes parsed cleanly",
			cut,
			len(full_bytes),
		)
	}
}

p21a_deep_nest_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Depth far past MAX_LIST_DEPTH: the argument decoder must bail out instead of overflowing
	// the stack, and the whole file must still parse or be rejected without crashing.
	for open in ([]int{1, 63, 64, 65, 200, 512}) {
		deep := p21a_deep_src(alloc, open)
		f: File
		err := parse(deep[:], &f, alloc)
		defer file_destroy(&f)
		testing.expectf(t, err.message == "", "depth %d must still lex, got '%s'", open, err.message)
		if err.message != "" {
			delete(deep)
			continue
		}
		e, ok := file_find_entity(&f, 1)
		testing.expectf(t, ok, "depth %d: #1 must be indexed", open)
		if ok {
			pa := parse_args(e.args_raw, alloc)
			testing.expectf(
				t,
				len(pa.values) <= MAX_ARGS_VALUES,
				"depth %d: %d values exceed MAX_ARGS_VALUES",
				open,
				len(pa.values),
			)
			if open > MAX_LIST_DEPTH {
				// Past the ceiling the run is refused wholesale: nothing is materialized.
				testing.expectf(
					t,
					len(pa.values) == 0,
					"depth %d: refused run materialized %d values",
					open,
					len(pa.values),
				)
			}
			parsed_args_destroy(&pa)
		}
		delete(deep)
	}
}

@(test)
test_p21a_adversarial_truncation_and_malformed :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer p21a_expect_no_leaks(t, &tracker, "truncation / malformed")
	alloc := mem.tracking_allocator(&tracker)

	p21a_malformed_table_case(t, alloc)
	p21a_truncation_prefix_case(t, alloc)
	p21a_deep_nest_case(t, alloc)
}

// ---------------------------------------------------------------------------------------------
// 4. Oversized instance ids (hash fallback), dense table gaps, duplicate ids.
// ---------------------------------------------------------------------------------------------

P21A_LARGE_ID_SRC :: `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#9999999 = CARTESIAN_POINT ( '', ( 1., 2., 3. ) );
#1 = CARTESIAN_POINT ( '', ( 0., 0., 0. ) );
ENDSEC;
END-ISO-10303-21;
`

P21A_SPARSE_ID_SRC :: `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#5 = CARTESIAN_POINT ( '', ( 5., 5., 5. ) );
#1 = CARTESIAN_POINT ( '', ( 1., 1., 1. ) );
#9 = CARTESIAN_POINT ( '', ( 9., 9., 9. ) );
ENDSEC;
END-ISO-10303-21;
`

P21A_DUP_DENSE_SRC :: `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#1 = CARTESIAN_POINT ( '', ( 0., 0., 0. ) );
#2 = CARTESIAN_POINT ( '', ( 1., 0., 0. ) );
#1 = CARTESIAN_POINT ( '', ( 2., 0., 0. ) );
ENDSEC;
END-ISO-10303-21;
`

P21A_DUP_SPARSE_SRC :: `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#5000000 = CARTESIAN_POINT ( '', ( 0., 0., 0. ) );
#5000000 = CARTESIAN_POINT ( '', ( 1., 0., 0. ) );
ENDSEC;
END-ISO-10303-21;
`

p21a_large_id_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// --- #9999999 exceeds the dense-table ceiling (< 4_000_000), so the hash fallback runs.
	src := P21A_LARGE_ID_SRC
	f: File
	err := parse(transmute([]byte)src, &f, alloc)
	defer file_destroy(&f)
	testing.expect_value(t, err.message, "")
	if err.message != "" {
		return
	}
	testing.expect_value(t, len(f.entities), 2)
	testing.expect_value(t, f.max_id, u32(9999999))
	testing.expect_value(t, len(f.dense_index), 0)
	testing.expect_value(t, len(f.id_to_index), 2)
	testing.expect_value(t, f.entities[0].id, u32(9999999))

	big, ok_big := file_find_entity(&f, 9999999)
	testing.expect(t, ok_big, "#9999999 must be found through the sparse index")
	if ok_big {
		testing.expect_value(t, big.type_name, "CARTESIAN_POINT")
		testing.expect_value(t, big.id, u32(9999999))
	}
	small, ok_small := file_find_entity(&f, 1)
	testing.expect(t, ok_small, "#1 must be found alongside #9999999")
	if ok_small {
		testing.expect_value(t, small.id, u32(1))
	}
	_, ok_gap := file_find_entity(&f, 42)
	testing.expect(t, !ok_gap, "an absent id must not resolve")
	_, ok_zero := file_find_entity(&f, 0)
	testing.expect(t, !ok_zero, "#0 must never resolve")
	_, ok_max := file_find_entity(&f, max(u32))
	testing.expect(t, !ok_max, "max(u32) must not resolve (and must not index out of range)")
}

p21a_dense_gap_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := P21A_SPARSE_ID_SRC
	f: File
	err := parse(transmute([]byte)src, &f, alloc)
	defer file_destroy(&f)
	testing.expect_value(t, err.message, "")
	if err.message != "" {
		return
	}
	testing.expect_value(t, f.max_id, u32(9))
	testing.expect_value(t, len(f.entities), 3)
	// Small id range: the authoritative dense table is built, sized max_id + 1.
	testing.expect_value(t, len(f.dense_index), 10)
	testing.expect_value(t, len(f.id_to_index), 0)
	testing.expect_value(t, f.entities[0].id, u32(5))

	for want_id in ([]u32{1, 5, 9}) {
		e, ok := file_find_entity(&f, want_id)
		testing.expectf(t, ok, "#%d must resolve", want_id)
		if ok {
			testing.expect_value(t, e.id, want_id)
		}
	}
	// Absent ids around the gaps (and #0, whose sentinel slot is always DENSE_ABSENT).
	for absent in ([]u32{0, 2, 3, 4, 6, 7, 8, 10, 100, max(u32)}) {
		_, ok := file_find_entity(&f, absent)
		testing.expectf(t, !ok, "#%d must not resolve", absent)
	}
}

p21a_many_entities_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	COUNT :: u32(64)
	src := p21a_many_src(alloc, COUNT)
	defer delete(src)
	f: File
	err := parse(src[:], &f, alloc)
	defer file_destroy(&f)
	testing.expect_value(t, err.message, "")
	if err.message != "" {
		return
	}
	testing.expect_value(t, len(f.entities), int(COUNT))
	testing.expect_value(t, f.max_id, COUNT)
	testing.expect_value(t, len(f.dense_index), int(COUNT) + 1)
	testing.expect_value(t, len(f.id_to_index), 0)

	seen := 0
	for id in u32(1) ..= COUNT {
		e, ok := file_find_entity(&f, id)
		testing.expectf(t, ok, "#%d must resolve in the dense table", id)
		if ok {
			testing.expect_value(t, e.id, id)
			testing.expect_value(t, e.type_name, "CARTESIAN_POINT")
			seen += 1
		}
	}
	testing.expect_value(t, seen, int(COUNT))
	_, ok_over := file_find_entity(&f, COUNT + 1)
	testing.expectf(t, !ok_over, "#%d is past max_id and must not resolve", COUNT + 1)
}

p21a_duplicate_ids_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Dense-table duplicate: detected while filling the authoritative table.
	dense_dup := P21A_DUP_DENSE_SRC
	fd: File
	e_dense := parse(transmute([]byte)dense_dup, &fd, alloc)
	testing.expect(t, e_dense.message != "", "duplicate small ids must be rejected")
	testing.expectf(
		t,
		strings.contains(e_dense.message, "duplicate"),
		"duplicate diagnostic must name the problem, got '%s'",
		e_dense.message,
	)
	testing.expect(t, fd.allocator.procedure == nil, "rejected parse must leave the File untouched")

	// Sparse-index duplicate: same guarantee on the hash fallback path.
	sparse_dup := P21A_DUP_SPARSE_SRC
	fs: File
	e_sparse := parse(transmute([]byte)sparse_dup, &fs, alloc)
	testing.expect(t, e_sparse.message != "", "duplicate large ids must be rejected")
	testing.expectf(
		t,
		strings.contains(e_sparse.message, "duplicate"),
		"duplicate diagnostic must name the problem, got '%s'",
		e_sparse.message,
	)
	testing.expect(t, fs.allocator.procedure == nil, "rejected parse must leave the File untouched")

	// #0 is not a legal Part 21 instance id (dense sentinel slot notwithstanding).
	zero := "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#0 = CARTESIAN_POINT ( '', ( 0., 0., 0. ) );\nENDSEC;\nEND-ISO-10303-21;\n"
	zero_src := zero
	f0: File
	e_zero := parse(transmute([]byte)zero_src, &f0, alloc)
	testing.expect(t, e_zero.message != "", "#0 must be rejected")
	testing.expect(t, f0.allocator.procedure == nil, "rejected parse must leave the File untouched")

	// The same instance reused once the failing parse has been torn down must still be clean.
	fs2: File
	e_after := parse(transmute([]byte)sparse_dup, &fs2, alloc)
	testing.expect(t, e_after.message != "", "re-parse of the duplicate file must fail identically")
	testing.expect(t, fs2.allocator.procedure == nil, "rejected parse must leave the File untouched")
}

@(test)
test_p21a_duplicate_ids_and_large_id_lookup :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer p21a_expect_no_leaks(t, &tracker, "large / duplicate ids")
	alloc := mem.tracking_allocator(&tracker)

	p21a_large_id_case(t, alloc)
	p21a_dense_gap_case(t, alloc)
	p21a_many_entities_case(t, alloc)
	p21a_duplicate_ids_case(t, alloc)
}
