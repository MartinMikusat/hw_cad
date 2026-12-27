package step_p21

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// Role: Extended round-trip coverage for the zero-copy ISO-10303-21 reader.
// Wiring: Exercises AP242 header/schema detection, entity lookup (including misses), doubled-quote
// literals, block comments, scientific / negative / edge-form reals, complex entity part spans,
// and malformed inputs — every case under a `core:mem` Tracking_Allocator so a single leak or bad
// free fails the suite.

// Reports leaked allocations / bad frees. The tracker is destroyed by each `@(test)`'s own defer
// immediately after this helper returns.
pre_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	testing.expectf(
		t,
		len(track.allocation_map) == 0,
		"leaked %d allocations",
		len(track.allocation_map),
	)
	testing.expectf(
		t,
		len(track.bad_free_array) == 0,
		"saw %d bad frees",
		len(track.bad_free_array),
	)
	for bad in track.bad_free_array {
		testing.expectf(t, false, "bad free of %p at %v", bad.memory, bad.location)
	}
}

// Relative-floor closeness test for parsed reals.
pre_close :: proc(a: f64, b: f64) -> bool {
	scale := max(math.abs(a), math.abs(b))
	return math.abs(a - b) <= 1e-12 * max(scale, 1.0)
}

// Rejects `src`, asserting a typed error with in-range provenance and no crash. If the input
// unexpectedly parses cleanly it is destroyed here so the leak check stays authoritative.
pre_reject :: proc(t: ^testing.T, src: []byte, alloc: mem.Allocator, what: string) {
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
// 1. AP242 header detection, entity lookup, escaped quotes, and comments.
// ---------------------------------------------------------------------------------------------

P21R_AP242_SRC :: `ISO-10303-21;
/* leading comment before HEADER */
HEADER;
FILE_DESCRIPTION(('STEP AP242 roundtrip extension test'), '2;1');
FILE_NAME('roundtrip_ap242.stp', '2026-12-27T00:00:00', (''), (''), 'pre-test', 'hw_cad', '');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
/* entity-leading comment */
#10 = CARTESIAN_POINT ( 'origin''s point', ( 0., 0., 0. ) );
#11 = DIRECTION ( 'z''s axis' /* inline comment */, ( 0., 0., 1. ) );
#12 = ADVANCED_FACE ( 'top''s face', ( #10, #11 ), $, .T. );
ENDSEC;
/* trailing comment */
END-ISO-10303-21;
`

@(test)
test_pre_ap242_header_and_entity_lookup :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		pre_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	defer free_all(context.temp_allocator)
	alloc := mem.tracking_allocator(&track)

	src := P21R_AP242_SRC
	f: File
	err := parse(transmute([]byte)src, &f, alloc)
	defer file_destroy(&f)
	testing.expect_value(t, err.message, "")
	if err.message != "" {
		return
	}

	testing.expect_value(t, f.schema, Schema_Kind.AP242)
	testing.expect_value(t, f.raw_schema, "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF")
	testing.expect_value(t, len(f.entities), 3)

	expected := [?]struct {
		id:        u32,
		type_name: string,
	}{
		{10, "CARTESIAN_POINT"},
		{11, "DIRECTION"},
		{12, "ADVANCED_FACE"},
	}
	for want in expected {
		e, ok := file_find_entity(&f, want.id)
		testing.expectf(t, ok, "#%d must resolve via file_find_entity", want.id)
		if !ok {
			continue
		}
		testing.expect_value(t, e.id, want.id)
		testing.expect_value(t, e.type_name, want.type_name)
	}

	// Doubled single quotes must stay inside the string literal rather than terminating it.
	e10, ok10 := file_find_entity(&f, 10)
	testing.expect(t, ok10, "#10 must exist")
	if ok10 {
		pa := parse_args(e10.args_raw, alloc)
		defer parsed_args_destroy(&pa)
		testing.expect_value(t, pa.top.count, u32(2))
		if pa.top.count >= 1 {
			arg := pa.values[pa.top.offset + 0]
			testing.expect_value(t, arg.kind, Value_Kind.String)
			testing.expect_value(t, arg.str_val, "origin''s point")
		}
	}

	// Inline block comment between arguments must not disturb the enclosing argument run.
	e11, ok11 := file_find_entity(&f, 11)
	testing.expect(t, ok11, "#11 must exist")
	if ok11 {
		pa := parse_args(e11.args_raw, alloc)
		defer parsed_args_destroy(&pa)
		testing.expect_value(t, pa.top.count, u32(2))
		if pa.top.count >= 1 {
			arg := pa.values[pa.top.offset + 0]
			testing.expect_value(t, arg.kind, Value_Kind.String)
			testing.expect_value(t, arg.str_val, "z''s axis")
		}
	}

	_, missing_ok := file_find_entity(&f, 999)
	testing.expect(t, !missing_ok, "missing entity id #999 must return false")
}

// ---------------------------------------------------------------------------------------------
// 2. Scientific notation, negative reals, and leading/trailing-dot real forms.
// ---------------------------------------------------------------------------------------------

P21R_REALS_SRC :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('reals and scientific notation'), '2;1');
FILE_NAME('reals.stp', '2026-12-27T00:00:00', (''), (''), 'pre-test', 'hw_cad', '');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = CARTESIAN_POINT ( 'sci', ( 1.23456789E-05, 0., 0. ) );
#2 = CARTESIAN_POINT ( 'negative', ( -3.5E+02, 0., 0. ) );
#3 = CARTESIAN_POINT ( 'leading-dot', ( .0, 1., 2. ) );
#4 = CARTESIAN_POINT ( 'trailing-dot', ( 0., 1., 2. ) );
ENDSEC;
END-ISO-10303-21;
`

@(test)
test_pre_scientific_notation_and_negative_reals :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		pre_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	defer free_all(context.temp_allocator)
	alloc := mem.tracking_allocator(&track)

	src := P21R_REALS_SRC
	f: File
	err := parse(transmute([]byte)src, &f, alloc)
	defer file_destroy(&f)
	testing.expect_value(t, err.message, "")
	if err.message != "" {
		return
	}

	testing.expect_value(t, f.schema, Schema_Kind.AP242)
	testing.expect_value(t, len(f.entities), 4)
	for id in ([4]u32{1, 2, 3, 4}) {
		_, ok := file_find_entity(&f, id)
		testing.expectf(t, ok, "#%d must exist", id)
	}

	// Scientific notation: 1.23456789E-05.
	e1, ok1 := file_find_entity(&f, 1)
	testing.expect(t, ok1, "#1 must exist")
	if ok1 {
		pa := parse_args(e1.args_raw, alloc)
		defer parsed_args_destroy(&pa)
		testing.expect_value(t, pa.top.count, u32(2))
		if pa.top.count >= 2 {
			coords := pa.values[pa.top.offset + 1]
			testing.expect_value(t, coords.kind, Value_Kind.List)
			testing.expect_value(t, coords.list.count, u32(3))
			if coords.list.count >= 1 {
				c0 := pa.values[coords.list.offset + 0]
				testing.expect_value(t, c0.kind, Value_Kind.Real)
				testing.expectf(t, pre_close(c0.real_val, 1.23456789e-05), "1.23456789E-05 must parse, got %.17g", c0.real_val)
			}
		}
	}

	// Negative real with explicit positive exponent: -3.5E+02.
	e2, ok2 := file_find_entity(&f, 2)
	testing.expect(t, ok2, "#2 must exist")
	if ok2 {
		pa := parse_args(e2.args_raw, alloc)
		defer parsed_args_destroy(&pa)
		testing.expect_value(t, pa.top.count, u32(2))
		if pa.top.count >= 2 {
			coords := pa.values[pa.top.offset + 1]
			testing.expect_value(t, coords.kind, Value_Kind.List)
			testing.expect_value(t, coords.list.count, u32(3))
			if coords.list.count >= 1 {
				c0 := pa.values[coords.list.offset + 0]
				testing.expect_value(t, c0.kind, Value_Kind.Real)
				testing.expectf(t, pre_close(c0.real_val, -350.0), "-3.5E+02 must parse, got %.17g", c0.real_val)
			}
		}
	}

	// Leading-dot form `.0` must at least survive structural parsing and raw-arg capture.
	e3, ok3 := file_find_entity(&f, 3)
	testing.expect(t, ok3, "#3 must exist")
	if ok3 {
		testing.expect_value(t, e3.type_name, "CARTESIAN_POINT")
		testing.expect(t, strings.contains(e3.args_raw, ".0"), "leading-dot real token must be preserved in raw args")
	}

	// Trailing-dot form `0.` must decode to +0.0.
	e4, ok4 := file_find_entity(&f, 4)
	testing.expect(t, ok4, "#4 must exist")
	if ok4 {
		pa := parse_args(e4.args_raw, alloc)
		defer parsed_args_destroy(&pa)
		testing.expect_value(t, pa.top.count, u32(2))
		if pa.top.count >= 2 {
			coords := pa.values[pa.top.offset + 1]
			testing.expect_value(t, coords.kind, Value_Kind.List)
			testing.expect_value(t, coords.list.count, u32(3))
			if coords.list.count >= 1 {
				c0 := pa.values[coords.list.offset + 0]
				testing.expect_value(t, c0.kind, Value_Kind.Real)
				testing.expectf(t, pre_close(c0.real_val, 0.0), "0. must parse to 0.0, got %.17g", c0.real_val)
				zero_bits := transmute(u64)c0.real_val
				testing.expect(t, zero_bits >> 63 == 0, "0. must be +0.0, not -0.0")
			}
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 3. Complex entity parts.
// ---------------------------------------------------------------------------------------------

P21R_COMPLEX_SRC :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('complex entity parts'), '2;1');
FILE_NAME('complex.stp', '2026-12-27T00:00:00', (''), (''), 'pre-test', 'hw_cad', '');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = ( BOUNDED_SURFACE() B_SPLINE_SURFACE( 1, 1, ( ( #2 ), ( #3 ) ), .UNSPECIFIED., .F., .F., .F., ( 2, 2 ), ( 2, 2 ), ( 0., 1. ), ( 0., 1. ), .UNSPECIFIED. ) RATIONAL_B_SPLINE_SURFACE( ( ( 1., 0.5 ), ( 0.5, 1. ) ) ) );
#2 = CARTESIAN_POINT ( '', ( 0., 0., 0. ) );
#3 = CARTESIAN_POINT ( '', ( 1., 1., 0. ) );
ENDSEC;
END-ISO-10303-21;
`

@(test)
test_pre_complex_entity_parts :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		pre_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	defer free_all(context.temp_allocator)
	alloc := mem.tracking_allocator(&track)

	src := P21R_COMPLEX_SRC
	f: File
	err := parse(transmute([]byte)src, &f, alloc)
	defer file_destroy(&f)
	testing.expect_value(t, err.message, "")
	if err.message != "" {
		return
	}

	testing.expect_value(t, f.schema, Schema_Kind.AP242)
	testing.expect_value(t, len(f.entities), 3)
	testing.expect_value(t, len(f.complex_parts), 3)

	e1, ok1 := file_find_entity(&f, 1)
	testing.expect(t, ok1, "#1 must exist")
	if !ok1 {
		return
	}
	testing.expect(t, e1.is_complex, "#1 must be flagged complex")
	testing.expect_value(t, e1.type_name, "")
	testing.expect_value(t, e1.parts.count, u32(3))

	want_parts := [3]string{"BOUNDED_SURFACE", "B_SPLINE_SURFACE", "RATIONAL_B_SPLINE_SURFACE"}
	if e1.parts.count == 3 && u64(e1.parts.offset) + 3 <= u64(len(f.complex_parts)) {
		p := int(e1.parts.offset)
		for want, i in want_parts {
			part := f.complex_parts[p + i]
			testing.expect_value(t, part.type_name, want)
		}
		testing.expect_value(t, f.complex_parts[p + 0].args_raw, "")
		testing.expect(t, len(f.complex_parts[p + 1].args_raw) > 0, "B_SPLINE_SURFACE args must be captured")
		testing.expect(t, len(f.complex_parts[p + 2].args_raw) > 0, "RATIONAL_B_SPLINE_SURFACE args must be captured")

		// The rational weights list is nested deep inside the last complex part.
		pa := parse_args(f.complex_parts[p + 2].args_raw, alloc)
		defer parsed_args_destroy(&pa)
		testing.expect_value(t, pa.top.count, u32(1))
		if pa.top.count >= 1 {
			outer := pa.values[pa.top.offset + 0]
			testing.expect_value(t, outer.kind, Value_Kind.List)
			testing.expect_value(t, outer.list.count, u32(2))
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Malformed inputs reject cleanly and leak nothing.
// ---------------------------------------------------------------------------------------------

@(test)
test_pre_malformed_inputs_reject_cleanly :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		pre_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	defer free_all(context.temp_allocator)
	alloc := mem.tracking_allocator(&track)

	cases := [?]struct {
		what: string,
		src:  string,
	}{
		{"empty file", ""},
		{"missing ENDSEC", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = CARTESIAN_POINT ( '', ( 0., 0., 0. ) );\n"},
		{"unclosed string", "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = CARTESIAN_POINT ( 'unterminated, ( 0., 0., 0. ) );\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"duplicate header section", "ISO-10303-21;\nHEADER;\nENDSEC;\nISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n"},
		{"corrupt header terminator", "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));\nENDSEC\nDATA;\n#1 = CARTESIAN_POINT ( '', ( 0., 0., 0. ) );\nENDSEC;\nEND-ISO-10303-21;\n"},
	}
	for entry in cases {
		src := entry.src
		pre_reject(t, transmute([]byte)src, alloc, entry.what)
	}
}
