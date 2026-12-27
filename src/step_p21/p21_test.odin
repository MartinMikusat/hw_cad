package step_p21

import "core:math"
import "core:strconv"
import "core:testing"

@(test)
test_p21_comments_escapes_complex_and_args :: proc(t: ^testing.T) {
	src := `ISO-10303-21;
HEADER;
/* leading block comment */
FILE_DESCRIPTION(('STEP AP242'), '1');
FILE_NAME('don''t_break.stp', '2026-12-27T00:00:00', (''), (''), 'proc', 'SolidWorks 2025', '');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#10 = CARTESIAN_POINT ( 'o''clock', ( 1.5, -2.25E+01, 0. ) ) ;
#12 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#15 = ADVANCED_FACE ( 'top', ( #10, #12 ), $, .T. ) ;
ENDSEC;
END-ISO-10303-21;
`
	f: File
	err := parse(transmute([]byte)src, &f)
	testing.expect_value(t, err.message, "")
	defer file_destroy(&f)

	testing.expect_value(t, f.schema, Schema_Kind.AP242)
	testing.expect_value(t, f.originating_system, "SolidWorks 2025")
	testing.expect_value(t, len(f.entities), 3)
	testing.expect_value(t, f.max_id, u32(15))

	e10, ok10 := file_find_entity(&f, 10)
	testing.expect(t, ok10, "#10 must exist")
	testing.expect_value(t, e10.type_name, "CARTESIAN_POINT")
	pa := parse_args(e10.args_raw)
	defer parsed_args_destroy(&pa)
	testing.expect_value(t, pa.top.count, u32(2))
	testing.expect_value(t, pa.values[pa.top.offset].str_val, "o''clock")
	coords := pa.values[pa.top.offset + 1]
	testing.expect_value(t, coords.kind, Value_Kind.List)
	testing.expect_value(t, coords.list.count, u32(3))
	testing.expect(t, math.abs(pa.values[coords.list.offset + 1].real_val - (-22.5)) < 1e-9, "scientific notation parse failed")

	e12, ok12 := file_find_entity(&f, 12)
	testing.expect(t, ok12, "#12 must exist")
	testing.expect(t, e12.is_complex, "#12 must be complex")
	testing.expect_value(t, e12.parts.count, u32(3))
	testing.expect_value(t, f.complex_parts[e12.parts.offset + 2].type_name, "SI_UNIT")

	e15, ok15 := file_find_entity(&f, 15)
	testing.expect(t, ok15, "#15 must exist")
	pa15 := parse_args(e15.args_raw)
	defer parsed_args_destroy(&pa15)
	testing.expect_value(t, pa15.values[pa15.top.offset + 2].kind, Value_Kind.Null)
	testing.expect_value(t, pa15.values[pa15.top.offset + 3].str_val, "T")
}

@(test)
test_p21_rejects_truncated_file :: proc(t: ^testing.T) {
	bad := `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#1 = CARTESIAN_POINT('', (0., 0., 0.));
`
	f: File
	err := parse(transmute([]byte)bad, &f)
	testing.expect(t, err.message != "", "truncated P21 must return an error")
}

@(test)
test_p21_rejects_duplicate_and_zero_ids :: proc(t: ^testing.T) {
	dup := `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#1 = CARTESIAN_POINT('', (0., 0., 0.));
#1 = CARTESIAN_POINT('', (1., 0., 0.));
ENDSEC;
END-ISO-10303-21;`
	f1: File
	e1 := parse(transmute([]byte)dup, &f1)
	testing.expect(t, e1.message != "", "duplicate #id must return an error")

	zero := `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#0 = CARTESIAN_POINT('', (0., 0., 0.));
ENDSEC;
END-ISO-10303-21;`
	f2: File
	e2 := parse(transmute([]byte)zero, &f2)
	testing.expect(t, e2.message != "", "#0 must return an error")
}

@(test)
test_p21_parse_real_fast_bit_exact :: proc(t: ^testing.T) {
	cases := []string{
		"0.0",
		"-0.0",
		"1.5",
		"-2.25E+01",
		"3.141592653589793",
		"1e0",
		"1E-0",
		"1e+22",
		"1e-22",
		"1e+23",
		"1e-23",
		"9007199254740992.0",
		"9007199254740993.0",
		"0.0000000000000000000001",
		"0.00000000000000000000001",
		"0000000000000000000000000000001.5",
		"+1.5",
		"123.456E-12",
		"-9999.875e+3",
		"1234567890123456.7",
		"9007199254740992e-22",
		"0.00000000000000000001e+22",
	}
	for tok in cases {
		want, want_ok := strconv.parse_f64(tok)
		testing.expect(t, want_ok, "reference strconv.parse_f64 must accept test case")
		pa := parse_args(tok)
		testing.expect_value(t, pa.top.count, u32(1))
		v := pa.values[pa.top.offset]
		testing.expect_value(t, v.kind, Value_Kind.Real)
		testing.expect_value(t, transmute(u64)v.real_val, transmute(u64)want)
		parsed_args_destroy(&pa)
	}

	// Trailing-dot Part 21 reals fall back to integer recovery.
	pa0 := parse_args("0.")
	defer parsed_args_destroy(&pa0)
	testing.expect(t, pa0.top.count == 1 && pa0.values[pa0.top.offset].real_val == 0.0, "0. must parse to 0.0")
	pa12 := parse_args("-12.")
	defer parsed_args_destroy(&pa12)
	testing.expect(t, pa12.top.count == 1 && pa12.values[pa12.top.offset].real_val == -12.0, "-12. must parse to -12.0")
}
