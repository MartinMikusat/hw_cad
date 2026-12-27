package step_brep

import "core:math"
import "core:testing"
import p21 "hwcad:step_p21"

// Regression tests for Wave 38 analytic STEP extraction fixes:
//   - AXIS2_PLACEMENT_2D rejects an invalid present ref_direction instead of silently defaulting to +X.
//   - LINE scales 3D origin points by scale_mm even if direction is 2D.
//   - analytic_surface_eval returns zero on non-finite (u, v).
//   - fast_parse_f64 indexes package-level pow10_rodata accurately.

@(test)
test_wave38_axis2_2d_rejects_bad_ref_dir :: proc(t: ^testing.T) {
	src := `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#1 = CARTESIAN_POINT('',(0.,0.));
#2 = DIRECTION('',(0.,0.));
#3 = AXIS2_PLACEMENT_2D('',#1,#2);
#4 = AXIS2_PLACEMENT_2D('',#1,$);
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	err := p21.parse(transmute([]byte)src, &f)
	testing.expect_value(t, err.message, "")
	defer p21.file_destroy(&f)

	_, is_2d_bad, ok_bad := resolve_axis2_placement_any(&f, 3, 1.0)
	testing.expect(t, is_2d_bad, "entity #3 must be classified as 2D")
	testing.expect(t, !ok_bad, "AXIS2_PLACEMENT_2D with degenerate present ref_direction must fail")

	fr, is_2d_ok, ok_null := resolve_axis2_placement_any(&f, 4, 1.0)
	testing.expect(t, is_2d_ok && ok_null, "AXIS2_PLACEMENT_2D with omitted ($) ref_direction must succeed")
	testing.expect_value(t, fr.x_dir[0], 1.0)
}

@(test)
test_wave38_line_scales_3d_point_and_eval_guards_nan :: proc(t: ^testing.T) {
	src := `ISO-10303-21;
HEADER;
ENDSEC;
DATA;
#1 = CARTESIAN_POINT('',(1.5,2.0,3.0));
#2 = DIRECTION('',(1.,0.));
#3 = VECTOR('',#2,2.0);
#4 = LINE('',#1,#3);
#5 = CARTESIAN_POINT('',(1.25e-2,0.,0.));
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	err := p21.parse(transmute([]byte)src, &f)
	testing.expect_value(t, err.message, "")
	defer p21.file_destroy(&f)

	ent4, found4 := p21.file_find_entity(&f, 4)
	testing.expect(t, found4, "LINE #4 must exist")
	curve, ok_c := extract_analytic_curve(&f, ent4, 1000.0)
	testing.expect(t, ok_c, "LINE #4 must extract")
	testing.expect(t, !curve.is_2d, "mixed 3D-point/2D-dir LINE must not be flagged pure 2D")
	testing.expect_value(t, curve.frame.origin[0], 1500.0)
	testing.expect_value(t, curve.r1, 2.0)

	pt, _, ok_p := resolve_cartesian_point_any(&f, 5, 1000.0)
	testing.expect(t, ok_p, "sci-notation point must parse")
	testing.expect(t, math.abs(pt[0] - 12.5) < 1e-12, "pow10_rodata must yield exact 12.5")

	s := Analytic_Surface{kind = .Cylinder, frame = build_ortho_frame({}, {0, 0, 1}, {1, 0, 0}, true), radius = 5.0}
	pos, norm := analytic_surface_eval(&s, math.nan_f64(), 1.0)
	testing.expect(t, pos == [3]f64{} && norm == [3]f64{}, "non-finite u must return zero pos/norm")
}
