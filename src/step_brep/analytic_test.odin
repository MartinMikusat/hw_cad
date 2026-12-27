package step_brep

import "core:math"
import "core:os"
import "core:testing"
import p21 "hwcad:step_p21"

@(test)
test_analytic_surface_eval_and_signed_distance :: proc(t: ^testing.T) {
	src := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = CARTESIAN_POINT('',(10.,20.,30.));
#2 = DIRECTION('',(0.,0.,1.));
#3 = DIRECTION('',(1.,0.,0.));
#4 = AXIS2_PLACEMENT_3D('',#1,#2,#3);
#10 = PLANE('',#4);
#11 = CYLINDRICAL_SURFACE('',#4,5.0);
#12 = SPHERICAL_SURFACE('',#4,8.0);
#13 = TOROIDAL_SURFACE('',#4,12.0,3.0);
#14 = CONICAL_SURFACE('',#4,4.0,0.25);
#15 = CIRCLE('',#4,7.5);
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	err := p21.parse(transmute([]byte)src, &f)
	testing.expect_value(t, err.message, "")
	defer p21.file_destroy(&f)

	for id in ([]u32{10, 11, 12, 13, 14}) {
		ent, ok := p21.file_find_entity(&f, id)
		testing.expect(t, ok, "analytic surface entity missing")
		s, ok_s := extract_analytic_surface(&f, ent, 1.0)
		testing.expect(t, ok_s, "failed to extract analytic surface")
		pos, norm := analytic_surface_eval(&s, 0.7, 0.4)
		sd := analytic_surface_signed_distance(&s, pos)
		testing.expect(t, math.abs(sd) < 1e-11, "evaluated point must lie on analytic surface")
		nl := math.sqrt(vec3_dot(norm, norm))
		testing.expect(t, math.abs(nl - 1.0) < 1e-12, "analytic normal must be unit length")
	}

	c_ent, ok_c := p21.file_find_entity(&f, 15)
	testing.expect(t, ok_c, "circle missing")
	c, ok_ce := extract_analytic_curve(&f, c_ent, 1.0)
	testing.expect(t, ok_ce, "failed to extract circle")
	testing.expect_value(t, c.kind, Analytic_Curve_Kind.Circle)
	testing.expect(t, math.abs(c.r1 - 7.5) < 1e-12, "circle radius mismatch")
}

@(test)
test_extract_analytic_surfaces_from_real_nist_file :: proc(t: ^testing.T) {
	path := "references/corpus/nist-pmi/NIST-PMI-STEP-Files/AP203 geometry only/nist_ftc_06_asme1_rd.stp"
	testing.expect(t, os.exists(path), path)
	data, err := os.read_entire_file_from_path(path, context.allocator)
	testing.expect_value(t, err, nil)
	defer delete(data)

	f: p21.File
	perr := p21.parse(data, &f)
	testing.expect_value(t, perr.message, "")
	defer p21.file_destroy(&f)

	sum := summarize(&f)
	testing.expect(t, math.abs(sum.length_scale_mm - 25.4) < 1e-6, "NIST FTC-06 must resolve inch length scale (25.4 mm)")
	testing.expect(t, math.abs(sum.angle_scale_rad - math.PI / 180.0) < 1e-9, "NIST FTC-06 must resolve degree angle scale")
	extracted := 0
	for &ent in f.entities {
		if s, ok := extract_analytic_surface(&f, &ent, sum.length_scale_mm, sum.angle_scale_rad); ok {
			p, _ := analytic_surface_eval(&s, 0.3, 0.5)
			sd := analytic_surface_signed_distance(&s, p)
			testing.expect(t, math.abs(sd) < 1e-9, "real NIST analytic surface eval drift")
			extracted += 1
		}
	}
	testing.expect(t, extracted > 0, "expected analytic surfaces in NIST FTC-06")

	// Single-nappe cone signed distance beyond apex must return distance to apex (1.0), not infinite cone line (0.707).
	cone := Analytic_Surface{
		kind       = .Cone,
		frame      = build_ortho_frame({0, 0, 0}, {0, 0, 1}, {1, 0, 0}, true),
		radius     = 1.0,
		semi_angle = math.PI * 0.25,
	}
	sd_apex := analytic_surface_signed_distance(&cone, {0, 0, -2.0})
	testing.expect(t, math.abs(sd_apex - 1.0) < 1e-9, "single-nappe cone distance beyond apex must be 1.0")
}
