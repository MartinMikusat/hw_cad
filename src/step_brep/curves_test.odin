package step_brep

import "core:math"
import "core:os"
import "core:testing"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

@(test)
test_step_rational_quarter_circle :: proc(t: ^testing.T) {
	src := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(1.,0.,0.));
#2=CARTESIAN_POINT('',(1.,1.,0.));
#3=CARTESIAN_POINT('',(0.,1.,0.));
#4=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.)
B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.) CURVE()
GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.))
REPRESENTATION_ITEM('quarter circle'));
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	parse_err := p21.parse(transmute([]byte)src, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, parse_err.message, "")
	ent, found := p21.file_find_entity(&f, 4)
	testing.expect(t, found, "missing quarter circle")
	if !found {
		return
	}
	crv, err, ok := extract_bspline_curve(&f, ent, 10.0)
	testing.expect(t, ok, err)
	if !ok {
		return
	}
	defer nurbs.curve_destroy(&crv)
	testing.expect_value(t, len(crv.weights), 3)
	for i in 0..=32 {
		pt, eval_err := nurbs.curve_eval(&crv, f64(i) / 32.0)
		testing.expect_value(t, eval_err, nurbs.Basis_Error.None)
		radius := math.sqrt(pt[0] * pt[0] + pt[1] * pt[1])
		testing.expect(t, math.abs(radius - 10.0) < 1e-12, "quarter circle must retain a 10 mm radius")
		testing.expect(t, pt[0] >= 0 && pt[1] >= 0 && pt[2] == 0, "expected first quadrant in XY")
	}
}

@(test)
test_step_corpus_curves_faces_and_occurrences :: proc(t: ^testing.T) {
	radial :: "references/corpus/radial-engine/Radial Engine.STEP"
	paths := []string{
		"references/corpus/nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp",
		radial,
	}
	for path in paths {
		data, read_err := os.read_entire_file_from_path(path, context.allocator)
		testing.expect(t, read_err == nil, path)
		if read_err != nil {
			continue
		}
		defer delete(data)
		f: p21.File
		parse_err := p21.parse(data, &f)
		defer p21.file_destroy(&f)
		testing.expect_value(t, parse_err.message, "")
		if parse_err.message != "" {
			continue
		}
		summary := summarize(&f)
		curves, faces, edges := 0, 0, 0
		for &ent in f.entities {
			if ent.type_name == "ADVANCED_FACE" {
				defer free_all(context.temp_allocator)
				fi, ok := extract_face_topology(&f, &ent)
				testing.expect(t, ok, "failed to resolve ADVANCED_FACE")
				if !ok {
					continue
				}
				defer face_info_destroy(&fi)
				testing.expect_value(t, fi.face_id, ent.id)
				_, found := p21.file_find_entity(&f, fi.surface_id)
				testing.expect(t, fi.surface_id > 0 && found, "face requires a surface reference")
				testing.expect(t, len(fi.bounds) > 0, "face requires at least one bound")
				for bound in fi.bounds {
					edges += bound.edge_count
				}
				faces += 1
				continue
			}
			is_curve := ent.type_name == "B_SPLINE_CURVE_WITH_KNOTS"
			if ent.is_complex {
				for part in f.complex_parts[ent.parts.offset:ent.parts.offset + ent.parts.count] {
					if part.type_name == "B_SPLINE_CURVE_WITH_KNOTS" {
						is_curve = true
						break
					}
				}
			}
			if !is_curve {
				continue
			}
			defer free_all(context.temp_allocator)
			crv, err, ok := extract_bspline_curve(&f, &ent, summary.length_scale_mm)
			testing.expect(t, ok, err)
			if !ok {
				continue
			}
			defer nurbs.curve_destroy(&crv)
			lo := crv.knots[crv.degree]
			hi := crv.knots[len(crv.ctrl)]
			for i in 0..=4 {
				pt, eval_err := nurbs.curve_eval(&crv, lo + (hi - lo) * f64(i) / 4.0)
				testing.expect_value(t, eval_err, nurbs.Basis_Error.None)
				for coord in pt {
					testing.expect(t, !math.is_nan(coord) && !math.is_inf(coord), "nonfinite curve sample")
				}
			}
			curves += 1
		}
		testing.expect(t, curves > 0 && faces > 0 && edges > 0, path)
		testing.expect_value(t, faces, summary.advanced_faces)
		instances := extract_assembly_transforms(&f, summary.length_scale_mm)
		defer delete(instances)
		testing.expect_value(t, len(instances), summary.occurrences)
		if path == radial {
			testing.expect(t, len(instances) >= 100, "expected at least 100 Radial Engine occurrences")
		}
		for inst in instances {
			_, parent_found := p21.file_find_entity(&f, inst.relating_pd)
			_, child_found := p21.file_find_entity(&f, inst.related_pd)
			testing.expect(t, parent_found && child_found, "unresolved assembly product definition")
		}
		free_all(context.temp_allocator)
	}
}

@(test)
test_step_pcurve_control_points_stay_in_unit_uv_space :: proc(t: ^testing.T) {
	src := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.));
#2=CARTESIAN_POINT('',(0.5,0.25));
#3=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	parse_err := p21.parse(transmute([]byte)src, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, parse_err.message, "")
	ent, found := p21.file_find_entity(&f, 3)
	testing.expect(t, found, "missing pcurve spline")
	if !found {
		return
	}
	// A 25.4 mm (inch) file must not rescale UV pcurve control points.
	crv, err, ok := extract_bspline_curve(&f, ent, 25.4, context.allocator, true)
	if !ok {
		testing.expect(t, ok, err)
		return
	}
	defer nurbs.curve_destroy(&crv)
	testing.expect_value(t, crv.ctrl[0], [3]f64{0.0, 0.0, 0.0})
	testing.expect_value(t, crv.ctrl[1], [3]f64{0.5, 0.25, 0.0})

	// A nonpositive length scale is rejected instead of silently corrupting.
	_, zero_err, zero_ok := extract_bspline_curve(&f, ent, 0.0)
	testing.expect(t, !zero_ok && zero_err != "", "expected a clean error for a zero length scale")
}
