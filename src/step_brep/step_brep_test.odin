package step_brep

import "core:math"
import "core:os"
import "core:testing"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

@(test)
test_extract_and_evaluate_real_nx_and_rational_step_surfaces :: proc(t: ^testing.T) {
	cases := []string{
		"references/corpus/arris/tests/fixtures/blend/bicubic-top-box-edge-fillet/bicubic-top-box.step",
		"references/corpus/nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp",
		"references/corpus/hd20/cad/step/hd17-wave-generator.step",
	}
	tested_surfs := 0
	for path in cases {
		testing.expect(t, os.exists(path), path)
		if !os.exists(path) {
			continue
		}
		data, r_err := os.read_entire_file_from_path(path, context.allocator)
		testing.expect_value(t, r_err, nil)
		defer delete(data)

		f: p21.File
		perr := p21.parse(data, &f)
		testing.expect_value(t, perr.message, "")
		defer p21.file_destroy(&f)

		sum := summarize(&f)
		testing.expect(t, sum.bspline_surfs > 0, "expected real B-spline surfaces in fixture")

		for &ent in f.entities {
			is_bsurf := false
			if !ent.is_complex && ent.type_name == "B_SPLINE_SURFACE_WITH_KNOTS" {
				is_bsurf = true
			} else if ent.is_complex {
				for i := u32(0); i < ent.parts.count; i += 1 {
					if f.complex_parts[ent.parts.offset + i].type_name == "B_SPLINE_SURFACE_WITH_KNOTS" {
						is_bsurf = true
						break
					}
				}
			}
			if !is_bsurf { continue }

			surf, err_msg, ok := extract_bspline_surface(&f, &ent, sum.length_scale_mm)
			testing.expect(t, ok, err_msg)
			if !ok { continue }
			defer nurbs.surface_destroy(&surf)

			umin := surf.knots_u[surf.deg_u]
			umax := surf.knots_u[len(surf.knots_u) - 1 - surf.deg_u]
			vmin := surf.knots_v[surf.deg_v]
			vmax := surf.knots_v[len(surf.knots_v) - 1 - surf.deg_v]
			u := (umin + umax) * 0.5
			v := (vmin + vmax) * 0.5
			samp, serr := nurbs.surface_eval_sample(&surf, u, v)
			testing.expect_value(t, serr, nurbs.Basis_Error.None)
			for c in samp.pos {
				testing.expect(t, !math.is_nan(c) && !math.is_inf(c), "evaluated NURBS pos must be finite")
			}
			if samp.has_norm {
				nl := math.sqrt(samp.normal[0]*samp.normal[0] + samp.normal[1]*samp.normal[1] + samp.normal[2]*samp.normal[2])
				testing.expect(t, math.abs(nl - 1.0) < 1e-10, "evaluated NURBS normal must be unit length")
			}
			tested_surfs += 1
		}
		free_all(context.temp_allocator)
	}
	testing.expect(t, tested_surfs > 0, "must have extracted and evaluated >= 1 real corpus NURBS surface")
}
