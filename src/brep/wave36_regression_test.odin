package brep

import "core:math"
import "core:testing"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Regression tests for Wave 36 fixes:
// - tbrep_tessellate now meshes .Cone faces instead of dropping them silently
// - tbrep_add_cone_face assigns unique loop entity IDs when id == 0
// - tbrep_frustum_volume returns 0 on negative/non-finite inputs
// - tbrep_validate_solid checks NURBS UV domain, frame handedness, and empty loops
// - summarize_step_brep counts OPEN_SHELL, SHELL_BASED_SURFACE_MODEL, BREP_WITH_VOIDS, BEZIER_SURFACE
// - tbrep_to_hwcad_text rejects outward cylinder / sphere instead of flattening to a box
// - export_analytic_cone_step inverted (apex at base_center) emits positive signed volume

@(test)
test_wave36_cone_tessellate_ids_and_volume :: proc(t: ^testing.T) {
	cone, ok := tbrep_make_cone("w36_cone", {0, 0, 0}, 10, 20, 32)
	if !testing.expect(t, ok) {
		return
	}
	defer tbrep_destroy(&cone)

	m, tok := tbrep_tessellate(&cone, 32)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, tok && m.tri_count > 64)
	want_vol := tbrep_frustum_volume(10, 0, 20)
	testing.expectf(t, math.abs(m.volume_mm3 - want_vol) / want_vol < 0.05, "cone tess vol %.2f vs %.2f", m.volume_mm3, want_vol)

	// Invalid volume inputs must return 0.
	testing.expect_value(t, tbrep_frustum_volume(10, 0, -5), 0.0)
	testing.expect_value(t, tbrep_frustum_volume(0, 0, 10), 0.0)

	// Default id=0 cone faces must get unique loop entity IDs.
	s: TBRep_Solid
	tbrep_init(&s, "w36_cones")
	defer tbrep_destroy(&s)
	testing.expect(t, tbrep_add_cone_face(&s, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5, 0.2, 10))
	testing.expect(t, tbrep_add_cone_face(&s, {0, 0, 20}, {1, 0, 0}, {0, 0, 1}, 5, 0.2, 10))
	testing.expect(t, s.faces[0].loops[0].entity_id != s.faces[1].loops[0].entity_id)

	// Inverted pointed cone AP242 export (r_bottom=0, r_top=10) must round-trip cleanly.
	step, eok := export_analytic_frustum_step("w36_inv", {0, 0, 0}, 0, 10, 20)
	defer if len(step) > 0 { delete(step) }
	testing.expect(t, eok)
	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	rm, _, rok := tessellate_step_file(&f, 16)
	defer mesh.mesh_destroy(&rm)
	testing.expect(t, rok && math.abs(rm.volume_mm3 - want_vol) / want_vol < 0.08)
}

@(test)
test_wave36_validate_and_summary_and_hwcad_guards :: proc(t: ^testing.T) {
	// Left-handed frame must fail validation.
	box, ok := tbrep_make_box("w36_lh", {0, 0, 0}, {10, 10, 10})
	if !testing.expect(t, ok) {
		return
	}
	defer tbrep_destroy(&box)
	box.faces[0].analytic.frame.y_dir = -box.faces[0].analytic.frame.y_dir
	rep := tbrep_validate_solid(&box)
	testing.expect(t, !rep.valid && rep.non_unit_frames >= 1)

	// Empty-loop face must fail validation.
	box.faces[0].analytic.frame.y_dir = -box.faces[0].analytic.frame.y_dir
	saved := box.faces[0].loops
	box.faces[0].loops = nil
	rep2 := tbrep_validate_solid(&box)
	box.faces[0].loops = saved
	testing.expect(t, !rep2.valid && rep2.degenerate_loops >= 1)

	// NURBS face with inverted UV domain must fail validation.
	nb, nok := tbrep_make_bilinear_nurbs_solid_patch("w36_nb", {0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {10, 10, 0})
	if !testing.expect(t, nok) {
		return
	}
	defer tbrep_destroy(&nb)
	nb.faces[0].u_min = 2.0
	nb.faces[0].u_max = 1.0
	rep3 := tbrep_validate_solid(&nb)
	testing.expect(t, !rep3.valid)

	// tbrep_to_hwcad_text must refuse a sphere instead of silently flattening it to a box.
	sph, sok := tbrep_make_sphere("w36_sph", {0, 0, 0}, 10)
	if !testing.expect(t, sok) {
		return
	}
	defer tbrep_destroy(&sph)
	hw_txt, hw_ok := tbrep_to_hwcad_text(&sph)
	if len(hw_txt) > 0 { delete(hw_txt) }
	testing.expect(t, !hw_ok)

	// summarize_step_brep must count OPEN_SHELL and SHELL_BASED_SURFACE_MODEL and bare BEZIER_SURFACE.
	nb_step, nb_eok := export_nurbs_patch_step("w36_nb_sum", &nb.nurbs_surfaces[0])
	defer if len(nb_step) > 0 { delete(nb_step) }
	testing.expect(t, nb_eok)
	nf: p21.File
	nperr := p21.parse(transmute([]byte)nb_step, &nf)
	defer p21.file_destroy(&nf)
	testing.expect_value(t, nperr.message, "")
	sum := summarize_step_brep(&nf)
	testing.expect_value(t, sum.open_shells, 1)
	testing.expect_value(t, sum.sheet_models, 1)
	testing.expect_value(t, sum.bspline_surfaces, 1)
	testing.expect(t, !step_brep_summary_is_pure_analytic(sum))
}
