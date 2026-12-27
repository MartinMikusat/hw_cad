package brep

import "core:math"
import "core:strings"
import "core:testing"
import "hwcad:mesh"
import "hwcad:nurbs"
import "hwcad:step_brep"

// Regression tests for Wave 35 fixes across NURBS export, torus tessellation/export,
// surface_props partial torus area & closed-shell volume check, transform overflow/empty,
// and mirror partial-arc U reflection + UV loop winding preservation.

@(test)
test_wave35_nurbs_export_no_double_quotes_and_rejects_bad_degree :: proc(t: ^testing.T) {
	s, ok := tbrep_make_bilinear_nurbs_solid_patch("w35_patch", {0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {10, 10, 0})
	if !testing.expect(t, ok) {
		return
	}
	defer tbrep_destroy(&s)

	step, eok := export_nurbs_patch_step("w35_patch", &s.nurbs_surfaces[0])
	defer if len(step) > 0 { delete(step) }
	testing.expect(t, eok)
	testing.expect(t, !strings.contains(step, "''w35_patch"), "must not double-quote entity names")
	testing.expect(t, strings.contains(step, "FILE_NAME('w35_patch.step',"))
	testing.expect(t, strings.contains(step, "SHELL_BASED_SURFACE_MODEL('w35_patch',"))
	testing.expect(t, strings.contains(step, "SHAPE_REPRESENTATION('w35_patch',"))

	// Degree above MAX_DEGREE must fail cleanly instead of exporting zeroed corners.
	bad := nurbs.Surface{
		deg_u   = nurbs.MAX_DEGREE + 1,
		deg_v   = 1,
		nu      = nurbs.MAX_DEGREE + 2,
		nv      = 2,
		knots_u = []f64{0},
		knots_v = []f64{0},
		ctrl    = [][3]f64{{0, 0, 0}},
	}
	bad_step, bad_ok := export_nurbs_patch_step("bad", &bad)
	if len(bad_step) > 0 { delete(bad_step) }
	testing.expect(t, !bad_ok)
}

@(test)
test_wave35_torus_tessellate_and_partial_area :: proc(t: ^testing.T) {
	torus, ok := tbrep_make_torus("w35_torus", {0, 0, 0}, 20, 5)
	if !testing.expect(t, ok) {
		return
	}
	defer tbrep_destroy(&torus)

	// tbrep_tessellate must now tessellate .Torus faces instead of returning 0 triangles.
	m, tok := tbrep_tessellate(&torus, 24)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, tok && m.tri_count > 0)

	// Outer half-tube patch v in [-pi/2, pi/2], R=20, r=5: exact area = 2*pi*r*(R*pi + 2*r).
	torus.faces[0].v_min = -math.PI * 0.5
	torus.faces[0].v_max = math.PI * 0.5
	area, aok := tbrep_analytic_surface_area(&torus)
	want := 2.0 * math.PI * 5.0 * (20.0 * math.PI + 10.0)
	testing.expect(t, aok)
	testing.expectf(t, math.abs(area - want) < 1e-8, "partial torus area got %.6f, want %.6f", area, want)

	// Single open cylinder wall must fail closed-shell volume check.
	open_cyl: TBRep_Solid
	tbrep_init(&open_cyl, "w35_open_cyl")
	defer tbrep_destroy(&open_cyl)
	testing.expect(t, tbrep_add_cylinder_face(&open_cyl, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5, 10))
	_, vok := tbrep_analytic_volume(&open_cyl)
	testing.expect(t, !vok, "open cylinder without caps must not return a Gauss volume")

	// Torus STEP exporter must emit 2 ORIENTED_EDGEs (manifold seam-slit).
	step, sok := export_analytic_torus_step("w35_torus", {0, 0, 0}, 20, 5)
	defer if len(step) > 0 { delete(step) }
	testing.expect(t, sok)
	testing.expect_value(t, strings.count(step, "ORIENTED_EDGE("), 2)

	// Invalid/spindle torus area/volume helpers must return 0.
	testing.expect_value(t, tbrep_torus_volume(5, 5), 0.0)
	testing.expect_value(t, tbrep_torus_area(5, 10), 0.0)
}

@(test)
test_wave35_transform_and_mirror_guards :: proc(t: ^testing.T) {
	// Empty solid must be rejected by transforms (matching tbrep_mirror_plane).
	empty: TBRep_Solid
	tbrep_init(&empty, "w35_empty")
	defer tbrep_destroy(&empty)
	testing.expect(t, !tbrep_translate(&empty, {1, 0, 0}))
	testing.expect(t, !tbrep_rotate_z(&empty, 0.5))
	testing.expect(t, !tbrep_scale_uniform(&empty, 2.0))

	// Overflowing scale must fail without mutating the solid.
	box, ok := tbrep_make_box("w35_box", {1e120, 0, 0}, {10, 10, 10})
	if !testing.expect(t, ok) {
		return
	}
	defer tbrep_destroy(&box)
	testing.expect(t, !tbrep_scale_uniform(&box, 1e200))
	testing.expect_value(t, box.faces[0].analytic.frame.origin[0], 1e120)

	// Partial cylinder arc mirrored across YZ (x=0): u in [0, pi/2] must land in x<=0, y>=0.
	cyl: TBRep_Solid
	tbrep_init(&cyl, "w35_arc")
	defer tbrep_destroy(&cyl)
	testing.expect(t, tbrep_add_cylinder_face(&cyl, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 2.0, 5.0, math.PI * 0.5))
	testing.expect(t, tbrep_mirror_x(&cyl))
	f := &cyl.faces[0]
	um := 0.5 * (f.u_min + f.u_max)
	p, _ := step_brep.analytic_surface_eval(&f.analytic, um, 0.0)
	testing.expectf(t, p[0] < -1.0 && p[1] > 1.0, "mirrored quarter-arc midpoint should have x<0, y>0, got %v", p)

	// Mirrored planar outer loop must preserve positive (CCW) UV signed area.
	mbox, mok := tbrep_make_box("w35_mbox", {0, 0, 0}, {10, 10, 10})
	if !testing.expect(t, mok) {
		return
	}
	defer tbrep_destroy(&mbox)
	testing.expect(t, tbrep_mirror_x(&mbox))
	testing.expect(t, tbrep_loop_signed_area_uv(mbox.faces[0].loops[0].uv_pts) > 0)
}
