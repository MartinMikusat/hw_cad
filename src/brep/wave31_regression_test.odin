package brep

import "core:math"
import "core:testing"
import "hwcad:nurbs"

@(test)
test_wave31_tbrep_export_guards :: proc(t: ^testing.T) {
	// Partial sphere (hemisphere) must be refused instead of exported as a full ball.
	s: TBRep_Solid
	tbrep_init(&s, "w31_hemi")
	defer tbrep_destroy(&s)
	testing.expect(t, tbrep_add_sphere_face(&s, {0, 0, 0}, 10))
	s.faces[0].v_max = 0.0
	step, ok := export_tbrep_solid_step(&s)
	if len(step) > 0 {
		delete(step)
	}
	testing.expect(t, !ok, "partial sphere must be rejected by export_tbrep_solid_step")

	// Cylinder with an extra inner hole loop must be refused instead of dropping the hole.
	c: TBRep_Solid
	tbrep_init(&c, "w31_cyl_hole")
	defer tbrep_destroy(&c)
	testing.expect(t, tbrep_add_cylinder_face(&c, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5, 10))
	hole := make([][2]f64, 3, c.allocator)
	hole[0] = {1, 2}
	hole[1] = {2, 2}
	hole[2] = {1.5, 4}
	old_loops := c.faces[0].loops
	new_loops := make([]TBRep_Loop, 2, c.allocator)
	new_loops[0] = old_loops[0]
	new_loops[1] = TBRep_Loop{uv_pts = hole, is_outer = false}
	delete(old_loops, c.allocator)
	c.faces[0].loops = new_loops
	c_step, c_ok := export_tbrep_solid_step(&c)
	if len(c_step) > 0 {
		delete(c_step)
	}
	testing.expect(t, !c_ok, "cylinder with hole loop must be rejected by export_tbrep_solid_step")

	// Collinear / zero-area planar loop must be refused.
	p: TBRep_Solid
	tbrep_init(&p, "w31_sliver")
	defer tbrep_destroy(&p)
	collinear := [3][2]f64{{0, 0}, {5, 0}, {10, 0}}
	testing.expect(t, tbrep_add_plane_face(&p, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, collinear[:]))
	p_step, p_ok := export_tbrep_solid_step(&p)
	if len(p_step) > 0 {
		delete(p_step)
	}
	testing.expect(t, !p_ok, "collinear planar loop must be rejected by export_tbrep_solid_step")
}

@(test)
test_wave31_nurbs_bridge_domain_and_ids :: proc(t: ^testing.T) {
	s, ok := tbrep_make_bilinear_nurbs_solid_patch("w31_nbb", {0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {10, 10, 0})
	if !testing.expect(t, ok) {
		return
	}
	defer tbrep_destroy(&s)

	// Disjoint trim loop completely outside [0, 1] x [0, 1] must be rejected.
	outside_uv := [4][2]f64{{2, 2}, {4, 2}, {4, 4}, {2, 4}}
	testing.expect(t, !tbrep_add_nurbs_face(&s, s.nurbs_surfaces[0], outside_uv[:]))

	// Partially overlapping trim loop must clip to knot domain [0.5, 1] x [0, 1].
	overlap_uv := [4][2]f64{{0.5, -1}, {3, -1}, {3, 2}, {0.5, 2}}
	testing.expect(t, tbrep_add_nurbs_face(&s, s.nurbs_surfaces[0], overlap_uv[:]))
	testing.expect_value(t, len(s.faces), 2)
	testing.expect(t, math.abs(s.faces[1].u_min - 0.5) < 1e-12)
	testing.expect(t, math.abs(s.faces[1].u_max - 1.0) < 1e-12)
	testing.expect(t, math.abs(s.faces[1].v_min - 0.0) < 1e-12)
	testing.expect(t, math.abs(s.faces[1].v_max - 1.0) < 1e-12)

	// Default id=0 faces must receive distinct outer loop entity IDs.
	testing.expect(t, s.faces[0].loops[0].entity_id != s.faces[1].loops[0].entity_id)

	// Tessellation works with unchecked kernel on valid clipped patch.
	tris, tok := tbrep_tessellate_nurbs_face(&s, 1, 4, 4)
	defer delete(tris)
	testing.expect(t, tok && len(tris) > 0)

	// Invalid degree > MAX_DEGREE must be rejected by add.
	bad := nurbs.Surface{
		deg_u   = nurbs.MAX_DEGREE + 1,
		deg_v   = 1,
		nu      = nurbs.MAX_DEGREE + 2,
		nv      = 2,
		knots_u = []f64{0},
		knots_v = []f64{0},
		ctrl    = [][3]f64{{0, 0, 0}},
	}
	testing.expect(t, !tbrep_add_nurbs_face(&s, bad))
}

@(test)
test_wave31_cut_plane_coincident_no_dup_cap :: proc(t: ^testing.T) {
	box, ok := tbrep_make_box("w31_box", {0, 0, 0}, {10, 10, 10})
	if !testing.expect(t, ok) {
		return
	}
	defer tbrep_destroy(&box)

	// Cut plane coincident with the top face (z = 10), keeping the box (z <= 10).
	cut, cok := tbrep_cut_plane(&box, {0, 0, 10}, {0, 0, -1}, true)
	if !testing.expect(t, cok) {
		return
	}
	defer tbrep_destroy(&cut)
	testing.expect_value(t, len(cut.faces), 6)

	// Default id=0 faces in a plain solid must get distinct loop entity IDs.
	s: TBRep_Solid
	tbrep_init(&s, "w31_ids")
	defer tbrep_destroy(&s)
	rect := [4][2]f64{{0, 0}, {1, 0}, {1, 1}, {0, 1}}
	testing.expect(t, tbrep_add_plane_face(&s, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, rect[:]))
	testing.expect(t, tbrep_add_plane_face(&s, {0, 0, 5}, {1, 0, 0}, {0, 0, 1}, rect[:]))
	testing.expect(t, s.faces[0].loops[0].entity_id != s.faces[1].loops[0].entity_id)
}
