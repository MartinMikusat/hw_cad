package brep

import "core:math"
import "core:testing"
import "hwcad:nurbs"
import "hwcad:step_brep"

@(test)
test_step_bspline_square_trim :: proc(t: ^testing.T) {
	s := nurbs.Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 1, 1}, knots_v = {0, 0, 1, 1},
		ctrl = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {1, 1, 0}},
	}
	square := [4][3]f64{{0.25, 0.25, 0}, {0.75, 0.25, 0}, {0.75, 0.75, 0}, {0.25, 0.75, 0}}
	loops := [1]step_brep.Face_Loop_3D{{is_outer = true, pts = square[:]}}
	rf := step_brep.Resolved_Face_Loops{loops = loops[:]}
	tris := make([dynamic][3][3]f32)
	defer delete(tris)
	RES :: 8
	FULL :: 2 * RES * RES
	for sense in ([2]bool{true, false}) {
		clear(&tris)
		rf.same_sense = sense
		testing.expect(t, tessellate_bspline_face(&s, &rf, RES, &tris))
		testing.expectf(t, len(tris) == FULL / 4 && len(tris) < FULL, "got %d want %d (full=%d, sense=%v)", len(tris), FULL / 4, FULL, sense)
		for tri in tris {
			center := (tri[0] + tri[1] + tri[2]) / 3.0
			for d in 0 ..< 2 {
				testing.expect(t, center[d] > 0.25 && center[d] < 0.75)
			}
			ab, ac := tri[1] - tri[0], tri[2] - tri[0]
			z := ab[0] * ac[1] - ab[1] * ac[0]
			testing.expect(t, z > 0 if sense else z < 0)
		}
	}

	line := [3][3]f64{{0.25, 0.25, 0}, {0.5, 0.5, 0}, {0.75, 0.75, 0}}
	for pts in ([2][][3]f64{nil, line[:]}) {
		clear(&tris)
		loops[0].pts = pts
		testing.expect(t, tessellate_bspline_face(&s, &rf, RES, &tris))
		testing.expect(t, len(tris) == FULL)
	}
}

@(test)
test_step_cone_apex_and_sphere_meridian_slit :: proc(t: ^testing.T) {
	// Cone tip bounded by a single full-circle constant-v loop (no explicit VERTEX_LOOP).
	cone := step_brep.Analytic_Surface{
		kind       = .Cone,
		frame      = {origin = {0, 0, 0}, x_dir = {1, 0, 0}, y_dir = {0, 1, 0}, z_dir = {0, 0, 1}},
		radius     = 2.0,
		semi_angle = math.PI / 4.0,
	}
	ring: [16][3]f64
	v_rim := 2.0
	for &p, i in ring {
		u := 2.0 * math.PI * f64(i) / f64(len(ring))
		p, _ = step_brep.analytic_surface_eval(&cone, u, v_rim)
	}
	cone_loops := [1]step_brep.Face_Loop_3D{{is_outer = true, pts = ring[:]}}
	cone_rf := step_brep.Resolved_Face_Loops{loops = cone_loops[:], same_sense = true}
	tris := make([dynamic][3][3]f32)
	defer delete(tris)
	testing.expect(t, tessellate_curved_analytic_face(&cone, &cone_rf, 8, &tris))
	testing.expect_value(t, len(tris), len(ring))

	// Full closed sphere bounded by a single pole-to-pole meridian seam-slit (forward + back).
	sphere := step_brep.Analytic_Surface{
		kind   = .Sphere,
		frame  = {origin = {0, 0, 0}, x_dir = {1, 0, 0}, y_dir = {0, 1, 0}, z_dir = {0, 0, 1}},
		radius = 1.75,
	}
	slit: [16][3]f64
	for i in 0 ..= 8 {
		v := math.PI * 0.5 - math.PI * f64(i) / 8.0
		slit[i], _ = step_brep.analytic_surface_eval(&sphere, -math.PI, v)
	}
	for i in 9 ..< 16 {
		slit[i] = slit[16 - i]
	}
	sph_loops := [1]step_brep.Face_Loop_3D{{is_outer = true, pts = slit[:]}}
	sph_rf := step_brep.Resolved_Face_Loops{loops = sph_loops[:], same_sense = true}
	clear(&tris)
	testing.expect(t, tessellate_curved_analytic_face(&sphere, &sph_rf, 8, &tris))
	testing.expect(t, len(tris) >= 200, "meridian seam-slit must tessellate full sphere")
	area := 0.0
	for tri in tris {
		ab := tri[1] - tri[0]
		ac := tri[2] - tri[0]
		cx := f64(ab[1] * ac[2] - ab[2] * ac[1])
		cy := f64(ab[2] * ac[0] - ab[0] * ac[2])
		cz := f64(ab[0] * ac[1] - ab[1] * ac[0])
		area += 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)
	}
	expected_area := 4.0 * math.PI * sphere.radius * sphere.radius
	testing.expectf(t, math.abs(area / expected_area - 1.0) < 0.03, "sphere area %.4f vs %.4f", area, expected_area)
}

@(test)
test_step_seam_slit_cone_cap :: proc(t: ^testing.T) {
	// Cone cap bounded by a single loop visiting the apex via a seam curve (like iso4762 #982).
	cone := step_brep.Analytic_Surface{
		kind       = .Cone,
		frame      = {origin = {0, 0, 0}, x_dir = {1, 0, 0}, y_dir = {0, 1, 0}, z_dir = {0, 0, 1}},
		radius     = 1e-16,
		semi_angle = math.PI / 3.0,
	}
	v_apex := -cone.radius / math.sin(cone.semi_angle)
	apex, _ := step_brep.analytic_surface_eval(&cone, 0, v_apex)
	pts: [8][3]f64
	pts[0] = apex
	for i in 0 ..< 7 {
		u := 2.0 * math.PI * f64(i) / 6.0
		pts[i + 1], _ = step_brep.analytic_surface_eval(&cone, u, 1.0)
	}
	loops := [1]step_brep.Face_Loop_3D{{is_outer = false, pts = pts[:]}}
	rf := step_brep.Resolved_Face_Loops{loops = loops[:], same_sense = false}
	tris := make([dynamic][3][3]f32)
	defer delete(tris)
	testing.expect(t, tessellate_curved_analytic_face(&cone, &rf, 8, &tris))
	testing.expect_value(t, len(tris), 6)
}
