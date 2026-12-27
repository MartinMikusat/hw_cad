package brep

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
