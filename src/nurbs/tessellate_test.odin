package nurbs

import "core:math"
import "core:testing"

@(test)
test_quarter_circle_knot_insertion :: proc(t: ^testing.T) {
	c := Curve{
		degree  = 2,
		knots   = {0, 0, 0, 1, 1, 1},
		ctrl    = {{10, 0, 0}, {10, 10, 0}, {0, 10, 0}},
		weights = {1, math.SQRT_TWO * 0.5, 1},
	}
	for times in 1 ..= 2 {
		refined, err := curve_insert_knot(&c, 0.4, times)
		defer curve_destroy(&refined)
		testing.expect_value(t, err, Basis_Error.None)
		if err != .None {
			return
		}
		testing.expect_value(t, len(refined.ctrl), 3 + times)
		testing.expect_value(t, len(refined.weights), 3 + times)
		for i in 0 ..= 20 {
			u := f64(i) / 20
			a, ea := curve_eval(&c, u)
			b, eb := curve_eval(&refined, u)
			testing.expect_value(t, ea, Basis_Error.None)
			testing.expect_value(t, eb, Basis_Error.None)
			delta := a - b
			testing.expect(t, tess_dot(delta, delta) < 1e-22, "knot insertion moved the arc")
		}
	}
}

@(test)
test_curve_split_at_interior_parameter :: proc(t: ^testing.T) {
	c := Curve{
		degree = 3,
		knots  = {0, 0, 0, 0, 0.4, 1, 1, 1, 1},
		ctrl   = {{0, 0, 0}, {1, 3, 0}, {2, -1, 2}, {4, 1, 1}, {5, 0, 0}},
	}
	left, right, err := curve_split(&c, 0.4)
	defer curve_destroy(&left)
	defer curve_destroy(&right)
	testing.expect_value(t, err, Basis_Error.None)
	if err != .None {
		return
	}
	testing.expect_value(t, left.knots[len(left.ctrl)], 0.4)
	testing.expect_value(t, right.knots[right.degree], 0.4)
	testing.expect(t, len(left.weights) == 0 && len(right.weights) == 0)
	halves := [2]^Curve{&left, &right}
	for half, i in halves {
		for j in 0 ..= 10 {
			u := 0.4 * f64(j) / 10 if i == 0 else 0.4 + 0.6 * f64(j) / 10
			a, ea := curve_eval(&c, u)
			b, eb := curve_eval(half, u)
			testing.expect_value(t, ea, Basis_Error.None)
			testing.expect_value(t, eb, Basis_Error.None)
			delta := a - b
			testing.expect(t, tess_dot(delta, delta) < 1e-22, "split changed curve geometry")
		}
	}
}

@(test)
test_adaptive_bicubic_bump :: proc(t: ^testing.T) {
	ctrl: [16][3]f64
	for i in 0 ..< 4 {
		for j in 0 ..< 4 {
			z := 3.0 if i > 0 && i < 3 && j > 0 && j < 3 else 0.0
			ctrl[4 * i + j] = {10 * f64(i), 10 * f64(j), z}
		}
	}
	s := Surface{
		deg_u   = 3,
		deg_v   = 3,
		nu      = 4,
		nv      = 4,
		knots_u = {0, 0, 0, 0, 1, 1, 1, 1},
		knots_v = {0, 0, 0, 0, 1, 1, 1, 1},
		ctrl    = ctrl[:],
	}
	counts: [2]int
	tolerances := [2]f64{0.5, 0.01}
	for tol, pass in tolerances {
		tb, err := surface_tessellate_adaptive(&s, tol)
		defer tri_buffer_destroy(&tb)
		testing.expect_value(t, err, Basis_Error.None)
		if err != .None {
			return
		}
		counts[pass] = len(tb.tris)
		testing.expect_value(t, len(tb.normals), len(tb.tris))
		for tri, i in tb.tris {
			for pt, j in tri {
				// Interior Bernstein functions sum to 3t(1-t) on each axis.
				u, v := f64(pt[0]) / 30, f64(pt[1]) / 30
				testing.expect(t, 0 <= u && u <= 1 && 0 <= v && v <= 1)
				z := 27 * u * (1 - u) * v * (1 - v)
				testing.expect(t, abs(f64(pt[2]) - z) <= tol, "vertex outside surface tolerance")
				n := tb.normals[i][j]
				len_sq := n[0] * n[0] + n[1] * n[1] + n[2] * n[2]
				testing.expect(t, abs(len_sq - 1) < 1e-5 && n[2] > 0)
			}
		}
	}
	testing.expect(t, counts[0] > 0 && counts[1] > counts[0], "tighter tolerance must refine the bump")
}
