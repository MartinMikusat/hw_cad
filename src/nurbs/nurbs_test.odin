package nurbs

import "core:math"
import "core:testing"

@(test)
test_rational_quarter_circle_exact_radius :: proc(t: ^testing.T) {
	w := math.SQRT_TWO * 0.5
	c := Curve{
		degree  = 2,
		knots   = {0, 0, 0, 1, 1, 1},
		ctrl    = {{10, 0, 0}, {10, 10, 0}, {0, 10, 0}},
		weights = {1, w, 1},
	}
	for i := 0; i <= 20; i += 1 {
		u := f64(i) / 20.0
		p, err := curve_eval(&c, u)
		testing.expect_value(t, err, Basis_Error.None)
		rad := math.sqrt(p[0] * p[0] + p[1] * p[1])
		testing.expect(t, math.abs(rad - 10.0) < 1e-11, "rational quarter circle radius must be exact 10.0")
		testing.expect(t, math.abs(p[2]) < 1e-12, "z must remain 0")
	}

	// Verify 1st & 2nd derivatives against central finite differences (optimal h for f64).
	u := 0.37
	h1 := 1e-6
	h2 := 1e-4
	_, d1, d2, derr := curve_eval_derivs(&c, u)
	testing.expect_value(t, derr, Basis_Error.None)
	p1p, _ := curve_eval(&c, u + h1)
	p1m, _ := curve_eval(&c, u - h1)
	p2p, _ := curve_eval(&c, u + h2)
	p2m, _ := curve_eval(&c, u - h2)
	p0, _ := curve_eval(&c, u)
	for k := 0; k < 3; k += 1 {
		fd1 := (p1p[k] - p1m[k]) / (2.0 * h1)
		fd2 := (p2p[k] - 2.0 * p0[k] + p2m[k]) / (h2 * h2)
		testing.expect(t, math.abs(d1[k] - fd1) < 1e-7, "curve d1 mismatch vs finite difference")
		testing.expect(t, math.abs(d2[k] - fd2) < 1e-5, "curve d2 mismatch vs finite difference")
	}
}

@(test)
test_degenerate_overclamped_knots_guarded :: proc(t: ^testing.T) {
	// Upstream SMLib [B405] case: extra repeated end knots creating zero-length spans.
	knots := []f64{0, 0, 0, 0, 0, 0.5, 1, 1, 1, 1, 1}
	spn, err := find_span(knots, 3, 1.0)
	testing.expect_value(t, err, Basis_Error.None)
	testing.expect(t, knots[spn + 1] > knots[spn], "find_span must skip degenerate zero-length end span")
}

@(test)
test_surface_eval_and_newton_inversion :: proc(t: ^testing.T) {
	// Smooth bicubic patch z = sin-like bump.
	ctrl: [16][3]f64
	for i := 0; i < 4; i += 1 {
		for j := 0; j < 4; j += 1 {
			x := f64(i) * 10.0
			y := f64(j) * 10.0
			z := 3.0 if (i == 1 || i == 2) && (j == 1 || j == 2) else 0.0
			ctrl[i * 4 + j] = {x, y, z}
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
	samp, err := surface_eval_sample(&s, 0.42, 0.63)
	testing.expect_value(t, err, Basis_Error.None)
	testing.expect(t, samp.has_norm, "surface must produce valid unit normal")
	nlen := math.sqrt(samp.normal[0]*samp.normal[0] + samp.normal[1]*samp.normal[1] + samp.normal[2]*samp.normal[2])
	testing.expect(t, math.abs(nlen - 1.0) < 1e-12, "surface normal must be unit length")

	u, v, dist, ok := surface_invert(&s, samp.pos, 0.5, 0.5)
	testing.expect(t, ok, "Newton surface inversion must converge")
	testing.expect(t, dist < 1e-9, "inversion residual must be < 1e-9")
	testing.expect(t, math.abs(u - 0.42) < 1e-8 && math.abs(v - 0.63) < 1e-8, "recovered (u,v) mismatch")
}

@(test)
test_unclamped_basis_matches_derivatives_at_endpoint :: proc(t: ^testing.T) {
	knots := [6]f64{0, 1, 2, 3, 4, 5}
	n_buf: [3]f64
	_, err := basis_eval(knots[:], 2, 2.0, n_buf[:])
	testing.expect_value(t, err, Basis_Error.None)
	ders: [MAX_DERIV + 1][MAX_DEGREE + 1]f64
	_, derr := basis_derivs(knots[:], 2, 2.0, 1, &ders)
	testing.expect_value(t, derr, Basis_Error.None)
	for k in 0 ..= 2 {
		testing.expect(t, math.abs(n_buf[k] - ders[0][k]) < 1e-12, "unclamped basis_eval must match basis_derivs")
	}
	testing.expect(t, math.abs(n_buf[0] - 0.5) < 1e-12 && math.abs(n_buf[1] - 0.5) < 1e-12, "expected [0.5, 0.5, 0]")
}
