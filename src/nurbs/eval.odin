// Ported concepts from NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d)
// Source: source/SMLib/src/SmNurbsCrv.cpp, SmNurbsSrf.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"

// Role: Rational/non-rational NURBS curve and surface evaluation, analytic derivatives, normals, and Newton inversion.
// Wiring: Consumes basis.odin; used by step_brep verification and future tessellation/SSI kernels.

Curve :: struct {
	degree:    int,
	knots:     []f64,    // length = len(ctrl) + degree + 1
	ctrl:      [][3]f64, // Euclidean control points
	weights:   []f64,    // Empty => polynomial (all weights = 1.0)
	allocator: type_of(context.allocator),
}

Surface :: struct {
	deg_u:     int,
	deg_v:     int,
	nu:        int,      // Control point count along U
	nv:        int,      // Control point count along V
	knots_u:   []f64,    // length = nu + deg_u + 1
	knots_v:   []f64,    // length = nv + deg_v + 1
	ctrl:      [][3]f64, // Row-major [u * nv + v]
	weights:   []f64,    // Empty => polynomial (all weights = 1.0)
	allocator: type_of(context.allocator),
}

Surface_Sample :: struct {
	pos:       [3]f64,
	du:        [3]f64,
	dv:        [3]f64,
	normal:    [3]f64,
	has_norm:  bool,
}

curve_destroy :: proc(c: ^Curve) {
	a := c.allocator
	if a.procedure == nil { return }
	delete(c.knots, a)
	delete(c.ctrl, a)
	delete(c.weights, a)
	c^ = {}
}

surface_destroy :: proc(s: ^Surface) {
	a := s.allocator
	if a.procedure == nil { return }
	delete(s.knots_u, a)
	delete(s.knots_v, a)
	delete(s.ctrl, a)
	delete(s.weights, a)
	s^ = {}
}

curve_eval :: proc(c: ^Curve, u: f64) -> ([3]f64, Basis_Error) {
	if c == nil || c.degree < 0 || c.degree > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	if len(c.ctrl) <= c.degree || len(c.knots) != len(c.ctrl) + c.degree + 1 {
		return {}, .Invalid_Knots
	}
	// basis_eval writes out_n[0..=degree] outright, so no stack zero-fill is needed here.
	n_buf: [MAX_DEGREE + 1]f64 = ---
	spn, err := basis_eval(c.knots, c.degree, u, n_buf[:c.degree + 1])
	if err != .None {
		return {}, err
	}
	num: [3]f64
	den := 0.0
	rational := len(c.weights) == len(c.ctrl)
	for j := 0; j <= c.degree; j += 1 {
		idx := spn - c.degree + j
		w := c.weights[idx] if rational else 1.0
		bw := n_buf[j] * w
		num[0] += bw * c.ctrl[idx][0]
		num[1] += bw * c.ctrl[idx][1]
		num[2] += bw * c.ctrl[idx][2]
		den += bw
	}
	if math.abs(den) < 1e-24 {
		return {}, .Degenerate_Span
	}
	inv := 1.0 / den
	return {num[0] * inv, num[1] * inv, num[2] * inv}, .None
}

// Evaluates rational curve position, 1st derivative, and 2nd derivative via quotient rule (Piegl & Tiller A4.2).
curve_eval_derivs :: proc(c: ^Curve, u: f64) -> (p, d1, d2: [3]f64, err: Basis_Error) {
	if c == nil || c.degree < 0 || c.degree > MAX_DEGREE {
		return {}, {}, {}, .Invalid_Degree
	}
	if len(c.ctrl) <= c.degree || len(c.knots) != len(c.ctrl) + c.degree + 1 {
		return {}, {}, {}, .Invalid_Knots
	}
	// basis_derivs fully writes [0..=2][0..=degree] (including zeroing the rows above `degree`),
	// so the 408-byte stack zero-fill is redundant.
	ders: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	spn: int
	spn, err = basis_derivs(c.knots, c.degree, u, 2, &ders)
	if err != .None {
		return {}, {}, {}, err
	}
	a: [3][3]f64
	wsum: [3]f64
	rational := len(c.weights) == len(c.ctrl)
	for k := 0; k <= 2; k += 1 {
		for j := 0; j <= c.degree; j += 1 {
			idx := spn - c.degree + j
			w := c.weights[idx] if rational else 1.0
			bw := ders[k][j] * w
			a[k][0] += bw * c.ctrl[idx][0]
			a[k][1] += bw * c.ctrl[idx][1]
			a[k][2] += bw * c.ctrl[idx][2]
			wsum[k] += bw
		}
	}
	if math.abs(wsum[0]) < 1e-24 {
		return {}, {}, {}, .Degenerate_Span
	}
	inv := 1.0 / wsum[0]
	p = {a[0][0] * inv, a[0][1] * inv, a[0][2] * inv}
	d1 = {
		(a[1][0] - wsum[1] * p[0]) * inv,
		(a[1][1] - wsum[1] * p[1]) * inv,
		(a[1][2] - wsum[1] * p[2]) * inv,
	}
	d2 = {
		(a[2][0] - 2.0 * wsum[1] * d1[0] - wsum[2] * p[0]) * inv,
		(a[2][1] - 2.0 * wsum[1] * d1[1] - wsum[2] * p[1]) * inv,
		(a[2][2] - 2.0 * wsum[1] * d1[2] - wsum[2] * p[2]) * inv,
	}
	return p, d1, d2, .None
}

// Evaluates the surface at (u, v): position, both first partials, and the unit normal.
// Does the one-time topology/knot sanity checks, then delegates to the hot kernel so callers that
// already validated the patch (e.g. a tessellator looping over samples) can skip them entirely.
surface_eval_sample :: proc(s: ^Surface, u, v: f64) -> (Surface_Sample, Basis_Error) {
	if s == nil || s.deg_u < 0 || s.deg_u > MAX_DEGREE || s.deg_v < 0 || s.deg_v > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	if s.nu <= s.deg_u || s.nv <= s.deg_v || len(s.ctrl) != s.nu * s.nv ||
	   len(s.knots_u) != s.nu + s.deg_u + 1 || len(s.knots_v) != s.nv + s.deg_v + 1 {
		return {}, .Invalid_Knots
	}
	// Reject NaN/inf parameters and malformed knot vectors here instead of in the kernel.
	if !(abs(u) <= math.F64_MAX) || !(abs(v) <= math.F64_MAX) {
		return {}, .Invalid_Knots
	}
	if !knots_sane(s.knots_u) || !knots_sane(s.knots_v) {
		return {}, .Invalid_Knots
	}
	return surface_eval_sample_unchecked(s, u, v)
}

// Hot-path kernel of `surface_eval_sample`: the caller guarantees a non-nil, structurally valid
// `Surface` with sane knot vectors and finite (u, v). Skips the redundant nil/length/`knots_sane`
// checks and the full `basis_derivs` validation, since both partials are evaluated with the
// unchecked kernel.
surface_eval_sample_unchecked :: proc(s: ^Surface, u, v: f64) -> (Surface_Sample, Basis_Error) {
	du_tab: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	dv_tab: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	su, err_u := basis_derivs_unchecked(s.knots_u, s.deg_u, u, 1, &du_tab)
	if err_u != .None { return {}, err_u }
	sv, err_v := basis_derivs_unchecked(s.knots_v, s.deg_v, v, 1, &dv_tab)
	if err_v != .None { return {}, err_v }

	a00, a10, a01: [3]f64
	w00, w10, w01: f64

	// The rational and polynomial accumulations are separate loops: a polynomial patch never touches
	// `s.weights`, never re-tests `rational`, and never scales each contribution by the constant 1.0
	// (which is exact, so the sums are bit-identical to the shared loop).
	if len(s.weights) == len(s.ctrl) {
		for i := 0; i <= s.deg_u; i += 1 {
			iu := su - s.deg_u + i
			nu0 := du_tab[0][i]
			nu1 := du_tab[1][i]
			row := iu * s.nv
			for j := 0; j <= s.deg_v; j += 1 {
				iv := sv - s.deg_v + j
				idx := row + iv
				w := s.weights[idx]
				pt := s.ctrl[idx]
				c00 := nu0 * dv_tab[0][j] * w
				c10 := nu1 * dv_tab[0][j] * w
				c01 := nu0 * dv_tab[1][j] * w
				a00[0] += c00 * pt[0]; a00[1] += c00 * pt[1]; a00[2] += c00 * pt[2]; w00 += c00
				a10[0] += c10 * pt[0]; a10[1] += c10 * pt[1]; a10[2] += c10 * pt[2]; w10 += c10
				a01[0] += c01 * pt[0]; a01[1] += c01 * pt[1]; a01[2] += c01 * pt[2]; w01 += c01
			}
		}
	} else {
		for i := 0; i <= s.deg_u; i += 1 {
			iu := su - s.deg_u + i
			nu0 := du_tab[0][i]
			nu1 := du_tab[1][i]
			row := iu * s.nv
			for j := 0; j <= s.deg_v; j += 1 {
				iv := sv - s.deg_v + j
				pt := s.ctrl[row + iv]
				c00 := nu0 * dv_tab[0][j]
				c10 := nu1 * dv_tab[0][j]
				c01 := nu0 * dv_tab[1][j]
				a00[0] += c00 * pt[0]; a00[1] += c00 * pt[1]; a00[2] += c00 * pt[2]; w00 += c00
				a10[0] += c10 * pt[0]; a10[1] += c10 * pt[1]; a10[2] += c10 * pt[2]; w10 += c10
				a01[0] += c01 * pt[0]; a01[1] += c01 * pt[1]; a01[2] += c01 * pt[2]; w01 += c01
			}
		}
	}
	if math.abs(w00) < 1e-24 {
		return {}, .Degenerate_Span
	}
	inv := 1.0 / w00
	p := [3]f64{a00[0] * inv, a00[1] * inv, a00[2] * inv}
	du := [3]f64{
		(a10[0] - w10 * p[0]) * inv,
		(a10[1] - w10 * p[1]) * inv,
		(a10[2] - w10 * p[2]) * inv,
	}
	dv := [3]f64{
		(a01[0] - w01 * p[0]) * inv,
		(a01[1] - w01 * p[1]) * inv,
		(a01[2] - w01 * p[2]) * inv,
	}
	cr := [3]f64{
		du[1] * dv[2] - du[2] * dv[1],
		du[2] * dv[0] - du[0] * dv[2],
		du[0] * dv[1] - du[1] * dv[0],
	}
	// Only pay for the square root when the cross product has real magnitude: `nlen2 > 1e-36` is the
	// old `nlen > 1e-18` test, and the inner compare keeps the exact same boundary behaviour. One
	// reciprocal replaces three divides.
	nlen2 := cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]
	res := Surface_Sample{pos = p, du = du, dv = dv}
	if nlen2 > 1e-36 {
		nlen := math.sqrt(nlen2)
		if nlen > 1e-18 {
			inv_n := 1.0 / nlen
			res.normal = {cr[0] * inv_n, cr[1] * inv_n, cr[2] * inv_n}
			res.has_norm = true
		}
	}
	return res, .None
}

// Gauss-Newton surface inversion (closest point projection onto NURBS patch).
surface_invert :: proc(
	s: ^Surface,
	target: [3]f64,
	u0, v0: f64,
	tol := 1e-9,
	max_iters := 24,
) -> (u, v: f64, dist: f64, ok: bool) {
	umin := s.knots_u[s.deg_u]
	umax := s.knots_u[len(s.knots_u) - 1 - s.deg_u]
	vmin := s.knots_v[s.deg_v]
	vmax := s.knots_v[len(s.knots_v) - 1 - s.deg_v]
	u = clamp(u0, umin, umax)
	v = clamp(v0, vmin, vmax)

	for _ in 0..<max_iters {
		samp, err := surface_eval_sample(s, u, v)
		if err != .None { return u, v, 0, false }
		r := [3]f64{samp.pos[0] - target[0], samp.pos[1] - target[1], samp.pos[2] - target[2]}
		dist = math.sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2])
		if dist < tol {
			return u, v, dist, true
		}
		j11 := samp.du[0] * samp.du[0] + samp.du[1] * samp.du[1] + samp.du[2] * samp.du[2]
		j12 := samp.du[0] * samp.dv[0] + samp.du[1] * samp.dv[1] + samp.du[2] * samp.dv[2]
		j22 := samp.dv[0] * samp.dv[0] + samp.dv[1] * samp.dv[1] + samp.dv[2] * samp.dv[2]
		g1 := -(samp.du[0] * r[0] + samp.du[1] * r[1] + samp.du[2] * r[2])
		g2 := -(samp.dv[0] * r[0] + samp.dv[1] * r[1] + samp.dv[2] * r[2])
		det := j11 * j22 - j12 * j12
		if math.abs(det) < 1e-24 {
			return u, v, dist, dist < tol * 100
		}
		du := (g1 * j22 - g2 * j12) / det
		dv := (j11 * g2 - j12 * g1) / det
		u = clamp(u + du, umin, umax)
		v = clamp(v + dv, vmin, vmax)
		if math.abs(du) < 1e-12 && math.abs(dv) < 1e-12 {
			return u, v, dist, true
		}
	}
	return u, v, dist, dist < tol * 100
}
