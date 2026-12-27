// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, f5aa90d)
// Source: source/SMLib/src/NL_CrvOffset.cpp and source/SMLib/src/NL_SrfOffset.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import la "core:math/linalg"

// Role: Differential geometry, arc length and signed offsets.
// Wiring: Uses eval.odin and basis.odin. Only the planar sample slice allocates.

// Runaway guards. Sample and panel counts feed `make` and quadrature loops, so a
// hostile or buggy caller must not be able to pick an unbounded work load.
@(private = "file")
OFFSET_MAX_SAMPLES :: 1 << 20

@(private = "file")
OFFSET_MAX_PANELS :: 1 << 14

@(private = "file")
offset_is_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
offset_point_valid :: proc(p: [3]f64) -> bool {
	return offset_is_finite(p[0]) && offset_is_finite(p[1]) && offset_is_finite(p[2])
}

// Knots must be finite and non-decreasing; a NaN knot would silently stall the
// span walk in `curve_arc_length`.
@(private = "file")
offset_knots_valid :: proc(knots: []f64) -> bool {
	for k, i in knots {
		if !offset_is_finite(k) {
			return false
		}
		if i > 0 && k < knots[i - 1] {
			return false
		}
	}
	return true
}

@(private = "file")
offset_ctrl_valid :: proc(ctrl: [][3]f64) -> bool {
	for p in ctrl {
		if !offset_point_valid(p) {
			return false
		}
	}
	return true
}

// Rational weights must be finite and strictly positive: w <= 0 either flips the
// denominator sign or makes A4.4 homogeneous division singular.
@(private = "file")
offset_weights_valid :: proc(weights: []f64) -> bool {
	for w in weights {
		if !offset_is_finite(w) || !(w > 0) {
			return false
		}
	}
	return true
}

Surface_Curvature :: struct {
	E, F, G:   f64, // First fundamental form
	L, M, N:   f64, // Second fundamental form with normal du x dv
	gaussian:  f64,
	mean:      f64,
	k1, k2:    f64, // Descending signed principal curvatures
	has_value: bool,
}

@(private = "file")
offset_curve_domain :: proc(c: ^Curve) -> (lo, hi: f64, err: Basis_Error) {
	if c == nil || c.degree < 0 || c.degree > MAX_DEGREE {
		return 0, 0, .Invalid_Degree
	}
	n := len(c.ctrl)
	if n <= c.degree || len(c.knots) != n + c.degree + 1 ||
	   (len(c.weights) != 0 && len(c.weights) != n) {
		return 0, 0, .Invalid_Knots
	}
	if !offset_knots_valid(c.knots) || !offset_weights_valid(c.weights) {
		return 0, 0, .Invalid_Knots
	}
	if !offset_ctrl_valid(c.ctrl) {
		return 0, 0, .Degenerate_Span
	}
	lo, hi = c.knots[c.degree], c.knots[n]
	if !(lo < hi) {
		return 0, 0, .Degenerate_Span
	}
	return lo, hi, .None
}

// Split uniform Gauss-Legendre panels at knots so no rule straddles a speed jump.
// Assumes the curve was already validated by `offset_curve_domain` (used by the
// Newton loop in `curve_param_at_length`, which would otherwise re-walk the whole
// knot/ctrl array on every iteration).
@(private = "file")
offset_arc_length_span :: proc(c: ^Curve, u0, u1: f64, panels: int) -> (length: f64, err: Basis_Error) {
	if u0 == u1 {
		return 0, .None
	}
	nodes := [4]f64{-0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526}
	weights := [4]f64{0.3478548451374539, 0.6521451548625461, 0.6521451548625461, 0.3478548451374539}
	a := u0
	k := c.degree + 1
	for i in 0..<panels {
		end := u1 if i == panels - 1 else u0 + (u1 - u0) * (f64(i + 1) / f64(panels))
		for a < end {
			for k < len(c.ctrl) && c.knots[k] <= a {
				k += 1
			}
			b := min(end, c.knots[k])
			// A NaN/duplicate knot would leave `b <= a` and spin forever here.
			if !(b > a) || !offset_is_finite(b) {
				break
			}
			half := (b - a) * 0.5
			sum := 0.0
			for node, j in nodes {
				_, d1, _, eval_err := curve_eval_derivs(c, a + half * (1 + node))
				if eval_err != .None {
					return 0, eval_err
				}
				sum += weights[j] * la.length(d1)
			}
			length += half * sum
			a = b
		}
	}
	return length, .None
}

curve_arc_length :: proc(c: ^Curve, u0, u1: f64, panels := 32) -> (length: f64, err: Basis_Error) {
	lo, hi, domain_err := offset_curve_domain(c)
	if domain_err != .None {
		return 0, domain_err
	}
	if panels < 1 || !(lo <= u0 && u0 <= u1 && u1 <= hi) {
		return 0, .Invalid_Knots
	}
	// Clamp instead of allocating/integrating an unbounded panel count.
	return offset_arc_length_span(c, u0, u1, min(panels, OFFSET_MAX_PANELS))
}

// Clamp lengths outside the curve to the nearest endpoint.
curve_param_at_length :: proc(c: ^Curve, target_len: f64, tol := 1e-8) -> (u: f64, err: Basis_Error) {
	start, finish, domain_err := offset_curve_domain(c)
	if domain_err != .None {
		return 0, domain_err
	}
	// NaN has no sensible clamp; ±Inf is documented to snap to the endpoints.
	if !(tol > 0) || !offset_is_finite(tol) || math.is_nan(target_len) {
		return 0, .Invalid_Knots
	}
	if target_len <= 0 {
		return start, .None
	}
	total, total_err := offset_arc_length_span(c, start, finish, 32)
	if total_err != .None {
		return 0, total_err
	}
	if target_len >= total {
		return finish, .None
	}
	if !(total > 0) || !offset_is_finite(total) {
		return start, .Degenerate_Span
	}
	// Absolute tolerances below the integration noise floor never converge.
	eff_tol := max(tol, total * 1e-12)
	span_len := finish - start
	lo, hi := start, finish
	u = lo + (hi - lo) * (target_len / total)
	travel, travel_err := offset_arc_length_span(c, start, u, 32)
	if travel_err != .None {
		return 0, travel_err
	}
	for _ in 0..<64 {
		residual := travel - target_len
		if math.abs(residual) <= eff_tol {
			return u, .None
		}
		if residual > 0 {
			hi = u
		} else {
			lo = u
		}
		_, d1, _, eval_err := curve_eval_derivs(c, u)
		if eval_err != .None {
			return 0, eval_err
		}
		speed := la.length(d1)
		prev := u
		next := lo + (hi - lo) * 0.5
		if speed > 0 && offset_is_finite(speed) {
			candidate := u - residual / speed
			if lo < candidate && candidate < hi {
				next = candidate
			}
		}
		// Re-integrate only the (short) step, not [start, next]: a full 32-panel
		// rule per Newton iteration dominated this loop.
		step := math.abs(next - prev)
		step_panels := 1
		if span_len > 0 {
			step_panels = max(1, int(math.ceil(32.0 * step / span_len)))
		}
		delta, delta_err := offset_arc_length_span(c, min(prev, next), max(prev, next), min(step_panels, OFFSET_MAX_PANELS))
		if delta_err != .None {
			return 0, delta_err
		}
		if next >= prev {
			travel += delta
		} else {
			travel -= delta
		}
		u = next
	}
	return u, .Degenerate_Span
}

curve_curvature :: proc(c: ^Curve, u: f64) -> (kappa: f64, k_vec: [3]f64, err: Basis_Error) {
	if !offset_is_finite(u) {
		return 0, {}, .Degenerate_Span
	}
	_, d1, d2, eval_err := curve_eval_derivs(c, u)
	if eval_err != .None {
		return 0, {}, eval_err
	}
	speed_sq := la.dot(d1, d1)
	if !(speed_sq > 0) || !offset_is_finite(speed_sq) {
		return 0, {}, .Degenerate_Span
	}
	k_vec = (d2 - d1 * (la.dot(d1, d2) / speed_sq)) / speed_sq
	kappa = la.length(la.cross(d1, d2)) / (speed_sq * math.sqrt(speed_sq))
	// A near-cusp speed can overflow the closed-form curvature; report it instead
	// of handing NaN to the offset builder.
	if !offset_is_finite(kappa) || !offset_point_valid(k_vec) {
		return 0, {}, .Degenerate_Span
	}
	return kappa, k_vec, .None
}

// Includes both endpoints. The caller owns the returned slice.
curve_offset_planar :: proc(
	c: ^Curve,
	plane_normal: [3]f64,
	distance: f64,
	samples := 64,
	allocator := context.allocator,
) -> (pts: [][3]f64, err: Basis_Error) {
	lo, hi, domain_err := offset_curve_domain(c)
	if domain_err != .None {
		return nil, domain_err
	}
	if samples < 2 || samples > OFFSET_MAX_SAMPLES ||
	   !(la.dot(plane_normal, plane_normal) > 0) || !offset_is_finite(distance) ||
	   !offset_point_valid(plane_normal) {
		return nil, .Degenerate_Span
	}
	pts = make([][3]f64, samples, allocator)
	prev_side := [3]f64{}
	have_prev := false
	for i in 0..<samples {
		u := hi if i == samples - 1 else lo + (hi - lo) * (f64(i) / f64(samples - 1))
		p, d1, _, eval_err := curve_eval_derivs(c, u)
		if eval_err != .None {
			delete(pts, allocator)
			return nil, eval_err
		}
		side := la.cross(plane_normal, d1)
		size := la.length(side)
		// |n x T| == 0 means the tangent is parallel to the plane normal: no
		// in-plane offset direction exists (degenerate/cusp sample).
		if !(size > 0) || !offset_is_finite(size) || !offset_point_valid(p) {
			delete(pts, allocator)
			return nil, .Degenerate_Span
		}
		unit := side / size
		// A tangent reversal (cusp) flips the offset to the other side, which would
		// silently emit a self-intersecting path. Reject instead of emitting it.
		if have_prev && la.dot(prev_side, unit) < 0 {
			delete(pts, allocator)
			return nil, .Degenerate_Span
		}
		prev_side = unit
		have_prev = true
		pts[i] = p + unit * distance
		if !offset_point_valid(pts[i]) {
			delete(pts, allocator)
			return nil, .Degenerate_Span
		}
	}
	return pts, .None
}

// Accumulate homogeneous partials in order 00, 10, 01, 20, 11, 02.
// Differentiate A = w S in increasing total order (Piegl & Tiller A4.4).
surface_eval_second_derivs :: proc(
	s: ^Surface,
	u, v: f64,
) -> (p, du, dv, duu, duv, dvv: [3]f64, err: Basis_Error) {
	if s == nil || s.deg_u < 0 || s.deg_u > MAX_DEGREE || s.deg_v < 0 || s.deg_v > MAX_DEGREE {
		return {}, {}, {}, {}, {}, {}, .Invalid_Degree
	}
	if !offset_is_finite(u) || !offset_is_finite(v) {
		return {}, {}, {}, {}, {}, {}, .Degenerate_Span
	}
	// `s.nu * s.nv` must not be allowed to wrap: bound each factor by the control
	// net it is checked against before forming the product.
	if s.nu <= s.deg_u || s.nv <= s.deg_v || s.nu > len(s.ctrl) || s.nv > len(s.ctrl) ||
	   len(s.ctrl) != s.nu * s.nv ||
	   len(s.knots_u) != s.nu + s.deg_u + 1 || len(s.knots_v) != s.nv + s.deg_v + 1 ||
	   (len(s.weights) != 0 && len(s.weights) != len(s.ctrl)) {
		return {}, {}, {}, {}, {}, {}, .Invalid_Knots
	}
	if !offset_knots_valid(s.knots_u) || !offset_knots_valid(s.knots_v) ||
	   !offset_weights_valid(s.weights) {
		return {}, {}, {}, {}, {}, {}, .Invalid_Knots
	}
	if !offset_ctrl_valid(s.ctrl) {
		return {}, {}, {}, {}, {}, {}, .Degenerate_Span
	}
	bu, bv: [MAX_DERIV + 1][MAX_DEGREE + 1]f64
	su, eu := basis_derivs(s.knots_u, s.deg_u, u, 2, &bu)
	if eu != .None {
		return {}, {}, {}, {}, {}, {}, eu
	}
	sv, ev := basis_derivs(s.knots_v, s.deg_v, v, 2, &bv)
	if ev != .None {
		return {}, {}, {}, {}, {}, {}, ev
	}
	a: [6][3]f64
	w: [6]f64
	for i in 0..=s.deg_u {
		row := (su - s.deg_u + i) * s.nv
		for j in 0..=s.deg_v {
			idx := row + sv - s.deg_v + j
			weight := s.weights[idx] if len(s.weights) > 0 else 1.0
			terms := [6]f64{
				bu[0][i] * bv[0][j], bu[1][i] * bv[0][j], bu[0][i] * bv[1][j],
				bu[2][i] * bv[0][j], bu[1][i] * bv[1][j], bu[0][i] * bv[2][j],
			}
			for term, k in terms {
				factor := weight * term
				a[k] += s.ctrl[idx] * factor
				w[k] += factor
			}
		}
	}
	// NaN must not slip through: `!(x > eps)` also rejects NaN denominators.
	if !(math.abs(w[0]) > 1e-24) {
		return {}, {}, {}, {}, {}, {}, .Degenerate_Span
	}
	p = a[0] / w[0]
	du = (a[1] - p * w[1]) / w[0]
	dv = (a[2] - p * w[2]) / w[0]
	duu = (a[3] - du * (2 * w[1]) - p * w[3]) / w[0]
	duv = (a[4] - dv * w[1] - du * w[2] - p * w[4]) / w[0]
	dvv = (a[5] - dv * (2 * w[2]) - p * w[5]) / w[0]
	return p, du, dv, duu, duv, dvv, .None
}

@(private = "file")
offset_forms :: proc(du, dv, duu, duv, dvv: [3]f64) -> (sc: Surface_Curvature, normal: [3]f64) {
	if !offset_point_valid(du) || !offset_point_valid(dv) || !offset_point_valid(duu) ||
	   !offset_point_valid(duv) || !offset_point_valid(dvv) {
		return sc, {}
	}
	sc.E = la.dot(du, du)
	sc.F = la.dot(du, dv)
	sc.G = la.dot(dv, dv)
	cross := la.cross(du, dv)
	size := la.length(cross)
	if !(size > 1e-18) || !offset_point_valid(cross) {
		return sc, {}
	}
	normal = cross / size
	det := sc.E * sc.G - sc.F * sc.F
	// det > 1e-24 alone does not imply E > 1e-24 (G can be huge); dividing L / E
	// below would then overflow into the principal curvatures.
	if !(det > 1e-24) || !(sc.E > 1e-24) {
		return sc, normal
	}
	sc.L = la.dot(normal, duu)
	sc.M = la.dot(normal, duv)
	sc.N = la.dot(normal, dvv)
	sc.gaussian = (sc.L * sc.N - sc.M * sc.M) / det
	sc.mean = (sc.E * sc.N - 2 * sc.F * sc.M + sc.G * sc.L) / (2 * det)

	// In an orthonormal tangent frame, avoid cancellation in H² - K at umbilics.
	diagonal := sc.L / sc.E - sc.mean
	off_diagonal := (sc.M - sc.F * (sc.L / sc.E)) / math.sqrt(det)
	spread := math.sqrt(diagonal * diagonal + off_diagonal * off_diagonal)
	sc.k1 = sc.mean + spread
	sc.k2 = sc.mean - spread
	// Near-parabolic/focal samples can overflow the closed forms; report the
	// sample as singular rather than leaking NaN into an offset position.
	if !offset_is_finite(sc.k1) || !offset_is_finite(sc.k2) ||
	   !offset_is_finite(sc.mean) || !offset_is_finite(sc.gaussian) {
		sc.gaussian = 0
		sc.mean = 0
		sc.k1 = 0
		sc.k2 = 0
		return sc, normal
	}
	sc.has_value = true
	return sc, normal
}

surface_curvatures :: proc(s: ^Surface, u, v: f64) -> (sc: Surface_Curvature, err: Basis_Error) {
	_, du, dv, duu, duv, dvv, eval_err := surface_eval_second_derivs(s, u, v)
	if eval_err != .None {
		return {}, eval_err
	}
	sc, _ = offset_forms(du, dv, duu, duv, dvv)
	return sc, .None
}

surface_offset_sample :: proc(
	s: ^Surface,
	u, v, distance: f64,
) -> (pos, normal: [3]f64, has_norm: bool, err: Basis_Error) {
	if !offset_is_finite(distance) {
		return {}, {}, false, .Degenerate_Span
	}
	p, du, dv, duu, duv, dvv, eval_err := surface_eval_second_derivs(s, u, v)
	if eval_err != .None {
		return {}, {}, false, eval_err
	}
	sc, n := offset_forms(du, dv, duu, duv, dvv)
	if !(la.dot(n, n) > 0) || !offset_point_valid(n) {
		return p, {}, false, .None
	}
	pos = p + n * distance
	if !offset_point_valid(pos) {
		return {}, {}, false, .Degenerate_Span
	}
	// The shifted tangent cross product scales by det(I - distance * W).
	// Keep the base normal when the shape operator or shifted frame is singular.
	if sc.has_value {
		a := 1 - distance * sc.k1
		b := 1 - distance * sc.k2
		if math.abs(a) > 1e-12 && math.abs(b) > 1e-12 && a * b < 0 {
			return pos, -n, true, .None
		}
	}
	return pos, n, true, .None
}
