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

// Hot-path kernel of `curve_eval_derivs`: the caller guarantees `offset_curve_domain` passed
// for `c` and that `u` is finite. `max_d` (0, 1 or 2) selects how many derivative orders are
// accumulated, so the arc-length quadrature — which only needs the speed — never pays for the
// second-derivative blade. Skips the per-node `knots_sane`/length/weight walks that the checked
// wrapper repeats on every sample.
@(private = "file")
offset_curve_derivs_unchecked :: proc(c: ^Curve, u: f64, max_d: int) -> (p, d1, d2: [3]f64, err: Basis_Error) {
	top := clamp(max_d, 0, min(2, MAX_DERIV))
	// `basis_derivs_unchecked` writes every entry of [0..=top][0..=degree], so the
	// 408-byte stack zero-fill of the checked wrapper is redundant.
	ders: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	spn, basis_err := basis_derivs_unchecked(c.knots, c.degree, u, top, &ders)
	if basis_err != .None {
		return {}, {}, {}, basis_err
	}
	// basis_derivs_unchecked only writes rows 0..=min(top, degree); zero any higher rows
	// (e.g. degree == 0 curves) so callers never read uninitialized stack memory.
	for k := min(top, c.degree) + 1; k <= top; k += 1 {
		for j in 0..=c.degree {
			ders[k][j] = 0
		}
	}
	a: [3][3]f64
	wsum: [3]f64
	rational := len(c.weights) == len(c.ctrl)
	for k in 0..=top {
		for j in 0..=c.degree {
			idx := spn - c.degree + j
			w := c.weights[idx] if rational else 1.0
			bw := ders[k][j] * w
			a[k][0] += bw * c.ctrl[idx][0]
			a[k][1] += bw * c.ctrl[idx][1]
			a[k][2] += bw * c.ctrl[idx][2]
			wsum[k] += bw
		}
	}
	if !(math.abs(wsum[0]) > 1e-24) {
		return {}, {}, {}, .Degenerate_Span
	}
	inv := 1.0 / wsum[0]
	p = {a[0][0] * inv, a[0][1] * inv, a[0][2] * inv}
	if top >= 1 {
		d1 = {
			(a[1][0] - wsum[1] * p[0]) * inv,
			(a[1][1] - wsum[1] * p[1]) * inv,
			(a[1][2] - wsum[1] * p[2]) * inv,
		}
	}
	if top >= 2 {
		d2 = {
			(a[2][0] - 2.0 * wsum[1] * d1[0] - wsum[2] * p[0]) * inv,
			(a[2][1] - 2.0 * wsum[1] * d1[1] - wsum[2] * p[1]) * inv,
			(a[2][2] - 2.0 * wsum[1] * d1[2] - wsum[2] * p[2]) * inv,
		}
	}
	return p, d1, d2, .None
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
				// Only the speed is needed, and the curve is already validated, so the
				// checked wrapper's per-node `knots_sane` walk stays off the hot path.
				_, d1, _, eval_err := offset_curve_derivs_unchecked(c, a + half * (1 + node), 1)
				if eval_err != .None {
					return 0, eval_err
				}
				sum += weights[j] * la.length(d1)
			}
			length += half * sum
			// Long arcs or near-cusp speeds can overflow the accumulated length.
			if !offset_is_finite(length) {
				return 0, .Degenerate_Span
			}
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
		// Validated once by `offset_curve_domain`, so the Newton speed query uses the
		// unchecked kernel instead of re-walking the knot vector.
		_, d1, _, eval_err := offset_curve_derivs_unchecked(c, u, 1)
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
		p, d1, d2, eval_err := offset_curve_derivs_unchecked(c, u, 2)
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
		// Reject offsets that reach or pass the local center of curvature: there
		// `1 - distance * kappa` flips sign and the path silently becomes an
		// inverted, self-intersecting curve (an R=10 circle offset by -12 would be
		// emitted as a plausible-looking R=2 circle). `signed_kappa` is the signed
		// curvature along the offset direction `unit`.
		speed_sq := la.dot(d1, d1)
		if !(speed_sq > 0) || !offset_is_finite(speed_sq) {
			delete(pts, allocator)
			return nil, .Degenerate_Span
		}
		signed_kappa := la.dot(d2, unit) / speed_sq
		if !offset_is_finite(signed_kappa) || 1.0 - distance * signed_kappa <= 1e-9 {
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
	return surface_eval_second_derivs_unchecked(s, u, v)
}

// Hot-path kernel of `surface_eval_second_derivs`: the caller guarantees a non-nil, structurally
// valid `Surface` with sane knot vectors, positive weights and finite (u, v). Skips the O(nu * nv)
// topology/knot/weight/control-point walks and both `basis_derivs` span validations, which is what
// dominated the sample cost when this ran once per quadrature or tessellation node.
surface_eval_second_derivs_unchecked :: proc(
	s: ^Surface,
	u, v: f64,
) -> (p, du, dv, duu, duv, dvv: [3]f64, err: Basis_Error) {
	// `basis_derivs_unchecked` writes every entry of [0..=2][0..=degree], so the
	// 2 x 408-byte stack zero-fill of the checked wrapper is not needed here.
	bu: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	bv: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	su, eu := basis_derivs_unchecked(s.knots_u, s.deg_u, u, 2, &bu)
	if eu != .None {
		return {}, {}, {}, {}, {}, {}, eu
	}
	sv, ev := basis_derivs_unchecked(s.knots_v, s.deg_v, v, 2, &bv)
	if ev != .None {
		return {}, {}, {}, {}, {}, {}, ev
	}
	// Zero derivative rows beyond degree (deg_u == 0 or deg_v == 0) so higher derivatives are exact 0.
	for k := min(2, s.deg_u) + 1; k <= 2; k += 1 {
		for j in 0..=s.deg_u {
			bu[k][j] = 0
		}
	}
	for k := min(2, s.deg_v) + 1; k <= 2; k += 1 {
		for j in 0..=s.deg_v {
			bv[k][j] = 0
		}
	}
	a: [6][3]f64
	w: [6]f64
	// Hoisted out of the inner control-point loop: a polynomial patch never re-tests
	// this and never scales every contribution by the exact constant 1.0.
	rational := len(s.weights) > 0
	for i in 0..=s.deg_u {
		row := (su - s.deg_u + i) * s.nv
		bu0 := bu[0][i]
		bu1 := bu[1][i]
		bu2 := bu[2][i]
		for j in 0..=s.deg_v {
			idx := row + sv - s.deg_v + j
			weight := s.weights[idx] if rational else 1.0
			cp := s.ctrl[idx]
			// Six unrolled scalar terms replace the `[6]f64` temporary plus its inner
			// loop; the grouping keeps every product bit-identical to the old form.
			t0 := weight * (bu0 * bv[0][j])
			t1 := weight * (bu1 * bv[0][j])
			t2 := weight * (bu0 * bv[1][j])
			t3 := weight * (bu2 * bv[0][j])
			t4 := weight * (bu1 * bv[1][j])
			t5 := weight * (bu0 * bv[2][j])
			a[0] += cp * t0
			a[1] += cp * t1
			a[2] += cp * t2
			a[3] += cp * t3
			a[4] += cp * t4
			a[5] += cp * t5
			w[0] += t0
			w[1] += t1
			w[2] += t2
			w[3] += t3
			w[4] += t4
			w[5] += t5
		}
	}
	// NaN must not slip through: `!(x > eps)` also rejects NaN denominators.
	if !(math.abs(w[0]) > 1e-24) {
		return {}, {}, {}, {}, {}, {}, .Degenerate_Span
	}
	// One reciprocal drives all six quotients instead of six separate divisions.
	inv := 1.0 / w[0]
	p = a[0] * inv
	du = (a[1] - p * w[1]) * inv
	dv = (a[2] - p * w[2]) * inv
	duu = (a[3] - du * (2 * w[1]) - p * w[3]) * inv
	duv = (a[4] - dv * w[1] - du * w[2] - p * w[4]) * inv
	dvv = (a[5] - dv * (2 * w[2]) - p * w[5]) * inv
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
