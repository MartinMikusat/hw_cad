// Ported from NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d)
// Source: source/SMLib/src/NL_BasisBasic.cpp (N_BasisFindSpan, N_BasisEval, N_BasisDerivs)
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"

// Role: B-spline knot-span search, non-vanishing basis evaluation, and derivatives up to order MAX_DERIV.
// Wiring: Core stack-allocated (zero-heap) basis math used by eval.odin and future SSI/tessellation kernels.

MAX_DEGREE :: 16
MAX_DERIV  :: 2

// Relative knot tolerance: two knot values are "the same" when they agree to within
// KNOT_REL_TOL of their own magnitude (with a tiny absolute floor so 0 ~ 0 still holds).
// An absolute 1e-12 tolerance is wrong at both ends of the scale: at nm/µm scale every
// distinct knot looks coincident (falsely turning unclamped vectors into Kronecker deltas),
// and at large coordinates genuinely distinct knots can collapse.
KNOT_REL_TOL :: 1e-12
KNOT_ABS_FLOOR :: 1e-30

knot_eq :: proc(a, b: f64) -> bool {
	return abs(a - b) <= KNOT_REL_TOL * max(abs(a), abs(b), KNOT_ABS_FLOOR)
}

// Returns true when every knot value is finite and the vector is non-decreasing.
// Knot vectors are tiny (len == m + 1, typically <= 20 for splines), so this stays cheap;
// it runs once per query so NaN/inf or out-of-order knots fail loudly instead of corrupting spans.
@(private="package")
knots_sane :: proc(knots: []f64) -> bool {
	prev := knots[0]
	if !(abs(prev) <= math.F64_MAX) {
		return false
	}
	for k := 1; k < len(knots); k += 1 {
		cur := knots[k]
		if !(abs(cur) <= math.F64_MAX) || cur < prev {
			return false
		}
		prev = cur
	}
	return true
}

Basis_Error :: enum u8 {
	None,
	Invalid_Degree,
	Invalid_Knots,
	Degenerate_Span,
}

// Port of SMLib N_BasisFindSpan with degenerate end-span guard (upstream [B405]).
// Finds span index `spn` in [p, m - p - 1] such that knots[spn] <= u < knots[spn+1]
// (or knots[spn] < u <= knots[spn+1] when left_side == true).
find_span :: proc(knots: []f64, degree: int, u: f64, left_side := false) -> (spn: int, err: Basis_Error) {
	p := degree
	if p < 0 || p > MAX_DEGREE {
		return 0, .Invalid_Degree
	}
	m := len(knots) - 1
	if m < 2 * p + 1 {
		return 0, .Invalid_Knots
	}
	// Reject NaN/inf parameters before any comparison: clamp(NaN, ...) would silently
	// yield `knots[p]` and produce a plausible-but-wrong span.
	if !(abs(u) <= math.F64_MAX) {
		return 0, .Invalid_Knots
	}
	if !knots_sane(knots) {
		return 0, .Invalid_Knots
	}
	return find_span_unchecked(knots, p, u, left_side), .None
}

// Hot-path kernel of `find_span`: the caller has already validated 0 <= degree <= MAX_DEGREE,
// a finite `u`, and a sane (finite, non-decreasing) knot vector with len >= 2*degree + 2.
// Keeping the `knots_sane` scan out of here removes a redundant O(len(knots)) sweep from every
// basis evaluation that already validated its knots (or just did it above).
find_span_unchecked :: proc(knots: []f64, degree: int, u: f64, left_side := false) -> int {
	p := degree
	m := len(knots) - 1

	if u >= knots[m - p] {
		i_tmp := m - p - 1
		for i_tmp > p && knot_eq(knots[i_tmp + 1], knots[i_tmp]) {
			i_tmp -= 1
		}
		return i_tmp
	}
	if u <= knots[p] {
		i_tmp := p
		for i_tmp < m - p - 1 && knot_eq(knots[i_tmp + 1], knots[i_tmp]) {
			i_tmp += 1
		}
		return i_tmp
	}

	low := p
	high := m - p
	mid := (low + high) / 2
	last_mid := mid
	if left_side {
		for u <= knots[mid] || u > knots[mid + 1] {
			if u <= knots[mid] {
				high = mid
			} else {
				low = mid
			}
			mid = (low + high) / 2
			if mid == last_mid {
				break
			}
			last_mid = mid
		}
	} else {
		for u < knots[mid] || u >= knots[mid + 1] {
			if u < knots[mid] {
				high = mid
			} else {
				low = mid
			}
			mid = (low + high) / 2
			if mid == last_mid {
				break
			}
			last_mid = mid
		}
	}
	return mid
}

// Port of SMLib N_BasisEval (Piegl & Tiller A2.2) with zero heap allocation.
// Writes p+1 non-vanishing basis values into out_n[0..=p].
basis_eval :: proc(knots: []f64, degree: int, u: f64, out_n: []f64) -> (int, Basis_Error) {
	p := degree
	if p < 0 || p > MAX_DEGREE || len(out_n) <= p {
		return 0, .Invalid_Degree
	}
	m := len(knots) - 1
	if m < 2 * p + 1 {
		return 0, .Invalid_Knots
	}
	if !(abs(u) <= math.F64_MAX) {
		return 0, .Invalid_Knots
	}
	if !knots_sane(knots) {
		return 0, .Invalid_Knots
	}
	// Clamp consistently with basis_derivs so out-of-domain parameters give the same
	// values/derivatives instead of one path clamping and the other not.
	u_clamped := clamp(u, knots[p], knots[m - p])
	spn: int

	ZERO_TOL :: 1e-24
	// Only take the endpoint Kronecker shortcut when the knot vector is actually clamped
	// (multiplicity p+1 at that boundary). Unclamped vectors must run the full recurrence.
	if u_clamped <= knots[p] {
		clamped_lo := true
		for k := 0; k < p; k += 1 {
			if !knot_eq(knots[k + 1], knots[k]) {
				clamped_lo = false
				break
			}
		}
		if clamped_lo {
			spn = p
			for spn < m - p - 1 && knot_eq(knots[spn + 1], knots[spn]) {
				spn += 1
			}
			out_n[0] = 1.0
			for k := 1; k <= p; k += 1 {
				out_n[k] = 0.0
			}
			return spn, .None
		}
	}
	if u_clamped >= knots[m - p] {
		clamped_hi := true
		for k := m - p; k < m; k += 1 {
			if !knot_eq(knots[k + 1], knots[k]) {
				clamped_hi = false
				break
			}
		}
		if clamped_hi {
			spn = m - p - 1
			for spn > p && knot_eq(knots[spn + 1], knots[spn]) {
				spn -= 1
			}
			for k := 0; k < p; k += 1 {
				out_n[k] = 0.0
			}
			out_n[p] = 1.0
			return spn, .None
		}
	}

	// The knots were validated at the top of this procedure, so use the unchecked span search:
	// the previous `find_span` call rescanned the whole knot vector a second time per evaluation.
	spn = find_span_unchecked(knots, p, u, false)

	// The recurrence writes every left[k]/right[k] it reads before reading it, so leave the
	// arrays uninitialized instead of zero-filling ~300 bytes of stack on every call.
	left: [MAX_DEGREE + 2]f64 = ---
	right: [MAX_DEGREE + 2]f64 = ---
	out_n[0] = 1.0
	for k := 1; k <= p; k += 1 {
		left[k] = u_clamped - knots[spn + 1 - k]
		right[k] = knots[spn + k] - u_clamped
		saved := 0.0
		for l := 0; l < k; l += 1 {
			delta := right[l + 1] + left[k - l]
			if delta < ZERO_TOL {
				return spn, .Degenerate_Span
			}
			// One reciprocal, two multiplies: hoisted out of the ratio expressions below.
			inv := 1.0 / delta
			tmp := out_n[l]
			out_n[l] = saved + tmp * (right[l + 1] * inv)
			saved = tmp * (left[k - l] * inv)
		}
		out_n[k] = saved
	}
	return spn, .None
}

// Port of SMLib N_BasisDerivs (Piegl & Tiller A2.3) computing basis values and derivatives 0..=max_d.
// Writes results into out_ders[k][j] (0 <= k <= max_d, 0 <= j <= p). Zero heap allocation.
// Validates the inputs once and then delegates to the kernel; the deterministic full zero-fill
// of `out_ders` is only paid on error paths (no caller reads the untouched tail on success).
basis_derivs :: proc(
	knots: []f64,
	degree: int,
	u: f64,
	max_d: int,
	out_ders: ^[MAX_DERIV + 1][MAX_DEGREE + 1]f64,
) -> (int, Basis_Error) {
	p := degree
	if out_ders == nil {
		return 0, .Invalid_Degree
	}
	if p < 0 || p > MAX_DEGREE {
		out_ders^ = {}
		return 0, .Invalid_Degree
	}
	m := len(knots) - 1
	if m < 2 * p + 1 || !(abs(u) <= math.F64_MAX) || !knots_sane(knots) {
		out_ders^ = {}
		return 0, .Invalid_Knots
	}
	spn, err := basis_derivs_unchecked(knots, p, u, max_d, out_ders)
	if err != .None {
		// Deterministic output: tail rows/columns stay zeroed even on early error returns.
		out_ders^ = {}
		return 0, err
	}
	return spn, .None
}

// Hot-path kernel of `basis_derivs`: the caller guarantees 0 <= degree <= MAX_DEGREE, a finite `u`,
// a sane knot vector with len >= 2*degree + 2, and a non-nil `out_ders`.
// Every entry of out_ders[0..=dmax][0..=p] is written outright, so the 408-byte `out_ders^ = {}`
// memset (27% of all samples in the conformal-trim tessellator) is no longer on the hot path.
basis_derivs_unchecked :: proc(
	knots: []f64,
	degree: int,
	u: f64,
	max_d: int,
	out_ders: ^[MAX_DERIV + 1][MAX_DEGREE + 1]f64,
) -> (int, Basis_Error) {
	p := degree
	dmax := clamp(max_d, 0, min(MAX_DERIV, p))
	spn := find_span_unchecked(knots, p, u, false)
	u_clamped := clamp(u, knots[p], knots[len(knots) - 1 - p])

	// Every ndu[j][r], ndu[r][j], left[1..=p] and right[1..=p] entry read below is written by the
	// j := 1..=p recurrence first, and `a[s1][j]` only reads indices written by the previous k step.
	// Leaving them uninitialized avoids zero-filling ~2.3 KB of stack on every call.
	ndu: [MAX_DEGREE + 1][MAX_DEGREE + 1]f64 = ---
	left: [MAX_DEGREE + 2]f64 = ---
	right: [MAX_DEGREE + 2]f64 = ---
	ZERO_TOL :: 1e-24

	ndu[0][0] = 1.0
	for j := 1; j <= p; j += 1 {
		left[j] = u_clamped - knots[spn + 1 - j]
		right[j] = knots[spn + j] - u_clamped
		saved := 0.0
		for r := 0; r < j; r += 1 {
			denom := right[r + 1] + left[j - r]
			if denom < ZERO_TOL {
				return spn, .Degenerate_Span
			}
			ndu[j][r] = denom
			tmp := ndu[r][j - 1] / denom
			ndu[r][j] = saved + right[r + 1] * tmp
			saved = left[j - r] * tmp
		}
		ndu[j][j] = saved
	}

	for j := 0; j <= p; j += 1 {
		out_ders[0][j] = ndu[j][p]
	}

	a: [2][MAX_DEGREE + 1]f64 = ---
	for r := 0; r <= p; r += 1 {
		s1 := 0
		s2 := 1
		a[0][0] = 1.0
		for k := 1; k <= dmax; k += 1 {
			d := 0.0
			rk := r - k
			pk := p - k
			if r >= k {
				a[s2][0] = a[s1][0] / ndu[pk + 1][rk]
				d = a[s2][0] * ndu[rk][pk]
			}
			j1 := 1 if rk >= -1 else -rk
			j2 := k - 1 if r - 1 <= pk else p - r
			for j := j1; j <= j2; j += 1 {
				a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][rk + j]
				d += a[s2][j] * ndu[rk + j][pk]
			}
			if r <= pk {
				a[s2][k] = -a[s1][k - 1] / ndu[pk + 1][r]
				d += a[s2][k] * ndu[r][pk]
			}
			out_ders[k][r] = d
			s1, s2 = s2, s1
		}
	}

	// Multiply through by correct factorial factors.
	fac := f64(p)
	for k := 1; k <= dmax; k += 1 {
		for j := 0; j <= p; j += 1 {
			out_ders[k][j] *= fac
		}
		fac *= f64(p - k)
	}
	// Zero any higher requested rows when max_d > p.
	for k := dmax + 1; k <= min(max_d, MAX_DERIV); k += 1 {
		for j := 0; j <= p; j += 1 {
			out_ders[k][j] = 0.0
		}
	}
	return spn, .None
}
