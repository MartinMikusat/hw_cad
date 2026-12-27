// Ported from NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d)
// Source: source/SMLib/src/NL_BasisBasic.cpp (N_BasisFindSpan, N_BasisEval, N_BasisDerivs)
// SPDX-License-Identifier: Apache-2.0
package nurbs

// Role: B-spline knot-span search, non-vanishing basis evaluation, and derivatives up to order MAX_DERIV.
// Wiring: Core stack-allocated (zero-heap) basis math used by eval.odin and future SSI/tessellation kernels.

MAX_DEGREE :: 16
MAX_DERIV  :: 2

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

	KNOT_TOL :: 1e-12
	if u >= knots[m - p] {
		i_tmp := m - p - 1
		for i_tmp > p && knots[i_tmp + 1] < knots[i_tmp] + KNOT_TOL {
			i_tmp -= 1
		}
		return i_tmp, .None
	}
	if u <= knots[p] {
		i_tmp := p
		for i_tmp < m - p - 1 && knots[i_tmp + 1] < knots[i_tmp] + KNOT_TOL {
			i_tmp += 1
		}
		return i_tmp, .None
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
	return mid, .None
}

// Port of SMLib N_BasisEval (Piegl & Tiller A2.2) with zero heap allocation.
// Writes p+1 non-vanishing basis values into out_n[0..=p].
basis_eval :: proc(knots: []f64, degree: int, u: f64, out_n: []f64) -> (spn: int, err: Basis_Error) {
	p := degree
	if p < 0 || p > MAX_DEGREE || len(out_n) <= p {
		return 0, .Invalid_Degree
	}
	m := len(knots) - 1
	if m < 2 * p + 1 {
		return 0, .Invalid_Knots
	}

	ZERO_TOL :: 1e-24
	KNOT_TOL :: 1e-12
	// Only take the endpoint Kronecker shortcut when the knot vector is actually clamped
	// (multiplicity p+1 at that boundary). Unclamped vectors must run the full recurrence.
	if u <= knots[p] {
		clamped_lo := true
		for k := 0; k < p; k += 1 {
			if knots[k + 1] - knots[k] > KNOT_TOL {
				clamped_lo = false
				break
			}
		}
		if clamped_lo {
			spn = p
			for spn < m - p - 1 && knots[spn + 1] - knots[spn] < KNOT_TOL {
				spn += 1
			}
			out_n[0] = 1.0
			for k := 1; k <= p; k += 1 {
				out_n[k] = 0.0
			}
			return spn, .None
		}
	}
	if u >= knots[m - p] {
		clamped_hi := true
		for k := m - p; k < m; k += 1 {
			if knots[k + 1] - knots[k] > KNOT_TOL {
				clamped_hi = false
				break
			}
		}
		if clamped_hi {
			spn = m - p - 1
			for spn > p && knots[spn + 1] - knots[spn] < KNOT_TOL {
				spn -= 1
			}
			for k := 0; k < p; k += 1 {
				out_n[k] = 0.0
			}
			out_n[p] = 1.0
			return spn, .None
		}
	}

	spn, err = find_span(knots, p, u, false)
	if err != .None {
		return 0, err
	}

	left: [MAX_DEGREE + 2]f64
	right: [MAX_DEGREE + 2]f64
	out_n[0] = 1.0
	for k := 1; k <= p; k += 1 {
		left[k] = u - knots[spn + 1 - k]
		right[k] = knots[spn + k] - u
		saved := 0.0
		for l := 0; l < k; l += 1 {
			delta := right[l + 1] + left[k - l]
			if delta < ZERO_TOL {
				return spn, .Degenerate_Span
			}
			tmp := out_n[l]
			// Keep division inside parens to avoid overflow/loss when knot spans are tiny (SMLib note).
			out_n[l] = saved + tmp * (right[l + 1] / delta)
			saved = tmp * (left[k - l] / delta)
		}
		out_n[k] = saved
	}
	return spn, .None
}

// Port of SMLib N_BasisDerivs (Piegl & Tiller A2.3) computing basis values and derivatives 0..=max_d.
// Writes results into out_ders[k][j] (0 <= k <= max_d, 0 <= j <= p). Zero heap allocation.
basis_derivs :: proc(
	knots: []f64,
	degree: int,
	u: f64,
	max_d: int,
	out_ders: ^[MAX_DERIV + 1][MAX_DEGREE + 1]f64,
) -> (spn: int, err: Basis_Error) {
	p := degree
	if p < 0 || p > MAX_DEGREE {
		return 0, .Invalid_Degree
	}
	dmax := clamp(max_d, 0, min(MAX_DERIV, p))
	spn, err = find_span(knots, p, u, false)
	if err != .None {
		return 0, err
	}
	u_clamped := clamp(u, knots[p], knots[len(knots) - 1 - p])

	ndu: [MAX_DEGREE + 1][MAX_DEGREE + 1]f64
	left: [MAX_DEGREE + 2]f64
	right: [MAX_DEGREE + 2]f64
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

	a: [2][MAX_DEGREE + 1]f64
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
