// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, commit f5aa90d)
// Sources: source/SMLib/src/NL_CrvFit.cpp and source/SMLib/src/NL_SrfFit.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"

// Role: Polynomial B-spline interpolation and endpoint-constrained fitting.
// Wiring: basis_eval supplies the local basis. Callers own the returned Curve or Surface.

// NaN and +-Inf coordinates poison every chord length and basis product, so they
// are rejected at the API boundary instead of surfacing as garbage control nets.
@(private = "file")
fit_is_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

@(private = "file")
fit_pts_finite :: proc(pts: [][3]f64) -> bool {
	for p in pts {
		if !fit_is_finite(p[0]) || !fit_is_finite(p[1]) || !fit_is_finite(p[2]) {
			return false
		}
	}
	return true
}

// Average normalized chord lengths over parallel lines. A collapsed line
// contributes no parameter information (Piegl & Tiller A9.3).
@(private = "file")
fit_parameters :: proc(
	pts: [][3]f64,
	params: []f64,
	step, line_step, lines: int,
) -> Basis_Error {
	tmp := context.temp_allocator
	dist := make([]f64, len(params), tmp)
	defer delete(dist, tmp)
	count := 0
	last := len(params) - 1
	for line in 0 ..< lines {
		for i in 1 ..= last {
			k := line * line_step + i * step
			d := pts[k] - pts[k - step]
			dist[i] = dist[i - 1] + math.sqrt(d[0]*d[0] + d[1]*d[1] + d[2]*d[2])
		}
		if dist[last] == 0 {
			continue
		}
		// A non-finite accumulated length cannot be normalized; reject the input.
		if !fit_is_finite(dist[last]) {
			return .Invalid_Knots
		}
		for i in 1 ..< last {
			params[i] += dist[i] / dist[last]
		}
		count += 1
	}
	if count == 0 {
		return .Degenerate_Span
	}
	for i in 1 ..< last {
		params[i] /= f64(count)
	}
	params[last] = 1
	return .None
}

// Eliminate all 3D right-hand sides together. Strides allow either grid
// direction to use the same in-place solve without transposing the net.
@(private = "file")
fit_solve :: proc(
	a: []f64,
	n: int,
	rhs: [][3]f64,
	step, line_step, lines: int,
) -> Basis_Error {
	// Scale the pivot threshold to the matrix magnitude: a fixed absolute
	// epsilon rejects legitimate tiny-scale systems and accepts huge ones.
	max_abs := 0.0
	for i in 0 ..< n*n {
		v := math.abs(a[i])
		if !fit_is_finite(v) {
			return .Degenerate_Span
		}
		max_abs = max(max_abs, v)
	}
	if !(max_abs > 0) {
		return .Degenerate_Span
	}
	pivot_tol := max_abs * 1e-14
	for k in 0 ..< n {
		pivot := k
		for i in k + 1 ..< n {
			if math.abs(a[i*n + k]) > math.abs(a[pivot*n + k]) {
				pivot = i
			}
		}
		if !(math.abs(a[pivot*n + k]) > pivot_tol) {
			return .Degenerate_Span
		}
		if pivot != k {
			for j in k ..< n {
				a[k*n + j], a[pivot*n + j] = a[pivot*n + j], a[k*n + j]
			}
			for line in 0 ..< lines {
				x := k * step + line * line_step
				y := pivot * step + line * line_step
				rhs[x], rhs[y] = rhs[y], rhs[x]
			}
		}
		for i in k + 1 ..< n {
			factor := a[i*n + k] / a[k*n + k]
			if factor == 0 {
				continue
			}
			for j in k + 1 ..< n {
				a[i*n + j] -= factor * a[k*n + j]
			}
			for line in 0 ..< lines {
				base := line * line_step
				rhs[base + i*step] -= rhs[base + k*step] * factor
			}
		}
	}
	for i := n - 1; i >= 0; i -= 1 {
		for line in 0 ..< lines {
			base := line * line_step
			x := rhs[base + i*step]
			for j in i + 1 ..< n {
				x -= rhs[base + j*step] * a[i*n + j]
			}
			rhs[base + i*step] = x / a[i*n + i]
		}
	}
	// Overflow or a lost pivot column shows up only here; never return it as data.
	for line in 0 ..< lines {
		base := line * line_step
		for i in 0 ..< n {
			p3 := rhs[base + i*step]
			if !fit_is_finite(p3[0]) || !fit_is_finite(p3[1]) || !fit_is_finite(p3[2]) {
				return .Degenerate_Span
			}
		}
	}
	return .None
}

// A9.1 with shared parameters for the two passes of A9.4.
@(private = "file")
fit_interpolate_lines :: proc(
	ctrl: [][3]f64,
	params, knots: []f64,
	p, step, line_step, lines: int,
) -> Basis_Error {
	n := len(params)
	for i in 1 ..< n {
		if !(params[i] > params[i - 1]) {
			return .Degenerate_Span
		}
	}
	for j in 1 ..< n - p {
		sum := 0.0
		for i in j ..< j + p {
			sum += params[i]
		}
		knots[j + p] = sum / f64(p)
	}
	for i in n ..< len(knots) {
		knots[i] = 1
	}
	tmp := context.temp_allocator
	a := make([]f64, n*n, tmp)
	defer delete(a, tmp)
	values: [MAX_DEGREE + 1]f64
	for u, i in params {
		span, err := basis_eval(knots, p, u, values[:])
		if err != .None {
			return err
		}
		copy(a[i*n + span - p:][:p + 1], values[:p + 1])
	}
	return fit_solve(a, n, ctrl, step, line_step, lines)
}

curve_interpolate_global :: proc(
	pts: [][3]f64,
	degree := 3,
	allocator := context.allocator,
) -> (c: Curve, err: Basis_Error) {
	n := len(pts)
	p := min(degree, n - 1)
	if degree < 1 || p > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	if n < 2 {
		return {}, .Invalid_Knots
	}
	if !fit_pts_finite(pts) {
		return {}, .Invalid_Knots
	}
	tmp := context.temp_allocator
	params := make([]f64, n, tmp)
	defer delete(params, tmp)
	err = fit_parameters(pts, params, 1, 0, 1)
	if err != .None {
		return {}, err
	}
	c = Curve{
		degree = p,
		knots = make([]f64, n + p + 1, allocator),
		ctrl = make([][3]f64, n, allocator),
		allocator = allocator,
	}
	copy(c.ctrl, pts)
	err = fit_interpolate_lines(c.ctrl, params, c.knots, p, 1, 0, 1)
	if err != .None {
		curve_destroy(&c)
	}
	return c, err
}

// A9.7. Accumulate only the active products of each interior basis row.
curve_fit_least_squares :: proc(
	pts: [][3]f64,
	num_ctrl: int,
	degree := 3,
	allocator := context.allocator,
) -> (c: Curve, err: Basis_Error) {
	p := degree
	if p < 1 || p > MAX_DEGREE || num_ctrl <= p {
		return {}, .Invalid_Degree
	}
	if len(pts) <= num_ctrl {
		return {}, .Invalid_Knots
	}
	if !fit_pts_finite(pts) {
		return {}, .Invalid_Knots
	}
	tmp := context.temp_allocator
	params := make([]f64, len(pts), tmp)
	defer delete(params, tmp)
	err = fit_parameters(pts, params, 1, 0, 1)
	if err != .None {
		return {}, err
	}
	// U is fit on the whole sample set, so it must be usable as a knot source.
	for i in 0 ..< len(params) {
		if !fit_is_finite(params[i]) {
			return {}, .Invalid_Knots
		}
		if i > 0 && !(params[i] > params[i - 1]) {
			return {}, .Degenerate_Span
		}
	}
	c = Curve{
		degree = p,
		knots = make([]f64, num_ctrl + p + 1, allocator),
		ctrl = make([][3]f64, num_ctrl, allocator),
		allocator = allocator,
	}
	h := num_ctrl - 1
	m := len(pts) - 1
	c.ctrl[0] = pts[0]
	c.ctrl[h] = pts[m]
	for i in num_ctrl ..< len(c.knots) {
		c.knots[i] = 1
	}
	// Eq. 9.68 distributes samples across the available knot spans.
	d := f64(len(pts)) / f64(num_ctrl - p)
	for j in 1 ..< num_ctrl - p {
		x := f64(j) * d
		i := int(x)
		alpha := x - f64(i)
		c.knots[p + j] = (1 - alpha) * params[i - 1] + alpha * params[i]
	}
	n := h - 1
	if n == 0 {
		return c, .None
	}
	a := make([]f64, n*n, tmp)
	defer delete(a, tmp)
	values: [MAX_DEGREE + 1]f64
	for k in 1 ..< m {
		span: int
		span, err = basis_eval(c.knots, p, params[k], values[:])
		if err != .None {
			curve_destroy(&c)
			return {}, err
		}
		first := span - p
		r := pts[k]
		if first == 0 {
			r -= pts[0] * values[0]
		}
		if span == h {
			r -= pts[m] * values[p]
		}
		lo := max(1, first)
		hi := min(h - 1, span)
		for i in lo ..= hi {
			w := values[i - first]
			c.ctrl[i] += r * w
			for j in lo ..= hi {
				a[(i - 1)*n + j - 1] += w * values[j - first]
			}
		}
	}
	err = fit_solve(a, n, c.ctrl[1:h], 1, 0, 1)
	if err != .None {
		curve_destroy(&c)
	}
	return c, err
}

// A9.4. Compute both parameter sets from the original grid before solving.
surface_interpolate_grid :: proc(
	grid: [][][3]f64,
	deg_u := 3,
	deg_v := 3,
	allocator := context.allocator,
) -> (s: Surface, err: Basis_Error) {
	nu := len(grid)
	if nu < 2 || len(grid[0]) < 2 {
		return {}, .Invalid_Knots
	}
	nv := len(grid[0])
	for row in grid {
		if len(row) != nv {
			return {}, .Invalid_Knots
		}
		if !fit_pts_finite(row) {
			return {}, .Invalid_Knots
		}
	}
	p := min(deg_u, nu - 1)
	q := min(deg_v, nv - 1)
	if p < 1 || q < 1 || p > MAX_DEGREE || q > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	tmp := context.temp_allocator
	u := make([]f64, nu, tmp)
	defer delete(u, tmp)
	v := make([]f64, nv, tmp)
	defer delete(v, tmp)
	s = Surface{
		nu = nu,
		nv = nv,
		deg_u = p,
		deg_v = q,
		knots_u = make([]f64, nu + p + 1, allocator),
		knots_v = make([]f64, nv + q + 1, allocator),
		ctrl = make([][3]f64, nu*nv, allocator),
		allocator = allocator,
	}
	for row, i in grid {
		copy(s.ctrl[i*nv:(i + 1)*nv], row)
	}
	err = fit_parameters(s.ctrl, u, nv, 1, nv)
	if err == .None {
		err = fit_parameters(s.ctrl, v, 1, nv, nu)
	}
	if err == .None {
		err = fit_interpolate_lines(s.ctrl, v, s.knots_v, q, 1, nv, nu)
	}
	if err == .None {
		err = fit_interpolate_lines(s.ctrl, u, s.knots_u, p, nv, 1, nv)
	}
	if err != .None {
		surface_destroy(&s)
	}
	return s, err
}
