// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, commit f5aa90d)
// Sources: source/SMLib/src/NL_CrvFit.cpp and source/SMLib/src/NL_SrfFit.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:mem"

// Role: Polynomial B-spline interpolation and endpoint-constrained fitting.
// Wiring: basis_eval supplies the local basis. Callers own the returned Curve or Surface.

// A9.1/A9.4 build a dense n*n system (8 bytes per entry) and solve it in O(n^3),
// so a hard bound caps the allocation at 2048^2 * 8 = 32 MB. The previous
// 1 << 16 bound asked for a single 34 GB request, which aborted the process.
@(private = "file")
FIT_MAX_INTERP_POINTS :: 1 << 11

// Mirror of `MAX_SURFACE_CTRL` in surfaces.odin (file-private there, hence the
// local copy): a fit must never emit a control net larger than that invariant.
@(private = "file")
FIT_MAX_GRID_CELLS :: 1 << 20

@(private = "file")
fit_system_fits :: proc(n: int) -> bool {
	return n >= 1 && n <= FIT_MAX_INTERP_POINTS
}

// Same acceptance rule as `surface_net_size` in surfaces.odin: positive sizes,
// no single dimension over the cap, and a product that stays under it.
@(private = "file")
fit_surface_net_fits :: proc(nu, nv: int) -> bool {
	if nu <= 0 || nv <= 0 {
		return false
	}
	if nu > FIT_MAX_GRID_CELLS || nv > FIT_MAX_GRID_CELLS {
		return false
	}
	return nu * nv <= FIT_MAX_GRID_CELLS
}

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
	if len(params) < 2 || step < 1 || lines < 1 {
		return .Invalid_Knots
	}
	last := len(params) - 1
	if (lines - 1)*line_step + last*step >= len(pts) {
		return .Invalid_Knots
	}
	tmp := context.temp_allocator
	dist := make([]f64, len(params), tmp)
	defer delete(dist, tmp)
	count := 0
	// Scratch slices are recycled between calls: never inherit stale parameters.
	for i in 0 ..< len(params) {
		params[i] = 0
	}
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
		// One reciprocal per line instead of a division per sample.
		inv := 1.0 / dist[last]
		for i in 1 ..< last {
			params[i] += dist[i] * inv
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
	// Averaged chord lengths must increase strictly: a tie (coincident samples,
	// a collapsed row) makes the knot vector non-monotone and the basis unusable.
	for i in 1 ..= last {
		if !fit_is_finite(params[i]) || !(params[i] > params[i - 1]) {
			return .Degenerate_Span
		}
	}
	return .None
}

// Eliminate all 3D right-hand sides together. Strides allow either grid
// direction to use the same in-place solve without transposing the net.
// `max_abs` is the largest magnitude of the assembled matrix: the callers fold
// that scan into their own assembly pass, so no O(n^2) sweep happens here.
@(private = "file")
fit_solve :: proc(
	a: []f64,
	n: int,
	rhs: [][3]f64,
	step, line_step, lines: int,
	max_abs: f64,
) -> Basis_Error {
	// Scale the pivot threshold to the matrix magnitude: a fixed absolute
	// epsilon rejects legitimate tiny-scale systems and accepts huge ones.
	if !fit_is_finite(max_abs) || !(max_abs > 0) {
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
		den := a[i*n + i]
		// Elimination can leave an underflowed diagonal on pathological input;
		// dividing by it would fabricate Inf instead of an actionable error.
		if !(math.abs(den) > pivot_tol) {
			return .Degenerate_Span
		}
		for line in 0 ..< lines {
			base := line * line_step
			x := rhs[base + i*step]
			for j in i + 1 ..< n {
				x -= rhs[base + j*step] * a[i*n + j]
			}
			rhs[base + i*step] = x / den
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
	if n < 2 || p < 1 || p > MAX_DEGREE || p >= n {
		return .Invalid_Degree
	}
	if len(knots) < n + p + 1 || !fit_system_fits(n) {
		return .Invalid_Knots
	}
	if lines <= 0 || step <= 0 || (lines > 1 && line_step <= 0) {
		return .Invalid_Knots
	}
	if (lines - 1)*line_step + (n - 1)*step >= len(ctrl) {
		return .Invalid_Knots
	}
	for i in 1 ..< n {
		if !(params[i] > params[i - 1]) {
			return .Degenerate_Span
		}
	}
	// Clamped ends: overwrite any recycled scratch value at the start.
	for i in 0 ..= p {
		knots[i] = 0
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
	// Averaging windows of nearly-tied parameters can collapse an interior knot;
	// check non-decreasing ends and strictly increasing interior spans.
	for i in 1 ..< len(knots) {
		if !fit_is_finite(knots[i]) || knots[i] < knots[i - 1] {
			return .Degenerate_Span
		}
	}
	for i in p + 1 ..= n {
		if !(knots[i] > knots[i - 1]) {
			return .Degenerate_Span
		}
	}
	// The dense n*n system dies with this procedure, so it lives in a private
	// arena: one O(1) release on return instead of leaving temp-allocator
	// high-water marks behind for every repeated fit.
	scratch: mem.Dynamic_Arena
	mem.dynamic_arena_init(&scratch)
	defer mem.dynamic_arena_destroy(&scratch)
	a := make([]f64, n*n, mem.dynamic_arena_allocator(&scratch))
	// The knot vector was validated above (finite, non-decreasing, strictly
	// increasing across the interior spans), so the collocation rows can use the
	// unchecked kernel and skip the repeated whole-vector `knots_sane` sweep.
	// Only the order-0 row (the p+1 active basis values) is needed.
	ders: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	max_abs := 0.0
	for u, i in params {
		span, basis_err := basis_derivs_unchecked(knots, p, u, 0, &ders)
		if basis_err != .None {
			return basis_err
		}
		// The span must own p+1 columns of row i; anything else would write out
		// of the row (or out of the matrix) instead of failing.
		if span < p || span >= n {
			return .Invalid_Knots
		}
		row := a[i*n + span - p:][:p + 1]
		for k in 0 ..= p {
			v := ders[0][k]
			if !fit_is_finite(v) {
				return .Degenerate_Span
			}
			row[k] = v
			max_abs = max(max_abs, math.abs(v))
		}
	}
	return fit_solve(a, n, ctrl, step, line_step, lines, max_abs)
}

curve_interpolate_global :: proc(
	pts: [][3]f64,
	degree := 3,
	allocator := context.allocator,
) -> (c: Curve, err: Basis_Error) {
	n := len(pts)
	if n < 2 || !fit_system_fits(n) {
		return {}, .Invalid_Knots
	}
	if degree < 1 || degree > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	p := min(degree, n - 1)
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
	if !fit_system_fits(num_ctrl - 2) {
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
	// fit_parameters already rejects non-finite or non-increasing parameters, so
	// U is usable as a knot source here.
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
	// Clamped ends: overwrite any recycled scratch value at the start.
	for i in 0 ..= p {
		c.knots[i] = 0
	}
	for i in num_ctrl ..< len(c.knots) {
		c.knots[i] = 1
	}
	// Eq. 9.68 distributes samples across the available knot spans.
	d := f64(len(pts)) / f64(num_ctrl - p)
	nparams := len(params)
	for j in 1 ..< num_ctrl - p {
		x := f64(j) * d
		i := int(x)
		// Rounding can push x onto (or past) the last parameter; clamp instead of
		// indexing one sample out of bounds.
		i = clamp(i, 1, nparams - 1)
		alpha := x - f64(i)
		c.knots[p + j] = (1 - alpha) * params[i - 1] + alpha * params[i]
	}
	// A collapsed interior knot makes basis_eval divide by a zero span.
	for i in 1 ..< len(c.knots) {
		if !fit_is_finite(c.knots[i]) || c.knots[i] < c.knots[i - 1] {
			curve_destroy(&c)
			return {}, .Degenerate_Span
		}
	}
	for i in p + 1 ..= num_ctrl {
		if !(c.knots[i] > c.knots[i - 1]) {
			curve_destroy(&c)
			return {}, .Degenerate_Span
		}
	}
	n := h - 1
	if n == 0 {
		return c, .None
	}
	if !fit_system_fits(n) {
		curve_destroy(&c)
		return {}, .Invalid_Knots
	}
	// Private arena for the dense normal equations: released in one call on
	// return instead of accumulating in the monotonic temp allocator.
	scratch: mem.Dynamic_Arena
	mem.dynamic_arena_init(&scratch)
	defer mem.dynamic_arena_destroy(&scratch)
	a := make([]f64, n*n, mem.dynamic_arena_allocator(&scratch))
	// The knots were validated above, so the kernel can skip `knots_sane`; only
	// the order-0 row of the derivative table is used.
	ders: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	for k in 1 ..< m {
		span: int
		span, err = basis_derivs_unchecked(c.knots, p, params[k], 0, &ders)
		if err != .None {
			curve_destroy(&c)
			return {}, err
		}
		if span < p || span >= num_ctrl {
			curve_destroy(&c)
			return {}, .Invalid_Knots
		}
		first := span - p
		r := pts[k]
		if first == 0 {
			r -= pts[0] * ders[0][0]
		}
		if span == h {
			r -= pts[m] * ders[0][p]
		}
		lo := max(1, first)
		hi := min(h - 1, span)
		for i in lo ..= hi {
			w := ders[0][i - first]
			c.ctrl[i] += r * w
			// Normal equations are symmetric: accumulate the lower triangle only
			// and mirror it once below, halving the (p+1)^2 inner work.
			for j in lo ..= i {
				a[(i - 1)*n + j - 1] += w * ders[0][j - first]
			}
		}
	}
	// Mirror the lower triangle into the upper half and fold the pivot-scale
	// magnitude scan into the same pass: every entry is visited exactly once.
	max_abs := 0.0
	for i in 0 ..< n {
		diag := a[i*n + i]
		if !fit_is_finite(diag) {
			curve_destroy(&c)
			return {}, .Degenerate_Span
		}
		max_abs = max(max_abs, math.abs(diag))
		for j in 0 ..< i {
			v := a[i*n + j]
			if !fit_is_finite(v) {
				curve_destroy(&c)
				return {}, .Degenerate_Span
			}
			max_abs = max(max_abs, math.abs(v))
			a[j*n + i] = v
		}
	}
	err = fit_solve(a, n, c.ctrl[1:h], 1, 0, 1, max_abs)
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
	if !fit_system_fits(nu) || !fit_system_fits(nv) || !fit_surface_net_fits(nu, nv) {
		return {}, .Invalid_Knots
	}
	for row in grid {
		if len(row) != nv {
			return {}, .Invalid_Knots
		}
		if !fit_pts_finite(row) {
			return {}, .Invalid_Knots
		}
	}
	if deg_u < 1 || deg_u > MAX_DEGREE || deg_v < 1 || deg_v > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	p := min(deg_u, nu - 1)
	q := min(deg_v, nv - 1)
	if p < 1 || q < 1 {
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
