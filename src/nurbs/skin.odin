package nurbs

import la "core:math/linalg"

// Role: Interpolate ordered, consistently oriented sections (Piegl & Tiller A10.1).
// Wiring: Borrows the sections. Release the returned net with surface_destroy.
Error :: Basis_Error

// Hard caps on the interpolated net: 4096 controls per section and 256 Ki
// controls total keep every allocation bounded before it is attempted.
@(private = "file")
SKIN_MAX_NU :: 4096
@(private = "file")
SKIN_MAX_CTRL :: 262_144

@(private = "file")
skin_check :: proc(c: ^Curve) -> Error {
	validate_curve_data(c) or_return
	p, n := c.degree, len(c.ctrl)
	if p < 1 || p > MAX_DEGREE {
		return .Invalid_Degree
	}
	u := c.knots
	if u[0] != u[p] || u[n] != u[n + p] || u[p + 1] == u[p] || u[n - 1] == u[n] {
		return .Invalid_Knots
	}
	for i in p + 1 ..< n {
		if u[i] == u[i - p] {
			return .Invalid_Knots
		}
	}
	for pt in c.ctrl {
		for x in pt {
			if !(abs(x) <= max(f64)) {
				return .Degenerate_Span
			}
		}
	}
	// Weights are scale free, the homogeneous solve is not: reject non-finite,
	// non-positive, and vanishing weights (a >1e6 dynamic range inside one
	// section loses every significant digit of the interpolant).
	if len(c.weights) != 0 {
		w_min, w_max := c.weights[0], c.weights[0]
		for w in c.weights {
			if !(w > 0 && w <= max(f64)) {
				return .Degenerate_Span
			}
			w_min = min(w_min, w)
			w_max = max(w_max, w)
		}
		if w_min <= 1e-6 * w_max {
			return .Degenerate_Span
		}
	}
	return .None
}

// Borrowed rows carry a zero allocator until their first mutation; copy the
// borrowed section into a row-owned curve so it can be edited or reversed
// without touching the caller's data.
@(private = "file")
skin_own :: proc(row: ^Curve, allocator := context.allocator) {
	if row.allocator.procedure != nil {
		return
	}
	owned := allocate_curve_like(row, len(row.ctrl), allocator)
	copy(owned.knots, row.knots)
	copy(owned.ctrl, row.ctrl)
	copy(owned.weights, row.weights)
	row^ = owned
}

@(private = "file")
skin_sq_dist :: proc(a, b: [3]f64) -> f64 {
	d := a - b
	return la.dot(d, d)
}

// True when `b` runs opposite to `a`: reversing it keeps the skinned net from
// twisting into a bow-tie. Degenerate profiles keep the given order.
@(private = "file")
skin_reversed :: proc(a, b: ^Curve) -> bool {
	if len(a.ctrl) < 2 || len(b.ctrl) < 2 {
		return false
	}
	na, nb := len(a.ctrl) - 1, len(b.ctrl) - 1
	d_same := skin_sq_dist(a.ctrl[0], b.ctrl[0]) + skin_sq_dist(a.ctrl[na], b.ctrl[nb])
	d_rev := skin_sq_dist(a.ctrl[0], b.ctrl[nb]) + skin_sq_dist(a.ctrl[na], b.ctrl[0])
	return d_rev < d_same * (1.0 - 1e-12)
}

// Flip controls, weights, and mirror knots in place. Only ever used on a row
// this file owns (see skin_own), never on a caller-owned section.
@(private = "file")
skin_reverse_in_place :: proc(c: ^Curve) {
	m := len(c.ctrl) - 1
	if m < 1 {
		return
	}
	for i in 0 ..< len(c.ctrl) / 2 {
		c.ctrl[i], c.ctrl[m - i] = c.ctrl[m - i], c.ctrl[i]
	}
	if len(c.weights) == len(c.ctrl) {
		for i in 0 ..< len(c.weights) / 2 {
			c.weights[i], c.weights[m - i] = c.weights[m - i], c.weights[i]
		}
	}
	if len(c.knots) <= len(c.ctrl) {
		return
	}
	k0, k1 := c.knots[c.degree], c.knots[len(c.ctrl)]
	last := len(c.knots) - 1
	for i in 0 ..< len(c.knots) / 2 {
		lo := k0 + k1 - c.knots[last - i]
		hi := k0 + k1 - c.knots[i]
		c.knots[i] = lo
		c.knots[last - i] = hi
	}
	if len(c.knots) % 2 == 1 {
		mid := len(c.knots) / 2
		c.knots[mid] = k0 + k1 - c.knots[mid]
	}
}

// A borrowed row has a zero allocator until its first insertion.
@(private = "file")
skin_refine :: proc(dst, src: ^Curve, bezier: bool, allocator := context.allocator) -> Error {
	assert(dst != src, "skin_refine: destination must not alias the source curve")
	for i := src.degree + 1; i < len(src.ctrl); {
		u := src.knots[i]
		j := i + 1
		for j < len(src.ctrl) && src.knots[j] == u {
			j += 1
		}
		// Clamp to the destination degree: an input already split into Bezier
		// spans asks for multiplicity degree + 1, which no clamped curve can hold.
		target := j - i
		if bezier {
			target = dst.degree
		}
		target = min(target, dst.degree)
		_, count := interior_knot(dst, u) or_return
		if count < target {
			next := curve_insert_knot(dst, u, target - count, allocator) or_return
			curve_destroy(dst)
			dst^ = next
		}
		i = j
	}
	return .None
}

@(private = "file")
skin_control :: proc(c: ^Curve, i: int) -> [4]f64 {
	w := c.weights[i] if len(c.weights) > 0 else 1.0
	pt := c.ctrl[i] * w
	return {pt[0], pt[1], pt[2], w}
}

// Split only lower-degree profiles into Bezier spans. Repeated one-degree
// elevation in homogeneous coordinates preserves each span and its endpoints.
@(private = "file")
skin_elevate :: proc(c: ^Curve, degree: int, allocator := context.allocator) -> (Curve, Error) {
	b := c^
	b.allocator = {}
	defer curve_destroy(&b)
	skin_refine(&b, c, true, allocator) or_return
	p := b.degree
	if p < 1 || len(b.ctrl) < p + 1 {
		return {}, .Invalid_Degree
	}
	spans := (len(b.ctrl) - 1) / p
	if spans < 1 || spans * degree + 1 > SKIN_MAX_NU {
		return {}, .Invalid_Knots
	}
	profile := Curve{degree = degree, weights = b.weights}
	out := allocate_curve_like(&profile, spans * degree + 1, allocator)
	for i in 0 ..= degree {
		out.knots[i] = b.knots[0]
	}
	for seg in 0 ..< spans {
		row: [MAX_DEGREE + 1][4]f64
		for i in 0 ..= p {
			row[i] = skin_control(&b, seg*p + i)
		}
		for d in p + 1 ..= degree {
			row[d] = row[d - 1]
			for i := d - 1; i > 0; i -= 1 {
				alpha := f64(i) / f64(d)
				row[i] = alpha * row[i - 1] + (1 - alpha) * row[i]
			}
		}
		if seg > 0 {
			u_break := b.knots[seg * p + 1]
			for i in 1 ..= degree {
				out.knots[seg * degree + i] = u_break
			}
		}
		for i in 0 ..= degree {
			k := seg*degree + i
			if e := store_projected_control(&out, k, row[i]); e != .None {
				curve_destroy(&out)
				return {}, e
			}
		}
	}
	for i in len(out.ctrl) ..< len(out.knots) {
		out.knots[i] = b.knots[len(b.ctrl)]
	}
	return out, .None
}

@(private = "file")
skin_parameters :: proc(rows: []Curve, params, dist: []f64) -> Error {
	last := len(rows) - 1
	if last < 1 || len(params) <= last || len(dist) <= last {
		return .Invalid_Knots
	}
	if len(rows[0].ctrl) < 2 {
		return .Degenerate_Span
	}
	count := 0
	for i in 0 ..< len(rows[0].ctrl) {
		for j in 1 ..= last {
			dist[j] = dist[j - 1] + la.length(rows[j].ctrl[i] - rows[j - 1].ctrl[i])
		}
		if dist[last] == 0 {
			continue
		}
		if !(dist[last] <= max(f64)) {
			return .Degenerate_Span
		}
		for j in 1 ..< last {
			params[j] += dist[j] / dist[last]
		}
		count += 1
	}
	if count == 0 {
		return .Degenerate_Span
	}
	for j in 1 ..< last {
		params[j] /= f64(count)
	}
	params[last] = 1
	for j in 1 ..= last {
		if !(params[j] > params[j - 1]) {
			return .Degenerate_Span
		}
		// Near-coincident sections make the collocation matrix singular: demand a
		// relative minimum parameter gap instead of trusting bare ordering.
		if params[j] - params[j - 1] <= 1e-10 * max(1.0, params[j]) {
			return .Degenerate_Span
		}
	}
	return .None
}

// Averaged knots (9.8) give a totally positive collocation matrix. Keep
// its two q-wide bands and reuse the LU factors for every control column.
@(private = "file")
skin_interpolate :: proc(rows: []Curve, net: ^Surface) -> Error {
	n, q, a := net.nv, net.deg_v, net.allocator
	params := make([]f64, n, a)
	defer delete(params, a)
	dist := make([]f64, n, a)
	defer delete(dist, a)
	skin_parameters(rows, params, dist) or_return
	v := net.knots_v
	for j in 1 ..< n - q {
		sum := 0.0
		for k in j ..< j + q {
			sum += params[k]
		}
		v[j + q] = sum / f64(q)
	}
	for j in n ..< len(v) {
		v[j] = 1
	}

	width := 2*q + 1
	lu := make([]f64, width*n, a)
	defer delete(lu, a)
	values: [MAX_DEGREE + 1]f64
	for t, i in params {
		span := basis_eval(v, q, t, values[:]) or_return
		if span < i || span > i + q {
			return .Degenerate_Span
		}
		// Store only the q+1 non-vanishing weights of row i. basis_eval orders them
		// from column span-degree upward, so column c lands at offset q + c - i and
		// the pivot of row i always sits at offset q.
		copy(lu[i*width + span - i:][:q + 1], values[:q + 1])
	}
	// Scale the pivot test by the leading diagonal: an absolute floor either
	// rejects valid systems or accepts numerically singular ones.
	d0 := abs(lu[q])
	if !(d0 > 0 && d0 <= max(f64)) {
		return .Degenerate_Span
	}
	pivot_tol := 1e-12 * max(1e-12, d0)
	for k in 0 ..< n {
		diag := k*width + q
		if !(abs(lu[diag]) > pivot_tol) {
			return .Degenerate_Span
		}
		stop := min(n, k + q + 1)
		for i in k + 1 ..< stop {
			ik := i*width + q + k - i
			mul := lu[ik] / lu[diag]
			lu[ik] = mul
			for j in k + 1 ..< stop {
				lu[ik + j - k] -= mul * lu[diag + j - k]
			}
		}
	}

	rhs := make([][4]f64, n, a)
	defer delete(rhs, a)
	grid := Curve{ctrl = net.ctrl, weights = net.weights}
	for col in 0 ..< net.nu {
		for &row, i in rows {
			rhs[i] = skin_control(&row, col)
			for j in max(0, i - q) ..< i {
				rhs[i] -= lu[i*width + q + j - i] * rhs[j]
			}
		}
		for i := n - 1; i >= 0; i -= 1 {
			diag := i*width + q
			for j in i + 1 ..< min(n, i + q + 1) {
				rhs[i] -= lu[diag + j - i] * rhs[j]
			}
			rhs[i] /= lu[diag]
			if len(net.weights) == 0 {
				rhs[i][3] = 1
			} else if !(rhs[i][3] > 0 && rhs[i][3] <= max(f64)) {
				return .Degenerate_Span
			}
			store_projected_control(&grid, col*n + i, rhs[i]) or_return
		}
	}
	return .None
}

// Map each clamped profile affinely onto the first section's U domain.
surface_skin_curves :: proc(
	sections: []Curve,
	deg_v: int,
	allocator := context.allocator,
) -> (s: Surface, err: Error) {
	n := len(sections)
	if n < 2 {
		return {}, .Invalid_Knots
	}
	q := min(deg_v, n - 1)
	if q < 1 || q > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	p := 0
	rational := false
	for &c in sections {
		skin_check(&c) or_return
		p = max(p, c.degree)
		rational = rational || len(c.weights) > 0
	}

	rows := make([]Curve, n, allocator)
	defer {
		for &row in rows {
			curve_destroy(&row)
		}
		delete(rows, allocator)
	}
	lo, hi := sections[0].knots[0], sections[0].knots[len(sections[0].ctrl)]
	for &c, i in sections {
		row := &rows[i]
		row^ = c
		row.allocator = {}
		if c.degree < p {
			row^ = skin_elevate(&c, p, allocator) or_return
		}
		start, end := row.knots[0], row.knots[len(row.ctrl)]
		if start != lo || end != hi {
			if !(end > start) {
				return {}, .Degenerate_Span
			}
			skin_own(row, allocator)
			for &u in row.knots {
				if u == start {
					u = lo
				} else if u == end {
					u = hi
				} else {
					u = lo + (hi - lo) * ((u - start) / (end - start))
				}
			}
			skin_check(row) or_return
		}
		// Sections arriving in the opposite direction would twist the net into a
		// bow-tie. rows[i] may still alias the caller's curve, so reverse a copy.
		if i > 0 && skin_reversed(&rows[i - 1], row) {
			skin_own(row, allocator)
			skin_reverse_in_place(row)
		}
		if i > 0 {
			skin_refine(&rows[0], row, false, allocator) or_return
			if len(rows[0].ctrl) > SKIN_MAX_NU {
				return {}, .Invalid_Knots
			}
		}
	}
	for i in 1 ..< n {
		skin_refine(&rows[i], &rows[0], false, allocator) or_return
	}
	nu := len(rows[0].ctrl)
	// Refinement is driven by the union of all section knots: bound the net
	// before the allocation arithmetic can overflow or exhaust memory.
	if nu < 2 || nu > SKIN_MAX_NU {
		return {}, .Invalid_Knots
	}
	if i64(nu) * i64(n) > i64(SKIN_MAX_CTRL) {
		return {}, .Invalid_Knots
	}
	s = Surface{
		deg_u = p, deg_v = q, nu = nu, nv = n,
		knots_u = make([]f64, nu + p + 1, allocator),
		knots_v = make([]f64, n + q + 1, allocator),
		ctrl = make([][3]f64, nu*n, allocator),
		allocator = allocator,
	}
	copy(s.knots_u, rows[0].knots)
	if rational {
		s.weights = make([]f64, nu*n, allocator)
	}
	err = skin_interpolate(rows, &s)
	if err != .None {
		surface_destroy(&s)
	}
	return
}
