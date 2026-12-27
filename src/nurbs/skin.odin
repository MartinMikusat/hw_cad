package nurbs

import la "core:math/linalg"

// Role: Interpolate ordered, consistently oriented sections (Piegl & Tiller A10.1).
// Wiring: Borrows the sections. Release the returned net with surface_destroy.
Error :: Basis_Error

@(private = "file")
skin_check :: proc(c: ^Curve) -> Error {
	validate_curve_data(c) or_return
	p, n := c.degree, len(c.ctrl)
	if p < 1 {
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
	for w in c.weights {
		if !(w > 0 && w <= max(f64)) {
			return .Degenerate_Span
		}
	}
	return .None
}

// A borrowed row has a zero allocator until its first insertion.
@(private = "file")
skin_refine :: proc(dst, src: ^Curve, bezier: bool, allocator := context.allocator) -> Error {
	for i := src.degree + 1; i < len(src.ctrl); {
		u := src.knots[i]
		j := i + 1
		for j < len(src.ctrl) && src.knots[j] == u {
			j += 1
		}
		target := dst.degree if bezier else j - i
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
	spans := (len(b.ctrl) - 1) / p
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
		copy(lu[i*width + span - i:][:q + 1], values[:q + 1])
	}
	for k in 0 ..< n {
		diag := k*width + q
		if !(lu[diag] > 1e-14) {
			return .Degenerate_Span
		}
		stop := min(n, k + q + 1)
		for i in k + 1 ..< stop {
			ik := i*width + q + k - i
			lu[ik] /= lu[diag]
			for j in k + 1 ..< stop {
				lu[ik + j - k] -= lu[ik] * lu[diag + j - k]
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
			} else if !(rhs[i][3] > 0) {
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
			if row.allocator.procedure == nil {
				row^ = allocate_curve_like(&c, len(c.ctrl), allocator)
				copy(row.knots, c.knots)
				copy(row.ctrl, c.ctrl)
				copy(row.weights, c.weights)
			}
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
		if i > 0 {
			skin_refine(&rows[0], row, false, allocator) or_return
		}
	}
	for i in 1 ..< n {
		skin_refine(&rows[i], &rows[0], false, allocator) or_return
	}
	nu := len(rows[0].ctrl)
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
