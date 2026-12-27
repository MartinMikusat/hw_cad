// Boehm knot insertion after Piegl & Tiller, The NURBS Book, Algorithm A5.1.
// Reference: NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d, Apache-2.0).
package nurbs

// Role: Control hull bounds and shape-preserving curve refinement.
// Wiring: Uses the same active knot interval as basis.odin and ownership as eval.odin.

control_bounds :: proc(points: [][3]f64) -> (bmin, bmax: [3]f64) {
	if len(points) == 0 {
		return {}, {}
	}
	bmin = points[0]
	bmax = points[0]
	for pt in points[1:] {
		for d in 0 ..< 3 {
			bmin[d] = min(bmin[d], pt[d])
			bmax[d] = max(bmax[d], pt[d])
		}
	}
	return
}

// Control hull bounds enclose rational geometry when weights are positive.
curve_bounds :: proc(c: ^Curve) -> (bmin, bmax: [3]f64) {
	return control_bounds(c.ctrl)
}

surface_bounds :: proc(s: ^Surface) -> (bmin, bmax: [3]f64) {
	return control_bounds(s.ctrl)
}

validate_knot_axis :: proc(knots: []f64, p, count: int) -> Basis_Error {
	if p < 0 || p > MAX_DEGREE {
		return .Invalid_Degree
	}
	if count <= p || len(knots) - p - 1 != count {
		return .Invalid_Knots
	}
	for value, i in knots {
		if !(abs(value) <= max(f64)) || (i > 0 && value < knots[i - 1]) {
			return .Invalid_Knots
		}
	}
	if knots[p] >= knots[count] {
		return .Degenerate_Span
	}
	return .None
}

validate_curve_data :: proc(c: ^Curve) -> Basis_Error {
	if c == nil || (len(c.weights) != 0 && len(c.weights) != len(c.ctrl)) {
		return .Invalid_Knots
	}
	return validate_knot_axis(c.knots, c.degree, len(c.ctrl))
}

interior_knot :: proc(c: ^Curve, u: f64) -> (span, multiplicity: int, err: Basis_Error) {
	validate_curve_data(c) or_return
	if !(u > c.knots[c.degree] && u < c.knots[len(c.ctrl)]) {
		return 0, 0, .Invalid_Knots
	}
	span = find_span(c.knots, c.degree, u) or_return
	for i := span; i >= 0 && c.knots[i] == u; i -= 1 {
		multiplicity += 1
	}
	if multiplicity > c.degree {
		return 0, 0, .Invalid_Knots
	}
	return
}

allocate_curve_like :: proc(c: ^Curve, count: int, allocator := context.allocator) -> Curve {
	result := Curve{
		degree    = c.degree,
		knots     = make([]f64, count + c.degree + 1, allocator),
		ctrl      = make([][3]f64, count, allocator),
		allocator = allocator,
	}
	if len(c.weights) != 0 {
		result.weights = make([]f64, count, allocator)
	}
	return result
}

store_projected_control :: proc(c: ^Curve, i: int, h: [4]f64) -> Basis_Error {
	w := h[3]
	if w == 0 || !(abs(w) <= max(f64)) {
		return .Degenerate_Span
	}
	if len(c.weights) != 0 {
		c.weights[i] = w
	}
	for d in 0 ..< 3 {
		x := h[d] / w
		if !(abs(x) <= max(f64)) {
			return .Degenerate_Span
		}
		c.ctrl[i][d] = x
	}
	return .None
}

// Each pass fixes the outer two controls and shortens the active row by one.
refine_control_row :: proc(c, result: ^Curve, u: f64, k, s, times: int) -> Basis_Error {
	p := c.degree
	first, last := k - p, k - s
	copy(result.ctrl[:first + 1], c.ctrl[:first + 1])
	copy(result.ctrl[last + times:], c.ctrl[last:])
	if len(c.weights) != 0 {
		copy(result.weights[:first + 1], c.weights[:first + 1])
		copy(result.weights[last + times:], c.weights[last:])
	}
	row: [MAX_DEGREE + 1][4]f64
	for i in first ..= last {
		w := c.weights[i] if len(c.weights) != 0 else 1.0
		pt := c.ctrl[i]
		row[i - first] = {pt[0] * w, pt[1] * w, pt[2] * w, w}
	}
	for pass in 1 ..= times {
		lo := first + pass
		for i in 0 ..= last - lo {
			a, b := c.knots[lo + i], c.knots[k + 1 + i]
			if b <= a {
				return .Degenerate_Span
			}
			alpha := (u - a) / (b - a)
			row[i] = (1 - alpha) * row[i] + alpha * row[i + 1]
		}
		store_projected_control(result, lo, row[0]) or_return
		store_projected_control(result, last + times - pass, row[last - lo]) or_return
	}
	for i in first + times + 1 ..< last {
		store_projected_control(result, i, row[i - first - times]) or_return
	}
	return .None
}

// Insert an interior knot up to multiplicity degree. The caller owns the result.
curve_insert_knot :: proc(
	c: ^Curve,
	u: f64,
	times := 1,
	allocator := context.allocator,
) -> (Curve, Basis_Error) {
	k, s, err := interior_knot(c, u)
	if err != .None {
		return {}, err
	}
	if times < 1 || times > c.degree - s {
		return {}, .Invalid_Knots
	}
	result := allocate_curve_like(c, len(c.ctrl) + times, allocator)
	copy(result.knots[:k + 1], c.knots[:k + 1])
	for i in 1 ..= times {
		result.knots[k + i] = u
	}
	copy(result.knots[k + times + 1:], c.knots[k + 1:])
	err = refine_control_row(c, &result, u, k, s, times)
	if err != .None {
		curve_destroy(&result)
		return {}, err
	}
	return result, .None
}

// Preserve the input parameterization and outer clamps. Both halves own the join.
curve_split :: proc(
	c: ^Curve,
	u: f64,
	allocator := context.allocator,
) -> (left, right: Curve, err: Basis_Error) {
	k, s := interior_knot(c, u) or_return
	p := c.degree
	if p == 0 {
		return {}, {}, .Invalid_Degree
	}
	if c.knots[0] != c.knots[p] || c.knots[len(c.ctrl)] != c.knots[len(c.knots) - 1] {
		return {}, {}, .Invalid_Knots
	}
	refined: Curve
	defer curve_destroy(&refined)
	src := c
	if s < p {
		refined = curve_insert_knot(c, u, p - s, allocator) or_return
		src = &refined
	}
	join := k - s
	left = allocate_curve_like(src, join + 1, allocator)
	right = allocate_curve_like(src, len(src.ctrl) - join, allocator)
	copy(left.ctrl, src.ctrl[:join + 1])
	copy(right.ctrl, src.ctrl[join:])
	if len(src.weights) != 0 {
		copy(left.weights, src.weights[:join + 1])
		copy(right.weights, src.weights[join:])
	}
	copy(left.knots, src.knots[:join + p + 1])
	left.knots[len(left.knots) - 1] = u
	right.knots[0] = u
	copy(right.knots[1:], src.knots[join + 1:])
	return
}
