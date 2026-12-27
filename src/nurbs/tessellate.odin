package nurbs

// Role: Sample curves and triangulate rectangular surface domains.
// Wiring: eval.odin supplies positions and analytic normals. Callers own the output.

Tri_Buffer :: struct {
	tris:      [][3][3]f32,
	normals:   [][3][3]f32,
	allocator: type_of(context.allocator),
}

tri_buffer_destroy :: proc(tb: ^Tri_Buffer) {
	if tb == nil || tb.allocator.procedure == nil {
		return
	}
	delete(tb.tris, tb.allocator)
	delete(tb.normals, tb.allocator)
	tb^ = {}
}

tess_parameter :: proc(lo, hi: f64, i, count: int) -> f64 {
	if i == count {
		return hi
	}
	return lo + (hi - lo) * (f64(i) / f64(count))
}

tess_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

chord_exceeds_tol :: proc(a, b, mid: [3]f64, tol: f64) -> bool {
	delta := mid - (a * 0.5 + b * 0.5)
	return tess_dot(delta, delta) > tol * tol
}

Tess_Vertex :: struct {
	pos, normal: [3]f64,
}

tess_vertex :: proc(s: ^Surface, u, v: f64) -> (vertex: Tess_Vertex, err: Basis_Error) {
	sample := surface_eval_sample(s, u, v) or_return
	if !sample.has_norm || !(abs(tess_dot(sample.normal, sample.normal) - 1) < 1e-10) {
		return {}, .Degenerate_Span
	}
	for x in sample.pos {
		if !(abs(x) <= f64(max(f32))) {
			return {}, .Degenerate_Span
		}
	}
	return {sample.pos, sample.normal}, .None
}

Tess_Quad :: [4]Tess_Vertex

tess_create_buffer :: proc(cells: int, allocator := context.allocator) -> Tri_Buffer {
	return {
		tris      = make([][3][3]f32, 2 * cells, allocator),
		normals   = make([][3][3]f32, 2 * cells, allocator),
		allocator = allocator,
	}
}

tess_write_quad :: proc(tb: ^Tri_Buffer, cell: int, q: Tess_Quad) {
	// Counterclockwise in UV, consistent with du cross dv.
	indices := [2][3]int{{0, 1, 2}, {0, 2, 3}}
	for tri, i in indices {
		for corner, j in tri {
			for d in 0 ..< 3 {
				tb.tris[2 * cell + i][j][d] = f32(q[corner].pos[d])
				tb.normals[2 * cell + i][j][d] = f32(q[corner].normal[d])
			}
		}
	}
}

validate_tess_grid :: proc(s: ^Surface, nu, nv: int) -> Basis_Error {
	if s == nil || nu < 1 || nv < 1 || nu > max(int) / size_of(Tess_Quad) / nv {
		return .Invalid_Knots
	}
	validate_knot_axis(s.knots_u, s.deg_u, s.nu) or_return
	validate_knot_axis(s.knots_v, s.deg_v, s.nv) or_return
	if s.nu > max(int) / s.nv || len(s.ctrl) != s.nu * s.nv ||
	   (len(s.weights) != 0 && len(s.weights) != len(s.ctrl)) {
		return .Invalid_Knots
	}
	return .None
}

// Reuse the previous U row in place. Each grid point is evaluated once.
surface_tessellate_grid :: proc(
	s: ^Surface,
	segs_u, segs_v: int,
	allocator := context.allocator,
) -> (Tri_Buffer, Basis_Error) {
	err := validate_tess_grid(s, segs_u, segs_v)
	if err != .None {
		return {}, err
	}
	tb := tess_create_buffer(segs_u * segs_v, allocator)
	row := make([]Tess_Vertex, segs_v + 1, allocator)
	defer delete(row, allocator)
	for i in 0 ..= segs_u {
		u := tess_parameter(s.knots_u[s.deg_u], s.knots_u[s.nu], i, segs_u)
		prev: Tess_Vertex
		for j in 0 ..= segs_v {
			v := tess_parameter(s.knots_v[s.deg_v], s.knots_v[s.nv], j, segs_v)
			pt, sample_err := tess_vertex(s, u, v)
			if sample_err != .None {
				tri_buffer_destroy(&tb)
				return {}, sample_err
			}
			if i > 0 && j > 0 {
				cell := (i - 1) * segs_v + j - 1
				tess_write_quad(&tb, cell, {prev, row[j - 1], pt, row[j]})
			}
			prev = row[j]
			row[j] = pt
		}
	}
	return tb, .None
}

tess_refine_cell :: proc(
	s: ^Surface,
	u0, u1, v0, v1: f64,
	q: Tess_Quad,
	tol: f64,
	depth: int,
	leaves: ^[dynamic]Tess_Quad,
) -> Basis_Error {
	um, vm := (u0 + u1) * 0.5, (v0 + v1) * 0.5
	if depth > 0 && u0 < um && um < u1 && v0 < vm && vm < v1 {
		mid := tess_vertex(s, um, vm) or_return
		edges: Tess_Quad
		edges[0] = tess_vertex(s, um, v0) or_return
		edges[1] = tess_vertex(s, u1, vm) or_return
		edges[2] = tess_vertex(s, um, v1) or_return
		edges[3] = tess_vertex(s, u0, vm) or_return

		// Check the actual triangle diagonal and each boundary chord.
		// Also refine when a sampled normal turns over 15 degrees from center.
		COS_LIMIT :: 0.9659258262890683
		split := chord_exceeds_tol(q[0].pos, q[2].pos, mid.pos, tol)
		for a, i in q {
			b := q[(i + 1) % 4]
			if chord_exceeds_tol(a.pos, b.pos, edges[i].pos, tol) ||
			   tess_dot(a.normal, mid.normal) < COS_LIMIT ||
			   tess_dot(edges[i].normal, mid.normal) < COS_LIMIT {
				split = true
				break
			}
		}
		if split {
			d := depth - 1
			tess_refine_cell(s, u0, um, v0, vm, {q[0], edges[0], mid, edges[3]}, tol, d, leaves) or_return
			tess_refine_cell(s, um, u1, v0, vm, {edges[0], q[1], edges[1], mid}, tol, d, leaves) or_return
			tess_refine_cell(s, um, u1, vm, v1, {mid, edges[1], q[2], edges[2]}, tol, d, leaves) or_return
			return tess_refine_cell(s, u0, um, vm, v1, {edges[3], mid, edges[2], q[3]}, tol, d, leaves)
		}
	}
	append(leaves, q)
	return .None
}

// Independent midpoint splits can leave T-junctions across unequal leaf depths.
// The tolerance controls sampled deviations. The depth limit takes precedence.
surface_tessellate_adaptive :: proc(
	s: ^Surface,
	chordal_tol_mm: f64,
	max_depth := 6,
	min_u := 4,
	min_v := 4,
	allocator := context.allocator,
) -> (tb: Tri_Buffer, err: Basis_Error) {
	validate_tess_grid(s, min_u, min_v) or_return
	if max_depth < 0 || !(chordal_tol_mm > 0 && chordal_tol_mm <= max(f64)) {
		return {}, .Invalid_Knots
	}
	leaves := make([dynamic]Tess_Quad, 0, min_u * min_v, allocator)
	defer delete(leaves)
	for i in 0 ..< min_u {
		u0 := tess_parameter(s.knots_u[s.deg_u], s.knots_u[s.nu], i, min_u)
		u1 := tess_parameter(s.knots_u[s.deg_u], s.knots_u[s.nu], i + 1, min_u)
		for j in 0 ..< min_v {
			v0 := tess_parameter(s.knots_v[s.deg_v], s.knots_v[s.nv], j, min_v)
			v1 := tess_parameter(s.knots_v[s.deg_v], s.knots_v[s.nv], j + 1, min_v)
			q: Tess_Quad
			q[0] = tess_vertex(s, u0, v0) or_return
			q[1] = tess_vertex(s, u1, v0) or_return
			q[2] = tess_vertex(s, u1, v1) or_return
			q[3] = tess_vertex(s, u0, v1) or_return
			tess_refine_cell(s, u0, u1, v0, v1, q, chordal_tol_mm, max_depth, &leaves) or_return
		}
	}
	tb = tess_create_buffer(len(leaves), allocator)
	for q, i in leaves {
		tess_write_quad(&tb, i, q)
	}
	return
}

tess_curve_point :: proc(c: ^Curve, u: f64) -> (pt: [3]f64, err: Basis_Error) {
	pt = curve_eval(c, u) or_return
	for x in pt {
		if !(abs(x) <= max(f64)) {
			return {}, .Degenerate_Span
		}
	}
	return
}

tess_curve_interval :: proc(
	c: ^Curve,
	u0, u1: f64,
	a, b: [3]f64,
	tol: f64,
	depth: int,
	points: ^[dynamic][3]f64,
) -> Basis_Error {
	um := (u0 + u1) * 0.5
	if depth > 0 && u0 < um && um < u1 {
		mid := tess_curve_point(c, um) or_return
		if chord_exceeds_tol(a, b, mid, tol) {
			tess_curve_interval(c, u0, um, a, mid, tol, depth - 1, points) or_return
			return tess_curve_interval(c, um, u1, mid, b, tol, depth - 1, points)
		}
	}
	append(points, b)
	return .None
}

// The caller frees the returned slice with delete(points, allocator).
curve_tessellate_adaptive :: proc(
	c: ^Curve,
	chordal_tol_mm: f64,
	max_depth := 7,
	min_segs := 4,
	allocator := context.allocator,
) -> (result: [][3]f64, err: Basis_Error) {
	validate_curve_data(c) or_return
	if min_segs < 1 || min_segs >= max(int) / size_of([3]f64) || max_depth < 0 ||
	   !(chordal_tol_mm > 0 && chordal_tol_mm <= max(f64)) {
		return nil, .Invalid_Knots
	}
	lo, hi := c.knots[c.degree], c.knots[len(c.ctrl)]
	points := make([dynamic][3]f64, 0, min_segs + 1, allocator)
	defer delete(points)
	u0 := lo
	a := tess_curve_point(c, u0) or_return
	append(&points, a)
	for i in 1 ..= min_segs {
		u1 := tess_parameter(lo, hi, i, min_segs)
		b := tess_curve_point(c, u1) or_return
		tess_curve_interval(c, u0, u1, a, b, chordal_tol_mm, max_depth, &points) or_return
		u0, a = u1, b
	}
	result = make([][3]f64, len(points), allocator)
	copy(result, points[:])
	return
}
