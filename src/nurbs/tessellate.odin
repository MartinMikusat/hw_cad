package nurbs

import "core:math"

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

// Called once per grid sample and per adaptive mid-cell, so it must never pay call overhead.
tess_parameter :: #force_inline proc(lo, hi: f64, i, count: int) -> f64 {
	if i == count {
		return hi
	}
	return lo + (hi - lo) * (f64(i) / f64(count))
}

abs_sqrt_f64 :: #force_inline proc(x: f64) -> f64 {
	return math.sqrt(x)
}

// Three multiplies and two adds, called per cross product and per normal test: a real call here
// showed up as 23 self samples in the `step_tess_sweep` profile, so force it into its callers.
tess_dot :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

chord_exceeds_tol :: #force_inline proc(a, b, mid: [3]f64, tol: f64) -> bool {
	delta := mid - (a * 0.5 + b * 0.5)
	return tess_dot(delta, delta) > tol * tol
}

// `tol * tol` must stay finite: a tol above sqrt(F64_MAX) squares to +Inf and would
// silently disable all refinement (every chord test becomes false).
chord_tol_valid :: #force_inline proc(tol: f64) -> bool {
	return tol > 0 && tol <= abs_sqrt_f64(math.F64_MAX)
}

Tess_Vertex :: struct {
	pos, normal: [3]f64,
}

tess_vertex :: proc(s: ^Surface, u, v: f64) -> (vertex: Tess_Vertex, err: Basis_Error) {
	sample := surface_eval_sample(s, u, v) or_return
	if !sample.has_norm || !(abs(tess_dot(sample.normal, sample.normal) - 1) < 1e-10) {
		// Recover limiting normal near collapsed spherical poles by nudging slightly into domain.
		umin := s.knots_u[s.deg_u]
		umax := s.knots_u[s.nu]
		vmin := s.knots_v[s.deg_v]
		vmax := s.knots_v[s.nv]
		eu := (umax - umin) * 1e-4
		ev := (vmax - vmin) * 1e-4
		uc := (umin + umax) * 0.5
		vc := (vmin + vmax) * 0.5
		un := u + eu if u < uc else u - eu
		vn := v + ev if v < vc else v - ev
		lim, lerr := surface_eval_sample(s, un, vn)
		if lerr != .None || !lim.has_norm || !(abs(tess_dot(lim.normal, lim.normal) - 1) < 1e-10) {
			return {}, .Degenerate_Span
		}
		sample.normal = lim.normal
	}
	for x in sample.pos {
		if !(abs(x) <= f64(max(f32))) {
			return {}, .Degenerate_Span
		}
	}
	return {sample.pos, sample.normal}, .None
}

Tess_Quad :: [4]Tess_Vertex

// Hard cap on generated grid cells (2 triangles each) so a huge segs_u*segs_v request
// fails as a typed error instead of a multi-GB allocation panic.
MAX_TESS_CELLS :: 1 << 20

// Constant corner table: two counterclockwise triangles in UV order (du x dv consistent).
tess_quad_tris :: [2][3]int{{0, 1, 2}, {0, 2, 3}}

// Rejects NaN/Inf and magnitudes that would overflow when narrowed to f32,
// mirroring the guards in tess_vertex and tess_curve_point.
tess_vertex_representable :: #force_inline proc(v: Tess_Vertex) -> bool {
	limit := f64(max(f32))
	for x in v.pos {
		if !(abs(x) <= limit) {
			return false
		}
	}
	for x in v.normal {
		if !(abs(x) <= limit) {
			return false
		}
	}
	return true
}

tess_create_buffer :: proc(cells: int, allocator := context.allocator) -> Tri_Buffer {
	return {
		tris      = make([][3][3]f32, 2 * cells, allocator),
		normals   = make([][3][3]f32, 2 * cells, allocator),
		allocator = allocator,
	}
}

// One call per emitted cell; the body is a 2x3x3 store block, cheaper inline than as a call.
tess_write_quad :: #force_inline proc(tb: ^Tri_Buffer, cell: int, q: Tess_Quad) {
	// Counterclockwise in UV, consistent with du cross dv.
	for tri, i in tess_quad_tris {
		for corner, j in tri {
			for d in 0 ..< 3 {
				tb.tris[2 * cell + i][j][d] = f32(q[corner].pos[d])
				tb.normals[2 * cell + i][j][d] = f32(q[corner].normal[d])
			}
		}
	}
}

validate_tess_grid :: proc(s: ^Surface, nu, nv: int) -> Basis_Error {
	if s == nil || nu < 1 || nv < 1 || nu > max(int) / size_of(Tess_Quad) / nv ||
	   nu > MAX_TESS_CELLS / nv {
		return .Invalid_Knots
	}
	validate_knot_axis(s.knots_u, s.deg_u, s.nu) or_return
	validate_knot_axis(s.knots_v, s.deg_v, s.nv) or_return
	if s.nu > max(int) / s.nv || len(s.ctrl) != s.nu * s.nv ||
	   (len(s.weights) != 0 && len(s.weights) != len(s.ctrl)) {
		return .Invalid_Knots
	}
	// Control points and weights feed the rational sum directly, so non-finite data (or a
	// non-positive weight, which can zero the denominator) is rejected before any allocation.
	for c in s.ctrl {
		for d in 0 ..< 3 {
			if !(abs(c[d]) <= max(f64)) {
				return .Invalid_Knots
			}
		}
	}
	for w in s.weights {
		if !(w > 0) || !(abs(w) <= max(f64)) {
			return .Invalid_Knots
		}
	}
	return .None
}

// Precompute U and V basis/derivative tables once per axis so a (segs_u+1)x(segs_v+1)
// grid runs (segs_u+1)+(segs_v+1) basis calls instead of 2*(segs_u+1)*(segs_v+1).
surface_tessellate_grid :: proc(
	s: ^Surface,
	segs_u, segs_v: int,
	allocator := context.allocator,
) -> (Tri_Buffer, Basis_Error) {
	err := validate_tess_grid(s, segs_u, segs_v)
	if err != .None {
		return {}, err
	}
	// Only rows 0 (value) and 1 (first derivative) are ever read from a sample, so the
	// tables store 2 rows instead of MAX_DERIV+1 and share one full-rank scratch buffer.
	Axis_Sample :: struct {
		spn:  int,
		ders: [2][MAX_DEGREE + 1]f64,
	}
	u_tabs := make([]Axis_Sample, segs_u + 1, context.temp_allocator)
	v_tabs := make([]Axis_Sample, segs_v + 1, context.temp_allocator)
	// `validate_tess_grid` already ran `validate_knot_axis` on both axes (degree in
	// [0, MAX_DEGREE], finite non-decreasing knots, len >= 2*degree + 2), so the unchecked
	// kernel is safe: it writes rows 0..=min(1, degree) and columns 0..=degree outright, and
	// `basis_derivs`'s 408-byte `= {}` per sample is not needed. Degree-0 axes have no
	// derivative row, so it is zeroed once instead of leaving a `---` row to be read.
	ders_full: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	umin, umax := s.knots_u[s.deg_u], s.knots_u[s.nu]
	vmin, vmax := s.knots_v[s.deg_v], s.knots_v[s.nv]
	for i in 0 ..= segs_u {
		u := tess_parameter(umin, umax, i, segs_u)
		// The only precondition `basis_derivs` still checked here: a non-finite parameter
		// (umax - umin overflowing to +Inf) must stay a typed error, not a silent sample.
		if !(abs(u) <= math.F64_MAX) { return {}, .Invalid_Knots }
		spn, berr := basis_derivs_unchecked(s.knots_u, s.deg_u, u, 1, &ders_full)
		if berr != .None { return {}, berr }
		if s.deg_u < 1 { ders_full[1] = {} }
		u_tabs[i].spn = spn
		u_tabs[i].ders[0] = ders_full[0]
		u_tabs[i].ders[1] = ders_full[1]
	}
	for j in 0 ..= segs_v {
		v := tess_parameter(vmin, vmax, j, segs_v)
		if !(abs(v) <= math.F64_MAX) { return {}, .Invalid_Knots }
		spn, berr := basis_derivs_unchecked(s.knots_v, s.deg_v, v, 1, &ders_full)
		if berr != .None { return {}, berr }
		if s.deg_v < 1 { ders_full[1] = {} }
		v_tabs[j].spn = spn
		v_tabs[j].ders[0] = ders_full[0]
		v_tabs[j].ders[1] = ders_full[1]
	}

	tb := tess_create_buffer(segs_u * segs_v, allocator)
	row := make([]Tess_Vertex, segs_v + 1, context.temp_allocator)
	rational := len(s.weights) == len(s.ctrl)
	for i in 0 ..= segs_u {
		ut := &u_tabs[i]
		prev: Tess_Vertex
		for j in 0 ..= segs_v {
			vt := &v_tabs[j]
			a00, a10, a01: [3]f64
			w00, w10, w01: f64
			// The rational/polynomial split is loop invariant per call: keep the polynomial
			// path free of the per-control-point multiply by 1.0.
			if rational {
				for bi in 0 ..= s.deg_u {
					iu := ut.spn - s.deg_u + bi
					nu0 := ut.ders[0][bi]
					nu1 := ut.ders[1][bi]
					crow := iu * s.nv
					for bj in 0 ..= s.deg_v {
						iv := vt.spn - s.deg_v + bj
						idx := crow + iv
						pt_c := s.ctrl[idx]
						w := s.weights[idx]
						c00 := nu0 * vt.ders[0][bj] * w
						c10 := nu1 * vt.ders[0][bj] * w
						c01 := nu0 * vt.ders[1][bj] * w
						a00[0] += c00 * pt_c[0]; a00[1] += c00 * pt_c[1]; a00[2] += c00 * pt_c[2]; w00 += c00
						a10[0] += c10 * pt_c[0]; a10[1] += c10 * pt_c[1]; a10[2] += c10 * pt_c[2]; w10 += c10
						a01[0] += c01 * pt_c[0]; a01[1] += c01 * pt_c[1]; a01[2] += c01 * pt_c[2]; w01 += c01
					}
				}
			} else {
				for bi in 0 ..= s.deg_u {
					iu := ut.spn - s.deg_u + bi
					nu0 := ut.ders[0][bi]
					nu1 := ut.ders[1][bi]
					crow := iu * s.nv
					for bj in 0 ..= s.deg_v {
						pt_c := s.ctrl[crow + vt.spn - s.deg_v + bj]
						c00 := nu0 * vt.ders[0][bj]
						c10 := nu1 * vt.ders[0][bj]
						c01 := nu0 * vt.ders[1][bj]
						a00[0] += c00 * pt_c[0]; a00[1] += c00 * pt_c[1]; a00[2] += c00 * pt_c[2]; w00 += c00
						a10[0] += c10 * pt_c[0]; a10[1] += c10 * pt_c[1]; a10[2] += c10 * pt_c[2]; w10 += c10
						a01[0] += c01 * pt_c[0]; a01[1] += c01 * pt_c[1]; a01[2] += c01 * pt_c[2]; w01 += c01
					}
				}
			}
			if abs(w00) < 1e-24 {
				tri_buffer_destroy(&tb)
				return {}, .Degenerate_Span
			}
			inv := 1.0 / w00
			pos := [3]f64{a00[0] * inv, a00[1] * inv, a00[2] * inv}
			du := [3]f64{(a10[0] - w10 * pos[0]) * inv, (a10[1] - w10 * pos[1]) * inv, (a10[2] - w10 * pos[2]) * inv}
			dv := [3]f64{(a01[0] - w01 * pos[0]) * inv, (a01[1] - w01 * pos[1]) * inv, (a01[2] - w01 * pos[2]) * inv}
			cr := [3]f64{du[1] * dv[2] - du[2] * dv[1], du[2] * dv[0] - du[0] * dv[2], du[0] * dv[1] - du[1] * dv[0]}
			nlen := tess_dot(cr, cr)
			var_pt: Tess_Vertex
			if nlen > 1e-36 {
				il := 1.0 / abs_sqrt_f64(nlen)
				var_pt = {pos, {cr[0] * il, cr[1] * il, cr[2] * il}}
			} else {
				u := tess_parameter(umin, umax, i, segs_u)
				v := tess_parameter(vmin, vmax, j, segs_v)
				sample_err: Basis_Error
				var_pt, sample_err = tess_vertex(s, u, v)
				if sample_err != .None {
					tri_buffer_destroy(&tb)
					return {}, sample_err
				}
			}
			// Same finite/f32-representable contract the adaptive path gets from tess_vertex.
			if !tess_vertex_representable(var_pt) {
				tri_buffer_destroy(&tb)
				return {}, .Degenerate_Span
			}
			if i > 0 && j > 0 {
				cell := (i - 1) * segs_v + j - 1
				tess_write_quad(&tb, cell, {prev, row[j - 1], var_pt, row[j]})
			}
			prev = row[j]
			row[j] = var_pt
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
	if max_depth < 0 || !chord_tol_valid(chordal_tol_mm) {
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
		q1 := tess_curve_point(c, u0 + (u1 - u0) * 0.25) or_return
		q3 := tess_curve_point(c, u0 + (u1 - u0) * 0.75) or_return
		// Test midpoint and both quarter points so S-curve inflections (zero midpoint sagitta) still refine.
		if chord_exceeds_tol(a, b, mid, tol) ||
		   chord_exceeds_tol(a, mid, q1, tol) ||
		   chord_exceeds_tol(mid, b, q3, tol) {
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
	   !chord_tol_valid(chordal_tol_mm) {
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
