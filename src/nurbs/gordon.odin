package nurbs

import la "core:math/linalg"
import "core:mem"

// A10.3. Row j runs along U at v_params[j]. Column i runs along V at u_params[i].
Gordon_Grid :: struct {
	u_curves: []Curve,
	v_curves: []Curve,
	u_params: []f64,
	v_params: []f64,
	tol:      f64,
}

Gordon_Surface :: struct {
	surf_u:    Surface,
	surf_v:    Surface, // Local axes are (v, u).
	tensor:    Surface,
	allocator: mem.Allocator,
}

@(private = "file")
gordon_check_axis :: proc(curves: []Curve, params: []f64) -> Error {
	if len(curves) < 2 || len(params) != len(curves) {
		return .Invalid_Knots
	}
	for t, i in params {
		if !(t >= 0 && t <= 1) || (i > 0 && t <= params[i - 1]) {
			return .Invalid_Knots
		}
	}
	for &c in curves {
		validate_curve_data(&c) or_return
	}
	return .None
}

gordon_check_compatibility :: proc(g: ^Gordon_Grid) -> Error {
	if g == nil {
		return .Invalid_Knots
	}
	gordon_check_axis(g.u_curves, g.v_params) or_return
	gordon_check_axis(g.v_curves, g.u_params) or_return
	tol := 1e-4 if g.tol <= 0 else g.tol
	for u, i in g.u_params {
		for v, j in g.v_params {
			a := curve_eval(&g.u_curves[j], u) or_return
			b := curve_eval(&g.v_curves[i], v) or_return
			if !(la.length(a - b) <= tol) {
				return .Invalid_Knots
			}
		}
	}
	return .None
}

gordon_destroy :: proc(gs: ^Gordon_Surface) {
	if gs == nil {
		return
	}
	surface_destroy(&gs.surf_u)
	surface_destroy(&gs.surf_v)
	surface_destroy(&gs.tensor)
	gs^ = {}
}

// A linear skin retains the harmonized profiles verbatim at its knots.
// Replace the chord-length axis with the network's interpolation axis.
@(private = "file")
gordon_skin :: proc(
	rows: []Curve, degree: int, allocator: mem.Allocator,
) -> (Surface, Error) {
	s := surface_skin_curves(rows, 1, allocator) or_return
	// A common denominator lets the transverse spline blend Euclidean
	// points exactly. Independent weight scales cancel within each row.
	if len(s.weights) > 0 {
		for j := s.nv - 1; j >= 0; j -= 1 {
			scale := s.weights[j]
			for i in 0 ..< s.nu {
				k := i*s.nv + j
				w := s.weights[i*s.nv] / s.weights[0]
				if abs(s.weights[k]/scale - w) > 1e-12 * w {
					surface_destroy(&s)
					return {}, .Degenerate_Span
				}
				s.weights[k] = w
			}
		}
	}
	delete(s.knots_v, allocator)
	s.deg_v = degree
	s.knots_v = make([]f64, s.nv + degree + 1, allocator)
	return s, .None
}

// A9.4 with prescribed stations. Factor the banded collocation matrix
// once per axis and apply it to both the skin and the intersection grid.
@(private = "file")
gordon_fit_axis :: proc(
	skin, tensor: ^Surface, params: []f64, along_u: bool,
) -> Error {
	n, p, a := skin.nv, skin.deg_v, skin.allocator
	knots := skin.knots_v
	for j in 1 ..< n - p {
		sum := 0.0
		for k in j ..< j + p {
			sum += params[k]
		}
		knots[j + p] = sum / f64(p)
	}
	for j in n ..< len(knots) {
		knots[j] = 1
	}
	if along_u {
		copy(tensor.knots_u, knots)
	} else {
		copy(tensor.knots_v, knots)
	}

	width := 2*p + 1
	lu := make([]f64, n*width, a)
	defer delete(lu, a)
	values: [MAX_DEGREE + 1]f64
	for t, i in params {
		span := basis_eval(knots, p, t, values[:]) or_return
		if span < i || span > i + p {
			return .Degenerate_Span
		}
		copy(lu[i*width + span - i:][:p + 1], values[:p + 1])
	}
	for k in 0 ..< n {
		diag := k*width + p
		if !(lu[diag] > 1e-14) {
			return .Degenerate_Span
		}
		stop := min(n, k + p + 1)
		for i in k + 1 ..< stop {
			entry := i*width + p + k - i
			lu[entry] /= lu[diag]
			for j in k + 1 ..< stop {
				lu[entry + j - k] -= lu[entry] * lu[diag + j - k]
			}
		}
	}
	for net in ([2]^Surface{skin, tensor}) {
		step, stride := 1, n
		if net == tensor && along_u {
			step, stride = tensor.nv, 1
		}
		for line in 0 ..< len(net.ctrl)/n {
			row := net.ctrl[line*stride:]
			for i in 0 ..< n {
				for j in max(0, i - p) ..< i {
					row[i*step] -= lu[i*width + p + j - i] * row[j*step]
				}
			}
			for i := n - 1; i >= 0; i -= 1 {
				diag := i*width + p
				for j in i + 1 ..< min(n, i + p + 1) {
					row[i*step] -= lu[diag + j - i] * row[j*step]
				}
				row[i*step] /= lu[diag]
			}
		}
	}
	return .None
}

gordon_build :: proc(
	g: ^Gordon_Grid, deg_u, deg_v: int, allocator := context.allocator,
) -> (gs: Gordon_Surface, err: Error) {
	gordon_check_compatibility(g) or_return
	nu, nv := len(g.u_params), len(g.v_params)
	p, q := min(deg_u, nu - 1), min(deg_v, nv - 1)
	if p < 1 || q < 1 || p > MAX_DEGREE || q > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	work := Gordon_Surface{allocator = allocator}
	defer {
		if err != .None {
			gordon_destroy(&work)
		}
	}
	work.surf_u = gordon_skin(g.u_curves, q, allocator) or_return
	work.surf_v = gordon_skin(g.v_curves, p, allocator) or_return
	work.tensor = Surface{
		nu = nu, nv = nv, deg_u = p, deg_v = q,
		knots_u = make([]f64, nu + p + 1, allocator),
		knots_v = make([]f64, nv + q + 1, allocator),
		ctrl = make([][3]f64, nu*nv, allocator),
		allocator = allocator,
	}
	for u, i in g.u_params {
		for &c, j in g.u_curves {
			work.tensor.ctrl[i*nv + j] = curve_eval(&c, u) or_return
		}
	}
	gordon_fit_axis(&work.surf_v, &work.tensor, g.u_params, true) or_return
	gordon_fit_axis(&work.surf_u, &work.tensor, g.v_params, false) or_return
	return work, .None
}

gordon_eval :: proc(gs: ^Gordon_Surface, u, v: f64) -> (pt: [3]f64, err: Error) {
	if gs == nil {
		return {}, .Invalid_Knots
	}
	a := surface_eval_sample(&gs.surf_u, u, v) or_return
	// Skinning always puts the profile parameter first, hence (v, u).
	b := surface_eval_sample(&gs.surf_v, v, u) or_return
	c := surface_eval_sample(&gs.tensor, u, v) or_return
	return a.pos + b.pos - c.pos, .None
}
