// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, f5aa90d)
// Source: source/SMLib/src/SmNurbsCrv.cpp and source/SMLib/src/SmNurbsSrf.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import la "core:math/linalg"

// Role: Bounded closest-point queries and distance-based membership tests.
// Wiring: Uses eval.odin and offset.odin with stack storage only.

Curve_Closest :: struct {
	u:         f64,
	point:     [3]f64,
	dist:      f64,
	converged: bool,
}

Surface_Closest :: struct {
	u, v:      f64,
	point:     [3]f64,
	dist:      f64,
	converged: bool,
}

Curve_Pair_Closest :: struct {
	u1, u2:    f64,
	p1, p2:    [3]f64,
	dist:      f64,
	converged: bool,
}

@(private = "file")
project_domain :: proc(knots: []f64, degree, count: int) -> (lo, hi: f64, err: Basis_Error) {
	if degree < 0 || degree > MAX_DEGREE {
		return 0, 0, .Invalid_Degree
	}
	if count <= degree || len(knots) != count + degree + 1 {
		return 0, 0, .Invalid_Knots
	}
	lo, hi = knots[degree], knots[count]
	if !(lo < hi) {
		return 0, 0, .Degenerate_Span
	}
	return lo, hi, .None
}

@(private = "file")
project_curve_domain :: proc(c: ^Curve) -> (lo, hi: f64, err: Basis_Error) {
	if c == nil {
		return 0, 0, .Invalid_Degree
	}
	if len(c.weights) != 0 && len(c.weights) != len(c.ctrl) {
		return 0, 0, .Invalid_Knots
	}
	return project_domain(c.knots, c.degree, len(c.ctrl))
}

@(private = "file")
project_grid :: proc(lo, hi: f64, i, count: int) -> f64 {
	return hi if i == count else lo + (hi - lo) * (f64(i) / f64(count))
}

@(private = "file")
project_active :: proc(x, lo, hi, gradient: f64) -> bool {
	return (x == lo && gradient >= 0) || (x == hi && gradient <= 0)
}

curve_closest_point :: proc(
	c: ^Curve,
	target: [3]f64,
	samples := 32,
	max_iters := 24,
	tol := 1e-9,
) -> (res: Curve_Closest, err: Basis_Error) {
	lo, hi, domain_err := project_curve_domain(c)
	if domain_err != .None {
		return {}, domain_err
	}
	if samples < 1 || max_iters < 0 || !(tol > 0) {
		return {}, .Invalid_Knots
	}
	best: f64
	for i in 0..=samples {
		u := project_grid(lo, hi, i, samples)
		p, eval_err := curve_eval(c, u)
		if eval_err != .None {
			return {}, eval_err
		}
		d := p - target
		d2 := la.dot(d, d)
		if i == 0 || d2 < best {
			res.u, res.point, best = u, p, d2
		}
	}
	for iter in 0..=max_iters {
		p, tangent, accel, eval_err := curve_eval_derivs(c, res.u)
		if eval_err != .None {
			return {}, eval_err
		}
		r := p - target
		g := la.dot(r, tangent)
		speed2 := la.dot(tangent, tangent)
		if best <= tol * tol || project_active(res.u, lo, hi, g) ||
		   (speed2 > 0 && math.abs(g) <= tol * math.sqrt(speed2)) {
			res.converged = true
			break
		}
		if iter == max_iters || speed2 == 0 {
			break
		}
		h := speed2 + la.dot(r, accel)
		step := -g / (h if h > 0 else speed2)
		step = clamp(res.u + step, lo, hi) - res.u
		accepted := false
		for _ in 0..<24 {
			u := clamp(res.u + step, lo, hi)
			if u == res.u {
				break
			}
			q, trial_err := curve_eval(c, u)
			if trial_err != .None {
				return {}, trial_err
			}
			d := q - target
			d2 := la.dot(d, d)
			if d2 <= best {
				res.u, res.point, best = u, q, d2
				accepted = true
				break
			}
			step *= 0.5
		}
		if !accepted {
			break
		}
	}
	res.dist = math.sqrt(best)
	return res, .None
}

// Both two-parameter problems minimize half the squared length of p1 - p2.
// For a curve pair the second Jacobian column and its derivative change sign.
@(private = "file")
Projection_Problem :: struct {
	s:      ^Surface,
	c1, c2: ^Curve,
	target: [3]f64,
	lo, hi: [2]f64,
}

@(private = "file")
project_positions :: proc(
	job: ^Projection_Problem,
	u, v: f64,
) -> (p1, p2: [3]f64, err: Basis_Error) {
	if job.s != nil {
		sample, sample_err := surface_eval_sample(job.s, u, v)
		return sample.pos, job.target, sample_err
	}
	p1, err = curve_eval(job.c1, u)
	if err != .None {
		return {}, {}, err
	}
	p2, err = curve_eval(job.c2, v)
	return p1, p2, err
}

@(private = "file")
project_refine :: proc(
	job: ^Projection_Problem,
	res: ^Curve_Pair_Closest,
	max_iters: int,
	tol: f64,
) -> Basis_Error {
	d := res.p1 - res.p2
	best := la.dot(d, d)
	for iter in 0..=max_iters {
		u, v := res.u1, res.u2
		p, q, du, dv, duu, duv, dvv: [3]f64
		err: Basis_Error
		if job.s != nil {
			p, du, dv, duu, duv, dvv, err = surface_eval_second_derivs(job.s, u, v)
			q = job.target
		} else {
			p, du, duu, err = curve_eval_derivs(job.c1, u)
			if err != .None {
				return err
			}
			q, dv, dvv, err = curve_eval_derivs(job.c2, v)
			dv, dvv = -dv, -dvv
		}
		if err != .None {
			return err
		}
		r := p - q
		gu, gv := la.dot(r, du), la.dot(r, dv)
		e, f, g := la.dot(du, du), la.dot(du, dv), la.dot(dv, dv)
		fix_u := project_active(u, job.lo[0], job.hi[0], gu)
		fix_v := project_active(v, job.lo[1], job.hi[1], gv)
		if best <= tol * tol ||
		   ((fix_u || math.abs(gu) <= tol * math.sqrt(e)) &&
		    (fix_v || math.abs(gv) <= tol * math.sqrt(g))) {
			res.converged = true
			break
		}
		if iter == max_iters {
			break
		}
		a, b, c := e + la.dot(r, duu), f + la.dot(r, duv), g + la.dot(r, dvv)
		if a <= 0 || c <= 0 || a * c <= b * b {
			a, b, c = e, f, g
		}
		// Solve along the free edge at a constrained minimum. A diagonal
		// descent step also handles parallel tangents and singular patches.
		su, sv: f64
		det := a * c - b * b
		if !fix_u && !fix_v && det > 1e-14 * a * c {
			su, sv = (b * gv - c * gu) / det, (b * gu - a * gv) / det
		}
		su = clamp(u + su, job.lo[0], job.hi[0]) - u
		sv = clamp(v + sv, job.lo[1], job.hi[1]) - v
		if gu * su + gv * sv >= 0 {
			if !fix_u && a > 0 {
				su = clamp(u - gu / a, job.lo[0], job.hi[0]) - u
			}
			if !fix_v && c > 0 {
				sv = clamp(v - gv / c, job.lo[1], job.hi[1]) - v
			}
		}
		accepted := false
		for _ in 0..<24 {
			x := clamp(u + su, job.lo[0], job.hi[0])
			y := clamp(v + sv, job.lo[1], job.hi[1])
			if x == u && y == v {
				break
			}
			p1, p2, trial_err := project_positions(job, x, y)
			if trial_err != .None {
				return trial_err
			}
			delta := p1 - p2
			d2 := la.dot(delta, delta)
			if d2 <= best + 2e-4 * (gu * su + gv * sv) {
				res.u1, res.u2, res.p1, res.p2 = x, y, p1, p2
				best = d2
				accepted = true
				break
			}
			su *= 0.5
			sv *= 0.5
		}
		if !accepted {
			break
		}
	}
	res.dist = math.sqrt(best)
	return .None
}

@(private = "file")
project_seed :: proc(res: ^Curve_Pair_Closest, u, v: f64, p, q: [3]f64, first: bool) {
	d := p - q
	d2 := la.dot(d, d)
	// Keep squared distances until refinement finishes.
	if first || d2 < res.dist {
		res.u1, res.u2, res.p1, res.p2, res.dist = u, v, p, q, d2
	}
}

surface_closest_point :: proc(
	s: ^Surface,
	target: [3]f64,
	grid_u := 12,
	grid_v := 12,
	max_iters := 24,
	tol := 1e-8,
) -> (res: Surface_Closest, err: Basis_Error) {
	if s == nil {
		return {}, .Invalid_Degree
	}
	if grid_u < 1 || grid_v < 1 || max_iters < 0 || !(tol > 0) ||
	   (len(s.weights) != 0 && len(s.weights) != len(s.ctrl)) {
		return {}, .Invalid_Knots
	}
	job := Projection_Problem{s = s, target = target}
	job.lo[0], job.hi[0], err = project_domain(s.knots_u, s.deg_u, s.nu)
	if err != .None {
		return {}, err
	}
	job.lo[1], job.hi[1], err = project_domain(s.knots_v, s.deg_v, s.nv)
	if err != .None {
		return {}, err
	}
	best: Curve_Pair_Closest
	for i in 0..=grid_u {
		u := project_grid(job.lo[0], job.hi[0], i, grid_u)
		for j in 0..=grid_v {
			v := project_grid(job.lo[1], job.hi[1], j, grid_v)
			sample, eval_err := surface_eval_sample(s, u, v)
			if eval_err != .None {
				return {}, eval_err
			}
			project_seed(&best, u, v, sample.pos, target, i == 0 && j == 0)
		}
	}
	err = project_refine(&job, &best, max_iters, tol)
	if err != .None {
		return {}, err
	}
	return {best.u1, best.u2, best.p1, best.dist, best.converged}, .None
}

curve_curve_closest_points :: proc(
	c1, c2: ^Curve,
	samples := 24,
	max_iters := 24,
	tol := 1e-8,
) -> (res: Curve_Pair_Closest, err: Basis_Error) {
	if samples < 1 || max_iters < 0 || !(tol > 0) {
		return {}, .Invalid_Knots
	}
	job := Projection_Problem{c1 = c1, c2 = c2}
	job.lo[0], job.hi[0], err = project_curve_domain(c1)
	if err != .None {
		return {}, err
	}
	job.lo[1], job.hi[1], err = project_curve_domain(c2)
	if err != .None {
		return {}, err
	}
	for i in 0..=samples {
		u := project_grid(job.lo[0], job.hi[0], i, samples)
		p, first_err := curve_eval(c1, u)
		if first_err != .None {
			return {}, first_err
		}
		for j in 0..=samples {
			v := project_grid(job.lo[1], job.hi[1], j, samples)
			q, second_err := curve_eval(c2, v)
			if second_err != .None {
				return {}, second_err
			}
			project_seed(&res, u, v, p, q, i == 0 && j == 0)
		}
	}
	err = project_refine(&job, &res, max_iters, tol)
	if err != .None {
		return {}, err
	}
	return res, .None
}

point_on_curve :: proc(
	c: ^Curve,
	target: [3]f64,
	tol := 1e-5,
) -> (on: bool, u: f64, dist: f64, err: Basis_Error) {
	if !(tol >= 0) {
		return false, 0, 0, .Invalid_Knots
	}
	res, query_err := curve_closest_point(c, target, tol = min(1e-9, max(1e-15, tol * 0.01)))
	return query_err == .None && res.dist <= tol, res.u, res.dist, query_err
}

point_on_surface :: proc(
	s: ^Surface,
	target: [3]f64,
	tol := 1e-5,
) -> (on: bool, u, v: f64, dist: f64, err: Basis_Error) {
	if !(tol >= 0) {
		return false, 0, 0, 0, .Invalid_Knots
	}
	res, query_err := surface_closest_point(s, target, tol = min(1e-8, max(1e-15, tol * 0.01)))
	return query_err == .None && res.dist <= tol, res.u, res.v, res.dist, query_err
}
