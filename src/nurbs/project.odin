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
project_is_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
project_vec_finite :: proc(v: [3]f64) -> bool {
	return project_is_finite(v[0]) && project_is_finite(v[1]) && project_is_finite(v[2])
}

// Knots must be finite and non-decreasing; a NaN knot would silently stall the
// span walk and an inverted pair makes the sampled domain meaningless.
@(private = "file")
project_knots_valid :: proc(knots: []f64) -> bool {
	for k, i in knots {
		if !project_is_finite(k) {
			return false
		}
		if i > 0 && k < knots[i - 1] {
			return false
		}
	}
	return true
}

@(private = "file")
project_ctrl_valid :: proc(ctrl: [][3]f64) -> bool {
	for p in ctrl {
		if !project_vec_finite(p) {
			return false
		}
	}
	return true
}

// Rational weights must be finite and strictly positive: w <= 0 flips the
// homogeneous denominator sign and w == 0 collapses the evaluation to NaN.
@(private = "file")
project_weights_valid :: proc(weights: []f64) -> bool {
	for w in weights {
		if !project_is_finite(w) || !(w > 0) {
			return false
		}
	}
	return true
}

@(private = "file")
project_domain :: proc(knots: []f64, degree, count: int) -> (lo, hi: f64, err: Basis_Error) {
	if degree < 0 || degree > MAX_DEGREE {
		return 0, 0, .Invalid_Degree
	}
	if count <= degree || len(knots) != count + degree + 1 {
		return 0, 0, .Invalid_Knots
	}
	if !project_knots_valid(knots) {
		return 0, 0, .Invalid_Knots
	}
	lo, hi = knots[degree], knots[count]
	if !project_is_finite(lo) || !project_is_finite(hi) {
		return 0, 0, .Invalid_Knots
	}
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
	if !project_ctrl_valid(c.ctrl) || !project_weights_valid(c.weights) {
		return 0, 0, .Invalid_Knots
	}
	return project_domain(c.knots, c.degree, len(c.ctrl))
}

// Validates a whole patch exactly once and reports its parameter domain.
// Once this returns .None every sample taken by the closest-point solvers may use
// `surface_eval_sample_unchecked`: the nil/degree/length/`knots_sane` sweep that
// `surface_eval_sample` repeats on every single call is already paid here, so the
// seed grid (13x13) and each Newton trial step no longer rescan the knot vectors.
@(private = "file")
project_surface_domain :: proc(s: ^Surface) -> (lo, hi: [2]f64, err: Basis_Error) {
	if s == nil || s.deg_u < 0 || s.deg_u > MAX_DEGREE || s.deg_v < 0 || s.deg_v > MAX_DEGREE {
		return {}, {}, .Invalid_Degree
	}
	// Bound each axis count by the control net before forming `nu * nv`, so the
	// product can never wrap into a plausible-looking length.
	if s.nu <= s.deg_u || s.nv <= s.deg_v || s.nu > len(s.ctrl) || s.nv > len(s.ctrl) ||
	   len(s.ctrl) != s.nu * s.nv ||
	   (len(s.weights) != 0 && len(s.weights) != len(s.ctrl)) {
		return {}, {}, .Invalid_Knots
	}
	if axis_err := validate_knot_axis(s.knots_u, s.deg_u, s.nu); axis_err != .None {
		return {}, {}, axis_err
	}
	if axis_err := validate_knot_axis(s.knots_v, s.deg_v, s.nv); axis_err != .None {
		return {}, {}, axis_err
	}
	// `validate_knot_axis` already enforces the finiteness and non-decreasing
	// contract the unchecked kernels rely on, so no separate `knots_sane` pass
	// is needed for either axis here.
	if !project_ctrl_valid(s.ctrl) || !project_weights_valid(s.weights) {
		return {}, {}, .Invalid_Knots
	}
	return {s.knots_u[s.deg_u], s.knots_v[s.deg_v]}, {s.knots_u[s.nu], s.knots_v[s.nv]}, .None
}

@(private = "file")
project_grid :: proc(lo, hi: f64, i, count: int) -> f64 {
	return hi if i == count else lo + (hi - lo) * (f64(i) / f64(count))
}

@(private = "file")
project_active :: proc(x, lo, hi, gradient: f64) -> bool {
	if !project_is_finite(gradient) {
		return false
	}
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
	if samples < 1 || max_iters < 0 {
		return {}, .Invalid_Knots
	}
	if !project_vec_finite(target) {
		return {}, .Invalid_Knots
	}
	if !project_is_finite(tol) || !(tol > 0) {
		return {}, .Invalid_Knots
	}
	best: f64
	// Seed the scan with squared distances: `sqrt` is only needed for the reported
	// distance, so the sample loop compares `d2` directly against the best `d2`.
	for i in 0..=samples {
		u := project_grid(lo, hi, i, samples)
		p, eval_err := curve_eval(c, u)
		if eval_err != .None {
			return {}, eval_err
		}
		d := p - target
		d2 := la.dot(d, d)
		if !project_is_finite(d2) {
			return {}, .Invalid_Knots
		}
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
		// A non-finite gradient or speed cannot drive Newton: stop unrefined
		// rather than report a bogus minimum.
		if !project_is_finite(g) || !project_is_finite(speed2) {
			break
		}
		// Convergence is decided by stationarity alone. A pure squared-distance
		// test also fired for a coarse grid seed that merely happened to lie close
		// to the target, which returned an unrefined parameter with
		// `converged = true`.
		if project_active(res.u, lo, hi, g) ||
		   (speed2 == 0 || math.abs(g) <= tol * math.sqrt(speed2)) {
			res.converged = true
			break
		}
		if iter == max_iters || speed2 == 0 {
			break
		}
		h := speed2 + la.dot(r, accel)
		step := -g / (h if h > 0 else speed2)
		if !project_is_finite(step) {
			break
		}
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
			if !project_is_finite(d2) {
				break
			}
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
		// The surface was validated once at the solver entry point, so the trial
		// samples of the line search can skip `surface_eval_sample`'s per-call
		// structural/knot checks.
		sample, sample_err := surface_eval_sample_unchecked(job.s, u, v)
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
	if !project_is_finite(best) {
		return .Degenerate_Span
	}
	for iter in 0..=max_iters {
		u, v := res.u1, res.u2
		p, q, du, dv, duu, duv, dvv: [3]f64
		err: Basis_Error
		if job.s != nil {
			// The surface was validated once at the solver entry point, so the
			// Newton trial can skip the repeated per-call structural/knot checks.
			p, du, dv, duu, duv, dvv, err = surface_eval_second_derivs_unchecked(job.s, u, v)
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
		// Non-finite gradients or metric terms cannot drive Newton: stop
		// unrefined instead of marking a bogus minimum as converged.
		if !project_is_finite(gu) || !project_is_finite(gv) ||
		   !project_is_finite(e) || !project_is_finite(g) {
			break
		}
		fix_u := project_active(u, job.lo[0], job.hi[0], gu)
		fix_v := project_active(v, job.lo[1], job.hi[1], gv)
		// Stationarity (or a clamped edge minimum) alone decides convergence; the
		// old `best <= tol2` shortcut returned an unrefined grid seed as converged.
		if (fix_u || math.abs(gu) <= tol * math.sqrt(e)) &&
		   (fix_v || math.abs(gv) <= tol * math.sqrt(g)) {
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
		if !fix_u && !fix_v && project_is_finite(det) && det > 1e-14 * a * c {
			su, sv = (b * gv - c * gu) / det, (b * gu - a * gv) / det
		}
		if !project_is_finite(su) || !project_is_finite(sv) {
			break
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
			if !project_is_finite(su) || !project_is_finite(sv) {
				break
			}
		}
		accepted := false
		for _ in 0..<24 {
			// Re-clamp after adding the delta: in IEEE-754 u + (hi - u) can land 1 ULP inside hi,
			// which would miss project_active's exact boundary test and exit unconverged.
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
			if !project_is_finite(d2) {
				break
			}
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

// Returns false when the sample pair yields a non-finite squared distance, so
// callers never seed the solve from poisoned geometry.
@(private = "file")
project_seed :: proc(res: ^Curve_Pair_Closest, u, v: f64, p, q: [3]f64, first: bool) -> bool {
	d := p - q
	d2 := la.dot(d, d)
	if !project_is_finite(d2) {
		return false
	}
	// Keep squared distances until refinement finishes.
	if first || d2 < res.dist {
		res.u1, res.u2, res.p1, res.p2, res.dist = u, v, p, q, d2
	}
	return true
}

surface_closest_point_hinted :: proc(
	s: ^Surface,
	target: [3]f64,
	u_hint, v_hint: f64,
	dist_accept := 1e-4,
	grid_u := 12,
	grid_v := 12,
	max_iters := 24,
	tol := 1e-8,
) -> (res: Surface_Closest, err: Basis_Error) {
	if grid_u < 1 || grid_v < 1 || max_iters < 0 {
		return {}, .Invalid_Knots
	}
	if !project_vec_finite(target) || !project_is_finite(tol) || !(tol > 0) ||
	   !project_is_finite(dist_accept) || !(dist_accept >= 0) {
		return {}, .Invalid_Knots
	}
	// One structural + knot pass for the whole solve; every sample below is unchecked.
	lo, hi, domain_err := project_surface_domain(s)
	if domain_err != .None {
		return {}, domain_err
	}
	job := Projection_Problem{s = s, target = target, lo = lo, hi = hi}
	warm: Curve_Pair_Closest
	have_warm := false
	if project_is_finite(u_hint) && project_is_finite(v_hint) {
		uh := clamp(u_hint, job.lo[0], job.hi[0])
		vh := clamp(v_hint, job.lo[1], job.hi[1])
		sample, eval_err := surface_eval_sample_unchecked(s, uh, vh)
		if eval_err == .None && project_seed(&warm, uh, vh, sample.pos, target, true) {
			if refine_err := project_refine(&job, &warm, max_iters, tol); refine_err == .None {
				if warm.converged && warm.dist <= dist_accept {
					return {warm.u1, warm.u2, warm.p1, warm.dist, warm.converged}, .None
				}
				have_warm = true
			}
		}
	}
	best: Curve_Pair_Closest
	seeded := false
	for i in 0..=grid_u {
		u := project_grid(job.lo[0], job.hi[0], i, grid_u)
		for j in 0..=grid_v {
			v := project_grid(job.lo[1], job.hi[1], j, grid_v)
			sample, eval_err := surface_eval_sample_unchecked(s, u, v)
			if eval_err != .None {
				return {}, eval_err
			}
			if project_seed(&best, u, v, sample.pos, target, !seeded) {
				seeded = true
			}
		}
	}
	if !seeded {
		if !have_warm || !warm.converged {
			return {}, .Invalid_Knots
		}
		return {warm.u1, warm.u2, warm.p1, warm.dist, warm.converged}, .None
	}
	err = project_refine(&job, &best, max_iters, tol)
	if err != .None {
		return {}, err
	}
	// The hint stays a competing candidate only when it converged: a stalled warm
	// start must never replace a converged global-grid solution.
	if have_warm && warm.converged && warm.dist < best.dist {
		return {warm.u1, warm.u2, warm.p1, warm.dist, warm.converged}, .None
	}
	return {best.u1, best.u2, best.p1, best.dist, best.converged}, .None
}

surface_closest_point :: proc(
	s: ^Surface,
	target: [3]f64,
	grid_u := 12,
	grid_v := 12,
	max_iters := 24,
	tol := 1e-8,
) -> (res: Surface_Closest, err: Basis_Error) {
	if grid_u < 1 || grid_v < 1 || max_iters < 0 {
		return {}, .Invalid_Knots
	}
	if !project_vec_finite(target) {
		return {}, .Invalid_Knots
	}
	if !project_is_finite(tol) || !(tol > 0) {
		return {}, .Invalid_Knots
	}
	// One structural + knot pass for the whole solve; every sample below is unchecked.
	lo, hi, domain_err := project_surface_domain(s)
	if domain_err != .None {
		return {}, domain_err
	}
	job := Projection_Problem{s = s, target = target, lo = lo, hi = hi}
	best: Curve_Pair_Closest
	seeded := false
	for i in 0..=grid_u {
		u := project_grid(job.lo[0], job.hi[0], i, grid_u)
		for j in 0..=grid_v {
			v := project_grid(job.lo[1], job.hi[1], j, grid_v)
			sample, eval_err := surface_eval_sample_unchecked(s, u, v)
			if eval_err != .None {
				return {}, eval_err
			}
			if project_seed(&best, u, v, sample.pos, target, !seeded) {
				seeded = true
			}
		}
	}
	if !seeded {
		return {}, .Invalid_Knots
	}
	err = project_refine(&job, &best, max_iters, tol)
	if err != .None {
		return {}, err
	}
	return {best.u1, best.u2, best.p1, best.dist, best.converged}, .None
}

// Stack scratch bound for the `samples + 1` curve samples cached by
// `curve_curve_closest_points`. The seed scan is quadratic in `samples`, so any
// larger count is already far past the useful range of the query.
@(private = "file")
PROJECT_SEED_CAP :: 1024

curve_curve_closest_points :: proc(
	c1, c2: ^Curve,
	samples := 24,
	max_iters := 24,
	tol := 1e-8,
) -> (res: Curve_Pair_Closest, err: Basis_Error) {
	if samples < 1 || max_iters < 0 {
		return {}, .Invalid_Knots
	}
	if !project_is_finite(tol) || !(tol > 0) {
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
	// Precompute every sample of `c2` once: the nested seed scan is quadratic, so
	// evaluating `c2` inside the inner loop re-evaluated the same `v` sample
	// `samples + 1` times per row.
	// Every entry of the `samples + 1` slice is written before it is read, so the
	// 24 KB zero-fill of the scratch buffer is skipped.
	qs_buf: [PROJECT_SEED_CAP][3]f64 = ---
	if samples >= len(qs_buf) {
		return {}, .Invalid_Knots
	}
	qs := qs_buf[:samples + 1]
	for j in 0..=samples {
		v := project_grid(job.lo[1], job.hi[1], j, samples)
		q, q_err := curve_eval(c2, v)
		if q_err != .None {
			return {}, q_err
		}
		qs[j] = q
	}
	seeded := false
	for i in 0..=samples {
		u := project_grid(job.lo[0], job.hi[0], i, samples)
		p, first_err := curve_eval(c1, u)
		if first_err != .None {
			return {}, first_err
		}
		for j in 0..=samples {
			v := project_grid(job.lo[1], job.hi[1], j, samples)
			if project_seed(&res, u, v, p, qs[j], !seeded) {
				seeded = true
			}
		}
	}
	if !seeded {
		return {}, .Invalid_Knots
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
	if !project_is_finite(tol) || !(tol >= 0) {
		return false, 0, 0, .Invalid_Knots
	}
	if !project_vec_finite(target) {
		return false, 0, 0, .Invalid_Knots
	}
	// Refine well below the membership tolerance but never past 1e-6, so the
	// `tol * 0.01` scaling still bites for `tol >= 1e-7` instead of being capped away.
	tol_refine := min(1e-6, max(1e-15, tol * 0.01))
	res, query_err := curve_closest_point(c, target, tol = tol_refine)
	return query_err == .None && res.dist <= tol, res.u, res.dist, query_err
}

point_on_surface :: proc(
	s: ^Surface,
	target: [3]f64,
	tol := 1e-5,
) -> (on: bool, u, v: f64, dist: f64, err: Basis_Error) {
	if !project_is_finite(tol) || !(tol >= 0) {
		return false, 0, 0, 0, .Invalid_Knots
	}
	if !project_vec_finite(target) {
		return false, 0, 0, 0, .Invalid_Knots
	}
	// Same refine floor as `point_on_curve`: keep `tol * 0.01` effective below 1e-6.
	tol_refine := min(1e-6, max(1e-15, tol * 0.01))
	res, query_err := surface_closest_point(s, target, tol = tol_refine)
	return query_err == .None && res.dist <= tol, res.u, res.v, res.dist, query_err
}
