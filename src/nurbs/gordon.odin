package nurbs

import "core:math"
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

// Hard cap on the number of stations per axis: keeps `nu * nv` allocations
// bounded and the banded collocation solve well conditioned.
GORDON_MAX_STATIONS :: 512

// Slack allowed when checking a network curve's parametric domain. The basis
// evaluator clamps anything outside [0, 1] to the end spans, so an
// out-of-domain curve would silently shear the whole surface.
GORDON_DOMAIN_TOL :: 1e-9

// Relative pivot floor for the banded collocation solve (a pivot is accepted
// when it dominates its own row by this factor).
GORDON_PIVOT_REL :: 1e-12

// Relative tolerance when harmonizing rational skin weights.
GORDON_WEIGHT_REL :: 1e-12

// Absolute floor for the derived intersection tolerance. A fixed 1e-6 would
// swamp a micro-scale (1e-3 mm) network, so only round-off level slack is
// granted unconditionally.
GORDON_TOL_MIN :: 1e-12

// Consecutive network chords may sweep up to ~120 degrees apart (a curved
// network such as a torus quadrant crosses 90 degrees); only a chord that folds
// back against its neighbour, i.e. a reversed curve, is rejected.
GORDON_ORIENT_COS :: -0.5

@(private = "file")
gordon_scalar_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

@(private = "file")
gordon_point_finite :: proc(p: [3]f64) -> bool {
	if !gordon_scalar_finite(p[0]) {
		return false
	}
	if !gordon_scalar_finite(p[1]) {
		return false
	}
	return gordon_scalar_finite(p[2])
}

@(private = "file")
gordon_check_axis :: proc(curves: []Curve, params: []f64) -> Error {
	if len(curves) < 2 || len(params) != len(curves) {
		return .Invalid_Knots
	}
	if len(curves) > GORDON_MAX_STATIONS {
		return .Invalid_Knots
	}
	for t, i in params {
		if !gordon_scalar_finite(t) || !(t >= 0 && t <= 1) || (i > 0 && t <= params[i - 1]) {
			return .Invalid_Knots
		}
	}
	for &c in curves {
		validate_curve_data(&c) or_return
		// Every network curve must be parameterised on [0, 1]; the Gordon
		// blend indexes them by the same station parameter.
		lo := c.knots[c.degree]
		hi := c.knots[len(c.ctrl)]
		if !(abs(lo) <= GORDON_DOMAIN_TOL) || !(abs(hi - 1) <= GORDON_DOMAIN_TOL) {
			return .Invalid_Knots
		}
		for p in c.ctrl {
			if !gordon_point_finite(p) {
				return .Invalid_Knots
			}
		}
	}
	return .None
}

// Net chord of a curve: end point minus start point.
@(private = "file")
gordon_chord :: proc(c: ^Curve) -> (chord: [3]f64, err: Error) {
	a := curve_eval(c, 0) or_return
	b := curve_eval(c, 1) or_return
	chord = b - a
	if !gordon_point_finite(chord) {
		return {}, .Degenerate_Span
	}
	return chord, .None
}

// No curve may run backwards relative to its neighbour, otherwise the skin
// folds the network into a self-intersecting bowtie. Consecutive chords are
// compared (not every chord against curve 0): a valid curved network rotates
// its chords — the end chords of a quarter-torus cross at 90 degrees — while a
// flipped curve still opposes its neighbour.
@(private = "file")
gordon_check_orientation :: proc(curves: []Curve) -> Error {
	if len(curves) < 2 {
		return .Invalid_Knots
	}
	prev := gordon_chord(&curves[0]) or_return
	prev_len := la.length(prev)
	if !(prev_len > 0) {
		return .Degenerate_Span
	}
	for j in 1 ..< len(curves) {
		cur := gordon_chord(&curves[j]) or_return
		cur_len := la.length(cur)
		if !(cur_len > 0) {
			// A collapsed chord carries no direction; keep the last usable
			// neighbour and let the station/interpolation checks decide.
			continue
		}
		// Normalized so the test is independent of model scale.
		if !(la.dot(cur / cur_len, prev / prev_len) >= GORDON_ORIENT_COS) {
			return .Invalid_Knots
		}
		prev, prev_len = cur, cur_len
	}
	return .None
}

// Bounding-box diagonal of the whole curve network, used to derive a
// scale-relative default intersection tolerance.
@(private = "file")
gordon_network_diag :: proc(g: ^Gordon_Grid) -> f64 {
	lo := [3]f64{max(f64), max(f64), max(f64)}
	hi := [3]f64{-max(f64), -max(f64), -max(f64)}
	seen := false
	for group in ([2][]Curve{g.u_curves, g.v_curves}) {
		for c in group {
			for p in c.ctrl {
				if !gordon_point_finite(p) {
					continue
				}
				for k in 0 ..< 3 {
					lo[k] = min(lo[k], p[k])
					hi[k] = max(hi[k], p[k])
				}
				seen = true
			}
		}
	}
	if !seen {
		return 0
	}
	return la.length(hi - lo)
}

@(private = "file")
gordon_resolve_tol :: proc(g: ^Gordon_Grid) -> (tol: f64, err: Error) {
	if !gordon_scalar_finite(g.tol) || g.tol < 0 {
		return 0, .Invalid_Knots
	}
	if g.tol > 0 {
		return g.tol, .None
	}
	diag := gordon_network_diag(g)
	if !gordon_scalar_finite(diag) || diag < 0 {
		return 0, .Invalid_Knots
	}
	// Scale-relative floor: 1e-6 of the diagonal for a normal-size network,
	// round-off level slack only for a micro-scale one.
	return max(1e-6 * diag, GORDON_TOL_MIN), .None
}

// Single validation + sampling pass. When `grid` is non-nil it receives the
// sampled `nu x nv` intersection points at `grid[i*nv + j]`, so gordon_build
// can fill `tensor.ctrl` without evaluating every intersection a second time.
@(private = "file")
gordon_check_and_sample :: proc(g: ^Gordon_Grid, grid: [][3]f64) -> Error {
	if g == nil || g.u_curves == nil || g.v_curves == nil {
		return .Invalid_Knots
	}
	// Row j runs along U at v_params[j], column i runs along V at u_params[i].
	gordon_check_axis(g.u_curves, g.v_params) or_return
	gordon_check_axis(g.v_curves, g.u_params) or_return
	gordon_check_orientation(g.u_curves) or_return
	gordon_check_orientation(g.v_curves) or_return
	nu, nv := len(g.u_params), len(g.v_params)
	if nu < 2 || nv < 2 || nu > GORDON_MAX_STATIONS || nv > GORDON_MAX_STATIONS {
		return .Invalid_Knots
	}
	if nu > max(int) / nv {
		return .Invalid_Knots
	}
	if grid != nil && len(grid) < nu*nv {
		return .Invalid_Knots
	}
	tol := gordon_resolve_tol(g) or_return
	for u, i in g.u_params {
		for v, j in g.v_params {
			a := curve_eval(&g.u_curves[j], u) or_return
			b := curve_eval(&g.v_curves[i], v) or_return
			if !gordon_point_finite(a) || !gordon_point_finite(b) {
				return .Degenerate_Span
			}
			if !(la.length(a - b) <= tol) {
				return .Invalid_Knots
			}
			if grid != nil {
				grid[i*nv + j] = a
			}
		}
	}
	return .None
}

gordon_check_compatibility :: proc(g: ^Gordon_Grid) -> Error {
	return gordon_check_and_sample(g, nil)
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
		// Hoist the reference weight and validate every input weight BEFORE any
		// write: normalizing in place made the (j == 0, i > 0) entries read the
		// 1.0 this loop had just written.
		//
		// The reference is the largest weight in the net rather than weights[0]:
		// projectively the net is scale free, so dividing by the peak is exactly
		// the `1 / max_abs_w` rescale, and it keeps every normalized weight in
		// (0, 1]. Dividing by a huge weights[0] instead would flush the smaller
		// weights into the subnormal range (or to zero) before the rescale could
		// help.
		w_ref := 0.0
		for w in s.weights {
			if !gordon_scalar_finite(w) || !(w > 0) {
				surface_destroy(&s)
				return {}, .Degenerate_Span
			}
			w_ref = max(w_ref, w)
		}
		if !gordon_scalar_finite(w_ref) || !(w_ref > 0) {
			surface_destroy(&s)
			return {}, .Degenerate_Span
		}
		for j := s.nv - 1; j >= 0; j -= 1 {
			scale := s.weights[j]
			if !(scale > 0) {
				surface_destroy(&s)
				return {}, .Invalid_Knots
			}
			for i in 0 ..< s.nu {
				k := i*s.nv + j
				w_raw := s.weights[i*s.nv]
				// Compare row-0 relative ratios on the same unscaled basis before applying the
				// projective peak normalization, so valid separable nets with peak != weights[0]
				// or per-section projective scaling pass.
				if !gordon_scalar_finite(w_raw) || abs(s.weights[k]/scale - w_raw) > GORDON_WEIGHT_REL * w_raw {
					surface_destroy(&s)
					return {}, .Invalid_Knots
				}
				w := w_raw / w_ref
				if !gordon_scalar_finite(w) {
					surface_destroy(&s)
					return {}, .Invalid_Knots
				}
				s.weights[k] = w
			}
		}
	}
	for p in s.ctrl {
		if !gordon_point_finite(p) {
			surface_destroy(&s)
			return {}, .Degenerate_Span
		}
	}
	s.deg_v = degree
	if len(s.knots_v) == s.nv + degree + 1 {
		// Same knot vector length: zero it in place instead of paying an
		// alloc/free/realloc round-trip (gordon_fit_axis overwrites it anyway).
		for i in 0 ..< len(s.knots_v) {
			s.knots_v[i] = 0
		}
	} else {
		delete(s.knots_v, s.allocator)
		s.knots_v = make([]f64, s.nv + degree + 1, s.allocator)
		if s.knots_v == nil {
			surface_destroy(&s)
			return {}, .Degenerate_Span
		}
	}
	return s, .None
}

// A9.4 with prescribed stations. Factor the banded collocation matrix
// once per axis and apply it to both the skin and the intersection grid.
@(private = "file")
gordon_fit_axis :: proc(
	skin, tensor: ^Surface, params: []f64, along_u: bool,
) -> Error {
	n, p, a := skin.nv, skin.deg_v, skin.allocator
	if p < 1 || p > MAX_DEGREE || n < 2 || n != len(params) {
		return .Invalid_Knots
	}
	knots := skin.knots_v
	if len(knots) != n + p + 1 {
		return .Invalid_Knots
	}
	for j in 1 ..< n - p {
		sum := 0.0
		for k in j ..< j + p {
			sum += params[k]
		}
		knots[j + p] = sum / f64(p)
		if !gordon_scalar_finite(knots[j + p]) {
			return .Degenerate_Span
		}
	}
	for j in n ..< len(knots) {
		knots[j] = 1
	}
	dst := tensor.knots_v
	if along_u {
		dst = tensor.knots_u
	}
	if len(dst) != len(knots) {
		return .Invalid_Knots
	}
	copy(dst, knots)

	width := 2*p + 1
	if n > max(int) / width {
		return .Invalid_Knots
	}
	lu := make([]f64, n*width, a)
	if lu == nil {
		return .Degenerate_Span
	}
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
		row_max := 0.0
		// Scan only the U block (offsets p ..< width, the stored p+1 basis
		// values); the leading 0 ..< p slots hold L multipliers and would
		// dilute the row norm.
		for o in p ..< width {
			v := abs(lu[k*width + o])
			if v > row_max {
				row_max = v
			}
		}
		// Relative pivot test: an absolute floor depends on the station
		// spacing, a row-relative one does not.
		if !(row_max > 0) || !(abs(lu[diag]) > GORDON_PIVOT_REL * row_max) {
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
		if net == nil {
			return .Invalid_Knots
		}
		for pt in net.ctrl {
			if !gordon_point_finite(pt) {
				return .Degenerate_Span
			}
		}
		if len(net.ctrl) < n {
			return .Invalid_Knots
		}
		step, stride := 1, n
		if net == tensor && along_u {
			step, stride = tensor.nv, 1
			if tensor.nv < 1 || len(net.ctrl) != tensor.nu*tensor.nv {
				return .Invalid_Knots
			}
		}
		for line in 0 ..< len(net.ctrl)/n {
			row := net.ctrl[line*stride:]
			if len(row) < (n - 1)*step + 1 {
				return .Invalid_Knots
			}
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
				// Never let an Inf/NaN escape into the control net.
				if !gordon_point_finite(row[i*step]) {
					return .Degenerate_Span
				}
			}
		}
	}
	return .None
}

gordon_build :: proc(
	g: ^Gordon_Grid, deg_u, deg_v: int, allocator := context.allocator,
) -> (gs: Gordon_Surface, err: Error) {
	if g == nil {
		return {}, .Invalid_Knots
	}
	nu, nv := len(g.u_params), len(g.v_params)
	if nu < 2 || nv < 2 || nu > GORDON_MAX_STATIONS || nv > GORDON_MAX_STATIONS {
		return {}, .Invalid_Knots
	}
	if nu > max(int) / nv {
		return {}, .Invalid_Knots
	}
	p, q := min(deg_u, nu - 1), min(deg_v, nv - 1)
	if p < 1 || q < 1 || p > MAX_DEGREE || q > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	work := Gordon_Surface{allocator = allocator}
	// Explicit cleanup on each failure path: never rely on the named `err`
	// being observed by a defer.
	work.tensor = Surface {
		nu        = nu,
		nv        = nv,
		deg_u     = p,
		deg_v     = q,
		knots_u   = make([]f64, nu + p + 1, allocator),
		knots_v   = make([]f64, nv + q + 1, allocator),
		ctrl      = make([][3]f64, nu*nv, allocator),
		allocator = allocator,
	}
	if work.tensor.knots_u == nil || work.tensor.knots_v == nil || work.tensor.ctrl == nil {
		gordon_destroy(&work)
		return {}, .Degenerate_Span
	}
	// Validate the network and fill `tensor.ctrl` with the sampled
	// intersections in one pass (no curve intersection is evaluated twice).
	err = gordon_check_and_sample(g, work.tensor.ctrl)
	if err != .None {
		gordon_destroy(&work)
		return {}, err
	}
	work.surf_u, err = gordon_skin(g.u_curves, q, allocator)
	if err != .None {
		gordon_destroy(&work)
		return {}, err
	}
	work.surf_v, err = gordon_skin(g.v_curves, p, allocator)
	if err != .None {
		gordon_destroy(&work)
		return {}, err
	}
	err = gordon_fit_axis(&work.surf_v, &work.tensor, g.u_params, true)
	if err != .None {
		gordon_destroy(&work)
		return {}, err
	}
	err = gordon_fit_axis(&work.surf_u, &work.tensor, g.v_params, false)
	if err != .None {
		gordon_destroy(&work)
		return {}, err
	}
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
	res := a.pos + b.pos - c.pos
	// The blend is a difference of large terms: never let Inf/NaN escape.
	if !gordon_point_finite(res) {
		return {}, .Degenerate_Span
	}
	return res, .None
}
