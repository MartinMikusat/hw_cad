// Inspired by NVIDIA-Omniverse/usd-brep (SMLib, v2.0.0, f5aa90d)
// Sources: source/SMLib/src/SmFilletCorner.cpp and source/SMLib/src/SmNurbsSrf.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import la "core:math/linalg"

// Role: Construct tensor-product surfaces from borrowed profile curves.
// Wiring: Uses knot_ops for refinement. Call surface_destroy on each successful result.

// Hard cap on tensor-product nets. It bounds `nu * nv` before the product can
// overflow and keeps an accidental 100k x 100k net from exhausting memory.
@(private = "file")
MAX_SURFACE_CTRL :: 1 << 20

// Validated `nu * nv` product: rejects non-positive sizes and any product that
// would overflow `int` or exceed MAX_SURFACE_CTRL.
@(private = "file")
surface_net_size :: proc(nu, nv: int) -> (total: int, ok: bool) {
	if nu <= 0 || nv <= 0 {
		return 0, false
	}
	if nu > MAX_SURFACE_CTRL || nv > MAX_SURFACE_CTRL {
		return 0, false
	}
	total = nu * nv
	if total > MAX_SURFACE_CTRL {
		return 0, false
	}
	return total, true
}

@(private = "file")
surface_net :: proc(
	p, q, nu, nv: int,
	rational: bool,
	allocator := context.allocator,
) -> (s: Surface, err: Basis_Error) {
	if p < 0 || q < 0 || p > MAX_DEGREE || q > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	// `nu > p` and `nv > q` are the minimum counts basis_eval needs for a sane
	// span range; anything smaller would index outside the knot vector.
	if nu <= p || nv <= q {
		return {}, .Invalid_Knots
	}
	count, size_ok := surface_net_size(nu, nv)
	if !size_ok {
		return {}, .Invalid_Knots
	}
	s = Surface{
		deg_u = p, deg_v = q, nu = nu, nv = nv,
		knots_u = make([]f64, nu + p + 1, allocator),
		knots_v = make([]f64, nv + q + 1, allocator),
		ctrl = make([][3]f64, count, allocator),
		allocator = allocator,
	}
	if rational {
		s.weights = make([]f64, count, allocator)
	}
	if s.knots_u == nil || s.knots_v == nil || s.ctrl == nil || (rational && s.weights == nil) {
		surface_destroy(&s)
		return {}, .Degenerate_Span
	}
	return
}

// Angular tolerance for full-circle and arc-count detection in sweeps.
@(private = "file")
TWO_PI_EPS :: 1e-12

@(private = "file")
profile_weight :: proc(c: ^Curve, i: int) -> f64 {
	return c.weights[i] if len(c.weights) != 0 else 1.0
}

// Reject non-finite control points and non-positive/non-finite weights before
// they poison downstream kernel arithmetic.
@(private = "file")
validate_curve_geometry :: proc(c: ^Curve) -> Basis_Error {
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

@(private = "file")
sq_dist :: proc(a, b: [3]f64) -> f64 {
	d := a - b
	return la.dot(d, d)
}

// True when `b` runs opposite to `a`: reversing it keeps ruled/Coons faces
// from twisting into bow-ties. Degenerate profiles keep the given order.
@(private = "file")
curve_orientation_reversed :: proc(a, b: ^Curve) -> bool {
	if len(a.ctrl) < 2 || len(b.ctrl) < 2 {
		return false
	}
	na, nb := len(a.ctrl) - 1, len(b.ctrl) - 1
	d_same := sq_dist(a.ctrl[0], b.ctrl[0]) + sq_dist(a.ctrl[na], b.ctrl[nb])
	d_rev := sq_dist(a.ctrl[0], b.ctrl[nb]) + sq_dist(a.ctrl[na], b.ctrl[0])
	return d_rev < d_same * (1.0 - 1e-12)
}

// Flip control points, weights, and mirror the knot vector in place.
@(private = "file")
curve_reverse_in_place :: proc(c: ^Curve) {
	if len(c.ctrl) == 0 {
		return
	}
	if len(c.weights) > 0 && len(c.weights) != len(c.ctrl) {
		return
	}
	m := len(c.ctrl) - 1
	for i in 0 ..< len(c.ctrl) / 2 {
		c.ctrl[i], c.ctrl[m - i] = c.ctrl[m - i], c.ctrl[i]
	}
	if len(c.weights) == len(c.ctrl) {
		for i in 0 ..< len(c.weights) / 2 {
			c.weights[i], c.weights[m - i] = c.weights[m - i], c.weights[i]
		}
	}
	if len(c.knots) == 0 {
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

// Allocate an independent reversed copy so caller-owned curves stay untouched.
@(private = "file")
curve_reversed :: proc(c: ^Curve, allocator := context.allocator) -> Curve {
	result := Curve{
		degree    = c.degree,
		knots     = make([]f64, len(c.knots), allocator),
		ctrl      = make([][3]f64, len(c.ctrl), allocator),
		allocator = allocator,
	}
	if len(c.weights) != 0 {
		result.weights = make([]f64, len(c.weights), allocator)
	}
	// Allocation failure must not surface as a half-built curve: release what was
	// taken, leave the caller's curve untouched, and hand back an empty copy.
	if len(result.knots) != len(c.knots) ||
	   len(result.ctrl) != len(c.ctrl) ||
	   (len(c.weights) != 0 && len(result.weights) != len(c.weights)) {
		curve_destroy(&result)
		return Curve{}
	}
	copy(result.knots, c.knots)
	copy(result.ctrl, c.ctrl)
	copy(result.weights, c.weights)
	curve_reverse_in_place(&result)
	return result
}

@(private = "file")
surface_direction :: proc(dir: [3]f64) -> (unit: [3]f64, err: Basis_Error) {
	scale := max(abs(dir[0]), abs(dir[1]), abs(dir[2]))
	if !(scale > 0 && scale <= max(f64)) {
		return {}, .Degenerate_Span
	}
	d := dir / scale
	size := la.length(d)
	if !(size > 0) {
		return {}, .Degenerate_Span
	}
	return d / size, .None
}

@(private = "file")
linear_surface :: proc(
	a, b: ^Curve,
	shift: [3]f64,
	allocator := context.allocator,
) -> (s: Surface, err: Basis_Error) {
	// Both profiles must line up index-for-index; the net pairs point `i` of `a`
	// with point `i` of `b`, so mismatched hulls would silently misalign.
	if len(a.ctrl) != len(b.ctrl) || len(a.knots) != len(a.ctrl) + a.degree + 1 {
		return {}, .Invalid_Knots
	}
	if len(a.weights) != 0 && len(a.weights) != len(a.ctrl) {
		return {}, .Invalid_Knots
	}
	if len(b.weights) != 0 && len(b.weights) != len(b.ctrl) {
		return {}, .Invalid_Knots
	}
	// Note: `surface_ruled`'s reversed branch passes `curve_reversed(c1)` whose knot vector is
	// mirrored about k0+k1 for asymmetric profiles, so require matching knot length here rather
	// than byte-identical knots.
	if len(b.knots) != len(a.knots) {
		return {}, .Invalid_Knots
	}
	rational := len(a.weights) + len(b.weights) > 0
	net, net_err := surface_net(a.degree, 1, len(a.ctrl), 2, rational, allocator)
	if net_err != .None {
		return {}, net_err
	}
	s = net
	if len(s.knots_u) != len(a.knots) {
		surface_destroy(&s)
		return {}, .Invalid_Knots
	}
	copy(s.knots_u, a.knots)
	s.knots_v[2], s.knots_v[3] = 1, 1
	for pt, i in a.ctrl {
		s.ctrl[2*i] = pt
		s.ctrl[2*i + 1] = b.ctrl[i] + shift
		if rational {
			s.weights[2*i] = profile_weight(a, i)
			s.weights[2*i + 1] = profile_weight(b, i)
		}
	}
	return
}

surface_extrude :: proc(
	profile: ^Curve,
	dir: [3]f64,
	distance: f64,
	allocator := context.allocator,
) -> (s: Surface, err: Basis_Error) {
	validate_curve_data(profile) or_return
	validate_curve_geometry(profile) or_return
	unit := surface_direction(dir) or_return
	if distance == 0 || !(abs(distance) <= max(f64)) {
		return {}, .Degenerate_Span
	}
	return linear_surface(profile, profile, unit * distance, allocator)
}

// Borrow the initial slices. Only release intermediate nets created by insertion.
@(private = "file")
refine_profile :: proc(
	c: ^Curve,
	other: ^Curve,
	bezier: bool,
	allocator := context.allocator,
) -> (result: Curve, err: Basis_Error) {
	result = c^
	result.allocator = {}
	// Exact-product refinement only needs the second source to promote both
	// profiles to Bezier segments; plain knot matching stops after the first.
	passes := 2 if bezier else 1
	sources := [2]^Curve{other, c}
	for pass in 0 ..< passes {
		src := sources[pass]
		for i := src.degree + 1; i < len(src.ctrl); {
			u := src.knots[i]
			j := i + 1
			for j < len(src.ctrl) && src.knots[j] == u {
				j += 1
			}
			target := c.degree if bezier else j - i
			i = j
			_, count, knot_err := interior_knot(&result, u)
			if knot_err != .None {
				curve_destroy(&result)
				return {}, knot_err
			}
			if count < target {
				next, insert_err := curve_insert_knot(&result, u, target - count, allocator)
				curve_destroy(&result)
				if insert_err != .None {
					return {}, insert_err
				}
				result = next
			}
		}
	}
	return
}

@(private = "file")
same_profile_knots :: proc(a, b: ^Curve) -> bool {
	if a.degree != b.degree || len(a.knots) != len(b.knots) {
		return false
	}
	for value, i in a.knots {
		if value != b.knots[i] {
			return false
		}
	}
	return true
}

surface_ruled :: proc(c0, c1: ^Curve, allocator := context.allocator) -> (s: Surface, err: Basis_Error) {
	validate_curve_data(c0) or_return
	validate_curve_data(c1) or_return
	validate_curve_geometry(c0) or_return
	validate_curve_geometry(c1) or_return
	if c0.degree != c1.degree {
		return {}, .Invalid_Degree
	}
	// A degree-zero profile has no span to rule across; reject it here instead of
	// letting it become a constant surface with a misleading downstream error.
	if c0.degree < 1 || c1.degree < 1 {
		return {}, .Invalid_Degree
	}
	// Identical knot vectors need no refinement, whatever the domain is.
	if same_profile_knots(c0, c1) {
		if !curve_orientation_reversed(c0, c1) {
			return linear_surface(c0, c1, {}, allocator)
		}
		rev := curve_reversed(c1, allocator)
		defer curve_destroy(&rev)
		if rev.knots == nil || rev.ctrl == nil {
			return {}, .Degenerate_Span
		}
		return linear_surface(c0, &rev, {}, allocator)
	}
	for c in ([2]^Curve{c0, c1}) {
		if c.knots[c.degree] != 0 || c.knots[len(c.ctrl)] != 1 {
			return {}, .Invalid_Knots
		}
	}
	a := refine_profile(c0, c1, false, allocator) or_return
	defer curve_destroy(&a)
	b := refine_profile(c1, c0, false, allocator) or_return
	defer curve_destroy(&b)
	if !same_profile_knots(&a, &b) {
		return {}, .Invalid_Knots
	}
	// `b` is still borrowed from `c1` whenever its own pass needed no insertion
	// (`refine_profile` then aliases the input), so reverse into an owned copy
	// instead of mirroring the caller's knot vector and control points in place.
	if curve_orientation_reversed(&a, &b) {
		rev := curve_reversed(&b, allocator)
		defer curve_destroy(&rev)
		if rev.knots == nil || rev.ctrl == nil {
			return {}, .Degenerate_Span
		}
		return linear_surface(&a, &rev, {}, allocator)
	}
	return linear_surface(&a, &b, {}, allocator)
}

// Piegl & Tiller A10.1. Odd rows contain tangent intersections. Keep the
// unnormalized radial vector so poles on the axis need no special case.
surface_revolve :: proc(
	profile: ^Curve,
	axis_origin, axis_dir: [3]f64,
	sweep_rad: f64,
	allocator := context.allocator,
) -> (s: Surface, err: Basis_Error) {
	validate_curve_data(profile) or_return
	validate_curve_geometry(profile) or_return
	if profile.degree < 1 {
		return {}, .Invalid_Degree
	}
	axis := surface_direction(axis_dir) or_return
	angle := abs(sweep_rad)
	if !(angle > 0 && angle <= 2 * math.PI) {
		return {}, .Degenerate_Span
	}
	for x in axis_origin {
		if !(abs(x) <= max(f64)) {
			return {}, .Degenerate_Span
		}
	}
	arcs := max(1, int(math.ceil(angle / (math.PI / 2) - TWO_PI_EPS)))
	full_circle := abs(angle - 2 * math.PI) <= TWO_PI_EPS
	half_step := sweep_rad / f64(2 * arcs)
	mid_weight := math.cos(half_step)
	net, net_err := surface_net(2, profile.degree, 2*arcs + 1, len(profile.ctrl), true, allocator)
	if net_err != .None {
		return {}, net_err
	}
	s = net
	copy(s.knots_v, profile.knots)
	for k in 1 ..< arcs {
		u := f64(k) / f64(arcs)
		s.knots_u[2*k + 1], s.knots_u[2*k + 2] = u, u
	}
	for i in s.nu ..< len(s.knots_u) {
		s.knots_u[i] = 1
	}
	// Frame per profile point: the center/radial pair only depends on `j`, so
	// hoist it out of the `nu` sweep instead of recomputing dot/cross products.
	nv := len(profile.ctrl)
	centers := make([][3]f64, nv, context.temp_allocator)
	defer delete(centers, context.temp_allocator)
	radials := make([][3]f64, nv, context.temp_allocator)
	defer delete(radials, context.temp_allocator)
	tangents := make([][3]f64, nv, context.temp_allocator)
	defer delete(tangents, context.temp_allocator)
	point_weights := make([]f64, nv, context.temp_allocator)
	defer delete(point_weights, context.temp_allocator)
	for pt, j in profile.ctrl {
		centers[j] = axis_origin + axis * la.dot(pt - axis_origin, axis)
		radials[j] = pt - centers[j]
		tangents[j] = la.cross(axis, radials[j])
		point_weights[j] = profile_weight(profile, j)
	}
	for i in 0 ..< s.nu {
		theta := f64(i) * half_step
		w := mid_weight if i % 2 == 1 else 1.0
		x, y := math.cos(theta) / w, math.sin(theta) / w
		seam := full_circle && i == s.nu - 1
		for j in 0 ..< nv {
			idx := i * s.nv + j
			s.weights[idx] = w * point_weights[j]
			if seam {
				// Full-turn seam must reproduce the profile exactly.
				s.ctrl[idx] = profile.ctrl[j]
				continue
			}
			s.ctrl[idx] = centers[j] + x * radials[j] + y * tangents[j]
		}
	}
	// Odd rows scale the weight by `mid_weight = cos(half_step)`, which stays
	// below 1 for every sweep with a positive angle. Only when that cosine rounds
	// to exactly 1 and the profile itself carries no weights is the net actually
	// polynomial, so gate on that instead of scanning every `nu * nv` weight.
	if mid_weight == 1.0 {
		polynomial := true
		for pw in point_weights {
			if pw != 1.0 {
				polynomial = false
				break
			}
		}
		if polynomial {
			delete(s.weights, s.allocator)
			s.weights = nil
		}
	}
	return
}

// Each pair of opposite boundaries shares a denominator. The third function
// represents the linear blend parameter in that same rational basis.
@(private = "file")
Coons_Control :: struct {
	a, b: [3]f64,
	t, w: f64,
}

@(private = "file")
Coons_Axis :: struct {
	degree: int,
	knots:  []f64,
	ctrl:   []Coons_Control,
}

@(private = "file")
coons_binomial :: proc(n, k: int) -> f64 {
	value := 1.0
	for i in 0 ..< k {
		value *= f64(n - i) / f64(i + 1)
	}
	return value
}

@(private = "file")
coons_axis :: proc(
	a, b: ^Curve,
	allocator := context.allocator,
) -> (axis: Coons_Axis, err: Basis_Error) {
	// The span count below divides by the degree, and the Greville abscissa
	// averages `degree` knots, so degree zero is not admissible here.
	if a.degree < 1 || b.degree < 1 {
		return {}, .Invalid_Degree
	}
	if len(a.weights) == 0 && len(b.weights) == 0 && same_profile_knots(a, b) {
		// Greville abscissae reproduce the identity function exactly.
		axis.degree = a.degree
		axis.knots = make([]f64, len(a.knots), allocator)
		axis.ctrl = make([]Coons_Control, len(a.ctrl), allocator)
		if axis.knots == nil || axis.ctrl == nil {
			delete(axis.knots, allocator)
			delete(axis.ctrl, allocator)
			return {}, .Degenerate_Span
		}
		copy(axis.knots, a.knots)
		for pt, i in a.ctrl {
			sum := 0.0
			for k in 1 ..= a.degree {
				sum += a.knots[i + k]
			}
			axis.ctrl[i] = {pt, b.ctrl[i], sum / f64(a.degree), 1}
		}
		return
	}

	// Multiply Bernstein bases on each common span. The two profile factors
	// supply both denominators, and the degree-one factor supplies t.
	x := refine_profile(a, b, true, allocator) or_return
	defer curve_destroy(&x)
	y := refine_profile(b, a, true, allocator) or_return
	defer curve_destroy(&y)
	p, q := x.degree, y.degree
	d := p + q + 1
	if d > MAX_DEGREE {
		return {}, .Invalid_Degree
	}
	spans := (len(x.ctrl) - 1) / p
	if len(x.ctrl) != spans * p + 1 || len(y.ctrl) != spans * q + 1 {
		return {}, .Invalid_Knots
	}
	// `spans * d + 1` is the pole count of the blended axis: bound it before the
	// two `make` calls so an oversized net cannot wrap the index arithmetic.
	if spans <= 0 || spans * d + 1 > MAX_SURFACE_CTRL {
		return {}, .Invalid_Knots
	}
	axis.degree = d
	axis.ctrl = make([]Coons_Control, spans * d + 1, allocator)
	axis.knots = make([]f64, len(axis.ctrl) + d + 1, allocator)
	if axis.ctrl == nil || axis.knots == nil {
		delete(axis.ctrl, allocator)
		delete(axis.knots, allocator)
		return {}, .Degenerate_Span
	}
	for seg in 0 ..< spans {
		lo := x.knots[(seg + 1) * p]
		hi := x.knots[(seg + 2) * p]
		for k in 1 ..= d {
			axis.knots[seg*d + k] = lo
		}
		row: [MAX_DEGREE + 1]Coons_Control
		for i in 0 ..= p {
			ix := seg*p + i
			wx := coons_binomial(p, i) * profile_weight(&x, ix)
			for j in 0 ..= q {
				iy := seg*q + j
				w := wx * coons_binomial(q, j) * profile_weight(&y, iy)
				for endpoint in 0 ..< 2 {
					k := i + j + endpoint
					factor := w / coons_binomial(d, k)
					row[k].a += factor * x.ctrl[ix]
					row[k].b += factor * y.ctrl[iy]
					row[k].t += factor * (lo if endpoint == 0 else hi)
					row[k].w += factor
				}
			}
		}
		for k in 0 ..= d {
			r := row[k]
			if !(abs(r.w) > 0 && abs(r.w) <= max(f64)) {
				delete(axis.ctrl, allocator)
				delete(axis.knots, allocator)
				return {}, .Degenerate_Span
			}
			axis.ctrl[seg*d + k] = {r.a / r.w, r.b / r.w, r.t / r.w, r.w}
		}
	}
	for i in len(axis.ctrl) ..< len(axis.knots) {
		axis.knots[i] = 1
	}
	return
}

@(private = "file")
coons_blend :: proc(u, v: Coons_Control, corners: [2][2][3]f64) -> [3]f64 {
	left := (1 - v.t) * corners[0][0] + v.t * corners[0][1]
	right := (1 - v.t) * corners[1][0] + v.t * corners[1][1]
	return (1 - v.t) * u.a + v.t * u.b + (1 - u.t) * (v.a - left) + u.t * (v.b - right)
}

@(private = "file")
coons_sample :: proc(c: ^Curve, t: f64) -> ([3]f64, Basis_Error) {
	return curve_eval(c, (1 - t) * c.knots[c.degree] + t * c.knots[len(c.ctrl)])
}

// U curves run from left to right at v=0,1. V curves run from bottom to
// top at u=0,1. Use grid interpolation for non-unit or unclamped domains
// and when the exact product would exceed the evaluator's degree limit.
surface_coons_bilinear :: proc(
	c_u0, c_u1, c_v0, c_v1: ^Curve,
	allocator := context.allocator,
) -> (s: Surface, err: Basis_Error) {
	edges := [4]^Curve{c_u0, c_u1, c_v0, c_v1}
	exact := true
	rational := false
	for c in edges {
		validate_curve_data(c) or_return
		validate_curve_geometry(c) or_return
		if c.degree < 1 {
			return {}, .Invalid_Degree
		}
		rational = rational || len(c.weights) > 0
		for k in 0 ..= c.degree {
			if c.knots[k] != 0 || c.knots[len(c.ctrl) + k] != 1 {
				exact = false
			}
		}
	}
	for k in ([2]int{0, 2}) {
		a, b := edges[k], edges[k + 1]
		if a.degree + b.degree + 1 > MAX_DEGREE &&
		   (len(a.weights) + len(b.weights) > 0 || !same_profile_knots(a, b)) {
			exact = false
		}
	}
	CORNER_TOL :: 1e-4
	// Scale the closure tolerance with model extent so large parts are not
	// rejected while tiny parts keep a meaningful absolute slop.
	extent := 0.0
	for c in edges {
		for pt in c.ctrl {
			for x in pt {
				extent = max(extent, abs(x))
			}
		}
	}
	tol := max(CORNER_TOL, 1e-7 * extent)
	corners: [2][2][3]f64
	for i in 0 ..< 2 {
		for j in 0 ..< 2 {
			p := coons_sample(edges[j], f64(i)) or_return
			q := coons_sample(edges[2 + i], f64(j)) or_return
			if !(la.length(p - q) <= tol) {
				return {}, .Invalid_Knots
			}
			// Take the U-curve corner directly so U boundaries interpolate exactly.
			corners[i][j] = p
		}
	}
	if !exact {
		N :: 33
		grid: [N][][3]f64
		// `surface_interpolate_grid` copies the grid, so the sample block only has
		// to live for this call.
		points := make([][3]f64, N*N, context.temp_allocator)
		defer delete(points, context.temp_allocator)
		us, vs: [N]Coons_Control
		for i in 0 ..< N {
			t := f64(i) / (N - 1)
			us[i].t, vs[i].t = t, t
			us[i].a = coons_sample(c_u0, t) or_return
			us[i].b = coons_sample(c_u1, t) or_return
			vs[i].a = coons_sample(c_v0, t) or_return
			vs[i].b = coons_sample(c_v1, t) or_return
		}
		for u, i in us {
			grid[i] = points[i*N:(i + 1)*N]
			for v, j in vs {
				grid[i][j] = coons_blend(u, v, corners)
			}
		}
		return surface_interpolate_grid(grid[:], 3, 3, allocator)
	}

	u := coons_axis(c_u0, c_u1, allocator) or_return
	defer delete(u.ctrl, allocator)
	v, v_err := coons_axis(c_v0, c_v1, allocator)
	if v_err != .None {
		delete(u.knots, allocator)
		return {}, v_err
	}
	defer delete(v.ctrl, allocator)
	count, size_ok := surface_net_size(len(u.ctrl), len(v.ctrl))
	if !size_ok {
		delete(u.knots, allocator)
		delete(v.knots, allocator)
		return {}, .Invalid_Knots
	}
	s = Surface{
		deg_u = u.degree, deg_v = v.degree,
		nu = len(u.ctrl), nv = len(v.ctrl),
		knots_u = u.knots, knots_v = v.knots,
		ctrl = make([][3]f64, count, allocator),
		allocator = allocator,
	}
	// coons_axis emits rational weights whenever it refines differing knots or degrees,
	// even if all four boundary curves were polynomial; keep those weights so eval does
	// not treat normalized control points as a polynomial net.
	if !rational {
		for a in u.ctrl {
			if a.w != 1 {
				rational = true
				break
			}
		}
	}
	if !rational {
		for b in v.ctrl {
			if b.w != 1 {
				rational = true
				break
			}
		}
	}
	if rational {
		s.weights = make([]f64, count, allocator)
	}
	if s.ctrl == nil || (rational && s.weights == nil) {
		surface_destroy(&s)
		return {}, .Degenerate_Span
	}
	for a, i in u.ctrl {
		for b, j in v.ctrl {
			idx := i * s.nv + j
			s.ctrl[idx] = coons_blend(a, b, corners)
			if rational {
				s.weights[idx] = a.w * b.w
			}
		}
	}
	return
}
