// Ported concepts from NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d)
// Source: source/SMLib/src/SmSurfaceIntersector.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"

// Role: Analytic intersections, sampled plane sections and seeded SSI tracing.
// Wiring: eval.odin supplies rational derivatives. Delete each returned slice
// with the supplied allocator. Ray parameters use the original direction.

// === Section: Analytic geometry (ssi) ===

SSI_Plane :: struct {
	origin, normal: [3]f64,
}

SSI_Line :: struct {
	origin, dir: [3]f64,
}

SSI_Circle :: struct {
	center, normal, x_dir: [3]f64,
	radius: f64,
}

SSI_Cylinder :: struct {
	origin, axis: [3]f64,
	radius: f64,
}

SSI_Sphere :: struct {
	center: [3]f64,
	radius: f64,
}

SSI_Cone :: struct {
	apex, axis: [3]f64,
	half_angle_rad: f64,
}

SSI_Cylinder_Section :: enum {
	None,
	Circle,
	Ellipse,
	Two_Lines,
	One_Line,
}

ssi_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}

ssi_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]}
}

ssi_length :: proc(v: [3]f64) -> f64 {
	return math.sqrt(ssi_dot(v, v))
}

// NaN and ±Inf both fail this test, so it rejects every non-finite scalar.
ssi_finite :: proc(v: f64) -> bool {
	return abs(v) <= math.F64_MAX
}

ssi_unit :: proc(v: [3]f64) -> [3]f64 {
	d := ssi_length(v)
	if d == 0 {return {}}
	return v / d
}

ssi_perp :: proc(n: [3]f64) -> [3]f64 {
	if abs(n[0]) < 0.8 {return ssi_unit({0, n[2], -n[1]})}
	return ssi_unit({-n[2], 0, n[0]})
}

intersect_line_plane :: proc(line: SSI_Line, plane: SSI_Plane, eps := 1e-12) -> (pt: [3]f64, t: f64, ok: bool) {
	n := ssi_unit(plane.normal)
	den := ssi_dot(line.dir, n)
	if abs(den) <= eps * ssi_length(line.dir) {return {}, 0, false}
	t = ssi_dot(plane.origin - line.origin, n) / den
	return line.origin + line.dir*t, t, true
}

intersect_plane_plane :: proc(a, b: SSI_Plane, eps := 1e-12) -> (line: SSI_Line, ok: bool) {
	n, m := ssi_unit(a.normal), ssi_unit(b.normal)
	d := ssi_cross(n, m)
	// |n x m| is sin(theta) for unit normals. A near-parallel pair must be
	// rejected with a floor well above 1e-12: the line origin is divided by
	// sin^2(theta), so an accepted 1e-11 would translate the line by ~1e11.
	sin_theta := ssi_length(d)
	if sin_theta <= max(eps, 1e-8) {return {}, false}
	offset := ssi_dot(b.origin - a.origin, m) / (sin_theta*sin_theta)
	return {a.origin + ssi_cross(d, n)*offset, d/sin_theta}, true
}

intersect_plane_sphere :: proc(plane: SSI_Plane, sphere: SSI_Sphere, eps := 1e-12) -> (circle: SSI_Circle, is_point, ok: bool) {
	n := ssi_unit(plane.normal)
	r := sphere.radius
	if !(r > 0) || !(ssi_dot(n, n) > 0) {return {}, false, false}
	h := ssi_dot(sphere.center - plane.origin, n)
	if abs(h) > r + eps {return {}, false, false}
	// Radius-relative tangency: a fixed 1e-12 slack would call a grazing plane
	// a point on a 1e-6 sphere and miss the tangency on a 1e6 one.
	is_point = abs(h) >= r * (1.0 - eps)
	rho := 0.0
	if !is_point {rho = math.sqrt((r - abs(h)) * (r + abs(h)))}
	return {sphere.center - n*h, n, ssi_perp(n), rho}, is_point, true
}

intersect_plane_cylinder :: proc(
	plane: SSI_Plane, cyl: SSI_Cylinder, eps := 1e-12,
) -> (
	kind: SSI_Cylinder_Section, center, x_dir, y_dir: [3]f64,
	r_major, r_minor: f64, line_a, line_b: SSI_Line,
) {
	n, axis := ssi_unit(plane.normal), ssi_unit(cyl.axis)
	r := cyl.radius
	if !(r > 0) || !(ssi_dot(n, n) > 0) || !(ssi_dot(axis, axis) > 0) {return}
	h := ssi_dot(plane.origin - cyl.origin, n)
	c := ssi_dot(axis, n)
	// Near-grazing: treat a nearly parallel plane as the line section so that
	// r_major = r/abs(c) can never blow up to an unusable ellipse.
	if abs(c) <= 1e-6 {
		if abs(h) > r + eps {return}
		center = cyl.origin + n*h
		kind = .One_Line
		line_a = {center, axis}
		if abs(h) < r - eps {
			delta := ssi_cross(n, axis)*math.sqrt((r - abs(h))*(r + abs(h)))
			line_a.origin += delta
			line_b = {center - delta, axis}
			kind = .Two_Lines
		}
		return
	}
	center = cyl.origin + axis*(h/c)
	r_major, r_minor = r/abs(c), r
	if ssi_length(ssi_cross(n, axis)) <= eps {
		kind = .Circle
		x_dir = ssi_perp(n)
	} else {
		kind = .Ellipse
		x_dir = ssi_unit(axis - n*c)
	}
	y_dir = ssi_cross(n, x_dir)
	return
}

// === Section: Rays (intersect_ray) ===

// Solve a*t^2 + 2*b*t + c = 0. Use the root product to avoid cancellation.
// A cone also clips roots to the forward half-space h + slope*t >= 0.
// The epsilons are relative to the coefficient magnitude max(b^2, |a*c|, 1) of
// this quadratic, i.e. the size of the discriminant itself, so a fixed 1e-12
// cannot misclassify a tangency for a small sphere nor call every large-radius
// discriminant tangent. scale is kept for signature compatibility only: using
// the geometric scale (dot(p, p) of the ray start) would make a ray far from a
// small sphere report phantom tangent hits.
ssi_roots :: proc(a, b, c, eps: f64, h := 0.0, slope := 0.0, scale := 0.0) -> (t0, t1: f64, hits: int) {
	// A non-finite coefficient (NaN from a degenerate frame, Inf from a blown-up
	// projection) can only yield garbage roots, so reject the whole solve.
	if !ssi_finite(a) || !ssi_finite(b) || !ssi_finite(c) {return}
	roots: [2]f64
	count := 1
	mag := max(b*b, abs(a*c), 1.0)
	e_len := eps*math.sqrt(mag)
	e_sqr := eps*mag
	if abs(a) <= e_len*e_len {
		if abs(b) <= e_len {return}
		roots[0] = -0.5*c/b
	} else {
		disc := b*b - a*c
		if disc < -e_sqr {return}
		if disc <= e_sqr {
			roots[0] = -b/a
		} else {
			d := math.sqrt(disc)
			q := -b - d if b >= 0 else -b + d
			roots = {q/a, c/q}
			if roots[0] > roots[1] {roots[0], roots[1] = roots[1], roots[0]}
			count = 2
		}
	}
	for root in roots[:count] {
		// A non-finite root is never a hit: returning Inf/NaN would place a
		// phantom point at the ends of an unbounded ray.
		if !ssi_finite(root) {continue}
		if root < -e_len || h + slope*root < -e_len {continue}
		t1 = max(0.0, root)
		if hits == 0 {t0 = t1}
		hits += 1
	}
	return
}

intersect_ray_sphere :: proc(origin, dir: [3]f64, sphere: SSI_Sphere, eps := 1e-12) -> (t0, t1: f64, hits: int) {
	speed := ssi_length(dir)
	if !ssi_finite(speed) || speed == 0 || !ssi_finite(sphere.radius) || sphere.radius <= 0 {return 0, 0, 0}
	p := origin - sphere.center
	t0, t1, hits = ssi_roots(1, ssi_dot(p, dir/speed), ssi_dot(p, p) - sphere.radius*sphere.radius, eps)
	if hits == 0 {return 0, 0, 0}
	return t0/speed, t1/speed, hits
}

intersect_ray_cylinder :: proc(origin, dir: [3]f64, cyl: SSI_Cylinder, eps := 1e-12) -> (t0, t1: f64, hits: int) {
	axis := ssi_unit(cyl.axis)
	if ssi_dot(axis, axis) == 0 || !ssi_finite(cyl.radius) || cyl.radius <= 0 {return 0, 0, 0}
	p := ssi_cross(origin - cyl.origin, axis)
	d := ssi_cross(dir, axis)
	speed := ssi_length(d)
	dir_len := ssi_length(dir)
	if !ssi_finite(speed) || !ssi_finite(dir_len) || speed <= eps*dir_len {return 0, 0, 0}
	t0, t1, hits = ssi_roots(1, ssi_dot(p, d/speed), ssi_dot(p, p) - cyl.radius*cyl.radius, eps)
	if hits == 0 {return 0, 0, 0}
	return t0/speed, t1/speed, hits
}

intersect_ray_cone :: proc(origin, dir: [3]f64, cone: SSI_Cone, eps := 1e-12) -> (t0, t1: f64, hits: int) {
	axis := ssi_unit(cone.axis)
	speed := ssi_length(dir)
	// NaN-safe half angle: NaN passes both range comparisons below, so it is
	// rejected explicitly (as is ±Inf) before cos() turns it into a NaN cone.
	if ssi_dot(axis, axis) == 0 || !ssi_finite(speed) || speed == 0 || !ssi_finite(cone.half_angle_rad) ||
	   !(cone.half_angle_rad > 0) || cone.half_angle_rad >= math.PI/2 {
		return 0, 0, 0
	}
	p, d := origin - cone.apex, dir/speed
	h, slope := ssi_dot(p, axis), ssi_dot(d, axis)
	k := math.cos(cone.half_angle_rad)
	a := k*k - slope*slope
	if abs(a) <= eps {a = 0}
	b := k*k*ssi_dot(p, d) - h*slope
	c := k*k*ssi_dot(p, p) - h*h
	t0, t1, hits = ssi_roots(a, b, c, eps, h, slope)
	if hits == 0 {return 0, 0, 0}
	return t0/speed, t1/speed, hits
}

// Sample two branches, each with samples points, around the smaller cylinder.
// In the shared normal direction the two radial intervals may touch at one point.
intersect_cylinder_cylinder_perp :: proc(
	a, b: SSI_Cylinder, samples := 64, allocator := context.allocator,
) -> (pts_a: [][3]f64, ok: bool) {
	// Bound the sample count so a hostile argument cannot request an enormous
	// allocation (2 points per sample); 4 is the minimum resolvable sweep.
	n := clamp(samples, 4, 4096)
	if a.radius <= 0 || b.radius <= 0 {return nil, false}
	small, large := a, b
	if a.radius > b.radius {small, large = b, a}
	x, y := ssi_unit(small.axis), ssi_unit(large.axis)
	if ssi_dot(x, x) == 0 || ssi_dot(y, y) == 0 || abs(ssi_dot(x, y)) > 1e-12 {return nil, false}
	z := ssi_unit(ssi_cross(x, y))
	delta := large.origin - small.origin
	base := small.origin + x*ssi_dot(delta, x)
	offset := ssi_dot(delta, z)
	r, big := small.radius, large.radius
	if abs(offset) > r + big {return nil, false}
	// Tolerance-based tangency: a gap within rounding noise is a single point.
	if abs(offset) - (r + big) > -1e-9*max(r, big) {
		pts_a = make([][3]f64, 1, allocator)
		pts_a[0] = base + z*clamp(offset, -r, r)
		return pts_a, true
	}
	if offset < 0 {
		z = -z
		offset = -offset
	}
	limit := math.acos(clamp((offset - big)/r, -1.0, 1.0))
	limit2 := math.acos(clamp((offset + big)/r, -1.0, 1.0))
	out := make([dynamic][3]f64, 0, n*2, allocator)
	for i in 0..<n {
		angle := 2*math.PI*f64(i)/f64(n)
		if offset + r > big {
			// Walk only the arc where |r*cos(theta) - offset| <= big; limit is
			// the larger of the two (acos is decreasing) so the sweep descends.
			angle = limit + (limit2 - limit)*(f64(i)/f64(n - 1))
		}
		height := r*math.cos(angle)
		d := abs(height - offset)
		// Off-surface samples (float crossover past the large cylinder's radius)
		// would place points in space, so they are dropped rather than clamped.
		if d > big {continue}
		p := base + z*height + y*(r*math.sin(angle))
		span := x*math.sqrt(max(0.0, (big - d)*(big + d)))
		append(&out, p + span)
		append(&out, p - span)
	}
	// Hand the dynamic array's storage to the caller instead of copying it into
	// a right-sized slice; ownership of out transfers with the returned slice.
	if len(out) == 0 {
		delete(out)
		return nil, false
	}
	return out[:], true
}

// === Section: Plane sections (intersect_surface_plane) ===

ssi_copy :: proc(data: []$T, allocator := context.allocator) -> []T {
	if len(data) == 0 {return nil}
	result := make([]T, len(data), allocator)
	copy(result, data)
	return result
}

ssi_domain :: proc(s: ^Surface) -> (lo, hi: [2]f64, ok: bool) {
	if s == nil || s.deg_u < 1 || s.deg_u > MAX_DEGREE || s.deg_v < 1 || s.deg_v > MAX_DEGREE ||
	   s.nu <= s.deg_u || s.nv <= s.deg_v ||
	   len(s.knots_u) != s.nu + s.deg_u + 1 || len(s.knots_v) != s.nv + s.deg_v + 1 ||
	   len(s.ctrl) != s.nu * s.nv {
		return {}, {}, false
	}
	if !knots_sane(s.knots_u) || !knots_sane(s.knots_v) {
		return {}, {}, false
	}
	lo = {s.knots_u[s.deg_u], s.knots_v[s.deg_v]}
	hi = {s.knots_u[s.nu], s.knots_v[s.nv]}
	return lo, hi, lo[0] < hi[0] && lo[1] < hi[1]
}

// Clamp into the domain. A non-finite component (NaN from a singular step) is
// replaced by the lower bound so callers never propagate NaN parameters.
ssi_clamp :: proc(uv, lo, hi: [2]f64) -> [2]f64 {
	res := [2]f64{clamp(uv[0], lo[0], hi[0]), clamp(uv[1], lo[1], hi[1])}
	for k in 0..<2 {
		if !ssi_finite(uv[k]) || !ssi_finite(res[k]) {res[k] = lo[k]}
	}
	return res
}

SSI_Node :: struct {
	uv: [2]f64,
	pos: [3]f64,
	h: f64,
}

ssi_crossing :: proc(s: ^Surface, plane: SSI_Plane, a, b: SSI_Node, lo, hi: [2]f64, tol: f64) -> ([3]f64, bool) {
	if a.h == 0 {return a.pos, true}
	if b.h == 0 {return b.pos, true}
	uv := a.uv + (b.uv - a.uv)*(a.h/(a.h - b.h))
	for i in 0..=3 {
		q, err := surface_eval_sample_unchecked(s, uv[0], uv[1])
		if err != .None {return {}, false}
		h := ssi_dot(q.pos - plane.origin, plane.normal)
		if abs(h) <= tol*1e-2 || i == 3 {return q.pos, abs(h) <= tol}
		g := [2]f64{ssi_dot(q.du, plane.normal), ssi_dot(q.dv, plane.normal)}
		len2 := g[0]*g[0] + g[1]*g[1]
		if len2 == 0 {return {}, false}
		next := ssi_clamp(uv - g*(h/len2), lo, hi)
		if next[0] == uv[0] && next[1] == uv[1] {return q.pos, abs(h) <= tol}
		uv = next
	}
	return {}, false
}

intersect_surface_plane :: proc(
	s: ^Surface, plane: SSI_Plane, u_samples := 16, v_samples := 16, allocator := context.allocator,
) -> (segments: [][2][3]f64, ok: bool) {
	lo, hi, valid := ssi_domain(s)
	n := ssi_unit(plane.normal)
	if !valid || !(ssi_dot(n, n) > 0) {return nil, false}
	// Bounded sampling: a hostile or accidental count would otherwise overflow
	// the grid allocation (u_samples*v_samples nodes).
	us := int(clamp(u_samples, 1, 4096))
	vs := int(clamp(v_samples, 1, 4096))
	// Bound the total node count, not just each axis, so a pair of legal counts
	// cannot still request a multi-gigabyte grid.
	for us*vs > 1 << 20 {
		if us >= vs {
			us = max(1, us/2)
		} else {
			vs = max(1, vs/2)
		}
	}
	stride := vs + 1
	grid := make([]SSI_Node, (us + 1)*stride, allocator)
	defer delete(grid, allocator)
	scale := 0.0
	for i in 0..=us {
		u := tess_parameter(lo[0], hi[0], i, us)
		for j in 0..=vs {
			v := tess_parameter(lo[1], hi[1], j, vs)
			q, err := surface_eval_sample_unchecked(s, u, v)
			if err != .None {return nil, false}
			h := ssi_dot(q.pos - plane.origin, n)
			for k in 0..<3 {scale = max(scale, abs(q.pos[k]))}
			grid[i*stride + j] = {{u, v}, q.pos, h}
		}
	}
	// Second pass: the on-plane snap is only meaningful once the model scale is
	// known, so tiny curvature noise is not snapped on a small part nor missed
	// on a large one.
	snap := 1e-12*max(scale, 1.0)
	for i in 0..<len(grid) {
		if abs(grid[i].h) <= snap {grid[i].h = 0}
	}
	// Scale-aware acceptance for the Newton refinement of edge crossings.
	tol_cross := 1e-9*max(scale, 1.0)
	pt := SSI_Plane{plane.origin, n}
	out := make([dynamic][2][3]f64, 0, us + vs, allocator)
	for i in 0..<us {
		for j in 0..<vs {
			k := i*stride + j
			q := [4]SSI_Node{grid[k], grid[k + stride], grid[k + stride + 1], grid[k + 1]}
			if q[0].h == 0 && q[1].h == 0 && q[2].h == 0 && q[3].h == 0 {continue}
			p: [4][3]f64
			count := 0
			// A cell that cannot resolve one crossing keeps the crossings it did
			// resolve instead of discarding the whole section.
			failed := false
			// Endpoints of an edge lying exactly in the plane: the cell that owns
			// that edge emits it once, so the identical crossing pair built from
			// its two zero nodes is suppressed rather than duplicated.
			edge_a, edge_b: [3]f64
			has_edge := false
			for a, edge in q {
				b := q[(edge + 1)%4]
				if a.h == 0 && b.h == 0 {
					// Skip only this aligned edge: the other three edges may
					// still carry genuine crossings of the cell.
					if !has_edge {
						edge_a, edge_b, has_edge = a.pos, b.pos, true
					}
					// Own bottom and left edges, plus the outer top and right.
					if edge == 0 || edge == 3 || (edge == 1 && i + 1 == us) ||
					   (edge == 2 && j + 1 == vs) {
						if a.pos != b.pos {append(&out, [2][3]f64{a.pos, b.pos})}
					}
					continue
				}
				if (a.h < 0) == (b.h < 0) {continue}
				point, good := ssi_crossing(s, pt, a, b, lo, hi, tol_cross)
				if !good {
					failed = true
					break
				}
				if count < 4 {
					p[count] = point
					count += 1
				}
			}
			if failed && count < 2 {continue}
			// Nielson-Hamann asymptotic decider for a cell with four crossings.
			// The bilinear interpolant's saddle value Q decides which diagonal
			// the two branches must follow; comparing the raw corner products
			// mis-pairs whenever the corners are unevenly distributed.
			if !failed && count == 4 {
				h0, h1, h2, h3 := q[0].h, q[1].h, q[2].h, q[3].h
				d := h0 + h2 - h1 - h3
				// Degenerate saddle (d == 0) falls back to the corner average.
				saddle := 0.25*(h0 + h1 + h2 + h3)
				if d != 0 {
					saddle = (h0*h2 - h1*h3) / d
				}
				if (saddle >= 0) != (h0 >= 0) {
					p[1], p[3] = p[3], p[1]
				}
			}
			for e := 0; e + 1 < count; e += 2 {
				if p[e] == p[e + 1] {continue}
				if has_edge && ((p[e] == edge_a && p[e + 1] == edge_b) ||
				   (p[e] == edge_b && p[e + 1] == edge_a)) {continue}
				append(&out, [2][3]f64{p[e], p[e + 1]})
			}
		}
	}
	// Hand the dynamic array's storage to the caller instead of copying it into
	// a right-sized slice; ownership of out transfers with the returned slice.
	if len(out) == 0 {
		delete(out)
		return nil, false
	}
	return out[:], true
}

intersect_curve_plane :: proc(
	c: ^Curve, plane: SSI_Plane, samples := 64, tol := 1e-10, allocator := context.allocator,
) -> (params: []f64, points: [][3]f64) {
	n := ssi_unit(plane.normal)
	if c == nil || c.degree < 1 || len(c.ctrl) <= c.degree || len(c.knots) != len(c.ctrl) + c.degree + 1 ||
	   samples < 1 || samples > 4096 || !ssi_finite(tol) || !(tol > 0) || !(ssi_dot(n, n) > 0) {return nil, nil}
	lo, hi := c.knots[c.degree], c.knots[len(c.ctrl)]
	if hi <= lo {return nil, nil}
	us := make([dynamic]f64, 0, 4, allocator)
	ps := make([dynamic][3]f64, 0, 4, allocator)
	defer delete(us)
	defer delete(ps)
	prev, last_h := lo, 0.0
	off_plane := false
	for i in 0..=samples {
		u := tess_parameter(lo, hi, i, samples)
		p, err := curve_eval(c, u)
		if err != .None {return nil, nil}
		h := ssi_dot(p - plane.origin, n)
		root, point := u, p
		found := abs(h) <= tol
		if !found {off_plane = true}
		if !found && abs(last_h) > tol && (h < 0) != (last_h < 0) {
			left, right := prev, u
			root = (left + right)*0.5
			for _ in 0..<64 {
				q, d, _, e := curve_eval_derivs(c, root)
				if e != .None {return nil, nil}
				f := ssi_dot(q - plane.origin, n)
				if abs(f) <= tol {
					point, found = q, true
					break
				}
				if (f < 0) == (last_h < 0) {left = root} else {right = root}
				slope := ssi_dot(d, n)
				next := (left + right)*0.5
				if slope != 0 {
					trial := root - f/slope
					if trial > left && trial < right {next = trial}
				}
				root = next
			}
		}
		if found {
			append(&us, root)
			append(&ps, point)
		}
		prev, last_h = u, h
	}
	if !off_plane {return nil, nil}
	return ssi_copy(us[:], allocator), ssi_copy(ps[:], allocator)
}

// === Section: Tangent predictor and Newton corrector (ssi_march) ===

// Convert a tangent displacement to parameter increments using the dual basis.
// Returns ok=false when the patch degenerates (zero or non-finite Jacobian area)
// so callers never divide by a singular frame.
ssi_uv_delta :: proc(q: Surface_Sample, d: [3]f64) -> ([2]f64, bool) {
	area := ssi_dot(ssi_cross(q.du, q.dv), q.normal)
	if !ssi_finite(area) {return {}, false}
	// Relative singularity guard: the Jacobian area must be meaningful against
	// the tangent vector lengths, otherwise the dual basis is ill-conditioned.
	lu, lv := ssi_length(q.du), ssi_length(q.dv)
	if !ssi_finite(lu) || !ssi_finite(lv) || !(lu*lv > 0) || abs(area) <= 1e-8*lu*lv {return {}, false}
	du := ssi_dot(ssi_cross(d, q.dv), q.normal)/area
	dv := ssi_dot(ssi_cross(q.du, d), q.normal)/area
	if !ssi_finite(du) || !ssi_finite(dv) {return {}, false}
	return {du, dv}, true
}

// A seed must be finite and inside (or within rounding noise of) the domain:
// silently clamping a NaN to the lower bound would trace from a bogus corner.
ssi_seed_valid :: proc(uv, lo, hi: [2]f64) -> bool {
	for k in 0..<2 {
		if !(uv[k] == uv[k]) {return false}
		slack := 1e-9*(hi[k] - lo[k])
		if uv[k] < lo[k] - slack || uv[k] > hi[k] + slack {return false}
	}
	return true
}

ssi_march_surfaces :: proc(
	s1, s2: ^Surface, uv1_seed, uv2_seed: [2]f64, step_mm := 0.5,
	max_steps := 256, tol := 1e-7, allocator := context.allocator,
) -> (pts: [][3]f64, uv1s, uv2s: [][2]f64, ok: bool) {
	l1, h1, valid1 := ssi_domain(s1)
	l2, h2, valid2 := ssi_domain(s2)
	if !valid1 || !valid2 || step_mm <= 0 || tol <= 0 || max_steps < 2 {return}
	if !ssi_seed_valid(uv1_seed, l1, h1) || !ssi_seed_valid(uv2_seed, l2, h2) {return}
	steps_cap := clamp(max_steps, 2, 4096)
	u := ssi_clamp(uv1_seed, l1, h1)
	v := ssi_clamp(uv2_seed, l2, h2)
	ps := make([][3]f64, steps_cap, allocator)
	us := make([][2]f64, steps_cap, allocator)
	vs := make([][2]f64, steps_cap, allocator)
	defer delete(ps, allocator)
	defer delete(us, allocator)
	defer delete(vs, allocator)
	count := 0
	first_dir: [3]f64
	prev_dir: [3]f64
	for count < steps_cap {
		a, b: Surface_Sample
		tangent: [3]f64
		converged := false
		for _ in 0..<24 {
			e1, e2: Basis_Error
			a, e1 = surface_eval_sample_unchecked(s1, u[0], u[1])
			b, e2 = surface_eval_sample_unchecked(s2, v[0], v[1])
			if e1 != .None || e2 != .None || !a.has_norm || !b.has_norm {break}
			tangent = ssi_cross(a.normal, b.normal)
			den := ssi_dot(tangent, tangent)
			// Near-tangent surfaces: the intersection direction is undefined.
			// Stop instead of stepping along a numerically flipped normal.
			if !(den > 1e-12) {break}
			gap := ssi_length(b.pos - a.pos)
			if !(gap == gap) {break}
			if gap <= tol {
				converged = true
				break
			}
			// Intersect the two tangent planes at the point nearest their midpoint.
			mid := (b.pos - a.pos)*0.5
			shift := (ssi_cross(tangent, a.normal)*ssi_dot(mid, b.normal) -
			          ssi_cross(b.normal, tangent)*ssi_dot(mid, a.normal))/den
			du, ok1 := ssi_uv_delta(a, mid + shift)
			dv, ok2 := ssi_uv_delta(b, shift - mid)
			if !ok1 || !ok2 {break}
			// A Newton delta that has gone to noise while the residual is already
			// near tolerance means the corrector has stalled on the intersection.
			if gap <= 64*tol && abs(du[0]) + abs(du[1]) + abs(dv[0]) + abs(dv[1]) <= 1e-14 {
				converged = true
				break
			}
			// Never take a correction larger than a quarter of the parameter span;
			// a wild linearised step would jump onto another branch entirely.
			for k in 0..<2 {
				lu := 0.25*(h1[k] - l1[k])
				lv := 0.25*(h2[k] - l2[k])
				du[k] = clamp(du[k], -lu, lu)
				dv[k] = clamp(dv[k], -lv, lv)
			}
			u = ssi_clamp(u + du, l1, h1)
			v = ssi_clamp(v + dv, l2, h2)
		}
		if !converged {break}
		p := (a.pos + b.pos)*0.5
		dir := ssi_unit(tangent)
		// Tangent continuity: a sign flip in the cross product would retrace the
		// curve backwards, so align the direction with the previous step.
		if count > 0 && ssi_dot(dir, prev_dir) < 0 {dir = -dir}
		if count == 0 {first_dir = dir}
		prev_dir = dir
		if count > 0 && ssi_length(p - ps[count - 1]) <= tol {break}
		// Closure: from two points on, a point that returns to the seed and keeps
		// walking in the seed direction closes the loop (also catches small loops < step_mm).
		if count >= 2 && ssi_length(p - ps[0]) < step_mm*0.6 &&
		   ssi_dot(dir, first_dir) > 0 {
			ps[count], us[count], vs[count] = ps[0], us[0], vs[0]
			count += 1
			break
		}
		ps[count], us[count], vs[count] = p, u, v
		count += 1
		du, ok1 := ssi_uv_delta(a, dir)
		dv, ok2 := ssi_uv_delta(b, dir)
		if !ok1 || !ok2 {break}
		// Stop both predictors at the first parameter boundary.
		step := step_mm
		for k in 0..<2 {
			if du[k] > 0 {step = min(step, (h1[k] - u[k])/du[k])}
			if du[k] < 0 {step = min(step, (l1[k] - u[k])/du[k])}
			if dv[k] > 0 {step = min(step, (h2[k] - v[k])/dv[k])}
			if dv[k] < 0 {step = min(step, (l2[k] - v[k])/dv[k])}
		}
		// NaN-safe: a non-finite or tiny step cannot advance the march.
		if !(step > tol) {break}
		u = ssi_clamp(u + du*step, l1, h1)
		v = ssi_clamp(v + dv*step, l2, h2)
	}
	if count < 2 {return}
	return ssi_copy(ps[:count], allocator), ssi_copy(us[:count], allocator), ssi_copy(vs[:count], allocator), true
}
