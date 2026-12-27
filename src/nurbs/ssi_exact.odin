// Ported concepts from NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d)
// Source: source/SMLib/src/SmSurfaceIntersector.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:mem"

// Role: Exact analytic-analytic surface intersections: sphere/sphere, plane/cone
// classification with closed-form conics, and seeded marching of the
// transcendental pairs (cylinder/cylinder, sphere/cylinder).
// Wiring: ssi.odin owns SSI_Plane/SSI_Line/SSI_Circle/SSI_Cylinder/SSI_Sphere/
// SSI_Cone plus ssi_dot/ssi_cross/ssi_length/ssi_unit/ssi_perp. Every returned
// slice belongs to the caller and must be freed with the supplied allocator.

// === Section: Sphere vs sphere ===

SSI_Sphere_Sphere_Kind :: enum u8 {
	None,       // disjoint or nested without contact
	Point,      // externally or internally tangent
	Circle,     // non-degenerate intersection circle
	Coincident, // identical spheres
}

// Two spheres meet in a circle whose centre lies on the centre line. The
// tangency tests are relative to the larger radius so a fixed epsilon neither
// collapses a small sphere nor misses a large one.
intersect_sphere_sphere :: proc(
	a, b: SSI_Sphere,
	eps := 1e-10,
) -> (
	kind: SSI_Sphere_Sphere_Kind,
	circle: SSI_Circle,
	point: [3]f64,
) {
	if !(a.radius > 0) || !(b.radius > 0) {return .None, {}, {}}
	tol := abs(eps)*max(max(a.radius, b.radius), 1.0)
	delta := b.center - a.center
	dist := ssi_length(delta)
	if dist <= tol {
		if abs(a.radius - b.radius) <= tol {return .Coincident, {}, {}}
		return .None, {}, {}
	}
	u := delta/dist
	if dist > a.radius + b.radius + tol {return .None, {}, {}}
	if dist < abs(a.radius - b.radius) - tol {return .None, {}, {}}
	// External contact sits on the centre line between the two centres; internal
	// contact sits on the longer radius, opposite the shorter centre.
	if abs(dist - (a.radius + b.radius)) <= tol {
		return .Point, {}, a.center + u*a.radius
	}
	if abs(dist - abs(a.radius - b.radius)) <= tol {
		reach := a.radius if a.radius > b.radius else -a.radius
		return .Point, {}, a.center + u*reach
	}
	// Plane of the contact circle: x along the centre line, radius by Pythagoras.
	lean := (dist*dist + a.radius*a.radius - b.radius*b.radius)/(2*dist)
	rho := math.sqrt(max(a.radius*a.radius - lean*lean, 0.0))
	center := a.center + u*lean
	return .Circle, {center, u, ssi_perp(u), rho}, {}
}

// === Section: Plane vs cone (conics) ===

SSI_Conic_Kind :: enum u8 {
	None,
	Point,      // cone apex only
	One_Line,   // plane tangent to cone along 1 generator
	Two_Lines,  // plane passes through apex cutting cone in 2 generators
	Circle,     // plane perpendicular to cone axis (not through apex)
	Ellipse,    // oblique plane cutting one nappe
	Parabola,   // plane parallel to generator
	Hyperbola,  // plane cutting both nappes
}

SSI_Ellipse :: struct {
	center:  [3]f64,
	normal:  [3]f64,
	x_dir:   [3]f64, // major axis unit direction
	y_dir:   [3]f64, // minor axis unit direction
	semi_a:  f64,    // major semi-axis (> 0)
	semi_b:  f64,    // minor semi-axis (> 0)
}

SSI_Plane_Cone_Result :: struct {
	kind:    SSI_Conic_Kind,
	point:   [3]f64,
	line0:   SSI_Line,
	line1:   SSI_Line,
	circle:  SSI_Circle,
	ellipse: SSI_Ellipse,
}

// Generator directions of the cone that also lie in the plane through the apex
// with normal n. With s = |axis - n*c| and cos(theta) = cos(alpha)/s the two
// solutions coincide when s = cos(alpha), the tangent-plane case selected by the
// caller from |c| = sin(alpha) rather than from this rounding-sensitive span.
ssi_cone_plane_generators :: proc(axis, n: [3]f64, c, k: f64) -> (dirs: [2][3]f64, ok: bool) {
	perp := axis - n*c
	span := ssi_length(perp)
	if !(span > 0) {return dirs, false}
	u1 := perp/span
	u2 := ssi_cross(n, u1)
	cos_t := clamp(k/span, -1.0, 1.0)
	sin_t := math.sqrt(max(1 - cos_t*cos_t, 0.0))
	dirs[0] = ssi_unit(u1*cos_t + u2*sin_t)
	dirs[1] = ssi_unit(u1*cos_t - u2*sin_t)
	return dirs, true
}

// The section is classified by the plane normal's angle to the axis: writing
// c = dot(n, axis) and k = cos(alpha), the restricted quadratic form
// k^2*(c^2 - sin^2(alpha)) is the conic determinant, so |c| > sin(alpha) is an
// ellipse, |c| = sin(alpha) a parabola (plane parallel to a generator) and
// |c| < sin(alpha) a hyperbola.
intersect_plane_cone :: proc(plane: SSI_Plane, cone: SSI_Cone, eps := 1e-9) -> (res: SSI_Plane_Cone_Result) {
	n := ssi_unit(plane.normal)
	axis := ssi_unit(cone.axis)
	alpha := abs(cone.half_angle_rad)
	if ssi_length(n) == 0 || ssi_length(axis) == 0 || !(alpha > 0) || !(alpha < math.PI/2) {
		return
	}
	tol := max(abs(eps), 1e-15)
	k := math.cos(alpha)
	sine := math.sin(alpha)
	c := ssi_dot(n, axis)
	ac := abs(c)
	d := ssi_dot(plane.origin - cone.apex, n)
	// A plane through the apex keeps only the apex plus the generators it holds.
	if abs(d) <= tol {
		dirs, has_dirs := ssi_cone_plane_generators(axis, n, c, k)
		if !has_dirs || ac > sine + tol {
			res.kind = .Point
			res.point = cone.apex
			return
		}
		if ac >= sine - tol {
			res.kind = .One_Line
			res.line0 = {cone.apex, dirs[0]}
			return
		}
		res.kind = .Two_Lines
		res.line0 = {cone.apex, dirs[0]}
		res.line1 = {cone.apex, dirs[1]}
		return
	}
	// Perpendicular plane: an exact circle about the axis, radius |h|*tan(alpha)
	// where h is the signed axis parameter of the plane.
	if ac > 1 - tol {
		height := d/c
		center := cone.apex + axis*height
		radius := abs(height)*math.tan(alpha)
		x_dir := ssi_perp(n)
		res.kind = .Circle
		res.circle = {center, n, x_dir, radius}
		res.ellipse = {center, n, x_dir, ssi_cross(n, x_dir), radius, radius}
		return
	}
	if ac <= sine + tol {
		res.kind = .Parabola if ac >= sine - tol else .Hyperbola
		return
	}
	// Ellipse: centre from the vanishing gradient of the section form, semi-axes
	// from the eigenvalues of its quadratic part.
	e1 := ssi_perp(n)
	e2 := ssi_cross(n, e1)
	q1, q2 := ssi_dot(e1, axis), ssi_dot(e2, axis)
	form_uu := q1*q1 - k*k
	form_vv := q2*q2 - k*k
	form_uv := q1*q2
	lin_u := d*c*q1
	lin_v := d*c*q2
	const_term := d*d*(c*c - k*k)
	det := form_uu*form_vv - form_uv*form_uv
	if !(det > 0) {return}
	foot := cone.apex + n*d
	u0 := (form_uv*lin_v - form_vv*lin_u)/det
	v0 := (form_uv*lin_u - form_uu*lin_v)/det
	center := foot + e1*u0 + e2*v0
	level := const_term + lin_u*u0 + lin_v*v0
	if !(level > 0) {return}
	mean := (form_uu + form_vv)*0.5
	spread := math.sqrt(((form_uu - form_vv)*0.5)*((form_uu - form_vv)*0.5) + form_uv*form_uv)
	eig_major := mean + spread
	eig_minor := mean - spread
	// The eigenvalue nearest zero carries the longest axis.
	semi_a := math.sqrt(level/max(-eig_major, 1e-300))
	semi_b := math.sqrt(level/max(-eig_minor, 1e-300))
	w_a := [2]f64{form_uv, eig_major - form_uu}
	w_b := [2]f64{eig_major - form_vv, form_uv}
	len_a := w_a[0]*w_a[0] + w_a[1]*w_a[1]
	len_b := w_b[0]*w_b[0] + w_b[1]*w_b[1]
	w := w_a if len_a >= len_b else w_b
	x_dir := ssi_unit(e1*w[0] + e2*w[1])
	res.kind = .Ellipse
	res.ellipse = {center, n, x_dir, ssi_cross(n, x_dir), semi_a, semi_b}
	return
}

// === Section: Signed distance residuals ===

// Perpendicular distance to the cylinder minus its radius; the gradient is the
// outward radial unit direction (arbitrary but unit on the axis itself).
ssi_cylinder_residual :: proc(c: SSI_Cylinder, p: [3]f64) -> (f: f64, grad: [3]f64) {
	axis := ssi_unit(c.axis)
	radial := ssi_cross(p - c.origin, axis)
	dist := ssi_length(radial)
	if !(dist > 0) {return -c.radius, ssi_perp(axis)}
	return dist - c.radius, ssi_unit(ssi_cross(axis, radial))
}

// Distance to the sphere centre minus its radius; the gradient is the outward
// unit normal (the axis fallback keeps the corrector well defined at the centre).
ssi_sphere_residual :: proc(s: SSI_Sphere, p: [3]f64) -> (f: f64, grad: [3]f64) {
	delta := p - s.center
	dist := ssi_length(delta)
	if !(dist > 0) {return -s.radius, {1, 0, 0}}
	return dist - s.radius, delta/dist
}

// === Section: Tangent predictor and minimum-norm Newton corrector ===

SSI_Residual_Proc :: #type proc(data: rawptr, p: [3]f64) -> (f: f64, grad: [3]f64)

ssi_cylinder_residual_entry :: proc(data: rawptr, p: [3]f64) -> (f: f64, grad: [3]f64) {
	hand := cast(^SSI_Cylinder)data
	return ssi_cylinder_residual(hand^, p)
}

ssi_sphere_residual_entry :: proc(data: rawptr, p: [3]f64) -> (f: f64, grad: [3]f64) {
	hand := cast(^SSI_Sphere)data
	return ssi_sphere_residual(hand^, p)
}

// Project p onto {f_a = 0, f_b = 0}. The constraint rows are the unit gradients,
// so the normal equations are 2x2 and the step is the minimum-norm one:
// G G^T y = f, p -= G^T y. A nearly parallel gradient pair leaves the step
// undetermined and is reported as a failure rather than stepped sideways.
ssi_project_surfaces :: proc(
	fa, fb: SSI_Residual_Proc,
	data_a, data_b: rawptr,
	p: [3]f64,
	tol: f64,
) -> (
	q: [3]f64,
	ok: bool,
) {
	q = p
	for _ in 0..<32 {
		f1, g1 := fa(data_a, q)
		f2, g2 := fb(data_b, q)
		l1, l2 := ssi_length(g1), ssi_length(g2)
		if !(l1 > 0) || !(l2 > 0) || !(f1 == f1) || !(f2 == f2) {return q, false}
		u1, u2 := g1/l1, g2/l2
		overlap := ssi_dot(u1, u2)
		det := 1 - overlap*overlap
		if !(det > 1e-12) {return q, false}
		y1 := (f1 - overlap*f2)/det
		y2 := (f2 - overlap*f1)/det
		step := u1*y1 + u2*y2
		q -= step
		if !(q[0] == q[0]) || !(q[1] == q[1]) || !(q[2] == q[2]) {return q, false}
		if ssi_length(step) <= max(tol*1e-3, 1e-15) {return q, true}
	}
	f1, _ := fa(data_a, q)
	f2, _ := fb(data_b, q)
	return q, abs(f1) <= tol && abs(f2) <= tol
}

// March one branch from a seed on both surfaces. The tangent predictor uses
// unit(grad_a x grad_b) aligned with the previous step; every predicted point is
// snapped back by the corrector. A candidate that jumps away from its prediction
// or that fails to advance along the tangent halves the step first, so a
// near-tangential stretch cannot silently hop onto another branch.
ssi_trace_analytic :: proc(
	fa, fb: SSI_Residual_Proc,
	data_a, data_b: rawptr,
	seed_pt: [3]f64,
	step_mm: f64,
	max_steps: int,
	tol: f64,
	allocator: mem.Allocator,
) -> (
	pts: [][3]f64,
	closed: bool,
	ok: bool,
) {
	if !(step_mm > 0) || !(tol > 0) || max_steps < 4 {return nil, false, false}
	for k in 0..<3 {
		if !(seed_pt[k] == seed_pt[k]) {return nil, false, false}
	}
	start, seeded := ssi_project_surfaces(fa, fb, data_a, data_b, seed_pt, tol)
	if !seeded {return nil, false, false}
	out := make([dynamic][3]f64, 0, max_steps + 1, allocator)
	defer delete(out)
	append(&out, start)
	prev := start
	prev_dir: [3]f64
	have_dir := false
	for len(out) <= max_steps {
		_, ga := fa(data_a, prev)
		_, gb := fb(data_b, prev)
		tangent := ssi_unit(ssi_cross(ga, gb))
		if ssi_length(tangent) == 0 {break}
		if have_dir && ssi_dot(tangent, prev_dir) < 0 {tangent = -tangent}
		prev_dir = tangent
		have_dir = true
		step := step_mm
		next: [3]f64
		advanced := false
		for _ in 0..<8 {
			predicted := prev + tangent*step
			cand, good := ssi_project_surfaces(fa, fb, data_a, data_b, predicted, tol)
			if good && ssi_length(cand - predicted) <= step && ssi_dot(cand - prev, tangent) > 0 {
				next = cand
				advanced = true
				break
			}
			step *= 0.5
		}
		if !advanced {break}
		// Closure: a point that comes back within a step of the seed while still
		// travelling away from the previous point closes the loop.
		if len(out) >= 4 &&
		   ssi_length(next - out[0]) <= 1.25*step_mm &&
		   ssi_dot(next - prev, out[0] - prev) > 0 {
			append(&out, out[0])
			closed = true
			break
		}
		append(&out, next)
		prev = next
	}
	if len(out) < 2 {return nil, false, false}
	return ssi_copy(out[:], allocator), closed, true
}

// Traces one closed or bounded 3D intersection curve of two cylinders (Steinmetz
// bicylinder, unequal-radius perpendicular cylinders, or angled cylinders) from a
// seed that already lies on both surfaces.
trace_cylinder_cylinder_curve :: proc(
	a, b: SSI_Cylinder,
	seed_pt: [3]f64,
	step_mm := 0.5,
	max_steps := 1024,
	tol := 1e-9,
	allocator := context.allocator,
) -> (
	pts: [][3]f64,
	closed: bool,
	ok: bool,
) {
	if !(a.radius > 0) || !(b.radius > 0) ||
	   ssi_length(ssi_unit(a.axis)) == 0 || ssi_length(ssi_unit(b.axis)) == 0 {
		return nil, false, false
	}
	hand_a, hand_b := a, b
	return ssi_trace_analytic(
		ssi_cylinder_residual_entry,
		ssi_cylinder_residual_entry,
		&hand_a,
		&hand_b,
		seed_pt,
		step_mm,
		max_steps,
		tol,
		allocator,
	)
}

// Traces one sphere/cylinder intersection curve (a Viviani figure-eight when the
// cylinder is internally tangent to the sphere) from a seed on both surfaces.
trace_sphere_cylinder_curve :: proc(
	s: SSI_Sphere,
	c: SSI_Cylinder,
	seed_pt: [3]f64,
	step_mm := 0.5,
	max_steps := 1024,
	tol := 1e-9,
	allocator := context.allocator,
) -> (
	pts: [][3]f64,
	closed: bool,
	ok: bool,
) {
	if !(s.radius > 0) || !(c.radius > 0) || ssi_length(ssi_unit(c.axis)) == 0 {
		return nil, false, false
	}
	hand_s, hand_c := s, c
	return ssi_trace_analytic(
		ssi_sphere_residual_entry,
		ssi_cylinder_residual_entry,
		&hand_s,
		&hand_c,
		seed_pt,
		step_mm,
		max_steps,
		tol,
		allocator,
	)
}
