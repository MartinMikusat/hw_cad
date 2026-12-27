package brep

import "core:math"

// Role: Exact closed-form surface area and divergence-theorem volume directly on TBRep_Solid
// analytic faces (zero tessellation, zero heap allocation).
// Wiring: Consumes src/brep/trimmed_brep.odin solid/face/loop structs and the
// step_brep.analytic_surface_eval parameterization (Plane (u,v), Cylinder/Cone (u,v along frame z),
// Sphere (longitude u, latitude v), Torus (major u, minor v)).

@(private = "file")
tbsp_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbsp_finite3 :: proc(v: [3]f64) -> bool {
	return tbsp_finite(v[0]) && tbsp_finite(v[1]) && tbsp_finite(v[2])
}

@(private = "file")
tbsp_dot3 :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
tbsp_span_ok :: proc(span, target: f64) -> bool {
	return tbsp_finite(span) && math.abs(span - target) <= 1e-6 * math.max(1.0, math.abs(target))
}

@(private = "file")
tbsp_face_finite :: proc(f: ^TBRep_Face) -> bool {
	if f == nil || f.surf_kind != .Analytic {
		return false
	}
	a := f.analytic
	fr := a.frame
	if !tbsp_finite(f.u_min) || !tbsp_finite(f.u_max) || !tbsp_finite(f.v_min) || !tbsp_finite(f.v_max) {
		return false
	}
	if !tbsp_finite3(fr.origin) || !tbsp_finite3(fr.x_dir) || !tbsp_finite3(fr.y_dir) || !tbsp_finite3(fr.z_dir) {
		return false
	}
	if !tbsp_finite(a.radius) || !tbsp_finite(a.radius_minor) || !tbsp_finite(a.semi_angle) {
		return false
	}
	return true
}

// Exact shoelace signed area of a closed UV polygon. Loops with fewer than 3 points
// have zero area; the ring is implicitly closed from the last point back to the first.
tbrep_loop_signed_area_uv :: proc(uvs: [][2]f64) -> f64 {
	n := len(uvs)
	if n < 3 {
		return 0
	}
	sum := 0.0
	for i in 0 ..< n {
		a := uvs[i]
		b := uvs[(i + 1) % n]
		sum += a[0] * b[1] - b[0] * a[1]
	}
	return 0.5 * sum
}

// Net planar face area in UV: sum of |outer| loops minus sum of |hole| loops.
// When no loop carries is_outer, the largest-magnitude loop is treated as the outer loop.
@(private = "file")
tbsp_planar_net_area :: proc(f: ^TBRep_Face) -> (area: f64, ok: bool) {
	if len(f.loops) == 0 {
		return 0, true
	}
	has_outer_marker := false
	for lp in f.loops {
		if lp.is_outer {
			has_outer_marker = true
		}
	}
	max_abs := -1.0
	max_idx := -1
	for lp, li in f.loops {
		for pt in lp.uv_pts {
			if !tbsp_finite(pt[0]) || !tbsp_finite(pt[1]) {
				return 0, false
			}
		}
		a := math.abs(tbrep_loop_signed_area_uv(lp.uv_pts))
		if a > max_abs {
			max_abs = a
			max_idx = li
		}
	}
	outer_sum := 0.0
	hole_sum := 0.0
	for lp, li in f.loops {
		a := math.abs(tbrep_loop_signed_area_uv(lp.uv_pts))
		is_outer := lp.is_outer if has_outer_marker else (li == max_idx)
		if is_outer {
			outer_sum += a
		} else {
			hole_sum += a
		}
	}
	net := outer_sum - hole_sum
	if net < 0 {
		net = 0
	}
	if !tbsp_finite(net) {
		return 0, false
	}
	return net, true
}

// Exact total analytic surface area of a TBRep_Solid. Fails on nil, empty, non-finite,
// NURBS, or unknown-kind faces.
tbrep_analytic_surface_area :: proc(s: ^TBRep_Solid) -> (area: f64, ok: bool) {
	if s == nil || len(s.faces) == 0 {
		return 0, false
	}
	total := 0.0
	for &f in s.faces {
		if !tbsp_face_finite(&f) {
			return 0, false
		}
		a := f.analytic
		du := math.abs(f.u_max - f.u_min)
		dv := math.abs(f.v_max - f.v_min)
		face_area := 0.0
		switch a.kind {
		case .Plane:
			na, aok := tbsp_planar_net_area(&f)
			if !aok {
				return 0, false
			}
			face_area = na
		case .Cylinder:
			face_area = math.abs(a.radius) * du * dv
		case .Cone:
			sa := math.sin(a.semi_angle)
			r0 := math.abs(a.radius + f.v_min * sa)
			r1 := math.abs(a.radius + f.v_max * sa)
			face_area = 0.5 * du * (r0 + r1) * dv
		case .Sphere:
			face_area = 2.0 * du * a.radius * a.radius * 0.5 * math.abs(math.sin(f.v_max) - math.sin(f.v_min))
		case .Torus:
			face_area = du * dv * math.abs(a.radius) * math.abs(a.radius_minor)
		case:
			return 0, false
		}
		if !tbsp_finite(face_area) {
			return 0, false
		}
		total += face_area
	}
	if !tbsp_finite(total) {
		return 0, false
	}
	return total, true
}

// Exact integral over a face of (p . n_out) dA, where n_out = sign * analytic normal
// and p is the world position. Every branch is closed-form and exact for rectangular
// (u, v) domains. Cylinder/Cone include the dot(frame.origin, n) offset over the
// integrated u range (zero for full 2*pi turns, nonzero for partial patches).
@(private = "file")
tbsp_face_divergence_integral :: proc(f: ^TBRep_Face) -> (integral: f64, ok: bool) {
	if !tbsp_face_finite(f) {
		return 0, false
	}
	a := f.analytic
	fr := a.frame
	sign := 1.0 if f.same_sense else -1.0
	du := f.u_max - f.u_min
	dv := f.v_max - f.v_min
	sin_u0 := math.sin(f.u_min)
	sin_u1 := math.sin(f.u_max)
	cos_u0 := math.cos(f.u_min)
	cos_u1 := math.cos(f.u_max)
	// Frame-local components of the frame origin.
	ox := tbsp_dot3(fr.origin, fr.x_dir)
	oy := tbsp_dot3(fr.origin, fr.y_dir)
	oz := tbsp_dot3(fr.origin, fr.z_dir)

	res := 0.0
	switch a.kind {
	case .Plane:
		na, aok := tbsp_planar_net_area(f)
		if !aok {
			return 0, false
		}
		zl := math.sqrt(tbsp_dot3(fr.z_dir, fr.z_dir))
		if zl <= 1e-18 {
			return 0, false
		}
		origin_dot_n := tbsp_dot3(fr.origin, fr.z_dir) / zl
		res = sign * origin_dot_n * na
	case .Cylinder:
		r := a.radius
		// Integral of local normal (cos u, sin u, 0) over u in [u_min, u_max].
		nx := sin_u1 - sin_u0
		ny := cos_u0 - cos_u1
		offset := ox * nx + oy * ny
		// p_local . n_local = r (constant); dA = r du dv.
		res = sign * r * (offset * dv + r * du * dv)
	case .Cone:
		ca := math.cos(a.semi_angle)
		sa := math.sin(a.semi_angle)
		// r(v) = radius + v sin(a); integral over v of r(v) dv equals 0.5*(r0 + r1)*dv.
		r0 := a.radius + f.v_min * sa
		r1 := a.radius + f.v_max * sa
		r_int := 0.5 * (r0 + r1) * dv
		// Integral of local normal (ca cos u, ca sin u, -sa) over u in [u_min, u_max].
		nx := ca * (sin_u1 - sin_u0)
		ny := ca * (cos_u0 - cos_u1)
		nz := -sa * du
		offset := ox * nx + oy * ny + oz * nz
		// p_local . n_local = cos(a)*r(v) - sin(a)*z(v) = radius*cos(a), constant.
		res = sign * (offset * r_int + a.radius * ca * du * r_int)
	case .Sphere:
		r := a.radius
		sin_v0 := math.sin(f.v_min)
		sin_v1 := math.sin(f.v_max)
		// Integral of cos^2(v) dv and of cos(v)*sin(v) dv over v.
		int_cos2 := 0.5 * dv + 0.25 * (math.sin(2.0 * f.v_max) - math.sin(2.0 * f.v_min))
		int_cossin := 0.5 * (sin_v1 * sin_v1 - sin_v0 * sin_v0)
		// Integral of local_n * cos(v) over the (u, v) rectangle.
		mx := (sin_u1 - sin_u0) * int_cos2
		my := (cos_u0 - cos_u1) * int_cos2
		mz := du * int_cossin
		offset := ox * mx + oy * my + oz * mz
		// p_local . n_local = r; dA = r^2 cos(v) du dv.
		res = sign * (r * r * offset + r * r * r * du * (sin_v1 - sin_v0))
	case .Torus:
		big := a.radius
		small := a.radius_minor
		sin_v0 := math.sin(f.v_min)
		sin_v1 := math.sin(f.v_max)
		cos_v0 := math.cos(f.v_min)
		cos_v1 := math.cos(f.v_max)
		int_cos2 := 0.5 * dv + 0.25 * (math.sin(2.0 * f.v_max) - math.sin(2.0 * f.v_min))
		int_cossin := 0.5 * (sin_v1 * sin_v1 - sin_v0 * sin_v0)
		// Offset factor: integral of (R + r cos v) * local_n over the rectangle.
		iv_a := big * (sin_v1 - sin_v0) + small * int_cos2
		iv_b := big * (cos_v0 - cos_v1) + small * int_cossin
		offset := (ox * (sin_u1 - sin_u0) + oy * (cos_u0 - cos_u1)) * iv_a + oz * du * iv_b
		// Intrinsic factor: integral of (R + r cos v) * (R cos v + r) over v.
		iv_intrinsic := (big * big + small * small) * (sin_v1 - sin_v0) + big * small * dv + big * small * int_cos2
		// dA = r * (R + r cos v) du dv.
		res = sign * small * (offset + du * iv_intrinsic)
	case:
		return 0, false
	}
	if !tbsp_finite(res) {
		return 0, false
	}
	return res, true
}

// Exact enclosed volume of a TBRep_Solid. Single-face closed spheres and tori use the
// closed-form volume shortcut; all other solids use the Gauss divergence theorem
// V = (1/3) * sum_faces integral_F (p . n) dA.
// Returns (0, false) for nil, empty, non-finite, NURBS, or unknown-kind faces.
tbrep_analytic_volume :: proc(s: ^TBRep_Solid) -> (vol: f64, ok: bool) {
	if s == nil || len(s.faces) == 0 {
		return 0, false
	}
	if len(s.faces) == 1 {
		f := &s.faces[0]
		if !tbsp_face_finite(f) {
			return 0, false
		}
		a := f.analytic
		du := f.u_max - f.u_min
		dv := f.v_max - f.v_min
		if a.kind == .Sphere {
			if !tbsp_span_ok(du, 2.0 * math.PI) || !tbsp_span_ok(dv, math.PI) {
				return 0, false
			}
			r := math.abs(a.radius)
			v := (4.0 / 3.0) * math.PI * r * r * r
			if !tbsp_finite(v) {
				return 0, false
			}
			return v, true
		}
		if a.kind == .Torus {
			if !tbsp_span_ok(du, 2.0 * math.PI) || !tbsp_span_ok(dv, 2.0 * math.PI) {
				return 0, false
			}
			major := math.abs(a.radius)
			minor := math.abs(a.radius_minor)
			v := 2.0 * math.PI * math.PI * major * minor * minor
			if !tbsp_finite(v) {
				return 0, false
			}
			return v, true
		}
	}
	sum := 0.0
	for &f in s.faces {
		fi, fok := tbsp_face_divergence_integral(&f)
		if !fok {
			return 0, false
		}
		sum += fi
	}
	vol = sum / 3.0
	if !tbsp_finite(vol) {
		return 0, false
	}
	return vol, true
}
