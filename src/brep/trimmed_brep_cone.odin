package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:step_brep"

// Role:   Conical / frustum builders for the trimmed analytic B-Rep solid model.
// Wiring: tbrep_make_cone / tbrep_make_frustum -> tbrep_add_cone_face (CONICAL_SURFACE)
//         + tbrep_add_plane_face disk caps -> tbrep_tessellate / tbrep_cut_plane.
// Note:   `tbrep_finite*`, `tbrep_make_frame` and the vec3 helpers in
//         trimmed_brep.odin are @(private = "file"), so the `tbco_` copies below
//         keep this file self-contained instead of widening that file's API.

@(private = "file")
tbco_finite :: #force_inline proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x)
}

@(private = "file")
tbco_finite3 :: #force_inline proc(p: [3]f64) -> bool {
	return tbco_finite(p[0]) && tbco_finite(p[1]) && tbco_finite(p[2])
}

@(private = "file")
tbco_dot3 :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
tbco_cross3 :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

@(private = "file")
tbco_norm3 :: proc(v: [3]f64) -> (u: [3]f64, ok: bool) {
	if !tbco_finite3(v) {
		return {}, false
	}
	l := math.sqrt(tbco_dot3(v, v))
	if !(l > 1e-12) || !tbco_finite(l) {
		return {}, false
	}
	return [3]f64{v[0] / l, v[1] / l, v[2] / l}, true
}

// Right-handed placement with z_dir = normalized axis and x_dir Gram-Schmidt
// orthogonalized against it (y_dir = z_dir x x_dir).
@(private = "file")
tbco_make_frame :: proc(origin, x_dir, z_dir: [3]f64) -> (f: step_brep.Axis2_Placement_3D, ok: bool) {
	if !tbco_finite3(origin) {
		return {}, false
	}
	zn, zok := tbco_norm3(z_dir)
	if !zok {
		return {}, false
	}
	xn_raw, xok := tbco_norm3(x_dir)
	if !xok {
		return {}, false
	}
	proj := tbco_dot3(xn_raw, zn)
	xo := [3]f64{
		xn_raw[0] - proj * zn[0],
		xn_raw[1] - proj * zn[1],
		xn_raw[2] - proj * zn[2],
	}
	xn, xok2 := tbco_norm3(xo)
	if !xok2 {
		return {}, false
	}
	yn := tbco_cross3(zn, xn)
	return step_brep.Axis2_Placement_3D{
		origin = origin,
		z_dir  = zn,
		x_dir  = xn,
		y_dir  = yn,
	}, true
}

// Deterministic per-solid face id derived from the solid name and a tag, so two
// frustums in one model never collide on face provenance.
@(private = "file")
tbco_face_id :: proc(name: string, tag: u64) -> ir.Entity_Id {
	return ir.Entity_Id(ir.hash64_mix(ir.hash64_string(name) ~ tag))
}

// Appends one lateral CONICAL_SURFACE face.
//
// STEP cone parameterization (kept in sync with step_brep.analytic_surface_eval):
//   r(v) = base_radius + v*sin(semi_angle),  z(v) = v*cos(semi_angle)
// where `v` is generator arc length, so a frustum of axial extent `height` maps to
// the implicit rectangular UV domain [0, u_span] x [0, height / cos(semi_angle)].
tbrep_add_cone_face :: proc(
	s: ^TBRep_Solid,
	base_origin: [3]f64,
	x_dir: [3]f64,
	axis_dir: [3]f64,
	base_radius: f64,
	semi_angle_rad: f64,
	height: f64,
	u_span := 2.0 * math.PI,
	same_sense := true,
	id: ir.Entity_Id = 0,
) -> bool {
	if s == nil || !tbco_finite3(base_origin) || !tbco_finite3(x_dir) || !tbco_finite3(axis_dir) {
		return false
	}
	if !tbco_finite(base_radius) || !(base_radius >= 0) {
		return false
	}
	if !tbco_finite(height) || !(height > 0) {
		return false
	}
	if !tbco_finite(semi_angle_rad) || !(math.abs(semi_angle_rad) < 0.5 * math.PI) {
		return false
	}
	tan_a := math.tan(semi_angle_rad)
	cos_a := math.cos(semi_angle_rad)
	if !tbco_finite(tan_a) || !tbco_finite(cos_a) || !(cos_a > 1e-12) {
		return false
	}
	// Scale-covariant tolerance for pointed cones where r + h*tan(atan2(-r, h)) can hit -ULP.
	top_radius := base_radius + height * tan_a
	apex_tol := 1e-12 * max(1.0, math.abs(base_radius) + math.abs(height*tan_a))
	if !tbco_finite(top_radius) || !(top_radius >= -apex_tol) {
		return false
	}
	if !tbco_finite(u_span) || !(u_span > 0) || u_span > 2.0 * math.PI + 1e-9 {
		return false
	}
	frame, fok := tbco_make_frame(base_origin, x_dir, axis_dir)
	if !fok {
		return false
	}
	v_span := height / cos_a
	// Clamp narrowing cone at its apex so r(v) never crosses zero into the opposite nappe.
	if top_radius <= 0 && base_radius > 0 && semi_angle_rad < 0 {
		v_apex := -base_radius / math.sin(semi_angle_rad)
		if tbco_finite(v_apex) && v_apex > 0 {
			v_span = min(v_span, v_apex)
		}
	}
	if !tbco_finite(v_span) || !(v_span > 0) {
		return false
	}

	alloc := s.allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	face_id := id
	if face_id == 0 {
		face_id = ir.Entity_Id(ir.hash64_mix(u64(len(s.faces)) ~ ir.hash64_string(s.name)))
	}
	// `rect` and `loops` are handed to the face (freed by tbrep_destroy).
	rect := make([][2]f64, 4, alloc)
	rect[0] = {0, 0}
	rect[1] = {u_span, 0}
	rect[2] = {u_span, v_span}
	rect[3] = {0, v_span}
	loops := make([]TBRep_Loop, 1, alloc)
	loops[0] = TBRep_Loop{
		uv_pts    = rect,
		is_outer  = true,
		entity_id = ir.Entity_Id(ir.hash64_mix(u64(face_id) ~ 0x601)),
	}
	append(&s.faces, TBRep_Face{
		id          = face_id,
		surf_kind   = .Analytic,
		analytic    = step_brep.Analytic_Surface{kind = .Cone, frame = frame, radius = base_radius, semi_angle = semi_angle_rad},
		nurbs_index = -1,
		same_sense  = same_sense,
		loops       = loops,
		u_min       = 0,
		u_max       = u_span,
		v_min       = 0,
		v_max       = v_span,
	})
	return true
}

// Closed analytic frustum along +Z from `base_center`: one lateral CONICAL_SURFACE
// plus bottom/top planar disk caps. Degenerate caps (radius 0) are skipped, which
// makes the same routine build a pointed cone upward (`r_top == 0`) or downward
// (`r_bottom == 0`).
tbrep_make_frustum :: proc(
	name: string,
	base_center: [3]f64,
	r_bottom: f64,
	r_top: f64,
	height: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbco_finite3(base_center) {
		return {}, false
	}
	if !tbco_finite(height) || !(height > 0) {
		return {}, false
	}
	if !tbco_finite(r_bottom) || !(r_bottom >= 0) || !tbco_finite(r_top) || !(r_top >= 0) {
		return {}, false
	}
	if !(r_bottom + r_top > 0) {
		return {}, false
	}
	n := clamp(segs, 8, 128)
	tbrep_init(&s, name, allocator)

	// tan(semi_angle) = (r_top - r_bottom) / height, with |semi_angle| < pi/2 for
	// every finite height > 0.
	semi_angle := math.atan2(r_top - r_bottom, height)
	top_center := [3]f64{base_center[0], base_center[1], base_center[2] + height}

	all_ok := tbrep_add_cone_face(
		&s,
		base_center,
		{1, 0, 0},
		{0, 0, 1},
		r_bottom,
		semi_angle,
		height,
		2.0 * math.PI,
		true,
		tbco_face_id(name, 0x1),
	)

	// Bottom cap (-Z outward): uv in the (x, y) plane of a -Z frame.
	if r_bottom > 0 {
		bot := make([][2]f64, n, s.allocator)
		defer delete(bot, s.allocator)
		for i in 0 ..< n {
			ang := 2.0 * math.PI * f64(i) / f64(n)
			bot[i] = {r_bottom * math.cos(ang), r_bottom * math.sin(ang)}
		}
		if !tbrep_add_plane_face(&s, base_center, {1, 0, 0}, {0, 0, -1}, bot[:], nil, true, tbco_face_id(name, 0x2)) {
			all_ok = false
		}
	}

	// Top cap (+Z outward).
	if r_top > 0 {
		top := make([][2]f64, n, s.allocator)
		defer delete(top, s.allocator)
		for i in 0 ..< n {
			ang := 2.0 * math.PI * f64(i) / f64(n)
			top[i] = {r_top * math.cos(ang), r_top * math.sin(ang)}
		}
		if !tbrep_add_plane_face(&s, top_center, {1, 0, 0}, {0, 0, 1}, top[:], nil, true, tbco_face_id(name, 0x3)) {
			all_ok = false
		}
	}

	if !all_ok {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// Pointed cone with its apex one `height` above the base disk of `radius`.
tbrep_make_cone :: proc(
	name: string,
	base_center: [3]f64,
	radius: f64,
	height: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	return tbrep_make_frustum(name, base_center, radius, 0, height, segs, allocator)
}

// Exact frustum volume: pi*h/3 * (r_b^2 + r_b*r_t + r_t^2). Reduces to the
// cylinder (r_b == r_t) and the cone (r_t == 0 or r_b == 0) as special cases.
tbrep_frustum_volume :: proc(r_bottom, r_top, height: f64) -> f64 {
	if !tbco_finite(r_bottom) || !tbco_finite(r_top) || !tbco_finite(height) ||
	   r_bottom < 0 || r_top < 0 || !(height > 0) || !(r_bottom + r_top > 0) {
		return 0
	}
	return math.PI * height / 3.0 * (r_bottom * r_bottom + r_bottom * r_top + r_top * r_top)
}
