package step_brep

import "core:math"
import p21 "hwcad:step_p21"

// Role: Analytic STEP surface/curve extraction and exact evaluation (plane, cylinder, cone, sphere, torus).
// Wiring: Uses src/step_p21 entity lookup; complements extract.odin NURBS extraction for full B-rep ingestion.

Axis2_Placement_3D :: struct {
	origin: [3]f64,
	z_dir:  [3]f64, // Axis direction (unit)
	x_dir:  [3]f64, // Reference direction (unit, orthogonalized)
	y_dir:  [3]f64, // z_dir x x_dir (unit)
}

Analytic_Surface_Kind :: enum u8 {
	Plane,
	Cylinder,
	Cone,
	Sphere,
	Torus,
}

Analytic_Surface :: struct {
	kind:         Analytic_Surface_Kind,
	frame:        Axis2_Placement_3D,
	radius:       f64, // Cylinder, Cone (base), Sphere, Torus (major)
	radius_minor: f64, // Torus (minor)
	semi_angle:   f64, // Cone half-angle (radians)
}

Analytic_Curve_Kind :: enum u8 {
	Line,
	Circle,
	Ellipse,
}

Analytic_Curve :: struct {
	kind:   Analytic_Curve_Kind,
	frame:  Axis2_Placement_3D, // Line uses origin + z_dir as direction
	r1:     f64,                // Circle radius / Ellipse semi_axis_1
	r2:     f64,                // Ellipse semi_axis_2
	is_2d:  bool,               // True for 2D UV pcurve entities (DEFINITIONAL_REPRESENTATION)
}

vec3_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

vec3_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return {
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

vec3_norm :: proc(v: [3]f64) -> ([3]f64, bool) {
	l := math.sqrt(vec3_dot(v, v))
	if l < 1e-18 {
		return {0, 0, 1}, false
	}
	return {v[0] / l, v[1] / l, v[2] / l}, true
}

resolve_direction_any :: proc(f: ^p21.File, id: u32) -> (dir: [3]f64, is_2d: bool, ok: bool) {
	ent, found := p21.file_find_entity(f, id)
	if !found || ent.type_name != "DIRECTION" {
		return {}, false, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	if pa.top.count < 2 { return {}, false, false }
	list := pa.values[pa.top.offset + 1]
	if list.kind != .List || list.list.count < 2 { return {}, false, false }
	is_2d = list.list.count == 2
	z := pa.values[list.list.offset + 2].real_val if !is_2d else 0.0
	raw := [3]f64{
		pa.values[list.list.offset + 0].real_val,
		pa.values[list.list.offset + 1].real_val,
		z,
	}
	n, ok_n := vec3_norm(raw)
	return n, is_2d, ok_n
}

resolve_direction :: proc(f: ^p21.File, id: u32) -> ([3]f64, bool) {
	d, _, ok := resolve_direction_any(f, id)
	return d, ok
}

resolve_cartesian_point_any :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> (pt: [3]f64, is_2d: bool, ok: bool) {
	ent, found := p21.file_find_entity(f, id)
	if !found || ent.type_name != "CARTESIAN_POINT" {
		return {}, false, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	if pa.top.count < 2 { return {}, false, false }
	list := pa.values[pa.top.offset + 1]
	if list.kind != .List || list.list.count < 2 { return {}, false, false }
	is_2d = list.list.count == 2
	z := pa.values[list.list.offset + 2].real_val * scale_mm if !is_2d else 0.0
	return {
		pa.values[list.list.offset + 0].real_val * scale_mm,
		pa.values[list.list.offset + 1].real_val * scale_mm,
		z,
	}, is_2d, true
}

resolve_axis2_placement_any :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> (frame: Axis2_Placement_3D, is_2d: bool, ok: bool) {
	ent, found := p21.file_find_entity(f, id)
	if !found { return {}, false, false }
	if ent.type_name == "AXIS2_PLACEMENT_2D" {
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		if pa.top.count < 2 || pa.values[pa.top.offset + 1].kind != .Ref { return {}, true, false }
		origin, _, ok_o := resolve_cartesian_point_any(f, pa.values[pa.top.offset + 1].ref_id, 1.0)
		if !ok_o { return {}, true, false }
		x := [3]f64{1, 0, 0}
		if pa.top.count >= 3 && pa.values[pa.top.offset + 2].kind == .Ref {
			if dx, _, ok_x := resolve_direction_any(f, pa.values[pa.top.offset + 2].ref_id); ok_x {
				x = dx
			}
		}
		return build_ortho_frame(origin, {0, 0, 1}, x, true), true, true
	}
	if ent.type_name != "AXIS2_PLACEMENT_3D" {
		return {}, false, false
	}
	fr, ok_f := resolve_axis2_placement(f, id, scale_mm)
	return fr, false, ok_f
}

build_ortho_frame :: proc(origin, z_raw: [3]f64, x_opt: [3]f64, has_x: bool) -> Axis2_Placement_3D {
	z, ok_z := vec3_norm(z_raw)
	if !ok_z { z = {0, 0, 1} }
	x_seed := x_opt
	if !has_x {
		x_seed = {1, 0, 0} if math.abs(z[0]) < 0.9 else {0, 1, 0}
	}
	// Gram-Schmidt orthogonalization against z.
	d := vec3_dot(x_seed, z)
	x_ortho := [3]f64{x_seed[0] - d * z[0], x_seed[1] - d * z[1], x_seed[2] - d * z[2]}
	x, ok_x := vec3_norm(x_ortho)
	if !ok_x {
		alt := [3]f64{1, 0, 0} if math.abs(z[0]) < 0.9 else {0, 1, 0}
		d2 := vec3_dot(alt, z)
		x, _ = vec3_norm({alt[0] - d2 * z[0], alt[1] - d2 * z[1], alt[2] - d2 * z[2]})
	}
	y := vec3_cross(z, x)
	return Axis2_Placement_3D{origin = origin, z_dir = z, x_dir = x, y_dir = y}
}

resolve_axis2_placement :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> (Axis2_Placement_3D, bool) {
	ent, ok := p21.file_find_entity(f, id)
	if !ok || ent.type_name != "AXIS2_PLACEMENT_3D" {
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	if pa.top.count < 2 || pa.values[pa.top.offset + 1].kind != .Ref {
		return {}, false
	}
	origin, ok_o := resolve_cartesian_point(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
	if !ok_o { return {}, false }

	z := [3]f64{0, 0, 1}
	if pa.top.count >= 3 {
		zv := &pa.values[pa.top.offset + 2]
		if zv.kind == .Ref {
			dz, ok_z := resolve_direction(f, zv.ref_id)
			if !ok_z { return {}, false }
			z = dz
		} else if zv.kind != .Null {
			return {}, false
		}
	}
	x := [3]f64{1, 0, 0}
	has_x := false
	if pa.top.count >= 4 {
		xv := &pa.values[pa.top.offset + 3]
		if xv.kind == .Ref {
			dx, ok_x := resolve_direction(f, xv.ref_id)
			if !ok_x { return {}, false }
			x = dx
			has_x = true
		} else if xv.kind != .Null {
			return {}, false
		}
	}
	return build_ortho_frame(origin, z, x, has_x), true
}

extract_analytic_surface :: proc(f: ^p21.File, ent: ^p21.Entity, scale_mm := 1.0, angle_scale_rad := 1.0) -> (Analytic_Surface, bool) {
	if ent.is_complex { return {}, false }
	// Filter entity kind BEFORE parsing arguments (skips ~97% of entities on typical STEP files).
	switch ent.type_name {
	case "PLANE", "CYLINDRICAL_SURFACE", "CONICAL_SURFACE", "SPHERICAL_SURFACE", "TOROIDAL_SURFACE":
	case:
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	if pa.top.count < 2 || pa.values[pa.top.offset + 1].kind != .Ref {
		return {}, false
	}
	frame, ok_f := resolve_axis2_placement(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
	if !ok_f { return {}, false }

	is_pos_fin :: proc(v: f64) -> bool {
		return v > 0 && v * 0.0 == 0.0
	}

	switch ent.type_name {
	case "PLANE":
		return Analytic_Surface{kind = .Plane, frame = frame}, true
	case "CYLINDRICAL_SURFACE":
		if pa.top.count < 3 { return {}, false }
		r := pa.values[pa.top.offset + 2].real_val * scale_mm
		if !is_pos_fin(r) { return {}, false }
		return Analytic_Surface{kind = .Cylinder, frame = frame, radius = r}, true
	case "CONICAL_SURFACE":
		if pa.top.count < 4 { return {}, false }
		r := pa.values[pa.top.offset + 2].real_val * scale_mm
		ang := pa.values[pa.top.offset + 3].real_val * angle_scale_rad
		if !(r >= 0 && r * 0.0 == 0.0) || !(ang > 0 && ang < math.PI * 0.5) {
			return {}, false
		}
		return Analytic_Surface{kind = .Cone, frame = frame, radius = r, semi_angle = ang}, true
	case "SPHERICAL_SURFACE":
		if pa.top.count < 3 { return {}, false }
		r := pa.values[pa.top.offset + 2].real_val * scale_mm
		if !is_pos_fin(r) { return {}, false }
		return Analytic_Surface{kind = .Sphere, frame = frame, radius = r}, true
	case "TOROIDAL_SURFACE":
		if pa.top.count < 4 { return {}, false }
		rmaj := pa.values[pa.top.offset + 2].real_val * scale_mm
		rmin := pa.values[pa.top.offset + 3].real_val * scale_mm
		if !is_pos_fin(rmaj) || !is_pos_fin(rmin) { return {}, false }
		return Analytic_Surface{kind = .Torus, frame = frame, radius = rmaj, radius_minor = rmin}, true
	}
	return {}, false
}

extract_analytic_curve :: proc(f: ^p21.File, ent: ^p21.Entity, scale_mm := 1.0) -> (Analytic_Curve, bool) {
	if ent.is_complex { return {}, false }
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	switch ent.type_name {
	case "LINE":
		if pa.top.count < 3 || pa.values[pa.top.offset + 1].kind != .Ref || pa.values[pa.top.offset + 2].kind != .Ref {
			return {}, false
		}
		origin, pt_2d, ok_o := resolve_cartesian_point_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
		if !ok_o { return {}, false }
		vec_ent, ok_v := p21.file_find_entity(f, pa.values[pa.top.offset + 2].ref_id)
		if !ok_v || vec_ent.type_name != "VECTOR" { return {}, false }
		vpa := p21.parse_args(vec_ent.args_raw, context.temp_allocator)
		if vpa.top.count < 3 || vpa.values[vpa.top.offset + 1].kind != .Ref { return {}, false }
		dir, dir_2d, ok_d := resolve_direction_any(f, vpa.values[vpa.top.offset + 1].ref_id)
		if !ok_d { return {}, false }
		is_2d := pt_2d || dir_2d
		mag := vpa.values[vpa.top.offset + 2].real_val * (1.0 if is_2d else scale_mm)
		frame := build_ortho_frame(origin, dir, {}, false)
		return Analytic_Curve{kind = .Line, frame = frame, r1 = mag, is_2d = is_2d}, true
	case "CIRCLE":
		if pa.top.count < 3 || pa.values[pa.top.offset + 1].kind != .Ref { return {}, false }
		frame, is_2d, ok_f := resolve_axis2_placement_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
		if !ok_f { return {}, false }
		s := 1.0 if is_2d else scale_mm
		return Analytic_Curve{kind = .Circle, frame = frame, r1 = pa.values[pa.top.offset + 2].real_val * s, is_2d = is_2d}, true
	case "ELLIPSE":
		if pa.top.count < 4 || pa.values[pa.top.offset + 1].kind != .Ref { return {}, false }
		frame, is_2d, ok_f := resolve_axis2_placement_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
		if !ok_f { return {}, false }
		s := 1.0 if is_2d else scale_mm
		return Analytic_Curve{
			kind  = .Ellipse,
			frame = frame,
			r1    = pa.values[pa.top.offset + 2].real_val * s,
			r2    = pa.values[pa.top.offset + 3].real_val * s,
			is_2d = is_2d,
		}, true
	}
	return {}, false
}

// Exact signed distance from point p to an analytic STEP surface (positive = outside/normal side).
analytic_surface_signed_distance :: proc(s: ^Analytic_Surface, p: [3]f64) -> f64 {
	d := [3]f64{p[0] - s.frame.origin[0], p[1] - s.frame.origin[1], p[2] - s.frame.origin[2]}
	lx := vec3_dot(d, s.frame.x_dir)
	ly := vec3_dot(d, s.frame.y_dir)
	lz := vec3_dot(d, s.frame.z_dir)
	rho := math.sqrt(lx * lx + ly * ly)
	switch s.kind {
	case .Plane:
		return lz
	case .Cylinder:
		return rho - s.radius
	case .Sphere:
		return math.sqrt(lx * lx + ly * ly + lz * lz) - s.radius
	case .Torus:
		q := rho - s.radius
		return math.sqrt(q * q + lz * lz) - s.radius_minor
	case .Cone:
		// Exact distance to the single positive-radius nappe (r(t) = s.radius + t*sa >= 0).
		ca := math.cos(s.semi_angle)
		sa := math.sin(s.semi_angle)
		dr := rho - s.radius
		// Projection along generator ray from (s.radius, 0) in (rho, z) plane.
		s_proj := dr * sa + lz * ca
		s_apex := -s.radius / sa if sa > 1e-12 else -1e308
		if s_proj < s_apex {
			return math.sqrt(rho * rho + (lz - (-s.radius * ca / sa)) * (lz - (-s.radius * ca / sa)))
		}
		return dr * ca - lz * sa
	}
	return 0
}

// Exact surface point & outward unit normal at parametric (u, v).
analytic_surface_eval :: proc(s: ^Analytic_Surface, u, v: f64) -> (pos, norm: [3]f64) {
	f := s.frame
	local_p, local_n: [3]f64
	switch s.kind {
	case .Plane:
		local_p = {u, v, 0}
		local_n = {0, 0, 1}
	case .Cylinder:
		cu := math.cos(u); su := math.sin(u)
		local_p = {s.radius * cu, s.radius * su, v}
		local_n = {cu, su, 0}
	case .Cone:
		cu := math.cos(u); su := math.sin(u)
		ca := math.cos(s.semi_angle); sa := math.sin(s.semi_angle)
		r := s.radius + v * sa
		local_p = {r * cu, r * su, v * ca}
		local_n = {ca * cu, ca * su, -sa}
	case .Sphere:
		cu := math.cos(u); su := math.sin(u)
		cv := math.cos(v); sv := math.sin(v)
		local_n = {cv * cu, cv * su, sv}
		local_p = {s.radius * local_n[0], s.radius * local_n[1], s.radius * local_n[2]}
	case .Torus:
		cu := math.cos(u); su := math.sin(u)
		cv := math.cos(v); sv := math.sin(v)
		r := s.radius + s.radius_minor * cv
		local_p = {r * cu, r * su, s.radius_minor * sv}
		local_n = {cv * cu, cv * su, sv}
	}
	pos = {
		f.origin[0] + local_p[0] * f.x_dir[0] + local_p[1] * f.y_dir[0] + local_p[2] * f.z_dir[0],
		f.origin[1] + local_p[0] * f.x_dir[1] + local_p[1] * f.y_dir[1] + local_p[2] * f.z_dir[1],
		f.origin[2] + local_p[0] * f.x_dir[2] + local_p[1] * f.y_dir[2] + local_p[2] * f.z_dir[2],
	}
	norm = {
		local_n[0] * f.x_dir[0] + local_n[1] * f.y_dir[0] + local_n[2] * f.z_dir[0],
		local_n[0] * f.x_dir[1] + local_n[1] * f.y_dir[1] + local_n[2] * f.z_dir[1],
		local_n[0] * f.x_dir[2] + local_n[1] * f.y_dir[2] + local_n[2] * f.z_dir[2],
	}
	return pos, norm
}
