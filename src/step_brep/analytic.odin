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

is_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v)
}

is_finite3 :: proc(v: [3]f64) -> bool {
	return is_finite(v[0]) && is_finite(v[1]) && is_finite(v[2])
}

// Read argument `i` as a strictly-positive, finite length in millimetres.
// Rejects non-numeric kinds (`$`, `*`, `#ref`, lists, strings) and non-finite or
// non-positive magnitudes, so no NaN/Inf leaks into downstream geometry math.
read_len :: proc(pa: p21.Parsed_Args, i: u32, scale: f64) -> (f64, bool) {
	if int(i) >= len(pa.values) { return 0, false }
	v := &pa.values[i]
	raw: f64
	#partial switch v.kind {
	case .Real:
		raw = v.real_val
	case .Int:
		raw = f64(v.int_val)
	case:
		return 0, false
	}
	if !(raw > 0) || !is_finite(raw) { return 0, false }
	out := raw * scale
	if !is_finite(out) { return 0, false }
	return out, true
}

// Gram-Schmidt projection of `seed` onto the plane orthogonal to `z`, normalized.
ortho_project :: proc(seed, z: [3]f64) -> ([3]f64, bool) {
	d := vec3_dot(seed, z)
	return vec3_norm({seed[0] - d * z[0], seed[1] - d * z[1], seed[2] - d * z[2]})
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
	// Gram-Schmidt orthogonalization against z. When x_seed is (anti)parallel to
	// z the projection collapses to ~0, so reseed from a fixed axis chosen to be
	// provably non-parallel to z instead of relying on the near-zero normalize.
	x: [3]f64
	ok_x: bool
	if math.abs(vec3_dot(x_seed, z)) > 1.0 - 1e-9 {
		alt := [3]f64{1, 0, 0} if math.abs(z[0]) < 0.9 else {0, 1, 0}
		x, ok_x = ortho_project(alt, z)
	} else {
		x, ok_x = ortho_project(x_seed, z)
	}
	if !ok_x {
		alt := [3]f64{1, 0, 0} if math.abs(z[0]) < 0.9 else {0, 1, 0}
		x, ok_x = ortho_project(alt, z)
		if !ok_x { x = {1, 0, 0} }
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
	// `resolve_cartesian_point_any` tolerates both 2- and 3-coordinate points.
	origin, _, ok_o := resolve_cartesian_point_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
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
	// Reject degenerate unit conversions up front: a zero/negative/non-finite
	// scale would silently collapse or poison every extracted parameter.
	if !(scale_mm > 0) || !is_finite(scale_mm) { return {}, false }
	if !(angle_scale_rad > 0) || !is_finite(angle_scale_rad) { return {}, false }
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

	switch ent.type_name {
	case "PLANE":
		if !is_finite3(frame.origin) { return {}, false }
		return Analytic_Surface{kind = .Plane, frame = frame}, true
	case "CYLINDRICAL_SURFACE":
		r, ok_r := read_len(pa, pa.top.offset + 2, scale_mm)
		if !ok_r { return {}, false }
		return Analytic_Surface{kind = .Cylinder, frame = frame, radius = r}, true
	case "CONICAL_SURFACE":
		if pa.top.count < 4 { return {}, false }
		// Cone base radius may legitimately be 0 (pure cone), so validate the kind
		// and finiteness here rather than through the strictly-positive read_len.
		rv := &pa.values[pa.top.offset + 2]
		raw_r: f64
		#partial switch rv.kind {
		case .Real: raw_r = rv.real_val
		case .Int:  raw_r = f64(rv.int_val)
		case: return {}, false
		}
		r := raw_r * scale_mm
		ang, ok_a := read_len(pa, pa.top.offset + 3, angle_scale_rad)
		if !(r >= 0 && is_finite(r)) || !ok_a || !(ang < math.PI * 0.5) {
			return {}, false
		}
		return Analytic_Surface{kind = .Cone, frame = frame, radius = r, semi_angle = ang}, true
	case "SPHERICAL_SURFACE":
		r, ok_r := read_len(pa, pa.top.offset + 2, scale_mm)
		if !ok_r { return {}, false }
		return Analytic_Surface{kind = .Sphere, frame = frame, radius = r}, true
	case "TOROIDAL_SURFACE":
		rmaj, ok_maj := read_len(pa, pa.top.offset + 2, scale_mm)
		rmin, ok_min := read_len(pa, pa.top.offset + 3, scale_mm)
		if !ok_maj || !ok_min { return {}, false }
		return Analytic_Surface{kind = .Torus, frame = frame, radius = rmaj, radius_minor = rmin}, true
	}
	return {}, false
}

extract_analytic_curve :: proc(f: ^p21.File, ent: ^p21.Entity, scale_mm := 1.0) -> (Analytic_Curve, bool) {
	if ent.is_complex { return {}, false }
	// Reject degenerate unit conversion up front (zero/negative/non-finite scale).
	if !(scale_mm > 0) || !is_finite(scale_mm) { return {}, false }
	// Filter entity kind BEFORE parsing arguments: most entities in a STEP file
	// are not analytic curves, so skip the parse entirely for them.
	switch ent.type_name {
	case "LINE", "CIRCLE", "ELLIPSE":
	case:
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	switch ent.type_name {
	case "LINE":
		if pa.top.count < 3 || pa.values[pa.top.offset + 1].kind != .Ref || pa.values[pa.top.offset + 2].kind != .Ref {
			return {}, false
		}
		// Resolve the point unscaled first: 2D pcurve coordinates live in
		// parametric (UV) space and must not be converted to millimetres.
		origin, pt_2d, ok_o := resolve_cartesian_point_any(f, pa.values[pa.top.offset + 1].ref_id, 1.0)
		if !ok_o { return {}, false }
		vec_ent, ok_v := p21.file_find_entity(f, pa.values[pa.top.offset + 2].ref_id)
		if !ok_v || vec_ent.type_name != "VECTOR" { return {}, false }
		vpa := p21.parse_args(vec_ent.args_raw, context.temp_allocator)
		if vpa.top.count < 3 || vpa.values[vpa.top.offset + 1].kind != .Ref { return {}, false }
		dir, dir_2d, ok_d := resolve_direction_any(f, vpa.values[vpa.top.offset + 1].ref_id)
		if !ok_d { return {}, false }
		is_2d := pt_2d || dir_2d
		if !is_2d {
			origin = {origin[0] * scale_mm, origin[1] * scale_mm, origin[2] * scale_mm}
		}
		mag, ok_m := read_len(vpa, vpa.top.offset + 2, 1.0 if is_2d else scale_mm)
		if !ok_m { return {}, false }
		frame := build_ortho_frame(origin, dir, {}, false)
		return Analytic_Curve{kind = .Line, frame = frame, r1 = mag, is_2d = is_2d}, true
	case "CIRCLE":
		if pa.top.count < 3 || pa.values[pa.top.offset + 1].kind != .Ref { return {}, false }
		frame, is_2d, ok_f := resolve_axis2_placement_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
		if !ok_f { return {}, false }
		r1, ok_r := read_len(pa, pa.top.offset + 2, 1.0 if is_2d else scale_mm)
		if !ok_r { return {}, false }
		return Analytic_Curve{kind = .Circle, frame = frame, r1 = r1, is_2d = is_2d}, true
	case "ELLIPSE":
		if pa.top.count < 4 || pa.values[pa.top.offset + 1].kind != .Ref { return {}, false }
		frame, is_2d, ok_f := resolve_axis2_placement_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
		if !ok_f { return {}, false }
		s := 1.0 if is_2d else scale_mm
		r1, ok_r1 := read_len(pa, pa.top.offset + 2, s)
		r2, ok_r2 := read_len(pa, pa.top.offset + 3, s)
		if !ok_r1 || !ok_r2 { return {}, false }
		return Analytic_Curve{
			kind  = .Ellipse,
			frame = frame,
			r1    = r1,
			r2    = r2,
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
	// NOTE: `rho` is only needed by the rotationally-symmetric arms, so it is
	// computed inside them instead of unconditionally before the switch.
	switch s.kind {
	case .Plane:
		return lz
	case .Cylinder:
		return math.sqrt(lx * lx + ly * ly) - s.radius
	case .Sphere:
		return math.sqrt(lx * lx + ly * ly + lz * lz) - s.radius
	case .Torus:
		rho := math.sqrt(lx * lx + ly * ly)
		q := rho - s.radius
		return math.sqrt(q * q + lz * lz) - s.radius_minor
	case .Cone:
		// NOTE: `v` is generator arc length, not height: r(v) = radius + v*sin(a)
		// and z(v) = v*cos(a) (see `analytic_surface_eval`). This parameterization is
		// deliberately kept in sync with src/brep/step_mesh.odin's cone tessellation.
		// Exact distance to the single positive-radius nappe (r(t) = radius + t*sa >= 0).
		rho := math.sqrt(lx * lx + ly * ly)
		ca := math.cos(s.semi_angle)
		sa := math.sin(s.semi_angle)
		dr := rho - s.radius
		// Projection along generator ray from (s.radius, 0) in the (rho, z) plane.
		s_proj := dr * sa + lz * ca
		if sa > 1e-12 {
			s_apex := -s.radius / sa
			if s_proj < s_apex {
				// Beyond the apex: the nearest point is the apex itself.
				apex_z := -s.radius * ca / sa
				dz := lz - apex_z
				return math.sqrt(rho * rho + dz * dz)
			}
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
