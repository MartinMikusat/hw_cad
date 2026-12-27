package brep

import "core:math"

// Role:   Exact, zero-allocation analytic rigid-body transforms on TBRep_Solid —
//         translate, rotate about the world Z axis, and uniform scale — applied to
//         every .Analytic face frame (origin / x_dir / y_dir / z_dir), the radii, and
//         the length-carrying UV loop coordinates / parameter bounds.
// Wiring: Pose a solid after tbrep_make_box / tbrep_make_box_with_through_hole and
//         before tbrep_cut_plane, tbrep_tessellate, or STEP export.
// Notes:  All three entry points validate the WHOLE solid before touching it (nil
//         solid, non-finite argument, or any .NURBS face => `false` with no
//         mutation), so a rejected transform can never leave a half-posed solid.

@(private = "file")
tbx_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbx_finite3 :: proc(p: [3]f64) -> bool {
	return tbx_finite(p[0]) && tbx_finite(p[1]) && tbx_finite(p[2])
}

// Validation pass: true only when the solid exists, is non-empty, and every face is analytic.
@(private = "file")
tbx_all_analytic :: proc(s: ^TBRep_Solid) -> bool {
	if s == nil || len(s.faces) == 0 {
		return false
	}
	for &f in s.faces {
		if f.surf_kind != .Analytic {
			return false
		}
	}
	return true
}

// Rotate a world vector about +Z by (cos_a, sin_a); the Z component is untouched.
@(private = "file")
tbx_rot_z :: #force_inline proc(v: [3]f64, cos_a, sin_a: f64) -> [3]f64 {
	return [3]f64{v[0] * cos_a - v[1] * sin_a, v[0] * sin_a + v[1] * cos_a, v[2]}
}

@(private = "file")
tbx_scale_point :: #force_inline proc(p: [3]f64, factor: f64) -> [3]f64 {
	return [3]f64{p[0] * factor, p[1] * factor, p[2] * factor}
}

// Scale both UV coordinates of every trim loop (planes: both axes are lengths).
@(private = "file")
tbx_scale_uv_both :: proc(f: ^TBRep_Face, factor: f64) {
	for &loop in f.loops {
		for pi in 0 ..< len(loop.uv_pts) {
			loop.uv_pts[pi][0] *= factor
			loop.uv_pts[pi][1] *= factor
		}
	}
}

// Scale only the V (length) coordinate of every trim loop, leaving the U angle intact.
@(private = "file")
tbx_scale_uv_v_only :: proc(f: ^TBRep_Face, factor: f64) {
	for &loop in f.loops {
		for pi in 0 ..< len(loop.uv_pts) {
			loop.uv_pts[pi][1] *= factor
		}
	}
}

// Translate every analytic face frame origin by `delta` (world units).
// Returns false for a nil solid, an empty solid, a non-finite delta, overflow, or any .NURBS face.
tbrep_translate :: proc(s: ^TBRep_Solid, delta: [3]f64) -> bool {
	if s == nil || !tbx_finite3(delta) || !tbx_all_analytic(s) {
		return false
	}
	for &f in s.faces {
		o := f.analytic.frame.origin
		if !tbx_finite3([3]f64{o[0] + delta[0], o[1] + delta[1], o[2] + delta[2]}) {
			return false
		}
	}
	for &f in s.faces {
		o := f.analytic.frame.origin
		f.analytic.frame.origin = [3]f64{o[0] + delta[0], o[1] + delta[1], o[2] + delta[2]}
	}
	return true
}

// Rotate every analytic face frame (origin and all three axes) about the world Z axis
// by `angle_rad` (radians, counter-clockwise looking down -Z).
// Returns false for a nil solid, a non-finite angle, or any .NURBS face.
tbrep_rotate_z :: proc(s: ^TBRep_Solid, angle_rad: f64) -> bool {
	if s == nil {
		return false
	}
	if !tbx_finite(angle_rad) {
		return false
	}
	if !tbx_all_analytic(s) {
		return false
	}
	cos_a := math.cos(angle_rad)
	sin_a := math.sin(angle_rad)
	if !tbx_finite(cos_a) || !tbx_finite(sin_a) {
		return false
	}
	for &f in s.faces {
		fr := &f.analytic.frame
		fr.origin = tbx_rot_z(fr.origin, cos_a, sin_a)
		fr.x_dir = tbx_rot_z(fr.x_dir, cos_a, sin_a)
		fr.y_dir = tbx_rot_z(fr.y_dir, cos_a, sin_a)
		fr.z_dir = tbx_rot_z(fr.z_dir, cos_a, sin_a)
	}
	return true
}

// Uniformly scale every analytic face by `factor > 0`: frame origin, radii, and the
// length-valued parameter coordinates (planes scale both UV axes and bounds; cylinders
// and cones scale V only and keep the U angle; cones keep `semi_angle`; spheres and
// toruses keep their UV angles untouched).
// Returns false for a nil solid, a non-finite / non-positive factor, or any .NURBS face.
tbrep_scale_uniform :: proc(s: ^TBRep_Solid, factor: f64) -> bool {
	if s == nil || !tbx_finite(factor) || !(factor > 0.0) || !tbx_all_analytic(s) {
		return false
	}
	// Pre-check that scaling cannot overflow origins/bounds/radii or underflow positive radii to 0.
	for &f in s.faces {
		a := &f.analytic
		if !tbx_finite3(tbx_scale_point(a.frame.origin, factor)) {
			return false
		}
		switch a.kind {
		case .Plane:
			if !tbx_finite(f.u_min*factor) || !tbx_finite(f.u_max*factor) || !tbx_finite(f.v_min*factor) || !tbx_finite(f.v_max*factor) {
				return false
			}
		case .Cylinder, .Cone:
			rs := a.radius * factor
			if !tbx_finite(rs) || (a.radius > 0 && !(rs > 0)) || !tbx_finite(f.v_min*factor) || !tbx_finite(f.v_max*factor) {
				return false
			}
		case .Sphere:
			rs := a.radius * factor
			if !tbx_finite(rs) || (a.radius > 0 && !(rs > 0)) {
				return false
			}
		case .Torus:
			rs := a.radius * factor
			rms := a.radius_minor * factor
			if !tbx_finite(rs) || !tbx_finite(rms) || (a.radius > 0 && !(rs > 0)) || (a.radius_minor > 0 && !(rms > 0)) {
				return false
			}
		}
	}
	for &f in s.faces {
		a := &f.analytic
		a.frame.origin = tbx_scale_point(a.frame.origin, factor)
		switch a.kind {
		case .Plane:
			tbx_scale_uv_both(&f, factor)
			f.u_min = f.u_min * factor
			f.u_max = f.u_max * factor
			f.v_min = f.v_min * factor
			f.v_max = f.v_max * factor
		case .Cylinder:
			a.radius = a.radius * factor
			tbx_scale_uv_v_only(&f, factor)
			f.v_min = f.v_min * factor
			f.v_max = f.v_max * factor
		case .Cone:
			// semi_angle stays; only the axial V parameter is a length.
			a.radius = a.radius * factor
			tbx_scale_uv_v_only(&f, factor)
			f.v_min = f.v_min * factor
			f.v_max = f.v_max * factor
		case .Sphere:
			// UV parameters are angular; only the radius is a length.
			a.radius = a.radius * factor
		case .Torus:
			// UV parameters are angular; both radii are lengths.
			a.radius = a.radius * factor
			a.radius_minor = a.radius_minor * factor
		}
	}
	return true
}
