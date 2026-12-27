package brep

import "core:math"
import "core:slice"

// Role:   Exact, zero-allocation analytic mirror reflection on TBRep_Solid across an
//         arbitrary plane (origin, normal), plus axis-aligned convenience wrappers.
// Wiring: Pose a solid after tbrep_make_box / tbrep_make_box_with_through_hole and
//         before tbrep_cut_plane, tbrep_tessellate, or STEP export.
// Notes:  The whole solid is validated before any face is touched (nil solid, empty
//         face list, non-finite plane data, zero normal, or any .NURBS face =>
//         `false` with no mutation). Frame axes are reflected but y_dir is negated
//         to keep the frame right-handed; planar V coordinates and rotational U
//         coordinates/bounds are negated (with loop order reversed to preserve
//         UV winding). `same_sense` is left unchanged because reflecting `z_dir`
//         already reflects the outward normal.

@(private = "file")
tbm_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbm_finite3 :: proc(p: [3]f64) -> bool {
	return tbm_finite(p[0]) && tbm_finite(p[1]) && tbm_finite(p[2])
}

@(private = "file")
tbm_dot3 :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
tbm_reflect_point :: #force_inline proc(p, origin, n: [3]f64) -> [3]f64 {
	d := tbm_dot3([3]f64{p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]}, n)
	return [3]f64{p[0] - 2.0 * d * n[0], p[1] - 2.0 * d * n[1], p[2] - 2.0 * d * n[2]}
}

@(private = "file")
tbm_reflect_dir :: #force_inline proc(v, n: [3]f64) -> [3]f64 {
	d := tbm_dot3(v, n)
	return [3]f64{v[0] - 2.0 * d * n[0], v[1] - 2.0 * d * n[1], v[2] - 2.0 * d * n[2]}
}

@(private = "file")
tbm_neg3 :: #force_inline proc(v: [3]f64) -> [3]f64 {
	return [3]f64{-v[0], -v[1], -v[2]}
}

// Reflect every analytic face of `s` across the plane through `origin` with `normal`.
// Returns false for a nil solid, an empty face list, non-finite plane values, a
// non-positive normal length, or any .NURBS face; never partially mutates on failure.
tbrep_mirror_plane :: proc(s: ^TBRep_Solid, origin: [3]f64, normal: [3]f64) -> bool {
	if s == nil {
		return false
	}
	if len(s.faces) == 0 {
		return false
	}
	if !tbm_finite3(origin) || !tbm_finite3(normal) {
		return false
	}
	n_len := math.sqrt(tbm_dot3(normal, normal))
	if math.is_nan(n_len) || math.is_inf(n_len, 0) || !(n_len > 1e-12) {
		return false
	}
	for &f in s.faces {
		if f.surf_kind != .Analytic {
			return false
		}
		switch f.analytic.kind {
		case .Plane, .Cylinder, .Cone, .Sphere, .Torus:
		case:
			return false
		}
	}

	n := [3]f64{normal[0] / n_len, normal[1] / n_len, normal[2] / n_len}
	for &f in s.faces {
		fr := &f.analytic.frame
		fr.origin = tbm_reflect_point(fr.origin, origin, n)
		fr.x_dir = tbm_reflect_dir(fr.x_dir, n)
		fr.y_dir = tbm_neg3(tbm_reflect_dir(fr.y_dir, n))
		fr.z_dir = tbm_reflect_dir(fr.z_dir, n)

		switch f.analytic.kind {
		case .Plane:
			for &lp in f.loops {
				for &uv in lp.uv_pts {
					uv[1] = -uv[1]
				}
				slice.reverse(lp.uv_pts)
			}
			old_v_min := f.v_min
			old_v_max := f.v_max
			f.v_min = -old_v_max
			f.v_max = -old_v_min
		case .Cylinder, .Cone, .Sphere, .Torus:
			// U is the angle about z_dir; the reflected right-handed frame (R x, -R y)
			// runs U backwards, so negate U and swap bounds to reflect partial arcs properly.
			for &lp in f.loops {
				for &uv in lp.uv_pts {
					uv[0] = -uv[0]
				}
				slice.reverse(lp.uv_pts)
			}
			old_u_min := f.u_min
			old_u_max := f.u_max
			f.u_min = -old_u_max
			f.u_max = -old_u_min
		}
		// Do not flip same_sense: reflecting z_dir already reflects the outward normal,
		// and negating y_dir restored right-handedness (cross(x', -y') == z').
	}
	return true
}

// Reflect every analytic face across the YZ plane (x = 0).
tbrep_mirror_x :: proc(s: ^TBRep_Solid) -> bool {
	return tbrep_mirror_plane(s, [3]f64{0, 0, 0}, [3]f64{1, 0, 0})
}

// Reflect every analytic face across the XZ plane (y = 0).
tbrep_mirror_y :: proc(s: ^TBRep_Solid) -> bool {
	return tbrep_mirror_plane(s, [3]f64{0, 0, 0}, [3]f64{0, 1, 0})
}

// Reflect every analytic face across the XY plane (z = 0).
tbrep_mirror_z :: proc(s: ^TBRep_Solid) -> bool {
	return tbrep_mirror_plane(s, [3]f64{0, 0, 0}, [3]f64{0, 0, 1})
}
