package brep

import "core:math"

// Role:   Zero-allocation structural validator for TBRep_Solid.
//         Checks analytic frames (finite, unit-length, orthogonal), UV domain
//         bounds, analytic radii, NURBS surface indices, and trim loops.
// Wiring: Callers gate a TBRep_Solid before tessellation or export; inspect
//         TBRep_Validation_Report.message for the first failing category.

TBRep_Validation_Report :: struct {
	valid:             bool,
	face_count:        int,
	loop_count:        int,
	hole_count:        int,
	degenerate_loops:  int,
	non_unit_frames:   int,
	non_finite_values: int,
	invalid_radii:     int,
	message:           string,
}

@(private = "file")
tbrep_validate_vec3_finite :: proc(v: [3]f64) -> bool {
	return tbrep_finite(v[0]) && tbrep_finite(v[1]) && tbrep_finite(v[2])
}

@(private = "file")
tbrep_validate_vec3_len :: proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
}

@(private = "file")
tbrep_validate_vec3_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}

// Validates a TBRep_Solid without allocating. Nil or empty solids, non-finite
// values, non-unit/non-orthogonal analytic frames, invalid UV domains,
// out-of-range NURBS indices, degenerate trim loops, and invalid analytic radii
// all produce valid = false with an actionable static message.
tbrep_validate_solid :: proc(s: ^TBRep_Solid) -> TBRep_Validation_Report {
	report: TBRep_Validation_Report

	if s == nil {
		report.valid = false
		report.message = "solid pointer is nil"
		return report
	}

	report.face_count = len(s.faces)
	if len(s.faces) == 0 {
		report.valid = false
		report.message = "solid has no faces"
		return report
	}

	bad_nurbs := 0

	for &face in s.faces {
		// Validate UV parameter domain for both analytic and NURBS faces.
		if !tbrep_finite(face.u_min) || !tbrep_finite(face.u_max) || !tbrep_finite(face.v_min) || !tbrep_finite(face.v_max) {
			report.non_finite_values += 1
		} else if !(face.u_max > face.u_min) || !(face.v_max > face.v_min) {
			report.non_unit_frames += 1
		}

		switch face.surf_kind {
		case .Analytic:
			frame := face.analytic.frame
			x_ok := tbrep_validate_vec3_finite(frame.x_dir)
			y_ok := tbrep_validate_vec3_finite(frame.y_dir)
			z_ok := tbrep_validate_vec3_finite(frame.z_dir)

			if !tbrep_validate_vec3_finite(frame.origin) {
				report.non_finite_values += 1
			}
			if !x_ok {
				report.non_finite_values += 1
			}
			if !y_ok {
				report.non_finite_values += 1
			}
			if !z_ok {
				report.non_finite_values += 1
			}

			if x_ok && y_ok && z_ok {
				x_len := tbrep_validate_vec3_len(frame.x_dir)
				y_len := tbrep_validate_vec3_len(frame.y_dir)
				z_len := tbrep_validate_vec3_len(frame.z_dir)
				xy_dot := tbrep_validate_vec3_dot(frame.x_dir, frame.y_dir)
				yz_dot := tbrep_validate_vec3_dot(frame.y_dir, frame.z_dir)
				zx_dot := tbrep_validate_vec3_dot(frame.z_dir, frame.x_dir)
				zx_cross := [3]f64{
					frame.z_dir[1]*frame.x_dir[2] - frame.z_dir[2]*frame.x_dir[1],
					frame.z_dir[2]*frame.x_dir[0] - frame.z_dir[0]*frame.x_dir[2],
					frame.z_dir[0]*frame.x_dir[1] - frame.z_dir[1]*frame.x_dir[0],
				}
				left_handed := tbrep_validate_vec3_dot(zx_cross, frame.y_dir) <= 0
				non_unit := (math.abs(x_len - 1) > 1e-4) || (math.abs(y_len - 1) > 1e-4) || (math.abs(z_len - 1) > 1e-4)
				non_ortho := (math.abs(xy_dot) > 1e-3) || (math.abs(yz_dot) > 1e-3) || (math.abs(zx_dot) > 1e-3)
				if non_unit || non_ortho || left_handed {
					report.non_unit_frames += 1
				}
			}

			switch face.analytic.kind {
			case .Plane:
				// No radius or angle constraints.
			case .Cylinder, .Sphere:
				if !tbrep_finite(face.analytic.radius) {
					report.non_finite_values += 1
				} else if !(face.analytic.radius > 0) {
					report.invalid_radii += 1
				}
			case .Torus:
				if !tbrep_finite(face.analytic.radius) || !tbrep_finite(face.analytic.radius_minor) {
					report.non_finite_values += 1
				} else if !(face.analytic.radius > 0) || !(face.analytic.radius_minor > 0) || !(face.analytic.radius_minor < face.analytic.radius) {
					report.invalid_radii += 1
				}
			case .Cone:
				if !tbrep_finite(face.analytic.radius) || !tbrep_finite(face.analytic.semi_angle) {
					report.non_finite_values += 1
				} else if !(face.analytic.radius >= 0) || !(math.abs(face.analytic.semi_angle) < math.PI * 0.5) {
					report.invalid_radii += 1
				}
			}

		case .NURBS:
			if face.nurbs_index < 0 || face.nurbs_index >= len(s.nurbs_surfaces) {
				bad_nurbs += 1
			}
		}

		if len(face.loops) == 0 {
			report.degenerate_loops += 1
		}
		for &lp in face.loops {
			report.loop_count += 1
			if !lp.is_outer {
				report.hole_count += 1
			}
			if len(lp.uv_pts) < 3 {
				report.degenerate_loops += 1
			}
			for pt in lp.uv_pts {
				if !tbrep_finite(pt[0]) || !tbrep_finite(pt[1]) {
					report.non_finite_values += 1
				}
			}
		}
	}

	report.valid = (report.degenerate_loops == 0 && report.non_unit_frames == 0 && report.non_finite_values == 0 && report.invalid_radii == 0 && bad_nurbs == 0)

	switch {
	case report.non_finite_values > 0:
		report.message = "solid contains non-finite origin, direction, parameter, radius, or UV values"
	case report.non_unit_frames > 0:
		report.message = "solid has a non-unit or non-orthogonal analytic frame, or an invalid UV domain (u_max/v_max must exceed u_min/v_min)"
	case report.degenerate_loops > 0:
		report.message = "solid has a degenerate trim loop with fewer than 3 UV points"
	case report.invalid_radii > 0:
		report.message = "solid has an invalid analytic radius (Cylinder/Sphere/Torus radius must be > 0, Torus minor_r must be < major_r, Cone radius >= 0 and |semi_angle| < pi/2)"
	case bad_nurbs > 0:
		report.message = "solid references a NURBS surface index outside nurbs_surfaces bounds"
	case:
		report.message = "solid passed analytic/NURBS B-Rep validation"
	}

	return report
}
