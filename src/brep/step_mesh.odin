package brep

import "core:math"
import "hwcad:mesh"
import "hwcad:nurbs"
import "hwcad:sketch2d"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"
import poly "polygon:"

// Role: Tessellate real STEP ADVANCED_FACEs (analytic planes/cylinders/cones/spheres/tori + B-spline surfaces) into Tri_Mesh.
// Wiring: Uses STEP face loops, hw_polygon CDT and NURBS UV trimming with a full-grid fallback.

STEP_Tess_Stats :: struct {
	faces_total:   int,
	faces_plane:   int,
	faces_cyl:     int,
	faces_cone:    int,
	faces_sphere:  int,
	faces_torus:   int,
	faces_bspline: int,
	faces_skipped: int,
}

f32_pt :: proc(p: [3]f64) -> [3]f32 {
	return {f32(p[0]), f32(p[1]), f32(p[2])}
}

orient_tri_to_normal :: proc(a, b, c: [3]f64, target_n: [3]f64) -> [3][3]f32 {
	e1 := [3]f64{b[0] - a[0], b[1] - a[1], b[2] - a[2]}
	e2 := [3]f64{c[0] - a[0], c[1] - a[1], c[2] - a[2]}
	tn := step_brep.vec3_cross(e1, e2)
	if step_brep.vec3_dot(tn, target_n) < 0 {
		return {f32_pt(a), f32_pt(c), f32_pt(b)}
	}
	return {f32_pt(a), f32_pt(b), f32_pt(c)}
}

// Projects 3D point onto analytic surface's natural (u, v) parameters.
analytic_project_uv :: proc(s: ^step_brep.Analytic_Surface, p: [3]f64) -> [2]f64 {
	d := [3]f64{p[0] - s.frame.origin[0], p[1] - s.frame.origin[1], p[2] - s.frame.origin[2]}
	lx := step_brep.vec3_dot(d, s.frame.x_dir)
	ly := step_brep.vec3_dot(d, s.frame.y_dir)
	lz := step_brep.vec3_dot(d, s.frame.z_dir)
	switch s.kind {
	case .Plane:
		return {lx, ly}
	case .Cylinder:
		return {math.atan2(ly, lx), lz}
	case .Cone:
		ca := math.cos(s.semi_angle)
		v := lz / ca if math.abs(ca) > 1e-12 else lz
		return {math.atan2(ly, lx), v}
	case .Sphere:
		rho := math.sqrt(lx * lx + ly * ly)
		return {math.atan2(ly, lx), math.atan2(lz, rho)}
	case .Torus:
		rho := math.sqrt(lx * lx + ly * ly)
		return {math.atan2(ly, lx), math.atan2(lz, rho - s.radius)}
	}
	return {lx, ly}
}

unwrap_angle_seq :: proc(uvs: [][2]f64, wrap_v: bool) {
	if len(uvs) < 2 { return }
	for i := 1; i < len(uvs); i += 1 {
		du := uvs[i][0] - uvs[i - 1][0]
		for du > math.PI { uvs[i][0] -= 2.0 * math.PI; du -= 2.0 * math.PI }
		for du < -math.PI { uvs[i][0] += 2.0 * math.PI; du += 2.0 * math.PI }
		if wrap_v {
			dv := uvs[i][1] - uvs[i - 1][1]
			for dv > math.PI { uvs[i][1] -= 2.0 * math.PI; dv -= 2.0 * math.PI }
			for dv < -math.PI { uvs[i][1] += 2.0 * math.PI; dv += 2.0 * math.PI }
		}
	}
}

point_in_ring_2d :: proc(p: [2]f64, ring: [][2]f64) -> bool {
	inside := false
	n := len(ring)
	j := n - 1
	for i := 0; i < n; i += 1 {
		yi := ring[i][1]
		yj := ring[j][1]
		if (yi > p[1]) != (yj > p[1]) {
			xi := ring[i][0]
			xj := ring[j][0]
			xint := (xj - xi) * (p[1] - yi) / (yj - yi) + xi
			if p[0] < xint {
				inside = !inside
			}
		}
		j = i
	}
	return inside
}

// Triangulates a planar STEP face (with optional holes) using hw_polygon exact CDT.
tessellate_planar_face :: proc(
	s: ^step_brep.Analytic_Surface,
	rf: ^step_brep.Resolved_Face_Loops,
	out: ^[dynamic][3][3]f32,
) -> bool {
	scale_inv := i64(10_000)
	paths := make(poly.Paths64, len(rf.loops), context.temp_allocator)
	for loop, li in rf.loops {
		pts2d := make([][2]f64, len(loop.pts), context.temp_allocator)
		for p, pi in loop.pts {
			pts2d[pi] = analytic_project_uv(s, p)
		}
		paths[li] = sketch2d.loop_to_path64(pts2d, scale_inv, context.temp_allocator)
	}
	unioned, ok_u := poly.boolean(.Union, .Even_Odd, paths, nil, context.temp_allocator)
	if !ok_u || len(unioned) == 0 {
		return false
	}
	tris, ok_t := poly.triangulate(unioned, context.temp_allocator, true)
	if !ok_t || len(tris) == 0 {
		return false
	}
	tn := s.frame.z_dir if rf.same_sense else [3]f64{-s.frame.z_dir[0], -s.frame.z_dir[1], -s.frame.z_dir[2]}
	for tri in tris {
		if len(tri) != 3 { continue }
		p0, _ := step_brep.analytic_surface_eval(s, sketch2d.grid_to_mm(tri[0].x, scale_inv), sketch2d.grid_to_mm(tri[0].y, scale_inv))
		p1, _ := step_brep.analytic_surface_eval(s, sketch2d.grid_to_mm(tri[1].x, scale_inv), sketch2d.grid_to_mm(tri[1].y, scale_inv))
		p2, _ := step_brep.analytic_surface_eval(s, sketch2d.grid_to_mm(tri[2].x, scale_inv), sketch2d.grid_to_mm(tri[2].y, scale_inv))
		append(out, orient_tri_to_normal(p0, p1, p2, tn))
	}
	return true
}

// Tessellates a trimmed curved analytic face (cylinder, cone, sphere, torus).
// Uses unwrapped (u, v) boundary loop polygons: keeps fine UV grid quads strictly inside the trimmed region
// AND falls back to hw_polygon CDT of the loop polygon when no interior grid cell lands inside.
tessellate_curved_analytic_face :: proc(
	s: ^step_brep.Analytic_Surface,
	rf: ^step_brep.Resolved_Face_Loops,
	grid_res: int,
	out: ^[dynamic][3][3]f32,
) -> bool {
	wrap_v := s.kind == .Torus
	uv_loops := make([][][2]f64, len(rf.loops), context.temp_allocator)
	umin := math.F64_MAX
	umax := -math.F64_MAX
	vmin := math.F64_MAX
	vmax := -math.F64_MAX
	for loop, li in rf.loops {
		uvs := make([][2]f64, len(loop.pts), context.temp_allocator)
		for p, pi in loop.pts {
			uvs[pi] = analytic_project_uv(s, p)
		}
		unwrap_angle_seq(uvs, wrap_v)
		uv_loops[li] = uvs
		for uv in uvs {
			if uv[0] < umin { umin = uv[0] }
			if uv[0] > umax { umax = uv[0] }
			if uv[1] < vmin { vmin = uv[1] }
			if uv[1] > vmax { vmax = uv[1] }
		}
	}
	// Shift inner loops near outer loop's mean angle so hole rings align across the +/-pi seam.
	if len(uv_loops) > 1 {
		ref_u := 0.0
		ref_v := 0.0
		for uv in uv_loops[0] {
			ref_u += uv[0]
			ref_v += uv[1]
		}
		ref_u /= f64(len(uv_loops[0]))
		ref_v /= f64(len(uv_loops[0]))
		for li := 1; li < len(uv_loops); li += 1 {
			mu := 0.0
			mv := 0.0
			for uv in uv_loops[li] {
				mu += uv[0]
				mv += uv[1]
			}
			mu /= f64(len(uv_loops[li]))
			mv /= f64(len(uv_loops[li]))
			su := math.round((ref_u - mu) / (2.0 * math.PI)) * (2.0 * math.PI)
			sv := (math.round((ref_v - mv) / (2.0 * math.PI)) * (2.0 * math.PI)) if wrap_v else 0.0
			for &uv in uv_loops[li] {
				uv[0] += su
				uv[1] += sv
			}
		}
	}

	// Special case 1: Cone/Sphere cap with 1 edge loop + 1 VERTEX_LOOP pole (e.g. nist_ctc_02).
	if rf.has_vertex_loop && len(uv_loops) == 1 && (s.kind == .Cone || s.kind == .Sphere) {
		ring := rf.loops[0].pts
		apex := rf.vertex_loop_pt
		n_ring := len(ring)
		if n_ring >= 3 {
			for i := 0; i < n_ring; i += 1 {
				p0 := ring[i]
				p1 := ring[(i + 1) % n_ring]
				um := (uv_loops[0][i][0] + uv_loops[0][(i + 1) % n_ring][0]) * 0.5
				vm := (uv_loops[0][i][1] + uv_loops[0][(i + 1) % n_ring][1]) * 0.5
				_, nm := step_brep.analytic_surface_eval(s, um, vm)
				tn := nm if rf.same_sense else [3]f64{-nm[0], -nm[1], -nm[2]}
				append(out, orient_tri_to_normal(p0, p1, apex, tn))
			}
			return true
		}
	}

	// Special case 2: Closed full-turn cylinder/cone/sphere/torus band bounded by two parallel constant-v loops
	// (no seam edge, so each loop collapses to a flat horizontal line in (u, v)).
	if len(uv_loops) == 2 && (s.kind == .Cylinder || s.kind == .Cone || s.kind == .Sphere || s.kind == .Torus) {
		v0_min, v0_max := uv_loops[0][0][1], uv_loops[0][0][1]
		v1_min, v1_max := uv_loops[1][0][1], uv_loops[1][0][1]
		for uv in uv_loops[0] {
			if uv[1] < v0_min { v0_min = uv[1] }
			if uv[1] > v0_max { v0_max = uv[1] }
		}
		for uv in uv_loops[1] {
			if uv[1] < v1_min { v1_min = uv[1] }
			if uv[1] > v1_max { v1_max = uv[1] }
		}
		v0_mid := (v0_min + v0_max) * 0.5
		v1_mid := (v1_min + v1_max) * 0.5
		span_v := math.abs(v1_mid - v0_mid)
		if (v0_max - v0_min) < max(span_v * 0.05, 1e-3) &&
		   (v1_max - v1_min) < max(span_v * 0.05, 1e-3) &&
		   span_v > 1e-6 {
			nu := clamp(max(grid_res, 12) * 2, 16, 48)
			nv := 2 if (s.kind == .Cylinder || s.kind == .Cone) else clamp(grid_res, 6, 16)
			v_lo := min(v0_mid, v1_mid)
			v_hi := max(v0_mid, v1_mid)
			// For a torus, take the shorter arc across +/-pi if the two rings straddle the seam.
			if s.kind == .Torus && (v_hi - v_lo) > math.PI {
				v_lo, v_hi = v_hi, v_lo + 2.0 * math.PI
			}
			for iv := 0; iv < nv; iv += 1 {
				va := v_lo + (v_hi - v_lo) * f64(iv) / f64(nv)
				vb := v_lo + (v_hi - v_lo) * f64(iv + 1) / f64(nv)
				for iu := 0; iu < nu; iu += 1 {
					ua := 2.0 * math.PI * f64(iu) / f64(nu)
					ub := 2.0 * math.PI * f64(iu + 1) / f64(nu)
					p00, n00 := step_brep.analytic_surface_eval(s, ua, va)
					p10, _ := step_brep.analytic_surface_eval(s, ub, va)
					p11, _ := step_brep.analytic_surface_eval(s, ub, vb)
					p01, _ := step_brep.analytic_surface_eval(s, ua, vb)
					tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
					append(out, orient_tri_to_normal(p00, p10, p11, tn))
					append(out, orient_tri_to_normal(p00, p11, p01, tn))
				}
			}
			return true
		}
	}

	// Special case 3: Spherical cap/dimple bounded by 1 constant-latitude circle loop OR a half-dome
	// passing through a pole singularity (where atan2 jumps across pi, e.g. split-dimple-rim-fillet).
	if len(uv_loops) == 1 && s.kind == .Sphere {
		v0_min, v0_max := uv_loops[0][0][1], uv_loops[0][0][1]
		u0_min, u0_max := uv_loops[0][0][0], uv_loops[0][0][0]
		for uv in uv_loops[0] {
			if uv[1] < v0_min { v0_min = uv[1] }
			if uv[1] > v0_max { v0_max = uv[1] }
			if uv[0] < u0_min { u0_min = uv[0] }
			if uv[0] > u0_max { u0_max = uv[0] }
		}
		if (v0_max - v0_min) < 1e-2 {
			v_rim := (v0_min + v0_max) * 0.5
			v_pole := math.PI * 0.5 if v_rim >= 0 else -math.PI * 0.5
			nu := clamp(max(grid_res, 12) * 2, 16, 48)
			nv := clamp(grid_res, 6, 16)
			for iv := 0; iv < nv; iv += 1 {
				va := v_rim + (v_pole - v_rim) * f64(iv) / f64(nv)
				vb := v_rim + (v_pole - v_rim) * f64(iv + 1) / f64(nv)
				for iu := 0; iu < nu; iu += 1 {
					ua := 2.0 * math.PI * f64(iu) / f64(nu)
					ub := 2.0 * math.PI * f64(iu + 1) / f64(nu)
					p00, n00 := step_brep.analytic_surface_eval(s, ua, va)
					p10, _ := step_brep.analytic_surface_eval(s, ub, va)
					p11, _ := step_brep.analytic_surface_eval(s, ub, vb)
					p01, _ := step_brep.analytic_surface_eval(s, ua, vb)
					tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
					append(out, orient_tri_to_normal(p00, p10, p11, tn))
					append(out, orient_tri_to_normal(p00, p11, p01, tn))
				}
			}
			return true
		}
		// Pole-touching spherical lune/sector (e.g. v reaches +-pi/2 and u spans cleanly in [u0_min, u0_max]).
		if (v0_min < -math.PI * 0.49 || v0_max > math.PI * 0.49) && (u0_max - u0_min) > 1e-3 && (v0_max - v0_min) > 1e-3 {
			// Compute raw (non-unwrapped) angle range so pole jump doesn't blow up u span.
			raw_u_min, raw_u_max := math.F64_MAX, -math.F64_MAX
			for p in rf.loops[0].pts {
				uv := analytic_project_uv(s, p)
				if math.abs(uv[1]) > math.PI * 0.49 { continue }
				if uv[0] < raw_u_min { raw_u_min = uv[0] }
				if uv[0] > raw_u_max { raw_u_max = uv[0] }
			}
			if raw_u_max > raw_u_min + 1e-3 {
				nu := clamp(int(math.ceil((raw_u_max - raw_u_min) / (2.0 * math.PI) * f64(max(grid_res, 12) * 2))), 6, 48)
				nv := clamp(int(math.ceil((v0_max - v0_min) / math.PI * f64(max(grid_res, 10)))), 6, 24)
				for iv := 0; iv < nv; iv += 1 {
					va := v0_min + (v0_max - v0_min) * f64(iv) / f64(nv)
					vb := v0_min + (v0_max - v0_min) * f64(iv + 1) / f64(nv)
					for iu := 0; iu < nu; iu += 1 {
						ua := raw_u_min + (raw_u_max - raw_u_min) * f64(iu) / f64(nu)
						ub := raw_u_min + (raw_u_max - raw_u_min) * f64(iu + 1) / f64(nu)
						p00, n00 := step_brep.analytic_surface_eval(s, ua, va)
						p10, _ := step_brep.analytic_surface_eval(s, ub, va)
						p11, _ := step_brep.analytic_surface_eval(s, ub, vb)
						p01, _ := step_brep.analytic_surface_eval(s, ua, vb)
						tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
						append(out, orient_tri_to_normal(p00, p10, p11, tn))
						append(out, orient_tri_to_normal(p00, p11, p01, tn))
					}
				}
				return true
			}
		}
	}

	// Build full-turn detection: for closed cylindrical/conical/spherical rings whose loop only wraps
	// near 0 with small span, also handle the standard CDT polygon triangulation directly in (u, v).
	scale_inv := i64(100_000)
	paths := make(poly.Paths64, len(uv_loops), context.temp_allocator)
	for uvs, li in uv_loops {
		paths[li] = sketch2d.loop_to_path64(uvs, scale_inv, context.temp_allocator)
	}
	// Subdivide long u-edges for smooth cylinders/cones/spheres/tori via an adaptive CDT?
	// First check if a simple UV grid clipped by Even-Odd parity matches better for non-tiny spans.
	du := umax - umin
	dv := vmax - vmin
	if !(du > 1e-6 && dv > 1e-6) {
		return false
	}

	// For curved surfaces, triangulate the UV region via hw_polygon CDT when spans are modest;
	// for wide angular spans (e.g. full cylinder sleeve), insert interior grid points inside the loop.
	emitted := 0
	if du > 0.35 || (wrap_v && dv > 0.35) {
		nu := clamp(int(math.ceil(du / (2.0 * math.PI) * f64(max(grid_res, 12) * 2))), 6, 48)
		nv := clamp(grid_res, 2, 24)
		if s.kind == .Sphere || s.kind == .Torus {
			nv = clamp(int(math.ceil(dv / math.PI * f64(max(grid_res, 10)))), 4, 32)
		}
		// Classify each grid node with Even-Odd parity across all boundary loops.
		step_u := du / f64(nu)
		step_v := dv / f64(nv)
		for iv := 0; iv < nv; iv += 1 {
			v0 := vmin + f64(iv) * step_v
			v1 := v0 + step_v
			vm := (v0 + v1) * 0.5
			for iu := 0; iu < nu; iu += 1 {
				u0 := umin + f64(iu) * step_u
				u1 := u0 + step_u
				um := (u0 + u1) * 0.5
				inside := false
				for uvs in uv_loops {
					if point_in_ring_2d({um, vm}, uvs) {
						inside = !inside
					}
				}
				if !inside { continue }
				p00, n00 := step_brep.analytic_surface_eval(s, u0, v0)
				p10, _ := step_brep.analytic_surface_eval(s, u1, v0)
				p11, _ := step_brep.analytic_surface_eval(s, u1, v1)
				p01, _ := step_brep.analytic_surface_eval(s, u0, v1)
				tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
				append(out, orient_tri_to_normal(p00, p10, p11, tn))
				append(out, orient_tri_to_normal(p00, p11, p01, tn))
				emitted += 2
			}
		}
	}
	if emitted > 0 {
		return true
	}

	unioned, ok_u := poly.boolean(.Union, .Even_Odd, paths, nil, context.temp_allocator)
	if !ok_u || len(unioned) == 0 {
		return false
	}
	tris, ok_t := poly.triangulate(unioned, context.temp_allocator, true)
	if !ok_t || len(tris) == 0 {
		return false
	}
	for tri in tris {
		if len(tri) != 3 { continue }
		u0 := sketch2d.grid_to_mm(tri[0].x, scale_inv)
		v0 := sketch2d.grid_to_mm(tri[0].y, scale_inv)
		u1 := sketch2d.grid_to_mm(tri[1].x, scale_inv)
		v1 := sketch2d.grid_to_mm(tri[1].y, scale_inv)
		u2 := sketch2d.grid_to_mm(tri[2].x, scale_inv)
		v2 := sketch2d.grid_to_mm(tri[2].y, scale_inv)
		p0, n0 := step_brep.analytic_surface_eval(s, u0, v0)
		p1, _ := step_brep.analytic_surface_eval(s, u1, v1)
		p2, _ := step_brep.analytic_surface_eval(s, u2, v2)
		tn := n0 if rf.same_sense else [3]f64{-n0[0], -n0[1], -n0[2]}
		append(out, orient_tri_to_normal(p0, p1, p2, tn))
	}
	return true
}

@(private = "file")
try_trim_bspline_face :: proc(
	bsurf: ^nurbs.Surface,
	rf: ^step_brep.Resolved_Face_Loops,
	res: int,
	out: ^[dynamic][3][3]f32,
) -> bool {
	MAX_LOOP_POINTS :: 128
	MAX_FACE_POINTS :: 512
	if len(rf.loops) == 0 || len(rf.loops) > MAX_FACE_POINTS / 3 { return false }
	if nurbs.validate_tess_grid(bsurf, res, res) != .None { return false }
	u0, u1 := bsurf.knots_u[bsurf.deg_u], bsurf.knots_u[bsurf.nu]
	v0, v1 := bsurf.knots_v[bsurf.deg_v], bsurf.knots_v[bsurf.nv]
	lo, hi := [2]f64{u1, v1}, [2]f64{u0, v0}
	loops := make([]nurbs.Trim_Loop_2D, len(rf.loops), context.temp_allocator)
	uv: [MAX_LOOP_POINTS][2]f64
	remaining := MAX_FACE_POINTS
	for loop, li in rf.loops {
		pts := loop.pts
		if len(pts) > 1 && pts[0] == pts[len(pts) - 1] {
			pts = pts[:len(pts) - 1]
		}
		count := min(len(pts), MAX_LOOP_POINTS)
		if count < 3 || count > remaining { return false }
		remaining -= count
		n := 0
		for i in 0 ..< count {
			// Use a small seed grid before Newton refinement for each boundary sample.
			p, err := nurbs.surface_closest_point(bsurf, pts[i * len(pts) / count], 4, 4)
			if err != .None || !p.converged {
				if (i + 1 - n) * 4 > count { return false }
				continue
			}
			uv[n] = {clamp(p.u, u0, u1), clamp(p.v, v0, v1)}
			n += 1
		}
		if n < 3 { return false }
		// Use nesting parity because STEP can omit the explicit outer bound.
		loops[li] = nurbs.trim_loop_make(uv[:n], false, context.temp_allocator)
		if loops[li].signed_area == 0 { return false }
		for d in 0 ..< 2 {
			lo[d] = min(lo[d], loops[li].bmin[d])
			hi[d] = max(hi[d], loops[li].bmax[d])
		}
	}
	du, dv := hi[0] - lo[0], hi[1] - lo[1]
	if !(du > 0 && dv > 0) { return false }
	ts := nurbs.Trimmed_Surface{
		surf = bsurf, loops = loops,
		u_min = lo[0], u_max = hi[0], v_min = lo[1], v_max = hi[1],
		tol = max(du, dv) * 0.02,
	}
	// Preserve the full patch's sampling density over the smaller UV rectangle.
	nu := max(1, int(math.ceil(f64(res) * (du / (u1 - u0)))))
	nv := max(1, int(math.ceil(f64(res) * (dv / (v1 - v0)))))
	verts, norms, tris, ok := nurbs.trimmed_surface_tessellate(&ts, nu, nv, context.temp_allocator)
	if !ok || len(tris) == 0 { return false }
	for tri in tris {
		a, b, c := tri[0], tri[1], tri[2]
		normal := norms[a] + norms[b] + norms[c]
		if !rf.same_sense { normal = -normal }
		append(out, orient_tri_to_normal(verts[a], verts[b], verts[c], normal))
	}
	return true
}

tessellate_bspline_face :: proc(
	bsurf: ^nurbs.Surface,
	rf: ^step_brep.Resolved_Face_Loops,
	grid_res: int,
	out: ^[dynamic][3][3]f32,
) -> bool {
	res := max(grid_res, 8)
	if try_trim_bspline_face(bsurf, rf, res, out) { return true }
	tb, err := nurbs.surface_tessellate_grid(bsurf, res, res, context.temp_allocator)
	if err != .None || len(tb.tris) == 0 { return false }
	for tri in tb.tris {
		if rf.same_sense {
			append(out, tri)
		} else {
			append(out, [3][3]f32{tri[0], tri[2], tri[1]})
		}
	}
	return true
}

// Tessellates all ADVANCED_FACEs (analytic + B-spline) in a parsed STEP file into a single Tri_Mesh.
tessellate_step_file :: proc(
	f: ^p21.File,
	grid_res := 10,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	length_scale_mm, angle_scale_rad := step_brep.detect_unit_scales(f)
	tris := make([dynamic][3][3]f32, allocator)
	defer delete(tris)

	for &ent in f.entities {
		if ent.type_name != "ADVANCED_FACE" { continue }
		// Keep per-face temp parsing/triangulation bounded across huge 60k-face STEP files.
		free_all(context.temp_allocator)
		stats.faces_total += 1
		rf, ok_rf := step_brep.extract_face_loops_3d(f, &ent, length_scale_mm, max(grid_res, 8), context.temp_allocator)
		if !ok_rf {
			stats.faces_skipped += 1
			continue
		}
		surf_ent, ok_se := p21.file_find_entity(f, rf.surface_id)
		if !ok_se {
			stats.faces_skipped += 1
			continue
		}

		// Try analytic surface first.
		if asum, ok_a := step_brep.extract_analytic_surface(f, surf_ent, length_scale_mm, angle_scale_rad); ok_a {
			drew := false
			switch asum.kind {
			case .Plane:
				drew = tessellate_planar_face(&asum, &rf, &tris)
				if drew { stats.faces_plane += 1 }
			case .Cylinder:
				drew = tessellate_curved_analytic_face(&asum, &rf, grid_res, &tris)
				if drew { stats.faces_cyl += 1 }
			case .Cone:
				drew = tessellate_curved_analytic_face(&asum, &rf, grid_res, &tris)
				if drew { stats.faces_cone += 1 }
			case .Sphere:
				drew = tessellate_curved_analytic_face(&asum, &rf, grid_res, &tris)
				if drew { stats.faces_sphere += 1 }
			case .Torus:
				drew = tessellate_curved_analytic_face(&asum, &rf, grid_res, &tris)
				if drew { stats.faces_torus += 1 }
			}
			if !drew {
				stats.faces_skipped += 1
			}
			continue
		}

		// Try B-spline surface.
		if bsurf, _, ok_b := step_brep.extract_bspline_surface(f, surf_ent, length_scale_mm, context.temp_allocator); ok_b {
			if tessellate_bspline_face(&bsurf, &rf, grid_res, &tris) {
				stats.faces_bspline += 1
				continue
			}
		}
		stats.faces_skipped += 1
	}

	if len(tris) == 0 {
		return {}, stats, false
	}
	m = mesh.mesh_from_triangles(tris[:], allocator, false)
	return m, stats, true
}
