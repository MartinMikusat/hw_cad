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

// Magnitude ceiling applied before narrowing to f32 so finite f64 values cannot overflow.
F32_ABS_LIMIT :: 3.0e38

f32_pt :: #force_inline proc(p: [3]f64) -> [3]f32 {
	return {f32(p[0]), f32(p[1]), f32(p[2])}
}

// Squared distance between two 3D points; used to collapse exporter-duplicated loop samples.
@(private = "file")
pt3_dist2_f64 :: proc(a, b: [3]f64) -> f64 {
	d := a - b
	return d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
}

@(private = "file")
finite_f64 :: #force_inline proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

// A8: reject non-finite / unrepresentable coordinates before narrowing to f32.
// `abs(x) <= F32_ABS_LIMIT` is one ordered compare per axis, so NaN and ±Inf both fail it
// (no is_nan/is_inf branches on this 63M-call path) and f32 narrowing cannot overflow.
@(private = "file")
finite_pt3 :: #force_inline proc(p: [3]f64) -> bool {
	return math.abs(p[0]) <= F32_ABS_LIMIT && math.abs(p[1]) <= F32_ABS_LIMIT && math.abs(p[2]) <= F32_ABS_LIMIT
}

// A8: orientation helper that refuses non-finite vertices/normals and zero-cross (sliver)
// triangles instead of emitting NaNs or collapsed faces into the mesh.
// The cross/dot products are written out scalarly so this stays register-resident (no [3]f64
// aggregates, no vec3_* calls) at 15.87M emitted triangles.
orient_tri_to_normal :: #force_inline proc(a, b, c: [3]f64, target_n: [3]f64) -> (tri: [3][3]f32, ok: bool) {
	if !finite_pt3(a) || !finite_pt3(b) || !finite_pt3(c) || !finite_pt3(target_n) {
		return {}, false
	}
	e1x, e1y, e1z := b[0] - a[0], b[1] - a[1], b[2] - a[2]
	e2x, e2y, e2z := c[0] - a[0], c[1] - a[1], c[2] - a[2]
	e1_2 := e1x * e1x + e1y * e1y + e1z * e1z
	e2_2 := e2x * e2x + e2y * e2y + e2z * e2z
	nx := e1y * e2z - e1z * e2y
	ny := e1z * e2x - e1x * e2z
	nz := e1x * e2y - e1y * e2x
	tn2 := nx * nx + ny * ny + nz * nz
	n2 := target_n[0] * target_n[0] + target_n[1] * target_n[1] + target_n[2] * target_n[2]
	if !finite_f64(tn2) || !finite_f64(n2) || !(tn2 > 0) || !(n2 > 0) {
		return {}, false
	}
	// Scale-free guard: tn2 == |e1|^2 * |e2|^2 * sin^2(theta), so comparing it against the edge
	// product rejects only triangles whose turn is pure rounding noise. The previous n2 (surface
	// normal) ratio was unit-dependent, so it silently dropped valid sub-millimetre facets and
	// accepted slivers on far-from-origin models.
	if !(e1_2 > 0) || !(e2_2 > 0) || tn2 <= 1e-24 * e1_2 * e2_2 {
		return {}, false
	}
	if nx * target_n[0] + ny * target_n[1] + nz * target_n[2] < 0 {
		return {f32_pt(a), f32_pt(c), f32_pt(b)}, true
	}
	return {f32_pt(a), f32_pt(b), f32_pt(c)}, true
}

// A8: emit for meshes without surface normals (B-spline grid fallback): the target normal is
// inferred from the winding, so only the finite / degenerate guards of the emit path apply.
@(private = "file")
append_tri_self :: proc(out: ^[dynamic][3][3]f32, tri: [3][3]f32) -> bool {
	a := [3]f64{f64(tri[0][0]), f64(tri[0][1]), f64(tri[0][2])}
	b := [3]f64{f64(tri[1][0]), f64(tri[1][1]), f64(tri[1][2])}
	c := [3]f64{f64(tri[2][0]), f64(tri[2][1]), f64(tri[2][2])}
	tn := step_brep.vec3_cross(
		[3]f64{b[0] - a[0], b[1] - a[1], b[2] - a[2]},
		[3]f64{c[0] - a[0], c[1] - a[1], c[2] - a[2]},
	)
	return append_oriented_tri(out, a, b, c, tn)
}

// A8: single emit path so every tessellation site shares the finite/degenerate guards above.
@(private = "file")
append_oriented_tri :: #force_inline proc(out: ^[dynamic][3][3]f32, a, b, c: [3]f64, target_n: [3]f64) -> bool {
	tri, ok := orient_tri_to_normal(a, b, c, target_n)
	if !ok {
		return false
	}
	append(out, tri)
	return true
}

// Projects 3D point onto analytic surface's natural (u, v) parameters.
analytic_project_uv :: #force_inline proc(s: ^step_brep.Analytic_Surface, p: [3]f64) -> [2]f64 {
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

// A2: projection that carries the previous valid angle forward when the point sits on the axis
// of revolution (rho -> 0), where atan2 is numerically meaningless and would poison the unwrap.
analytic_project_uv_carry :: proc(s: ^step_brep.Analytic_Surface, p: [3]f64, prev: [2]f64, have_prev: bool) -> [2]f64 {
	uv := analytic_project_uv(s, p)
	// Cylinders never carry: their rho is the surface radius, not a distance to the axis. A cone
	// only reaches rho == 0 at its apex, where atan2 is equally meaningless, so it joins the set.
	if !have_prev || (s.kind != .Sphere && s.kind != .Torus && s.kind != .Cone) {
		return uv
	}
	d := [3]f64{p[0] - s.frame.origin[0], p[1] - s.frame.origin[1], p[2] - s.frame.origin[2]}
	lx := step_brep.vec3_dot(d, s.frame.x_dir)
	ly := step_brep.vec3_dot(d, s.frame.y_dir)
	rho := math.sqrt(lx * lx + ly * ly)
	if rho < 1e-9 * max(s.radius, 1.0) {
		uv[0] = prev[0]
	}
	return uv
}

// Covered (u, v) rectangle of a set of unwrapped boundary loops.
UV_Extent :: struct {
	umin: f64,
	umax: f64,
	vmin: f64,
	vmax: f64,
}

// A1: unwraps angular coordinates onto a continuous branch and reports the covered extent,
// including the closing edge back to the first sample.
unwrap_angle_seq :: proc(uvs: [][2]f64, wrap_v: bool) -> UV_Extent {
	ex := UV_Extent{umin = math.F64_MAX, umax = -math.F64_MAX, vmin = math.F64_MAX, vmax = -math.F64_MAX}
	if len(uvs) == 0 { return ex }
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
	for uv in uvs {
		if uv[0] < ex.umin { ex.umin = uv[0] }
		if uv[0] > ex.umax { ex.umax = uv[0] }
		if uv[1] < ex.vmin { ex.vmin = uv[1] }
		if uv[1] > ex.vmax { ex.vmax = uv[1] }
	}
	if len(uvs) < 2 { return ex }
	// A1: the last sample reconnects to the first. A +/-2*pi residual on that closing edge means
	// the loop winds across the seam, so its u extent is a full turn rather than the raw span.
	du_close := uvs[0][0] - uvs[len(uvs) - 1][0]
	turn := math.round(du_close / (2.0 * math.PI))
	if turn != 0 && (ex.umax - ex.umin) < 2.0 * math.PI {
		ex.umax = ex.umin + 2.0 * math.PI
	}
	return ex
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
	if len(rf.loops) == 0 { return false }
	tn := s.frame.z_dir if rf.same_sense else [3]f64{-s.frame.z_dir[0], -s.frame.z_dir[1], -s.frame.z_dir[2]}
	// P5: direct 3D fast path. A single convex loop needs neither the scaled hw_polygon CDT nor any
	// analytic surface evaluation: the loop points are already 3D, so fan-triangulate them in place.
	if len(rf.loops) == 1 {
		pts := rf.loops[0].pts
		if len(pts) > 1 && pts[0] == pts[len(pts) - 1] {
			pts = pts[:len(pts) - 1]
		}
		if len(pts) == 3 {
			before := len(out)
			append_oriented_tri(out, pts[0], pts[1], pts[2], tn)
			if len(out) > before {
				return true
			}
		} else if len(pts) >= 4 && len(pts) <= 128 {
			// P8: exporters repeat sample points on seam / split edges. Those duplicates make the
			// turn-angle sign ambiguous and silently dropped whole faces onto the CDT, so keep only
			// the distinct consecutive vertices and fan those instead.
			ridx: [128]int = ---
			n := 0
			for p, i in pts {
				if n > 0 && pt3_dist2_f64(pts[ridx[n - 1]], p) <= 1e-18 {
					continue
				}
				ridx[n] = i
				n += 1
			}
			if n > 1 && pt3_dist2_f64(pts[ridx[0]], pts[ridx[n - 1]]) <= 1e-18 {
				n -= 1
			}
			if n >= 3 {
				uv: [128][2]f64 = ---
				max_e2 := 0.0
				for k := 0; k < n; k += 1 {
					p := pts[ridx[k]]
					d := p - s.frame.origin
					uv[k][0] = step_brep.vec3_dot(d, s.frame.x_dir)
					uv[k][1] = step_brep.vec3_dot(d, s.frame.y_dir)
					q := pts[ridx[(k + 1) % n]]
					ed := q - p
					e2 := ed[0] * ed[0] + ed[1] * ed[1] + ed[2] * ed[2]
					if e2 > max_e2 { max_e2 = e2 }
				}
				// Collinear vertices would make the cross product pure rounding noise and flip the
				// sign test arbitrarily, so only turn-angles above the edge-scale epsilon count.
				eps := 1e-12 * max_e2
				if n == 4 {
					// P9: exact quad fast path. Four corners with four real same-signed turns are a
					// convex quad, which is two triangles with no CDT and no boolean.
					sign_q := 0.0
					quad_ok := true
					for k := 0; k < 4; k += 1 {
						prev := uv[(k + 3) % 4]
						cur := uv[k]
						next := uv[(k + 1) % 4]
						c := (cur[0] - prev[0]) * (next[1] - cur[1]) - (cur[1] - prev[1]) * (next[0] - cur[0])
						// A bowtie / concave corner, or a collinear midpoint that carries no turn
						// direction at all, must fall through to hw_polygon.
						if math.abs(c) <= eps || (sign_q != 0 && c * sign_q < 0) {
							quad_ok = false
							break
						}
						sign_q = c
					}
					if quad_ok && sign_q != 0 {
						before := len(out)
						append_oriented_tri(out, pts[ridx[0]], pts[ridx[1]], pts[ridx[2]], tn)
						append_oriented_tri(out, pts[ridx[0]], pts[ridx[2]], pts[ridx[3]], tn)
						// P9: only a complete two-triangle quad may claim this path; a half-quad
						// would ship a hole, so roll it back and let the CDT decide.
						if len(out) - before == 2 {
							return true
						}
						resize(out, before)
					}
				} else {
					sign := 0.0
					turns := 0
					convex := true
					for k := 0; k < n; k += 1 {
						prev := uv[(k + n - 1) % n]
						cur := uv[k]
						next := uv[(k + 1) % n]
						c := (cur[0] - prev[0]) * (next[1] - cur[1]) - (cur[1] - prev[1]) * (next[0] - cur[0])
						// Non-strict collinear midpoints are ignored (no turn direction) instead of
						// poisoning the sign test.
						if math.abs(c) <= eps { continue }
						if sign != 0 && c * sign < 0 {
							convex = false
							break
						}
						sign = c
						turns += 1
					}
					// A convex loop needs at least three real turns; fewer means it collapsed to a
					// spike, which the CDT must decide.
					if convex && sign != 0 && turns >= 3 {
						before := len(out)
						for k := 1; k + 1 < n; k += 1 {
							append_oriented_tri(out, pts[ridx[0]], pts[ridx[k]], pts[ridx[k + 1]], tn)
						}
						// A convex fan must emit exactly n-2 triangles; any rejected sliver would
						// leave a gap, so roll back and defer the whole loop to the CDT.
						if len(out) - before == n - 2 {
							return true
						}
						resize(out, before)
					}
				}
			}
		}
	}
	scale_inv := i64(10_000)
	paths := make(poly.Paths64, len(rf.loops), context.temp_allocator)
	for loop, li in rf.loops {
		pts2d := make([][2]f64, len(loop.pts), context.temp_allocator)
		for p, pi in loop.pts {
			pts2d[pi] = analytic_project_uv(s, p)
		}
		paths[li] = sketch2d.loop_to_path64(pts2d, scale_inv, context.temp_allocator)
	}
	// P2: a single trimmed loop needs no boolean; triangulate it directly and only pay for the
	// union when the raw path is rejected (self-intersection, duplicated runs, ...).
	poly_paths := paths
	if len(paths) > 1 {
		unioned, ok_u := poly.boolean(.Union, .Even_Odd, paths, nil, context.temp_allocator)
		if !ok_u || len(unioned) == 0 {
			return false
		}
		poly_paths = unioned
	}
	tris, ok_t := poly.triangulate(poly_paths, context.temp_allocator, true)
	if (!ok_t || len(tris) == 0) && len(paths) == 1 {
		if unioned_1, ok_u1 := poly.boolean(.Union, .Even_Odd, paths, nil, context.temp_allocator); ok_u1 && len(unioned_1) > 0 {
			tris, ok_t = poly.triangulate(unioned_1, context.temp_allocator, true)
		}
	}
	if !ok_t || len(tris) == 0 {
		return false
	}
	cdt_before := len(out)
	for tri in tris {
		if len(tri) != 3 { continue }
		u0 := sketch2d.grid_to_mm(tri[0].x, scale_inv)
		v0 := sketch2d.grid_to_mm(tri[0].y, scale_inv)
		u1 := sketch2d.grid_to_mm(tri[1].x, scale_inv)
		v1 := sketch2d.grid_to_mm(tri[1].y, scale_inv)
		u2 := sketch2d.grid_to_mm(tri[2].x, scale_inv)
		v2 := sketch2d.grid_to_mm(tri[2].y, scale_inv)
		// P5: a planar surface point is exactly frame.origin + u*x_dir + v*y_dir, so inline the
		// closed form instead of paying three analytic_surface_eval dispatches per triangle.
		p0 := s.frame.origin + u0 * s.frame.x_dir + v0 * s.frame.y_dir
		p1 := s.frame.origin + u1 * s.frame.x_dir + v1 * s.frame.y_dir
		p2 := s.frame.origin + u2 * s.frame.x_dir + v2 * s.frame.y_dir
		append_oriented_tri(out, p0, p1, p2, tn)
	}
	return len(out) > cdt_before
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
	for loop, li in rf.loops {
		uvs := make([][2]f64, len(loop.pts), context.temp_allocator)
		prev: [2]f64
		have_prev := false
		for p, pi in loop.pts {
			uvs[pi] = analytic_project_uv_carry(s, p, prev, have_prev)
			prev = uvs[pi]
			have_prev = true
		}
		// A1: in-place unwrap; the reported extent is recomputed after the hole shift below.
		unwrap_angle_seq(uvs, wrap_v)
		uv_loops[li] = uvs
	}
	// A2: shift inner loops near the reference loop's mean angle so hole rings align across the
	// +/-pi seam. The reference is the declared FACE_OUTER_BOUND when present (fallback: loop 0).
	if len(uv_loops) > 1 {
		ref_li := 0
		for loop, li in rf.loops {
			if loop.is_outer {
				ref_li = li
				break
			}
		}
		ref_u := 0.0
		ref_v := 0.0
		if len(uv_loops[ref_li]) > 0 {
			for uv in uv_loops[ref_li] {
				ref_u += uv[0]
				ref_v += uv[1]
			}
			ref_u /= f64(len(uv_loops[ref_li]))
			ref_v /= f64(len(uv_loops[ref_li]))
		}
		for li := 0; li < len(uv_loops); li += 1 {
			if li == ref_li || len(uv_loops[li]) == 0 { continue }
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
	// A9: recompute the extent AFTER the inner loops were shifted, otherwise the shifted holes
	// fall outside the pre-shift rectangle and get clipped away by the parity grid.
	ext := UV_Extent{umin = math.F64_MAX, umax = -math.F64_MAX, vmin = math.F64_MAX, vmax = -math.F64_MAX}
	for uvs in uv_loops {
		for uv in uvs {
			if uv[0] < ext.umin { ext.umin = uv[0] }
			if uv[0] > ext.umax { ext.umax = uv[0] }
			if uv[1] < ext.vmin { ext.vmin = uv[1] }
			if uv[1] > ext.vmax { ext.vmax = uv[1] }
		}
	}
	umin := ext.umin
	umax := ext.umax
	vmin := ext.vmin
	vmax := ext.vmax
	if !(umin <= umax && vmin <= vmax) { return false }

	// Special case 1: Cone/Sphere cap with 1 edge loop + 1 VERTEX_LOOP pole (e.g. nist_ctc_02).
	if rf.has_vertex_loop && len(uv_loops) == 1 && (s.kind == .Cone || s.kind == .Sphere) {
		ring := rf.loops[0].pts
		apex := rf.vertex_loop_pt
		n_ring := len(ring)
		if n_ring >= 3 {
			emitted := 0
			for i := 0; i < n_ring; i += 1 {
				p0 := ring[i]
				p1 := ring[(i + 1) % n_ring]
				um := (uv_loops[0][i][0] + uv_loops[0][(i + 1) % n_ring][0]) * 0.5
				vm := (uv_loops[0][i][1] + uv_loops[0][(i + 1) % n_ring][1]) * 0.5
				_, nm := step_brep.analytic_surface_eval(s, um, vm)
				tn := nm if rf.same_sense else [3]f64{-nm[0], -nm[1], -nm[2]}
				if append_oriented_tri(out, p0, p1, apex, tn) {
					emitted += 1
				}
			}
			// H1: every fan triangle may be rejected (degenerate / non-finite apex); only claim
			// this surface when at least one triangle actually reached the output.
			if emitted > 0 {
				return true
			}
		}
	}

	// Special case 1b: Drill-point / countersink cone tip bounded by a single full-circle constant-v loop
	// with implicit apex (no explicit VERTEX_LOOP, e.g. nist_ftc_07_asme1_rd.stp).
	if !rf.has_vertex_loop && len(uv_loops) == 1 && s.kind == .Cone &&
	   (vmax - vmin) < 1e-2 && (umax - umin) > 1.8 * math.PI {
		sa := math.sin(s.semi_angle)
		ring := rf.loops[0].pts
		n_ring := len(ring)
		if math.abs(sa) > 1e-9 && n_ring >= 3 {
			v_rim := (vmin + vmax) * 0.5
			v_apex := -s.radius / sa
			if math.abs(v_rim - v_apex) > 1e-9 && (s.radius + v_rim * sa) > 1e-9 {
				apex, _ := step_brep.analytic_surface_eval(s, 0, v_apex)
				emitted := 0
				for i := 0; i < n_ring; i += 1 {
					p0 := ring[i]
					p1 := ring[(i + 1) % n_ring]
					um := (uv_loops[0][i][0] + uv_loops[0][(i + 1) % n_ring][0]) * 0.5
					_, nm := step_brep.analytic_surface_eval(s, um, v_rim)
					tn := nm if rf.same_sense else [3]f64{-nm[0], -nm[1], -nm[2]}
					if append_oriented_tri(out, p0, p1, apex, tn) {
						emitted += 1
					}
				}
				// H1: a drill-point fan that emits nothing must fall through to the generic
				// grid path instead of reporting a successful (empty) tessellation.
				if emitted > 0 {
					return true
				}
			}
		}
	}

	// Special case 1c: Seam-slit cone cap bounded by one loop that visits the apex
	// (e.g. hex-socket drill point in iso4762_socket_head_cap_screw_m3x12.step #982).
	if !rf.has_vertex_loop && len(uv_loops) == 1 && s.kind == .Cone {
		sa := math.sin(s.semi_angle)
		ring := rf.loops[0].pts
		n_ring := len(ring)
		if math.abs(sa) > 1e-9 && n_ring >= 3 {
			v_apex := -s.radius / sa
			apex: [3]f64 = {}
			apex_eps := max(1e-6, (vmax - vmin) * 1e-3)
			apex_idx := -1
			emitted_fan := 0
			for i := 0; i < n_ring; i += 1 {
				if math.abs(uv_loops[0][i][1] - v_apex) <= apex_eps {
					apex_idx = i
					break
				}
			}
			if apex_idx >= 0 {
				// M5: fan from the loop vertex that actually sits on the apex. Re-evaluating the
				// analytic apex can differ from the loop point by up to the apex tolerance and
				// leaves a pinhole crack around the tip; the loop point is watertight by
				// construction and saves one surface evaluation.
				apex = ring[apex_idx]
				// H2: a partial fan is rolled back before the generic paths run, otherwise the
				// already-appended triangles are emitted a second time by the grid/CDT fallback.
				out_before := len(out)
				fan_edge_count := 0
				for i := 0; i < n_ring; i += 1 {
					j := (i + 1) % n_ring
					if math.abs(uv_loops[0][i][1] - v_apex) <= apex_eps ||
					   math.abs(uv_loops[0][j][1] - v_apex) <= apex_eps {
						continue
					}
					fan_edge_count += 1
					p0, p1 := ring[i], ring[j]
					um := (uv_loops[0][i][0] + uv_loops[0][j][0]) * 0.5
					vm := (uv_loops[0][i][1] + uv_loops[0][j][1]) * 0.5
					_, nm := step_brep.analytic_surface_eval(s, um, vm)
					tn := nm if rf.same_sense else [3]f64{-nm[0], -nm[1], -nm[2]}
					if append_oriented_tri(out, p0, p1, apex, tn) {
						emitted_fan += 1
					}
				}
				// H1/H2: only a fan that covers every available ring edge is a complete seam-slit
				// cap. Anything less is discarded here so it cannot be emitted twice.
				if emitted_fan > 0 && emitted_fan == fan_edge_count {
					return true
				}
				resize(out, out_before)
			}
		}
	}

	// Special case 2b: Full closed 360-degree torus bounded by a single minor-circle loop at constant u
	// (no major seam edge, e.g. SolidWorks PCB pad fillets / solder rings in EC_FPC_PCB.step).
	if len(uv_loops) == 1 && s.kind == .Torus && (umax - umin) < 1e-3 && (vmax - vmin) > 1.8 * math.PI {
		nu := clamp(max(grid_res, 12) * 2, 16, 48)
		nv := clamp(max(grid_res, 10), 12, 32)
		stride := nu + 1
		pos_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
		nrm_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
		step_u := 2.0 * math.PI / f64(nu)
		step_v := 2.0 * math.PI / f64(nv)
		for iv := 0; iv <= nv; iv += 1 {
			vv := f64(iv) * step_v
			row := iv * stride
			for iu := 0; iu <= nu; iu += 1 {
				gp, gn := step_brep.analytic_surface_eval(s, f64(iu) * step_u, vv)
				pos_grid[row + iu] = gp
				nrm_grid[row + iu] = gn
			}
		}
		grid_before := len(out)
		for iv := 0; iv < nv; iv += 1 {
			r0 := iv * stride
			r1 := r0 + stride
			for iu := 0; iu < nu; iu += 1 {
				p00 := pos_grid[r0 + iu]
				p10 := pos_grid[r0 + iu + 1]
				p11 := pos_grid[r1 + iu + 1]
				p01 := pos_grid[r1 + iu]
				n00 := nrm_grid[r0 + iu]
				tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
				append_oriented_tri(out, p00, p10, p11, tn)
				append_oriented_tri(out, p00, p11, p01, tn)
			}
		}
		return len(out) > grid_before
	}

	// Special case 2: Closed full-turn cylinder/cone/sphere/torus band bounded by two parallel constant-v loops
	// (no seam edge, so each loop collapses to a flat horizontal line in (u, v)).
	if len(uv_loops) == 2 && len(uv_loops[0]) > 0 && len(uv_loops[1]) > 0 &&
	   (s.kind == .Cylinder || s.kind == .Cone || s.kind == .Sphere || s.kind == .Torus) {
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
			// P6: evaluate the surface once per grid node ((nu+1)*(nv+1) evals) instead of four
			// times per quad, matching Special case 2b; the grid nodes carry the exact same
			// parameter values the per-quad calls used, so the emitted triangles are unchanged.
			stride := nu + 1
			pos_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
			nrm_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
			for iv := 0; iv <= nv; iv += 1 {
				vv := v_lo + (v_hi - v_lo) * f64(iv) / f64(nv)
				row := iv * stride
				for iu := 0; iu <= nu; iu += 1 {
					gp, gn := step_brep.analytic_surface_eval(s, 2.0 * math.PI * f64(iu) / f64(nu), vv)
					pos_grid[row + iu] = gp
					nrm_grid[row + iu] = gn
				}
			}
			grid_before := len(out)
			for iv := 0; iv < nv; iv += 1 {
				r0 := iv * stride
				r1 := r0 + stride
				for iu := 0; iu < nu; iu += 1 {
					p00 := pos_grid[r0 + iu]
					p10 := pos_grid[r0 + iu + 1]
					p11 := pos_grid[r1 + iu + 1]
					p01 := pos_grid[r1 + iu]
					n00 := nrm_grid[r0 + iu]
					tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
					append_oriented_tri(out, p00, p10, p11, tn)
					append_oriented_tri(out, p00, p11, p01, tn)
				}
			}
			return len(out) > grid_before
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
			// P11: evaluate the surface once per grid node ((nu+1)*(nv+1) evals) instead of four
			// times per quad, matching Special case 2. The node parameters are the same
			// expressions the per-quad calls used, so the emitted triangles are bit-identical.
			stride := nu + 1
			pos_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
			nrm_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
			for iv := 0; iv <= nv; iv += 1 {
				vv := v_rim + (v_pole - v_rim) * f64(iv) / f64(nv)
				row := iv * stride
				for iu := 0; iu <= nu; iu += 1 {
					gp, gn := step_brep.analytic_surface_eval(s, 2.0 * math.PI * f64(iu) / f64(nu), vv)
					pos_grid[row + iu] = gp
					nrm_grid[row + iu] = gn
				}
			}
			grid_before := len(out)
			for iv := 0; iv < nv; iv += 1 {
				r0 := iv * stride
				r1 := r0 + stride
				for iu := 0; iu < nu; iu += 1 {
					p00 := pos_grid[r0 + iu]
					p10 := pos_grid[r0 + iu + 1]
					p11 := pos_grid[r1 + iu + 1]
					p01 := pos_grid[r1 + iu]
					n00 := nrm_grid[r0 + iu]
					tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
					append_oriented_tri(out, p00, p10, p11, tn)
					append_oriented_tri(out, p00, p11, p01, tn)
				}
			}
			return len(out) > grid_before
		}
		// Pole-touching spherical lune/sector (e.g. v reaches +-pi/2 and u spans cleanly in [u0_min, u0_max])
		// OR a full closed sphere bounded by a single pole-to-pole meridian seam-slit.
		if (v0_min < -math.PI * 0.49 || v0_max > math.PI * 0.49) && (v0_max - v0_min) > 1e-3 {
			// Seam-continuous angle range measured around the first non-pole longitude: a sector
			// that crosses +-pi would otherwise report a raw atan2 span of ~5.8 rad instead of its
			// true ~1 rad sweep and be resampled as a near-full turn with doubled seam geometry.
			u_rel_min, u_rel_max := math.F64_MAX, -math.F64_MAX
			u_ref := 0.0
			have_ref := false
			max_meridian_dev := 0.0
			for p in rf.loops[0].pts {
				uv := analytic_project_uv(s, p)
				if math.abs(uv[1]) > math.PI * 0.49 { continue }
				if !have_ref {
					u_ref = uv[0]
					have_ref = true
				}
				u_rel := u_ref + math.remainder(uv[0] - u_ref, 2.0 * math.PI)
				dev := math.abs(u_rel - u_ref)
				if dev > max_meridian_dev { max_meridian_dev = dev }
				if u_rel < u_rel_min { u_rel_min = u_rel }
				if u_rel > u_rel_max { u_rel_max = u_rel }
			}
			// Special case 3b: Full closed 360-degree sphere bounded by a single pole-to-pole
			// meridian seam-slit (forward + backward along one longitude, e.g. SolidWorks/RatRig).
			if v0_min < -math.PI * 0.49 && v0_max > math.PI * 0.49 && have_ref && max_meridian_dev <= 1e-3 {
				nu := clamp(max(grid_res, 12) * 2, 16, 48)
				nv := clamp(max(grid_res, 10), 12, 24)
				step_u := 2.0 * math.PI / f64(nu)
				step_v := math.PI / f64(nv)
				// P11: node-cached grid (one eval per vertex instead of four per quad); the node
				// parameters match the former per-quad `ua/ub/va/vb` expressions exactly.
				stride := nu + 1
				pos_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
				nrm_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
				for iv := 0; iv <= nv; iv += 1 {
					vv := -math.PI * 0.5 + f64(iv) * step_v
					row := iv * stride
					for iu := 0; iu <= nu; iu += 1 {
						gp, gn := step_brep.analytic_surface_eval(s, f64(iu) * step_u, vv)
						pos_grid[row + iu] = gp
						nrm_grid[row + iu] = gn
					}
				}
				grid_before := len(out)
				for iv := 0; iv < nv; iv += 1 {
					r0 := iv * stride
					r1 := r0 + stride
					for iu := 0; iu < nu; iu += 1 {
						p00 := pos_grid[r0 + iu]
						p10 := pos_grid[r0 + iu + 1]
						p11 := pos_grid[r1 + iu + 1]
						p01 := pos_grid[r1 + iu]
						n00 := nrm_grid[r0 + iu]
						tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
						append_oriented_tri(out, p00, p10, p11, tn)
						append_oriented_tri(out, p00, p11, p01, tn)
					}
				}
				return len(out) > grid_before
			}
			// Allow all valid unwrapped lune spans (including seam-crossing and wide >PI sectors
			// such as `split-dimple-rim-fillet/operand.step` #404 and `Radial Engine.STEP` spheres).
			if (u0_max - u0_min) > 1e-3 && u_rel_max > u_rel_min + 1e-3 {
				nu := clamp(int(math.ceil((u_rel_max - u_rel_min) / (2.0 * math.PI) * f64(max(grid_res, 12) * 2))), 6, 48)
				nv := clamp(int(math.ceil((v0_max - v0_min) / math.PI * f64(max(grid_res, 10)))), 6, 24)
				// P11: node-cached grid (one eval per vertex instead of four per quad); the node
				// parameters match the former per-quad `ua/ub/va/vb` expressions exactly.
				stride := nu + 1
				pos_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
				nrm_grid := make([][3]f64, stride * (nv + 1), context.temp_allocator)
				for iv := 0; iv <= nv; iv += 1 {
					vv := v0_min + (v0_max - v0_min) * f64(iv) / f64(nv)
					row := iv * stride
					for iu := 0; iu <= nu; iu += 1 {
						gp, gn := step_brep.analytic_surface_eval(s, u_rel_min + (u_rel_max - u_rel_min) * f64(iu) / f64(nu), vv)
						pos_grid[row + iu] = gp
						nrm_grid[row + iu] = gn
					}
				}
				grid_before := len(out)
				for iv := 0; iv < nv; iv += 1 {
					r0 := iv * stride
					r1 := r0 + stride
					for iu := 0; iu < nu; iu += 1 {
						p00 := pos_grid[r0 + iu]
						p10 := pos_grid[r0 + iu + 1]
						p11 := pos_grid[r1 + iu + 1]
						p01 := pos_grid[r1 + iu]
						n00 := nrm_grid[r0 + iu]
						tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
						append_oriented_tri(out, p00, p10, p11, tn)
						append_oriented_tri(out, p00, p11, p01, tn)
					}
				}
				return len(out) > grid_before
			}
		}
	}

	// Wide angular spans (e.g. a full cylinder sleeve) are sampled with an interior UV grid clipped
	// by Even-Odd parity; narrow spans fall through to the hw_polygon CDT of the loop polygons.
	du := umax - umin
	dv := vmax - vmin
	if !(du > 1e-6 && dv > 1e-6) {
		return false
	}

	// For curved surfaces, triangulate the UV region via hw_polygon CDT when spans are modest;
	// for wide angular spans (e.g. full cylinder sleeve), insert interior grid points inside the loop.
	emitted := 0
	if du > 0.35 || (wrap_v && dv > 0.35) {
		// Subtract a tiny epsilon before ceil so a full 2*PI seam-slit cylinder whose float
		// span lands at 2*PI + 1e-15 matches the exact rim sample count from face_loops.odin.
		ring_segs := clamp(max(grid_res, 8), 8, 24) * 2
		nu := clamp(int(math.ceil(du / (2.0 * math.PI) * f64(ring_segs) - 1e-6)), 6, 48)
		nv := clamp(grid_res, 2, 24)
		if s.kind == .Sphere || s.kind == .Torus {
			nv = clamp(int(math.ceil(dv / math.PI * f64(max(grid_res, 10)))), 4, 32)
		}
		// P4: per-loop UV bounds let the Even-Odd test skip most point-in-ring walks.
		lbmin := make([][2]f64, len(uv_loops), context.temp_allocator)
		lbmax := make([][2]f64, len(uv_loops), context.temp_allocator)
		for uvs, li in uv_loops {
			lbmin[li] = {math.F64_MAX, math.F64_MAX}
			lbmax[li] = {-math.F64_MAX, -math.F64_MAX}
			for uv in uvs {
				if uv[0] < lbmin[li][0] { lbmin[li][0] = uv[0] }
				if uv[0] > lbmax[li][0] { lbmax[li][0] = uv[0] }
				if uv[1] < lbmin[li][1] { lbmin[li][1] = uv[1] }
				if uv[1] > lbmax[li][1] { lbmax[li][1] = uv[1] }
			}
		}
		step_u := du / f64(nu)
		step_v := dv / f64(nv)
		// P3: evaluate the surface once per grid node (cols*(nv+1)) instead of four times per quad,
		// which cuts the sin/cos work of analytic_surface_eval by roughly 4x.
		cols := nu + 1
		grid_pos := make([][3]f64, cols * (nv + 1), context.temp_allocator)
		grid_nrm := make([][3]f64, cols * (nv + 1), context.temp_allocator)
		for iv := 0; iv <= nv; iv += 1 {
			vv := vmin + f64(iv) * step_v
			for iu := 0; iu <= nu; iu += 1 {
				gp, gn := step_brep.analytic_surface_eval(s, umin + f64(iu) * step_u, vv)
				grid_pos[iv * cols + iu] = gp
				grid_nrm[iv * cols + iu] = gn
			}
		}
		for iv := 0; iv < nv; iv += 1 {
			vm := vmin + (f64(iv) + 0.5) * step_v
			for iu := 0; iu < nu; iu += 1 {
				um := umin + (f64(iu) + 0.5) * step_u
				inside := false
				for uvs, li in uv_loops {
					if um < lbmin[li][0] || um > lbmax[li][0] || vm < lbmin[li][1] || vm > lbmax[li][1] {
						continue
					}
					if point_in_ring_2d({um, vm}, uvs) {
						inside = !inside
					}
				}
				if !inside { continue }
				i00 := iv * cols + iu
				i10 := i00 + 1
				i01 := i00 + cols
				i11 := i01 + 1
				n00 := grid_nrm[i00]
				tn := n00 if rf.same_sense else [3]f64{-n00[0], -n00[1], -n00[2]}
				if append_oriented_tri(out, grid_pos[i00], grid_pos[i10], grid_pos[i11], tn) {
					emitted += 1
				}
				if append_oriented_tri(out, grid_pos[i00], grid_pos[i11], grid_pos[i01], tn) {
					emitted += 1
				}
			}
		}
	}
	if emitted > 0 {
		return true
	}

	// P1: the scaled CDT paths are only needed on this fallback branch, so build them here
	// instead of paying the loop_to_path64 cost on every curved face.
	scale_inv := i64(100_000)
	paths := make(poly.Paths64, len(uv_loops), context.temp_allocator)
	for uvs, li in uv_loops {
		paths[li] = sketch2d.loop_to_path64(uvs, scale_inv, context.temp_allocator)
	}
	unioned, ok_u := poly.boolean(.Union, .Even_Odd, paths, nil, context.temp_allocator)
	if !ok_u || len(unioned) == 0 {
		return false
	}
	tris, ok_t := poly.triangulate(unioned, context.temp_allocator, true)
	if !ok_t || len(tris) == 0 {
		return false
	}
	cdt_before := len(out)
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
		append_oriented_tri(out, p0, p1, p2, tn)
	}
	return len(out) > cdt_before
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
	projected_loops := make([][][2]f64, len(loops), context.temp_allocator)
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
		prev_pt: [3]f64
		have_prev := false
		hint_u, hint_v: f64
		have_hint := false
		for i in 0 ..< count {
			src := pts[i * len(pts) / count]
			// Perf: subsampling can repeat a point on dense loops; skip the projection entirely.
			if have_prev && src == prev_pt {
				continue
			}
			prev_pt = src
			have_prev = true
			// Perf: warm-start Newton from the previous loop point's (u, v); fall back to a
			// 3x3 seed grid only when the local solve misses or exceeds dist_accept.
			p: nurbs.Surface_Closest
			err: nurbs.Basis_Error
			if have_hint {
				p, err = nurbs.surface_closest_point_hinted(bsurf, src, hint_u, hint_v, dist_accept = 1e-3, grid_u = 3, grid_v = 3)
			} else {
				p, err = nurbs.surface_closest_point(bsurf, src, grid_u = 3, grid_v = 3)
			}
			if err != .None || !p.converged {
				have_hint = false
				if (i + 1 - n) * 4 > count { return false }
				continue
			}
			hint_u, hint_v = clamp(p.u, u0, u1), clamp(p.v, v0, v1)
			have_hint = true
			uv[n] = {hint_u, hint_v}
			n += 1
		}
		if n < 3 { return false }
		// Use nesting parity because STEP can omit the explicit outer bound.
		loops[li] = nurbs.trim_loop_make(uv[:n], false, context.temp_allocator)
		// A nonzero signed area requires at least three distinct UV points. Test it against the
		// loop's own bounding box instead of an exact zero so a needle-thin Newton-degenerate
		// loop is rejected the same way regardless of patch scale.
		bbox_area := (loops[li].bmax[0] - loops[li].bmin[0]) * (loops[li].bmax[1] - loops[li].bmin[1])
		if len(loops[li].pts) < 3 || math.abs(loops[li].signed_area) <= 1e-12 * max(1e-12, bbox_area) {
			return false
		}
		projected_loops[li] = loops[li].pts
		for d in 0 ..< 2 {
			if loops[li].bmax[d] <= loops[li].bmin[d] { return false }
			lo[d] = min(lo[d], loops[li].bmin[d])
			hi[d] = max(hi[d], loops[li].bmax[d])
		}
	}
	du, dv := hi[0] - lo[0], hi[1] - lo[1]
	if !(du > 0 && dv > 0) { return false }
	// Preserve the full patch's sampling density over the smaller UV rectangle without
	// letting Newton solver noise (tol=1e-8) bump an exact integer count up by one cell.
	nu := max(1, int(math.ceil(f64(res) * (du / (u1 - u0)) - 1e-6)))
	nv := max(1, int(math.ceil(f64(res) * (dv / (v1 - v0)) - 1e-6)))
	sub_nu, sub_nv := clamp(nu, 2, res), clamp(nv, 2, res)
	clipped, _, clipped_ok := conformal_trim_tessellate_nurbs(
		bsurf, projected_loops, sub_nu, sub_nv, rf.same_sense, context.temp_allocator,
	)
	if clipped_ok && len(clipped) > 0 {
		for tri in clipped {
			append(out, tri)
		}
		return true
	}

	ts := nurbs.Trimmed_Surface{
		surf = bsurf, loops = loops,
		u_min = lo[0], u_max = hi[0], v_min = lo[1], v_max = hi[1],
		tol = max(du, dv) * 0.02,
	}
	verts, norms, tris, ok := nurbs.trimmed_surface_tessellate(&ts, nu, nv, context.temp_allocator)
	if !ok || len(tris) == 0 { return false }
	out_before := len(out)
	for tri in tris {
		a, b, c := tri[0], tri[1], tri[2]
		normal := norms[a] + norms[b] + norms[c]
		if !rf.same_sense { normal = -normal }
		append_oriented_tri(out, verts[a], verts[b], verts[c], normal)
	}
	return len(out) > out_before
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
	// The grid tessellation carries no surface normals; the A8 guards are applied per triangle.
	for tri in tb.tris {
		if rf.same_sense {
			append_tri_self(out, tri)
		} else {
			append_tri_self(out, [3][3]f32{tri[0], tri[2], tri[1]})
		}
	}
	return true
}

@(private = "file")
resolve_axis1_placement :: proc(
	f: ^p21.File,
	id: u32,
	length_scale_mm: f64,
) -> (origin, axis: [3]f64, ok: bool) {
	ent, found := p21.file_find_entity(f, id)
	if !found { return {}, {}, false }
	// L8: exporters that declare a SURFACE_OF_REVOLUTION axis as AXIS2_PLACEMENT_3D (the common
	// case for AP203/AP214 writers) used to fail here and drop the face. Accept either placement.
	if ent.type_name == "AXIS2_PLACEMENT_3D" {
		fr, ok_f := step_brep.resolve_axis2_placement(f, id, length_scale_mm)
		if !ok_f { return {}, {}, false }
		return fr.origin, fr.z_dir, true
	}
	if ent.type_name != "AXIS1_PLACEMENT" { return {}, {}, false }
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	if pa.top.count < 3 { return {}, {}, false }
	vals := step_brep.step_values(&pa, pa.top)
	if vals[1].kind != .Ref { return {}, {}, false }
	pt, _, ok_p := step_brep.resolve_cartesian_point_any(f, vals[1].ref_id, length_scale_mm)
	if !ok_p { return {}, {}, false }
	dir := [3]f64{0, 0, 1}
	#partial switch vals[2].kind {
	case .Ref:
		d, ok_d := step_brep.resolve_direction(f, vals[2].ref_id)
		if !ok_d { return {}, {}, false }
		dir = d
	case .Null:
		// `$` is the only legitimate way to omit the axis direction; keep the STEP default.
		dir = [3]f64{0, 0, 1}
	case:
		// Anything else (derived / enum / complex wrapper) is malformed for an AXIS1_PLACEMENT.
		return {}, {}, false
	}
	return pt, dir, true
}

@(private = "file")
tessellate_special_step_surface :: proc(
	f: ^p21.File,
	surf_ent: ^p21.Entity,
	rf: ^step_brep.Resolved_Face_Loops,
	length_scale_mm, angle_scale_rad: f64,
	grid_res: int,
	out: ^[dynamic][3][3]f32,
	depth := 0,
) -> (is_bspline: bool, kind: step_brep.Analytic_Surface_Kind, drew: bool) {
	if depth > 4 { return false, .Plane, false }
	surf := surf_ent^
	if surf_ent.is_complex {
		// M3: a complex entity carries no type_name, so the real surface type lives in the part
		// list (same pattern as curves.odin). Promote the special part to a plain entity view.
		found_part := false
		p_lo := int(surf_ent.parts.offset)
		p_hi := p_lo + int(surf_ent.parts.count)
		if p_lo < 0 || p_hi > len(f.complex_parts) || p_hi < p_lo { return false, .Plane, false }
		for part in f.complex_parts[p_lo:p_hi] {
			switch part.type_name {
			case "OFFSET_SURFACE", "SURFACE_OF_LINEAR_EXTRUSION", "SURFACE_OF_REVOLUTION":
				surf = p21.Entity{
					id         = surf_ent.id,
					type_name  = part.type_name,
					args_raw   = part.args_raw,
					parts      = surf_ent.parts,
					is_complex = true,
				}
				found_part = true
			}
		}
		if !found_part { return false, .Plane, false }
	}
	switch surf.type_name {
	case "OFFSET_SURFACE":
		pa := p21.parse_args(surf.args_raw, context.temp_allocator)
		if pa.top.count < 3 { return false, .Plane, false }
		vals := step_brep.step_values(&pa, pa.top)
		if vals[1].kind != .Ref { return false, .Plane, false }
		// H2: the distance is a length_measure, so it may arrive as a bare real/int or wrapped in
		// a LENGTH_MEASURE(...) typed value. A silent fallback to 0 would tessellate the base
		// surface and quietly drop the offset; unsupported kinds must be rejected instead.
		dist := 0.0
		dist_ok := false
		#partial switch vals[2].kind {
		case .Real:
			dist = vals[2].real_val * length_scale_mm
			dist_ok = true
		case .Int:
			dist = f64(vals[2].int_val) * length_scale_mm
			dist_ok = true
		case .Typed:
			if vals[2].list.count >= 1 && int(vals[2].list.offset) < len(pa.values) {
				inner := pa.values[vals[2].list.offset]
				#partial switch inner.kind {
				case .Real:
					dist = inner.real_val * length_scale_mm
					dist_ok = true
				case .Int:
					dist = f64(inner.int_val) * length_scale_mm
					dist_ok = true
				case:
				}
			}
		case:
		}
		if !dist_ok || math.is_nan(dist) || math.is_inf(dist, 0) { return false, .Plane, false }
		base_ent, ok_b := p21.file_find_entity(f, vals[1].ref_id)
		if !ok_b { return false, .Plane, false }
		if asum, ok_a := step_brep.extract_analytic_surface(f, base_ent, length_scale_mm, angle_scale_rad); ok_a {
			if dist != 0 {
				switch asum.kind {
				case .Plane:
					asum.frame.origin += asum.frame.z_dir * dist
				case .Cylinder, .Sphere:
					asum.radius += dist
					if asum.radius <= 0 { return false, .Plane, false }
				case .Cone:
					ca := math.cos(asum.semi_angle)
					if math.abs(ca) < 1e-9 { return false, .Plane, false }
					asum.radius += dist / ca
				case .Torus:
					asum.radius_minor += dist
					if asum.radius_minor <= 0 { return false, .Plane, false }
				}
			}
			ok_d := tessellate_planar_face(&asum, rf, out) if asum.kind == .Plane else tessellate_curved_analytic_face(&asum, rf, grid_res, out)
			return false, asum.kind, ok_d
		}
		if dist == 0 {
			if bsurf, _, ok_bs := step_brep.extract_bspline_surface(f, base_ent, length_scale_mm, context.temp_allocator); ok_bs {
				return true, .Plane, tessellate_bspline_face(&bsurf, rf, grid_res, out)
			}
			return tessellate_special_step_surface(f, base_ent, rf, length_scale_mm, angle_scale_rad, grid_res, out, depth + 1)
		}
	case "SURFACE_OF_LINEAR_EXTRUSION":
		pa := p21.parse_args(surf.args_raw, context.temp_allocator)
		if pa.top.count < 3 { return false, .Plane, false }
		vals := step_brep.step_values(&pa, pa.top)
		if vals[1].kind != .Ref || vals[2].kind != .Ref { return false, .Plane, false }
		crv_ent, ok_c := p21.file_find_entity(f, vals[1].ref_id)
		vec_ent, ok_v := p21.file_find_entity(f, vals[2].ref_id)
		if !ok_c || !ok_v { return false, .Plane, false }
		// M3: a complex VECTOR keeps its arguments in the part list, not on the entity itself.
		vec_args := vec_ent.args_raw
		if vec_ent.is_complex {
			found_vec := false
			vp_lo := int(vec_ent.parts.offset)
			vp_hi := vp_lo + int(vec_ent.parts.count)
			if vp_lo < 0 || vp_hi > len(f.complex_parts) || vp_hi < vp_lo { return false, .Plane, false }
			for part in f.complex_parts[vp_lo:vp_hi] {
				if part.type_name == "VECTOR" {
					vec_args = part.args_raw
					found_vec = true
				}
			}
			if !found_vec { return false, .Plane, false }
		} else if vec_ent.type_name != "VECTOR" {
			return false, .Plane, false
		}
		vpa := p21.parse_args(vec_args, context.temp_allocator)
		// M7: VECTOR(orientation, direction, magnitude) - the magnitude is mandatory and must be
		// a finite length, otherwise the extrusion sweep is meaningless.
		if vpa.top.count < 3 { return false, .Plane, false }
		vvals := step_brep.step_values(&vpa, vpa.top)
		if vvals[1].kind != .Ref { return false, .Plane, false }
		mag_ok := false
		mag := 0.0
		#partial switch vvals[2].kind {
		case .Real:
			mag = vvals[2].real_val * length_scale_mm
			mag_ok = true
		case .Int:
			mag = f64(vvals[2].int_val) * length_scale_mm
			mag_ok = true
		case .Typed:
			if vvals[2].list.count >= 1 && int(vvals[2].list.offset) < len(vpa.values) {
				inner := vpa.values[vvals[2].list.offset]
				#partial switch inner.kind {
				case .Real:
					mag = inner.real_val * length_scale_mm
					mag_ok = true
				case .Int:
					mag = f64(inner.int_val) * length_scale_mm
					mag_ok = true
				case:
				}
			}
		case:
		}
		if !mag_ok || math.is_nan(mag) || math.is_inf(mag, 0) { return false, .Plane, false }
		dir, ok_d := step_brep.resolve_direction(f, vvals[1].ref_id)
		if !ok_d { return false, .Plane, false }
		crv, _, ok_crv := step_brep.extract_bspline_curve(f, crv_ent, length_scale_mm, context.temp_allocator)
		if !ok_crv || len(crv.ctrl) == 0 { return false, .Plane, false }
		// Measure loop extent along extrusion axis relative to curve start.
		base := crv.ctrl[0]
		d_min, d_max := math.F64_MAX, -math.F64_MAX
		for lp in rf.loops {
			for p in lp.pts {
				proj := step_brep.vec3_dot(p - base, dir)
				if proj < d_min { d_min = proj }
				if proj > d_max { d_max = proj }
			}
		}
		if !(d_max > d_min + 1e-6) { return false, .Plane, false }
		// M6: pad the sweep on both ends. The extent is measured from the loop samples only, so
		// edges that bulge between samples (and the curve's own parametric overshoot) would
		// otherwise be clamped flat by the trimmed grid.
		pad := 1e-3 * (d_max - d_min)
		d_lo := d_min - pad
		d_hi := d_max + pad
		for &cp in crv.ctrl {
			cp += dir * d_lo
		}
		bsurf, serr := nurbs.surface_extrude(&crv, dir, d_hi - d_lo, context.temp_allocator)
		if serr != .None { return false, .Plane, false }
		return true, .Plane, tessellate_bspline_face(&bsurf, rf, grid_res, out)
	case "SURFACE_OF_REVOLUTION":
		pa := p21.parse_args(surf.args_raw, context.temp_allocator)
		if pa.top.count < 3 { return false, .Plane, false }
		vals := step_brep.step_values(&pa, pa.top)
		if vals[1].kind != .Ref || vals[2].kind != .Ref { return false, .Plane, false }
		crv_ent, ok_c := p21.file_find_entity(f, vals[1].ref_id)
		if !ok_c { return false, .Plane, false }
		axis_orig, axis_dir, ok_ax := resolve_axis1_placement(f, vals[2].ref_id, length_scale_mm)
		if !ok_ax { return false, .Plane, false }
		crv, _, ok_crv := step_brep.extract_bspline_curve(f, crv_ent, length_scale_mm, context.temp_allocator)
		if !ok_crv || len(crv.ctrl) == 0 { return false, .Plane, false }
		bsurf, serr := nurbs.surface_revolve(&crv, axis_orig, axis_dir, 2.0 * math.PI, context.temp_allocator)
		if serr != .None { return false, .Plane, false }
		return true, .Plane, tessellate_bspline_face(&bsurf, rf, grid_res, out)
	}
	return false, .Plane, false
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
	// P10: size the triangle buffer from the entity count up front (ADVANCED_FACEs are a
	// fraction of the entity table, so entities/4 is a safe upper bound) and cap it so
	// pathological files cannot over-reserve. This avoids the repeated regrow + memmove chain
	// that dominated large assemblies.
	reserve(&tris, min(len(f.entities) / 4, 1 << 18))

	// P7: the per-face temp arena reset used to run once per face (261k free_all calls on a 60k
	// face file). Batch it every 64 faces, and additionally force a reset after any heavy face
	// (B-spline surface, many loops, or a large loop-point budget) so huge faces still release
	// their OS blocks and peak RSS stays flat.
	face_idx := 0
	force_reset := false
	for &ent in f.entities {
		if ent.type_name != "ADVANCED_FACE" { continue }
		if force_reset || (face_idx & 63) == 0 {
			free_all(context.temp_allocator)
			force_reset = false
		}
		face_idx += 1
		stats.faces_total += 1
		rf, ok_rf := step_brep.extract_face_loops_3d(f, &ent, length_scale_mm, max(grid_res, 8), context.temp_allocator)
		if !ok_rf {
			stats.faces_skipped += 1
			continue
		}
		loop_pts := 0
		for lp in rf.loops { loop_pts += len(lp.pts) }
		if len(rf.loops) > 4 || loop_pts > 256 {
			force_reset = true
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
			force_reset = true
			if tessellate_bspline_face(&bsurf, &rf, grid_res, &tris) {
				stats.faces_bspline += 1
				continue
			}
		}

		// Try OFFSET_SURFACE, SURFACE_OF_LINEAR_EXTRUSION, or SURFACE_OF_REVOLUTION.
		if is_bspline, kind_hit, drew := tessellate_special_step_surface(f, surf_ent, &rf, length_scale_mm, angle_scale_rad, grid_res, &tris); drew {
			if is_bspline {
				force_reset = true
				stats.faces_bspline += 1
			} else {
				switch kind_hit {
				case .Plane:    stats.faces_plane += 1
				case .Cylinder: stats.faces_cyl += 1
				case .Cone:     stats.faces_cone += 1
				case .Sphere:   stats.faces_sphere += 1
				case .Torus:    stats.faces_torus += 1
				}
			}
			continue
		}
		stats.faces_skipped += 1
	}

	if len(tris) == 0 {
		if fm, fstats, fok := tessellate_faceted_step_file(f, allocator); fok {
			return fm, fstats, true
		}
		return {}, stats, false
	}
	m = mesh.mesh_from_triangles(tris[:], allocator, false)
	return m, stats, true
}
