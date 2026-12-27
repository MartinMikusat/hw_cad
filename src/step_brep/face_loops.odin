package step_brep

import "core:math"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

// Role: Resolve STEP ADVANCED_FACE boundary loops into ordered 3D polyline loops.
// Wiring: Consumes step_p21 entities plus analytic.odin and curves.odin; consumed by brep/step_mesh.odin.

Face_Loop_3D :: struct {
	is_outer: bool,
	pts:      [][3]f64,
}

Resolved_Face_Loops :: struct {
	face_id:         u32,
	surface_id:      u32,
	same_sense:      bool,
	has_vertex_loop: bool,
	vertex_loop_pt:  [3]f64,
	loops:           []Face_Loop_3D,
	allocator:       type_of(context.allocator),
}

resolved_face_loops_destroy :: proc(rf: ^Resolved_Face_Loops) {
	if rf.allocator.procedure == nil { return }
	for l in rf.loops {
		delete(l.pts, rf.allocator)
	}
	delete(rf.loops, rf.allocator)
	rf^ = {}
}

resolve_vertex_point :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> ([3]f64, bool) {
	ent, ok := p21.file_find_entity(f, id)
	if !ok || ent.type_name != "VERTEX_POINT" {
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	args := step_values(&pa, pa.top)
	if len(args) < 2 || args[1].kind != .Ref {
		return {}, false
	}
	pt, is_2d, ok_p := resolve_cartesian_point_any(f, args[1].ref_id, scale_mm)
	if !ok_p || is_2d {
		return {}, false
	}
	return pt, true
}

dist3_sq :: proc(a, b: [3]f64) -> f64 {
	dx := a[0] - b[0]
	dy := a[1] - b[1]
	dz := a[2] - b[2]
	return dx * dx + dy * dy + dz * dz
}

// Rejects NaN/Inf coordinates so a bad curve evaluation never poisons a loop polyline.
is_finite_pt :: proc(p: [3]f64) -> bool {
	for c in p {
		if math.is_nan(c) || math.is_inf(c, 0) {
			return false
		}
	}
	return true
}

unwrap_curve_ent :: proc(f: ^p21.File, id: u32) -> (^p21.Entity, bool) {
	cur_id := id
	for _ in 0 ..< 4 {
		ent, ok := p21.file_find_entity(f, cur_id)
		if !ok { return nil, false }
		if !ent.is_complex && (ent.type_name == "SURFACE_CURVE" || ent.type_name == "SEAM_CURVE" || ent.type_name == "INTERSECTION_CURVE") {
			pa := p21.parse_args(ent.args_raw, context.temp_allocator)
			args := step_values(&pa, pa.top)
			if len(args) >= 2 && args[1].kind == .Ref {
				cur_id = args[1].ref_id
				continue
			}
		}
		// A PCURVE lives in a surface's 2D parameter space and can never yield 3D edge points;
		// bail out instead of sampling garbage.
		if !ent.is_complex && ent.type_name == "PCURVE" {
			return nil, false
		}
		return ent, true
	}
	return nil, false
}

// Samples a STEP EDGE_CURVE into interior+endpoint points ordered from p_start -> p_end.
// Appends points excluding the final endpoint (so loops concatenate seamlessly without dupes).
append_edge_curve_samples :: proc(
	f: ^p21.File,
	curve_id: u32,
	p_start, p_end: [3]f64,
	same_sense: bool,
	edge_orient: bool,
	scale_mm: f64,
	curve_segs: int,
	out: ^[dynamic][3]f64,
) {
	segs := max(curve_segs, 4)
	ent, ok := unwrap_curve_ent(f, curve_id)
	if !ok {
		append(out, p_start)
		return
	}

	// `unwrap_curve_ent` already peels SURFACE_CURVE/SEAM_CURVE/INTERSECTION_CURVE wrappers and
	// rejects PCURVE, so every entity sampled below is a 3D basis curve. Keep the pcurve exclusion
	// explicit here so the intent stays self-documenting (a PCURVE is 2D surface param space only).
	is_pcurve := ent.type_name == "PCURVE"
	if is_pcurve {
		append(out, p_start)
		return
	}

	// Check B-spline curve first (can be complex).
	is_bs := (!ent.is_complex && ent.type_name == "B_SPLINE_CURVE_WITH_KNOTS")
	if ent.is_complex {
		for i := u32(0); i < ent.parts.count; i += 1 {
			if f.complex_parts[ent.parts.offset + i].type_name == "B_SPLINE_CURVE_WITH_KNOTS" {
				is_bs = true
				break
			}
		}
	}
	if is_bs {
		crv, _, ok_c := extract_bspline_curve(f, ent, scale_mm, context.temp_allocator)
		if ok_c && len(crv.ctrl) > crv.degree {
			u0 := crv.knots[crv.degree]
			u1 := crv.knots[len(crv.ctrl)]
			if u1 > u0 {
				// Trimmed-endpoint parameters come from a bounded closest-point solve, never a
				// coarse parameter scan: on a 26.7 mm curve with domain [0,1] a 0.83 mm trimmed
				// sub-arc is shorter than one 1/32 span, so a scan misses the vertices by up to
				// half a span and can even step backward past p_start, producing self-crossing
				// bowtie loops that break `poly.triangulate`.
				best_s_u := u0
				best_e_u := u1
				best_s_d := math.F64_MAX
				best_e_d := math.F64_MAX
				have_trim := false
				res_s, err_s := nurbs.curve_closest_point(&crv, p_start, 32, 16, 1e-6)
				if err_s == .None {
					res_e, err_e := nurbs.curve_closest_point(&crv, p_end, 32, 16, 1e-6)
					if err_e == .None && is_finite_pt(res_s.point) && is_finite_pt(res_e.point) {
						best_s_u, best_s_d = res_s.u, res_s.dist
						best_e_u, best_e_d = res_e.u, res_e.dist
						have_trim = true
					}
				}
				if !have_trim {
					// Ill-conditioned/non-finite curves fall back to the coarse scan; it tracks
					// squared distances here so the values become Euclidean (mm) below and every
					// later comparison is a real distance.
					probe_n :: 32
					sq_s := math.F64_MAX
					sq_e := math.F64_MAX
					for k := 0; k <= probe_n; k += 1 {
						u := u0 + (u1 - u0) * f64(k) / f64(probe_n)
						pt, ep := nurbs.curve_eval(&crv, u)
						if ep != .None { continue }
						ds := dist3_sq(pt, p_start)
						de := dist3_sq(pt, p_end)
						if ds < sq_s { sq_s = ds; best_s_u = u }
						if de < sq_e { sq_e = de; best_e_u = u }
					}
					best_s_d = math.sqrt(sq_s)
					best_e_d = math.sqrt(sq_e)
				}
				// Endpoint agreement tolerance is a real Euclidean distance in millimetres,
				// chord-scaled at 5% and clamped to [1e-3, 1.0] mm: a fixed 1.0 mm bound is far
				// too loose for sub-millimetre edges, and a squared bound of 0.25 * chord_sq
				// would accept a parameter window that misses the vertex by half the edge length.
				// Degenerate/closed chords (p_start == p_end) keep a tight 1e-2 mm match budget.
				chord_sq := dist3_sq(p_start, p_end)
				is_closed_edge := chord_sq <= 1e-12
				tol := 1e-2
				if !is_closed_edge {
					tol = clamp(math.sqrt(chord_sq) * 0.05, 1e-3, 1.0)
				}
				// Both parameters are exact vertex projections, so [best_s_u, best_e_u] is walked
				// p_start -> p_end with no backward step. The EDGE_CURVE sense (same_sense /
				// edge_orient, incl. `ec_sense=F`) is applied by the caller reversing the emitted
				// polyline, never by reordering samples in here.
				if is_closed_edge {
					if best_s_d < 1e-2 {
						// Closed edge (p_start == p_end): best_s_u and best_e_u collapse onto the
						// same parameter, so a windowed sweep would emit a single point. When the
						// domain start still matches p_start, sample all of [u0, u1] instead.
						n := max(segs, 12)
						append(out, p_start)
						for k := 1; k < n; k += 1 {
							u := u0 + (u1 - u0) * f64(k) / f64(n)
							pt, ep := nurbs.curve_eval(&crv, u)
							if ep == .None && is_finite_pt(pt) {
								append(out, pt)
							}
						}
						return
					}
				} else if best_s_d < tol && best_e_d < tol && math.abs(best_e_u - best_s_u) > 1e-9 {
					// Only emit interior samples when both curve endpoints actually agree with
					// the edge vertices (within `tol`), otherwise the caller's straight
					// p_start -> p_end fallback stays in charge.
					n := max(segs, 6)
					append(out, p_start)
					for k := 1; k < n; k += 1 {
						u := best_s_u + (best_e_u - best_s_u) * (f64(k) / f64(n))
						pt, ep := nurbs.curve_eval(&crv, u)
						if ep == .None && is_finite_pt(pt) {
							append(out, pt)
						}
					}
					return
				}
			}
		}
		append(out, p_start)
		return
	}

	ac, ok_a := extract_analytic_curve(f, ent, scale_mm)
	if !ok_a || ac.is_2d || ac.kind == .Line {
		append(out, p_start)
		return
	}

	// Circle or Ellipse in 3D frame.
	r1 := ac.r1
	r2 := ac.r1 if ac.kind == .Circle else ac.r2
	if !(r1 > 1e-12 && r2 > 1e-12) {
		append(out, p_start)
		return
	}
	d0 := [3]f64{p_start[0] - ac.frame.origin[0], p_start[1] - ac.frame.origin[1], p_start[2] - ac.frame.origin[2]}
	d1 := [3]f64{p_end[0] - ac.frame.origin[0], p_end[1] - ac.frame.origin[1], p_end[2] - ac.frame.origin[2]}
	a0 := math.atan2(vec3_dot(d0, ac.frame.y_dir) / r2, vec3_dot(d0, ac.frame.x_dir) / r1)
	a1 := math.atan2(vec3_dot(d1, ac.frame.y_dir) / r2, vec3_dot(d1, ac.frame.x_dir) / r1)

	// True travel direction matches edge_orient XOR !same_sense.
	ccw := (same_sense == edge_orient)
	close_tol := max(1e-4, max(r1, r2) * 1e-6)
	is_closed := dist3_sq(p_start, p_end) < close_tol * close_tol
	delta: f64
	if is_closed {
		delta = (2.0 * math.PI) if ccw else (-2.0 * math.PI)
	} else {
		delta = a1 - a0
		if ccw {
			for delta <= 1e-12 { delta += 2.0 * math.PI }
			for delta > 2.0 * math.PI + 1e-12 { delta -= 2.0 * math.PI }
		} else {
			for delta >= -1e-12 { delta -= 2.0 * math.PI }
			for delta < -2.0 * math.PI - 1e-12 { delta += 2.0 * math.PI }
		}
	}
	n := max(4, int(math.ceil(math.abs(delta) / (2.0 * math.PI) * f64(segs * 2))))
	if n > 64 { n = 64 }
	append(out, p_start)
	for k := 1; k < n; k += 1 {
		ang := a0 + delta * f64(k) / f64(n)
		cx := r1 * math.cos(ang)
		cy := r2 * math.sin(ang)
		pt := [3]f64{
			ac.frame.origin[0] + cx * ac.frame.x_dir[0] + cy * ac.frame.y_dir[0],
			ac.frame.origin[1] + cx * ac.frame.x_dir[1] + cy * ac.frame.y_dir[1],
			ac.frame.origin[2] + cx * ac.frame.x_dir[2] + cy * ac.frame.y_dir[2],
		}
		append(out, pt)
	}
}

// Extracts ordered 3D boundary loops for an ADVANCED_FACE. Returns ok=false if the face has no valid edge loops.
extract_face_loops_3d :: proc(
	f: ^p21.File,
	ent: ^p21.Entity,
	scale_mm := 1.0,
	curve_segs := 12,
	allocator := context.allocator,
) -> (rf: Resolved_Face_Loops, ok: bool) {
	fi, ok_fi := extract_face_topology(f, ent, context.temp_allocator)
	if !ok_fi || len(fi.bounds) == 0 {
		return {}, false
	}

	loops_dyn := make([dynamic]Face_Loop_3D, 0, len(fi.bounds), allocator)
	defer {
		if !ok {
			for l in loops_dyn {
				delete(l.pts, allocator)
			}
			delete(loops_dyn)
		}
	}

	has_vloop := false
	vloop_pt := [3]f64{}
	for b in fi.bounds {
		loop_ent, ok_l := p21.file_find_entity(f, b.loop_id)
		if !ok_l { continue }
		if loop_ent.type_name == "VERTEX_LOOP" {
			lpa := p21.parse_args(loop_ent.args_raw, context.temp_allocator)
			largs := step_values(&lpa, lpa.top)
			if len(largs) >= 2 && largs[1].kind == .Ref {
				if vpt, ok_v := resolve_vertex_point(f, largs[1].ref_id, scale_mm); ok_v {
					has_vloop = true
					vloop_pt = vpt
				}
			}
			continue
		}
		if loop_ent.type_name != "EDGE_LOOP" {
			continue
		}
		lpa := p21.parse_args(loop_ent.args_raw, context.temp_allocator)
		largs := step_values(&lpa, lpa.top)
		if len(largs) < 2 || largs[1].kind != .List {
			continue
		}
		pts := make([dynamic][3]f64, context.temp_allocator)
		for oeref in step_values(&lpa, largs[1].list) {
			if oeref.kind != .Ref { continue }
			oe, ok_oe := p21.file_find_entity(f, oeref.ref_id)
			if !ok_oe || oe.type_name != "ORIENTED_EDGE" { continue }
			opa := p21.parse_args(oe.args_raw, context.temp_allocator)
			oargs := step_values(&opa, opa.top)
			if len(oargs) < 5 || oargs[3].kind != .Ref { continue }
			edge_orient, ok_eo := step_boolean(oargs[4])
			if !ok_eo { continue }

			ec, ok_ec := p21.file_find_entity(f, oargs[3].ref_id)
			if !ok_ec || ec.type_name != "EDGE_CURVE" { continue }
			epa := p21.parse_args(ec.args_raw, context.temp_allocator)
			eargs := step_values(&epa, epa.top)
			if len(eargs) < 5 || eargs[1].kind != .Ref || eargs[2].kind != .Ref || eargs[3].kind != .Ref {
				continue
			}
			same_sense, ok_ss := step_boolean(eargs[4])
			if !ok_ss { continue }

			v0, ok_v0 := resolve_vertex_point(f, eargs[1].ref_id, scale_mm)
			v1, ok_v1 := resolve_vertex_point(f, eargs[2].ref_id, scale_mm)
			if !ok_v0 || !ok_v1 { continue }
			// Degenerate/degenerate-numeric vertices (NaN/Inf from a malformed or zero-scale
			// CARTESIAN_POINT) would poison every point appended for this edge: skip just the edge.
			if !is_finite_pt(v0) || !is_finite_pt(v1) { continue }

			p_start := v0 if edge_orient else v1
			p_end := v1 if edge_orient else v0
			append_edge_curve_samples(f, eargs[3].ref_id, p_start, p_end, same_sense, edge_orient, scale_mm, curve_segs, &pts)
		}
		if len(pts) < 3 {
			continue
		}
		// Drop any residual non-finite samples before publishing the loop.
		n_valid := 0
		for p in pts {
			if is_finite_pt(p) {
				n_valid += 1
			}
		}
		if n_valid < 3 {
			continue
		}
		out_pts := make([][3]f64, n_valid, allocator)
		wi := 0
		for p in pts {
			if !is_finite_pt(p) {
				continue
			}
			out_pts[wi] = p
			wi += 1
		}
		append(&loops_dyn, Face_Loop_3D{is_outer = b.is_outer, pts = out_pts})
	}

	if len(loops_dyn) == 0 {
		return {}, false
	}
	rf = Resolved_Face_Loops{
		face_id         = fi.face_id,
		surface_id      = fi.surface_id,
		same_sense      = fi.same_sense,
		has_vertex_loop = has_vloop,
		vertex_loop_pt  = vloop_pt,
		loops           = loops_dyn[:],
		allocator       = allocator,
	}
	ok = true
	return
}
