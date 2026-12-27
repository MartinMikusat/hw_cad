package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"

import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Exact, zero-tessellation-error analytic STEP B-rep DFM analyzer.
//       Walks ADVANCED_FACE entities directly via step_brep.extract_analytic_surface
//       (no meshing chord error!), mirroring text-to-cad's exact B-rep checks
//       (cnc.hole_diameter, cnc.hole_diameter_small, cnc.internal_corner_small,
//       cnc.hole_depth_ratio, molding.draft_zero, molding.draft_min, cone semi-angle
//       draft, and NURBS ratio).
// Wiring: Reuses step_brep.detect_unit_scales and step_brep.extract_analytic_surface over
//         hwcad:step_p21. Faces are classified by parsing only the ADVANCED_FACE
//         surface reference and sense flag; the only boundary walk is the bounded
//         axial-hole depth pass (bdfm_cyl_axial_span) on inward cylinders.

BRep_DFM_Finding :: struct {
	is_error: bool,
	code:     string,
	measured: f64,
	limit:    f64,
	message:  string,
}

BRep_DFM_Report :: struct {
	ok:                 bool,
	faces_total:        int,
	faces_plane:        int,
	faces_cyl:          int,
	faces_cone:         int,
	faces_sphere:       int,
	faces_torus:        int,
	faces_bspline:      int,
	hole_count:         int,
	min_hole_diam_mm:   f64,
	max_hole_diam_mm:   f64,
	// Exact cylindrical hole axial depth (zero tessellation error): the largest L/D
	// ratio over the true full-turn drilled holes, and how many exceed BDFM_HOLE_LD_MAX.
	max_hole_ld_ratio:  f64,
	deep_hole_count:    int,
	min_fillet_r_mm:    f64,
	zero_draft_planes:  int,
	low_draft_planes:   int,
	min_cone_draft_deg: f64,
	bspline_ratio:      f64,
	// Swept/offset surface faces (linear extrusion, revolution, offset).
	faces_swept:            int,
	// Exact B-rep optimal cardinal pull axis (no tessellation error): the axis
	// among {1,0,0},{0,1,0},{0,0,1} with the fewest zero-draft planar walls.
	best_pull_axis:         [3]f64,
	best_zero_draft_planes: int,
	findings:               []BRep_DFM_Finding,
	allocator:          type_of(context.allocator),
}

brep_dfm_report_destroy :: proc(r: ^BRep_DFM_Report) {
	if r == nil || r.allocator.procedure == nil {
		return
	}
	for fn in r.findings {
		if len(fn.message) > 0 {
			delete(fn.message, r.allocator)
		}
	}
	if len(r.findings) > 0 {
		delete(r.findings, r.allocator)
	}
	r^ = {}
}

@(private = "file")
bdfm_push :: proc(
	list: ^[dynamic]BRep_DFM_Finding,
	alloc: mem.Allocator,
	is_error: bool,
	code: string,
	measured, limit: f64,
	format: string,
	args: ..any,
) {
	append(list, BRep_DFM_Finding{
		is_error = is_error,
		code     = code,
		measured = measured,
		limit    = limit,
		message  = fmt.aprintf(format, ..args, allocator = alloc),
	})
}

@(private = "file")
bdfm_is_bspline_ent :: proc(ent: ^p21.Entity) -> bool {
	if ent == nil {
		return false
	}
	if strings.contains(ent.type_name, "B_SPLINE_SURFACE") || strings.contains(ent.type_name, "BEZIER_SURFACE") {
		return true
	}
	if ent.is_complex {
		raw := string(ent.args_raw)
		if strings.contains(raw, "B_SPLINE_SURFACE") || strings.contains(raw, "BEZIER_SURFACE") {
			return true
		}
	}
	return false
}

// A swept or offset surface carries no single analytic frame, so its faces are
// counted separately instead of being folded into the planar-wall draft checks.
@(private = "file")
bdfm_is_swept_ent :: proc(ent: ^p21.Entity) -> bool {
	if ent == nil {
		return false
	}
	if strings.contains(ent.type_name, "SURFACE_OF_LINEAR_EXTRUSION") ||
	   strings.contains(ent.type_name, "SURFACE_OF_REVOLUTION") ||
	   strings.contains(ent.type_name, "OFFSET_SURFACE") {
		return true
	}
	if ent.is_complex {
		raw := string(ent.args_raw)
		if strings.contains(raw, "SURFACE_OF_LINEAR_EXTRUSION") ||
		   strings.contains(raw, "SURFACE_OF_REVOLUTION") ||
		   strings.contains(raw, "OFFSET_SURFACE") {
			return true
		}
	}
	return false
}

// Traversal caps for the axial hole walk: a hostile Part 21 file must not turn one
// cylindrical face into an unbounded FACE_BOUND/EDGE_LOOP/ORIENTED_EDGE/EDGE_CURVE walk,
// so the whole depth pass stays well under 1 ms per face.
BDFM_AXIAL_MAX_BOUNDS :: 16  // FACE_BOUND / FACE_OUTER_BOUND refs honoured per ADVANCED_FACE
BDFM_AXIAL_MAX_EDGES  :: 128 // ORIENTED_EDGE refs honoured per EDGE_LOOP
BDFM_HOLE_LD_MAX      :: 4.0 // deep-hole warning threshold (depth / diameter)

// Cosine cut between a semicircular bore arc and an open corner fillet: a >= 170 degree
// arc keeps `cos_a <= cos(170 deg) = -0.98480775`, while a 90 degree fillet sits at ~0.0.
BDFM_HALF_TURN_COS_MIN :: -0.9848

// Resolve `VERTEX_POINT('',#point)` to exact millimetre coordinates. A 2D or non-finite
// point carries no axial position, so it is refused rather than guessed.
@(private = "file")
bdfm_vertex_coords :: proc(
	f: ^p21.File,
	id: u32,
	scale_mm: f64,
	scratch: mem.Allocator,
) -> ([3]f64, bool) {
	v, found := p21.file_find_entity(f, id)
	if !found || v == nil || v.type_name != "VERTEX_POINT" {
		return {}, false
	}
	// VERTEX_POINT layout: [0] name, [1] vertex_geometry (CARTESIAN_POINT ref).
	pa := p21.parse_args(v.args_raw, scratch)
	defer p21.parsed_args_destroy(&pa)
	args := step_brep.step_values(&pa, pa.top)
	if len(args) < 2 || args[1].kind != .Ref {
		return {}, false
	}
	pt, is_2d, ok := step_brep.resolve_cartesian_point_any(f, args[1].ref_id, scale_mm)
	if !ok || is_2d || !step_brep.is_finite3(pt) {
		return {}, false
	}
	return pt, true
}

// Resolve `ORIENTED_EDGE('',*,*,#edge_curve,.T.)` to its EDGE_CURVE endpoints and curve.
@(private = "file")
bdfm_oriented_edge :: proc(
	f: ^p21.File,
	id: u32,
	scratch: mem.Allocator,
) -> (
	curve_ent: ^p21.Entity,
	v_start: u32,
	v_end: u32,
	ok: bool,
) {
	oe, found := p21.file_find_entity(f, id)
	if !found || oe == nil || oe.type_name != "ORIENTED_EDGE" {
		return nil, 0, 0, false
	}
	// ORIENTED_EDGE layout: [0] name, [1] edge_start, [2] edge_end, [3] edge_element,
	// [4] orientation. Boundary loops carry `*` derived values in both vertex slots.
	oargs := p21.parse_args(oe.args_raw, scratch)
	defer p21.parsed_args_destroy(&oargs)
	ovals := step_brep.step_values(&oargs, oargs.top)
	if len(ovals) < 4 || ovals[3].kind != .Ref {
		return nil, 0, 0, false
	}
	ec, ec_found := p21.file_find_entity(f, ovals[3].ref_id)
	if !ec_found || ec == nil || ec.type_name != "EDGE_CURVE" {
		return nil, 0, 0, false
	}
	// EDGE_CURVE layout: [0] name, [1] edge_start (VERTEX_POINT), [2] edge_end
	// (VERTEX_POINT), [3] edge_geometry (curve), [4] same_sense.
	eargs := p21.parse_args(ec.args_raw, scratch)
	defer p21.parsed_args_destroy(&eargs)
	evals := step_brep.step_values(&eargs, eargs.top)
	if len(evals) < 4 || evals[1].kind != .Ref || evals[2].kind != .Ref || evals[3].kind != .Ref {
		return nil, 0, 0, false
	}
	crv, crv_found := p21.file_find_entity(f, evals[3].ref_id)
	if !crv_found || crv == nil {
		return nil, 0, 0, false
	}
	return crv, evals[1].ref_id, evals[2].ref_id, true
}

// Exact axial extent of one EDGE_LOOP. Every VERTEX_POINT is projected onto the unit `axis`,
// so the span is analytic and carries zero tessellation error. `closed_circle` is the ISO
// signature of a full-turn hole boundary, which a drilled hole has and an open quarter-round
// internal fillet does not. Two encodings qualify:
//  1. the seam-slit full circle (`EDGE_CURVE(start = end)` backed by a CIRCLE), and
//  2. a *split* half-cylinder bore, which SolidWorks/OCCT export as two 180 degree
//     semicircular `ADVANCED_FACE`s whose `EDGE_CURVE` keeps `v_start != v_end`.
// Case 2 is detected purely from geometry: the two endpoint directions, projected
// perpendicular to the cylinder `cyl_axis` and measured from `cyl_origin`, are nearly
// antipodal for a >= 170 degree arc (`cos_a <= cos(170 deg) = -0.9848`). A 90 degree
// internal corner fillet has `cos_a ~ 0.0`, so it stays cleanly excluded.
@(private = "file")
bdfm_loop_axial_extent :: proc(
	f: ^p21.File,
	loop_ent: ^p21.Entity,
	axis: [3]f64,
	cyl_origin: [3]f64,
	cyl_axis: [3]f64,
	scale_mm: f64,
	scratch: mem.Allocator,
) -> (min_t: f64, max_t: f64, have_pt: bool, closed_circle: bool, ok: bool) {
	if f == nil || loop_ent == nil || loop_ent.type_name != "EDGE_LOOP" {
		return 0, 0, false, false, false
	}
	// EDGE_LOOP layout: [0] name, [1] edge_list (ORIENTED_EDGE refs).
	largs := p21.parse_args(loop_ent.args_raw, scratch)
	defer p21.parsed_args_destroy(&largs)
	lvals := step_brep.step_values(&largs, largs.top)
	if len(lvals) < 2 || lvals[1].kind != .List {
		return 0, 0, false, false, false
	}
	refs := step_brep.step_values(&largs, lvals[1].list)
	for ref_val, i in refs {
		if i >= BDFM_AXIAL_MAX_EDGES {
			break
		}
		if ref_val.kind != .Ref {
			continue
		}
		curve_ent, v_start, v_end, edge_ok := bdfm_oriented_edge(f, ref_val.ref_id, scratch)
		if !edge_ok {
			continue
		}
		if v_start == v_end && curve_ent.type_name == "CIRCLE" {
			closed_circle = true
		} else if curve_ent.type_name == "CIRCLE" {
			// Split half-cylinder bore: `v_start != v_end`, so decide from geometry whether
			// the CIRCLE arc is a semicircle (full bore) or an open corner fillet.
			p0, p0_ok := bdfm_vertex_coords(f, v_start, scale_mm, scratch)
			p1, p1_ok := bdfm_vertex_coords(f, v_end, scale_mm, scratch)
			if p0_ok && p1_ok {
				d0 := [3]f64{p0[0] - cyl_origin[0], p0[1] - cyl_origin[1], p0[2] - cyl_origin[2]}
				d1 := [3]f64{p1[0] - cyl_origin[0], p1[1] - cyl_origin[1], p1[2] - cyl_origin[2]}
				t0 := step_brep.vec3_dot(d0, cyl_axis)
				t1 := step_brep.vec3_dot(d1, cyl_axis)
				r0 := [3]f64{
					d0[0] - t0 * cyl_axis[0],
					d0[1] - t0 * cyl_axis[1],
					d0[2] - t0 * cyl_axis[2],
				}
				r1 := [3]f64{
					d1[0] - t1 * cyl_axis[0],
					d1[1] - t1 * cyl_axis[1],
					d1[2] - t1 * cyl_axis[2],
				}
				l0 := math.sqrt(step_brep.vec3_dot(r0, r0))
				l1 := math.sqrt(step_brep.vec3_dot(r1, r1))
				if l0 > 1e-6 && l1 > 1e-6 {
					cos_a := clamp(step_brep.vec3_dot(r0, r1) / (l0 * l1), -1.0, 1.0)
					if cos_a <= BDFM_HALF_TURN_COS_MIN {
						closed_circle = true
					}
				}
			}
		}
		vids := [2]u32{v_start, v_end}
		for vid in vids {
			pt, pt_ok := bdfm_vertex_coords(f, vid, scale_mm, scratch)
			if !pt_ok {
				continue
			}
			t := step_brep.vec3_dot(pt, axis)
			if !have_pt || t < min_t {
				min_t = t
			}
			if !have_pt || t > max_t {
				max_t = t
			}
			have_pt = true
		}
	}
	return min_t, max_t, have_pt, closed_circle, true
}

// Exact axial depth of a cylindrical hole, walked as ADVANCED_FACE -> FACE_BOUND -> EDGE_LOOP
// -> ORIENTED_EDGE -> EDGE_CURVE -> VERTEX_POINT. The endpoints of every boundary edge are
// projected onto the cylinder `axis`, so the depth needs no tessellation at all.
//
// `is_full_hole` separates a true full-turn drilled hole from an open quarter-round internal
// fillet. Two hole encodings qualify: the ISO seam-slit full circle
// (`EDGE_CURVE(start = end)` with a CIRCLE geometry), and the *split* half-cylinder bore that
// SolidWorks/OCCT export as two 180 degree semicircular faces with `v_start != v_end`
// (recognised geometrically in `bdfm_loop_axial_extent`). `cyl_origin` is the cylinder frame
// origin used as the radial centre for that arc-angle test. The walk is bounded by
// BDFM_AXIAL_MAX_BOUNDS bounds and BDFM_AXIAL_MAX_EDGES edges per loop.
bdfm_cyl_axial_span :: proc(
	f: ^p21.File,
	face_ent: ^p21.Entity,
	axis: [3]f64,
	cyl_origin := [3]f64{0, 0, 0},
	scale_mm := 1.0,
	scratch := context.temp_allocator,
) -> (depth_mm: f64, is_full_hole: bool, ok: bool) {
	if f == nil || face_ent == nil || face_ent.type_name != "ADVANCED_FACE" {
		return 0, false, false
	}
	if !step_brep.is_finite3(axis) || !step_brep.is_finite(scale_mm) || !(scale_mm > 0) {
		return 0, false, false
	}
	ax, axis_ok := step_brep.vec3_norm(axis)
	if !axis_ok {
		return 0, false, false
	}
	// ADVANCED_FACE layout: [0] name, [1] bounds, [2] face_geometry, [3] same_sense.
	fargs := p21.parse_args(face_ent.args_raw, scratch)
	defer p21.parsed_args_destroy(&fargs)
	fvals := step_brep.step_values(&fargs, fargs.top)
	if len(fvals) < 2 || fvals[1].kind != .List {
		return 0, false, false
	}
	bounds := step_brep.step_values(&fargs, fvals[1].list)
	min_t := 0.0
	max_t := 0.0
	have_pt := false
	for bound_val, i in bounds {
		if i >= BDFM_AXIAL_MAX_BOUNDS {
			break
		}
		if bound_val.kind != .Ref {
			continue
		}
		bound_ent, bound_found := p21.file_find_entity(f, bound_val.ref_id)
		if !bound_found || bound_ent == nil {
			continue
		}
		// FACE_BOUND / FACE_OUTER_BOUND layout: [0] name, [1] bound (EDGE_LOOP),
		// [2] orientation.
		bargs := p21.parse_args(bound_ent.args_raw, scratch)
		bvals := step_brep.step_values(&bargs, bargs.top)
		loop_id: u32
		have_loop := false
		if len(bvals) >= 2 && bvals[1].kind == .Ref {
			loop_id = bvals[1].ref_id
			have_loop = true
		}
		p21.parsed_args_destroy(&bargs)
		if !have_loop {
			continue
		}
		loop_ent, loop_found := p21.file_find_entity(f, loop_id)
		if !loop_found || loop_ent == nil {
			continue
		}
		lmin, lmax, lhave, lclosed, loop_ok := bdfm_loop_axial_extent(f, loop_ent, ax, cyl_origin, ax, scale_mm, scratch)
		if !loop_ok {
			continue
		}
		if lclosed {
			is_full_hole = true
		}
		if !lhave {
			continue
		}
		if !have_pt || lmin < min_t {
			min_t = lmin
		}
		if !have_pt || lmax > max_t {
			max_t = lmax
		}
		have_pt = true
	}
	return max_t - min_t, is_full_hole, have_pt && max_t > min_t
}

// Parse only the ADVANCED_FACE surface reference and sense flag. The full
// step_brep.extract_face_topology walk over FACE_BOUND/EDGE_LOOP/ORIENTED_EDGE/
// EDGE_CURVE is pure overhead for a DFM surface classification pass.
@(private = "file")
bdfm_face_surface_and_sense :: proc(
	f: ^p21.File,
	ent: ^p21.Entity,
	scratch: mem.Allocator,
) -> (surf_ent: ^p21.Entity, same_sense: bool, ok: bool) {
	if f == nil || ent == nil || ent.type_name != "ADVANCED_FACE" {
		return nil, false, false
	}
	pa := p21.parse_args(ent.args_raw, scratch)
	defer p21.parsed_args_destroy(&pa)
	// ADVANCED_FACE layout: [0] name, [1] bounds, [2] face_geometry, [3] same_sense.
	args := step_brep.step_values(&pa, pa.top)
	if len(args) < 4 || args[2].kind != .Ref {
		return nil, false, false
	}
	sense, valid := step_brep.step_boolean(args[3])
	if !valid {
		return nil, false, false
	}
	se, found := p21.file_find_entity(f, args[2].ref_id)
	if !found || se == nil {
		return nil, false, false
	}
	return se, sense, true
}

analyze_step_brep_dfm :: proc(
	f: ^p21.File,
	pull_axis := [3]f64{0, 0, 1},
	allocator := context.allocator,
) -> BRep_DFM_Report {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	rep := BRep_DFM_Report{ok = true, allocator = alloc}
	if f == nil || len(f.entities) == 0 {
		return rep
	}

	pull := pull_axis
	if !step_brep.is_finite3(pull) {
		pull = {0, 0, 1}
	}
	norm_ok: bool
	pull, norm_ok = step_brep.vec3_norm(pull)
	if !norm_ok {
		pull = {0, 0, 1}
	}

	length_scale_mm, angle_scale_rad := step_brep.detect_unit_scales(f)
	have_hole := false
	have_fillet := false
	have_cone := false

	// Per-face argument parsing uses the temp allocator, matching
	// step_brep.extract_face_topology, so no per-face arena storage accumulates.
	scratch := context.temp_allocator

	// Per-cardinal-axis zero-draft wall counts, in {X, Y, Z} order. Filled in the
	// single planar-face pass below with the exact same draft rule as the caller
	// pull axis, so the optimal axis costs no extra traversal or allocation.
	zero_draft_by_axis := [3]int{0, 0, 0}
	// Priority ranks: caller pull wins, then Z, Y, X.
	pull_rank := [3]int{3, 2, 1}
	for i in 0 ..< 3 {
		axis := [3]f64{0, 0, 0}
		axis[i] = 1.0
		if math.abs(step_brep.vec3_dot(axis, pull)) > 1.0 - 1e-9 {
			pull_rank[i] = 0
		}
	}

	for &ent in f.entities {
		if ent.type_name != "ADVANCED_FACE" {
			continue
		}
		rep.faces_total += 1

		surf_ent, same_sense, face_ok := bdfm_face_surface_and_sense(f, &ent, scratch)
		if !face_ok || surf_ent == nil {
			continue
		}
		if bdfm_is_swept_ent(surf_ent) {
			rep.faces_swept += 1
		}
		asum, aok := step_brep.extract_analytic_surface(f, surf_ent, length_scale_mm, angle_scale_rad)
		if !aok {
			if bdfm_is_bspline_ent(surf_ent) {
				rep.faces_bspline += 1
			}
			continue
		}

		switch asum.kind {
		case .Plane:
			rep.faces_plane += 1
			n := asum.frame.z_dir
			dp := math.abs(step_brep.vec3_dot(n, pull))
			draft_deg := math.asin(clamp(dp, 0.0, 1.0)) * (180.0 / math.PI)
			// Ignore nearly horizontal caps (top/bottom parting faces); judge walls only.
			if draft_deg <= 45.0 {
				if draft_deg < 0.05 {
					rep.zero_draft_planes += 1
				} else if draft_deg < 2.0 {
					rep.low_draft_planes += 1
				}
			}
			// Same rule per cardinal axis, reusing the exact surface normal.
			for i in 0 ..< 3 {
				adp := clamp(math.abs(n[i]), 0.0, 1.0)
				adeg := math.asin(adp) * (180.0 / math.PI)
				if adeg <= 45.0 && adeg < 0.05 {
					zero_draft_by_axis[i] += 1
				}
			}
		case .Cylinder:
			rep.faces_cyl += 1
			r := math.abs(asum.radius)
			if !same_sense && step_brep.is_finite(r) && r > 0 {
				diam := 2.0 * r
				rep.hole_count += 1
				if !have_hole || diam < rep.min_hole_diam_mm {
					rep.min_hole_diam_mm = diam
				}
				if !have_hole || diam > rep.max_hole_diam_mm {
					rep.max_hole_diam_mm = diam
				}
				have_hole = true
				if r < 2.0 {
					if !have_fillet || r < rep.min_fillet_r_mm {
						rep.min_fillet_r_mm = r
						have_fillet = true
					}
				}
				// Exact axial depth of the drilled hole, distinguishing a true full-turn
				// hole (seam-slit or split half-cylinder bore) from an open quarter-round
				// internal fillet. Only inward cylinders (already `!same_sense`) carry a
				// hole, so bosses are never measured.
				depth_mm, is_full_hole, axial_ok := bdfm_cyl_axial_span(f, &ent, asum.frame.z_dir, asum.frame.origin, length_scale_mm, scratch)
				if axial_ok && is_full_hole && depth_mm > 0 {
					ld := depth_mm / diam
					if ld > rep.max_hole_ld_ratio {
						rep.max_hole_ld_ratio = ld
					}
					if ld > BDFM_HOLE_LD_MAX {
						rep.deep_hole_count += 1
					}
				}
			}
		case .Cone:
			rep.faces_cone += 1
			deg := math.abs(asum.semi_angle) * (180.0 / math.PI)
			if step_brep.is_finite(deg) && deg > 0 {
				if !have_cone || deg < rep.min_cone_draft_deg {
					rep.min_cone_draft_deg = deg
					have_cone = true
				}
			}
		case .Sphere:
			rep.faces_sphere += 1
		case .Torus:
			rep.faces_torus += 1
			mr := math.abs(asum.radius_minor)
			if step_brep.is_finite(mr) && mr > 0 {
				if !have_fillet || mr < rep.min_fillet_r_mm {
					rep.min_fillet_r_mm = mr
					have_fillet = true
				}
			}
		}
	}

	if rep.faces_total > 0 {
		rep.bspline_ratio = f64(rep.faces_bspline) / f64(rep.faces_total)
	}

	// Exact cardinal pull axis: fewest zero-draft planar walls, at zero
	// tessellation error because it reuses the analytic normals above.
	{
		best := 0
		for i in 1 ..< 3 {
			if zero_draft_by_axis[i] < zero_draft_by_axis[best] ||
			   (zero_draft_by_axis[i] == zero_draft_by_axis[best] && pull_rank[i] < pull_rank[best]) {
				best = i
			}
		}
		axis := [3]f64{0, 0, 0}
		axis[best] = 1.0
		rep.best_pull_axis = axis
		rep.best_zero_draft_planes = zero_draft_by_axis[best]
	}

	findings := make([dynamic]BRep_DFM_Finding, 0, 8, alloc)
	if have_hole {
		if rep.min_hole_diam_mm < 0.05 {
			bdfm_push(&findings, alloc, true, "cnc.hole_diameter", rep.min_hole_diam_mm, 0.05,
				"minimum exact B-rep hole diameter %.4f mm is below 0.05 mm feasibility floor",
				rep.min_hole_diam_mm)
		} else if rep.min_hole_diam_mm < 1.0 {
			bdfm_push(&findings, alloc, false, "cnc.hole_diameter_small", rep.min_hole_diam_mm, 1.0,
				"minimum exact B-rep hole diameter %.3f mm requires a micro-drill (< 1.0 mm)",
				rep.min_hole_diam_mm)
		}
	}
	if have_fillet && rep.min_fillet_r_mm < 1.25 {
		bdfm_push(&findings, alloc, false, "cnc.internal_corner_small", rep.min_fillet_r_mm, 1.25,
			"minimum internal fillet/bore radius %.3f mm is below 1.25 mm standard 2.5 mm end-mill radius",
			rep.min_fillet_r_mm)
	}
	if rep.zero_draft_planes > 0 {
		bdfm_push(&findings, alloc, false, "molding.draft_zero", f64(rep.zero_draft_planes), 0.0,
			"%d exact planar wall face(s) have zero draft (< 0.05 deg) along pull axis (%.2f, %.2f, %.2f)",
			rep.zero_draft_planes, pull[0], pull[1], pull[2])
	}
	if rep.low_draft_planes > 0 {
		bdfm_push(&findings, alloc, false, "molding.draft_min", f64(rep.low_draft_planes), 2.0,
			"%d exact planar wall face(s) have low draft (0.05..2.0 deg) along pull axis (%.2f, %.2f, %.2f)",
			rep.low_draft_planes, pull[0], pull[1], pull[2])
	}
	if have_cone && rep.min_cone_draft_deg < 2.0 {
		bdfm_push(&findings, alloc, false, "molding.cone_draft_low", rep.min_cone_draft_deg, 2.0,
			"minimum exact conical wall draft %.2f deg is below 2.0 deg molding recommendation",
			rep.min_cone_draft_deg)
	}

	if rep.deep_hole_count > 0 {
		bdfm_push(&findings, alloc, false, "cnc.hole_depth_ratio", rep.max_hole_ld_ratio, BDFM_HOLE_LD_MAX,
			"%d exact cylindrical hole(s) exceed 4:1 L/D depth ratio (max %.2f:1)",
			rep.deep_hole_count, rep.max_hole_ld_ratio)
	}

	for fn in findings {
		if fn.is_error {
			rep.ok = false
			break
		}
	}
	if len(findings) > 0 {
		rep.findings = findings[:]
	} else {
		delete(findings)
	}
	return rep
}
