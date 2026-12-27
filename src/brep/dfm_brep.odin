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
//       molding.draft_zero, molding.draft_min, cone semi-angle draft, and NURBS ratio).
// Wiring: Reuses step_brep.detect_unit_scales and step_brep.extract_analytic_surface over
//         hwcad:step_p21. Faces are classified by parsing only the ADVANCED_FACE
//         surface reference and sense flag (no FACE_BOUND/EDGE_LOOP/EDGE_CURVE walk).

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
