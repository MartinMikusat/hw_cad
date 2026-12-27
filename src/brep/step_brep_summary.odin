package brep

import "core:fmt"
import p21 "hwcad:step_p21"

// Role: Zero-allocation AP242 B-rep entity census over a parsed p21.File.
// Wiring: Standalone diagnostic helper for importer/viewer summaries; scans f.entities once, no heap use.

STEP_Analytic_Summary :: struct {
	advanced_faces:   int,
	closed_shells:    int,
	open_shells:      int,
	sheet_models:     int,
	manifold_solids:  int,
	planes:           int,
	cylinders:        int,
	cones:            int,
	spheres:          int,
	tori:             int,
	bspline_surfaces: int,
	malformed_spans:  int,
}

@(private = "file")
sbs_classify_name :: proc(s: ^STEP_Analytic_Summary, name: string, counted_bspline: ^bool) {
	switch name {
	case "ADVANCED_FACE":
		s.advanced_faces += 1
	case "CLOSED_SHELL":
		s.closed_shells += 1
	case "OPEN_SHELL":
		s.open_shells += 1
	case "SHELL_BASED_SURFACE_MODEL":
		s.sheet_models += 1
	case "MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "FACETED_BREP":
		s.manifold_solids += 1
	case "PLANE":
		s.planes += 1
	case "CYLINDRICAL_SURFACE":
		s.cylinders += 1
	case "CONICAL_SURFACE":
		s.cones += 1
	case "SPHERICAL_SURFACE":
		s.spheres += 1
	case "TOROIDAL_SURFACE":
		s.tori += 1
	case "B_SPLINE_SURFACE", "B_SPLINE_SURFACE_WITH_KNOTS", "BEZIER_SURFACE", "RATIONAL_B_SPLINE_SURFACE":
		if counted_bspline == nil || !counted_bspline^ {
			s.bspline_surfaces += 1
			if counted_bspline != nil {
				counted_bspline^ = true
			}
		}
	}
}

// summarize_step_brep tallies B-rep topology and analytic-surface entity types in one O(N) pass.
// Nil-safe and allocation-free. Complex entities inspect every part and count B-spline surface
// parts at most once per entity.
summarize_step_brep :: proc(f: ^p21.File) -> STEP_Analytic_Summary {
	s: STEP_Analytic_Summary
	if f == nil {
		return s
	}
	parts_len := u64(len(f.complex_parts))
	for &ent in f.entities {
		if !ent.is_complex {
			sbs_classify_name(&s, ent.type_name, nil)
			continue
		}
		// Validate the whole complex-parts span before walking so a corrupt span
		// cannot yield partial counts.
		start := u64(ent.parts.offset)
		end := start + u64(ent.parts.count)
		if end < start || end > parts_len {
			s.malformed_spans += 1
			continue
		}
		counted_bspline := false
		for i := u64(0); i < u64(ent.parts.count); i += 1 {
			part := &f.complex_parts[int(start + i)]
			sbs_classify_name(&s, part.type_name, &counted_bspline)
		}
	}
	return s
}

// step_brep_summary_is_pure_analytic reports whether the file has faces and no B-spline surfaces.
step_brep_summary_is_pure_analytic :: proc(s: STEP_Analytic_Summary) -> bool {
	return s.advanced_faces > 0 && s.bspline_surfaces == 0
}

// format_step_brep_summary renders the census as one concise line.
format_step_brep_summary :: proc(s: STEP_Analytic_Summary, allocator := context.temp_allocator) -> string {
	return fmt.aprintf(
		"advanced_faces=%d closed_shells=%d manifold_solids=%d planes=%d cylinders=%d cones=%d spheres=%d tori=%d bspline_surfaces=%d",
		s.advanced_faces,
		s.closed_shells,
		s.manifold_solids,
		s.planes,
		s.cylinders,
		s.cones,
		s.spheres,
		s.tori,
		s.bspline_surfaces,
		allocator = allocator,
	)
}
