package brep

import "hwcad:mesh"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Tessellate STEP Part-21 FACETED_BREP / POLY_LOOP faces (e.g. AP242 files emitted by
//       step_export.odin or external mesh-backed STEP exporters) into a watertight Tri_Mesh.
// Wiring: Fallback invoked by tessellate_step_file (step_mesh.odin) when a file carries zero
//         ADVANCED_FACE triangles; reuses step_p21.parse_args and step_brep.extract_length_scale /
//         resolve_cartesian_point.

@(private = "file")
sf_resolve_point :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> (p: [3]f32, ok: bool) {
	ent, found := p21.file_find_entity(f, id)
	if !found {
		return {}, false
	}
	if ent.type_name == "VERTEX_POINT" {
		vpa := p21.parse_args(ent.args_raw, context.temp_allocator)
		if vpa.top.count < 2 {
			return {}, false
		}
		vvals := step_brep.step_values(&vpa, vpa.top)
		if vvals[1].kind != .Ref {
			return {}, false
		}
		ent, found = p21.file_find_entity(f, vvals[1].ref_id)
		if !found {
			return {}, false
		}
	}
	if ent.type_name != "CARTESIAN_POINT" {
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	if pa.top.count < 2 {
		return {}, false
	}
	vals := step_brep.step_values(&pa, pa.top)
	if vals[1].kind != .List || vals[1].list.count < 3 {
		return {}, false
	}
	coords := step_brep.step_values(&pa, vals[1].list)
	out: [3]f64
	for k in 0 ..< 3 {
		#partial switch coords[k].kind {
		case .Real: out[k] = coords[k].real_val * scale_mm
		case .Int:  out[k] = f64(coords[k].int_val) * scale_mm
		case: return {}, false
		}
	}
	return [3]f32{f32(out[0]), f32(out[1]), f32(out[2])}, true
}

// Walks FACE_SURFACE / FACE_OUTER_BOUND / POLY_LOOP records (or standalone POLY_LOOP records)
// and emits outward-wound fan triangles scaled to millimetres. Honors `same_sense` on FACE_SURFACE
// so closed FACETED_BREP round-trips preserve exact signed volume and winding.
tessellate_faceted_step_file :: proc(
	f: ^p21.File,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	if f == nil || len(f.entities) == 0 {
		return {}, {}, false
	}
	scale_mm, _ := step_brep.detect_unit_scales(f)
	if !(scale_mm > 0) {
		scale_mm = 1.0
	}

	tris := make([dynamic][3][3]f32, 0, len(f.entities) / 3 + 1, context.temp_allocator)
	defer delete(tris)

	// Collect per-POLY_LOOP orientation hint from enclosing FACE_SURFACE -> FACE_OUTER_BOUND.
	// Default is true (forward loop order).
	poly_pts := make([dynamic][3]f32, 0, 8, context.temp_allocator)
	defer delete(poly_pts)

	saw_face_surface := false
	for &ent in f.entities {
		if ent.type_name != "FACE_SURFACE" {
			continue
		}
		saw_face_surface = true
		stats.faces_total += 1
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		if pa.top.count < 4 {
			stats.faces_skipped += 1
			continue
		}
		vals := step_brep.step_values(&pa, pa.top)
		if vals[1].kind != .List || vals[1].list.count == 0 {
			stats.faces_skipped += 1
			continue
		}
		same_sense := true
		if vals[3].kind == .Enum && (vals[3].str_val == "F" || vals[3].str_val == ".F.") {
			same_sense = false
		}
		bounds := step_brep.step_values(&pa, vals[1].list)
		emitted_any := false
		for bval in bounds {
			if bval.kind != .Ref {
				continue
			}
			bent, bok := p21.file_find_entity(f, bval.ref_id)
			if !bok || (bent.type_name != "FACE_OUTER_BOUND" && bent.type_name != "FACE_BOUND") {
				continue
			}
			bpa := p21.parse_args(bent.args_raw, context.temp_allocator)
			if bpa.top.count < 3 {
				continue
			}
			bvals := step_brep.step_values(&bpa, bpa.top)
			if bvals[1].kind != .Ref {
				continue
			}
			b_sense := true
			if bvals[2].kind == .Enum && (bvals[2].str_val == "F" || bvals[2].str_val == ".F.") {
				b_sense = false
			}
			lent, lok := p21.file_find_entity(f, bvals[1].ref_id)
			if !lok || lent.type_name != "POLY_LOOP" {
				continue
			}
			lpa := p21.parse_args(lent.args_raw, context.temp_allocator)
			if lpa.top.count < 2 {
				continue
			}
			lvals := step_brep.step_values(&lpa, lpa.top)
			if lvals[1].kind != .List || lvals[1].list.count < 3 {
				continue
			}
			refs := step_brep.step_values(&lpa, lvals[1].list)
			clear(&poly_pts)
			valid := true
			for rv in refs {
				if rv.kind != .Ref {
					valid = false
					break
				}
				pt, pok := sf_resolve_point(f, rv.ref_id, scale_mm)
				if !pok {
					valid = false
					break
				}
				append(&poly_pts, pt)
			}
			if !valid || len(poly_pts) < 3 {
				continue
			}
			flip := same_sense != b_sense
			p0 := poly_pts[0]
			for k in 1 ..< len(poly_pts) - 1 {
				if flip {
					append(&tris, [3][3]f32{p0, poly_pts[k + 1], poly_pts[k]})
				} else {
					append(&tris, [3][3]f32{p0, poly_pts[k], poly_pts[k + 1]})
				}
			}
			emitted_any = true
		}
		if emitted_any {
			stats.faces_plane += 1
		} else {
			stats.faces_skipped += 1
		}
	}

	if !saw_face_surface {
		// Standalone POLY_LOOP records without FACE_SURFACE wrappers.
		for &ent in f.entities {
			if ent.type_name != "POLY_LOOP" {
				continue
			}
			stats.faces_total += 1
			lpa := p21.parse_args(ent.args_raw, context.temp_allocator)
			if lpa.top.count < 2 {
				stats.faces_skipped += 1
				continue
			}
			lvals := step_brep.step_values(&lpa, lpa.top)
			if lvals[1].kind != .List || lvals[1].list.count < 3 {
				stats.faces_skipped += 1
				continue
			}
			refs := step_brep.step_values(&lpa, lvals[1].list)
			clear(&poly_pts)
			valid := true
			for rv in refs {
				if rv.kind != .Ref {
					valid = false
					break
				}
				pt, pok := sf_resolve_point(f, rv.ref_id, scale_mm)
				if !pok {
					valid = false
					break
				}
				append(&poly_pts, pt)
			}
			if !valid || len(poly_pts) < 3 {
				stats.faces_skipped += 1
				continue
			}
			p0 := poly_pts[0]
			for k in 1 ..< len(poly_pts) - 1 {
				append(&tris, [3][3]f32{p0, poly_pts[k], poly_pts[k + 1]})
			}
			stats.faces_plane += 1
		}
	}

	if len(tris) == 0 {
		return {}, stats, false
	}
	m = mesh.mesh_from_triangles(tris[:], allocator, true)
	return m, stats, true
}
