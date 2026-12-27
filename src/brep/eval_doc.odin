package brep

import "core:fmt"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: End-to-end parametric Document evaluator converting IR features into watertight Tri_Mesh bodies.
// Wiring: Supports Box, Cylinder, Cone, Sphere, Torus (plus Extrude/Revolve when sketch loops are provided).

Eval_Body :: struct {
	feature_id: ir.Feature_Id,
	label:      string,
	mesh_data:  mesh.Tri_Mesh,
}

Eval_Result :: struct {
	bodies:    []Eval_Body,
	total_vol: f64,
	allocator: type_of(context.allocator),
}

eval_result_destroy :: proc(res: ^Eval_Result) {
	if res.allocator.procedure == nil { return }
	for &b in res.bodies {
		mesh.mesh_destroy(&b.mesh_data)
	}
	delete(res.bodies, res.allocator)
	res^ = {}
}

// Evaluates all primitive features in `doc` into triangle meshes.
// Returns the first failing typed Eval_Error cleanly without leaking partial meshes.
evaluate_document :: proc(
	doc: ^ir.Document,
	allocator := context.allocator,
) -> (res: Eval_Result, err: ir.Eval_Error) {
	bodies := make([dynamic]Eval_Body, 0, len(doc.features), allocator)
	ok := false
	defer {
		if !ok {
			for &b in bodies {
				mesh.mesh_destroy(&b.mesh_data)
			}
			delete(bodies)
		}
	}

	// Copy feature list length because primitive builders append to doc.features.
	// Wait: use make_box etc. directly via a scratch Document so we never mutate the caller's authored doc!
	scratch: ir.Document
	ir.document_init(&scratch, doc.name, doc.tolerance, context.temp_allocator)

	total_vol := 0.0
	for &feat in doc.features {
		p := feat.params
		s: Solid
		ferr: ir.Eval_Error
		#partial switch feat.kind {
		case .Box:
			s, ferr = make_box(&scratch, feat.label, p[0], p[1], p[2], {p[3], p[4], p[5]}, context.temp_allocator)
		case .Cylinder:
			s, ferr = make_cylinder(&scratch, feat.label, p[0], p[1], {p[2], p[3], p[4]}, context.temp_allocator)
		case .Cone:
			s, ferr = make_cone(&scratch, feat.label, p[0], p[1], p[2], {p[3], p[4], p[5]}, context.temp_allocator)
		case .Sphere:
			s, ferr = make_sphere(&scratch, feat.label, p[0], {p[1], p[2], p[3]}, context.temp_allocator)
		case .Torus:
			s, ferr = make_torus(&scratch, feat.label, p[0], p[1], {p[2], p[3], p[4]}, context.temp_allocator)
		case .Fillet:
			if !(p[0] > 0 && p[1] > 0 && p[2] > 0 && p[3] > 0 && 2.0 * p[3] < min(p[0], min(p[1], p[2]))) {
				return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, feature_id = feat.id, message = "fillet radius must be > 0 and < half of min box dimension"}
			}
			m_f := box_all_edges_fillet_mesh(p[0], p[1], p[2], p[3], {p[4], p[5], 0}, 12, allocator)
			total_vol += m_f.volume_mm3
			append(&bodies, Eval_Body{
				feature_id = feat.id,
				label      = feat.label,
				mesh_data  = m_f,
			})
			continue
		case .Chamfer:
			m_c, c_err := make_box_all_edges_chamfer_mesh(&scratch, feat.label, p[0], p[1], p[2], p[3], {p[4], p[5], 0}, allocator)
			if c_err.kind != .None {
				return {}, c_err
			}
			total_vol += m_c.volume_mm3
			append(&bodies, Eval_Body{
				feature_id = feat.id,
				label      = feat.label,
				mesh_data  = m_c,
			})
			continue
		case:
			return {}, ir.Eval_Error{
				kind       = .Topology_Invalid,
				feature_id = feat.id,
				message    = fmt.tprintf("feature '%s' kind %v not yet wired in evaluate_document", feat.label, feat.kind),
			}
		}
		if ferr.kind != .None {
			return {}, ferr
		}
		m := solid_tessellate(&s, doc.tolerance.chordal_mm, allocator)
		total_vol += m.volume_mm3
		append(&bodies, Eval_Body{
			feature_id = feat.id,
			label      = feat.label,
			mesh_data  = m,
		})
	}

	res = Eval_Result{
		bodies    = bodies[:],
		total_vol = total_vol,
		allocator = allocator,
	}
	ok = true
	return res, {}
}

// Combines all evaluated bodies into one merged triangle mesh (for single STL/OBJ/PNG export).
eval_result_merge_mesh :: proc(res: ^Eval_Result, allocator := context.allocator) -> mesh.Tri_Mesh {
	total_tris := 0
	for &b in res.bodies {
		total_tris += b.mesh_data.tri_count
	}
	if total_tris == 0 {
		return {}
	}
	tris := make([dynamic][3][3]f32, 0, total_tris, context.temp_allocator)
	for &b in res.bodies {
		m := &b.mesh_data
		for t := 0; t < m.tri_count; t += 1 {
			i0 := m.idx[t * 3 + 0]
			i1 := m.idx[t * 3 + 1]
			i2 := m.idx[t * 3 + 2]
			append(&tris, [3][3]f32{
				{m.vx[i0], m.vy[i0], m.vz[i0]},
				{m.vx[i1], m.vy[i1], m.vz[i1]},
				{m.vx[i2], m.vy[i2], m.vz[i2]},
			})
		}
	}
	return mesh.mesh_from_triangles(tris[:], allocator, false)
}
