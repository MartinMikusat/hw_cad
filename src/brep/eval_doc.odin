package brep

import "core:fmt"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: End-to-end parametric Document DAG evaluator converting IR features into watertight Tri_Mesh bodies.
// Wiring: Supports Box, Cylinder, Cone, Sphere, Torus, Fillet, Chamfer, Shell, CSG Booleans (Union/Subtract/Intersect),
//         Linear_Pattern, Circular_Pattern, and Mirror referencing earlier features via `deps`.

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

eval_find_body :: proc(bodies: []Eval_Body, id: ir.Feature_Id) -> (int, bool) {
	for &b, i in bodies {
		if b.feature_id == id {
			return i, true
		}
	}
	return -1, false
}

// Evaluates features in `doc` sequentially into triangle meshes.
// Consumed boolean/pattern/mirror operands are removed from active top-level `bodies` so final
// `total_vol` and `eval_result_merge_mesh` reflect only surviving live bodies!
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

	scratch: ir.Document
	ir.document_init(&scratch, doc.name, doc.tolerance, context.temp_allocator)

	consumed := make(map[ir.Feature_Id]bool, len(doc.features), context.temp_allocator)

	for &feat in doc.features {
		p := feat.params
		dep_count := int(feat.deps.count)
		dep_off := int(feat.deps.offset)

		#partial switch feat.kind {
		case .Box, .Cylinder, .Cone, .Sphere, .Torus:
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
			}
			if ferr.kind != .None { return {}, ferr }
			m := solid_tessellate(&s, doc.tolerance.chordal_mm, allocator)
			append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m})

		case .Fillet:
			finite_p := true
			for pv in p {
				if pv != pv || pv > 1e15 || pv < -1e15 {
					finite_p = false
					break
				}
			}
			if !finite_p || !(p[0] > 0 && p[1] > 0 && p[2] > 0 && p[3] > 0 && 2.0 * p[3] < min(p[0], min(p[1], p[2]))) {
				return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, feature_id = feat.id, message = "fillet radius must be finite, > 0, and < half of min box dimension"}
			}
			m_f := box_all_edges_fillet_mesh(p[0], p[1], p[2], p[3], {p[4], p[5], 0}, 12, allocator)
			if !m_f.watertight || !(m_f.volume_mm3 > 0) {
				mesh.mesh_destroy(&m_f)
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = "fillet mesh failed watertightness or volume check"}
			}
			append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_f})

		case .Chamfer:
			m_c, c_err := make_box_all_edges_chamfer_mesh(&scratch, feat.label, p[0], p[1], p[2], p[3], {p[4], p[5], 0}, allocator)
			if c_err.kind != .None { return {}, c_err }
			append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_c})

		case .Shell:
			// params: sx, sy, sz, wall_mm, open_top(0/1), 0
			m_s, _, s_err := make_box_shell_mesh(&scratch, feat.label, p[0], p[1], p[2], p[3], p[4] >= 0.5, {0, 0, 0}, allocator)
			if s_err.kind != .None { return {}, s_err }
			append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_s})

		case .Boolean_Union, .Boolean_Subtract, .Boolean_Intersect:
			if dep_count < 2 || dep_off + 2 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("boolean feature '%s' requires 2 deps", feat.label)}
			}
			id_a := doc.feature_deps[dep_off]
			id_b := doc.feature_deps[dep_off + 1]
			ia, oka := eval_find_body(bodies[:], id_a)
			ib, okb := eval_find_body(bodies[:], id_b)
			if !oka || !okb {
				return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = fmt.tprintf("boolean feature '%s' references missing dep body", feat.label)}
			}
			op := CSG_Op.Union
			if feat.kind == .Boolean_Subtract { op = .Subtract }
			if feat.kind == .Boolean_Intersect { op = .Intersect }
			m_r, b_err := csg_boolean_mesh(&bodies[ia].mesh_data, &bodies[ib].mesh_data, op, 1e-7, allocator)
			if b_err.kind != .None { return {}, b_err }
			consumed[id_a] = true
			consumed[id_b] = true
			append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_r})

		case .Linear_Pattern:
			// deps[0] = source body; params: dx, dy, dz, count
			if dep_count < 1 || dep_off + 1 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = "linear_pattern requires 1 dep"}
			}
			src_id := doc.feature_deps[dep_off]
			si, oks := eval_find_body(bodies[:], src_id)
			if !oks { return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = "linear_pattern missing dep body"} }
			m_p, _, p_err := linear_pattern_mesh(&scratch, feat.label, &bodies[si].mesh_data, {p[0], p[1], p[2]}, max(int(p[3]), 1), allocator)
			if p_err.kind != .None { return {}, p_err }
			consumed[src_id] = true
			append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_p})

		case .Circular_Pattern:
			// deps[0] = source body; params: ox, oy, oz, count, total_angle_deg (about +Z)
			if dep_count < 1 || dep_off + 1 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = "circular_pattern requires 1 dep"}
			}
			src_id := doc.feature_deps[dep_off]
			si, oks := eval_find_body(bodies[:], src_id)
			if !oks { return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = "circular_pattern missing dep body"} }
			ang := p[4] if p[4] > 0 else 360.0
			m_p, _, p_err := circular_pattern_mesh(&scratch, feat.label, &bodies[si].mesh_data, {p[0], p[1], p[2]}, {0, 0, 1}, max(int(p[3]), 1), ang, allocator)
			if p_err.kind != .None { return {}, p_err }
			consumed[src_id] = true
			append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_p})

		case .Mirror:
			// deps[0] = source body; params: ox, oy, oz, nx, ny, nz
			if dep_count < 1 || dep_off + 1 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = "mirror requires 1 dep"}
			}
			src_id := doc.feature_deps[dep_off]
			si, oks := eval_find_body(bodies[:], src_id)
			if !oks { return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = "mirror missing dep body"} }
			m_m, _, m_err := mirror_mesh(&scratch, feat.label, &bodies[si].mesh_data, {p[0], p[1], p[2]}, {p[3], p[4], p[5]}, true, allocator)
			if m_err.kind != .None { return {}, m_err }
			consumed[src_id] = true
			append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_m})

		case .Sweep:
			switch feat.ref_path {
			case "thread":
				// params: major_d_mm, pitch_mm, length_mm, segs_per_turn (default 32)
				segs := int(p[3]) if p[3] >= 12 else 32
				m_t, _, t_err := make_threaded_shaft_mesh(&scratch, feat.label, p[0], p[1], p[2], segs, allocator)
				if t_err.kind != .None { return {}, t_err }
				append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_t})
			case "gear":
				// params: teeth, module_mm, width_mm, bore_r_mm, pressure_angle_deg (default 20)
				pa := p[4] if p[4] > 0 else 20.0
				m_g, _, g_err := make_involute_spur_gear_mesh(&scratch, feat.label, int(p[0]), p[1], p[2], pa, p[3], allocator = allocator)
				if g_err.kind != .None { return {}, g_err }
				append(&bodies, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_g})
			case:
				return {}, ir.Eval_Error{
					kind       = .Topology_Invalid,
					feature_id = feat.id,
					message    = fmt.tprintf("sweep feature '%s' requires ref=\"thread\" or ref=\"gear\" in evaluate_document", feat.label),
				}
			}

		case:
			return {}, ir.Eval_Error{
				kind       = .Topology_Invalid,
				feature_id = feat.id,
				message    = fmt.tprintf("feature '%s' kind %v not yet wired in evaluate_document", feat.label, feat.kind),
			}
		}
	}

	// Retain only unconsumed leaf/final bodies so volume and merged output never double-count CSG operands.
	live := make([dynamic]Eval_Body, 0, len(bodies), allocator)
	total_vol := 0.0
	for &b in bodies {
		if consumed[b.feature_id] {
			mesh.mesh_destroy(&b.mesh_data)
			continue
		}
		total_vol += b.mesh_data.volume_mm3
		append(&live, b)
	}
	delete(bodies)

	res = Eval_Result{
		bodies    = live[:],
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
