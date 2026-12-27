package brep

import "core:fmt"
import "core:math"
import "core:mem"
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

// Sane upper bounds for repetition counts / per-turn segments so a hostile parameter cannot
// request a multi-gigabyte mesh before it is ever cast to `int`.
EVAL_MAX_REPEAT :: 4096
EVAL_MAX_SEGS_PER_TURN :: 4096
EVAL_MIN_SEGS_PER_TURN :: 12
EVAL_DEFAULT_SEGS_PER_TURN :: 32

// Rejects non-finite or broken topology with an actionable typed error instead of exporting a
// corrupt body. Open-but-legitimate results (there are none wired today, but patterns propagate the
// flag of their source) keep `require_watertight` false; inverted closed solids are always rejected.
eval_validate_body :: proc(
	m: ^mesh.Tri_Mesh,
	feature_id: ir.Feature_Id,
	label: string,
	require_watertight: bool,
) -> ir.Eval_Error {
	if m.tri_count <= 0 {
		return ir.Eval_Error{
			kind       = .Topology_Invalid,
			feature_id = feature_id,
			message    = fmt.tprintf("feature '%s' produced no triangles", label),
		}
	}
	if math.is_nan(m.volume_mm3) || math.is_inf(m.volume_mm3, 0) ||
	   math.is_nan(m.surface_area_mm2) || math.is_inf(m.surface_area_mm2, 0) {
		return ir.Eval_Error{
			kind       = .Param_Out_Of_Range,
			feature_id = feature_id,
			measured   = m.volume_mm3,
			message    = fmt.tprintf("feature '%s' produced a non-finite volume/area; check for zero or degenerate dimensions", label),
		}
	}
	if require_watertight && !m.watertight {
		return ir.Eval_Error{
			kind       = .Topology_Invalid,
			feature_id = feature_id,
			message    = fmt.tprintf("feature '%s' produced a non-watertight solid; check the driven dimensions and wall thicknesses", label),
		}
	}
	if m.watertight && !(m.volume_mm3 > 0) {
		return ir.Eval_Error{
			kind       = .Topology_Invalid,
			feature_id = feature_id,
			measured   = m.volume_mm3,
			message    = fmt.tprintf("feature '%s' produced an inverted (negative volume) solid; check for mirrored or inside-out input", label),
		}
	}
	return {}
}

// Validates a repetition/segment count while it is still an f64, so `int(...)` never sees NaN, an
// infinity, or a value outside the sane range. `default_when_absent` preserves the documented
// "0 means default" authoring convention of the feature kinds that use it.
eval_count_param :: proc(
	v: f64,
	lo, hi: int,
	default_when_absent: int,
	feature_id: ir.Feature_Id,
	label: string,
	param_name: string,
) -> (n: int, err: ir.Eval_Error) {
	if math.is_nan(v) || math.is_inf(v, 0) {
		return default_when_absent, ir.Eval_Error{
			kind       = .Param_Out_Of_Range,
			feature_id = feature_id,
			message    = fmt.tprintf("feature '%s' %s must be a finite integer", label, param_name),
		}
	}
	if v <= 0 {
		return default_when_absent, {}
	}
	if v < f64(lo) || v > f64(hi) {
		return lo, ir.Eval_Error{
			kind       = .Param_Out_Of_Range,
			feature_id = feature_id,
			measured   = v,
			limit      = f64(hi),
			message    = fmt.tprintf("feature '%s' %s must be between %d and %d", label, param_name, lo, hi),
		}
	}
	return int(v), {}
}

// Appends a body and keeps the O(1) `Feature_Id -> bodies index` map in sync.
eval_append_body :: proc(bodies: ^[dynamic]Eval_Body, index: ^map[ir.Feature_Id]int, body: Eval_Body) {
	index[body.feature_id] = len(bodies^)
	append(bodies, body)
}

// Kahn topological sort over feature dependencies: forward-referenced (but valid) deps evaluate
// before their consumers, and a dependency cycle is reported as an explicit typed error instead of
// silently mis-evaluating the DAG in file order.
eval_topo_order :: proc(doc: ^ir.Document, allocator: type_of(context.allocator)) -> (order: []int, err: ir.Eval_Error) {
	n := len(doc.features)
	order = make([]int, n, allocator)
	if n == 0 {
		return order, {}
	}

	feat_index := make(map[ir.Feature_Id]int, n, allocator)
	for &f, i in doc.features {
		feat_index[f.id] = i
	}

	// CSR reverse adjacency (dependency -> consumers), plus indegree = resolved dep count.
	indeg := make([]int, n, allocator)
	total := 0
	for &f, i in doc.features {
		off := int(f.deps.offset)
		end := off + int(f.deps.count)
		if off < 0 || end > len(doc.feature_deps) { continue }
		for di in off ..< end {
			if _, known := feat_index[doc.feature_deps[di]]; known {
				indeg[i] += 1
				total += 1
			}
		}
	}
	offsets := make([]int, n + 1, allocator)
	{
		for &f in doc.features {
			off := int(f.deps.offset)
			end := off + int(f.deps.count)
			if off < 0 || end > len(doc.feature_deps) { continue }
			for di in off ..< end {
				if src, known := feat_index[doc.feature_deps[di]]; known {
					offsets[src + 1] += 1
				}
			}
		}
		for i in 0 ..< n {
			offsets[i + 1] += offsets[i]
		}
	}
	consumers := make([]int, total, allocator)
	{
		cursor := make([]int, n, allocator)
		for &f, i in doc.features {
			off := int(f.deps.offset)
			end := off + int(f.deps.count)
			if off < 0 || end > len(doc.feature_deps) { continue }
			for di in off ..< end {
				if src, known := feat_index[doc.feature_deps[di]]; known {
					pos := offsets[src] + cursor[src]
					cursor[src] += 1
					consumers[pos] = i
				}
			}
		}
	}

	queue := make([dynamic]int, 0, n, allocator)
	for i in 0 ..< n {
		if indeg[i] == 0 {
			append(&queue, i)
		}
	}
	placed := 0
	head := 0
	for head < len(queue) {
		fi := queue[head]
		head += 1
		order[placed] = fi
		placed += 1
		for k in offsets[fi] ..< offsets[fi + 1] {
			c := consumers[k]
			indeg[c] -= 1
			if indeg[c] == 0 {
				append(&queue, c)
			}
		}
	}
	if placed != n {
		for fi in 0 ..< n {
			if indeg[fi] > 0 {
				return order, ir.Eval_Error{
					kind       = .Topology_Invalid,
					feature_id = doc.features[fi].id,
					message    = fmt.tprintf("feature '%s' participates in a dependency cycle; break the cycle between its upstream features", doc.features[fi].label),
				}
			}
		}
		return order, ir.Eval_Error{
			kind    = .Topology_Invalid,
			message = "feature dependency graph could not be ordered (cycle detected)",
		}
	}
	return order, {}
}

// Evaluates features in `doc` in dependency order into triangle meshes.
// Consumed boolean/pattern/mirror operands are removed from active top-level `bodies` so final
// `total_vol` and `eval_result_merge_mesh` reflect only surviving live bodies!
evaluate_document :: proc(
	doc: ^ir.Document,
	allocator := context.allocator,
) -> (res: Eval_Result, err: ir.Eval_Error) {
	if doc == nil {
		return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, message = "evaluate_document requires an initialized ir.Document"}
	}
	// Duplicate feature ids, out-of-bounds spans, bad tolerances and dangling dependencies must fail
	// with a typed error before the DAG walk can corrupt geometry or double-free bodies.
	if verr := ir.document_validate_spans(doc); verr.kind != .None {
		return {}, verr
	}

	// Every transient (scratch document, index maps, ordering buffers) dies with this arena instead
	// of accumulating monotonic temp-allocator growth for the lifetime of the process.
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena)
	defer mem.dynamic_arena_destroy(&arena)
	scratch_alloc := mem.dynamic_arena_allocator(&arena)

	order, order_err := eval_topo_order(doc, scratch_alloc)
	if order_err.kind != .None {
		return {}, order_err
	}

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
	ir.document_init(&scratch, doc.name, doc.tolerance, scratch_alloc)

	// O(1) `Feature_Id -> bodies` lookup instead of the previous O(N^2) scans.
	body_index := make(map[ir.Feature_Id]int, len(doc.features), scratch_alloc)
	consumed := make(map[ir.Feature_Id]bool, len(doc.features), scratch_alloc)

	// One Boolean tolerance for the whole document, clamped to the document's linear tolerance.
	bool_eps := doc.tolerance.linear_mm
	if !(bool_eps > 0) || math.is_inf(bool_eps, 0) || math.is_nan(bool_eps) {
		bool_eps = 1e-7
	}
	bool_eps = clamp(bool_eps, 1e-9, 1e-3)

	for fi in order {
		feat := &doc.features[fi]
		p := feat.params
		dep_count := int(feat.deps.count)
		dep_off := int(feat.deps.offset)

		// No branch may run on NaN/inf parameters: casts and min/max comparisons would be undefined.
		finite_params := true
		for pv in p {
			if math.is_nan(pv) || math.is_inf(pv, 0) {
				finite_params = false
				break
			}
		}
		if !finite_params {
			return {}, ir.Eval_Error{
				kind       = .Param_Out_Of_Range,
				feature_id = feat.id,
				message    = fmt.tprintf("feature '%s' has a non-finite parameter; give every dimension a finite value", feat.label),
			}
		}

		#partial switch feat.kind {
		case .Box, .Cylinder, .Cone, .Sphere, .Torus:
			s: Solid
			ferr: ir.Eval_Error
			#partial switch feat.kind {
			case .Box:
				s, ferr = make_box(&scratch, feat.label, p[0], p[1], p[2], {p[3], p[4], p[5]}, scratch_alloc)
			case .Cylinder:
				s, ferr = make_cylinder(&scratch, feat.label, p[0], p[1], {p[2], p[3], p[4]}, scratch_alloc)
			case .Cone:
				s, ferr = make_cone(&scratch, feat.label, p[0], p[1], p[2], {p[3], p[4], p[5]}, scratch_alloc)
			case .Sphere:
				s, ferr = make_sphere(&scratch, feat.label, p[0], {p[1], p[2], p[3]}, scratch_alloc)
			case .Torus:
				s, ferr = make_torus(&scratch, feat.label, p[0], p[1], {p[2], p[3], p[4]}, scratch_alloc)
			}
			if ferr.kind != .None { return {}, ferr }
			m := solid_tessellate(&s, doc.tolerance.chordal_mm, allocator)
			if verr := eval_validate_body(&m, feat.id, feat.label, true); verr.kind != .None {
				mesh.mesh_destroy(&m)
				return {}, verr
			}
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m})

		case .Fillet:
			if !(p[0] > 0 && p[1] > 0 && p[2] > 0 && p[3] > 0 && 2.0 * p[3] < min(p[0], min(p[1], p[2]))) {
				return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, feature_id = feat.id, message = "fillet radius must be finite, > 0, and < half of min box dimension"}
			}
			m_f := box_all_edges_fillet_mesh(p[0], p[1], p[2], p[3], {p[4], p[5], 0}, 12, allocator)
			if verr := eval_validate_body(&m_f, feat.id, feat.label, true); verr.kind != .None {
				mesh.mesh_destroy(&m_f)
				return {}, verr
			}
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_f})

		case .Chamfer:
			m_c, c_err := make_box_all_edges_chamfer_mesh(&scratch, feat.label, p[0], p[1], p[2], p[3], {p[4], p[5], 0}, allocator)
			if c_err.kind != .None { return {}, c_err }
			if verr := eval_validate_body(&m_c, feat.id, feat.label, true); verr.kind != .None {
				mesh.mesh_destroy(&m_c)
				return {}, verr
			}
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_c})

		case .Shell:
			// params: sx, sy, sz, wall_mm, open_top(0/1), 0
			m_s, _, s_err := make_box_shell_mesh(&scratch, feat.label, p[0], p[1], p[2], p[3], p[4] >= 0.5, {0, 0, 0}, allocator)
			if s_err.kind != .None { return {}, s_err }
			if verr := eval_validate_body(&m_s, feat.id, feat.label, true); verr.kind != .None {
				mesh.mesh_destroy(&m_s)
				return {}, verr
			}
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_s})

		case .Boolean_Union, .Boolean_Subtract, .Boolean_Intersect:
			if dep_count < 2 || dep_off + 2 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("boolean feature '%s' requires 2 deps", feat.label)}
			}
			id_a := doc.feature_deps[dep_off]
			id_b := doc.feature_deps[dep_off + 1]
			if id_a == id_b {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("boolean feature '%s' uses the same body twice; give it two distinct operands", feat.label)}
			}
			if consumed[id_a] || consumed[id_b] {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("boolean feature '%s' reuses an operand body that an earlier op already consumed", feat.label)}
			}
			ia, oka := body_index[id_a]
			ib, okb := body_index[id_b]
			if !oka || !okb {
				return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = fmt.tprintf("boolean feature '%s' references missing dep body", feat.label)}
			}
			op := CSG_Op.Union
			if feat.kind == .Boolean_Subtract { op = .Subtract }
			if feat.kind == .Boolean_Intersect { op = .Intersect }
			// Prefer the BVH coplanar-aware splitter (scales cleanly across multi-hole rounded
			// plates without BSP cap fan bloat); fall back to BSP only if BVH fails or opens.
			m_r: mesh.Tri_Mesh
			b_err: ir.Eval_Error
			bvh_verr: ir.Eval_Error
			used_bvh := false
			if bvh_m, bvh_ok := bvh_csg_boolean(&bodies[ia].mesh_data, &bodies[ib].mesh_data, op, bool_eps, allocator); bvh_ok && bvh_m.tri_count > 0 {
				bvh_verr = eval_validate_body(&bvh_m, feat.id, feat.label, true)
				if bvh_verr.kind == .None {
					m_r = bvh_m
					used_bvh = true
				} else {
					mesh.mesh_destroy(&bvh_m)
				}
			} else if bvh_ok {
				mesh.mesh_destroy(&bvh_m)
			}
			if !used_bvh {
				m_r, b_err = csg_boolean_mesh(&bodies[ia].mesh_data, &bodies[ib].mesh_data, op, bool_eps, allocator)
				if b_err.kind != .None {
					if bvh_verr.kind != .None {
						b_err.message = fmt.tprintf("BVH failed (%s); BSP fallback failed (%s)", bvh_verr.message, b_err.message)
					}
					return {}, b_err
				}
			}
			if m_r.tri_count <= 0 {
				mesh.mesh_destroy(&m_r)
				return {}, ir.Eval_Error{
					kind       = .Boolean_Non_Manifold,
					feature_id = feat.id,
					message    = fmt.tprintf("boolean feature '%s' produced an empty result; move or resize the operands so they overlap", feat.label),
				}
			}
			if verr := eval_validate_body(&m_r, feat.id, feat.label, true); verr.kind != .None {
				mesh.mesh_destroy(&m_r)
				return {}, verr
			}
			// The operands are now dead: mark them so no later op can resurrect a consumed body.
			consumed[id_a] = true
			consumed[id_b] = true
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_r})

		case .Linear_Pattern:
			// deps[0] = source body; params: dx, dy, dz, count
			if dep_count < 1 || dep_off + 1 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = "linear_pattern requires 1 dep"}
			}
			count, cnt_err := eval_count_param(p[3], 1, EVAL_MAX_REPEAT, 1, feat.id, feat.label, "linear pattern count")
			if cnt_err.kind != .None { return {}, cnt_err }
			src_id := doc.feature_deps[dep_off]
			if consumed[src_id] {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("linear_pattern '%s' reuses a body an earlier op already consumed", feat.label)}
			}
			si, oks := body_index[src_id]
			if !oks { return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = "linear_pattern missing dep body"} }
			src_watertight := bodies[si].mesh_data.watertight
			m_p, _, p_err := linear_pattern_mesh(&scratch, feat.label, &bodies[si].mesh_data, {p[0], p[1], p[2]}, count, allocator)
			if p_err.kind != .None { return {}, p_err }
			if verr := eval_validate_body(&m_p, feat.id, feat.label, src_watertight); verr.kind != .None {
				mesh.mesh_destroy(&m_p)
				return {}, verr
			}
			consumed[src_id] = true
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_p})

		case .Circular_Pattern:
			// deps[0] = source body; params: ox, oy, oz, count, total_angle_deg (about +Z)
			if dep_count < 1 || dep_off + 1 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = "circular_pattern requires 1 dep"}
			}
			count, cnt_err := eval_count_param(p[3], 1, EVAL_MAX_REPEAT, 1, feat.id, feat.label, "circular pattern count")
			if cnt_err.kind != .None { return {}, cnt_err }
			src_id := doc.feature_deps[dep_off]
			if consumed[src_id] {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("circular_pattern '%s' reuses a body an earlier op already consumed", feat.label)}
			}
			si, oks := body_index[src_id]
			if !oks { return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = "circular_pattern missing dep body"} }
			if p[4] < 0 {
				return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, feature_id = feat.id, measured = p[4], message = fmt.tprintf("circular_pattern '%s' total_angle_deg must be >= 0 (0 defaults to 360)", feat.label)}
			}
			src_watertight := bodies[si].mesh_data.watertight
			ang := p[4] if p[4] > 0 else 360.0
			m_p, _, p_err := circular_pattern_mesh(&scratch, feat.label, &bodies[si].mesh_data, {p[0], p[1], p[2]}, {0, 0, 1}, count, ang, allocator)
			if p_err.kind != .None { return {}, p_err }
			if verr := eval_validate_body(&m_p, feat.id, feat.label, src_watertight); verr.kind != .None {
				mesh.mesh_destroy(&m_p)
				return {}, verr
			}
			consumed[src_id] = true
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_p})

		case .Mirror:
			// deps[0] = source body; params: ox, oy, oz, nx, ny, nz
			if dep_count < 1 || dep_off + 1 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = "mirror requires 1 dep"}
			}
			src_id := doc.feature_deps[dep_off]
			if consumed[src_id] {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("mirror '%s' reuses a body an earlier op already consumed", feat.label)}
			}
			si, oks := body_index[src_id]
			if !oks { return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = "mirror missing dep body"} }
			src_watertight := bodies[si].mesh_data.watertight
			m_m, _, m_err := mirror_mesh(&scratch, feat.label, &bodies[si].mesh_data, {p[0], p[1], p[2]}, {p[3], p[4], p[5]}, true, allocator)
			if m_err.kind != .None { return {}, m_err }
			if verr := eval_validate_body(&m_m, feat.id, feat.label, src_watertight); verr.kind != .None {
				mesh.mesh_destroy(&m_m)
				return {}, verr
			}
			consumed[src_id] = true
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_m})

		case .Extrude:
			// Rounded rectangular plate: p = {w, d, h, corner_r, lo_x, lo_y} (z = 0..h; chain with Transform for Z offset).
			// Keeps p[3] <= 0 rejected with .Topology_Invalid when no sketch is attached so unwired-extrude guards hold.
			if feat.sketch != 0 || !(p[3] > 0) {
				return {}, ir.Eval_Error{
					kind       = .Topology_Invalid,
					feature_id = feat.id,
					message    = fmt.tprintf("extrude feature '%s' requires sketch=0 and corner_r > 0 (p=w,d,h,corner_r,lo_x,lo_y)", feat.label),
				}
			}
			if !(p[0] > 0 && p[1] > 0 && p[2] > 0) || 2.0 * p[3] >= min(p[0], p[1]) {
				return {}, ir.Eval_Error{
					kind       = .Param_Out_Of_Range,
					feature_id = feat.id,
					message    = fmt.tprintf("extrude rounded plate '%s' requires w,d,h > 0 and 2*corner_r < min(w,d)", feat.label),
				}
			}
			// Derive quarter-arc segments from document chordal tolerance so large radii
			// stay within `doc.tolerance.chordal_mm`, never dropping below 12 segments.
			arc_segs := 12
			if doc.tolerance.chordal_mm > 0 && p[3] > doc.tolerance.chordal_mm {
				c := clamp(1.0 - doc.tolerance.chordal_mm/p[3], -1.0, 1.0)
				dtheta := 2.0 * math.acos(c)
				if dtheta > 0 {
					arc_segs = clamp(int(math.ceil((math.PI*0.5)/dtheta)), 12, RVX_PROFILE_MAX_SEGS)
				}
			}
			loop := reverse_build_rounded_plate_profile(p[0], p[1], p[3], arc_segs, scratch_alloc)
			if len(loop) < 3 {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("failed to build rounded plate profile for '%s'", feat.label)}
			}
			// Shift profile from [0..w]x[0..d] to [lo_x..lo_x+w]x[lo_y..lo_y+d].
			for &pt in loop {
				pt[0] += p[4]
				pt[1] += p[5]
			}
			loops := [1][][2]f64{loop}
			m_e, _, e_err := extrude_profile_mesh(&scratch, feat.label, loops[:], p[2], 0, doc.tolerance, allocator)
			if e_err.kind != .None { return {}, e_err }
			if verr := eval_validate_body(&m_e, feat.id, feat.label, true); verr.kind != .None {
				mesh.mesh_destroy(&m_e)
				return {}, verr
			}
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_e})

		case .Transform:
			// Translation: p = {dx, dy, dz, 0, 0, 0}, deps[0] = src
			if dep_count < 1 || dep_off + 1 > len(doc.feature_deps) {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = "transform requires 1 dep"}
			}
			src_id := doc.feature_deps[dep_off]
			if consumed[src_id] {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("transform '%s' reuses a body an earlier op already consumed", feat.label)}
			}
			src_idx, src_ok := body_index[src_id]
			if !src_ok {
				return {}, ir.Eval_Error{kind = .Selector_Empty, feature_id = feat.id, message = "transform missing dep body"}
			}
			src_m := &bodies[src_idx].mesh_data
			dx, dy, dz := f32(p[0]), f32(p[1]), f32(p[2])
			vcount := len(src_m.vx)
			if vcount <= 0 || src_m.vy == nil || src_m.vz == nil || src_m.idx == nil {
				return {}, ir.Eval_Error{kind = .Topology_Invalid, feature_id = feat.id, message = fmt.tprintf("transform '%s' source mesh is empty", feat.label)}
			}
			// Translate indexed SoA buffers directly instead of expanding to a 3x triangle soup.
			m_t := mesh.Tri_Mesh{
				vx        = make([]f32, vcount, allocator),
				vy        = make([]f32, vcount, allocator),
				vz        = make([]f32, vcount, allocator),
				idx       = make([]u32, len(src_m.idx), allocator),
				allocator = allocator,
			}
			for i in 0 ..< vcount {
				m_t.vx[i] = src_m.vx[i] + dx
				m_t.vy[i] = src_m.vy[i] + dy
				m_t.vz[i] = src_m.vz[i] + dz
			}
			copy(m_t.idx, src_m.idx)
			mesh.mesh_compute_derived(&m_t)
			src_watertight := src_m.watertight
			m_t.watertight = src_watertight
			if verr := eval_validate_body(&m_t, feat.id, feat.label, src_watertight); verr.kind != .None {
				mesh.mesh_destroy(&m_t)
				return {}, verr
			}
			consumed[src_id] = true
			eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_t})

		case .Sweep:
			switch feat.ref_path {
			case "thread":
				// params: major_d_mm, pitch_mm, length_mm, segs_per_turn (0/absent => 32)
				if p[3] < 0 {
					return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, feature_id = feat.id, measured = p[3], message = fmt.tprintf("thread '%s' segs_per_turn must be >= 0 (0 defaults to %d)", feat.label, EVAL_DEFAULT_SEGS_PER_TURN)}
				}
				segs := EVAL_DEFAULT_SEGS_PER_TURN
				if p[3] > 0 {
					validated, segs_err := eval_count_param(p[3], EVAL_MIN_SEGS_PER_TURN, EVAL_MAX_SEGS_PER_TURN, EVAL_DEFAULT_SEGS_PER_TURN, feat.id, feat.label, "thread segments per turn")
					if segs_err.kind != .None { return {}, segs_err }
					segs = validated
				}
				m_t, _, t_err := make_threaded_shaft_mesh(&scratch, feat.label, p[0], p[1], p[2], segs, allocator)
				if t_err.kind != .None { return {}, t_err }
				if verr := eval_validate_body(&m_t, feat.id, feat.label, true); verr.kind != .None {
					mesh.mesh_destroy(&m_t)
					return {}, verr
				}
				eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_t})
			case "gear":
				// params: teeth, module_mm, width_mm, bore_r_mm, pressure_angle_deg (default 20)
				teeth, teeth_err := eval_count_param(p[0], 3, EVAL_MAX_REPEAT, 0, feat.id, feat.label, "gear tooth count")
				if teeth_err.kind != .None { return {}, teeth_err }
				if p[4] < 0 {
					return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, feature_id = feat.id, measured = p[4], message = fmt.tprintf("gear '%s' pressure_angle_deg must be >= 0 (0 defaults to 20)", feat.label)}
				}
				pa := p[4] if p[4] > 0 else 20.0
				m_g, _, g_err := make_involute_spur_gear_mesh(&scratch, feat.label, teeth, p[1], p[2], pa, p[3], allocator = allocator)
				if g_err.kind != .None { return {}, g_err }
				if verr := eval_validate_body(&m_g, feat.id, feat.label, true); verr.kind != .None {
					mesh.mesh_destroy(&m_g)
					return {}, verr
				}
				eval_append_body(&bodies, &body_index, Eval_Body{feature_id = feat.id, label = feat.label, mesh_data = m_g})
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
	// Compaction happens in place: no second array, and the original cap keeps `eval_result_destroy` correct.
	total_vol := 0.0
	live_count := 0
	for &b in bodies {
		if consumed[b.feature_id] {
			mesh.mesh_destroy(&b.mesh_data)
			continue
		}
		total_vol += b.mesh_data.volume_mm3
		bodies[live_count] = b
		live_count += 1
	}

	res = Eval_Result{
		bodies    = bodies[:live_count],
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
	// Fill the destination SoA directly: no intermediate [3][3]f32 triangle copy.
	vcount := total_tris * 3
	m := mesh.Tri_Mesh{
		vx        = make([]f32, vcount, allocator),
		vy        = make([]f32, vcount, allocator),
		vz        = make([]f32, vcount, allocator),
		idx       = make([]u32, vcount, allocator),
		allocator = allocator,
	}
	all_watertight := len(res.bodies) > 0
	w := 0
	for &b in res.bodies {
		if !b.mesh_data.watertight {
			all_watertight = false
		}
		src := &b.mesh_data
		for t := 0; t < src.tri_count; t += 1 {
			i0 := src.idx[t * 3 + 0]
			i1 := src.idx[t * 3 + 1]
			i2 := src.idx[t * 3 + 2]
			m.vx[w + 0] = src.vx[i0]; m.vy[w + 0] = src.vy[i0]; m.vz[w + 0] = src.vz[i0]
			m.vx[w + 1] = src.vx[i1]; m.vy[w + 1] = src.vy[i1]; m.vz[w + 1] = src.vz[i1]
			m.vx[w + 2] = src.vx[i2]; m.vy[w + 2] = src.vy[i2]; m.vz[w + 2] = src.vz[i2]
			m.idx[w + 0] = u32(w + 0)
			m.idx[w + 1] = u32(w + 1)
			m.idx[w + 2] = u32(w + 2)
			w += 3
		}
	}
	mesh.mesh_compute_derived(&m)
	m.watertight = all_watertight
	return m
}
