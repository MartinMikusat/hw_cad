package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"
import poly "polygon:"

// Role: Sweep grid-snapped profiles into closed, oriented triangle meshes.
// Wiring: Publish features and semantic faces only after validating the mesh.

// Hard caps mirror the hw_polygon practical limits. They bound the temp-arena
// footprint, the u32 index space, and the f32 coordinate range so hostile or
// corrupt profiles fail with a typed error instead of overflowing a buffer.
FEATURES_MAX_LOOPS :: 256
FEATURES_MAX_LOOP_VERTS :: 4096
FEATURES_MAX_COORD_MM :: 1.0e7
FEATURES_MAX_STEPS :: 4096
FEATURES_MAX_VERTS :: 1 << 21
FEATURES_MAX_TRIS :: 1 << 22

profile_record_faces :: proc(doc: ^ir.Document, fid: ir.Feature_Id, walls: int, capped: bool) {
	body := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
	ir.document_record_provenance(doc, fid, .Created, .Body, body, nil, ir.ROLE_BODY)
	if capped {
		for role in ([2]u16{ir.ROLE_CAP_START, ir.ROLE_CAP_END}) {
			face := ir.derive_entity_id(fid, role, 0, 0)
			ir.document_record_provenance(doc, fid, .Created, .Face, face, nil, role)
		}
	}
	for i in 0 ..< walls {
		face := ir.derive_entity_id(fid, ir.ROLE_SIDE_WALL, 0, u32(i))
		ir.document_record_provenance(doc, fid, .Created, .Face, face, nil, ir.ROLE_SIDE_WALL)
	}
}

profile_caps :: proc(paths: poly.Paths64, scale: i64) -> (poly.Paths64, bool) {
	_ = scale // exact i128 cross products need only the grid coordinates
	caps, ok := poly.triangulate(paths, context.temp_allocator, true)
	if !ok || len(caps) == 0 {
		return nil, false
	}
	kept := make([dynamic]poly.Path64, 0, len(caps), context.temp_allocator)
	for tri in caps {
		if len(tri) != 3 {
			return nil, false
		}
		cross := i128(tri[1].x - tri[0].x) * i128(tri[2].y - tri[0].y) - i128(tri[1].y - tri[0].y) * i128(tri[2].x - tri[0].x)
		if cross == 0 {
			continue // drop collinear sliver emitted after grid snapping
		}
		if cross < 0 {
			tri[1], tri[2] = tri[2], tri[1]
		}
		append(&kept, tri)
	}
	if len(kept) == 0 {
		return nil, false
	}
	return kept[:], true
}

profile_mesh_valid :: proc(m: ^mesh.Tri_Mesh) -> bool {
	if !m.watertight || !(m.volume_mm3 > 0) || math.is_nan(m.volume_mm3) || math.is_inf(m.volume_mm3, 0) {
		return false
	}
	for area in m.tri_area {
		if !(area > 0) || math.is_inf(area, 0) {
			return false
		}
	}
	return true
}

// Quantization multiplier for mesh_check_watertight that keeps i32 coordinate keys
// inside range no matter how far the mesh sits from the origin.
watertight_quant_inv :: proc(m: ^mesh.Tri_Mesh) -> f64 {
	max_abs := f64(1.0)
	for i in 0 ..< 3 {
		max_abs = max(max_abs, math.abs(f64(m.bounds_min[i])))
		max_abs = max(max_abs, math.abs(f64(m.bounds_max[i])))
	}
	return min(f64(1000.0), 2.0e9 / max_abs)
}

extrude_point :: proc(p: poly.Point64, scale: i64, z: f64) -> [3]f32 {
	return {f32(sketch2d.grid_to_mm(p.x, scale)), f32(sketch2d.grid_to_mm(p.y, scale)), f32(z)}
}

extrude_profile_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	loops_mm: [][][2]f64,
	height_mm: f64,
	z0_mm: f64 = 0.0,
	tol := ir.DEFAULT_TOLERANCE,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	scale := tol.polygon_scale_inv
	if math.is_nan(height_mm) || !(height_mm > 0) || math.is_inf(height_mm, 0) || scale <= 0 || math.is_nan(z0_mm) || math.is_inf(z0_mm, 0) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = height_mm,
			message = "extrude requires a finite positive height, a finite base plane, and a positive grid scale",
		}
	}
	// Resolve both cap planes up front: a height that overflows the f32
	// coordinate range would otherwise emit infinite vertices.
	z1 := z0_mm + height_mm
	if math.is_nan(z1) || math.is_inf(z1, 0) || math.abs(z1) > FEATURES_MAX_COORD_MM {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = z1,
			message = "extrusion planes must stay inside the supported ±1e7 mm modeling range",
		}
	}
	if math.abs(z0_mm) > FEATURES_MAX_COORD_MM {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = z0_mm,
			message = "extrusion planes must stay inside the supported ±1e7 mm modeling range",
		}
	}
	if f32(z1) == f32(z0_mm) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = height_mm,
			message = "height is below f32 resolution at this base plane",
		}
	}
	if len(loops_mm) == 0 || len(loops_mm) > FEATURES_MAX_LOOPS {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = f64(len(loops_mm)),
			message = "supply between 1 and 256 extrusion loops",
		}
	}
	scaled_loops := make(poly.Paths64, len(loops_mm), context.temp_allocator)
	for loop, i in loops_mm {
		if len(loop) < 3 || len(loop) > FEATURES_MAX_LOOP_VERTS {
			return {}, 0, ir.Eval_Error{
				kind = .Sketch_Open_Profile, measured = f64(len(loop)),
				message = "supply between 3 and 4096 points per extrusion loop",
			}
		}
		for p in loop {
			if math.is_nan(p[0]) || math.is_inf(p[0], 0) {
				return {}, 0, ir.Eval_Error{
					kind = .Param_Out_Of_Range, measured = p[0],
					message = "extrusion loop coordinates must be finite",
				}
			}
			if math.is_nan(p[1]) || math.is_inf(p[1], 0) {
				return {}, 0, ir.Eval_Error{
					kind = .Param_Out_Of_Range, measured = p[1],
					message = "extrusion loop coordinates must be finite",
				}
			}
			if math.abs(p[0]) > FEATURES_MAX_COORD_MM {
				return {}, 0, ir.Eval_Error{
					kind = .Param_Out_Of_Range, measured = p[0],
					message = "extrusion loop coordinates must stay inside the supported ±1e7 mm range",
				}
			}
			if math.abs(p[1]) > FEATURES_MAX_COORD_MM {
				return {}, 0, ir.Eval_Error{
					kind = .Param_Out_Of_Range, measured = p[1],
					message = "extrusion loop coordinates must stay inside the supported ±1e7 mm range",
				}
			}
		}
		scaled_loops[i] = sketch2d.loop_to_path64(loop, scale, context.temp_allocator)
		if len(scaled_loops[i]) < 3 {
			return {}, 0, ir.Eval_Error{
				kind = .Sketch_Open_Profile, measured = f64(len(scaled_loops[i])),
				message = "extrusion loop collapses to fewer than 3 points on the grid, enlarge the profile or refine the grid scale",
			}
		}
	}
	paths, ok := poly.boolean(.Union, .Even_Odd, scaled_loops, nil, context.temp_allocator)
	if !ok || len(paths) == 0 {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "use closed extrusion loops with nonzero filled area",
		}
	}
	if len(paths) > FEATURES_MAX_LOOPS {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, measured = f64(len(paths)),
			message = "extrusion union produced more loops than supported, simplify the profile",
		}
	}
	area := sketch2d.paths_area_mm2(paths, scale)
	if area == 0 || math.is_nan(area) || math.is_inf(area, 0) {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "use closed extrusion loops with nonzero filled area",
		}
	}
	caps, capped := profile_caps(paths, scale)
	if !capped {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "extrusion cap triangulation failed, check loop intersections",
		}
	}

	walls, max_loop := 0, 0
	for path in paths {
		if len(path) < 3 || len(path) > FEATURES_MAX_LOOP_VERTS {
			return {}, 0, ir.Eval_Error{
				kind = .Topology_Invalid, measured = f64(len(path)),
				message = "each extrusion loop must keep between 3 and 4096 vertices after the grid union",
			}
		}
		walls += len(path)
		max_loop = max(max_loop, len(path))
	}
	// Bound the transient triangle arena: 2*(caps+walls) triangles are staged
	// before mesh_from_triangles copies them.
	if i64(len(caps)) + i64(walls) > i64(FEATURES_MAX_TRIS / 4) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = f64(walls),
			message = "extrusion exceeds the supported triangle budget, simplify the profile loops",
		}
	}
	Triangle :: [3][3]f32
	tris := make([dynamic]Triangle, 0, 2 * (len(caps) + walls), context.temp_allocator)
	for tri in caps {
		bottom, top: Triangle
		for p, i in tri {
			bottom[2 - i] = extrude_point(p, scale, z0_mm)
			top[i] = extrude_point(p, scale, z1)
		}
		append(&tris, bottom, top)
	}
	// Even-odd union winds holes opposite to outer loops. Keep material on
	// the left of each directed edge so the wall normal points right.
	// Project each vertex onto the two cap planes exactly once, then reuse the
	// cached corners for both incident wall triangles (1 projection per vertex
	// per plane instead of 4 per edge).
	lo_corners := make([][3]f32, max_loop, context.temp_allocator)
	hi_corners := make([][3]f32, max_loop, context.temp_allocator)
	flip := area < 0
	for path in paths {
		n := len(path)
		lo, hi := lo_corners[:n], hi_corners[:n]
		for p, i in path {
			lo[i] = extrude_point(p, scale, z0_mm)
			hi[i] = extrude_point(p, scale, z1)
		}
		for i in 0 ..< n {
			ja := i
			jb := (i + 1) % n
			if flip {
				ja, jb = jb, ja
			}
			append(&tris, Triangle{lo[ja], lo[jb], hi[jb]}, Triangle{lo[ja], hi[jb], hi[ja]})
		}
	}
	m = mesh.mesh_from_triangles(tris[:], allocator, false)
	_ = mesh.mesh_check_watertight(&m, watertight_quant_inv(&m))
	expected := math.abs(area) * height_mm
	if math.is_nan(expected) || math.is_inf(expected, 0) || !profile_mesh_valid(&m) || math.abs(m.volume_mm3 - expected) > expected * 1e-5 {
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "extrusion failed closure or volume checks, check thin walls and grid precision",
		}
	}
	fid = ir.document_add_feature(doc, label, .Extrude, {height_mm, z0_mm, 0, 0, 0, 0})
	profile_record_faces(doc, fid, walls, true)
	return m, fid, {}
}

revolve_profile_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	profile_rz: [][2]f64,
	angle_deg: f64 = 360.0,
	tol := ir.DEFAULT_TOLERANCE,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	scale := tol.polygon_scale_inv
	if math.is_nan(angle_deg) || !(angle_deg > 0 && angle_deg <= 360) || scale <= 0 || math.is_nan(tol.chordal_mm) || !(tol.chordal_mm > 0) || math.is_inf(tol.chordal_mm, 0) || math.is_nan(tol.linear_mm) || math.is_inf(tol.linear_mm, 0) || tol.linear_mm < 0 {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, message = "revolve requires an angle in (0, 360] and finite non-negative grid, linear, and chord settings",
		}
	}
	if len(profile_rz) < 3 || len(profile_rz) > FEATURES_MAX_LOOP_VERTS {
		return {}, 0, ir.Eval_Error{
			kind = .Sketch_Open_Profile, measured = f64(len(profile_rz)),
			message = "supply between 3 and 4096 points for the revolution profile",
		}
	}
	// Snap axis contacts using the configured linear tolerance so profiles that
	// are off-axis only by grid noise still produce real poles instead of slivers.
	axis_snap := max(tol.linear_mm, 1e-6)
	raw := make(poly.Path64, len(profile_rz), context.temp_allocator)
	for p, i in profile_rz {
		if math.is_nan(p[0]) || math.is_inf(p[0], 0) || p[0] < 0 {
			return {}, 0, ir.Eval_Error{
				kind = .Param_Out_Of_Range, measured = p[0], message = "revolution profile coordinates must be finite with radii >= 0",
			}
		}
		if math.is_nan(p[1]) || math.is_inf(p[1], 0) {
			return {}, 0, ir.Eval_Error{
				kind = .Param_Out_Of_Range, measured = p[1], message = "revolution profile coordinates must be finite",
			}
		}
		if p[0] > FEATURES_MAX_COORD_MM {
			return {}, 0, ir.Eval_Error{
				kind = .Param_Out_Of_Range, measured = p[0], message = "revolution profile coordinates must stay inside the supported ±1e7 mm range",
			}
		}
		if math.abs(p[1]) > FEATURES_MAX_COORD_MM {
			return {}, 0, ir.Eval_Error{
				kind = .Param_Out_Of_Range, measured = p[1], message = "revolution profile coordinates must stay inside the supported ±1e7 mm range",
			}
		}
		r := f64(0) if p[0] <= axis_snap else p[0]
		raw[i] = poly.Point64{x = sketch2d.mm_to_grid(r, scale), y = sketch2d.mm_to_grid(p[1], scale)}
	}
	paths, ok := poly.boolean(.Union, .Even_Odd, poly.Paths64{raw}, nil, context.temp_allocator)
	if !ok || len(paths) != 1 || len(paths[0]) < 3 {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "use one simple revolution profile with nonzero area",
		}
	}
	path := paths[0]
	// A profile that crosses the axis would mirror into the negative-radius half
	// plane and produce inside-out cells, so reject it before building rings.
	for p in path {
		if p.x < 0 {
			return {}, 0, ir.Eval_Error{
				kind = .Topology_Invalid, measured = f64(p.x),
				message = "revolution profile must stay on or above the rotation axis (radius >= 0)",
			}
		}
	}
	// Analytic Pappus volume in (r, z): V = 2*pi*A*r_c*(angle/360), with the
	// shoelace area A and the radial centroid r_c of the snapped profile.
	sum_cross, sum_r: f64
	for p, i in path {
		q := path[(i + 1) % len(path)]
		r0 := sketch2d.grid_to_mm(p.x, scale)
		z0 := sketch2d.grid_to_mm(p.y, scale)
		r1 := sketch2d.grid_to_mm(q.x, scale)
		z1 := sketch2d.grid_to_mm(q.y, scale)
		cross := r0 * z1 - r1 * z0
		sum_cross += cross
		sum_r += (r0 + r1) * cross
	}
	clockwise := sketch2d.paths_area_mm2(paths, scale) < 0
	full := angle_deg >= 360.0 - 1e-9
	caps: poly.Paths64
	if !full {
		caps, ok = profile_caps(paths, scale)
		if !ok {
			return {}, 0, ir.Eval_Error{
				kind = .Topology_Invalid, message = "sector cap triangulation failed, check the revolution profile",
			}
		}
	}

	// Each off-axis point traces a ring. A pole needs only one vertex and
	// contributes one triangle per step for each incident off-axis edge.
	max_r: f64
	rings := 0
	for p in path {
		if p.x > 0 {
			rings += 1
			max_r = max(max_r, sketch2d.grid_to_mm(p.x, scale))
		}
	}
	if rings == 0 {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "revolution profile lies on the axis, so the sweep encloses no volume",
		}
	}
	// With at least 64 steps per turn, sin(step)/step exceeds 0.998. Clamp the
	// chordal count so a tiny chord tolerance cannot ask for an unbounded ring.
	per_turn := min(max(64, circle_segments_for_chord(max_r, tol.chordal_mm)), FEATURES_MAX_STEPS)
	steps := min(max(1, int(math.ceil(f64(per_turn) * angle_deg / 360.0))), FEATURES_MAX_STEPS)
	samples := steps if full else steps + 1
	// Count wall triangles exactly before allocating: an edge between two
	// off-axis points emits two triangles per step, an edge touching a pole one.
	// The earlier rings*steps estimate undercounted pole-heavy profiles and
	// overflowed the index buffer.
	wall_tris := 0
	for p, i in path {
		q := path[(i + 1) % len(path)]
		n := 0
		if p.x > 0 && q.x > 0 {
			n = 2
		} else if p.x > 0 || q.x > 0 {
			n = 1
		}
		wall_tris += n
	}
	vc64 := i64(rings) * i64(samples) + i64(len(path) - rings)
	tc64 := i64(wall_tris) * i64(steps) + 2 * i64(len(caps))
	if vc64 <= 0 || tc64 <= 0 || vc64 > i64(FEATURES_MAX_VERTS) || tc64 > i64(FEATURES_MAX_TRIS) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = f64(vc64),
			message = "revolution mesh would exceed the supported vertex or triangle budget, coarsen the chord tolerance or simplify the profile",
		}
	}
	vc, tc := int(vc64), int(tc64)
	m.allocator = allocator
	m.vx = make([]f32, vc, allocator)
	m.vy = make([]f32, vc, allocator)
	m.vz = make([]f32, vc, allocator)
	m.idx = make([]u32, 3 * tc, allocator)
	directions := make([][2]f64, samples, context.temp_allocator)
	for &dir, i in directions {
		theta := angle_deg * (math.PI / 180.0) * f64(i) / f64(steps)
		dir = {math.cos(theta), math.sin(theta)}
	}
	// Index every profile point once; a repeated point would alias two rings onto
	// the same base index and tear the seam, so duplicate vertices are rejected.
	base := make(map[poly.Point64]u32, len(path), context.temp_allocator)
	{
		offset := 0
		for p in path {
			if p in base {
				mesh.mesh_destroy(&m)
				return {}, 0, ir.Eval_Error{
					kind = .Topology_Invalid,
					message = "revolution profile repeats a vertex, supply one simple loop without duplicate points",
				}
			}
			base[p] = u32(offset)
			offset += 1 if p.x == 0 else samples
		}
		if offset != vc {
			mesh.mesh_destroy(&m)
			return {}, 0, ir.Eval_Error{
				kind = .Topology_Invalid, measured = f64(offset),
				message = "revolution vertex accounting mismatch, check the profile for degenerate axis contacts",
			}
		}
	}
	v := 0
	for p in path {
		r := sketch2d.grid_to_mm(p.x, scale)
		z := f32(sketch2d.grid_to_mm(p.y, scale))
		count := 1 if p.x == 0 else samples
		for dir in directions[:count] {
			m.vx[v], m.vy[v], m.vz[v] = f32(r * dir[0]), f32(r * dir[1]), z
			v += 1
		}
	}
	walls, k := 0, 0
	for p, i in path {
		a, b := p, path[(i + 1) % len(path)]
		if a.x == 0 && b.x == 0 {
			continue
		}
		if clockwise {
			a, b = b, a
		}
		walls += 1
		aa, bb := base[a], base[b]
		a0, b0 := aa, bb
		for j in 0 ..< steps {
			next := u32((j + 1) % samples)
			a1 := aa + next if a.x > 0 else aa
			b1 := bb + next if b.x > 0 else bb
			if a.x > 0 {
				m.idx[k], m.idx[k + 1], m.idx[k + 2] = a0, a1, b1
				k += 3
			}
			if b.x > 0 {
				m.idx[k], m.idx[k + 1], m.idx[k + 2] = a0, b1, b0
				k += 3
			}
			a0, b0 = a1, b1
		}
	}
	// CCW in (r,z) points along negative azimuth at the start of the sweep.
	for tri in caps {
		for p, i in tri {
			start, found := base[p]
			if !found {
				mesh.mesh_destroy(&m)
				return {}, 0, ir.Eval_Error{
					kind = .Topology_Invalid, message = "revolution cap vertex missing from profile ring",
				}
			}
			m.idx[k + i] = start
			m.idx[k + 5 - i] = start + u32(steps) if p.x > 0 else start
		}
		k += 6
	}
	// The pre-pass counted every emitted triangle; a mismatch would leave
	// uninitialized index slots that mesh_from_triangles would read as vertex 0.
	if k != 3 * tc {
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, measured = f64(k),
			message = "revolution emitted an unexpected triangle count, check the profile for degenerate axis contacts",
		}
	}
	mesh.mesh_compute_derived(&m)
	_ = mesh.mesh_check_watertight(&m, watertight_quant_inv(&m))
	volume := m.volume_mm3
	if !profile_mesh_valid(&m) {
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "revolution failed closure or winding checks, check radii and axis contacts",
		}
	}
	// Cross-check the swept volume against the analytic Pappus result. Chordal
	// discretization with per_turn >= 64 keeps sin(step)/step >= 0.998, so the
	// real deviation is ~0.2%; 2% only tolerates the coarse end of that range.
	if sum_cross != 0 {
		r_c := math.abs(sum_r / (3.0 * sum_cross))
		expected := 2.0 * math.PI * math.abs(0.5 * sum_cross) * r_c * (angle_deg / 360.0)
		if !(expected > 0) || math.abs(volume - expected) > expected * 0.02 {
			mesh.mesh_destroy(&m)
			return {}, 0, ir.Eval_Error{
				kind = .Topology_Invalid, measured = volume,
				message = "revolution volume disagrees with the analytic Pappus centroid-radius result, check the profile and axis contacts",
			}
		}
	}
	fid = ir.document_add_feature(doc, label, .Revolve, {angle_deg, 0, 0, 0, 0, 0})
	profile_record_faces(doc, fid, walls, !full)
	return m, fid, {}
}
