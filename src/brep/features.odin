package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"
import poly "polygon:"

// Role: Sweep grid-snapped profiles into closed, oriented triangle meshes.
// Wiring: Publish features and semantic faces only after validating the mesh.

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
	caps, ok := poly.triangulate(paths, context.temp_allocator, true)
	if !ok || len(caps) == 0 {
		return nil, false
	}
	kept := make([dynamic]poly.Path64, 0, len(caps), context.temp_allocator)
	for tri in caps {
		if len(tri) != 3 {
			return nil, false
		}
		area := sketch2d.paths_area_mm2(poly.Paths64{tri}, scale)
		if area == 0 {
			continue // drop collinear sliver emitted after grid snapping
		}
		if area < 0 {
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
	if !m.watertight || !(m.volume_mm3 > 0) {
		return false
	}
	for area in m.tri_area {
		if !(area > 0) {
			return false
		}
	}
	return true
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
	if !(height_mm > 0) || math.is_inf(height_mm, 0) || scale <= 0 || math.is_nan(z0_mm) || math.is_inf(z0_mm, 0) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = height_mm,
			message = "extrude requires a finite positive height, a finite base plane, and a positive grid scale",
		}
	}
	scaled_loops := make(poly.Paths64, len(loops_mm), context.temp_allocator)
	for loop, i in loops_mm {
		if len(loop) < 3 {
			return {}, 0, ir.Eval_Error{
				kind = .Sketch_Open_Profile, message = "supply at least three points per extrusion loop",
			}
		}
		for p in loop {
			if math.is_nan(p[0]) || math.is_inf(p[0], 0) || math.is_nan(p[1]) || math.is_inf(p[1], 0) {
				return {}, 0, ir.Eval_Error{
					kind = .Param_Out_Of_Range, measured = p[0],
					message = "extrusion loop coordinates must be finite",
				}
			}
		}
		scaled_loops[i] = sketch2d.loop_to_path64(loop, scale, context.temp_allocator)
	}
	paths, ok := poly.boolean(.Union, .Even_Odd, scaled_loops, nil, context.temp_allocator)
	area := sketch2d.paths_area_mm2(paths, scale)
	if !ok || area == 0 {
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
		walls += len(path)
		max_loop = max(max_loop, len(path))
	}
	Triangle :: [3][3]f32
	tris := make([dynamic]Triangle, 0, 2 * (len(caps) + walls), context.temp_allocator)
	z1 := z0_mm + height_mm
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
	m = mesh.mesh_from_triangles(tris[:], allocator, true)
	expected := math.abs(area) * height_mm
	if !profile_mesh_valid(&m) || math.abs(m.volume_mm3 - expected) > expected * 1e-5 {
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
	if !(angle_deg > 0 && angle_deg <= 360) || scale <= 0 || !(tol.chordal_mm > 0) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, message = "revolve requires an angle in (0, 360] and positive grid and chord settings",
		}
	}
	if len(profile_rz) < 3 {
		return {}, 0, ir.Eval_Error{
			kind = .Sketch_Open_Profile, message = "supply at least three points for the revolution profile",
		}
	}
	// Snap axis contacts using the configured linear tolerance so profiles that
	// are off-axis only by grid noise still produce real poles instead of slivers.
	axis_snap := max(tol.linear_mm, 1e-6)
	raw := make(poly.Path64, len(profile_rz), context.temp_allocator)
	for p, i in profile_rz {
		if !(p[0] >= 0) || math.is_inf(p[0], 0) || math.is_nan(p[1]) || math.is_inf(p[1], 0) {
			return {}, 0, ir.Eval_Error{
				kind = .Param_Out_Of_Range, measured = p[0], message = "revolution profile coordinates must be finite with radii >= 0",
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
	// With at least 64 steps per turn, sin(step)/step exceeds 0.998.
	per_turn := max(64, circle_segments_for_chord(max_r, tol.chordal_mm))
	steps := max(1, int(math.ceil(f64(per_turn) * angle_deg / 360.0)))
	samples := steps if full else steps + 1
	vc := rings * samples + len(path) - rings
	tc := 2 * (rings * steps + len(caps))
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
	base := make(map[poly.Point64]u32, len(path), context.temp_allocator)
	v := 0
	for p in path {
		base[p] = u32(v)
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
	mesh.mesh_compute_derived(&m)
	_ = mesh.mesh_check_watertight(&m)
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
