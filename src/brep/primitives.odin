package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Analytic B-rep solid primitives, provenance emission, mass properties, and chordal tessellation.
// Wiring: Records features + Entity_Id provenance into ir.Document; tessellates into mesh.Tri_Mesh.

make_box :: proc(
	doc: ^ir.Document,
	label: string,
	sx, sy, sz: f64,
	origin := [3]f64{0, 0, 0},
	allocator := context.allocator,
) -> (s: Solid, err: ir.Eval_Error) {
	if !(sx > 0 && sy > 0 && sz > 0) || math.is_inf(sx, 0) || math.is_inf(sy, 0) || math.is_inf(sz, 0) {
		return {}, ir.Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = min(sx, min(sy, sz)),
			limit    = 0,
			message  = "box dimensions (sx, sy, sz) must all be > 0 mm",
		}
	}
	fid := ir.document_add_feature(doc, label, .Box, {sx, sy, sz, origin[0], origin[1], origin[2]})
	solid_init(&s, fid, allocator)
	s.bmin = origin
	s.bmax = {origin[0] + sx, origin[1] + sy, origin[2] + sz}
	ir.document_record_provenance(doc, fid, .Created, .Body, s.body_id, nil, ir.ROLE_BODY)

	// 8 deterministic corner vertices.
	corners := [8][3]f64{
		{origin[0], origin[1], origin[2]},
		{origin[0] + sx, origin[1], origin[2]},
		{origin[0] + sx, origin[1] + sy, origin[2]},
		{origin[0], origin[1] + sy, origin[2]},
		{origin[0], origin[1], origin[2] + sz},
		{origin[0] + sx, origin[1], origin[2] + sz},
		{origin[0] + sx, origin[1] + sy, origin[2] + sz},
		{origin[0], origin[1] + sy, origin[2] + sz},
	}
	for c, i in corners {
		vid := ir.derive_entity_id(fid, ir.ROLE_NONE, 0x01, u32(i))
		append(&s.vertices, Vertex{id = vid, pos = c})
	}

	// 12 deterministic edges.
	epairs := [12][2]u32{
		{0, 1}, {1, 2}, {2, 3}, {3, 0},
		{4, 5}, {5, 6}, {6, 7}, {7, 4},
		{0, 4}, {1, 5}, {2, 6}, {3, 7},
	}
	for ep, i in epairs {
		eid := ir.derive_entity_id(fid, ir.ROLE_NONE, 0x02, u32(i))
		append(&s.edges, Edge{id = eid, v0 = ep[0], v1 = ep[1]})
	}

	// 6 planar faces with semantic roles.
	face_defs := [6]struct {
		role:  u16,
		occ:   u32,
		orig:  [3]f64,
		z_dir: [3]f64,
	}{
		{ir.ROLE_CAP_START, 0, origin, {0, 0, -1}},
		{ir.ROLE_CAP_END,   0, {origin[0], origin[1], origin[2] + sz}, {0, 0, 1}},
		{ir.ROLE_SIDE_WALL, 0, origin, {0, -1, 0}},
		{ir.ROLE_SIDE_WALL, 1, {origin[0], origin[1] + sy, origin[2]}, {0, 1, 0}},
		{ir.ROLE_SIDE_WALL, 2, origin, {-1, 0, 0}},
		{ir.ROLE_SIDE_WALL, 3, {origin[0] + sx, origin[1], origin[2]}, {1, 0, 0}},
	}
	for fd, i in face_defs {
		append(&s.surfaces, Surface{kind = .Plane, origin = fd.orig, z_dir = fd.z_dir})
		face_id := ir.derive_entity_id(fid, fd.role, 0, fd.occ)
		append(&s.faces, Face{id = face_id, role = fd.role, surf_idx = u32(i), outward = true})
		ir.document_record_provenance(doc, fid, .Created, .Face, face_id, nil, fd.role)
	}
	return s, {}
}

make_cylinder :: proc(
	doc: ^ir.Document,
	label: string,
	radius, height: f64,
	origin := [3]f64{0, 0, 0},
	allocator := context.allocator,
) -> (s: Solid, err: ir.Eval_Error) {
	if !(radius > 0 && height > 0) || math.is_inf(radius, 0) || math.is_inf(height, 0) {
		return {}, ir.Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = min(radius, height),
			limit    = 0,
			message  = "cylinder radius and height must be > 0 mm",
		}
	}
	fid := ir.document_add_feature(doc, label, .Cylinder, {radius, height, origin[0], origin[1], origin[2], 0})
	solid_init(&s, fid, allocator)
	s.bmin = {origin[0] - radius, origin[1] - radius, origin[2]}
	s.bmax = {origin[0] + radius, origin[1] + radius, origin[2] + height}
	ir.document_record_provenance(doc, fid, .Created, .Body, s.body_id, nil, ir.ROLE_BODY)

	// 2 seam vertices, 3 edges (bottom circle, top circle, seam line), 3 faces -> V - E + F = 2.
	append(&s.vertices, Vertex{id = ir.derive_entity_id(fid, ir.ROLE_NONE, 0x01, 0), pos = {origin[0] + radius, origin[1], origin[2]}})
	append(&s.vertices, Vertex{id = ir.derive_entity_id(fid, ir.ROLE_NONE, 0x01, 1), pos = {origin[0] + radius, origin[1], origin[2] + height}})
	append(&s.edges, Edge{id = ir.derive_entity_id(fid, ir.ROLE_NONE, 0x02, 0), v0 = 0, v1 = 0})
	append(&s.edges, Edge{id = ir.derive_entity_id(fid, ir.ROLE_NONE, 0x02, 1), v0 = 1, v1 = 1})
	append(&s.edges, Edge{id = ir.derive_entity_id(fid, ir.ROLE_NONE, 0x02, 2), v0 = 0, v1 = 1})

	append(&s.surfaces, Surface{kind = .Plane, origin = origin, z_dir = {0, 0, -1}, radius = radius})
	append(&s.surfaces, Surface{kind = .Plane, origin = {origin[0], origin[1], origin[2] + height}, z_dir = {0, 0, 1}, radius = radius})
	append(&s.surfaces, Surface{kind = .Cylinder, origin = origin, z_dir = {0, 0, 1}, radius = radius, height = height})

	roles := [3]u16{ir.ROLE_CAP_START, ir.ROLE_CAP_END, ir.ROLE_SIDE_WALL}
	for role, i in roles {
		face_id := ir.derive_entity_id(fid, role, 0, 0)
		append(&s.faces, Face{id = face_id, role = role, surf_idx = u32(i), outward = true})
		ir.document_record_provenance(doc, fid, .Created, .Face, face_id, nil, role)
	}
	return s, {}
}

make_sphere :: proc(
	doc: ^ir.Document,
	label: string,
	radius: f64,
	origin := [3]f64{0, 0, 0},
	allocator := context.allocator,
) -> (s: Solid, err: ir.Eval_Error) {
	if !(radius > 0) || math.is_inf(radius, 0) {
		return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, measured = radius, limit = 0, message = "sphere radius must be > 0 mm"}
	}
	fid := ir.document_add_feature(doc, label, .Sphere, {radius, origin[0], origin[1], origin[2], 0, 0})
	solid_init(&s, fid, allocator)
	s.bmin = {origin[0] - radius, origin[1] - radius, origin[2] - radius}
	s.bmax = {origin[0] + radius, origin[1] + radius, origin[2] + radius}
	ir.document_record_provenance(doc, fid, .Created, .Body, s.body_id, nil, ir.ROLE_BODY)

	// 2 poles, 1 seam meridian, 1 spherical face -> V - E + F = 2.
	append(&s.vertices, Vertex{id = ir.derive_entity_id(fid, ir.ROLE_NONE, 0x01, 0), pos = {origin[0], origin[1], origin[2] - radius}})
	append(&s.vertices, Vertex{id = ir.derive_entity_id(fid, ir.ROLE_NONE, 0x01, 1), pos = {origin[0], origin[1], origin[2] + radius}})
	append(&s.edges, Edge{id = ir.derive_entity_id(fid, ir.ROLE_NONE, 0x02, 0), v0 = 0, v1 = 1})
	append(&s.surfaces, Surface{kind = .Sphere, origin = origin, z_dir = {0, 0, 1}, radius = radius})
	face_id := ir.derive_entity_id(fid, ir.ROLE_SIDE_WALL, 0, 0)
	append(&s.faces, Face{id = face_id, role = ir.ROLE_SIDE_WALL, surf_idx = 0, outward = true})
	ir.document_record_provenance(doc, fid, .Created, .Face, face_id, nil, ir.ROLE_SIDE_WALL)
	return s, {}
}

make_cone :: proc(
	doc: ^ir.Document,
	label: string,
	r_bottom, r_top, height: f64,
	origin := [3]f64{0, 0, 0},
	allocator := context.allocator,
) -> (s: Solid, err: ir.Eval_Error) {
	if !(r_bottom >= 0 && r_top >= 0 && height > 0) || (r_bottom == 0 && r_top == 0) ||
	   math.is_inf(r_bottom, 0) || math.is_inf(r_top, 0) || math.is_inf(height, 0) {
		return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, measured = height, limit = 0, message = "cone requires height > 0 and at least one radius > 0"}
	}
	fid := ir.document_add_feature(doc, label, .Cone, {r_bottom, r_top, height, origin[0], origin[1], origin[2]})
	solid_init(&s, fid, allocator)
	rmax := max(r_bottom, r_top)
	s.bmin = {origin[0] - rmax, origin[1] - rmax, origin[2]}
	s.bmax = {origin[0] + rmax, origin[1] + rmax, origin[2] + height}
	ir.document_record_provenance(doc, fid, .Created, .Body, s.body_id, nil, ir.ROLE_BODY)

	append(&s.surfaces, Surface{kind = .Cone, origin = origin, z_dir = {0, 0, 1}, radius = r_bottom, radius_top = r_top, height = height})
	face_id := ir.derive_entity_id(fid, ir.ROLE_SIDE_WALL, 0, 0)
	append(&s.faces, Face{id = face_id, role = ir.ROLE_SIDE_WALL, surf_idx = 0, outward = true})
	ir.document_record_provenance(doc, fid, .Created, .Face, face_id, nil, ir.ROLE_SIDE_WALL)
	return s, {}
}

make_torus :: proc(
	doc: ^ir.Document,
	label: string,
	r_major, r_minor: f64,
	origin := [3]f64{0, 0, 0},
	allocator := context.allocator,
) -> (s: Solid, err: ir.Eval_Error) {
	if !(r_major > 0 && r_minor > 0 && r_minor < r_major) || math.is_inf(r_major, 0) || math.is_inf(r_minor, 0) {
		return {}, ir.Eval_Error{kind = .Param_Out_Of_Range, measured = r_minor, limit = r_major, message = "torus requires 0 < r_minor < r_major"}
	}
	fid := ir.document_add_feature(doc, label, .Torus, {r_major, r_minor, origin[0], origin[1], origin[2], 0})
	solid_init(&s, fid, allocator)
	ro := r_major + r_minor
	s.bmin = {origin[0] - ro, origin[1] - ro, origin[2] - r_minor}
	s.bmax = {origin[0] + ro, origin[1] + ro, origin[2] + r_minor}
	ir.document_record_provenance(doc, fid, .Created, .Body, s.body_id, nil, ir.ROLE_BODY)

	append(&s.surfaces, Surface{kind = .Torus, origin = origin, z_dir = {0, 0, 1}, radius = r_major, radius_minor = r_minor})
	face_id := ir.derive_entity_id(fid, ir.ROLE_SIDE_WALL, 0, 0)
	append(&s.faces, Face{id = face_id, role = ir.ROLE_SIDE_WALL, surf_idx = 0, outward = true})
	ir.document_record_provenance(doc, fid, .Created, .Face, face_id, nil, ir.ROLE_SIDE_WALL)
	return s, {}
}

circle_segments_for_chord :: proc(radius, chordal_mm: f64) -> int {
	if radius <= 0 || chordal_mm <= 0 {
		return 16
	}
	ratio := clamp(1.0 - chordal_mm / radius, -1.0, 1.0)
	theta := 2.0 * math.acos(ratio)
	if theta < 1e-4 {
		return 256
	}
	return clamp(int(math.ceil(2.0 * math.PI / theta)), 12, 256)
}

// Analytic mass properties for single-primitive solids (multi-feature CSG uses exact B-rep/tessellated integration).
solid_analytic_mass_props :: proc(s: ^Solid) -> Mass_Properties {
	mp := Mass_Properties{
		bmin         = s.bmin,
		bmax         = s.bmax,
		face_count   = len(s.faces),
		edge_count   = len(s.edges),
		vertex_count = len(s.vertices),
		euler_chi    = len(s.vertices) - len(s.edges) + len(s.faces),
		centroid     = {
			(s.bmin[0] + s.bmax[0]) * 0.5,
			(s.bmin[1] + s.bmax[1]) * 0.5,
			(s.bmin[2] + s.bmax[2]) * 0.5,
		},
	}
	if len(s.surfaces) == 6 && s.surfaces[0].kind == .Plane {
		sx := s.bmax[0] - s.bmin[0]
		sy := s.bmax[1] - s.bmin[1]
		sz := s.bmax[2] - s.bmin[2]
		mp.volume_mm3 = sx * sy * sz
		mp.surface_area_mm2 = 2.0 * (sx * sy + sy * sz + sz * sx)
		return mp
	}
	for surf in s.surfaces {
		switch surf.kind {
		case .Cylinder:
			r := surf.radius; h := surf.height
			mp.volume_mm3 = math.PI * r * r * h
			mp.surface_area_mm2 = 2.0 * math.PI * r * (r + h)
			return mp
		case .Sphere:
			r := surf.radius
			mp.volume_mm3 = (4.0 / 3.0) * math.PI * r * r * r
			mp.surface_area_mm2 = 4.0 * math.PI * r * r
			return mp
		case .Cone:
			rb := surf.radius; rt := surf.radius_top; h := surf.height
			denom := rb * rb + rb * rt + rt * rt
			mp.volume_mm3 = (math.PI * h / 3.0) * denom
			slant := math.sqrt((rb - rt) * (rb - rt) + h * h)
			mp.surface_area_mm2 = math.PI * (rb * rb + rt * rt + (rb + rt) * slant)
			if denom > 0 {
				mp.centroid = {
					surf.origin[0],
					surf.origin[1],
					surf.origin[2] + h * (rb * rb + 2.0 * rb * rt + 3.0 * rt * rt) / (4.0 * denom),
				}
			}
			return mp
		case .Torus:
			R := surf.radius; r := surf.radius_minor
			mp.volume_mm3 = 2.0 * math.PI * math.PI * R * r * r
			mp.surface_area_mm2 = 4.0 * math.PI * math.PI * R * r
			return mp
		case .Plane:
		}
	}
	return mp
}

// Tessellate any analytic primitive Solid directly into a watertight SoA mesh.Tri_Mesh.
solid_tessellate :: proc(s: ^Solid, chordal_mm: f64 = 0.05, allocator := context.allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, context.temp_allocator)

	// Box fast path.
	if len(s.surfaces) == 6 && s.surfaces[0].kind == .Plane {
		x0, y0, z0 := f32(s.bmin[0]), f32(s.bmin[1]), f32(s.bmin[2])
		x1, y1, z1 := f32(s.bmax[0]), f32(s.bmax[1]), f32(s.bmax[2])
		p000 := [3]f32{x0, y0, z0}; p100 := [3]f32{x1, y0, z0}; p110 := [3]f32{x1, y1, z0}; p010 := [3]f32{x0, y1, z0}
		p001 := [3]f32{x0, y0, z1}; p101 := [3]f32{x1, y0, z1}; p111 := [3]f32{x1, y1, z1}; p011 := [3]f32{x0, y1, z1}
		box_tris := [12][3][3]f32{
			{p000, p010, p110}, {p000, p110, p100},
			{p001, p101, p111}, {p001, p111, p011},
			{p000, p100, p101}, {p000, p101, p001},
			{p010, p011, p111}, {p010, p111, p110},
			{p000, p001, p011}, {p000, p011, p010},
			{p100, p110, p111}, {p100, p111, p101},
		}
		for tri in box_tris { append(&tris, tri) }
		return mesh.mesh_from_triangles(tris[:], allocator, true)
	}

	for surf in s.surfaces {
		switch surf.kind {
		case .Cylinder, .Cone:
			rb := surf.radius
			rt := surf.radius if surf.kind == .Cylinder else surf.radius_top
			h := surf.height
			o := surf.origin
			segs := circle_segments_for_chord(max(rb, rt), chordal_mm)
			c_bot := [3]f32{f32(o[0]), f32(o[1]), f32(o[2])}
			c_top := [3]f32{f32(o[0]), f32(o[1]), f32(o[2] + h)}
			for i := 0; i < segs; i += 1 {
				a0 := 2.0 * math.PI * f64(i) / f64(segs)
				a1 := 2.0 * math.PI * f64((i + 1) % segs) / f64(segs)
				b0 := [3]f32{f32(o[0] + rb * math.cos(a0)), f32(o[1] + rb * math.sin(a0)), f32(o[2])}
				b1 := [3]f32{f32(o[0] + rb * math.cos(a1)), f32(o[1] + rb * math.sin(a1)), f32(o[2])}
				t0 := [3]f32{f32(o[0] + rt * math.cos(a0)), f32(o[1] + rt * math.sin(a0)), f32(o[2] + h)}
				t1 := [3]f32{f32(o[0] + rt * math.cos(a1)), f32(o[1] + rt * math.sin(a1)), f32(o[2] + h)}
				if rb > 0 { append(&tris, [3][3]f32{c_bot, b1, b0}) }
				if rt > 0 { append(&tris, [3][3]f32{c_top, t0, t1}) }
				if rb > 0 && rt > 0 {
					append(&tris, [3][3]f32{b0, b1, t1})
					append(&tris, [3][3]f32{b0, t1, t0})
				} else if rb > 0 {
					append(&tris, [3][3]f32{b0, b1, c_top})
				} else {
					append(&tris, [3][3]f32{c_bot, t1, t0})
				}
			}
			return mesh.mesh_from_triangles(tris[:], allocator, true)

		case .Sphere:
			r := surf.radius; o := surf.origin
			slices := circle_segments_for_chord(r, chordal_mm)
			stacks := max(8, slices / 2)
			s_pt :: proc(o: [3]f64, r, theta, phi: f64) -> [3]f32 {
				sp := math.sin(phi); cp := math.cos(phi)
				return {f32(o[0] + r * sp * math.cos(theta)), f32(o[1] + r * sp * math.sin(theta)), f32(o[2] + r * cp)}
			}
			for st := 0; st < stacks; st += 1 {
				p0 := math.PI * f64(st) / f64(stacks)
				p1 := math.PI * f64(st + 1) / f64(stacks)
				for sl := 0; sl < slices; sl += 1 {
					th0 := 2.0 * math.PI * f64(sl) / f64(slices)
					th1 := 2.0 * math.PI * f64((sl + 1) % slices) / f64(slices)
					a := s_pt(o, r, th0, p0)
					b := s_pt(o, r, th1, p0)
					c := s_pt(o, r, th1, p1)
					d := s_pt(o, r, th0, p1)
					if st > 0 { append(&tris, [3][3]f32{a, d, b}) }
					if st < stacks - 1 { append(&tris, [3][3]f32{d, c, b}) }
				}
			}
			return mesh.mesh_from_triangles(tris[:], allocator, true)

		case .Torus:
			R := surf.radius; r := surf.radius_minor; o := surf.origin
			major_n := circle_segments_for_chord(R + r, chordal_mm)
			minor_n := circle_segments_for_chord(r, chordal_mm)
			t_pt :: proc(o: [3]f64, R, r, u, v: f64) -> [3]f32 {
				rr := R + r * math.cos(v)
				return {f32(o[0] + rr * math.cos(u)), f32(o[1] + rr * math.sin(u)), f32(o[2] + r * math.sin(v))}
			}
			for i := 0; i < major_n; i += 1 {
				u0 := 2.0 * math.PI * f64(i) / f64(major_n)
				u1 := 2.0 * math.PI * f64((i + 1) % major_n) / f64(major_n)
				for j := 0; j < minor_n; j += 1 {
					v0 := 2.0 * math.PI * f64(j) / f64(minor_n)
					v1 := 2.0 * math.PI * f64((j + 1) % minor_n) / f64(minor_n)
					a := t_pt(o, R, r, u0, v0)
					b := t_pt(o, R, r, u1, v0)
					c := t_pt(o, R, r, u1, v1)
					d := t_pt(o, R, r, u0, v1)
					append(&tris, [3][3]f32{a, b, c})
					append(&tris, [3][3]f32{a, c, d})
				}
			}
			return mesh.mesh_from_triangles(tris[:], allocator, true)

		case .Plane:
		}
	}
	return mesh.mesh_from_triangles(tris[:], allocator, false)
}
