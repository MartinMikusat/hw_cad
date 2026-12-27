package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Analytic B-rep solid primitives, provenance emission, mass properties, and chordal tessellation.
// Wiring: Records features + Entity_Id provenance into ir.Document; tessellates into mesh.Tri_Mesh.

// Largest dimension/origin magnitude (mm) accepted by the analytic primitives. Above this the
// f32 tessellation path can no longer resolve a sub-millimetre chordal tolerance (an f32 ulp at
// 2e6 mm is ~0.25 mm), so oversized requests are rejected instead of silently degrading.
PRIMITIVE_MAX_DIM_MM :: f64(1.0e6)

// Largest |coordinate| (mm) written into a tessellation position. Bounds origin + dimension
// compositions (torus outer radius, offsets) while staying far inside f32's finite range.
PRIMITIVE_MAX_COORD_MM :: f64(4.0e6)

// Hard cap on ring segments per analytic surface. 256 x 256 quads is <= 131072 triangles
// (~4.6 MiB of f32 positions), so a single primitive's tessellation allocation stays bounded no
// matter how fine the requested chordal tolerance is (ties into the 12-segment floor as well).
PRIMITIVE_MAX_SEGMENTS :: 256

// True for any non-NaN, non-Inf f64.
prim_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// A primitive dimension: finite, strictly positive, inside the modelling envelope.
prim_dim_ok :: proc(v: f64) -> bool {
	return prim_finite(v) && v > 0 && v <= PRIMITIVE_MAX_DIM_MM
}

// A primitive dimension that may be zero (degenerate cone radius closing to an apex).
prim_nonneg_dim_ok :: proc(v: f64) -> bool {
	return prim_finite(v) && v >= 0 && v <= PRIMITIVE_MAX_DIM_MM
}

// A single coordinate: finite and inside the f32-safe modelling envelope.
prim_coord_ok :: proc(v: f64) -> bool {
	return prim_finite(v) && v <= PRIMITIVE_MAX_COORD_MM && v >= -PRIMITIVE_MAX_COORD_MM
}

// An origin: every component finite and inside the modelling envelope, so origin + dim stays
// exactly representable as an f32 tessellation coordinate.
prim_origin_ok :: proc(o: [3]f64) -> bool {
	for c in o {
		if !prim_coord_ok(c) {
			return false
		}
	}
	return true
}

// Defence in depth for tessellation: never emit f32 coordinates from non-finite/oversized bounds.
prim_bbox_f32_ok :: proc(bmin, bmax: [3]f64) -> bool {
	for i in 0 ..< 3 {
		if !prim_coord_ok(bmin[i]) || !prim_coord_ok(bmax[i]) || !(bmax[i] >= bmin[i]) {
			return false
		}
	}
	return true
}

// Largest |coordinate| across a bound pair. Reported as Eval_Error.measured when a primitive is
// rejected for placement (origin or origin + dim) falling outside PRIMITIVE_MAX_COORD_MM, so the
// error names the offending magnitude instead of an unrelated dimension.
prim_bbox_measure :: proc(bmin, bmax: [3]f64) -> f64 {
	m := f64(0)
	for i in 0 ..< 3 {
		m = max(m, max(abs(bmin[i]), abs(bmax[i])))
	}
	return m
}

make_box :: proc(
	doc: ^ir.Document,
	label: string,
	sx, sy, sz: f64,
	origin := [3]f64{0, 0, 0},
	allocator := context.allocator,
) -> (s: Solid, err: ir.Eval_Error) {
	bmin := origin
	bmax := [3]f64{origin[0] + sx, origin[1] + sy, origin[2] + sz}
	// The bbox check is the guard that actually matters: origin + dim can leave the f32-safe
	// envelope even when the origin and every dimension individually pass their own bounds.
	if !prim_dim_ok(sx) || !prim_dim_ok(sy) || !prim_dim_ok(sz) || !prim_bbox_f32_ok(bmin, bmax) {
		measured, limit := min(sx, min(sy, sz)), PRIMITIVE_MAX_DIM_MM
		if !prim_origin_ok(origin) || !prim_bbox_f32_ok(bmin, bmax) {
			measured, limit = prim_bbox_measure(bmin, bmax), PRIMITIVE_MAX_COORD_MM
		}
		return {}, ir.Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = measured,
			limit    = limit,
			message  = "box dimensions (sx, sy, sz) must be finite, > 0 mm and <= 1e6 mm; origin and origin + dim must stay within +/-4e6 mm",
		}
	}
	fid := ir.document_add_feature(doc, label, .Box, {sx, sy, sz, origin[0], origin[1], origin[2]})
	solid_init(&s, fid, allocator)
	s.bmin = bmin
	s.bmax = bmax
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
	bmin := [3]f64{origin[0] - radius, origin[1] - radius, origin[2]}
	bmax := [3]f64{origin[0] + radius, origin[1] + radius, origin[2] + height}
	if !prim_dim_ok(radius) || !prim_dim_ok(height) || !prim_bbox_f32_ok(bmin, bmax) {
		measured, limit := min(radius, height), PRIMITIVE_MAX_DIM_MM
		if !prim_origin_ok(origin) || !prim_bbox_f32_ok(bmin, bmax) {
			measured, limit = prim_bbox_measure(bmin, bmax), PRIMITIVE_MAX_COORD_MM
		}
		return {}, ir.Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = measured,
			limit    = limit,
			message  = "cylinder radius and height must be finite, > 0 mm and <= 1e6 mm; origin and origin + dim must stay within +/-4e6 mm",
		}
	}
	fid := ir.document_add_feature(doc, label, .Cylinder, {radius, height, origin[0], origin[1], origin[2], 0})
	solid_init(&s, fid, allocator)
	s.bmin = bmin
	s.bmax = bmax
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
	bmin := [3]f64{origin[0] - radius, origin[1] - radius, origin[2] - radius}
	bmax := [3]f64{origin[0] + radius, origin[1] + radius, origin[2] + radius}
	if !prim_dim_ok(radius) || !prim_bbox_f32_ok(bmin, bmax) {
		measured, limit := radius, PRIMITIVE_MAX_DIM_MM
		if !prim_origin_ok(origin) || !prim_bbox_f32_ok(bmin, bmax) {
			measured, limit = prim_bbox_measure(bmin, bmax), PRIMITIVE_MAX_COORD_MM
		}
		return {}, ir.Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = measured,
			limit    = limit,
			message  = "sphere radius must be finite, > 0 mm and <= 1e6 mm; origin and origin + dim must stay within +/-4e6 mm",
		}
	}
	fid := ir.document_add_feature(doc, label, .Sphere, {radius, origin[0], origin[1], origin[2], 0, 0})
	solid_init(&s, fid, allocator)
	s.bmin = bmin
	s.bmax = bmax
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
	rmax := max(r_bottom, r_top)
	bmin := [3]f64{origin[0] - rmax, origin[1] - rmax, origin[2]}
	bmax := [3]f64{origin[0] + rmax, origin[1] + rmax, origin[2] + height}
	if !prim_nonneg_dim_ok(r_bottom) || !prim_nonneg_dim_ok(r_top) || !prim_dim_ok(height) ||
	   (r_bottom == 0 && r_top == 0) || !prim_bbox_f32_ok(bmin, bmax) {
		measured, limit := height, PRIMITIVE_MAX_DIM_MM
		if !prim_origin_ok(origin) || !prim_bbox_f32_ok(bmin, bmax) {
			measured, limit = prim_bbox_measure(bmin, bmax), PRIMITIVE_MAX_COORD_MM
		}
		return {}, ir.Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = measured,
			limit    = limit,
			message  = "cone requires finite 0 <= r_bottom, r_top <= 1e6 mm with at least one > 0, 0 < height <= 1e6 mm, and origin + dim within +/-4e6 mm",
		}
	}
	fid := ir.document_add_feature(doc, label, .Cone, {r_bottom, r_top, height, origin[0], origin[1], origin[2]})
	solid_init(&s, fid, allocator)
	s.bmin = bmin
	s.bmax = bmax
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
	ro := r_major + r_minor
	bmin := [3]f64{origin[0] - ro, origin[1] - ro, origin[2] - r_minor}
	bmax := [3]f64{origin[0] + ro, origin[1] + ro, origin[2] + r_minor}
	if !prim_dim_ok(r_major) || !prim_dim_ok(r_minor) || !(r_minor < r_major) || !prim_bbox_f32_ok(bmin, bmax) {
		measured, limit := r_minor, r_major
		if !prim_origin_ok(origin) || !prim_bbox_f32_ok(bmin, bmax) {
			measured, limit = prim_bbox_measure(bmin, bmax), PRIMITIVE_MAX_COORD_MM
		}
		return {}, ir.Eval_Error{
			kind     = .Param_Out_Of_Range,
			measured = measured,
			limit    = limit,
			message  = "torus requires finite 0 < r_minor < r_major <= 1e6 mm; origin and outer radius must stay within +/-4e6 mm",
		}
	}
	fid := ir.document_add_feature(doc, label, .Torus, {r_major, r_minor, origin[0], origin[1], origin[2], 0})
	solid_init(&s, fid, allocator)
	s.bmin = bmin
	s.bmax = bmax
	ir.document_record_provenance(doc, fid, .Created, .Body, s.body_id, nil, ir.ROLE_BODY)

	append(&s.surfaces, Surface{kind = .Torus, origin = origin, z_dir = {0, 0, 1}, radius = r_major, radius_minor = r_minor})
	face_id := ir.derive_entity_id(fid, ir.ROLE_SIDE_WALL, 0, 0)
	append(&s.faces, Face{id = face_id, role = ir.ROLE_SIDE_WALL, surf_idx = 0, outward = true})
	ir.document_record_provenance(doc, fid, .Created, .Face, face_id, nil, ir.ROLE_SIDE_WALL)
	return s, {}
}

circle_segments_for_chord :: proc(radius, chordal_mm: f64) -> int {
	// Non-finite inputs must never reach int(ceil(...)); NaN here would be undefined-cast UB.
	if !prim_finite(radius) || !prim_finite(chordal_mm) || radius <= 0 || chordal_mm <= 0 {
		return 16
	}
	// A tolerance wider than the radius cannot bound the sagitta; the floor of 12 segments applies.
	if chordal_mm >= radius {
		return 12
	}
	ratio := clamp(1.0 - chordal_mm / radius, -1.0, 1.0)
	theta := 2.0 * math.acos(ratio)
	if !(theta > 1e-4) {
		return PRIMITIVE_MAX_SEGMENTS
	}
	return clamp(int(math.ceil(2.0 * math.PI / theta)), 12, PRIMITIVE_MAX_SEGMENTS)
}

// Analytic mass properties for single-primitive solids (multi-feature CSG uses exact B-rep/tessellated integration).
solid_analytic_mass_props :: proc(s: ^Solid) -> Mass_Properties {
	if !prim_bbox_f32_ok(s.bmin, s.bmax) {
		// Malformed/oversized solid: report topology counts only rather than propagating NaN/Inf.
		return Mass_Properties{
			face_count   = len(s.faces),
			edge_count   = len(s.edges),
			vertex_count = len(s.vertices),
		}
	}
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

	// A NaN/Inf/non-positive tolerance would otherwise be cast into a segment count.
	chord := chordal_mm
	if !prim_finite(chord) || chord <= 0 {
		chord = 0.05
	}
	// f32 coordinate-range guard: refuse to emit non-finite tessellation coordinates.
	if !prim_bbox_f32_ok(s.bmin, s.bmax) {
		return mesh.mesh_from_triangles(tris[:], allocator, false)
	}

	// Box fast path.
	if len(s.surfaces) == 6 && s.surfaces[0].kind == .Plane {
		reserve(&tris, 12)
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
			// A non-positive height would emit degenerate caps/apex fans, and an oversized radius
			// or origin would lose f32 resolution; reject both instead of appending bad triangles.
			if !prim_dim_ok(h) || !prim_nonneg_dim_ok(rb) || !prim_nonneg_dim_ok(rt) || !prim_origin_ok(o) {
				continue
			}
			segs := circle_segments_for_chord(max(rb, rt), chord)
			cap_bot := rb > 0
			cap_top := rt > 0
			if !cap_bot && !cap_top {
				continue
			}
			// Exact triangle budget: caps (0/1/2 fans) + 1 side fan or 2 side quads per segment.
			cap_count := 0
			if cap_bot {
				cap_count += 1
			}
			if cap_top {
				cap_count += 1
			}
			side_tris := 2
			if cap_bot != cap_top {
				side_tris = 1
			}
			reserve(&tris, segs * (cap_count + side_tris))

			// Hoisted trig table: one sin/cos per segment instead of four per segment.
			cos_t := make([]f64, segs, context.temp_allocator)
			sin_t := make([]f64, segs, context.temp_allocator)
			defer delete(cos_t, context.temp_allocator)
			defer delete(sin_t, context.temp_allocator)
			for k in 0 ..< segs {
				ang := 2.0 * math.PI * f64(k) / f64(segs)
				cos_t[k] = math.cos(ang)
				sin_t[k] = math.sin(ang)
			}

			c_bot := [3]f32{f32(o[0]), f32(o[1]), f32(o[2])}
			c_top := [3]f32{f32(o[0]), f32(o[1]), f32(o[2] + h)}
			for i in 0 ..< segs {
				j := (i + 1) % segs
				c0, s0 := cos_t[i], sin_t[i]
				c1, s1 := cos_t[j], sin_t[j]
				b0 := [3]f32{f32(o[0] + rb * c0), f32(o[1] + rb * s0), f32(o[2])}
				b1 := [3]f32{f32(o[0] + rb * c1), f32(o[1] + rb * s1), f32(o[2])}
				t0 := [3]f32{f32(o[0] + rt * c0), f32(o[1] + rt * s0), f32(o[2] + h)}
				t1 := [3]f32{f32(o[0] + rt * c1), f32(o[1] + rt * s1), f32(o[2] + h)}
				if cap_bot {
					append(&tris, [3][3]f32{c_bot, b1, b0})
				}
				if cap_top {
					append(&tris, [3][3]f32{c_top, t0, t1})
				}
				if cap_bot && cap_top {
					append(&tris, [3][3]f32{b0, b1, t1})
					append(&tris, [3][3]f32{b0, t1, t0})
				} else if cap_bot {
					// rt == 0: apex fan closes the top without a degenerate cap.
					append(&tris, [3][3]f32{b0, b1, c_top})
				} else {
					// rb == 0: apex fan closes the bottom.
					append(&tris, [3][3]f32{c_bot, t1, t0})
				}
			}
			return mesh.mesh_from_triangles(tris[:], allocator, true)

		case .Sphere:
			r := surf.radius; o := surf.origin
			if !prim_dim_ok(r) || !prim_origin_ok(o) {
				continue
			}
			slices := circle_segments_for_chord(r, chord)
			stacks := max(8, slices / 2)
			rings := stacks + 1
			reserve(&tris, stacks * slices * 2)

			// Hoisted ring tables: trig evaluated O(stacks + slices) instead of O(stacks*slices*4).
			cphi := make([]f64, rings, context.temp_allocator)
			sphi := make([]f64, rings, context.temp_allocator)
			cth := make([]f64, slices, context.temp_allocator)
			sth := make([]f64, slices, context.temp_allocator)
			defer delete(cphi, context.temp_allocator)
			defer delete(sphi, context.temp_allocator)
			defer delete(cth, context.temp_allocator)
			defer delete(sth, context.temp_allocator)
			for k in 0 ..< rings {
				phi := math.PI * f64(k) / f64(stacks)
				sphi[k] = math.sin(phi)
				cphi[k] = math.cos(phi)
			}
			for k in 0 ..< slices {
				th := 2.0 * math.PI * f64(k) / f64(slices)
				cth[k] = math.cos(th)
				sth[k] = math.sin(th)
			}

			for st in 0 ..< stacks {
				sp0, cp0 := sphi[st], cphi[st]
				sp1, cp1 := sphi[st + 1], cphi[st + 1]
				z0 := f32(o[2] + r * cp0)
				z1 := f32(o[2] + r * cp1)
				r0 := r * sp0
				r1 := r * sp1
				for sl in 0 ..< slices {
					sl1 := (sl + 1) % slices
					ca, sa := cth[sl], sth[sl]
					cb, sb := cth[sl1], sth[sl1]
					a := [3]f32{f32(o[0] + r0 * ca), f32(o[1] + r0 * sa), z0}
					b := [3]f32{f32(o[0] + r0 * cb), f32(o[1] + r0 * sb), z0}
					c := [3]f32{f32(o[0] + r1 * cb), f32(o[1] + r1 * sb), z1}
					d := [3]f32{f32(o[0] + r1 * ca), f32(o[1] + r1 * sa), z1}
					// Pole rows collapse to a fan: skip the degenerate half instead of emitting it.
					if st > 0 {
						append(&tris, [3][3]f32{a, d, b})
					}
					if st < stacks - 1 {
						append(&tris, [3][3]f32{d, c, b})
					}
				}
			}
			return mesh.mesh_from_triangles(tris[:], allocator, true)

		case .Torus:
			R := surf.radius; r := surf.radius_minor; o := surf.origin
			if !prim_dim_ok(R) || !prim_dim_ok(r) || !(r < R) || !prim_origin_ok(o) {
				continue
			}
			major_n := circle_segments_for_chord(R + r, chord)
			minor_n := circle_segments_for_chord(r, chord)
			reserve(&tris, major_n * minor_n * 2)

			// Hoisted major/minor trig tables (one sin/cos per ring, zero per quad).
			cmaj := make([]f64, major_n, context.temp_allocator)
			smaj := make([]f64, major_n, context.temp_allocator)
			rr := make([]f64, minor_n, context.temp_allocator) // R + r*cos(v): radial offset
			zr := make([]f64, minor_n, context.temp_allocator) // r*sin(v): axial offset
			defer delete(cmaj, context.temp_allocator)
			defer delete(smaj, context.temp_allocator)
			defer delete(rr, context.temp_allocator)
			defer delete(zr, context.temp_allocator)
			for i in 0 ..< major_n {
				u := 2.0 * math.PI * f64(i) / f64(major_n)
				cmaj[i] = math.cos(u)
				smaj[i] = math.sin(u)
			}
			for k in 0 ..< minor_n {
				v := 2.0 * math.PI * f64(k) / f64(minor_n)
				rr[k] = R + r * math.cos(v)
				zr[k] = r * math.sin(v)
			}

			// k (minor) outer / i (major) inner: the ring radii are invariant across the major
			// sweep, so the four radial products are computed once per minor ring (4*major_n
			// multiplies) instead of once per quad corner (8 per quad, i.e. 8*major_n per ring).
			xa := make([]f64, major_n, context.temp_allocator)
			ya := make([]f64, major_n, context.temp_allocator)
			xl := make([]f64, major_n, context.temp_allocator)
			yl := make([]f64, major_n, context.temp_allocator)
			defer delete(xa, context.temp_allocator)
			defer delete(ya, context.temp_allocator)
			defer delete(xl, context.temp_allocator)
			defer delete(yl, context.temp_allocator)

			for k in 0 ..< minor_n {
				l := (k + 1) % minor_n
				rad_a, rad_l := rr[k], rr[l]
				z_a, z_l := zr[k], zr[l]
				for i in 0 ..< major_n {
					xa[i] = rad_a * cmaj[i]
					ya[i] = rad_a * smaj[i]
					xl[i] = rad_l * cmaj[i]
					yl[i] = rad_l * smaj[i]
				}
				for i in 0 ..< major_n {
					j := (i + 1) % major_n
					a := [3]f32{f32(o[0] + xa[i]), f32(o[1] + ya[i]), f32(o[2] + z_a)}
					b := [3]f32{f32(o[0] + xa[j]), f32(o[1] + ya[j]), f32(o[2] + z_a)}
					c := [3]f32{f32(o[0] + xl[j]), f32(o[1] + yl[j]), f32(o[2] + z_l)}
					d := [3]f32{f32(o[0] + xl[i]), f32(o[1] + yl[i]), f32(o[2] + z_l)}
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
