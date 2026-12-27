package brep

import ir "hwcad:ir"

// Role: Arena-backed analytic B-rep topology and geometry pools with deterministic Entity_Id provenance.
// Wiring: Core solid representation for Phase 2 primitives, CSG, tessellation, and STEP round-trip.

Surface_Kind :: enum u8 {
	Plane,
	Cylinder,
	Cone,
	Sphere,
	Torus,
}

Surface :: struct {
	kind:         Surface_Kind,
	origin:       [3]f64,
	z_dir:        [3]f64,
	radius:       f64, // Cylinder, Cone (bottom), Sphere, Torus (major)
	radius_top:   f64, // Cone (top; 0 for apex)
	radius_minor: f64, // Torus (minor)
	height:       f64, // Cylinder, Cone
}

Face :: struct {
	id:       ir.Entity_Id,
	role:     u16,
	surf_idx: u32,
	outward:  bool,
}

Edge :: struct {
	id: ir.Entity_Id,
	v0: u32,
	v1: u32,
}

Vertex :: struct {
	id:  ir.Entity_Id,
	pos: [3]f64,
}

Solid :: struct {
	feature_id: ir.Feature_Id,
	body_id:    ir.Entity_Id,
	surfaces:   [dynamic]Surface,
	faces:      [dynamic]Face,
	edges:      [dynamic]Edge,
	vertices:   [dynamic]Vertex,
	bmin:       [3]f64,
	bmax:       [3]f64,
	allocator:  type_of(context.allocator),
}

Mass_Properties :: struct {
	volume_mm3:       f64,
	surface_area_mm2: f64,
	centroid:         [3]f64,
	bmin:             [3]f64,
	bmax:             [3]f64,
	face_count:       int,
	edge_count:       int,
	vertex_count:     int,
	euler_chi:        int, // V - E + F (2 for closed genus-0 solid)
}

solid_init :: proc(s: ^Solid, feature_id: ir.Feature_Id, allocator := context.allocator) {
	s^ = Solid{
		feature_id = feature_id,
		body_id    = ir.derive_entity_id(feature_id, ir.ROLE_BODY, 0, 0),
		surfaces   = make([dynamic]Surface, allocator),
		faces      = make([dynamic]Face, allocator),
		edges      = make([dynamic]Edge, allocator),
		vertices   = make([dynamic]Vertex, allocator),
		allocator  = allocator,
	}
}

solid_destroy :: proc(s: ^Solid) {
	if s.allocator.procedure == nil {
		return
	}
	delete(s.surfaces)
	delete(s.faces)
	delete(s.edges)
	delete(s.vertices)
	s^ = {}
}
