package brep

import "core:math"
import "core:strings"
import ir "hwcad:ir"
import "hwcad:step_brep"

// Role:   Analytic ring torus -> trimmed B-Rep face / closed solid + ISO 10303-21 AP242 exporter
//         (tbt_* series).
// Wiring: tbrep_add_torus_face / tbrep_make_torus -> TBRep_Solid with one `.Analytic` `.Torus` face
//         over the full [0, 2*pi] x [0, 2*pi] UV domain; export_analytic_torus_step ->
//         tbt_step_begin_document, one TOROIDAL_SURFACE ADVANCED_FACE whose single boundary is the
//         minor circle at u = 0 -> tbt_step_closed_shell / tbt_step_manifold_solid_brep ->
//         tbt_step_end_document.
// Note:   The writers in the sibling exporters are `@(private = "file")`, so this file carries its
//         own direct mirror built on the package-wide step_ap242_* preamble / REAL / escaping
//         helpers. Any change to an emitted entity shape must be applied to every copy so the
//         hwcad:step_p21 + step_brep parsers keep agreeing.

// Initial builder reserve; the builder grows on demand, so this only avoids the first reallocations.
TBT_STEP_BYTES :: 8192

// Shortest radius this writer treats as distinguishable from the degenerate case.
TBT_STEP_EPS :: 1.0e-12

// Part name used when the caller passes an empty one; an empty identifier is rejected by readers.
TBT_STEP_DEFAULT_NAME :: "hw_cad_torus"

// The torus surface frame is canonical: axis along +Z, parameter-0 direction along +X, so the
// emitted AXIS2_PLACEMENT_3D needs no normalisation and stays bit-stable.
TBT_STEP_AXIS :: [3]f64{0, 0, 1}
TBT_STEP_REF :: [3]f64{1, 0, 0}

// The u = 0 minor circle lies in the plane spanned by the +X radius and the +Z axis, so its plane
// normal is +Y -- the shape `step_mesh.odin` Special case 2b expects for a torus face.
TBT_STEP_MINOR_NORMAL :: [3]f64{0, 1, 0}

// ---- Validation helpers -----------------------------------------------------------------

@(private = "file")
tbt_finite :: #force_inline proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbt_finite3 :: #force_inline proc(p: [3]f64) -> bool {
	return tbt_finite(p[0]) && tbt_finite(p[1]) && tbt_finite(p[2])
}

// A ring torus needs 0 < minor_r < major_r: at minor_r == major_r the ring closes onto its own axis
// (horn torus) and beyond it self-intersects, so neither is a valid face of a solid.
@(private = "file")
tbt_torus_radii_ok :: #force_inline proc(major_r, minor_r: f64) -> bool {
	if !tbt_finite(major_r) || !tbt_finite(minor_r) {
		return false
	}
	return major_r > 0 && minor_r > TBT_STEP_EPS * max(1.0, major_r) && minor_r < major_r
}

@(private = "file")
tbt_dot3 :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
tbt_cross3 :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

@(private = "file")
tbt_norm3 :: proc(v: [3]f64) -> (u: [3]f64, ok: bool) {
	if !tbt_finite3(v) {
		return {}, false
	}
	l := math.sqrt(tbt_dot3(v, v))
	if !(l > TBT_STEP_EPS) || !tbt_finite(l) {
		return {}, false
	}
	return [3]f64{v[0] / l, v[1] / l, v[2] / l}, true
}

// Orthonormal frame from the caller's x / axis directions; the reference direction is
// Gram-Schmidt orthogonalized against the axis so a slightly sheared input still yields a frame the
// surface evaluator accepts.
@(private = "file")
tbt_make_frame :: proc(origin, x_dir, axis_dir: [3]f64) -> (f: step_brep.Axis2_Placement_3D, ok: bool) {
	if !tbt_finite3(origin) {
		return {}, false
	}
	zn, zok := tbt_norm3(axis_dir)
	if !zok {
		return {}, false
	}
	xn_raw, xok := tbt_norm3(x_dir)
	if !xok {
		return {}, false
	}
	proj := tbt_dot3(xn_raw, zn)
	xo := [3]f64{xn_raw[0] - proj * zn[0], xn_raw[1] - proj * zn[1], xn_raw[2] - proj * zn[2]}
	xn, xok2 := tbt_norm3(xo)
	if !xok2 {
		return {}, false
	}
	yn := tbt_cross3(zn, xn)
	return step_brep.Axis2_Placement_3D{origin = origin, z_dir = zn, x_dir = xn, y_dir = yn}, true
}

// ---- Public model entry points ----------------------------------------------------------

// Appends one closed analytic ring-torus face over the whole [0, 2*pi] x [0, 2*pi] parameter square.
// Returns false -- without touching `s` -- for a nil solid, a non-finite centre, a non-finite or
// parallel x_dir / axis_dir frame, or radii that leave the ring-torus domain (major_r <= 0,
// minor_r <= 0, minor_r >= major_r).
tbrep_add_torus_face :: proc(
	s: ^TBRep_Solid,
	center: [3]f64,
	x_dir: [3]f64,
	axis_dir: [3]f64,
	major_r: f64,
	minor_r: f64,
	same_sense := true,
	id: ir.Entity_Id = 0,
) -> bool {
	if s == nil || !tbt_finite3(center) || !tbt_torus_radii_ok(major_r, minor_r) {
		return false
	}
	frame, frame_ok := tbt_make_frame(center, x_dir, axis_dir)
	if !frame_ok {
		return false
	}
	alloc := s.allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	u_span := 2.0 * math.PI
	v_span := 2.0 * math.PI
	rect := make([][2]f64, 4, alloc)
	rect[0] = {0, 0}
	rect[1] = {u_span, 0}
	rect[2] = {u_span, v_span}
	rect[3] = {0, v_span}
	face_id := id
	if face_id == 0 {
		face_id = ir.Entity_Id(ir.hash64_mix(u64(len(s.faces)) ~ ir.hash64_string(s.name)))
	}
	loops := make([]TBRep_Loop, 1, alloc)
	loops[0] = TBRep_Loop{
		uv_pts    = rect,
		is_outer  = true,
		entity_id = ir.Entity_Id(ir.hash64_mix(u64(face_id) ~ 0x501)),
	}
	append(&s.faces, TBRep_Face{
		id          = face_id,
		surf_kind   = .Analytic,
		analytic    = step_brep.Analytic_Surface{kind = .Torus, frame = frame, radius = major_r, radius_minor = minor_r},
		nurbs_index = -1,
		same_sense  = same_sense,
		loops       = loops,
		u_min       = 0,
		u_max       = u_span,
		v_min       = 0,
		v_max       = v_span,
	})
	return true
}

// Builds a closed one-face analytic torus: the only face is the full ring surface, so no trim loops
// beyond the parameter square are needed.
tbrep_make_torus :: proc(
	name: string,
	center: [3]f64,
	major_r: f64,
	minor_r: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbt_finite3(center) || !tbt_torus_radii_ok(major_r, minor_r) {
		return {}, false
	}
	tbrep_init(&s, name, allocator)
	if !tbrep_add_torus_face(&s, center, TBT_STEP_REF, TBT_STEP_AXIS, major_r, minor_r) {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// Classic torus volume, 2 * pi^2 * R * r^2 (0 for invalid/spindle radii).
tbrep_torus_volume :: proc(major_r, minor_r: f64) -> f64 {
	if !tbt_torus_radii_ok(major_r, minor_r) {
		return 0
	}
	return 2.0 * math.PI * math.PI * major_r * minor_r * minor_r
}

// Classic torus surface area, 4 * pi^2 * R * r (0 for invalid/spindle radii).
tbrep_torus_area :: proc(major_r, minor_r: f64) -> f64 {
	if !tbt_torus_radii_ok(major_r, minor_r) {
		return 0
	}
	return 4.0 * math.PI * math.PI * major_r * minor_r
}

// ---- Public exporter --------------------------------------------------------------------

// Serializes an analytic ring torus into an AP242 MANIFOLD_SOLID_BREP with a single
// TOROIDAL_SURFACE face. `major_r` is the ring radius measured from `center` and `minor_r` the tube
// radius; the surface frame is the canonical +Z axis / +X reference. Returns ("", false) -- with
// nothing left behind on `allocator` -- for a non-finite centre, a non-positive radius, or
// `major_r <= minor_r`, because a partial or self-intersecting document would read back
// non-watertight.
export_analytic_torus_step :: proc(
	name: string,
	center: [3]f64,
	major_r: f64,
	minor_r: f64,
	allocator := context.allocator,
) -> (step: string, ok: bool) {
	if !tbt_finite3(center) || !tbt_torus_radii_ok(major_r, minor_r) {
		return "", false
	}
	// Seam vertex: parameter 0 of the u = 0 minor circle is centre + (R + r) * +X.
	seam := [3]f64{center[0] + major_r + minor_r, center[1], center[2]}
	// The u = 0 minor circle is centred on the ring at (cx + R, cy, cz).
	ring_center := [3]f64{center[0] + major_r, center[1], center[2]}
	if !tbt_finite3(seam) || !tbt_finite3(ring_center) {
		return "", false
	}
	// A tube this thin would round to the ring centre and lose the circle's identity.
	if !(minor_r > TBT_STEP_EPS) {
		return "", false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	part := tbt_step_part_name(name)

	sb := strings.builder_make_len_cap(0, TBT_STEP_BYTES, alloc)
	next_id := u32(0)
	if !tbt_step_begin_document(&sb, part, &next_id) {
		strings.builder_destroy(&sb)
		return "", false
	}

	torus := tbt_step_toroidal_surface(&sb, &next_id, center, TBT_STEP_AXIS, TBT_STEP_REF, major_r, minor_r)

	vertex := tbt_step_vertex_point(&sb, &next_id, seam)
	// EDGE_CURVE(start = end) is the ISO form for a full circle.
	circle := tbt_step_circle_curve(&sb, &next_id, ring_center, TBT_STEP_MINOR_NORMAL, TBT_STEP_REF, minor_r)
	edge := tbt_step_edge_curve(&sb, &next_id, vertex, vertex, circle, true)

	// Manifold seam-slit loop: traverse the minor circle forward and back so the
	// CLOSED_SHELL edge has multiplicity 2 (matching export_analytic_sphere_step).
	seam_edges := [2]u32{
		tbt_step_oriented_edge(&sb, &next_id, edge, true),
		tbt_step_oriented_edge(&sb, &next_id, edge, false),
	}
	face_loop := tbt_step_edge_loop(&sb, &next_id, seam_edges[:])
	bounds := [1]u32{tbt_step_face_bound(&sb, &next_id, face_loop, true, true)}
	face := tbt_step_advanced_face(&sb, &next_id, torus, bounds[:], true)

	faces := [1]u32{face}
	shell := tbt_step_closed_shell(&sb, &next_id, faces[:])
	brep := tbt_step_manifold_solid_brep(&sb, &next_id, part, shell)
	items := [1]u32{brep}
	tbt_step_end_document(&sb, &next_id, part, items[:])

	return strings.to_string(sb), true
}

// ---- STEP writer helpers (mirrors of the sibling exporters) ------------------------------

@(private = "file")
tbt_step_part_name :: proc(name: string) -> string {
	return name if len(name) > 0 else TBT_STEP_DEFAULT_NAME
}

// Writes a `.T.` / `.F.` LOGICAL value.
@(private = "file")
tbt_step_write_bool :: proc(sb: ^strings.Builder, v: bool) {
	strings.write_string(sb, ".T." if v else ".F.")
}

// Writes `(#a,#b,...)`.
@(private = "file")
tbt_step_write_ref_list :: proc(sb: ^strings.Builder, ids: []u32) {
	strings.write_byte(sb, '(')
	for id, i in ids {
		if i > 0 {
			strings.write_byte(sb, ',')
		}
		step_ap242_write_ref(sb, id)
	}
	strings.write_byte(sb, ')')
}

@(private = "file")
tbt_step_cartesian_point :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CARTESIAN_POINT('',")
	step_ap242_write_vec3(sb, p)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbt_step_direction :: proc(sb: ^strings.Builder, next_id: ^u32, d: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "DIRECTION('',")
	step_ap242_write_vec3(sb, d)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbt_step_axis2_placement :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
) -> u32 {
	o := tbt_step_cartesian_point(sb, next_id, origin)
	z := tbt_step_direction(sb, next_id, axis)
	x := tbt_step_direction(sb, next_id, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "AXIS2_PLACEMENT_3D('',")
	step_ap242_write_ref(sb, o)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, z)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, x)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbt_step_vertex_point :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	cp := tbt_step_cartesian_point(sb, next_id, p)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "VERTEX_POINT('',")
	step_ap242_write_ref(sb, cp)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = CIRCLE('',#axis2_placement,radius);`. `normal` is the circle plane normal and `ref_dir` the
// direction of parameter 0, i.e. the point `center + radius * ref_dir`.
@(private = "file")
tbt_step_circle_curve :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	center: [3]f64,
	normal: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
) -> u32 {
	ax := tbt_step_axis2_placement(sb, next_id, center, normal, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CIRCLE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, radius)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = TOROIDAL_SURFACE('',#axis2_placement,major_radius,minor_radius);`
@(private = "file")
tbt_step_toroidal_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
	major_r: f64,
	minor_r: f64,
) -> u32 {
	ax := tbt_step_axis2_placement(sb, next_id, origin, axis, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "TOROIDAL_SURFACE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, major_r)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, minor_r)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = EDGE_CURVE('',#v_start,#v_end,#curve,.S.);`
@(private = "file")
tbt_step_edge_curve :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	v_start: u32,
	v_end: u32,
	curve: u32,
	same_sense: bool,
) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "EDGE_CURVE('',")
	step_ap242_write_ref(sb, v_start)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, v_end)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, curve)
	strings.write_byte(sb, ',')
	tbt_step_write_bool(sb, same_sense)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = ORIENTED_EDGE('',*,*,#edge,.S.);` — the derived `*` vertex slots are exactly the shape
// face_loops.odin's zero-allocation ORIENTED_EDGE scanner accepts in place.
@(private = "file")
tbt_step_oriented_edge :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	edge: u32,
	orientation: bool,
) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "ORIENTED_EDGE('',*,*,")
	step_ap242_write_ref(sb, edge)
	strings.write_byte(sb, ',')
	tbt_step_write_bool(sb, orientation)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = EDGE_LOOP('',(#oe,...));`
@(private = "file")
tbt_step_edge_loop :: proc(sb: ^strings.Builder, next_id: ^u32, oriented_edges: []u32) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "EDGE_LOOP('',")
	tbt_step_write_ref_list(sb, oriented_edges)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = FACE_OUTER_BOUND('',#loop,.S.);` or `#id = FACE_BOUND('',#loop,.S.);`
@(private = "file")
tbt_step_face_bound :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	loop: u32,
	is_outer: bool,
	orientation: bool,
) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "FACE_OUTER_BOUND(''," if is_outer else "FACE_BOUND('',")
	step_ap242_write_ref(sb, loop)
	strings.write_byte(sb, ',')
	tbt_step_write_bool(sb, orientation)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = ADVANCED_FACE('',(#bound,...),#surface,.S.);`
@(private = "file")
tbt_step_advanced_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	surface: u32,
	bounds: []u32,
	same_sense: bool,
) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "ADVANCED_FACE('',")
	tbt_step_write_ref_list(sb, bounds)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, surface)
	strings.write_byte(sb, ',')
	tbt_step_write_bool(sb, same_sense)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = CLOSED_SHELL('',(#face,...));`
@(private = "file")
tbt_step_closed_shell :: proc(sb: ^strings.Builder, next_id: ^u32, faces: []u32) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CLOSED_SHELL('',")
	tbt_step_write_ref_list(sb, faces)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = MANIFOLD_SOLID_BREP('name',#shell);`
@(private = "file")
tbt_step_manifold_solid_brep :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	name: string,
	shell: u32,
) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "MANIFOLD_SOLID_BREP(")
	step_ap242_write_escaped(sb, name)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, shell)
	strings.write_string(sb, ");\n")
	return id
}

// ---- Document framing -------------------------------------------------------------------

// ISO-10303-21 header + the shared AP242 product/unit preamble, leaving next_id at the first geometry
// id. Returns false when the preamble block's fixed weight drifted, which turns into a visible failed
// export instead of an overlapping id range.
@(private = "file")
tbt_step_begin_document :: proc(sb: ^strings.Builder, part: string, next_id: ^u32) -> bool {
	strings.write_string(sb, "ISO-10303-21;\n")
	strings.write_string(sb, "HEADER;\n")
	strings.write_string(sb, "FILE_DESCRIPTION(('hw_cad AP242 analytic torus'),'2;1');\n")
	strings.write_string(sb, "FILE_NAME(")
	strings.write_byte(sb, '\'')
	step_ap242_write_escaped_body(sb, part)
	strings.write_string(sb, ".step'")
	strings.write_byte(sb, ',')
	step_ap242_write_escaped(sb, STEP_AP242_TIMESTAMP)
	strings.write_string(sb, ",(''),(''),'hw_cad','hw_cad_step_torus_export','');\n")
	strings.write_string(sb, "FILE_SCHEMA(('")
	strings.write_string(sb, STEP_AP242_SCHEMA)
	strings.write_string(sb, "'));\n")
	strings.write_string(sb, "ENDSEC;\n")
	strings.write_string(sb, "DATA;\n")
	return step_ap242_write_preamble(sb, part, next_id)
}

// SHAPE_REPRESENTATION / SHAPE_DEFINITION_REPRESENTATION around the already-written geometric items,
// then the DATA section closes. Without the representation the solid exists but no product shape
// points at it, so CAD readers would import an empty part.
@(private = "file")
tbt_step_end_document :: proc(sb: ^strings.Builder, next_id: ^u32, part: string, items: []u32) {
	rep := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "SHAPE_REPRESENTATION(")
	step_ap242_write_escaped(sb, part)
	strings.write_byte(sb, ',')
	tbt_step_write_ref_list(sb, items)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, STEP_AP242_GEOMETRIC_CONTEXT_ID)
	strings.write_string(sb, ");\n")

	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "SHAPE_DEFINITION_REPRESENTATION(")
	step_ap242_write_ref(sb, STEP_AP242_PRODUCT_DEFINITION_SHAPE_ID)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, rep)
	strings.write_string(sb, ");\n")

	strings.write_string(sb, "ENDSEC;\n")
	strings.write_string(sb, "END-ISO-10303-21;\n")
}
