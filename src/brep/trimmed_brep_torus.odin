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
	if !step_ab_begin_document(&sb, part, &next_id, "hw_cad AP242 analytic torus", "hw_cad_step_torus_export") {
		strings.builder_destroy(&sb)
		return "", false
	}

	torus := tbt_step_toroidal_surface(&sb, &next_id, center, TBT_STEP_AXIS, TBT_STEP_REF, major_r, minor_r)

	vertex := step_ab_vertex_point(&sb, &next_id, seam)
	// EDGE_CURVE(start = end) is the ISO form for a full circle.
	circle := step_ab_circle_curve(&sb, &next_id, ring_center, TBT_STEP_MINOR_NORMAL, TBT_STEP_REF, minor_r)
	edge := step_ab_edge_curve(&sb, &next_id, vertex, vertex, circle, true)

	// Manifold seam-slit loop: traverse the minor circle forward and back so the
	// CLOSED_SHELL edge has multiplicity 2 (matching export_analytic_sphere_step).
	seam_edges := [2]u32{
		step_ab_oriented_edge(&sb, &next_id, edge, true),
		step_ab_oriented_edge(&sb, &next_id, edge, false),
	}
	face_loop := step_ab_edge_loop(&sb, &next_id, seam_edges[:])
	bounds := [1]u32{step_ab_face_bound(&sb, &next_id, face_loop, true, true)}
	face := step_ab_advanced_face(&sb, &next_id, torus, bounds[:], true)

	faces := [1]u32{face}
	shell := step_ab_closed_shell(&sb, &next_id, faces[:])
	brep := step_ab_manifold_solid_brep(&sb, &next_id, part, shell)
	items := [1]u32{brep}
	step_ab_end_document(&sb, &next_id, part, items[:])

	return strings.to_string(sb), true
}

// ---- STEP writer helpers (reuses shared step_ab_* writers in step_brep_export.odin) -----

@(private = "file")
tbt_step_part_name :: proc(name: string) -> string {
	return name if len(name) > 0 else TBT_STEP_DEFAULT_NAME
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
	ax := step_ab_axis2_placement(sb, next_id, origin, axis, ref_dir)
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
