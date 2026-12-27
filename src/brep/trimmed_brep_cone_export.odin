package brep

import "core:math"
import "core:strings"

// Role:   Analytic cone / frustum -> ISO 10303-21 AP242 exporter (tbcx_* series).
// Wiring: export_analytic_cone_step -> export_analytic_frustum_step -> tbcx_begin_document, one
//         CONICAL_SURFACE ADVANCED_FACE carrying the seam-slit lateral face, PLANE disk caps sharing
//         the rim EDGE_CURVEs -> tbcx_closed_shell / tbcx_manifold_solid_brep -> tbcx_end_document.
// Note:   The step_ab_* and tbrep_step_* entity writers in the sibling exporters are
//         `@(private = "file")`, so this file carries its own direct mirror built on the package-wide
//         step_ap242_* preamble/REAL/escaping helpers. Any change to an emitted entity shape must be
//         applied to every copy so the hwcad:step_p21 + step_brep parsers keep agreeing.

// Initial builder reserve; the builder grows on demand, so this only avoids the first reallocations.
TBCX_STEP_BYTES :: 8192

// Shortest radius / height this writer treats as distinguishable from the degenerate case.
TBCX_STEP_EPS :: 1.0e-12

// Part name used when the caller passes an empty one; an empty identifier is rejected by readers.
TBCX_STEP_DEFAULT_NAME :: "hw_cad_cone"

// A cone's axis is fixed to +Z with the reference direction along +X: the entry points take a centre
// and a height only, so the frame needs no normalisation and stays bit-stable.
TBCX_STEP_AXIS :: [3]f64{0, 0, 1}
TBCX_STEP_REF :: [3]f64{1, 0, 0}

// ---- Public entry points ----------------------------------------------------------------

// Serializes an analytic cone or frustum into an AP242 MANIFOLD_SOLID_BREP: the lateral
// CONICAL_SURFACE face plus the planar disk caps. `r_bottom` is the radius at `base_center`, `r_top`
// the radius `height` further along +Z; `r_top == 0` emits a pointed cone (two faces, the second a
// bottom cap) while two positive radii emit three faces. Returns ("", false) — with nothing left
// behind on `allocator` — for non-finite input, a non-positive height, a negative radius, or two zero
// radii, because a partial document would silently read back non-watertight.
export_analytic_frustum_step :: proc(
	name: string,
	base_center: [3]f64,
	r_bottom: f64,
	r_top: f64,
	height: f64,
	allocator := context.allocator,
) -> (step: string, ok: bool) {
	if !tbcx_step_finite3(base_center) || !tbcx_step_finite(r_bottom) ||
	   !tbcx_step_finite(r_top) || !tbcx_step_finite(height) {
		return "", false
	}
	// A non-positive height has no solid above the base, and a height this small would divide the
	// semi-angle by ~0, so both are rejected instead of emitting a degenerate cone.
	if !(height > TBCX_STEP_EPS) {
		return "", false
	}
	if r_bottom < 0 || r_top < 0 {
		return "", false
	}
	// Two zero radii collapse the solid onto its axis: there is no surface left to emit.
	if !(r_bottom > TBCX_STEP_EPS) && !(r_top > TBCX_STEP_EPS) {
		return "", false
	}

	// ISO 10303-21 requires CONICAL_SURFACE semi_angle > 0, so orient the cone placement from
	// the narrow end toward the wide end regardless of which side sits at z = base_center.z.
	base := base_center
	top := [3]f64{base_center[0], base_center[1], base_center[2] + height}
	r_lo := r_bottom
	r_hi := r_top
	axis_up := TBCX_STEP_AXIS
	if !(r_bottom > TBCX_STEP_EPS) {
		base = top
		top = base_center
		r_lo = r_top
		r_hi = r_bottom
		axis_up = [3]f64{0, 0, -1}
	}
	if !tbcx_step_finite3(base) || !tbcx_step_finite3(top) || !(r_lo > TBCX_STEP_EPS) {
		return "", false
	}

	// Cone surface frame: placed at the narrow end with positive semi_angle opening toward the wide end.
	cone_origin := top if r_hi < r_lo else base
	cone_axis := [3]f64{-axis_up[0], -axis_up[1], -axis_up[2]} if r_hi < r_lo else axis_up
	cone_r := min(r_lo, r_hi)
	semi_angle := math.atan2(math.abs(r_hi - r_lo), height)
	if !tbcx_step_finite(semi_angle) || !(semi_angle > 0) || !(semi_angle < math.PI * 0.5) {
		return "", false
	}

	part := tbcx_step_part_name(name)

	sb := strings.builder_make_len_cap(0, TBCX_STEP_BYTES, allocator)
	next_id := u32(0)
	if !tbcx_step_begin_document(&sb, part, &next_id) {
		strings.builder_destroy(&sb)
		return "", false
	}

	// Seam point of the bottom rim: the reference direction is +X, so the slit sits on the +X side on
	// every emitted curve and stays consistent between the lateral face and both caps.
	seam_bottom := [3]f64{base[0] + r_lo, base[1], base[2]}
	if !tbcx_step_finite3(seam_bottom) {
		strings.builder_destroy(&sb)
		return "", false
	}

	v_bottom := tbcx_step_vertex_point(&sb, &next_id, seam_bottom)
	circle_bottom := tbcx_step_circle_curve(&sb, &next_id, base, TBCX_STEP_AXIS, TBCX_STEP_REF, r_lo)
	// Both rims are closed edges: EDGE_CURVE(start = end) is the ISO form for a full circle.
	edge_bottom := tbcx_step_edge_curve(&sb, &next_id, v_bottom, v_bottom, circle_bottom, true)

	face_ids: [3]u32
	face_count := 0

	if r_hi > TBCX_STEP_EPS {
		// ---- Frustum: lateral CONICAL_SURFACE + two PLANE disk caps ----
		seam_top := [3]f64{top[0] + r_hi, top[1], top[2]}
		if !tbcx_step_finite3(seam_top) {
			strings.builder_destroy(&sb)
			return "", false
		}
		v_top := tbcx_step_vertex_point(&sb, &next_id, seam_top)
		circle_top := tbcx_step_circle_curve(&sb, &next_id, top, TBCX_STEP_AXIS, TBCX_STEP_REF, r_hi)
		line_seam := tbcx_step_line_curve(&sb, &next_id, seam_bottom, seam_top)
		edge_top := tbcx_step_edge_curve(&sb, &next_id, v_top, v_top, circle_top, true)
		edge_seam := tbcx_step_edge_curve(&sb, &next_id, v_bottom, v_top, line_seam, true)

		// Bottom rim forward, up the seam, top rim reversed, back down the seam: visiting the seam from
		// both ends is what makes the unwrapped (u, v) loop continuous over a full turn.
		oe_bottom_fwd := tbcx_step_oriented_edge(&sb, &next_id, edge_bottom, true)
		oe_seam_up := tbcx_step_oriented_edge(&sb, &next_id, edge_seam, true)
		oe_top_rev := tbcx_step_oriented_edge(&sb, &next_id, edge_top, false)
		oe_seam_down := tbcx_step_oriented_edge(&sb, &next_id, edge_seam, false)
		lateral_edges := [4]u32{oe_bottom_fwd, oe_seam_up, oe_top_rev, oe_seam_down}
		lateral_loop := tbcx_step_edge_loop(&sb, &next_id, lateral_edges[:])
		lateral_surface := tbcx_step_conical_surface(&sb, &next_id, cone_origin, cone_axis, TBCX_STEP_REF, cone_r, semi_angle)
		lateral_bounds := [1]u32{tbcx_step_face_bound(&sb, &next_id, lateral_loop, true, true)}
		face_ids[face_count] = tbcx_step_advanced_face(&sb, &next_id, lateral_surface, lateral_bounds[:], true)
		face_count += 1

		// Bottom cap: same rim EDGE_CURVE, traversed the other way, so the bottom circle is used exactly
		// twice across the shell.
		neg_axis := [3]f64{-axis_up[0], -axis_up[1], -axis_up[2]}
		oe_bottom_rev := tbcx_step_oriented_edge(&sb, &next_id, edge_bottom, false)
		bottom_edges := [1]u32{oe_bottom_rev}
		bottom_loop := tbcx_step_edge_loop(&sb, &next_id, bottom_edges[:])
		bottom_surface := tbcx_step_plane_surface(&sb, &next_id, base, neg_axis, TBCX_STEP_REF)
		bottom_bounds := [1]u32{tbcx_step_face_bound(&sb, &next_id, bottom_loop, true, true)}
		face_ids[face_count] = tbcx_step_advanced_face(&sb, &next_id, bottom_surface, bottom_bounds[:], true)
		face_count += 1

		// Top cap: the top rim forward.
		oe_top_fwd := tbcx_step_oriented_edge(&sb, &next_id, edge_top, true)
		top_edges := [1]u32{oe_top_fwd}
		top_loop := tbcx_step_edge_loop(&sb, &next_id, top_edges[:])
		top_surface := tbcx_step_plane_surface(&sb, &next_id, top, axis_up, TBCX_STEP_REF)
		top_bounds := [1]u32{tbcx_step_face_bound(&sb, &next_id, top_loop, true, true)}
		face_ids[face_count] = tbcx_step_advanced_face(&sb, &next_id, top_surface, top_bounds[:], true)
		face_count += 1
	} else {
		// ---- Pointed cone: lateral CONICAL_SURFACE to an apex VERTEX_POINT + bottom PLANE cap ----
		apex := tbcx_step_vertex_point(&sb, &next_id, top)
		line_seam := tbcx_step_line_curve(&sb, &next_id, seam_bottom, top)
		edge_seam := tbcx_step_edge_curve(&sb, &next_id, v_bottom, apex, line_seam, true)

		// The seam is walked up to the apex and straight back so the loop stays vertex-closed at the
		// degenerate tip, matching the in-tree step_mesh cone reader convention.
		oe_bottom_fwd := tbcx_step_oriented_edge(&sb, &next_id, edge_bottom, true)
		oe_bottom_rev := tbcx_step_oriented_edge(&sb, &next_id, edge_bottom, false)
		oe_seam_up := tbcx_step_oriented_edge(&sb, &next_id, edge_seam, true)
		oe_seam_down := tbcx_step_oriented_edge(&sb, &next_id, edge_seam, false)
		lateral_edges := [3]u32{oe_bottom_fwd, oe_seam_up, oe_seam_down}
		lateral_loop := tbcx_step_edge_loop(&sb, &next_id, lateral_edges[:])
		lateral_surface := tbcx_step_conical_surface(&sb, &next_id, cone_origin, cone_axis, TBCX_STEP_REF, cone_r, semi_angle)
		lateral_bounds := [1]u32{tbcx_step_face_bound(&sb, &next_id, lateral_loop, true, true)}
		face_ids[face_count] = tbcx_step_advanced_face(&sb, &next_id, lateral_surface, lateral_bounds[:], true)
		face_count += 1

		neg_axis := [3]f64{-axis_up[0], -axis_up[1], -axis_up[2]}
		bottom_edges := [1]u32{oe_bottom_rev}
		bottom_loop := tbcx_step_edge_loop(&sb, &next_id, bottom_edges[:])
		bottom_surface := tbcx_step_plane_surface(&sb, &next_id, base, neg_axis, TBCX_STEP_REF)
		bottom_bounds := [1]u32{tbcx_step_face_bound(&sb, &next_id, bottom_loop, true, true)}
		face_ids[face_count] = tbcx_step_advanced_face(&sb, &next_id, bottom_surface, bottom_bounds[:], true)
		face_count += 1
	}

	shell := tbcx_step_closed_shell(&sb, &next_id, face_ids[:face_count])
	brep := tbcx_step_manifold_solid_brep(&sb, &next_id, part, shell)
	items := [1]u32{brep}
	tbcx_step_end_document(&sb, &next_id, part, items[:])

	return strings.to_string(sb), true
}

// Thin wrapper: a full cone is the frustum whose top radius is zero. The requested apex may point
// either way, so the frustum entry point owns the wide-end normalization.
export_analytic_cone_step :: proc(
	name: string,
	base_center: [3]f64,
	radius: f64,
	height: f64,
	allocator := context.allocator,
) -> (step: string, ok: bool) {
	return export_analytic_frustum_step(name, base_center, radius, 0, height, allocator)
}

// ---- Validation helpers -----------------------------------------------------------------

@(private = "file")
tbcx_step_finite :: #force_inline proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x)
}

@(private = "file")
tbcx_step_finite3 :: #force_inline proc(p: [3]f64) -> bool {
	return tbcx_step_finite(p[0]) && tbcx_step_finite(p[1]) && tbcx_step_finite(p[2])
}

// Part name used for PRODUCT / MANIFOLD_SOLID_BREP.
@(private = "file")
tbcx_step_part_name :: proc(name: string) -> string {
	return name if len(name) > 0 else TBCX_STEP_DEFAULT_NAME
}

// ---- Geometry entity writers ------------------------------------------------------------

@(private = "file")
tbcx_step_cartesian_point :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CARTESIAN_POINT('',")
	step_ap242_write_vec3(sb, p)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbcx_step_direction :: proc(sb: ^strings.Builder, next_id: ^u32, d: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "DIRECTION('',")
	step_ap242_write_vec3(sb, d)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbcx_step_axis2_placement :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
) -> u32 {
	o := tbcx_step_cartesian_point(sb, next_id, origin)
	z := tbcx_step_direction(sb, next_id, axis)
	x := tbcx_step_direction(sb, next_id, ref_dir)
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
tbcx_step_vertex_point :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	cp := tbcx_step_cartesian_point(sb, next_id, p)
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
tbcx_step_circle_curve :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	center: [3]f64,
	normal: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
) -> u32 {
	ax := tbcx_step_axis2_placement(sb, next_id, center, normal, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CIRCLE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, radius)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = LINE('',#point,#VECTOR('',#dir,length));` — the bounded seam segment between p0 and p1.
@(private = "file")
tbcx_step_line_curve :: proc(sb: ^strings.Builder, next_id: ^u32, p0: [3]f64, p1: [3]f64) -> u32 {
	d := [3]f64{p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]}
	l := math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
	// A zero-length LINE carries no direction; fall back to +X so the record stays well-formed. The
	// entry points reject non-finite geometry and a non-positive height, so this only guards the
	// unit division itself.
	unit := [3]f64{1, 0, 0}
	if l > 0 && !math.is_inf(l) {
		unit = [3]f64{d[0] / l, d[1] / l, d[2] / l}
	}
	cp := tbcx_step_cartesian_point(sb, next_id, p0)
	dir := tbcx_step_direction(sb, next_id, unit)
	vec := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "VECTOR('',")
	step_ap242_write_ref(sb, dir)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, l)
	strings.write_string(sb, ");\n")
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "LINE('',")
	step_ap242_write_ref(sb, cp)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, vec)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = PLANE('',#axis2_placement);`
@(private = "file")
tbcx_step_plane_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
) -> u32 {
	ax := tbcx_step_axis2_placement(sb, next_id, origin, axis, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PLANE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = CONICAL_SURFACE('',#axis2_placement,radius,semi_angle);` — `radius` is the radius at the
// frame origin and `semi_angle` the half-angle between the axis and the generators (signed, so a
// narrowing cone carries a negative angle).
@(private = "file")
tbcx_step_conical_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
	semi_angle: f64,
) -> u32 {
	ax := tbcx_step_axis2_placement(sb, next_id, origin, axis, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CONICAL_SURFACE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, radius)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, semi_angle)
	strings.write_string(sb, ");\n")
	return id
}

// ---- Topology entity writers ------------------------------------------------------------

// Writes a `.T.` / `.F.` LOGICAL value.
@(private = "file")
tbcx_step_write_bool :: proc(sb: ^strings.Builder, v: bool) {
	strings.write_string(sb, ".T." if v else ".F.")
}

// Writes `(#a,#b,...)`.
@(private = "file")
tbcx_step_write_ref_list :: proc(sb: ^strings.Builder, ids: []u32) {
	strings.write_byte(sb, '(')
	for id, i in ids {
		if i > 0 {
			strings.write_byte(sb, ',')
		}
		step_ap242_write_ref(sb, id)
	}
	strings.write_byte(sb, ')')
}

// `#id = EDGE_CURVE('',#v_start,#v_end,#curve,.S.);`
@(private = "file")
tbcx_step_edge_curve :: proc(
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
	tbcx_step_write_bool(sb, same_sense)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = ORIENTED_EDGE('',*,*,#edge,.S.);` — the derived `*` vertex slots are exactly the shape
// face_loops.odin's zero-allocation ORIENTED_EDGE scanner accepts in place.
@(private = "file")
tbcx_step_oriented_edge :: proc(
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
	tbcx_step_write_bool(sb, orientation)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = EDGE_LOOP('',(#oe,...));`
@(private = "file")
tbcx_step_edge_loop :: proc(sb: ^strings.Builder, next_id: ^u32, oriented_edges: []u32) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "EDGE_LOOP('',")
	tbcx_step_write_ref_list(sb, oriented_edges)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = FACE_OUTER_BOUND('',#loop,.S.);` or `#id = FACE_BOUND('',#loop,.S.);`
@(private = "file")
tbcx_step_face_bound :: proc(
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
	tbcx_step_write_bool(sb, orientation)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = ADVANCED_FACE('',(#bound,...),#surface,.S.);`
@(private = "file")
tbcx_step_advanced_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	surface: u32,
	bounds: []u32,
	same_sense: bool,
) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "ADVANCED_FACE('',")
	tbcx_step_write_ref_list(sb, bounds)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, surface)
	strings.write_byte(sb, ',')
	tbcx_step_write_bool(sb, same_sense)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = CLOSED_SHELL('',(#face,...));`
@(private = "file")
tbcx_step_closed_shell :: proc(sb: ^strings.Builder, next_id: ^u32, faces: []u32) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CLOSED_SHELL('',")
	tbcx_step_write_ref_list(sb, faces)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = MANIFOLD_SOLID_BREP('name',#shell);`
@(private = "file")
tbcx_step_manifold_solid_brep :: proc(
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
tbcx_step_begin_document :: proc(sb: ^strings.Builder, part: string, next_id: ^u32) -> bool {
	strings.write_string(sb, "ISO-10303-21;\n")
	strings.write_string(sb, "HEADER;\n")
	strings.write_string(sb, "FILE_DESCRIPTION(('hw_cad AP242 analytic cone'),'2;1');\n")
	strings.write_string(sb, "FILE_NAME(")
	strings.write_byte(sb, '\'')
	step_ap242_write_escaped_body(sb, part)
	strings.write_string(sb, ".step'")
	strings.write_byte(sb, ',')
	step_ap242_write_escaped(sb, STEP_AP242_TIMESTAMP)
	strings.write_string(sb, ",(''),(''),'hw_cad','hw_cad_step_cone_export','');\n")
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
tbcx_step_end_document :: proc(sb: ^strings.Builder, next_id: ^u32, part: string, items: []u32) {
	rep := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "SHAPE_REPRESENTATION(")
	step_ap242_write_escaped(sb, part)
	strings.write_byte(sb, ',')
	tbcx_step_write_ref_list(sb, items)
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
