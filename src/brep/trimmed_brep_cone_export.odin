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
	if !step_ab_begin_document(&sb, part, &next_id, "hw_cad AP242 analytic cone", "hw_cad_step_cone_export") {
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

	v_bottom := step_ab_vertex_point(&sb, &next_id, seam_bottom)
	circle_bottom := step_ab_circle_curve(&sb, &next_id, base, TBCX_STEP_AXIS, TBCX_STEP_REF, r_lo)
	// Both rims are closed edges: EDGE_CURVE(start = end) is the ISO form for a full circle.
	edge_bottom := step_ab_edge_curve(&sb, &next_id, v_bottom, v_bottom, circle_bottom, true)

	face_ids: [3]u32
	face_count := 0

	if r_hi > TBCX_STEP_EPS {
		// ---- Frustum: lateral CONICAL_SURFACE + two PLANE disk caps ----
		seam_top := [3]f64{top[0] + r_hi, top[1], top[2]}
		if !tbcx_step_finite3(seam_top) {
			strings.builder_destroy(&sb)
			return "", false
		}
		v_top := step_ab_vertex_point(&sb, &next_id, seam_top)
		circle_top := step_ab_circle_curve(&sb, &next_id, top, TBCX_STEP_AXIS, TBCX_STEP_REF, r_hi)
		line_seam := step_ab_line_curve(&sb, &next_id, seam_bottom, seam_top)
		edge_top := step_ab_edge_curve(&sb, &next_id, v_top, v_top, circle_top, true)
		edge_seam := step_ab_edge_curve(&sb, &next_id, v_bottom, v_top, line_seam, true)

		// Bottom rim forward, up the seam, top rim reversed, back down the seam: visiting the seam from
		// both ends is what makes the unwrapped (u, v) loop continuous over a full turn.
		oe_bottom_fwd := step_ab_oriented_edge(&sb, &next_id, edge_bottom, true)
		oe_seam_up := step_ab_oriented_edge(&sb, &next_id, edge_seam, true)
		oe_top_rev := step_ab_oriented_edge(&sb, &next_id, edge_top, false)
		oe_seam_down := step_ab_oriented_edge(&sb, &next_id, edge_seam, false)
		lateral_edges := [4]u32{oe_bottom_fwd, oe_seam_up, oe_top_rev, oe_seam_down}
		lateral_loop := step_ab_edge_loop(&sb, &next_id, lateral_edges[:])
		lateral_surface := tbcx_step_conical_surface(&sb, &next_id, cone_origin, cone_axis, TBCX_STEP_REF, cone_r, semi_angle)
		lateral_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, lateral_loop, true, true)}
		face_ids[face_count] = step_ab_advanced_face(&sb, &next_id, lateral_surface, lateral_bounds[:], true)
		face_count += 1

		// Bottom cap: same rim EDGE_CURVE, traversed the other way, so the bottom circle is used exactly
		// twice across the shell.
		neg_axis := [3]f64{-axis_up[0], -axis_up[1], -axis_up[2]}
		oe_bottom_rev := step_ab_oriented_edge(&sb, &next_id, edge_bottom, false)
		bottom_edges := [1]u32{oe_bottom_rev}
		bottom_loop := step_ab_edge_loop(&sb, &next_id, bottom_edges[:])
		bottom_surface := step_ab_plane_surface(&sb, &next_id, base, neg_axis, TBCX_STEP_REF)
		bottom_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, bottom_loop, true, true)}
		face_ids[face_count] = step_ab_advanced_face(&sb, &next_id, bottom_surface, bottom_bounds[:], true)
		face_count += 1

		// Top cap: the top rim forward.
		oe_top_fwd := step_ab_oriented_edge(&sb, &next_id, edge_top, true)
		top_edges := [1]u32{oe_top_fwd}
		top_loop := step_ab_edge_loop(&sb, &next_id, top_edges[:])
		top_surface := step_ab_plane_surface(&sb, &next_id, top, axis_up, TBCX_STEP_REF)
		top_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, top_loop, true, true)}
		face_ids[face_count] = step_ab_advanced_face(&sb, &next_id, top_surface, top_bounds[:], true)
		face_count += 1
	} else {
		// ---- Pointed cone: lateral CONICAL_SURFACE to an apex VERTEX_POINT + bottom PLANE cap ----
		apex := step_ab_vertex_point(&sb, &next_id, top)
		line_seam := step_ab_line_curve(&sb, &next_id, seam_bottom, top)
		edge_seam := step_ab_edge_curve(&sb, &next_id, v_bottom, apex, line_seam, true)

		// The seam is walked up to the apex and straight back so the loop stays vertex-closed at the
		// degenerate tip, matching the in-tree step_mesh cone reader convention.
		oe_bottom_fwd := step_ab_oriented_edge(&sb, &next_id, edge_bottom, true)
		oe_bottom_rev := step_ab_oriented_edge(&sb, &next_id, edge_bottom, false)
		oe_seam_up := step_ab_oriented_edge(&sb, &next_id, edge_seam, true)
		oe_seam_down := step_ab_oriented_edge(&sb, &next_id, edge_seam, false)
		lateral_edges := [3]u32{oe_bottom_fwd, oe_seam_up, oe_seam_down}
		lateral_loop := step_ab_edge_loop(&sb, &next_id, lateral_edges[:])
		lateral_surface := tbcx_step_conical_surface(&sb, &next_id, cone_origin, cone_axis, TBCX_STEP_REF, cone_r, semi_angle)
		lateral_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, lateral_loop, true, true)}
		face_ids[face_count] = step_ab_advanced_face(&sb, &next_id, lateral_surface, lateral_bounds[:], true)
		face_count += 1

		neg_axis := [3]f64{-axis_up[0], -axis_up[1], -axis_up[2]}
		bottom_edges := [1]u32{oe_bottom_rev}
		bottom_loop := step_ab_edge_loop(&sb, &next_id, bottom_edges[:])
		bottom_surface := step_ab_plane_surface(&sb, &next_id, base, neg_axis, TBCX_STEP_REF)
		bottom_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, bottom_loop, true, true)}
		face_ids[face_count] = step_ab_advanced_face(&sb, &next_id, bottom_surface, bottom_bounds[:], true)
		face_count += 1
	}

	shell := step_ab_closed_shell(&sb, &next_id, face_ids[:face_count])
	brep := step_ab_manifold_solid_brep(&sb, &next_id, part, shell)
	items := [1]u32{brep}
	step_ab_end_document(&sb, &next_id, part, items[:])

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

// ---- Conical surface writer (unique to cone exporter; reuses shared step_ab_* writers) -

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
	ax := step_ab_axis2_placement(sb, next_id, origin, axis, ref_dir)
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
