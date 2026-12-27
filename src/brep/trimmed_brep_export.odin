package brep

import "core:math"
import "core:mem"
import "core:strings"

// Role:   Trimmed B-Rep -> ISO 10303-21 AP242 exporter (tbrep_* series).
// Wiring: export_tbrep_solid_step walks TBRep_Solid.faces and emits one ADVANCED_FACE per analytic
//         face (PLANE from the face frame + UV trim loops, CYLINDRICAL_SURFACE and SPHERICAL_SURFACE
//         as the full seam-slit loops), wraps them in CLOSED_SHELL / MANIFOLD_SOLID_BREP and frames
//         the document with the shared AP242 preamble, so brep.tessellate_step_file round-trips the
//         solid with 0 skipped faces. write_tbrep_step_file is the atomic-file wrapper.
// Note:   The step_ab_* entity writers in step_brep_export.odin are `@(private = "file")`, so they
//         cannot be linked from a second file in the same package. This file therefore carries a
//         byte-identical local mirror of those writers (tbrep_step_* below) built on the *package
//         wide* step_ap242_* preamble/REAL/escaping helpers: any change to the emitted entity shapes
//         must be applied to both copies so the parsers in hwcad:step_p21 + step_brep keep agreeing.

// Initial builder reserve. The builder grows on demand, so this only avoids the first reallocations
// on the common one-or-two-face solid.
TBREP_STEP_BYTES :: 16384

// A cylinder lateral face is exported as the full seam-slit loop, which is only the same surface for
// a complete turn; anything tighter is a trimmed patch this writer cannot represent yet.
TBREP_STEP_U_SPAN_TOL :: 1.0e-6

TBREP_STEP_TWO_PI :: 2.0 * math.PI

// Two consecutive trim-loop vertices closer than this are the same corner after the UV->3D map, so
// the duplicate is dropped instead of becoming a zero-length LINE edge.
TBREP_STEP_DUP_EPS :: 1.0e-9

// Shortest axis / reference direction this writer will normalise.
TBREP_STEP_AXIS_EPS :: 1.0e-12

// ---- Public entry points ----------------------------------------------------------------

// Serializes an analytic TBRep_Solid (Plane / Cylinder / Sphere faces) into a lossless AP242
// MANIFOLD_SOLID_BREP document. Returns ("", false) — with nothing left behind on `allocator` — when
// the solid is nil/empty, carries a NURBS or Cone/Torus face, or holds non-finite geometry, because a
// partially written document would silently drop faces and read back non-watertight.
export_tbrep_solid_step :: proc(s: ^TBRep_Solid, allocator := context.allocator) -> (step: string, ok: bool) {
	if s == nil || len(s.faces) == 0 {
		return "", false
	}
	name := tbrep_step_part_name(s.name)

	// Every per-loop / per-face id list is pure scratch: nothing but the returned document may live on
	// `allocator`, so the temporaries come from a call-local arena that dies on return.
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena)
	defer mem.dynamic_arena_destroy(&arena)
	scratch := mem.dynamic_arena_allocator(&arena)

	// Size the builder from face/loop complexity so large solids avoid repeated
	// reallocations while tiny solids stay compact.
	total_corners := 0
	for &face in s.faces {
		for lp in face.loops {
			total_corners += len(lp.uv_pts)
		}
	}
	init_cap := max(4096, 1024 + len(s.faces)*512 + total_corners*320)
	sb := strings.builder_make_len_cap(0, init_cap, allocator)
	next_id := u32(0)
	if !tbrep_step_begin_document(&sb, name, &next_id) {
		strings.builder_destroy(&sb)
		return "", false
	}

	face_ids := make([dynamic]u32, 0, len(s.faces), scratch)
	defer delete(face_ids)
	for &face in s.faces {
		id, face_ok := tbrep_step_emit_face(&sb, &next_id, &face, scratch)
		if !face_ok {
			strings.builder_destroy(&sb)
			return "", false
		}
		append(&face_ids, id)
	}

	shell := tbrep_step_closed_shell(&sb, &next_id, face_ids[:])
	brep := tbrep_step_manifold_solid_brep(&sb, &next_id, name, shell)
	items := [1]u32{brep}
	tbrep_step_end_document(&sb, &next_id, name, items[:])

	return strings.to_string(sb), true
}

// Exports `s` and writes it to `path` atomically (temp file + rename), so a crash or a full disk never
// leaves a truncated .step behind. `err` names the failing step instead of returning a bare code.
write_tbrep_step_file :: proc(s: ^TBRep_Solid, path: string, allocator := context.allocator) -> (err: string, ok: bool) {
	content, enc_ok := export_tbrep_solid_step(s, allocator)
	if !enc_ok {
		return "tbrep_step_export: encoder rejected the trimmed B-rep solid (nil/empty, NURBS face, or non-finite geometry)", false
	}
	defer delete(content, allocator)
	return write_analytic_step_file(path, content)
}

// ---- Face dispatch ----------------------------------------------------------------------

// Emits one ADVANCED_FACE (plus every entity it references) for `face`.
@(private = "file")
tbrep_step_emit_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	face: ^TBRep_Face,
	scratch: mem.Allocator,
) -> (id: u32, ok: bool) {
	if face == nil {
		return 0, false
	}
	// A NURBS patch has no analytic surface record to hang this face on: refuse the whole solid
	// rather than emit a face that silently loses its geometry.
	if face.surf_kind != .Analytic {
		return 0, false
	}
	if !tbrep_step_finite3(face.analytic.frame.origin) {
		return 0, false
	}
	switch face.analytic.kind {
	case .Plane:
		return tbrep_step_emit_plane_face(sb, next_id, face, scratch)
	case .Cylinder:
		return tbrep_step_emit_cylinder_face(sb, next_id, face)
	case .Sphere:
		return tbrep_step_emit_sphere_face(sb, next_id, face)
	case .Cone, .Torus:
		return 0, false
	}
	return 0, false
}

// ---- Plane faces ------------------------------------------------------------------------

// Plane face: every TBRep_Loop's uv_pts are mapped onto 3D with
// `frame.origin + u*frame.x_dir + v*frame.y_dir` and closed with LINE edges. The `is_outer` loop
// becomes the FACE_OUTER_BOUND (face_loops.odin keys the face interior off it) and the rest become
// FACE_BOUND holes.
@(private = "file")
tbrep_step_emit_plane_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	face: ^TBRep_Face,
	scratch: mem.Allocator,
) -> (id: u32, ok: bool) {
	frame := face.analytic.frame
	if !tbrep_step_finite3(frame.origin) ||
	   !tbrep_step_finite3(frame.x_dir) ||
	   !tbrep_step_finite3(frame.y_dir) ||
	   !tbrep_step_finite3(frame.z_dir) {
		return 0, false
	}
	normal, n_ok := tbrep_step_unit(frame.z_dir)
	if !n_ok {
		return 0, false
	}
	ref, r_ok := tbrep_step_unit(frame.x_dir)
	if !r_ok {
		return 0, false
	}
	y_unit, y_ok := tbrep_step_unit(frame.y_dir)
	if !y_ok {
		return 0, false
	}

	// A loop flagged is_outer wins; with no flag at all the first loop is the outer one, which is what
	// every hole-aware tessellator assumes.
	outer_index := -1
	for loop, i in face.loops {
		if loop.is_outer {
			outer_index = i
			break
		}
	}
	if outer_index < 0 && len(face.loops) > 0 {
		outer_index = 0
	}

	bounds := make([dynamic]u32, 0, len(face.loops), scratch)
	defer delete(bounds)
	if outer_index >= 0 {
		loop_id, loop_ok := tbrep_step_emit_planar_loop(
			sb,
			next_id,
			frame.origin,
			ref,
			y_unit,
			&face.loops[outer_index],
			scratch,
		)
		if !loop_ok {
			return 0, false
		}
		append(&bounds, tbrep_step_face_bound(sb, next_id, loop_id, true, true))
	}
	for _, i in face.loops {
		if i == outer_index {
			continue
		}
		loop_id, loop_ok := tbrep_step_emit_planar_loop(
			sb,
			next_id,
			frame.origin,
			ref,
			y_unit,
			&face.loops[i],
			scratch,
		)
		if !loop_ok {
			return 0, false
		}
		append(&bounds, tbrep_step_face_bound(sb, next_id, loop_id, false, true))
	}
	if len(bounds) == 0 {
		return 0, false
	}

	surface := tbrep_step_plane_surface(sb, next_id, frame.origin, normal, ref)
	return tbrep_step_advanced_face(sb, next_id, surface, bounds[:], face.same_sense), true
}

// Closed LINE polygon in the plane spanned by `x_dir` / `y_dir`. Vertices are shared between the
// wrapping edge pair, so the loop closes on the same VERTEX_POINT it started from.
@(private = "file")
tbrep_step_emit_planar_loop :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	x_dir: [3]f64,
	y_dir: [3]f64,
	loop: ^TBRep_Loop,
	scratch: mem.Allocator,
) -> (id: u32, ok: bool) {
	if loop == nil {
		return 0, false
	}
	pts := make([dynamic][3]f64, 0, len(loop.uv_pts), scratch)
	defer delete(pts)
	uv_clean := make([dynamic][2]f64, 0, len(loop.uv_pts), scratch)
	defer delete(uv_clean)
	// Scale dedupe epsilon to printed %.9g resolution so near-identical corners
	// do not survive dedupe and then serialize as zero-length LINE edges.
	max_coord := max(math.abs(origin[0]), max(math.abs(origin[1]), math.abs(origin[2])))
	for uv in loop.uv_pts {
		if !tbrep_step_finite2(uv) {
			return 0, false
		}
		p := [3]f64 {
			origin[0] + uv[0] * x_dir[0] + uv[1] * y_dir[0],
			origin[1] + uv[0] * x_dir[1] + uv[1] * y_dir[1],
			origin[2] + uv[0] * x_dir[2] + uv[1] * y_dir[2],
		}
		if !tbrep_step_finite3(p) {
			return 0, false
		}
		max_coord = max(max_coord, max(math.abs(p[0]), max(math.abs(p[1]), math.abs(p[2]))))
		dup_eps := max(TBREP_STEP_DUP_EPS, 1.0e-7 * max_coord)
		if len(pts) > 0 {
			prev := pts[len(pts) - 1]
			dx, dy, dz := p[0] - prev[0], p[1] - prev[1], p[2] - prev[2]
			if dx*dx + dy*dy + dz*dz <= dup_eps*dup_eps {
				continue
			}
		}
		append(&pts, p)
		append(&uv_clean, uv)
	}
	dup_eps := max(TBREP_STEP_DUP_EPS, 1.0e-7 * max_coord)
	for len(pts) > 1 {
		a, b := pts[0], pts[len(pts) - 1]
		dx, dy, dz := a[0] - b[0], a[1] - b[1], a[2] - b[2]
		if dx*dx + dy*dy + dz*dz <= dup_eps*dup_eps {
			pop(&pts)
			pop(&uv_clean)
		} else {
			break
		}
	}
	if len(pts) < 3 {
		return 0, false
	}
	// Reject collinear / zero-area loops so invalid degenerate faces fail closed.
	twice_area := 0.0
	for i in 0 ..< len(uv_clean) {
		j := (i + 1) % len(uv_clean)
		twice_area += uv_clean[i][0]*uv_clean[j][1] - uv_clean[j][0]*uv_clean[i][1]
	}
	if math.abs(twice_area) <= dup_eps*dup_eps {
		return 0, false
	}

	verts := make([dynamic]u32, 0, len(pts), scratch)
	defer delete(verts)
	for p in pts {
		append(&verts, tbrep_step_vertex_point(sb, next_id, p))
	}
	o_edges := make([dynamic]u32, 0, len(pts), scratch)
	defer delete(o_edges)
	for i in 0 ..< len(pts) {
		j := (i + 1) % len(pts)
		curve := tbrep_step_line_curve(sb, next_id, pts[i], pts[j])
		edge := tbrep_step_edge_curve(sb, next_id, verts[i], verts[j], curve, true)
		append(&o_edges, tbrep_step_oriented_edge(sb, next_id, edge, true))
	}
	return tbrep_step_edge_loop(sb, next_id, o_edges[:]), true
}

// ---- Cylinder faces ---------------------------------------------------------------------

// Full seam-slit lateral CYLINDRICAL_SURFACE face: the bottom and top rims are closed CIRCLE edges
// and one vertical LINE seam is walked forward and then reversed, which is exactly the loop
// export_analytic_cylinder_step emits and the region the curved tessellator fills with its interior
// grid. The trim extents are honoured through v_min / v_max; a partial turn is refused.
@(private = "file")
tbrep_step_emit_cylinder_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	face: ^TBRep_Face,
) -> (id: u32, ok: bool) {
	surf := &face.analytic
	radius := surf.radius
	if !tbrep_step_positive(radius) {
		return 0, false
	}
	axis, a_ok := tbrep_step_unit(surf.frame.z_dir)
	if !a_ok {
		return 0, false
	}
	ref, r_ok := tbrep_step_ortho_unit(surf.frame.x_dir, axis)
	if !r_ok {
		return 0, false
	}
	// Refuse cylinders with inner/hole trim loops: this writer only emits the
	// unperforated seam-slit cylinder surface.
	if len(face.loops) != 1 || !face.loops[0].is_outer {
		return 0, false
	}
	u_span := face.u_max - face.u_min
	if !tbrep_step_finite(u_span) || math.abs(u_span - TBREP_STEP_TWO_PI) > TBREP_STEP_U_SPAN_TOL {
		return 0, false
	}
	height := face.v_max - face.v_min
	if !tbrep_step_positive(height) {
		return 0, false
	}

	base := [3]f64 {
		surf.frame.origin[0] + face.v_min * axis[0],
		surf.frame.origin[1] + face.v_min * axis[1],
		surf.frame.origin[2] + face.v_min * axis[2],
	}
	top := [3]f64 {
		base[0] + height * axis[0],
		base[1] + height * axis[1],
		base[2] + height * axis[2],
	}
	seam_bottom := [3]f64 {
		base[0] + radius * ref[0],
		base[1] + radius * ref[1],
		base[2] + radius * ref[2],
	}
	seam_top := [3]f64 {
		top[0] + radius * ref[0],
		top[1] + radius * ref[1],
		top[2] + radius * ref[2],
	}
	if !tbrep_step_finite3(base) || !tbrep_step_finite3(top) ||
	   !tbrep_step_finite3(seam_bottom) || !tbrep_step_finite3(seam_top) {
		return 0, false
	}

	v_bottom := tbrep_step_vertex_point(sb, next_id, seam_bottom)
	v_top := tbrep_step_vertex_point(sb, next_id, seam_top)
	// Both rims are closed edges: EDGE_CURVE(start = end) is the ISO form for a full circle.
	circle_bottom := tbrep_step_circle_curve(sb, next_id, base, axis, ref, radius)
	circle_top := tbrep_step_circle_curve(sb, next_id, top, axis, ref, radius)
	line_seam := tbrep_step_line_curve(sb, next_id, seam_bottom, seam_top)
	edge_bottom := tbrep_step_edge_curve(sb, next_id, v_bottom, v_bottom, circle_bottom, true)
	edge_top := tbrep_step_edge_curve(sb, next_id, v_top, v_top, circle_top, true)
	edge_seam := tbrep_step_edge_curve(sb, next_id, v_bottom, v_top, line_seam, true)

	// Bottom rim forward, up the seam, top rim reversed, back down the seam: visiting the seam from
	// both ends is what makes the unwrapped (u, v) loop continuous over a full turn.
	lateral_edges := [4]u32 {
		tbrep_step_oriented_edge(sb, next_id, edge_bottom, true),
		tbrep_step_oriented_edge(sb, next_id, edge_seam, true),
		tbrep_step_oriented_edge(sb, next_id, edge_top, false),
		tbrep_step_oriented_edge(sb, next_id, edge_seam, false),
	}
	lateral_loop := tbrep_step_edge_loop(sb, next_id, lateral_edges[:])
	lateral_surface := tbrep_step_cylindrical_surface(sb, next_id, base, axis, ref, radius)
	lateral_bounds := [1]u32{tbrep_step_face_bound(sb, next_id, lateral_loop, true, true)}
	return tbrep_step_advanced_face(sb, next_id, lateral_surface, lateral_bounds[:], face.same_sense), true
}

// ---- Sphere faces -----------------------------------------------------------------------

// Full-sphere SPHERICAL_SURFACE face bounded by one pole-to-pole meridian seam-slit loop: a single
// great-circle EDGE_CURVE walked north->south and then reversed. That loop projects to the constant-u
// pole-to-pole segment face_loops.odin reports, and the full-sphere grid branch of the curved
// tessellator reconstructs the whole closed ball.
@(private = "file")
tbrep_step_emit_sphere_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	face: ^TBRep_Face,
) -> (id: u32, ok: bool) {
	surf := &face.analytic
	center := surf.frame.origin
	radius := surf.radius
	if !tbrep_step_finite3(center) || !tbrep_step_positive(radius) {
		return 0, false
	}
	// Refuse partial/trimmed spheres: the seam-slit writer always emits a full ball.
	u_span := face.u_max - face.u_min
	if !tbrep_step_finite(u_span) || math.abs(u_span - TBREP_STEP_TWO_PI) > TBREP_STEP_U_SPAN_TOL {
		return 0, false
	}
	if !tbrep_step_finite(face.v_min) || !tbrep_step_finite(face.v_max) ||
	   math.abs(face.v_min + math.PI*0.5) > TBREP_STEP_U_SPAN_TOL ||
	   math.abs(face.v_max - math.PI*0.5) > TBREP_STEP_U_SPAN_TOL {
		return 0, false
	}
	if len(face.loops) > 1 || (len(face.loops) == 1 && !face.loops[0].is_outer) {
		return 0, false
	}
	axis, a_ok := tbrep_step_unit(surf.frame.z_dir)
	if !a_ok {
		return 0, false
	}
	// The meridian plane contains the sphere axis, so its normal is perpendicular to the axis and its
	// reference direction is that axis itself: parameter 0 is the north pole, parameter pi the south.
	meridian_normal, m_ok := tbrep_step_ortho_unit(surf.frame.x_dir, axis)
	if !m_ok {
		return 0, false
	}
	north := [3]f64 {
		center[0] + radius * axis[0],
		center[1] + radius * axis[1],
		center[2] + radius * axis[2],
	}
	south := [3]f64 {
		center[0] - radius * axis[0],
		center[1] - radius * axis[1],
		center[2] - radius * axis[2],
	}
	if !tbrep_step_finite3(north) || !tbrep_step_finite3(south) {
		return 0, false
	}

	v_north := tbrep_step_vertex_point(sb, next_id, north)
	v_south := tbrep_step_vertex_point(sb, next_id, south)
	meridian := tbrep_step_circle_curve(sb, next_id, center, meridian_normal, axis, radius)
	edge_seam := tbrep_step_edge_curve(sb, next_id, v_north, v_south, meridian, true)

	// Seam slit: down the meridian, then straight back up along the same curve.
	seam_edges := [2]u32 {
		tbrep_step_oriented_edge(sb, next_id, edge_seam, true),
		tbrep_step_oriented_edge(sb, next_id, edge_seam, false),
	}
	seam_loop := tbrep_step_edge_loop(sb, next_id, seam_edges[:])
	surface := tbrep_step_spherical_surface(sb, next_id, center, axis, meridian_normal, radius)
	bounds := [1]u32{tbrep_step_face_bound(sb, next_id, seam_loop, true, true)}
	return tbrep_step_advanced_face(sb, next_id, surface, bounds[:], face.same_sense), true
}

// ---- Numeric guards ---------------------------------------------------------------------

@(private = "file")
tbrep_step_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbrep_step_finite2 :: proc(p: [2]f64) -> bool {
	return tbrep_step_finite(p[0]) && tbrep_step_finite(p[1])
}

@(private = "file")
tbrep_step_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_step_finite(p[0]) && tbrep_step_finite(p[1]) && tbrep_step_finite(p[2])
}

@(private = "file")
tbrep_step_positive :: proc(x: f64) -> bool {
	return tbrep_step_finite(x) && x > 0
}

@(private = "file")
tbrep_step_same_point :: proc(a: [3]f64, b: [3]f64) -> bool {
	d := [3]f64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
	return math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) <= TBREP_STEP_DUP_EPS
}

// Normalised `v`, or false for a degenerate/non-finite direction.
@(private = "file")
tbrep_step_unit :: proc(v: [3]f64) -> ([3]f64, bool) {
	if !tbrep_step_finite3(v) {
		return [3]f64{}, false
	}
	l := math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
	if !tbrep_step_finite(l) || !(l > TBREP_STEP_AXIS_EPS) {
		return [3]f64{}, false
	}
	return [3]f64{v[0] / l, v[1] / l, v[2] / l}, true
}

// `v` projected onto the plane perpendicular to the unit `axis` and normalised, falling back to an
// arbitrary perpendicular of `axis` when the projection vanishes (v parallel to the axis).
@(private = "file")
tbrep_step_ortho_unit :: proc(v: [3]f64, axis: [3]f64) -> ([3]f64, bool) {
	if tbrep_step_finite3(v) {
		d := v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2]
		proj := [3]f64 {
			v[0] - d * axis[0],
			v[1] - d * axis[1],
			v[2] - d * axis[2],
		}
		if unit, ok := tbrep_step_unit(proj); ok {
			return unit, true
		}
	}
	return tbrep_step_perpendicular(axis)
}

// Any unit vector perpendicular to the unit `axis`: cross with the cardinal axis the axis leans on
// least, so the cross product is never near-degenerate.
@(private = "file")
tbrep_step_perpendicular :: proc(axis: [3]f64) -> ([3]f64, bool) {
	ax := math.abs(axis[0])
	ay := math.abs(axis[1])
	az := math.abs(axis[2])
	helper := [3]f64{0, 0, 1}
	if ax <= ay && ax <= az {
		helper = [3]f64{1, 0, 0}
	} else if ay <= az {
		helper = [3]f64{0, 1, 0}
	}
	cross := [3]f64 {
		axis[1] * helper[2] - axis[2] * helper[1],
		axis[2] * helper[0] - axis[0] * helper[2],
		axis[0] * helper[1] - axis[1] * helper[0],
	}
	return tbrep_step_unit(cross)
}

// ---- Part naming ------------------------------------------------------------------------

// Part name used for PRODUCT / MANIFOLD_SOLID_BREP: an empty caller name would emit an empty
// identifier, which many readers reject.
@(private = "file")
tbrep_step_part_name :: proc(name: string) -> string {
	return name if len(name) > 0 else "hw_cad_tbrep_part"
}

// ---- Geometry entity writers -----------------------------------------------------------
// Byte-identical mirrors of step_brep_export.odin's @(private = "file") step_ab_* writers.

@(private = "file")
tbrep_step_cartesian_point :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CARTESIAN_POINT('',")
	step_ap242_write_vec3(sb, p)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbrep_step_direction :: proc(sb: ^strings.Builder, next_id: ^u32, d: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "DIRECTION('',")
	step_ap242_write_vec3(sb, d)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbrep_step_axis2_placement :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
) -> u32 {
	o := tbrep_step_cartesian_point(sb, next_id, origin)
	z := tbrep_step_direction(sb, next_id, axis)
	x := tbrep_step_direction(sb, next_id, ref_dir)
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
tbrep_step_vertex_point :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	cp := tbrep_step_cartesian_point(sb, next_id, p)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "VERTEX_POINT('',")
	step_ap242_write_ref(sb, cp)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = LINE('',#point,#VECTOR('',#dir,length));` — the bounded segment between p0 and p1.
@(private = "file")
tbrep_step_line_curve :: proc(sb: ^strings.Builder, next_id: ^u32, p0: [3]f64, p1: [3]f64) -> u32 {
	d := [3]f64{p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]}
	l := math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
	// A zero-length LINE carries no direction; fall back to +X so the record stays well-formed. The
	// entry points reject non-finite geometry, so this only guards the unit division itself.
	unit := [3]f64{1, 0, 0}
	if l > 0 && !math.is_inf(l, 0) {
		unit = [3]f64{d[0] / l, d[1] / l, d[2] / l}
	}
	cp := tbrep_step_cartesian_point(sb, next_id, p0)
	dir := tbrep_step_direction(sb, next_id, unit)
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

// `#id = CIRCLE('',#axis2_placement,radius);`. `normal` is the circle plane normal and `ref_dir` the
// direction of parameter 0, i.e. the point `center + radius * ref_dir`.
@(private = "file")
tbrep_step_circle_curve :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	center: [3]f64,
	normal: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
) -> u32 {
	ax := tbrep_step_axis2_placement(sb, next_id, center, normal, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CIRCLE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, radius)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbrep_step_plane_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
) -> u32 {
	ax := tbrep_step_axis2_placement(sb, next_id, origin, axis, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PLANE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbrep_step_cylindrical_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
) -> u32 {
	ax := tbrep_step_axis2_placement(sb, next_id, origin, axis, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CYLINDRICAL_SURFACE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, radius)
	strings.write_string(sb, ");\n")
	return id
}

@(private = "file")
tbrep_step_spherical_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	center: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
) -> u32 {
	ax := tbrep_step_axis2_placement(sb, next_id, center, axis, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "SPHERICAL_SURFACE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, radius)
	strings.write_string(sb, ");\n")
	return id
}

// ---- Topology entity writers ------------------------------------------------------------

// Writes a `.T.` / `.F.` LOGICAL value.
@(private = "file")
tbrep_step_write_bool :: proc(sb: ^strings.Builder, v: bool) {
	strings.write_string(sb, ".T." if v else ".F.")
}

// Writes `(#a,#b,...)`.
@(private = "file")
tbrep_step_write_ref_list :: proc(sb: ^strings.Builder, ids: []u32) {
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
tbrep_step_edge_curve :: proc(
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
	tbrep_step_write_bool(sb, same_sense)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = ORIENTED_EDGE('',*,*,#edge,.S.);` — the derived `*` vertex slots are exactly the shape
// face_loops.odin's zero-allocation ORIENTED_EDGE scanner accepts in place.
@(private = "file")
tbrep_step_oriented_edge :: proc(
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
	tbrep_step_write_bool(sb, orientation)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = EDGE_LOOP('',(#oe,...));`
@(private = "file")
tbrep_step_edge_loop :: proc(sb: ^strings.Builder, next_id: ^u32, oriented_edges: []u32) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "EDGE_LOOP('',")
	tbrep_step_write_ref_list(sb, oriented_edges)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = FACE_OUTER_BOUND('',#loop,.S.);` or `#id = FACE_BOUND('',#loop,.S.);`
@(private = "file")
tbrep_step_face_bound :: proc(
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
	tbrep_step_write_bool(sb, orientation)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = ADVANCED_FACE('',(#bound,...),#surface,.S.);`
@(private = "file")
tbrep_step_advanced_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	surface: u32,
	bounds: []u32,
	same_sense: bool,
) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "ADVANCED_FACE('',")
	tbrep_step_write_ref_list(sb, bounds)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, surface)
	strings.write_byte(sb, ',')
	tbrep_step_write_bool(sb, same_sense)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = CLOSED_SHELL('',(#face,...));`
@(private = "file")
tbrep_step_closed_shell :: proc(sb: ^strings.Builder, next_id: ^u32, faces: []u32) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CLOSED_SHELL('',")
	tbrep_step_write_ref_list(sb, faces)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = MANIFOLD_SOLID_BREP('name',#shell);`
@(private = "file")
tbrep_step_manifold_solid_brep :: proc(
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
tbrep_step_begin_document :: proc(sb: ^strings.Builder, name: string, next_id: ^u32) -> bool {
	part := tbrep_step_part_name(name)
	strings.write_string(sb, "ISO-10303-21;\n")
	strings.write_string(sb, "HEADER;\n")
	strings.write_string(sb, "FILE_DESCRIPTION(('hw_cad AP242 analytic brep'),'2;1');\n")
	strings.write_string(sb, "FILE_NAME(")
	strings.write_byte(sb, '\'')
	step_ap242_write_escaped_body(sb, part)
	strings.write_string(sb, ".step'")
	strings.write_byte(sb, ',')
	step_ap242_write_escaped(sb, STEP_AP242_TIMESTAMP)
	strings.write_string(sb, ",(''),(''),'hw_cad','hw_cad_step_ab_export','');\n")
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
tbrep_step_end_document :: proc(sb: ^strings.Builder, next_id: ^u32, name: string, items: []u32) {
	rep := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "SHAPE_REPRESENTATION(")
	step_ap242_write_escaped(sb, tbrep_step_part_name(name))
	strings.write_byte(sb, ',')
	tbrep_step_write_ref_list(sb, items)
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
