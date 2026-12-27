package brep

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Pure-Odin ISO 10303-21 AP242 writer that emits EXACT, lossless analytic B-rep topology
//       (PLANE / CYLINDRICAL_SURFACE / SPHERICAL_SURFACE backed by VERTEX_POINT / LINE / CIRCLE /
//       EDGE_CURVE / ORIENTED_EDGE / EDGE_LOOP / FACE_(OUTER_)BOUND / ADVANCED_FACE / CLOSED_SHELL /
//       MANIFOLD_SOLID_BREP) instead of the faceted FACETED_BREP triangles of step_export.odin.
// Wiring: Reuses the shared AP242 preamble, REAL and string-escaping helpers from step_export.odin, so
//         the schema id, the SI_UNIT(.MILLI.,.METRE.) length unit and the PRODUCT/TEXT escaping stay
//         byte-identical. The emitted entity shapes are exactly what hwcad:step_p21 + step_brep parse:
//         ORIENTED_EDGE('',*,*,#e,.S.), EDGE_CURVE('',#v0,#v1,#curve,.S.), EDGE_LOOP('',(#oe,...)),
//         FACE_(OUTER_)BOUND('',#loop,.S.) and ADVANCED_FACE('',(#bound,...),#surface,.S.), so
//         brep.tessellate_step_file round-trips every face with 0 skips.
// Note:   Each boundary loop is laid out in the (u, v) parameter space its surface kind projects to:
//         in particular a full sphere is bounded by one pole-to-pole meridian seam-slit loop at
//         constant u, the exact pattern tessellate_curved_analytic_face fills with a full grid.

// The twelve box edges as canonical (lo, hi) corner pairs, where corner bit k selects the +k corner
// coordinate. Each edge is emitted once and shared by the two adjacent faces, so a box is a
// 12-EDGE_CURVE / 8-VERTEX_POINT edge-manifold CLOSED_SHELL rather than 24 loose edge curves.
STEP_AB_BOX_EDGES :: [12][2]int {
	{0, 1},
	{2, 3},
	{4, 5},
	{6, 7},
	{0, 2},
	{1, 3},
	{4, 6},
	{5, 7},
	{0, 4},
	{1, 5},
	{2, 6},
	{3, 7},
}

// Corner cycles of the six box faces, wound CCW as seen from outside the solid so that
// PLANE(<same origin>, STEP_AB_BOX_FACE_AXIS[i], ...) with same_sense = .T. bounds each face
// correctly. Face order: -Z, +Z, -Y, +Y, -X, +X.
STEP_AB_BOX_FACE_CORNERS :: [6][4]int {
	{0, 2, 3, 1},
	{4, 5, 7, 6},
	{0, 1, 5, 4},
	{2, 6, 7, 3},
	{0, 4, 6, 2},
	{1, 3, 7, 5},
}

// Outward unit normal of each box face, in STEP_AB_BOX_FACE_CORNERS order.
STEP_AB_BOX_FACE_AXIS :: [6][3]f64 {
	{0, 0, -1},
	{0, 0, 1},
	{0, -1, 0},
	{0, 1, 0},
	{-1, 0, 0},
	{1, 0, 0},
}

// Conservative DATA-section byte budgets so the builder never walks its growth path: 8 VERTEX_POINTs
// (~110 B each), 12 LINE-backed EDGE_CURVEs (~260 B), 6 PLANE faces with 4 ORIENTED_EDGEs (~900 B)
// plus ~1.2 KB header/preamble ≈ 10.6 KB -> reserve 12 KB.
STEP_AB_BOX_BYTES :: 12288
STEP_AB_CYLINDER_BYTES :: 4096
STEP_AB_SPHERE_BYTES :: 3072
STEP_AB_BOX_HOLE_BYTES :: 16384

// Smallest |x| for which a coordinate still counts as a distinct position. Only used to reject
// degenerate authored sizes before they reach the writer.
STEP_AB_MIN_EXTENT :: 1e-12

// ---- Validation -------------------------------------------------------------------------

// True when every component of v is a finite f64 (no NaN, no +/-Inf).
@(private = "file")
step_ab_finite3 :: proc(v: [3]f64) -> bool {
	for c in v {
		if math.is_nan(c) || math.is_inf(c, 0) {
			return false
		}
	}
	return true
}

// True when v is a finite, strictly positive length.
@(private = "file")
step_ab_positive :: proc(v: f64) -> bool {
	if math.is_nan(v) || math.is_inf(v, 0) {
		return false
	}
	return v > STEP_AB_MIN_EXTENT
}

// Part name used for PRODUCT / MANIFOLD_SOLID_BREP: an empty caller name would emit an empty
// identifier, which many readers reject.
@(private = "package")
step_ab_part_name :: proc(name: string) -> string {
	return name if len(name) > 0 else "hw_cad_part"
}

// ---- Primitive entity writers -----------------------------------------------------------

// `#id = CARTESIAN_POINT('',(x,y,z));`
@(private = "package")
step_ab_cartesian_point :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CARTESIAN_POINT('',")
	step_ap242_write_vec3(sb, p)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = DIRECTION('',(dx,dy,dz));`. The caller passes a unit vector: this repo's readers normalise
// anyway, but ISO 10303-42 requires an orientation direction to be a unit vector.
@(private = "package")
step_ab_direction :: proc(sb: ^strings.Builder, next_id: ^u32, d: [3]f64) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "DIRECTION('',")
	step_ap242_write_vec3(sb, d)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = AXIS2_PLACEMENT_3D('',#origin,#axis,#ref_direction);` — the four-argument form every
// placement resolver in step_brep accepts (origin reference plus optional axis/reference refs).
@(private = "package")
step_ab_axis2_placement :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
) -> u32 {
	o := step_ab_cartesian_point(sb, next_id, origin)
	z := step_ab_direction(sb, next_id, axis)
	x := step_ab_direction(sb, next_id, ref_dir)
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

// `#id = VERTEX_POINT('',#cartesian_point);`
@(private = "package")
step_ab_vertex_point :: proc(sb: ^strings.Builder, next_id: ^u32, p: [3]f64) -> u32 {
	cp := step_ab_cartesian_point(sb, next_id, p)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "VERTEX_POINT('',")
	step_ap242_write_ref(sb, cp)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = LINE('',#point,#VECTOR('',#dir,length));` — the exact bounded segment between p0 and p1.
@(private = "package")
step_ab_line_curve :: proc(sb: ^strings.Builder, next_id: ^u32, p0: [3]f64, p1: [3]f64) -> u32 {
	d := [3]f64{p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]}
	l := math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
	// A zero-length LINE carries no direction; fall back to +X so the record stays well-formed. The
	// entry points reject non-finite geometry, so this only guards the unit division itself.
	unit := [3]f64{1, 0, 0}
	if l > 0 && !math.is_inf(l, 0) {
		unit = [3]f64{d[0] / l, d[1] / l, d[2] / l}
	}
	cp := step_ab_cartesian_point(sb, next_id, p0)
	dir := step_ab_direction(sb, next_id, unit)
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
@(private = "package")
step_ab_circle_curve :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	center: [3]f64,
	normal: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
) -> u32 {
	ax := step_ab_axis2_placement(sb, next_id, center, normal, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CIRCLE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, radius)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = PLANE('',#axis2_placement);`
@(private = "package")
step_ab_plane_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
) -> u32 {
	ax := step_ab_axis2_placement(sb, next_id, origin, axis, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PLANE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = CYLINDRICAL_SURFACE('',#axis2_placement,radius);`
@(private = "package")
step_ab_cylindrical_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	origin: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
) -> u32 {
	ax := step_ab_axis2_placement(sb, next_id, origin, axis, ref_dir)
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CYLINDRICAL_SURFACE('',")
	step_ap242_write_ref(sb, ax)
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, radius)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = SPHERICAL_SURFACE('',#axis2_placement,radius);`
@(private = "package")
step_ab_spherical_surface :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	center: [3]f64,
	axis: [3]f64,
	ref_dir: [3]f64,
	radius: f64,
) -> u32 {
	ax := step_ab_axis2_placement(sb, next_id, center, axis, ref_dir)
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
@(private = "package")
step_ab_write_bool :: proc(sb: ^strings.Builder, v: bool) {
	strings.write_string(sb, ".T." if v else ".F.")
}

// Writes `(#a,#b,...)`.
@(private = "package")
step_ab_write_ref_list :: proc(sb: ^strings.Builder, ids: []u32) {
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
@(private = "package")
step_ab_edge_curve :: proc(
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
	step_ab_write_bool(sb, same_sense)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = ORIENTED_EDGE('',*,*,#edge,.S.);` — the derived `*` vertex slots are exactly the shape
// face_loops.odin's zero-allocation ORIENTED_EDGE scanner accepts in place.
@(private = "package")
step_ab_oriented_edge :: proc(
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
	step_ab_write_bool(sb, orientation)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = EDGE_LOOP('',(#oe,...));`
@(private = "package")
step_ab_edge_loop :: proc(sb: ^strings.Builder, next_id: ^u32, oriented_edges: []u32) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "EDGE_LOOP('',")
	step_ab_write_ref_list(sb, oriented_edges)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = FACE_OUTER_BOUND('',#loop,.S.);` or `#id = FACE_BOUND('',#loop,.S.);`
@(private = "package")
step_ab_face_bound :: proc(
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
	step_ab_write_bool(sb, orientation)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = ADVANCED_FACE('',(#bound,...),#surface,.S.);`
@(private = "package")
step_ab_advanced_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	surface: u32,
	bounds: []u32,
	same_sense: bool,
) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "ADVANCED_FACE('',")
	step_ab_write_ref_list(sb, bounds)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, surface)
	strings.write_byte(sb, ',')
	step_ab_write_bool(sb, same_sense)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = CLOSED_SHELL('',(#face,...));`
@(private = "package")
step_ab_closed_shell :: proc(sb: ^strings.Builder, next_id: ^u32, faces: []u32) -> u32 {
	id := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "CLOSED_SHELL('',")
	step_ab_write_ref_list(sb, faces)
	strings.write_string(sb, ");\n")
	return id
}

// `#id = MANIFOLD_SOLID_BREP('name',#shell);`
@(private = "package")
step_ab_manifold_solid_brep :: proc(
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

// Emits ISO-10303-21 header + the shared AP242 product/unit preamble (ids 1 ..
// STEP_AP242_PREAMBLE_ENTITIES), leaving next_id at the first geometry id. Returns false when the
// preamble block's fixed weight drifted, which turns into a visible failed export instead of an
// overlapping id range.
@(private = "package")
step_ab_begin_document :: proc(
	sb: ^strings.Builder,
	name: string,
	next_id: ^u32,
	file_desc := "hw_cad AP242 analytic brep",
	originating_system := "hw_cad_step_ab_export",
) -> bool {
	part := step_ab_part_name(name)
	strings.write_string(sb, "ISO-10303-21;\n")
	strings.write_string(sb, "HEADER;\n")
	strings.write_string(sb, "FILE_DESCRIPTION(('")
	step_ap242_write_escaped_body(sb, file_desc)
	strings.write_string(sb, "'),'2;1');\n")
	strings.write_string(sb, "FILE_NAME(")
	strings.write_byte(sb, '\'')
	step_ap242_write_escaped_body(sb, part)
	strings.write_string(sb, ".step'")
	strings.write_byte(sb, ',')
	step_ap242_write_escaped(sb, STEP_AP242_TIMESTAMP)
	strings.write_string(sb, ",(''),(''),'hw_cad',")
	step_ap242_write_escaped(sb, originating_system)
	strings.write_string(sb, ",'');\n")
	strings.write_string(sb, "FILE_SCHEMA(('")
	strings.write_string(sb, STEP_AP242_SCHEMA)
	strings.write_string(sb, "'));\n")
	strings.write_string(sb, "ENDSEC;\n")
	strings.write_string(sb, "DATA;\n")
	return step_ap242_write_preamble(sb, part, next_id)
}

// Emits SHAPE_REPRESENTATION / SHAPE_DEFINITION_REPRESENTATION around the already-written geometric
// items, then closes the DATA section. Without the representation the solid exists but no product
// shape points at it, so CAD readers would import an empty part.
@(private = "package")
step_ab_end_document :: proc(sb: ^strings.Builder, next_id: ^u32, name: string, items: []u32) {
	rep := next_id^
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "SHAPE_REPRESENTATION(")
	step_ap242_write_escaped(sb, step_ab_part_name(name))
	strings.write_byte(sb, ',')
	step_ab_write_ref_list(sb, items)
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

// ---- Box helpers ------------------------------------------------------------------------

// Unit vector along v, or +X for a degenerate/vacuous direction (keeps the record well-formed; every
// caller validates its own geometry first).
@(private = "file")
step_ab_normalized :: proc(v: [3]f64) -> [3]f64 {
	l := math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
	if !(l > 0) || math.is_inf(l, 0) {
		return [3]f64{1, 0, 0}
	}
	return [3]f64{v[0] / l, v[1] / l, v[2] / l}
}

// Index of the canonical EDGE_CURVE joining corners a and b, or -1 when the pair is a body diagonal
// (which no face cycle in STEP_AB_BOX_FACE_CORNERS contains).
@(private = "file")
step_ab_box_edge_index :: proc(a: int, b: int) -> int {
	lo := min(a, b)
	hi := max(a, b)
	for e, i in STEP_AB_BOX_EDGES {
		if e[0] == lo && e[1] == hi {
			return i
		}
	}
	return -1
}

// The 8 corner positions of an axis-aligned box spanning origin .. origin + size, indexed by
// (bit0 = +X, bit1 = +Y, bit2 = +Z).
@(private = "file")
step_ab_box_corners :: proc(origin: [3]f64, size: [3]f64) -> [8][3]f64 {
	out: [8][3]f64
	for i in 0 ..< 8 {
		p := origin
		if (i & 1) != 0 {
			p[0] += size[0]
		}
		if (i & 2) != 0 {
			p[1] += size[1]
		}
		if (i & 4) != 0 {
			p[2] += size[2]
		}
		out[i] = p
	}
	return out
}

// Emits the 8 corner VERTEX_POINTs and the 12 shared LINE-backed EDGE_CURVEs of an axis-aligned box.
@(private = "file")
step_ab_box_frame :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	corners: [8][3]f64,
	vert_ids: ^[8]u32,
	edge_ids: ^[12]u32,
) {
	for p, i in corners {
		vert_ids[i] = step_ab_vertex_point(sb, next_id, p)
	}
	for e, i in STEP_AB_BOX_EDGES {
		lo := min(e[0], e[1])
		hi := max(e[0], e[1])
		line := step_ab_line_curve(sb, next_id, corners[lo], corners[hi])
		edge_ids[i] = step_ab_edge_curve(sb, next_id, vert_ids[lo], vert_ids[hi], line, true)
	}
}

// Emits the 4 ORIENTED_EDGEs and EDGE_LOOP of one STEP_AB_BOX_FACE_CORNERS cycle, reusing the shared
// edge curves. Returns false when the face table names a pair that is not a box edge (unreachable
// for the fixed tables above, but never silently emits a broken loop).
@(private = "file")
step_ab_box_face_loop :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	edge_ids: [12]u32,
	face_idx: int,
) -> (u32, bool) {
	face_corners := STEP_AB_BOX_FACE_CORNERS
	f := face_corners[face_idx]
	oriented: [4]u32
	for k in 0 ..< 4 {
		a := f[k]
		b := f[(k + 1) % 4]
		e := step_ab_box_edge_index(a, b)
		if e < 0 {
			return 0, false
		}
		// The edge curve itself runs lo -> hi, so it is traversed forward only when the cycle
		// starts at the smaller corner id.
		oriented[k] = step_ab_oriented_edge(sb, next_id, edge_ids[e], a == min(a, b))
	}
	return step_ab_edge_loop(sb, next_id, oriented[:]), true
}

// Emits one outward PLANE-bounded ADVANCED_FACE of an axis-aligned box.
@(private = "file")
step_ab_box_face :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	corners: [8][3]f64,
	edge_ids: [12]u32,
	face_idx: int,
) -> (u32, bool) {
	loop, ok_loop := step_ab_box_face_loop(sb, next_id, edge_ids, face_idx)
	if !ok_loop {
		return 0, false
	}
	face_corners := STEP_AB_BOX_FACE_CORNERS
	f := face_corners[face_idx]
	p0 := corners[f[0]]
	ref_dir := step_ab_normalized([3]f64{
		corners[f[1]][0] - p0[0],
		corners[f[1]][1] - p0[1],
		corners[f[1]][2] - p0[2],
	})
	face_axis := STEP_AB_BOX_FACE_AXIS
	surface := step_ab_plane_surface(sb, next_id, p0, face_axis[face_idx], ref_dir)
	bounds := [1]u32{step_ab_face_bound(sb, next_id, loop, true, true)}
	return step_ab_advanced_face(sb, next_id, surface, bounds[:], true), true
}

// ---- Public entry points ----------------------------------------------------------------

// Encodes an exact 6-plane box solid as AP242 ADVANCED_FACEs: 8 VERTEX_POINTs, 12 LINE-backed
// EDGE_CURVEs, 6 outwards PLANE faces in one CLOSED_SHELL / MANIFOLD_SOLID_BREP. The returned string
// is caller-owned (free with delete(step, allocator)) and empty when ok is false, which happens only
// for non-finite input or a size <= 0.
export_analytic_box_step :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	allocator := context.allocator,
) -> (step: string, ok: bool) {
	if !step_ab_finite3(origin) {
		return "", false
	}
	for c in size {
		if !step_ab_positive(c) {
			return "", false
		}
	}
	corners := step_ab_box_corners(origin, size)
	for p in corners {
		if !step_ab_finite3(p) {
			return "", false
		}
	}

	sb := strings.builder_make_len_cap(0, STEP_AB_BOX_BYTES, allocator)
	next_id := u32(0)
	if !step_ab_begin_document(&sb, name, &next_id) {
		strings.builder_destroy(&sb)
		return "", false
	}

	vert_ids: [8]u32
	edge_ids: [12]u32
	step_ab_box_frame(&sb, &next_id, corners, &vert_ids, &edge_ids)

	faces := make([dynamic]u32, 0, 6, allocator)
	defer delete(faces)
	for i in 0 ..< 6 {
		face, ok_face := step_ab_box_face(&sb, &next_id, corners, edge_ids, i)
		if !ok_face {
			strings.builder_destroy(&sb)
			return "", false
		}
		append(&faces, face)
	}

	shell := step_ab_closed_shell(&sb, &next_id, faces[:])
	brep := step_ab_manifold_solid_brep(&sb, &next_id, step_ab_part_name(name), shell)
	items := [1]u32{brep}
	step_ab_end_document(&sb, &next_id, name, items[:])

	return strings.to_string(sb), true
}

// Encodes an exact right circular cylinder as AP242: two full CIRCLE seam curves, one vertical seam
// LINE, a CYLINDRICAL_SURFACE lateral face bounded by that seam-slit loop, and two PLANE caps whose
// single-edge loops reuse the same rim EDGE_CURVEs, so the CLOSED_SHELL stays edge-manifold.
export_analytic_cylinder_step :: proc(
	name: string,
	base_center: [3]f64,
	radius: f64,
	height: f64,
	allocator := context.allocator,
) -> (step: string, ok: bool) {
	if !step_ab_finite3(base_center) || !step_ab_positive(radius) || !step_ab_positive(height) {
		return "", false
	}
	axis := [3]f64{0, 0, 1}
	ref_dir := [3]f64{1, 0, 0}
	top_center := [3]f64{base_center[0], base_center[1], base_center[2] + height}
	seam_bottom := [3]f64{base_center[0] + radius, base_center[1], base_center[2]}
	seam_top := [3]f64{top_center[0] + radius, top_center[1], top_center[2]}
	if !step_ab_finite3(top_center) || !step_ab_finite3(seam_bottom) || !step_ab_finite3(seam_top) {
		return "", false
	}

	sb := strings.builder_make_len_cap(0, STEP_AB_CYLINDER_BYTES, allocator)
	next_id := u32(0)
	if !step_ab_begin_document(&sb, name, &next_id) {
		strings.builder_destroy(&sb)
		return "", false
	}

	v_bottom := step_ab_vertex_point(&sb, &next_id, seam_bottom)
	v_top := step_ab_vertex_point(&sb, &next_id, seam_top)
	// Both rims are closed edges: EDGE_CURVE(start = end) is the ISO form for a full circle.
	circle_bottom := step_ab_circle_curve(&sb, &next_id, base_center, axis, ref_dir, radius)
	circle_top := step_ab_circle_curve(&sb, &next_id, top_center, axis, ref_dir, radius)
	line_seam := step_ab_line_curve(&sb, &next_id, seam_bottom, seam_top)
	edge_bottom := step_ab_edge_curve(&sb, &next_id, v_bottom, v_bottom, circle_bottom, true)
	edge_top := step_ab_edge_curve(&sb, &next_id, v_top, v_top, circle_top, true)
	edge_seam := step_ab_edge_curve(&sb, &next_id, v_bottom, v_top, line_seam, true)

	// Lateral shell: bottom rim forward, up the seam, top rim reversed, back down the seam. Visiting
	// the seam from both ends is what makes the unwrapped (u, v) loop continuous over a full turn,
	// the region the cylindrical tessellator fills with its interior grid.
	lateral_edges := [4]u32{
		step_ab_oriented_edge(&sb, &next_id, edge_bottom, true),
		step_ab_oriented_edge(&sb, &next_id, edge_seam, true),
		step_ab_oriented_edge(&sb, &next_id, edge_top, false),
		step_ab_oriented_edge(&sb, &next_id, edge_seam, false),
	}
	lateral_loop := step_ab_edge_loop(&sb, &next_id, lateral_edges[:])
	lateral_surface := step_ab_cylindrical_surface(
		&sb,
		&next_id,
		base_center,
		axis,
		ref_dir,
		radius,
	)
	lateral_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, lateral_loop, true, true)}
	lateral_face := step_ab_advanced_face(&sb, &next_id, lateral_surface, lateral_bounds[:], true)

	// Bottom cap: the rim is traversed against the lateral face's direction, with a -Z plane normal.
	bottom_edges := [1]u32{step_ab_oriented_edge(&sb, &next_id, edge_bottom, false)}
	bottom_loop := step_ab_edge_loop(&sb, &next_id, bottom_edges[:])
	bottom_surface := step_ab_plane_surface(
		&sb,
		&next_id,
		base_center,
		[3]f64{0, 0, -1},
		ref_dir,
	)
	bottom_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, bottom_loop, true, true)}
	bottom_face := step_ab_advanced_face(&sb, &next_id, bottom_surface, bottom_bounds[:], true)

	top_edges := [1]u32{step_ab_oriented_edge(&sb, &next_id, edge_top, true)}
	top_loop := step_ab_edge_loop(&sb, &next_id, top_edges[:])
	top_surface := step_ab_plane_surface(&sb, &next_id, top_center, axis, ref_dir)
	top_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, top_loop, true, true)}
	top_face := step_ab_advanced_face(&sb, &next_id, top_surface, top_bounds[:], true)

	faces := [3]u32{lateral_face, bottom_face, top_face}
	shell := step_ab_closed_shell(&sb, &next_id, faces[:])
	brep := step_ab_manifold_solid_brep(&sb, &next_id, step_ab_part_name(name), shell)
	items := [1]u32{brep}
	step_ab_end_document(&sb, &next_id, name, items[:])

	return strings.to_string(sb), true
}

// Encodes an exact sphere as a single SPHERICAL_SURFACE ADVANCED_FACE whose outer bound is the
// meridian seam slit: one great-circle EDGE_CURVE from the north to the south pole used forward and
// then reversed. That loop projects to the constant-u pole-to-pole segment face_loops.odin reports
// and the full-sphere grid branch of the curved tessellator reconstructs the whole closed ball.
export_analytic_sphere_step :: proc(
	name: string,
	center: [3]f64,
	radius: f64,
	allocator := context.allocator,
) -> (step: string, ok: bool) {
	if !step_ab_finite3(center) || !step_ab_positive(radius) {
		return "", false
	}
	axis := [3]f64{0, 0, 1}
	ref_dir := [3]f64{1, 0, 0}
	// The meridian plane contains the sphere axis, so its normal is perpendicular to +Z and its
	// reference direction is that axis itself: parameter 0 is the north pole, parameter pi the south.
	// Meridian normal along -Y puts the seam in the XZ plane (u = 0 for ref_dir = +X).
	meridian_normal := [3]f64{0, -1, 0}
	north := [3]f64{center[0], center[1], center[2] + radius}
	south := [3]f64{center[0], center[1], center[2] - radius}
	if !step_ab_finite3(north) || !step_ab_finite3(south) {
		return "", false
	}

	sb := strings.builder_make_len_cap(0, STEP_AB_SPHERE_BYTES, allocator)
	next_id := u32(0)
	if !step_ab_begin_document(&sb, name, &next_id) {
		strings.builder_destroy(&sb)
		return "", false
	}

	v_north := step_ab_vertex_point(&sb, &next_id, north)
	v_south := step_ab_vertex_point(&sb, &next_id, south)
	meridian := step_ab_circle_curve(&sb, &next_id, center, meridian_normal, axis, radius)
	edge_seam := step_ab_edge_curve(&sb, &next_id, v_north, v_south, meridian, true)

	// Seam slit: down the meridian, then straight back up along the same curve.
	seam_edges := [2]u32{
		step_ab_oriented_edge(&sb, &next_id, edge_seam, true),
		step_ab_oriented_edge(&sb, &next_id, edge_seam, false),
	}
	seam_loop := step_ab_edge_loop(&sb, &next_id, seam_edges[:])
	surface := step_ab_spherical_surface(&sb, &next_id, center, axis, ref_dir, radius)
	bounds := [1]u32{step_ab_face_bound(&sb, &next_id, seam_loop, true, true)}
	face := step_ab_advanced_face(&sb, &next_id, surface, bounds[:], true)

	faces := [1]u32{face}
	shell := step_ab_closed_shell(&sb, &next_id, faces[:])
	brep := step_ab_manifold_solid_brep(&sb, &next_id, step_ab_part_name(name), shell)
	items := [1]u32{brep}
	step_ab_end_document(&sb, &next_id, name, items[:])

	return strings.to_string(sb), true
}

// Encodes an exact 7-face plate with a through bore: 4 side planes, a top and a bottom plane each
// carrying a circular FACE_BOUND hole loop, and one inward-facing CYLINDRICAL_SURFACE bore face
// (same_sense = .F.) sharing those rim EDGE_CURVEs with the caps. The bore must fit strictly inside
// the XY footprint; a tangent or overhanging hole would self-intersect the caps and break the shell.
export_analytic_box_with_hole_step :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	hole_xy: [2]f64,
	hole_r: f64,
	allocator := context.allocator,
) -> (step: string, ok: bool) {
	if !step_ab_finite3(origin) || !step_ab_positive(hole_r) {
		return "", false
	}
	if math.is_nan(hole_xy[0]) || math.is_inf(hole_xy[0], 0) {
		return "", false
	}
	if math.is_nan(hole_xy[1]) || math.is_inf(hole_xy[1], 0) {
		return "", false
	}
	for c in size {
		if !step_ab_positive(c) {
			return "", false
		}
	}
	corners := step_ab_box_corners(origin, size)
	for p in corners {
		if !step_ab_finite3(p) {
			return "", false
		}
	}
	x1 := origin[0] + size[0]
	y1 := origin[1] + size[1]
	z0 := origin[2]
	z1 := origin[2] + size[2]
	// Positive clearance on all four sides, scaled to the footprint so it stays meaningful for both
	// a 0.5 mm and a 500 mm plate.
	margin := max(STEP_AB_MIN_EXTENT, 1e-6 * min(size[0], size[1]))
	if !(hole_xy[0] - hole_r - origin[0] > margin) || !(x1 - (hole_xy[0] + hole_r) > margin) {
		return "", false
	}
	if !(hole_xy[1] - hole_r - origin[1] > margin) || !(y1 - (hole_xy[1] + hole_r) > margin) {
		return "", false
	}

	axis := [3]f64{0, 0, 1}
	ref_dir := [3]f64{1, 0, 0}
	hole_bottom_center := [3]f64{hole_xy[0], hole_xy[1], z0}
	hole_top_center := [3]f64{hole_xy[0], hole_xy[1], z1}
	seam_bottom := [3]f64{hole_xy[0] + hole_r, hole_xy[1], z0}
	seam_top := [3]f64{hole_xy[0] + hole_r, hole_xy[1], z1}
	if !step_ab_finite3(seam_bottom) || !step_ab_finite3(seam_top) {
		return "", false
	}

	sb := strings.builder_make_len_cap(0, STEP_AB_BOX_HOLE_BYTES, allocator)
	next_id := u32(0)
	if !step_ab_begin_document(&sb, name, &next_id) {
		strings.builder_destroy(&sb)
		return "", false
	}

	vert_ids: [8]u32
	edge_ids: [12]u32
	step_ab_box_frame(&sb, &next_id, corners, &vert_ids, &edge_ids)

	// Bore rim and seam: one shared EDGE_CURVE pair per rim, so the caps and the bore face agree on
	// every boundary edge and the shell closes.
	v_bottom := step_ab_vertex_point(&sb, &next_id, seam_bottom)
	v_top := step_ab_vertex_point(&sb, &next_id, seam_top)
	circle_bottom := step_ab_circle_curve(&sb, &next_id, hole_bottom_center, axis, ref_dir, hole_r)
	circle_top := step_ab_circle_curve(&sb, &next_id, hole_top_center, axis, ref_dir, hole_r)
	line_seam := step_ab_line_curve(&sb, &next_id, seam_bottom, seam_top)
	edge_bottom := step_ab_edge_curve(&sb, &next_id, v_bottom, v_bottom, circle_bottom, true)
	edge_top := step_ab_edge_curve(&sb, &next_id, v_top, v_top, circle_top, true)
	edge_seam := step_ab_edge_curve(&sb, &next_id, v_bottom, v_top, line_seam, true)

	faces := make([dynamic]u32, 0, 7, allocator)
	defer delete(faces)
	// Four side planes (index 2 .. 5 of the box face table: -Y, +Y, -X, +X).
	for i in 2 ..< 6 {
		face, ok_face := step_ab_box_face(&sb, &next_id, corners, edge_ids, i)
		if !ok_face {
			strings.builder_destroy(&sb)
			return "", false
		}
		append(&faces, face)
	}

	// Bottom cap (-Z normal): inner hole runs opposite (+Z) per ISO 10303-42 left-hand rule.
	bottom_hole_edges := [1]u32{step_ab_oriented_edge(&sb, &next_id, edge_bottom, true)}
	bottom_hole_loop := step_ab_edge_loop(&sb, &next_id, bottom_hole_edges[:])
	bottom_face, ok_bottom := step_ab_box_face_with_hole(
		&sb,
		&next_id,
		corners,
		edge_ids,
		0,
		bottom_hole_loop,
	)
	if !ok_bottom {
		strings.builder_destroy(&sb)
		return "", false
	}
	append(&faces, bottom_face)

	// Top cap (+Z normal): inner hole runs opposite (-Z) per ISO 10303-42 left-hand rule.
	top_hole_edges := [1]u32{step_ab_oriented_edge(&sb, &next_id, edge_top, false)}
	top_hole_loop := step_ab_edge_loop(&sb, &next_id, top_hole_edges[:])
	top_face, ok_top := step_ab_box_face_with_hole(&sb, &next_id, corners, edge_ids, 1, top_hole_loop)
	if !ok_top {
		strings.builder_destroy(&sb)
		return "", false
	}
	append(&faces, top_face)

	bore_edges := [4]u32{
		step_ab_oriented_edge(&sb, &next_id, edge_bottom, false),
		step_ab_oriented_edge(&sb, &next_id, edge_seam, true),
		step_ab_oriented_edge(&sb, &next_id, edge_top, true),
		step_ab_oriented_edge(&sb, &next_id, edge_seam, false),
	}
	bore_loop := step_ab_edge_loop(&sb, &next_id, bore_edges[:])
	bore_surface := step_ab_cylindrical_surface(
		&sb,
		&next_id,
		hole_bottom_center,
		axis,
		ref_dir,
		hole_r,
	)
	bore_bounds := [1]u32{step_ab_face_bound(&sb, &next_id, bore_loop, true, true)}
	// same_sense = .F.: the stored cylinder normal points away from the axis, the material is
	// outside it, so the bore surface must be traversed in the opposite sense.
	bore_face := step_ab_advanced_face(&sb, &next_id, bore_surface, bore_bounds[:], false)
	append(&faces, bore_face)

	shell := step_ab_closed_shell(&sb, &next_id, faces[:])
	brep := step_ab_manifold_solid_brep(&sb, &next_id, step_ab_part_name(name), shell)
	items := [1]u32{brep}
	step_ab_end_document(&sb, &next_id, name, items[:])

	return strings.to_string(sb), true
}

// Emits one box face whose bound set is the outer corner cycle plus one inner hole loop.
@(private = "file")
step_ab_box_face_with_hole :: proc(
	sb: ^strings.Builder,
	next_id: ^u32,
	corners: [8][3]f64,
	edge_ids: [12]u32,
	face_idx: int,
	hole_loop: u32,
) -> (u32, bool) {
	outer_loop, ok_loop := step_ab_box_face_loop(sb, next_id, edge_ids, face_idx)
	if !ok_loop {
		return 0, false
	}
	face_corners := STEP_AB_BOX_FACE_CORNERS
	f := face_corners[face_idx]
	p0 := corners[f[0]]
	ref_dir := step_ab_normalized([3]f64{
		corners[f[1]][0] - p0[0],
		corners[f[1]][1] - p0[1],
		corners[f[1]][2] - p0[2],
	})
	face_axis := STEP_AB_BOX_FACE_AXIS
	surface := step_ab_plane_surface(sb, next_id, p0, face_axis[face_idx], ref_dir)
	bounds := [2]u32{
		step_ab_face_bound(sb, next_id, outer_loop, true, true),
		step_ab_face_bound(sb, next_id, hole_loop, false, true),
	}
	return step_ab_advanced_face(sb, next_id, surface, bounds[:], true), true
}

// Writes an already-encoded analytic AP242 document to `path` via an atomic temp-file + rename, so a
// crash or a full disk never leaves a truncated .step behind. The error string names the exact
// failing step (empty target, empty document, temp write, rename) instead of a bare code. Returns
// ok = true on success; the caller owns `content`.
write_analytic_step_file :: proc(path: string, content: string) -> (err: string, ok: bool) {
	if len(path) == 0 {
		return "step_analytic_export: empty target path", false
	}
	// Never truncate or create a file for a document the encoder refused.
	if len(content) == 0 {
		return "step_analytic_export: refusing to write an empty STEP document", false
	}
	tmp_path := strings.concatenate({path, ".tmp"}, context.temp_allocator)
	defer delete(tmp_path, context.temp_allocator)
	if werr := os.write_entire_file_from_string(tmp_path, content); werr != nil {
		_ = os.remove(tmp_path)
		return fmt.tprintf("step_analytic_export: write failed for '%s': %v", tmp_path, werr), false
	}
	if rerr := os.rename(tmp_path, path); rerr != nil {
		_ = os.remove(tmp_path)
		return fmt.tprintf("step_analytic_export: rename '%s' -> '%s' failed: %v", tmp_path, path, rerr), false
	}
	return "", true
}
