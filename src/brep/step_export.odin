package brep

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "core:unicode/utf8"

import "hwcad:mesh"

// Role: Pure-Odin ISO 10303-21 (STEP Part 21) AP242 writer that encodes any mesh.Tri_Mesh as a
//       valid FACETED_BREP: CLOSED_SHELL -> FACE_SURFACE -> FACE_OUTER_BOUND -> POLY_LOOP.
// Wiring: Consumes mesh.Tri_Mesh; output round-trips through hwcad:step_p21 (schema classify + entity
//         sweep) and stays readable by OCCT/FreeCAD/Fusion because every facet is a PLANE-backed
//         FACE_SURFACE with a POLY_LOOP of CARTESIAN_POINTs, not a vendor extension.
// Note:   An open (non-watertight or inconsistently wound) triangle soup cannot legally back a
//         FACETED_BREP, so it is written as OPEN_SHELL + SHELL_BASED_SURFACE_MODEL instead. A mesh
//         with no surviving triangles is written as a product/context-only (geometry-free) document.

// Schema identifier emitted in HEADER.FILE_SCHEMA; step_p21.classify_schema detects
// "MANAGED_MODEL_BASED_3D_ENGINEERING" inside it and maps to Schema_Kind.AP242.
STEP_AP242_SCHEMA :: "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }"

// Fixed provenance timestamp keeps exports byte-deterministic, so parity/regression tests can
// hash the output. Callers that want wall-clock provenance can post-process HEADER.FILE_NAME.
STEP_AP242_TIMESTAMP :: "2026-01-01T00:00:00"

// Number of fixed-weight preamble entities (APPLICATION_CONTEXT ... PRODUCT_DEFINITION_SHAPE),
// occupying ids 1 .. STEP_AP242_PREAMBLE_ENTITIES in ascending order. step_ap242_write_preamble
// derives every id from one running counter and asserts this bound, so geometry entity ids always
// start at STEP_AP242_PREAMBLE_ENTITIES + 1 and this constant cannot drift from the emitted lines.
STEP_AP242_PREAMBLE_ENTITIES :: 11

// Preamble ids referenced from outside the preamble block (fixed positions inside the asserted
// 1 .. STEP_AP242_PREAMBLE_ENTITIES range).
STEP_AP242_PRODUCT_DEFINITION_CONTEXT_ID :: 3
STEP_AP242_GEOMETRIC_CONTEXT_ID :: 7
STEP_AP242_PRODUCT_DEFINITION_SHAPE_ID :: 11

// Squared length below which a triangle's edge cross product counts as degenerate: 1e-24 mm^2
// rejects exact duplicates/collinear slivers without dropping honest micro-facets.
STEP_AP242_MIN_NORMAL_LEN2 :: 1e-24

// Plane distances are quantized to 1e-6 mm in the dedup key so triangles that are coplanar but
// reached through different vertex arithmetic (or a non-axis-aligned plane) share one PLANE.
STEP_AP242_PLANE_DIST_QUANTUM :: 1e6

// Plane dedup key: unit normal entity id plus the plane's quantized signed distance to the origin.
Step_AP242_Plane_Key :: struct {
	dir:  u32,
	dist: f64,
}

// Cached ids for one vertex position: its CARTESIAN_POINT and its VERTEX_POINT.
Step_AP242_Vertex :: struct {
	cp: u32,
	vp: u32,
}

// Undirected edge key over canonical VERTEX_POINT ids (lo < hi).
Step_AP242_Edge_Key :: struct {
	lo: u32,
	hi: u32,
}

// Edge incidence: total uses and the signed winding sum (0 when the two uses oppose each other).
Step_AP242_Edge_Stat :: struct {
	count: i32,
	net:   i32,
}

// Writes an unsigned decimal integer (no leading zeros, at most 10 digits for u32) from a stack
// buffer, avoiding fmt's varargs path in the per-entity hot loop.
step_ap242_write_u32 :: proc(sb: ^strings.Builder, v: u32) {
	buf: [12]u8
	n := 0
	x := v
	if x == 0 {
		strings.write_byte(sb, '0')
		return
	}
	for x > 0 {
		buf[n] = u8('0' + x % 10)
		x /= 10
		n += 1
	}
	for i := n - 1; i >= 0; i -= 1 {
		strings.write_byte(sb, buf[i])
	}
}

// Writes `#<id> = ` (entity definition prefix).
step_ap242_entity_id_prefix :: proc(sb: ^strings.Builder, id: u32) {
	strings.write_byte(sb, '#')
	step_ap242_write_u32(sb, id)
	strings.write_string(sb, " = ")
}

// Writes `#<id> = ` for an entity definition, consuming one id from the running counter.
step_ap242_entity_begin :: proc(sb: ^strings.Builder, next_id: ^u32) {
	step_ap242_entity_id_prefix(sb, next_id^)
	next_id^ += 1
}

// Writes `#<id>` (entity reference).
step_ap242_write_ref :: proc(sb: ^strings.Builder, id: u32) {
	strings.write_byte(sb, '#')
	step_ap242_write_u32(sb, id)
}

// Writes four uppercase hex digits of a UTF-16 code unit for the \X2\...\X0\ escape.
step_ap242_write_hex4 :: proc(sb: ^strings.Builder, v: u16) {
	digits := "0123456789ABCDEF"
	x := u32(v)
	for shift := 12; shift >= 0; shift -= 4 {
		strings.write_byte(sb, digits[int((x >> u32(shift)) & 0xF)])
	}
}

// Writes a STEP string literal (ISO 10303-21 6.4.3 / 6.4.4):
//   - apostrophes are doubled ('') and backslashes are doubled (\\) so the control directives
//     below survive a round-trip;
//   - non-ASCII code points are emitted as \X2\<uppercase UTF-16 hex>\X0\, with surrogate pairs
//     for characters above the BMP (astral planes).
step_ap242_write_escaped :: proc(sb: ^strings.Builder, s: string) {
	strings.write_byte(sb, '\'')
	i := 0
	for i < len(s) {
		b := s[i]
		if b == '\'' {
			strings.write_string(sb, "''")
			i += 1
		} else if b == '\\' {
			strings.write_string(sb, "\\\\")
			i += 1
		} else if b < 0x80 {
			strings.write_byte(sb, b)
			i += 1
		} else {
			r, size := utf8.decode_rune(s[i:])
			if size <= 0 {
				size = 1
			}
			if r < 0x10000 {
				strings.write_string(sb, "\\X2\\")
				step_ap242_write_hex4(sb, u16(r))
				strings.write_string(sb, "\\X0\\")
			} else {
				u := u32(r) - 0x10000
				hi := u16(0xD800 + (u >> 10))
				lo := u16(0xDC00 + (u & 0x3FF))
				strings.write_string(sb, "\\X2\\")
				step_ap242_write_hex4(sb, hi)
				step_ap242_write_hex4(sb, lo)
				strings.write_string(sb, "\\X0\\")
			}
			i += size
		}
	}
	strings.write_byte(sb, '\'')
}

// Writes a STEP REAL. `%.9g` keeps 9 significant digits, so tiny/huge values neither collapse to
// zero nor lose precision; the mantissa is then guaranteed to carry a decimal point and the
// exponent an uppercase 'E' (ISO 10303-21 REAL grammar requires both). -0.0 is emitted as 0.0 and
// non-finite inputs degrade to 0.0.
step_ap242_write_real :: proc(sb: ^strings.Builder, v: f64) {
	val := v
	if math.is_nan(val) || math.is_inf(val, 0) {
		val = 0
	}
	if val == 0 {
		val = 0.0 // also collapses -0.0 -> +0.0
	}

	buf: [48]u8
	s := fmt.bprintf(buf[:], "%.9g", val)

	mant := s
	expo := ""
	has_point := false
	for i := 0; i < len(s); i += 1 {
		c := s[i]
		if c == '.' {
			has_point = true
		} else if c == 'e' || c == 'E' {
			mant = s[:i]
			expo = s[i + 1:]
			break
		}
	}

	strings.write_string(sb, mant)
	if !has_point {
		strings.write_string(sb, ".0")
	}
	if len(expo) > 0 {
		strings.write_byte(sb, 'E')
		strings.write_string(sb, expo)
	}
}

step_ap242_write_vec3 :: proc(sb: ^strings.Builder, v: [3]f64) {
	strings.write_byte(sb, '(')
	step_ap242_write_real(sb, v[0])
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, v[1])
	strings.write_byte(sb, ',')
	step_ap242_write_real(sb, v[2])
	strings.write_byte(sb, ')')
}

step_ap242_finite_pt :: proc(p: [3]f32) -> bool {
	for c in p {
		f := f64(c)
		if math.is_nan(f) || math.is_inf(f, 0) {
			return false
		}
	}
	return true
}

// Canonicalizes a position for use as a map key: -0.0 becomes +0.0 so the two bit patterns (which
// compare equal but hash differently) dedupe to one CARTESIAN_POINT.
step_ap242_key_pt :: proc(p: [3]f32) -> [3]f32 {
	q := p
	for i in 0 ..< 3 {
		if q[i] == 0 {
			q[i] = 0
		}
	}
	return q
}

step_ap242_unit :: proc(v: [3]f64) -> [3]f64 {
	l := math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
	if !(l > 1e-12) {
		return {0, 0, 1}
	}
	return v / l
}

// Any unit vector perpendicular to n; picks the least-aligned axis to keep the cross well-conditioned.
step_ap242_perpendicular :: proc(n: [3]f64) -> [3]f64 {
	ax := math.abs(n[0])
	ay := math.abs(n[1])
	az := math.abs(n[2])
	ref := [3]f64{0, 0, 1}
	if ax <= ay && ax <= az {
		ref = {1, 0, 0}
	} else if ay <= az {
		ref = {0, 1, 0}
	}
	cross := [3]f64{
		ref[1] * n[2] - ref[2] * n[1],
		ref[2] * n[0] - ref[0] * n[2],
		ref[0] * n[1] - ref[1] * n[0],
	}
	return step_ap242_unit(cross)
}

// Quantized direction key for DIRECTION dedup (1e-6 rad resolution).
step_ap242_dir_key :: proc(n: [3]f64) -> [3]i32 {
	return {i32(math.round(n[0] * 1e6)), i32(math.round(n[1] * 1e6)), i32(math.round(n[2] * 1e6))}
}

// Returns the (possibly reused) VERTEX_POINT id for a vertex position, emitting CARTESIAN_POINT and
// VERTEX_POINT on first sight.
step_ap242_point_id :: proc(
	sb: ^strings.Builder,
	verts: ^map[[3]f32]Step_AP242_Vertex,
	next_id: ^u32,
	p: [3]f32,
) -> u32 {
	key := step_ap242_key_pt(p)
	if v, ok := verts^[key]; ok {
		return v.vp
	}

	cp := next_id^
	next_id^ += 1
	step_ap242_entity_id_prefix(sb, cp)
	strings.write_string(sb, "CARTESIAN_POINT('',")
	step_ap242_write_vec3(sb, [3]f64{f64(p[0]), f64(p[1]), f64(p[2])})
	strings.write_string(sb, ");\n")

	vp := next_id^
	next_id^ += 1
	step_ap242_entity_id_prefix(sb, vp)
	strings.write_string(sb, "VERTEX_POINT('',")
	step_ap242_write_ref(sb, cp)
	strings.write_string(sb, ");\n")

	verts^[key] = Step_AP242_Vertex{cp = cp, vp = vp}
	return vp
}

// Returns the (possibly reused) DIRECTION id for a unit vector, emitting it on first sight.
step_ap242_direction_id :: proc(
	sb: ^strings.Builder,
	dir_ids: ^map[[3]i32]u32,
	next_id: ^u32,
	d: [3]f64,
) -> u32 {
	key := step_ap242_dir_key(d)
	if id, ok := dir_ids^[key]; ok {
		return id
	}
	id := next_id^
	next_id^ += 1
	step_ap242_entity_id_prefix(sb, id)
	strings.write_string(sb, "DIRECTION('',")
	step_ap242_write_vec3(sb, d)
	strings.write_string(sb, ");\n")

	dir_ids^[key] = id
	return id
}

// Returns the (possibly reused) PLANE id for the plane through p0 with unit normal n.
// Emits CARTESIAN_POINT + DIRECTION(s) + AXIS2_PLACEMENT_3D + PLANE on first sight.
step_ap242_plane_id :: proc(
	sb: ^strings.Builder,
	dir_ids: ^map[[3]i32]u32,
	plane_ids: ^map[Step_AP242_Plane_Key]u32,
	next_id: ^u32,
	n: [3]f64,
	p0: [3]f64,
) -> u32 {
	dist := n[0] * p0[0] + n[1] * p0[1] + n[2] * p0[2]
	z_dir := step_ap242_direction_id(sb, dir_ids, next_id, n)

	// Quantized distance keeps coplanar-but-arithmetically-different triangles on one PLANE;
	// -0.0 is folded into +0.0 so the key hashes deterministically.
	qdist := math.round(dist * STEP_AP242_PLANE_DIST_QUANTUM)
	if qdist == 0 {
		qdist = 0
	}
	key := Step_AP242_Plane_Key{dir = z_dir, dist = qdist}
	if id, ok := plane_ids^[key]; ok {
		return id
	}

	// Placement origin: foot of the world origin on the plane (n * dist), so any point of the
	// poly_loop satisfies dot(n, p - origin) == 0.
	origin := next_id^
	next_id^ += 1
	step_ap242_entity_id_prefix(sb, origin)
	strings.write_string(sb, "CARTESIAN_POINT('',")
	step_ap242_write_vec3(sb, [3]f64{n[0] * dist, n[1] * dist, n[2] * dist})
	strings.write_string(sb, ");\n")

	x_dir := step_ap242_direction_id(sb, dir_ids, next_id, step_ap242_perpendicular(n))

	axis := next_id^
	next_id^ += 1
	step_ap242_entity_id_prefix(sb, axis)
	strings.write_string(sb, "AXIS2_PLACEMENT_3D('',")
	step_ap242_write_ref(sb, origin)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, z_dir)
	strings.write_byte(sb, ',')
	step_ap242_write_ref(sb, x_dir)
	strings.write_string(sb, ");\n")

	plane := next_id^
	next_id^ += 1
	step_ap242_entity_id_prefix(sb, plane)
	strings.write_string(sb, "PLANE('',")
	step_ap242_write_ref(sb, axis)
	strings.write_string(sb, ");\n")

	plane_ids^[key] = plane
	return plane
}

// Records one directed half-edge of a surviving triangle: count += 1, net += (direction sign).
step_ap242_record_edge :: proc(
	edges: ^map[Step_AP242_Edge_Key]Step_AP242_Edge_Stat,
	from: u32,
	to: u32,
) {
	if from == to {
		return
	}
	key: Step_AP242_Edge_Key
	sign: i32
	if from < to {
		key = Step_AP242_Edge_Key{lo = from, hi = to}
		sign = 1
	} else {
		key = Step_AP242_Edge_Key{lo = to, hi = from}
		sign = -1
	}
	st := edges^[key]
	st.count += 1
	st.net += sign
	edges^[key] = st
}

// A shell is closed and consistently wound when every edge is used exactly twice with opposing
// directions (count == 2, signed net == 0). FACETED_BREP requires exactly that.
step_ap242_edges_closed :: proc(edges: ^map[Step_AP242_Edge_Key]Step_AP242_Edge_Stat) -> bool {
	if len(edges^) == 0 {
		return false
	}
	for _, st in edges^ {
		if st.count != 2 || st.net != 0 {
			return false
		}
	}
	return true
}

// Emits DATA-section entities #1 .. #STEP_AP242_PREAMBLE_ENTITIES (product definition, units and
// geometric representation context) and leaves next_id pointing at the first geometry id.
step_ap242_write_preamble :: proc(sb: ^strings.Builder, name: string, next_id: ^u32) {
	next_id^ = 1

	// #1
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "APPLICATION_CONTEXT('managed model based 3d engineering');\n")
	// #2
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering_mim_lf',2014,#1);\n")
	// #3
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n")
	// #4
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n")
	// #5
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n")
	// #6
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n")
	// #7
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5,#6)) REPRESENTATION_CONTEXT('','') );\n")
	// #8: PRODUCT(id, name, description, frame_of_reference) — exactly three arguments.
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PRODUCT(")
	step_ap242_write_escaped(sb, name)
	strings.write_byte(sb, ',')
	step_ap242_write_escaped(sb, name)
	strings.write_string(sb, ",(#")
	step_ap242_write_u32(sb, STEP_AP242_PRODUCT_DEFINITION_CONTEXT_ID)
	strings.write_string(sb, "));\n")
	// #9
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PRODUCT_DEFINITION_FORMATION('','',#8);\n")
	// #10
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PRODUCT_DEFINITION('design','',#9,#")
	step_ap242_write_u32(sb, STEP_AP242_PRODUCT_DEFINITION_CONTEXT_ID)
	strings.write_string(sb, ");\n")
	// #11
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PRODUCT_DEFINITION_SHAPE('','',#10);\n")

	// The preamble is a fixed-weight block: if these drift, geometry ids would overlap it.
	assert(next_id^ == STEP_AP242_PREAMBLE_ENTITIES + 1)
}

// Encodes m as an AP242 document. The returned string is caller-owned: free it with
// delete(s, allocator).
export_step_ap242_faceted :: proc(
	m: ^mesh.Tri_Mesh,
	part_name := "hw_cad_part",
	allocator := context.allocator,
) -> string {
	// Defensive: honour the cached tri_count but never index past the raw index/vertex buffers.
	tri_count := m.tri_count
	if idx_tris := len(m.idx) / 3; tri_count <= 0 || idx_tris < tri_count {
		tri_count = idx_tris
	}
	if tri_count < 0 {
		tri_count = 0
	}
	vertex_count := len(m.vx)
	if len(m.vy) < vertex_count {
		vertex_count = len(m.vy)
	}
	if len(m.vz) < vertex_count {
		vertex_count = len(m.vz)
	}

	// Pre-size the builder so a large mesh no longer walks the growth path ~log2(n) times; the
	// buffer is handed to the caller (strings.to_string) instead of being cloned.
	capacity := 512 + len(m.vx) * 64 + tri_count * 120 + tri_count * 10
	sb := strings.builder_make_len_cap(0, capacity, allocator)

	verts := make(map[[3]f32]Step_AP242_Vertex, 0, max(16, len(m.vx)), allocator)
	defer delete(verts)
	dir_ids := make(map[[3]i32]u32, 0, 64, allocator)
	defer delete(dir_ids)
	plane_ids := make(map[Step_AP242_Plane_Key]u32, 0, 64, allocator)
	defer delete(plane_ids)
	edges := make(map[Step_AP242_Edge_Key]Step_AP242_Edge_Stat, 0, max(16, tri_count * 3), allocator)
	defer delete(edges)
	face_ids := make([dynamic]u32, 0, tri_count, allocator)
	defer delete(face_ids)

	name := part_name
	if len(name) == 0 {
		name = "hw_cad_part"
	}

	// ---- HEADER ---------------------------------------------------------------------------
	strings.write_string(&sb, "ISO-10303-21;\n")
	strings.write_string(&sb, "HEADER;\n")
	strings.write_string(&sb, "FILE_DESCRIPTION(('hw_cad AP242 faceted brep'),'2;1');\n")
	strings.write_string(&sb, "FILE_NAME(")
	// The file name is one STEP string literal, so the extension belongs inside the quotes.
	file_name := strings.concatenate([]string{name, ".step"}, allocator)
	defer delete(file_name, allocator)
	step_ap242_write_escaped(&sb, file_name)
	strings.write_byte(&sb, ',')
	step_ap242_write_escaped(&sb, STEP_AP242_TIMESTAMP)
	strings.write_string(&sb, ",(''),(''),'hw_cad','hw_cad_step_export','');\n")
	strings.write_string(&sb, "FILE_SCHEMA(('")
	strings.write_string(&sb, STEP_AP242_SCHEMA)
	strings.write_string(&sb, "'));\n")
	strings.write_string(&sb, "ENDSEC;\n")
	strings.write_string(&sb, "DATA;\n")

	// ---- Product / unit preamble (ids 1 .. STEP_AP242_PREAMBLE_ENTITIES) -------------------
	next_id := u32(0)
	step_ap242_write_preamble(&sb, name, &next_id)

	// ---- Facets ---------------------------------------------------------------------------
	for t := 0; t < tri_count; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		if i0 >= u32(vertex_count) || i1 >= u32(vertex_count) || i2 >= u32(vertex_count) {
			continue
		}
		p0 := [3]f32{m.vx[i0], m.vy[i0], m.vz[i0]}
		p1 := [3]f32{m.vx[i1], m.vy[i1], m.vz[i1]}
		p2 := [3]f32{m.vx[i2], m.vy[i2], m.vz[i2]}
		if !step_ap242_finite_pt(p0) || !step_ap242_finite_pt(p1) || !step_ap242_finite_pt(p2) {
			continue
		}

		a := [3]f64{f64(p0[0]), f64(p0[1]), f64(p0[2])}
		b := [3]f64{f64(p1[0]), f64(p1[1]), f64(p1[2])}
		c := [3]f64{f64(p2[0]), f64(p2[1]), f64(p2[2])}
		e1 := [3]f64{b[0] - a[0], b[1] - a[1], b[2] - a[2]}
		e2 := [3]f64{c[0] - a[0], c[1] - a[1], c[2] - a[2]}
		cr := [3]f64{
			e1[1] * e2[2] - e1[2] * e2[1],
			e1[2] * e2[0] - e1[0] * e2[2],
			e1[0] * e2[1] - e1[1] * e2[0],
		}
		len2 := cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]
		if !(len2 > STEP_AP242_MIN_NORMAL_LEN2) {
			continue
		}
		n := step_ap242_unit(cr)
		if !step_ap242_finite_pt([3]f32{f32(n[0]), f32(n[1]), f32(n[2])}) {
			continue
		}

		plane := step_ap242_plane_id(&sb, &dir_ids, &plane_ids, &next_id, n, a)

		v0 := step_ap242_point_id(&sb, &verts, &next_id, p0)
		v1 := step_ap242_point_id(&sb, &verts, &next_id, p1)
		v2 := step_ap242_point_id(&sb, &verts, &next_id, p2)

		loop := next_id
		next_id += 1
		step_ap242_entity_id_prefix(&sb, loop)
		strings.write_string(&sb, "POLY_LOOP('',(")
		step_ap242_write_ref(&sb, v0)
		strings.write_byte(&sb, ',')
		step_ap242_write_ref(&sb, v1)
		strings.write_byte(&sb, ',')
		step_ap242_write_ref(&sb, v2)
		strings.write_string(&sb, "));\n")

		bound := next_id
		next_id += 1
		step_ap242_entity_id_prefix(&sb, bound)
		strings.write_string(&sb, "FACE_OUTER_BOUND('',")
		step_ap242_write_ref(&sb, loop)
		strings.write_string(&sb, ",.T.);\n")

		face := next_id
		next_id += 1
		step_ap242_entity_id_prefix(&sb, face)
		strings.write_string(&sb, "FACE_SURFACE('',(#")
		step_ap242_write_u32(&sb, bound)
		strings.write_string(&sb, "),")
		step_ap242_write_ref(&sb, plane)
		strings.write_string(&sb, ",.T.);\n")
		append(&face_ids, face)

		step_ap242_record_edge(&edges, v0, v1)
		step_ap242_record_edge(&edges, v1, v2)
		step_ap242_record_edge(&edges, v2, v0)
	}

	// ---- Topology + representation ---------------------------------------------------------
	// `topo` is the item placed in the shape representation: a FACETED_BREP when the shell is
	// closed and consistently wound, a SHELL_BASED_SURFACE_MODEL otherwise, and nothing at all
	// for a mesh that produced no facets (a geometry-free but schema-valid document).
	topo := u32(0)
	if len(face_ids) > 0 {
		closed := step_ap242_edges_closed(&edges)

		shell := next_id
		next_id += 1
		step_ap242_entity_id_prefix(&sb, shell)
		strings.write_string(&sb, closed ? "CLOSED_SHELL('',(" : "OPEN_SHELL('',(")
		for id, i in face_ids {
			if i > 0 {
				strings.write_byte(&sb, ',')
			}
			step_ap242_write_ref(&sb, id)
		}
		strings.write_string(&sb, "));\n")

		if closed {
			brep := next_id
			next_id += 1
			step_ap242_entity_id_prefix(&sb, brep)
			strings.write_string(&sb, "FACETED_BREP('',")
			step_ap242_write_ref(&sb, shell)
			strings.write_string(&sb, ");\n")
			topo = brep
		} else {
			sbm := next_id
			next_id += 1
			step_ap242_entity_id_prefix(&sb, sbm)
			strings.write_string(&sb, "SHELL_BASED_SURFACE_MODEL('',(")
			step_ap242_write_ref(&sb, shell)
			strings.write_string(&sb, "));\n")
			topo = sbm
		}
	} else {
		// No facets: keep a single geometric item so the representation is not an empty set.
		topo = next_id
		next_id += 1
		step_ap242_entity_id_prefix(&sb, topo)
		strings.write_string(&sb, "CARTESIAN_POINT('',")
		step_ap242_write_vec3(&sb, [3]f64{0, 0, 0})
		strings.write_string(&sb, ");\n")
	}

	rep := next_id
	next_id += 1
	step_ap242_entity_id_prefix(&sb, rep)
	strings.write_string(&sb, "SHAPE_REPRESENTATION(")
	step_ap242_write_escaped(&sb, name)
	strings.write_string(&sb, ",(")
	step_ap242_write_ref(&sb, topo)
	strings.write_string(&sb, "),#")
	step_ap242_write_u32(&sb, STEP_AP242_GEOMETRIC_CONTEXT_ID)
	strings.write_string(&sb, ");\n")

	sdr := next_id
	next_id += 1
	step_ap242_entity_id_prefix(&sb, sdr)
	strings.write_string(&sb, "SHAPE_DEFINITION_REPRESENTATION(#")
	step_ap242_write_u32(&sb, STEP_AP242_PRODUCT_DEFINITION_SHAPE_ID)
	strings.write_byte(&sb, ',')
	step_ap242_write_ref(&sb, rep)
	strings.write_string(&sb, ");\n")

	strings.write_string(&sb, "ENDSEC;\n")
	strings.write_string(&sb, "END-ISO-10303-21;\n")

	// Hand the builder's buffer to the caller: no clone, no builder_destroy (avoids a full copy of
	// the document and its duplicate allocation).
	return strings.to_string(sb)
}

// Writes the AP242 encoding of m to path. Returns false when the file cannot be
// created/written; the caller keeps ownership of m and of any error reporting.
write_step_ap242_file :: proc(path: string, m: ^mesh.Tri_Mesh, part_name := "hw_cad_part") -> bool {
	txt := export_step_ap242_faceted(m, part_name, context.allocator)
	defer delete(txt)
	return os.write_entire_file_from_string(path, txt) == nil
}
