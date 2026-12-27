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
// derives every id from one running counter and reports a mismatch as a failure (never an assert,
// which compiles away under -o:speed), so geometry entity ids always start at
// STEP_AP242_PREAMBLE_ENTITIES + 1 and this constant cannot drift from the emitted lines.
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

// Conservative bytes of DATA text one surviving facet contributes (POLY_LOOP + FACE_OUTER_BOUND +
// FACE_SURFACE with 7-digit ids). Only used to pre-size the document builder.
STEP_AP242_BYTES_PER_FACET :: 156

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

// Edge incidence: total uses, signed winding sum (0 when the two uses oppose each other),
// and first-seen face index (used to union faces into connected shell components).
Step_AP242_Edge_Stat :: struct {
	count:      i32,
	net:        i32,
	first_face: u32,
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

// A rune that a Part 21 string literal must never carry verbatim: C0 controls (NUL, TAB, CR, LF...),
// DEL, the C1 range and the two Unicode line separators. Any of them would terminate the enclosing
// P21 record early, so an unsanitized part name could inject arbitrary entities into the DATA block.
step_ap242_rune_forbidden :: proc(r: rune) -> bool {
	return r < 0x20 || r == 0x7F || (r >= 0x80 && r <= 0x9F) || r == 0x2028 || r == 0x2029
}

// Writes one STEP \\X2\\<hex>\\X0\\ escape group for a single 16-bit code unit.
step_ap242_write_escape_unit :: proc(sb: ^strings.Builder, unit: u16) {
	strings.write_string(sb, "\\X2\\")
	step_ap242_write_hex4(sb, unit)
	strings.write_string(sb, "\\X0\\")
}

// Writes a complete apostrophe-delimited STEP string literal.
step_ap242_write_escaped :: proc(sb: ^strings.Builder, s: string) {
	strings.write_byte(sb, '\'')
	step_ap242_write_escaped_body(sb, s)
	strings.write_byte(sb, '\'')
}

// Writes the body of a STEP string literal (no enclosing apostrophes), so a caller can append a
// suffix such as a FILE_NAME extension inside the same literal. Control runes are dropped and
// malformed UTF-8 bytes are escaped, so the document always stays inside the 7-bit P21 charset.
step_ap242_write_escaped_body :: proc(sb: ^strings.Builder, s: string) {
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
			if !step_ap242_rune_forbidden(rune(b)) {
				strings.write_byte(sb, b)
			}
			i += 1
		} else {
			r, size := utf8.decode_rune(s[i:])
			if size <= 0 {
				size = 1
			}
			if size == 1 && r == utf8.RUNE_ERROR {
				// Malformed UTF-8: escape the exact byte as its own code point instead of leaking a
				// raw high byte into the document. A genuine U+FFFD decodes with size 3 and is kept.
				step_ap242_write_escape_unit(sb, u16(b))
			} else if step_ap242_rune_forbidden(r) {
				// Dropped: a C1 control or Unicode line separator would still break record framing.
			} else if r >= 0xD800 && r <= 0xDFFF {
				// A lone UTF-16 surrogate is not a Unicode scalar value, so \X2\D800\X0\ would decode
				// to an unpaired code unit in every consumer. Substitute U+FFFD instead of emitting
				// an invalid escape; a real astral rune arrives here as one scalar (>= 0x10000) and
				// is paired below.
				step_ap242_write_escape_unit(sb, 0xFFFD)
			} else if r < 0x10000 {
				step_ap242_write_escape_unit(sb, u16(r))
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
}

// Writes an AP242 `identifier` string literal (single-quoted, never escaped) derived from s. The
// PRODUCT.id slot admits only ASCII identifier characters, so every rune outside [A-Za-z0-9_.-]
// collapses to one '_' — one '_' per rune, not per UTF-8 byte, so a multi-byte glyph does not
// inflate the suffix. An empty s uses the fallback, which keeps the attribute non-empty.
step_ap242_write_identifier :: proc(sb: ^strings.Builder, s: string, fallback: string) {
	src := s
	if len(src) == 0 {
		src = fallback
	}
	strings.write_byte(sb, '\'')
	i := 0
	for i < len(src) {
		b := src[i]
		is_ident := b == '_' || b == '-' || b == '.' ||
			(b >= '0' && b <= '9') || (b >= 'A' && b <= 'Z') || (b >= 'a' && b <= 'z')
		if is_ident {
			strings.write_byte(sb, b)
			i += 1
		} else {
			_, size := utf8.decode_rune(src[i:])
			if size <= 0 {
				size = 1
			}
			strings.write_byte(sb, '_')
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

	// Fast path for the overwhelmingly common case (axis-aligned / quantized coordinates): an
	// integral magnitude <= 999_999_999 (9 digits) prints identically as "<digits>.0" and "%.9g",
	// because that many significant digits covers every integer exactly and %.9g only falls back
	// to exponent form at 1e9, so the shortcut can skip fmt's varargs machinery entirely. Anything
	// larger or fractional keeps the printf path below.
	if math.abs(val) <= 999_999_999 {
		if iv := i64(val); f64(iv) == val {
			mag := iv
			if mag < 0 {
				strings.write_byte(sb, '-')
				mag = -mag
			}
			step_ap242_write_u32(sb, u32(mag))
			strings.write_string(sb, ".0")
			return
		}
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

// Quantized direction key for DIRECTION dedup (1e-6 rad resolution matching f32 vertex precision).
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

// Records one directed half-edge of a surviving triangle: count += 1, net += (direction sign),
// and unions face_idx with the first face that touched this edge so closed components stay
// FACETED_BREP even when an unrelated component is open.
step_ap242_record_edge :: proc(
	edges: ^map[Step_AP242_Edge_Key]Step_AP242_Edge_Stat,
	parent: ^[]u32,
	from: u32,
	to: u32,
	face_idx: u32,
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
	if st, ok := edges^[key]; ok {
		st.count += 1
		st.net += sign
		edges^[key] = st
		step_ap242_uf_union(parent^, st.first_face, face_idx)
	} else {
		edges^[key] = Step_AP242_Edge_Stat{count = 1, net = sign, first_face = face_idx}
	}
}

step_ap242_uf_find :: proc(parent: []u32, x: u32) -> u32 {
	r := x
	for parent[r] != r {
		r = parent[r]
	}
	c := x
	for parent[c] != r {
		n := parent[c]
		parent[c] = r
		c = n
	}
	return r
}

step_ap242_uf_union :: proc(parent: []u32, a, b: u32) {
	ra := step_ap242_uf_find(parent, a)
	rb := step_ap242_uf_find(parent, b)
	if ra != rb {
		if ra < rb {
			parent[rb] = ra
		} else {
			parent[ra] = rb
		}
	}
}

// Emits DATA-section entities #1 .. #STEP_AP242_PREAMBLE_ENTITIES (product definition, units and
// geometric representation context) and leaves next_id pointing at the first geometry id. Returns
// false if the emitted entity count drifted from that bound (unreachable while the block is
// fixed-weight); the caller turns that into an error instead of aborting the process.
step_ap242_write_preamble :: proc(sb: ^strings.Builder, name: string, next_id: ^u32) -> bool {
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
	// #8: PRODUCT(identification, name, description, frame_of_reference) — exactly four attributes
	// per ISO 10303-41. The description is the empty string; the identification slot is a separate
	// sanitized AP242 identifier because it must not carry spaces or punctuation.
	step_ap242_entity_begin(sb, next_id)
	strings.write_string(sb, "PRODUCT(")
	step_ap242_write_identifier(sb, name, "hw_cad_part")
	strings.write_byte(sb, ',')
	step_ap242_write_escaped(sb, name)
	strings.write_string(sb, ",'',(#")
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

	// The preamble is a fixed-weight block: if these drift, geometry ids would overlap it. Report it
	// as a failure rather than asserting, because `assert` is compiled out under `-o:speed` and an
	// overlapping id range would silently corrupt the document instead.
	return next_id^ == STEP_AP242_PREAMBLE_ENTITIES + 1
}

// Encodes m as an AP242 document. The returned string is caller-owned: free it with
// delete(s, allocator). It is empty only when the fixed-weight preamble fails its own consistency
// check, which no self-consistent build can reach.
export_step_ap242_faceted :: proc(
	m: ^mesh.Tri_Mesh,
	part_name := "hw_cad_part",
	allocator := context.allocator,
) -> string {
	// Defensive: a nil mesh encodes as an empty (geometry-free) document, and the cached tri_count is
	// honoured only as far as the raw index/vertex buffers actually reach.
	tri_count := 0
	vertex_count := 0
	if m != nil {
		tri_count = m.tri_count
		if idx_tris := len(m.idx) / 3; tri_count <= 0 || idx_tris < tri_count {
			tri_count = idx_tris
		}
		if tri_count < 0 {
			tri_count = 0
		}
		vertex_count = len(m.vx)
		if len(m.vy) < vertex_count {
			vertex_count = len(m.vy)
		}
		if len(m.vz) < vertex_count {
			vertex_count = len(m.vz)
		}
	}

	// Pre-size the builder so a large mesh no longer walks the growth path ~log2(n) times; the
	// buffer is handed to the caller (strings.to_string) instead of being cloned. Each term is
	// bounds-checked before the multiply so a corrupt vertex/index count cannot overflow int and
	// request a nonsense (or negative) capacity.
	capacity := 512
	if vertex_count > 0 && vertex_count <= (max(int) - capacity) / 100 {
		capacity += vertex_count * 100
	}
	if tri_count > 0 && tri_count <= (max(int) - capacity) / STEP_AP242_BYTES_PER_FACET {
		capacity += tri_count * STEP_AP242_BYTES_PER_FACET
	}
	sb := strings.builder_make_len_cap(0, capacity, allocator)

	verts := make(map[[3]f32]Step_AP242_Vertex, 0, max(16, vertex_count), allocator)
	defer delete(verts)
	dir_ids := make(map[[3]i32]u32, 0, 64, allocator)
	defer delete(dir_ids)
	plane_ids := make(map[Step_AP242_Plane_Key]u32, 0, 64, allocator)
	defer delete(plane_ids)
	// Half-edge map: a closed manifold uses exactly 3*f/2 undirected edges (each edge shared by two
	// facets), so 3n/2+1 covers the watertight case — the common one — with no growth step, while a
	// non-manifold input simply grows once. The overflow guard keeps a corrupt tri_count from
	// wrapping the capacity negative.
	edge_cap := 16
	if tri_count > 0 && tri_count <= (max(int) - 2) / 3 {
		edge_cap = max(16, tri_count * 3 / 2 + 1)
	}
	edges := make(map[Step_AP242_Edge_Key]Step_AP242_Edge_Stat, 0, edge_cap, allocator)
	defer delete(edges)
	face_ids := make([dynamic]u32, 0, tri_count, allocator)
	defer delete(face_ids)
	face_parent := make([]u32, tri_count, allocator)
	defer delete(face_parent, allocator)
	for i in 0 ..< tri_count {
		face_parent[i] = u32(i)
	}

	name := part_name
	if len(name) == 0 {
		name = "hw_cad_part"
	}

	// ---- HEADER ---------------------------------------------------------------------------
	strings.write_string(&sb, "ISO-10303-21;\n")
	strings.write_string(&sb, "HEADER;\n")
	strings.write_string(&sb, "FILE_DESCRIPTION(('hw_cad AP242 faceted brep'),'2;1');\n")
	strings.write_string(&sb, "FILE_NAME(")
	// The file name is one STEP string literal, so the extension belongs inside the quotes. The
	// escaped body is written directly (no concatenated name+".step" temporary to escape and free).
	strings.write_byte(&sb, '\'')
	step_ap242_write_escaped_body(&sb, name)
	strings.write_string(&sb, ".step'")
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
	if !step_ap242_write_preamble(&sb, name, &next_id) {
		// Defensive: the preamble is fixed-weight, so this cannot trigger while the emitter is
		// self-consistent. Return an empty document (and release the builder) instead of aborting,
		// so a drifted preamble surfaces as a caller-visible empty export rather than a crash.
		strings.builder_destroy(&sb)
		return ""
	}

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
		face_idx := u32(len(face_ids))
		append(&face_ids, face)

		step_ap242_record_edge(&edges, &face_parent, v0, v1, face_idx)
		step_ap242_record_edge(&edges, &face_parent, v1, v2, face_idx)
		step_ap242_record_edge(&edges, &face_parent, v2, v0, face_idx)
	}

	// ---- Topology + representation ---------------------------------------------------------
	// Emit one CLOSED_SHELL + FACETED_BREP per closed, consistently wound connected component, and
	// collect any open/non-manifold components into OPEN_SHELL + SHELL_BASED_SURFACE_MODEL so a
	// single bad triangle or stray sheet never degrades healthy solid bodies.
	topo_items := make([dynamic]u32, 0, 4, allocator)
	defer delete(topo_items)
	if len(face_ids) > 0 {
		n_faces := len(face_ids)
		comp_open := make([]bool, n_faces, allocator)
		defer delete(comp_open, allocator)
		for _, st in edges {
			if st.count != 2 || st.net != 0 {
				comp_open[step_ap242_uf_find(face_parent, st.first_face)] = true
			}
		}

		comp_id := make([]i32, n_faces, allocator)
		defer delete(comp_id, allocator)
		for i in 0 ..< n_faces {
			comp_id[i] = -1
		}
		comp_count := 0
		for i in 0 ..< n_faces {
			r := int(step_ap242_uf_find(face_parent, u32(i)))
			if comp_id[r] < 0 {
				comp_id[r] = i32(comp_count)
				comp_count += 1
			}
		}

		if comp_count == 1 {
			closed := !comp_open[step_ap242_uf_find(face_parent, 0)]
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
				append(&topo_items, brep)
			} else {
				sbm := next_id
				next_id += 1
				step_ap242_entity_id_prefix(&sb, sbm)
				strings.write_string(&sb, "SHELL_BASED_SURFACE_MODEL('',(")
				step_ap242_write_ref(&sb, shell)
				strings.write_string(&sb, "));\n")
				append(&topo_items, sbm)
			}
		} else {
			comp_faces := make([][dynamic]u32, comp_count, allocator)
			defer {
				for &cf in comp_faces {
					delete(cf)
				}
				delete(comp_faces, allocator)
			}
			comp_is_open := make([]bool, comp_count, allocator)
			defer delete(comp_is_open, allocator)
			for i in 0 ..< n_faces {
				r := int(step_ap242_uf_find(face_parent, u32(i)))
				ci := int(comp_id[r])
				if comp_faces[ci] == nil {
					comp_faces[ci] = make([dynamic]u32, 0, 16, allocator)
				}
				append(&comp_faces[ci], face_ids[i])
				if comp_open[r] {
					comp_is_open[ci] = true
				}
			}
			open_faces := make([dynamic]u32, 0, 16, allocator)
			defer delete(open_faces)
			for ci in 0 ..< comp_count {
				if comp_is_open[ci] {
					for id in comp_faces[ci] {
						append(&open_faces, id)
					}
					continue
				}
				shell := next_id
				next_id += 1
				step_ap242_entity_id_prefix(&sb, shell)
				strings.write_string(&sb, "CLOSED_SHELL('',(")
				for id, j in comp_faces[ci] {
					if j > 0 {
						strings.write_byte(&sb, ',')
					}
					step_ap242_write_ref(&sb, id)
				}
				strings.write_string(&sb, "));\n")
				brep := next_id
				next_id += 1
				step_ap242_entity_id_prefix(&sb, brep)
				strings.write_string(&sb, "FACETED_BREP('',")
				step_ap242_write_ref(&sb, shell)
				strings.write_string(&sb, ");\n")
				append(&topo_items, brep)
			}
			if len(open_faces) > 0 {
				shell := next_id
				next_id += 1
				step_ap242_entity_id_prefix(&sb, shell)
				strings.write_string(&sb, "OPEN_SHELL('',(")
				for id, j in open_faces {
					if j > 0 {
						strings.write_byte(&sb, ',')
					}
					step_ap242_write_ref(&sb, id)
				}
				strings.write_string(&sb, "));\n")
				sbm := next_id
				next_id += 1
				step_ap242_entity_id_prefix(&sb, sbm)
				strings.write_string(&sb, "SHELL_BASED_SURFACE_MODEL('',(")
				step_ap242_write_ref(&sb, shell)
				strings.write_string(&sb, "));\n")
				append(&topo_items, sbm)
			}
		}
	} else {
		// No facets: keep a single geometric item so the representation is not an empty set.
		pt := next_id
		next_id += 1
		step_ap242_entity_id_prefix(&sb, pt)
		strings.write_string(&sb, "CARTESIAN_POINT('',")
		step_ap242_write_vec3(&sb, [3]f64{0, 0, 0})
		strings.write_string(&sb, ");\n")
		append(&topo_items, pt)
	}

	rep := next_id
	next_id += 1
	step_ap242_entity_id_prefix(&sb, rep)
	strings.write_string(&sb, "SHAPE_REPRESENTATION(")
	step_ap242_write_escaped(&sb, name)
	strings.write_string(&sb, ",(")
	for item, i in topo_items {
		if i > 0 {
			strings.write_byte(&sb, ',')
		}
		step_ap242_write_ref(&sb, item)
	}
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

// Writes the AP242 encoding of m to path. Returns false when path is empty or the file cannot be
// created/written; the caller keeps ownership of m and of any error reporting.
write_step_ap242_file :: proc(path: string, m: ^mesh.Tri_Mesh, part_name := "hw_cad_part") -> bool {
	// Reject an empty path before encoding: otherwise the whole document would be built and handed
	// to the OS for a target that can never be opened.
	if len(path) == 0 {
		return false
	}
	txt := export_step_ap242_faceted(m, part_name, context.allocator)
	defer delete(txt)
	// An empty encoding means the writer refused the document (see export_step_ap242_faceted):
	// never truncate or create a file for it.
	if len(txt) == 0 {
		return false
	}
	// Atomic temp-then-rename write so a crash or ENOSPC never leaves a truncated .step file.
	tmp_path := strings.concatenate({path, ".tmp"}, context.temp_allocator)
	defer delete(tmp_path, context.temp_allocator)
	if os.write_entire_file_from_string(tmp_path, txt) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	if os.rename(tmp_path, path) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	return true
}
