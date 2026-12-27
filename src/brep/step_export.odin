package brep

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

import "hwcad:mesh"

// Role: Pure-Odin ISO 10303-21 (STEP Part 21) AP242 writer that encodes any mesh.Tri_Mesh as a
//       valid FACETED_BREP: CLOSED_SHELL -> FACE_SURFACE -> FACE_OUTER_BOUND -> POLY_LOOP.
// Wiring: Consumes mesh.Tri_Mesh; output round-trips through hwcad:step_p21 (schema classify + entity
//         sweep) and stays readable by OCCT/FreeCAD/Fusion because every facet is a PLANE-backed
//         FACE_SURFACE with a POLY_LOOP of CARTESIAN_POINTs, not a vendor extension.

// Schema identifier emitted in HEADER.FILE_SCHEMA; step_p21.classify_schema detects
// "MANAGED_MODEL_BASED_3D_ENGINEERING" inside it and maps to Schema_Kind.AP242.
STEP_AP242_SCHEMA :: "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }"

// Fixed provenance timestamp keeps exports byte-deterministic, so parity/regression tests can
// hash the output. Callers that want wall-clock provenance can post-process HEADER.FILE_NAME.
STEP_AP242_TIMESTAMP :: "2026-01-01T00:00:00"

// Number of fixed-weight preamble entities (APPLICATION_CONTEXT ... PRODUCT_DEFINITION_SHAPE).
// Geometry entity ids start right after this block.
STEP_AP242_PREAMBLE_ENTITIES :: 11

// Squared length below which a triangle's edge cross product counts as degenerate: 1e-24 mm^2
// rejects exact duplicates/collinear slivers without dropping honest micro-facets.
STEP_AP242_MIN_NORMAL_LEN2 :: 1e-24

// Plane dedup key: unit normal entity id plus the plane's signed distance to the world origin.
Step_AP242_Plane_Key :: struct {
	dir:  u32,
	dist: f64,
}

// Writes a STEP string literal, doubling embedded apostrophes ('' escape, ISO 10303-21 6.4.3).
step_ap242_write_escaped :: proc(sb: ^strings.Builder, s: string) {
	strings.write_byte(sb, '\'')
	for i := 0; i < len(s); i += 1 {
		if s[i] == '\'' {
			strings.write_byte(sb, '\'')
		}
		strings.write_byte(sb, s[i])
	}
	strings.write_byte(sb, '\'')
}

// Writes a STEP REAL. Fixed 9-decimal notation is always a legal STEP real (no bare "1") and
// avoids exponent forms that some viewers mis-lex; non-finite inputs degrade to 0.
step_ap242_write_real :: proc(sb: ^strings.Builder, v: f64) {
	if math.is_nan(v) || math.is_inf(v, 0) {
		strings.write_string(sb, "0.000000000")
		return
	}
	fmt.sbprintf(sb, "%.9f", v)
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

// Returns the (possibly reused) CARTESIAN_POINT id for a vertex position, emitting it on first sight.
step_ap242_point_id :: proc(
	sb: ^strings.Builder,
	cp_ids: ^map[[3]f32]u32,
	vp_ids: ^map[[3]f32]u32,
	next_id: ^u32,
	p: [3]f32,
) -> u32 {
	if _, ok := cp_ids^[p]; ok {
		return vp_ids^[p]
	}
	cp := next_id^
	next_id^ += 1
	fmt.sbprintf(sb, "#%d = CARTESIAN_POINT('',", cp)
	step_ap242_write_vec3(sb, [3]f64{f64(p[0]), f64(p[1]), f64(p[2])})
	strings.write_string(sb, ");\n")

	vp := next_id^
	next_id^ += 1
	fmt.sbprintf(sb, "#%d = VERTEX_POINT('',#%d);\n", vp, cp)

	cp_ids^[p] = cp
	vp_ids^[p] = vp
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
	fmt.sbprintf(sb, "#%d = DIRECTION('',", id)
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
	key := Step_AP242_Plane_Key{dir = z_dir, dist = dist}
	if id, ok := plane_ids^[key]; ok {
		return id
	}

	// Placement origin: foot of the world origin on the plane (n * dist), so any point of the
	// poly_loop satisfies dot(n, p - origin) == 0.
	origin := next_id^
	next_id^ += 1
	fmt.sbprintf(sb, "#%d = CARTESIAN_POINT('',", origin)
	step_ap242_write_vec3(sb, [3]f64{n[0] * dist, n[1] * dist, n[2] * dist})
	strings.write_string(sb, ");\n")

	x_dir := step_ap242_direction_id(sb, dir_ids, next_id, step_ap242_perpendicular(n))

	axis := next_id^
	next_id^ += 1
	fmt.sbprintf(sb, "#%d = AXIS2_PLACEMENT_3D('',#%d,#%d,#%d);\n", axis, origin, z_dir, x_dir)

	plane := next_id^
	next_id^ += 1
	fmt.sbprintf(sb, "#%d = PLANE('',#%d);\n", plane, axis)

	plane_ids^[key] = plane
	return plane
}

// Encodes m as an AP242 FACETED_BREP document. The returned string is caller-owned:
// free it with delete(s, allocator).
export_step_ap242_faceted :: proc(
	m: ^mesh.Tri_Mesh,
	part_name := "hw_cad_part",
	allocator := context.allocator,
) -> string {
	sb := strings.builder_make(allocator)
	defer strings.builder_destroy(&sb)

	reserve_hint := max(16, len(m.vx))
	cp_ids := make(map[[3]f32]u32, 0, reserve_hint, allocator)
	defer delete(cp_ids)
	vp_ids := make(map[[3]f32]u32, 0, reserve_hint, allocator)
	defer delete(vp_ids)
	dir_ids := make(map[[3]i32]u32, 0, 64, allocator)
	defer delete(dir_ids)
	plane_ids := make(map[Step_AP242_Plane_Key]u32, 0, 64, allocator)
	defer delete(plane_ids)
	face_ids := make([dynamic]u32, 0, max(0, m.tri_count), allocator)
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
	step_ap242_write_escaped(&sb, name)
	strings.write_string(&sb, ".step,")
	step_ap242_write_escaped(&sb, STEP_AP242_TIMESTAMP)
	strings.write_string(&sb, ",(''),(''),'hw_cad','hw_cad_step_export','');\n")
	strings.write_string(&sb, "FILE_SCHEMA(('")
	strings.write_string(&sb, STEP_AP242_SCHEMA)
	strings.write_string(&sb, "'));\n")
	strings.write_string(&sb, "ENDSEC;\n")
	strings.write_string(&sb, "DATA;\n")

	// ---- Product / unit preamble (ids 1 .. STEP_AP242_PREAMBLE_ENTITIES) -------------------
	strings.write_string(&sb, "#1 = APPLICATION_CONTEXT('managed model based 3d engineering');\n")
	strings.write_string(&sb, "#2 = APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering_mim_lf',2014,#1);\n")
	strings.write_string(&sb, "#3 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n")
	strings.write_string(&sb, "#4 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n")
	strings.write_string(&sb, "#5 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n")
	strings.write_string(&sb, "#6 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n")
	strings.write_string(&sb, "#7 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5,#6)) REPRESENTATION_CONTEXT('','') );\n")
	strings.write_string(&sb, "#8 = PRODUCT(")
	step_ap242_write_escaped(&sb, name)
	strings.write_byte(&sb, ',')
	step_ap242_write_escaped(&sb, name)
	strings.write_string(&sb, ",'',(#3));\n")
	strings.write_string(&sb, "#9 = PRODUCT_DEFINITION_FORMATION('','',#8);\n")
	strings.write_string(&sb, "#10 = PRODUCT_DEFINITION('design','',#9,#3);\n")
	strings.write_string(&sb, "#11 = PRODUCT_DEFINITION_SHAPE('','',#10);\n")

	// ---- Facets ---------------------------------------------------------------------------
	next_id := u32(STEP_AP242_PREAMBLE_ENTITIES + 1)

	// Defensive: honour the cached tri_count but never index past the raw index/vertex buffers.
	tri_count := m.tri_count
	if idx_tris := len(m.idx) / 3; tri_count <= 0 || idx_tris < tri_count {
		tri_count = idx_tris
	}
	vertex_count := len(m.vx)
	if len(m.vy) < vertex_count {
		vertex_count = len(m.vy)
	}
	if len(m.vz) < vertex_count {
		vertex_count = len(m.vz)
	}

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

		v0 := step_ap242_point_id(&sb, &cp_ids, &vp_ids, &next_id, p0)
		v1 := step_ap242_point_id(&sb, &cp_ids, &vp_ids, &next_id, p1)
		v2 := step_ap242_point_id(&sb, &cp_ids, &vp_ids, &next_id, p2)
		loop := next_id
		next_id += 1
		fmt.sbprintf(&sb, "#%d = POLY_LOOP('',(#%d,#%d,#%d));\n", loop, v0, v1, v2)

		bound := next_id
		next_id += 1
		fmt.sbprintf(&sb, "#%d = FACE_OUTER_BOUND('',#%d,.T.);\n", bound, loop)

		face := next_id
		next_id += 1
		fmt.sbprintf(&sb, "#%d = FACE_SURFACE('',(#%d),#%d,.T.);\n", face, bound, plane)
		append(&face_ids, face)
	}

	// ---- Topology + representation ---------------------------------------------------------
	shell := next_id
	next_id += 1
	fmt.sbprintf(&sb, "#%d = CLOSED_SHELL('',(", shell)
	for id, i in face_ids {
		if i > 0 {
			strings.write_byte(&sb, ',')
		}
		fmt.sbprintf(&sb, "#%d", id)
	}
	strings.write_string(&sb, "));\n")

	brep := next_id
	next_id += 1
	fmt.sbprintf(&sb, "#%d = FACETED_BREP('',#%d);\n", brep, shell)

	rep := next_id
	next_id += 1
	fmt.sbprintf(&sb, "#%d = SHAPE_REPRESENTATION(", rep)
	step_ap242_write_escaped(&sb, name)
	fmt.sbprintf(&sb, ",(#%d),#7);\n", brep)

	sdr := next_id
	next_id += 1
	fmt.sbprintf(&sb, "#%d = SHAPE_DEFINITION_REPRESENTATION(#11,#%d);\n", sdr, rep)

	strings.write_string(&sb, "ENDSEC;\n")
	strings.write_string(&sb, "END-ISO-10303-21;\n")

	return strings.clone(strings.to_string(sb), allocator)
}

// Writes the AP242 FACETED_BREP encoding of m to path. Returns false when the file cannot be
// created/written; the caller keeps ownership of m and of any error reporting.
write_step_ap242_file :: proc(path: string, m: ^mesh.Tri_Mesh, part_name := "hw_cad_part") -> bool {
	txt := export_step_ap242_faceted(m, part_name, context.allocator)
	defer delete(txt)
	return os.write_entire_file_from_string(path, txt) == nil
}
