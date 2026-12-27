package mcp

import "core:bufio"
import "core:encoding/json"
import "core:fmt"
import "core:io"
import "core:math"
import "core:os"
import "core:strings"
import "core:time"
import "hwcad:brep"
import "hwcad:dfm"
import "hwcad:hwcad_text"
import "hwcad:ir"
import "hwcad:mesh"
import "hwcad:nurbs"
import "hwcad:render"
import "hwcad:sketch2d"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Native Odin stdio MCP server (JSON-RPC 2.0) exposing hw_cad inspection, DFM, interference, and snapshot tools.
// Wiring: Zero Python, zero Node.js; reads newline-delimited JSON-RPC from stdin and replies on stdout.

SERVER_NAME    :: "hw_cad"
SERVER_VERSION :: "0.1.0"
PROTOCOL_VER   :: "2024-11-05"

// Refuse to slurp files larger than this (guards the stdio loop against giant/hostile inputs).
MAX_TOOL_FILE_BYTES :: 512 * 1024 * 1024

// Primitive dimensions are clamped into this millimetre window so tessellation stays bounded.
PRIMITIVE_MIN_MM :: 1e-3
PRIMITIVE_MAX_MM :: 1e4

// Snapshot pixel bounds, applied to f64 inputs BEFORE any int conversion.
SNAPSHOT_MIN_PX    :: 64
SNAPSHOT_MAX_PX    :: 2048
SNAPSHOT_DEFAULT_W :: 640
SNAPSHOT_DEFAULT_H :: 480

// Voxel pitch and grid extents are clamped in f64 space so a hostile request cannot
// allocate an unbounded grid (voxelize_solid_bvh honours max_dim as its hard cap).
VOXEL_MIN_PITCH_MM    :: 1e-3
VOXEL_MAX_PITCH_MM    :: 1e4
VOXEL_DEFAULT_PITCH   :: 1.0
VOXEL_MIN_DIM         :: 4
VOXEL_MAX_DIM         :: 256
VOXEL_DEFAULT_MAX_DIM :: 64

// Mesh-LOD bounds. The target triangle count is sanitised in f64 space BEFORE narrowing to int,
// so NaN/Inf/huge requests can never saturate a cast; the cluster cell window rejects nonsense
// pitches instead of silently clamping a hostile value into a valid grid.
SIMPLIFY_MAX_TARGET_TRIS :: 50_000_000
SIMPLIFY_MIN_CELL_MM     :: 1e-6
SIMPLIFY_MAX_CELL_MM     :: 1e6

// FDM print-estimate bounds: a sane layer window keeps the slice count bounded (a 1e-9 mm layer
// over a 100 mm part is ~1e11 planes) and the perimeter budget keeps the toolpath loop count small.
PRINT_MIN_LAYER_MM    :: 0.01
PRINT_MAX_LAYER_MM    :: 10.0
PRINT_MAX_PERIMETERS  :: 64

// Thread tessellation bounds: 12 segments/turn is the helix resolution floor.
THREAD_MIN_SEGS              :: 12
THREAD_MAX_SEGS              :: 128
THREAD_DEFAULT_SEGS_PER_TURN :: 32
// Axial row budget keeps a pathological length/pitch ratio from allocating a huge mesh.
THREAD_MAX_ROWS              :: 20000

// Gyroid lattice sampling bounds. The resolution is clamped in f64 space BEFORE narrowing to int,
// because the tet mesher allocates (res+1)^3 samples: a hostile res would otherwise exhaust memory.
GYROID_DEFAULT_RES :: 32
GYROID_MIN_RES     :: 8
GYROID_MAX_RES     :: 72

// Spring tessellation caps. The kernel enforces its own floors (12 / 8); these bound the ceiling
// so a mistyped segment count cannot ask for an unbounded station or profile table.
SPRING_MAX_SEGS_PER_TURN :: 256
SPRING_MAX_WIRE_SEGS     :: 128

// FDM overhang window for cad_orient: the scorer's cosine threshold is undefined outside (0, 90).
ORIENT_DEFAULT_OVERHANG_DEG :: 45.0
ORIENT_MIN_OVERHANG_DEG     :: 5.0
ORIENT_MAX_OVERHANG_DEG     :: 85.0

// Per-direction Hausdorff sample budget; bounds the dual-BVH query count for both directions.
DEVIATION_DEFAULT_SAMPLES :: 2048
DEVIATION_MIN_SAMPLES     :: 16
DEVIATION_MAX_SAMPLES     :: 16384

// Default neutral-axis K-factor shared by the sheet-metal tools; the kernel accepts (0, 1].
SHEET_DEFAULT_K :: 0.40

// Assembly occurrence report cap: keeps a hostile or mistyped `limit` from materialising a reply
// proportional to an arbitrary integer.
ASSEMBLY_DEFAULT_LIMIT :: 100
ASSEMBLY_MAX_LIMIT     :: 10_000

// Spur-gear tooth window. The involute generator tessellates every tooth flank, so the count is
// bounded in f64 space BEFORE narrowing to int (NaN/Inf/huge values must never saturate a cast).
GEAR_MIN_TEETH :: 3
GEAR_MAX_TEETH :: 4096

// NURBS skin bounds: 16 sections of at most 32 points keeps the collocation system at 512 rows
// before the kernel's own SKIN_MAX_NU / SKIN_MAX_CTRL guards are ever reached, and the 3 degree
// ceiling holds both directions inside the cubic range the skin refiner can elevate.
MCP_SKIN_MIN_SECTIONS :: 2
MCP_SKIN_MAX_SECTIONS :: 16
MCP_SKIN_MIN_POINTS   :: 2
MCP_SKIN_MAX_POINTS   :: 32
MCP_SKIN_MAX_DEGREE   :: 3

// Kinematics (cad_fk / cad_urdf_export) link budget: one incoming joint per link keeps the
// FK solve and the URDF write bounded.
KIN_MAX_LINKS :: 64
// URDF XML is only echoed inline while it stays small; larger documents are written to disk.
URDF_INLINE_MAX_BYTES :: 4096
// IK iteration ceiling: the solver re-evaluates forward kinematics several times per iteration, so a
// hostile `max_iters` would otherwise buy an unbounded amount of work on one request.
IK_MAX_ITERS :: 4096

// Sketch-tool entity budget. The LM solver builds a dense normal matrix and evaluates every
// constraint per iteration, so both counts are capped before any request-sized allocation happens.
SKETCH_MAX_POINTS      :: 512
SKETCH_MAX_LINES       :: 512
SKETCH_MAX_CIRCLES     :: 128
SKETCH_MAX_CONSTRAINTS :: 1024
// Solver workspace ceiling for the spec DSL. The LM solve allocates an m x n Jacobian plus a ~2n x n
// normal/step workspace, so a 1 MB inline spec could otherwise ask for tens of gigabytes: the
// estimate is checked in u64 space right after parsing and refused above this byte budget.
SKETCH_MAX_SOLVE_BYTES :: 64 * 1024 * 1024

// Spec-DSL solve budget. The DSL front end allocates nothing request-sized, so only the LM iteration
// count needs a ceiling; it is clamped in f64 space BEFORE narrowing to int (see FEATURE_*).
SPEC_SOLVE_DEFAULT_TOL       :: 1e-8
SPEC_SOLVE_DEFAULT_MAX_ITERS :: 100
SPEC_SOLVE_MIN_MAX_ITERS     :: 1
SPEC_SOLVE_MAX_MAX_ITERS     :: 500

// Mesh-heal weld tolerance default, matching brep.heal_mesh_gaps so the tool and kernel agree.
HEAL_DEFAULT_TOL_MM :: 0.05
// Weld tolerance ceiling: heal_mesh_gaps buckets vertices by tolerance, so a large tol_mm collapses
// the spatial hash into a single O(N^2) cell and the request becomes quadratic in triangle count.
HEAL_MAX_TOL_MM :: 10.0

// Feature-recognition angle windows. Coplanar flood-fill is meaningless at 0 degrees and swallows
// every facet past ~45, while the cylinder strip test needs a band strictly inside (0, 90) degrees.
FEATURE_DEFAULT_PLANAR_DEG :: 2.0
FEATURE_MIN_PLANAR_DEG     :: 0.1
FEATURE_MAX_PLANAR_DEG     :: 45.0
FEATURE_DEFAULT_SMOOTH_DEG :: 30.0
FEATURE_MIN_SMOOTH_DEG     :: 1.0
FEATURE_MAX_SMOOTH_DEG     :: 85.0
// Per-feature report cap: an unbounded `max_features` would make the reply proportional to a
// mistyped integer, so it is clamped in f64 space BEFORE narrowing to int.
FEATURE_DEFAULT_MAX :: 64
FEATURE_MIN_MAX     :: 1
FEATURE_MAX_MAX     :: 512

Tool_Def :: struct {
	name:        string `json:"name"`,
	description: string `json:"description"`,
	inputSchema: Schema `json:"inputSchema"`,
}

Schema :: struct {
	type:       string              `json:"type"`,
	properties: map[string]Prop_Def `json:"properties"`,
	required:   []string            `json:"required"`,
}

Prop_Def :: struct {
	type:        string `json:"type"`,
	description: string `json:"description"`,
}

Text_Content :: struct {
	type: string `json:"type"`,
	text: string `json:"text"`,
}

Tool_Result :: struct {
	content: []Text_Content `json:"content"`,
	isError: bool           `json:"isError"`,
}

// Escapes a message into a JSON string literal; marshal failures degrade to `""` instead of broken JSON.
json_str_or_empty :: proc(s: string, allocator := context.temp_allocator) -> string {
	b, err := json.marshal(s, allocator = allocator)
	if err != nil {
		return `""`
	}
	return string(b)
}

// Never emits malformed JSON: a bad message becomes `""` and an empty id becomes `null`.
make_error_json :: proc(id_raw: string, code: int, msg: string, allocator := context.temp_allocator) -> string {
	id := id_raw if len(id_raw) > 0 else "null"
	return fmt.aprintf("{{\"jsonrpc\":\"2.0\",\"id\":%s,\"error\":{{\"code\":%d,\"message\":%s}}}}", id, code, json_str_or_empty(msg, allocator), allocator = allocator)
}

// Never emits malformed JSON: an empty id becomes `null`, a missing result becomes `null`.
make_result_json :: proc(id_raw: string, result_json: string, allocator := context.temp_allocator) -> string {
	id := id_raw if len(id_raw) > 0 else "null"
	res := result_json if len(result_json) > 0 else "null"
	return fmt.aprintf("{{\"jsonrpc\":\"2.0\",\"id\":%s,\"result\":%s}}", id, res, allocator = allocator)
}

// True only when `v` is a JSON scalar that may be echoed verbatim as a request id.
id_is_scalar :: proc(v: json.Value) -> bool {
	if _, ok := v.(json.String); ok { return true }
	if _, ok := v.(json.Integer); ok { return true }
	if _, ok := v.(json.Float); ok { return true }
	if _, ok := v.(json.Null); ok { return true }
	return false
}

// Raw JSON for a request id; non-scalar or unrepresentable ids yield `null`.
extract_raw_id :: proc(obj: json.Object, allocator := context.temp_allocator) -> string {
	id_val, has_id := obj["id"]
	if !has_id {
		return "null"
	}
	if id, ok := id_val.(json.String); ok {
		return json_str_or_empty(id, allocator)
	}
	if i, ok := id_val.(json.Integer); ok {
		return fmt.aprintf("%d", i, allocator = allocator)
	}
	if f, ok := id_val.(json.Float); ok {
		if !f64_is_finite(f) { return "null" }
		b, m_err := json.marshal(f, allocator = allocator)
		if m_err != nil { return "null" }
		return string(b)
	}
	return "null"
}

// True only for representable f64 values (never NaN or ±Inf).
f64_is_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v)
}

// Formats a float for hand-built JSON, emitting `null` for NaN/Inf so responses stay valid JSON.
json_f64_3 :: proc(v: f64, allocator := context.temp_allocator) -> string {
	if !f64_is_finite(v) { return "null" }
	return fmt.aprintf("%.3f", v, allocator = allocator)
}

// Sub-millisecond timings need six decimals: `%.3f` would round a 0.4 ms GPU kernel to 0.000.
json_f64_6 :: proc(v: f64, allocator := context.temp_allocator) -> string {
	if !f64_is_finite(v) { return "null" }
	return fmt.aprintf("%.6f", v, allocator = allocator)
}

// Clamps a requested primitive dimension into the supported mm window; 0 marks invalid input.
primitive_dim_mm :: proc(v: f64) -> f64 {
	if !f64_is_finite(v) || v <= 0 { return 0 }
	return clamp(v, PRIMITIVE_MIN_MM, PRIMITIVE_MAX_MM)
}

// Chordal tolerance scaled to model size keeps triangle counts bounded for large primitives.
primitive_chord_mm :: proc(a: f64, b: f64, c: f64) -> f64 {
	return clamp(max(a, max(b, c)) / 400.0, 0.01, 0.5)
}

// Rejects paths that are missing, not regular files (e.g. /dev/zero), or beyond MAX_TOOL_FILE_BYTES.
tool_file_check :: proc(path: string, allocator := context.temp_allocator) -> string {
	fi, serr := os.stat(path, allocator)
	if serr != nil {
		return fmt.tprintf("stat failed for '%s': %v", path, serr)
	}
	defer os.file_info_delete(fi, allocator)
	if fi.type != .Regular {
		return fmt.tprintf("'%s' is not a regular file (%v)", path, fi.type)
	}
	if fi.size > i64(MAX_TOOL_FILE_BYTES) {
		return fmt.tprintf("'%s' is too large (%d bytes, limit %d bytes)", path, fi.size, MAX_TOOL_FILE_BYTES)
	}
	return ""
}

// Stat-guards a path, then slurps it; `msg` is non-empty on failure.
tool_file_read :: proc(path: string, allocator := context.temp_allocator) -> (data: []byte, msg: string) {
	if guard := tool_file_check(path); len(guard) > 0 {
		return nil, guard
	}
	d, rerr := os.read_entire_file_from_path(path, allocator)
	if rerr != nil {
		return nil, fmt.tprintf("read failed for '%s': %v", path, rerr)
	}
	return d, ""
}

// Trims the redundant "./" prefixes a client may prepend so logically identical paths compare equal.
tool_path_key :: proc(p: string) -> string {
	s := p
	for strings.has_prefix(s, "./") { s = s[2:] }
	return s
}

// True when both arguments name the same file: writing an output over the input would truncate the
// source before it is read, so in-place overwrites are refused instead of silently corrupting data.
tool_same_path :: proc(a: string, b: string) -> bool {
	if len(a) == 0 || len(b) == 0 { return false }
	return tool_path_key(a) == tool_path_key(b)
}

// Uniform, actionable refusal for tools that accept both an input and an output path.
tool_overwrite_msg :: proc(in_field: string, in_path: string, out_field: string, allocator := context.temp_allocator) -> string {
	return fmt.aprintf(
		"refusing to overwrite the source: '%s' (%s) and '%s' are the same file; choose a different output path",
		in_path, in_field, out_field, allocator = allocator)
}

get_str_arg :: proc(args: json.Object, key: string, default_val := "") -> string {
	v, ok := args[key]
	if !ok { return default_val }
	#partial switch x in v {
	case json.String:
		return x
	}
	return default_val
}

get_f64_arg :: proc(args: json.Object, key: string, default_val := 0.0) -> f64 {
	v, ok := args[key]
	if !ok { return default_val }
	#partial switch x in v {
	case json.Float:
		return x
	case json.Integer:
		return f64(x)
	}
	return default_val
}

// Tolerant boolean reader: accepts JSON booleans, 0/1 integers, and "true"/"1" strings.
get_bool_arg :: proc(args: json.Object, key: string, default_val := false) -> bool {
	v, ok := args[key]
	if !ok { return default_val }
	#partial switch x in v {
	case json.Boolean:
		return x
	case json.Integer:
		return x != 0
	case json.Float:
		return x != 0
	case json.String:
		return x == "true" || x == "1"
	}
	return default_val
}

// Escapes a string into a JSON string literal (quotes included) for hand-built JSON payloads.
json_quote :: proc(s: string, allocator := context.temp_allocator) -> string {
	b, err := json.marshal(s, allocator = allocator)
	if err != nil { return `""` }
	return string(b)
}

// Numeric JSON value as f64; `ok` is false for strings, booleans, arrays, and objects.
mcp_num_value :: proc(v: json.Value) -> (val: f64, ok: bool) {
	#partial switch x in v {
	case json.Float:
		return x, true
	case json.Integer:
		return f64(x), true
	}
	return 0, false
}

// Joint kind wire name -> kernel enum; anything else is rejected instead of defaulting.
mcp_joint_kind :: proc(name: string) -> (kind: brep.Joint_Kind, ok: bool) {
	switch name {
	case "fixed":       return .Fixed, true
	case "revolute":    return .Revolute, true
	case "prismatic":   return .Prismatic, true
	case "cylindrical": return .Cylindrical, true
	}
	return .Fixed, false
}

// Optional joint scalar: absent keeps `default_val`; a present non-number or non-finite value is an error.
mcp_joint_num :: proc(obj: json.Object, key: string, default_val: f64) -> (val: f64, msg: string) {
	v, has := obj[key]
	if !has { return default_val, "" }
	n, num_ok := mcp_num_value(v)
	if !num_ok {
		return 0, fmt.tprintf("'%s' must be a number", key)
	}
	if !f64_is_finite(n) {
		return 0, fmt.tprintf("'%s' must be finite", key)
	}
	return n, ""
}

// Optional joint integer: the f64 window is validated BEFORE narrowing so NaN/Inf never reach a cast.
mcp_joint_int :: proc(obj: json.Object, key: string, default_val: int) -> (val: int, msg: string) {
	n, num_msg := mcp_joint_num(obj, key, f64(default_val))
	if len(num_msg) > 0 { return 0, num_msg }
	if n != math.floor(n) {
		return 0, fmt.tprintf("'%s' must be an integer", key)
	}
	// Same magnitude guard as mcp_obj_int: a huge request must never saturate the int cast.
	if n < -2.0e9 || n > 2.0e9 {
		return 0, fmt.tprintf("'%s' must be inside +-2e9", key)
	}
	return int(n), ""
}

// Reads an optional [x, y, z] JSON array of finite numbers into `out`; absent keys leave it untouched.
// A `required` key that is absent is an error, so a schema-required triple never silently becomes
// {0, 0, 0} (which would move a plane origin or zero a cone axis without saying so).
mcp_triple_arg :: proc(obj: json.Object, key: string, out: ^[3]f64, required := false) -> (msg: string) {
	v, has := obj[key]
	if !has {
		if required {
			return fmt.tprintf("missing required parameter '%s' ([x, y, z] array of 3 numbers)", key)
		}
		return ""
	}
	arr, is_arr := v.(json.Array)
	if !is_arr || len(arr) != 3 {
		return fmt.tprintf("'%s' must be a [x, y, z] array of 3 numbers", key)
	}
	for item, i in arr {
		n, num_ok := mcp_num_value(item)
		if !num_ok {
			return fmt.tprintf("'%s'[%d] must be a number", key, i)
		}
		if !f64_is_finite(n) {
			return fmt.tprintf("'%s'[%d] must be finite", key, i)
		}
		out[i] = n
	}
	return ""
}

// Parses one `joints` element into a kernel Joint_Spec; string fields borrow the request tree.
mcp_parse_joint :: proc(v: json.Value, index: int) -> (j: brep.Joint_Spec, msg: string) {
	obj, is_obj := v.(json.Object)
	if !is_obj {
		return {}, fmt.tprintf("joints[%d] must be an object", index)
	}
	kind_name := get_str_arg(obj, "kind")
	kind, kind_ok := mcp_joint_kind(kind_name)
	if !kind_ok {
		return {}, fmt.tprintf(
			"joints[%d] has invalid kind '%s' (expected fixed|revolute|prismatic|cylindrical)",
			index, kind_name,
		)
	}
	j.kind = kind
	j.name = get_str_arg(obj, "name", fmt.tprintf("joint_%d", index))
	j.axis = {0, 0, 1}

	parent_idx, parent_msg := mcp_joint_int(obj, "parent_idx", -1)
	if len(parent_msg) > 0 { return {}, fmt.tprintf("joints[%d]: %s", index, parent_msg) }
	child_idx, child_msg := mcp_joint_int(obj, "child_idx", -1)
	if len(child_msg) > 0 { return {}, fmt.tprintf("joints[%d]: %s", index, child_msg) }
	angle_rad, angle_msg := mcp_joint_num(obj, "angle_rad", 0)
	if len(angle_msg) > 0 { return {}, fmt.tprintf("joints[%d]: %s", index, angle_msg) }
	offset_mm, offset_msg := mcp_joint_num(obj, "offset_mm", 0)
	if len(offset_msg) > 0 { return {}, fmt.tprintf("joints[%d]: %s", index, offset_msg) }
	limit_min, lmin_msg := mcp_joint_num(obj, "limit_min", 0)
	if len(lmin_msg) > 0 { return {}, fmt.tprintf("joints[%d]: %s", index, lmin_msg) }
	limit_max, lmax_msg := mcp_joint_num(obj, "limit_max", 0)
	if len(lmax_msg) > 0 { return {}, fmt.tprintf("joints[%d]: %s", index, lmax_msg) }
	if triple_msg := mcp_triple_arg(obj, "origin", &j.origin); len(triple_msg) > 0 {
		return {}, fmt.tprintf("joints[%d]: %s", index, triple_msg)
	}
	if triple_msg := mcp_triple_arg(obj, "axis", &j.axis); len(triple_msg) > 0 {
		return {}, fmt.tprintf("joints[%d]: %s", index, triple_msg)
	}

	j.parent_idx = parent_idx
	j.child_idx = child_idx
	j.angle_rad = angle_rad
	j.offset_mm = offset_mm
	j.limit_min = limit_min
	j.limit_max = limit_max
	return j, ""
}

// Parses the `joints` array; the caller owns the result and must `delete` it.
mcp_parse_joints :: proc(v: json.Value, allocator := context.temp_allocator) -> (joints: []brep.Joint_Spec, msg: string, ok: bool) {
	arr, is_arr := v.(json.Array)
	if !is_arr {
		return nil, "'joints' must be an array of joint objects", false
	}
	out := make([]brep.Joint_Spec, len(arr), allocator)
	defer {
		if !ok { delete(out, allocator) }
	}
	for item, i in arr {
		j, joint_msg := mcp_parse_joint(item, i)
		if len(joint_msg) > 0 {
			return nil, joint_msg, false
		}
		out[i] = j
	}
	return out, "", true
}

// Parses `link_names` as a bounded array of non-empty strings; the caller owns the result.
mcp_parse_string_array :: proc(v: json.Value, max_len: int, allocator := context.temp_allocator) -> (names: []string, msg: string, ok: bool) {
	arr, is_arr := v.(json.Array)
	if !is_arr {
		return nil, "'link_names' must be an array of strings", false
	}
	if len(arr) < 1 || len(arr) > max_len {
		return nil, fmt.tprintf("'link_names' must hold 1..%d entries (got %d)", max_len, len(arr)), false
	}
	out := make([]string, len(arr), allocator)
	defer {
		if !ok { delete(out, allocator) }
	}
	for item, i in arr {
		s, is_str := item.(json.String)
		if !is_str || len(s) == 0 {
			return nil, fmt.tprintf("'link_names'[%d] must be a non-empty string", i), false
		}
		out[i] = s
	}
	return out, "", true
}

// Shared loader for the mesh-consuming tools: dispatches on the extension so `.stl`, `.obj`, and
// `.3mf` inputs all reach the right importer through one stat-guarded code path.
// The returned mesh owns `allocator`: release it with mesh_destroy.
load_mesh_any :: proc(
	path: string,
	allocator := context.temp_allocator,
	check_watertight := false,
) -> (
	m: mesh.Tri_Mesh,
	msg: string,
	ok: bool,
) {
	// Every importer goes through the same stat gate: directories, devices (/dev/zero), and
	// oversized files are rejected before any parser can touch them.
	if guard := tool_file_check(path); len(guard) > 0 {
		return {}, guard, false
	}
	lower := strings.to_lower(path, context.temp_allocator)
	if strings.has_suffix(lower, ".stl") {
		return mesh.stl_load_file(path, allocator, check_watertight)
	}
	if strings.has_suffix(lower, ".obj") {
		return mesh.obj_load_file(path, allocator, check_watertight)
	}
	if strings.has_suffix(lower, ".3mf") {
		return mesh.threemf_load_file(path, allocator, check_watertight)
	}
	return {}, fmt.tprintf("unsupported mesh extension for '%s' (expected .stl, .obj, or .3mf)", path), false
}

// Numeric field of a nested argument object; a missing key falls back to `default_val` while a
// non-numeric or non-finite value reports `ok = false` so the caller can name the offending field.
mcp_obj_num :: proc(o: json.Object, key: string, default_val := 0.0) -> (val: f64, ok: bool) {
	v, has := o[key]
	if !has { return default_val, true }
	n, n_ok := mcp_num_value(v)
	if !n_ok || !f64_is_finite(n) { return 0, false }
	return n, true
}

// Integer field of a nested argument object, narrowed only after the finite check in mcp_obj_num
// (and a magnitude guard) so a huge or NaN request can never saturate the int cast.
mcp_obj_int :: proc(o: json.Object, key: string, default_val := 0) -> (val: int, ok: bool) {
	n, n_ok := mcp_obj_num(o, key, f64(default_val))
	if !n_ok { return 0, false }
	if n < -2.0e9 || n > 2.0e9 { return 0, false }
	return int(n), true
}

// True when a nested argument object actually carries `key`, so required fields are never silently
// defaulted to zero.
mcp_obj_has :: proc(o: json.Object, key: string) -> bool {
	_, has := o[key]
	return has
}

// String field of a nested argument object ("" when absent or not a JSON string).
mcp_obj_str :: proc(o: json.Object, key: string) -> string {
	v, has := o[key]
	if !has { return "" }
	#partial switch x in v {
	case json.String:
		return x
	}
	return ""
}

// Client constraint-kind name mapped onto the solver enum; `ok` is false for unknown names, so a
// typo is refused instead of silently dropped.
mcp_sketch_constraint_kind :: proc(kind: string) -> (kind_out: sketch2d.Constraint_Kind, ok: bool) {
	switch kind {
	case "fixed_point":     return .Fixed_Point, true
	case "coincident":      return .Coincident, true
	case "horizontal":      return .Horizontal, true
	case "vertical":        return .Vertical, true
	case "distance_pp":     return .Distance_PP, true
	case "parallel":        return .Parallel, true
	case "perpendicular":   return .Perpendicular, true
	case "equal_length":    return .Equal_Length, true
	case "angle":           return .Angle, true
	case "radius":          return .Radius, true
	case "point_on_line":   return .Point_On_Line, true
	case "point_on_circle": return .Point_On_Circle, true
	case "tangent_lc":      return .Tangent_LC, true
	case "tangent_cc":      return .Tangent_CC, true
	case "midpoint":        return .Midpoint, true
	}
	return .Fixed_Point, false
}

// Solver verdict as the snake_case status string clients switch on.
mcp_sketch_status_name :: proc(status: sketch2d.Solver_Status) -> string {
	#partial switch status {
	case .Solved:           return "solved"
	case .Underconstrained: return "underconstrained"
	case .Overconstrained:  return "overconstrained"
	case .Inconsistent:     return "inconsistent"
	}
	return "invalid_input"
}

// Solver verdict as the sheet chip. An invalid input never reaches the sheet, but drawing it as
// inconsistent keeps the mapping total instead of inventing a fifth chip.
mcp_sketch_svg_status :: proc(status: sketch2d.Solver_Status) -> render.Sketch_SVG_Status {
	#partial switch status {
	case .Solved:           return .Solved
	case .Underconstrained: return .Underconstrained
	case .Overconstrained:  return .Overconstrained
	}
	return .Inconsistent
}

// Per-kind field a JSON constraint must carry. The kernel reads a missing index as 0 (the first
// point/line/circle) and a missing value as 0, so an omitted field silently retargets the wrong
// entity or zeroes a dimension: each kind therefore names the fields it actually consumes.
mcp_sketch_constraint_missing_field :: proc(co: json.Object, kind: sketch2d.Constraint_Kind) -> string {
	switch kind {
	case .Fixed_Point:
		if !mcp_obj_has(co, "p0") { return "p0" }
	case .Coincident:
		if !mcp_obj_has(co, "p0") { return "p0" }
		if !mcp_obj_has(co, "p1") { return "p1" }
	case .Horizontal, .Vertical:
		if !mcp_obj_has(co, "line0") { return "line0" }
	case .Distance_PP:
		if !mcp_obj_has(co, "p0") { return "p0" }
		if !mcp_obj_has(co, "p1") { return "p1" }
		if !mcp_obj_has(co, "value") { return "value" }
	case .Parallel, .Perpendicular, .Equal_Length:
		if !mcp_obj_has(co, "line0") { return "line0" }
		if !mcp_obj_has(co, "line1") { return "line1" }
	case .Angle:
		if !mcp_obj_has(co, "line0") { return "line0" }
		if !mcp_obj_has(co, "line1") { return "line1" }
		if !mcp_obj_has(co, "value") { return "value" }
	case .Radius:
		if !mcp_obj_has(co, "circle0") { return "circle0" }
		if !mcp_obj_has(co, "value") { return "value" }
	case .Point_On_Line:
		if !mcp_obj_has(co, "p0") { return "p0" }
		if !mcp_obj_has(co, "line0") { return "line0" }
	case .Point_On_Circle:
		if !mcp_obj_has(co, "p0") { return "p0" }
		if !mcp_obj_has(co, "circle0") { return "circle0" }
	case .Tangent_LC:
		if !mcp_obj_has(co, "line0") { return "line0" }
		if !mcp_obj_has(co, "circle0") { return "circle0" }
	case .Tangent_CC:
		if !mcp_obj_has(co, "circle0") { return "circle0" }
		if !mcp_obj_has(co, "circle1") { return "circle1" }
	case .Midpoint:
		if !mcp_obj_has(co, "p0") { return "p0" }
		if !mcp_obj_has(co, "line0") { return "line0" }
	}
	return ""
}

// Post-parse budget guard for the spec DSL. `parse_sketch_spec` grows the solver system straight from
// the request text, so a ~1 MB inline spec can declare tens of thousands of points and make the dense
// LM workspace (m*n Jacobian plus ~2*n*n normal/step arrays) ask for tens of gigabytes. The entity
// counts are capped and the byte estimate is computed in u64 space so it cannot wrap.
sketch_spec_budget_msg :: proc(sys: ^sketch2d.Solver_System) -> string {
	n := len(sys.points)
	m := len(sys.constraints)
	if n < 1 || n > SKETCH_MAX_POINTS {
		return fmt.tprintf(
			"spec declares %d points; a sketch may hold 1..%d points", n, SKETCH_MAX_POINTS)
	}
	if len(sys.lines) > SKETCH_MAX_LINES {
		return fmt.tprintf(
			"spec declares %d lines; a sketch may hold at most %d lines", len(sys.lines), SKETCH_MAX_LINES)
	}
	if len(sys.circles) > SKETCH_MAX_CIRCLES {
		return fmt.tprintf(
			"spec declares %d circles; a sketch may hold at most %d circles",
			len(sys.circles), SKETCH_MAX_CIRCLES)
	}
	if m > SKETCH_MAX_CONSTRAINTS {
		return fmt.tprintf(
			"spec declares %d constraints; a sketch may hold at most %d constraints",
			m, SKETCH_MAX_CONSTRAINTS)
	}
	// f64 elements the LM solve needs for its Jacobian plus the normal matrix and step vector.
	elements := u64(m) * u64(n) + 2 * u64(n) * u64(n)
	bytes := elements * 8
	if bytes > u64(SKETCH_MAX_SOLVE_BYTES) {
		return fmt.tprintf(
			"spec of %d points and %d constraints needs %d MB of solver workspace (ceiling %d MB); split the sketch into smaller specs",
			n, m, bytes / (1024 * 1024), SKETCH_MAX_SOLVE_BYTES / (1024 * 1024))
	}
	return ""
}

// SDF payload for cad_gyroid: a gyroid shell intersected with the centering box so the lattice is
// clipped to a bounded cube. Passing the payload by pointer keeps the sampler allocation-free.
Gyroid_SDF_Params :: struct {
	half_mm: f64,
	cell_mm: f64,
	wall_mm: f64,
}

gyroid_box_shell_sdf :: proc(p: [3]f64, user: rawptr) -> f64 {
	params := (^Gyroid_SDF_Params)(user)
	half := [3]f64{params.half_mm, params.half_mm, params.half_mm}
	center := [3]f64{0, 0, 0}
	return max(mesh.sdf_gyroid_shell(p, params.cell_mm, params.wall_mm), mesh.sdf_box(p, center, half))
}

// Maps a DFM severity to its wire name; ranks compare severities monotonically.
dfm_sev_rank :: proc(s: dfm.Severity) -> int {
	switch s {
	case .Info:    return 0
	case .Warning: return 1
	case .Error:   return 2
	}
	return 0
}

// Severity name for an aggregate rank (-1 means "no findings").
dfm_worst_name :: proc(rank: int) -> string {
	switch rank {
	case 0: return "info"
	case 1: return "warning"
	case 2: return "error"
	}
	return "none"
}

// Highest severity rank in one report, or -1 when it produced no findings.
dfm_report_worst_rank :: proc(rep: ^dfm.Report) -> int {
	worst := -1
	for fnd in rep.findings {
		r := dfm_sev_rank(fnd.severity)
		if r > worst { worst = r }
	}
	return worst
}

// Wire name for a STEP PMI kind (lower snake case, stable for machine clients).
pmi_kind_name :: proc(k: step_brep.PMI_Kind) -> string {
	switch k {
	case .Flatness:         return "flatness"
	case .Straightness:     return "straightness"
	case .Circularity:      return "circularity"
	case .Cylindricity:     return "cylindricity"
	case .Perpendicularity: return "perpendicularity"
	case .Parallelism:      return "parallelism"
	case .Angularity:       return "angularity"
	case .Position:         return "position"
	case .Concentricity:    return "concentricity"
	case .Symmetry:         return "symmetry"
	case .Profile_Surface:  return "profile_surface"
	case .Profile_Line:     return "profile_line"
	case .Runout_Circular:  return "runout_circular"
	case .Runout_Total:     return "runout_total"
	case .Dimensional_Size: return "dimensional_size"
	case .Dimensional_Location: return "dimensional_location"
	case .Datum:            return "datum"
	}
	return "unknown"
}

// True when the entity is a standalone or complex-part carrier of `want`.
p21_entity_has_type :: proc(f: ^p21.File, ent: ^p21.Entity, want: string) -> bool {
	if !ent.is_complex {
		return ent.type_name == want
	}
	for i := u32(0); i < ent.parts.count; i += 1 {
		if f.complex_parts[ent.parts.offset + i].type_name == want {
			return true
		}
	}
	return false
}

// Resolves a product-definition reference chain down to the PRODUCT name ("" when absent).
product_name_of :: proc(f: ^p21.File, start_id: u32) -> string {
	stack: [16]u32
	sp := 0
	stack[sp] = start_id
	sp += 1
	visited := 0
	for sp > 0 && visited < 32 {
		sp -= 1
		id := stack[sp]
		visited += 1
		ent, found := p21.file_find_entity(f, id)
		if !found { continue }
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		if ent.type_name == "PRODUCT" {
			if pa.top.count >= 2 {
				v := pa.values[pa.top.offset + 1]
				if v.kind == .String && len(v.str_val) > 0 { return v.str_val }
			}
			continue
		}
		for i := u32(0); i < pa.top.count && sp < len(stack); i += 1 {
			v := pa.values[pa.top.offset + i]
			if v.kind == .Ref {
				stack[sp] = v.ref_id
				sp += 1
			}
		}
	}
	return ""
}

// Memoised product_name_of: an assembly repeats the same product-definition id many times, so one
// map per request keeps name resolution linear instead of re-walking the ref chain per occurrence.
cached_product_name :: proc(
	f: ^p21.File,
	cache: ^map[u32]string,
	pd_id: u32,
	allocator := context.temp_allocator,
) -> string {
	_ = allocator
	if hit, found := cache[pd_id]; found {
		return hit
	}
	name := product_name_of(f, pd_id)
	cache[pd_id] = name
	return name
}

// The unit extractor falls back to 1.0 when a file declares no unit at all, which would silently
// mis-scale every reported measurement; callers surface that as a typed error instead.
step_unit_scale :: proc(f: ^p21.File) -> (scale_mm: f64, msg: string) {
	has_unit := false
	for &ent in f.entities {
		if !ent.is_complex { continue }
		for j := u32(0); j < ent.parts.count; j += 1 {
			kind := f.complex_parts[ent.parts.offset + j].type_name
			if kind == "GLOBAL_UNIT_ASSIGNED_CONTEXT" || kind == "SI_UNIT" || kind == "CONVERSION_BASED_UNIT" {
				has_unit = true
				break
			}
		}
		if has_unit { break }
	}
	if !has_unit {
		return 0, "STEP file declares no unit (no GLOBAL_UNIT_ASSIGNED_CONTEXT/SI_UNIT entity); refusing to assume millimetres"
	}
	scale_mm, _ = step_brep.detect_unit_scales(f)
	if !f64_is_finite(scale_mm) || !(scale_mm > 0) {
		return 0, fmt.tprintf("STEP file has an unusable length unit scale %g; refusing to assume millimetres", scale_mm)
	}
	return scale_mm, ""
}

// Builds one clamped uniform B-spline passing through `pts`: degree p = min(degree, points - 1),
// knots 0..p clamped at 0, interior knots (i - p) / (n - p), and the last p + 1 knots clamped at 1.
// The returned curve owns both buffers, so the caller must release it with nurbs.curve_destroy.
mcp_skin_curve :: proc(pts: [][3]f64, degree: int, allocator := context.temp_allocator) -> nurbs.Curve {
	n := len(pts)
	p := min(degree, n - 1)
	if p < 1 {
		p = 1
	}
	c := nurbs.Curve{
		degree    = p,
		knots     = make([]f64, n + p + 1, allocator),
		ctrl      = make([][3]f64, n, allocator),
		allocator = allocator,
	}
	copy(c.ctrl, pts)
	seg := n - p
	for i in 0 ..< len(c.knots) {
		if i <= p {
			c.knots[i] = 0
		} else if i >= n {
			c.knots[i] = 1
		} else {
			c.knots[i] = f64(i - p) / f64(seg)
		}
	}
	return c
}

// Writes a bracketed, comma-separated JSON number array for hand-built payloads; non-finite values
// degrade to `null` through json_f64_6 so the reply always parses.
mcp_write_f64_array :: proc(sb: ^strings.Builder, vals: []f64) {
	strings.write_byte(sb, '[')
	for v, i in vals {
		if i > 0 {
			strings.write_byte(sb, ',')
		}
		strings.write_string(sb, json_f64_6(v))
	}
	strings.write_byte(sb, ']')
}

// Writes one [x, y, z] triple as a JSON number array (a parameter is addressable, so `v[:]` is a
// valid slice of the caller's values).
mcp_write_f64_triple :: proc(sb: ^strings.Builder, v: [3]f64) {
	t := v
	mcp_write_f64_array(sb, t[:])
}

// Wire names for brep.Rec_Feature_Kind (lower snake case, stable for machine clients).
mcp_rec_feature_kind_name :: proc(k: brep.Rec_Feature_Kind) -> string {
	switch k {
	case .Plane:
		return "plane"
	case .Cylinder_Hole:
		return "cylinder_hole"
	case .Cylinder_Boss:
		return "cylinder_boss"
	case .Unknown:
		return "unknown"
	}
	return "unknown"
}

// Wire names for nurbs.SSI_Sphere_Sphere_Kind.
mcp_ssi_sphere_kind_name :: proc(k: nurbs.SSI_Sphere_Sphere_Kind) -> string {
	switch k {
	case .None:
		return "none"
	case .Point:
		return "point"
	case .Circle:
		return "circle"
	case .Coincident:
		return "coincident"
	}
	return "none"
}

// Wire names for nurbs.SSI_Conic_Kind.
mcp_ssi_conic_kind_name :: proc(k: nurbs.SSI_Conic_Kind) -> string {
	switch k {
	case .None:
		return "none"
	case .Point:
		return "point"
	case .One_Line:
		return "one_line"
	case .Two_Lines:
		return "two_lines"
	case .Circle:
		return "circle"
	case .Ellipse:
		return "ellipse"
	case .Parabola:
		return "parabola"
	case .Hyperbola:
		return "hyperbola"
	}
	return "none"
}

tools_list_json :: proc(allocator := context.temp_allocator) -> string {
	parts := [?]string{
		`{"tools":[`,
		`{"name":"cad_batch_dfm","description":"Run all four native DFM processes (printing, molding, cnc, sheet) on one STL mesh in a single shared-thickness pass and return JSON finding counts plus max severity per process.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STL file"}},"required":["path"]}},`,
		`{"name":"cad_nurbs_info","description":"Parse a STEP file and report B-spline surface and curve counts, extraction success and failure counts, degree histogram, max degree, and rational counts.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STEP (.step/.stp) file"}},"required":["path"]}},`,
		`{"name":"cad_assembly_tree","description":"Parse a STEP file and list NEXT_ASSEMBLY_USAGE_OCCURRENCE assembly occurrences with resolved product names.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STEP (.step/.stp) file"},"limit":{"type":"integer","description":"Max occurrences to report (default 100)"}},"required":["path"]}},`,
		`{"name":"cad_csg","description":"Run a deterministic 3D f64 BSP CSG boolean (union, subtract, intersect) on two STL meshes and write the resulting STL.","inputSchema":{"type":"object","properties":{"op":{"type":"string","description":"union | subtract | intersect"},"path_a":{"type":"string","description":"First STL path"},"path_b":{"type":"string","description":"Second STL path"},"out":{"type":"string","description":"Output STL path"}},"required":["op","path_a","path_b","out"]}},`,
		`{"name":"cad_export_step","description":"Export an STL mesh as an ISO 10303-21 STEP AP242 FACETED_BREP file.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL path"},"out":{"type":"string","description":"Output STEP path"},"name":{"type":"string","description":"Optional part name"}},"required":["path","out"]}},`,
		`{"name":"cad_mass","description":"Compute exact origin-shifted 3D volume, surface area, centroid, inertia tensor, mass, and estimated material cost for an STL or OBJ mesh.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL or OBJ path"},"material":{"type":"string","description":"pla | petg | abs | pa12 | al6061 | steel | brass | ti"}},"required":["path"]}},`,
		`{"name":"cad_repair","description":"Analyze welded mesh topology (V, E, F, Euler chi, boundary/non-manifold edges, components) and optionally write a welded outward-wound STL.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL or OBJ path"},"out":{"type":"string","description":"Optional output repaired STL path"}},"required":["path"]}},`,
		`{"name":"cad_drawing","description":"Generate a 4-view third-angle orthographic hidden-line SVG engineering drawing (FRONT/TOP/RIGHT/ISO) with BVH occlusion and title block.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL or OBJ path"},"out":{"type":"string","description":"Output SVG path"},"title":{"type":"string","description":"Sheet title"},"part_number":{"type":"string","description":"Part number"}},"required":["path","out"]}},`,
		`{"name":"cad_gear","description":"Generate a watertight parametric ISO involute spur gear as binary STL.","inputSchema":{"type":"object","properties":{"teeth":{"type":"integer","description":"Tooth count (Z)"},"module_mm":{"type":"number","description":"Gear module in mm"},"width_mm":{"type":"number","description":"Face width in mm"},"bore_radius_mm":{"type":"number","description":"Optional center bore radius in mm"},"out":{"type":"string","description":"Output STL path"}},"required":["teeth","module_mm","width_mm","out"]}},`,
		`{"name":"cad_info","description":"Inspect a STEP (.step/.stp) or STL (.stl) file and return schema, entity/face counts, bounds, volume, and watertightness.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STEP or STL file"}},"required":["path"]}},`,
		`{"name":"cad_dfm","description":"Run native DFM checks (printing, molding, cnc, sheet) on an STL mesh using SoA BVH ray-casting.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STL file"},"process":{"type":"string","description":"printing | molding | cnc | sheet"}},"required":["path"]}},`,
		`{"name":"cad_interference","description":"Check two STL meshes for exact triangle-triangle interference using dual-BVH SAT traversal.","inputSchema":{"type":"object","properties":{"path_a":{"type":"string","description":"First STL path"},"path_b":{"type":"string","description":"Second STL path"},"dx":{"type":"number","description":"Optional X offset for mesh B (mm)"},"dy":{"type":"number","description":"Optional Y offset for mesh B (mm)"},"dz":{"type":"number","description":"Optional Z offset for mesh B (mm)"}},"required":["path_a","path_b"]}},`,
		`{"name":"cad_snapshot","description":"Render a headless BVH ray-traced PNG snapshot of an STL mesh (studio, normal, or overhang heatmap mode).","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL path"},"out":{"type":"string","description":"Output PNG path"},"width":{"type":"integer","description":"Image width (default 640)"},"height":{"type":"integer","description":"Image height (default 480)"},"mode":{"type":"string","description":"studio | normal | overhang"}},"required":["path","out"]}},`,
		`{"name":"cad_primitive","description":"Generate a watertight analytic B-rep primitive (box, cylinder, sphere, torus) as binary STL and report exact vs mesh mass properties.","inputSchema":{"type":"object","properties":{"kind":{"type":"string","description":"box | cylinder | sphere | torus"},"out":{"type":"string","description":"Output STL path"},"a":{"type":"number","description":"sx / radius / R"},"b":{"type":"number","description":"sy / height / r"},"c":{"type":"number","description":"sz (box only)"}},"required":["kind","out","a"]}},`,
		`{"name":"cad_pmi","description":"Extract STEP AP203/AP214/AP242 GD&T, datum, and dimensional PMI: counts plus the tightest tolerance and sample entries scaled to mm.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STEP (.step/.stp) file"}},"required":["path"]}},`,
		`{"name":"cad_slice","description":"Slice an STL mesh with a Z plane, report loop count and section area, and optionally write the section as an ASCII DXF.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL path"},"z_mm":{"type":"number","description":"Slice plane height in mm (default: mid-Z of the mesh bounds)"},"dxf_out":{"type":"string","description":"Optional output DXF path"}},"required":["path"]}},`,
		`{"name":"cad_export_3mf","description":"Export an STL mesh as a 3MF archive (OPC package with 3D model part).","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL path"},"out":{"type":"string","description":"Output 3MF path"},"name":{"type":"string","description":"Optional part name"}},"required":["path","out"]}},`,
		`{"name":"cad_export_glb","description":"Export an STL mesh as a glTF 2.0 binary GLB with optional smooth (crease-angle) normals.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL path"},"out":{"type":"string","description":"Output GLB path"},"smooth":{"type":"boolean","description":"Smooth normals with a 45 degree crease angle (default true)"}},"required":["path","out"]}},`,
	`{"name":"cad_voxelize","description":"Voxelize a solid STL or OBJ mesh through its BVH, optionally estimate vertical FDM support volume, and optionally write the voxel surface as STL.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL or OBJ path"},"pitch_mm":{"type":"number","description":"Voxel pitch in mm (default 1.0, must be > 0)"},"max_dim":{"type":"integer","description":"Max cells per axis, clamped to 4..256 (default 64)"},"include_supports":{"type":"boolean","description":"Also mark and export vertical FDM support cells (default false)"},"out_path":{"type":"string","description":"Optional output voxel-surface STL path"}},"required":["path"]}},`,
	`{"name":"cad_thread","description":"Generate a watertight ISO 68-1 metric threaded shaft solid (helical thread, flat crest/root) and report triangle count and volume.","inputSchema":{"type":"object","properties":{"major_d_mm":{"type":"number","description":"Thread major diameter in mm (> 0)"},"pitch_mm":{"type":"number","description":"Thread pitch in mm (> 0 and < half the major diameter)"},"length_mm":{"type":"number","description":"Shaft length in mm (>= one full pitch)"},"segs_per_turn":{"type":"integer","description":"Helix segments per turn, clamped to 12..128 (default 32)"},"out_path":{"type":"string","description":"Optional output STL path"}},"required":["major_d_mm","pitch_mm","length_mm"]}},`,
	`{"name":"cad_eval","description":"Parse inline .hwcad text or a .hwcad file, evaluate the parametric document, merge the live bodies, and optionally export the merged mesh as STL, GLB, or 3MF.","inputSchema":{"type":"object","properties":{"source":{"type":"string","description":"Inline .hwcad document text"},"path":{"type":"string","description":"Path to a .hwcad file"},"out_stl":{"type":"string","description":"Optional output STL path"},"out_glb":{"type":"string","description":"Optional output GLB path"},"out_3mf":{"type":"string","description":"Optional output 3MF path"}},"required":[]}},`,
		`{"name":"cad_simplify","description":"Deterministic LOD simplification of an STL, OBJ, or 3MF mesh by spatial vertex clustering, either to a target triangle count or a fixed cluster cell size, with optional STL export.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL, OBJ, or 3MF path"},"target_tris":{"type":"integer","description":"Target triangle count (> 0; default is a quarter of the source count, at least 100)"},"cell_mm":{"type":"number","description":"Cluster cell size in mm (> 0); when given it overrides target_tris"},"out_path":{"type":"string","description":"Optional output STL path"}},"required":["path"]}},`,
		`{"name":"cad_print_est","description":"Slice a mesh and report FDM material and time estimates: layer count, perimeter and infill length, travel, extruded volume, filament length and mass, and print time, plus an optional RepRap-flavoured G-code program.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL, OBJ, or 3MF path"},"layer_height_mm":{"type":"number","description":"Layer height in mm (default 0.2)"},"infill_ratio":{"type":"number","description":"Infill ratio 0..1 (default 0.2)"},"perimeters":{"type":"integer","description":"Wall perimeters per layer (default 2)"},"out_gcode":{"type":"string","description":"Optional output .gcode path"}},"required":["path"]}},`,
		`{"name":"cad_he_validate","description":"Import a mesh into the half-edge B-rep topology kernel and validate it: vertex, edge, face, and half-edge counts, Euler characteristic, genus hint, boundary and non-manifold edges, twin mismatches, and broken loops.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL, OBJ, or 3MF path"}},"required":["path"]}},`,
		`{"name":"cad_dxf_extrude","description":"Load closed 2D loops from an AutoCAD ASCII DXF file, extrude them into one watertight solid through hw_polygon booleans, and write the result as binary STL.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input DXF (.dxf) path"},"height_mm":{"type":"number","description":"Extrusion height in mm (> 0)"},"out_path":{"type":"string","description":"Output binary STL path"}},"required":["path","height_mm","out_path"]}},`,
		`{"name":"cad_fillet_boss","description":"Generate a watertight revolved boss whose base carries a concave cylinder-plane fillet rail as binary STL, reporting the mesh and the exact analytic fillet volume.","inputSchema":{"type":"object","properties":{"r_cyl":{"type":"number","description":"Cylinder radius in mm (> 0)"},"h_cyl":{"type":"number","description":"Boss height in mm (> 0 and greater than r_blend)"},"r_blend":{"type":"number","description":"Base fillet radius in mm (> 0 and < h_cyl)"},"out_path":{"type":"string","description":"Output binary STL path"}},"required":["r_cyl","h_cyl","r_blend","out_path"]}},`,
		`{"name":"cad_convert_mesh","description":"Load a mesh from STL, OBJ, or 3MF and re-export it as STL, OBJ, GLB, 3MF, or ISO 10303-21 STEP AP242 faceted B-rep.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"},"out_path":{"type":"string","description":"Output .stl, .obj, .glb, .3mf, .step, or .stp path"},"name":{"type":"string","description":"Optional part name for formats that carry one (default hw_cad_part)"}},"required":["path","out_path"]}},`,
		`{"name":"cad_bom","description":"Parse a STEP assembly and aggregate its NEXT_ASSEMBLY_USAGE_OCCURRENCE links into a deterministic part-to-quantity Bill of Materials, returned as a Markdown or RFC-4180 CSV table.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STEP (.step/.stp) file"},"format":{"type":"string","description":"md | csv (default md)"}},"required":["path"]}},`,
		`{"name":"cad_dfm_gpu","description":"Classify mesh triangle normals on the Metal GPU and report overhang, zero-draft, and bed-contact triangle counts plus their areas and the GPU kernel time.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"}},"required":["path"]}},`,
		`{"name":"cad_gyroid","description":"Generate a box-clipped TPMS gyroid shell lattice as watertight binary STL through marching tetrahedra and report triangle count and volume.","inputSchema":{"type":"object","properties":{"size_mm":{"type":"number","description":"Cube edge length in mm (> 0)"},"cell_mm":{"type":"number","description":"Gyroid unit cell length in mm (> 0)"},"wall_mm":{"type":"number","description":"Shell wall thickness in mm (> 0)"},"res":{"type":"integer","description":"Samples per axis, clamped to 8..72 (default 32)"},"out_path":{"type":"string","description":"Output binary STL path"}},"required":["size_mm","cell_mm","wall_mm","out_path"]}},`,
		`{"name":"cad_spring","description":"Generate a watertight helical compression spring as binary STL (circular wire swept along the exact helix with flat end caps) and report triangle count and volume.","inputSchema":{"type":"object","properties":{"mean_r":{"type":"number","description":"Coil mean-line radius in mm (> wire_r)"},"wire_r":{"type":"number","description":"Wire cross-section radius in mm (> 0)"},"pitch":{"type":"number","description":"Axial pitch in mm (> 2 * wire_r)"},"turns":{"type":"number","description":"Active coil count (> 0)"},"segs":{"type":"integer","description":"Helix segments per turn, clamped to 12..256 (default 32)"},"wire_segs":{"type":"integer","description":"Wire cross-section segments, clamped to 8..128 (default 16)"},"out_path":{"type":"string","description":"Output binary STL path"}},"required":["mean_r","wire_r","pitch","turns","out_path"]}},`,
		`{"name":"cad_fastener","description":"Generate a watertight ISO 4032 hex nut, ISO 7089 flat washer, or ISO 4017 hex head prism as binary STL and report triangle count and volume.","inputSchema":{"type":"object","properties":{"size":{"type":"string","description":"ISO metric size: M3, M4, M5, M6, M8, M10, M12, or M16"},"kind":{"type":"string","description":"nut | washer | head"},"out_path":{"type":"string","description":"Output binary STL path"}},"required":["size","kind","out_path"]}},`,
		`{"name":"cad_orient","description":"Compute the PCA oriented bounding box of an STL, OBJ, or 3MF mesh and score its six canonical FDM build orientations, reporting bed contact area, overhang area, support height, score, and the best up axis.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"},"overhang_deg":{"type":"number","description":"Overhang threshold in degrees off vertical, clamped to 5..85 (default 45)"}},"required":["path"]}},`,
		`{"name":"cad_deviation","description":"Measure the sampled symmetric Hausdorff deviation between two meshes through dual-BVH nearest-point queries and report max, per-direction max, RMS, and mean distance in mm.","inputSchema":{"type":"object","properties":{"path_a":{"type":"string","description":"First .stl, .obj, or .3mf path"},"path_b":{"type":"string","description":"Second .stl, .obj, or .3mf path"},"samples":{"type":"integer","description":"Samples per direction, clamped to 16..16384 (default 2048)"}},"required":["path_a","path_b"]}},`,
		`{"name":"cad_sheet_bend","description":"Compute the analytic sheet-metal bend allowance, outside setback, and bend deduction of one bend from thickness, inner radius, bend angle, and K-factor.","inputSchema":{"type":"object","properties":{"thickness_mm":{"type":"number","description":"Sheet thickness in mm (> 0)"},"inner_radius_mm":{"type":"number","description":"Inner bend radius in mm (> 0)"},"bend_angle_deg":{"type":"number","description":"Bend angle in degrees, strictly between 0 and 180"},"k_factor":{"type":"number","description":"Neutral-axis K-factor in (0, 1] (default 0.40)"}},"required":["thickness_mm","inner_radius_mm","bend_angle_deg"]}},`,
		`{"name":"cad_sheet_bracket","description":"Generate a watertight 90 degree sheet-metal L-bracket solid as binary STL, optionally write its flat-pattern CUT/BEND DXF, and report triangle count, volume, and flat-pattern size.","inputSchema":{"type":"object","properties":{"width_mm":{"type":"number","description":"Bracket width in mm (> 0)"},"leg_a_mm":{"type":"number","description":"First leg length in mm (> outside radius)"},"leg_b_mm":{"type":"number","description":"Second leg length in mm (> outside radius)"},"thickness_mm":{"type":"number","description":"Sheet thickness in mm (> 0)"},"inner_radius_mm":{"type":"number","description":"Inner bend radius in mm (> 0)"},"k_factor":{"type":"number","description":"Neutral-axis K-factor in (0, 1] (default 0.40)"},"out_stl":{"type":"string","description":"Output binary STL path"},"out_dxf":{"type":"string","description":"Optional flat-pattern DXF output path"}},"required":["width_mm","leg_a_mm","leg_b_mm","thickness_mm","inner_radius_mm","out_stl"]}},`,
		`{"name":"cad_section_svg","description":"Slice an STL, OBJ, or 3MF mesh with a Z plane and write a Swiss-Grid 2D cross-section SVG sheet with ANSI 31 hatching, metric grid ticks, overall dimensions, and a title block, returning the loop count and section area.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"},"out_svg":{"type":"string","description":"Output SVG path"},"z_mm":{"type":"number","description":"Slice plane height in mm (default: mid-Z of the mesh bounds)"},"title":{"type":"string","description":"Sheet title (default Cross-Section)"},"dark_theme":{"type":"boolean","description":"Swiss Grid dark theme (default true)"}},"required":["path","out_svg"]}},`,
		`{"name":"cad_nurbs_primitive","description":"Build the exact rational NURBS surface of a sphere, cylinder, cone, or torus on a unit parameter domain and return its degrees, control net size, knot vectors, and rationality.","inputSchema":{"type":"object","properties":{"kind":{"type":"string","description":"sphere | cylinder | cone | torus"},"radius_mm":{"type":"number","description":"Sphere, cylinder, or torus mean radius in mm (> 0)"},"height_mm":{"type":"number","description":"Cylinder or cone height in mm (default 10)"},"minor_r_mm":{"type":"number","description":"Torus tube radius in mm (default radius_mm * 0.25)"},"half_angle_deg":{"type":"number","description":"Cone half angle in degrees (default 25, strictly between 0 and 90)"}},"required":["kind","radius_mm"]}},`,
		`{"name":"cad_fk","description":"Solve forward kinematics for an ordered link/joint graph and report each link world pose as a position in mm plus a row-major 4x4 transform.","inputSchema":{"type":"object","properties":{"num_links":{"type":"integer","description":"Link count, 1..64 (exactly one incoming joint per link)"},"joints":{"type":"array","description":"Joint objects: name, kind (fixed|revolute|prismatic|cylindrical), parent_idx (-1 for world), child_idx, optional origin [x,y,z] mm, axis [x,y,z], angle_rad, offset_mm, limit_min, limit_max"}},"required":["num_links","joints"]}},`,
		`{"name":"cad_urdf_export","description":"Export a link/joint graph as URDF XML, report its byte size, and optionally write it to a .urdf file.","inputSchema":{"type":"object","properties":{"robot_name":{"type":"string","description":"Robot name carried by the URDF robot element"},"link_names":{"type":"array","description":"Ordered link names, 1..64 entries"},"joints":{"type":"array","description":"Joint objects: name, kind (fixed|revolute|prismatic|cylindrical), parent_idx (-1 for world), child_idx, optional origin, axis, angle_rad, offset_mm, limit_min, limit_max"},"out_urdf":{"type":"string","description":"Optional output .urdf path"}},"required":["robot_name","link_names","joints"]}},`,
		`{"name":"cad_ik","description":"Solve damped-least-squares position IK for one link of an ordered joint chain and report convergence, iterations, residual in mm, and the solved per-joint values.","inputSchema":{"type":"object","properties":{"num_links":{"type":"integer","description":"Link count, 1..64 (exactly one incoming joint per link)"},"joints":{"type":"array","description":"Joint objects: name, kind (fixed|revolute|prismatic|cylindrical), parent_idx (-1 for world), child_idx, optional origin [x,y,z] mm, axis [x,y,z], angle_rad, offset_mm, limit_min, limit_max"},"target_link_idx":{"type":"integer","description":"Link whose world position is driven to target_pos_mm, 0..num_links-1"},"target_pos_mm":{"type":"array","description":"Target world position [x, y, z] in mm"},"max_iters":{"type":"integer","description":"Solver iteration cap (default 128)"},"pos_tol_mm":{"type":"number","description":"Position tolerance in mm (default 1e-3)"},"damping":{"type":"number","description":"Levenberg-Marquardt damping lambda (default 1.0)"}},"required":["num_links","joints","target_link_idx","target_pos_mm"]}},`,
		`{"name":"cad_chain_collision","description":"Pose every link mesh through forward kinematics and report the link pairs whose triangles actually clash, using an AABB broad phase and exact dual-BVH triangle SAT.","inputSchema":{"type":"object","properties":{"link_paths":{"type":"array","description":"1..64 link mesh paths (.stl|.obj|.3mf); an empty string marks a link with no mesh"},"joints":{"type":"array","description":"Joint objects: one incoming joint per link, same schema as cad_fk; an empty string link path marks a link with no geometry"},"ignore_adjacent":{"type":"boolean","description":"Skip link pairs joined by a joint (default true)"}},"required":["link_paths","joints"]}},`,
		`{"name":"cad_bolt_plate",`,
		`"description":"Generate a watertight bolt-circle mounting plate (optional filleted corners and center bore) as binary STL and report triangle count, watertightness, volume, and surface area.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"outer_w_mm":{"type":"number","description":"Plate width in mm (> 0)"},`,
		`"outer_h_mm":{"type":"number","description":"Plate height in mm (> 0)"},`,
		`"thickness_mm":{"type":"number","description":"Plate thickness in mm (> 0)"},`,
		`"bolt_circle_r_mm":{"type":"number","description":"Bolt-circle radius in mm (> 0)"},`,
		`"hole_count":{"type":"integer","description":"Bolt holes on the circle, 0..64"},`,
		`"hole_r_mm":{"type":"number","description":"Bolt hole radius in mm (> 0)"},`,
		`"corner_r_mm":{"type":"number","description":"Optional corner fillet radius in mm (default 0, clamped below half the short side)"},`,
		`"center_bore_r_mm":{"type":"number","description":"Optional center bore radius in mm (default 0 = no bore)"},`,
		`"start_angle_deg":{"type":"number","description":"Bolt-circle start angle in degrees (default 0)"},`,
		`"segs":{"type":"integer","description":"Circle and corner segments, clamped to 8..128 (default 24)"},`,
		`"out_stl":{"type":"string","description":"Output binary STL path"}},`,
		`"required":["outer_w_mm","outer_h_mm","thickness_mm","bolt_circle_r_mm","hole_count","hole_r_mm","out_stl"]}},`,
		`{"name":"cad_grid_plate",`,
		`"description":"Generate a watertight rectangular mounting plate whose holes form a centered cols x rows grid as binary STL and report triangle count, watertightness, volume, and surface area.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"outer_w_mm":{"type":"number","description":"Plate width in mm (> 0)"},`,
		`"outer_h_mm":{"type":"number","description":"Plate height in mm (> 0)"},`,
		`"thickness_mm":{"type":"number","description":"Plate thickness in mm (> 0)"},`,
		`"cols":{"type":"integer","description":"Hole columns, 1..32"},`,
		`"rows":{"type":"integer","description":"Hole rows, 1..32"},`,
		`"pitch_x_mm":{"type":"number","description":"Column pitch in mm (> 2 * hole_r_mm)"},`,
		`"pitch_y_mm":{"type":"number","description":"Row pitch in mm (> 2 * hole_r_mm)"},`,
		`"hole_r_mm":{"type":"number","description":"Hole radius in mm (> 0)"},`,
		`"corner_r_mm":{"type":"number","description":"Optional corner fillet radius in mm (default 0, clamped below half the short side)"},`,
		`"segs":{"type":"integer","description":"Circle and corner segments, clamped to 8..128 (default 24)"},`,
		`"out_stl":{"type":"string","description":"Output binary STL path"}},`,
		`"required":["outer_w_mm","outer_h_mm","thickness_mm","cols","rows","pitch_x_mm","pitch_y_mm","hole_r_mm","out_stl"]}},`,
		`{"name":"cad_enclosure",`,
		`"description":"Generate a watertight single-manifold electronics project enclosure base (optional rounded corners and four corner standoffs) as binary STL and report triangle count, watertightness, volume, and surface area.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"outer_w_mm":{"type":"number","description":"Outer X extent in mm (> 0)"},`,
		`"outer_d_mm":{"type":"number","description":"Outer Y extent in mm (> 0)"},`,
		`"outer_h_mm":{"type":"number","description":"Outer Z extent in mm (> floor_mm)"},`,
		`"wall_mm":{"type":"number","description":"Side wall thickness in mm (> 0, with 2 * wall < outer_w and outer_d)"},`,
		`"floor_mm":{"type":"number","description":"Bottom floor thickness in mm (> 0 and < outer_h_mm)"},`,
		`"corner_r_mm":{"type":"number","description":"Optional outer corner radius in mm (default 0, clamped below half the short side)"},`,
		`"standoff_r_mm":{"type":"number","description":"Optional corner standoff radius in mm (default 0 = no standoffs)"},`,
		`"standoff_h_mm":{"type":"number","description":"Standoff height above the cavity floor in mm (default 0, must fit inside outer_h_mm - floor_mm)"},`,
		`"standoff_bore_r_mm":{"type":"number","description":"Optional blind pilot bore radius in mm (default 0, must be strictly below standoff_r_mm)"},`,
		`"standoff_inset_mm":{"type":"number","description":"Standoff inset from the inner wall edge in mm (default 0, must be >= standoff_r_mm)"},`,
		`"segs":{"type":"integer","description":"Corner and circle segments, clamped to 8..128 (default 24)"},`,
		`"out_stl":{"type":"string","description":"Output binary STL path"}},`,
		`"required":["outer_w_mm","outer_d_mm","outer_h_mm","wall_mm","floor_mm","out_stl"]}},`,
		`{"name":"cad_dfm_scorecard_svg",`,
		`"description":"Run all four native DFM processes plus the v1 metric and wall-thickness passes on one mesh and write a Swiss-Grid DFM scorecard SVG sheet with per-process verdicts, thickness range, overhang, and bed contact.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"},`,
		`"out_svg":{"type":"string","description":"Output SVG path"}},`,
		`"required":["path","out_svg"]}},`,
		`{"name":"cad_gt2_pulley",`,
		`"description":"Generate a watertight GT2 timing-belt pulley (toothed pitch rim with cosine flanks, optional center bore, optional belt-retention flanges) as binary STL and report triangle count, watertightness, volume, and surface area.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"teeth":{"type":"integer","description":"Tooth count, 12..120 (16 or 20 for CoreXY axes)"},`,
		`"belt_width_mm":{"type":"number","description":"Toothed face width in mm (> 0)"},`,
		`"bore_r_mm":{"type":"number","description":"Center shaft bore radius in mm (0 = solid, must fit inside the root radius)"},`,
		`"pitch_mm":{"type":"number","description":"Belt pitch in mm (default 2.0 for GT2)"},`,
		`"flange_t_mm":{"type":"number","description":"Axial thickness of each belt-retention flange in mm (default 0 = no flanges)"},`,
		`"flange_add_mm":{"type":"number","description":"Radial flange overhang past the tooth tip in mm (default 0, kernel applies 1.5 when flanged)"},`,
		`"tooth_depth_mm":{"type":"number","description":"Radial tooth depth in mm (default 0.75 for GT2)"},`,
		`"pts_per_tooth":{"type":"integer","description":"Silhouette samples per tooth, clamped to 4..24 (default 8)"},`,
		`"out_stl":{"type":"string","description":"Output binary STL path"}},`,
		`"required":["teeth","belt_width_mm","bore_r_mm","out_stl"]}},`,
		`{"name":"cad_nurbs_skin",`,
		`"description":"Skin 2..16 ordered section point loops into one clamped B-spline NURBS surface (Piegl & Tiller A10.1) and report its degrees, control net size, knot vectors, and the evaluated (0.5, 0.5) midpoint.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"sections":{"type":"array","description":"2..16 sections, each an array of 2..32 [x, y, z] points in mm, ordered and consistently oriented"},`,
		`"deg_u":{"type":"integer","description":"Degree along each section, clamped to 1..3 and at most points - 1 (default min(points - 1, 3))"},`,
		`"deg_v":{"type":"integer","description":"Degree across the skinned sections, clamped to 1..min(sections - 1, 3) (default min(sections - 1, 3))"}},`,
		`"required":["sections"]}},`,
		`{"name":"cad_solve_sketch",`,
		`"description":"Solve a 2D parametric constraint sketch with the native analytical-Jacobian Levenberg-Marquardt solver (15 constraint kinds), report status, DOF, iterations and residual, and optionally write a Swiss-Grid constraint-sketch SVG sheet.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"points":{"type":"array","description":"Sketch points: objects with numeric x and y, optional fixed (boolean) and label (string)"},`,
		`"constraints":{"type":"array","description":"Constraint objects: kind plus optional p0, p1, line0, line1, circle0, circle1, value (angle in radians), value2. Kinds: fixed_point, coincident, horizontal, vertical, distance_pp, parallel, perpendicular, equal_length, angle, radius, point_on_line, point_on_circle, tangent_lc, tangent_cc, midpoint"},`,
		`"lines":{"type":"array","description":"Optional line objects: {p0, p1} point indices"},`,
		`"circles":{"type":"array","description":"Optional circle objects: {center (point index), radius, fixed_r (boolean)}"},`,
		`"title":{"type":"string","description":"Optional SVG sheet title (default Constraint Sketch)"},`,
		`"out_svg":{"type":"string","description":"Optional output SVG path (must end in .svg)"}},`,
		`"required":["points","constraints"]}},`,
		`{"name":"cad_heal_mesh",`,
		`"description":"Diagnose hairline cracks in an STL, OBJ, or 3MF mesh (open and non-manifold edge census plus opposite-directed gap pairing) and sew them back to watertight with the deterministic Union-Find boundary welder, optionally exporting the healed mesh as binary STL.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"},`,
		`"tol_mm":{"type":"number","description":"Weld search tolerance in mm (default 0.05, must be finite and >= 0)"},`,
		`"out_stl":{"type":"string","description":"Optional healed output STL path (must end in .stl)"}},`,
		`"required":["path"]}},`,
		`{"name":"cad_recognize_features",`,
		`"description":"Recognize topological features on an STL, OBJ, or 3MF mesh: flood-fill coplanar faces as planes and fit smooth strips as cylindrical holes or bosses, reporting per-feature area, fitted radius, axial depth, normal, centroid, and a human-readable label.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"},`,
		`"planar_deg":{"type":"number","description":"Coplanar face normal tolerance in degrees, clamped to 0.1..45 (default 2.0)"},`,
		`"smooth_deg":{"type":"number","description":"Cylinder strip normal tolerance in degrees, clamped to 1..85 (default 30.0)"},`,
		`"max_features":{"type":"integer","description":"Max features to list, clamped to 1..512 (default 64)"}},`,
		`"required":["path"]}},`,
		`{"name":"cad_ssi_exact",`,
		`"description":"Classify an exact analytic surface-surface intersection: sphere/sphere (none, point, circle, or coincident) or plane/cone (none, point, one_line, two_lines, circle, ellipse, parabola, hyperbola), returning the resulting centre, radius, and conic semi-axes.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"kind":{"type":"string","description":"sphere_sphere | plane_cone"},`,
		`"center_a":{"type":"array","description":"Sphere A centre [x, y, z] in mm"},`,
		`"radius_a":{"type":"number","description":"Sphere A radius in mm (> 0)"},`,
		`"center_b":{"type":"array","description":"Sphere B centre [x, y, z] in mm"},`,
		`"radius_b":{"type":"number","description":"Sphere B radius in mm (> 0)"},`,
		`"plane_origin":{"type":"array","description":"Plane origin [x, y, z] in mm"},`,
		`"plane_normal":{"type":"array","description":"Plane normal [x, y, z]"},`,
		`"cone_apex":{"type":"array","description":"Cone apex [x, y, z] in mm"},`,
		`"cone_axis":{"type":"array","description":"Cone axis [x, y, z]"},`,
		`"cone_half_angle_deg":{"type":"number","description":"Cone half angle in degrees, strictly between 0 and 90"}},`,
		`"required":["kind"]}},`,
		`{"name":"cad_bvh_csg",`,
		`"description":"Run the scalable dual-BVH split-and-classify CSG boolean (union, subtract, intersect) on two STL, OBJ, or 3MF meshes with zero BSP depth ceiling (handles 1000+ triangle spheres/gears/gyroids), optionally writing the output as binary STL.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"op":{"type":"string","description":"union | subtract | intersect"},`,
		`"path_a":{"type":"string","description":"First .stl, .obj, or .3mf path"},`,
		`"path_b":{"type":"string","description":"Second .stl, .obj, or .3mf path"},`,
		`"out_stl":{"type":"string","description":"Optional output binary STL path (must end in .stl)"},`,
		`"eps":{"type":"number","description":"Plane classification epsilon (default 1e-7, must be finite and > 0)"}},`,
		`"required":["op","path_a","path_b"]}},`,
		`{"name":"cad_solve_sketch_spec",`,
		`"description":"Solve a 2D parametric constraint sketch authored in the concise human-readable spec DSL (point/line/circle declarations plus fixed/coincident/distance/horizontal/vertical/parallel/perpendicular/equal/angle/radius/on_line/on_circle/tangent_lc/tangent_cc/midpoint constraints), returning status, DOF, iterations, residual and the exact solved points and circles, and optionally writing a Swiss-Grid Dark SVG sheet.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"spec":{"type":"string","description":"Inline DSL text, one directive per line ('#' starts a comment); mutually exclusive with 'path'"},`,
		`"path":{"type":"string","description":"Path to a .txt or .sketch DSL file; mutually exclusive with 'spec'"},`,
		`"out_svg":{"type":"string","description":"Optional output SVG path (must end in .svg and may not overwrite 'path')"},`,
		`"tol":{"type":"number","description":"Residual-norm convergence tolerance (default 1e-8, must be finite and > 0)"},`,
		`"max_iters":{"type":"integer","description":"Max Levenberg-Marquardt iterations, clamped to 1..500 (default 100)"}},"anyOf":[{"required":["spec"]},{"required":["path"]}]}}`,
		`,`,
		`{"name":"cad_split_plane",`,
		`"description":"Slice any closed STL, OBJ, or 3MF mesh by an arbitrary plane (origin, normal) in exact f64, capping both halves cleanly with ear-clipped cross-section loops (including holes) and optionally exporting pos and neg halves as binary STL.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"},`,
		`"origin":{"type":"array","description":"Plane origin [x, y, z] in mm"},`,
		`"normal":{"type":"array","description":"Plane normal [nx, ny, nz] (non-zero)"},`,
		`"out_pos_stl":{"type":"string","description":"Optional positive-side output STL path (.stl)"},`,
		`"out_neg_stl":{"type":"string","description":"Optional negative-side output STL path (.stl)"},`,
		`"eps":{"type":"number","description":"Plane distance tolerance in mm (default 1e-7)"}},`,
		`"required":["path","origin","normal"]}},`,
		`{"name":"cad_extrude_sketch",`,
		`"description":"Solve a 2D parametric constraint sketch authored in the spec DSL (same syntax as cad_solve_sketch_spec), weld the solved lines into closed CCW contours, and extrude them into a single watertight solid in exact f64 — inner line loops and circles become through-holes, so one sketch yields a perforated plate — returning solved status, DOF, residual, net profile area, profile perimeter, hole count, triangle count, watertightness and volume, optionally writing the solid as binary STL and the solved sketch as a Swiss-Grid Dark SVG sheet.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"spec":{"type":"string","description":"Inline DSL text, one directive per line ('#' starts a comment); mutually exclusive with 'path'"},`,
		`"path":{"type":"string","description":"Path to a .txt or .sketch DSL file; mutually exclusive with 'spec'"},`,
		`"height_mm":{"type":"number","description":"Extrusion height in mm along +Z (must be finite and > 0)"},`,
		`"out_stl":{"type":"string","description":"Optional output binary STL path (must end in .stl and may not overwrite 'path')"},`,
		`"out_svg":{"type":"string","description":"Optional output SVG path of the solved 2D sketch (must end in .svg and may not overwrite 'path')"},`,
		`"tol":{"type":"number","description":"Residual-norm convergence tolerance (default 1e-8, must be finite and > 0)"}},`,
		`"required":["height_mm"],"anyOf":[{"required":["spec"]},{"required":["path"]}]}}`,
		`,`,
		`{"name":"cad_revolve_sketch",`,
		`"description":"Solve a 2D parametric constraint sketch authored in the spec DSL (same syntax as cad_solve_sketch_spec), weld the solved lines into one closed CCW contour, project it onto the +Y revolve axis and sweep it by angle_deg into a watertight solid in exact f64, returning solved status, DOF, residual, radial span, axial height, exact Pappus centroid volume, triangle count, watertightness and swept volume, optionally writing the solid as binary STL.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"spec":{"type":"string","description":"Inline DSL text, one directive per line ('#' starts a comment); mutually exclusive with 'path'"},`,
		`"path":{"type":"string","description":"Path to a .txt or .sketch DSL file; mutually exclusive with 'spec'"},`,
		`"angle_deg":{"type":"number","description":"Sweep angle in degrees, inside (0, 360] (default 360)"},`,
		`"segs":{"type":"integer","description":"Facets per full turn, clamped to 8..256 (default 48)"},`,
		`"out_stl":{"type":"string","description":"Optional output binary STL path (must end in .stl and may not overwrite 'path')"},`,
		`"tol":{"type":"number","description":"Residual-norm convergence tolerance (default 1e-8, must be finite and > 0)"}},`,
		`"anyOf":[{"required":["spec"]},{"required":["path"]}]}}`,
		`,`,
		`{"name":"cad_mesh_diff",`,
		`"description":"Accept or reject a candidate STL, OBJ, or 3MF mesh against a reference mesh: reports the triangle/watertight census, signed volume and surface-area deltas, per-axis bbox growth, and the sampled symmetric surface deviation (Hausdorff, RMS, mean, worst A->B and B->A) with a tolerance verdict, all in one JSON object, optionally writing the verdict as a Swiss-Grid Dark SVG scorecard.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path_a":{"type":"string","description":"Candidate .stl, .obj, or .3mf path"},`,
		`"path_b":{"type":"string","description":"Reference .stl, .obj, or .3mf path"},`,
		`"samples":{"type":"integer","description":"Deviation sample budget per direction, clamped to 16..65536 (default 1024)"},`,
		`"tol_mm":{"type":"number","description":"Hausdorff acceptance tolerance in mm (default 0.1, must be finite and > 0)"},`,
		`"out_svg":{"type":"string","description":"Optional output SVG path of the Swiss-Grid Dark diff scorecard (must end in .svg and may not overwrite 'path_a' or 'path_b')"}},`,
		`"required":["path_a","path_b"]}}`,
		`,`,
		`{"name":"cad_reverse_hwcad",`,
		`"description":"Reverse-engineer a raw STL, OBJ, or 3MF mesh into editable parametric .hwcad text using topological plane/cylinder feature recognition (bounding stock box minus recognized cylindrical holes), optionally writing the .hwcad file.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf path"},`,
		`"out_hwcad":{"type":"string","description":"Optional output .hwcad file path"},`,
		`"doc_name":{"type":"string","description":"Document name (default reversed_part)"},`,
		`"stock_pad_mm":{"type":"number","description":"Padding around bounding box in mm (default 0.0)"},`,
		`"emit_params":{"type":"boolean","description":"Emit top-level param declarations (default true)"}},`,
		`"required":["path"]}}`,
		`,`,
		`{"name":"cad_sketch_gcode",`,
		`"description":"Solve a 2D parametric constraint sketch authored in the spec DSL (same syntax as cad_solve_sketch_spec), weld the solved lines and circles into closed CCW contour loops, and post-process them straight into a ready-to-mill 2.5D CNC program (mm, absolute, XY plane, GRBL/LinuxCNC/Haas compatible) with one step-down Z pass per slice and a spindle-stop footer, returning solved status, DOF, loop count, program size and pass count plus a G-code preview, and optionally writing the .nc program.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"spec":{"type":"string","description":"Inline DSL text, one directive per line ('#' starts a comment); mutually exclusive with 'path'"},`,
		`"path":{"type":"string","description":"Path to a .txt or .sketch DSL file; mutually exclusive with 'spec'"},`,
		`"out_nc":{"type":"string","description":"Optional output G-code path (must end in .nc, .gcode, or .ngc and may not overwrite 'path')"},`,
		`"cut_depth_mm":{"type":"number","description":"Total cut depth below Z=0 in mm (default 3.0, must be finite and > 0)"},`,
		`"step_down_mm":{"type":"number","description":"Maximum depth removed per Z pass in mm (default 1.0, must be finite and > 0)"},`,
		`"feed_xy_mmpm":{"type":"number","description":"Contour cutting feed rate in mm/min (default 800, must be finite and > 0)"},`,
		`"feed_z_mmpm":{"type":"number","description":"Plunge feed rate in mm/min (default 250, must be finite and > 0)"},`,
		`"spindle_rpm":{"type":"integer","description":"Spindle speed for M3 S<rpm> (default 12000, must be > 0)"},`,
		`"safe_z_mm":{"type":"number","description":"Clearance rapid plane above the part in mm (default 5.0, must be finite and > 0)"}},`,
		`"anyOf":[{"required":["spec"]},{"required":["path"]}]}}`,
		`,`,
		`{"name":"cad_slice_gcode",`,
		`"description":"Slice an STL, OBJ, or 3MF mesh with a horizontal Z plane and post-process the closed cross-section contour loops straight into a 2.5D CNC RS-274 program (GRBL/LinuxCNC/Haas compatible) with step-down passes, returning loop count, section area, pass count, bytes, and a G-code preview, and optionally writing the .nc file.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf mesh path"},`,
		`"z_mm":{"type":"number","description":"Slice plane height in mm (default: mid-Z of mesh bounds)"},`,
		`"out_nc":{"type":"string","description":"Optional output G-code path (.nc, .gcode, or .ngc)"},`,
		`"cut_depth_mm":{"type":"number","description":"Total cut depth below Z=0 in mm (default 3.0)"},`,
		`"step_down_mm":{"type":"number","description":"Maximum depth removed per Z pass in mm (default 1.0)"},`,
		`"feed_xy_mmpm":{"type":"number","description":"Contour cutting feed rate in mm/min (default 800)"},`,
		`"feed_z_mmpm":{"type":"number","description":"Plunge feed rate in mm/min (default 250)"},`,
		`"spindle_rpm":{"type":"integer","description":"Spindle speed for M3 S<rpm> (default 12000)"},`,
		`"safe_z_mm":{"type":"number","description":"Clearance rapid plane above the part in mm (default 5.0)"}},`,
		`"required":["path"]}}`,
		`,`,
		`{"name":"cad_dxf_gcode",`,
		`"description":"Import closed 2D contours from an AutoCAD ASCII DXF file (auto-scaled via $INSUNITS to mm) and post-process them into a 2.5D CNC RS-274 program (GRBL/LinuxCNC/Haas compatible) with step-down passes, returning scale, loop count, pass count, bytes, and a G-code preview, and optionally writing the .nc file.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input ASCII .dxf path"},`,
		`"out_nc":{"type":"string","description":"Optional output G-code path (.nc, .gcode, or .ngc)"},`,
		`"arc_segs":{"type":"integer","description":"Segments per full arc/circle turn (default 32, range 4..1024)"},`,
		`"cut_depth_mm":{"type":"number","description":"Total cut depth below Z=0 in mm (default 3.0)"},`,
		`"step_down_mm":{"type":"number","description":"Maximum depth removed per Z pass in mm (default 1.0)"},`,
		`"feed_xy_mmpm":{"type":"number","description":"Contour cutting feed rate in mm/min (default 800)"},`,
		`"feed_z_mmpm":{"type":"number","description":"Plunge feed rate in mm/min (default 250)"},`,
		`"spindle_rpm":{"type":"integer","description":"Spindle speed for M3 S<rpm> (default 12000)"},`,
		`"safe_z_mm":{"type":"number","description":"Clearance rapid plane above the part in mm (default 5.0)"}},`,
		`"required":["path"]}}`,
		`,`,
		`{"name":"cad_sketch_dxf",`,
		`"description":"Solve a parametric 2D constraint sketch authored in the spec DSL, weld outer CCW contour and inner hole rings, and export an AutoCAD AC1015 millimeter DXF ($INSUNITS=4) with one LWPOLYLINE per loop.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"spec":{"type":"string","description":"Inline DSL text; mutually exclusive with 'path'"},`,
		`"path":{"type":"string","description":"Path to a .txt or .sketch DSL file; mutually exclusive with 'spec'"},`,
		`"out_dxf":{"type":"string","description":"Optional output .dxf file path"},`,
		`"layer":{"type":"string","description":"DXF layer name (default SKETCH)"}},`,
		`"anyOf":[{"required":["spec"]},{"required":["path"]}]}}`,
		`,`,
		`{"name":"cad_export_analytic_step",`,
		`"description":"Export a lossless ISO 10303-21 AP242 ADVANCED_FACE / MANIFOLD_SOLID_BREP STEP solid (no tessellation) for an analytic box, cylinder, sphere, cone, frustum, torus, rounded-plate, chamfered-plate, or box-with-through-hole, optionally writing it to disk.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"shape":{"type":"string","enum":["box","cylinder","sphere","cone","frustum","torus","rounded-plate","chamfered-plate","box-hole"],"description":"Analytic solid kind"},`,
		`"name":{"type":"string","description":"STEP part name (default hw_cad_brep)"},`,
		`"out_step":{"type":"string","description":"Optional output .step file path"},`,
		`"sx":{"type":"number","description":"Box X size in mm"},`,
		`"sy":{"type":"number","description":"Box Y size in mm"},`,
		`"sz":{"type":"number","description":"Box Z size in mm"},`,
		`"r":{"type":"number","description":"Cylinder or sphere radius in mm"},`,
		`"h":{"type":"number","description":"Cylinder, cone, or frustum height in mm"},`,
		`"r_top":{"type":"number","description":"Top radius in mm (for frustum)"},`,
		`"minor_r":{"type":"number","description":"Minor tube radius in mm (for torus; r is major radius)"},`,
		`"hole_x":{"type":"number","description":"Through-hole X center in mm (for box-hole)"},`,
		`"hole_y":{"type":"number","description":"Through-hole Y center in mm (for box-hole)"},`,
		`"hole_r":{"type":"number","description":"Through-hole radius in mm (for box-hole)"},`,
		`"corner_r":{"type":"number","description":"Corner fillet radius in mm (for rounded-plate)"},`,
		`"chamfer":{"type":"number","description":"45-degree corner chamfer size in mm (for chamfered-plate)"}},`,
		`"required":["shape"]}}`,
		`,`,
		`{"name":"cad_reverse_brep_step",`,
		`"description":"Reverse-engineer a prismatic mesh (.stl, .obj, or .3mf) directly into a lossless ISO 10303-21 AP242 ADVANCED_FACE STEP solid, recovering vertical corner fillets, 45-degree corner chamfers, and +Z cylindrical holes.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf mesh path"},`,
		`"out_step":{"type":"string","description":"Output .step file path"},`,
		`"name":{"type":"string","description":"STEP part name (default reversed_brep)"}},`,
		`"required":["path","out_step"]}}`,
		`,`,
		`{"name":"cad_dfm_v2",`,
		`"description":"Run the DFM v2 rule engine (CNC, molding, additive, sheet) on an STL, OBJ, or 3MF mesh with shared wall-thickness sampling, returning JSON metrics, pull-axis undercut data, and actionable findings, with optional process, resin, print-technology, cavity-count, and nozzle overrides.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf mesh path"},`,
		`"process":{"type":"string","enum":["printing","molding","cnc","sheet"],"description":"Manufacturing process (default printing)"},`,
		`"resin":{"type":"string","description":"Optional resin/material lookup key for molding clamp and wall limits (e.g. nylon_gf)"},`,
		`"tech":{"type":"string","enum":["fdm","sla","sls","mjf","pbf"],"description":"Additive print technology (default fdm)"},`,
		`"cavities":{"type":"integer","description":"Molding cavity count (default 1)"},`,
		`"nozzle_mm":{"type":"number","description":"FDM nozzle diameter in mm (default 0.4)"}},`,
		`"required":["path"]}}`,
		`,`,
		`{"name":"cad_optimal_pull_axis",`,
		`"description":"Find the best cardinal mold pull axis for an STL, OBJ, or 3MF mesh by sampling undercut area along all six axis directions, returning the best axis index/vector, best undercut area, best projected area, and per-axis undercut areas.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf mesh path"},`,
		`"max_rays":{"type":"integer","description":"Maximum sampled triangle rays per axis (default 512)"}},`,
		`"required":["path"]}}`,
		`,`,
		`{"name":"cad_export_mech_step",`,
		`"description":"Export a lossless ISO 10303-21 AP242 ADVANCED_FACE STEP solid for a mechanical analytic part (tube, flange-bushing, l-bracket, u-channel, pocket-plate, counterbore-plate, tslot-plate, stair-block, dovetail-plate, rib-plate, rect-tube, hex-prism, hex-standoff, stepped-shaft, slotted-plate, c-channel, angle-gusset, hollow-sphere, multi-slot-plate, bolt-circle-plate, mounting-plate, pipe-flange, bolted-flange-hub, bearing-housing, flange-spool, or u-clevis), optionally writing it to disk.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"shape":{"type":"string","enum":["tube","flange-bushing","l-bracket","u-channel","pocket-plate","counterbore-plate","tslot-plate","stair-block","dovetail-plate","rib-plate","rect-tube","hex-prism","hex-standoff","stepped-shaft","slotted-plate","c-channel","angle-gusset","hollow-sphere","multi-slot-plate","bolt-circle-plate","mounting-plate","pipe-flange","bolted-flange-hub","bearing-housing","flange-spool","u-clevis"],"description":"Mechanical solid kind"},`,
		`"name":{"type":"string","description":"STEP part name (default hw_cad_mech)"},`,
		`"out_step":{"type":"string","description":"Optional output .step file path"},`,
		`"outer_r":{"type":"number","description":"Tube or hollow-sphere outer radius in mm"},`,
		`"inner_r":{"type":"number","description":"Tube or hollow-sphere inner radius in mm"},`,
		`"h":{"type":"number","description":"Tube, hex-prism, or hex-standoff height in mm"},`,
		`"slot_count":{"type":"integer","description":"Multi-slot plate slot count (0..16)"},`,
		`"wall":{"type":"number","description":"Rect-tube wall thickness in mm"},`,
		`"across_flats":{"type":"number","description":"Hex-prism or hex-standoff across-flats width in mm"},`,
		`"flange_r":{"type":"number","description":"Flange-bushing flange radius in mm"},`,
		`"boss_r":{"type":"number","description":"Flange-bushing boss radius in mm"},`,
		`"bore_r":{"type":"number","description":"Flange-bushing, hex-standoff, bearing-housing, or flange-spool bore radius in mm"},`,
		`"seat_r":{"type":"number","description":"Bearing-housing bearing-seat radius in mm"},`,
		`"seat_depth":{"type":"number","description":"Bearing-housing bearing-seat axial depth in mm"},`,
		`"web_h":{"type":"number","description":"Bearing-housing lower web height in mm"},`,
		`"barrel_r":{"type":"number","description":"Flange-spool middle barrel radius in mm"},`,
		`"barrel_h":{"type":"number","description":"Flange-spool middle barrel height in mm"},`,
		`"flange_h":{"type":"number","description":"Flange-bushing flange height or flange-spool flange height in mm"},`,
		`"boss_h":{"type":"number","description":"Flange-bushing boss height in mm"},`,
		`"hub_r":{"type":"number","description":"Bolted-flange-hub hub radius in mm"},`,
		`"hub_h":{"type":"number","description":"Bolted-flange-hub hub height in mm"},`,
		`"width":{"type":"number","description":"L-bracket width, U-channel width, or U-clevis width along X in mm"},`,
		`"leg_x":{"type":"number","description":"L-bracket horizontal leg length in mm"},`,
		`"leg_z":{"type":"number","description":"L-bracket vertical leg length in mm"},`,
		`"t":{"type":"number","description":"Bracket or channel wall thickness in mm"},`,
		`"length":{"type":"number","description":"U-channel length in mm"},`,
		`"height":{"type":"number","description":"U-channel height in mm"},`,
		`"sx":{"type":"number","description":"Plate or rect-tube X size in mm (pocket-plate, counterbore-plate, slotted-plate, rect-tube)"},`,
		`"sy":{"type":"number","description":"Plate or rect-tube Y size in mm (pocket-plate, counterbore-plate, slotted-plate, rect-tube)"},`,
		`"sz":{"type":"number","description":"Plate or rect-tube Z size in mm (pocket-plate, counterbore-plate, slotted-plate, rect-tube)"},`,
		`"px":{"type":"number","description":"Pocket X origin in mm"},`,
		`"py":{"type":"number","description":"Pocket Y origin in mm"},`,
		`"pw":{"type":"number","description":"Pocket X size in mm"},`,
		`"pd":{"type":"number","description":"Pocket Y size in mm"},`,
		`"pdepth":{"type":"number","description":"Pocket depth in mm"},`,
		`"hole_x":{"type":"number","description":"Counterbore through-hole X center in mm"},`,
		`"hole_y":{"type":"number","description":"Counterbore through-hole Y center in mm"},`,
		`"hole_r":{"type":"number","description":"Counterbore through-hole radius in mm"},`,
		`"cb_r":{"type":"number","description":"Counterbore upper bore radius in mm"},`,
		`"cb_depth":{"type":"number","description":"Counterbore upper depth in mm"},`,
		`"corner_r":{"type":"number","description":"Mounting-plate corner radius in mm"},`,
		`"depth":{"type":"number","description":"U-clevis ear-wall depth along Y in mm"},`,
		`"ear_h":{"type":"number","description":"U-clevis ear-wall height above the base in mm"},`,
		`"wall_t":{"type":"number","description":"U-clevis ear-wall thickness in mm"},`,
		`"pin_r":{"type":"number","description":"U-clevis pin bore radius in mm"},`,
		`"inset":{"type":"number","description":"Mounting-plate hole inset from the plate edge in mm"},`,
		`"bolt_count":{"type":"integer","description":"Bolt-circle-plate or pipe-flange bolt hole count"},`,
		`"pcd_r":{"type":"number","description":"Bolt-circle-plate or pipe-flange bolt pitch-circle radius in mm"},`,
		`"bolt_r":{"type":"number","description":"Bolt-circle-plate or pipe-flange bolt hole radius in mm"},`,
		`"center_bore_r":{"type":"number","description":"Bolt-circle-plate or mounting-plate center bore radius in mm"},`,
		`"mouth_w":{"type":"number","description":"T-slot plate mouth width in mm"},`,
		`"neck_h":{"type":"number","description":"T-slot plate neck height in mm"},`,
		`"slot_w":{"type":"number","description":"T-slot plate undercut slot width or slotted-plate slot X width in mm"},`,
		`"slot_h":{"type":"number","description":"T-slot plate undercut slot height in mm"},`,
		`"slot_x":{"type":"number","description":"Slotted-plate slot X origin in mm"},`,
		`"slot_y":{"type":"number","description":"Slotted-plate slot Y origin in mm"},`,
		`"slot_d":{"type":"number","description":"Slotted-plate slot Y depth in mm"},`,
		`"run_x":{"type":"number","description":"Stair-block tread run in mm"},`,
		`"rise_z":{"type":"number","description":"Stair-block riser rise in mm"},`,
		`"steps":{"type":"integer","description":"Stair-block step count (2..8)"},`,
		`"top_w":{"type":"number","description":"Dovetail-plate slot mouth width in mm"},`,
		`"bot_w":{"type":"number","description":"Dovetail-plate slot floor width in mm"},`,
		`"slot_depth":{"type":"number","description":"Dovetail-plate slot depth in mm"},`,
		`"base_h":{"type":"number","description":"Rib-plate base slab height or U-clevis base slab height in mm"},`,
		`"rib_t":{"type":"number","description":"Rib-plate rib thickness in mm"},`,
		`"rib_h":{"type":"number","description":"Rib-plate rib height above the base in mm"},`,
		`"r1":{"type":"number","description":"Stepped-shaft stage-1 radius in mm"},`,
		`"h1":{"type":"number","description":"Stepped-shaft stage-1 height in mm"},`,
		`"r2":{"type":"number","description":"Stepped-shaft stage-2 radius in mm"},`,
		`"h2":{"type":"number","description":"Stepped-shaft stage-2 height in mm"},`,
		`"r3":{"type":"number","description":"Stepped-shaft stage-3 radius in mm"},`,
		`"h3":{"type":"number","description":"Stepped-shaft stage-3 height in mm"},`,
		`"lip":{"type":"number","description":"C-channel lip length in mm"},`,
		`"thickness":{"type":"number","description":"Angle-gusset extrusion thickness in mm"}},`,
		`"required":["shape"]}}`,
		`,`,
		`{"name":"cad_dfm_matrix",`,
		`"description":"Run the DFM v2 rule engine for all four manufacturing processes (CNC, sheet, molding, printing) on one STL, OBJ, or 3MF mesh, sharing one mesh load, one BVH build, one wall-thickness sample, and one v1 metrics pass, and returning per-process ok/error/warning counts and key metrics as JSON.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf mesh path"},`,
		`"resin":{"type":"string","description":"Optional resin/material lookup key for molding clamp and wall limits (e.g. nylon_gf)"},`,
		`"tech":{"type":"string","enum":["fdm","sla","sls","mjf","pbf"],"description":"Additive print technology (default fdm)"},`,
		`"cavities":{"type":"integer","description":"Molding cavity count (default 1)"},`,
		`"nozzle_mm":{"type":"number","description":"FDM nozzle diameter in mm (default 0.4)"}},`,
		`"required":["path"]}}`,
		`,`,
		`{"name":"cad_tbrep_euler_check",`,
		`"description":"Bridge a trimmed analytic B-Rep solid to the oriented half-edge mesh and report its Euler characteristic, genus (for closed connected manifolds), vertex/edge/face counts, and validity, returning JSON.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"shape":{"type":"string","enum":["box","cylinder","tube","flange-bushing","l-bracket","u-channel","pocket-plate","chamfered-plate","rounded-plate","tslot-plate","stair-block","dovetail-plate","rib-plate","rect-tube","hex-prism","hex-standoff","stepped-shaft","slotted-plate","c-channel","angle-gusset","hollow-sphere","multi-slot-plate","bolt-circle-plate","mounting-plate","pipe-flange","bolted-flange-hub","bearing-housing","flange-spool","u-clevis"],"description":"Solid kind to build and check (including stepped-shaft, slotted-plate, c-channel, angle-gusset, hollow-sphere, multi-slot-plate, bolt-circle-plate, mounting-plate, pipe-flange, bolted-flange-hub, bearing-housing, flange-spool, and u-clevis)"},`,
		`"name":{"type":"string","description":"Solid name (default hw_cad_euler)"},`,
		`"grid_res":{"type":"integer","description":"Tessellation grid resolution for the half-edge bridge (default 32)"},`,
		`"sx":{"type":"number","description":"Box, plate, slotted-plate, or rect-tube X size in mm"},`,
		`"sy":{"type":"number","description":"Box, plate, slotted-plate, or rect-tube Y size in mm"},`,
		`"sz":{"type":"number","description":"Box, plate, slotted-plate, or rect-tube Z size in mm"},`,
		`"wall":{"type":"number","description":"Rect-tube wall thickness in mm"},`,
		`"across_flats":{"type":"number","description":"Hex-prism or hex-standoff across-flats width in mm"},`,
		`"r":{"type":"number","description":"Cylinder radius in mm"},`,
		`"h":{"type":"number","description":"Cylinder, tube, hex-prism, or hex-standoff height in mm"},`,
		`"outer_r":{"type":"number","description":"Tube or hollow-sphere outer radius in mm"},`,
		`"inner_r":{"type":"number","description":"Tube or hollow-sphere inner radius in mm"},`,
		`"slot_count":{"type":"integer","description":"Multi-slot plate slot count (0..16)"},`,
		`"flange_r":{"type":"number","description":"Flange-bushing flange radius in mm"},`,
		`"boss_r":{"type":"number","description":"Flange-bushing boss radius in mm"},`,
		`"bore_r":{"type":"number","description":"Flange-bushing, hex-standoff, bearing-housing, or flange-spool bore radius in mm"},`,
		`"seat_r":{"type":"number","description":"Bearing-housing bearing-seat radius in mm"},`,
		`"seat_depth":{"type":"number","description":"Bearing-housing bearing-seat axial depth in mm"},`,
		`"web_h":{"type":"number","description":"Bearing-housing lower web height in mm"},`,
		`"barrel_r":{"type":"number","description":"Flange-spool middle barrel radius in mm"},`,
		`"barrel_h":{"type":"number","description":"Flange-spool middle barrel height in mm"},`,
		`"flange_h":{"type":"number","description":"Flange-bushing flange height or flange-spool flange height in mm"},`,
		`"boss_h":{"type":"number","description":"Flange-bushing boss height in mm"},`,
		`"hub_r":{"type":"number","description":"Bolted-flange-hub hub radius in mm"},`,
		`"hub_h":{"type":"number","description":"Bolted-flange-hub hub height in mm"},`,
		`"width":{"type":"number","description":"L-bracket, U-channel, T-slot plate, stair-block, or U-clevis width in mm"},`,
		`"leg_x":{"type":"number","description":"L-bracket horizontal leg length in mm"},`,
		`"leg_z":{"type":"number","description":"L-bracket vertical leg length in mm"},`,
		`"t":{"type":"number","description":"Bracket or channel wall thickness in mm"},`,
		`"length":{"type":"number","description":"U-channel or T-slot plate length in mm"},`,
		`"height":{"type":"number","description":"U-channel or T-slot plate height in mm"},`,
		`"px":{"type":"number","description":"Pocket X origin in mm"},`,
		`"py":{"type":"number","description":"Pocket Y origin in mm"},`,
		`"pw":{"type":"number","description":"Pocket X size in mm"},`,
		`"pd":{"type":"number","description":"Pocket Y size in mm"},`,
		`"pdepth":{"type":"number","description":"Pocket depth in mm"},`,
		`"corner_r":{"type":"number","description":"Rounded-plate or mounting-plate corner radius in mm"},`,
		`"inset":{"type":"number","description":"Mounting-plate hole inset from the plate edge in mm"},`,
		`"bolt_count":{"type":"integer","description":"Bolt-circle-plate or pipe-flange bolt hole count"},`,
		`"pcd_r":{"type":"number","description":"Bolt-circle-plate or pipe-flange bolt pitch-circle radius in mm"},`,
		`"bolt_r":{"type":"number","description":"Bolt-circle-plate or pipe-flange bolt hole radius in mm"},`,
		`"center_bore_r":{"type":"number","description":"Bolt-circle-plate or mounting-plate center bore radius in mm"},`,
		`"chamfer":{"type":"number","description":"Chamfered-plate 45-degree corner chamfer size in mm"},`,
		`"depth":{"type":"number","description":"U-clevis ear-wall depth along Y in mm"},`,
		`"ear_h":{"type":"number","description":"U-clevis ear-wall height above the base in mm"},`,
		`"wall_t":{"type":"number","description":"U-clevis ear-wall thickness in mm"},`,
		`"pin_r":{"type":"number","description":"U-clevis pin bore radius in mm"},`,
		`"mouth_w":{"type":"number","description":"T-slot plate mouth width in mm"},`,
		`"neck_h":{"type":"number","description":"T-slot plate neck height in mm"},`,
		`"slot_w":{"type":"number","description":"T-slot plate undercut slot width or slotted-plate slot X width in mm"},`,
		`"slot_h":{"type":"number","description":"T-slot plate undercut slot height in mm"},`,
		`"slot_x":{"type":"number","description":"Slotted-plate slot X origin in mm"},`,
		`"slot_y":{"type":"number","description":"Slotted-plate slot Y origin in mm"},`,
		`"slot_d":{"type":"number","description":"Slotted-plate slot Y depth in mm"},`,
		`"run_x":{"type":"number","description":"Stair-block tread run in mm"},`,
		`"rise_z":{"type":"number","description":"Stair-block riser rise in mm"},`,
		`"steps":{"type":"integer","description":"Stair-block step count (2..8)"},`,
		`"top_w":{"type":"number","description":"Dovetail-plate slot mouth width in mm"},`,
		`"bot_w":{"type":"number","description":"Dovetail-plate slot floor width in mm"},`,
		`"slot_depth":{"type":"number","description":"Dovetail-plate slot depth in mm"},`,
		`"base_h":{"type":"number","description":"Rib-plate base slab height or U-clevis base slab height in mm"},`,
		`"rib_t":{"type":"number","description":"Rib-plate rib thickness in mm"},`,
		`"rib_h":{"type":"number","description":"Rib-plate rib height above the base in mm"},`,
		`"r1":{"type":"number","description":"Stepped-shaft stage-1 radius in mm"},`,
		`"h1":{"type":"number","description":"Stepped-shaft stage-1 height in mm"},`,
		`"r2":{"type":"number","description":"Stepped-shaft stage-2 radius in mm"},`,
		`"h2":{"type":"number","description":"Stepped-shaft stage-2 height in mm"},`,
		`"r3":{"type":"number","description":"Stepped-shaft stage-3 radius in mm"},`,
		`"h3":{"type":"number","description":"Stepped-shaft stage-3 height in mm"},`,
		`"lip":{"type":"number","description":"C-channel lip length in mm"},`,
		`"thickness":{"type":"number","description":"Angle-gusset extrusion thickness in mm"}},`,
		`"required":["shape"]}}`,
		`,`,
		`{"name":"cad_dfm_v2_scorecard_svg",`,
		`"description":"Run the DFM v2 rule engine across all four manufacturing processes (CNC, sheet, molding, printing) on one STL, OBJ, or 3MF mesh with one shared mesh load, BVH build, wall-thickness sample, and v1 metrics pass, then emit a Swiss-Grid Dark 960x540 scorecard SVG, returning JSON with the byte count, overall pass flag, and either the written out_svg path or the inline SVG markup.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .stl, .obj, or .3mf mesh path"},`,
		`"out_svg":{"type":"string","description":"Optional output SVG path (must end in .svg and may not overwrite 'path'); omit to return inline SVG"},`,
		`"part_name":{"type":"string","description":"Part name shown in the SVG header (default: input file base name)"},`,
		`"resin":{"type":"string","description":"Optional resin/material lookup key for molding clamp and wall limits (e.g. nylon_gf)"},`,
		`"tech":{"type":"string","enum":["fdm","sla","sls","mjf","pbf"],"description":"Additive print technology (default fdm)"},`,
		`"cavities":{"type":"integer","description":"Molding cavity count (default 1)"},`,
		`"nozzle_mm":{"type":"number","description":"FDM nozzle diameter in mm (default 0.4)"}},`,
		`"required":["path"]}}`,
		`,`,
		`{"name":"cad_brep_dfm",`,
		`"description":"Exact zero-tessellation-error analytic STEP B-rep DFM check: walks ADVANCED_FACE entities to count planes, cylinders, cones, spheres, tori, swept (extrusion/revolution/offset) faces, and B-spline ratio, measure exact hole diameters and fillet radii, report zero/low draft plane counts and cone semi-angle draft without meshing chord error, and report the optimal cardinal pull axis among +X/+Y/+Z (best_pull_axis) with its zero-draft planar wall count (best_zero_draft_planes).",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .step or .stp STEP file path"},`,
		`"pull_axis":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3,"description":"Optional mold pull axis [x,y,z] with non-zero length (default [0,0,1])"}},`,
		`"required":["path"]}}`,
		`,`,
		`{"name":"cad_brep_dfm_svg",`,
		`"description":"Run the exact analytic STEP B-rep DFM check and render the Swiss-Grid Dark 960x540 report card SVG, returning JSON with the byte count, overall pass flag, and either the written out_svg path or the inline SVG markup.",`,
		`"inputSchema":{"type":"object","properties":{`,
		`"path":{"type":"string","description":"Input .step or .stp STEP file path"},`,
		`"out_svg":{"type":"string","description":"Optional output SVG path (must end in .svg and may not overwrite 'path'); omit to return inline SVG"},`,
		`"part_name":{"type":"string","description":"Part name shown in the SVG header (default: input file base name)"},`,
		`"pull_axis":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3,"description":"Optional mold pull axis [x,y,z] with non-zero length (default [0,0,1])"}},`,
		`"required":["path"]}}`,
		`]}`,
	}
	return strings.concatenate(parts[:], allocator)
}

// Emits `"errors":N,"warnings":M` for one DFM finding slice so each matrix process row carries
// the same severity census.
dfm_matrix_write_counts :: proc(sb: ^strings.Builder, findings: []dfm.Finding) {
	errors := 0
	warnings := 0
	for f in findings {
		switch f.severity {
		case .Info:
		case .Warning: warnings += 1
		case .Error:   errors += 1
		}
	}
	fmt.sbprintf(sb, `"errors":%d,"warnings":%d`, errors, warnings)
}

// Summarizes one DFM v2 process report into a plain scorecard card: severity census, caller-chosen
// metric line, and up to four unique rule codes copied into `codes_buf` (borrowed until render).
dfm_v2_summary :: proc(rep: ^dfm.V2_Report, name, metric: string, codes_buf: []string) -> render.DFM_V2_Process_Summary {
	errors := 0
	warnings := 0
	n := 0
	for f in rep.findings {
		switch f.severity {
		case .Info:
		case .Warning: warnings += 1
		case .Error:   errors += 1
		}
		if n >= len(codes_buf) { continue }
		dup := false
		for i in 0 ..< n {
			if codes_buf[i] == f.code {
				dup = true
				break
			}
		}
		if dup { continue }
		codes_buf[n] = f.code
		n += 1
	}
	return render.DFM_V2_Process_Summary{
		name     = name,
		ok       = rep.ok,
		errors   = errors,
		warnings = warnings,
		metric   = metric,
		codes    = codes_buf[:n],
	}
}

exec_tool :: proc(name: string, args: json.Object, allocator := context.temp_allocator) -> Tool_Result {
	wrap :: proc(text: string, is_err := false, allocator := context.temp_allocator) -> Tool_Result {
		c := make([]Text_Content, 1, allocator)
		c[0] = Text_Content{type = "text", text = text}
		return Tool_Result{content = c, isError = is_err}
	}

	switch name {
	case "cad_info":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		data, rmsg := tool_file_read(path, context.temp_allocator)
		if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if strings.has_suffix(lower, ".step") || strings.has_suffix(lower, ".stp") {
			f: p21.File
			perr := p21.parse(data, &f, context.temp_allocator)
			if perr.message != "" {
				return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
			}
			s := step_brep.summarize(&f)
			return wrap(fmt.tprintf(
				"STEP %s | schema=%v | origin=%q | scale_mm=%g | entities=%d | solids=%d | faces=%d | asm_occ=%d | plane=%d cyl=%d cone=%d sphere=%d torus=%d bspline_s=%d bspline_c=%d",
				path, f.schema, f.originating_system, s.length_scale_mm, len(f.entities),
				s.manifold_solids, s.advanced_faces, s.occurrences,
				s.planes, s.cylinders, s.cones, s.spheres, s.tori, s.bspline_surfs, s.bspline_curves,
			), false, allocator)
		}
		if strings.has_suffix(lower, ".stl") {
			m, msg, ok := mesh.stl_load_bytes(data, context.temp_allocator, true)
			if !ok { return wrap(msg, true, allocator) }
			return wrap(fmt.tprintf(
				"STL %s | tris=%d | watertight=%v | vol=%.3f mm^3 | area=%.3f mm^2 | bounds=[%.2f,%.2f,%.2f]..[%.2f,%.2f,%.2f]",
				path, m.tri_count, m.watertight, m.volume_mm3, m.surface_area_mm2,
				m.bounds_min[0], m.bounds_min[1], m.bounds_min[2],
				m.bounds_max[0], m.bounds_max[1], m.bounds_max[2],
			), false, allocator)
		}
		return wrap("unsupported extension (expected .step, .stp, or .stl)", true, allocator)

	case "cad_dfm":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		p_str := get_str_arg(args, "process", "printing")
		pk := dfm.Process.Printing
		switch p_str {
		case "printing": pk = .Printing
		case "molding":  pk = .Molding
		case "cnc":      pk = .CNC
		case "sheet":    pk = .Sheet
		case: return wrap(fmt.tprintf("unknown process '%s' (expected printing|molding|cnc|sheet)", p_str), true, allocator)
		}
		m, msg, ok := mesh.stl_load_file(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		b := mesh.bvh_build(&m, context.temp_allocator)
		rep := dfm.check(&m, &b, pk, dfm.DEFAULT_CONFIG, context.temp_allocator)
		defer dfm.report_destroy(&rep)
		sb := strings.builder_make(allocator)
		fmt.sbprintf(&sb, "DFM [%v] ok=%v tris=%d wt=%v thick_mm=[min=%.2f med=%.2f p95=%.2f max=%.2f] overhang_tris=%d zero_draft=%d undercuts=%d findings=%d",
			rep.process, rep.ok, rep.tri_count, rep.watertight,
			rep.thickness_min_mm, rep.thickness_med_mm, rep.thickness_p95_mm, rep.thickness_max_mm,
			rep.overhang_tris, rep.zero_draft_tris, rep.undercut_tris, len(rep.findings))
		for f in rep.findings {
			fmt.sbprintf(&sb, "\n- [%v] %s: %s", f.severity, f.code, f.message)
		}
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_interference":
		pa := get_str_arg(args, "path_a")
		pb := get_str_arg(args, "path_b")
		if len(pa) == 0 || len(pb) == 0 { return wrap("missing path_a or path_b", true, allocator) }
		if guard := tool_file_check(pa); len(guard) > 0 { return wrap(guard, true, allocator) }
		if guard := tool_file_check(pb); len(guard) > 0 { return wrap(guard, true, allocator) }
		ma, ma_msg, oka := mesh.stl_load_file(pa, context.temp_allocator, false)
		if !oka { return wrap(ma_msg, true, allocator) }
		mb, mb_msg, okb := mesh.stl_load_file(pb, context.temp_allocator, false)
		if !okb { return wrap(mb_msg, true, allocator) }
		ba := mesh.bvh_build(&ma, context.temp_allocator)
		bb := mesh.bvh_build(&mb, context.temp_allocator)
		dx := get_f64_arg(args, "dx")
		dy := get_f64_arg(args, "dy")
		dz := get_f64_arg(args, "dz")
		if !f64_is_finite(dx) || !f64_is_finite(dy) || !f64_is_finite(dz) {
			return wrap(fmt.tprintf("invalid offset (%g, %g, %g): dx, dy, and dz must be finite", dx, dy, dz), true, allocator)
		}
		off := [3]f32{f32(dx), f32(dy), f32(dz)}
		if !f64_is_finite(f64(off[0])) || !f64_is_finite(f64(off[1])) || !f64_is_finite(f64(off[2])) {
			return wrap(fmt.tprintf("invalid offset (%g, %g, %g): exceeds f32 range", dx, dy, dz), true, allocator)
		}
		res := mesh.bvh_interference(&ba, &ma, &bb, &mb, off, 64, 0.0, context.temp_allocator)
		return wrap(fmt.tprintf("interference=%v colliding_pairs=%d truncated=%v (capped at 64)", res.intersects, len(res.pairs), res.truncated), false, allocator)

	case "cad_snapshot":
		in_p := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out")
		if len(in_p) == 0 || len(out_p) == 0 { return wrap("missing path or out", true, allocator) }
		if tool_same_path(in_p, out_p) {
			return wrap(tool_overwrite_msg("path", in_p, "out", allocator), true, allocator)
		}
		if guard := tool_file_check(in_p); len(guard) > 0 { return wrap(guard, true, allocator) }
		cfg := render.DEFAULT_SNAPSHOT
		// Clamp in f64 space first: NaN/huge inputs must never saturate an int conversion.
		w_req := get_f64_arg(args, "width", f64(SNAPSHOT_DEFAULT_W))
		h_req := get_f64_arg(args, "height", f64(SNAPSHOT_DEFAULT_H))
		if !f64_is_finite(w_req) { w_req = f64(SNAPSHOT_DEFAULT_W) }
		if !f64_is_finite(h_req) { h_req = f64(SNAPSHOT_DEFAULT_H) }
		cfg.width = int(clamp(w_req, SNAPSHOT_MIN_PX, SNAPSHOT_MAX_PX))
		cfg.height = int(clamp(h_req, SNAPSHOT_MIN_PX, SNAPSHOT_MAX_PX))
		// An unknown mode is an error, not a silent fall back to studio: the caller would otherwise
		// receive a plausible PNG that answers a different question.
		mode_s := get_str_arg(args, "mode", "studio")
		switch mode_s {
		case "studio":   cfg.mode = .Studio
		case "normal":   cfg.mode = .Normal
		case "overhang": cfg.mode = .DFM_Overhang
		case: return wrap(fmt.tprintf("unknown mode '%s' (expected studio|normal|overhang)", mode_s), true, allocator)
		}
		m, msg, ok := mesh.stl_load_file(in_p, context.temp_allocator, false)
		if !ok { return wrap(msg, true, allocator) }
		b := mesh.bvh_build(&m, context.temp_allocator)
		ierr := render.save_png(out_p, &m, &b, cfg)
		if ierr != nil { return wrap(fmt.tprintf("PNG save failed: %v", ierr), true, allocator) }
		return wrap(fmt.tprintf("saved %s (%dx%d, %d tris, mode=%v)", out_p, cfg.width, cfg.height, m.tri_count, cfg.mode), false, allocator)

	case "cad_primitive":
		kind := get_str_arg(args, "kind")
		out_p := get_str_arg(args, "out")
		if len(kind) == 0 || len(out_p) == 0 { return wrap("missing kind or out", true, allocator) }
		// Dimensions are sanitised first: non-finite/non-positive values are rejected, the rest are
		// clamped into the supported mm window so tessellation can never explode.
		a := primitive_dim_mm(get_f64_arg(args, "a"))
		b := primitive_dim_mm(get_f64_arg(args, "b"))
		c := primitive_dim_mm(get_f64_arg(args, "c"))
		needs_b := kind == "box" || kind == "cylinder" || kind == "torus"
		needs_c := kind == "box"
		if a <= 0 || (needs_b && b <= 0) || (needs_c && c <= 0) {
			return wrap(fmt.tprintf(
				"invalid %s dimensions: a=%g b=%g c=%g (each must be finite and > 0, clamped to [%g, %g] mm)",
				kind, a, b, c, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM),
			), true, allocator)
		}
		doc: ir.Document
		ir.document_init(&doc, "mcp_prim", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		s: brep.Solid
		err: ir.Eval_Error
		switch kind {
		case "box":      s, err = brep.make_box(&doc, "box", a, b, c, {0, 0, 0}, context.temp_allocator)
		case "cylinder": s, err = brep.make_cylinder(&doc, "cyl", a, b, {0, 0, 0}, context.temp_allocator)
		case "sphere":   s, err = brep.make_sphere(&doc, "sph", a, {0, 0, 0}, context.temp_allocator)
		case "torus":    s, err = brep.make_torus(&doc, "tor", a, b, {0, 0, 0}, context.temp_allocator)
		case: return wrap(fmt.tprintf("unknown primitive '%s'", kind), true, allocator)
		}
		if err.kind != .None { return wrap(err.message, true, allocator) }
		mp := brep.solid_analytic_mass_props(&s)
		chord := primitive_chord_mm(a, b, c)
		m := brep.solid_tessellate(&s, chord, context.temp_allocator)
		bin := mesh.stl_encode_binary(&m, "hw_cad mcp", context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed: %v", werr), true, allocator)
		}
		return wrap(fmt.tprintf("wrote %s | tris=%d wt=%v analytic_vol=%.3f mesh_vol=%.3f mm^3", out_p, m.tri_count, m.watertight, mp.volume_mm3, m.volume_mm3), false, allocator)

	case "cad_batch_dfm":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		m, load_msg, ok := mesh.stl_load_file(path, context.temp_allocator, true)
		if !ok { return wrap(load_msg, true, allocator) }
		b := mesh.bvh_build(&m, context.temp_allocator)
		ar := dfm.check_all(&m, &b, dfm.DEFAULT_CONFIG, 0, context.allocator)
		defer dfm.all_reports_destroy(&ar)
		names := [4]string{"printing", "molding", "cnc", "sheet"}
		reps := [4]^dfm.Report{&ar.printing, &ar.molding, &ar.cnc, &ar.sheet}
		worst_all := -1
		finding_total := 0
		for rep in reps {
			finding_total += len(rep.findings)
			r := dfm_report_worst_rank(rep)
			if r > worst_all { worst_all = r }
		}
		sb := strings.builder_make(allocator)
		fmt.sbprintf(&sb, `{"path":%s,"tri_count":%d,"watertight":%v,"volume_mm3":%s,"finding_count":%d,"max_severity":%s,"processes":{`,
			json_quote(path, allocator), m.tri_count, m.watertight, json_f64_3(f64(m.volume_mm3), allocator), finding_total, json_quote(dfm_worst_name(worst_all), allocator))
		for rep, i in reps {
			if i > 0 { strings.write_byte(&sb, ',') }
			fmt.sbprintf(&sb, `%s:{"ok":%v,"finding_count":%d,"max_severity":%s,"thickness_min_mm":%s,"thickness_med_mm":%s,"thickness_p95_mm":%s,"overhang_tris":%d,"zero_draft_tris":%d,"undercut_tris":%d}`,
				json_quote(names[i], allocator), rep.ok, len(rep.findings),
				json_quote(dfm_worst_name(dfm_report_worst_rank(rep)), allocator),
				json_f64_3(f64(rep.thickness_min_mm), allocator),
				json_f64_3(f64(rep.thickness_med_mm), allocator),
				json_f64_3(f64(rep.thickness_p95_mm), allocator),
				rep.overhang_tris, rep.zero_draft_tris, rep.undercut_tris)
		}
		strings.write_string(&sb, "}}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_nurbs_info":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".step") && !strings.has_suffix(lower, ".stp") {
			return wrap("cad_nurbs_info expects a .step or .stp file", true, allocator)
		}
		data, rmsg := tool_file_read(path, context.temp_allocator)
		if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
		f: p21.File
		perr := p21.parse(data, &f, context.temp_allocator)
		if perr.message != "" {
			return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
		}
		// Only the unit scale is needed here, so skip the full document summary pass. A file that
		// declares no usable unit is an error: assuming 1.0 would mis-scale every extraction.
		scale, unit_msg := step_unit_scale(&f)
		if len(unit_msg) > 0 {
			return wrap(fmt.tprintf("%s: %s", path, unit_msg), true, allocator)
		}
		crv_total, crv_ok, crv_fail, crv_rational: int
		srf_total, srf_ok, srf_fail, srf_rational: int
		max_degree: int
		deg_hist: [16]int
		for ei := 0; ei < len(f.entities); ei += 1 {
			ent := &f.entities[ei]
			if p21_entity_has_type(&f, ent, "B_SPLINE_CURVE_WITH_KNOTS") {
				crv_total += 1
				crv, _, cok := step_brep.extract_bspline_curve(&f, ent, scale, context.temp_allocator)
				if !cok {
					crv_fail += 1
					continue
				}
				crv_ok += 1
				if len(crv.weights) > 0 { crv_rational += 1 }
				if crv.degree > max_degree { max_degree = crv.degree }
				if crv.degree >= 0 && crv.degree < len(deg_hist) { deg_hist[crv.degree] += 1 }
				nurbs.curve_destroy(&crv)
				continue
			}
			if p21_entity_has_type(&f, ent, "B_SPLINE_SURFACE_WITH_KNOTS") {
				srf_total += 1
				srf, _, sok := step_brep.extract_bspline_surface(&f, ent, scale, context.temp_allocator)
				if !sok {
					srf_fail += 1
					continue
				}
				srf_ok += 1
				if len(srf.weights) > 0 { srf_rational += 1 }
				if srf.deg_u > max_degree { max_degree = srf.deg_u }
				if srf.deg_v > max_degree { max_degree = srf.deg_v }
				if srf.deg_u >= 0 && srf.deg_u < len(deg_hist) { deg_hist[srf.deg_u] += 1 }
				// V-direction is histogrammed symmetrically, otherwise a surface whose U degree is
				// low and V degree high would vanish from the reported distribution.
				if srf.deg_v >= 0 && srf.deg_v < len(deg_hist) { deg_hist[srf.deg_v] += 1 }
				nurbs.surface_destroy(&srf)
				continue
			}
		}
		sb := strings.builder_make(allocator)
		fmt.sbprintf(&sb, `{"path":%s,"scale_mm":%g,"curves":{"total":%d,"extracted_ok":%d,"failed":%d,"rational":%d},"surfaces":{"total":%d,"extracted_ok":%d,"failed":%d,"rational":%d},"max_degree":%d,"degree_histogram":{`,
			json_quote(path, allocator), scale, crv_total, crv_ok, crv_fail, crv_rational, srf_total, srf_ok, srf_fail, srf_rational, max_degree)
		first_deg := true
		for d := 0; d < len(deg_hist); d += 1 {
			if deg_hist[d] == 0 { continue }
			if !first_deg { strings.write_byte(&sb, ',') }
			first_deg = false
			fmt.sbprintf(&sb, `"%d":%d`, d, deg_hist[d])
		}
		strings.write_string(&sb, "}}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_assembly_tree":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".step") && !strings.has_suffix(lower, ".stp") {
			return wrap("cad_assembly_tree expects a .step or .stp file", true, allocator)
		}
		// The limit is validated in f64 space before narrowing: JSON `limit: 1e300` (or NaN) must
		// not saturate an int cast, and the reply size is bounded by ASSEMBLY_MAX_LIMIT.
		limit_req := get_f64_arg(args, "limit", f64(ASSEMBLY_DEFAULT_LIMIT))
		if !f64_is_finite(limit_req) { limit_req = f64(ASSEMBLY_DEFAULT_LIMIT) }
		limit := int(clamp(limit_req, 0.0, f64(ASSEMBLY_MAX_LIMIT)))
		data, rmsg := tool_file_read(path, context.temp_allocator)
		if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
		f: p21.File
		perr := p21.parse(data, &f, context.temp_allocator)
		if perr.message != "" {
			return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
		}
		// Only the unit scale is needed here, so skip the full document summary pass. A file that
		// declares no usable unit is an error: assuming 1.0 would mis-scale every transform.
		scale, unit_msg := step_unit_scale(&f)
		if len(unit_msg) > 0 {
			return wrap(fmt.tprintf("%s: %s", path, unit_msg), true, allocator)
		}
		instances := step_brep.extract_assembly_transforms(&f, scale, context.temp_allocator)
		defer delete(instances, context.temp_allocator)
		// Occurrences share product-definition ids, so one name per pd_id is resolved per request.
		name_cache := make(map[u32]string, 64, context.temp_allocator)
		total := len(instances)
		reported := limit
		if reported > total { reported = total }
		sb := strings.builder_make(allocator)
		fmt.sbprintf(&sb, `{"path":%s,"total_occurrences":%d,"reported":%d,"occurrences":[`, json_quote(path, allocator), total, reported)
		for i := 0; i < reported; i += 1 {
			inst := instances[i]
			if i > 0 { strings.write_byte(&sb, ',') }
			fmt.sbprintf(&sb, `{"occ_id":%d,"label":%s,"relating_product":%s,"related_product":%s}`,
				inst.occ_id, json_quote(inst.name, allocator),
				json_quote(cached_product_name(&f, &name_cache, inst.relating_pd, context.temp_allocator), allocator),
				json_quote(cached_product_name(&f, &name_cache, inst.related_pd, context.temp_allocator), allocator))
		}
		strings.write_string(&sb, "]}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_csg":
		op_s := get_str_arg(args, "op")
		pa := get_str_arg(args, "path_a")
		pb := get_str_arg(args, "path_b")
		out_p := get_str_arg(args, "out")
		if len(op_s) == 0 || len(pa) == 0 || len(pb) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (op, path_a, path_b, out)", true, allocator)
		}
		op: brep.CSG_Op
		switch op_s {
		case "union":     op = .Union
		case "subtract":  op = .Subtract
		case "intersect": op = .Intersect
		case: return wrap(fmt.tprintf("unknown csg op '%s'", op_s), true, allocator)
		}
		if tool_same_path(pa, out_p) {
			return wrap(tool_overwrite_msg("path_a", pa, "out", allocator), true, allocator)
		}
		if tool_same_path(pb, out_p) {
			return wrap(tool_overwrite_msg("path_b", pb, "out", allocator), true, allocator)
		}
		if guard := tool_file_check(pa); len(guard) > 0 { return wrap(guard, true, allocator) }
		if guard := tool_file_check(pb); len(guard) > 0 { return wrap(guard, true, allocator) }
		ma, msga, oka := mesh.stl_load_file(pa, context.temp_allocator, false)
		if !oka { return wrap(msga, true, allocator) }
		mb, msgb, okb := mesh.stl_load_file(pb, context.temp_allocator, false)
		if !okb { return wrap(msgb, true, allocator) }
		res, cerr := brep.csg_boolean_mesh(&ma, &mb, op, 1e-7, context.temp_allocator)
		if cerr.kind != .None { return wrap(cerr.message, true, allocator) }
		bin := mesh.stl_encode_binary(&res, "hw_cad csg", context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed: %v", werr), true, allocator)
		}
		return wrap(fmt.tprintf("wrote %s | op=%s tris=%d wt=%v vol=%.3f mm^3", out_p, op_s, res.tri_count, res.watertight, res.volume_mm3), false, allocator)

	case "cad_export_step":
		path := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out")
		name_p := get_str_arg(args, "name", "hw_cad_part")
		if len(path) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (path, out)", true, allocator)
		}
		if tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out", allocator), true, allocator)
		}
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		m, msg, ok := mesh.stl_load_file(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		if !brep.write_step_ap242_file(out_p, &m, name_p) {
			return wrap("STEP AP242 export failed", true, allocator)
		}
		return wrap(fmt.tprintf("wrote STEP AP242 %s (%d facets)", out_p, m.tri_count), false, allocator)

	case "cad_mass":
		path := get_str_arg(args, "path")
		mat_s := strings.to_lower(get_str_arg(args, "material", "pla"), context.temp_allocator)
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		preset := mesh.Material_Preset.PLA
		switch mat_s {
		case "pla":    preset = .PLA
		case "petg":   preset = .PETG
		case "abs":    preset = .ABS
		case "pa12":   preset = .PA12
		case "al6061": preset = .Al6061
		case "steel":  preset = .Steel_304
		case "brass":  preset = .Brass
		case "ti":     preset = .Ti6Al4V
		case: return wrap(fmt.tprintf("unknown material '%s'", mat_s), true, allocator)
		}
		// The schema documents STL *or* OBJ, so the shared extension-dispatching loader is used.
		m, msg, ok := load_mesh_any(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		mp := mesh.compute_mass_properties(&m)
		est := mesh.estimate_material(mp, preset)
		info := mesh.material_info(preset)
		return wrap(fmt.tprintf(
			"material=%s vol=%.3f mm^3 area=%.3f mm^2 mass=%.2f g est_cost=$%.2f centroid=(%.2f,%.2f,%.2f) Ixx=%.2f Iyy=%.2f Izz=%.2f",
			info.name, mp.volume_mm3, mp.surface_area_mm2, est.mass_g, est.est_cost_usd,
			mp.centroid_mm[0], mp.centroid_mm[1], mp.centroid_mm[2],
			est.inertia_g_mm2[0][0], est.inertia_g_mm2[1][1], est.inertia_g_mm2[2][2],
		), false, allocator)

	case "cad_repair":
		path := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		// An optional `out` that resolves to `path` would truncate the mesh before it is read.
		if len(out_p) > 0 && tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out", allocator), true, allocator)
		}
		m, msg, ok := load_mesh_any(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		topo := mesh.mesh_analyze_topology(&m)
		if len(out_p) > 0 {
			w := mesh.mesh_weld_vertices(&m, 1e-4, context.temp_allocator)
			_ = mesh.mesh_ensure_outward_winding(&w)
			bin := mesh.stl_encode_binary(&w, "hw_cad repair", context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
				return wrap(fmt.tprintf("write failed: %v", werr), true, allocator)
			}
		}
		return wrap(fmt.tprintf(
			"V=%d E=%d F=%d euler=%d components=%d closed_manifold=%v boundary=%d non_manifold=%d degenerate=%d",
			topo.vertex_count, topo.unique_edge_count, topo.face_count, topo.euler_chi,
			topo.components, topo.is_closed_manifold, topo.boundary_edges, topo.non_manifold_edges, topo.degenerate_tris,
		), false, allocator)

	case "cad_drawing":
		path := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out")
		if len(path) == 0 || len(out_p) == 0 { return wrap("missing required parameter (path, out)", true, allocator) }
		if tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out", allocator), true, allocator)
		}
		m, msg, ok := load_mesh_any(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		b := mesh.bvh_build(&m, context.temp_allocator)
		opts := render.DEFAULT_DRAWING_OPTIONS
		opts.title = get_str_arg(args, "title", opts.title)
		opts.part_number = get_str_arg(args, "part_number", opts.part_number)
		if !render.write_engineering_drawing_svg(out_p, &m, &b, opts) {
			return wrap("SVG drawing export failed", true, allocator)
		}
		return wrap(fmt.tprintf("wrote SVG drawing %s (%d tris)", out_p, m.tri_count), false, allocator)

	case "cad_gear":
		// Every knob is validated as f64 FIRST: a NaN/Inf/huge tooth count must never reach an int
		// cast, and the involute tessellator allocates proportionally to teeth * module.
		teeth_req := get_f64_arg(args, "teeth", 0.0)
		mod_req := get_f64_arg(args, "module_mm", 0.0)
		width_req := get_f64_arg(args, "width_mm", 0.0)
		bore_req := get_f64_arg(args, "bore_radius_mm", 0.0)
		out_p := get_str_arg(args, "out")
		if len(out_p) == 0 { return wrap("missing required parameter 'out'", true, allocator) }
		if !f64_is_finite(teeth_req) || teeth_req != math.floor(teeth_req) || !(teeth_req >= f64(GEAR_MIN_TEETH) && teeth_req <= f64(GEAR_MAX_TEETH)) {
			return wrap(fmt.tprintf(
				"invalid teeth %g (must be a finite integer in [%d, %d])", teeth_req, GEAR_MIN_TEETH, GEAR_MAX_TEETH), true, allocator)
		}
		if !f64_is_finite(mod_req) || !(mod_req > 0) {
			return wrap(fmt.tprintf("invalid module_mm %g (must be finite and > 0 mm)", mod_req), true, allocator)
		}
		if !f64_is_finite(width_req) || !(width_req > 0) {
			return wrap(fmt.tprintf("invalid width_mm %g (must be finite and > 0 mm)", width_req), true, allocator)
		}
		if !f64_is_finite(bore_req) || bore_req < 0 {
			return wrap(fmt.tprintf("invalid bore_radius_mm %g (must be finite and >= 0 mm)", bore_req), true, allocator)
		}
		teeth := int(teeth_req)
		mod_mm := clamp(mod_req, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		width_mm := clamp(width_req, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		bore_r: f64 = 0
		if bore_req > 0 {
			bore_r = clamp(bore_req, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		}
		doc: ir.Document
		ir.document_init(&doc, "mcp_gear", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		m, _, gerr := brep.make_involute_spur_gear_mesh(&doc, "spur_gear", teeth, mod_mm, width_mm, 20.0, bore_r, 6, context.temp_allocator)
		if gerr.kind != .None { return wrap(gerr.message, true, allocator) }
		bin := mesh.stl_encode_binary(&m, "hw_cad gear", context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed: %v", werr), true, allocator)
		}
		return wrap(fmt.tprintf("wrote gear %s | Z=%d m=%.2f w=%.2f tris=%d wt=%v vol=%.2f mm^3", out_p, teeth, mod_mm, width_mm, m.tri_count, m.watertight, m.volume_mm3), false, allocator)

	case "cad_pmi":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		data, rmsg := tool_file_read(path, context.temp_allocator)
		if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
		f: p21.File
		perr := p21.parse(data, &f, context.temp_allocator)
		if perr.message != "" {
			return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
		}
		sum := step_brep.summarize(&f)
		ps := step_brep.extract_pmi_summary(&f, sum.length_scale_mm, context.temp_allocator)
		reported := len(ps.entries)
		if reported > 10 { reported = 10 }
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		fmt.sbprintf(&sb, `,"scale_mm":%g,"total":%d,"gdt":%d,"dim":%d,"datums":%d,"tightest_mm":%.4f,"entries":[`,
			sum.length_scale_mm, len(ps.entries), ps.gdt_count, ps.dim_count, ps.datum_count, ps.tightest_mm)
		for i := 0; i < reported; i += 1 {
			e := ps.entries[i]
			if i > 0 { strings.write_byte(&sb, ',') }
			fmt.sbprintf(&sb, `{"id":%d,"kind":"%s","name":`, e.entity_id, pmi_kind_name(e.kind))
			strings.write_string(&sb, json_quote(e.name, allocator))
			if e.has_value {
				fmt.sbprintf(&sb, `,"value_mm":%.4f`, e.value_mm)
			}
			strings.write_byte(&sb, '}')
		}
		strings.write_string(&sb, "]}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_slice":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		m, msg, ok := mesh.stl_load_file(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		z_mm: f64 = 0
		has_z := false
		if v, exists := args["z_mm"]; exists {
			#partial switch x in v {
			case json.Float:
				z_mm = x
				has_z = true
			case json.Integer:
				z_mm = f64(x)
				has_z = true
			}
		}
		if !has_z { z_mm = f64(m.bounds_min[2] + m.bounds_max[2]) * 0.5 }
		if !f64_is_finite(z_mm) {
			return wrap(fmt.tprintf("invalid z_mm %g (must be finite)", z_mm), true, allocator)
		}
		sr, sok := brep.slice_mesh_z(&m, z_mm, allocator = context.temp_allocator)
		if !sok {
			return wrap(fmt.tprintf("slice plane z=%.4f mm did not intersect mesh '%s'", z_mm, path), true, allocator)
		}
		dxf_out := get_str_arg(args, "dxf_out")
		if len(dxf_out) > 0 && tool_same_path(path, dxf_out) {
			return wrap(tool_overwrite_msg("path", path, "dxf_out", allocator), true, allocator)
		}
		wrote_dxf := false
		if len(dxf_out) > 0 {
			dxf := sketch2d.export_dxf_ascii(sr.loops, "SLICE", true, context.temp_allocator)
			if werr := os.write_entire_file_from_string(dxf_out, dxf); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", dxf_out, werr), true, allocator)
			}
			wrote_dxf = true
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		fmt.sbprintf(&sb, `,"z_mm":%.4f,"loops":%d,"area_mm2":%.4f,"dxf_written":%v,"dxf_out":`,
			z_mm, len(sr.loops), sr.area_mm2, wrote_dxf)
		strings.write_string(&sb, json_quote(dxf_out, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_export_3mf":
		path := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out")
		if len(path) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (path, out)", true, allocator)
		}
		name_p := get_str_arg(args, "name", "hw_cad_part")
		if tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out", allocator), true, allocator)
		}
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		m, msg, ok := mesh.stl_load_file(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		if !mesh.threemf_write_file(out_p, &m, name_p) {
			return wrap(fmt.tprintf("3MF export failed: '%s' -> '%s'", path, out_p), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"out":`)
		strings.write_string(&sb, json_quote(out_p, allocator))
		strings.write_string(&sb, `,"name":`)
		strings.write_string(&sb, json_quote(name_p, allocator))
		fmt.sbprintf(&sb, `,"tris":%d,"watertight":%v}`, m.tri_count, m.watertight)
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_export_glb":
		path := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out")
		if len(path) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (path, out)", true, allocator)
		}
		smooth := true
		if v, exists := args["smooth"]; exists {
			#partial switch x in v {
			case json.Boolean:
				smooth = x
			case json.Integer:
				smooth = x != 0
			}
		}
		if tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out", allocator), true, allocator)
		}
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		m, msg, ok := mesh.stl_load_file(path, context.temp_allocator, false)
		if !ok { return wrap(msg, true, allocator) }
		if !mesh.glb_write_file(out_p, &m, "hw_cad_mesh", {0.72, 0.71, 0.68, 1.0}, smooth, 45.0) {
			return wrap(fmt.tprintf("GLB export failed: '%s' -> '%s'", path, out_p), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"out":`)
		strings.write_string(&sb, json_quote(out_p, allocator))
		fmt.sbprintf(&sb, `,"tris":%d,"smooth":%v,"crease_deg":%.1f}`, m.tri_count, smooth, 45.0)
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_voxelize":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		is_obj := strings.has_suffix(lower, ".obj")
		if !is_obj && !strings.has_suffix(lower, ".stl") {
			return wrap("cad_voxelize expects a .stl or .obj file", true, allocator)
		}
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		// Pitch is validated in f64 space before narrowing to f32: NaN/Inf/<=0 must never reach the sampler.
		pitch_req := get_f64_arg(args, "pitch_mm", f64(VOXEL_DEFAULT_PITCH))
		if !f64_is_finite(pitch_req) || !(pitch_req > 0) {
			return wrap(fmt.tprintf("invalid pitch_mm %g (must be finite and > 0 mm)", pitch_req), true, allocator)
		}
		pitch := f32(clamp(pitch_req, f64(VOXEL_MIN_PITCH_MM), f64(VOXEL_MAX_PITCH_MM)))
		maxd_req := get_f64_arg(args, "max_dim", f64(VOXEL_DEFAULT_MAX_DIM))
		if !f64_is_finite(maxd_req) { maxd_req = f64(VOXEL_DEFAULT_MAX_DIM) }
		max_dim := int(clamp(maxd_req, f64(VOXEL_MIN_DIM), f64(VOXEL_MAX_DIM)))
		include_supports := get_bool_arg(args, "include_supports", false)

		vm: mesh.Tri_Mesh
		if is_obj {
			om, omsg, ook := mesh.obj_load_file(path, context.temp_allocator, true)
			if !ook { return wrap(omsg, true, allocator) }
			vm = om
		} else {
			sm, smsg, sok := mesh.stl_load_file(path, context.temp_allocator, true)
			if !sok { return wrap(smsg, true, allocator) }
			vm = sm
		}
		defer mesh.mesh_destroy(&vm)
		b := mesh.bvh_build(&vm, context.temp_allocator)
		defer mesh.bvh_destroy(&b)
		vg, vok := mesh.voxelize_solid_bvh(&vm, &b, pitch, max_dim, context.temp_allocator)
		if !vok {
			return wrap(fmt.tprintf("voxelization failed for '%s' (pitch=%g mm, max_dim=%d)", path, f64(pitch), max_dim), true, allocator)
		}
		defer mesh.voxel_grid_destroy(&vg)
		support_vol := 0.0
		if include_supports {
			support_vol = mesh.voxel_mark_fdm_supports(&vg)
		}
		res_pitch := f64(vg.pitch_mm)
		solid_vol := f64(vg.solid_count) * res_pitch * res_pitch * res_pitch
		out_p := get_str_arg(args, "out_path")
		if len(out_p) > 0 && tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out_path", allocator), true, allocator)
		}
		out_tris := 0
		out_watertight := false
		if len(out_p) > 0 {
			grid := mesh.voxel_to_mesh(&vg, include_supports, context.temp_allocator)
			defer mesh.mesh_destroy(&grid)
			out_tris = grid.tri_count
			out_watertight = grid.watertight
			bin := mesh.stl_encode_binary(&grid, "hw_cad voxel", context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		fmt.sbprintf(&sb, `,"nx":%d,"ny":%d,"nz":%d,"pitch_mm":%s,"pitch_clamped":%v,"odd_columns":%d,"max_dim":%d,"include_supports":%v,"solid_count":%d,"solid_vol_mm3":%s,"support_count":%d,"support_vol_mm3":%s`,
			vg.nx, vg.ny, vg.nz, json_f64_3(res_pitch, allocator), vg.pitch_clamped, vg.odd_columns, max_dim, include_supports,
			vg.solid_count, json_f64_3(solid_vol, allocator), vg.support_count, json_f64_3(support_vol, allocator))
		if len(out_p) > 0 {
			strings.write_string(&sb, `,"out_path":`)
			strings.write_string(&sb, json_quote(out_p, allocator))
			fmt.sbprintf(&sb, `,"out_tris":%d,"out_watertight":%v`, out_tris, out_watertight)
		}
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_thread":
		major_d := get_f64_arg(args, "major_d_mm")
		pitch_mm := get_f64_arg(args, "pitch_mm")
		length_mm := get_f64_arg(args, "length_mm")
		if !f64_is_finite(major_d) || !(major_d > 0) {
			return wrap(fmt.tprintf("invalid major_d_mm %g (must be finite and > 0 mm)", major_d), true, allocator)
		}
		if !f64_is_finite(pitch_mm) || !(pitch_mm > 0) {
			return wrap(fmt.tprintf("invalid pitch_mm %g (must be finite and > 0 mm)", pitch_mm), true, allocator)
		}
		if !f64_is_finite(length_mm) || !(length_mm > 0) {
			return wrap(fmt.tprintf("invalid length_mm %g (must be finite and > 0 mm)", length_mm), true, allocator)
		}
		segs_req := get_f64_arg(args, "segs_per_turn", f64(THREAD_DEFAULT_SEGS_PER_TURN))
		if !f64_is_finite(segs_req) { segs_req = f64(THREAD_DEFAULT_SEGS_PER_TURN) }
		segs := int(clamp(segs_req, f64(THREAD_MIN_SEGS), f64(THREAD_MAX_SEGS)))
		row_steps := length_mm * f64(brep.THREAD_ROWS_PER_PITCH) / pitch_mm
		if !(row_steps <= f64(THREAD_MAX_ROWS)) {
			return wrap(fmt.tprintf(
				"thread is too dense to tessellate: length/pitch needs %g axial rows (limit %d), raise pitch_mm or shorten length_mm",
				row_steps, THREAD_MAX_ROWS), true, allocator)
		}
		doc: ir.Document
		ir.document_init(&doc, "mcp_thread", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		defer ir.document_destroy(&doc)
		tm, _, terr := brep.make_threaded_shaft_mesh(&doc, "threaded_shaft", major_d, pitch_mm, length_mm, segs, context.temp_allocator)
		if terr.kind != .None { return wrap(terr.message, true, allocator) }
		defer mesh.mesh_destroy(&tm)
		out_p := get_str_arg(args, "out_path")
		if len(out_p) > 0 {
			bin := mesh.stl_encode_binary(&tm, "hw_cad thread", context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"major_d_mm":`)
		strings.write_string(&sb, json_f64_3(major_d, allocator))
		strings.write_string(&sb, `,"pitch_mm":`)
		strings.write_string(&sb, json_f64_3(pitch_mm, allocator))
		strings.write_string(&sb, `,"length_mm":`)
		strings.write_string(&sb, json_f64_3(length_mm, allocator))
		fmt.sbprintf(&sb, `,"segs_per_turn":%d,"tris":%d,"watertight":%v,"volume_mm3":%s`,
			segs, tm.tri_count, tm.watertight, json_f64_3(f64(tm.volume_mm3), allocator))
		if len(out_p) > 0 {
			strings.write_string(&sb, `,"out_path":`)
			strings.write_string(&sb, json_quote(out_p, allocator))
		}
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_eval":
		source := get_str_arg(args, "source")
		path := get_str_arg(args, "path")
		if len(source) == 0 && len(path) == 0 {
			return wrap("cad_eval requires at least one of 'source' (inline .hwcad text) or 'path' (a .hwcad file)", true, allocator)
		}
		src := source
		if len(src) == 0 {
			data, rmsg := tool_file_read(path, context.temp_allocator)
			if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
			src = string(data)
		}
		if len(strings.trim_space(src)) == 0 {
			return wrap("cad_eval received an empty .hwcad document", true, allocator)
		}
		doc: ir.Document
		perr := hwcad_text.parse(src, &doc, context.temp_allocator)
		if perr.kind != .None {
			return wrap(fmt.tprintf("hwcad parse error: %s", perr.message), true, allocator)
		}
		defer ir.document_destroy(&doc)
		res, eerr := brep.evaluate_document(&doc, context.temp_allocator)
		if eerr.kind != .None {
			return wrap(fmt.tprintf("hwcad eval error: %s", eerr.message), true, allocator)
		}
		defer brep.eval_result_destroy(&res)
		merged := brep.eval_result_merge_mesh(&res, context.temp_allocator)
		defer mesh.mesh_destroy(&merged)
		out_stl := get_str_arg(args, "out_stl")
		out_glb := get_str_arg(args, "out_glb")
		out_3mf := get_str_arg(args, "out_3mf")
		// cad_eval may read a .hwcad document from `path`, so no export may target that same file.
		if len(path) > 0 {
			if len(out_stl) > 0 && tool_same_path(path, out_stl) {
				return wrap(tool_overwrite_msg("path", path, "out_stl", allocator), true, allocator)
			}
			if len(out_glb) > 0 && tool_same_path(path, out_glb) {
				return wrap(tool_overwrite_msg("path", path, "out_glb", allocator), true, allocator)
			}
			if len(out_3mf) > 0 && tool_same_path(path, out_3mf) {
				return wrap(tool_overwrite_msg("path", path, "out_3mf", allocator), true, allocator)
			}
		}
		if len(out_stl) > 0 && len(out_glb) > 0 && tool_same_path(out_stl, out_glb) {
			return wrap(tool_overwrite_msg("out_stl", out_stl, "out_glb", allocator), true, allocator)
		}
		if len(out_stl) > 0 && len(out_3mf) > 0 && tool_same_path(out_stl, out_3mf) {
			return wrap(tool_overwrite_msg("out_stl", out_stl, "out_3mf", allocator), true, allocator)
		}
		if len(out_glb) > 0 && len(out_3mf) > 0 && tool_same_path(out_glb, out_3mf) {
			return wrap(tool_overwrite_msg("out_glb", out_glb, "out_3mf", allocator), true, allocator)
		}
		if len(out_stl) > 0 {
			bin := mesh.stl_encode_binary(&merged, "hw_cad eval", context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
				return wrap(fmt.tprintf("STL write failed for '%s': %v", out_stl, werr), true, allocator)
			}
		}
		if len(out_glb) > 0 {
			if !mesh.glb_write_file(out_glb, &merged, doc.name) {
				return wrap(fmt.tprintf("GLB export failed: '%s'", out_glb), true, allocator)
			}
		}
		if len(out_3mf) > 0 {
			if !mesh.threemf_write_file(out_3mf, &merged, doc.name) {
				return wrap(fmt.tprintf("3MF export failed: '%s'", out_3mf), true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"name":`)
		strings.write_string(&sb, json_quote(doc.name, allocator))
		fmt.sbprintf(&sb, `,"bodies":%d,"tris":%d,"total_vol_mm3":%s,"watertight":%v`,
			len(res.bodies), merged.tri_count, json_f64_3(res.total_vol, allocator), merged.watertight)
		strings.write_string(&sb, `,"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		strings.write_string(&sb, `,"out_glb":`)
		strings.write_string(&sb, json_quote(out_glb, allocator))
		strings.write_string(&sb, `,"out_3mf":`)
		strings.write_string(&sb, json_quote(out_3mf, allocator))
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_simplify":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		out_p := get_str_arg(args, "out_path")
		if len(out_p) > 0 && tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out_path", allocator), true, allocator)
		}
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		// Both knobs are validated in f64 space: NaN/Inf/<=0 must never narrow into the kernel.
		cell_req := get_f64_arg(args, "cell_mm", 0.0)
		has_cell := false
		if _, exists := args["cell_mm"]; exists {
			has_cell = true
			if !f64_is_finite(cell_req) || !(cell_req > 0) {
				return wrap(fmt.tprintf("invalid cell_mm %g (must be finite and > 0 mm)", cell_req), true, allocator)
			}
		}
		target_req := get_f64_arg(args, "target_tris", 0.0)
		has_target := false
		if _, exists := args["target_tris"]; exists {
			has_target = true
			if !f64_is_finite(target_req) || !(target_req > 0) {
				return wrap(fmt.tprintf("invalid target_tris %g (must be finite and > 0)", target_req), true, allocator)
			}
		}
		if has_cell && has_target {
			return wrap("'cell_mm' and 'target_tris' are mutually exclusive", true, allocator)
		}
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, false)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		res: mesh.Simplify_Result
		sok: bool
		if has_cell {
			cell := f32(clamp(cell_req, f64(SIMPLIFY_MIN_CELL_MM), f64(SIMPLIFY_MAX_CELL_MM)))
			res, sok = mesh.mesh_simplify_cluster(&m, cell, context.temp_allocator)
		} else {
			target := max(m.tri_count / 4, 100)
			if target_req > 0 {
				target = int(clamp(target_req, 1.0, f64(SIMPLIFY_MAX_TARGET_TRIS)))
			}
			res, sok = mesh.mesh_simplify_target(&m, target, context.temp_allocator)
		}
		if !sok {
			return wrap(fmt.tprintf("simplification failed for '%s' (%d tris)", path, m.tri_count), true, allocator)
		}
		defer mesh.mesh_destroy(&res.mesh)
		if len(out_p) > 0 {
			bin := mesh.stl_encode_binary(&res.mesh, "hw_cad simplify", context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{`)
		fmt.sbprintf(&sb, `"src_tris":%d,"dst_tris":%d,"reduction_ratio":%s,"cell_mm":%s`,
			res.src_tris, res.dst_tris,
			json_f64_3(res.reduction_ratio, allocator),
			json_f64_3(f64(res.cell_mm), allocator))
		if len(out_p) > 0 {
			strings.write_string(&sb, `,"out_path":`)
			strings.write_string(&sb, json_quote(out_p, allocator))
		}
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_print_est":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		// Every numeric argument is checked for finiteness before it reaches the slicer config.
		layer_req := get_f64_arg(args, "layer_height_mm", 0.2)
		if !f64_is_finite(layer_req) || !(layer_req > 0) {
			return wrap(fmt.tprintf("invalid layer_height_mm %g (must be finite and > 0 mm)", layer_req), true, allocator)
		}
		infill_req := get_f64_arg(args, "infill_ratio", 0.2)
		if !f64_is_finite(infill_req) {
			return wrap(fmt.tprintf("invalid infill_ratio %g (must be finite)", infill_req), true, allocator)
		}
		per_req := get_f64_arg(args, "perimeters", 2.0)
		if !f64_is_finite(per_req) {
			return wrap(fmt.tprintf("invalid perimeters %g (must be finite)", per_req), true, allocator)
		}
		cfg := brep.DEFAULT_TOOLPATH_CONFIG
		cfg.layer_height_mm = clamp(layer_req, f64(PRINT_MIN_LAYER_MM), f64(PRINT_MAX_LAYER_MM))
		cfg.infill_ratio = clamp(infill_req, 0.0, 1.0)
		cfg.perimeters = int(clamp(per_req, 1.0, f64(PRINT_MAX_PERIMETERS)))
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, false)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		out_p := get_str_arg(args, "out_gcode")
		if len(out_p) > 0 && tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out_gcode", allocator), true, allocator)
		}
		stats: brep.Toolpath_Stats
		gcode_bytes := 0
		if len(out_p) > 0 {
			gcode, gstats, gok := brep.toolpath_emit_gcode(&m, cfg, allocator)
			if !gok {
				return wrap(fmt.tprintf("G-code emission failed for '%s' (%d tris)", path, m.tri_count), true, allocator)
			}
			defer delete(gcode, allocator)
			if werr := os.write_entire_file_from_string(out_p, gcode); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
			}
			gcode_bytes = len(gcode)
			stats = gstats
		} else {
			est, eok := brep.toolpath_estimate(&m, cfg, context.temp_allocator)
			if !eok {
				return wrap(fmt.tprintf("print estimate failed for '%s' (%d tris)", path, m.tri_count), true, allocator)
			}
			stats = est
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{`)
		fmt.sbprintf(&sb, `"layer_count":%d,"perimeter_len_mm":%s,"infill_len_mm":%s,"travel_len_mm":%s,"extruded_vol_mm3":%s,"filament_len_mm":%s,"filament_mass_g":%s,"estimated_time_s":%s`,
			stats.layer_count,
			json_f64_3(stats.perimeter_len_mm, allocator),
			json_f64_3(stats.infill_len_mm, allocator),
			json_f64_3(stats.travel_len_mm, allocator),
			json_f64_3(stats.extruded_vol_mm3, allocator),
			json_f64_3(stats.filament_len_mm, allocator),
			json_f64_3(stats.filament_mass_g, allocator),
			json_f64_3(stats.estimated_time_s, allocator))
		if len(out_p) > 0 {
			strings.write_string(&sb, `,"out_gcode":`)
			strings.write_string(&sb, json_quote(out_p, allocator))
			fmt.sbprintf(&sb, `,"gcode_bytes":%d`, gcode_bytes)
		}
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_he_validate":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, false)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		b: brep.HE_BRep
		brep.he_init(&b, context.temp_allocator)
		defer brep.he_destroy(&b)
		imported, open_edges, non_manifold := brep.he_from_mesh(&b, &m, 1000.0)
		if !imported {
			return wrap(fmt.tprintf("half-edge import produced no faces for '%s' (%d tris)", path, m.tri_count), true, allocator)
		}
		report := brep.he_validate(&b)
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{`)
		fmt.sbprintf(&sb, `"verts":%d,"edges":%d,"faces":%d,"halfedges":%d,"euler_chi":%d,"genus_hint":%d,"open_edges":%d,"import_non_manifold":%d,"boundary_halfedges":%d,"non_manifold_edges":%d,"twin_mismatch":%d,"loop_broken":%d,"valid":%v`,
			len(b.verts), len(b.edges), len(b.faces), len(b.halfedges),
			report.euler_chi, report.genus_hint, open_edges, non_manifold, report.boundary_halfedges,
			report.non_manifold_edges, report.twin_mismatch, report.loop_broken, report.valid)
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_dxf_extrude":
		path := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out_path")
		if len(path) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (path, out_path)", true, allocator)
		}
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".dxf") {
			return wrap(fmt.tprintf("cad_dxf_extrude expects a .dxf file, got '%s'", path), true, allocator)
		}
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		if tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out_path", allocator), true, allocator)
		}
		// The height is validated in f64 space, then clamped so tessellation stays bounded.
		h_req := get_f64_arg(args, "height_mm", 0.0)
		if !f64_is_finite(h_req) || !(h_req > 0) {
			return wrap(fmt.tprintf("invalid height_mm %g (must be finite and > 0 mm)", h_req), true, allocator)
		}
		height_mm := clamp(h_req, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		res, dxf_msg, dxf_ok := sketch2d.dxf_load_file(path, 32, context.temp_allocator)
		if !dxf_ok { return wrap(dxf_msg, true, allocator) }
		defer sketch2d.dxf_import_destroy(&res)
		closed := make([dynamic][][2]f64, context.temp_allocator)
		loops_skipped := 0
		for loop, i in res.loops {
			if res.is_closed[i] && len(loop) >= 3 {
				append(&closed, loop)
			} else {
				loops_skipped += 1
			}
		}
		if len(closed) == 0 {
			return wrap(fmt.tprintf("DXF '%s' contains no closed 2D loops to extrude", path), true, allocator)
		}
		doc: ir.Document
		ir.document_init(&doc, "mcp_dxf_extrude", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		defer ir.document_destroy(&doc)
		m, _, eerr := brep.extrude_profile_mesh(&doc, "dxf_part", closed[:], height_mm, 0.0, ir.DEFAULT_TOLERANCE, context.temp_allocator)
		if eerr.kind != .None { return wrap(eerr.message, true, allocator) }
		defer mesh.mesh_destroy(&m)
		bin := mesh.stl_encode_binary(&m, "hw_cad dxf extrude", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"loops":`)
		fmt.sbprintf(&sb, `%d,"loops_skipped":%d,"tris":%d,"watertight":%v,"volume_mm3":%s,"scale_to_mm":%s,"out_path":`,
			len(closed), loops_skipped, m.tri_count, m.watertight,
			json_f64_3(f64(m.volume_mm3), allocator), json_f64_3(res.stats.scale_to_mm, allocator))
		strings.write_string(&sb, json_quote(out_p, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_fillet_boss":
		out_p := get_str_arg(args, "out_path")
		if len(out_p) == 0 { return wrap("missing required parameter 'out_path'", true, allocator) }
		r_cyl := get_f64_arg(args, "r_cyl", 0.0)
		h_cyl := get_f64_arg(args, "h_cyl", 0.0)
		r_blend := get_f64_arg(args, "r_blend", 0.0)
		// Every dimension is checked for finiteness and sign before it can reach the revolve kernel.
		if !f64_is_finite(r_cyl) || !(r_cyl > 0) {
			return wrap(fmt.tprintf("invalid r_cyl %g (must be finite and > 0 mm)", r_cyl), true, allocator)
		}
		if !f64_is_finite(h_cyl) || !(h_cyl > 0) {
			return wrap(fmt.tprintf("invalid h_cyl %g (must be finite and > 0 mm)", h_cyl), true, allocator)
		}
		if !f64_is_finite(r_blend) || !(r_blend > 0) || !(r_blend < h_cyl) {
			return wrap(fmt.tprintf("invalid r_blend %g (must be finite, > 0 mm, and < h_cyl %g mm)", r_blend, h_cyl), true, allocator)
		}
		r_cyl_mm := clamp(r_cyl, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		h_cyl_mm := clamp(h_cyl, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		r_blend_mm := clamp(r_blend, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		if !(r_blend_mm < h_cyl_mm) {
			return wrap(fmt.tprintf(
				"r_blend %g mm is not below h_cyl %g mm once clamped to [%g, %g] mm",
				r_blend, h_cyl, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM)), true, allocator)
		}
		props, props_ok := brep.cyl_plane_fillet_analytic_props(r_cyl_mm, r_blend_mm, .Fillet_Concave)
		if !props_ok {
			return wrap(fmt.tprintf("analytic fillet properties unavailable for r_cyl=%g mm r_blend=%g mm", r_cyl_mm, r_blend_mm), true, allocator)
		}
		doc: ir.Document
		ir.document_init(&doc, "mcp_fillet_boss", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		defer ir.document_destroy(&doc)
		m, _, berr := brep.make_filleted_boss_mesh(&doc, "fillet_boss", r_cyl_mm, h_cyl_mm, r_blend_mm, allocator = context.temp_allocator)
		if berr.kind != .None { return wrap(berr.message, true, allocator) }
		defer mesh.mesh_destroy(&m)
		bin := mesh.stl_encode_binary(&m, "hw_cad fillet boss", context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"tris":`)
		fmt.sbprintf(&sb, `%d,"watertight":%v,"volume_mm3":%s,"fillet_vol_mm3":%s,"out_path":`,
			m.tri_count, m.watertight,
			json_f64_3(f64(m.volume_mm3), allocator), json_f64_3(props.volume_mm3, allocator))
		strings.write_string(&sb, json_quote(out_p, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_convert_mesh":
		path := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out_path")
		if len(path) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (path, out_path)", true, allocator)
		}
		name_p := get_str_arg(args, "name", "hw_cad_part")
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		if tool_same_path(path, out_p) {
			return wrap(tool_overwrite_msg("path", path, "out_path", allocator), true, allocator)
		}
		lower := strings.to_lower(out_p, context.temp_allocator)
		format := ""
		if strings.has_suffix(lower, ".stl") {
			format = "stl"
		} else if strings.has_suffix(lower, ".obj") {
			format = "obj"
		} else if strings.has_suffix(lower, ".glb") {
			format = "glb"
		} else if strings.has_suffix(lower, ".3mf") {
			format = "3mf"
		} else if strings.has_suffix(lower, ".step") || strings.has_suffix(lower, ".stp") {
			format = "step"
		} else {
			return wrap(fmt.tprintf("unsupported output extension for '%s' (expected .stl, .obj, .glb, .3mf, .step, or .stp)", out_p), true, allocator)
		}
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, true)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		wrote := true
		wrote_err := ""
		switch format {
		case "stl":
			bin := mesh.stl_encode_binary(&m, name_p, context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
				wrote = false
				wrote_err = fmt.tprintf("%v", werr)
			}
		case "obj":
			if !mesh.obj_write_file(out_p, &m, true, 45.0, name_p) {
				wrote = false
				wrote_err = "OBJ export returned false"
			}
		case "glb":
			if !mesh.glb_write_file(out_p, &m, name_p, {0.72, 0.71, 0.68, 1.0}, true, 45.0) {
				wrote = false
				wrote_err = "GLB export returned false"
			}
		case "3mf":
			if !mesh.threemf_write_file(out_p, &m, name_p) {
				wrote = false
				wrote_err = "3MF export returned false"
			}
		case "step":
			if !brep.write_step_ap242_file(out_p, &m, name_p) {
				wrote = false
				wrote_err = "STEP AP242 export returned false"
			}
		}
		if !wrote {
			return wrap(fmt.tprintf("%s export failed for '%s' -> '%s': %s", format, path, out_p, wrote_err), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"in_path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		strings.write_string(&sb, `,"out_path":`)
		strings.write_string(&sb, json_quote(out_p, allocator))
		strings.write_string(&sb, `,"format":`)
		strings.write_string(&sb, json_quote(format, allocator))
		fmt.sbprintf(&sb, `,"tris":%d,"watertight":%v}`, m.tri_count, m.watertight)
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_bom":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".step") && !strings.has_suffix(lower, ".stp") {
			return wrap("cad_bom expects a .step or .stp file", true, allocator)
		}
		format := get_str_arg(args, "format", "md")
		if format != "md" && format != "csv" {
			return wrap(fmt.tprintf("unknown format '%s' (expected md|csv)", format), true, allocator)
		}
		data, rmsg := tool_file_read(path, context.temp_allocator)
		if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
		f: p21.File
		perr := p21.parse(data, &f, context.temp_allocator)
		defer p21.file_destroy(&f)
		if perr.message != "" {
			return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
		}
		// The report clones every part name, so it must be released through bom_destroy.
		report := brep.build_step_bom(&f, context.temp_allocator)
		defer brep.bom_destroy(&report)
		// Only the requested renderer runs: building the Markdown table just to discard it doubles
		// the work on large assemblies.
		table: string
		if format == "csv" {
			table = brep.bom_format_csv(&report, context.temp_allocator)
		} else {
			table = brep.bom_format_markdown(&report, context.temp_allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		fmt.sbprintf(&sb, `,"total_instances":%d,"unique_parts":%d,"format":`,
			report.total_instances, report.unique_parts)
		strings.write_string(&sb, json_quote(format, allocator))
		strings.write_string(&sb, `,"table":`)
		strings.write_string(&sb, json_quote(table, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_gyroid":
		out_p := get_str_arg(args, "out_path")
		if len(out_p) == 0 { return wrap("missing required parameter 'out_path'", true, allocator) }
		// Every dimension is checked for finiteness and sign before the tet mesher allocates its grid.
		size_req := get_f64_arg(args, "size_mm", 0.0)
		if !f64_is_finite(size_req) || !(size_req > 0) {
			return wrap(fmt.tprintf("invalid size_mm %g (must be finite and > 0 mm)", size_req), true, allocator)
		}
		cell_req := get_f64_arg(args, "cell_mm", 0.0)
		if !f64_is_finite(cell_req) || !(cell_req > 0) {
			return wrap(fmt.tprintf("invalid cell_mm %g (must be finite and > 0 mm)", cell_req), true, allocator)
		}
		wall_req := get_f64_arg(args, "wall_mm", 0.0)
		if !f64_is_finite(wall_req) || !(wall_req > 0) {
			return wrap(fmt.tprintf("invalid wall_mm %g (must be finite and > 0 mm)", wall_req), true, allocator)
		}
		res_req := get_f64_arg(args, "res", f64(GYROID_DEFAULT_RES))
		if !f64_is_finite(res_req) { res_req = f64(GYROID_DEFAULT_RES) }
		res := int(clamp(res_req, f64(GYROID_MIN_RES), f64(GYROID_MAX_RES)))
		size_mm := clamp(size_req, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		cell_mm := clamp(cell_req, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		wall_mm := clamp(wall_req, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		// Pad the sampling box by one sample step so the clipped lattice closes on all six sides.
		pad := size_mm * 0.5 + size_mm / f64(res)
		params := Gyroid_SDF_Params{half_mm = size_mm * 0.5, cell_mm = cell_mm, wall_mm = wall_mm}
		m, gok := mesh.marching_tet_isosurface(gyroid_box_shell_sdf, &params, {-pad, -pad, -pad}, {pad, pad, pad}, res, res, res, 0.0, context.temp_allocator)
		if !gok || m.tri_count <= 0 {
			mesh.mesh_destroy(&m)
			return wrap(fmt.tprintf(
				"gyroid isosurface extraction failed (size=%g mm, cell=%g mm, wall=%g mm, res=%d); raise res or thicken wall_mm",
				size_mm, cell_mm, wall_mm, res), true, allocator)
		}
		defer mesh.mesh_destroy(&m)
		bin := mesh.stl_encode_binary(&m, "hw_cad gyroid", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{`)
		fmt.sbprintf(&sb, `"tris":%d,"watertight":%v,"volume_mm3":`, m.tri_count, m.watertight)
		strings.write_string(&sb, json_f64_3(f64(m.volume_mm3), allocator))
		strings.write_string(&sb, `,"out_path":`)
		strings.write_string(&sb, json_quote(out_p, allocator))
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_spring":
		out_p := get_str_arg(args, "out_path")
		if len(out_p) == 0 { return wrap("missing required parameter 'out_path'", true, allocator) }
		mean_r := get_f64_arg(args, "mean_r", 0.0)
		wire_r := get_f64_arg(args, "wire_r", 0.0)
		pitch := get_f64_arg(args, "pitch", 0.0)
		turns := get_f64_arg(args, "turns", 0.0)
		if !f64_is_finite(mean_r) || !(mean_r > 0) {
			return wrap(fmt.tprintf("invalid mean_r %g (must be finite and > 0 mm)", mean_r), true, allocator)
		}
		if !f64_is_finite(wire_r) || !(wire_r > 0) {
			return wrap(fmt.tprintf("invalid wire_r %g (must be finite and > 0 mm)", wire_r), true, allocator)
		}
		if !f64_is_finite(pitch) || !(pitch > 0) {
			return wrap(fmt.tprintf("invalid pitch %g (must be finite and > 0 mm)", pitch), true, allocator)
		}
		if !f64_is_finite(turns) || !(turns > 0) {
			return wrap(fmt.tprintf("invalid turns %g (must be finite and > 0)", turns), true, allocator)
		}
		spec := brep.spring_spec_default(mean_r, wire_r, pitch, turns)
		if _, has_segs := args["segs"]; has_segs {
			segs_req := get_f64_arg(args, "segs", f64(brep.SPRING_DEFAULT_SEGS_PER_TURN))
			if !f64_is_finite(segs_req) { segs_req = f64(brep.SPRING_DEFAULT_SEGS_PER_TURN) }
			spec.segs_per_turn = int(clamp(segs_req, f64(brep.SPRING_MIN_SEGS_PER_TURN), f64(SPRING_MAX_SEGS_PER_TURN)))
		}
		if _, has_wire := args["wire_segs"]; has_wire {
			wire_req := get_f64_arg(args, "wire_segs", f64(brep.SPRING_DEFAULT_WIRE_SEGS))
			if !f64_is_finite(wire_req) { wire_req = f64(brep.SPRING_DEFAULT_WIRE_SEGS) }
			spec.wire_segs = int(clamp(wire_req, f64(brep.SPRING_MIN_WIRE_SEGS), f64(SPRING_MAX_WIRE_SEGS)))
		}
		doc: ir.Document
		ir.document_init(&doc, "mcp_spring", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		defer ir.document_destroy(&doc)
		sm, _, sm_err := brep.make_helical_spring_mesh(&doc, "spring", spec, allocator = context.temp_allocator)
		if sm_err.kind != .None { return wrap(sm_err.message, true, allocator) }
		defer mesh.mesh_destroy(&sm)
		bin := mesh.stl_encode_binary(&sm, "hw_cad spring", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{`)
		fmt.sbprintf(&sb, `"tris":%d,"watertight":%v,"volume_mm3":`, sm.tri_count, sm.watertight)
		strings.write_string(&sb, json_f64_3(f64(sm.volume_mm3), allocator))
		strings.write_string(&sb, `,"out_path":`)
		strings.write_string(&sb, json_quote(out_p, allocator))
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_fastener":
		size_name := get_str_arg(args, "size")
		kind := get_str_arg(args, "kind")
		out_p := get_str_arg(args, "out_path")
		if len(size_name) == 0 || len(kind) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (size, kind, out_path)", true, allocator)
		}
		if kind != "nut" && kind != "washer" && kind != "head" {
			return wrap(fmt.tprintf("unknown kind '%s' (expected nut|washer|head)", kind), true, allocator)
		}
		spec, found := brep.find_iso_fastener(size_name)
		if !found {
			return wrap(fmt.tprintf(
				"unknown ISO metric size '%s' (expected M3, M4, M5, M6, M8, M10, M12, or M16)", size_name), true, allocator)
		}
		doc: ir.Document
		ir.document_init(&doc, "mcp_fastener", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		defer ir.document_destroy(&doc)
		fm: mesh.Tri_Mesh
		f_err: ir.Eval_Error
		switch kind {
		case "nut":
			fm, _, f_err = brep.make_hex_nut_mesh(&doc, spec.name, spec, allocator = context.temp_allocator)
		case "washer":
			fm, _, f_err = brep.make_washer_mesh(&doc, spec.name, spec, allocator = context.temp_allocator)
		case "head":
			fm, _, f_err = brep.make_hex_head_prism_mesh(&doc, spec.name, spec.across_flats_mm, spec.head_h_mm, allocator = context.temp_allocator)
		}
		if f_err.kind != .None { return wrap(f_err.message, true, allocator) }
		defer mesh.mesh_destroy(&fm)
		bin := mesh.stl_encode_binary(&fm, "hw_cad fastener", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_p, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"size":`)
		strings.write_string(&sb, json_quote(spec.name, allocator))
		strings.write_string(&sb, `,"kind":`)
		strings.write_string(&sb, json_quote(kind, allocator))
		fmt.sbprintf(&sb, `,"tris":%d,"watertight":%v,"volume_mm3":`, fm.tri_count, fm.watertight)
		strings.write_string(&sb, json_f64_3(f64(fm.volume_mm3), allocator))
		strings.write_string(&sb, `,"out_path":`)
		strings.write_string(&sb, json_quote(out_p, allocator))
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_orient":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		oh_req := get_f64_arg(args, "overhang_deg", ORIENT_DEFAULT_OVERHANG_DEG)
		if !f64_is_finite(oh_req) {
			return wrap(fmt.tprintf("invalid overhang_deg %g (must be a finite angle in degrees)", oh_req), true, allocator)
		}
		oh_deg := clamp(oh_req, ORIENT_MIN_OVERHANG_DEG, ORIENT_MAX_OVERHANG_DEG)
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, false)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		obb, obb_ok := mesh.mesh_compute_obb(&m)
		if !obb_ok {
			return wrap(fmt.tprintf("oriented bounding box needs a non-empty mesh; '%s' has %d triangles", path, m.tri_count), true, allocator)
		}
		rep, rep_ok := mesh.mesh_suggest_fdm_orientation(&m, oh_deg)
		if !rep_ok {
			return wrap(fmt.tprintf("FDM orientation scoring failed for '%s' (%d triangles)", path, m.tri_count), true, allocator)
		}
		best := rep.candidates[rep.best_idx]
		dims := [3]f64{2.0 * obb.half_ext[0], 2.0 * obb.half_ext[1], 2.0 * obb.half_ext[2]}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"obb_dims_mm":[`)
		fmt.sbprintf(&sb, `%s,%s,%s]`, json_f64_3(dims[0], allocator), json_f64_3(dims[1], allocator), json_f64_3(dims[2], allocator))
		strings.write_string(&sb, `,"obb_vol_mm3":`)
		strings.write_string(&sb, json_f64_3(obb.volume, allocator))
		strings.write_string(&sb, `,"best_up":`)
		strings.write_string(&sb, json_quote(best.name, allocator))
		strings.write_string(&sb, `,"bed_contact_area_mm2":`)
		strings.write_string(&sb, json_f64_3(best.bed_contact_area, allocator))
		strings.write_string(&sb, `,"overhang_area_mm2":`)
		strings.write_string(&sb, json_f64_3(best.overhang_area, allocator))
		strings.write_string(&sb, `,"support_height_mm":`)
		strings.write_string(&sb, json_f64_3(best.support_height, allocator))
		strings.write_string(&sb, `,"score":`)
		strings.write_string(&sb, json_f64_3(best.score, allocator))
		strings.write_string(&sb, `,"overhang_deg":`)
		strings.write_string(&sb, json_f64_3(oh_deg, allocator))
		strings.write_string(&sb, "}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_deviation":
		pa := get_str_arg(args, "path_a")
		pb := get_str_arg(args, "path_b")
		if len(pa) == 0 || len(pb) == 0 { return wrap("missing path_a or path_b", true, allocator) }
		if guard := tool_file_check(pa); len(guard) > 0 { return wrap(guard, true, allocator) }
		if guard := tool_file_check(pb); len(guard) > 0 { return wrap(guard, true, allocator) }
		samp_req := get_f64_arg(args, "samples", f64(DEVIATION_DEFAULT_SAMPLES))
		if !f64_is_finite(samp_req) {
			return wrap(fmt.tprintf("invalid samples %g (must be finite)", samp_req), true, allocator)
		}
		samples := int(clamp(samp_req, f64(DEVIATION_MIN_SAMPLES), f64(DEVIATION_MAX_SAMPLES)))
		ma, ma_msg, oka := load_mesh_any(pa, context.temp_allocator, false)
		if !oka { return wrap(ma_msg, true, allocator) }
		defer mesh.mesh_destroy(&ma)
		mb, mb_msg, okb := load_mesh_any(pb, context.temp_allocator, false)
		if !okb { return wrap(mb_msg, true, allocator) }
		defer mesh.mesh_destroy(&mb)
		ba := mesh.bvh_build(&ma, context.temp_allocator)
		defer mesh.bvh_destroy(&ba)
		bb := mesh.bvh_build(&mb, context.temp_allocator)
		defer mesh.bvh_destroy(&bb)
		dev, dev_ok := mesh.mesh_hausdorff_deviation(&ma, &ba, &mb, &bb, samples)
		if !dev_ok {
			return wrap(fmt.tprintf(
				"deviation measurement failed for '%s' vs '%s' (%d / %d triangles, samples=%d)",
				pa, pb, ma.tri_count, mb.tri_count, samples), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"max_dist_mm":`)
		strings.write_string(&sb, json_f64_3(dev.max_dist_mm, allocator))
		strings.write_string(&sb, `,"a_to_b_max":`)
		strings.write_string(&sb, json_f64_3(dev.a_to_b_max, allocator))
		strings.write_string(&sb, `,"b_to_a_max":`)
		strings.write_string(&sb, json_f64_3(dev.b_to_a_max, allocator))
		strings.write_string(&sb, `,"rms_dist_mm":`)
		strings.write_string(&sb, json_f64_3(dev.rms_dist_mm, allocator))
		strings.write_string(&sb, `,"mean_dist_mm":`)
		strings.write_string(&sb, json_f64_3(dev.mean_dist_mm, allocator))
		fmt.sbprintf(&sb, `,"samples":%d}`, dev.samples)
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_dfm_gpu":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, false)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		stats, gpu_ok := dfm.gpu_dfm_classify(&m)
		if !gpu_ok {
			return wrap("GPU DFM classification is unavailable (Metal device or pipeline init failed, or the mesh has no usable triangles)", true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		fmt.sbprintf(&sb, `,"tris":%d,"overhang_tris":%d,"overhang_area_mm2":`,
			m.tri_count, stats.overhang_tris)
		strings.write_string(&sb, json_f64_3(stats.overhang_area_mm2, allocator))
		fmt.sbprintf(&sb, `,"zero_draft_tris":%d,"bed_contact_tris":%d,"bed_area_mm2":`,
			stats.zero_draft_tris, stats.bed_contact_tris)
		strings.write_string(&sb, json_f64_3(stats.bed_area_mm2, allocator))
		strings.write_string(&sb, `,"gpu_ms":`)
		strings.write_string(&sb, json_f64_6(stats.gpu_ms, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_sheet_bend":
		thickness := get_f64_arg(args, "thickness_mm", 0.0)
		radius := get_f64_arg(args, "inner_radius_mm", 0.0)
		angle := get_f64_arg(args, "bend_angle_deg", 0.0)
		k := get_f64_arg(args, "k_factor", SHEET_DEFAULT_K)
		// Every dimension is validated in f64 space before it can reach the bend kernel.
		if !f64_is_finite(thickness) || !(thickness > 0) {
			return wrap(fmt.tprintf("invalid thickness_mm %g (must be finite and > 0 mm)", thickness), true, allocator)
		}
		if !f64_is_finite(radius) || !(radius > 0) {
			return wrap(fmt.tprintf("invalid inner_radius_mm %g (must be finite and > 0 mm)", radius), true, allocator)
		}
		if !f64_is_finite(angle) || !(angle > 0 && angle < 180) {
			return wrap(fmt.tprintf("invalid bend_angle_deg %g (must be finite and strictly between 0 and 180 degrees)", angle), true, allocator)
		}
		if !f64_is_finite(k) || !(k > 0 && k <= 1) {
			return wrap(fmt.tprintf("invalid k_factor %g (must be finite and in (0, 1])", k), true, allocator)
		}
		bend, bend_ok := brep.sheet_bend_calc(brep.Sheet_Bend_Spec{
			thickness_mm = thickness,
			inner_radius_mm = radius,
			k_factor = k,
			bend_angle_deg = angle,
		})
		if !bend_ok {
			return wrap(fmt.tprintf(
				"bend calculation failed for t=%g mm, r=%g mm, angle=%g deg, k=%g", thickness, radius, angle, k), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"bend_allowance_mm":`)
		strings.write_string(&sb, json_f64_3(bend.bend_allowance_mm, allocator))
		strings.write_string(&sb, `,"outside_setback_mm":`)
		strings.write_string(&sb, json_f64_3(bend.outside_setback_mm, allocator))
		strings.write_string(&sb, `,"bend_deduction_mm":`)
		strings.write_string(&sb, json_f64_3(bend.bend_deduction_mm, allocator))
		strings.write_string(&sb, `,"k_factor":`)
		strings.write_string(&sb, json_f64_3(k, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_sheet_bracket":
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) == 0 { return wrap("missing required parameter 'out_stl'", true, allocator) }
		width := get_f64_arg(args, "width_mm", 0.0)
		leg_a := get_f64_arg(args, "leg_a_mm", 0.0)
		leg_b := get_f64_arg(args, "leg_b_mm", 0.0)
		thickness := get_f64_arg(args, "thickness_mm", 0.0)
		radius := get_f64_arg(args, "inner_radius_mm", 0.0)
		k := get_f64_arg(args, "k_factor", SHEET_DEFAULT_K)
		if !f64_is_finite(width) || !(width > 0) {
			return wrap(fmt.tprintf("invalid width_mm %g (must be finite and > 0 mm)", width), true, allocator)
		}
		if !f64_is_finite(leg_a) || !(leg_a > 0) {
			return wrap(fmt.tprintf("invalid leg_a_mm %g (must be finite and > 0 mm)", leg_a), true, allocator)
		}
		if !f64_is_finite(leg_b) || !(leg_b > 0) {
			return wrap(fmt.tprintf("invalid leg_b_mm %g (must be finite and > 0 mm)", leg_b), true, allocator)
		}
		if !f64_is_finite(thickness) || !(thickness > 0) {
			return wrap(fmt.tprintf("invalid thickness_mm %g (must be finite and > 0 mm)", thickness), true, allocator)
		}
		if !f64_is_finite(radius) || !(radius > 0) {
			return wrap(fmt.tprintf("invalid inner_radius_mm %g (must be finite and > 0 mm)", radius), true, allocator)
		}
		if !f64_is_finite(k) || !(k > 0 && k <= 1) {
			return wrap(fmt.tprintf("invalid k_factor %g (must be finite and in (0, 1])", k), true, allocator)
		}
		spec := brep.Sheet_Bend_Spec{
			thickness_mm = thickness,
			inner_radius_mm = radius,
			k_factor = k,
			bend_angle_deg = 90,
		}
		doc: ir.Document
		ir.document_init(&doc, "mcp_sheet_bracket", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		defer ir.document_destroy(&doc)
		// The kernel rejects legs that do not clear the outside radius and a bad K-factor.
		m, flat_len_mm, flat_width_mm, _, berr := brep.make_sheet_l_bracket_mesh(
			&doc, "sheet_bracket", width, leg_a, leg_b, thickness, radius,
			k_factor = k, allocator = context.temp_allocator,
		)
		if berr.kind != .None { return wrap(berr.message, true, allocator) }
		defer mesh.mesh_destroy(&m)
		bin := mesh.stl_encode_binary(&m, "hw_cad sheet bracket", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		out_dxf := get_str_arg(args, "out_dxf")
		dxf_text := ""
		wrote_dxf := false
		if len(out_dxf) > 0 {
			bend, bend_ok := brep.sheet_bend_calc(spec)
			if !bend_ok {
				return wrap(fmt.tprintf(
					"bend calculation failed for t=%g mm, r=%g mm, k=%g", thickness, radius, k), true, allocator)
			}
			// The bend line sits on the neutral axis of the flat pattern, measured along the first leg.
			bend_line_x := leg_a - bend.outside_setback_mm + bend.bend_allowance_mm * 0.5
			dxf, dxf_ok := brep.export_sheet_flat_dxf(flat_len_mm, flat_width_mm, []f64{bend_line_x}, context.temp_allocator)
			if !dxf_ok {
				return wrap(fmt.tprintf(
					"flat-pattern DXF export failed (bend line x=%.4f mm outside 0..%.4f mm)", bend_line_x, flat_len_mm), true, allocator)
			}
			dxf_text = dxf
		}
		if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
		}
		if len(out_dxf) > 0 {
			if werr := os.write_entire_file_from_string(out_dxf, dxf_text); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_dxf, werr), true, allocator)
			}
			wrote_dxf = true
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"tris":`)
		fmt.sbprintf(&sb, `%d,"watertight":%v,"volume_mm3":`, m.tri_count, m.watertight)
		strings.write_string(&sb, json_f64_3(f64(m.volume_mm3), allocator))
		strings.write_string(&sb, `,"flat_len_mm":`)
		strings.write_string(&sb, json_f64_3(flat_len_mm, allocator))
		strings.write_string(&sb, `,"flat_width_mm":`)
		strings.write_string(&sb, json_f64_3(flat_width_mm, allocator))
		strings.write_string(&sb, `,"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		if wrote_dxf {
			strings.write_string(&sb, `,"out_dxf":`)
			strings.write_string(&sb, json_quote(out_dxf, allocator))
		}
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	case "cad_section_svg":
		path := get_str_arg(args, "path")
		out_svg := get_str_arg(args, "out_svg")
		if len(path) == 0 || len(out_svg) == 0 {
			return wrap("missing required parameter (path, out_svg)", true, allocator)
		}
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		if !strings.has_suffix(strings.to_lower(out_svg, context.temp_allocator), ".svg") {
			return wrap(fmt.tprintf("out_svg must end in .svg, got '%s'", out_svg), true, allocator)
		}
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, false)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		// The plane defaults to the mesh mid-height; an explicit z_mm is validated in f64 space first.
		z_mm := f64(m.bounds_min[2] + m.bounds_max[2]) * 0.5
		if _, exists := args["z_mm"]; exists {
			z_req := get_f64_arg(args, "z_mm", z_mm)
			if !f64_is_finite(z_req) {
				return wrap(fmt.tprintf("invalid z_mm %g (must be finite)", z_req), true, allocator)
			}
			z_mm = z_req
		}
		sr, sok := brep.slice_mesh_z(&m, z_mm, allocator = context.temp_allocator)
		if !sok {
			return wrap(fmt.tprintf("slice plane z=%.4f mm did not intersect mesh '%s'", z_mm, path), true, allocator)
		}
		defer brep.slice_result_destroy(&sr)
		opts := render.DEFAULT_SECTION_SVG_OPTIONS
		opts.title = get_str_arg(args, "title", opts.title)
		opts.z_mm = z_mm
		opts.dark_theme = get_bool_arg(args, "dark_theme", opts.dark_theme)
		if !render.write_section_svg_file(out_svg, sr.loops, opts) {
			return wrap(fmt.tprintf("section SVG export failed: '%s' -> '%s'", path, out_svg), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"z_mm":`)
		strings.write_string(&sb, json_f64_3(z_mm, allocator))
		fmt.sbprintf(&sb, `,"loops":%d,"area_mm2":`, len(sr.loops))
		strings.write_string(&sb, json_f64_3(sr.area_mm2, allocator))
		strings.write_string(&sb, `,"out_svg":`)
		strings.write_string(&sb, json_quote(out_svg, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_nurbs_primitive":
		kind := get_str_arg(args, "kind")
		if len(kind) == 0 { return wrap("missing required parameter 'kind'", true, allocator) }
		known := kind == "sphere" || kind == "cylinder" || kind == "cone" || kind == "torus"
		if !known {
			return wrap(fmt.tprintf("unknown kind '%s' (expected sphere|cylinder|cone|torus)", kind), true, allocator)
		}
		// The radius is the one shared dimension: validate it in f64 space, then clamp the window.
		radius := get_f64_arg(args, "radius_mm", 0.0)
		if !f64_is_finite(radius) || !(radius > 0) {
			return wrap(fmt.tprintf("invalid radius_mm %g (must be finite and > 0 mm)", radius), true, allocator)
		}
		radius = clamp(radius, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		center := [3]f64{0, 0, 0}
		axis := [3]f64{0, 0, 1}
		x_axis := [3]f64{1, 0, 0}
		srf: nurbs.Surface
		nerr: nurbs.Error
		switch kind {
		case "sphere":
			srf, nerr = nurbs.surface_sphere_rational(center, radius, context.temp_allocator)
		case "cylinder":
			height := get_f64_arg(args, "height_mm", 10.0)
			if !f64_is_finite(height) || !(height > 0) {
				return wrap(fmt.tprintf("invalid height_mm %g (must be finite and > 0 mm)", height), true, allocator)
			}
			height = clamp(height, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
			srf, nerr = nurbs.surface_cylinder_rational(center, axis, x_axis, radius, height, context.temp_allocator)
		case "cone":
			height := get_f64_arg(args, "height_mm", 10.0)
			if !f64_is_finite(height) || !(height > 0) {
				return wrap(fmt.tprintf("invalid height_mm %g (must be finite and > 0 mm)", height), true, allocator)
			}
			half_deg := get_f64_arg(args, "half_angle_deg", 25.0)
			// The kernel only accepts a half angle strictly inside (0, 90) degrees.
			if !f64_is_finite(half_deg) || !(half_deg > 0 && half_deg < 90) {
				return wrap(fmt.tprintf("invalid half_angle_deg %g (must be finite and strictly between 0 and 90)", half_deg), true, allocator)
			}
			height = clamp(height, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
			srf, nerr = nurbs.surface_cone_rational(center, axis, x_axis, half_deg * math.PI / 180.0, height, context.temp_allocator)
		case "torus":
			minor_r := get_f64_arg(args, "minor_r_mm", radius * 0.25)
			if !f64_is_finite(minor_r) || !(minor_r > 0) {
				return wrap(fmt.tprintf("invalid minor_r_mm %g (must be finite and > 0 mm)", minor_r), true, allocator)
			}
			minor_r = clamp(minor_r, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
			if !(minor_r < radius) {
				return wrap(fmt.tprintf(
					"invalid minor_r_mm %g (must be strictly less than radius_mm %g)", minor_r, radius),
					true, allocator)
			}
			srf, nerr = nurbs.surface_torus_rational(center, axis, x_axis, radius, minor_r, context.temp_allocator)
		}
		if nerr != .None {
			return wrap(fmt.tprintf("NURBS %s surface construction failed: %v", kind, nerr), true, allocator)
		}
		defer nurbs.surface_destroy(&srf)
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"kind":`)
		strings.write_string(&sb, json_quote(kind, allocator))
		fmt.sbprintf(&sb, `,"deg_u":%d,"deg_v":%d,"nu":%d,"nv":%d,"knots_u":[`, srf.deg_u, srf.deg_v, srf.nu, srf.nv)
		for k, i in srf.knots_u {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, json_f64_3(k, allocator))
		}
		strings.write_string(&sb, `],"knots_v":[`)
		for k, i in srf.knots_v {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, json_f64_3(k, allocator))
		}
		fmt.sbprintf(&sb, `],"rational":%v,"center_pt":[`, len(srf.weights) > 0)
		for c, i in center {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, json_f64_3(c, allocator))
		}
		strings.write_string(&sb, "]}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_fk":
		num_links_raw := get_f64_arg(args, "num_links", 0)
		// Validate the count in f64 space BEFORE narrowing so NaN/Inf never reach the cast.
		if !f64_is_finite(num_links_raw) || num_links_raw < 1 || num_links_raw > f64(KIN_MAX_LINKS) || num_links_raw != math.floor(num_links_raw) {
			return wrap(fmt.tprintf("invalid num_links %g (must be an integer in 1..%d)", num_links_raw, KIN_MAX_LINKS), true, allocator)
		}
		num_links := int(num_links_raw)
		joints_raw, has_joints := args["joints"]
		if !has_joints {
			return wrap("missing required parameter 'joints'", true, allocator)
		}
		joints, joints_msg, joints_ok := mcp_parse_joints(joints_raw, allocator)
		if !joints_ok {
			return wrap(joints_msg, true, allocator)
		}
		defer delete(joints, allocator)
		world, fk_msg, fk_ok := brep.solve_kinematic_fk(num_links, joints, allocator)
		if !fk_ok {
			return wrap(fmt.tprintf("kinematic FK failed: %s", fk_msg), true, allocator)
		}
		defer delete(world, allocator)
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"num_links":`)
		fmt.sbprintf(&sb, "%d", num_links)
		strings.write_string(&sb, `,"links":[`)
		for m, i in world {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, `{"index":`)
			fmt.sbprintf(&sb, "%d", i)
			strings.write_string(&sb, `,"pos_mm":[`)
			for col in 0..<3 {
				if col > 0 { strings.write_byte(&sb, ',') }
				strings.write_string(&sb, json_f64_3(m.m[col][3], allocator))
			}
			strings.write_string(&sb, `],"matrix":[`)
			for row in 0..<4 {
				for col in 0..<4 {
					if row > 0 || col > 0 { strings.write_byte(&sb, ',') }
					strings.write_string(&sb, json_f64_3(m.m[row][col], allocator))
				}
			}
			strings.write_string(&sb, "]}")
		}
		strings.write_string(&sb, "]}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_urdf_export":
		robot_name := get_str_arg(args, "robot_name")
		if len(robot_name) == 0 {
			return wrap("missing required parameter 'robot_name'", true, allocator)
		}
		links_raw, has_links := args["link_names"]
		if !has_links {
			return wrap("missing required parameter 'link_names'", true, allocator)
		}
		link_names, links_msg, links_ok := mcp_parse_string_array(links_raw, KIN_MAX_LINKS, allocator)
		if !links_ok {
			return wrap(links_msg, true, allocator)
		}
		defer delete(link_names, allocator)
		joints_raw, has_joints := args["joints"]
		if !has_joints {
			return wrap("missing required parameter 'joints'", true, allocator)
		}
		joints, joints_msg, joints_ok := mcp_parse_joints(joints_raw, allocator)
		if !joints_ok {
			return wrap(joints_msg, true, allocator)
		}
		defer delete(joints, allocator)
		// The extension is checked before any export work so a mistyped path fails fast.
		out_urdf := get_str_arg(args, "out_urdf")
		if len(out_urdf) > 0 && !strings.has_suffix(strings.to_lower(out_urdf, allocator), ".urdf") {
			return wrap(fmt.tprintf("invalid out_urdf '%s' (expected a .urdf path)", out_urdf), true, allocator)
		}
		xml, urdf_ok := brep.export_assembly_urdf(robot_name, link_names, joints, allocator)
		if !urdf_ok {
			return wrap(fmt.tprintf("URDF export failed for robot '%s': use unique link and joint names, one incoming joint per link, and finite transforms", robot_name), true, allocator)
		}
		defer delete(xml, allocator)
		if len(out_urdf) > 0 {
			if werr := os.write_entire_file_from_string(out_urdf, xml); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_urdf, werr), true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"robot_name":`)
		strings.write_string(&sb, json_quote(robot_name, allocator))
		fmt.sbprintf(&sb, `,"links":%d,"joints":%d,"urdf_bytes":%d,"out_urdf":`, len(link_names), len(joints), len(xml))
		strings.write_string(&sb, json_quote(out_urdf, allocator))
		// Echo the document inline only when it was not written or is small enough to be useful.
		if len(out_urdf) == 0 || len(xml) <= URDF_INLINE_MAX_BYTES {
			strings.write_string(&sb, `,"urdf":`)
			strings.write_string(&sb, json_quote(xml, allocator))
		}
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	case "cad_ik":
		num_links_raw := get_f64_arg(args, "num_links", 0)
		// Validate the count in f64 space BEFORE narrowing so NaN/Inf never reach the cast.
		if !f64_is_finite(num_links_raw) || num_links_raw < 1 || num_links_raw > f64(KIN_MAX_LINKS) || num_links_raw != math.floor(num_links_raw) {
			return wrap(fmt.tprintf("invalid num_links %g (must be an integer in 1..%d)", num_links_raw, KIN_MAX_LINKS), true, allocator)
		}
		num_links := int(num_links_raw)
		joints_raw, has_joints := args["joints"]
		if !has_joints {
			return wrap("missing required parameter 'joints'", true, allocator)
		}
		joints, joints_msg, joints_ok := mcp_parse_joints(joints_raw, allocator)
		if !joints_ok {
			return wrap(joints_msg, true, allocator)
		}
		defer delete(joints, allocator)
		// The target index is bounded by the link count, so a mistaken index fails here instead of
		// being reported as a kernel error after a full chain validation.
		target_raw := get_f64_arg(args, "target_link_idx", -1)
		if !f64_is_finite(target_raw) || target_raw < 0 || target_raw > f64(num_links - 1) || target_raw != math.floor(target_raw) {
			return wrap(fmt.tprintf("invalid target_link_idx %g (must be an integer in 0..%d)", target_raw, num_links - 1), true, allocator)
		}
		target_link_idx := int(target_raw)
		_, has_target_pos := args["target_pos_mm"]
		if !has_target_pos {
			return wrap("missing required parameter 'target_pos_mm'", true, allocator)
		}
		target_pos: [3]f64
		if pos_msg := mcp_triple_arg(args, "target_pos_mm", &target_pos); len(pos_msg) > 0 {
			return wrap(pos_msg, true, allocator)
		}
		// Optional solver knobs keep the kernel defaults when absent; a present but unusable value is
		// rejected rather than silently replaced, so the caller learns its request was not honoured.
		opts := brep.DEFAULT_IK_OPTIONS
		if iters_v, has_iters := args["max_iters"]; has_iters {
			n, num_ok := mcp_num_value(iters_v)
			if !num_ok || !f64_is_finite(n) || n != math.floor(n) || n < 1 || n > f64(IK_MAX_ITERS) {
				return wrap(fmt.tprintf("invalid max_iters (must be an integer in 1..%d)", IK_MAX_ITERS), true, allocator)
			}
			opts.max_iters = int(n)
		}
		if tol_v, has_tol := args["pos_tol_mm"]; has_tol {
			n, num_ok := mcp_num_value(tol_v)
			if !num_ok || !f64_is_finite(n) || n <= 0 {
				return wrap("invalid pos_tol_mm (must be a finite number > 0)", true, allocator)
			}
			opts.pos_tol_mm = n
		}
		if damp_v, has_damp := args["damping"]; has_damp {
			n, num_ok := mcp_num_value(damp_v)
			if !num_ok || !f64_is_finite(n) || n <= 0 {
				return wrap("invalid damping (must be a finite number > 0)", true, allocator)
			}
			opts.damping = n
		}
		res, ik_msg, ik_ok := brep.solve_kinematic_ik(num_links, joints, target_link_idx, target_pos, opts, allocator)
		if !ik_ok {
			return wrap(fmt.tprintf("kinematic IK failed: %s", ik_msg), true, allocator)
		}
		defer brep.ik_result_destroy(&res, allocator)
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"converged":`)
		fmt.sbprintf(&sb, "%v", res.converged)
		strings.write_string(&sb, `,"iters":`)
		fmt.sbprintf(&sb, "%d", res.iters)
		strings.write_string(&sb, `,"err_mm":`)
		strings.write_string(&sb, json_f64_6(res.err_mm, allocator))
		strings.write_string(&sb, `,"joint_values":[`)
		for value, i in res.joint_values {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, json_f64_6(value, allocator))
		}
		strings.write_string(&sb, "]}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_chain_collision":
		paths_raw, has_paths := args["link_paths"]
		if !has_paths {
			return wrap("missing required parameter 'link_paths'", true, allocator)
		}
		// Empty strings are legal here (a link may carry no geometry), so mcp_parse_string_array is
		// not reused; only the 1..KIN_MAX_LINKS count window is shared.
		paths_arr, paths_is_arr := paths_raw.(json.Array)
		if !paths_is_arr {
			return wrap("'link_paths' must be an array of strings", true, allocator)
		}
		if len(paths_arr) < 1 || len(paths_arr) > KIN_MAX_LINKS {
			return wrap(fmt.tprintf("'link_paths' must hold 1..%d entries (got %d)", KIN_MAX_LINKS, len(paths_arr)), true, allocator)
		}
		joints_raw, has_joints := args["joints"]
		if !has_joints {
			return wrap("missing required parameter 'joints'", true, allocator)
		}
		joints, joints_msg, joints_ok := mcp_parse_joints(joints_raw, allocator)
		if !joints_ok {
			return wrap(joints_msg, true, allocator)
		}
		defer delete(joints, allocator)
		ignore_adjacent := get_bool_arg(args, "ignore_adjacent", true)
		link_count := len(paths_arr)
		// The kernel wants one pointer per link, so the meshes live in one fixed-length slice and
		// every loaded mesh is released by the deferred sweep, including on an early load failure.
		link_ptrs := make([]^mesh.Tri_Mesh, link_count, allocator)
		defer delete(link_ptrs, allocator)
		link_meshes := make([]mesh.Tri_Mesh, link_count, allocator)
		defer {
			for &lm in link_meshes { mesh.mesh_destroy(&lm) }
			delete(link_meshes, allocator)
		}
		for item, i in paths_arr {
			link_path, is_str := item.(json.String)
			if !is_str {
				return wrap(fmt.tprintf("'link_paths'[%d] must be a string", i), true, allocator)
			}
			if len(link_path) == 0 { continue } // an empty path marks a link with no mesh
			m, load_msg, load_ok := load_mesh_any(link_path, allocator)
			if !load_ok {
				return wrap(fmt.tprintf("'link_paths'[%d]: %s", i, load_msg), true, allocator)
			}
			link_meshes[i] = m
			link_ptrs[i] = &link_meshes[i]
		}
		report, col_msg, col_ok := brep.check_kinematic_chain_collisions(link_ptrs, joints, ignore_adjacent, allocator)
		if !col_ok {
			return wrap(fmt.tprintf("kinematic chain collision check failed: %s", col_msg), true, allocator)
		}
		defer brep.chain_collision_report_destroy(&report, allocator)
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"checked_pairs":`)
		fmt.sbprintf(&sb, "%d", report.checked_pairs)
		strings.write_string(&sb, `,"collision_count":`)
		fmt.sbprintf(&sb, "%d", len(report.colliding))
		strings.write_string(&sb, `,"colliding":[`)
		for pair, i in report.colliding {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, `{"link_a":`)
			fmt.sbprintf(&sb, "%d", pair.link_a)
			strings.write_string(&sb, `,"link_b":`)
			fmt.sbprintf(&sb, "%d", pair.link_b)
			strings.write_string(&sb, `,"intersect_tris":`)
			fmt.sbprintf(&sb, "%d", pair.intersect_tris)
			strings.write_byte(&sb, '}')
		}
		strings.write_string(&sb, "]}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_bolt_plate":
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) == 0 { return wrap("missing required parameter 'out_stl'", true, allocator) }
		if !strings.has_suffix(strings.to_lower(out_stl, context.temp_allocator), ".stl") {
			return wrap(fmt.tprintf("out_stl must end in .stl, got '%s'", out_stl), true, allocator)
		}
		outer_w := get_f64_arg(args, "outer_w_mm", 0.0)
		outer_h := get_f64_arg(args, "outer_h_mm", 0.0)
		thickness := get_f64_arg(args, "thickness_mm", 0.0)
		if !f64_is_finite(outer_w) || !(outer_w > 0) {
			return wrap(fmt.tprintf("invalid outer_w_mm %g (must be finite and > 0 mm)", outer_w), true, allocator)
		}
		if !f64_is_finite(outer_h) || !(outer_h > 0) {
			return wrap(fmt.tprintf("invalid outer_h_mm %g (must be finite and > 0 mm)", outer_h), true, allocator)
		}
		if !f64_is_finite(thickness) || !(thickness > 0) {
			return wrap(fmt.tprintf("invalid thickness_mm %g (must be finite and > 0 mm)", thickness), true, allocator)
		}
		// The hole count is validated in f64 space BEFORE narrowing, so NaN/Inf/huge requests can never
		// saturate the int cast.
		hole_count_req := get_f64_arg(args, "hole_count", 0.0)
		if !f64_is_finite(hole_count_req) || hole_count_req != math.floor(hole_count_req) || hole_count_req < 0 || hole_count_req > f64(brep.PLATE_MAX_BOLTS) {
			return wrap(fmt.tprintf(
				"invalid hole_count %g (must be an integer in 0..%d)", hole_count_req, brep.PLATE_MAX_BOLTS), true, allocator)
		}
		hole_count := int(hole_count_req)
		hole_r := get_f64_arg(args, "hole_r_mm", 0.0)
		if !f64_is_finite(hole_r) || hole_r < 0 || (hole_count > 0 && !(hole_r > 0)) {
			return wrap(fmt.tprintf(
				"invalid hole_r_mm %g (must be finite and > 0 mm when hole_count > 0)", hole_r), true, allocator)
		}
		bolt_circle_r := get_f64_arg(args, "bolt_circle_r_mm", 0.0)
		if !f64_is_finite(bolt_circle_r) || bolt_circle_r < 0 || (hole_count > 0 && !(bolt_circle_r > 0)) {
			return wrap(fmt.tprintf(
				"invalid bolt_circle_r_mm %g (must be finite and > 0 mm when hole_count > 0)", bolt_circle_r), true, allocator)
		}
		corner_r := get_f64_arg(args, "corner_r_mm", 0.0)
		if !f64_is_finite(corner_r) || corner_r < 0 {
			return wrap(fmt.tprintf("invalid corner_r_mm %g (must be finite and >= 0 mm)", corner_r), true, allocator)
		}
		center_bore := get_f64_arg(args, "center_bore_r_mm", 0.0)
		if !f64_is_finite(center_bore) || center_bore < 0 {
			return wrap(fmt.tprintf("invalid center_bore_r_mm %g (must be finite and >= 0 mm)", center_bore), true, allocator)
		}
		start_angle_deg := get_f64_arg(args, "start_angle_deg", 0.0)
		if !f64_is_finite(start_angle_deg) {
			return wrap(fmt.tprintf("invalid start_angle_deg %g (must be finite)", start_angle_deg), true, allocator)
		}
		segs_req := get_f64_arg(args, "segs", f64(brep.PLATE_DEFAULT_SEGS))
		if !f64_is_finite(segs_req) {
			return wrap(fmt.tprintf("invalid segs %g (must be finite)", segs_req), true, allocator)
		}
		segs := int(clamp(segs_req, f64(brep.PLATE_MIN_SEGS), f64(brep.PLATE_MAX_SEGS)))
		spec := brep.Bolt_Circle_Plate_Spec{
			outer_w_mm       = outer_w,
			outer_h_mm       = outer_h,
			thickness_mm     = thickness,
			corner_r_mm      = corner_r,
			bolt_circle_r_mm = bolt_circle_r,
			hole_count       = hole_count,
			hole_r_mm        = hole_r,
			center_bore_r_mm = center_bore,
			start_angle_rad  = start_angle_deg * math.PI / 180.0,
			segs             = segs,
		}
		m, plate_msg, plate_ok := brep.make_bolt_circle_plate_mesh(spec, context.temp_allocator)
		if !plate_ok { return wrap(plate_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		bin := mesh.stl_encode_binary(&m, "hw_cad bolt plate", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		fmt.sbprintf(&sb, `,"triangles":%d,"watertight":%v,"volume_mm3":`, m.tri_count, m.watertight)
		strings.write_string(&sb, json_f64_3(m.volume_mm3, allocator))
		strings.write_string(&sb, `,"surface_area_mm2":`)
		strings.write_string(&sb, json_f64_3(m.surface_area_mm2, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_grid_plate":
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) == 0 { return wrap("missing required parameter 'out_stl'", true, allocator) }
		if !strings.has_suffix(strings.to_lower(out_stl, context.temp_allocator), ".stl") {
			return wrap(fmt.tprintf("out_stl must end in .stl, got '%s'", out_stl), true, allocator)
		}
		outer_w := get_f64_arg(args, "outer_w_mm", 0.0)
		outer_h := get_f64_arg(args, "outer_h_mm", 0.0)
		thickness := get_f64_arg(args, "thickness_mm", 0.0)
		if !f64_is_finite(outer_w) || !(outer_w > 0) {
			return wrap(fmt.tprintf("invalid outer_w_mm %g (must be finite and > 0 mm)", outer_w), true, allocator)
		}
		if !f64_is_finite(outer_h) || !(outer_h > 0) {
			return wrap(fmt.tprintf("invalid outer_h_mm %g (must be finite and > 0 mm)", outer_h), true, allocator)
		}
		if !f64_is_finite(thickness) || !(thickness > 0) {
			return wrap(fmt.tprintf("invalid thickness_mm %g (must be finite and > 0 mm)", thickness), true, allocator)
		}
		// Column and row counts are range-checked in f64 space BEFORE narrowing to int.
		cols_req := get_f64_arg(args, "cols", 0.0)
		if !f64_is_finite(cols_req) || cols_req != math.floor(cols_req) || cols_req < 1 || cols_req > f64(brep.PLATE_MAX_GRID) {
			return wrap(fmt.tprintf("invalid cols %g (must be an integer in 1..%d)", cols_req, brep.PLATE_MAX_GRID), true, allocator)
		}
		rows_req := get_f64_arg(args, "rows", 0.0)
		if !f64_is_finite(rows_req) || rows_req != math.floor(rows_req) || rows_req < 1 || rows_req > f64(brep.PLATE_MAX_GRID) {
			return wrap(fmt.tprintf("invalid rows %g (must be an integer in 1..%d)", rows_req, brep.PLATE_MAX_GRID), true, allocator)
		}
		cols := int(cols_req)
		rows := int(rows_req)
		pitch_x := get_f64_arg(args, "pitch_x_mm", 0.0)
		if !f64_is_finite(pitch_x) || !(pitch_x > 0) {
			return wrap(fmt.tprintf("invalid pitch_x_mm %g (must be finite and > 0 mm)", pitch_x), true, allocator)
		}
		pitch_y := get_f64_arg(args, "pitch_y_mm", 0.0)
		if !f64_is_finite(pitch_y) || !(pitch_y > 0) {
			return wrap(fmt.tprintf("invalid pitch_y_mm %g (must be finite and > 0 mm)", pitch_y), true, allocator)
		}
		hole_r := get_f64_arg(args, "hole_r_mm", 0.0)
		if !f64_is_finite(hole_r) || !(hole_r > 0) {
			return wrap(fmt.tprintf("invalid hole_r_mm %g (must be finite and > 0 mm)", hole_r), true, allocator)
		}
		corner_r := get_f64_arg(args, "corner_r_mm", 0.0)
		if !f64_is_finite(corner_r) || corner_r < 0 {
			return wrap(fmt.tprintf("invalid corner_r_mm %g (must be finite and >= 0 mm)", corner_r), true, allocator)
		}
		segs_req := get_f64_arg(args, "segs", f64(brep.PLATE_DEFAULT_SEGS))
		if !f64_is_finite(segs_req) {
			return wrap(fmt.tprintf("invalid segs %g (must be finite)", segs_req), true, allocator)
		}
		segs := int(clamp(segs_req, f64(brep.PLATE_MIN_SEGS), f64(brep.PLATE_MAX_SEGS)))
		spec := brep.Grid_Plate_Spec{
			outer_w_mm   = outer_w,
			outer_h_mm   = outer_h,
			thickness_mm = thickness,
			corner_r_mm  = corner_r,
			cols         = cols,
			rows         = rows,
			pitch_x_mm   = pitch_x,
			pitch_y_mm   = pitch_y,
			hole_r_mm    = hole_r,
			segs         = segs,
		}
		m, plate_msg, plate_ok := brep.make_grid_plate_mesh(spec, context.temp_allocator)
		if !plate_ok { return wrap(plate_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		bin := mesh.stl_encode_binary(&m, "hw_cad grid plate", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		fmt.sbprintf(&sb, `,"triangles":%d,"watertight":%v,"volume_mm3":`, m.tri_count, m.watertight)
		strings.write_string(&sb, json_f64_3(m.volume_mm3, allocator))
		strings.write_string(&sb, `,"surface_area_mm2":`)
		strings.write_string(&sb, json_f64_3(m.surface_area_mm2, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_enclosure":
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) == 0 { return wrap("missing required parameter 'out_stl'", true, allocator) }
		if !strings.has_suffix(strings.to_lower(out_stl, context.temp_allocator), ".stl") {
			return wrap(fmt.tprintf("out_stl must end in .stl, got '%s'", out_stl), true, allocator)
		}
		// Every dimension is finite-checked in f64 space before it reaches the kernel, which then
		// re-validates the topology constraints (floor < height, 2 * wall < outer, standoff fit).
		outer_w := get_f64_arg(args, "outer_w_mm", 0.0)
		if !f64_is_finite(outer_w) || !(outer_w > 0) {
			return wrap(fmt.tprintf("invalid outer_w_mm %g (must be finite and > 0 mm)", outer_w), true, allocator)
		}
		outer_d := get_f64_arg(args, "outer_d_mm", 0.0)
		if !f64_is_finite(outer_d) || !(outer_d > 0) {
			return wrap(fmt.tprintf("invalid outer_d_mm %g (must be finite and > 0 mm)", outer_d), true, allocator)
		}
		outer_h := get_f64_arg(args, "outer_h_mm", 0.0)
		if !f64_is_finite(outer_h) || !(outer_h > 0) {
			return wrap(fmt.tprintf("invalid outer_h_mm %g (must be finite and > 0 mm)", outer_h), true, allocator)
		}
		wall := get_f64_arg(args, "wall_mm", 0.0)
		if !f64_is_finite(wall) || !(wall > 0) {
			return wrap(fmt.tprintf("invalid wall_mm %g (must be finite and > 0 mm)", wall), true, allocator)
		}
		floor := get_f64_arg(args, "floor_mm", 0.0)
		if !f64_is_finite(floor) || !(floor > 0) {
			return wrap(fmt.tprintf("invalid floor_mm %g (must be finite and > 0 mm)", floor), true, allocator)
		}
		corner_r := get_f64_arg(args, "corner_r_mm", 0.0)
		if !f64_is_finite(corner_r) || corner_r < 0 {
			return wrap(fmt.tprintf("invalid corner_r_mm %g (must be finite and >= 0 mm)", corner_r), true, allocator)
		}
		standoff_r := get_f64_arg(args, "standoff_r_mm", 0.0)
		if !f64_is_finite(standoff_r) || standoff_r < 0 {
			return wrap(fmt.tprintf("invalid standoff_r_mm %g (must be finite and >= 0 mm)", standoff_r), true, allocator)
		}
		standoff_h := get_f64_arg(args, "standoff_h_mm", 0.0)
		if !f64_is_finite(standoff_h) || standoff_h < 0 {
			return wrap(fmt.tprintf("invalid standoff_h_mm %g (must be finite and >= 0 mm)", standoff_h), true, allocator)
		}
		standoff_bore_r := get_f64_arg(args, "standoff_bore_r_mm", 0.0)
		if !f64_is_finite(standoff_bore_r) || standoff_bore_r < 0 {
			return wrap(fmt.tprintf("invalid standoff_bore_r_mm %g (must be finite and >= 0 mm)", standoff_bore_r), true, allocator)
		}
		standoff_inset := get_f64_arg(args, "standoff_inset_mm", 0.0)
		if !f64_is_finite(standoff_inset) || standoff_inset < 0 {
			return wrap(fmt.tprintf("invalid standoff_inset_mm %g (must be finite and >= 0 mm)", standoff_inset), true, allocator)
		}
		segs_req := get_f64_arg(args, "segs", f64(brep.PLATE_DEFAULT_SEGS))
		if !f64_is_finite(segs_req) {
			return wrap(fmt.tprintf("invalid segs %g (must be finite)", segs_req), true, allocator)
		}
		segs := int(clamp(segs_req, f64(brep.PLATE_MIN_SEGS), f64(brep.PLATE_MAX_SEGS)))
		spec := brep.Enclosure_Spec{
			outer_w_mm         = outer_w,
			outer_d_mm         = outer_d,
			outer_h_mm         = outer_h,
			wall_mm            = wall,
			floor_mm           = floor,
			corner_r_mm        = corner_r,
			standoff_r_mm      = standoff_r,
			standoff_h_mm      = standoff_h,
			standoff_bore_r_mm = standoff_bore_r,
			standoff_inset_mm  = standoff_inset,
			segs               = segs,
		}
		m, enc_msg, enc_ok := brep.make_enclosure_base_mesh(spec, context.temp_allocator)
		if !enc_ok { return wrap(enc_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		bin := mesh.stl_encode_binary(&m, "hw_cad enclosure", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		fmt.sbprintf(&sb, `,"triangles":%d,"watertight":%v,"volume_mm3":`, m.tri_count, m.watertight)
		strings.write_string(&sb, json_f64_3(m.volume_mm3, allocator))
		strings.write_string(&sb, `,"surface_area_mm2":`)
		strings.write_string(&sb, json_f64_3(m.surface_area_mm2, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_dfm_scorecard_svg":
		path := get_str_arg(args, "path")
		out_svg := get_str_arg(args, "out_svg")
		if len(path) == 0 || len(out_svg) == 0 {
			return wrap("missing required parameter (path, out_svg)", true, allocator)
		}
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		if !strings.has_suffix(strings.to_lower(out_svg, context.temp_allocator), ".svg") {
			return wrap(fmt.tprintf("out_svg must end in .svg, got '%s'", out_svg), true, allocator)
		}
		// The mesh and the BVH live in the general heap because the DFM sweep below reads them from
		// four worker threads; a per-thread temp arena would race on the first allocation.
		m, load_msg, ok := load_mesh_any(path, context.allocator, true)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		b := mesh.bvh_build(&m, context.allocator)
		defer mesh.bvh_destroy(&b)
		// check_all fans the four process checks out across worker threads, so the report bundle must
		// own a thread-safe allocator: never context.temp_allocator here.
		ar := dfm.check_all(&m, &b, dfm.DEFAULT_CONFIG, 0, context.allocator)
		defer dfm.all_reports_destroy(&ar)
		v1_report, v1 := dfm.check_v1_metrics(&m, &b, .CNC, dfm.DEFAULT_CONFIG, dfm.DEFAULT_V1_CONFIG, context.allocator)
		defer dfm.destroy_v1_report(&v1_report)
		// Reuse wall-thickness stats already computed inside check_all instead of running a third full ray pass.
		t_min := f64(ar.printing.thickness_min_mm) if ar.printing.thickness_samples > 0 else 0.0
		t_med := f64(ar.printing.thickness_med_mm) if ar.printing.thickness_samples > 0 else 0.0
		t_p95 := f64(ar.printing.thickness_p95_mm) if ar.printing.thickness_samples > 0 else 0.0

		// A card fails on any error finding, warns on any warning or unavailable check, and otherwise passes.
		card_status :: proc(r: ^dfm.Report) -> render.DFM_Scorecard_Status {
			if !r.ok { return .Warn }
			for f in r.findings {
				if f.severity == .Error { return .Fail }
			}
			for f in r.findings {
				if f.severity == .Warning { return .Warn }
			}
			return .Pass
		}
		card_detail :: proc(r: ^dfm.Report) -> string {
			if !r.ok { return "Check unavailable" }
			if len(r.findings) == 0 { return "No issues detected" }
			return r.findings[0].message
		}
		_, base := os.split_path(path)
		finding_total: int
		reps := [4]^dfm.Report{&ar.printing, &ar.molding, &ar.cnc, &ar.sheet}
		for rep in reps {
			finding_total += len(rep.findings)
		}
		sc := render.DFM_Scorecard_Data{
			part_name        = base,
			tri_count        = m.tri_count,
			watertight       = m.watertight,
			volume_mm3       = m.volume_mm3,
			thickness_min_mm = t_min,
			thickness_med_mm = t_med,
			thickness_p95_mm = t_p95,
			overhang_ratio   = v1.overhang_area_ratio,
			bed_area_mm2     = v1.bed_contact_area_mm2,
			processes = {
				{name = "PRINTING", status = card_status(&ar.printing), finding_count = len(ar.printing.findings), detail = card_detail(&ar.printing)},
				{name = "MOLDING",  status = card_status(&ar.molding),  finding_count = len(ar.molding.findings),  detail = card_detail(&ar.molding)},
				{name = "CNC",      status = card_status(&ar.cnc),      finding_count = len(ar.cnc.findings),      detail = card_detail(&ar.cnc)},
				{name = "SHEET",    status = card_status(&ar.sheet),    finding_count = len(ar.sheet.findings),    detail = card_detail(&ar.sheet)},
			},
		}
		if !render.write_dfm_scorecard_svg(out_svg, sc) {
			return wrap(fmt.tprintf("DFM scorecard SVG export failed: '%s' -> '%s'", path, out_svg), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"out_svg":`)
		strings.write_string(&sb, json_quote(out_svg, allocator))
		fmt.sbprintf(&sb, `,"triangles":%d,"watertight":%v,"finding_count":%d,"thickness_min_mm":`, m.tri_count, m.watertight, finding_total)
		strings.write_string(&sb, json_f64_3(t_min, allocator))
		strings.write_string(&sb, `,"thickness_med_mm":`)
		strings.write_string(&sb, json_f64_3(t_med, allocator))
		strings.write_string(&sb, `,"thickness_p95_mm":`)
		strings.write_string(&sb, json_f64_3(t_p95, allocator))
		strings.write_string(&sb, `,"bed_area_mm2":`)
		strings.write_string(&sb, json_f64_3(v1.bed_contact_area_mm2, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	case "cad_gt2_pulley":
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) == 0 { return wrap("missing required parameter 'out_stl'", true, allocator) }
		if !strings.has_suffix(strings.to_lower(out_stl, context.temp_allocator), ".stl") {
			return wrap(fmt.tprintf("out_stl must end in .stl, got '%s'", out_stl), true, allocator)
		}
		// The tooth count is range-checked in f64 space BEFORE narrowing, so NaN/Inf/huge requests
		// can never saturate the int cast.
		if _, has_teeth := args["teeth"]; !has_teeth {
			return wrap("missing required parameter 'teeth'", true, allocator)
		}
		teeth_req := get_f64_arg(args, "teeth", 0.0)
		if !f64_is_finite(teeth_req) {
			return wrap(fmt.tprintf("invalid teeth %g (must be finite)", teeth_req), true, allocator)
		}
		if teeth_req != math.floor(teeth_req) {
			return wrap(fmt.tprintf("invalid teeth %g (must be an integer)", teeth_req), true, allocator)
		}
		if teeth_req < f64(brep.GT2_PULLEY_MIN_TEETH) || teeth_req > f64(brep.GT2_PULLEY_MAX_TEETH) {
			return wrap(fmt.tprintf(
				"invalid teeth %g (must be in %d..%d, use 16 or 20 teeth for a CoreXY axis)",
				teeth_req, brep.GT2_PULLEY_MIN_TEETH, brep.GT2_PULLEY_MAX_TEETH), true, allocator)
		}
		belt_width := get_f64_arg(args, "belt_width_mm", 0.0)
		if !f64_is_finite(belt_width) || !(belt_width > 0) {
			return wrap(fmt.tprintf("invalid belt_width_mm %g (must be finite and > 0 mm)", belt_width), true, allocator)
		}
		if _, has_bore := args["bore_r_mm"]; !has_bore {
			return wrap("missing required parameter 'bore_r_mm' (use 0 for a solid pulley)", true, allocator)
		}
		bore_r := get_f64_arg(args, "bore_r_mm", -1.0)
		if !f64_is_finite(bore_r) || bore_r < 0 {
			return wrap(fmt.tprintf(
				"invalid bore_r_mm %g (must be finite and >= 0 mm, use 0 for a solid pulley)", bore_r), true, allocator)
		}
		pitch := get_f64_arg(args, "pitch_mm", brep.GT2_PULLEY_DEFAULT_PITCH_MM)
		if !f64_is_finite(pitch) || !(pitch > 0) {
			return wrap(fmt.tprintf("invalid pitch_mm %g (must be finite and > 0 mm)", pitch), true, allocator)
		}
		flange_t := get_f64_arg(args, "flange_t_mm", 0.0)
		if !f64_is_finite(flange_t) || flange_t < 0 {
			return wrap(fmt.tprintf("invalid flange_t_mm %g (must be finite and >= 0 mm)", flange_t), true, allocator)
		}
		flange_add := get_f64_arg(args, "flange_add_mm", 0.0)
		if !f64_is_finite(flange_add) || flange_add < 0 {
			return wrap(fmt.tprintf("invalid flange_add_mm %g (must be finite and >= 0 mm)", flange_add), true, allocator)
		}
		tooth_depth := get_f64_arg(args, "tooth_depth_mm", brep.GT2_PULLEY_DEFAULT_TOOTH_DEPTH_MM)
		if !f64_is_finite(tooth_depth) || !(tooth_depth > 0) {
			return wrap(fmt.tprintf("invalid tooth_depth_mm %g (must be finite and > 0 mm)", tooth_depth), true, allocator)
		}
		pts_req := get_f64_arg(args, "pts_per_tooth", f64(brep.GT2_PULLEY_DEFAULT_PTS_PER_TOOTH))
		if !f64_is_finite(pts_req) {
			return wrap(fmt.tprintf("invalid pts_per_tooth %g (must be finite)", pts_req), true, allocator)
		}
		pts_per_tooth := int(clamp(
			pts_req,
			f64(brep.GT2_PULLEY_MIN_PTS_PER_TOOTH),
			f64(brep.GT2_PULLEY_MAX_PTS_PER_TOOTH),
		))
		spec := brep.GT2_Pulley_Spec{
			teeth          = int(teeth_req),
			pitch_mm       = pitch,
			belt_width_mm  = belt_width,
			bore_r_mm      = bore_r,
			flange_t_mm    = flange_t,
			flange_add_mm  = flange_add,
			tooth_depth_mm = tooth_depth,
			pts_per_tooth  = pts_per_tooth,
		}
		m, pulley_msg, pulley_ok := brep.make_gt2_pulley_mesh(spec, context.temp_allocator)
		if !pulley_ok { return wrap(pulley_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		bin := mesh.stl_encode_binary(&m, "hw_cad gt2 pulley", context.temp_allocator)
		defer delete(bin, context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
			return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		fmt.sbprintf(&sb, `,"triangles":%d,"watertight":%v,"volume_mm3":`, m.tri_count, m.watertight)
		strings.write_string(&sb, json_f64_3(m.volume_mm3, allocator))
		strings.write_string(&sb, `,"surface_area_mm2":`)
		strings.write_string(&sb, json_f64_3(m.surface_area_mm2, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_nurbs_skin":
		secs_v, has_secs := args["sections"]
		if !has_secs { return wrap("missing required parameter 'sections'", true, allocator) }
		secs, secs_ok := secs_v.(json.Array)
		if !secs_ok {
			return wrap("'sections' must be an array of [x, y, z] point arrays", true, allocator)
		}
		if len(secs) < MCP_SKIN_MIN_SECTIONS || len(secs) > MCP_SKIN_MAX_SECTIONS {
			return wrap(fmt.tprintf(
				"'sections' must carry %d..%d sections, got %d",
				MCP_SKIN_MIN_SECTIONS, MCP_SKIN_MAX_SECTIONS, len(secs)), true, allocator)
		}
		// Every section point is copied into one flat buffer first so the section degrees can be
		// resolved from the smallest point count before any curve is allocated.
		flat := make([][3]f64, len(secs) * MCP_SKIN_MAX_POINTS, context.temp_allocator)
		defer delete(flat, context.temp_allocator)
		counts := make([]int, len(secs), context.temp_allocator)
		defer delete(counts, context.temp_allocator)
		for sec, i in secs {
			pts_arr, pts_ok := sec.(json.Array)
			if !pts_ok {
				return wrap(fmt.tprintf("sections[%d] must be an array of [x, y, z] points", i), true, allocator)
			}
			if len(pts_arr) < MCP_SKIN_MIN_POINTS || len(pts_arr) > MCP_SKIN_MAX_POINTS {
				return wrap(fmt.tprintf(
					"sections[%d] must carry %d..%d points, got %d",
					i, MCP_SKIN_MIN_POINTS, MCP_SKIN_MAX_POINTS, len(pts_arr)), true, allocator)
			}
			base := i * MCP_SKIN_MAX_POINTS
			for item, j in pts_arr {
				xyz, xyz_ok := item.(json.Array)
				if !xyz_ok || len(xyz) != 3 {
					return wrap(fmt.tprintf(
						"sections[%d][%d] must be a [x, y, z] array of 3 numbers", i, j), true, allocator)
				}
				for axis_v, k in xyz {
					coord, coord_ok := mcp_num_value(axis_v)
					if !coord_ok {
						return wrap(fmt.tprintf("sections[%d][%d][%d] must be a number", i, j, k), true, allocator)
					}
					if !f64_is_finite(coord) {
						return wrap(fmt.tprintf("sections[%d][%d][%d] must be finite", i, j, k), true, allocator)
					}
					flat[base + j][k] = coord
				}
			}
			counts[i] = len(pts_arr)
		}
		min_pts := MCP_SKIN_MAX_POINTS
		for c in counts {
			min_pts = min(min_pts, c)
		}
		// Both degrees are clamped in f64 space BEFORE narrowing so NaN/Inf/huge requests can never
		// saturate a cast, and the maxima keep the collocation matrix inside the cubic range.
		max_deg_u := min(min_pts - 1, MCP_SKIN_MAX_DEGREE)
		deg_u_req := get_f64_arg(args, "deg_u", f64(max_deg_u))
		if !f64_is_finite(deg_u_req) || deg_u_req != math.floor(deg_u_req) {
			return wrap(fmt.tprintf("invalid deg_u %g (must be a finite integer)", deg_u_req), true, allocator)
		}
		deg_u := int(clamp(deg_u_req, 1, f64(max_deg_u)))
		max_deg_v := min(len(secs) - 1, MCP_SKIN_MAX_DEGREE)
		deg_v_req := get_f64_arg(args, "deg_v", f64(max_deg_v))
		if !f64_is_finite(deg_v_req) || deg_v_req != math.floor(deg_v_req) {
			return wrap(fmt.tprintf("invalid deg_v %g (must be a finite integer)", deg_v_req), true, allocator)
		}
		deg_v := int(clamp(deg_v_req, 1, f64(max_deg_v)))

		curves := make([]nurbs.Curve, len(secs), context.temp_allocator)
		defer {
			for &c in curves {
				nurbs.curve_destroy(&c)
			}
			delete(curves, context.temp_allocator)
		}
		for i in 0 ..< len(secs) {
			start := i * MCP_SKIN_MAX_POINTS
			curves[i] = mcp_skin_curve(flat[start:start + counts[i]], deg_u)
		}
		surf, skin_err := nurbs.surface_skin_curves(curves, deg_v, context.temp_allocator)
		if skin_err != .None {
			return wrap(fmt.tprintf(
				"NURBS skin failed with %v; keep sections ordered, distinct, consistently oriented, and at least 2 points each",
				skin_err), true, allocator)
		}
		defer nurbs.surface_destroy(&surf)
		mid, mid_err := nurbs.surface_eval_sample(&surf, 0.5, 0.5)
		if mid_err != .None {
			return wrap(fmt.tprintf("NURBS surface evaluation at (0.5, 0.5) failed with %v", mid_err), true, allocator)
		}
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		fmt.sbprintf(&sb, `"deg_u":%d,"deg_v":%d,"nu":%d,"nv":%d,`, surf.deg_u, surf.deg_v, surf.nu, surf.nv)
		strings.write_string(&sb, `"knots_u":`)
		mcp_write_f64_array(&sb, surf.knots_u)
		strings.write_string(&sb, `,"knots_v":`)
		mcp_write_f64_array(&sb, surf.knots_v)
		strings.write_string(&sb, `,"center_pt":`)
		mcp_write_f64_array(&sb, mid.pos[:])
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_solve_sketch":
		pts_v, has_pts := args["points"]
		if !has_pts { return wrap("missing required parameter 'points'", true, allocator) }
		cons_v, has_cons := args["constraints"]
		if !has_cons { return wrap("missing required parameter 'constraints'", true, allocator) }
		pts_arr, pts_arr_ok := pts_v.(json.Array)
		if !pts_arr_ok {
			return wrap("'points' must be an array of {x, y} objects", true, allocator)
		}
		cons_arr, cons_arr_ok := cons_v.(json.Array)
		if !cons_arr_ok {
			return wrap("'constraints' must be an array of {kind, ...} objects", true, allocator)
		}
		if len(pts_arr) == 0 || len(pts_arr) > SKETCH_MAX_POINTS {
			return wrap(fmt.tprintf(
				"'points' must carry 1..%d points, got %d", SKETCH_MAX_POINTS, len(pts_arr)), true, allocator)
		}
		if len(cons_arr) > SKETCH_MAX_CONSTRAINTS {
			return wrap(fmt.tprintf(
				"'constraints' must carry at most %d entries, got %d",
				SKETCH_MAX_CONSTRAINTS, len(cons_arr)), true, allocator)
		}
		out_svg := get_str_arg(args, "out_svg")
		if len(out_svg) > 0 && !strings.has_suffix(strings.to_lower(out_svg, context.temp_allocator), ".svg") {
			return wrap(fmt.tprintf("out_svg must end in .svg, got '%s'", out_svg), true, allocator)
		}

		sys: sketch2d.Solver_System
		sketch2d.solver_init(&sys, context.temp_allocator)
		defer sketch2d.solver_destroy(&sys)

		// Labels live beside the solver points: the solver is label-agnostic, the sheet is not.
		labels := make([]string, len(pts_arr), context.temp_allocator)
		defer delete(labels, context.temp_allocator)
		for pv, i in pts_arr {
			po, po_ok := pv.(json.Object)
			if !po_ok {
				return wrap(fmt.tprintf("points[%d] must be an object with numeric x and y", i), true, allocator)
			}
			px, px_ok := mcp_obj_num(po, "x")
			if !px_ok || !mcp_obj_has(po, "x") {
				return wrap(fmt.tprintf("points[%d].x must be a finite number", i), true, allocator)
			}
			py, py_ok := mcp_obj_num(po, "y")
			if !py_ok || !mcp_obj_has(po, "y") {
				return wrap(fmt.tprintf("points[%d].y must be a finite number", i), true, allocator)
			}
			labels[i] = mcp_obj_str(po, "label")
			_ = sketch2d.solver_add_point(&sys, px, py, get_bool_arg(po, "fixed", false))
		}

		// Lines and circles are optional: a point-only sketch solves as a free-floating locus.
		if lines_v, has_lines := args["lines"]; has_lines {
			lines_arr, lines_arr_ok := lines_v.(json.Array)
			if !lines_arr_ok {
				return wrap("'lines' must be an array of {p0, p1} point indices", true, allocator)
			}
			if len(lines_arr) > SKETCH_MAX_LINES {
				return wrap(fmt.tprintf(
					"'lines' must carry at most %d entries, got %d", SKETCH_MAX_LINES, len(lines_arr)),
					true, allocator)
			}
			for lv, i in lines_arr {
				lo, lo_ok := lv.(json.Object)
				if !lo_ok {
					return wrap(fmt.tprintf("lines[%d] must be an object with p0 and p1 point indices", i),
						true, allocator)
				}
				lp0, lp0_ok := mcp_obj_int(lo, "p0")
				if !lp0_ok {
					return wrap(fmt.tprintf("lines[%d].p0 must be an integer point index", i), true, allocator)
				}
				lp1, lp1_ok := mcp_obj_int(lo, "p1")
				if !lp1_ok {
					return wrap(fmt.tprintf("lines[%d].p1 must be an integer point index", i), true, allocator)
				}
				_ = sketch2d.solver_add_line(&sys, lp0, lp1)
			}
		}
		if circles_v, has_circles := args["circles"]; has_circles {
			circles_arr, circles_arr_ok := circles_v.(json.Array)
			if !circles_arr_ok {
				return wrap("'circles' must be an array of {center, radius} objects", true, allocator)
			}
			if len(circles_arr) > SKETCH_MAX_CIRCLES {
				return wrap(fmt.tprintf(
					"'circles' must carry at most %d entries, got %d", SKETCH_MAX_CIRCLES, len(circles_arr)),
					true, allocator)
			}
			for cv, i in circles_arr {
				co, co_ok := cv.(json.Object)
				if !co_ok {
					return wrap(fmt.tprintf(
						"circles[%d] must be an object with a center point index and a radius", i),
						true, allocator)
				}
				center, center_ok := mcp_obj_int(co, "center")
				if !center_ok || !mcp_obj_has(co, "center") {
					return wrap(fmt.tprintf("circles[%d].center must be an integer point index", i),
						true, allocator)
				}
				radius, radius_ok := mcp_obj_num(co, "radius")
				if !radius_ok || !mcp_obj_has(co, "radius") {
					return wrap(fmt.tprintf("circles[%d].radius must be a finite number", i), true, allocator)
				}
				_ = sketch2d.solver_add_circle(&sys, center, radius, get_bool_arg(co, "fixed_r", false))
			}
		}

		for cv, i in cons_arr {
			co, co_ok := cv.(json.Object)
			if !co_ok {
				return wrap(fmt.tprintf("constraints[%d] must be an object with a 'kind' string", i),
					true, allocator)
			}
			kind_name := mcp_obj_str(co, "kind")
			if len(kind_name) == 0 {
				return wrap(fmt.tprintf("constraints[%d] is missing the 'kind' string", i), true, allocator)
			}
			kind, kind_ok := mcp_sketch_constraint_kind(kind_name)
			if !kind_ok {
				return wrap(fmt.tprintf(
					"constraints[%d] has unknown kind '%s' (expected fixed_point|coincident|horizontal|vertical|distance_pp|parallel|perpendicular|equal_length|angle|radius|point_on_line|point_on_circle|tangent_lc|tangent_cc|midpoint)",
					i, kind_name), true, allocator)
			}
			// The kernel treats an absent index as 0 and an absent value as 0, so every field this
			// kind actually reads must be present instead of being silently defaulted.
			if missing := mcp_sketch_constraint_missing_field(co, kind); len(missing) > 0 {
				return wrap(fmt.tprintf(
					"constraints[%d] (kind '%s') is missing the required field '%s'",
					i, kind_name, missing), true, allocator)
			}
			p0, p0_ok := mcp_obj_int(co, "p0")
			if !p0_ok { return wrap(fmt.tprintf("constraints[%d].p0 must be an integer", i), true, allocator) }
			p1, p1_ok := mcp_obj_int(co, "p1")
			if !p1_ok { return wrap(fmt.tprintf("constraints[%d].p1 must be an integer", i), true, allocator) }
			line0, line0_ok := mcp_obj_int(co, "line0")
			if !line0_ok {
				return wrap(fmt.tprintf("constraints[%d].line0 must be an integer", i), true, allocator)
			}
			line1, line1_ok := mcp_obj_int(co, "line1")
			if !line1_ok {
				return wrap(fmt.tprintf("constraints[%d].line1 must be an integer", i), true, allocator)
			}
			circle0, circle0_ok := mcp_obj_int(co, "circle0")
			if !circle0_ok {
				return wrap(fmt.tprintf("constraints[%d].circle0 must be an integer", i), true, allocator)
			}
			circle1, circle1_ok := mcp_obj_int(co, "circle1")
			if !circle1_ok {
				return wrap(fmt.tprintf("constraints[%d].circle1 must be an integer", i), true, allocator)
			}
			value, value_ok := mcp_obj_num(co, "value")
			if !value_ok {
				return wrap(fmt.tprintf("constraints[%d].value must be a finite number", i), true, allocator)
			}
			value2, value2_ok := mcp_obj_num(co, "value2")
			if !value2_ok {
				return wrap(fmt.tprintf("constraints[%d].value2 must be a finite number", i), true, allocator)
			}
			_ = sketch2d.solver_add_constraint(&sys, sketch2d.Solver_Constraint{
				kind    = kind,
				p0      = p0,
				p1      = p1,
				line0   = line0,
				line1   = line1,
				circle0 = circle0,
				circle1 = circle1,
				value   = value,
				value2  = value2,
			})
		}

		res := sketch2d.solver_solve(&sys, sketch2d.DEFAULT_SOLVER_OPTIONS, context.temp_allocator)
		if res.status == .Invalid_Input {
			return wrap(fmt.tprintf("sketch is invalid: %s", res.err_msg), true, allocator)
		}

		// The sheet is rendered from the *solved* configuration, so the drawing is the answer.
		if len(out_svg) > 0 {
			svg_points := make([]render.Sketch_SVG_Point, len(sys.points), context.temp_allocator)
			defer delete(svg_points, context.temp_allocator)
			for p, i in sys.points {
				svg_points[i] = render.Sketch_SVG_Point{
					x     = p.x,
					y     = p.y,
					fixed = p.fixed,
					label = labels[i],
				}
			}
			svg_lines := make([]render.Sketch_SVG_Line, len(sys.lines), context.temp_allocator)
			defer delete(svg_lines, context.temp_allocator)
			for l, i in sys.lines {
				svg_lines[i] = render.Sketch_SVG_Line{
					p0 = l.p0,
					p1 = l.p1,
				}
			}
			svg_circles := make([]render.Sketch_SVG_Circle, len(sys.circles), context.temp_allocator)
			defer delete(svg_circles, context.temp_allocator)
			for c, i in sys.circles {
				svg_circles[i] = render.Sketch_SVG_Circle{
					center = c.center,
					radius = c.radius,
				}
			}
			sheet := render.Sketch_SVG_Data{
				title         = get_str_arg(args, "title", render.SKETCH_SVG_DEFAULT_TITLE),
				status        = mcp_sketch_svg_status(res.status),
				dof           = res.dof,
				residual_norm = res.residual_norm,
				iters         = res.iters,
				points        = svg_points,
				lines         = svg_lines,
				circles       = svg_circles,
			}
			if !render.write_sketch_svg(out_svg, sheet) {
				return wrap(fmt.tprintf("sketch SVG export failed: '%s'", out_svg), true, allocator)
			}
		}

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"status":`)
		strings.write_string(&sb, json_quote(mcp_sketch_status_name(res.status), allocator))
		fmt.sbprintf(&sb, `,"converged":%v,"dof":%d,"iters":%d,"residual_norm":`,
			res.converged, res.dof, res.iters)
		strings.write_string(&sb, json_f64_6(res.residual_norm, allocator))
		strings.write_string(&sb, `,"points":[`)
		for p, i in sys.points {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_byte(&sb, '[')
			strings.write_string(&sb, json_f64_6(p.x, allocator))
			strings.write_byte(&sb, ',')
			strings.write_string(&sb, json_f64_6(p.y, allocator))
			strings.write_byte(&sb, ']')
		}
		strings.write_string(&sb, `],"radii":[`)
		for c, i in sys.circles {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, json_f64_6(c.radius, allocator))
		}
		strings.write_string(&sb, `],"out_svg":`)
		strings.write_string(&sb, json_quote(out_svg, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_heal_mesh":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) > 0 {
			if !strings.has_suffix(strings.to_lower(out_stl, context.temp_allocator), ".stl") {
				return wrap(fmt.tprintf("out_stl must end in .stl, got '%s'", out_stl), true, allocator)
			}
			// Writing over the source would replace the cracked mesh with its healed form before the
			// caller can diff the two, so an in-place heal is refused.
			if tool_same_path(path, out_stl) {
				return wrap(tool_overwrite_msg("path", path, "out_stl", allocator), true, allocator)
			}
		}
		tol_mm := get_f64_arg(args, "tol_mm", HEAL_DEFAULT_TOL_MM)
		if !f64_is_finite(tol_mm) || tol_mm < 0 {
			return wrap(fmt.tprintf("invalid tol_mm %g (must be finite and >= 0)", tol_mm), true, allocator)
		}
		// A weld radius past the ceiling collapses the spatial hash into one bucket, turning the heal
		// into an O(N^2) pairing pass and welding unrelated shells together.
		if tol_mm > HEAL_MAX_TOL_MM {
			return wrap(fmt.tprintf(
				"invalid tol_mm %g (max %g mm; a larger weld radius collapses the spatial hash into a single O(N^2) cell)",
				tol_mm, HEAL_MAX_TOL_MM), true, allocator)
		}
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, false)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		// The heal rebuilds through mesh_from_triangles, so the result owns its own buffers.
		heal, heal_msg, heal_ok := brep.heal_mesh_gaps(&m, tol_mm, context.allocator)
		if !heal_ok { return wrap(heal_msg, true, allocator) }
		defer mesh.mesh_destroy(&heal.mesh_data)
		if len(out_stl) > 0 {
			bin := mesh.stl_encode_binary(&heal.mesh_data, "hw_cad heal", context.temp_allocator)
			defer delete(bin, context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		fmt.sbprintf(&sb, `"before_open":%d,"after_open":%d,`,
			heal.before.open_edges, heal.after.open_edges)
		fmt.sbprintf(&sb, `"before_watertight":%v,"after_watertight":%v,`,
			heal.before.watertight, heal.after.watertight)
		fmt.sbprintf(&sb, `"vertices_merged":%d,"dropped_slivers":%d,`,
			heal.vertices_merged, heal.dropped_slivers)
		strings.write_string(&sb, `"max_gap_mm":`)
		strings.write_string(&sb, json_f64_6(heal.after.max_gap_mm, allocator))
		fmt.sbprintf(&sb, `,"healed":%v,"out_stl":`, heal.healed)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_recognize_features":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		planar_deg := get_f64_arg(args, "planar_deg", FEATURE_DEFAULT_PLANAR_DEG)
		if !f64_is_finite(planar_deg) {
			return wrap(fmt.tprintf("invalid planar_deg %g (must be finite)", planar_deg), true, allocator)
		}
		planar_deg = clamp(planar_deg, FEATURE_MIN_PLANAR_DEG, FEATURE_MAX_PLANAR_DEG)
		smooth_deg := get_f64_arg(args, "smooth_deg", FEATURE_DEFAULT_SMOOTH_DEG)
		if !f64_is_finite(smooth_deg) {
			return wrap(fmt.tprintf("invalid smooth_deg %g (must be finite)", smooth_deg), true, allocator)
		}
		smooth_deg = clamp(smooth_deg, FEATURE_MIN_SMOOTH_DEG, FEATURE_MAX_SMOOTH_DEG)
		// The cap is narrowed only after the finite check so NaN/Inf can never reach the int cast.
		max_raw := get_f64_arg(args, "max_features", f64(FEATURE_DEFAULT_MAX))
		if !f64_is_finite(max_raw) || max_raw != math.floor(max_raw) {
			return wrap(fmt.tprintf("invalid max_features %g (must be a finite integer)", max_raw), true, allocator)
		}
		max_features := int(clamp(max_raw, f64(FEATURE_MIN_MAX), f64(FEATURE_MAX_MAX)))
		m, load_msg, ok := load_mesh_any(path, context.temp_allocator, false)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		fr := brep.recognize_mesh_features(&m, planar_deg, smooth_deg, context.allocator)
		defer brep.feature_recognition_destroy(&fr)
		planes, holes, bosses := 0, 0, 0
		for f in fr.features {
			switch f.kind {
			case .Plane:         planes += 1
			case .Cylinder_Hole: holes += 1
			case .Cylinder_Boss: bosses += 1
			case .Unknown:
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		fmt.sbprintf(&sb, `"total_features":%d,"planes":%d,"holes":%d,"bosses":%d,"features":[`,
			len(fr.features), planes, holes, bosses)
		emitted := 0
		for f in fr.features {
			if emitted >= max_features { break }
			if emitted > 0 { strings.write_byte(&sb, ',') }
			emitted += 1
			strings.write_string(&sb, `{"kind":`)
			strings.write_string(&sb, json_quote(mcp_rec_feature_kind_name(f.kind), allocator))
			strings.write_string(&sb, `,"area_mm2":`)
			strings.write_string(&sb, json_f64_3(f.area_mm2, allocator))
			strings.write_string(&sb, `,"radius_mm":`)
			strings.write_string(&sb, json_f64_3(f.radius, allocator))
			strings.write_string(&sb, `,"depth_mm":`)
			strings.write_string(&sb, json_f64_3(f.depth, allocator))
			strings.write_string(&sb, `,"normal":`)
			mcp_write_f64_triple(&sb, f.normal)
			strings.write_string(&sb, `,"centroid":`)
			mcp_write_f64_triple(&sb, f.centroid)
			strings.write_string(&sb, `,"label":`)
			strings.write_string(&sb, json_quote(brep.format_rec_feature(f, allocator), allocator))
			strings.write_byte(&sb, '}')
		}
		omitted := len(fr.features) - emitted
		fmt.sbprintf(&sb, `],"features_omitted":%d,"truncated":%v}`, omitted, omitted > 0)
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_ssi_exact":
		kind_name := get_str_arg(args, "kind")
		if len(kind_name) == 0 {
			return wrap("missing required parameter 'kind' (sphere_sphere|plane_cone)", true, allocator)
		}
		sb := strings.builder_make(allocator)
		switch kind_name {
		case "sphere_sphere":
			a: nurbs.SSI_Sphere
			b: nurbs.SSI_Sphere
			if msg := mcp_triple_arg(args, "center_a", &a.center, true); len(msg) > 0 { return wrap(msg, true, allocator) }
			if msg := mcp_triple_arg(args, "center_b", &b.center, true); len(msg) > 0 { return wrap(msg, true, allocator) }
			a.radius = get_f64_arg(args, "radius_a")
			b.radius = get_f64_arg(args, "radius_b")
			if !f64_is_finite(a.radius) || !(a.radius > 0) {
				return wrap(fmt.tprintf("invalid radius_a %g (must be finite and > 0)", a.radius), true, allocator)
			}
			if !f64_is_finite(b.radius) || !(b.radius > 0) {
				return wrap(fmt.tprintf("invalid radius_b %g (must be finite and > 0)", b.radius), true, allocator)
			}
			k, circle, point := nurbs.intersect_sphere_sphere(a, b)
			strings.write_byte(&sb, '{')
			strings.write_string(&sb, `"kind":`)
			strings.write_string(&sb, json_quote(mcp_ssi_sphere_kind_name(k), allocator))
			strings.write_string(&sb, `,"center":`)
			mcp_write_f64_triple(&sb, circle.center)
			strings.write_string(&sb, `,"normal":`)
			mcp_write_f64_triple(&sb, circle.normal)
			strings.write_string(&sb, `,"radius":`)
			strings.write_string(&sb, json_f64_6(circle.radius, allocator))
			strings.write_string(&sb, `,"point":`)
			mcp_write_f64_triple(&sb, point)
			strings.write_byte(&sb, '}')
		case "plane_cone":
			plane: nurbs.SSI_Plane
			cone: nurbs.SSI_Cone
			if msg := mcp_triple_arg(args, "plane_origin", &plane.origin, true); len(msg) > 0 { return wrap(msg, true, allocator) }
			if msg := mcp_triple_arg(args, "plane_normal", &plane.normal, true); len(msg) > 0 { return wrap(msg, true, allocator) }
			if msg := mcp_triple_arg(args, "cone_apex", &cone.apex, true); len(msg) > 0 { return wrap(msg, true, allocator) }
			if msg := mcp_triple_arg(args, "cone_axis", &cone.axis, true); len(msg) > 0 { return wrap(msg, true, allocator) }
			half_deg := get_f64_arg(args, "cone_half_angle_deg")
			if !f64_is_finite(half_deg) || !(half_deg > 0) || !(half_deg < 90) {
				return wrap(
					fmt.tprintf("invalid cone_half_angle_deg %g (must be finite and strictly between 0 and 90)", half_deg),
					true, allocator,
				)
			}
			cone.half_angle_rad = half_deg * math.PI / 180.0
			res := nurbs.intersect_plane_cone(plane, cone)
			// A perpendicular cut sets both the circle and the (degenerate) ellipse; an oblique cut
			// sets only the ellipse, so the centre comes from whichever representation is filled in.
			center := res.ellipse.center
			semi_a, semi_b := 0.0, 0.0
			if res.kind == .Circle || res.kind == .Ellipse {
				semi_a = res.ellipse.semi_a
				semi_b = res.ellipse.semi_b
			}
			if res.kind == .Circle { center = res.circle.center }
			strings.write_byte(&sb, '{')
			strings.write_string(&sb, `"kind":`)
			strings.write_string(&sb, json_quote(mcp_ssi_conic_kind_name(res.kind), allocator))
			// A point section is the apex and a tangent/apex-cutting plane yields generators, not a
			// conic: report those carriers instead of zeroed circle/ellipse fields that would read
			// like a valid section at the origin.
			switch res.kind {
			case .Point:
				strings.write_string(&sb, `,"point":`)
				mcp_write_f64_triple(&sb, res.point)
			case .One_Line, .Two_Lines:
				strings.write_string(&sb, `,"line0":{"origin":`)
				mcp_write_f64_triple(&sb, res.line0.origin)
				strings.write_string(&sb, `,"dir":`)
				mcp_write_f64_triple(&sb, res.line0.dir)
				strings.write_byte(&sb, '}')
				if res.kind == .Two_Lines {
					strings.write_string(&sb, `,"line1":{"origin":`)
					mcp_write_f64_triple(&sb, res.line1.origin)
					strings.write_string(&sb, `,"dir":`)
					mcp_write_f64_triple(&sb, res.line1.dir)
					strings.write_byte(&sb, '}')
				}
			case .None, .Circle, .Ellipse, .Parabola, .Hyperbola:
				strings.write_string(&sb, `,"center":`)
				mcp_write_f64_triple(&sb, center)
				strings.write_string(&sb, `,"radius":`)
				strings.write_string(&sb, json_f64_6(res.circle.radius, allocator))
				strings.write_string(&sb, `,"semi_a":`)
				strings.write_string(&sb, json_f64_6(semi_a, allocator))
				strings.write_string(&sb, `,"semi_b":`)
				strings.write_string(&sb, json_f64_6(semi_b, allocator))
			}
			strings.write_byte(&sb, '}')
		case:
			return wrap(fmt.tprintf("unknown kind '%s' (expected sphere_sphere|plane_cone)", kind_name), true, allocator)
		}
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_bvh_csg":
		op_name := get_str_arg(args, "op")
		op: brep.CSG_Op
		switch op_name {
		case "union":     op = .Union
		case "subtract":  op = .Subtract
		case "intersect": op = .Intersect
		case: return wrap(fmt.tprintf("invalid op '%s' (expected union|subtract|intersect)", op_name), true, allocator)
		}
		path_a := get_str_arg(args, "path_a")
		path_b := get_str_arg(args, "path_b")
		if len(path_a) == 0 { return wrap("missing required parameter 'path_a'", true, allocator) }
		if len(path_b) == 0 { return wrap("missing required parameter 'path_b'", true, allocator) }
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) > 0 {
			if !strings.has_suffix(strings.to_lower(out_stl, context.temp_allocator), ".stl") {
				return wrap(fmt.tprintf("out_stl must end in .stl, got '%s'", out_stl), true, allocator)
			}
			if tool_same_path(path_a, out_stl) {
				return wrap(tool_overwrite_msg("path_a", path_a, "out_stl", allocator), true, allocator)
			}
			if tool_same_path(path_b, out_stl) {
				return wrap(tool_overwrite_msg("path_b", path_b, "out_stl", allocator), true, allocator)
			}
		}
		eps := get_f64_arg(args, "eps", 1e-7)
		if !f64_is_finite(eps) || !(eps > 0) {
			return wrap(fmt.tprintf("invalid eps %g (must be finite and > 0)", eps), true, allocator)
		}
		ma, msga, oka := load_mesh_any(path_a, context.allocator, false)
		if !oka { return wrap(msga, true, allocator) }
		defer mesh.mesh_destroy(&ma)
		mb, msgb, okb := load_mesh_any(path_b, context.allocator, false)
		if !okb { return wrap(msgb, true, allocator) }
		defer mesh.mesh_destroy(&mb)

		res, bvh_ok := brep.bvh_csg_boolean(&ma, &mb, op, eps, context.allocator)
		defer mesh.mesh_destroy(&res)
		if !bvh_ok {
			return wrap(fmt.tprintf("bvh_csg_boolean %s returned empty mesh", op_name), true, allocator)
		}
		if len(out_stl) > 0 {
			bin := mesh.stl_encode_binary(&res, "hw_cad bvh_csg", context.temp_allocator)
			defer delete(bin, context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"op":`)
		strings.write_string(&sb, json_quote(op_name, allocator))
		fmt.sbprintf(&sb, `,"tri_count":%d,"watertight":%v,"volume_mm3":`, res.tri_count, res.watertight)
		strings.write_string(&sb, json_f64_6(res.volume_mm3, allocator))
		strings.write_string(&sb, `,"surface_area_mm2":`)
		strings.write_string(&sb, json_f64_6(res.surface_area_mm2, allocator))
		strings.write_string(&sb, `,"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_solve_sketch_spec":
		// The DSL front end is shared with `hw_cad solve-sketch`, so an agent can paste the same spec
		// a human authored instead of rebuilding the point/constraint graph as JSON indices.
		spec_text := get_str_arg(args, "spec")
		spec_path := get_str_arg(args, "path")
		if len(spec_text) == 0 && len(spec_path) == 0 {
			return wrap(
				"missing required parameter 'spec' (inline DSL text) or 'path' (DSL file)",
				true, allocator,
			)
		}
		if len(spec_text) > 0 && len(spec_path) > 0 {
			return wrap(
				"'spec' and 'path' are mutually exclusive: send inline DSL text or a file path, not both",
				true, allocator,
			)
		}
		out_svg := get_str_arg(args, "out_svg")
		if len(out_svg) > 0 {
			if !strings.has_suffix(strings.to_lower(out_svg, context.temp_allocator), ".svg") {
				return wrap(fmt.tprintf("out_svg must end in .svg, got '%s'", out_svg), true, allocator)
			}
			// Overwriting the DSL source with its own drawing would destroy the input the answer
			// came from, so an in-place sheet export is refused.
			if len(spec_path) > 0 && tool_same_path(spec_path, out_svg) {
				return wrap(tool_overwrite_msg("path", spec_path, "out_svg", allocator), true, allocator)
			}
		}
		tol := get_f64_arg(args, "tol", SPEC_SOLVE_DEFAULT_TOL)
		if !f64_is_finite(tol) || !(tol > 0) {
			return wrap(fmt.tprintf("invalid tol %g (must be finite and > 0)", tol), true, allocator)
		}
		// Clamp in f64 space BEFORE narrowing so a hostile max_iters cannot wrap into a huge int.
		max_iters_raw := get_f64_arg(args, "max_iters", f64(SPEC_SOLVE_DEFAULT_MAX_ITERS))
		if !f64_is_finite(max_iters_raw) {
			return wrap(fmt.tprintf("invalid max_iters %g (must be finite)", max_iters_raw), true, allocator)
		}
		max_iters := int(clamp(
			max_iters_raw,
			f64(SPEC_SOLVE_MIN_MAX_ITERS),
			f64(SPEC_SOLVE_MAX_MAX_ITERS),
		))

		text := spec_text
		if len(spec_path) > 0 {
			data, rmsg := tool_file_read(spec_path, context.temp_allocator)
			if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
			text = string(data)
		}

		sys: sketch2d.Solver_System
		sketch2d.solver_init(&sys, context.temp_allocator)
		defer sketch2d.solver_destroy(&sys)

		perr, parsed := sketch2d.parse_sketch_spec(text, &sys, context.temp_allocator)
		if !parsed {
			if perr.line > 0 {
				return wrap(fmt.tprintf("line %d: %s", perr.line, perr.message), true, allocator)
			}
			return wrap(perr.message, true, allocator)
		}
		// The DSL front end grows the solver system straight from the request text, so the entity
		// budget and the LM workspace estimate are enforced before the first dense allocation.
		if budget_msg := sketch_spec_budget_msg(&sys); len(budget_msg) > 0 {
			return wrap(budget_msg, true, allocator)
		}

		opts := sketch2d.DEFAULT_SOLVER_OPTIONS
		opts.tol = tol
		opts.max_iters = max_iters
		res := sketch2d.solver_solve(&sys, opts, context.temp_allocator)
		if res.status == .Invalid_Input {
			return wrap(fmt.tprintf("sketch is invalid: %s", res.err_msg), true, allocator)
		}

		// The sheet is rendered from the *solved* configuration, so the drawing is the answer. The
		// parser keeps its declared names private, so points are labelled by their solved index.
		if len(out_svg) > 0 {
			labels := make([]string, len(sys.points), context.temp_allocator)
			defer delete(labels, context.temp_allocator)
			svg_points := make([]render.Sketch_SVG_Point, len(sys.points), context.temp_allocator)
			defer delete(svg_points, context.temp_allocator)
			for p, i in sys.points {
				labels[i] = fmt.tprintf("P%d", i)
				svg_points[i] = render.Sketch_SVG_Point{
					x     = p.x,
					y     = p.y,
					fixed = p.fixed,
					label = labels[i],
				}
			}
			svg_lines := make([]render.Sketch_SVG_Line, len(sys.lines), context.temp_allocator)
			defer delete(svg_lines, context.temp_allocator)
			for l, i in sys.lines {
				svg_lines[i] = render.Sketch_SVG_Line{p0 = l.p0, p1 = l.p1}
			}
			svg_circles := make([]render.Sketch_SVG_Circle, len(sys.circles), context.temp_allocator)
			defer delete(svg_circles, context.temp_allocator)
			for c, i in sys.circles {
				svg_circles[i] = render.Sketch_SVG_Circle{center = c.center, radius = c.radius}
			}
			sheet := render.Sketch_SVG_Data{
				title         = render.SKETCH_SVG_DEFAULT_TITLE,
				status        = mcp_sketch_svg_status(res.status),
				dof           = res.dof,
				residual_norm = res.residual_norm,
				iters         = res.iters,
				points        = svg_points,
				lines         = svg_lines,
				circles       = svg_circles,
			}
			if !render.write_sketch_svg(out_svg, sheet) {
				return wrap(fmt.tprintf("sketch SVG export failed: '%s'", out_svg), true, allocator)
			}
		}

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"status":`)
		strings.write_string(&sb, json_quote(mcp_sketch_status_name(res.status), allocator))
		fmt.sbprintf(&sb, `,"converged":%v,"dof":%d,"iters":%d,"residual":`,
			res.converged, res.dof, res.iters)
		strings.write_string(&sb, json_f64_6(res.residual_norm, allocator))
		strings.write_string(&sb, `,"points":[`)
		for p, i in sys.points {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_byte(&sb, '[')
			strings.write_string(&sb, json_f64_6(p.x, allocator))
			strings.write_byte(&sb, ',')
			strings.write_string(&sb, json_f64_6(p.y, allocator))
			strings.write_byte(&sb, ']')
		}
		strings.write_string(&sb, `],"circles":[`)
		for c, i in sys.circles {
			if i > 0 { strings.write_byte(&sb, ',') }
			cx, cy := 0.0, 0.0
			if c.center >= 0 && c.center < len(sys.points) {
				cx = sys.points[c.center].x
				cy = sys.points[c.center].y
			}
			strings.write_string(&sb, `{"center":[`)
			strings.write_string(&sb, json_f64_6(cx, allocator))
			strings.write_byte(&sb, ',')
			strings.write_string(&sb, json_f64_6(cy, allocator))
			strings.write_string(&sb, `],"radius":`)
			strings.write_string(&sb, json_f64_6(c.radius, allocator))
			strings.write_byte(&sb, '}')
		}
		strings.write_string(&sb, `],"out_svg":`)
		strings.write_string(&sb, json_quote(out_svg, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_split_plane":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		origin, normal: [3]f64
		if msg := mcp_triple_arg(args, "origin", &origin, true); len(msg) > 0 { return wrap(msg, true, allocator) }
		if msg := mcp_triple_arg(args, "normal", &normal, true); len(msg) > 0 { return wrap(msg, true, allocator) }
		out_pos := get_str_arg(args, "out_pos_stl")
		out_neg := get_str_arg(args, "out_neg_stl")
		if len(out_pos) > 0 {
			if !strings.has_suffix(strings.to_lower(out_pos, context.temp_allocator), ".stl") {
				return wrap(fmt.tprintf("out_pos_stl must end in .stl, got '%s'", out_pos), true, allocator)
			}
			if tool_same_path(path, out_pos) {
				return wrap(tool_overwrite_msg("path", path, "out_pos_stl", allocator), true, allocator)
			}
		}
		if len(out_neg) > 0 {
			if !strings.has_suffix(strings.to_lower(out_neg, context.temp_allocator), ".stl") {
				return wrap(fmt.tprintf("out_neg_stl must end in .stl, got '%s'", out_neg), true, allocator)
			}
			if tool_same_path(path, out_neg) {
				return wrap(tool_overwrite_msg("path", path, "out_neg_stl", allocator), true, allocator)
			}
		}
		if len(out_pos) > 0 && len(out_neg) > 0 && tool_same_path(out_pos, out_neg) {
			return wrap(tool_overwrite_msg("out_pos_stl", out_pos, "out_neg_stl", allocator), true, allocator)
		}
		eps := get_f64_arg(args, "eps", 1e-7)
		if !f64_is_finite(eps) || !(eps > 0) {
			return wrap(fmt.tprintf("invalid eps %g (must be finite and > 0)", eps), true, allocator)
		}
		m, lmsg, lok := load_mesh_any(path, context.allocator, false)
		if !lok { return wrap(lmsg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		pos_written, neg_written := false, false
		sres, sok := brep.split_mesh_by_plane(&m, origin, normal, eps, context.allocator)
		defer brep.plane_split_result_destroy(&sres)
		if !sok {
			return wrap("split_mesh_by_plane failed (check non-zero normal and non-empty mesh)", true, allocator)
		}
		if len(out_pos) > 0 && sres.pos.tri_count > 0 {
			bin := mesh.stl_encode_binary(&sres.pos, "hw_cad split pos", context.temp_allocator)
			defer delete(bin, context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_pos, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_pos, werr), true, allocator)
			}
			pos_written = true
		}
		if len(out_neg) > 0 && sres.neg.tri_count > 0 {
			bin := mesh.stl_encode_binary(&sres.neg, "hw_cad split neg", context.temp_allocator)
			defer delete(bin, context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_neg, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_neg, werr), true, allocator)
			}
			neg_written = true
		}
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"cut_area_mm2":`)
		strings.write_string(&sb, json_f64_6(sres.cut_area, allocator))
		fmt.sbprintf(&sb, `,"cut_segs":%d,"cap_loops":%d,`, sres.cut_segs, sres.cap_loops)
		fmt.sbprintf(&sb, `"pos":{{"tri_count":%d,"watertight":%v,"volume_mm3":`, sres.pos.tri_count, sres.pos.watertight)
		strings.write_string(&sb, json_f64_6(sres.pos.volume_mm3, allocator))
		fmt.sbprintf(&sb, `}},"neg":{{"tri_count":%d,"watertight":%v,"volume_mm3":`, sres.neg.tri_count, sres.neg.watertight)
		strings.write_string(&sb, json_f64_6(sres.neg.volume_mm3, allocator))
		strings.write_string(&sb, `}`)
		// The caller must be able to tell an unwritten half (empty side, or no path requested) from a
		// written one without stat-ing the file system.
		fmt.sbprintf(&sb, `,"pos_written":%v,"neg_written":%v`, pos_written, neg_written)
		strings.write_string(&sb, `,"out_pos_stl":`)
		strings.write_string(&sb, json_quote(out_pos, allocator))
		strings.write_string(&sb, `,"out_neg_stl":`)
		strings.write_string(&sb, json_quote(out_neg, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_reverse_hwcad":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		out_hwcad := get_str_arg(args, "out_hwcad")
		if len(out_hwcad) > 0 && tool_same_path(path, out_hwcad) {
			return wrap(tool_overwrite_msg("path", path, "out_hwcad", allocator), true, allocator)
		}
		doc_name := get_str_arg(args, "doc_name")
		if len(doc_name) == 0 { doc_name = "reversed_part" }
		pad_mm := get_f64_arg(args, "stock_pad_mm", 0.0)
		if !f64_is_finite(pad_mm) || pad_mm < 0 {
			return wrap(fmt.tprintf("invalid stock_pad_mm %g (must be finite and >= 0)", pad_mm), true, allocator)
		}
		// Tolerant reader so "true"/"1" work like the other boolean flags instead of silently
		// falling back to the default.
		emit_params := get_bool_arg(args, "emit_params", true)
		m, lmsg, lok := load_mesh_any(path, context.allocator, false)
		if !lok { return wrap(lmsg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		fr := brep.recognize_mesh_features(&m, 2.0, 30.0, context.allocator)
		defer brep.feature_recognition_destroy(&fr)
		opts := brep.Reverse_HWCAD_Options{
			doc_name     = doc_name,
			stock_pad_mm = pad_mm,
			emit_params  = emit_params,
			max_holes    = 64,
		}
		txt, holes, rok := brep.reverse_features_to_hwcad(&m, &fr, opts, context.temp_allocator)
		if !rok {
			return wrap("reverse_features_to_hwcad failed (empty or degenerate mesh)", true, allocator)
		}
		if len(out_hwcad) > 0 {
			if werr := os.write_entire_file_from_bytes(out_hwcad, transmute([]u8)txt); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_hwcad, werr), true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		fmt.sbprintf(&sb, `"holes_emitted":%d,"features_total":%d,"bytes":%d,"hwcad_text_bytes":%d,"out_hwcad":`,
			holes, len(fr.features), len(txt), len(txt))
		strings.write_string(&sb, json_quote(out_hwcad, allocator))
		// When the document is already on disk the inline echo is omitted: duplicating a
		// megabyte-sized body in the reply is what makes this tool's response unbounded.
		if len(out_hwcad) == 0 {
			strings.write_string(&sb, `,"hwcad_text":`)
			strings.write_string(&sb, json_quote(txt, allocator))
		}
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_extrude_sketch":
		// The DSL front end is shared with `cad_solve_sketch_spec`, so the same spec a human authored
		// solves here and then goes straight from solved lines -> welded closed ring -> f64 extrusion,
		// with no intermediate mesh file on the way.
		spec_text := get_str_arg(args, "spec")
		spec_path := get_str_arg(args, "path")
		if len(spec_text) == 0 && len(spec_path) == 0 {
			return wrap(
				"missing required parameter 'spec' (inline DSL text) or 'path' (DSL file)",
				true, allocator,
			)
		}
		if len(spec_text) > 0 && len(spec_path) > 0 {
			return wrap(
				"'spec' and 'path' are mutually exclusive: send inline DSL text or a file path, not both",
				true, allocator,
			)
		}
		// The height is validated in f64 space, then clamped so tessellation stays bounded.
		h_req := get_f64_arg(args, "height_mm", 0.0)
		if !f64_is_finite(h_req) || !(h_req > 0) {
			return wrap(fmt.tprintf("invalid height_mm %g (must be finite and > 0 mm)", h_req), true, allocator)
		}
		height_mm := clamp(h_req, f64(PRIMITIVE_MIN_MM), f64(PRIMITIVE_MAX_MM))
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) > 0 {
			if !strings.has_suffix(strings.to_lower(out_stl, context.temp_allocator), ".stl") {
				return wrap(fmt.tprintf("out_stl must end in .stl, got '%s'", out_stl), true, allocator)
			}
			// Overwriting the DSL source with the solid would destroy the input the answer came from.
			if len(spec_path) > 0 && tool_same_path(spec_path, out_stl) {
				return wrap(tool_overwrite_msg("path", spec_path, "out_stl", allocator), true, allocator)
			}
		}
		out_svg := get_str_arg(args, "out_svg")
		if len(out_svg) > 0 {
			if !strings.has_suffix(strings.to_lower(out_svg, context.temp_allocator), ".svg") {
				return wrap(fmt.tprintf("out_svg must end in .svg, got '%s'", out_svg), true, allocator)
			}
			if len(spec_path) > 0 && tool_same_path(spec_path, out_svg) {
				return wrap(tool_overwrite_msg("path", spec_path, "out_svg", allocator), true, allocator)
			}
		}
		tol := get_f64_arg(args, "tol", SPEC_SOLVE_DEFAULT_TOL)
		if !f64_is_finite(tol) || !(tol > 0) {
			return wrap(fmt.tprintf("invalid tol %g (must be finite and > 0)", tol), true, allocator)
		}

		text := spec_text
		if len(spec_path) > 0 {
			data, rmsg := tool_file_read(spec_path, context.temp_allocator)
			if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
			text = string(data)
		}

		sys: sketch2d.Solver_System
		sketch2d.solver_init(&sys, context.temp_allocator)
		defer sketch2d.solver_destroy(&sys)

		perr, parsed := sketch2d.parse_sketch_spec(text, &sys, context.temp_allocator)
		if !parsed {
			if perr.line > 0 {
				return wrap(fmt.tprintf("line %d: %s", perr.line, perr.message), true, allocator)
			}
			return wrap(perr.message, true, allocator)
		}
		// The DSL front end grows the solver system straight from the request text, so the entity
		// budget and the LM workspace estimate are enforced before the first dense allocation.
		if budget_msg := sketch_spec_budget_msg(&sys); len(budget_msg) > 0 {
			return wrap(budget_msg, true, allocator)
		}

		opts := sketch2d.DEFAULT_SOLVER_OPTIONS
		opts.tol = tol
		res := sketch2d.solver_solve(&sys, opts, context.temp_allocator)
		if res.status == .Invalid_Input {
			return wrap(fmt.tprintf("sketch is invalid: %s", res.err_msg), true, allocator)
		}

		// The extrusion contract is one CCW outer ring in mm plus zero or more CW hole rings: the
		// multi-loop extractor welds coincident endpoints, walks *every* closed ring, picks the
		// largest as the outer contour and turns the inner line loops and circles into holes, so a
		// single constrained sketch extrudes straight into a perforated plate instead of failing as
		// a branching graph.
		ml, mmsg, mlok := sketch2d.extract_multi_loop(&sys, 1e-6, 32, context.temp_allocator)
		if !mlok { return wrap(mmsg, true, allocator) }
		defer sketch2d.multi_loop_destroy(&ml, context.temp_allocator)
		if len(ml.outer) < 3 || len(ml.outer) > brep.FEATURES_MAX_LOOP_VERTS {
			return wrap(fmt.tprintf(
				"solved sketch yielded a %d-point outer contour with %d hole(s); a closed outer ring of 3..%d points is required",
				len(ml.outer), ml.hole_count, brep.FEATURES_MAX_LOOP_VERTS), true, allocator)
		}
		loops := make([][][2]f64, 1 + ml.hole_count, context.temp_allocator)
		defer delete(loops, context.temp_allocator)
		loops[0] = ml.outer
		for hole, hi in ml.holes {
			loops[1 + hi] = hole
		}
		// Perimeter is reported for the whole section (outer contour plus every hole ring) so the
		// number keeps its old meaning for a single-loop sketch and stays additive for perforated ones.
		perimeter_mm := 0.0
		for loop in loops {
			n := len(loop)
			if n < 2 { continue }
			for i in 0 ..< n {
				p := loop[i]
				q := loop[(i + 1) % n]
				dx := q[0] - p[0]
				dy := q[1] - p[1]
				perimeter_mm += math.sqrt(dx * dx + dy * dy)
			}
		}

		doc: ir.Document
		ir.document_init(&doc, "mcp_extrude_sketch", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		defer ir.document_destroy(&doc)
		m, _, eerr := brep.extrude_profile_mesh(&doc, "sketch_extrude", loops, height_mm, 0.0, ir.DEFAULT_TOLERANCE, context.temp_allocator)
		if eerr.kind != .None { return wrap(eerr.message, true, allocator) }
		defer mesh.mesh_destroy(&m)
		// A self-intersecting profile caps into a non-manifold shell: report it instead of shipping it.
		if !m.watertight {
			return wrap(fmt.tprintf(
				"sketch extrusion of a %d-point outer contour with %d hole(s) is not watertight (%d tris); the solved profile self-intersects or is degenerate",
				len(ml.outer), ml.hole_count, m.tri_count), true, allocator)
		}

		// The sheet is rendered from the *solved* configuration, so the drawing is the answer. The
		// parser keeps its declared names private, so points are labelled by their solved index.
		if len(out_svg) > 0 {
			labels := make([]string, len(sys.points), context.temp_allocator)
			defer delete(labels, context.temp_allocator)
			svg_points := make([]render.Sketch_SVG_Point, len(sys.points), context.temp_allocator)
			defer delete(svg_points, context.temp_allocator)
			for p, i in sys.points {
				labels[i] = fmt.tprintf("P%d", i)
				svg_points[i] = render.Sketch_SVG_Point{
					x     = p.x,
					y     = p.y,
					fixed = p.fixed,
					label = labels[i],
				}
			}
			svg_lines := make([]render.Sketch_SVG_Line, len(sys.lines), context.temp_allocator)
			defer delete(svg_lines, context.temp_allocator)
			for l, i in sys.lines {
				svg_lines[i] = render.Sketch_SVG_Line{p0 = l.p0, p1 = l.p1}
			}
			svg_circles := make([]render.Sketch_SVG_Circle, len(sys.circles), context.temp_allocator)
			defer delete(svg_circles, context.temp_allocator)
			for c, i in sys.circles {
				svg_circles[i] = render.Sketch_SVG_Circle{center = c.center, radius = c.radius}
			}
			sheet := render.Sketch_SVG_Data{
				title         = render.SKETCH_SVG_DEFAULT_TITLE,
				status        = mcp_sketch_svg_status(res.status),
				dof           = res.dof,
				residual_norm = res.residual_norm,
				iters         = res.iters,
				points        = svg_points,
				lines         = svg_lines,
				circles       = svg_circles,
			}
			if !render.write_sketch_svg(out_svg, sheet) {
				return wrap(fmt.tprintf("sketch SVG export failed: '%s'", out_svg), true, allocator)
			}
		}

		if len(out_stl) > 0 {
			bin := mesh.stl_encode_binary(&m, "hw_cad extrude sketch", context.temp_allocator)
			defer delete(bin, context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
			}
		}

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"status":`)
		strings.write_string(&sb, json_quote(mcp_sketch_status_name(res.status), allocator))
		fmt.sbprintf(&sb, `,"dof":%d,"residual":`, res.dof)
		strings.write_string(&sb, json_f64_6(res.residual_norm, allocator))
		strings.write_string(&sb, `,"profile_area_mm2":`)
		strings.write_string(&sb, json_f64_3(ml.net_area, allocator))
		strings.write_string(&sb, `,"perimeter_mm":`)
		strings.write_string(&sb, json_f64_3(perimeter_mm, allocator))
		fmt.sbprintf(&sb, `,"hole_count":%d`, ml.hole_count)
		strings.write_string(&sb, `,"height_mm":`)
		strings.write_string(&sb, json_f64_3(height_mm, allocator))
		fmt.sbprintf(&sb, `,"tri_count":%d,"watertight":%v,"volume_mm3":`, m.tri_count, m.watertight)
		strings.write_string(&sb, json_f64_3(f64(m.volume_mm3), allocator))
		strings.write_string(&sb, `,"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		strings.write_string(&sb, `,"out_svg":`)
		strings.write_string(&sb, json_quote(out_svg, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_revolve_sketch":
		// Axisymmetric counterpart to `cad_extrude_sketch`: the same spec DSL, but the solved ring is
		// projected onto the +Y revolve axis and swept, so bushes, pulleys, bowls and nozzles come
		// straight out of a constrained 2D section with no intermediate mesh file.
		spec_text := get_str_arg(args, "spec")
		spec_path := get_str_arg(args, "path")
		if len(spec_text) == 0 && len(spec_path) == 0 {
			return wrap(
				"missing required parameter 'spec' (inline DSL text) or 'path' (DSL file)",
				true, allocator,
			)
		}
		if len(spec_text) > 0 && len(spec_path) > 0 {
			return wrap(
				"'spec' and 'path' are mutually exclusive: send inline DSL text or a file path, not both",
				true, allocator,
			)
		}
		angle_deg := get_f64_arg(args, "angle_deg", 360.0)
		if !f64_is_finite(angle_deg) || !(angle_deg > 0) || angle_deg > 360.0 {
			return wrap(fmt.tprintf("invalid angle_deg %g (must be finite and inside (0, 360])", angle_deg), true, allocator)
		}
		segs_req := get_f64_arg(args, "segs", 48.0)
		if !f64_is_finite(segs_req) {
			return wrap(fmt.tprintf("invalid segs %g (must be finite)", segs_req), true, allocator)
		}
		segs := int(clamp(segs_req, 8.0, 256.0))
		out_stl := get_str_arg(args, "out_stl")
		if len(out_stl) > 0 {
			if !strings.has_suffix(strings.to_lower(out_stl, context.temp_allocator), ".stl") {
				return wrap(fmt.tprintf("out_stl must end in .stl, got '%s'", out_stl), true, allocator)
			}
			// Overwriting the DSL source with the solid would destroy the input the answer came from.
			if len(spec_path) > 0 && tool_same_path(spec_path, out_stl) {
				return wrap(tool_overwrite_msg("path", spec_path, "out_stl", allocator), true, allocator)
			}
		}
		tol := get_f64_arg(args, "tol", SPEC_SOLVE_DEFAULT_TOL)
		if !f64_is_finite(tol) || !(tol > 0) {
			return wrap(fmt.tprintf("invalid tol %g (must be finite and > 0)", tol), true, allocator)
		}

		text := spec_text
		if len(spec_path) > 0 {
			data, rmsg := tool_file_read(spec_path, context.temp_allocator)
			if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
			text = string(data)
		}

		sys: sketch2d.Solver_System
		sketch2d.solver_init(&sys, context.temp_allocator)
		defer sketch2d.solver_destroy(&sys)

		perr, parsed := sketch2d.parse_sketch_spec(text, &sys, context.temp_allocator)
		if !parsed {
			if perr.line > 0 {
				return wrap(fmt.tprintf("line %d: %s", perr.line, perr.message), true, allocator)
			}
			return wrap(perr.message, true, allocator)
		}
		// The DSL front end grows the solver system straight from the request text, so the entity
		// budget and the LM workspace estimate are enforced before the first dense allocation.
		if budget_msg := sketch_spec_budget_msg(&sys); len(budget_msg) > 0 {
			return wrap(budget_msg, true, allocator)
		}

		opts := sketch2d.DEFAULT_SOLVER_OPTIONS
		opts.tol = tol
		res := sketch2d.solver_solve(&sys, opts, context.temp_allocator)
		if res.status == .Invalid_Input {
			return wrap(fmt.tprintf("sketch is invalid: %s", res.err_msg), true, allocator)
		}

		// The revolve contract is one closed ring: the extractor welds coincident endpoints, walks the
		// ring and reports an actionable error when the lines do not close.
		lp, lmsg, lok := sketch2d.extract_closed_loop(&sys, 1e-6, context.temp_allocator)
		if !lok { return wrap(lmsg, true, allocator) }
		defer sketch2d.loop_extract_destroy(&lp, context.temp_allocator)

		// Projecting onto the +Y axis rejects axis-crossing sections and mirrors a purely negative-side
		// profile onto r >= 0, so both drafting conventions around the axis work.
		prof, pmsg, pok := sketch2d.prepare_revolve_profile(&lp, [2]f64{0, 0}, [2]f64{0, 1}, 1e-6, context.temp_allocator)
		if !pok { return wrap(pmsg, true, allocator) }
		defer sketch2d.revolve_profile_destroy(&prof, context.temp_allocator)

		// `segs` is a facet count per full turn while the kernel takes a sagitta: convert with the
		// inscribed-polygon relation chord = r * (1 - cos(pi / segs)) so the request is honoured.
		rtol := ir.DEFAULT_TOLERANCE
		if prof.max_r > 0 {
			sag := prof.max_r * (1.0 - math.cos(math.PI / f64(segs)))
			if sag > 0 && f64_is_finite(sag) {
				rtol.chordal_mm = sag
			}
		}

		doc: ir.Document
		ir.document_init(&doc, "mcp_revolve_sketch", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		defer ir.document_destroy(&doc)
		m, _, rerr := brep.revolve_profile_mesh(&doc, "sketch_revolve", prof.pts_rz, angle_deg, rtol, context.temp_allocator)
		if rerr.kind != .None { return wrap(rerr.message, true, allocator) }
		defer mesh.mesh_destroy(&m)
		// A self-intersecting or axis-crossing section sweeps into a non-manifold shell: report it.
		if !m.watertight {
			return wrap(fmt.tprintf(
				"sketch revolution of a %d-point profile at %g deg is not watertight (%d tris); the solved profile self-intersects, touches the axis wrongly, or is degenerate",
				len(prof.pts_rz), angle_deg, m.tri_count), true, allocator)
		}

		if len(out_stl) > 0 {
			bin := mesh.stl_encode_binary(&m, "hw_cad revolve sketch", context.temp_allocator)
			defer delete(bin, context.temp_allocator)
			if werr := os.write_entire_file_from_bytes(out_stl, bin); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_stl, werr), true, allocator)
			}
		}

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"status":`)
		strings.write_string(&sb, json_quote(mcp_sketch_status_name(res.status), allocator))
		fmt.sbprintf(&sb, `,"dof":%d,"residual":`, res.dof)
		strings.write_string(&sb, json_f64_6(res.residual_norm, allocator))
		strings.write_string(&sb, `,"min_r_mm":`)
		strings.write_string(&sb, json_f64_3(prof.min_r, allocator))
		strings.write_string(&sb, `,"max_r_mm":`)
		strings.write_string(&sb, json_f64_3(prof.max_r, allocator))
		strings.write_string(&sb, `,"axial_height_mm":`)
		strings.write_string(&sb, json_f64_3(prof.axial_height, allocator))
		strings.write_string(&sb, `,"pappus_volume_mm3":`)
		strings.write_string(&sb, json_f64_3(prof.pappus_volume, allocator))
		fmt.sbprintf(&sb, `,"tri_count":%d,"watertight":%v,"volume_mm3":`, m.tri_count, m.watertight)
		strings.write_string(&sb, json_f64_3(f64(m.volume_mm3), allocator))
		strings.write_string(&sb, `,"out_stl":`)
		strings.write_string(&sb, json_quote(out_stl, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_mesh_diff":
		// Quantitative counterpart to `cad_deviation`: the same dual-BVH sampling, but reported as a
		// review verdict, so a candidate solid can be accepted or rejected against a reference mesh
		// (native vs OCCT STEP, original vs healed, original vs simplified) in a single call.
		path_a := get_str_arg(args, "path_a")
		path_b := get_str_arg(args, "path_b")
		if len(path_a) == 0 { return wrap("missing required parameter 'path_a'", true, allocator) }
		if len(path_b) == 0 { return wrap("missing required parameter 'path_b'", true, allocator) }
		// Clamp in f64 space BEFORE narrowing, so a hostile or NaN sample budget can neither wrap the
		// int cast nor turn one diff into an unbounded number of BVH traversals.
		samples_req := get_f64_arg(args, "samples", 1024.0)
		if !f64_is_finite(samples_req) {
			return wrap(fmt.tprintf("invalid samples %g (must be finite)", samples_req), true, allocator)
		}
		samples := int(clamp(samples_req, 16.0, 65536.0))
		tol_mm := get_f64_arg(args, "tol_mm", 0.1)
		if !f64_is_finite(tol_mm) || !(tol_mm > 0) {
			return wrap(fmt.tprintf("invalid tol_mm %g (must be finite and > 0)", tol_mm), true, allocator)
		}
		out_svg := get_str_arg(args, "out_svg")
		if len(out_svg) > 0 {
			if !strings.has_suffix(strings.to_lower(out_svg, context.temp_allocator), ".svg") {
				return wrap(fmt.tprintf("out_svg must end in .svg, got '%s'", out_svg), true, allocator)
			}
			// Overwriting either input with the scorecard would destroy the meshes the verdict was
			// computed from, so an in-place export is refused before any file is touched.
			if tool_same_path(path_a, out_svg) {
				return wrap(tool_overwrite_msg("path_a", path_a, "out_svg", allocator), true, allocator)
			}
			if tool_same_path(path_b, out_svg) {
				return wrap(tool_overwrite_msg("path_b", path_b, "out_svg", allocator), true, allocator)
			}
		}
		ma, msga, oka := load_mesh_any(path_a, context.allocator, false)
		if !oka { return wrap(msga, true, allocator) }
		defer mesh.mesh_destroy(&ma)
		mb, msgb, okb := load_mesh_any(path_b, context.allocator, false)
		if !okb { return wrap(msgb, true, allocator) }
		defer mesh.mesh_destroy(&mb)

		// `a` is the candidate, `b` the reference; the summary is zeroed on every failure path, so a
		// false `ok` is reported as a named error instead of a plausible-looking all-zero diff.
		diff, diff_ok := brep.compute_mesh_diff(&ma, &mb, samples, tol_mm, context.allocator)
		if !diff_ok {
			return wrap(fmt.tprintf(
				"compute_mesh_diff failed for '%s' (%d tris) vs '%s' (%d tris): a mesh is empty or malformed, tol_mm %g is unusable, or the BVH deviation pass failed",
				path_a, ma.tri_count, path_b, mb.tri_count, tol_mm,
			), true, allocator)
		}
		json_text := brep.format_mesh_diff_json(&diff, allocator)
		if len(out_svg) == 0 {
			return wrap(json_text, false, allocator)
		}
		// The scorecard is a review artifact, not the verdict: the JSON is only extended once the
		// sheet is on disk, so a failed export is a named error instead of a phantom path.
		_, base_a := os.split_path(path_a)
		_, base_b := os.split_path(path_b)
		if !render.write_diff_report_svg(out_svg, render.Diff_SVG_Data{
			title          = "MESH DIFF SCORECARD",
			label_a        = base_a,
			label_b        = base_b,
			tri_a          = diff.tri_a,
			tri_b          = diff.tri_b,
			wt_a           = diff.wt_a,
			wt_b           = diff.wt_b,
			vol_a          = diff.vol_a,
			vol_b          = diff.vol_b,
			vol_delta_pct  = diff.vol_delta_pct,
			area_a         = diff.area_a,
			area_b         = diff.area_b,
			area_delta_pct = diff.area_delta_pct,
			bbox_delta_mm  = diff.bbox_delta_mm,
			hausdorff_mm   = diff.hausdorff_mm,
			rms_mm         = diff.rms_mm,
			mean_mm        = diff.mean_mm,
			max_a_to_b_mm  = diff.max_a_to_b_mm,
			max_b_to_a_mm  = diff.max_b_to_a_mm,
			tol_mm         = tol_mm,
			pass_tol       = diff.pass_tol,
		}) {
			return wrap(fmt.tprintf(
				"diff scorecard SVG export failed: '%s' -> '%s' (check the directory exists and is writable)",
				path_a, out_svg,
			), true, allocator)
		}
		// Splice `out_svg` into the finished object: drop the closing brace, append the field, and
		// re-close, so the formatter stays the single source of truth for every measured field.
		body := json_text
		if n := len(body); n > 0 && body[n - 1] == '}' {
			body = body[:n - 1]
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, body)
		strings.write_string(&sb, `,"out_svg":`)
		strings.write_string(&sb, json_quote(out_svg, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_sketch_gcode":
		// The DSL front end and the multi-loop welder are shared with `cad_extrude_sketch`: the same
		// constrained spec that extrudes into a perforated plate also becomes the toolpath, so solved
		// lines and circles go straight to a 2.5D CNC program with no mesh file on the way.
		spec_text := get_str_arg(args, "spec")
		spec_path := get_str_arg(args, "path")
		if len(spec_text) == 0 && len(spec_path) == 0 {
			return wrap(
				"missing required parameter 'spec' (inline DSL text) or 'path' (DSL file)",
				true, allocator,
			)
		}
		if len(spec_text) > 0 && len(spec_path) > 0 {
			return wrap(
				"'spec' and 'path' are mutually exclusive: send inline DSL text or a file path, not both",
				true, allocator,
			)
		}
		out_nc := get_str_arg(args, "out_nc")
		if len(out_nc) > 0 {
			lower_nc := strings.to_lower(out_nc, context.temp_allocator)
			nc_ext := strings.has_suffix(lower_nc, ".nc") || strings.has_suffix(lower_nc, ".gcode") || strings.has_suffix(lower_nc, ".ngc")
			if !nc_ext {
				return wrap(fmt.tprintf(
					"out_nc must end in .nc, .gcode, or .ngc, got '%s'", out_nc), true, allocator)
			}
			// Overwriting the DSL source with the program would destroy the input it came from.
			if len(spec_path) > 0 && tool_same_path(spec_path, out_nc) {
				return wrap(tool_overwrite_msg("path", spec_path, "out_nc", allocator), true, allocator)
			}
		}
		// Every machining scalar is validated in f64 space before it reaches the post-processor, so a
		// NaN, zero, or negative value is a named error instead of a program the machine would reject.
		opts, oerr, o_ok := mcp_parse_gcode_opts(args)
		if !o_ok { return wrap(oerr, true, allocator) }

		text := spec_text
		if len(spec_path) > 0 {
			data, rmsg := tool_file_read(spec_path, context.temp_allocator)
			if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
			text = string(data)
		}

		sys: sketch2d.Solver_System
		sketch2d.solver_init(&sys, context.temp_allocator)
		defer sketch2d.solver_destroy(&sys)

		perr, parsed := sketch2d.parse_sketch_spec(text, &sys, context.temp_allocator)
		if !parsed {
			if perr.line > 0 {
				return wrap(fmt.tprintf("line %d: %s", perr.line, perr.message), true, allocator)
			}
			return wrap(perr.message, true, allocator)
		}
		if budget_msg := sketch_spec_budget_msg(&sys); len(budget_msg) > 0 {
			return wrap(budget_msg, true, allocator)
		}

		sopts := sketch2d.DEFAULT_SOLVER_OPTIONS
		sopts.tol = SPEC_SOLVE_DEFAULT_TOL
		res := sketch2d.solver_solve(&sys, sopts, context.temp_allocator)
		if res.status == .Invalid_Input {
			return wrap(fmt.tprintf("sketch is invalid: %s", res.err_msg), true, allocator)
		}

		// The contour contract is one CCW outer ring plus zero or more hole rings: a closed, weldable
		// graph. A branching or open sketch is reported instead of being cut as garbage geometry.
		ml, mmsg, mlok := sketch2d.extract_multi_loop(&sys, 1e-6, 32, context.temp_allocator)
		if !mlok { return wrap(mmsg, true, allocator) }
		defer sketch2d.multi_loop_destroy(&ml, context.temp_allocator)
		if len(ml.outer) < 3 {
			return wrap(fmt.tprintf(
				"solved sketch yielded a %d-point outer contour with %d hole(s); a closed outer contour of >= 3 points is required to cut",
				len(ml.outer), ml.hole_count), true, allocator)
		}
		// The post-processor cuts the outer contour first and then every hole ring inside the same
		// step-down sequence, so one sketch yields one complete program.
		loops := make([][][2]f64, 1 + ml.hole_count, context.temp_allocator)
		defer delete(loops, context.temp_allocator)
		loops[0] = ml.outer
		for hole, hi in ml.holes {
			loops[1 + hi] = hole
		}

		gcode, gerr, gok := brep.emit_contour_gcode(loops[:], opts, allocator)
		if !gok {
			return wrap(fmt.tprintf(
				"G-code emission failed for the %d-loop sketch: %s", len(loops), gerr), true, allocator)
		}
		defer delete(gcode, allocator)

		// Nothing is written until the program exists, so a bad option set can never truncate an
		// existing `.nc` file.
		if len(out_nc) > 0 {
			if werr := os.write_entire_file_from_string(out_nc, gcode); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_nc, werr), true, allocator)
			}
		}

		// Depth and step-down are validated positive above, so the pass count the emitter used is exact.
		passes := 1
		if ratio := opts.cut_depth_mm / opts.step_down_mm; f64_is_finite(ratio) && ratio > 0 {
			passes = max(1, int(math.ceil(ratio)))
		}
		// A short program is its own best preview; a long one is trimmed to its header so the reply
		// stays readable on a typical plate with many contour points.
		preview := gcode
		if len(preview) > 4000 {
			preview = preview[:600]
		}

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"status":`)
		strings.write_string(&sb, json_quote(mcp_sketch_status_name(res.status), allocator))
		fmt.sbprintf(&sb, `,"dof":%d,"loop_count":%d,"bytes":%d,"passes":%d`,
			res.dof, len(loops), len(gcode), passes)
		strings.write_string(&sb, `,"out_nc":`)
		strings.write_string(&sb, json_quote(out_nc, allocator))
		strings.write_string(&sb, `,"gcode_preview":`)
		strings.write_string(&sb, json_quote(preview, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_slice_gcode":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		out_nc := get_str_arg(args, "out_nc")
		if len(out_nc) > 0 {
			lower_nc := strings.to_lower(out_nc, context.temp_allocator)
			nc_ext := strings.has_suffix(lower_nc, ".nc") || strings.has_suffix(lower_nc, ".gcode") || strings.has_suffix(lower_nc, ".ngc")
			if !nc_ext {
				return wrap(fmt.tprintf(
					"out_nc must end in .nc, .gcode, or .ngc, got '%s'", out_nc), true, allocator)
			}
			if tool_same_path(path, out_nc) {
				return wrap(tool_overwrite_msg("path", path, "out_nc", allocator), true, allocator)
			}
		}
		opts, oerr, o_ok := mcp_parse_gcode_opts(args)
		if !o_ok { return wrap(oerr, true, allocator) }
		_, base := os.split_path(path)
		opts.program_name = base

		m, load_msg, ok := load_mesh_any(path, context.allocator, true)
		if !ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)

		z_mm: f64 = 0
		has_z := false
		if v, exists := args["z_mm"]; exists {
			#partial switch x in v {
			case json.Float:
				z_mm = x
				has_z = true
			case json.Integer:
				z_mm = f64(x)
				has_z = true
			}
		}
		if !has_z { z_mm = f64(m.bounds_min[2] + m.bounds_max[2]) * 0.5 }
		if !f64_is_finite(z_mm) {
			return wrap(fmt.tprintf("invalid z_mm %g (must be finite)", z_mm), true, allocator)
		}
		sr, sok := brep.slice_mesh_z(&m, z_mm, allocator = context.temp_allocator)
		defer brep.slice_result_destroy(&sr)
		if !sok || len(sr.loops) == 0 {
			return wrap(fmt.tprintf("slice plane z=%.4f mm did not intersect mesh '%s'", z_mm, path), true, allocator)
		}
		gcode, gerr, gok := brep.emit_contour_gcode(sr.loops, opts, allocator)
		if !gok {
			return wrap(fmt.tprintf("G-code emission failed for '%s': %s", path, gerr), true, allocator)
		}
		defer delete(gcode, allocator)
		if len(out_nc) > 0 {
			if werr := os.write_entire_file_from_string(out_nc, gcode); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_nc, werr), true, allocator)
			}
		}
		passes := 1
		if ratio := opts.cut_depth_mm / opts.step_down_mm; f64_is_finite(ratio) && ratio > 0 {
			passes = max(1, int(math.ceil(ratio)))
		}
		preview := gcode
		if len(preview) > 4000 { preview = preview[:600] }
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		fmt.sbprintf(&sb, `,"z_mm":%.4f,"loop_count":%d,"area_mm2":%.4f,"bytes":%d,"passes":%d,"out_nc":`,
			z_mm, len(sr.loops), sr.area_mm2, len(gcode), passes)
		strings.write_string(&sb, json_quote(out_nc, allocator))
		strings.write_string(&sb, `,"gcode_preview":`)
		strings.write_string(&sb, json_quote(preview, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_dxf_gcode":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		if guard := tool_file_check(path); len(guard) > 0 { return wrap(guard, true, allocator) }
		out_nc := get_str_arg(args, "out_nc")
		if len(out_nc) > 0 {
			lower_nc := strings.to_lower(out_nc, context.temp_allocator)
			nc_ext := strings.has_suffix(lower_nc, ".nc") || strings.has_suffix(lower_nc, ".gcode") || strings.has_suffix(lower_nc, ".ngc")
			if !nc_ext {
				return wrap(fmt.tprintf("out_nc must end in .nc, .gcode, or .ngc, got '%s'", out_nc), true, allocator)
			}
			if tool_same_path(path, out_nc) {
				return wrap(tool_overwrite_msg("path", path, "out_nc", allocator), true, allocator)
			}
		}
		opts, oerr, o_ok := mcp_parse_gcode_opts(args)
		if !o_ok { return wrap(oerr, true, allocator) }
		_, base := os.split_path(path)
		opts.program_name = base
		arc_segs_req := get_f64_arg(args, "arc_segs", 32)
		if !f64_is_finite(arc_segs_req) {
			return wrap(fmt.tprintf("invalid arc_segs %g (must be finite)", arc_segs_req), true, allocator)
		}
		arc_segs := clamp(int(arc_segs_req), 4, 1024)
		data, rmsg := tool_file_read(path, context.temp_allocator)
		if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
		dres, dmsg, dok := sketch2d.dxf_parse_bytes(data, arc_segs, context.temp_allocator)
		if !dok { return wrap(dmsg, true, allocator) }
		defer sketch2d.dxf_import_destroy(&dres)
		closed := make([dynamic][][2]f64, context.temp_allocator)
		for loop, li in dres.loops {
			if dres.is_closed[li] && len(loop) >= 3 {
				append(&closed, loop)
			}
		}
		if len(closed) == 0 {
			return wrap(fmt.tprintf("DXF '%s' contains no closed 2D loops to mill", path), true, allocator)
		}
		gcode, gerr, gok := brep.emit_contour_gcode(closed[:], opts, allocator)
		if !gok { return wrap(gerr, true, allocator) }
		defer delete(gcode, allocator)
		if len(out_nc) > 0 {
			if werr := os.write_entire_file_from_string(out_nc, gcode); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_nc, werr), true, allocator)
			}
		}
		passes := 1
		if ratio := opts.cut_depth_mm / opts.step_down_mm; f64_is_finite(ratio) && ratio > 0 {
			passes = max(1, int(math.ceil(ratio)))
		}
		preview := gcode
		if len(preview) > 4000 { preview = preview[:600] }
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		fmt.sbprintf(&sb, `,"scale_to_mm":%g,"loop_count":%d,"bytes":%d,"passes":%d,"out_nc":`,
			dres.stats.scale_to_mm, len(closed), len(gcode), passes)
		strings.write_string(&sb, json_quote(out_nc, allocator))
		strings.write_string(&sb, `,"gcode_preview":`)
		strings.write_string(&sb, json_quote(preview, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_sketch_dxf":
		spec_text := get_str_arg(args, "spec")
		spec_path := get_str_arg(args, "path")
		if len(spec_text) == 0 && len(spec_path) == 0 {
			return wrap("missing required parameter 'spec' or 'path'", true, allocator)
		}
		if len(spec_text) > 0 && len(spec_path) > 0 {
			return wrap("'spec' and 'path' are mutually exclusive", true, allocator)
		}
		out_dxf := get_str_arg(args, "out_dxf")
		if len(out_dxf) > 0 && len(spec_path) > 0 && tool_same_path(spec_path, out_dxf) {
			return wrap(tool_overwrite_msg("path", spec_path, "out_dxf", allocator), true, allocator)
		}
		layer := get_str_arg(args, "layer")
		if len(layer) == 0 { layer = "SKETCH" }
		text := spec_text
		if len(spec_path) > 0 {
			data, rmsg := tool_file_read(spec_path, context.temp_allocator)
			if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
			text = string(data)
		}
		sys: sketch2d.Solver_System
		sketch2d.solver_init(&sys, context.temp_allocator)
		defer sketch2d.solver_destroy(&sys)
		perr, parsed := sketch2d.parse_sketch_spec(text, &sys, context.temp_allocator)
		if !parsed {
			if perr.line > 0 {
				return wrap(fmt.tprintf("line %d: %s", perr.line, perr.message), true, allocator)
			}
			return wrap(perr.message, true, allocator)
		}
		if budget_msg := sketch_spec_budget_msg(&sys); len(budget_msg) > 0 {
			return wrap(budget_msg, true, allocator)
		}
		sopts := sketch2d.DEFAULT_SOLVER_OPTIONS
		sopts.tol = SPEC_SOLVE_DEFAULT_TOL
		res := sketch2d.solver_solve(&sys, sopts, context.temp_allocator)
		if res.status == .Invalid_Input {
			return wrap(fmt.tprintf("sketch is invalid: %s", res.err_msg), true, allocator)
		}
		ml, mmsg, mlok := sketch2d.extract_multi_loop(&sys, 1e-6, 32, context.temp_allocator)
		if !mlok { return wrap(mmsg, true, allocator) }
		defer sketch2d.multi_loop_destroy(&ml, context.temp_allocator)
		if len(ml.outer) < 3 {
			return wrap("solved sketch yielded no closed outer contour", true, allocator)
		}
		loops := make([][][2]f64, 1 + ml.hole_count, context.temp_allocator)
		defer delete(loops, context.temp_allocator)
		loops[0] = ml.outer
		for hole, hi in ml.holes {
			loops[1 + hi] = hole
		}
		dxf := sketch2d.export_dxf_ascii(loops[:], layer, true, allocator)
		defer delete(dxf, allocator)
		if len(out_dxf) > 0 {
			if werr := os.write_entire_file_from_string(out_dxf, dxf); werr != nil {
				return wrap(fmt.tprintf("write failed for '%s': %v", out_dxf, werr), true, allocator)
			}
		}
		preview := dxf
		if len(preview) > 4000 { preview = preview[:600] }
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"status":`)
		strings.write_string(&sb, json_quote(mcp_sketch_status_name(res.status), allocator))
		fmt.sbprintf(&sb, `,"dof":%d,"loop_count":%d,"area_mm2":%.4f,"bytes":%d,"out_dxf":`,
			res.dof, len(loops), ml.net_area, len(dxf))
		strings.write_string(&sb, json_quote(out_dxf, allocator))
		strings.write_string(&sb, `,"dxf_preview":`)
		strings.write_string(&sb, json_quote(preview, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_export_analytic_step":
		shape := get_str_arg(args, "shape")
		part_name := get_str_arg(args, "name")
		if len(part_name) == 0 { part_name = "hw_cad_brep" }
		out_step := get_str_arg(args, "out_step")
		step_txt := ""
		ok := false
		switch shape {
		case "box":
			step_txt, ok = brep.export_analytic_box_step(part_name, {0, 0, 0}, {get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)}, allocator)
		case "cylinder":
			step_txt, ok = brep.export_analytic_cylinder_step(part_name, {0, 0, 0}, get_f64_arg(args, "r", 0), get_f64_arg(args, "h", 0), allocator)
		case "sphere":
			step_txt, ok = brep.export_analytic_sphere_step(part_name, {0, 0, 0}, get_f64_arg(args, "r", 0), allocator)
		case "box-hole":
			step_txt, ok = brep.export_analytic_box_with_hole_step(part_name, {0, 0, 0}, {get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)}, {get_f64_arg(args, "hole_x", 0), get_f64_arg(args, "hole_y", 0)}, get_f64_arg(args, "hole_r", 0), allocator)
		case "cone":
			step_txt, ok = brep.export_analytic_cone_step(part_name, {0, 0, 0}, get_f64_arg(args, "r", 0), get_f64_arg(args, "h", 0), allocator)
		case "frustum":
			step_txt, ok = brep.export_analytic_frustum_step(part_name, {0, 0, 0}, get_f64_arg(args, "r", 0), get_f64_arg(args, "r_top", 0), get_f64_arg(args, "h", 0), allocator)
		case "torus":
			step_txt, ok = brep.export_analytic_torus_step(part_name, {0, 0, 0}, get_f64_arg(args, "r", 0), get_f64_arg(args, "minor_r", 0), allocator)
		case "rounded-plate": {
			solid, bok := brep.tbrep_make_rounded_plate(
				part_name,
				{0, 0, 0},
				get_f64_arg(args, "sx", 0),
				get_f64_arg(args, "sy", 0),
				get_f64_arg(args, "sz", 0),
				get_f64_arg(args, "corner_r", 0),
				12,
				allocator,
			)
			if bok {
				defer brep.tbrep_destroy(&solid)
				step_txt, ok = brep.export_tbrep_solid_step(&solid, allocator)
			}
		}
		case "chamfered-plate": {
			solid, bok := brep.tbrep_make_chamfered_plate(
				part_name,
				{0, 0, 0},
				get_f64_arg(args, "sx", 0),
				get_f64_arg(args, "sy", 0),
				get_f64_arg(args, "sz", 0),
				get_f64_arg(args, "chamfer", 0),
				allocator,
			)
			if bok {
				defer brep.tbrep_destroy(&solid)
				step_txt, ok = brep.export_tbrep_solid_step(&solid, allocator)
			}
		}
		case:
			return wrap(fmt.tprintf("unknown analytic shape '%s' (expected box|cylinder|sphere|cone|frustum|torus|rounded-plate|chamfered-plate|box-hole)", shape), true, allocator)
		}
		if !ok {
			return wrap(fmt.tprintf("invalid geometry parameters for analytic shape '%s'", shape), true, allocator)
		}
		defer delete(step_txt, allocator)
		if len(out_step) > 0 {
			werr, wok := brep.write_analytic_step_file(out_step, step_txt)
			if !wok {
				return wrap(werr, true, allocator)
			}
		}
		sb := strings.builder_make(allocator)
		strings.write_string(&sb, `{"shape":`)
		strings.write_string(&sb, json_quote(shape, allocator))
		fmt.sbprintf(&sb, `,"bytes":%d,"advanced_face_count":%d,"out_step":`,
			len(step_txt), strings.count(step_txt, "ADVANCED_FACE"))
		strings.write_string(&sb, json_quote(out_step, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_reverse_brep_step":
		path := get_str_arg(args, "path")
		out_step := get_str_arg(args, "out_step")
		part_name := get_str_arg(args, "name")
		if len(path) == 0 || len(out_step) == 0 {
			return wrap("missing required parameter 'path' or 'out_step'", true, allocator)
		}
		if len(part_name) == 0 { part_name = "reversed_brep" }
		m, lmsg, lok := load_mesh_any(path, context.temp_allocator, true)
		if !lok { return wrap(lmsg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		lo := [3]f64{f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}
		w := f64(m.bounds_max[0] - m.bounds_min[0])
		d := f64(m.bounds_max[1] - m.bounds_min[1])
		h := f64(m.bounds_max[2] - m.bounds_min[2])
		corner := brep.detect_vertical_corner_radius(&m)
		chamfer := brep.Corner_Chamfer_Result{}
		if !corner.detected {
			chamfer = brep.detect_vertical_corner_chamfer(&m)
		}
		fr := brep.recognize_mesh_features(&m)
		defer brep.feature_recognition_destroy(&fr)
		holes := make([dynamic]brep.TBRep_Hole, 0, 8, context.temp_allocator)
		for f in fr.features {
			if f.kind != .Cylinder_Hole { continue }
			if math.abs(f.normal[2]) < 0.999 { continue }
			append(&holes, brep.TBRep_Hole{center = {f.centroid[0], f.centroid[1]}, radius = f.radius})
		}
		solid: brep.TBRep_Solid
		berr := ""
		bok := false
		if corner.detected {
			solid, berr, bok = brep.tbrep_make_rounded_plate_with_holes(part_name, lo, w, d, h, corner.radius_mm, holes[:], 12, 32, allocator)
		} else if chamfer.detected {
			solid, berr, bok = brep.tbrep_make_chamfered_plate_with_holes(part_name, lo, w, d, h, chamfer.chamfer_mm, holes[:], 32, allocator)
		} else {
			solid, berr, bok = brep.tbrep_make_plate_with_holes(part_name, lo, {w, d, h}, holes[:], 32, allocator)
		}
		if !bok {
			return wrap(fmt.tprintf("reverse-brep solid build failed: %s", berr), true, allocator)
		}
		defer brep.tbrep_destroy(&solid)
		step_txt, eok := brep.export_tbrep_solid_step(&solid, allocator)
		if !eok {
			return wrap("AP242 ADVANCED_FACE export failed", true, allocator)
		}
		defer delete(step_txt, allocator)
		werr, wok := brep.write_analytic_step_file(out_step, step_txt)
		if !wok { return wrap(werr, true, allocator) }
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		fmt.sbprintf(&sb, `"faces":%d,"holes":%d,"corner_r_mm":%.4f,"chamfer_mm":%.4f,"bytes":%d,"out_step":`,
			len(solid.faces), len(holes), corner.radius_mm if corner.detected else 0.0, chamfer.chamfer_mm if chamfer.detected else 0.0, len(step_txt))
		strings.write_string(&sb, json_quote(out_step, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_dfm_v2": {
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		p_str := get_str_arg(args, "process", "printing")
		pk := dfm.Process.Printing
		switch p_str {
		case "printing": pk = .Printing
		case "molding":  pk = .Molding
		case "cnc":      pk = .CNC
		case "sheet":    pk = .Sheet
		case: return wrap(fmt.tprintf("unknown process '%s' (expected printing|molding|cnc|sheet)", p_str), true, allocator)
		}
		cfg := dfm.DEFAULT_V2_CONFIG
		tech_str := get_str_arg(args, "tech", "fdm")
		switch tech_str {
		case "fdm": cfg.tech = .FDM
		case "sla": cfg.tech = .SLA
		case "sls": cfg.tech = .SLS
		case "mjf": cfg.tech = .MJF
		case "pbf": cfg.tech = .PBF
		case: return wrap(fmt.tprintf("unknown tech '%s' (expected fdm|sla|sls|mjf|pbf)", tech_str), true, allocator)
		}
		cfg.resin = get_str_arg(args, "resin", "")
		if len(cfg.resin) > 0 {
			if _, ok_r := dfm.dfm_lookup_resin(cfg.resin); !ok_r {
				return wrap(fmt.tprintf("unknown resin '%s' (expected abs|pom|pmma|lcp|nylon|nylon_gf|pc|pbt|petg|pe|hdpe|ldpe|pp|ps|pps|tpu|pu|lft or alias)", cfg.resin), true, allocator)
			}
		}
		cav_req := get_f64_arg(args, "cavities", f64(cfg.cavities))
		if !f64_is_finite(cav_req) || cav_req != math.floor(cav_req) || cav_req < 1 || cav_req > 1_000_000 {
			return wrap(fmt.tprintf("invalid cavities %g (must be a finite integer in 1..1000000)", cav_req), true, allocator)
		}
		cfg.cavities = int(cav_req)
		nozzle_req := get_f64_arg(args, "nozzle_mm", cfg.nozzle_mm)
		if !f64_is_finite(nozzle_req) || !(nozzle_req > 0) {
			return wrap(fmt.tprintf("invalid nozzle_mm %g (must be finite and > 0 mm)", nozzle_req), true, allocator)
		}
		cfg.nozzle_mm = nozzle_req

		m, load_msg, load_ok := load_mesh_any(path, context.temp_allocator, true)
		if !load_ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		b := mesh.bvh_build(&m, context.temp_allocator)
		defer mesh.bvh_destroy(&b)
		thick := dfm.sample_wall_thickness_stats(&m, &b, dfm.DEFAULT_CONFIG.max_thickness_rays, context.temp_allocator)
		defer delete(thick.samples, context.temp_allocator)
		v1_report, v1 := dfm.check_v1_metrics(&m, &b, pk, dfm.DEFAULT_CONFIG, dfm.DEFAULT_V1_CONFIG, context.allocator)
		defer dfm.destroy_v1_report(&v1_report)
		v2 := dfm.check_v2(&m, &b, pk, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&v2)

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"ok":`)
		strings.write_string(&sb, "true" if v2.ok else "false")
		strings.write_string(&sb, `,"process":`)
		strings.write_string(&sb, json_quote(p_str, allocator))
		fmt.sbprintf(&sb, `,"tri_count":%d,"volume_mm3":`, v2.tri_count)
		strings.write_string(&sb, json_f64_3(v2.volume_mm3, allocator))
		strings.write_string(&sb, `,"wall_transition_ratio":`)
		strings.write_string(&sb, json_f64_3(v2.wall_transition_ratio, allocator))
		strings.write_string(&sb, `,"warp_diag_xy_mm":`)
		strings.write_string(&sb, json_f64_3(v2.warp_diag_xy_mm, allocator))
		strings.write_string(&sb, `,"est_clamp_tons":`)
		strings.write_string(&sb, json_f64_3(v2.est_clamp_tons, allocator))
		strings.write_string(&sb, `,"est_clamp_kn":`)
		strings.write_string(&sb, json_f64_3(v2.est_clamp_kn, allocator))
		fmt.sbprintf(&sb, `,"cnc_setups_needed":%d,"cnc_unreachable_area_mm2":`, v2.cnc_setups_needed)
		strings.write_string(&sb, json_f64_3(v2.cnc_unreachable_area_mm2, allocator))
		fmt.sbprintf(&sb, `,"pull_axis_index":%d,"best_undercut_area_mm2":`, v2.pull.best_axis_index)
		strings.write_string(&sb, json_f64_3(v2.pull.best_undercut_area_mm2, allocator))
		strings.write_string(&sb, `,"findings":[`)
		for f, i in v2.findings {
			if i > 0 { strings.write_byte(&sb, ',') }
			sev := "info"
			switch f.severity {
			case .Info:    sev = "info"
			case .Warning: sev = "warning"
			case .Error:   sev = "error"
			}
			strings.write_byte(&sb, '{')
			strings.write_string(&sb, `"severity":`)
			strings.write_string(&sb, json_quote(sev, allocator))
			strings.write_string(&sb, `,"code":`)
			strings.write_string(&sb, json_quote(f.code, allocator))
			strings.write_string(&sb, `,"measured":`)
			strings.write_string(&sb, json_f64_3(f.measured, allocator))
			strings.write_string(&sb, `,"limit":`)
			strings.write_string(&sb, json_f64_3(f.limit, allocator))
			strings.write_string(&sb, `,"message":`)
			strings.write_string(&sb, json_quote(f.message, allocator))
			strings.write_byte(&sb, '}')
		}
		strings.write_string(&sb, `]`)
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	}

	case "cad_dfm_matrix": {
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		cfg := dfm.DEFAULT_V2_CONFIG
		tech_str := get_str_arg(args, "tech", "fdm")
		switch tech_str {
		case "fdm": cfg.tech = .FDM
		case "sla": cfg.tech = .SLA
		case "sls": cfg.tech = .SLS
		case "mjf": cfg.tech = .MJF
		case "pbf": cfg.tech = .PBF
		case: return wrap(fmt.tprintf("unknown tech '%s' (expected fdm|sla|sls|mjf|pbf)", tech_str), true, allocator)
		}
		cfg.resin = get_str_arg(args, "resin", "")
		if len(cfg.resin) > 0 {
			if _, ok_r := dfm.dfm_lookup_resin(cfg.resin); !ok_r {
				return wrap(fmt.tprintf("unknown resin '%s' (expected abs|pom|pmma|lcp|nylon|nylon_gf|pc|pbt|petg|pe|hdpe|ldpe|pp|ps|pps|tpu|pu|lft or alias)", cfg.resin), true, allocator)
			}
		}
		cav_req := get_f64_arg(args, "cavities", f64(cfg.cavities))
		if !f64_is_finite(cav_req) || cav_req != math.floor(cav_req) || cav_req < 1 || cav_req > 1_000_000 {
			return wrap(fmt.tprintf("invalid cavities %g (must be a finite integer in 1..1000000)", cav_req), true, allocator)
		}
		cfg.cavities = int(cav_req)
		nozzle_req := get_f64_arg(args, "nozzle_mm", cfg.nozzle_mm)
		if !f64_is_finite(nozzle_req) || !(nozzle_req > 0) {
			return wrap(fmt.tprintf("invalid nozzle_mm %g (must be finite and > 0 mm)", nozzle_req), true, allocator)
		}
		cfg.nozzle_mm = nozzle_req

		m, load_msg, load_ok := load_mesh_any(path, context.temp_allocator, true)
		if !load_ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		b := mesh.bvh_build(&m, context.temp_allocator)
		defer mesh.bvh_destroy(&b)
		thick := dfm.sample_wall_thickness_stats(&m, &b, dfm.DEFAULT_CONFIG.max_thickness_rays, context.temp_allocator)
		defer delete(thick.samples, context.temp_allocator)
		v1_report, v1 := dfm.check_v1_metrics(&m, &b, .Printing, dfm.DEFAULT_CONFIG, dfm.DEFAULT_V1_CONFIG, context.allocator)
		defer dfm.destroy_v1_report(&v1_report)
		rcnc := dfm.check_v2(&m, &b, .CNC, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&rcnc)
		rsheet := dfm.check_v2(&m, &b, .Sheet, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&rsheet)
		rmolding := dfm.check_v2(&m, &b, .Molding, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&rmolding)
		rprint := dfm.check_v2(&m, &b, .Printing, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&rprint)
		all_ok := rcnc.ok && rsheet.ok && rmolding.ok && rprint.ok

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		fmt.sbprintf(&sb, `,"tri_count":%d,"volume_mm3":`, rcnc.tri_count)
		strings.write_string(&sb, json_f64_3(rcnc.volume_mm3, allocator))
		strings.write_string(&sb, `,"all_ok":`)
		strings.write_string(&sb, "true" if all_ok else "false")
		strings.write_string(&sb, `,"results":{`)

		strings.write_string(&sb, `"cnc":{"ok":`)
		strings.write_string(&sb, "true" if rcnc.ok else "false")
		strings.write_byte(&sb, ',')
		dfm_matrix_write_counts(&sb, rcnc.findings)
		fmt.sbprintf(&sb, `,"setups":%d,"unreachable_area_mm2":`, rcnc.cnc_setups_needed)
		strings.write_string(&sb, json_f64_3(rcnc.cnc_unreachable_area_mm2, allocator))
		strings.write_byte(&sb, '}')

		strings.write_string(&sb, `,"sheet":{"ok":`)
		strings.write_string(&sb, "true" if rsheet.ok else "false")
		strings.write_byte(&sb, ',')
		dfm_matrix_write_counts(&sb, rsheet.findings)
		strings.write_byte(&sb, '}')

		strings.write_string(&sb, `,"molding":{"ok":`)
		strings.write_string(&sb, "true" if rmolding.ok else "false")
		strings.write_byte(&sb, ',')
		dfm_matrix_write_counts(&sb, rmolding.findings)
		strings.write_string(&sb, `,"clamp_tons":`)
		strings.write_string(&sb, json_f64_3(rmolding.est_clamp_tons, allocator))
		strings.write_string(&sb, `,"clamp_kn":`)
		strings.write_string(&sb, json_f64_3(rmolding.est_clamp_kn, allocator))
		fmt.sbprintf(&sb, `,"pull_axis_index":%d,"undercut_mm2":`, rmolding.pull.best_axis_index)
		strings.write_string(&sb, json_f64_3(rmolding.pull.best_undercut_area_mm2, allocator))
		strings.write_byte(&sb, '}')

		strings.write_string(&sb, `,"printing":{"ok":`)
		strings.write_string(&sb, "true" if rprint.ok else "false")
		strings.write_byte(&sb, ',')
		dfm_matrix_write_counts(&sb, rprint.findings)
		strings.write_string(&sb, `,"warp_diag_xy_mm":`)
		strings.write_string(&sb, json_f64_3(rprint.warp_diag_xy_mm, allocator))
		strings.write_byte(&sb, '}')

		strings.write_string(&sb, `}}`)
		return wrap(strings.to_string(sb), false, allocator)
	}

	case "cad_dfm_v2_scorecard_svg": {
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		out_svg := get_str_arg(args, "out_svg")
		if len(out_svg) > 0 {
			if !strings.has_suffix(strings.to_lower(out_svg, context.temp_allocator), ".svg") {
				return wrap(fmt.tprintf("out_svg must end in .svg, got '%s'", out_svg), true, allocator)
			}
			if tool_same_path(path, out_svg) {
				return wrap(tool_overwrite_msg("path", path, "out_svg", allocator), true, allocator)
			}
		}
		cfg := dfm.DEFAULT_V2_CONFIG
		tech_str := get_str_arg(args, "tech", "fdm")
		switch tech_str {
		case "fdm": cfg.tech = .FDM
		case "sla": cfg.tech = .SLA
		case "sls": cfg.tech = .SLS
		case "mjf": cfg.tech = .MJF
		case "pbf": cfg.tech = .PBF
		case: return wrap(fmt.tprintf("unknown tech '%s' (expected fdm|sla|sls|mjf|pbf)", tech_str), true, allocator)
		}
		cfg.resin = get_str_arg(args, "resin", "")
		if len(cfg.resin) > 0 {
			if _, ok_r := dfm.dfm_lookup_resin(cfg.resin); !ok_r {
				return wrap(fmt.tprintf("unknown resin '%s' (expected abs|pom|pmma|lcp|nylon|nylon_gf|pc|pbt|petg|pe|hdpe|ldpe|pp|ps|pps|tpu|pu|lft or alias)", cfg.resin), true, allocator)
			}
		}
		cav_req := get_f64_arg(args, "cavities", f64(cfg.cavities))
		if !f64_is_finite(cav_req) || cav_req != math.floor(cav_req) || cav_req < 1 || cav_req > 1_000_000 {
			return wrap(fmt.tprintf("invalid cavities %g (must be a finite integer in 1..1000000)", cav_req), true, allocator)
		}
		cfg.cavities = int(cav_req)
		nozzle_req := get_f64_arg(args, "nozzle_mm", cfg.nozzle_mm)
		if !f64_is_finite(nozzle_req) || !(nozzle_req > 0) {
			return wrap(fmt.tprintf("invalid nozzle_mm %g (must be finite and > 0 mm)", nozzle_req), true, allocator)
		}
		cfg.nozzle_mm = nozzle_req

		m, load_msg, load_ok := load_mesh_any(path, context.temp_allocator, true)
		if !load_ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		b := mesh.bvh_build(&m, context.temp_allocator)
		defer mesh.bvh_destroy(&b)
		thick := dfm.sample_wall_thickness_stats(&m, &b, dfm.DEFAULT_CONFIG.max_thickness_rays, context.temp_allocator)
		defer delete(thick.samples, context.temp_allocator)
		v1_report, v1 := dfm.check_v1_metrics(&m, &b, .Printing, dfm.DEFAULT_CONFIG, dfm.DEFAULT_V1_CONFIG, context.allocator)
		defer dfm.destroy_v1_report(&v1_report)
		rcnc := dfm.check_v2(&m, &b, .CNC, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&rcnc)
		rsheet := dfm.check_v2(&m, &b, .Sheet, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&rsheet)
		rmolding := dfm.check_v2(&m, &b, .Molding, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&rmolding)
		rprint := dfm.check_v2(&m, &b, .Printing, thick, v1, cfg, context.allocator)
		defer dfm.v2_report_destroy(&rprint)
		all_ok := rcnc.ok && rsheet.ok && rmolding.ok && rprint.ok

		part_name := get_str_arg(args, "part_name", "")
		if len(part_name) == 0 {
			_, base := os.split_path(path)
			part_name = base
		}
		axis_names := [6]string{"+X", "-X", "+Y", "-Y", "+Z", "-Z"}
		axis_idx := rmolding.pull.best_axis_index
		if axis_idx < 0 || axis_idx > 5 { axis_idx = 0 }
		sheet_metric := "THICK n/a"
		if len(thick.samples) > 0 {
			sheet_metric = fmt.tprintf("THICK %.2f mm", f64(thick.med_mm))
		}

		cnc_codes: [4]string
		sheet_codes: [4]string
		molding_codes: [4]string
		printing_codes: [4]string
		sc := render.DFM_V2_Scorecard_Input{
			part_name  = part_name,
			resin      = cfg.resin,
			tech       = tech_str,
			tri_count  = rcnc.tri_count,
			volume_mm3 = rcnc.volume_mm3,
			cnc = dfm_v2_summary(&rcnc, "CNC", fmt.tprintf("SETUPS %d", rcnc.cnc_setups_needed), cnc_codes[:]),
			sheet = dfm_v2_summary(&rsheet, "SHEET", sheet_metric, sheet_codes[:]),
			molding = dfm_v2_summary(&rmolding, "MOLDING",
				fmt.tprintf("CLAMP %.1f t (%s)", rmolding.est_clamp_tons, axis_names[axis_idx]), molding_codes[:]),
			printing = dfm_v2_summary(&rprint, "PRINTING",
				fmt.tprintf("WARP %.1f mm", rprint.warp_diag_xy_mm), printing_codes[:]),
		}
		svg := render.render_dfm_v2_scorecard_svg(sc, allocator)

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		fmt.sbprintf(&sb, `"bytes":%d,"all_ok":`, len(svg))
		strings.write_string(&sb, "true" if all_ok else "false")
		if len(out_svg) > 0 {
			if werr := os.write_entire_file_from_string(out_svg, svg); werr != nil {
				return wrap(fmt.tprintf("DFM v2 scorecard SVG write failed: '%s' -> '%s': %v", path, out_svg, werr), true, allocator)
			}
			strings.write_string(&sb, `,"out_svg":`)
			strings.write_string(&sb, json_quote(out_svg, allocator))
		} else {
			strings.write_string(&sb, `,"out_svg":"","svg":`)
			strings.write_string(&sb, json_quote(svg, allocator))
		}
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	}

	case "cad_optimal_pull_axis": {
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		max_rays_req := get_f64_arg(args, "max_rays", 512.0)
		if !f64_is_finite(max_rays_req) || max_rays_req != math.floor(max_rays_req) || max_rays_req < 1 || max_rays_req > 1_000_000 {
			return wrap(fmt.tprintf("invalid max_rays %g (must be a finite integer in 1..1000000)", max_rays_req), true, allocator)
		}
		m, load_msg, load_ok := load_mesh_any(path, context.temp_allocator, true)
		if !load_ok { return wrap(load_msg, true, allocator) }
		defer mesh.mesh_destroy(&m)
		b := mesh.bvh_build(&m, context.temp_allocator)
		defer mesh.bvh_destroy(&b)
		res := dfm.dfm_optimal_pull_axis(&m, &b, int(max_rays_req))

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		fmt.sbprintf(&sb, `"best_axis_index":%d,"best_axis":[`, res.best_axis_index)
		for i in 0 ..< 3 {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, json_f64_3(res.best_axis[i], allocator))
		}
		strings.write_string(&sb, `],"best_undercut_area_mm2":`)
		strings.write_string(&sb, json_f64_3(res.best_undercut_area_mm2, allocator))
		strings.write_string(&sb, `,"best_projected_area_mm2":`)
		strings.write_string(&sb, json_f64_3(res.best_projected_area_mm2, allocator))
		strings.write_string(&sb, `,"undercut_area_mm2":[`)
		for i in 0 ..< 6 {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_string(&sb, json_f64_3(res.undercut_area_mm2[i], allocator))
		}
		strings.write_string(&sb, `]`)
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	}

	case "cad_export_mech_step": {
		shape := get_str_arg(args, "shape")
		if len(shape) == 0 { return wrap("missing required parameter 'shape'", true, allocator) }
		part_name := get_str_arg(args, "name")
		if len(part_name) == 0 { part_name = "hw_cad_mech" }
		out_step := get_str_arg(args, "out_step")
		solid: brep.TBRep_Solid
		ok := false
		switch shape {
		case "tube":
			solid, ok = brep.tbrep_make_tube(part_name, {0, 0, 0},
				get_f64_arg(args, "outer_r", 0),
				get_f64_arg(args, "inner_r", 0),
				get_f64_arg(args, "h", 0),
				32, allocator)
		case "flange-bushing":
			solid, ok = brep.tbrep_make_flange_bushing(part_name, {0, 0, 0},
				get_f64_arg(args, "flange_r", 0),
				get_f64_arg(args, "boss_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "flange_h", 0),
				get_f64_arg(args, "boss_h", 0),
				32, allocator)
		case "l-bracket":
			solid, ok = brep.tbrep_make_l_bracket(part_name, {0, 0, 0},
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "leg_x", 0),
				get_f64_arg(args, "leg_z", 0),
				get_f64_arg(args, "t", 0),
				allocator)
		case "u-channel":
			solid, ok = brep.tbrep_make_u_channel(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "height", 0),
				get_f64_arg(args, "t", 0),
				allocator)
		case "pocket-plate": {
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_pocket_plate(part_name, {0, 0, 0},
				{get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)},
				{get_f64_arg(args, "px", 0), get_f64_arg(args, "py", 0)},
				{get_f64_arg(args, "pw", 0), get_f64_arg(args, "pd", 0)},
				get_f64_arg(args, "pdepth", 0),
				allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "counterbore-plate": {
			cbores := [1]brep.TBRep_Counterbore{{
				center = {get_f64_arg(args, "hole_x", 0), get_f64_arg(args, "hole_y", 0)},
				hole_r = get_f64_arg(args, "hole_r", 0),
				cb_r = get_f64_arg(args, "cb_r", 0),
				cb_depth = get_f64_arg(args, "cb_depth", 0),
			}}
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_counterbore_plate(part_name, {0, 0, 0},
				{get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)},
				cbores[:], 32, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "tslot-plate":
			solid, ok = brep.tbrep_make_tslot_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "height", 0),
				get_f64_arg(args, "mouth_w", 0),
				get_f64_arg(args, "neck_h", 0),
				get_f64_arg(args, "slot_w", 0),
				get_f64_arg(args, "slot_h", 0),
				allocator)
		case "stair-block": {
			steps_req := get_f64_arg(args, "steps", 0)
			if !f64_is_finite(steps_req) || steps_req != math.floor(steps_req) {
				return wrap(fmt.tprintf("invalid steps %g (must be a finite integer)", steps_req), true, allocator)
			}
			solid, ok = brep.tbrep_make_stair_block(part_name, {0, 0, 0},
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "run_x", 0),
				get_f64_arg(args, "rise_z", 0),
				int(steps_req),
				allocator)
		}
		case "dovetail-plate":
			solid, ok = brep.tbrep_make_dovetail_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "height", 0),
				get_f64_arg(args, "top_w", 0),
				get_f64_arg(args, "bot_w", 0),
				get_f64_arg(args, "slot_depth", 0),
				allocator)
		case "rib-plate":
			solid, ok = brep.tbrep_make_rib_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "base_h", 0),
				get_f64_arg(args, "rib_t", 0),
				get_f64_arg(args, "rib_h", 0),
				allocator)
		case "rect-tube":
			solid, ok = brep.tbrep_make_rect_tube(part_name, {0, 0, 0},
				get_f64_arg(args, "sx", 0),
				get_f64_arg(args, "sy", 0),
				get_f64_arg(args, "sz", 0),
				get_f64_arg(args, "wall", 0),
				allocator)
		case "hex-prism":
			solid, ok = brep.tbrep_make_hex_prism(part_name, {0, 0}, 0,
				get_f64_arg(args, "across_flats", 0),
				get_f64_arg(args, "h", 0),
				allocator)
		case "hex-standoff":
			solid, ok = brep.tbrep_make_hex_standoff(part_name, {0, 0}, 0,
				get_f64_arg(args, "across_flats", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "h", 0),
				32, allocator)
		case "stepped-shaft":
			solid, ok = brep.tbrep_make_stepped_shaft(part_name, {0, 0, 0},
				get_f64_arg(args, "r1", 0),
				get_f64_arg(args, "h1", 0),
				get_f64_arg(args, "r2", 0),
				get_f64_arg(args, "h2", 0),
				get_f64_arg(args, "r3", 0),
				get_f64_arg(args, "h3", 0),
				32, allocator)
		case "slotted-plate":
			solid, ok = brep.tbrep_make_slotted_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "sx", 0),
				get_f64_arg(args, "sy", 0),
				get_f64_arg(args, "sz", 0),
				get_f64_arg(args, "slot_x", 0),
				get_f64_arg(args, "slot_y", 0),
				get_f64_arg(args, "slot_w", 0),
				get_f64_arg(args, "slot_d", 0),
				allocator)
		case "c-channel":
			solid, ok = brep.tbrep_make_c_channel(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "height", 0),
				get_f64_arg(args, "lip", 0),
				get_f64_arg(args, "t", 0),
				allocator)
		case "angle-gusset":
			solid, ok = brep.tbrep_make_angle_gusset(part_name, {0, 0, 0},
				get_f64_arg(args, "thickness", 0),
				get_f64_arg(args, "leg_x", 0),
				get_f64_arg(args, "leg_z", 0),
				allocator)
		case "hollow-sphere":
			solid, ok = brep.tbrep_make_hollow_sphere(part_name, {0, 0, 0},
				get_f64_arg(args, "outer_r", 0),
				get_f64_arg(args, "inner_r", 0),
				allocator)
		case "multi-slot-plate": {
			count_req := get_f64_arg(args, "slot_count", 0)
			if !f64_is_finite(count_req) || count_req != math.floor(count_req) || count_req < 0 || count_req > 16 {
				return wrap(fmt.tprintf("invalid slot_count %g (must be a finite integer in 0..16)", count_req), true, allocator)
			}
			n := int(count_req)
			sx := get_f64_arg(args, "sx", 0)
			sy := get_f64_arg(args, "sy", 0)
			sz := get_f64_arg(args, "sz", 0)
			slot_w := get_f64_arg(args, "slot_w", 0)
			slot_d := get_f64_arg(args, "slot_d", 0)
			if !f64_is_finite(sx) || !f64_is_finite(sy) || !f64_is_finite(sz) || !f64_is_finite(slot_w) || !f64_is_finite(slot_d) {
				return wrap(fmt.tprintf(
					"invalid multi-slot-plate sizes (sx=%g, sy=%g, sz=%g, slot_w=%g, slot_d=%g must all be finite)",
					sx, sy, sz, slot_w, slot_d), true, allocator)
			}
			if n > 0 && !(sx > 0 && sy > 0 && sz > 0 && slot_w > 0 && slot_d > 0 && slot_d < sy) {
				return wrap(fmt.tprintf(
					"invalid multi-slot-plate sizes (sx=%g, sy=%g, sz=%g, slot_w=%g, slot_d=%g must be positive with slot_d < sy)",
					sx, sy, sz, slot_w, slot_d), true, allocator)
			}
			slots := make([]brep.TBRep_Slot, n, context.temp_allocator)
			if n > 0 {
				margin := (sx - f64(n) * slot_w) / f64(n + 1)
				slot_y := (sy - slot_d) * 0.5
				for i in 0 ..< n {
					slots[i] = brep.TBRep_Slot{
						x = margin + f64(i) * (slot_w + margin),
						y = slot_y,
						w = slot_w,
						d = slot_d,
					}
				}
			}
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_multi_slot_plate(part_name, {0, 0, 0}, sx, sy, sz, slots, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "bolt-circle-plate": {
			count_req := get_f64_arg(args, "bolt_count", 0)
			if !f64_is_finite(count_req) || count_req != math.floor(count_req) || count_req < 0 || count_req > 64 {
				return wrap(fmt.tprintf("invalid bolt_count %g (must be a finite integer in 0..64)", count_req), true, allocator)
			}
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_bolt_circle_plate(part_name, {0, 0, 0},
				{get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)},
				int(count_req),
				get_f64_arg(args, "pcd_r", 0),
				get_f64_arg(args, "bolt_r", 0),
				get_f64_arg(args, "center_bore_r", 0),
				32, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "mounting-plate": {
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_mounting_plate(part_name, {0, 0, 0},
				{get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)},
				get_f64_arg(args, "inset", 0),
				get_f64_arg(args, "corner_r", 0),
				get_f64_arg(args, "center_bore_r", 0),
				32, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "pipe-flange": {
			count_req := get_f64_arg(args, "bolt_count", 0)
			if !f64_is_finite(count_req) || count_req != math.floor(count_req) || count_req < 0 || count_req > 64 {
				return wrap(fmt.tprintf("invalid bolt_count %g (must be a finite integer in 0..64)", count_req), true, allocator)
			}
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_pipe_flange(part_name, {0, 0, 0},
				get_f64_arg(args, "outer_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "thickness", 0),
				int(count_req),
				get_f64_arg(args, "pcd_r", 0),
				get_f64_arg(args, "bolt_r", 0),
				32, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "bolted-flange-hub": {
			count_req := get_f64_arg(args, "bolt_count", 0)
			if !f64_is_finite(count_req) || count_req != math.floor(count_req) || count_req < 0 || count_req > 64 {
				return wrap(fmt.tprintf("invalid bolt_count %g (must be a finite integer in 0..64)", count_req), true, allocator)
			}
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_bolted_flange_hub(part_name, {0, 0, 0},
				get_f64_arg(args, "flange_r", 0),
				get_f64_arg(args, "hub_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "flange_h", 0),
				get_f64_arg(args, "hub_h", 0),
				int(count_req),
				get_f64_arg(args, "pcd_r", 0),
				get_f64_arg(args, "bolt_r", 0),
				32, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "bearing-housing": {
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_bearing_housing(part_name, {0, 0, 0},
				get_f64_arg(args, "outer_r", 0),
				get_f64_arg(args, "seat_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "seat_depth", 0),
				get_f64_arg(args, "web_h", 0),
				32, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "flange-spool": {
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_flange_spool(part_name, {0, 0, 0},
				get_f64_arg(args, "flange_r", 0),
				get_f64_arg(args, "barrel_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "flange_h", 0),
				get_f64_arg(args, "barrel_h", 0),
				32, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "u-clevis": {
			make_err := ""
			solid, make_err, ok = brep.tbrep_make_clevis(part_name, {0, 0, 0},
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "depth", 0),
				get_f64_arg(args, "base_h", 0),
				get_f64_arg(args, "ear_h", 0),
				get_f64_arg(args, "wall_t", 0),
				get_f64_arg(args, "pin_r", 0),
				32, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case:
			return wrap(fmt.tprintf("unknown mechanical shape '%s' (expected tube|flange-bushing|l-bracket|u-channel|pocket-plate|counterbore-plate|tslot-plate|stair-block|dovetail-plate|rib-plate|rect-tube|hex-prism|hex-standoff|stepped-shaft|slotted-plate|c-channel|angle-gusset|hollow-sphere|multi-slot-plate|bolt-circle-plate|mounting-plate|pipe-flange|bolted-flange-hub|bearing-housing|flange-spool|u-clevis)", shape), true, allocator)
		}
		if !ok {
			return wrap(fmt.tprintf("invalid geometry parameters for mechanical shape '%s'", shape), true, allocator)
		}
		defer brep.tbrep_destroy(&solid)
		step_txt, eok := brep.export_tbrep_solid_step(&solid, allocator)
		if !eok {
			return wrap(fmt.tprintf("AP242 ADVANCED_FACE export failed for mechanical shape '%s'", shape), true, allocator)
		}
		defer delete(step_txt, allocator)
		if len(out_step) > 0 {
			werr, wok := brep.write_analytic_step_file(out_step, step_txt)
			if !wok { return wrap(werr, true, allocator) }
		}
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"shape":`)
		strings.write_string(&sb, json_quote(shape, allocator))
		fmt.sbprintf(&sb, `,"bytes":%d,"advanced_face_count":%d,"out_step":`,
			len(step_txt), len(solid.faces))
		strings.write_string(&sb, json_quote(out_step, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	}

	case "cad_tbrep_euler_check": {
		shape := get_str_arg(args, "shape")
		if len(shape) == 0 { return wrap("missing required parameter 'shape'", true, allocator) }
		grid_req := get_f64_arg(args, "grid_res", 32.0)
		if !f64_is_finite(grid_req) || grid_req != math.floor(grid_req) || grid_req < 4 || grid_req > 256 {
			return wrap(fmt.tprintf("invalid grid_res %g (must be a finite integer in 4..256)", grid_req), true, allocator)
		}
		segs := int(grid_req)
		part_name := get_str_arg(args, "name")
		if len(part_name) == 0 { part_name = "hw_cad_euler" }
		solid: brep.TBRep_Solid
		ok := false
		make_err := ""
		switch shape {
		case "box":
			solid, ok = brep.tbrep_make_box(part_name, {0, 0, 0},
				[3]f64{get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)},
				allocator)
		case "cylinder":
			solid, ok = brep.tbrep_make_cylinder(part_name, {0, 0, 0},
				get_f64_arg(args, "r", 0),
				get_f64_arg(args, "h", 0),
				segs, allocator)
		case "tube":
			solid, ok = brep.tbrep_make_tube(part_name, {0, 0, 0},
				get_f64_arg(args, "outer_r", 0),
				get_f64_arg(args, "inner_r", 0),
				get_f64_arg(args, "h", 0),
				segs, allocator)
		case "flange-bushing":
			solid, ok = brep.tbrep_make_flange_bushing(part_name, {0, 0, 0},
				get_f64_arg(args, "flange_r", 0),
				get_f64_arg(args, "boss_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "flange_h", 0),
				get_f64_arg(args, "boss_h", 0),
				segs, allocator)
		case "l-bracket":
			solid, ok = brep.tbrep_make_l_bracket(part_name, {0, 0, 0},
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "leg_x", 0),
				get_f64_arg(args, "leg_z", 0),
				get_f64_arg(args, "t", 0),
				allocator)
		case "u-channel":
			solid, ok = brep.tbrep_make_u_channel(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "height", 0),
				get_f64_arg(args, "t", 0),
				allocator)
		case "pocket-plate":
			solid, make_err, ok = brep.tbrep_make_pocket_plate(part_name, {0, 0, 0},
				{get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)},
				{get_f64_arg(args, "px", 0), get_f64_arg(args, "py", 0)},
				{get_f64_arg(args, "pw", 0), get_f64_arg(args, "pd", 0)},
				get_f64_arg(args, "pdepth", 0),
				allocator)
		case "chamfered-plate":
			solid, ok = brep.tbrep_make_chamfered_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "sx", 0),
				get_f64_arg(args, "sy", 0),
				get_f64_arg(args, "sz", 0),
				get_f64_arg(args, "chamfer", 0),
				allocator)
		case "rounded-plate":
			solid, ok = brep.tbrep_make_rounded_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "sx", 0),
				get_f64_arg(args, "sy", 0),
				get_f64_arg(args, "sz", 0),
				get_f64_arg(args, "corner_r", 0),
				12, allocator)
		case "tslot-plate":
			solid, ok = brep.tbrep_make_tslot_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "height", 0),
				get_f64_arg(args, "mouth_w", 0),
				get_f64_arg(args, "neck_h", 0),
				get_f64_arg(args, "slot_w", 0),
				get_f64_arg(args, "slot_h", 0),
				allocator)
		case "stair-block": {
			steps_req := get_f64_arg(args, "steps", 0)
			if !f64_is_finite(steps_req) || steps_req != math.floor(steps_req) {
				return wrap(fmt.tprintf("invalid steps %g (must be a finite integer)", steps_req), true, allocator)
			}
			solid, ok = brep.tbrep_make_stair_block(part_name, {0, 0, 0},
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "run_x", 0),
				get_f64_arg(args, "rise_z", 0),
				int(steps_req),
				allocator)
		}
		case "dovetail-plate":
			solid, ok = brep.tbrep_make_dovetail_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "height", 0),
				get_f64_arg(args, "top_w", 0),
				get_f64_arg(args, "bot_w", 0),
				get_f64_arg(args, "slot_depth", 0),
				allocator)
		case "rib-plate":
			solid, ok = brep.tbrep_make_rib_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "base_h", 0),
				get_f64_arg(args, "rib_t", 0),
				get_f64_arg(args, "rib_h", 0),
				allocator)
		case "rect-tube":
			solid, ok = brep.tbrep_make_rect_tube(part_name, {0, 0, 0},
				get_f64_arg(args, "sx", 0),
				get_f64_arg(args, "sy", 0),
				get_f64_arg(args, "sz", 0),
				get_f64_arg(args, "wall", 0),
				allocator)
		case "hex-prism":
			solid, ok = brep.tbrep_make_hex_prism(part_name, {0, 0}, 0,
				get_f64_arg(args, "across_flats", 0),
				get_f64_arg(args, "h", 0),
				allocator)
		case "hex-standoff":
			solid, ok = brep.tbrep_make_hex_standoff(part_name, {0, 0}, 0,
				get_f64_arg(args, "across_flats", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "h", 0),
				segs, allocator)
		case "stepped-shaft":
			solid, ok = brep.tbrep_make_stepped_shaft(part_name, {0, 0, 0},
				get_f64_arg(args, "r1", 0),
				get_f64_arg(args, "h1", 0),
				get_f64_arg(args, "r2", 0),
				get_f64_arg(args, "h2", 0),
				get_f64_arg(args, "r3", 0),
				get_f64_arg(args, "h3", 0),
				segs, allocator)
		case "slotted-plate":
			solid, ok = brep.tbrep_make_slotted_plate(part_name, {0, 0, 0},
				get_f64_arg(args, "sx", 0),
				get_f64_arg(args, "sy", 0),
				get_f64_arg(args, "sz", 0),
				get_f64_arg(args, "slot_x", 0),
				get_f64_arg(args, "slot_y", 0),
				get_f64_arg(args, "slot_w", 0),
				get_f64_arg(args, "slot_d", 0),
				allocator)
		case "c-channel":
			solid, ok = brep.tbrep_make_c_channel(part_name, {0, 0, 0},
				get_f64_arg(args, "length", 0),
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "height", 0),
				get_f64_arg(args, "lip", 0),
				get_f64_arg(args, "t", 0),
				allocator)
		case "angle-gusset":
			solid, ok = brep.tbrep_make_angle_gusset(part_name, {0, 0, 0},
				get_f64_arg(args, "thickness", 0),
				get_f64_arg(args, "leg_x", 0),
				get_f64_arg(args, "leg_z", 0),
				allocator)
		case "hollow-sphere":
			solid, ok = brep.tbrep_make_hollow_sphere(part_name, {0, 0, 0},
				get_f64_arg(args, "outer_r", 0),
				get_f64_arg(args, "inner_r", 0),
				allocator)
		case "multi-slot-plate": {
			count_req := get_f64_arg(args, "slot_count", 0)
			if !f64_is_finite(count_req) || count_req != math.floor(count_req) || count_req < 0 || count_req > 16 {
				return wrap(fmt.tprintf("invalid slot_count %g (must be a finite integer in 0..16)", count_req), true, allocator)
			}
			n := int(count_req)
			sx := get_f64_arg(args, "sx", 0)
			sy := get_f64_arg(args, "sy", 0)
			sz := get_f64_arg(args, "sz", 0)
			slot_w := get_f64_arg(args, "slot_w", 0)
			slot_d := get_f64_arg(args, "slot_d", 0)
			if !f64_is_finite(sx) || !f64_is_finite(sy) || !f64_is_finite(sz) || !f64_is_finite(slot_w) || !f64_is_finite(slot_d) {
				return wrap(fmt.tprintf(
					"invalid multi-slot-plate sizes (sx=%g, sy=%g, sz=%g, slot_w=%g, slot_d=%g must all be finite)",
					sx, sy, sz, slot_w, slot_d), true, allocator)
			}
			if n > 0 && !(sx > 0 && sy > 0 && sz > 0 && slot_w > 0 && slot_d > 0 && slot_d < sy) {
				return wrap(fmt.tprintf(
					"invalid multi-slot-plate sizes (sx=%g, sy=%g, sz=%g, slot_w=%g, slot_d=%g must be positive with slot_d < sy)",
					sx, sy, sz, slot_w, slot_d), true, allocator)
			}
			slots := make([]brep.TBRep_Slot, n, context.temp_allocator)
			if n > 0 {
				margin := (sx - f64(n) * slot_w) / f64(n + 1)
				slot_y := (sy - slot_d) * 0.5
				for i in 0 ..< n {
					slots[i] = brep.TBRep_Slot{
						x = margin + f64(i) * (slot_w + margin),
						y = slot_y,
						w = slot_w,
						d = slot_d,
					}
				}
			}
			solid, make_err, ok = brep.tbrep_make_multi_slot_plate(part_name, {0, 0, 0}, sx, sy, sz, slots, allocator)
			if !ok && len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
		}
		case "bolt-circle-plate": {
			count_req := get_f64_arg(args, "bolt_count", 0)
			if !f64_is_finite(count_req) || count_req != math.floor(count_req) || count_req < 0 || count_req > 64 {
				return wrap(fmt.tprintf("invalid bolt_count %g (must be a finite integer in 0..64)", count_req), true, allocator)
			}
			solid, make_err, ok = brep.tbrep_make_bolt_circle_plate(part_name, {0, 0, 0},
				{get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)},
				int(count_req),
				get_f64_arg(args, "pcd_r", 0),
				get_f64_arg(args, "bolt_r", 0),
				get_f64_arg(args, "center_bore_r", 0),
				segs, allocator)
		}
		case "mounting-plate":
			solid, make_err, ok = brep.tbrep_make_mounting_plate(part_name, {0, 0, 0},
				{get_f64_arg(args, "sx", 0), get_f64_arg(args, "sy", 0), get_f64_arg(args, "sz", 0)},
				get_f64_arg(args, "inset", 0),
				get_f64_arg(args, "corner_r", 0),
				get_f64_arg(args, "center_bore_r", 0),
				segs, allocator)
		case "pipe-flange": {
			count_req := get_f64_arg(args, "bolt_count", 0)
			if !f64_is_finite(count_req) || count_req != math.floor(count_req) || count_req < 0 || count_req > 64 {
				return wrap(fmt.tprintf("invalid bolt_count %g (must be a finite integer in 0..64)", count_req), true, allocator)
			}
			solid, make_err, ok = brep.tbrep_make_pipe_flange(part_name, {0, 0, 0},
				get_f64_arg(args, "outer_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "thickness", 0),
				int(count_req),
				get_f64_arg(args, "pcd_r", 0),
				get_f64_arg(args, "bolt_r", 0),
				segs, allocator)
		}
		case "bolted-flange-hub": {
			count_req := get_f64_arg(args, "bolt_count", 0)
			if !f64_is_finite(count_req) || count_req != math.floor(count_req) || count_req < 0 || count_req > 64 {
				return wrap(fmt.tprintf("invalid bolt_count %g (must be a finite integer in 0..64)", count_req), true, allocator)
			}
			solid, make_err, ok = brep.tbrep_make_bolted_flange_hub(part_name, {0, 0, 0},
				get_f64_arg(args, "flange_r", 0),
				get_f64_arg(args, "hub_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "flange_h", 0),
				get_f64_arg(args, "hub_h", 0),
				int(count_req),
				get_f64_arg(args, "pcd_r", 0),
				get_f64_arg(args, "bolt_r", 0),
				segs, allocator)
		}
		case "bearing-housing":
			solid, make_err, ok = brep.tbrep_make_bearing_housing(part_name, {0, 0, 0},
				get_f64_arg(args, "outer_r", 0),
				get_f64_arg(args, "seat_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "seat_depth", 0),
				get_f64_arg(args, "web_h", 0),
				segs, allocator)
		case "flange-spool":
			solid, make_err, ok = brep.tbrep_make_flange_spool(part_name, {0, 0, 0},
				get_f64_arg(args, "flange_r", 0),
				get_f64_arg(args, "barrel_r", 0),
				get_f64_arg(args, "bore_r", 0),
				get_f64_arg(args, "flange_h", 0),
				get_f64_arg(args, "barrel_h", 0),
				segs, allocator)
		case "u-clevis":
			solid, make_err, ok = brep.tbrep_make_clevis(part_name, {0, 0, 0},
				get_f64_arg(args, "width", 0),
				get_f64_arg(args, "depth", 0),
				get_f64_arg(args, "base_h", 0),
				get_f64_arg(args, "ear_h", 0),
				get_f64_arg(args, "wall_t", 0),
				get_f64_arg(args, "pin_r", 0),
				segs, allocator)
		case:
			return wrap(fmt.tprintf("unknown shape '%s' (expected box|cylinder|tube|flange-bushing|l-bracket|u-channel|pocket-plate|chamfered-plate|rounded-plate|tslot-plate|stair-block|dovetail-plate|rib-plate|rect-tube|hex-prism|hex-standoff|stepped-shaft|slotted-plate|c-channel|angle-gusset|hollow-sphere|multi-slot-plate|bolt-circle-plate|mounting-plate|pipe-flange|bolted-flange-hub|bearing-housing|flange-spool|u-clevis)", shape), true, allocator)
		}
		if !ok {
			if len(make_err) > 0 {
				return wrap(fmt.tprintf("%s: %s", shape, make_err), true, allocator)
			}
			return wrap(fmt.tprintf("invalid geometry parameters for shape '%s'", shape), true, allocator)
		}
		defer brep.tbrep_destroy(&solid)
		summary := brep.tbrep_euler_check(&solid, int(grid_req), 1e-4, allocator)
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"shape":`)
		strings.write_string(&sb, json_quote(shape, allocator))
		fmt.sbprintf(&sb, `,"vertices":%d,"edges":%d,"faces":%d,"euler_chi":%d,"genus":%d,"valid":`,
			summary.vertices, summary.edges, summary.faces, summary.euler_chi, summary.genus)
		strings.write_string(&sb, "true" if summary.valid else "false")
		strings.write_string(&sb, `,"message":`)
		strings.write_string(&sb, json_quote(summary.message, allocator))
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	}

	case "cad_brep_dfm": {
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".step") && !strings.has_suffix(lower, ".stp") {
			return wrap("cad_brep_dfm expects a .step or .stp file", true, allocator)
		}
		pull := [3]f64{0, 0, 1}
		if pv, has_pull := args["pull_axis"]; has_pull {
			arr, arr_ok := pv.(json.Array)
			if !arr_ok || len(arr) != 3 {
				return wrap("pull_axis must be an array of 3 finite numbers with non-zero length", true, allocator)
			}
			for i in 0 ..< 3 {
				v, v_ok := mcp_num_value(arr[i])
				if !v_ok || !f64_is_finite(v) {
					return wrap("pull_axis must be an array of 3 finite numbers with non-zero length", true, allocator)
				}
				pull[i] = v
			}
			if pull[0] * pull[0] + pull[1] * pull[1] + pull[2] * pull[2] <= 1e-24 {
				return wrap("pull_axis must be an array of 3 finite numbers with non-zero length", true, allocator)
			}
		}
		raw, rmsg := tool_file_read(path, allocator)
		if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
		defer delete(raw, allocator)
		f: p21.File
		perr := p21.parse(raw, &f, allocator)
		defer p21.file_destroy(&f)
		if perr.message != "" {
			return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
		}
		rep := brep.analyze_step_brep_dfm(&f, pull, allocator)
		defer brep.brep_dfm_report_destroy(&rep)
		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		strings.write_string(&sb, `,"ok":`)
		strings.write_string(&sb, "true" if rep.ok else "false")
		fmt.sbprintf(&sb, `,"pull_axis":[%.4f,%.4f,%.4f]`, pull[0], pull[1], pull[2])
		fmt.sbprintf(&sb, `,"faces_total":%d,"faces_plane":%d,"faces_cyl":%d,"faces_cone":%d,"faces_sphere":%d,"faces_torus":%d,"faces_bspline":%d,"faces_swept":%d,"bspline_ratio":%.4f`,
			rep.faces_total, rep.faces_plane, rep.faces_cyl, rep.faces_cone, rep.faces_sphere, rep.faces_torus, rep.faces_bspline, rep.faces_swept, rep.bspline_ratio)
		fmt.sbprintf(&sb, `,"best_pull_axis":[%.4f,%.4f,%.4f],"best_zero_draft_planes":%d`,
			rep.best_pull_axis.x, rep.best_pull_axis.y, rep.best_pull_axis.z, rep.best_zero_draft_planes)
		fmt.sbprintf(&sb, `,"hole_count":%d,"min_hole_diam_mm":%.4f,"max_hole_diam_mm":%.4f,"deep_hole_count":%d,"max_hole_ld_ratio":%.4f,"min_fillet_r_mm":%.4f`,
			rep.hole_count, rep.min_hole_diam_mm, rep.max_hole_diam_mm, rep.deep_hole_count, rep.max_hole_ld_ratio, rep.min_fillet_r_mm)
		fmt.sbprintf(&sb, `,"zero_draft_planes":%d,"low_draft_planes":%d,"min_cone_draft_deg":%.4f,"findings":[`,
			rep.zero_draft_planes, rep.low_draft_planes, rep.min_cone_draft_deg)
		for fn, i in rep.findings {
			if i > 0 { strings.write_byte(&sb, ',') }
			strings.write_byte(&sb, '{')
			strings.write_string(&sb, `"is_error":`)
			strings.write_string(&sb, "true" if fn.is_error else "false")
			strings.write_string(&sb, `,"code":`)
			strings.write_string(&sb, json_quote(fn.code, allocator))
			fmt.sbprintf(&sb, `,"measured":%.4f,"limit":%.4f,"message":`, fn.measured, fn.limit)
			strings.write_string(&sb, json_quote(fn.message, allocator))
			strings.write_byte(&sb, '}')
		}
		strings.write_string(&sb, `]}`)
		return wrap(strings.to_string(sb), false, allocator)
	}

	case "cad_brep_dfm_svg": {
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".step") && !strings.has_suffix(lower, ".stp") {
			return wrap("cad_brep_dfm_svg expects a .step or .stp file", true, allocator)
		}
		out_svg := get_str_arg(args, "out_svg")
		if len(out_svg) > 0 {
			if !strings.has_suffix(strings.to_lower(out_svg, context.temp_allocator), ".svg") {
				return wrap(fmt.tprintf("out_svg must end in .svg, got '%s'", out_svg), true, allocator)
			}
			if tool_same_path(path, out_svg) {
				return wrap(tool_overwrite_msg("path", path, "out_svg", allocator), true, allocator)
			}
		}
		pull := [3]f64{0, 0, 1}
		if pv, has_pull := args["pull_axis"]; has_pull {
			arr, arr_ok := pv.(json.Array)
			if !arr_ok || len(arr) != 3 {
				return wrap("pull_axis must be an array of 3 finite numbers with non-zero length", true, allocator)
			}
			for i in 0 ..< 3 {
				v, v_ok := mcp_num_value(arr[i])
				if !v_ok || !f64_is_finite(v) {
					return wrap("pull_axis must be an array of 3 finite numbers with non-zero length", true, allocator)
				}
				pull[i] = v
			}
			if pull[0] * pull[0] + pull[1] * pull[1] + pull[2] * pull[2] <= 1e-24 {
				return wrap("pull_axis must be an array of 3 finite numbers with non-zero length", true, allocator)
			}
		}
		raw, rmsg := tool_file_read(path, allocator)
		if len(rmsg) > 0 { return wrap(rmsg, true, allocator) }
		defer delete(raw, allocator)
		f: p21.File
		perr := p21.parse(raw, &f, allocator)
		defer p21.file_destroy(&f)
		if perr.message != "" {
			return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
		}
		t0 := time.tick_now()
		rep := brep.analyze_step_brep_dfm(&f, pull, allocator)
		elapsed_ms := time.duration_milliseconds(time.tick_since(t0))
		defer brep.brep_dfm_report_destroy(&rep)

		part_name := get_str_arg(args, "part_name", "")
		if len(part_name) == 0 {
			_, base := os.split_path(path)
			part_name = base
		}
		svg_findings := make([]render.DFM_BRep_Finding_SVG, len(rep.findings), context.temp_allocator)
		for fn, i in rep.findings {
			svg_findings[i] = render.DFM_BRep_Finding_SVG{
				is_error = fn.is_error,
				code     = fn.code,
				measured = fn.measured,
				limit    = fn.limit,
				message  = fn.message,
			}
		}
		inp := render.DFM_BRep_Report_SVG_Input{
			part_name              = part_name,
			ok                     = rep.ok,
			pull_axis              = pull,
			best_pull_axis         = rep.best_pull_axis,
			best_zero_draft_planes = rep.best_zero_draft_planes,
			faces_total            = rep.faces_total,
			faces_plane            = rep.faces_plane,
			faces_cyl              = rep.faces_cyl,
			faces_cone             = rep.faces_cone,
			faces_sphere           = rep.faces_sphere,
			faces_torus            = rep.faces_torus,
			faces_bspline          = rep.faces_bspline,
			faces_swept            = rep.faces_swept,
			bspline_ratio          = rep.bspline_ratio,
			hole_count             = rep.hole_count,
			min_hole_diam_mm       = rep.min_hole_diam_mm,
			max_hole_diam_mm       = rep.max_hole_diam_mm,
			min_fillet_r_mm        = rep.min_fillet_r_mm,
			zero_draft_planes      = rep.zero_draft_planes,
			low_draft_planes       = rep.low_draft_planes,
			min_cone_draft_deg     = rep.min_cone_draft_deg,
			elapsed_ms             = elapsed_ms,
			findings               = svg_findings,
		}
		svg := render.render_dfm_brep_report_svg(inp, allocator)

		sb := strings.builder_make(allocator)
		strings.write_byte(&sb, '{')
		strings.write_string(&sb, `"path":`)
		strings.write_string(&sb, json_quote(path, allocator))
		strings.write_string(&sb, `,"ok":`)
		strings.write_string(&sb, "true" if rep.ok else "false")
		fmt.sbprintf(&sb, `,"bytes":%d`, len(svg))
		if len(out_svg) > 0 {
			if werr := os.write_entire_file_from_string(out_svg, svg); werr != nil {
				return wrap(fmt.tprintf("B-rep DFM SVG write failed: '%s' -> '%s': %v", path, out_svg, werr), true, allocator)
			}
			strings.write_string(&sb, `,"out_svg":`)
			strings.write_string(&sb, json_quote(out_svg, allocator))
		} else {
			strings.write_string(&sb, `,"svg":`)
			strings.write_string(&sb, json_quote(svg, allocator))
		}
		strings.write_byte(&sb, '}')
		return wrap(strings.to_string(sb), false, allocator)
	}
	}

	return wrap(fmt.tprintf("unknown tool '%s'", name), true, allocator)
}

mcp_parse_gcode_opts :: proc(args: json.Object) -> (opts: brep.GCode_Options, err: string, ok: bool) {
	opts = brep.DEFAULT_GCODE_OPTIONS
	opts.cut_depth_mm = get_f64_arg(args, "cut_depth_mm", opts.cut_depth_mm)
	if !f64_is_finite(opts.cut_depth_mm) || !(opts.cut_depth_mm > 0) {
		return {}, fmt.tprintf("invalid cut_depth_mm %g (must be finite and > 0 mm)", opts.cut_depth_mm), false
	}
	opts.step_down_mm = get_f64_arg(args, "step_down_mm", opts.step_down_mm)
	if !f64_is_finite(opts.step_down_mm) || !(opts.step_down_mm > 0) {
		return {}, fmt.tprintf("invalid step_down_mm %g (must be finite and > 0 mm)", opts.step_down_mm), false
	}
	opts.feed_xy_mmpm = get_f64_arg(args, "feed_xy_mmpm", opts.feed_xy_mmpm)
	if !f64_is_finite(opts.feed_xy_mmpm) || !(opts.feed_xy_mmpm > 0) {
		return {}, fmt.tprintf("invalid feed_xy_mmpm %g (must be finite and > 0 mm/min)", opts.feed_xy_mmpm), false
	}
	opts.feed_z_mmpm = get_f64_arg(args, "feed_z_mmpm", opts.feed_z_mmpm)
	if !f64_is_finite(opts.feed_z_mmpm) || !(opts.feed_z_mmpm > 0) {
		return {}, fmt.tprintf("invalid feed_z_mmpm %g (must be finite and > 0 mm/min)", opts.feed_z_mmpm), false
	}
	opts.safe_z_mm = get_f64_arg(args, "safe_z_mm", opts.safe_z_mm)
	if !f64_is_finite(opts.safe_z_mm) || !(opts.safe_z_mm > 0) {
		return {}, fmt.tprintf("invalid safe_z_mm %g (must be finite and > 0 mm)", opts.safe_z_mm), false
	}
	spindle_req := get_f64_arg(args, "spindle_rpm", f64(opts.spindle_rpm))
	if !f64_is_finite(spindle_req) || !(spindle_req > 0) || spindle_req > 1.0e9 {
		return {}, fmt.tprintf("invalid spindle_rpm %g (must be finite, > 0, and <= 1e9)", spindle_req), false
	}
	opts.spindle_rpm = int(spindle_req)
	return opts, "", true
}

// Handles one JSON-RPC 2.0 line. Returns empty string for notifications (no reply expected).
handle_request :: proc(line: string, allocator := context.temp_allocator) -> string {
	val, perr := json.parse_string(line, .JSON, true, allocator)
	if perr != .None {
		return make_error_json("null", -32700, "parse error", allocator)
	}
	obj, is_obj := val.(json.Object)
	if !is_obj {
		return make_error_json("null", -32600, "invalid request", allocator)
	}
	// JSON-RPC 2.0: when a version is declared it must be exactly "2.0".
	if ver_v, has_ver := obj["jsonrpc"]; has_ver {
		ver, ver_is_str := ver_v.(json.String)
		if !ver_is_str || ver != "2.0" {
			return make_error_json("null", -32600, `invalid request: "jsonrpc" must be "2.0"`, allocator)
		}
	}
	id_v, has_id := obj["id"]
	if has_id && !id_is_scalar(id_v) {
		return make_error_json("null", -32600, "invalid request: id must be a string, number, or null", allocator)
	}
	// Notifications carry no id and must never be answered (a reply would desync the client).
	if !has_id {
		return ""
	}
	id_raw := extract_raw_id(obj, allocator)
	method := get_str_arg(obj, "method")

	switch method {
	case "initialize":
		res := fmt.aprintf(
			"{{\"protocolVersion\":\"%s\",\"capabilities\":{{\"tools\":{{}}}},\"serverInfo\":{{\"name\":\"%s\",\"version\":\"%s\"}}}}",
			PROTOCOL_VER, SERVER_NAME, SERVER_VERSION, allocator = allocator,
		)
		return make_result_json(id_raw, res, allocator)
	case "notifications/initialized", "notifications/cancelled":
		return ""
	case "ping":
		return make_result_json(id_raw, "{}", allocator)
	case "tools/list":
		return make_result_json(id_raw, tools_list_json(allocator), allocator)
	case "tools/call":
		params_v, has_p := obj["params"]
		if !has_p {
			return make_error_json(id_raw, -32602, "missing params", allocator)
		}
		params, ok_p := params_v.(json.Object)
		if !ok_p {
			return make_error_json(id_raw, -32602, "params must be an object", allocator)
		}
		tname := get_str_arg(params, "name")
		args_obj: json.Object
		if av, has_a := params["arguments"]; has_a {
			ao, ok_a := av.(json.Object)
			if !ok_a {
				return make_error_json(id_raw, -32602, "params.arguments must be an object", allocator)
			}
			args_obj = ao
		}
		tr := exec_tool(tname, args_obj, allocator)
		tr_bytes, m_err := json.marshal(tr, allocator = allocator)
		if m_err != nil {
			return make_error_json(id_raw, -32603, "internal error: failed to marshal tool result", allocator)
		}
		return make_result_json(id_raw, string(tr_bytes), allocator)
	}
	return make_error_json(id_raw, -32601, fmt.tprintf("method not found: %s", method), allocator)
}

// Discards the tail of an oversized request up to and including the next newline, so the session can
// keep serving instead of desynchronising on a line the fixed buffer cannot hold.
drain_stdio_line :: proc(r: ^bufio.Reader) -> bool {
	for {
		b, err := bufio.reader_read_byte(r)
		if err != nil { return false }
		if b == '\n' { return true }
	}
}

serve_stdio :: proc() {
	r: bufio.Reader
	buf: [1 << 20]byte
	bufio.reader_init_with_buf(&r, os.to_stream(os.stdin), buf[:])
	out_stream := os.to_stream(os.stdout)
	for {
		line, rerr := bufio.reader_read_string(&r, '\n', context.temp_allocator)
		// A line longer than the read buffer surfaces as Buffer_Full: the rest of that line is
		// drained, one JSON-RPC parse error is emitted, and the loop continues (never fatal).
		if rerr == io.Error.Buffer_Full {
			drained := drain_stdio_line(&r)
			reply := make_error_json("null", -32700, "request too large", context.temp_allocator)
			_, werr := io.write_string(out_stream, reply)
			if werr == .None { werr = io.write_byte(out_stream, '\n') }
			if werr == .None { werr = io.flush(out_stream) }
			if werr != .None {
				fmt.eprintln(fmt.tprintf("mcp: stdout write failed (%v); stopping server", werr))
				free_all(context.temp_allocator)
				break
			}
			fmt.eprintln(fmt.tprintf("mcp: dropped request larger than %d bytes (%d buffered)", len(buf), len(line)))
			free_all(context.temp_allocator)
			if !drained { break }
			continue
		}
		trimmed := strings.trim_space(line)
		if len(trimmed) > 0 {
			reply := handle_request(trimmed, context.temp_allocator)
			if len(reply) > 0 {
				// A failed write/flush means the client hung up (EPIPE): never emit a half line.
				_, werr := io.write_string(out_stream, reply)
				if werr == .None { werr = io.write_byte(out_stream, '\n') }
				if werr == .None { werr = io.flush(out_stream) }
				if werr != .None {
					fmt.eprintln(fmt.tprintf("mcp: stdout write failed (%v); stopping server", werr))
					free_all(context.temp_allocator)
					break
				}
			}
		}
		free_all(context.temp_allocator)
		if rerr != nil {
			// EOF ends the session quietly; any other read error is logged then stops the loop.
			if rerr != io.Error.EOF && len(line) > 0 {
				fmt.eprintln(fmt.tprintf("mcp: request dropped after %d bytes: %v", len(line), rerr))
			}
			break
		}
	}
}
