package mcp

import "core:fmt"
import "core:os"
import "core:strings"
import "core:testing"

// Role: JSON-RPC 2.0 error-guard and boundary-validation tests for the MCP v22-v28 tool surface:
// cad_slice_gcode, cad_dxf_gcode, cad_sketch_gcode, cad_sketch_dxf, cad_mesh_diff,
// cad_split_plane, cad_reverse_hwcad, and cad_bvh_csg.
// Wiring: Drives the real handle_request entry point with raw request lines, exactly as the stdio
// loop does, and asserts that every hostile argument set becomes a named tool error with the
// JSON-RPC id preserved - never a crash, a silent success, or a desynchronised reply.
//
// Guard contract under test: input existence/regularity and output-path safety (extension plus
// self-overwrite refusal) are checked before any geometry work, so a bad request can never
// truncate an existing `.nc`/`.dxf`/`.stl` before the program exists.

// Builds one tools/call line. Brace-free concatenation keeps this independent of fmt's literal
// brace escaping, so the bytes handle_request parses are exactly the bytes written here.
meg_call_line :: proc(id: int, tool: string, args_json: string) -> string {
	return strings.concatenate({
		`{"jsonrpc":"2.0","id":`,
		fmt.tprintf("%d", id),
		`,"method":"tools/call","params":{"name":"`,
		tool,
		`","arguments":`,
		args_json,
		`}}`,
	}, context.temp_allocator)
}

// JSON string member (`"key":"value"`), quoted through %q so path separators and dots survive.
meg_arg_str :: proc(key: string, value: string) -> string {
	return strings.concatenate({`"`, key, `":`, fmt.tprintf("%q", value)}, context.temp_allocator)
}

// JSON number member (`"key":value`); %g emits plain JSON numerals for the values used here.
meg_arg_num :: proc(key: string, value: f64) -> string {
	return fmt.tprintf(`"%s":%g`, key, value)
}

// JSON raw member (`"key":<raw literal>`) for arrays and other pre-encoded values.
meg_arg_raw :: proc(key: string, raw: string) -> string {
	return strings.concatenate({`"`, key, `":`, raw}, context.temp_allocator)
}

// `[x, y, z]` array literal for the plane/half-space arguments.
meg_triple_raw :: proc(x: string, y: string, z: string) -> string {
	return strings.concatenate({"[", x, ",", y, ",", z, "]"}, context.temp_allocator)
}

// Joins already-encoded members into one JSON object.
meg_obj :: proc(members: ..string) -> string {
	sb := strings.builder_make(context.temp_allocator)
	strings.write_byte(&sb, '{')
	for member, i in members {
		if i > 0 { strings.write_byte(&sb, ',') }
		strings.write_string(&sb, member)
	}
	strings.write_byte(&sb, '}')
	return strings.to_string(sb)
}

// Creates a throwaway regular file. The output-safety guards run after the input stat check but
// before any load, so the guard order stays observable with junk content.
meg_make_junk_file :: proc(t: ^testing.T, path: string, label: string) {
	if werr := os.write_entire_file_from_string(path, "meg guard junk\n"); werr != nil {
		testing.expectf(t, false, "%s: cannot create throwaway file '%s': %v", label, path, werr)
	}
}

// Asserts the reply is a tool-level error: valid JSON-RPC result envelope, id preserved, isError
// true, and a non-empty actionable message inside content[0].text.
meg_expect_tool_error :: proc(
	t: ^testing.T,
	id: int,
	tool: string,
	args_json: string,
	hint: string,
) -> string {
	reply := handle_request(meg_call_line(id, tool, args_json))
	testing.expectf(t, len(reply) > 0, "%s: %s must answer instead of staying silent", hint, tool)
	testing.expectf(
		t,
		strings.contains(reply, fmt.tprintf(`"id":%d`, id)),
		"%s: reply must keep id %d: %s",
		hint,
		id,
		reply,
	)
	testing.expectf(t, strings.contains(reply, `"result"`), "%s: expected a result envelope: %s", hint, reply)
	testing.expectf(
		t,
		strings.contains(reply, `"isError":true`),
		"%s: expected a tool-level error: %s",
		hint,
		reply,
	)
	testing.expectf(
		t,
		!strings.contains(reply, `"isError":false`),
		"%s: a rejected request must not report success: %s",
		hint,
		reply,
	)
	testing.expectf(
		t,
		!strings.contains(reply, `"code":`),
		"%s: argument problems belong in the tool result, not a JSON-RPC error: %s",
		hint,
		reply,
	)
	testing.expectf(
		t,
		strings.contains(reply, `"text":"`),
		"%s: a tool error must carry an actionable message: %s",
		hint,
		reply,
	)
	return reply
}

// Asserts the tool error names the offending field/limit instead of a bare numeric code.
meg_expect_mentions :: proc(t: ^testing.T, reply: string, needle: string, hint: string) {
	testing.expectf(
		t,
		strings.contains(reply, needle),
		"%s: error message must name '%s': %s",
		hint,
		needle,
		reply,
	)
}

// Asserts a JSON-RPC protocol error: `error` object with the expected code, no `result`.
meg_expect_rpc_error :: proc(t: ^testing.T, reply: string, code: int, hint: string) {
	testing.expectf(
		t,
		strings.contains(reply, fmt.tprintf(`"code":%d`, code)),
		"%s: expected JSON-RPC error code %d: %s",
		hint,
		code,
		reply,
	)
	testing.expectf(t, strings.contains(reply, `"error"`), "%s: expected an error object: %s", hint, reply)
	testing.expectf(
		t,
		!strings.contains(reply, `"result"`),
		"%s: protocol errors must not carry a result: %s",
		hint,
		reply,
	)
}

// CAM post-processors: required inputs, output extension, self-overwrite, and machining scalars.
@(test)
test_meg_cam_tools_invalid_args :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	junk_in := fmt.tprintf("/tmp/hwcad_meg_cam_%d.stl", pid)
	junk_nc := fmt.tprintf("/tmp/hwcad_meg_cam_%d.nc", pid)
	missing_in := fmt.tprintf("/tmp/hwcad_meg_cam_missing_%d.stl", pid)
	defer _ = os.remove(junk_in)
	defer _ = os.remove(junk_nc)
	_ = os.remove(missing_in)
	meg_make_junk_file(t, junk_in, "cam input")
	meg_make_junk_file(t, junk_nc, "cam program")

	// --- cad_slice_gcode ----------------------------------------------------------------
	reply := meg_expect_tool_error(t, 901, "cad_slice_gcode", `{}`, "slice_gcode missing path")
	meg_expect_mentions(t, reply, "path", "slice_gcode missing path")

	reply = meg_expect_tool_error(
		t,
		902,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", missing_in)),
		"slice_gcode nonexistent input",
	)
	meg_expect_mentions(t, reply, missing_in, "slice_gcode nonexistent input")

	reply = meg_expect_tool_error(
		t,
		903,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_str("out_nc", "/tmp/meg_program.exe")),
		"slice_gcode bad out_nc extension",
	)
	meg_expect_mentions(t, reply, "out_nc", "slice_gcode bad out_nc extension")

	reply = meg_expect_tool_error(
		t,
		904,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_nc), meg_arg_str("out_nc", junk_nc)),
		"slice_gcode self overwrite",
	)
	meg_expect_mentions(t, reply, "refusing to overwrite", "slice_gcode self overwrite")

	reply = meg_expect_tool_error(
		t,
		905,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("cut_depth_mm", 0)),
		"slice_gcode zero cut_depth_mm",
	)
	meg_expect_mentions(t, reply, "cut_depth_mm", "slice_gcode zero cut_depth_mm")

	reply = meg_expect_tool_error(
		t,
		906,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("cut_depth_mm", -2)),
		"slice_gcode negative cut_depth_mm",
	)
	meg_expect_mentions(t, reply, "cut_depth_mm", "slice_gcode negative cut_depth_mm")

	reply = meg_expect_tool_error(
		t,
		907,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("step_down_mm", 0)),
		"slice_gcode zero step_down_mm",
	)
	meg_expect_mentions(t, reply, "step_down_mm", "slice_gcode zero step_down_mm")

	reply = meg_expect_tool_error(
		t,
		908,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("step_down_mm", -0.5)),
		"slice_gcode negative step_down_mm",
	)
	meg_expect_mentions(t, reply, "step_down_mm", "slice_gcode negative step_down_mm")

	reply = meg_expect_tool_error(
		t,
		909,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("spindle_rpm", 0)),
		"slice_gcode zero spindle_rpm",
	)
	meg_expect_mentions(t, reply, "spindle_rpm", "slice_gcode zero spindle_rpm")

	reply = meg_expect_tool_error(
		t,
		910,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("spindle_rpm", -12000)),
		"slice_gcode negative spindle_rpm",
	)
	meg_expect_mentions(t, reply, "spindle_rpm", "slice_gcode negative spindle_rpm")

	reply = meg_expect_tool_error(
		t,
		911,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("spindle_rpm", 2.0e9)),
		"slice_gcode absurd spindle_rpm",
	)
	meg_expect_mentions(t, reply, "spindle_rpm", "slice_gcode absurd spindle_rpm")

	reply = meg_expect_tool_error(
		t,
		912,
		"cad_slice_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("feed_xy_mmpm", 0)),
		"slice_gcode zero feed_xy_mmpm",
	)
	meg_expect_mentions(t, reply, "feed_xy_mmpm", "slice_gcode zero feed_xy_mmpm")

	// --- cad_dxf_gcode ------------------------------------------------------------------
	reply = meg_expect_tool_error(t, 921, "cad_dxf_gcode", `{}`, "dxf_gcode missing path")
	meg_expect_mentions(t, reply, "path", "dxf_gcode missing path")

	reply = meg_expect_tool_error(
		t,
		922,
		"cad_dxf_gcode",
		meg_obj(meg_arg_str("path", missing_in)),
		"dxf_gcode nonexistent input",
	)
	meg_expect_mentions(t, reply, missing_in, "dxf_gcode nonexistent input")

	reply = meg_expect_tool_error(
		t,
		923,
		"cad_dxf_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_str("out_nc", "/tmp/meg_program.exe")),
		"dxf_gcode bad out_nc extension",
	)
	meg_expect_mentions(t, reply, "out_nc", "dxf_gcode bad out_nc extension")

	reply = meg_expect_tool_error(
		t,
		924,
		"cad_dxf_gcode",
		meg_obj(meg_arg_str("path", junk_nc), meg_arg_str("out_nc", junk_nc)),
		"dxf_gcode self overwrite",
	)
	meg_expect_mentions(t, reply, "refusing to overwrite", "dxf_gcode self overwrite")

	reply = meg_expect_tool_error(
		t,
		925,
		"cad_dxf_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("cut_depth_mm", 0)),
		"dxf_gcode zero cut_depth_mm",
	)
	meg_expect_mentions(t, reply, "cut_depth_mm", "dxf_gcode zero cut_depth_mm")

	reply = meg_expect_tool_error(
		t,
		926,
		"cad_dxf_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("step_down_mm", -1)),
		"dxf_gcode negative step_down_mm",
	)
	meg_expect_mentions(t, reply, "step_down_mm", "dxf_gcode negative step_down_mm")

	reply = meg_expect_tool_error(
		t,
		927,
		"cad_dxf_gcode",
		meg_obj(meg_arg_str("path", junk_in), meg_arg_num("spindle_rpm", -1)),
		"dxf_gcode negative spindle_rpm",
	)
	meg_expect_mentions(t, reply, "spindle_rpm", "dxf_gcode negative spindle_rpm")

	// --- cad_sketch_gcode ---------------------------------------------------------------
	spec := `point p0 0 0 fixed`
	reply = meg_expect_tool_error(t, 931, "cad_sketch_gcode", `{}`, "sketch_gcode missing spec and path")
	meg_expect_mentions(t, reply, "spec", "sketch_gcode missing spec and path")

	reply = meg_expect_tool_error(
		t,
		932,
		"cad_sketch_gcode",
		meg_obj(meg_arg_str("spec", spec), meg_arg_str("path", junk_nc)),
		"sketch_gcode spec and path both given",
	)
	meg_expect_mentions(t, reply, "mutually exclusive", "sketch_gcode spec and path both given")

	reply = meg_expect_tool_error(
		t,
		933,
		"cad_sketch_gcode",
		meg_obj(meg_arg_str("spec", spec), meg_arg_str("out_nc", "/tmp/meg_program.exe")),
		"sketch_gcode bad out_nc extension",
	)
	meg_expect_mentions(t, reply, "out_nc", "sketch_gcode bad out_nc extension")

	reply = meg_expect_tool_error(
		t,
		934,
		"cad_sketch_gcode",
		meg_obj(meg_arg_str("path", junk_nc), meg_arg_str("out_nc", junk_nc)),
		"sketch_gcode self overwrite",
	)
	meg_expect_mentions(t, reply, "refusing to overwrite", "sketch_gcode self overwrite")

	reply = meg_expect_tool_error(
		t,
		935,
		"cad_sketch_gcode",
		meg_obj(meg_arg_str("spec", spec), meg_arg_num("cut_depth_mm", 0)),
		"sketch_gcode zero cut_depth_mm",
	)
	meg_expect_mentions(t, reply, "cut_depth_mm", "sketch_gcode zero cut_depth_mm")

	reply = meg_expect_tool_error(
		t,
		936,
		"cad_sketch_gcode",
		meg_obj(meg_arg_str("spec", spec), meg_arg_num("step_down_mm", -0.25)),
		"sketch_gcode negative step_down_mm",
	)
	meg_expect_mentions(t, reply, "step_down_mm", "sketch_gcode negative step_down_mm")

	reply = meg_expect_tool_error(
		t,
		937,
		"cad_sketch_gcode",
		meg_obj(meg_arg_str("spec", spec), meg_arg_num("spindle_rpm", 0)),
		"sketch_gcode zero spindle_rpm",
	)
	meg_expect_mentions(t, reply, "spindle_rpm", "sketch_gcode zero spindle_rpm")

	reply = meg_expect_tool_error(
		t,
		938,
		"cad_sketch_gcode",
		meg_obj(meg_arg_str("path", missing_in)),
		"sketch_gcode nonexistent spec file",
	)
	meg_expect_mentions(t, reply, missing_in, "sketch_gcode nonexistent spec file")

	// Nothing may have been written by any rejected request.
	testing.expect(t, !os.exists("/tmp/meg_program.exe"), "a rejected request must not create out_nc")
}

// Sketch -> DXF exporter: required DSL source, exclusivity, self-overwrite, malformed DSL.
@(test)
test_meg_sketch_dxf_invalid_args :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	junk_src := fmt.tprintf("/tmp/hwcad_meg_sketch_%d.dxf", pid)
	missing_src := fmt.tprintf("/tmp/hwcad_meg_sketch_missing_%d.dxf", pid)
	defer _ = os.remove(junk_src)
	_ = os.remove(missing_src)
	meg_make_junk_file(t, junk_src, "sketch source")

	reply := meg_expect_tool_error(t, 941, "cad_sketch_dxf", `{}`, "sketch_dxf missing spec and path")
	meg_expect_mentions(t, reply, "spec", "sketch_dxf missing spec and path")

	// An explicitly empty string is the same as an omitted source: no silent empty sheet.
	reply = meg_expect_tool_error(
		t,
		942,
		"cad_sketch_dxf",
		meg_obj(meg_arg_str("spec", "")),
		"sketch_dxf empty spec",
	)
	meg_expect_mentions(t, reply, "spec", "sketch_dxf empty spec")

	reply = meg_expect_tool_error(
		t,
		943,
		"cad_sketch_dxf",
		meg_obj(meg_arg_str("spec", `point p0 0 0 fixed`), meg_arg_str("path", junk_src)),
		"sketch_dxf spec and path both given",
	)
	meg_expect_mentions(t, reply, "mutually exclusive", "sketch_dxf spec and path both given")

	reply = meg_expect_tool_error(
		t,
		944,
		"cad_sketch_dxf",
		meg_obj(meg_arg_str("path", missing_src)),
		"sketch_dxf nonexistent source",
	)
	meg_expect_mentions(t, reply, missing_src, "sketch_dxf nonexistent source")

	// out_dxf == path would destroy the DSL source the drawing was derived from.
	reply = meg_expect_tool_error(
		t,
		945,
		"cad_sketch_dxf",
		meg_obj(meg_arg_str("path", junk_src), meg_arg_str("out_dxf", junk_src)),
		"sketch_dxf self overwrite",
	)
	meg_expect_mentions(t, reply, "refusing to overwrite", "sketch_dxf self overwrite")

	reply = meg_expect_tool_error(
		t,
		946,
		"cad_sketch_dxf",
		meg_obj(meg_arg_str("out_dxf", missing_src)),
		"sketch_dxf missing source with output",
	)
	meg_expect_mentions(t, reply, "spec", "sketch_dxf missing source with output")

	// Malformed DSL must be reported as a parse diagnostic, never as an empty drawing.
	reply = meg_expect_tool_error(
		t,
		947,
		"cad_sketch_dxf",
		meg_obj(meg_arg_str("spec", `bogus_statement q0 1 2 3`), meg_arg_str("out_dxf", junk_src)),
		"sketch_dxf malformed DSL",
	)
	meg_expect_mentions(t, reply, "line", "sketch_dxf malformed DSL")

	// A statement that references undefined points is malformed too, not a zero-loop export.
	reply = meg_expect_tool_error(
		t,
		948,
		"cad_sketch_dxf",
		meg_obj(meg_arg_str("spec", `line e0 p_missing p_also_missing`)),
		"sketch_dxf undefined references",
	)
	testing.expectf(t, len(reply) > 0, "sketch_dxf undefined references must answer: %s", reply)

	testing.expect(t, !os.exists(missing_src), "a rejected sketch_dxf request must not write out_dxf")
}

// Mesh-domain tools: missing required fields, nonexistent inputs, and invalid CSG op names.
@(test)
test_meg_mesh_ops_missing_and_bad_args :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	junk_mesh := fmt.tprintf("/tmp/hwcad_meg_mesh_%d.stl", pid)
	// A `.svg` input is needed to reach the self-overwrite guard behind the extension guard.
	junk_svg := fmt.tprintf("/tmp/hwcad_meg_mesh_%d.svg", pid)
	missing_mesh := fmt.tprintf("/tmp/hwcad_meg_mesh_missing_%d.stl", pid)
	defer _ = os.remove(junk_mesh)
	defer _ = os.remove(junk_svg)
	_ = os.remove(missing_mesh)
	meg_make_junk_file(t, junk_mesh, "mesh input")
	meg_make_junk_file(t, junk_svg, "svg input")

	// --- cad_mesh_diff ------------------------------------------------------------------
	reply := meg_expect_tool_error(t, 951, "cad_mesh_diff", `{}`, "mesh_diff missing both paths")
	meg_expect_mentions(t, reply, "path_a", "mesh_diff missing both paths")

	reply = meg_expect_tool_error(
		t,
		952,
		"cad_mesh_diff",
		meg_obj(meg_arg_str("path_a", junk_mesh)),
		"mesh_diff missing path_b",
	)
	meg_expect_mentions(t, reply, "path_b", "mesh_diff missing path_b")

	reply = meg_expect_tool_error(
		t,
		953,
		"cad_mesh_diff",
		meg_obj(meg_arg_str("path_a", missing_mesh), meg_arg_str("path_b", junk_mesh)),
		"mesh_diff nonexistent path_a",
	)
	meg_expect_mentions(t, reply, missing_mesh, "mesh_diff nonexistent path_a")

	reply = meg_expect_tool_error(
		t,
		954,
		"cad_mesh_diff",
		meg_obj(
			meg_arg_str("path_a", junk_mesh),
			meg_arg_str("path_b", junk_mesh),
			meg_arg_str("out_svg", "/tmp/meg_diff.png"),
		),
		"mesh_diff bad out_svg extension",
	)
	meg_expect_mentions(t, reply, "out_svg", "mesh_diff bad out_svg extension")

	reply = meg_expect_tool_error(
		t,
		955,
		"cad_mesh_diff",
		meg_obj(
			meg_arg_str("path_a", junk_mesh),
			meg_arg_str("path_b", junk_mesh),
			meg_arg_num("tol_mm", 0),
		),
		"mesh_diff zero tol_mm",
	)
	meg_expect_mentions(t, reply, "tol_mm", "mesh_diff zero tol_mm")

	reply = meg_expect_tool_error(
		t,
		956,
		"cad_mesh_diff",
		meg_obj(
			meg_arg_str("path_a", junk_svg),
			meg_arg_str("path_b", junk_mesh),
			meg_arg_str("out_svg", junk_svg),
		),
		"mesh_diff self overwrite out_svg",
	)
	meg_expect_mentions(t, reply, "refusing to overwrite", "mesh_diff self overwrite out_svg")

	// --- cad_split_plane ----------------------------------------------------------------
	reply = meg_expect_tool_error(t, 961, "cad_split_plane", `{}`, "split_plane missing path")
	meg_expect_mentions(t, reply, "path", "split_plane missing path")

	reply = meg_expect_tool_error(
		t,
		962,
		"cad_split_plane",
		meg_obj(meg_arg_str("path", junk_mesh)),
		"split_plane missing origin and normal",
	)
	meg_expect_mentions(t, reply, "origin", "split_plane missing origin and normal")

	reply = meg_expect_tool_error(
		t,
		963,
		"cad_split_plane",
		meg_obj(
			meg_arg_str("path", junk_mesh),
			meg_arg_raw("origin", meg_triple_raw("0", "0", "0")),
		),
		"split_plane missing normal",
	)
	meg_expect_mentions(t, reply, "normal", "split_plane missing normal")

	reply = meg_expect_tool_error(
		t,
		964,
		"cad_split_plane",
		meg_obj(
			meg_arg_str("path", junk_mesh),
			// Two elements is not a triple: the argument is rejected instead of zero-padded.
			meg_arg_raw("origin", "[0,0]"),
			meg_arg_raw("normal", meg_triple_raw("0", "0", "1")),
		),
		"split_plane short origin array",
	)
	meg_expect_mentions(t, reply, "origin", "split_plane short origin array")

	reply = meg_expect_tool_error(
		t,
		965,
		"cad_split_plane",
		meg_obj(
			meg_arg_str("path", missing_mesh),
			meg_arg_raw("origin", meg_triple_raw("0", "0", "0")),
			meg_arg_raw("normal", meg_triple_raw("0", "0", "1")),
		),
		"split_plane nonexistent input",
	)
	meg_expect_mentions(t, reply, missing_mesh, "split_plane nonexistent input")

	reply = meg_expect_tool_error(
		t,
		966,
		"cad_split_plane",
		meg_obj(
			meg_arg_str("path", junk_mesh),
			meg_arg_raw("origin", meg_triple_raw("0", "0", "0")),
			meg_arg_raw("normal", meg_triple_raw("0", "0", "1")),
			meg_arg_str("out_pos_stl", "/tmp/meg_split.ply"),
		),
		"split_plane bad out_pos_stl extension",
	)
	meg_expect_mentions(t, reply, "out_pos_stl", "split_plane bad out_pos_stl extension")

	reply = meg_expect_tool_error(
		t,
		967,
		"cad_split_plane",
		meg_obj(
			meg_arg_str("path", junk_mesh),
			meg_arg_raw("origin", meg_triple_raw("0", "0", "0")),
			meg_arg_raw("normal", meg_triple_raw("0", "0", "1")),
			meg_arg_str("out_pos_stl", junk_mesh),
		),
		"split_plane self overwrite out_pos_stl",
	)
	meg_expect_mentions(t, reply, "refusing to overwrite", "split_plane self overwrite out_pos_stl")

	// --- cad_reverse_hwcad --------------------------------------------------------------
	reply = meg_expect_tool_error(t, 971, "cad_reverse_hwcad", `{}`, "reverse_hwcad missing path")
	meg_expect_mentions(t, reply, "path", "reverse_hwcad missing path")

	reply = meg_expect_tool_error(
		t,
		972,
		"cad_reverse_hwcad",
		meg_obj(meg_arg_str("path", missing_mesh)),
		"reverse_hwcad nonexistent input",
	)
	meg_expect_mentions(t, reply, missing_mesh, "reverse_hwcad nonexistent input")

	reply = meg_expect_tool_error(
		t,
		973,
		"cad_reverse_hwcad",
		meg_obj(meg_arg_str("path", junk_mesh), meg_arg_num("stock_pad_mm", -1)),
		"reverse_hwcad negative stock_pad_mm",
	)
	meg_expect_mentions(t, reply, "stock_pad_mm", "reverse_hwcad negative stock_pad_mm")

	reply = meg_expect_tool_error(
		t,
		974,
		"cad_reverse_hwcad",
		meg_obj(meg_arg_str("path", junk_mesh), meg_arg_str("out_hwcad", junk_mesh)),
		"reverse_hwcad self overwrite",
	)
	meg_expect_mentions(t, reply, "refusing to overwrite", "reverse_hwcad self overwrite")

	// --- cad_bvh_csg --------------------------------------------------------------------
	reply = meg_expect_tool_error(
		t,
		981,
		"cad_bvh_csg",
		meg_obj(meg_arg_str("op", "xor")),
		"bvh_csg invalid op",
	)
	meg_expect_mentions(t, reply, "invalid op", "bvh_csg invalid op")

	reply = meg_expect_tool_error(
		t,
		982,
		"cad_bvh_csg",
		meg_obj(meg_arg_str("op", "union")),
		"bvh_csg missing path_a",
	)
	meg_expect_mentions(t, reply, "path_a", "bvh_csg missing path_a")

	reply = meg_expect_tool_error(
		t,
		983,
		"cad_bvh_csg",
		meg_obj(meg_arg_str("op", "union"), meg_arg_str("path_a", junk_mesh)),
		"bvh_csg missing path_b",
	)
	meg_expect_mentions(t, reply, "path_b", "bvh_csg missing path_b")

	reply = meg_expect_tool_error(
		t,
		984,
		"cad_bvh_csg",
		meg_obj(
			meg_arg_str("op", "subtract"),
			meg_arg_str("path_a", missing_mesh),
			meg_arg_str("path_b", junk_mesh),
		),
		"bvh_csg nonexistent path_a",
	)
	meg_expect_mentions(t, reply, missing_mesh, "bvh_csg nonexistent path_a")

	reply = meg_expect_tool_error(
		t,
		985,
		"cad_bvh_csg",
		meg_obj(
			meg_arg_str("op", "intersect"),
			meg_arg_str("path_a", junk_mesh),
			meg_arg_str("path_b", junk_mesh),
			meg_arg_str("out_stl", "/tmp/meg_csg.obj"),
		),
		"bvh_csg bad out_stl extension",
	)
	meg_expect_mentions(t, reply, "out_stl", "bvh_csg bad out_stl extension")

	reply = meg_expect_tool_error(
		t,
		986,
		"cad_bvh_csg",
		meg_obj(
			meg_arg_str("op", "union"),
			meg_arg_str("path_a", junk_mesh),
			meg_arg_str("path_b", junk_mesh),
			meg_arg_str("out_stl", junk_mesh),
		),
		"bvh_csg self overwrite out_stl",
	)
	meg_expect_mentions(t, reply, "refusing to overwrite", "bvh_csg self overwrite out_stl")

	reply = meg_expect_tool_error(
		t,
		987,
		"cad_bvh_csg",
		meg_obj(
			meg_arg_str("op", "union"),
			meg_arg_str("path_a", junk_mesh),
			meg_arg_str("path_b", junk_mesh),
			meg_arg_num("eps", -1e-7),
		),
		"bvh_csg negative eps",
	)
	meg_expect_mentions(t, reply, "eps", "bvh_csg negative eps")

	testing.expect(t, !os.exists("/tmp/meg_csg.obj"), "a rejected csg request must not write out_stl")
}

// Protocol layer: malformed JSON, wrong version, non-object arguments, unknown tool/method.
@(test)
test_meg_protocol_malformed_json_and_unknown_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// Truncated JSON is a parse error with a null id: the session must keep serving.
	reply := handle_request(`{"jsonrpc":"2.0","id":991,"method":"tools/list"`)
	meg_expect_rpc_error(t, reply, -32700, "truncated JSON")
	testing.expectf(t, strings.contains(reply, `"id":null`), "parse errors cannot echo an id: %s", reply)

	reply = handle_request("this is not json at all")
	meg_expect_rpc_error(t, reply, -32700, "non-JSON line")

	// A declared version other than "2.0" is an invalid request, not a silently accepted one.
	reply = handle_request(`{"jsonrpc":"1.0","id":993,"method":"tools/list"}`)
	meg_expect_rpc_error(t, reply, -32600, "wrong jsonrpc version")
	testing.expectf(t, strings.contains(reply, `"id":null`), "invalid requests answer with id null: %s", reply)

	reply = handle_request(`{"jsonrpc":"2.0","id":994,"method":"tools/list"}`)
	testing.expectf(t, strings.contains(reply, `"tools"`), "a well-formed tools/list must still work: %s", reply)

	// params must be an object, params.arguments must be an object.
	reply = handle_request(`{"jsonrpc":"2.0","id":995,"method":"tools/call"}`)
	meg_expect_rpc_error(t, reply, -32602, "tools/call without params")

	reply = handle_request(`{"jsonrpc":"2.0","id":996,"method":"tools/call","params":"nope"}`)
	meg_expect_rpc_error(t, reply, -32602, "non-object params")

	// A non-object arguments payload is refused at the protocol layer (-32602) instead of being
	// coerced into an empty argument set, which would silently run the tool with defaults.
	reply = handle_request(
		`{"jsonrpc":"2.0","id":997,"method":"tools/call","params":{"name":"cad_info","arguments":"not-an-object"}}`,
	)
	meg_expect_rpc_error(t, reply, -32602, "non-object params.arguments")
	testing.expectf(t, strings.contains(reply, `"id":997`), "the id must be preserved: %s", reply)
	testing.expectf(
		t,
		strings.contains(reply, "params.arguments"),
		"the error must name params.arguments: %s",
		reply,
	)

	// Unknown method and unknown tool are distinct: a routing error vs a tool-level error.
	reply = handle_request(`{"jsonrpc":"2.0","id":998,"method":"tools/nope"}`)
	meg_expect_rpc_error(t, reply, -32601, "unknown method")

	reply = meg_expect_tool_error(t, 999, "cad_meg_unknown_tool", `{}`, "unknown tool")
	meg_expect_mentions(t, reply, "unknown tool", "unknown tool")
	meg_expect_mentions(t, reply, "cad_meg_unknown_tool", "unknown tool")

	// Notifications (no id) must never be answered, even when the tool call would fail.
	reply = handle_request(`{"jsonrpc":"2.0","method":"tools/call","params":{"name":"cad_meg_unknown_tool","arguments":{}}}`)
	testing.expect_value(t, reply, "")
	reply = handle_request(`{"jsonrpc":"2.0","method":"tools/call"}`)
	testing.expect_value(t, reply, "")

	// A malformed line must not desynchronise the session: the next valid request still works.
	reply = meg_expect_tool_error(t, 1000, "cad_slice_gcode", `{}`, "post-error recovery")
	meg_expect_mentions(t, reply, "path", "post-error recovery")
}
