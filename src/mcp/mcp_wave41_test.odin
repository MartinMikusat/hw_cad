package mcp

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:brep"
import "hwcad:mesh"

// Role: End-to-end tests for the rect-tube / hex-prism / hex-standoff mechanical STEP exports,
//       their `cad_tbrep_euler_check` cases, and the `cad_dfm_v2_scorecard_svg` MCP tool.
// Wiring: Drives the real handle_request entry point with raw JSON-RPC lines, exactly as the
//         stdio loop does, and parses the returned JSON instead of stubbing tools.

// Builds one tools/call JSON-RPC line from pre-encoded argument JSON.
mw41_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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

// Calls one tool through handle_request and returns the raw JSON-RPC reply.
mw41_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string) -> string {
	reply := handle_request(mw41_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s must return a JSON-RPC reply", tool)
	return reply
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
mw41_result_obj :: proc(t: ^testing.T, reply: string, label: string) -> (json.Object, bool) {
	root, perr := json.parse_string(reply, .JSON, true, context.temp_allocator)
	if perr != .None {
		testing.expectf(t, false, "%s reply must be valid JSON (err=%v): %s", label, perr, reply)
		return {}, false
	}
	root_obj, root_ok := root.(json.Object)
	if !root_ok {
		testing.expectf(t, false, "%s reply must be a JSON object: %s", label, reply)
		return {}, false
	}
	res_obj, res_ok := root_obj["result"].(json.Object)
	if !res_ok {
		testing.expectf(t, false, "%s reply must carry a result object: %s", label, reply)
		return {}, false
	}
	return res_obj, true
}

// Reads the decoded tool payload carried in result.content[0].text.
mw41_payload :: proc(t: ^testing.T, reply: string, label: string) -> json.Object {
	res_obj, res_ok := mw41_result_obj(t, reply, label)
	if !res_ok { return {} }
	content, content_ok := res_obj["content"].(json.Array)
	if !content_ok || len(content) == 0 {
		testing.expectf(t, false, "%s result must carry a non-empty content array: %s", label, reply)
		return {}
	}
	first, first_ok := content[0].(json.Object)
	if !first_ok {
		testing.expectf(t, false, "%s content entries must be objects: %s", label, reply)
		return {}
	}
	text, text_ok := first["text"].(json.String)
	if !text_ok {
		testing.expectf(t, false, "%s content must carry a text field: %s", label, reply)
		return {}
	}
	payload, perr := json.parse_string(string(text), .JSON, true, context.temp_allocator)
	if perr != .None {
		testing.expectf(t, false, "%s payload must be valid JSON (err=%v): %s", label, perr, string(text))
		return {}
	}
	payload_obj, payload_ok := payload.(json.Object)
	if !payload_ok {
		testing.expectf(t, false, "%s payload must be a JSON object: %s", label, string(text))
		return {}
	}
	return payload_obj
}

// Reads the boolean `isError` flag from a tool result; malformed results fail the test.
mw41_is_error :: proc(t: ^testing.T, reply: string, label: string) -> bool {
	res_obj, res_ok := mw41_result_obj(t, reply, label)
	if !res_ok { return false }
	err_v, has_err := res_obj["isError"]
	if !has_err {
		testing.expectf(t, false, "%s result must carry isError: %s", label, reply)
		return false
	}
	is_err, is_bool := err_v.(json.Boolean)
	if !is_bool {
		testing.expectf(t, false, "%s result isError must be a boolean: %s", label, reply)
		return false
	}
	return bool(is_err)
}

// String field of a parsed tool payload ("" when absent or not a JSON string).
mw41_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
mw41_payload_num :: proc(obj: json.Object, key: string) -> f64 {
	v, has := obj[key]
	if !has { return 0 }
	n, n_ok := mcp_num_value(v)
	if !n_ok { return 0 }
	return n
}

// Presents and finite-checks one numeric payload field; null/absent/non-finite fail the test.
mw41_num_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> (val: f64, ok: bool) {
	v, has := obj[key]
	if !has {
		testing.expectf(t, false, "%s: payload must carry '%s'", label, key)
		return 0, false
	}
	n, n_ok := mcp_num_value(v)
	if !n_ok || !f64_is_finite(n) {
		testing.expectf(t, false, "%s: '%s' must be a finite number", label, key)
		return 0, false
	}
	return n, true
}

// Finite integer field of a parsed tool payload, failing the test when absent or non-integral.
mw41_int_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> (val: int, ok: bool) {
	v, has := obj[key]
	if !has {
		testing.expectf(t, false, "%s: payload must carry '%s'", label, key)
		return 0, false
	}
	n, n_ok := mcp_num_value(v)
	if !n_ok || !f64_is_finite(n) || n != math.floor(n) {
		testing.expectf(t, false, "%s: '%s' must be a finite integer, got %v", label, key, v)
		return 0, false
	}
	return int(n), true
}

// Boolean field of a parsed tool payload, failing the test when absent or not a boolean.
mw41_bool_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> (val: bool, ok: bool) {
	v, has := obj[key]
	if !has {
		testing.expectf(t, false, "%s: payload must carry '%s'", label, key)
		return false, false
	}
	b, b_ok := v.(json.Boolean)
	if !b_ok {
		testing.expectf(t, false, "%s: '%s' must be a boolean, got %v", label, key, v)
		return false, false
	}
	return bool(b), true
}

// The rect-tube, hex-prism, and hex-standoff mechanical shapes export with 10, 8, and 9 exact
// ADVANCED_FACE entities, and cad_tbrep_euler_check confirms their genus (1, 0, 1).
@(test)
test_mw41_export_and_euler_rect_tube_and_hex :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	export_cases := [?]struct {
		shape: string
		args:  string
		faces: int
	}{
		{"rect-tube", `{"shape":"rect-tube","sx":40,"sy":20,"sz":60,"wall":3}`, 10},
		{"hex-prism", `{"shape":"hex-prism","across_flats":10,"h":8}`, 8},
		{"hex-standoff", `{"shape":"hex-standoff","across_flats":10,"bore_r":2.5,"h":15}`, 9},
	}
	for c, i in export_cases {
		reply := mw41_call(t, 1100 + i, "cad_export_mech_step", c.args)
		label := fmt.tprintf("mw41 export %s", c.shape)
		testing.expectf(t, !mw41_is_error(t, reply, label),
			"valid %s export must not be an error: %s", c.shape, reply)
		payload := mw41_payload(t, reply, label)
		testing.expect_value(t, mw41_payload_str(payload, "shape"), c.shape)
		testing.expect_value(t, mw41_payload_num(payload, "advanced_face_count"), f64(c.faces))
		testing.expectf(t, mw41_payload_num(payload, "bytes") > 0,
			"%s export must report bytes > 0", c.shape)
	}

	euler_cases := [?]struct {
		shape: string
		args:  string
		chi:   int
		genus: int
	}{
		{"rect-tube", `{"shape":"rect-tube","sx":40,"sy":20,"sz":60,"wall":3,"grid_res":16}`, 0, 1},
		{"hex-prism", `{"shape":"hex-prism","across_flats":10,"h":8,"grid_res":16}`, 2, 0},
		{"hex-standoff", `{"shape":"hex-standoff","across_flats":10,"bore_r":2.5,"h":15,"grid_res":32}`, 0, 1},
	}
	for c, i in euler_cases {
		reply := mw41_call(t, 1110 + i, "cad_tbrep_euler_check", c.args)
		label := fmt.tprintf("mw41 euler %s", c.shape)
		testing.expectf(t, !mw41_is_error(t, reply, label),
			"valid %s euler check must not be an error: %s", c.shape, reply)
		payload := mw41_payload(t, reply, label)
		testing.expect_value(t, mw41_payload_str(payload, "shape"), c.shape)

		valid, valid_ok := mw41_bool_field(t, payload, "valid", label)
		testing.expectf(t, valid_ok && valid, "%s: valid must be true", label)
		verts, verts_ok := mw41_int_field(t, payload, "vertices", label)
		edges, edges_ok := mw41_int_field(t, payload, "edges", label)
		faces, faces_ok := mw41_int_field(t, payload, "faces", label)
		testing.expectf(t, verts_ok && verts > 0, "%s: vertices must be > 0", label)
		testing.expectf(t, edges_ok && edges > 0, "%s: edges must be > 0", label)
		testing.expectf(t, faces_ok && faces > 0, "%s: faces must be > 0", label)

		chi, chi_ok := mw41_int_field(t, payload, "euler_chi", label)
		genus, genus_ok := mw41_int_field(t, payload, "genus", label)
		testing.expectf(t, chi_ok && chi == c.chi, "%s: euler_chi must be %d, got %d", label, c.chi, chi)
		testing.expectf(t, genus_ok && genus == c.genus, "%s: genus must be %d, got %d", label, c.genus, genus)
	}
}

// A rect-tube tessellated to a temporary binary STL drives cad_dfm_v2_scorecard_svg both inline
// (returning SVG markup) and with out_svg (writing the SVG to disk), cleaning up afterwards.
@(test)
test_mw41_dfm_v2_scorecard_svg_inline_and_disk :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	solid, made := brep.tbrep_make_rect_tube(
		"mw41_rect_tube",
		{0, 0, 0},
		40,
		20,
		60,
		3,
		context.temp_allocator,
	)
	testing.expect(t, made, "mw41: rect-tube solid must build")
	if !made { return }
	defer brep.tbrep_destroy(&solid)

	m, tess_ok := brep.tbrep_tessellate(&solid, 32, context.temp_allocator)
	testing.expect(t, tess_ok, "mw41: rect-tube solid must tessellate")
	if !tess_ok { return }
	defer mesh.mesh_destroy(&m)

	stl_bytes := mesh.stl_encode_binary(&m, "mw41_rect_tube", context.temp_allocator)
	defer delete(stl_bytes, context.temp_allocator)
	testing.expect(t, len(stl_bytes) > 0, "mw41: rect-tube must encode to binary STL")
	if len(stl_bytes) == 0 { return }

	dir := fmt.tprintf("/tmp/hwcad_mw41_dfm_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	stl_path := fmt.tprintf("%s/rect_tube.stl", dir)
	if werr := os.write_entire_file_from_bytes(stl_path, stl_bytes); werr != nil {
		testing.expectf(t, false, "mw41: failed to write temp STL '%s': %v", stl_path, werr)
		return
	}
	testing.expect(t, os.exists(stl_path), "mw41: temp STL must exist on disk")

	inline_args := strings.concatenate([]string{
		`{"path":"`, stl_path, `","part_name":"mw41_tube"}`,
	}, context.temp_allocator)
	inline_reply := mw41_call(t, 1120, "cad_dfm_v2_scorecard_svg", inline_args)
	inline_label := "mw41 cad_dfm_v2_scorecard_svg inline"
	testing.expectf(t, !mw41_is_error(t, inline_reply, inline_label),
		"valid inline scorecard call must not be an error: %s", inline_reply)
	inline_payload := mw41_payload(t, inline_reply, inline_label)

	inline_svg := mw41_payload_str(inline_payload, "svg")
	testing.expectf(t, strings.has_prefix(inline_svg, "<svg"),
		"%s: inline svg must start with <svg", inline_label)
	testing.expectf(t, strings.has_suffix(inline_svg, "</svg>\n"),
		"%s: inline svg must end with </svg> and a newline", inline_label)
	testing.expectf(t, strings.contains(inline_svg, "mw41_tube"),
		"%s: inline svg must carry the part name", inline_label)
	testing.expect_value(t, mw41_payload_str(inline_payload, "out_svg"), "")
	_, inline_ok := mw41_bool_field(t, inline_payload, "all_ok", inline_label)
	testing.expectf(t, inline_ok, "%s: all_ok must be a boolean", inline_label)
	inline_bytes, inline_bytes_ok := mw41_num_field(t, inline_payload, "bytes", inline_label)
	testing.expectf(t, inline_bytes_ok && inline_bytes == f64(len(inline_svg)),
		"%s: bytes must equal inline svg length (%d), got %g", inline_label, len(inline_svg), inline_bytes)

	svg_path := fmt.tprintf("%s/scorecard.svg", dir)
	disk_args := strings.concatenate([]string{
		`{"path":"`, stl_path, `","part_name":"mw41_tube","out_svg":"`, svg_path, `"}`,
	}, context.temp_allocator)
	disk_reply := mw41_call(t, 1121, "cad_dfm_v2_scorecard_svg", disk_args)
	disk_label := "mw41 cad_dfm_v2_scorecard_svg disk"
	testing.expectf(t, !mw41_is_error(t, disk_reply, disk_label),
		"valid disk scorecard call must not be an error: %s", disk_reply)
	disk_payload := mw41_payload(t, disk_reply, disk_label)

	testing.expect_value(t, mw41_payload_str(disk_payload, "out_svg"), svg_path)
	if _, has_svg := disk_payload["svg"]; has_svg {
		testing.expectf(t, false, "%s: disk scorecard payload must not carry inline 'svg'", disk_label)
	}
	_, disk_ok := mw41_bool_field(t, disk_payload, "all_ok", disk_label)
	testing.expectf(t, disk_ok, "%s: all_ok must be a boolean", disk_label)
	disk_bytes, disk_bytes_ok := mw41_num_field(t, disk_payload, "bytes", disk_label)
	testing.expectf(t, disk_bytes_ok && disk_bytes > 0, "%s: bytes must be > 0", disk_label)

	data, rerr := os.read_entire_file_from_path(svg_path, context.temp_allocator)
	if rerr != nil {
		testing.expectf(t, false, "%s: written SVG must be readable: %v", disk_label, rerr)
		return
	}
	disk_svg := string(data)
	testing.expectf(t, strings.has_prefix(disk_svg, "<svg"),
		"%s: written svg must start with <svg", disk_label)
	testing.expectf(t, strings.has_suffix(disk_svg, "</svg>\n"),
		"%s: written svg must end with </svg> and a newline", disk_label)
	testing.expectf(t, disk_bytes == f64(len(disk_svg)),
		"%s: bytes must equal written svg length (%d), got %g", disk_label, len(disk_svg), disk_bytes)

	_ = os.remove(svg_path)
	testing.expectf(t, !os.exists(svg_path), "%s: out_svg must be removed after cleanup", disk_label)
}
