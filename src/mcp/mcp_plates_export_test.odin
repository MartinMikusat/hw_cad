package mcp

import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:strings"
import "core:testing"

// Role: End-to-end tests for the rounded-plate and chamfered-plate STEP exports on the MCP
// surface: `cad_export_analytic_step` (valid inline + disk write, invalid parameter guards).
// Wiring: Drives the real handle_request entry point with raw JSON-RPC lines, exactly as the
// stdio loop does, and parses the returned JSON instead of stubbing tools.

// Builds one tools/call JSON-RPC line from pre-encoded argument JSON.
mpe_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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
mpe_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string) -> string {
	reply := handle_request(mpe_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s must return a JSON-RPC reply", tool)
	return reply
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
mpe_result_obj :: proc(t: ^testing.T, reply: string, label: string) -> (json.Object, bool) {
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
mpe_payload :: proc(t: ^testing.T, reply: string, label: string) -> json.Object {
	res_obj, res_ok := mpe_result_obj(t, reply, label)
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
mpe_is_error :: proc(t: ^testing.T, reply: string, label: string) -> bool {
	res_obj, res_ok := mpe_result_obj(t, reply, label)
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
mpe_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
mpe_payload_num :: proc(obj: json.Object, key: string) -> f64 {
	v, has := obj[key]
	if !has { return 0 }
	#partial switch x in v {
	case json.Float:
		return x
	case json.Integer:
		return f64(x)
	}
	return 0
}

// A valid rounded plate (40x30x6, corner_r 5) exports inline and to disk with 54 ADVANCED_FACE
// entities (2 caps + 52 side walls for four 12-segment arcs) and a STEP file containing faces.
@(test)
test_mpe_rounded_plate_export_inline_and_disk :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	inline_args := `{"shape":"rounded-plate","sx":40,"sy":30,"sz":6,"corner_r":5}`
	inline_reply := mpe_call(t, 931, "cad_export_analytic_step", inline_args)
	testing.expectf(t, !mpe_is_error(t, inline_reply, "inline rounded-plate export"),
		"valid rounded-plate export must not be an error: %s", inline_reply)
	inline_payload := mpe_payload(t, inline_reply, "inline rounded-plate export")
	testing.expect_value(t, mpe_payload_str(inline_payload, "shape"), "rounded-plate")
	testing.expect_value(t, mpe_payload_num(inline_payload, "advanced_face_count"), 54.0)
	testing.expect(t, mpe_payload_num(inline_payload, "bytes") > 0,
		"inline rounded-plate export must report bytes > 0")

	dir := fmt.tprintf("/tmp/hwcad_mpe_plates_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	out_step := fmt.tprintf("%s/rounded_plate.step", dir)

	disk_args := strings.concatenate([]string{
		`{"shape":"rounded-plate","sx":40,"sy":30,"sz":6,"corner_r":5,"out_step":"`,
		out_step,
		`"}`,
	}, context.temp_allocator)
	disk_reply := mpe_call(t, 932, "cad_export_analytic_step", disk_args)
	testing.expectf(t, !mpe_is_error(t, disk_reply, "rounded-plate export to disk"),
		"rounded-plate export with out_step must not be an error: %s", disk_reply)
	disk_payload := mpe_payload(t, disk_reply, "rounded-plate export to disk")
	testing.expect_value(t, mpe_payload_str(disk_payload, "shape"), "rounded-plate")
	testing.expect_value(t, mpe_payload_num(disk_payload, "advanced_face_count"), 54.0)
	testing.expect_value(t, mpe_payload_str(disk_payload, "out_step"), out_step)

	data, rerr := os.read_entire_file_from_path(out_step, context.temp_allocator)
	if rerr != nil {
		testing.expectf(t, false, "rounded-plate out_step must be readable: %v", rerr)
		return
	}
	text := string(data)
	testing.expect(t, strings.contains(text, "ADVANCED_FACE"),
		"rounded-plate disk STEP must contain ADVANCED_FACE")
}

// A valid chamfered plate (40x30x6, chamfer 4) exports inline and to disk with 10
// ADVANCED_FACE entities (2 caps + 8 side walls) and a STEP file containing faces.
@(test)
test_mpe_chamfered_plate_export_inline_and_disk :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	inline_args := `{"shape":"chamfered-plate","sx":40,"sy":30,"sz":6,"chamfer":4}`
	inline_reply := mpe_call(t, 933, "cad_export_analytic_step", inline_args)
	testing.expectf(t, !mpe_is_error(t, inline_reply, "inline chamfered-plate export"),
		"valid chamfered-plate export must not be an error: %s", inline_reply)
	inline_payload := mpe_payload(t, inline_reply, "inline chamfered-plate export")
	testing.expect_value(t, mpe_payload_str(inline_payload, "shape"), "chamfered-plate")
	testing.expect_value(t, mpe_payload_num(inline_payload, "advanced_face_count"), 10.0)
	testing.expect(t, mpe_payload_num(inline_payload, "bytes") > 0,
		"inline chamfered-plate export must report bytes > 0")

	dir := fmt.tprintf("/tmp/hwcad_mpe_plates_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	out_step := fmt.tprintf("%s/chamfered_plate.step", dir)

	disk_args := strings.concatenate([]string{
		`{"shape":"chamfered-plate","sx":40,"sy":30,"sz":6,"chamfer":4,"out_step":"`,
		out_step,
		`"}`,
	}, context.temp_allocator)
	disk_reply := mpe_call(t, 934, "cad_export_analytic_step", disk_args)
	testing.expectf(t, !mpe_is_error(t, disk_reply, "chamfered-plate export to disk"),
		"chamfered-plate export with out_step must not be an error: %s", disk_reply)
	disk_payload := mpe_payload(t, disk_reply, "chamfered-plate export to disk")
	testing.expect_value(t, mpe_payload_str(disk_payload, "shape"), "chamfered-plate")
	testing.expect_value(t, mpe_payload_num(disk_payload, "advanced_face_count"), 10.0)
	testing.expect_value(t, mpe_payload_str(disk_payload, "out_step"), out_step)

	data, rerr := os.read_entire_file_from_path(out_step, context.temp_allocator)
	if rerr != nil {
		testing.expectf(t, false, "chamfered-plate out_step must be readable: %v", rerr)
		return
	}
	text := string(data)
	testing.expect(t, strings.contains(text, "ADVANCED_FACE"),
		"chamfered-plate disk STEP must contain ADVANCED_FACE")
}

// Oversized or negative corner radii and chamfers must all become named tool errors.
@(test)
test_mpe_plates_invalid_params_rejected :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cases := [?]struct {
		label: string
		args:  string
	}{
		{"rounded-plate corner_r too large", `{"shape":"rounded-plate","sx":40,"sy":30,"sz":6,"corner_r":20}`},
		{"chamfered-plate chamfer too large", `{"shape":"chamfered-plate","sx":40,"sy":30,"sz":6,"chamfer":15}`},
		{"rounded-plate negative corner_r", `{"shape":"rounded-plate","sx":40,"sy":30,"sz":6,"corner_r":-2}`},
		{"chamfered-plate negative chamfer", `{"shape":"chamfered-plate","sx":40,"sy":30,"sz":6,"chamfer":-2}`},
	}
	for c, i in cases {
		reply := mpe_call(t, 940 + i, "cad_export_analytic_step", c.args)
		testing.expectf(t, mpe_is_error(t, reply, c.label), "plate guard '%s' must be an error: %s", c.label, reply)
	}
}
