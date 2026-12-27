package mcp

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:brep"
import "hwcad:mesh"

// Role: End-to-end tests for `cad_reverse_brep_step` corner detection on tessellated plate meshes:
// a chamfered plate must recover chamfer_mm with faces == 10 and holes == 0, while a rounded
// plate must recover corner_r_mm with chamfer_mm == 0.
// Wiring: brep.tbrep_make_chamfered_plate / brep.tbrep_make_rounded_plate -> tbrep_tessellate ->
//         mesh.stl_encode_binary -> disk STL -> handle_request("cad_reverse_brep_step") ->
//         parsed JSON payload plus the written AP242 STEP file.

// Builds one tools/call JSON-RPC line from pre-encoded argument JSON.
mrc_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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

// JSON string member (`"key":"value"`).
mrc_str :: proc(key: string, value: string) -> string {
	return strings.concatenate({`"`, key, `":`, fmt.tprintf("%q", value)}, context.temp_allocator)
}

// Joins already-encoded members into one JSON object.
mrc_obj :: proc(members: ..string) -> string {
	sb := strings.builder_make(context.temp_allocator)
	strings.write_byte(&sb, '{')
	for member, i in members {
		if i > 0 { strings.write_byte(&sb, ',') }
		strings.write_string(&sb, member)
	}
	strings.write_byte(&sb, '}')
	return strings.to_string(sb)
}

// Calls one tool through handle_request and returns the raw JSON-RPC reply.
mrc_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string, hint: string) -> string {
	reply := handle_request(mrc_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s: %s must return a JSON-RPC reply", hint, tool)
	return reply
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
mrc_result_obj :: proc(t: ^testing.T, reply: string, hint: string) -> (json.Object, bool) {
	root, perr := json.parse_string(reply, .JSON, true, context.temp_allocator)
	if perr != .None {
		testing.expectf(t, false, "%s: reply must be valid JSON (err=%v): %s", hint, perr, reply)
		return {}, false
	}
	root_obj, root_ok := root.(json.Object)
	if !root_ok {
		testing.expectf(t, false, "%s: reply must be a JSON object: %s", hint, reply)
		return {}, false
	}
	res_obj, res_ok := root_obj["result"].(json.Object)
	if !res_ok {
		testing.expectf(t, false, "%s: reply must carry a result object: %s", hint, reply)
		return {}, false
	}
	return res_obj, true
}

// Reads the decoded tool payload carried in result.content[0].text.
mrc_payload :: proc(t: ^testing.T, reply: string, hint: string) -> json.Object {
	res_obj, res_ok := mrc_result_obj(t, reply, hint)
	if !res_ok { return {} }
	content, content_ok := res_obj["content"].(json.Array)
	if !content_ok || len(content) == 0 {
		testing.expectf(t, false, "%s: result must carry a non-empty content array: %s", hint, reply)
		return {}
	}
	first, first_ok := content[0].(json.Object)
	if !first_ok {
		testing.expectf(t, false, "%s: content entries must be objects: %s", hint, reply)
		return {}
	}
	text, text_ok := first["text"].(json.String)
	if !text_ok {
		testing.expectf(t, false, "%s: content must carry a text field: %s", hint, reply)
		return {}
	}
	payload, perr := json.parse_string(string(text), .JSON, true, context.temp_allocator)
	if perr != .None {
		testing.expectf(t, false, "%s: payload must be valid JSON (err=%v): %s", hint, perr, string(text))
		return {}
	}
	payload_obj, payload_ok := payload.(json.Object)
	if !payload_ok {
		testing.expectf(t, false, "%s: payload must be a JSON object: %s", hint, string(text))
		return {}
	}
	return payload_obj
}

// Reads the boolean `isError` flag from a tool result; malformed results fail the test.
mrc_is_error :: proc(t: ^testing.T, reply: string, hint: string) -> bool {
	res_obj, res_ok := mrc_result_obj(t, reply, hint)
	if !res_ok { return false }
	err_v, has_err := res_obj["isError"]
	if !has_err {
		testing.expectf(t, false, "%s: result must carry isError: %s", hint, reply)
		return false
	}
	is_err, is_bool := err_v.(json.Boolean)
	if !is_bool {
		testing.expectf(t, false, "%s: result isError must be a boolean: %s", hint, reply)
		return false
	}
	return bool(is_err)
}

// String field of a parsed tool payload ("" when absent or not a JSON string).
mrc_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
mrc_payload_num :: proc(obj: json.Object, key: string) -> f64 {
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

// A 60x40x8 chamfered plate (chamfer 5) tessellated to binary STL must reverse into a
// 10-face, hole-free solid with chamfer_mm 5.0 and corner_r_mm 0.0, writing ADVANCED_FACE STEP.
@(test)
test_mrc_reverse_brep_detects_chamfered_plate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	dir := fmt.tprintf("/tmp/hwcad_mrc_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	in_stl := fmt.tprintf("%s/cp.stl", dir)
	out_step := fmt.tprintf("%s/cp.step", dir)

	solid, made := brep.tbrep_make_chamfered_plate("mrc_cp", {0, 0, 0}, 60, 40, 8, 5, context.temp_allocator)
	testing.expect(t, made, "mrc_cp: tbrep_make_chamfered_plate must build the 60x40x8 c=5 plate")
	if !made { return }
	defer brep.tbrep_destroy(&solid)

	m, tok := brep.tbrep_tessellate(&solid, 32, context.temp_allocator)
	testing.expect(t, tok, "mrc_cp: tbrep_tessellate must mesh the chamfered plate")
	if !tok { return }
	defer mesh.mesh_destroy(&m)

	stl_bytes := mesh.stl_encode_binary(&m, "mrc_cp", context.temp_allocator)
	testing.expectf(t, len(stl_bytes) > 0, "mrc_cp: binary STL must be non-empty")
	if len(stl_bytes) == 0 { return }
	werr := os.write_entire_file_from_bytes(in_stl, stl_bytes)
	testing.expectf(t, werr == nil, "mrc_cp: write STL '%s': %v", in_stl, werr)
	if werr != nil { return }

	hint := "reverse_brep chamfered plate"
	args := mrc_obj(mrc_str("path", in_stl), mrc_str("out_step", out_step))
	reply := mrc_call(t, 980, "cad_reverse_brep_step", args, hint)
	testing.expectf(t, !mrc_is_error(t, reply, hint), "%s: reverse-brep must not be an error: %s", hint, reply)
	payload := mrc_payload(t, reply, hint)

	testing.expect_value(t, mrc_payload_num(payload, "faces"), 10.0)
	testing.expect_value(t, mrc_payload_num(payload, "holes"), 0.0)
	chamfer := mrc_payload_num(payload, "chamfer_mm")
	testing.expectf(t, math.abs(chamfer - 5.0) < 0.01,
		"%s: chamfer_mm must be 5.0 +- 0.01, got %g: %s", hint, chamfer, reply)
	testing.expect_value(t, mrc_payload_num(payload, "corner_r_mm"), 0.0)
	testing.expectf(t, mrc_payload_num(payload, "bytes") > 0,
		"%s: bytes must be > 0: %s", hint, reply)
	testing.expect_value(t, mrc_payload_str(payload, "out_step"), out_step)

	testing.expectf(t, os.exists(out_step), "%s: out_step '%s' must exist", hint, out_step)
	data, rerr := os.read_entire_file_from_path(out_step, context.temp_allocator)
	if rerr != nil {
		testing.expectf(t, false, "%s: out_step must be readable: %v", hint, rerr)
		return
	}
	testing.expect(t, strings.contains(string(data), "ADVANCED_FACE"),
		"mrc_cp: disk STEP must contain ADVANCED_FACE")
}

// A 42.3x42.3x5 rounded plate (R3 corners, 24 arc segments) tessellated to binary STL must
// reverse into a solid with corner_r_mm 3.0 and chamfer_mm 0.0, writing ADVANCED_FACE STEP.
@(test)
test_mrc_reverse_brep_detects_rounded_plate_zero_chamfer :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	dir := fmt.tprintf("/tmp/hwcad_mrc_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	in_stl := fmt.tprintf("%s/rp.stl", dir)
	out_step := fmt.tprintf("%s/rp.step", dir)

	solid, made := brep.tbrep_make_rounded_plate("mrc_rp", {0, 0, 0}, 42.3, 42.3, 5, 3, 24, context.temp_allocator)
	testing.expect(t, made, "mrc_rp: tbrep_make_rounded_plate must build the 42.3x42.3x5 R3 plate")
	if !made { return }
	defer brep.tbrep_destroy(&solid)

	m, tok := brep.tbrep_tessellate(&solid, 32, context.temp_allocator)
	testing.expect(t, tok, "mrc_rp: tbrep_tessellate must mesh the rounded plate")
	if !tok { return }
	defer mesh.mesh_destroy(&m)

	stl_bytes := mesh.stl_encode_binary(&m, "mrc_rp", context.temp_allocator)
	testing.expectf(t, len(stl_bytes) > 0, "mrc_rp: binary STL must be non-empty")
	if len(stl_bytes) == 0 { return }
	werr := os.write_entire_file_from_bytes(in_stl, stl_bytes)
	testing.expectf(t, werr == nil, "mrc_rp: write STL '%s': %v", in_stl, werr)
	if werr != nil { return }

	hint := "reverse_brep rounded plate"
	args := mrc_obj(mrc_str("path", in_stl), mrc_str("out_step", out_step))
	reply := mrc_call(t, 981, "cad_reverse_brep_step", args, hint)
	testing.expectf(t, !mrc_is_error(t, reply, hint), "%s: reverse-brep must not be an error: %s", hint, reply)
	payload := mrc_payload(t, reply, hint)

	corner := mrc_payload_num(payload, "corner_r_mm")
	testing.expectf(t, math.abs(corner - 3.0) < 0.05,
		"%s: corner_r_mm must be 3.0 +- 0.05, got %g: %s", hint, corner, reply)
	testing.expect_value(t, mrc_payload_num(payload, "chamfer_mm"), 0.0)
	testing.expect_value(t, mrc_payload_str(payload, "out_step"), out_step)

	testing.expectf(t, os.exists(out_step), "%s: out_step '%s' must exist", hint, out_step)
	data, rerr := os.read_entire_file_from_path(out_step, context.temp_allocator)
	if rerr != nil {
		testing.expectf(t, false, "%s: out_step must be readable: %v", hint, rerr)
		return
	}
	testing.expect(t, strings.contains(string(data), "ADVANCED_FACE"),
		"mrc_rp: disk STEP must contain ADVANCED_FACE")
}
