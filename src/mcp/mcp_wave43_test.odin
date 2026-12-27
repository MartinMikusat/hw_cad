package mcp

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:strings"
import "core:testing"

// Role: End-to-end tests for the stepped-shaft / slotted-plate / c-channel / angle-gusset
//       mechanical STEP exports and their `cad_tbrep_euler_check` cases.
// Wiring: Drives the real handle_request entry point with raw JSON-RPC lines, exactly as the
//         stdio loop does, and parses the returned JSON instead of stubbing tools.

// Builds one tools/call JSON-RPC line from pre-encoded argument JSON.
mw43_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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
mw43_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string) -> string {
	reply := handle_request(mw43_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s must return a JSON-RPC reply", tool)
	return reply
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
mw43_result_obj :: proc(t: ^testing.T, reply: string, label: string) -> (json.Object, bool) {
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
mw43_payload :: proc(t: ^testing.T, reply: string, label: string) -> json.Object {
	res_obj, res_ok := mw43_result_obj(t, reply, label)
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
mw43_is_error :: proc(t: ^testing.T, reply: string, label: string) -> bool {
	res_obj, res_ok := mw43_result_obj(t, reply, label)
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
mw43_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
mw43_payload_num :: proc(obj: json.Object, key: string) -> f64 {
	v, has := obj[key]
	if !has { return 0 }
	n, n_ok := mcp_num_value(v)
	if !n_ok { return 0 }
	return n
}

// Finite integer field of a parsed tool payload, failing the test when absent or non-integral.
mw43_int_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> (val: int, ok: bool) {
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
mw43_bool_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> (val: bool, ok: bool) {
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

// The stepped-shaft, slotted-plate, c-channel, and angle-gusset mechanical shapes export with
// 7, 10, 14, and 5 exact ADVANCED_FACE entities, and cad_tbrep_euler_check confirms their
// Euler characteristic and genus.
@(test)
test_mw43_export_and_euler_wave42_shapes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	export_cases := [?]struct {
		shape: string
		args:  string
		faces: int
	}{
		{"stepped-shaft", `{"shape":"stepped-shaft","r1":15,"h1":10,"r2":10,"h2":20,"r3":6,"h3":12}`, 7},
		{"slotted-plate", `{"shape":"slotted-plate","sx":60,"sy":40,"sz":8,"slot_x":15,"slot_y":12,"slot_w":30,"slot_d":16}`, 10},
		{"c-channel", `{"shape":"c-channel","length":60,"width":40,"height":30,"lip":8,"t":3}`, 14},
		{"angle-gusset", `{"shape":"angle-gusset","thickness":5,"leg_x":24,"leg_z":18}`, 5},
	}
	for c, i in export_cases {
		reply := mw43_call(t, 4300 + i, "cad_export_mech_step", c.args)
		label := fmt.tprintf("mw43 export %s", c.shape)
		testing.expectf(t, !mw43_is_error(t, reply, label),
			"valid %s export must not be an error: %s", c.shape, reply)
		payload := mw43_payload(t, reply, label)
		testing.expect_value(t, mw43_payload_str(payload, "shape"), c.shape)
		testing.expect_value(t, mw43_payload_num(payload, "advanced_face_count"), f64(c.faces))
		testing.expectf(t, mw43_payload_num(payload, "bytes") > 0,
			"%s export must report bytes > 0", c.shape)
	}

	euler_cases := [?]struct {
		shape: string
		args:  string
		chi:   int
		genus: int
	}{
		{"stepped-shaft", `{"shape":"stepped-shaft","r1":15,"h1":10,"r2":10,"h2":20,"r3":6,"h3":12,"grid_res":32}`, 2, 0},
		{"slotted-plate", `{"shape":"slotted-plate","sx":60,"sy":40,"sz":8,"slot_x":15,"slot_y":12,"slot_w":30,"slot_d":16}`, 0, 1},
		{"c-channel", `{"shape":"c-channel","length":60,"width":40,"height":30,"lip":8,"t":3}`, 2, 0},
		{"angle-gusset", `{"shape":"angle-gusset","thickness":5,"leg_x":24,"leg_z":18}`, 2, 0},
	}
	for c, i in euler_cases {
		reply := mw43_call(t, 4310 + i, "cad_tbrep_euler_check", c.args)
		label := fmt.tprintf("mw43 euler %s", c.shape)
		testing.expectf(t, !mw43_is_error(t, reply, label),
			"valid %s euler check must not be an error: %s", c.shape, reply)
		payload := mw43_payload(t, reply, label)
		testing.expect_value(t, mw43_payload_str(payload, "shape"), c.shape)

		valid, valid_ok := mw43_bool_field(t, payload, "valid", label)
		testing.expectf(t, valid_ok && valid, "%s: valid must be true", label)

		chi, chi_ok := mw43_int_field(t, payload, "euler_chi", label)
		genus, genus_ok := mw43_int_field(t, payload, "genus", label)
		testing.expectf(t, chi_ok && chi == c.chi, "%s: euler_chi must be %d, got %d", label, c.chi, chi)
		testing.expectf(t, genus_ok && genus == c.genus, "%s: genus must be %d, got %d", label, c.genus, genus)
	}
}
