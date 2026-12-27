package mcp

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:strings"
import "core:testing"

// Role: End-to-end tests for the T-slot plate / stair-block mechanical STEP exports and the
// `cad_tbrep_euler_check` MCP tool.
// Wiring: Drives the real handle_request entry point with raw JSON-RPC lines, exactly as the
// stdio loop does, and parses the returned JSON instead of stubbing tools.

// Builds one tools/call JSON-RPC line from pre-encoded argument JSON.
meul_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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
meul_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string) -> string {
	reply := handle_request(meul_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s must return a JSON-RPC reply", tool)
	return reply
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
meul_result_obj :: proc(t: ^testing.T, reply: string, label: string) -> (json.Object, bool) {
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
meul_payload :: proc(t: ^testing.T, reply: string, label: string) -> json.Object {
	res_obj, res_ok := meul_result_obj(t, reply, label)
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
meul_is_error :: proc(t: ^testing.T, reply: string, label: string) -> bool {
	res_obj, res_ok := meul_result_obj(t, reply, label)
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
meul_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
meul_payload_num :: proc(obj: json.Object, key: string) -> f64 {
	v, has := obj[key]
	if !has { return 0 }
	n, n_ok := mcp_num_value(v)
	if !n_ok { return 0 }
	return n
}

// Finite integer field of a parsed tool payload, failing the test when absent or non-integral.
meul_int_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> (val: int, ok: bool) {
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

// Verifies one cad_tbrep_euler_check payload: shape echo, valid flag, and exact Euler data.
meul_check_euler_payload :: proc(
	t: ^testing.T,
	payload: json.Object,
	label, want_shape: string,
	want_chi, want_genus: int,
) {
	testing.expect_value(t, meul_payload_str(payload, "shape"), want_shape)
	valid_v, has_valid := payload["valid"]
	valid, valid_bool := valid_v.(json.Boolean)
	testing.expectf(t, has_valid && valid_bool && bool(valid), "%s: valid must be true, got %v", label, valid_v)

	verts, verts_ok := meul_int_field(t, payload, "vertices", label)
	edges, edges_ok := meul_int_field(t, payload, "edges", label)
	faces, faces_ok := meul_int_field(t, payload, "faces", label)
	testing.expectf(t, verts_ok && verts > 0, "%s: vertices must be > 0", label)
	testing.expectf(t, edges_ok && edges > 0, "%s: edges must be > 0", label)
	testing.expectf(t, faces_ok && faces > 0, "%s: faces must be > 0", label)

	chi, chi_ok := meul_int_field(t, payload, "euler_chi", label)
	genus, genus_ok := meul_int_field(t, payload, "genus", label)
	testing.expectf(t, chi_ok && chi == want_chi, "%s: euler_chi must be %d, got %d", label, want_chi, chi)
	testing.expectf(t, genus_ok && genus == want_genus, "%s: genus must be %d, got %d", label, want_genus, genus)
}

// A T-slot plate exports with 14 exact ADVANCED_FACE entities and a 3-step stair block with
// 10; both report the echoed shape, a positive STEP byte count, and no tool error.
@(test)
test_meul_export_mech_tslot_and_stair :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cases := [?]struct {
		shape: string
		args:  string
		faces: int
	}{
		{"tslot-plate", `{"shape":"tslot-plate","length":60,"width":40,"height":24,"mouth_w":10,"neck_h":6,"slot_w":18,"slot_h":10}`, 14},
		{"stair-block", `{"shape":"stair-block","width":30,"run_x":10,"rise_z":8,"steps":3}`, 10},
	}
	for c, i in cases {
		reply := meul_call(t, 1000 + i, "cad_export_mech_step", c.args)
		label := c.shape
		testing.expectf(t, !meul_is_error(t, reply, label),
			"valid %s export must not be an error: %s", c.shape, reply)
		payload := meul_payload(t, reply, label)
		testing.expect_value(t, meul_payload_str(payload, "shape"), c.shape)
		testing.expect_value(t, meul_payload_num(payload, "advanced_face_count"), f64(c.faces))
		testing.expect(t, meul_payload_num(payload, "bytes") > 0,
			fmt.tprintf("%s export must report bytes > 0", c.shape))
	}
}

// cad_tbrep_euler_check reports chi=2 genus=0 for closed genus-0 solids and chi=0 genus=1
// for through-bored tube and flange-bushing solids.
@(test)
test_meul_euler_check_genus_zero_and_one :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cases := [?]struct {
		shape: string
		args:  string
		chi:   int
		genus: int
	}{
		{"box", `{"shape":"box","sx":20,"sy":12,"sz":6}`, 2, 0},
		{"l-bracket", `{"shape":"l-bracket","width":30,"leg_x":40,"leg_z":30,"t":4}`, 2, 0},
		{"pocket-plate", `{"shape":"pocket-plate","sx":60,"sy":40,"sz":12,"px":15,"py":10,"pw":30,"pd":20,"pdepth":6}`, 2, 0},
		{"tslot-plate", `{"shape":"tslot-plate","length":60,"width":40,"height":24,"mouth_w":10,"neck_h":6,"slot_w":18,"slot_h":10}`, 2, 0},
		{"tube", `{"shape":"tube","outer_r":10,"inner_r":6,"h":20}`, 0, 1},
		{"flange-bushing", `{"shape":"flange-bushing","flange_r":20,"boss_r":12,"bore_r":6,"flange_h":5,"boss_h":10}`, 0, 1},
	}
	for c, i in cases {
		reply := meul_call(t, 1010 + i, "cad_tbrep_euler_check", c.args)
		label := fmt.tprintf("cad_tbrep_euler_check %s", c.shape)
		testing.expectf(t, !meul_is_error(t, reply, label),
			"valid %s Euler check must not be an error: %s", c.shape, reply)
		payload := meul_payload(t, reply, label)
		meul_check_euler_payload(t, payload, label, c.shape, c.chi, c.genus)
	}
}

// Unknown shapes and tubes whose inner radius is not strictly smaller than the outer radius
// must be rejected as named tool errors.
@(test)
test_meul_euler_check_invalid_rejected :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cases := [?]struct {
		label: string
		args:  string
	}{
		{"unknown shape", `{"shape":"hex-nut"}`},
		{"tube inner_r equals outer_r", `{"shape":"tube","outer_r":10,"inner_r":10,"h":20}`},
		{"tube inner_r exceeds outer_r", `{"shape":"tube","outer_r":10,"inner_r":12,"h":20}`},
	}
	for c, i in cases {
		reply := meul_call(t, 1020 + i, "cad_tbrep_euler_check", c.args)
		testing.expectf(t, meul_is_error(t, reply, c.label), "case '%s' must be an error: %s", c.label, reply)
	}
}
