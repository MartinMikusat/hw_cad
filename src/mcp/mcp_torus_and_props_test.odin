package mcp

import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:strings"
import "core:testing"

// Role: End-to-end tests for the analytic torus STEP export on the MCP surface and the
// advertised tool inventory: `cad_export_analytic_step` (torus valid inline + disk write,
// torus guard failures) and `tools/list` (exact count, unique names, complete schemas).
// Wiring: Drives the real handle_request entry point with raw JSON-RPC lines, exactly as the
// stdio loop does, and parses the returned JSON instead of stubbing tools.

// Builds one tools/call JSON-RPC line from pre-encoded argument JSON.
mtp_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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
mtp_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string) -> string {
	reply := handle_request(mtp_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s must return a JSON-RPC reply", tool)
	return reply
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
mtp_result_obj :: proc(t: ^testing.T, reply: string, label: string) -> (json.Object, bool) {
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
mtp_payload :: proc(t: ^testing.T, reply: string, label: string) -> json.Object {
	res_obj, res_ok := mtp_result_obj(t, reply, label)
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
mtp_is_error :: proc(t: ^testing.T, reply: string, label: string) -> bool {
	res_obj, res_ok := mtp_result_obj(t, reply, label)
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
mtp_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
mtp_payload_num :: proc(obj: json.Object, key: string) -> f64 {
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

// A valid torus (r = 20, minor_r = 5) exports inline and to disk with one ADVANCED_FACE and a
// complete ISO 10303-21 solid body containing the toroidal surface entity.
@(test)
test_mtp_export_torus_valid_and_disk_write :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	inline_args := `{"shape":"torus","r":20,"minor_r":5}`
	inline_reply := mtp_call(t, 901, "cad_export_analytic_step", inline_args)
	testing.expectf(t, !mtp_is_error(t, inline_reply, "inline torus export"),
		"valid torus export must not be an error: %s", inline_reply)
	inline_payload := mtp_payload(t, inline_reply, "inline torus export")
	testing.expect_value(t, mtp_payload_str(inline_payload, "shape"), "torus")
	testing.expect_value(t, mtp_payload_num(inline_payload, "advanced_face_count"), 1.0)
	testing.expect(t, mtp_payload_num(inline_payload, "bytes") > 0, "inline torus export must report bytes > 0")

	out_step := "/tmp/hw_cad_mtp_torus_export.step"
	_ = os.remove(out_step)
	defer _ = os.remove(out_step)

	disk_args := strings.concatenate([]string{`{"shape":"torus","r":20,"minor_r":5,"out_step":"`, out_step, `"}`}, context.temp_allocator)
	disk_reply := mtp_call(t, 902, "cad_export_analytic_step", disk_args)
	testing.expectf(t, !mtp_is_error(t, disk_reply, "torus export to disk"),
		"torus export with out_step must not be an error: %s", disk_reply)
	disk_payload := mtp_payload(t, disk_reply, "torus export to disk")
	testing.expect_value(t, mtp_payload_str(disk_payload, "shape"), "torus")
	testing.expect_value(t, mtp_payload_num(disk_payload, "advanced_face_count"), 1.0)
	testing.expect_value(t, mtp_payload_str(disk_payload, "out_step"), out_step)

	data, rerr := os.read_entire_file_from_path(out_step, context.temp_allocator)
	if rerr != nil {
		testing.expectf(t, false, "torus out_step must be readable: %v", rerr)
		return
	}
	text := string(data)
	testing.expect(t, strings.contains(text, "TOROIDAL_SURFACE"), "disk STEP must contain TOROIDAL_SURFACE")
	testing.expect(t, strings.contains(text, "ADVANCED_FACE"), "disk STEP must contain ADVANCED_FACE")
	testing.expect(t, strings.contains(text, "MANIFOLD_SOLID_BREP"), "disk STEP must contain MANIFOLD_SOLID_BREP")
}

// Degenerate torus requests (minor_r >= r, minor_r == 0, negative r, missing minor_r) must all
// become named tool errors and never write a file.
@(test)
test_mtp_export_torus_invalid_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	out_step := "/tmp/hw_cad_mtp_torus_guard.step"
	_ = os.remove(out_step)
	defer _ = os.remove(out_step)

	cases := [?]struct {
		label: string
		args:  string
	}{
		{"minor_r equal to r", `{"shape":"torus","r":20,"minor_r":20,"out_step":"/tmp/hw_cad_mtp_torus_guard.step"}`},
		{"minor_r greater than r", `{"shape":"torus","r":20,"minor_r":25,"out_step":"/tmp/hw_cad_mtp_torus_guard.step"}`},
		{"minor_r zero", `{"shape":"torus","r":20,"minor_r":0,"out_step":"/tmp/hw_cad_mtp_torus_guard.step"}`},
		{"negative r", `{"shape":"torus","r":-20,"minor_r":5,"out_step":"/tmp/hw_cad_mtp_torus_guard.step"}`},
		{"missing minor_r", `{"shape":"torus","r":20,"out_step":"/tmp/hw_cad_mtp_torus_guard.step"}`},
	}
	for c, i in cases {
		reply := mtp_call(t, 910 + i, "cad_export_analytic_step", c.args)
		testing.expectf(t, mtp_is_error(t, reply, c.label), "torus guard '%s' must be an error: %s", c.label, reply)
	}
	testing.expect(t, !os.exists(out_step), "a rejected torus export must not write out_step")
}

// tools/list must advertise exactly 68 tools, each with a non-empty name and description, an
// object inputSchema, and no duplicate names.
@(test)
test_mtp_all_65_tools_schema_unique_and_valid :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	reply := handle_request(`{"jsonrpc":"2.0","id":920,"method":"tools/list"}`, context.temp_allocator)
	root, perr := json.parse_string(reply, .JSON, true, context.temp_allocator)
	testing.expectf(t, perr == .None, "tools/list must emit valid JSON (err=%v): %s", perr, reply)
	if perr != .None { return }
	root_obj, root_ok := root.(json.Object)
	if !root_ok {
		testing.expect(t, false, "tools/list reply must be a JSON object")
		return
	}
	res_obj, res_ok := root_obj["result"].(json.Object)
	if !res_ok {
		testing.expect(t, false, "tools/list reply must carry a result object")
		return
	}
	tools, tools_ok := res_obj["tools"].(json.Array)
	if !tools_ok {
		testing.expect(t, false, "tools/list result must carry a tools array")
		return
	}
	testing.expect_value(t, len(tools), 68)

	seen := make(map[string]bool, 68, context.temp_allocator)
	for tool_v, i in tools {
		tool_obj, tool_ok := tool_v.(json.Object)
		if !tool_ok {
			testing.expectf(t, false, "tool %d must be a JSON object", i)
			continue
		}

		name_str := ""
		if name_v, has_name := tool_obj["name"]; has_name {
			if s, s_ok := name_v.(json.String); s_ok { name_str = string(s) }
		}
		testing.expectf(t, len(name_str) > 0, "tool %d must have a non-empty name", i)

		desc_str := ""
		if desc_v, has_desc := tool_obj["description"]; has_desc {
			if s, s_ok := desc_v.(json.String); s_ok { desc_str = string(s) }
		}
		testing.expectf(t, len(desc_str) > 0, "tool %q must have a non-empty description", name_str)

		schema_type := ""
		if schema_v, has_schema := tool_obj["inputSchema"]; has_schema {
			if schema_obj, s_ok := schema_v.(json.Object); s_ok {
				if type_v, has_type := schema_obj["type"]; has_type {
					if s, t_ok := type_v.(json.String); t_ok { schema_type = string(s) }
				}
			}
		}
		testing.expectf(t, schema_type == "object",
			"tool %q inputSchema.type must be \"object\", got %q", name_str, schema_type)

		if len(name_str) > 0 {
			if _, dup := seen[name_str]; dup {
				testing.expectf(t, false, "duplicate tool name %q at index %d", name_str, i)
			}
			seen[name_str] = true
		}
	}
}
