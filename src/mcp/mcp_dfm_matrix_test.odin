package mcp

import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:brep"
import "hwcad:mesh"

// Role: End-to-end tests for the dovetail-plate / rib-plate mechanical shapes and the
// cad_dfm_matrix MCP tool (all four DFM v2 processes from one shared mesh/BVH/thickness/v1 pass).
// Wiring: Drives the real handle_request entry point with raw JSON-RPC lines, exactly as the
// stdio loop does, and parses the returned JSON instead of stubbing tools.

// Builds one tools/call JSON-RPC line from pre-encoded argument JSON.
mdm_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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
mdm_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string) -> string {
	reply := handle_request(mdm_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s must return a JSON-RPC reply", tool)
	return reply
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
mdm_result_obj :: proc(t: ^testing.T, reply: string, label: string) -> (json.Object, bool) {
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
mdm_payload :: proc(t: ^testing.T, reply: string, label: string) -> json.Object {
	res_obj, res_ok := mdm_result_obj(t, reply, label)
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
mdm_is_error :: proc(t: ^testing.T, reply: string, label: string) -> bool {
	res_obj, res_ok := mdm_result_obj(t, reply, label)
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
mdm_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
mdm_payload_num :: proc(obj: json.Object, key: string) -> f64 {
	v, has := obj[key]
	if !has { return 0 }
	n, n_ok := mcp_num_value(v)
	if !n_ok { return 0 }
	return n
}

// Presents and finite-checks one numeric payload field; absent or non-finite fails the test.
mdm_num_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> (val: f64, ok: bool) {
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

// Requires a boolean payload field to exist and be a JSON boolean.
mdm_bool_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> bool {
	v, has := obj[key]
	if !has {
		testing.expectf(t, false, "%s: payload must carry '%s'", label, key)
		return false
	}
	b, is_bool := v.(json.Boolean)
	if !is_bool {
		testing.expectf(t, false, "%s: '%s' must be a boolean", label, key)
		return false
	}
	return bool(b)
}

// Verifies one DFM matrix process row: ok boolean, non-negative finite error/warning counts,
// and every named metric present and finite.
mdm_check_process_row :: proc(t: ^testing.T, results: json.Object, key, label: string, metrics: []string) {
	v, has := results[key]
	if !has {
		testing.expectf(t, false, "%s: results must carry '%s'", label, key)
		return
	}
	row, row_ok := v.(json.Object)
	if !row_ok {
		testing.expectf(t, false, "%s: results.%s must be an object", label, key)
		return
	}
	row_label := fmt.tprintf("%s results.%s", label, key)
	_ = mdm_bool_field(t, row, "ok", row_label)
	for count_key in ([]string{"errors", "warnings"}) {
		n, n_ok := mdm_num_field(t, row, count_key, row_label)
		testing.expectf(t, n_ok && n >= 0, "%s: '%s' must be finite and >= 0", row_label, count_key)
	}
	for metric_key in metrics {
		n, n_ok := mdm_num_field(t, row, metric_key, row_label)
		testing.expectf(t, n_ok && n >= 0, "%s: '%s' must be finite and >= 0", row_label, metric_key)
	}
}

// Dovetail plates and rib plates export with 10 analytic faces each, and the half-edge bridge
// reports Euler characteristic 2, genus 0, validity true for both shapes.
@(test)
test_mdm_export_dovetail_and_rib_and_euler :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	export_cases := [?]struct {
		shape: string
		args:  string
		faces: int
	}{
		{"dovetail-plate", `{"shape":"dovetail-plate","length":60,"width":40,"height":20,"top_w":10,"bot_w":18,"slot_depth":8}`, 10},
		{"rib-plate", `{"shape":"rib-plate","length":60,"width":40,"base_h":4,"rib_t":2.5,"rib_h":12}`, 10},
	}
	for c, i in export_cases {
		label := fmt.tprintf("%s export", c.shape)
		reply := mdm_call(t, 980 + i, "cad_export_mech_step", c.args)
		testing.expectf(t, !mdm_is_error(t, reply, label),
			"valid %s export must not be an error: %s", c.shape, reply)
		payload := mdm_payload(t, reply, label)
		testing.expect_value(t, mdm_payload_str(payload, "shape"), c.shape)
		testing.expect_value(t, mdm_payload_num(payload, "advanced_face_count"), f64(c.faces))
		testing.expect(t, mdm_payload_num(payload, "bytes") > 0,
			fmt.tprintf("%s export must report bytes > 0", c.shape))
	}

	euler_cases := [?]struct {
		shape: string
		args:  string
	}{
		{"dovetail-plate", `{"shape":"dovetail-plate","length":60,"width":40,"height":20,"top_w":10,"bot_w":18,"slot_depth":8,"grid_res":16}`},
		{"rib-plate", `{"shape":"rib-plate","length":60,"width":40,"base_h":4,"rib_t":2.5,"rib_h":12,"grid_res":16}`},
	}
	for c, i in euler_cases {
		label := fmt.tprintf("%s euler", c.shape)
		reply := mdm_call(t, 982 + i, "cad_tbrep_euler_check", c.args)
		testing.expectf(t, !mdm_is_error(t, reply, label),
			"valid %s euler check must not be an error: %s", c.shape, reply)
		payload := mdm_payload(t, reply, label)
		testing.expect_value(t, mdm_payload_str(payload, "shape"), c.shape)
		testing.expect_value(t, mdm_payload_num(payload, "euler_chi"), 2.0)
		testing.expect_value(t, mdm_payload_num(payload, "genus"), 0.0)
		testing.expect(t, mdm_bool_field(t, payload, "valid", label),
			fmt.tprintf("%s euler check must report valid=true", c.shape))
	}
}

// A dovetail plate tessellated to a temporary binary STL drives cad_dfm_matrix with resin=pc and
// tech=fdm: the call succeeds, emits valid JSON with all four process rows and finite numeric
// fields, reports tri_count > 0, and cleans up its temp directory.
@(test)
test_mdm_dfm_matrix_all_four_processes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	solid, made := brep.tbrep_make_dovetail_plate(
		"mdm_dovetail_plate",
		{0, 0, 0},
		60,
		40,
		20,
		10,
		18,
		8,
		context.temp_allocator,
	)
	testing.expect(t, made, "mdm: dovetail-plate solid must build")
	if !made { return }
	defer brep.tbrep_destroy(&solid)

	m, tess_ok := brep.tbrep_tessellate(&solid, 32, context.temp_allocator)
	testing.expect(t, tess_ok, "mdm: dovetail-plate solid must tessellate")
	if !tess_ok { return }
	defer mesh.mesh_destroy(&m)

	stl_bytes := mesh.stl_encode_binary(&m, "mdm_dovetail_plate", context.temp_allocator)
	defer delete(stl_bytes, context.temp_allocator)
	testing.expect(t, len(stl_bytes) > 0, "mdm: tessellated dovetail plate must encode to binary STL")
	if len(stl_bytes) == 0 { return }

	dir := fmt.tprintf("/tmp/hwcad_mdm_dfm_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	stl_path := fmt.tprintf("%s/dovetail_plate.stl", dir)
	if werr := os.write_entire_file_from_bytes(stl_path, stl_bytes); werr != nil {
		testing.expectf(t, false, "mdm: failed to write temp STL '%s': %v", stl_path, werr)
		return
	}
	testing.expect(t, os.exists(stl_path), "mdm: temp STL must exist on disk")

	args := strings.concatenate([]string{
		`{"path":"`, stl_path, `","resin":"pc","tech":"fdm"}`,
	}, context.temp_allocator)
	reply := mdm_call(t, 984, "cad_dfm_matrix", args)
	label := "cad_dfm_matrix"
	testing.expectf(t, !mdm_is_error(t, reply, label),
		"valid cad_dfm_matrix call must not be an error: %s", reply)
	payload := mdm_payload(t, reply, label)

	testing.expect_value(t, mdm_payload_str(payload, "path"), stl_path)
	_ = mdm_bool_field(t, payload, "all_ok", label)

	tri, tri_ok := mdm_num_field(t, payload, "tri_count", label)
	testing.expectf(t, tri_ok && tri > 0, "%s: tri_count must be finite and > 0", label)
	vol, vol_ok := mdm_num_field(t, payload, "volume_mm3", label)
	testing.expectf(t, vol_ok && vol > 0, "%s: volume_mm3 must be finite and > 0", label)

	results_v, has_results := payload["results"]
	results, results_ok := results_v.(json.Object)
	testing.expectf(t, has_results && results_ok, "%s: results must be an object", label)
	if !results_ok { return }

	mdm_check_process_row(t, results, "cnc", label, []string{"setups", "unreachable_area_mm2"})
	mdm_check_process_row(t, results, "sheet", label, []string{})
	mdm_check_process_row(t, results, "molding", label,
		[]string{"clamp_tons", "clamp_kn", "pull_axis_index", "undercut_mm2"})
	mdm_check_process_row(t, results, "printing", label, []string{"warp_diag_xy_mm"})

	if molding_row, ok := results["molding"].(json.Object); ok {
		axis, axis_ok := mdm_num_field(t, molding_row, "pull_axis_index", fmt.tprintf("%s results.molding", label))
		testing.expectf(t, axis_ok && axis >= 0 && axis <= 5,
			"%s: results.molding.pull_axis_index must be in 0..=5, got %g", label, axis)
	}
}

// Missing or nonexistent 'path' must turn cad_dfm_matrix into a named tool error.
@(test)
test_mdm_dfm_matrix_missing_path_errors :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	missing_path := fmt.tprintf("/tmp/hwcad_mdm_missing_%d/nope.stl", os.get_pid())
	cases := [?]struct {
		label: string
		args:  string
	}{
		{"missing path", `{}`},
		{"nonexistent path", strings.concatenate([]string{`{"path":"`, missing_path, `"}`}, context.temp_allocator)},
	}
	for c, i in cases {
		reply := mdm_call(t, 986 + i, "cad_dfm_matrix", c.args)
		testing.expectf(t, mdm_is_error(t, reply, c.label),
			"cad_dfm_matrix guard '%s' must be an error: %s", c.label, reply)
	}
}
