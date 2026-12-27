package mcp

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:brep"
import "hwcad:mesh"

// Role: End-to-end tests for the DFM v2, optimal pull-axis, and mechanical STEP-export MCP tools:
// `cad_dfm_v2`, `cad_optimal_pull_axis`, and `cad_export_mech_step`.
// Wiring: Drives the real handle_request entry point with raw JSON-RPC lines, exactly as the
// stdio loop does, and parses the returned JSON instead of stubbing tools.

// Builds one tools/call JSON-RPC line from pre-encoded argument JSON.
md2_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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
md2_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string) -> string {
	reply := handle_request(md2_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s must return a JSON-RPC reply", tool)
	return reply
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
md2_result_obj :: proc(t: ^testing.T, reply: string, label: string) -> (json.Object, bool) {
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
md2_payload :: proc(t: ^testing.T, reply: string, label: string) -> json.Object {
	res_obj, res_ok := md2_result_obj(t, reply, label)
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
md2_is_error :: proc(t: ^testing.T, reply: string, label: string) -> bool {
	res_obj, res_ok := md2_result_obj(t, reply, label)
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
md2_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
md2_payload_num :: proc(obj: json.Object, key: string) -> f64 {
	v, has := obj[key]
	if !has { return 0 }
	n, n_ok := mcp_num_value(v)
	if !n_ok { return 0 }
	return n
}

// Presents and finite-checks one numeric payload field; null/absent/non-finite fail the test.
md2_num_field :: proc(t: ^testing.T, obj: json.Object, key, label: string) -> (val: f64, ok: bool) {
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

// Verifies a numeric payload field is an integer inside [lo, hi] without narrowing out of range.
md2_int_in_range :: proc(t: ^testing.T, obj: json.Object, key, label: string, lo, hi: int) -> (val: int, ok: bool) {
	n, n_ok := md2_num_field(t, obj, key, label)
	if !n_ok { return 0, false }
	if n < f64(lo) || n > f64(hi) {
		testing.expectf(t, false, "%s: '%s' must be in %d..=%d, got %g", label, key, lo, hi, n)
		return 0, false
	}
	if n != math.floor(n) {
		testing.expectf(t, false, "%s: '%s' must be an integer, got %g", label, key, n)
		return 0, false
	}
	return int(n), true
}

// Verifies the full cad_dfm_v2 payload shape: process, sane finite metrics, bounded indices,
// and structurally valid findings entries.
md2_check_dfm_payload :: proc(t: ^testing.T, payload: json.Object, want_process, label: string, min_setups: int) {
	ok_v, has_ok := payload["ok"]
	if !has_ok {
		testing.expectf(t, false, "%s: payload must carry 'ok'", label)
	} else if _, is_bool := ok_v.(json.Boolean); !is_bool {
		testing.expectf(t, false, "%s: 'ok' must be a boolean", label)
	}
	got_process := md2_payload_str(payload, "process")
	testing.expectf(t, got_process == want_process, "%s: process must be %q, got %q", label, want_process, got_process)

	tri, tri_ok := md2_num_field(t, payload, "tri_count", label)
	testing.expectf(t, tri_ok && tri > 0, "%s: tri_count must be finite and > 0", label)
	vol, vol_ok := md2_num_field(t, payload, "volume_mm3", label)
	testing.expectf(t, vol_ok && vol > 0, "%s: volume_mm3 must be finite and > 0", label)
	warp, warp_ok := md2_num_field(t, payload, "warp_diag_xy_mm", label)
	testing.expectf(t, warp_ok && warp > 0, "%s: warp_diag_xy_mm must be finite and > 0", label)

	non_neg := [?]string{
		"wall_transition_ratio",
		"est_clamp_tons",
		"est_clamp_kn",
		"cnc_unreachable_area_mm2",
		"best_undercut_area_mm2",
	}
	for key in non_neg {
		n, n_ok := md2_num_field(t, payload, key, label)
		testing.expectf(t, n_ok && n >= 0, "%s: '%s' must be finite and >= 0", label, key)
	}

	_, _ = md2_int_in_range(t, payload, "pull_axis_index", label, 0, 5)
	_, _ = md2_int_in_range(t, payload, "cnc_setups_needed", label, min_setups, 6)

	findings_v, has_findings := payload["findings"]
	findings, findings_ok := findings_v.(json.Array)
	testing.expectf(t, has_findings && findings_ok, "%s: findings must be an array", label)
	if !findings_ok { return }
	for fv, i in findings {
		fo, fo_ok := fv.(json.Object)
		if !fo_ok {
			testing.expectf(t, false, "%s: findings[%d] must be an object", label, i)
			continue
		}
		str_keys := [?]string{"severity", "code", "message"}
		for key in str_keys {
			v, has := fo[key]
			if !has {
				testing.expectf(t, false, "%s: findings[%d] must carry '%s'", label, i, key)
				continue
			}
			if _, is_str := v.(json.String); !is_str {
				testing.expectf(t, false, "%s: findings[%d].%s must be a string", label, i, key)
			}
		}
		num_keys := [?]string{"measured", "limit"}
		for key in num_keys {
			v, has := fo[key]
			if !has {
				testing.expectf(t, false, "%s: findings[%d] must carry '%s'", label, i, key)
				continue
			}
			n, is_num := mcp_num_value(v)
			if !is_num || !f64_is_finite(n) {
				testing.expectf(t, false, "%s: findings[%d].%s must be a finite number", label, i, key)
			}
		}
	}
}

// Verifies the cad_optimal_pull_axis payload: bounded axis index, 3-element vector, finite areas.
md2_check_pull_payload :: proc(t: ^testing.T, payload: json.Object, label: string) {
	_, _ = md2_int_in_range(t, payload, "best_axis_index", label, 0, 5)

	axis_v, has_axis := payload["best_axis"]
	axis, axis_ok := axis_v.(json.Array)
	testing.expectf(t, has_axis && axis_ok && len(axis) == 3, "%s: best_axis must be a 3-element array", label)
	if axis_ok && len(axis) == 3 {
		for item, i in axis {
			n, n_ok := mcp_num_value(item)
			testing.expectf(t, n_ok && f64_is_finite(n), "%s: best_axis[%d] must be a finite number", label, i)
		}
	}

	best, best_ok := md2_num_field(t, payload, "best_undercut_area_mm2", label)
	testing.expectf(t, best_ok && best >= 0, "%s: best_undercut_area_mm2 must be finite and >= 0", label)
	proj, proj_ok := md2_num_field(t, payload, "best_projected_area_mm2", label)
	testing.expectf(t, proj_ok && proj > 0, "%s: best_projected_area_mm2 must be finite and > 0", label)

	uc_v, has_uc := payload["undercut_area_mm2"]
	uc, uc_ok := uc_v.(json.Array)
	testing.expectf(t, has_uc && uc_ok && len(uc) == 6, "%s: undercut_area_mm2 must be a 6-element array", label)
	if uc_ok && len(uc) == 6 {
		for item, i in uc {
			n, n_ok := mcp_num_value(item)
			testing.expectf(t, n_ok && f64_is_finite(n) && n >= 0,
				"%s: undercut_area_mm2[%d] must be finite and >= 0", label, i)
		}
	}
}

// All six mechanical shapes export losslessly with the exact analytic face census (tube 4,
// flange-bushing 6, l-bracket 8, u-channel 10, pocket-plate 11, counterbore-plate 9), both
// inline and to disk, with the written STEP containing ADVANCED_FACE and cleanup removing it.
@(test)
test_md2_export_mech_step_all_shapes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cases := [?]struct {
		shape: string
		args:  string
		faces: int
	}{
		{"tube", `{"shape":"tube","outer_r":10,"inner_r":6,"h":20}`, 4},
		{"flange-bushing", `{"shape":"flange-bushing","flange_r":20,"boss_r":12,"bore_r":6,"flange_h":5,"boss_h":10}`, 6},
		{"l-bracket", `{"shape":"l-bracket","width":30,"leg_x":40,"leg_z":30,"t":4}`, 8},
		{"u-channel", `{"shape":"u-channel","length":50,"width":30,"height":20,"t":3}`, 10},
		{"pocket-plate", `{"shape":"pocket-plate","sx":60,"sy":40,"sz":12,"px":15,"py":10,"pw":30,"pd":20,"pdepth":6}`, 11},
		{"counterbore-plate", `{"shape":"counterbore-plate","sx":60,"sy":40,"sz":12,"hole_x":20,"hole_y":20,"hole_r":2.75,"cb_r":5,"cb_depth":5.4}`, 9},
	}

	dir := fmt.tprintf("/tmp/hwcad_md2_mech_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)

	for c, i in cases {
		inline_reply := md2_call(t, 950 + i, "cad_export_mech_step", c.args)
		inline_label := fmt.tprintf("%s inline", c.shape)
		testing.expectf(t, !md2_is_error(t, inline_reply, inline_label),
			"valid %s export must not be an error: %s", c.shape, inline_reply)
		inline_payload := md2_payload(t, inline_reply, inline_label)
		testing.expect_value(t, md2_payload_str(inline_payload, "shape"), c.shape)
		testing.expect_value(t, md2_payload_num(inline_payload, "advanced_face_count"), f64(c.faces))
		testing.expect(t, md2_payload_num(inline_payload, "bytes") > 0,
			fmt.tprintf("%s inline export must report bytes > 0", c.shape))
		testing.expect_value(t, md2_payload_str(inline_payload, "out_step"), "")

		out_step := fmt.tprintf("%s/%s.step", dir, c.shape)
		disk_args := strings.concatenate([]string{
			c.args[:len(c.args) - 1],
			`,"out_step":"`,
			out_step,
			`"}`,
		}, context.temp_allocator)
		disk_reply := md2_call(t, 960 + i, "cad_export_mech_step", disk_args)
		disk_label := fmt.tprintf("%s disk", c.shape)
		testing.expectf(t, !md2_is_error(t, disk_reply, disk_label),
			"valid %s export to disk must not be an error: %s", c.shape, disk_reply)
		disk_payload := md2_payload(t, disk_reply, disk_label)
		testing.expect_value(t, md2_payload_str(disk_payload, "shape"), c.shape)
		testing.expect_value(t, md2_payload_num(disk_payload, "advanced_face_count"), f64(c.faces))
		testing.expect(t, md2_payload_num(disk_payload, "bytes") > 0,
			fmt.tprintf("%s disk export must report bytes > 0", c.shape))
		testing.expect_value(t, md2_payload_str(disk_payload, "out_step"), out_step)

		data, rerr := os.read_entire_file_from_path(out_step, context.temp_allocator)
		if rerr != nil {
			testing.expectf(t, false, "%s out_step must be readable: %v", c.shape, rerr)
			continue
		}
		text := string(data)
		face_count := strings.count(text, "ADVANCED_FACE")
		testing.expectf(t, face_count == c.faces,
			"%s disk STEP must contain %d ADVANCED_FACE entities, got %d", c.shape, c.faces, face_count)

		_ = os.remove(out_step)
		testing.expectf(t, !os.exists(out_step), "%s out_step must be removed after cleanup", c.shape)
	}
}

// A pocket-plate exported to a temporary binary STL drives cad_dfm_v2 (cnc and molding with
// resin=nylon_gf) and cad_optimal_pull_axis: all calls succeed, emit valid JSON with sane finite
// metrics, bounded pull-axis/setup indices, and clean up the temp directory.
@(test)
test_md2_dfm_v2_and_pull_axis_on_temp_stl :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	solid, make_err, made := brep.tbrep_make_pocket_plate(
		"md2_pocket_plate",
		{0, 0, 0},
		{60, 40, 12},
		{15, 10},
		{30, 20},
		6,
		context.temp_allocator,
	)
	testing.expectf(t, made, "md2: pocket-plate solid must build: %s", make_err)
	if !made { return }
	defer brep.tbrep_destroy(&solid)

	m, tess_ok := brep.tbrep_tessellate(&solid, 32, context.temp_allocator)
	testing.expect(t, tess_ok, "md2: pocket-plate solid must tessellate")
	if !tess_ok { return }
	defer mesh.mesh_destroy(&m)

	stl_bytes := mesh.stl_encode_binary(&m, "md2_pocket_plate", context.temp_allocator)
	defer delete(stl_bytes, context.temp_allocator)
	testing.expect(t, len(stl_bytes) > 0, "md2: tessellated pocket plate must encode to binary STL")
	if len(stl_bytes) == 0 { return }

	dir := fmt.tprintf("/tmp/hwcad_md2_dfm_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	stl_path := fmt.tprintf("%s/pocket_plate.stl", dir)
	if werr := os.write_entire_file_from_bytes(stl_path, stl_bytes); werr != nil {
		testing.expectf(t, false, "md2: failed to write temp STL '%s': %v", stl_path, werr)
		return
	}
	testing.expect(t, os.exists(stl_path), "md2: temp STL must exist on disk")

	cnc_args := strings.concatenate([]string{
		`{"path":"`, stl_path, `","process":"cnc"}`,
	}, context.temp_allocator)
	cnc_reply := md2_call(t, 970, "cad_dfm_v2", cnc_args)
	cnc_label := "cad_dfm_v2 cnc"
	testing.expectf(t, !md2_is_error(t, cnc_reply, cnc_label),
		"valid cnc DFM v2 call must not be an error: %s", cnc_reply)
	cnc_payload := md2_payload(t, cnc_reply, cnc_label)
	md2_check_dfm_payload(t, cnc_payload, "cnc", cnc_label, 1)

	molding_args := strings.concatenate([]string{
		`{"path":"`, stl_path, `","process":"molding","resin":"nylon_gf"}`,
	}, context.temp_allocator)
	molding_reply := md2_call(t, 971, "cad_dfm_v2", molding_args)
	molding_label := "cad_dfm_v2 molding nylon_gf"
	testing.expectf(t, !md2_is_error(t, molding_reply, molding_label),
		"valid molding DFM v2 call must not be an error: %s", molding_reply)
	molding_payload := md2_payload(t, molding_reply, molding_label)
	md2_check_dfm_payload(t, molding_payload, "molding", molding_label, 0)

	pull_args := strings.concatenate([]string{
		`{"path":"`, stl_path, `","max_rays":256}`,
	}, context.temp_allocator)
	pull_reply := md2_call(t, 972, "cad_optimal_pull_axis", pull_args)
	pull_label := "cad_optimal_pull_axis"
	testing.expectf(t, !md2_is_error(t, pull_reply, pull_label),
		"valid optimal pull-axis call must not be an error: %s", pull_reply)
	pull_payload := md2_payload(t, pull_reply, pull_label)
	md2_check_pull_payload(t, pull_payload, pull_label)
}

// Invalid mechanical shapes, a tube whose inner radius is not strictly smaller than its outer
// radius, and DFM v2 / pull-axis calls missing 'path' must all become named tool errors.
@(test)
test_md2_rejects_invalid_mech_and_missing_path :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cases := [?]struct {
		label: string
		tool:  string
		args:  string
	}{
		{"unknown mechanical shape", "cad_export_mech_step", `{"shape":"hex-nut"}`},
		{"tube inner_r equals outer_r", "cad_export_mech_step", `{"shape":"tube","outer_r":10,"inner_r":10,"h":20}`},
		{"tube inner_r exceeds outer_r", "cad_export_mech_step", `{"shape":"tube","outer_r":10,"inner_r":12,"h":20}`},
		{"dfm_v2 missing path", "cad_dfm_v2", `{}`},
		{"pull_axis missing path", "cad_optimal_pull_axis", `{}`},
	}
	for c, i in cases {
		reply := md2_call(t, 980 + i, c.tool, c.args)
		testing.expectf(t, md2_is_error(t, reply, c.label), "case '%s' must be an error: %s", c.label, reply)
	}
}
