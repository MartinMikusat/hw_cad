package mcp

import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:strings"
import "core:testing"

// Role: End-to-end MCP tests for the complete reverse-engineering pipeline and the analytic STEP
// export surface: a NEMA-17 bolt plate STL -> reversed AP242 STEP -> cad_info -> reversed .hwcad
// -> cad_eval -> cad_mesh_diff round trip, plus all seven analytic shapes exported to STEP and
// inspected through cad_info.
// Wiring: Drives the real handle_request entry point with raw JSON-RPC tools/call lines, exactly
// as the stdio loop does, so argument decoding, geometry work, disk writes and the text/JSON
// payloads returned to the client are all exercised without stubbing.

// Builds one tools/call line. Brace-free concatenation keeps this independent of fmt's literal
// brace escaping, so the bytes handle_request parses are exactly the bytes written here.
mfp_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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
mfp_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string) -> string {
	reply := handle_request(mfp_call_line(id, tool, args_json), context.temp_allocator)
	testing.expectf(t, len(reply) > 0, "%s must return a JSON-RPC reply", tool)
	return reply
}

// JSON string member (`"key":"value"`), quoted through %q so path separators and dots survive.
mfp_arg_str :: proc(key: string, value: string) -> string {
	return strings.concatenate({`"`, key, `":`, fmt.tprintf("%q", value)}, context.temp_allocator)
}

// JSON number member (`"key":value`); %g emits plain JSON numerals for the values used here.
mfp_arg_num :: proc(key: string, value: f64) -> string {
	return fmt.tprintf(`"%s":%g`, key, value)
}

// Joins already-encoded members into one JSON object.
mfp_obj :: proc(members: ..string) -> string {
	sb := strings.builder_make(context.temp_allocator)
	strings.write_byte(&sb, '{')
	for member, i in members {
		if i > 0 { strings.write_byte(&sb, ',') }
		strings.write_string(&sb, member)
	}
	strings.write_byte(&sb, '}')
	return strings.to_string(sb)
}

// Extracts the result object from a JSON-RPC reply, failing the test on malformed shapes.
mfp_result_obj :: proc(t: ^testing.T, reply: string, label: string) -> (json.Object, bool) {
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

// Reads the decoded tool text carried in result.content[0].text. This is the plain human-readable
// cad_info summary or a JSON payload, depending on the tool.
mfp_text :: proc(t: ^testing.T, reply: string, label: string) -> string {
	res_obj, res_ok := mfp_result_obj(t, reply, label)
	if !res_ok { return "" }
	content, content_ok := res_obj["content"].(json.Array)
	if !content_ok || len(content) == 0 {
		testing.expectf(t, false, "%s result must carry a non-empty content array: %s", label, reply)
		return ""
	}
	first, first_ok := content[0].(json.Object)
	if !first_ok {
		testing.expectf(t, false, "%s content entries must be objects: %s", label, reply)
		return ""
	}
	text, text_ok := first["text"].(json.String)
	if !text_ok {
		testing.expectf(t, false, "%s content must carry a text field: %s", label, reply)
		return ""
	}
	return string(text)
}

// Reads the boolean `isError` flag from a tool result; malformed results fail the test.
mfp_is_error :: proc(t: ^testing.T, reply: string, label: string) -> bool {
	res_obj, res_ok := mfp_result_obj(t, reply, label)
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

// Parses the JSON payload carried in result.content[0].text.
mfp_payload :: proc(t: ^testing.T, reply: string, label: string) -> json.Object {
	text := mfp_text(t, reply, label)
	if len(text) == 0 { return {} }
	payload, perr := json.parse_string(text, .JSON, true, context.temp_allocator)
	if perr != .None {
		testing.expectf(t, false, "%s payload must be valid JSON (err=%v): %s", label, perr, text)
		return {}
	}
	payload_obj, payload_ok := payload.(json.Object)
	if !payload_ok {
		testing.expectf(t, false, "%s payload must be a JSON object: %s", label, text)
		return {}
	}
	return payload_obj
}

// String field of a parsed tool payload ("" when absent or not a JSON string).
mfp_payload_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	if s, ok := v.(json.String); ok { return string(s) }
	return ""
}

// Numeric field of a parsed tool payload (0 when absent or not a JSON number).
mfp_payload_num :: proc(obj: json.Object, key: string) -> f64 {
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

// Boolean field of a parsed tool payload (false when absent or not a JSON boolean).
mfp_payload_bool :: proc(obj: json.Object, key: string) -> bool {
	v, has := obj[key]
	if !has { return false }
	if b, ok := v.(json.Boolean); ok { return bool(b) }
	return false
}

// Reads a generated text file through the temp allocator so it stays valid for assertions.
mfp_read_text :: proc(t: ^testing.T, path: string, label: string) -> string {
	data, rerr := os.read_entire_file_from_path(path, context.temp_allocator)
	if rerr != nil {
		testing.expectf(t, false, "%s: cannot read '%s': %v", label, path, rerr)
		return ""
	}
	return string(data)
}

@(test)
test_mfp_nema17_full_mcp_chain :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	source_stl := fmt.tprintf("/tmp/hw_cad_mfp_nema17_src_%d.stl", pid)
	reverse_step := fmt.tprintf("/tmp/hw_cad_mfp_nema17_rev_%d.step", pid)
	reversed_hwcad := fmt.tprintf("/tmp/hw_cad_mfp_nema17_rev_%d.hwcad", pid)
	eval_stl := fmt.tprintf("/tmp/hw_cad_mfp_nema17_eval_%d.stl", pid)
	defer _ = os.remove(source_stl)
	defer _ = os.remove(reverse_step)
	defer _ = os.remove(reversed_hwcad)
	defer _ = os.remove(eval_stl)

	plate_args := mfp_obj(
		mfp_arg_str("out_stl", source_stl),
		mfp_arg_num("outer_w_mm", 42.3),
		mfp_arg_num("outer_h_mm", 42.3),
		mfp_arg_num("thickness_mm", 5),
		mfp_arg_num("corner_r_mm", 3.0),
		mfp_arg_num("bolt_circle_r_mm", 21.92),
		mfp_arg_num("hole_count", 4),
		mfp_arg_num("hole_r_mm", 1.6),
		mfp_arg_num("center_bore_r_mm", 11.1),
		mfp_arg_num("start_angle_deg", 45),
		mfp_arg_num("segs", 48),
	)
	plate_reply := mfp_call(t, 1101, "cad_bolt_plate", plate_args)
	plate_is_err := mfp_is_error(t, plate_reply, "NEMA-17 cad_bolt_plate")
	testing.expectf(t, !plate_is_err, "NEMA-17 cad_bolt_plate must not be an error: %s", plate_reply)
	if plate_is_err { return }
	plate_payload := mfp_payload(t, plate_reply, "NEMA-17 cad_bolt_plate")
	testing.expectf(t, mfp_payload_bool(plate_payload, "watertight"), "NEMA-17 source STL must be watertight")
	testing.expect(t, os.exists(source_stl), "cad_bolt_plate must write source STL")

	reverse_args := mfp_obj(
		mfp_arg_str("path", source_stl),
		mfp_arg_str("out_step", reverse_step),
		mfp_arg_str("name", "mfp_nema17"),
	)
	reverse_reply := mfp_call(t, 1102, "cad_reverse_brep_step", reverse_args)
	reverse_is_err := mfp_is_error(t, reverse_reply, "cad_reverse_brep_step")
	testing.expectf(t, !reverse_is_err, "cad_reverse_brep_step must not be an error: %s", reverse_reply)
	if reverse_is_err { return }
	reverse_payload := mfp_payload(t, reverse_reply, "cad_reverse_brep_step")
	testing.expect_value(t, int(mfp_payload_num(reverse_payload, "holes")), 5)
	corner_r := mfp_payload_num(reverse_payload, "corner_r_mm")
	testing.expectf(t, corner_r >= 2.5 && corner_r <= 3.5,
		"reversed NEMA-17 corner_r_mm must stay in [2.5, 3.5] (got %g)", corner_r)
	testing.expect_value(t, mfp_payload_str(reverse_payload, "out_step"), reverse_step)

	step_text := mfp_read_text(t, reverse_step, "reversed NEMA-17 STEP")
	testing.expect(t, strings.contains(step_text, "ADVANCED_FACE"), "reversed STEP must contain ADVANCED_FACE")
	testing.expect(t, strings.contains(step_text, "PLANE"), "reversed STEP must contain planar faces")
	testing.expect(t, strings.contains(step_text, "CYLINDRICAL_SURFACE"), "reversed STEP must contain cylindrical faces")

	info_reply := mfp_call(t, 1103, "cad_info", mfp_obj(mfp_arg_str("path", reverse_step)))
	info_is_err := mfp_is_error(t, info_reply, "cad_info on reversed NEMA-17 STEP")
	testing.expectf(t, !info_is_err, "cad_info on reversed STEP must not be an error: %s", info_reply)
	if !info_is_err {
		info_text := mfp_text(t, info_reply, "cad_info on reversed NEMA-17 STEP")
		info_lower := strings.to_lower(info_text, context.temp_allocator)
		// cad_info prints advanced faces as `faces=<n>` and analytic surfaces as `plane=<n>` / `cyl=<n>`.
		testing.expectf(t, strings.contains(info_lower, "faces="), "cad_info must report ADVANCED_FACE count: %s", info_text)
		testing.expectf(t, strings.contains(info_lower, "plane="), "cad_info must report PLANE count: %s", info_text)
		testing.expectf(t, strings.contains(info_lower, "cyl="), "cad_info must report CYL count: %s", info_text)
	}

	hwcad_args := mfp_obj(
		mfp_arg_str("path", source_stl),
		mfp_arg_str("out_hwcad", reversed_hwcad),
		mfp_arg_str("doc_name", "mfp_nema17_reversed"),
	)
	hwcad_reply := mfp_call(t, 1104, "cad_reverse_hwcad", hwcad_args)
	hwcad_is_err := mfp_is_error(t, hwcad_reply, "cad_reverse_hwcad")
	testing.expectf(t, !hwcad_is_err, "cad_reverse_hwcad must not be an error: %s", hwcad_reply)
	if hwcad_is_err { return }
	hwcad_payload := mfp_payload(t, hwcad_reply, "cad_reverse_hwcad")
	testing.expectf(t, int(mfp_payload_num(hwcad_payload, "holes_emitted")) >= 5,
		"cad_reverse_hwcad must emit at least 5 NEMA-17 holes")
	hwcad_text := mfp_read_text(t, reversed_hwcad, "reversed NEMA-17 .hwcad")
	testing.expect(t, strings.contains(hwcad_text, "corner_r"), "reversed .hwcad must contain corner_r")

	eval_args := mfp_obj(
		mfp_arg_str("path", reversed_hwcad),
		mfp_arg_str("out_stl", eval_stl),
	)
	eval_reply := mfp_call(t, 1105, "cad_eval", eval_args)
	eval_is_err := mfp_is_error(t, eval_reply, "cad_eval on reversed NEMA-17 .hwcad")
	testing.expectf(t, !eval_is_err, "cad_eval on reversed .hwcad must not be an error: %s", eval_reply)
	if eval_is_err { return }
	eval_payload := mfp_payload(t, eval_reply, "cad_eval on reversed NEMA-17 .hwcad")
	testing.expect_value(t, mfp_payload_str(eval_payload, "out_stl"), eval_stl)
	testing.expect(t, os.exists(eval_stl), "cad_eval must write reversed STL")

	diff_args := mfp_obj(
		mfp_arg_str("path_a", source_stl),
		mfp_arg_str("path_b", eval_stl),
		mfp_arg_num("tol_mm", 0.1),
	)
	diff_reply := mfp_call(t, 1106, "cad_mesh_diff", diff_args)
	diff_is_err := mfp_is_error(t, diff_reply, "cad_mesh_diff source vs reversed")
	testing.expectf(t, !diff_is_err, "cad_mesh_diff must not be an error: %s", diff_reply)
	if diff_is_err { return }
	diff_payload := mfp_payload(t, diff_reply, "cad_mesh_diff source vs reversed")
	hausdorff_mm := mfp_payload_num(diff_payload, "hausdorff_mm")
	pass_tol := mfp_payload_bool(diff_payload, "pass_tol")
	pass_verdict := pass_tol || mfp_payload_bool(diff_payload, "pass")
	testing.expectf(t, pass_verdict || hausdorff_mm < 0.1,
		"reversed NEMA-17 STL must pass the diff verdict or stay under 0.1 mm Hausdorff (pass_tol=%v hausdorff=%g mm)",
		pass_tol, hausdorff_mm)
}

@(test)
test_mfp_export_all_7_analytic_shapes_to_info :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	box_step := fmt.tprintf("/tmp/hw_cad_mfp_shape_box_%d.step", pid)
	cylinder_step := fmt.tprintf("/tmp/hw_cad_mfp_shape_cylinder_%d.step", pid)
	sphere_step := fmt.tprintf("/tmp/hw_cad_mfp_shape_sphere_%d.step", pid)
	cone_step := fmt.tprintf("/tmp/hw_cad_mfp_shape_cone_%d.step", pid)
	frustum_step := fmt.tprintf("/tmp/hw_cad_mfp_shape_frustum_%d.step", pid)
	torus_step := fmt.tprintf("/tmp/hw_cad_mfp_shape_torus_%d.step", pid)
	box_hole_step := fmt.tprintf("/tmp/hw_cad_mfp_shape_box_hole_%d.step", pid)
	defer _ = os.remove(box_step)
	defer _ = os.remove(cylinder_step)
	defer _ = os.remove(sphere_step)
	defer _ = os.remove(cone_step)
	defer _ = os.remove(frustum_step)
	defer _ = os.remove(torus_step)
	defer _ = os.remove(box_hole_step)

	cases := [?]struct {
		shape:    string,
		geom:     string,
		out_step: string,
	}{
		{
			"box",
			mfp_obj(mfp_arg_num("sx", 40), mfp_arg_num("sy", 30), mfp_arg_num("sz", 20)),
			box_step,
		},
		{
			"cylinder",
			mfp_obj(mfp_arg_num("r", 15), mfp_arg_num("h", 30)),
			cylinder_step,
		},
		{
			"sphere",
			mfp_obj(mfp_arg_num("r", 12)),
			sphere_step,
		},
		{
			"cone",
			mfp_obj(mfp_arg_num("r", 10), mfp_arg_num("h", 20)),
			cone_step,
		},
		{
			"frustum",
			mfp_obj(mfp_arg_num("r", 12), mfp_arg_num("r_top", 6), mfp_arg_num("h", 20)),
			frustum_step,
		},
		{
			"torus",
			mfp_obj(mfp_arg_num("r", 20), mfp_arg_num("minor_r", 5)),
			torus_step,
		},
		{
			"box-hole",
			mfp_obj(
				mfp_arg_num("sx", 40),
				mfp_arg_num("sy", 30),
				mfp_arg_num("sz", 10),
				mfp_arg_num("hole_x", 20),
				mfp_arg_num("hole_y", 15),
				mfp_arg_num("hole_r", 5),
			),
			box_hole_step,
		},
	}

	for c, i in cases {
		export_args := mfp_obj(
			mfp_arg_str("shape", c.shape),
			mfp_arg_str("name", fmt.tprintf("mfp_%s", c.shape)),
			c.geom[1:len(c.geom) - 1],
			mfp_arg_str("out_step", c.out_step),
		)
		export_reply := mfp_call(t, 1200 + i * 2, "cad_export_analytic_step", export_args)
		export_is_err := mfp_is_error(t, export_reply, c.shape)
		testing.expectf(t, !export_is_err, "%s analytic STEP export must not be an error: %s", c.shape, export_reply)
		if export_is_err { continue }
		export_payload := mfp_payload(t, export_reply, c.shape)
		testing.expect_value(t, mfp_payload_str(export_payload, "shape"), c.shape)
		testing.expectf(t, mfp_payload_num(export_payload, "advanced_face_count") > 0,
			"%s export must report at least one ADVANCED_FACE", c.shape)
		testing.expect(t, os.exists(c.out_step), "cad_export_analytic_step must write its .step file")

		info_args := mfp_obj(mfp_arg_str("path", c.out_step))
		info_reply := mfp_call(t, 1201 + i * 2, "cad_info", info_args)
		info_is_err := mfp_is_error(t, info_reply, c.shape)
		testing.expectf(t, !info_is_err, "cad_info on %s STEP must not be an error: %s", c.shape, info_reply)
		if info_is_err { continue }
		info_text := mfp_text(t, info_reply, c.shape)
		testing.expectf(t, len(info_text) > 0, "cad_info on %s STEP must return a summary", c.shape)
		testing.expectf(t, strings.contains(strings.to_lower(info_text, context.temp_allocator), "faces="),
			"cad_info on %s STEP must report ADVANCED_FACE count: %s", c.shape, info_text)
	}
}
