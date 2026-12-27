package mcp

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:brep"
import "hwcad:mesh"

// Role: End-to-end tests for the analytic BREP tool pair on the MCP surface:
// `cad_export_analytic_step` (box/cylinder/sphere/cone/frustum/box-hole -> lossless AP242
// ADVANCED_FACE text) and `cad_reverse_brep_step` (prismatic mesh -> recovered fillets/holes ->
// AP242 ADVANCED_FACE solid).
// Wiring: Drives the real handle_request entry point with raw JSON-RPC tools/call lines, exactly
// as the stdio loop does, so the tests cover argument decoding, geometry guards, disk writes and
// the JSON payload reported back to the client - never a stub.
//
// Guard contract under test: a shape with missing/degenerate dimensions, an overhanging through
// hole, or a missing input file must become a named tool error (isError true plus an actionable
// message), never a silent success or a truncated output file.

// Builds one tools/call line. Brace-free concatenation keeps this independent of fmt's literal
// brace escaping, so the bytes handle_request parses are exactly the bytes written here.
mbt_call_line :: proc(id: int, tool: string, args_json: string) -> string {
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
mbt_str :: proc(key: string, value: string) -> string {
	return strings.concatenate({`"`, key, `":`, fmt.tprintf("%q", value)}, context.temp_allocator)
}

// JSON number member (`"key":value`); %g emits plain JSON numerals for the values used here.
mbt_num :: proc(key: string, value: f64) -> string {
	return fmt.tprintf(`"%s":%g`, key, value)
}

// Joins already-encoded members into one JSON object.
mbt_obj :: proc(members: ..string) -> string {
	sb := strings.builder_make(context.temp_allocator)
	strings.write_byte(&sb, '{')
	for member, i in members {
		if i > 0 { strings.write_byte(&sb, ',') }
		strings.write_string(&sb, member)
	}
	strings.write_byte(&sb, '}')
	return strings.to_string(sb)
}

// Issues one tools/call through the real request handler and returns the raw reply line.
mbt_call :: proc(t: ^testing.T, id: int, tool: string, args_json: string, hint: string) -> string {
	reply := handle_request(mbt_call_line(id, tool, args_json))
	testing.expectf(t, len(reply) > 0, "%s: %s must answer instead of staying silent", hint, tool)
	return reply
}

// Asserts a well-formed success: a result envelope with isError false and the id preserved.
mbt_expect_success :: proc(t: ^testing.T, reply: string, id: int, hint: string) {
	testing.expectf(
		t,
		strings.contains(reply, fmt.tprintf(`"id":%d`, id)),
		"%s: reply must keep id %d: %s",
		hint,
		id,
		reply,
	)
	testing.expectf(t, strings.contains(reply, `"result"`), "%s: expected a result envelope: %s", hint, reply)
	testing.expectf(t, strings.contains(reply, `"isError":false`), "%s: expected success: %s", hint, reply)
}

// Asserts a tool-level error: valid result envelope, id preserved, isError true, and a non-empty
// actionable message - not a JSON-RPC protocol error and not a silent success.
mbt_expect_tool_error :: proc(t: ^testing.T, reply: string, id: int, hint: string) {
	testing.expectf(
		t,
		strings.contains(reply, fmt.tprintf(`"id":%d`, id)),
		"%s: reply must keep id %d: %s",
		hint,
		id,
		reply,
	)
	testing.expectf(t, strings.contains(reply, `"result"`), "%s: expected a result envelope: %s", hint, reply)
	testing.expectf(t, strings.contains(reply, `"isError":true`), "%s: expected a tool-level error: %s", hint, reply)
	testing.expectf(
		t,
		!strings.contains(reply, `"isError":false`),
		"%s: a rejected request must not report success: %s",
		hint,
		reply,
	)
	testing.expectf(t, strings.contains(reply, `"text":"`), "%s: a tool error must carry a message: %s", hint, reply)
}

// Re-parses the JSON payload a tools/call reply carries in content[0].text, so field values can be
// asserted directly instead of by substring search.
mbt_payload :: proc(t: ^testing.T, reply: string, hint: string) -> json.Object {
	root, rerr := json.parse_string(reply, .JSON, true, context.temp_allocator)
	if rerr != .None {
		testing.expectf(t, false, "%s: tool reply must be valid JSON (err=%v): %s", hint, rerr, reply)
		return {}
	}
	root_obj, root_ok := root.(json.Object)
	if !root_ok {
		testing.expectf(t, false, "%s: tool reply must be a JSON object: %s", hint, reply)
		return {}
	}
	res_obj, res_ok := root_obj["result"].(json.Object)
	if !res_ok {
		testing.expectf(t, false, "%s: tool reply must carry a result object: %s", hint, reply)
		return {}
	}
	content, content_ok := res_obj["content"].(json.Array)
	if !content_ok || len(content) == 0 {
		testing.expectf(t, false, "%s: tool result must carry a non-empty content array: %s", hint, reply)
		return {}
	}
	first, first_ok := content[0].(json.Object)
	if !first_ok {
		testing.expectf(t, false, "%s: tool content entries must be objects: %s", hint, reply)
		return {}
	}
	text, text_ok := first["text"].(json.String)
	if !text_ok {
		testing.expectf(t, false, "%s: tool content must carry a text field: %s", hint, reply)
		return {}
	}
	payload, perr := json.parse_string(string(text), .JSON, true, context.temp_allocator)
	if perr != .None {
		testing.expectf(t, false, "%s: tool text must be valid JSON (err=%v): %s", hint, perr, string(text))
		return {}
	}
	payload_obj, payload_ok := payload.(json.Object)
	if !payload_ok {
		testing.expectf(t, false, "%s: tool text must be a JSON object: %s", hint, string(text))
		return {}
	}
	return payload_obj
}

// Numeric payload field as f64 (0 when absent or not a number).
mbt_num_field :: proc(obj: json.Object, key: string) -> f64 {
	v, has := obj[key]
	if !has { return 0 }
	switch x in v {
	case json.Float:
		return f64(x)
	case json.Integer:
		return f64(x)
	case:
		return 0
	}
}

// String payload field ("" when absent or not a JSON string).
mbt_str_field :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	switch x in v {
	case json.String:
		return string(x)
	case:
		return ""
	}
}

// Asserts a written STEP file exists and really carries the analytic BREP entities.
mbt_expect_step_file :: proc(t: ^testing.T, path: string, hint: string) {
	testing.expectf(t, os.exists(path), "%s: STEP file '%s' must exist on disk", hint, path)
	data, rerr := os.read_entire_file_from_path(path, context.temp_allocator)
	testing.expectf(t, rerr == nil, "%s: cannot read '%s': %v", hint, path, rerr)
	text := string(data)
	testing.expectf(
		t,
		strings.contains(text, "ADVANCED_FACE"),
		"%s: '%s' must contain ADVANCED_FACE entities",
		hint,
		path,
	)
	testing.expectf(
		t,
		strings.contains(text, "MANIFOLD_SOLID_BREP"),
		"%s: '%s' must contain a MANIFOLD_SOLID_BREP",
		hint,
		path,
	)
}

// Analytic solids: all six shapes must export without touching the disk, each with its exact
// ADVANCED_FACE count and a non-trivial STEP body.
@(test)
test_mbt_export_analytic_all_shapes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cases := [?]struct {
		shape:      string,
		hint:       string,
		args:       string,
		face_count: f64,
	}{
		{
			"box",
			"box without disk write",
			mbt_obj(
				mbt_str("shape", "box"),
				mbt_num("sx", 20),
				mbt_num("sy", 30),
				mbt_num("sz", 10),
			),
			6,
		},
		{
			"cylinder",
			"cylinder without disk write",
			mbt_obj(mbt_str("shape", "cylinder"), mbt_num("r", 8), mbt_num("h", 20)),
			3,
		},
		{
			"sphere",
			"sphere without disk write",
			mbt_obj(mbt_str("shape", "sphere"), mbt_num("r", 6)),
			1,
		},
		{
			"cone",
			"cone without disk write",
			mbt_obj(mbt_str("shape", "cone"), mbt_num("r", 6), mbt_num("h", 12)),
			2,
		},
		{
			"frustum",
			"frustum without disk write",
			mbt_obj(
				mbt_str("shape", "frustum"),
				mbt_num("r", 8),
				mbt_num("r_top", 4),
				mbt_num("h", 12),
			),
			3,
		},
		{
			"box-hole",
			"box-hole without disk write",
			mbt_obj(
				mbt_str("shape", "box-hole"),
				mbt_num("sx", 40),
				mbt_num("sy", 40),
				mbt_num("sz", 6),
				mbt_num("hole_x", 20),
				mbt_num("hole_y", 20),
				mbt_num("hole_r", 5),
			),
			7,
		},
	}

	for c, i in cases {
		id := 940 + i
		reply := mbt_call(t, id, "cad_export_analytic_step", c.args, c.hint)
		mbt_expect_success(t, reply, id, c.hint)
		payload := mbt_payload(t, reply, c.hint)

		faces := mbt_num_field(payload, "advanced_face_count")
		testing.expectf(
			t,
			faces == c.face_count,
			"%s: advanced_face_count must be %g, got %g: %s",
			c.hint,
			c.face_count,
			faces,
			reply,
		)
		bytes := mbt_num_field(payload, "bytes")
		testing.expectf(t, bytes > 500, "%s: STEP text must exceed 500 bytes, got %g", c.hint, bytes)
		testing.expectf(
			t,
			mbt_str_field(payload, "shape") == c.shape,
			"%s: payload must echo shape '%s': %s",
			c.hint,
			c.shape,
			reply,
		)
		testing.expectf(
			t,
			len(mbt_str_field(payload, "out_step")) == 0,
			"%s: out_step must stay empty when no path is given: %s",
			c.hint,
			reply,
		)
	}
}

// Disk writes: a frustum and a box-with-hole must land on disk as real AP242 solids.
@(test)
test_mbt_export_analytic_disk_write :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	frustum_out := fmt.tprintf("/tmp/hwcad_mbt_frustum_%d.step", pid)
	box_hole_out := fmt.tprintf("/tmp/hwcad_mbt_boxhole_%d.step", pid)
	defer _ = os.remove(frustum_out)
	defer _ = os.remove(box_hole_out)
	_ = os.remove(frustum_out)
	_ = os.remove(box_hole_out)

	frustum_hint := "frustum written to disk"
	frustum_args := mbt_obj(
		mbt_str("shape", "frustum"),
		mbt_str("name", "mbt_frustum"),
		mbt_str("out_step", frustum_out),
		mbt_num("r", 9),
		mbt_num("r_top", 5),
		mbt_num("h", 14),
	)
	frustum_reply := mbt_call(t, 950, "cad_export_analytic_step", frustum_args, frustum_hint)
	mbt_expect_success(t, frustum_reply, 950, frustum_hint)
	frustum_payload := mbt_payload(t, frustum_reply, frustum_hint)
	testing.expectf(
		t,
		mbt_str_field(frustum_payload, "out_step") == frustum_out,
		"%s: payload must report the written path: %s",
		frustum_hint,
		frustum_reply,
	)
	testing.expectf(
		t,
		mbt_num_field(frustum_payload, "advanced_face_count") == 3,
		"%s: frustum has 3 ADVANCED_FACEs: %s",
		frustum_hint,
		frustum_reply,
	)
	mbt_expect_step_file(t, frustum_out, frustum_hint)

	hole_hint := "box-hole written to disk"
	hole_args := mbt_obj(
		mbt_str("shape", "box-hole"),
		mbt_str("name", "mbt_box_hole"),
		mbt_str("out_step", box_hole_out),
		mbt_num("sx", 30),
		mbt_num("sy", 24),
		mbt_num("sz", 8),
		mbt_num("hole_x", 15),
		mbt_num("hole_y", 12),
		mbt_num("hole_r", 4),
	)
	hole_reply := mbt_call(t, 951, "cad_export_analytic_step", hole_args, hole_hint)
	mbt_expect_success(t, hole_reply, 951, hole_hint)
	hole_payload := mbt_payload(t, hole_reply, hole_hint)
	testing.expectf(
		t,
		mbt_str_field(hole_payload, "out_step") == box_hole_out,
		"%s: payload must report the written path: %s",
		hole_hint,
		hole_reply,
	)
	testing.expectf(
		t,
		mbt_num_field(hole_payload, "advanced_face_count") == 7,
		"%s: box-hole has 6 cap/side faces plus the bore: %s",
		hole_hint,
		hole_reply,
	)
	mbt_expect_step_file(t, box_hole_out, hole_hint)
}

// Invalid geometry: every bad request must become a named tool error that identifies the failing
// shape instead of producing a corrupt or truncated solid.
@(test)
test_mbt_export_analytic_invalid_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	cases := [?]struct {
		hint:   string,
		args:   string,
		needles: []string,
	}{
		{
			"unknown shape pyramid",
			mbt_obj(mbt_str("shape", "pyramid"), mbt_num("sx", 10), mbt_num("sy", 10), mbt_num("sz", 10)),
			[]string{"unknown analytic shape", "pyramid"},
		},
		{
			"box with missing dimensions",
			mbt_obj(mbt_str("shape", "box")),
			[]string{"invalid geometry parameters", "box"},
		},
		{
			"box-hole overhanging the footprint",
			mbt_obj(
				mbt_str("shape", "box-hole"),
				mbt_num("sx", 40),
				mbt_num("sy", 40),
				mbt_num("sz", 6),
				mbt_num("hole_x", 0),
				mbt_num("hole_y", 0),
				mbt_num("hole_r", 30),
			),
			[]string{"invalid geometry parameters", "box-hole"},
		},
		{
			"sphere with zero radius",
			mbt_obj(mbt_str("shape", "sphere"), mbt_num("r", 0)),
			[]string{"invalid geometry parameters", "sphere"},
		},
		{
			"cone with negative height",
			mbt_obj(mbt_str("shape", "cone"), mbt_num("r", 5), mbt_num("h", -8)),
			[]string{"invalid geometry parameters", "cone"},
		},
	}

	for c, i in cases {
		id := 952 + i
		reply := mbt_call(t, id, "cad_export_analytic_step", c.args, c.hint)
		mbt_expect_tool_error(t, reply, id, c.hint)
		for needle in c.needles {
			testing.expectf(
				t,
				strings.contains(reply, needle),
				"%s: error message must name '%s': %s",
				c.hint,
				needle,
				reply,
			)
		}
	}
}

// Reverse BREP roundtrip: a NEMA-17 style plate mesh (4 M3 clearance holes on the 31 mm bolt
// square, 22.2 mm pilot bore, R3 corners) must reverse into a rounded, holed AP242 solid.
@(test)
test_mbt_reverse_brep_nema17_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	in_stl := fmt.tprintf("/tmp/hwcad_mbt_nema17_%d.stl", pid)
	out_step := fmt.tprintf("/tmp/hwcad_mbt_nema17_%d.step", pid)
	defer _ = os.remove(in_stl)
	defer _ = os.remove(out_step)
	_ = os.remove(in_stl)
	_ = os.remove(out_step)

	spec := brep.Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 3.0,
		bolt_circle_r_mm = 15.5 * math.sqrt(2.0),
		hole_count       = 4,
		hole_r_mm        = 1.6,
		center_bore_r_mm = 11.1,
		start_angle_rad  = math.PI * 0.25,
		segs             = 48,
	}
	plate, plate_err, plate_ok := brep.make_bolt_circle_plate_mesh(spec)
	testing.expectf(t, plate_ok, "NEMA-17 plate mesh must build: %s", plate_err)
	if !plate_ok { return }
	defer mesh.mesh_destroy(&plate)

	stl_bytes := mesh.stl_encode_binary(&plate, allocator = context.temp_allocator)
	stl_err := os.write_entire_file_from_bytes(in_stl, stl_bytes)
	testing.expectf(t, stl_err == nil, "write NEMA-17 STL '%s': %v", in_stl, stl_err)
	if stl_err != nil { return }

	hint := "reverse_brep NEMA-17 roundtrip"
	args := mbt_obj(
		mbt_str("path", in_stl),
		mbt_str("out_step", out_step),
		mbt_str("name", "mbt_nema17_reverse"),
	)
	reply := mbt_call(t, 960, "cad_reverse_brep_step", args, hint)
	mbt_expect_success(t, reply, 960, hint)
	payload := mbt_payload(t, reply, hint)

	holes := mbt_num_field(payload, "holes")
	testing.expectf(
		t,
		holes == 5,
		"%s: 4 bolt holes plus the center bore must be recovered, got %g: %s",
		hint,
		holes,
		reply,
	)
	corner := mbt_num_field(payload, "corner_r_mm")
	testing.expectf(
		t,
		(corner > 2.5) && (corner < 3.5),
		"%s: the R3 vertical corner fillet must be recovered within 0.5 mm, got %g: %s",
		hint,
		corner,
		reply,
	)
	faces := mbt_num_field(payload, "faces")
	testing.expectf(
		t,
		faces > 10,
		"%s: a rounded holed plate must carry more than 10 faces, got %g: %s",
		hint,
		faces,
		reply,
	)
	testing.expectf(
		t,
		mbt_str_field(payload, "out_step") == out_step,
		"%s: payload must report the written path: %s",
		hint,
		reply,
	)
	mbt_expect_step_file(t, out_step, hint)
}

// Missing or unreadable inputs: absent `path`/`out_step` and a non-existent mesh must be rejected
// as tool errors before any solid is built or any file is created.
@(test)
test_mbt_reverse_brep_missing_and_empty_args :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	missing_in := fmt.tprintf("/tmp/hwcad_mbt_missing_%d.stl", pid)
	out_step := fmt.tprintf("/tmp/hwcad_mbt_missing_out_%d.step", pid)
	defer _ = os.remove(out_step)
	_ = os.remove(missing_in)
	_ = os.remove(out_step)

	hint := "reverse_brep missing path"
	reply := mbt_call(t, 970, "cad_reverse_brep_step", mbt_obj(mbt_str("out_step", out_step)), hint)
	mbt_expect_tool_error(t, reply, 970, hint)
	testing.expectf(t, strings.contains(reply, "path"), "%s: error must name 'path': %s", hint, reply)

	hint = "reverse_brep missing out_step"
	reply = mbt_call(t, 971, "cad_reverse_brep_step", mbt_obj(mbt_str("path", missing_in)), hint)
	mbt_expect_tool_error(t, reply, 971, hint)
	testing.expectf(t, strings.contains(reply, "out_step"), "%s: error must name 'out_step': %s", hint, reply)

	hint = "reverse_brep empty arguments"
	reply = mbt_call(t, 972, "cad_reverse_brep_step", `{}`, hint)
	mbt_expect_tool_error(t, reply, 972, hint)

	hint = "reverse_brep non-existent input"
	reply = mbt_call(
		t,
		973,
		"cad_reverse_brep_step",
		mbt_obj(mbt_str("path", missing_in), mbt_str("out_step", out_step)),
		hint,
	)
	mbt_expect_tool_error(t, reply, 973, hint)
	testing.expectf(t, !os.exists(out_step), "%s: a rejected request must not create '%s'", hint, out_step)
}
