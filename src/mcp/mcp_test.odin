package mcp

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:brep"
import "hwcad:ir"
import "hwcad:mesh"

// Role: Behavioural tests for the native stdio MCP server: handshake, tool inventory, and tool-call error paths.
// Wiring: Drives handle_request end-to-end with raw JSON-RPC lines; no subprocess or stdio needed.

STEP_FIXTURE :: "references/corpus/arris/tests/fixtures/blend/bicubic-top-box-edge-fillet/bicubic-top-box.step"
MISSING_STL  :: "references/corpus/mcp-does-not-exist.stl"
MISSING_STEP :: "references/corpus/mcp-does-not-exist.step"
PMI_FIXTURE  :: "references/corpus/nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp"

// Re-parses the JSON payload a tools/call reply carries in content[0].text, so a test can assert
// on real field values instead of substring matches.
tool_text_json :: proc(t: ^testing.T, reply: string) -> json.Object {
	root, rerr := json.parse_string(reply, .JSON, true, context.temp_allocator)
	if rerr != .None {
		testing.expectf(t, false, "tool reply must be valid JSON (err=%v): %s", rerr, reply)
		return {}
	}
	root_obj, root_ok := root.(json.Object)
	if !root_ok {
		testing.expect(t, false, "tool reply must be a JSON object")
		return {}
	}
	res_obj, res_ok := root_obj["result"].(json.Object)
	if !res_ok {
		testing.expect(t, false, "tool reply must carry a result object")
		return {}
	}
	content, content_ok := res_obj["content"].(json.Array)
	if !content_ok || len(content) == 0 {
		testing.expect(t, false, "tool result must carry a non-empty content array")
		return {}
	}
	first, first_ok := content[0].(json.Object)
	if !first_ok {
		testing.expect(t, false, "tool content entries must be objects")
		return {}
	}
	text, text_ok := first["text"].(json.String)
	if !text_ok {
		testing.expect(t, false, "tool content must carry a text field")
		return {}
	}
	payload, perr := json.parse_string(string(text), .JSON, true, context.temp_allocator)
	if perr != .None {
		testing.expectf(t, false, "tool text must be valid JSON (err=%v): %s", perr, string(text))
		return {}
	}
	payload_obj, payload_ok := payload.(json.Object)
	if !payload_ok {
		testing.expect(t, false, "tool text must be a JSON object")
		return {}
	}
	return payload_obj
}

// Numeric payload field as f64 (0 when absent or not a number).
tool_num :: proc(obj: json.Object, key: string) -> f64 {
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

// Boolean payload field (false when absent or not a JSON boolean).
tool_bool :: proc(obj: json.Object, key: string) -> bool {
	v, has := obj[key]
	if !has { return false }
	#partial switch x in v {
	case json.Boolean:
		return x
	}
	return false
}

// String payload field ("" when absent or not a JSON string).
tool_str :: proc(obj: json.Object, key: string) -> string {
	v, has := obj[key]
	if !has { return "" }
	#partial switch x in v {
	case json.String:
		return x
	}
	return ""
}

// Numeric element of a parsed reply array (0 when the value is not a number).
value_num :: proc(v: json.Value) -> f64 {
	#partial switch x in v {
	case json.Float:
		return x
	case json.Integer:
		return f64(x)
	}
	return 0
}

@(test)
test_mcp_initialize_list_and_call :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	init_reply := handle_request(`{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}`)
	testing.expect(t, strings.contains(init_reply, "hw_cad"), "initialize must report server name")
	testing.expect(t, strings.contains(init_reply, "protocolVersion"), "initialize must include protocolVersion")

	notif_reply := handle_request(`{"jsonrpc":"2.0","method":"notifications/initialized"}`)
	testing.expect_value(t, notif_reply, "")

	info_reply := handle_request(`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"cad_info","arguments":{"path":"references/corpus/nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp"}}}`)
	testing.expect(t, strings.contains(info_reply, "AP242"), "cad_info call must report AP242")
	testing.expect(t, strings.contains(info_reply, `"isError":false`), "cad_info call must succeed")
}

// Every advertised tool must appear in tools/list so clients can discover the full surface.
@(test)
test_mcp_tools_list_inventory :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	list_reply := handle_request(`{"jsonrpc":"2.0","id":2,"method":"tools/list"}`)
	testing.expect(t, strings.contains(list_reply, `"tools"`), "tools/list must return a tools array")
	parsed, perr := json.parse_string(list_reply, .JSON, true, context.temp_allocator)
	testing.expectf(t, perr == .None, "tools/list must emit valid JSON (err=%v): %s", perr, list_reply)
	_ = parsed

	names := [73]string{
		"cad_info",
		"cad_dfm",
		"cad_interference",
		"cad_snapshot",
		"cad_primitive",
		"cad_batch_dfm",
		"cad_nurbs_info",
		"cad_assembly_tree",
		"cad_csg",
		"cad_export_step",
		"cad_mass",
		"cad_repair",
		"cad_drawing",
		"cad_gear",
		"cad_pmi",
		"cad_slice",
		"cad_export_3mf",
		"cad_export_glb",
		"cad_voxelize",
		"cad_thread",
		"cad_eval",
		"cad_simplify",
		"cad_print_est",
		"cad_he_validate",
		"cad_dxf_extrude",
		"cad_fillet_boss",
		"cad_convert_mesh",
		"cad_bom",
		"cad_dfm_gpu",
		"cad_gyroid",
		"cad_spring",
		"cad_fastener",
		"cad_orient",
		"cad_deviation",
		"cad_sheet_bend",
		"cad_sheet_bracket",
		"cad_section_svg",
		"cad_nurbs_primitive",
		"cad_fk",
		"cad_urdf_export",
		"cad_ik",
		"cad_chain_collision",
		"cad_bolt_plate",
		"cad_grid_plate",
		"cad_enclosure",
		"cad_dfm_scorecard_svg",
		"cad_gt2_pulley",
		"cad_nurbs_skin",
		"cad_solve_sketch",
		"cad_heal_mesh",
		"cad_recognize_features",
		"cad_ssi_exact",
		"cad_bvh_csg",
		"cad_solve_sketch_spec",
		"cad_split_plane",
		"cad_reverse_hwcad",
		"cad_extrude_sketch",
		"cad_revolve_sketch",
		"cad_mesh_diff",
		"cad_sketch_gcode",
		"cad_slice_gcode",
		"cad_dxf_gcode",
		"cad_sketch_dxf",
		"cad_export_analytic_step",
		"cad_reverse_brep_step",
		"cad_dfm_v2",
		"cad_optimal_pull_axis",
		"cad_export_mech_step",
		"cad_tbrep_euler_check",
		"cad_dfm_matrix",
		"cad_dfm_v2_scorecard_svg",
		"cad_brep_dfm",
		"cad_brep_dfm_svg",
	}
	for name in names {
		testing.expectf(t, strings.contains(list_reply, name), "tools/list must include tool %s", name)
	}
	testing.expect_value(t, strings.count(list_reply, `"name":"cad_`), len(names))
}

// cad_brep_dfm analyzes an exported hex-standoff STEP analytically: 6 zero-draft hex walls,
// 1 exact cylindrical bore, and clean tool errors for missing or non-STEP paths.
@(test)
test_mcp_brep_dfm_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tmp := fmt.tprintf("/tmp/hwcad_mcp_brep_dfm_%d.step", os.get_pid())
	defer _ = os.remove(tmp)

	export_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":280,"method":"tools/call","params":{{"name":"cad_export_mech_step","arguments":{{"shape":"hex-standoff","across_flats":10,"bore_r":2.5,"h":15,"out_step":"%s"}}}}}}`,
		tmp,
	)
	export_reply := handle_request(export_req)
	testing.expect(t, strings.contains(export_reply, `"isError":false`), export_reply)
	testing.expect(t, os.exists(tmp), "hex-standoff STEP must be written")

	dfm_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":281,"method":"tools/call","params":{{"name":"cad_brep_dfm","arguments":{{"path":"%s"}}}}}}`,
		tmp,
	)
	dfm_reply := handle_request(dfm_req)
	testing.expect(t, strings.contains(dfm_reply, `"id":281`), "cad_brep_dfm must preserve the id")
	testing.expect(t, strings.contains(dfm_reply, `"isError":false`), dfm_reply)
	obj := tool_text_json(t, dfm_reply)
	testing.expect(t, tool_bool(obj, "ok"), "brep DFM report must be ok")
	testing.expect_value(t, int(tool_num(obj, "hole_count")), 1)
	testing.expect_value(t, int(tool_num(obj, "zero_draft_planes")), 6)

	missing_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":282,"method":"tools/call","params":{{"name":"cad_brep_dfm","arguments":{{"path":"/tmp/hwcad_mcp_brep_dfm_missing_%d.step"}}}}}}`,
		os.get_pid(),
	)
	missing_reply := handle_request(missing_req)
	testing.expect(t, strings.contains(missing_reply, `"isError":true`), missing_reply)

	bad_ext_reply := handle_request(`{"jsonrpc":"2.0","id":283,"method":"tools/call","params":{"name":"cad_brep_dfm","arguments":{"path":"not_a_step.stl"}}}`)
	testing.expect(t, strings.contains(bad_ext_reply, `"isError":true`), bad_ext_reply)
}

// cad_brep_dfm_svg renders the exact B-rep DFM report card SVG: inline markup on request and a
// written file when out_svg is given, with clean tool errors for bad paths.
@(test)
test_mcp_brep_dfm_svg_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tmp := fmt.tprintf("/tmp/hwcad_mcp_brep_dfm_svg_%d.step", os.get_pid())
	out_svg := fmt.tprintf("/tmp/hwcad_mcp_brep_dfm_svg_%d.svg", os.get_pid())
	defer _ = os.remove(tmp)
	defer _ = os.remove(out_svg)

	export_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":290,"method":"tools/call","params":{{"name":"cad_export_mech_step","arguments":{{"shape":"hex-standoff","across_flats":10,"bore_r":2.5,"h":15,"out_step":"%s"}}}}}}`,
		tmp,
	)
	export_reply := handle_request(export_req)
	testing.expect(t, strings.contains(export_reply, `"isError":false`), export_reply)
	testing.expect(t, os.exists(tmp), "hex-standoff STEP must be written")

	inline_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":291,"method":"tools/call","params":{{"name":"cad_brep_dfm_svg","arguments":{{"path":"%s"}}}}}}`,
		tmp,
	)
	inline_reply := handle_request(inline_req)
	testing.expect(t, strings.contains(inline_reply, `"isError":false`), inline_reply)
	obj := tool_text_json(t, inline_reply)
	testing.expect(t, tool_bool(obj, "ok"), "embedded extracted JSON must parse and report ok")
	inline_svg := tool_str(obj, "svg")
	testing.expect(t, strings.contains(inline_svg, "<svg"), "inline SVG must open an svg element")
	testing.expect(t, strings.contains(inline_svg, "</svg>"), "inline SVG must close the svg element")
	testing.expect(t, strings.contains(inline_svg, "960"), "inline SVG must use the 960-wide Swiss Grid card")

	write_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":292,"method":"tools/call","params":{{"name":"cad_brep_dfm_svg","arguments":{{"path":"%s","out_svg":"%s"}}}}}}`,
		tmp, out_svg,
	)
	write_reply := handle_request(write_req)
	testing.expect(t, strings.contains(write_reply, `"isError":false`), write_reply)
	testing.expect(t, os.exists(out_svg), "out_svg must be written")
	svg_bytes, svg_err := os.read_entire_file_from_path(out_svg, context.temp_allocator)
	testing.expectf(t, svg_err == nil, "written SVG must be readable (err=%v)", svg_err)
	testing.expect(t, len(svg_bytes) > 0, "written SVG must be non-empty")

	bad_ext_reply := handle_request(`{"jsonrpc":"2.0","id":293,"method":"tools/call","params":{"name":"cad_brep_dfm_svg","arguments":{"path":"not_a_step.stl"}}}`)
	testing.expect(t, strings.contains(bad_ext_reply, `"isError":true`), bad_ext_reply)

	bad_svg_reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":294,"method":"tools/call","params":{"name":"cad_brep_dfm_svg","arguments":{"path":"`,
		tmp,
		`","out_svg":"/tmp/not_an_svg.txt"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_svg_reply, `"isError":true`), bad_svg_reply)
}

// A missing STL must surface as a tool-level error while keeping the JSON-RPC id intact.
@(test)
test_mcp_batch_dfm_missing_file :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"cad_batch_dfm","arguments":{"path":"`,
		MISSING_STL,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":7`), "integer JSON-RPC id must be preserved")
	testing.expect(t, strings.contains(reply, `"isError":true`), "missing STL must produce a tool error")
	testing.expect(t, strings.contains(reply, "result"), "tool errors are reported inside a result payload")
}

// STEP-only tools must run on a real fixture when present and fail cleanly when it is absent.
@(test)
test_mcp_nurbs_and_assembly_tools :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	have_fixture := os.exists(STEP_FIXTURE)

	nurbs_reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":12,"method":"tools/call","params":{"name":"cad_nurbs_info","arguments":{"path":"`,
		STEP_FIXTURE,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(nurbs_reply, `"id":12`), "cad_nurbs_info must preserve the id")
	if have_fixture {
		testing.expect(t, strings.contains(nurbs_reply, `isError":false`), nurbs_reply)
		testing.expect(t, strings.contains(nurbs_reply, `surfaces`), "cad_nurbs_info must report surface counts")
		testing.expect(t, strings.contains(nurbs_reply, `curves`), "cad_nurbs_info must report curve counts")
		testing.expect(t, strings.contains(nurbs_reply, `degree_histogram`), "cad_nurbs_info must report a degree histogram")
	} else {
		testing.expect(t, strings.contains(nurbs_reply, `"isError":true`), nurbs_reply)
	}

	asm_reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":13,"method":"tools/call","params":{"name":"cad_assembly_tree","arguments":{"path":"`,
		STEP_FIXTURE,
		`","limit":5}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(asm_reply, `"id":13`), "cad_assembly_tree must preserve the id")
	if have_fixture {
		testing.expect(t, strings.contains(asm_reply, `"isError":false`), asm_reply)
		testing.expect(t, strings.contains(asm_reply, `total_occurrences`), "cad_assembly_tree must report occurrence count")
		testing.expect(t, strings.contains(asm_reply, `occurrences`), "cad_assembly_tree must report an occurrences array")
	} else {
		testing.expect(t, strings.contains(asm_reply, `"isError":true`), asm_reply)
	}

	miss_nurbs := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":14,"method":"tools/call","params":{"name":"cad_nurbs_info","arguments":{"path":"`,
		MISSING_STEP,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss_nurbs, `"id":14`), "missing STEP must preserve the id")
	testing.expect(t, strings.contains(miss_nurbs, `"isError":true`), "missing STEP must produce a tool error")

	miss_asm := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":15,"method":"tools/call","params":{"name":"cad_assembly_tree","arguments":{"path":"`,
		MISSING_STEP,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss_asm, `"id":15`), "missing STEP must preserve the id")
	testing.expect(t, strings.contains(miss_asm, `"isError":true`), "missing STEP must produce a tool error")
}

// cad_pmi must summarize real NIST AP242 GD&T when the corpus is checked out.
@(test)
test_mcp_pmi_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pmi_reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":21,"method":"tools/call","params":{"name":"cad_pmi","arguments":{"path":"`,
		PMI_FIXTURE,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(pmi_reply, `"id":21`), "cad_pmi must preserve the id")
	if os.exists(PMI_FIXTURE) {
		testing.expect(t, strings.contains(pmi_reply, `"isError":false`), pmi_reply)
		testing.expect(t, strings.contains(pmi_reply, `gdt`), "cad_pmi must report a gdt count")
		testing.expect(t, strings.contains(pmi_reply, `total`), "cad_pmi must report an entry total")
	} else {
		testing.expect(t, strings.contains(pmi_reply, `"isError":true`), pmi_reply)
	}
}

// cad_thread must emit a watertight ISO 68-1 shaft and reject impossible parameters.
@(test)
test_mcp_thread_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	reply := handle_request(`{"jsonrpc":"2.0","id":41,"method":"tools/call","params":{"name":"cad_thread","arguments":{"major_d_mm":8,"pitch_mm":1.25,"length_mm":12}}}`)
	testing.expect(t, strings.contains(reply, `"id":41`), "cad_thread must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)
	parsed, perr := json.parse_string(reply, .JSON, true, context.temp_allocator)
	testing.expectf(t, perr == .None, "cad_thread must emit valid JSON (err=%v): %s", perr, reply)
	_ = parsed
	testing.expect(t, strings.contains(reply, `watertight\":true`), "M8 shaft must be watertight")
	testing.expect(t, strings.contains(reply, `segs_per_turn\":32`), "cad_thread must default to 32 segments per turn")
	testing.expect(t, strings.contains(reply, `\"tris\":`), "cad_thread must report a triangle count")
	testing.expect(t, strings.contains(reply, `volume_mm3`), "cad_thread must report a volume")
	testing.expect(t, strings.contains(reply, `major_d_mm`), "cad_thread must echo the requested diameter")

	bad := handle_request(`{"jsonrpc":"2.0","id":42,"method":"tools/call","params":{"name":"cad_thread","arguments":{"major_d_mm":8,"pitch_mm":-1.25,"length_mm":12}}}`)
	testing.expect(t, strings.contains(bad, `"id":42`), "invalid thread must preserve the id")
	testing.expect(t, strings.contains(bad, `"isError":true`), "non-positive pitch must be rejected")
}

// cad_eval must parse and evaluate inline .hwcad text, merge live bodies, and export on request.
@(test)
test_mcp_eval_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// Inline .hwcad source: a 20x20x10 block with a 4 mm radius through hole (boolean subtract).
	eval_reply := handle_request(`{"jsonrpc":"2.0","id":61,"method":"tools/call","params":{"name":"cad_eval","arguments":{"source":"doc \"eval_box\"\nfeature \"block\" box p=20,20,10,0,0,0 sketch=0\nfeature \"hole\" cylinder p=4,14,10,10,-2,0 sketch=0\nfeature \"drilled\" boolean_subtract deps=block,hole\n"}}}`)
	testing.expect(t, strings.contains(eval_reply, `"id":61`), "cad_eval must preserve the id")
	testing.expect(t, strings.contains(eval_reply, `"isError":false`), eval_reply)
	parsed, perr := json.parse_string(eval_reply, .JSON, true, context.temp_allocator)
	testing.expectf(t, perr == .None, "cad_eval must emit valid JSON (err=%v): %s", perr, eval_reply)
	_ = parsed
	testing.expect(t, strings.contains(eval_reply, `name\":\"eval_box\"`), "cad_eval must report the document name")
	testing.expect(t, strings.contains(eval_reply, `bodies\":1`), "the boolean subtract must leave exactly one live body")
	testing.expect(t, strings.contains(eval_reply, `tris\":`), "cad_eval must report a triangle count")
	testing.expect(t, strings.contains(eval_reply, `total_vol_mm3`), "cad_eval must report the merged volume")

	out_stl := "mcp_eval_tmp.stl"
	defer os.remove(out_stl)
	exported := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":62,"method":"tools/call","params":{"name":"cad_eval","arguments":{"source":"doc \"cube\"\nfeature \"body\" box p=10,10,10,0,0,0 sketch=0\n","out_stl":"`,
		out_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(exported, `"isError":false`), exported)
	testing.expect(t, strings.contains(exported, `out_stl`), "cad_eval must echo the requested STL path")
	testing.expect(t, os.exists(out_stl), "cad_eval must write out_stl when asked")

	empty := handle_request(`{"jsonrpc":"2.0","id":63,"method":"tools/call","params":{"name":"cad_eval","arguments":{}}}`)
	testing.expect(t, strings.contains(empty, `"id":63`), "missing input must preserve the id")
	testing.expect(t, strings.contains(empty, `"isError":true`), "cad_eval must require source or path")

	bad_src := handle_request(`{"jsonrpc":"2.0","id":64,"method":"tools/call","params":{"name":"cad_eval","arguments":{"source":"feature \"x\" widget p=1"}}}`)
	testing.expect(t, strings.contains(bad_src, `"id":64`), "bad source must preserve the id")
	testing.expect(t, strings.contains(bad_src, `"isError":true`), "an unknown .hwcad feature kind must be rejected")
}

// cad_voxelize must fail cleanly on a missing mesh and voxelize a generated box on a temp STL.
@(test)
test_mcp_voxelize_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	miss := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":71,"method":"tools/call","params":{"name":"cad_voxelize","arguments":{"path":"`,
		MISSING_STL,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss, `"id":71`), "missing STL must preserve the id")
	testing.expect(t, strings.contains(miss, `"isError":true`), "missing STL must produce a tool error")

	// The voxel input is generated by cad_primitive so the test needs no binary fixture checked in.
	box_stl := "mcp_voxelize_tmp_box.stl"
	grid_stl := "mcp_voxelize_tmp_grid.stl"
	defer os.remove(box_stl)
	defer os.remove(grid_stl)
	prim := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":72,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_stl,
		`","a":10,"b":8,"c":6}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim, `"isError":false`), prim)
	if !os.exists(box_stl) {
		testing.expect(t, false, "cad_primitive must write the voxel test STL")
		return
	}

	vox := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":73,"method":"tools/call","params":{"name":"cad_voxelize","arguments":{"path":"`,
		box_stl,
		`","pitch_mm":1.5,"max_dim":32,"include_supports":true,"out_path":"`,
		grid_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(vox, `"id":73`), "cad_voxelize must preserve the id")
	testing.expect(t, strings.contains(vox, `"isError":false`), vox)
	parsed, perr := json.parse_string(vox, .JSON, true, context.temp_allocator)
	testing.expectf(t, perr == .None, "cad_voxelize must emit valid JSON (err=%v): %s", perr, vox)
	_ = parsed
	vox_keys := [6]string{"nx", "ny", "nz", "solid_count", "solid_vol_mm3", "support_count"}
	for key in vox_keys {
		testing.expectf(t, strings.contains(vox, key), "cad_voxelize must report %s", key)
	}
	testing.expect(t, strings.contains(vox, `pitch_mm`), "cad_voxelize must report the effective pitch")
	testing.expect(t, os.exists(grid_stl), "cad_voxelize must write out_path when asked")

	bad_pitch := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":74,"method":"tools/call","params":{"name":"cad_voxelize","arguments":{"path":"`,
		box_stl,
		`","pitch_mm":0}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_pitch, `"id":74`), "bad pitch must preserve the id")
	testing.expect(t, strings.contains(bad_pitch, `"isError":true`), "a non-positive pitch must be rejected")
}

// cad_simplify, cad_print_est, and cad_he_validate must run on a generated box STL and fail cleanly
// on missing inputs. The mesh comes from cad_primitive so no binary fixture needs to be checked in.
@(test)
test_mcp_simplify_print_he_tools :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_stl := "mcp_mesh_ops_tmp_box.stl"
	lod_stl := "mcp_mesh_ops_tmp_lod.stl"
	gcode_path := "mcp_mesh_ops_tmp.gcode"
	defer os.remove(box_stl)
	defer os.remove(lod_stl)
	defer os.remove(gcode_path)

	// Missing inputs must surface as tool errors while keeping the JSON-RPC id intact.
	miss_simplify := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":81,"method":"tools/call","params":{"name":"cad_simplify","arguments":{"path":"`,
		MISSING_STL,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss_simplify, `"id":81`), "cad_simplify must preserve the id")
	testing.expect(t, strings.contains(miss_simplify, `"isError":true`), "missing mesh must produce a tool error")

	miss_print := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":82,"method":"tools/call","params":{"name":"cad_print_est","arguments":{"path":"`,
		MISSING_STL,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss_print, `"id":82`), "cad_print_est must preserve the id")
	testing.expect(t, strings.contains(miss_print, `"isError":true`), "missing mesh must produce a tool error")

	miss_he := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":83,"method":"tools/call","params":{"name":"cad_he_validate","arguments":{"path":"`,
		MISSING_STL,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss_he, `"id":83`), "cad_he_validate must preserve the id")
	testing.expect(t, strings.contains(miss_he, `"isError":true`), "missing mesh must produce a tool error")

	prim := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":84,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_stl,
		`","a":20,"b":16,"c":12}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim, `"isError":false`), prim)
	if !os.exists(box_stl) {
		testing.expect(t, false, "cad_primitive must write the mesh-operations test STL")
		return
	}

	// Cluster-cell mode with an explicit STL export.
	simplified := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":85,"method":"tools/call","params":{"name":"cad_simplify","arguments":{"path":"`,
		box_stl,
		`","cell_mm":2.0,"out_path":"`,
		lod_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(simplified, `"id":85`), "cad_simplify must preserve the id")
	testing.expect(t, strings.contains(simplified, `"isError":false`), simplified)
	simplify_json, simplify_err := json.parse_string(simplified, .JSON, true, context.temp_allocator)
	testing.expectf(t, simplify_err == .None, "cad_simplify must emit valid JSON (err=%v): %s", simplify_err, simplified)
	_ = simplify_json
	simplify_keys := [4]string{"src_tris", "dst_tris", "reduction_ratio", "cell_mm"}
	for key in simplify_keys {
		testing.expectf(t, strings.contains(simplified, key), "cad_simplify must report %s", key)
	}
	testing.expect(t, strings.contains(simplified, `out_path`), "cad_simplify must echo the requested STL path")
	testing.expect(t, os.exists(lod_stl), "cad_simplify must write out_path when asked")

	// Target-triangle mode (no cell_mm) must succeed on the same mesh.
	targeted := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":86,"method":"tools/call","params":{"name":"cad_simplify","arguments":{"path":"`,
		box_stl,
		`","target_tris":100}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(targeted, `"isError":false`), targeted)
	testing.expect(t, strings.contains(targeted, `dst_tris`), "cad_simplify must report the output triangle count")

	bad_cell := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":87,"method":"tools/call","params":{"name":"cad_simplify","arguments":{"path":"`,
		box_stl,
		`","cell_mm":0}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_cell, `"id":87`), "bad cell must preserve the id")
	testing.expect(t, strings.contains(bad_cell, `"isError":true`), "a non-positive cell_mm must be rejected")

	// FDM estimate plus G-code export.
	printed := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":88,"method":"tools/call","params":{"name":"cad_print_est","arguments":{"path":"`,
		box_stl,
		`","layer_height_mm":0.5,"infill_ratio":0.25,"perimeters":2,"out_gcode":"`,
		gcode_path,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(printed, `"id":88`), "cad_print_est must preserve the id")
	testing.expect(t, strings.contains(printed, `"isError":false`), printed)
	print_json, print_err := json.parse_string(printed, .JSON, true, context.temp_allocator)
	testing.expectf(t, print_err == .None, "cad_print_est must emit valid JSON (err=%v): %s", print_err, printed)
	_ = print_json
	print_keys := [8]string{
		"layer_count",
		"perimeter_len_mm",
		"infill_len_mm",
		"travel_len_mm",
		"extruded_vol_mm3",
		"filament_len_mm",
		"filament_mass_g",
		"estimated_time_s",
	}
	for key in print_keys {
		testing.expectf(t, strings.contains(printed, key), "cad_print_est must report %s", key)
	}
	testing.expect(t, strings.contains(printed, `gcode_bytes`), "cad_print_est must report the program size")
	testing.expect(t, os.exists(gcode_path), "cad_print_est must write out_gcode when asked")

	bad_layer := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":89,"method":"tools/call","params":{"name":"cad_print_est","arguments":{"path":"`,
		box_stl,
		`","layer_height_mm":-0.2}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_layer, `"id":89`), "bad layer height must preserve the id")
	testing.expect(t, strings.contains(bad_layer, `"isError":true`), "a non-positive layer height must be rejected")

	// Half-edge topology kernel validation of the same watertight box.
	validated := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":90,"method":"tools/call","params":{"name":"cad_he_validate","arguments":{"path":"`,
		box_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(validated, `"id":90`), "cad_he_validate must preserve the id")
	testing.expect(t, strings.contains(validated, `"isError":false`), validated)
	he_json, he_err := json.parse_string(validated, .JSON, true, context.temp_allocator)
	testing.expectf(t, he_err == .None, "cad_he_validate must emit valid JSON (err=%v): %s", he_err, validated)
	_ = he_json
	he_keys := [11]string{
		"verts",
		"edges",
		"faces",
		"halfedges",
		"euler_chi",
		"genus_hint",
		"boundary_halfedges",
		"non_manifold_edges",
		"twin_mismatch",
		"loop_broken",
		"valid",
	}
	for key in he_keys {
		testing.expectf(t, strings.contains(validated, key), "cad_he_validate must report %s", key)
	}
	testing.expect(t, strings.contains(validated, `euler_chi`), "cad_he_validate must report the Euler characteristic")
}

// cad_fillet_boss must revolve a watertight boss whose filleted base carries more material than
// the bare cylinder, and must reject a blend radius that reaches the boss height.
@(test)
test_mcp_fillet_boss_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	boss_stl := "mcp_fillet_boss_tmp.stl"
	defer os.remove(boss_stl)

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":101,"method":"tools/call","params":{"name":"cad_fillet_boss","arguments":{"r_cyl":8,"h_cyl":10,"r_blend":2,"out_path":"`,
		boss_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":101`), "cad_fillet_boss must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect(t, tool_bool(payload, "watertight"), "the filleted boss must be watertight")
	testing.expect(t, tool_num(payload, "tris") > 0, "cad_fillet_boss must report a triangle count")
	fillet_vol := tool_num(payload, "fillet_vol_mm3")
	testing.expectf(t, fillet_vol > 0, "the analytic fillet volume must be positive (got %g)", fillet_vol)
	cyl_vol := math.PI * 8.0 * 8.0 * 10.0
	boss_vol := tool_num(payload, "volume_mm3")
	testing.expectf(t, boss_vol > cyl_vol, "boss volume %.3f mm^3 must exceed the bare cylinder %.3f mm^3", boss_vol, cyl_vol)
	testing.expectf(t, math.abs(boss_vol - (cyl_vol + fillet_vol)) < 0.02 * cyl_vol,
		"boss volume %.3f mm^3 must match cylinder + fillet %.3f mm^3", boss_vol, cyl_vol + fillet_vol)
	testing.expect(t, tool_str(payload, "out_path") == boss_stl, "cad_fillet_boss must echo out_path")
	testing.expect(t, os.exists(boss_stl), "cad_fillet_boss must write out_path")

	bad := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":102,"method":"tools/call","params":{"name":"cad_fillet_boss","arguments":{"r_cyl":8,"h_cyl":4,"r_blend":5,"out_path":"`,
		boss_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad, `"id":102`), "an invalid boss must preserve the id")
	testing.expect(t, strings.contains(bad, `"isError":true`), "r_blend must be smaller than h_cyl")
}

// cad_convert_mesh must re-export one generated STL as 3MF and GLB, and reject unknown formats.
@(test)
test_mcp_convert_mesh_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_stl := "mcp_convert_tmp_box.stl"
	tmf_path := "mcp_convert_tmp_box.3mf"
	glb_path := "mcp_convert_tmp_box.glb"
	defer os.remove(box_stl)
	defer os.remove(tmf_path)
	defer os.remove(glb_path)

	// The source mesh is generated by cad_primitive so the test needs no binary fixture checked in.
	prim := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":111,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_stl,
		`","a":12,"b":9,"c":7}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim, `"isError":false`), prim)
	if !os.exists(box_stl) {
		testing.expect(t, false, "cad_primitive must write the conversion test STL")
		return
	}

	to_3mf := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":112,"method":"tools/call","params":{"name":"cad_convert_mesh","arguments":{"path":"`,
		box_stl,
		`","out_path":"`,
		tmf_path,
		`","name":"convert_box"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(to_3mf, `"id":112`), "cad_convert_mesh must preserve the id")
	testing.expect(t, strings.contains(to_3mf, `"isError":false`), to_3mf)
	to_3mf_payload := tool_text_json(t, to_3mf)
	testing.expect_value(t, tool_str(to_3mf_payload, "format"), "3mf")
	testing.expect_value(t, tool_str(to_3mf_payload, "in_path"), box_stl)
	testing.expect_value(t, tool_str(to_3mf_payload, "out_path"), tmf_path)
	testing.expect(t, tool_num(to_3mf_payload, "tris") > 0, "cad_convert_mesh must report a triangle count")
	testing.expect(t, tool_bool(to_3mf_payload, "watertight"), "the exported box must stay watertight")
	testing.expect(t, os.exists(tmf_path), "cad_convert_mesh must write the 3MF")

	to_glb := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":113,"method":"tools/call","params":{"name":"cad_convert_mesh","arguments":{"path":"`,
		box_stl,
		`","out_path":"`,
		glb_path,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(to_glb, `"id":113`), "cad_convert_mesh must preserve the id")
	testing.expect(t, strings.contains(to_glb, `"isError":false`), to_glb)
	to_glb_payload := tool_text_json(t, to_glb)
	testing.expect_value(t, tool_str(to_glb_payload, "format"), "glb")
	testing.expect(t, tool_num(to_glb_payload, "tris") > 0, "the GLB export must report a triangle count")
	testing.expect(t, os.exists(glb_path), "cad_convert_mesh must write the GLB")

	bad_out := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":114,"method":"tools/call","params":{"name":"cad_convert_mesh","arguments":{"path":"`,
		box_stl,
		`","out_path":"mcp_convert_tmp_box.xyz"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_out, `"id":114`), "a bad extension must preserve the id")
	testing.expect(t, strings.contains(bad_out, `"isError":true`), "an unsupported output extension must be rejected")

	miss_in := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":115,"method":"tools/call","params":{"name":"cad_convert_mesh","arguments":{"path":"`,
		MISSING_STL,
		`","out_path":"`,
		glb_path,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss_in, `"id":115`), "a missing input must preserve the id")
	testing.expect(t, strings.contains(miss_in, `"isError":true`), "a missing input mesh must produce a tool error")
}

// cad_dxf_extrude must turn a closed DXF square into a watertight solid of the exact volume.
@(test)
test_mcp_dxf_extrude_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	dxf_path := "mcp_dxf_tmp_square.dxf"
	stl_path := "mcp_dxf_tmp_square.stl"
	defer os.remove(dxf_path)
	defer os.remove(stl_path)

	// Unitless ($INSUNITS absent) 10 x 10 mm closed LWPOLYLINE square.
	dxf := `0
SECTION
2
ENTITIES
0
LWPOLYLINE
8
0
90
4
70
1
10
0
20
0
10
10
20
0
10
10
20
10
10
0
20
10
0
ENDSEC
0
EOF
`
	if werr := os.write_entire_file_from_string(dxf_path, dxf); werr != nil {
		testing.expectf(t, false, "writing the DXF fixture failed: %v", werr)
		return
	}

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":121,"method":"tools/call","params":{"name":"cad_dxf_extrude","arguments":{"path":"`,
		dxf_path,
		`","height_mm":5,"out_path":"`,
		stl_path,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":121`), "cad_dxf_extrude must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, tool_num(payload, "loops"), 1.0)
	testing.expect(t, tool_num(payload, "tris") > 0, "cad_dxf_extrude must report a triangle count")
	testing.expect(t, tool_bool(payload, "watertight"), "the extruded square must be watertight")
	testing.expect_value(t, tool_num(payload, "scale_to_mm"), 1.0)
	vol := tool_num(payload, "volume_mm3")
	testing.expectf(t, math.abs(vol - 500.0) < 0.01, "10 x 10 x 5 square must be 500 mm^3 (got %.4f)", vol)
	testing.expect(t, tool_str(payload, "out_path") == stl_path, "cad_dxf_extrude must echo out_path")
	testing.expect(t, os.exists(stl_path), "cad_dxf_extrude must write the STL")

	bad_h := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":122,"method":"tools/call","params":{"name":"cad_dxf_extrude","arguments":{"path":"`,
		dxf_path,
		`","height_mm":0,"out_path":"`,
		stl_path,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_h, `"id":122`), "a bad height must preserve the id")
	testing.expect(t, strings.contains(bad_h, `"isError":true`), "a non-positive height must be rejected")

	miss := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":123,"method":"tools/call","params":{"name":"cad_dxf_extrude","arguments":{"path":"references/corpus/mcp-does-not-exist.dxf","height_mm":5,"out_path":"`,
		stl_path,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss, `"id":123`), "a missing DXF must preserve the id")
	testing.expect(t, strings.contains(miss, `"isError":true`), "a missing DXF must produce a tool error")
}

// Tiny synthetic assembly: 3x bolt and 1x bracket under one fixture parent, so the BOM is
// total_instances=4 over unique_parts=2. No geometry is needed, only the NAUO links.
@(private = "file")
MCP_BOM_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('mcp_synthetic_bom.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP214_AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=PRODUCT('bolt','bolt','',#90);
#2=PRODUCT('bracket','bracket','',#90);
#3=PRODUCT('fixture','fixture','',#90);
#10=PRODUCT_DEFINITION_FORMATION('','',#1);
#11=PRODUCT_DEFINITION_FORMATION('','',#2);
#12=PRODUCT_DEFINITION_FORMATION('','',#3);
#20=PRODUCT_DEFINITION('design','',#10,#90);
#21=PRODUCT_DEFINITION('design','',#11,#90);
#22=PRODUCT_DEFINITION('design','',#12,#90);
#30=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#22,#20,$);
#31=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','','',#22,#20,$);
#32=NEXT_ASSEMBLY_USAGE_OCCURRENCE('3','','',#22,#20,$);
#33=NEXT_ASSEMBLY_USAGE_OCCURRENCE('4','','',#22,#21,$);
#90=GEOMETRIC_REPRESENTATION_CONTEXT(3);
ENDSEC;
END-ISO-10303-21;
`

// cad_bom must aggregate a STEP assembly into Markdown and CSV tables, and reject bad input.
@(test)
test_mcp_bom_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	step_path := "mcp_bom_tmp_assembly.stp"
	defer os.remove(step_path)
	if werr := os.write_entire_file_from_string(step_path, MCP_BOM_STEP); werr != nil {
		testing.expectf(t, false, "writing the STEP BOM fixture failed: %v", werr)
		return
	}

	md_reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":131,"method":"tools/call","params":{"name":"cad_bom","arguments":{"path":"`,
		step_path,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(md_reply, `"id":131`), "cad_bom must preserve the id")
	testing.expect(t, strings.contains(md_reply, `"isError":false`), md_reply)

	md_payload := tool_text_json(t, md_reply)
	testing.expect_value(t, tool_num(md_payload, "total_instances"), 4.0)
	testing.expect_value(t, tool_num(md_payload, "unique_parts"), 2.0)
	testing.expect_value(t, tool_str(md_payload, "format"), "md")
	md_table := tool_str(md_payload, "table")
	testing.expect(t, strings.contains(md_table, "bolt"), "the Markdown BOM must list the bolt part")
	testing.expect(t, strings.contains(md_table, "bracket"), "the Markdown BOM must list the bracket part")
	testing.expect(t, strings.contains(md_table, "|"), "the Markdown BOM must be a pipe table")

	csv_reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":132,"method":"tools/call","params":{"name":"cad_bom","arguments":{"path":"`,
		step_path,
		`","format":"csv"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(csv_reply, `"id":132`), "cad_bom must preserve the id")
	testing.expect(t, strings.contains(csv_reply, `"isError":false`), csv_reply)

	csv_payload := tool_text_json(t, csv_reply)
	testing.expect_value(t, tool_str(csv_payload, "format"), "csv")
	csv_table := tool_str(csv_payload, "table")
	testing.expect(t, strings.contains(csv_table, ","), "the CSV BOM must be comma separated")
	testing.expect(t, strings.contains(csv_table, "\n"), "the CSV BOM must carry one line per part")

	bad_format := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":133,"method":"tools/call","params":{"name":"cad_bom","arguments":{"path":"`,
		step_path,
		`","format":"xml"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_format, `"id":133`), "a bad format must preserve the id")
	testing.expect(t, strings.contains(bad_format, `"isError":true`), "an unknown BOM format must be rejected")

	miss := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":134,"method":"tools/call","params":{"name":"cad_bom","arguments":{"path":"`,
		MISSING_STEP,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss, `"id":134`), "a missing STEP must preserve the id")
	testing.expect(t, strings.contains(miss, `"isError":true`), "a missing STEP must produce a tool error")
}

// cad_dfm_gpu must classify a generated box on the GPU and report counts, areas, and kernel time.
@(test)
test_mcp_dfm_gpu_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_stl := "mcp_dfm_gpu_tmp_box.stl"
	defer os.remove(box_stl)

	// The box comes from cad_primitive so no binary fixture has to be checked in.
	prim := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":141,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_stl,
		`","a":20,"b":20,"c":20}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim, `"isError":false`), prim)
	if !os.exists(box_stl) {
		testing.expect(t, false, "cad_primitive must write the DFM GPU test STL")
		return
	}

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":142,"method":"tools/call","params":{"name":"cad_dfm_gpu","arguments":{"path":"`,
		box_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":142`), "cad_dfm_gpu must preserve the id")
	if strings.contains(reply, `"isError":false`) {
		payload := tool_text_json(t, reply)
		testing.expect(t, tool_num(payload, "tris") > 0, "cad_dfm_gpu must report a triangle count")
		testing.expect(t, tool_num(payload, "bed_area_mm2") > 0,
			"a box resting on the bed must report a bed contact area")
		testing.expect(t, tool_num(payload, "gpu_ms") >= 0, "cad_dfm_gpu must report the kernel time")
		testing.expect(t, tool_num(payload, "overhang_area_mm2") >= 0, "the GPU overhang area must be finite")
	} else {
		// Hosts without a usable Metal device must still fail as a clean tool error.
		testing.expect(t, strings.contains(reply, `"isError":true`), reply)
	}

	miss := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":143,"method":"tools/call","params":{"name":"cad_dfm_gpu","arguments":{"path":"`,
		MISSING_STL,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss, `"id":143`), "a missing mesh must preserve the id")
	testing.expect(t, strings.contains(miss, `"isError":true`), "a missing mesh must produce a tool error")
}

// cad_gyroid must extract a box-clipped TPMS lattice into a watertight STL of bounded volume and
// must reject non-positive dimensions and a missing output path.
@(test)
test_mcp_gyroid_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	gyroid_stl := "mcp_gyroid_tmp.stl"
	defer os.remove(gyroid_stl)

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":151,"method":"tools/call","params":{"name":"cad_gyroid","arguments":{"size_mm":12,"cell_mm":6,"wall_mm":0.8,"res":20,"out_path":"`,
		gyroid_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":151`), "cad_gyroid must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	tris := tool_num(payload, "tris")
	testing.expectf(t, tris > 0, "cad_gyroid must report a triangle count (got %g)", tris)
	testing.expect(t, strings.contains(reply, `watertight`), "cad_gyroid must report watertightness")
	vol := tool_num(payload, "volume_mm3")
	testing.expectf(t, vol > 0 && vol < 12.0 * 12.0 * 12.0,
		"gyroid volume %.3f mm^3 must be positive and inside the 12 mm box", vol)
	testing.expect(t, tool_str(payload, "out_path") == gyroid_stl, "cad_gyroid must echo out_path")
	testing.expect(t, os.exists(gyroid_stl), "cad_gyroid must write out_path")

	bad_wall := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":152,"method":"tools/call","params":{"name":"cad_gyroid","arguments":{"size_mm":12,"cell_mm":6,"wall_mm":0,"out_path":"`,
		gyroid_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_wall, `"id":152`), "a bad wall must preserve the id")
	testing.expect(t, strings.contains(bad_wall, `"isError":true`), "a non-positive wall_mm must be rejected")

	miss_out := handle_request(`{"jsonrpc":"2.0","id":153,"method":"tools/call","params":{"name":"cad_gyroid","arguments":{"size_mm":12,"cell_mm":6,"wall_mm":0.8}}}`)
	testing.expect(t, strings.contains(miss_out, `"id":153`), "a missing out_path must preserve the id")
	testing.expect(t, strings.contains(miss_out, `"isError":true`), "cad_gyroid must require out_path")
}

// cad_spring must sweep a watertight helical tube whose volume matches the Pappus-Guldinus value,
// and cad_fastener must build every ISO kind while rejecting unknown sizes and kinds.
@(test)
test_mcp_spring_and_fastener_tools :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	spring_stl := "mcp_spring_tmp.stl"
	nut_stl := "mcp_fastener_tmp_nut.stl"
	washer_stl := "mcp_fastener_tmp_washer.stl"
	head_stl := "mcp_fastener_tmp_head.stl"
	defer os.remove(spring_stl)
	defer os.remove(nut_stl)
	defer os.remove(washer_stl)
	defer os.remove(head_stl)

	spring := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":161,"method":"tools/call","params":{"name":"cad_spring","arguments":{"mean_r":8,"wire_r":1,"pitch":4,"turns":4,"out_path":"`,
		spring_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(spring, `"id":161`), "cad_spring must preserve the id")
	testing.expect(t, strings.contains(spring, `"isError":false`), spring)

	spring_payload := tool_text_json(t, spring)
	testing.expect(t, tool_bool(spring_payload, "watertight"), "the helical spring must be watertight")
	spring_tris := tool_num(spring_payload, "tris")
	testing.expectf(t, spring_tris > 0, "cad_spring must report a triangle count (got %g)", spring_tris)
	// Pappus-Guldinus: the swept wire disk volume is pi * r^2 * helix length, and a 16-gon wire
	// profile inscribes the circle, so the mesh volume lands a couple of percent below it.
	circumference := 2.0 * math.PI * 8.0
	helix_len := 4.0 * math.sqrt(circumference * circumference + 4.0 * 4.0)
	analytic_vol := math.PI * 1.0 * helix_len
	spring_vol := tool_num(spring_payload, "volume_mm3")
	testing.expectf(t, spring_vol > 0.9 * analytic_vol && spring_vol <= 1.01 * analytic_vol,
		"spring volume %.3f mm^3 must match the swept-wire value %.3f mm^3", spring_vol, analytic_vol)
	testing.expect(t, tool_str(spring_payload, "out_path") == spring_stl, "cad_spring must echo out_path")
	testing.expect(t, os.exists(spring_stl), "cad_spring must write out_path")

	bad_pitch := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":162,"method":"tools/call","params":{"name":"cad_spring","arguments":{"mean_r":8,"wire_r":1,"pitch":1,"turns":4,"out_path":"`,
		spring_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_pitch, `"id":162`), "a bad pitch must preserve the id")
	testing.expect(t, strings.contains(bad_pitch, `"isError":true`), "a pitch below the wire diameter must be rejected")

	bad_turns := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":163,"method":"tools/call","params":{"name":"cad_spring","arguments":{"mean_r":8,"wire_r":1,"pitch":4,"turns":0,"out_path":"`,
		spring_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_turns, `"id":163`), "bad turns must preserve the id")
	testing.expect(t, strings.contains(bad_turns, `"isError":true`), "a non-positive turns count must be rejected")

	// M8 nut: the tap bore removes material from the ISO 4032 hex prism.
	nut := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":164,"method":"tools/call","params":{"name":"cad_fastener","arguments":{"size":"M8","kind":"nut","out_path":"`,
		nut_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(nut, `"id":164`), "cad_fastener must preserve the id")
	testing.expect(t, strings.contains(nut, `"isError":false`), nut)

	nut_payload := tool_text_json(t, nut)
	testing.expect_value(t, tool_str(nut_payload, "size"), "M8")
	testing.expect_value(t, tool_str(nut_payload, "kind"), "nut")
	testing.expect(t, tool_bool(nut_payload, "watertight"), "the hex nut must be watertight")
	testing.expect(t, tool_num(nut_payload, "tris") > 0, "cad_fastener must report a triangle count")
	hex_prism_vol := 0.5 * math.sqrt(3.0) * 13.0 * 13.0 * 6.8
	nut_vol := tool_num(nut_payload, "volume_mm3")
	testing.expectf(t, nut_vol > 0 && nut_vol < hex_prism_vol,
		"the M8 nut volume %.3f mm^3 must be positive and below the solid hex prism %.3f mm^3", nut_vol, hex_prism_vol)
	testing.expect(t, tool_str(nut_payload, "out_path") == nut_stl, "cad_fastener must echo out_path")
	testing.expect(t, os.exists(nut_stl), "cad_fastener must write out_path")

	washer := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":165,"method":"tools/call","params":{"name":"cad_fastener","arguments":{"size":"m8","kind":"washer","out_path":"`,
		washer_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(washer, `"id":165`), "a lower-case size must preserve the id")
	testing.expect(t, strings.contains(washer, `"isError":false`), washer)
	washer_payload := tool_text_json(t, washer)
	testing.expect_value(t, tool_str(washer_payload, "size"), "M8")
	testing.expect(t, tool_bool(washer_payload, "watertight"), "the flat washer must be watertight")
	washer_analytic := math.PI * 0.25 * (16.0 * 16.0 - 8.4 * 8.4) * 1.6
	washer_vol := tool_num(washer_payload, "volume_mm3")
	testing.expectf(t, math.abs(washer_vol - washer_analytic) < 0.02 * washer_analytic,
		"washer volume %.3f mm^3 must match the annulus value %.3f mm^3", washer_vol, washer_analytic)
	testing.expect(t, os.exists(washer_stl), "cad_fastener must write the washer STL")

	head := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":166,"method":"tools/call","params":{"name":"cad_fastener","arguments":{"size":"M6","kind":"head","out_path":"`,
		head_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(head, `"isError":false`), head)
	head_payload := tool_text_json(t, head)
	testing.expect_value(t, tool_str(head_payload, "kind"), "head")
	testing.expect(t, tool_bool(head_payload, "watertight"), "the hex head prism must be watertight")
	head_analytic := 0.5 * math.sqrt(3.0) * 10.0 * 10.0 * 4.0
	head_vol := tool_num(head_payload, "volume_mm3")
	testing.expectf(t, math.abs(head_vol - head_analytic) < 0.02 * head_analytic,
		"hex head volume %.3f mm^3 must match the prism value %.3f mm^3", head_vol, head_analytic)
	testing.expect(t, os.exists(head_stl), "cad_fastener must write the head STL")

	bad_size := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":167,"method":"tools/call","params":{"name":"cad_fastener","arguments":{"size":"M7","kind":"nut","out_path":"`,
		nut_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_size, `"id":167`), "an unknown size must preserve the id")
	testing.expect(t, strings.contains(bad_size, `"isError":true`), "an unknown ISO size must be rejected")

	bad_kind := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":168,"method":"tools/call","params":{"name":"cad_fastener","arguments":{"size":"M8","kind":"screw","out_path":"`,
		nut_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_kind, `"id":168`), "an unknown kind must preserve the id")
	testing.expect(t, strings.contains(bad_kind, `"isError":true`), "an unknown fastener kind must be rejected")
}

// cad_orient must recover the oriented bounding box and best FDM build axis of a box, while
// cad_deviation must measure the symmetric Hausdorff distance between two meshes.
@(test)
test_mcp_orient_and_deviation_tools :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_a := "mcp_orient_tmp_a.stl"
	box_b := "mcp_orient_tmp_b.stl"
	defer os.remove(box_a)
	defer os.remove(box_b)

	// Both inputs come from cad_primitive so the test needs no binary fixture checked in.
	prim_a := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":171,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_a,
		`","a":20,"b":10,"c":5}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim_a, `"isError":false`), prim_a)
	prim_b := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":172,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_b,
		`","a":22,"b":12,"c":6}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim_b, `"isError":false`), prim_b)
	if !os.exists(box_a) || !os.exists(box_b) {
		testing.expect(t, false, "cad_primitive must write both orient test STLs")
		return
	}

	orient := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":173,"method":"tools/call","params":{"name":"cad_orient","arguments":{"path":"`,
		box_a,
		`","overhang_deg":50}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(orient, `"id":173`), "cad_orient must preserve the id")
	testing.expect(t, strings.contains(orient, `"isError":false`), orient)

	orient_payload := tool_text_json(t, orient)
	orient_vol := tool_num(orient_payload, "obb_vol_mm3")
	testing.expectf(t, math.abs(orient_vol - 1000.0) < 0.5, "the 20x10x5 box OBB volume must be 1000 mm^3 (got %.3f)", orient_vol)
	best_up := tool_str(orient_payload, "best_up")
	testing.expectf(t, strings.contains(best_up, "Z"), "the largest face of a flat box must suggest a Z build axis (got %q)", best_up)
	testing.expect(t, tool_num(orient_payload, "bed_contact_area_mm2") > 0,
		"the selected orientation must rest on a positive bed contact area")
	testing.expect(t, math.abs(tool_num(orient_payload, "support_height_mm") - 5.0) < 0.01,
		"the selected Z build must be 5 mm tall")
	testing.expect(t, strings.contains(orient, `obb_dims_mm`), "cad_orient must report the OBB dimensions")
	testing.expect(t, strings.contains(orient, `overhang_area_mm2`), "cad_orient must report the overhang area")
	testing.expect(t, strings.contains(orient, `score`), "cad_orient must report the orientation score")

	miss_orient := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":174,"method":"tools/call","params":{"name":"cad_orient","arguments":{"path":"`,
		MISSING_STL,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss_orient, `"id":174`), "a missing mesh must preserve the id")
	testing.expect(t, strings.contains(miss_orient, `"isError":true`), "a missing mesh must produce a tool error")

	dev := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":175,"method":"tools/call","params":{"name":"cad_deviation","arguments":{"path_a":"`,
		box_a,
		`","path_b":"`,
		box_b,
		`","samples":512}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(dev, `"id":175`), "cad_deviation must preserve the id")
	testing.expect(t, strings.contains(dev, `"isError":false`), dev)

	dev_payload := tool_text_json(t, dev)
	// Both boxes share the origin corner, so B's far corner (22,12,6) sits sqrt(2^2+2^2+1^2) = 3 mm
	// from A's far corner (20,10,5), while A's x=20 / y=10 faces sit 2 mm inside B's x=22 / y=12 faces.
	testing.expectf(t, math.abs(tool_num(dev_payload, "max_dist_mm") - 3.0) < 0.01,
		"the 20x10x5 vs 22x12x6 boxes must deviate by 3 mm (got %.4f)", tool_num(dev_payload, "max_dist_mm"))
	testing.expectf(t, math.abs(tool_num(dev_payload, "b_to_a_max") - 3.0) < 0.01,
		"cad_deviation must report the B->A max distance (got %.4f)", tool_num(dev_payload, "b_to_a_max"))
	testing.expectf(t, math.abs(tool_num(dev_payload, "a_to_b_max") - 2.0) < 0.01,
		"cad_deviation must report the A->B max distance (got %.4f)", tool_num(dev_payload, "a_to_b_max"))
	testing.expect(t, tool_num(dev_payload, "rms_dist_mm") > 0, "cad_deviation must report an RMS distance")
	testing.expect(t, tool_num(dev_payload, "mean_dist_mm") > 0, "cad_deviation must report a mean distance")
	testing.expect(t, tool_num(dev_payload, "samples") > 0, "cad_deviation must report its sample count")

	self := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":176,"method":"tools/call","params":{"name":"cad_deviation","arguments":{"path_a":"`,
		box_a,
		`","path_b":"`,
		box_a,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(self, `"isError":false`), self)
	self_payload := tool_text_json(t, self)
	testing.expect_value(t, tool_num(self_payload, "max_dist_mm"), 0.0)
	testing.expect(t, tool_num(self_payload, "samples") > 0, "a self-comparison must still sample the mesh")

	miss_dev := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":177,"method":"tools/call","params":{"name":"cad_deviation","arguments":{"path_a":"`,
		MISSING_STL,
		`","path_b":"`,
		box_a,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss_dev, `"id":177`), "a missing mesh must preserve the id")
	testing.expect(t, strings.contains(miss_dev, `"isError":true`), "a missing mesh must produce a tool error")
}

// cad_sheet_bend must report the analytic 90 degree bend allowance, outside setback, and bend
// deduction, and must reject a bend angle that reaches 180 degrees.
@(test)
test_mcp_sheet_bend_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	reply := handle_request(`{"jsonrpc":"2.0","id":181,"method":"tools/call","params":{"name":"cad_sheet_bend","arguments":{"thickness_mm":2,"inner_radius_mm":2,"bend_angle_deg":90,"k_factor":0.40}}}`)
	testing.expect(t, strings.contains(reply, `"id":181`), "cad_sheet_bend must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	// t=2, R=2, K=0.40 => OSSB = (R+t)tan(45) = 4 mm and BA = (pi/2)(R + K t) = 1.4 pi mm.
	want_ba := 0.5 * math.PI * (2.0 + 0.40 * 2.0)
	want_ossb := 4.0
	testing.expectf(t, math.abs(tool_num(payload, "outside_setback_mm") - want_ossb) < 1e-3,
		"the outside setback must be 4.000 mm (got %.4f)", tool_num(payload, "outside_setback_mm"))
	testing.expectf(t, math.abs(tool_num(payload, "bend_allowance_mm") - want_ba) < 1e-3,
		"the bend allowance must be %.4f mm (got %.4f)", want_ba, tool_num(payload, "bend_allowance_mm"))
	testing.expectf(t, math.abs(tool_num(payload, "bend_deduction_mm") - (2.0 * want_ossb - want_ba)) < 1e-3,
		"the bend deduction must be %.4f mm (got %.4f)",
		2.0 * want_ossb - want_ba, tool_num(payload, "bend_deduction_mm"))
	testing.expectf(t, math.abs(tool_num(payload, "k_factor") - 0.40) < 1e-6,
		"cad_sheet_bend must echo the K-factor (got %.4f)", tool_num(payload, "k_factor"))

	bad := handle_request(`{"jsonrpc":"2.0","id":182,"method":"tools/call","params":{"name":"cad_sheet_bend","arguments":{"thickness_mm":2,"inner_radius_mm":2,"bend_angle_deg":180}}}`)
	testing.expect(t, strings.contains(bad, `"id":182`), "an invalid bend must preserve the id")
	testing.expect(t, strings.contains(bad, `"isError":true`), "a 180 degree bend angle must be rejected")
}

// cad_sheet_bracket must build a watertight L-bracket, write the STL plus a flat-pattern DXF whose
// cut outline and bend line are both present, and reject legs shorter than the outside radius.
@(test)
test_mcp_sheet_bracket_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	bracket_stl := "mcp_sheet_bracket_tmp.stl"
	bracket_dxf := "mcp_sheet_bracket_tmp.dxf"
	defer os.remove(bracket_stl)
	defer os.remove(bracket_dxf)

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":183,"method":"tools/call","params":{"name":"cad_sheet_bracket","arguments":{"width_mm":50,"leg_a_mm":30,"leg_b_mm":40,"thickness_mm":2,"inner_radius_mm":2,"out_stl":"`,
		bracket_stl,
		`","out_dxf":"`,
		bracket_dxf,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":183`), "cad_sheet_bracket must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect(t, tool_bool(payload, "watertight"), "the L-bracket mesh must be watertight")
	testing.expect(t, tool_num(payload, "tris") > 0, "cad_sheet_bracket must report a triangle count")
	testing.expect(t, tool_num(payload, "volume_mm3") > 0, "the L-bracket must enclose a positive volume")

	// flat = 30 + 40 - (2 * OSSB - BA) for the single 90 degree bend.
	want_flat := 70.0 - (2.0 * 4.0 - 0.5 * math.PI * (2.0 + 0.40 * 2.0))
	testing.expectf(t, math.abs(tool_num(payload, "flat_len_mm") - want_flat) < 1e-2,
		"the flat-pattern length must be %.3f mm (got %.3f)", want_flat, tool_num(payload, "flat_len_mm"))
	testing.expectf(t, math.abs(tool_num(payload, "flat_width_mm") - 50.0) < 1e-6,
		"the flat-pattern width must equal the bracket width 50 mm (got %.3f)", tool_num(payload, "flat_width_mm"))
	testing.expect_value(t, tool_str(payload, "out_stl"), bracket_stl)
	testing.expect_value(t, tool_str(payload, "out_dxf"), bracket_dxf)
	testing.expect(t, os.exists(bracket_stl), "cad_sheet_bracket must write the STL")
	testing.expect(t, os.exists(bracket_dxf), "cad_sheet_bracket must write the flat-pattern DXF")

	dxf_bytes, dxf_err := os.read_entire_file_from_path(bracket_dxf, context.temp_allocator)
	if dxf_err != nil {
		testing.expectf(t, false, "the flat-pattern DXF must be readable: %v", dxf_err)
		return
	}
	dxf_text := string(dxf_bytes)
	testing.expect(t, strings.contains(dxf_text, "CUT"), "the flat-pattern DXF must carry the CUT outline")
	testing.expect(t, strings.contains(dxf_text, "BEND"), "the flat-pattern DXF must carry the BEND line")

	bad := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":184,"method":"tools/call","params":{"name":"cad_sheet_bracket","arguments":{"width_mm":50,"leg_a_mm":30,"leg_b_mm":1,"thickness_mm":2,"inner_radius_mm":2,"out_stl":"`,
		bracket_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad, `"id":184`), "an invalid bracket must preserve the id")
	testing.expect(t, strings.contains(bad, `"isError":true`), "a leg shorter than the outside radius must be rejected")
}

// cad_section_svg must slice a box at its mid-plane and write a Swiss-Grid sheet whose fill is the
// shared ANSI 31 hatch with even-odd winding, so inner loops stay hollow.
@(test)
test_mcp_section_svg_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_stl := "mcp_section_svg_tmp_box.stl"
	out_svg := "mcp_section_svg_tmp.svg"
	defer os.remove(box_stl)
	defer os.remove(out_svg)

	// The slice input is generated by cad_primitive so the test needs no binary fixture checked in.
	prim := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":191,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_stl,
		`","a":10,"b":8,"c":6}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim, `"isError":false`), prim)
	if !os.exists(box_stl) {
		testing.expect(t, false, "cad_primitive must write the section test STL")
		return
	}

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":192,"method":"tools/call","params":{"name":"cad_section_svg","arguments":{"path":"`,
		box_stl,
		`","out_svg":"`,
		out_svg,
		`","title":"Box Section","dark_theme":true}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":192`), "cad_section_svg must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	// The plane defaults to the mid-Z of the 10 x 8 x 6 box, so the section is the full 10 x 8 footprint.
	testing.expectf(t, math.abs(tool_num(payload, "z_mm") - 3.0) < 1e-3,
		"the default plane must sit at the box mid-height 3 mm (got %.4f)", tool_num(payload, "z_mm"))
	testing.expect(t, tool_num(payload, "loops") >= 1, "the section must contain at least one closed loop")
	testing.expectf(t, math.abs(tool_num(payload, "area_mm2") - 80.0) < 0.5,
		"the 10 x 8 mid-plane section must be 80 mm^2 (got %.4f)", tool_num(payload, "area_mm2"))
	testing.expect_value(t, tool_str(payload, "out_svg"), out_svg)
	testing.expect(t, os.exists(out_svg), "cad_section_svg must write the SVG sheet")

	svg_bytes, svg_err := os.read_entire_file_from_path(out_svg, context.temp_allocator)
	if svg_err != nil {
		testing.expectf(t, false, "the section SVG must be readable: %v", svg_err)
		return
	}
	svg_text := string(svg_bytes)
	testing.expect(t, strings.has_prefix(svg_text, "<svg"), "the section sheet must be an SVG document")
	testing.expect(t, strings.contains(svg_text, "ansi31"), "the section fill must reuse the ANSI 31 hatch pattern")
	testing.expect(t, strings.contains(svg_text, "evenodd"), "the hatch must use the even-odd fill rule so holes stay hollow")
	testing.expect(t, strings.contains(svg_text, "Box Section"), "the sheet must carry the requested title")

	miss := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":193,"method":"tools/call","params":{"name":"cad_section_svg","arguments":{"path":"`,
		MISSING_STL,
		`","out_svg":"`,
		out_svg,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(miss, `"id":193`), "a missing mesh must preserve the id")
	testing.expect(t, strings.contains(miss, `"isError":true`), "a missing mesh must produce a tool error")
}

// cad_nurbs_primitive must build exact rational surfaces and report a control net whose knot vector
// length matches nu + deg_u + 1 (the same invariant the B-spline evaluator enforces).
@(test)
test_mcp_nurbs_primitive_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	sphere := handle_request(`{"jsonrpc":"2.0","id":195,"method":"tools/call","params":{"name":"cad_nurbs_primitive","arguments":{"kind":"sphere","radius_mm":5}}}`)
	testing.expect(t, strings.contains(sphere, `"id":195`), "cad_nurbs_primitive must preserve the id")
	testing.expect(t, strings.contains(sphere, `"isError":false`), sphere)

	payload := tool_text_json(t, sphere)
	testing.expect_value(t, tool_str(payload, "kind"), "sphere")
	testing.expect(t, tool_bool(payload, "rational"), "a sphere revolved from a rational arc must be rational")
	testing.expect(t, tool_num(payload, "deg_u") >= 2, "the sphere revolve axis must be at least quadratic")
	testing.expect(t, tool_num(payload, "deg_v") >= 2, "the sphere profile axis must be at least quadratic")

	nu := int(tool_num(payload, "nu"))
	nv := int(tool_num(payload, "nv"))
	deg_u := int(tool_num(payload, "deg_u"))
	deg_v := int(tool_num(payload, "deg_v"))
	testing.expect(t, nu > 0 && nv > 0, "the sphere must report a non-empty control net")
	knots_u, ku_ok := payload["knots_u"].(json.Array)
	knots_v, kv_ok := payload["knots_v"].(json.Array)
	testing.expect(t, ku_ok && kv_ok, "cad_nurbs_primitive must emit both knot vectors as arrays")
	testing.expect_value(t, len(knots_u), nu + deg_u + 1)
	testing.expect_value(t, len(knots_v), nv + deg_v + 1)
	center, center_ok := payload["center_pt"].(json.Array)
	testing.expect(t, center_ok && len(center) == 3, "cad_nurbs_primitive must emit the 3D centre point")

	torus := handle_request(`{"jsonrpc":"2.0","id":196,"method":"tools/call","params":{"name":"cad_nurbs_primitive","arguments":{"kind":"torus","radius_mm":10,"minor_r_mm":2.5}}}`)
	testing.expect(t, strings.contains(torus, `"isError":false`), torus)
	torus_payload := tool_text_json(t, torus)
	testing.expect_value(t, tool_str(torus_payload, "kind"), "torus")
	testing.expect(t, tool_bool(torus_payload, "rational"), "a torus swept from a rational circle must be rational")
	testing.expect(t, tool_num(torus_payload, "nu") > 0 && tool_num(torus_payload, "nv") > 0,
		"the torus must report a non-empty control net")

	bad_kind := handle_request(`{"jsonrpc":"2.0","id":197,"method":"tools/call","params":{"name":"cad_nurbs_primitive","arguments":{"kind":"blob","radius_mm":2}}}`)
	testing.expect(t, strings.contains(bad_kind, `"id":197`), "an invalid kind must preserve the id")
	testing.expect(t, strings.contains(bad_kind, `"isError":true`), "an unknown kind must be rejected")

	bad_r := handle_request(`{"jsonrpc":"2.0","id":198,"method":"tools/call","params":{"name":"cad_nurbs_primitive","arguments":{"kind":"cylinder","radius_mm":0}}}`)
	testing.expect(t, strings.contains(bad_r, `"isError":true`), "a non-positive radius must be rejected")
}

// cad_fk must compose the chain root-first: a +90 deg shoulder about Z lifts the elbow to z=100 and
// turns its 50 mm X slide into +Y, so the elbow pose is (0, 50, 100) mm.
@(test)
test_mcp_fk_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	arm := `{"jsonrpc":"2.0","id":201,"method":"tools/call","params":{"name":"cad_fk","arguments":{"num_links":3,"joints":[` +
		`{"name":"base","kind":"fixed","parent_idx":-1,"child_idx":0},` +
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"origin":[0,0,100],"axis":[0,0,1],"angle_rad":1.5707963267948966},` +
		`{"name":"elbow","kind":"prismatic","parent_idx":1,"child_idx":2,"axis":[1,0,0],"offset_mm":50}]}}}`

	reply := handle_request(arm)
	testing.expect(t, strings.contains(reply, `"id":201`), "cad_fk must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, tool_num(payload, "num_links"), 3)
	links, links_ok := payload["links"].(json.Array)
	testing.expect(t, links_ok, "cad_fk must emit a links array")
	if !links_ok || len(links) != 3 {
		testing.expectf(t, false, "cad_fk must report one pose per link: %s", reply)
		return
	}

	elbow, elbow_ok := links[2].(json.Object)
	testing.expect(t, elbow_ok, "every links entry must be an object")
	if !elbow_ok { return }
	testing.expect_value(t, tool_num(elbow, "index"), 2)
	pose_matrix, matrix_ok := elbow["matrix"].(json.Array)
	testing.expect(t, matrix_ok && len(pose_matrix) == 16, "each pose must carry a 16 element row-major matrix")
	pos, pos_ok := elbow["pos_mm"].(json.Array)
	testing.expect(t, pos_ok && len(pos) == 3, "each pose must carry a 3D position")
	if !pos_ok || len(pos) != 3 { return }
	testing.expectf(t, math.abs(value_num(pos[0])) < 1e-6, "the +90 deg shoulder must keep the elbow on x=0: %s", reply)
	testing.expectf(t, math.abs(value_num(pos[1]) - 50) < 1e-6, "the 50 mm slide must land on +Y after the shoulder turn: %s", reply)
	testing.expectf(t, math.abs(value_num(pos[2]) - 100) < 1e-6, "the shoulder origin must lift the elbow to z=100: %s", reply)

	// Links that only reference each other have no world root, so the solver must report the cycle.
	cycle := `{"jsonrpc":"2.0","id":202,"method":"tools/call","params":{"name":"cad_fk","arguments":{"num_links":2,"joints":[` +
		`{"name":"a","kind":"revolute","parent_idx":1,"child_idx":0,"axis":[0,0,1]},` +
		`{"name":"b","kind":"revolute","parent_idx":0,"child_idx":1,"axis":[0,0,1]}]}}}`
	cycle_reply := handle_request(cycle)
	testing.expect(t, strings.contains(cycle_reply, `"id":202`), "a cyclic graph must preserve the id")
	testing.expect(t, strings.contains(cycle_reply, `"isError":true`), cycle_reply)

	bad_kind := `{"jsonrpc":"2.0","id":203,"method":"tools/call","params":{"name":"cad_fk","arguments":{"num_links":1,"joints":[` +
		`{"name":"a","kind":"worm","parent_idx":-1,"child_idx":0}]}}}`
	bad_kind_reply := handle_request(bad_kind)
	testing.expect(t, strings.contains(bad_kind_reply, `"isError":true`), "an unknown joint kind must be rejected")

	bad_count := handle_request(`{"jsonrpc":"2.0","id":204,"method":"tools/call","params":{"name":"cad_fk","arguments":{"num_links":0,"joints":[]}}}`)
	testing.expect(t, strings.contains(bad_count, `"isError":true`), "num_links below 1 must be rejected")

	bad_index := handle_request(`{"jsonrpc":"2.0","id":205,"method":"tools/call","params":{"name":"cad_fk","arguments":{"num_links":2,"joints":[` +
		`{"name":"a","kind":"fixed","parent_idx":-1,"child_idx":7}]}}}`)
	testing.expect(t, strings.contains(bad_index, `"isError":true`), "an out-of-range child index must be rejected")
}

// cad_urdf_export must write a URDF whose limited revolute joint keeps its type, echo the document
// inline when no path is given, and reject a non-.urdf output path before doing any export work.
@(test)
test_mcp_urdf_export_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	urdf_path := "mcp_urdf_tmp_arm.urdf"
	defer os.remove(urdf_path)

	write_reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":210,"method":"tools/call","params":{"name":"cad_urdf_export","arguments":{"robot_name":"two_link_arm","link_names":["base","arm"],"joints":[`,
		`{"name":"base_mount","kind":"fixed","parent_idx":-1,"child_idx":0},`,
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"origin":[0,0,100],"axis":[0,0,1],"limit_min":-1,"limit_max":1}],`,
		`"out_urdf":"`,
		urdf_path,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(write_reply, `"id":210`), "cad_urdf_export must preserve the id")
	testing.expect(t, strings.contains(write_reply, `"isError":false`), write_reply)

	payload := tool_text_json(t, write_reply)
	testing.expect_value(t, tool_str(payload, "robot_name"), "two_link_arm")
	testing.expect_value(t, tool_num(payload, "links"), 2)
	testing.expect_value(t, tool_num(payload, "joints"), 2)
	testing.expect(t, tool_num(payload, "urdf_bytes") > 0, "cad_urdf_export must report the document byte size")
	testing.expect_value(t, tool_str(payload, "out_urdf"), urdf_path)
	testing.expect(t, os.exists(urdf_path), "cad_urdf_export must write the requested .urdf file")

	file_bytes, ferr := os.read_entire_file_from_path(urdf_path, context.temp_allocator)
	testing.expectf(t, ferr == nil, "the written URDF must be readable (err=%v)", ferr)
	file_xml := string(file_bytes)
	testing.expect(t, strings.contains(file_xml, "<robot"), "the URDF must open with a robot element")
	testing.expect(t, strings.contains(file_xml, `name="two_link_arm"`), "the URDF must carry the robot name")
	testing.expect(t, strings.contains(file_xml, `type="revolute"`), "a limited revolute joint must export as revolute")

	inline_reply := handle_request(`{"jsonrpc":"2.0","id":211,"method":"tools/call","params":{"name":"cad_urdf_export","arguments":{"robot_name":"inline_arm","link_names":["base","arm"],"joints":[` +
		`{"name":"base_mount","kind":"fixed","parent_idx":-1,"child_idx":0},` +
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"axis":[0,0,1],"limit_min":-1,"limit_max":1}]}}}`)
	testing.expect(t, strings.contains(inline_reply, `"isError":false`), inline_reply)
	inline_payload := tool_text_json(t, inline_reply)
	testing.expect_value(t, tool_str(inline_payload, "out_urdf"), "")
	inline_xml := tool_str(inline_payload, "urdf")
	testing.expect(t, strings.contains(inline_xml, "<robot"), "inline mode must echo the URDF document")
	testing.expect(t, strings.contains(inline_xml, `type="revolute"`), "inline mode must keep the joint type")

	bad_ext := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":212,"method":"tools/call","params":{"name":"cad_urdf_export","arguments":{"robot_name":"two_link_arm","link_names":["base","arm"],"joints":[`,
		`{"name":"base_mount","kind":"fixed","parent_idx":-1,"child_idx":0},`,
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"axis":[0,0,1]}],`,
		`"out_urdf":"mcp_urdf_tmp_arm.txt"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_ext, `"id":212`), "a bad extension must preserve the id")
	testing.expect(t, strings.contains(bad_ext, `"isError":true`), "a non-.urdf output path must be rejected")
	testing.expect(t, !os.exists("mcp_urdf_tmp_arm.txt"), "a rejected path must not create a file")

	missing_joints := handle_request(`{"jsonrpc":"2.0","id":213,"method":"tools/call","params":{"name":"cad_urdf_export","arguments":{"robot_name":"x","link_names":["a"]}}}`)
	testing.expect(t, strings.contains(missing_joints, `"isError":true`), "cad_urdf_export must require joints")
}

// cad_ik must solve a 4-link planar arm for the 2R position (120, 60, 0) mm, report one value per
// joint, and refuse a target link index outside the chain.
@(test)
test_mcp_ik_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// L1 = 100 mm (elbow origin) plus L2 = 80 mm (wrist origin) make the wrist a 2R planar arm;
	// |target| = 134.16 mm sits inside the 20..180 mm reach annulus.
	arm := `{"jsonrpc":"2.0","id":221,"method":"tools/call","params":{"name":"cad_ik","arguments":{"num_links":4,"target_link_idx":3,"target_pos_mm":[120,60,0],"max_iters":512,"joints":[` +
		`{"name":"base","kind":"fixed","parent_idx":-1,"child_idx":0},` +
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"axis":[0,0,1]},` +
		`{"name":"elbow","kind":"revolute","parent_idx":1,"child_idx":2,"origin":[100,0,0],"axis":[0,0,1]},` +
		`{"name":"wrist","kind":"revolute","parent_idx":2,"child_idx":3,"origin":[80,0,0],"axis":[0,0,1]}]}}}`

	reply := handle_request(arm)
	testing.expect(t, strings.contains(reply, `"id":221`), "cad_ik must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect(t, tool_bool(payload, "converged"), reply)
	testing.expectf(t, tool_num(payload, "err_mm") < 1e-2, "the solver must land within 1e-2 mm: %s", reply)
	values, values_ok := payload["joint_values"].(json.Array)
	testing.expect(t, values_ok, "cad_ik must emit a joint_values array")
	if !values_ok || len(values) != 4 {
		testing.expectf(t, false, "cad_ik must report one value per joint: %s", reply)
		return
	}
	// A joint cannot move its own link origin, so the wrist value stays at its initial zero while the
	// shoulder carries part of the reach.
	testing.expectf(t, math.abs(value_num(values[3])) < 1e-9, "a position-independent joint must keep its value: %s", reply)
	testing.expectf(t, math.abs(value_num(values[1])) > 1e-6, "the shoulder joint must carry part of the reach: %s", reply)

	out_of_range := `{"jsonrpc":"2.0","id":222,"method":"tools/call","params":{"name":"cad_ik","arguments":{"num_links":4,"target_link_idx":4,"target_pos_mm":[120,60,0],"joints":[` +
		`{"name":"base","kind":"fixed","parent_idx":-1,"child_idx":0},` +
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"axis":[0,0,1]},` +
		`{"name":"elbow","kind":"revolute","parent_idx":1,"child_idx":2,"origin":[100,0,0],"axis":[0,0,1]},` +
		`{"name":"wrist","kind":"revolute","parent_idx":2,"child_idx":3,"origin":[80,0,0],"axis":[0,0,1]}]}}}`
	bad_reply := handle_request(out_of_range)
	testing.expect(t, strings.contains(bad_reply, `"id":222`), "an out-of-range target must preserve the id")
	testing.expect(t, strings.contains(bad_reply, `"isError":true`), "target_link_idx must be inside the chain")
}

// cad_chain_collision must find the one real link clash of a folded 3-link arm (its empty middle
// link owns no geometry), report none once the chain is stretched straight, and reject a joint array
// that does not supply one incoming joint per link.
@(test)
test_mcp_chain_collision_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_stl := "mcp_chain_tmp_box.stl"
	defer os.remove(box_stl)

	prim := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":231,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_stl,
		`","a":10,"b":8,"c":6}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim, `"isError":false`), prim)
	if !os.exists(box_stl) {
		testing.expect(t, false, "cad_primitive must write the chain collision test STL")
		return
	}

	// Folded: a 45 deg shoulder turn rotates the third link's box straight into the base box, so the
	// two surfaces cross transversally and the exact SAT phase must count clashing triangle pairs.
	folded := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":232,"method":"tools/call","params":{"name":"cad_chain_collision","arguments":{"link_paths":["`,
		box_stl,
		`","","`,
		box_stl,
		`"],"joints":[`,
		`{"name":"base","kind":"fixed","parent_idx":-1,"child_idx":0},`,
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"axis":[0,0,1],"angle_rad":0.7853981633974483},`,
		`{"name":"slide","kind":"prismatic","parent_idx":1,"child_idx":2,"axis":[1,0,0]}]}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(folded, `"id":232`), "cad_chain_collision must preserve the id")
	testing.expect(t, strings.contains(folded, `"isError":false`), folded)

	payload := tool_text_json(t, folded)
	testing.expect_value(t, tool_num(payload, "checked_pairs"), 1)
	testing.expect_value(t, tool_num(payload, "collision_count"), 1)
	hits, hits_ok := payload["colliding"].(json.Array)
	testing.expect(t, hits_ok, "cad_chain_collision must emit a colliding array")
	if !hits_ok || len(hits) != 1 {
		testing.expectf(t, false, "the folded arm must report exactly one clashing pair: %s", folded)
		return
	}
	hit, hit_ok := hits[0].(json.Object)
	testing.expect(t, hit_ok, "every colliding entry must be an object")
	if !hit_ok { return }
	testing.expect_value(t, tool_num(hit, "link_a"), 0)
	testing.expect_value(t, tool_num(hit, "link_b"), 2)
	testing.expect(t, tool_num(hit, "intersect_tris") > 0, "a clashing pair must count its triangle hits")

	// Stretched: the same chain straightens out and 200 mm of slide clears the broad phase, so the
	// check must report zero collisions and no error.
	stretched := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":233,"method":"tools/call","params":{"name":"cad_chain_collision","arguments":{"link_paths":["`,
		box_stl,
		`","","`,
		box_stl,
		`"],"joints":[`,
		`{"name":"base","kind":"fixed","parent_idx":-1,"child_idx":0},`,
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"axis":[0,0,1]},`,
		`{"name":"slide","kind":"prismatic","parent_idx":1,"child_idx":2,"axis":[1,0,0],"offset_mm":200}]}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(stretched, `"isError":false`), stretched)
	stretched_payload := tool_text_json(t, stretched)
	testing.expect_value(t, tool_num(stretched_payload, "collision_count"), 0)
	clear_pairs, clear_ok := stretched_payload["colliding"].(json.Array)
	testing.expect(t, clear_ok && len(clear_pairs) == 0, "a stretched arm must report no colliding pairs")

	// One incoming joint per link is the kernel contract, so a short joint array is a typed error.
	short_joints := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":234,"method":"tools/call","params":{"name":"cad_chain_collision","arguments":{"link_paths":["`,
		box_stl,
		`","","`,
		box_stl,
		`"],"joints":[`,
		`{"name":"base","kind":"fixed","parent_idx":-1,"child_idx":0},`,
		`{"name":"shoulder","kind":"revolute","parent_idx":0,"child_idx":1,"axis":[0,0,1]}]}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(short_joints, `"id":234`), "a joint count mismatch must preserve the id")
	testing.expect(t, strings.contains(short_joints, `"isError":true`), "a joint count mismatch must be a tool error")
}

// cad_bolt_plate must turn a real NEMA 17 mounting plate (filleted corners, four M3 clearance holes
// on a 45 degree rotated square pattern, and a 22.2 mm pilot bore) into a watertight STL, and must
// reject a non-STL output path as well as a hole pattern whose holes overlap each other.
@(test)
test_mcp_bolt_plate_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	plate_stl := "mcp_bolt_plate_tmp.stl"
	defer os.remove(plate_stl)

	// bolt_circle_r_mm is 15.5 * sqrt(2) mm: the four holes land on the corners of the standard
	// NEMA 17 screw square once the 45 degree start angle rotates them onto the plate diagonals.
	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":241,"method":"tools/call","params":{"name":"cad_bolt_plate","arguments":{"outer_w_mm":42.3,"outer_h_mm":42.3,"thickness_mm":5,"corner_r_mm":2,"bolt_circle_r_mm":21.920310216782994,"hole_count":4,"hole_r_mm":1.65,"center_bore_r_mm":11.1,"start_angle_deg":45,"out_stl":"`,
		plate_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":241`), "cad_bolt_plate must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, tool_str(payload, "out_stl"), plate_stl)
	testing.expect(t, tool_bool(payload, "watertight"), reply)
	testing.expect(t, tool_num(payload, "triangles") > 0, "cad_bolt_plate must report a triangle count")
	testing.expect(t, tool_num(payload, "surface_area_mm2") > 0, "cad_bolt_plate must report a surface area")
	vol := tool_num(payload, "volume_mm3")
	testing.expectf(t, vol > 0, "the plate volume must be positive (got %g)", vol)
	testing.expect(t, os.exists(plate_stl), "cad_bolt_plate must write out_stl")

	// Subtract the 4 rounded corners (R=2 mm) plus the pilot bore and 4 M3 holes; allow 1% for polygonal arcs.
	prism := 42.3 * 42.3 * 5.0
	corners := 4.0 * 2.0 * 2.0 * (1.0 - math.PI / 4.0) * 5.0
	holed := math.PI * 11.1 * 11.1 * 5.0 + 4.0 * math.PI * 1.65 * 1.65 * 5.0
	expected := prism - corners - holed
	testing.expectf(t, math.abs(vol / expected - 1.0) < 0.01,
		"plate volume %g mm^3 must match analytic %g mm^3 within 1%%",
		vol, expected)

	bad_ext := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":242,"method":"tools/call","params":{"name":"cad_bolt_plate","arguments":{"outer_w_mm":42.3,"outer_h_mm":42.3,"thickness_mm":5,"bolt_circle_r_mm":21.920310216782994,"hole_count":4,"hole_r_mm":1.65,"out_stl":"`,
		plate_stl,
		`.txt"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_ext, `"id":242`), "a non-STL suffix must preserve the id")
	testing.expect(t, strings.contains(bad_ext, `"isError":true`), "out_stl must be required to end in .stl")

	// Eight holes on a 2 mm circle put neighbouring centres 1.53 mm apart, well inside one hole
	// diameter, so the kernel must refuse the overlapping pattern instead of emitting a broken solid.
	overlap := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":243,"method":"tools/call","params":{"name":"cad_bolt_plate","arguments":{"outer_w_mm":42.3,"outer_h_mm":42.3,"thickness_mm":5,"bolt_circle_r_mm":2,"hole_count":8,"hole_r_mm":1.65,"out_stl":"`,
		plate_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(overlap, `"id":243`), "an overlapping pattern must preserve the id")
	testing.expect(t, strings.contains(overlap, `"isError":true`), "overlapping bolt holes must be rejected")
}

// cad_grid_plate must turn a 3 x 2 grid plate into a watertight STL and must reject a pattern whose
// holes would run past the plate boundary.
@(test)
test_mcp_grid_plate_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	plate_stl := "mcp_grid_plate_tmp.stl"
	defer os.remove(plate_stl)

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":244,"method":"tools/call","params":{"name":"cad_grid_plate","arguments":{"outer_w_mm":100,"outer_h_mm":60,"thickness_mm":6,"cols":3,"rows":2,"pitch_x_mm":25,"pitch_y_mm":20,"hole_r_mm":4,"out_stl":"`,
		plate_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":244`), "cad_grid_plate must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, tool_str(payload, "out_stl"), plate_stl)
	testing.expect(t, tool_bool(payload, "watertight"), reply)
	testing.expect(t, tool_num(payload, "triangles") > 0, "cad_grid_plate must report a triangle count")
	testing.expect(t, tool_num(payload, "surface_area_mm2") > 0, "cad_grid_plate must report a surface area")
	vol := tool_num(payload, "volume_mm3")
	testing.expectf(t, vol > 0, "the plate volume must be positive (got %g)", vol)
	testing.expect(t, os.exists(plate_stl), "cad_grid_plate must write out_stl")

	// The 100 x 60 x 6 mm prism loses six 8 mm diameter holes, so the solid stays just below the
	// bare prism while remaining far above the prism minus every hole.
	prism := 100.0 * 60.0 * 6.0
	holed := 6.0 * math.PI * 4.0 * 4.0 * 6.0
	testing.expectf(t, vol < prism && vol > prism - holed,
		"grid plate volume %g mm^3 must sit below the bare prism %g and above prism minus every hole %g",
		vol, prism, prism - holed)

	// A 50 mm column pitch on a 100 mm wide plate pushes the outer hole centres onto the edges, so
	// the pattern must be refused rather than clipped.
	outside := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":245,"method":"tools/call","params":{"name":"cad_grid_plate","arguments":{"outer_w_mm":100,"outer_h_mm":60,"thickness_mm":6,"cols":3,"rows":2,"pitch_x_mm":50,"pitch_y_mm":20,"hole_r_mm":4,"out_stl":"`,
		plate_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(outside, `"id":245`), "an out-of-bounds pattern must preserve the id")
	testing.expect(t, strings.contains(outside, `"isError":true`), "a hole outside the plate boundary must be rejected")
}

// cad_enclosure must turn an 80 x 60 x 25 mm shell with four bored corner standoffs into a
// watertight STL, and must refuse an output path that is not an STL.
@(test)
test_mcp_enclosure_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	enc_stl := "mcp_enclosure_tmp.stl"
	defer os.remove(enc_stl)

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":246,"method":"tools/call","params":{"name":"cad_enclosure","arguments":{"outer_w_mm":80,"outer_d_mm":60,"outer_h_mm":25,"wall_mm":2.5,"floor_mm":3,"corner_r_mm":4,"standoff_r_mm":3,"standoff_h_mm":10,"standoff_bore_r_mm":1.2,"standoff_inset_mm":5,"out_stl":"`,
		enc_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":246`), "cad_enclosure must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, tool_str(payload, "out_stl"), enc_stl)
	testing.expect(t, tool_bool(payload, "watertight"), reply)
	testing.expect(t, tool_num(payload, "triangles") > 0, "cad_enclosure must report a triangle count")
	vol := tool_num(payload, "volume_mm3")
	testing.expectf(t, vol > 0, "the enclosure volume must be positive (got %g)", vol)
	// A hollow 80 x 60 x 25 shell can never reach the bare outer box volume, even with the four
	// standoffs counted; it still has to stay well above zero (asserted first).
	bare := 80.0 * 60.0 * 25.0
	testing.expectf(t, vol < bare, "enclosure volume %g mm^3 must stay below the bare outer box %g", vol, bare)
	testing.expect(t, os.exists(enc_stl), "cad_enclosure must write out_stl")

	bad_ext := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":247,"method":"tools/call","params":{"name":"cad_enclosure","arguments":{"outer_w_mm":80,"outer_d_mm":60,"outer_h_mm":25,"wall_mm":2.5,"floor_mm":3,"out_stl":"`,
		"mcp_enclosure_tmp.txt",
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_ext, `"id":247`), "a non-STL suffix must preserve the id")
	testing.expect(t, strings.contains(bad_ext, `"isError":true`), "out_stl must be required to end in .stl")
}

// cad_dfm_scorecard_svg must run the full four-process sweep on a generated box and write a sheet
// carrying every process verdict, plus reject an output path that is not an SVG.
@(test)
test_mcp_dfm_scorecard_svg_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_stl := "mcp_dfm_scorecard_tmp_box.stl"
	card_svg := "mcp_dfm_scorecard_tmp.svg"
	defer os.remove(box_stl)
	defer os.remove(card_svg)

	// The source mesh comes from cad_primitive so no binary fixture needs to be checked in.
	prim := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":248,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_stl,
		`","a":20,"b":16,"c":12}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim, `"isError":false`), prim)
	if !os.exists(box_stl) {
		testing.expect(t, false, "cad_primitive must write the DFM scorecard test STL")
		return
	}

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":249,"method":"tools/call","params":{"name":"cad_dfm_scorecard_svg","arguments":{"path":"`,
		box_stl,
		`","out_svg":"`,
		card_svg,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":249`), "cad_dfm_scorecard_svg must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, tool_str(payload, "out_svg"), card_svg)
	testing.expect(t, tool_num(payload, "triangles") > 0, "cad_dfm_scorecard_svg must report a triangle count")
	testing.expect(t, tool_bool(payload, "watertight"), reply)
	testing.expect(t, os.exists(card_svg), "cad_dfm_scorecard_svg must write out_svg")

	svg_bytes, svg_err := os.read_entire_file_from_path(card_svg, context.temp_allocator)
	if svg_err != nil {
		testing.expectf(t, false, "the DFM scorecard SVG must be readable: %v", svg_err)
		return
	}
	svg_text := string(svg_bytes)
	testing.expect(t, strings.has_prefix(svg_text, "<svg"), "the scorecard must be an SVG document")
	// All four process verdict cells must be present, otherwise the sheet answers nothing.
	for label in ([4]string{"PRINTING", "MOLDING", "CNC", "SHEET"}) {
		testing.expectf(t, strings.contains(svg_text, label), "the scorecard must carry the %s verdict cell", label)
	}

	bad_ext := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":250,"method":"tools/call","params":{"name":"cad_dfm_scorecard_svg","arguments":{"path":"`,
		box_stl,
		`","out_svg":"mcp_dfm_scorecard_tmp.txt"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_ext, `"id":250`), "a non-SVG suffix must preserve the id")
	testing.expect(t, strings.contains(bad_ext, `"isError":true`), "out_svg must be required to end in .svg")
}

// cad_gt2_pulley must turn a 20 tooth flanged GT2 pulley (1.2 mm flanges, 1.5 mm overhang, 2.5 mm
// bore) into a single watertight genus-1 manifold, and must refuse a non-STL output path.
@(test)
test_mcp_gt2_pulley_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pulley_stl := "mcp_gt2_pulley_tmp.stl"
	defer os.remove(pulley_stl)

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":251,"method":"tools/call","params":{"name":"cad_gt2_pulley","arguments":{"teeth":20,"belt_width_mm":6.0,"bore_r_mm":2.5,"flange_t_mm":1.2,"flange_add_mm":1.5,"out_stl":"`,
		pulley_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":251`), "cad_gt2_pulley must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, tool_str(payload, "out_stl"), pulley_stl)
	testing.expect(t, tool_bool(payload, "watertight"), reply)
	testing.expect(t, tool_num(payload, "triangles") > 0, "cad_gt2_pulley must report a triangle count")
	vol := tool_num(payload, "volume_mm3")
	// Three stacked prisms (flange ring, toothed ring, flange ring) all enclose volume, so the
	// flanged pulley can never come out empty; the kernel also re-checks closure internally.
	testing.expectf(t, vol > 0, "the flanged pulley volume must be positive (got %g mm^3)", vol)
	testing.expect(t, tool_num(payload, "surface_area_mm2") > 0, "cad_gt2_pulley must report a surface area")
	testing.expect(t, os.exists(pulley_stl), "cad_gt2_pulley must write out_stl")

	bad_ext := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":252,"method":"tools/call","params":{"name":"cad_gt2_pulley","arguments":{"teeth":20,"belt_width_mm":6.0,"bore_r_mm":2.5,"out_stl":"`,
		"mcp_gt2_pulley_tmp.txt",
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(bad_ext, `"id":252`), "a non-STL suffix must preserve the id")
	testing.expect(t, strings.contains(bad_ext, `"isError":true`), "out_stl must be required to end in .stl")
}

// cad_nurbs_skin must skin three parallel 4 point sections spanning Z = 0, 10, 20 mm into one
// clamped B-spline surface whose (0.5, 0.5) midpoint sits on the middle section, and must reject a
// single-section request.
@(test)
test_mcp_nurbs_skin_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// Three axis-aligned 10 x 10 mm squares at Z = 0, 10, 20 mm: the cubic skin keeps nu = 4 and
	// nv = 3, and the parameter midpoint must land on the 10 mm section.
	reply := handle_request(`{"jsonrpc":"2.0","id":253,"method":"tools/call","params":{"name":"cad_nurbs_skin","arguments":{"sections":[[[0,0,0],[10,0,0],[10,10,0],[0,10,0]],[[0,0,10],[10,0,10],[10,10,10],[0,10,10]],[[0,0,20],[10,0,20],[10,10,20],[0,10,20]]]}}}`)
	testing.expect(t, strings.contains(reply, `"id":253`), "cad_nurbs_skin must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect(t, tool_num(payload, "nu") >= 4, "the skinned net must keep at least 4 controls along U")
	testing.expect_value(t, tool_num(payload, "nv"), 3)
	testing.expect_value(t, tool_num(payload, "deg_u"), 3)
	testing.expect_value(t, tool_num(payload, "deg_v"), 2)

	knots_u, knots_u_ok := payload["knots_u"].(json.Array)
	testing.expect(t, knots_u_ok, "cad_nurbs_skin must report the U knot vector")
	if knots_u_ok {
		testing.expect_value(t, len(knots_u), int(tool_num(payload, "nu")) + 4)
		for knot in knots_u {
			testing.expect(t, f64_is_finite(value_num(knot)), "every U knot must be finite")
		}
	}
	knots_v, knots_v_ok := payload["knots_v"].(json.Array)
	testing.expect(t, knots_v_ok, "cad_nurbs_skin must report the V knot vector")
	if knots_v_ok {
		testing.expect_value(t, len(knots_v), int(tool_num(payload, "nv")) + 3)
	}

	center, center_ok := payload["center_pt"].(json.Array)
	testing.expect(t, center_ok, "cad_nurbs_skin must report center_pt")
	if center_ok && len(center) == 3 {
		cx, cy, cz := value_num(center[0]), value_num(center[1]), value_num(center[2])
		testing.expect(t, f64_is_finite(cx) && f64_is_finite(cy) && f64_is_finite(cz),
			"center_pt must carry three finite coordinates")
		testing.expectf(t, math.abs(cz - 10.0) < 1e-6,
			"the (0.5, 0.5) midpoint must sit on the Z = 10 mm middle section (got %g)", cz)
	} else {
		testing.expectf(t, false, "center_pt must be a [x, y, z] array of 3 numbers")
	}

	short := handle_request(`{"jsonrpc":"2.0","id":254,"method":"tools/call","params":{"name":"cad_nurbs_skin","arguments":{"sections":[[[0,0,0],[10,0,0],[10,10,0],[0,10,0]]]}}}`)
	testing.expect(t, strings.contains(short, `"id":254`), "a single section must preserve the id")
	testing.expect(t, strings.contains(short, `"isError":true`), "a skin needs at least 2 sections")
}

// cad_solve_sketch must drive a 3-4-5 right triangle from a rough start to an exact solution: the
// anchored origin, the horizontal base, the vertical leg and their two lengths pin all four free
// coordinates, so the verdict is `solved` with dof 0 and the SVG sheet must carry the SOLVED chip.
@(test)
test_mcp_solve_sketch_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	out_svg := "mcp_solve_sketch_tmp.svg"
	defer os.remove(out_svg)

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":255,"method":"tools/call","params":{"name":"cad_solve_sketch","arguments":{`,
		`"points":[{"x":0,"y":0,"fixed":true,"label":"O"},{"x":2.8,"y":0.3},{"x":3.3,"y":3.7}],`,
		`"lines":[{"p0":0,"p1":1},{"p0":1,"p1":2}],`,
		`"constraints":[{"kind":"horizontal","line0":0},{"kind":"distance_pp","p0":0,"p1":1,"value":3},`,
		`{"kind":"vertical","line0":1},{"kind":"distance_pp","p0":1,"p1":2,"value":4}],`,
		`"title":"3-4-5 Triangle","out_svg":"`,
		out_svg,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":255`), "cad_solve_sketch must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, tool_str(payload, "status"), "solved")
	testing.expect(t, tool_bool(payload, "converged"), "the 3-4-5 triangle must converge")
	testing.expect_value(t, int(tool_num(payload, "dof")), 0)
	testing.expectf(t, tool_num(payload, "residual_norm") < 1e-6,
		"residual norm %.3e must stay below 1e-6", tool_num(payload, "residual_norm"))
	testing.expect_value(t, tool_str(payload, "out_svg"), out_svg)

	solved_pts, pts_ok := payload["points"].(json.Array)
	testing.expect(t, pts_ok, "cad_solve_sketch must report the solved points")
	if pts_ok && len(solved_pts) == 3 {
		base_pt, base_ok := solved_pts[1].(json.Array)
		leg_pt, leg_ok := solved_pts[2].(json.Array)
		testing.expect(t, base_ok && leg_ok && len(base_pt) == 2 && len(leg_pt) == 2,
			"every solved point must be a [x, y] pair")
		if base_ok && leg_ok && len(base_pt) == 2 && len(leg_pt) == 2 {
			bx, by := value_num(base_pt[0]), value_num(base_pt[1])
			lx, ly := value_num(leg_pt[0]), value_num(leg_pt[1])
			testing.expectf(t, math.abs(bx - 3.0) < 1e-4 && math.abs(by) < 1e-4,
				"the 3 mm horizontal base must land on (3, 0), got (%.6f, %.6f)", bx, by)
			testing.expectf(t, math.abs(lx - 3.0) < 1e-4 && math.abs(ly - 4.0) < 1e-4,
				"the 4 mm vertical leg must end at (3, 4), got (%.6f, %.6f)", lx, ly)
			testing.expectf(t, math.abs(math.hypot(lx, ly) - 5.0) < 1e-4,
				"the resulting hypotenuse must be 5 mm (got %.6f)", math.hypot(lx, ly))
		}
	} else {
		testing.expect(t, false, "the solved sketch must report all 3 points")
	}

	// A line-only sketch has no radii, but the field must still be an array so clients can index it.
	radii, radii_ok := payload["radii"].(json.Array)
	testing.expect(t, radii_ok, "cad_solve_sketch must report the circle radii array")
	if radii_ok {
		testing.expect_value(t, len(radii), 0)
	}

	testing.expect(t, os.exists(out_svg), "cad_solve_sketch must write out_svg")
	svg_bytes, svg_err := os.read_entire_file_from_path(out_svg, context.temp_allocator)
	if svg_err != nil {
		testing.expectf(t, false, "the sketch SVG must be readable: %v", svg_err)
		return
	}
	svg_text := string(svg_bytes)
	testing.expect(t, strings.contains(svg_text, "<svg"), "the sketch sheet must be an SVG document")
	testing.expect(t, strings.contains(svg_text, "SOLVED"), "the sketch sheet must carry the SOLVED verdict")

	// An unknown constraint kind must be refused, never silently dropped from the system.
	bad := handle_request(`{"jsonrpc":"2.0","id":256,"method":"tools/call","params":{"name":"cad_solve_sketch","arguments":{"points":[{"x":0,"y":0}],"constraints":[{"kind":"teleport"}]}}}`)
	testing.expect(t, strings.contains(bad, `"id":256`), "an unknown constraint kind must preserve the id")
	testing.expect(t, strings.contains(bad, `"isError":true`), "an unknown constraint kind must be refused")
	testing.expect(t, strings.contains(bad, "unknown kind"), "the refusal must name the offending kind")
}

// cad_heal_mesh must leave a clean watertight box untouched: no open edges, no remaining gap, and a
// healed STL written on request. A negative weld tolerance must be refused before any welding.
@(test)
test_mcp_heal_mesh_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	box_stl := "mcp_heal_mesh_tmp_box.stl"
	out_stl := "mcp_heal_mesh_tmp_healed.stl"
	defer os.remove(box_stl)
	defer os.remove(out_stl)

	// The source mesh comes from cad_primitive so no binary fixture needs to be checked in.
	prim := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":257,"method":"tools/call","params":{"name":"cad_primitive","arguments":{"kind":"box","out":"`,
		box_stl,
		`","a":10,"b":8,"c":6}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(prim, `"isError":false`), prim)
	if !os.exists(box_stl) {
		testing.expect(t, false, "cad_primitive must write the heal test STL")
		return
	}

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":258,"method":"tools/call","params":{"name":"cad_heal_mesh","arguments":{"path":"`,
		box_stl,
		`","tol_mm":0.05,"out_stl":"`,
		out_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":258`), "cad_heal_mesh must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	testing.expect_value(t, int(tool_num(payload, "before_open")), 0)
	testing.expect_value(t, int(tool_num(payload, "after_open")), 0)
	testing.expect(t, tool_bool(payload, "before_watertight"), "a clean box must start watertight")
	testing.expect(t, tool_bool(payload, "after_watertight"), "a clean box must stay watertight")
	testing.expect_value(t, tool_num(payload, "max_gap_mm"), 0)
	testing.expect_value(t, tool_str(payload, "out_stl"), out_stl)
	testing.expect(t, os.exists(out_stl), "cad_heal_mesh must write out_stl")

	// A negative tolerance has no meaning for a weld search and must be refused up front.
	neg := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":259,"method":"tools/call","params":{"name":"cad_heal_mesh","arguments":{"path":"`,
		box_stl,
		`","tol_mm":-0.5}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(neg, `"id":259`), "a negative tol_mm must preserve the id")
	testing.expect(t, strings.contains(neg, `"isError":true`), "a negative tol_mm must be refused")
}

// cad_recognize_features must segment a real NEMA 17 bolt plate into planar faces and cylindrical
// holes, and must fail cleanly when the mesh path does not exist.
@(test)
test_mcp_recognize_features_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	plate_stl := "mcp_recognize_features_tmp.stl"
	defer os.remove(plate_stl)

	// Four M3 clearance holes on the standard NEMA 17 screw square plus a 22.2 mm pilot bore give at
	// least five cylindrical features, and the plate's top and bottom faces are two planar ones.
	plate := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":260,"method":"tools/call","params":{"name":"cad_bolt_plate","arguments":{"outer_w_mm":42.3,"outer_h_mm":42.3,"thickness_mm":5,"corner_r_mm":2,"bolt_circle_r_mm":21.920310216782994,"hole_count":4,"hole_r_mm":1.65,"center_bore_r_mm":11.1,"start_angle_deg":45,"out_stl":"`,
		plate_stl,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(plate, `"isError":false`), plate)
	if !os.exists(plate_stl) {
		testing.expect(t, false, "cad_bolt_plate must write the recognition test STL")
		return
	}

	reply := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":261,"method":"tools/call","params":{"name":"cad_recognize_features","arguments":{"path":"`,
		plate_stl,
		`","planar_deg":2.0,"smooth_deg":30.0,"max_features":64}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(reply, `"id":261`), "cad_recognize_features must preserve the id")
	testing.expect(t, strings.contains(reply, `"isError":false`), reply)

	payload := tool_text_json(t, reply)
	holes := int(tool_num(payload, "holes"))
	planes := int(tool_num(payload, "planes"))
	total := int(tool_num(payload, "total_features"))
	testing.expectf(t, holes >= 5, "the plate must yield at least five cylinder holes (got %d)", holes)
	testing.expectf(t, planes >= 2, "the plate must yield at least two planes (got %d)", planes)
	testing.expectf(t, total >= 7, "the plate must yield at least seven features (got %d)", total)

	// The listed features are capped by max_features and must each carry a kind plus a label.
	features, features_ok := payload["features"].(json.Array)
	testing.expect(t, features_ok, "cad_recognize_features must emit a features array")
	if features_ok && len(features) > 0 {
		first, first_ok := features[0].(json.Object)
		testing.expect(t, first_ok, "feature entries must be objects")
		if first_ok {
			testing.expect(t, len(tool_str(first, "kind")) > 0, "a recognized feature must carry a kind")
			testing.expect(t, len(tool_str(first, "label")) > 0, "a recognized feature must carry a label")
		}
	}

	missing := handle_request(strings.concatenate({
		`{"jsonrpc":"2.0","id":262,"method":"tools/call","params":{"name":"cad_recognize_features","arguments":{"path":"`,
		MISSING_STL,
		`"}}}`,
	}, context.temp_allocator))
	testing.expect(t, strings.contains(missing, `"id":262`), "a missing mesh must preserve the id")
	testing.expect(t, strings.contains(missing, `"isError":true`), "a missing mesh must be a tool error")
}

// cad_ssi_exact must classify analytic intersections exactly: two R=5 spheres six millimetres apart
// meet in a radius-4 circle centred at (3, 0, 0), and a horizontal plane cuts a 30 degree cone in a
// circle of radius 2*tan(30); an unknown kind is refused instead of guessed.
@(test)
test_mcp_ssi_exact_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	spheres := handle_request(`{"jsonrpc":"2.0","id":263,"method":"tools/call","params":{"name":"cad_ssi_exact","arguments":{"kind":"sphere_sphere","center_a":[0,0,0],"radius_a":5,"center_b":[6,0,0],"radius_b":5}}}`)
	testing.expect(t, strings.contains(spheres, `"id":263`), "cad_ssi_exact must preserve the id")
	testing.expect(t, strings.contains(spheres, `"isError":false`), spheres)

	sp := tool_text_json(t, spheres)
	testing.expect_value(t, tool_str(sp, "kind"), "circle")
	radius := tool_num(sp, "radius")
	testing.expectf(t, math.abs(radius - 4.0) < 1e-6, "the section circle radius must be 4.0 (got %g)", radius)
	center, center_ok := sp["center"].(json.Array)
	testing.expect(t, center_ok && len(center) == 3, "sphere_sphere must report a 3-element centre")
	if center_ok && len(center) == 3 {
		testing.expectf(t, math.abs(value_num(center[0]) - 3.0) < 1e-6,
			"the circle centre x must be 3.0 (got %g)", value_num(center[0]))
		testing.expectf(t, math.abs(value_num(center[1])) < 1e-6,
			"the circle centre y must be 0.0 (got %g)", value_num(center[1]))
		testing.expectf(t, math.abs(value_num(center[2])) < 1e-6,
			"the circle centre z must be 0.0 (got %g)", value_num(center[2]))
	}

	cones := handle_request(`{"jsonrpc":"2.0","id":264,"method":"tools/call","params":{"name":"cad_ssi_exact","arguments":{"kind":"plane_cone","plane_origin":[0,0,2],"plane_normal":[0,0,1],"cone_apex":[0,0,0],"cone_axis":[0,0,1],"cone_half_angle_deg":30}}}`)
	testing.expect(t, strings.contains(cones, `"id":264`), "plane_cone must preserve the id")
	testing.expect(t, strings.contains(cones, `"isError":false`), cones)

	cp := tool_text_json(t, cones)
	testing.expect_value(t, tool_str(cp, "kind"), "circle")
	cone_radius := tool_num(cp, "radius")
	want_radius := 2.0 * math.tan(30.0 * math.PI / 180.0)
	testing.expectf(t, math.abs(cone_radius - want_radius) < 1e-6,
		"the cone section radius must be %g mm (got %g)", want_radius, cone_radius)

	unknown := handle_request(`{"jsonrpc":"2.0","id":265,"method":"tools/call","params":{"name":"cad_ssi_exact","arguments":{"kind":"torus_torus"}}}`)
	testing.expect(t, strings.contains(unknown, `"id":265`), "an unknown kind must preserve the id")
	testing.expect(t, strings.contains(unknown, `"isError":true`), "an unknown kind must be refused")
}

@(test)
test_mcp_bvh_csg_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	dir := fmt.tprintf("/tmp/hwcad_mcp_bvhcsg_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	path_a := fmt.tprintf("%s/a.stl", dir)
	path_b := fmt.tprintf("%s/b.stl", dir)
	out_stl := fmt.tprintf("%s/out.stl", dir)

	// Corner triad boxes: [-1,1]^3 minus [0,2]^3 -> volume 7.0 mm^3, watertight.
	doc: ir.Document
	ir.document_init(&doc, "bvh_csg_test")
	defer ir.document_destroy(&doc)
	sa, erra := brep.make_box(&doc, "a", 2, 2, 2, {-1, -1, -1})
	testing.expectf(t, erra.kind == .None, "make_box a failed: %s", erra.message)
	defer brep.solid_destroy(&sa)
	sb, errb := brep.make_box(&doc, "b", 2, 2, 2, {0, 0, 0})
	testing.expectf(t, errb.kind == .None, "make_box b failed: %s", errb.message)
	defer brep.solid_destroy(&sb)
	ma := brep.solid_tessellate(&sa, 0.1)
	defer mesh.mesh_destroy(&ma)
	mb := brep.solid_tessellate(&sb, 0.1)
	defer mesh.mesh_destroy(&mb)
	ba := mesh.stl_encode_binary(&ma, "a", context.temp_allocator)
	bb := mesh.stl_encode_binary(&mb, "b", context.temp_allocator)
	testing.expect(t, os.write_entire_file_from_bytes(path_a, ba) == nil, "write a.stl")
	testing.expect(t, os.write_entire_file_from_bytes(path_b, bb) == nil, "write b.stl")

	req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":266,"method":"tools/call","params":{{"name":"cad_bvh_csg","arguments":{{"op":"subtract","path_a":"%s","path_b":"%s","out_stl":"%s"}}}}}}`,
		path_a, path_b, out_stl,
	)
	resp := handle_request(req)
	testing.expect(t, strings.contains(resp, `"id":266`), "cad_bvh_csg must preserve id")
	testing.expect(t, strings.contains(resp, `"isError":false`), resp)
	obj := tool_text_json(t, resp)
	testing.expect_value(t, tool_str(obj, "op"), "subtract")
	vol := math.abs(tool_num(obj, "volume_mm3"))
	testing.expectf(t, math.abs(vol - 7.0) < 0.05, "expected ~7.0 mm^3, got %g", vol)
	testing.expect(t, os.exists(out_stl), "out_stl must exist")

	bad_op := handle_request(fmt.tprintf(
		`{{"jsonrpc":"2.0","id":267,"method":"tools/call","params":{{"name":"cad_bvh_csg","arguments":{{"op":"xor","path_a":"%s","path_b":"%s"}}}}}}`,
		path_a, path_b,
	))
	testing.expect(t, strings.contains(bad_op, `"isError":true`), "bad op must fail")
	same := handle_request(fmt.tprintf(
		`{{"jsonrpc":"2.0","id":268,"method":"tools/call","params":{{"name":"cad_bvh_csg","arguments":{{"op":"union","path_a":"%s","path_b":"%s","out_stl":"%s"}}}}}}`,
		path_a, path_b, path_a,
	))
	testing.expect(t, strings.contains(same, `"isError":true`), "in-place overwrite must fail")
}

@(test)
test_mcp_solve_sketch_spec_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	out_svg := fmt.tprintf("/tmp/hwcad_mcp_spec_%d.svg", os.get_pid())
	defer _ = os.remove(out_svg)

	dsl := "point p0 0 0 fixed\\npoint p1 4 0\\npoint p2 0 3\\nline l01 p0 p1\\nline l02 p0 p2\\nline l12 p1 p2\\nhorizontal l01\\nvertical l02\\ndistance p0 p1 4\\ndistance p0 p2 3\\npoint ctr 1.2 0.8\\ncircle k ctr 0.9\\ntangent_lc l01 k\\ntangent_lc l02 k\\ntangent_lc l12 k"
	req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":269,"method":"tools/call","params":{{"name":"cad_solve_sketch_spec","arguments":{{"spec":"%s","out_svg":"%s"}}}}}}`,
		dsl, out_svg,
	)
	resp := handle_request(req)
	testing.expect(t, strings.contains(resp, `"id":269`), "cad_solve_sketch_spec must preserve id")
	testing.expect(t, strings.contains(resp, `"isError":false`), resp)
	obj := tool_text_json(t, resp)
	testing.expect_value(t, tool_str(obj, "status"), "solved")
	testing.expect(t, int(tool_num(obj, "dof")) == 0, "3-4-5 + incircle must have DOF=0")
	testing.expect(t, tool_num(obj, "residual") < 1e-6, "residual must be < 1e-6")
	testing.expect(t, os.exists(out_svg), "out_svg must be written")

	bad := handle_request(`{"jsonrpc":"2.0","id":270,"method":"tools/call","params":{"name":"cad_solve_sketch_spec","arguments":{"spec":"bogus 1 2"}}}`)
	testing.expect(t, strings.contains(bad, `"isError":true`), "unknown directive must fail")
	testing.expect(t, strings.contains(bad, "line 1"), "error must report line 1")

	missing := handle_request(`{"jsonrpc":"2.0","id":271,"method":"tools/call","params":{"name":"cad_solve_sketch_spec","arguments":{}}}`)
	testing.expect(t, strings.contains(missing, `"isError":true`), "missing spec/path must fail")
}

@(test)
test_mcp_split_plane_and_reverse_tools :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	dir := fmt.tprintf("/tmp/hwcad_mcp_v22_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	plate_stl := fmt.tprintf("%s/plate.stl", dir)
	pos_stl := fmt.tprintf("%s/pos.stl", dir)
	neg_stl := fmt.tprintf("%s/neg.stl", dir)
	out_hw := fmt.tprintf("%s/plate.hwcad", dir)

	spec := brep.pattern_holes_nema17_spec()
	pm, perr_msg, pok := brep.make_bolt_circle_plate_mesh(spec)
	testing.expectf(t, pok, "nema17 plate failed: %s", perr_msg)
	defer mesh.mesh_destroy(&pm)
	bin := mesh.stl_encode_binary(&pm, "nema17", context.temp_allocator)
	testing.expect(t, os.write_entire_file_from_bytes(plate_stl, bin) == nil, "write plate.stl")

	sreq := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":272,"method":"tools/call","params":{{"name":"cad_split_plane","arguments":{{"path":"%s","origin":[0,0,%.2f],"normal":[0,0,1],"out_pos_stl":"%s","out_neg_stl":"%s"}}}}}}`,
		plate_stl, spec.thickness_mm * 0.5, pos_stl, neg_stl,
	)
	sresp := handle_request(sreq)
	testing.expect(t, strings.contains(sresp, `"id":272`), "cad_split_plane id")
	testing.expect(t, strings.contains(sresp, `"isError":false`), sresp)
	sobj := tool_text_json(t, sresp)
	testing.expect(t, tool_num(sobj, "cut_area_mm2") > 100.0, "cut_area must be > 100 mm^2")
	testing.expect(t, os.exists(pos_stl) && os.exists(neg_stl), "pos & neg STLs must exist")

	rreq := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":273,"method":"tools/call","params":{{"name":"cad_reverse_hwcad","arguments":{{"path":"%s","out_hwcad":"%s"}}}}}}`,
		plate_stl, out_hw,
	)
	rresp := handle_request(rreq)
	testing.expect(t, strings.contains(rresp, `"id":273`), "cad_reverse_hwcad id")
	testing.expect(t, strings.contains(rresp, `"isError":false`), rresp)
	robj := tool_text_json(t, rresp)
	testing.expect(t, int(tool_num(robj, "holes_emitted")) >= 5, "must emit >= 5 NEMA-17 holes")
	testing.expect(t, os.exists(out_hw), "out_hwcad must exist")
}

@(test)
test_mcp_extrude_sketch_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	dir := fmt.tprintf("/tmp/hwcad_mcp_extrs_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	out_stl := fmt.tprintf("%s/tri.stl", dir)
	out_svg := fmt.tprintf("%s/tri.svg", dir)

	dsl := "point p0 0 0 fixed\\npoint p1 4 0\\npoint p2 0 3\\nline l01 p0 p1\\nline l02 p0 p2\\nline l12 p1 p2\\nhorizontal l01\\nvertical l02\\ndistance p0 p1 4\\ndistance p0 p2 3"
	req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":274,"method":"tools/call","params":{{"name":"cad_extrude_sketch","arguments":{{"spec":"%s","height_mm":10,"out_stl":"%s","out_svg":"%s"}}}}}}`,
		dsl, out_stl, out_svg,
	)
	resp := handle_request(req)
	testing.expect(t, strings.contains(resp, `"id":274`), "cad_extrude_sketch id")
	testing.expect(t, strings.contains(resp, `"isError":false`), resp)
	obj := tool_text_json(t, resp)
	testing.expect_value(t, tool_str(obj, "status"), "solved")
	testing.expect(t, int(tool_num(obj, "dof")) == 0, "3-4-5 triangle must have DOF=0")
	area := tool_num(obj, "profile_area_mm2")
	testing.expectf(t, math.abs(area - 6.0) < 1e-4, "expected area 6.0, got %g", area)
	vol := math.abs(tool_num(obj, "volume_mm3"))
	testing.expectf(t, math.abs(vol - 60.0) < 1e-3, "expected extruded vol 60.0, got %g", vol)
	testing.expect(t, os.exists(out_stl), "out_stl must exist")
	testing.expect(t, os.exists(out_svg), "out_svg must exist")
}

@(test)
test_mcp_revolve_sketch_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	dir := fmt.tprintf("/tmp/hwcad_mcp_revsk_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	out_stl := fmt.tprintf("%s/bushing.stl", dir)

	dsl := "point p0 3 0 fixed\\npoint p1 7 0\\npoint p2 7 10\\npoint p3 3 10\\nline e0 p0 p1\\nline e1 p1 p2\\nline e2 p2 p3\\nline e3 p3 p0\\nhorizontal e0\\nvertical e1\\nhorizontal e2\\nvertical e3\\ndistance p0 p1 4\\ndistance p1 p2 10"
	req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":275,"method":"tools/call","params":{{"name":"cad_revolve_sketch","arguments":{{"spec":"%s","angle_deg":360,"segs":64,"out_stl":"%s"}}}}}}`,
		dsl, out_stl,
	)
	resp := handle_request(req)
	testing.expect(t, strings.contains(resp, `"id":275`), "cad_revolve_sketch id")
	testing.expect(t, strings.contains(resp, `"isError":false`), resp)
	obj := tool_text_json(t, resp)
	testing.expect_value(t, tool_str(obj, "status"), "solved")
	want := math.PI * (49.0 - 9.0) * 10.0
	pappus := tool_num(obj, "pappus_volume_mm3")
	testing.expectf(t, math.abs(pappus - want) < 1e-2, "expected pappus %g, got %g", want, pappus)
	vol := math.abs(tool_num(obj, "volume_mm3"))
	testing.expectf(t, math.abs(vol/want - 1.0) < 0.02, "expected mesh vol ~%g, got %g", want, vol)
	testing.expect(t, os.exists(out_stl), "out_stl must exist")
}

@(test)
test_mcp_mesh_diff_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	dir := fmt.tprintf("/tmp/hwcad_mcp_diff_%d", os.get_pid())
	_ = os.make_directory(dir)
	defer _ = os.remove_all(dir)
	pa := fmt.tprintf("%s/a.stl", dir)
	pb := fmt.tprintf("%s/b.stl", dir)

	doc: ir.Document
	ir.document_init(&doc, "mcp_diff_test")
	defer ir.document_destroy(&doc)
	sa, erra := brep.make_box(&doc, "a", 10, 10, 10, {0, 0, 0})
	testing.expectf(t, erra.kind == .None, "box a failed: %s", erra.message)
	defer brep.solid_destroy(&sa)
	sb, errb := brep.make_box(&doc, "b", 10, 10, 12, {0, 0, 0})
	testing.expectf(t, errb.kind == .None, "box b failed: %s", errb.message)
	defer brep.solid_destroy(&sb)
	ma := brep.solid_tessellate(&sa, 0.1)
	defer mesh.mesh_destroy(&ma)
	mb := brep.solid_tessellate(&sb, 0.1)
	defer mesh.mesh_destroy(&mb)
	testing.expect(t, os.write_entire_file_from_bytes(pa, mesh.stl_encode_binary(&ma, "a", context.temp_allocator)) == nil, "write a")
	testing.expect(t, os.write_entire_file_from_bytes(pb, mesh.stl_encode_binary(&mb, "b", context.temp_allocator)) == nil, "write b")

	same := handle_request(fmt.tprintf(
		`{{"jsonrpc":"2.0","id":276,"method":"tools/call","params":{{"name":"cad_mesh_diff","arguments":{{"path_a":"%s","path_b":"%s","tol_mm":0.05}}}}}}`,
		pa, pa,
	))
	testing.expect(t, strings.contains(same, `"id":276`), "cad_mesh_diff same id")
	testing.expect(t, strings.contains(same, `"isError":false`), same)
	sobj := tool_text_json(t, same)
	testing.expect(t, tool_num(sobj, "hausdorff_mm") <= 1e-4, "identical boxes must have ~0 Hausdorff")

	diff := handle_request(fmt.tprintf(
		`{{"jsonrpc":"2.0","id":277,"method":"tools/call","params":{{"name":"cad_mesh_diff","arguments":{{"path_a":"%s","path_b":"%s","tol_mm":0.05}}}}}}`,
		pa, pb,
	))
	testing.expect(t, strings.contains(diff, `"id":277`), "cad_mesh_diff diff id")
	testing.expect(t, strings.contains(diff, `"isError":false`), diff)
	dobj := tool_text_json(t, diff)
	testing.expectf(t, math.abs(tool_num(dobj, "vol_delta_pct") - 20.0) < 0.5, "expected +20%% vol delta, got %g", tool_num(dobj, "vol_delta_pct"))
}

@(test)
test_mcp_sketch_gcode_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	out_nc := fmt.tprintf("/tmp/hwcad_mcp_gc_%d.nc", os.get_pid())
	defer _ = os.remove(out_nc)

	dsl := "point p0 0 0 fixed\\npoint p1 40 0\\npoint p2 40 20\\npoint p3 0 20\\nline e0 p0 p1\\nline e1 p1 p2\\nline e2 p2 p3\\nline e3 p3 p0\\nhorizontal e0\\nvertical e1\\nhorizontal e2\\nvertical e3\\ndistance p0 p1 40\\ndistance p1 p2 20\\npoint cb 20 10 fixed\\ncircle bore cb 4 fixed_r"
	req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":278,"method":"tools/call","params":{{"name":"cad_sketch_gcode","arguments":{{"spec":"%s","cut_depth_mm":3,"step_down_mm":1,"spindle_rpm":14000,"out_nc":"%s"}}}}}}`,
		dsl, out_nc,
	)
	resp := handle_request(req)
	testing.expect(t, strings.contains(resp, `"id":278`), "cad_sketch_gcode id")
	testing.expect(t, strings.contains(resp, `"isError":false`), resp)
	obj := tool_text_json(t, resp)
	testing.expect_value(t, tool_str(obj, "status"), "solved")
	testing.expect(t, int(tool_num(obj, "loop_count")) == 2, "outer + 1 circle hole = 2 loops")
	testing.expect(t, int(tool_num(obj, "passes")) == 3, "3 mm / 1 mm = 3 passes")
	testing.expect(t, os.exists(out_nc), "out_nc must exist")
	raw, rerr := os.read_entire_file_from_path(out_nc, context.temp_allocator)
	testing.expect(t, rerr == nil, "read out_nc")
	txt := string(raw)
	testing.expect(t, strings.contains(txt, "G21 G90 G17 G94"), "metric header")
	testing.expect(t, strings.contains(txt, "Z-3.000"), "final Z pass")
	testing.expect(t, strings.contains(txt, "M30"), "program end")
}

@(test)
test_mcp_slice_gcode_tool :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	in_stl := fmt.tprintf("/tmp/hwcad_mcp_sg_%d.stl", pid)
	out_nc := fmt.tprintf("/tmp/hwcad_mcp_sg_%d.nc", pid)
	defer _ = os.remove(in_stl)
	defer _ = os.remove(out_nc)

	spec := brep.Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42,
		outer_h_mm       = 42,
		thickness_mm     = 6,
		corner_r_mm      = 3,
		bolt_circle_r_mm = 15.5,
		hole_count       = 4,
		hole_r_mm        = 2,
		center_bore_r_mm = 0,
		segs             = 24,
	}
	m, berr, bok := brep.make_bolt_circle_plate_mesh(spec)
	testing.expect(t, bok, berr)
	defer mesh.mesh_destroy(&m)
	stl_bytes := mesh.stl_encode_binary(&m)
	defer delete(stl_bytes)
	werr := os.write_entire_file_from_bytes(in_stl, stl_bytes)
	testing.expect(t, werr == nil, "write test stl")

	req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":279,"method":"tools/call","params":{{"name":"cad_slice_gcode","arguments":{{"path":"%s","z_mm":3,"cut_depth_mm":2,"step_down_mm":1,"spindle_rpm":10000,"out_nc":"%s"}}}}}}`,
		in_stl, out_nc,
	)
	resp := handle_request(req)
	testing.expect(t, strings.contains(resp, `"id":279`), "cad_slice_gcode id")
	testing.expect(t, strings.contains(resp, `"isError":false`), resp)
	obj := tool_text_json(t, resp)
	testing.expect(t, int(tool_num(obj, "loop_count")) == 5, "outer + 4 bolt holes = 5 loops")
	testing.expect(t, int(tool_num(obj, "passes")) == 2, "2 mm / 1 mm = 2 passes")
	testing.expect(t, os.exists(out_nc), "out_nc must exist")
	raw, rerr := os.read_entire_file_from_path(out_nc, context.temp_allocator)
	testing.expect(t, rerr == nil, "read out_nc")
	txt := string(raw)
	testing.expect(t, strings.contains(txt, "G21 G90 G17 G94"), "metric header")
	testing.expect(t, strings.contains(txt, "M3 S10000"), "spindle rpm")
	testing.expect(t, strings.contains(txt, "Z-2.000"), "final Z pass")
	testing.expect(t, strings.contains(txt, "M30"), "program end")
}

@(test)
test_mcp_sketch_dxf_and_dxf_gcode_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	pid := os.get_pid()
	out_dxf := fmt.tprintf("/tmp/hwcad_mcp_sd_%d.dxf", pid)
	out_nc := fmt.tprintf("/tmp/hwcad_mcp_dg_%d.nc", pid)
	defer _ = os.remove(out_dxf)
	defer _ = os.remove(out_nc)

	dsl := "point p0 0 0 fixed\\npoint p1 50 0\\npoint p2 50 30\\npoint p3 0 30\\nline e0 p0 p1\\nline e1 p1 p2\\nline e2 p2 p3\\nline e3 p3 p0\\nhorizontal e0\\nvertical e1\\nhorizontal e2\\nvertical e3\\ndistance p0 p1 50\\ndistance p1 p2 30\\npoint cb 25 15 fixed\\ncircle bore cb 5 fixed_r"
	req1 := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":280,"method":"tools/call","params":{{"name":"cad_sketch_dxf","arguments":{{"spec":"%s","layer":"CUT","out_dxf":"%s"}}}}}}`,
		dsl, out_dxf,
	)
	resp1 := handle_request(req1)
	testing.expect(t, strings.contains(resp1, `"isError":false`), resp1)
	obj1 := tool_text_json(t, resp1)
	testing.expect_value(t, tool_str(obj1, "status"), "solved")
	testing.expect(t, int(tool_num(obj1, "loop_count")) == 2, "outer + hole = 2 loops")
	testing.expect(t, os.exists(out_dxf), "out_dxf must exist")

	req2 := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":281,"method":"tools/call","params":{{"name":"cad_dxf_gcode","arguments":{{"path":"%s","cut_depth_mm":4,"step_down_mm":2,"spindle_rpm":12000,"out_nc":"%s"}}}}}}`,
		out_dxf, out_nc,
	)
	resp2 := handle_request(req2)
	testing.expect(t, strings.contains(resp2, `"isError":false`), resp2)
	obj2 := tool_text_json(t, resp2)
	testing.expect(t, int(tool_num(obj2, "loop_count")) == 2, "dxf-gcode should mill 2 closed loops")
	testing.expect(t, int(tool_num(obj2, "passes")) == 2, "4 mm / 2 mm = 2 passes")
	testing.expect(t, os.exists(out_nc), "out_nc must exist")
	raw, rerr := os.read_entire_file_from_path(out_nc, context.temp_allocator)
	testing.expect(t, rerr == nil, "read out_nc")
	testing.expect(t, strings.contains(string(raw), "Z-4.000"), "final depth Z-4.000")
	testing.expect(t, strings.contains(string(raw), "M30"), "program end")
}

// Wave 44: the hollow-sphere and multi-slot-plate primitives must reach MCP end to end. The hollow
// sphere exports as a 2-face AP242 shell and round-trips through cad_brep_dfm as two
// SPHERICAL_SURFACE faces; the 3-slot plate must bridge to a genus-3 half-edge mesh
// (Euler characteristic 2 - 2*3 = -4).
@(test)
test_mcp_hollow_sphere_and_multi_slot_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	sphere_step := fmt.tprintf("/tmp/hwcad_mcp_hollow_sphere_%d.step", os.get_pid())
	defer os.remove(sphere_step)

	sphere_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":440,"method":"tools/call","params":{{"name":"cad_export_mech_step","arguments":{{"shape":"hollow-sphere","outer_r":15,"inner_r":10,"out_step":"%s"}}}}}}`,
		sphere_step,
	)
	sphere_reply := handle_request(sphere_req)
	testing.expect(t, strings.contains(sphere_reply, `"id":440`), "hollow-sphere export must preserve the id")
	testing.expect(t, strings.contains(sphere_reply, `"isError":false`), sphere_reply)
	sphere_payload := tool_text_json(t, sphere_reply)
	testing.expect_value(t, int(tool_num(sphere_payload, "advanced_face_count")), 2)
	testing.expect(t, os.exists(sphere_step), "hollow-sphere STEP must be written")

	roundtrip_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":441,"method":"tools/call","params":{{"name":"cad_brep_dfm","arguments":{{"path":"%s"}}}}}}`,
		sphere_step,
	)
	roundtrip_reply := handle_request(roundtrip_req)
	testing.expect(t, strings.contains(roundtrip_reply, `"isError":false`), roundtrip_reply)
	roundtrip_payload := tool_text_json(t, roundtrip_reply)
	testing.expect(t, tool_bool(roundtrip_payload, "ok"), "the hollow-sphere brep DFM report must be ok")
	testing.expect_value(t, int(tool_num(roundtrip_payload, "faces_sphere")), 2)

	plate_reply := handle_request(`{"jsonrpc":"2.0","id":442,"method":"tools/call","params":{"name":"cad_tbrep_euler_check","arguments":{"shape":"multi-slot-plate","sx":100,"sy":40,"sz":8,"slot_count":3,"slot_w":16,"slot_d":20}}}`)
	testing.expect(t, strings.contains(plate_reply, `"id":442`), "multi-slot-plate check must preserve the id")
	testing.expect(t, strings.contains(plate_reply, `"isError":false`), plate_reply)
	plate_payload := tool_text_json(t, plate_reply)
	testing.expect(t, tool_bool(plate_payload, "valid"), "the 3-slot plate half-edge mesh must be valid")
	testing.expect_value(t, int(tool_num(plate_payload, "euler_chi")), -4)
	testing.expect_value(t, int(tool_num(plate_payload, "genus")), 3)

	bad_count := handle_request(`{"jsonrpc":"2.0","id":443,"method":"tools/call","params":{"name":"cad_export_mech_step","arguments":{"shape":"multi-slot-plate","sx":100,"sy":40,"sz":8,"slot_count":17,"slot_w":16,"slot_d":20}}}`)
	testing.expect(t, strings.contains(bad_count, `"isError":true`), "a slot_count above 16 must be rejected")
}

// Wave 49: the bolt-circle-plate, mounting-plate, and pipe-flange primitives must reach MCP end to
// end. The pipe flange exports as a 10-face AP242 shell (top/bottom annulus, outer and bore
// cylinders, six bolt bores) and round-trips through cad_brep_dfm as seven exact holes; the two
// plate variants must bridge to genus-5 half-edge meshes (4 bolt holes plus one center bore).
@(test)
test_mcp_flange_and_bolt_plates_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	flange_step := fmt.tprintf("/tmp/hwcad_mcp_pipe_flange_%d.step", os.get_pid())
	defer os.remove(flange_step)

	flange_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":444,"method":"tools/call","params":{{"name":"cad_export_mech_step","arguments":{{"shape":"pipe-flange","outer_r":45,"bore_r":15,"thickness":12,"bolt_count":6,"pcd_r":32,"bolt_r":4.2,"out_step":"%s"}}}}}}`,
		flange_step,
	)
	flange_reply := handle_request(flange_req)
	testing.expect(t, strings.contains(flange_reply, `"id":444`), "pipe-flange export must preserve the id")
	testing.expect(t, strings.contains(flange_reply, `"isError":false`), flange_reply)
	flange_payload := tool_text_json(t, flange_reply)
	testing.expect_value(t, int(tool_num(flange_payload, "advanced_face_count")), 10)
	testing.expect(t, os.exists(flange_step), "pipe-flange STEP must be written")

	dfm_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":445,"method":"tools/call","params":{{"name":"cad_brep_dfm","arguments":{{"path":"%s"}}}}}}`,
		flange_step,
	)
	dfm_reply := handle_request(dfm_req)
	testing.expect(t, strings.contains(dfm_reply, `"isError":false`), dfm_reply)
	dfm_payload := tool_text_json(t, dfm_reply)
	testing.expect(t, tool_bool(dfm_payload, "ok"), "the pipe-flange brep DFM report must be ok")
	testing.expect_value(t, int(tool_num(dfm_payload, "hole_count")), 7)

	bolt_reply := handle_request(`{"jsonrpc":"2.0","id":446,"method":"tools/call","params":{"name":"cad_tbrep_euler_check","arguments":{"shape":"bolt-circle-plate","sx":50,"sy":50,"sz":6,"bolt_count":4,"pcd_r":15.5,"bolt_r":1.6,"center_bore_r":11.1}}}`)
	testing.expect(t, strings.contains(bolt_reply, `"id":446`), "bolt-circle-plate check must preserve the id")
	testing.expect(t, strings.contains(bolt_reply, `"isError":false`), bolt_reply)
	bolt_payload := tool_text_json(t, bolt_reply)
	testing.expect(t, tool_bool(bolt_payload, "valid"), "the bolt-circle-plate half-edge mesh must be valid")
	testing.expect_value(t, int(tool_num(bolt_payload, "genus")), 5)

	mount_reply := handle_request(`{"jsonrpc":"2.0","id":447,"method":"tools/call","params":{"name":"cad_tbrep_euler_check","arguments":{"shape":"mounting-plate","sx":80,"sy":60,"sz":8,"inset":8,"corner_r":2.5,"center_bore_r":10}}}`)
	testing.expect(t, strings.contains(mount_reply, `"id":447`), "mounting-plate check must preserve the id")
	testing.expect(t, strings.contains(mount_reply, `"isError":false`), mount_reply)
	mount_payload := tool_text_json(t, mount_reply)
	testing.expect(t, tool_bool(mount_payload, "valid"), "the mounting-plate half-edge mesh must be valid")
	testing.expect_value(t, int(tool_num(mount_payload, "euler_chi")), -8)
	testing.expect_value(t, int(tool_num(mount_payload, "genus")), 5)
}

// Wave 50: the bolted-flange-hub primitive must reach MCP end to end. It exports as a 10-face AP242
// shell (top/bottom flange annulus, flange outer cylinder, hub outer cylinder, hub bore, and four
// bolt bores) and round-trips through cad_brep_dfm as five exact holes (four bolt holes plus the
// hub bore). The half-edge bridge must report a genus-5 closed manifold.
@(test)
test_mcp_bolted_flange_hub_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	hub_step := fmt.tprintf("/tmp/hwcad_mcp_bolted_flange_hub_%d.step", os.get_pid())
	defer os.remove(hub_step)

	hub_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":448,"method":"tools/call","params":{{"name":"cad_export_mech_step","arguments":{{"shape":"bolted-flange-hub","flange_r":40,"hub_r":20,"bore_r":10,"flange_h":10,"hub_h":18,"bolt_count":4,"pcd_r":30,"bolt_r":3.3,"out_step":"%s"}}}}}}`,
		hub_step,
	)
	hub_reply := handle_request(hub_req)
	testing.expect(t, strings.contains(hub_reply, `"id":448`), "bolted-flange-hub export must preserve the id")
	testing.expect(t, strings.contains(hub_reply, `"isError":false`), hub_reply)
	hub_payload := tool_text_json(t, hub_reply)
	testing.expect_value(t, int(tool_num(hub_payload, "advanced_face_count")), 10)
	testing.expect(t, os.exists(hub_step), "bolted-flange-hub STEP must be written")

	dfm_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":449,"method":"tools/call","params":{{"name":"cad_brep_dfm","arguments":{{"path":"%s"}}}}}}`,
		hub_step,
	)
	dfm_reply := handle_request(dfm_req)
	testing.expect(t, strings.contains(dfm_reply, `"isError":false`), dfm_reply)
	dfm_payload := tool_text_json(t, dfm_reply)
	testing.expect(t, tool_bool(dfm_payload, "ok"), "the bolted-flange-hub brep DFM report must be ok")
	testing.expect_value(t, int(tool_num(dfm_payload, "hole_count")), 5)
	testing.expect(t, math.abs(tool_num(dfm_payload, "min_hole_diam_mm") - 6.6) <= 1e-3,
		"the bolted-flange-hub smallest hole must be a 6.6 mm bolt bore")
	testing.expect(t, math.abs(tool_num(dfm_payload, "max_hole_diam_mm") - 20.0) <= 1e-3,
		"the bolted-flange-hub largest hole must be the 20 mm hub bore")

	euler_reply := handle_request(`{"jsonrpc":"2.0","id":450,"method":"tools/call","params":{"name":"cad_tbrep_euler_check","arguments":{"shape":"bolted-flange-hub","flange_r":40,"hub_r":20,"bore_r":10,"flange_h":10,"hub_h":18,"bolt_count":4,"pcd_r":30,"bolt_r":3.3}}}`)
	testing.expect(t, strings.contains(euler_reply, `"id":450`), "bolted-flange-hub check must preserve the id")
	testing.expect(t, strings.contains(euler_reply, `"isError":false`), euler_reply)
	euler_payload := tool_text_json(t, euler_reply)
	testing.expect(t, tool_bool(euler_payload, "valid"), "the bolted-flange-hub half-edge mesh must be valid")
	testing.expect_value(t, int(tool_num(euler_payload, "euler_chi")), -8)
	testing.expect_value(t, int(tool_num(euler_payload, "genus")), 5)
}

// Wave 51: the bearing-housing and flange-spool spindle primitives must reach MCP end to end. The
// bearing housing exports as a 6-face AP242 shell (outer wall, top annulus, bearing seat, shoulder,
// web annulus, through-bore) and round-trips through cad_brep_dfm as two exact bores; the flange
// spool must bridge to a genus-1 closed half-edge mesh (Euler characteristic 0).
@(test)
test_mcp_bearing_housing_and_spool_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	housing_step := fmt.tprintf("/tmp/hwcad_mcp_bearing_housing_%d.step", os.get_pid())
	defer os.remove(housing_step)

	housing_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":451,"method":"tools/call","params":{{"name":"cad_export_mech_step","arguments":{{"shape":"bearing-housing","outer_r":30,"seat_r":22,"bore_r":12,"seat_depth":14,"web_h":10,"out_step":"%s"}}}}}}`,
		housing_step,
	)
	housing_reply := handle_request(housing_req)
	testing.expect(t, strings.contains(housing_reply, `"id":451`), "bearing-housing export must preserve the id")
	testing.expect(t, strings.contains(housing_reply, `"isError":false`), housing_reply)
	housing_payload := tool_text_json(t, housing_reply)
	testing.expect_value(t, int(tool_num(housing_payload, "advanced_face_count")), 6)
	testing.expect(t, os.exists(housing_step), "bearing-housing STEP must be written")

	dfm_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":452,"method":"tools/call","params":{{"name":"cad_brep_dfm","arguments":{{"path":"%s"}}}}}}`,
		housing_step,
	)
	dfm_reply := handle_request(dfm_req)
	testing.expect(t, strings.contains(dfm_reply, `"isError":false`), dfm_reply)
	dfm_payload := tool_text_json(t, dfm_reply)
	testing.expect(t, tool_bool(dfm_payload, "ok"), "the bearing-housing brep DFM report must be ok")
	testing.expect_value(t, int(tool_num(dfm_payload, "hole_count")), 2)
	testing.expect(t, math.abs(tool_num(dfm_payload, "min_hole_diam_mm") - 24.0) <= 1e-3,
		"the bearing-housing smallest hole must be the 24 mm through-bore")
	testing.expect(t, math.abs(tool_num(dfm_payload, "max_hole_diam_mm") - 44.0) <= 1e-3,
		"the bearing-housing largest hole must be the 44 mm bearing seat")

	spool_reply := handle_request(`{"jsonrpc":"2.0","id":453,"method":"tools/call","params":{"name":"cad_tbrep_euler_check","arguments":{"shape":"flange-spool","flange_r":32,"barrel_r":18,"bore_r":10,"flange_h":8,"barrel_h":24}}}`)
	testing.expect(t, strings.contains(spool_reply, `"id":453`), "flange-spool check must preserve the id")
	testing.expect(t, strings.contains(spool_reply, `"isError":false`), spool_reply)
	spool_payload := tool_text_json(t, spool_reply)
	testing.expect(t, tool_bool(spool_payload, "valid"), "the flange-spool half-edge mesh must be valid")
	testing.expect_value(t, int(tool_num(spool_payload, "euler_chi")), 0)
	testing.expect_value(t, int(tool_num(spool_payload, "genus")), 1)
}

// Wave 52: the U-clevis / double-ear yoke must reach MCP end to end. It exports as the exact
// 12-face AP242 shell (10 PLANE + 2 coaxial pin bores) and round-trips through cad_brep_dfm as
// two identical 10 mm pin bores (pin_r 5).
@(test)
test_mcp_u_clevis_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	clevis_step := fmt.tprintf("/tmp/hwcad_mcp_u_clevis_%d.step", os.get_pid())
	defer os.remove(clevis_step)

	export_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":454,"method":"tools/call","params":{{"name":"cad_export_mech_step","arguments":{{"shape":"u-clevis","width":30,"depth":40,"base_h":8,"ear_h":24,"wall_t":6,"pin_r":5,"out_step":"%s"}}}}}}`,
		clevis_step,
	)
	export_reply := handle_request(export_req)
	testing.expect(t, strings.contains(export_reply, `"id":454`), "u-clevis export must preserve the id")
	testing.expect(t, strings.contains(export_reply, `"isError":false`), export_reply)
	export_payload := tool_text_json(t, export_reply)
	testing.expect_value(t, int(tool_num(export_payload, "advanced_face_count")), 12)
	testing.expect(t, os.exists(clevis_step), "u-clevis STEP must be written")

	dfm_req := fmt.tprintf(
		`{{"jsonrpc":"2.0","id":455,"method":"tools/call","params":{{"name":"cad_brep_dfm","arguments":{{"path":"%s"}}}}}}`,
		clevis_step,
	)
	dfm_reply := handle_request(dfm_req)
	testing.expect(t, strings.contains(dfm_reply, `"isError":false`), dfm_reply)
	dfm_payload := tool_text_json(t, dfm_reply)
	testing.expect(t, tool_bool(dfm_payload, "ok"), "the u-clevis brep DFM report must be ok")
	testing.expect_value(t, int(tool_num(dfm_payload, "hole_count")), 2)
	testing.expect(t, math.abs(tool_num(dfm_payload, "min_hole_diam_mm") - 10.0) <= 1e-3,
		"the u-clevis smallest hole must be the 10 mm pin bore")
	testing.expect(t, math.abs(tool_num(dfm_payload, "max_hole_diam_mm") - 10.0) <= 1e-3,
		"the u-clevis largest hole must also be the 10 mm pin bore")
}

