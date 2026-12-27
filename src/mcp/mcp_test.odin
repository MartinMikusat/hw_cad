package mcp

import "core:encoding/json"
import "core:os"
import "core:strings"
import "core:testing"

// Role: Behavioural tests for the native stdio MCP server: handshake, tool inventory, and tool-call error paths.
// Wiring: Drives handle_request end-to-end with raw JSON-RPC lines; no subprocess or stdio needed.

STEP_FIXTURE :: "references/corpus/arris/tests/fixtures/blend/bicubic-top-box-edge-fillet/bicubic-top-box.step"
MISSING_STL  :: "references/corpus/mcp-does-not-exist.stl"
MISSING_STEP :: "references/corpus/mcp-does-not-exist.step"
PMI_FIXTURE  :: "references/corpus/nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp"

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

	names := [24]string{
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
	}
	for name in names {
		testing.expectf(t, strings.contains(list_reply, name), "tools/list must include tool %s", name)
	}
	testing.expect_value(t, strings.count(list_reply, `"name":"cad_`), len(names))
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
