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

	names := [18]string{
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
	}
	for name in names {
		testing.expectf(t, strings.contains(list_reply, name), "tools/list must include tool %s", name)
	}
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
