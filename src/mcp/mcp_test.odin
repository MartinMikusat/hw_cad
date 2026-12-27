package mcp

import "core:strings"
import "core:testing"

@(test)
test_mcp_initialize_list_and_call :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	init_reply := handle_request(`{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}`)
	testing.expect(t, strings.contains(init_reply, "hw_cad"), "initialize must report server name")
	testing.expect(t, strings.contains(init_reply, "protocolVersion"), "initialize must include protocolVersion")

	notif_reply := handle_request(`{"jsonrpc":"2.0","method":"notifications/initialized"}`)
	testing.expect_value(t, notif_reply, "")

	list_reply := handle_request(`{"jsonrpc":"2.0","id":2,"method":"tools/list"}`)
	testing.expect(t, strings.contains(list_reply, "cad_info"), "tools/list must include cad_info")
	testing.expect(t, strings.contains(list_reply, "cad_dfm"), "tools/list must include cad_dfm")
	testing.expect(t, strings.contains(list_reply, "cad_interference"), "tools/list must include cad_interference")
	testing.expect(t, strings.contains(list_reply, "cad_snapshot"), "tools/list must include cad_snapshot")

	info_reply := handle_request(`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"cad_info","arguments":{"path":"references/corpus/nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp"}}}`)
	testing.expect(t, strings.contains(info_reply, "AP242"), "cad_info call must report AP242")
	testing.expect(t, strings.contains(info_reply, "\"isError\":false"), "cad_info call must succeed")
}
