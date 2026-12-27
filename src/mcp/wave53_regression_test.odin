package mcp

import "core:strings"
import "core:testing"

@(test)
test_wave53_dfm_matrix_and_v2_reject_unknown_resin :: proc(t: ^testing.T) {
	r1 := handle_request(`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"cad_dfm_matrix","arguments":{"path":"nonexistent.stl","resin":"unobtanium"}}}`)
	testing.expect(t, strings.contains(r1, `"isError":true`), "cad_dfm_matrix rejects unknown resin")
	testing.expect(t, strings.contains(r1, "unknown resin"), "error names unknown resin")

	r2 := handle_request(`{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"cad_dfm_v2","arguments":{"path":"nonexistent.stl","process":"molding","resin":"unobtanium"}}}`)
	testing.expect(t, strings.contains(r2, `"isError":true`), "cad_dfm_v2 rejects unknown resin")
	testing.expect(t, strings.contains(r2, "unknown resin"), "error names unknown resin")
}

@(test)
test_wave53_export_mech_step_face_count_ignores_part_name :: proc(t: ^testing.T) {
	// A tube has 4 faces; naming it "ADVANCED_FACE" must not inflate advanced_face_count.
	r := handle_request(`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"cad_export_mech_step","arguments":{"shape":"tube","name":"ADVANCED_FACE","outer_r":10,"inner_r":6,"h":20}}}`)
	testing.expect(t, strings.contains(r, `"isError":false`), "tube export succeeds")
	testing.expect(t, strings.contains(r, `\"advanced_face_count\":4`), "advanced_face_count uses len(solid.faces), not text scan")
}
