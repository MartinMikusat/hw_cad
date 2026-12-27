package mesh

import "core:encoding/json"
import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// Role: Differential/structural tests for the glTF 2.0 Binary exporter.
// Wiring: Validates container framing, JSON correctness (via core:encoding/json), accessor
//         bounds/counts, flat-vs-smooth normals, empty-mesh safety, and zero leaks.

@(private = "file")
le_u32 :: proc(b: []byte, off: int) -> u32 {
	return u32(b[off]) | (u32(b[off + 1]) << 8) | (u32(b[off + 2]) << 16) | (u32(b[off + 3]) << 24)
}

@(private = "file")
le_f32 :: proc(b: []byte, off: int) -> f32 {
	return transmute(f32)(le_u32(b, off))
}

@(private = "file")
json_number :: proc(v: json.Value) -> (f64, bool) {
	#partial switch x in v {
	case json.Float:
		return f64(x), true
	case json.Integer:
		return f64(x), true
	}
	return 0, false
}

@(private = "file")
glb_test_expect_vec3 :: proc(t: ^testing.T, obj: json.Object, key: string, want: [3]f32) -> bool {
	v, has := obj[key]
	if !testing.expect(t, has, "accessor must carry min and max") {
		return false
	}
	arr, is_arr := v.(json.Array)
	if !testing.expect(t, is_arr && len(arr) == 3, "accessor min/max must be a 3-vector") {
		return false
	}
	ok := true
	for i := 0; i < 3; i += 1 {
		got, num_ok := json_number(arr[i])
		if !testing.expect(t, num_ok, "accessor bound must be a number") {
			ok = false
			continue
		}
		if math.abs(got - f64(want[i])) > 1e-6 {
			ok = false
		}
	}
	testing.expect(t, ok, "accessor min/max must match the box bounds exactly")
	return ok
}

@(test)
test_glb_encode_box_container_json_and_bin :: proc(t: ^testing.T) {
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	buf := glb_encode(&m)
	defer delete(buf)

	if !testing.expect(t, len(buf) >= 20, "glb_encode must produce a container") {
		return
	}
	corners := m.tri_count * 3

	// ---- 12-byte header ----
	testing.expect_value(t, string(buf[0:4]), "glTF")
	testing.expect_value(t, le_u32(buf, 0), GLB_MAGIC)
	testing.expect_value(t, le_u32(buf, 4), GLB_VERSION)
	testing.expect_value(t, int(le_u32(buf, 8)), len(buf))
	testing.expect_value(t, len(buf) % 4, 0)

	// ---- Chunk 0: JSON ----
	json_len := int(le_u32(buf, 12))
	testing.expect_value(t, le_u32(buf, 16), GLB_CHUNK_JSON)
	testing.expect_value(t, json_len % 4, 0)
	if !testing.expect(t, 20 + json_len <= len(buf), "JSON chunk must fit in the container") {
		return
	}
	raw := string(buf[20:20 + json_len])
	body := strings.trim_space(raw)
	testing.expect(t, len(body) > 0, "JSON chunk must not be empty")
	for i := len(body); i < json_len; i += 1 {
		testing.expect_value(t, buf[20 + i], GLB_PAD_JSON)
	}

	defer free_all(context.temp_allocator)
	val, perr := json.parse_string(body, .JSON, true, context.temp_allocator)
	if !testing.expect(t, perr == .None, body) {
		return
	}
	root, is_obj := val.(json.Object)
	if !testing.expect(t, is_obj, "glTF document must be a JSON object") {
		return
	}

	asset_v, has_asset := root["asset"]
	asset, asset_ok := asset_v.(json.Object)
	testing.expect(t, has_asset && asset_ok, "glTF document must contain an asset object")
	if asset_ok {
		ver_v, has_ver := asset["version"]
		ver, ver_ok := ver_v.(json.String)
		testing.expect(t, has_ver && ver_ok, "asset.version must be a string")
		testing.expect_value(t, string(ver), "2.0")
	}

	scene_v, has_scene := root["scene"]
	scene, scene_ok := json_number(scene_v)
	testing.expect(t, has_scene && scene_ok && int(scene) == 0, "document must select scene 0")
	for key in ([6]string{"scenes", "nodes", "materials", "meshes", "buffers", "bufferViews"}) {
		_, has := root[key]
		testing.expect(t, has, "glTF document must declare every top level array")
	}

	// ---- accessors: exact min/max + count ----
	acc_v, has_acc := root["accessors"]
	acc_arr, acc_ok := acc_v.(json.Array)
	if !testing.expect(t, has_acc && acc_ok && len(acc_arr) == 3, "glb must declare 3 accessors") {
		return
	}
	pos_v := acc_arr[0]
	pos_acc, pos_ok := pos_v.(json.Object)
	if !testing.expect(t, pos_ok, "POSITION accessor must be an object") {
		return
	}
	cnt_v, has_cnt := pos_acc["count"]
	cnt, cnt_ok := json_number(cnt_v)
	testing.expect(t, has_cnt && cnt_ok, "POSITION accessor must carry a count")
	testing.expect_value(t, int(cnt), corners)
	testing.expect_value(t, corners, 36)
	glb_test_expect_vec3(t, pos_acc, "min", {0, 0, 0})
	glb_test_expect_vec3(t, pos_acc, "max", {10, 20, 30})

	typ_v, has_typ := pos_acc["type"]
	typ, typ_ok := typ_v.(json.String)
	testing.expect(t, has_typ && typ_ok, "POSITION accessor must declare a type")
	testing.expect_value(t, string(typ), "VEC3")

	nrm_v := acc_arr[1]
	nrm_acc, nrm_ok := nrm_v.(json.Object)
	if testing.expect(t, nrm_ok, "NORMAL accessor must be an object") {
		nrm_cnt, _ := json_number(nrm_acc["count"])
		testing.expect_value(t, int(nrm_cnt), corners)
	}
	idx_v := acc_arr[2]
	idx_acc, idx_ok := idx_v.(json.Object)
	if testing.expect(t, idx_ok, "INDICES accessor must be an object") {
		idx_cnt, _ := json_number(idx_acc["count"])
		testing.expect_value(t, int(idx_cnt), corners)
		idx_comp, _ := json_number(idx_acc["componentType"])
		testing.expect_value(t, int(idx_comp), GLB_COMPONENT_U32)
	}

	// ---- Chunk 1: BIN\0 ----
	bin_hdr := 20 + json_len
	if !testing.expect(t, bin_hdr + 8 <= len(buf), "BIN chunk header must fit") {
		return
	}
	bin_len := int(le_u32(buf, bin_hdr))
	testing.expect_value(t, le_u32(buf, bin_hdr + 4), GLB_CHUNK_BIN)
	testing.expect_value(t, string(buf[bin_hdr + 4:bin_hdr + 8]), "BIN\x00")
	testing.expect_value(t, bin_len % 4, 0)
	testing.expect_value(t, bin_len, corners * 12 + corners * 12 + corners * 4)
	testing.expect_value(t, bin_hdr + 8 + bin_len, len(buf))

	// The three bufferViews must tile the BIN chunk exactly, 4-byte aligned each.
	bv_v, has_bv := root["bufferViews"]
	bv_arr, bv_ok := bv_v.(json.Array)
	if !testing.expect(t, has_bv && bv_ok && len(bv_arr) == 3, "glb must declare 3 bufferViews") {
		return
	}
	total_bv := 0
	for v in bv_arr {
		bvo, ok := v.(json.Object)
		if !testing.expect(t, ok, "bufferView must be an object") {
			return
		}
		blen, num_ok := json_number(bvo["byteLength"])
		if !testing.expect(t, num_ok, "bufferView must carry byteLength") {
			return
		}
		testing.expect_value(t, int(blen) % 4, 0)
		total_bv += int(blen)
	}
	testing.expect_value(t, total_bv, bin_len)

	buf_v, has_buf := root["buffers"]
	buf_arr, buf_ok := buf_v.(json.Array)
	if testing.expect(t, has_buf && buf_ok && len(buf_arr) == 1, "glb must declare 1 buffer") {
		b0_v := buf_arr[0]
		if b0, b0_ok := b0_v.(json.Object); b0_ok {
			blen, _ := json_number(b0["byteLength"])
			testing.expect_value(t, int(blen), bin_len)
		}
	}
}

@(test)
test_glb_flat_normals_match_face_normals :: proc(t: ^testing.T) {
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	buf := glb_encode(&m, "hw_cad_flat", {0.5, 0.5, 0.5, 1.0}, false)
	defer delete(buf)
	if !testing.expect(t, len(buf) > 0, "flat encode must produce bytes") {
		return
	}

	corners := m.tri_count * 3
	bin_base := 20 + int(le_u32(buf, 12)) + 8
	nrm_base := bin_base + corners * 12
	if !testing.expect(t, nrm_base + corners * 12 <= len(buf), "flat normals must fit in BIN") {
		return
	}
	for c := 0; c < corners; c += 1 {
		tri := c / 3
		off := nrm_base + c * 12
		dx := math.abs(f64(le_f32(buf, off + 0)) - f64(m.nx[tri]))
		dy := math.abs(f64(le_f32(buf, off + 4)) - f64(m.ny[tri]))
		dz := math.abs(f64(le_f32(buf, off + 8)) - f64(m.nz[tri]))
		if dx > 1e-5 || dy > 1e-5 || dz > 1e-5 {
			testing.expect(t, false, "flat mode must emit the face normal per corner")
			return
		}
	}
	// INDICES must be the trivial 0 .. corners-1 ramp.
	idx_base := bin_base + corners * 24
	for c := 0; c < corners; c += 1 {
		if int(le_u32(buf, idx_base + c * 4)) != c {
			testing.expect(t, false, "INDICES accessor must be the 0..corners-1 ramp")
			return
		}
	}
	testing.expect(t, true, "flat normals and index ramp verified")
}

@(test)
test_glb_encode_empty_mesh_is_safe :: proc(t: ^testing.T) {
	empty: Tri_Mesh
	buf := glb_encode(&empty)
	testing.expect_value(t, len(buf), 0)
	testing.expect(t, buf == nil, "an empty mesh must yield a nil buffer, not a partial header")

	nil_mesh: ^Tri_Mesh = nil
	buf2 := glb_encode(nil_mesh)
	testing.expect_value(t, len(buf2), 0)

	// Inconsistent mesh (tri_count claims triangles but idx is missing) must not panic.
	broken := Tri_Mesh {
		vx        = []f32{0, 1, 0},
		vy        = []f32{0, 0, 1},
		vz        = []f32{0, 0, 0},
		tri_count = 1,
	}
	buf3 := glb_encode(&broken)
	testing.expect_value(t, len(buf3), 0)
}

@(test)
test_glb_encode_rejects_non_finite_and_escapes_name :: proc(t: ^testing.T) {
	// Hand-built IEEE-754 payloads keep the test independent of math constant naming.
	nan := transmute(f32)(u32(0x7FC00000))
	pos_inf := transmute(f32)(u32(0x7F800000))

	// 1. Non-finite vertex coordinates must be rejected up front: nil, never a bad container.
	for bad in ([2]f32{nan, pos_inf}) {
		m := make_box_mesh(f32(10), f32(20), f32(30))
		m.vx[0] = bad
		buf := glb_encode(&m)
		testing.expect(t, buf == nil, "non-finite vertex coordinate must yield a nil buffer")
		testing.expect_value(t, len(buf), 0)
		mesh_destroy(&m)
	}

	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	// 2. Non-finite baseColorFactor components fall back to the finite default: the emitted
	//    JSON must stay strict-JSON parseable (no bare NaN/Inf literals).
	cbuf := glb_encode(&m, "hw_cad_color", {nan, pos_inf, 0.5, 1.0})
	defer delete(cbuf)
	if !testing.expect(t, len(cbuf) > 0, "non-finite base_color must still export") {
		return
	}
	cjson_len := int(le_u32(cbuf, 12))
	cbody := strings.trim_space(string(cbuf[20:20 + cjson_len]))
	for needle in ([2]string{"NaN", "Inf"}) {
		if strings.contains(cbody, needle) {
			testing.expect(t, false, "glTF JSON must never contain NaN/Inf literals")
			return
		}
	}
	if _, cerr := json.parse_string(cbody, .JSON, true, context.temp_allocator); !testing.expect(t, cerr == .None, cbody) {
		return
	}

	// 3. JSON special characters in the name must be escaped so the document stays valid and
	//    the name round-trips byte-for-byte.
	tricky := "a\"b\\c\nd\te\x01f"
	ebuf := glb_encode(&m, tricky, {0.5, 0.5, 0.5, 1.0}, false)
	defer delete(ebuf)
	if !testing.expect(t, len(ebuf) > 0, "special-character name must encode") {
		return
	}
	ejson_len := int(le_u32(ebuf, 12))
	ebody := strings.trim_space(string(ebuf[20:20 + ejson_len]))
	for needle in ([4]string{"\\\"", "\\\\", "\\n", "\\u0001"}) {
		if !testing.expect(t, strings.contains(ebody, needle), "name must escape JSON special characters") {
			return
		}
	}
	val, perr := json.parse_string(ebody, .JSON, true, context.temp_allocator)
	if !testing.expect(t, perr == .None, ebody) {
		return
	}
	root, root_ok := val.(json.Object)
	if !testing.expect(t, root_ok, "escaped glTF document must be a JSON object") {
		return
	}
	nodes_v, has_nodes := root["nodes"]
	nodes, nodes_ok := nodes_v.(json.Array)
	if !testing.expect(t, has_nodes && nodes_ok && len(nodes) == 1, "document must declare one node") {
		return
	}
	node_v := nodes[0]
	node, node_ok := node_v.(json.Object)
	if !testing.expect(t, node_ok, "node must be an object") {
		return
	}
	name_v, has_name := node["name"]
	name_str, name_ok := name_v.(json.String)
	if !testing.expect(t, has_name && name_ok, "node must carry a string name") {
		return
	}
	testing.expect_value(t, string(name_str), tricky)
}

@(test)
test_glb_encode_no_leaks :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	smooth_buf := glb_encode(&src, "hw_cad_mesh", {0.72, 0.71, 0.68, 1.0}, true, 45.0, alloc)
	testing.expect(t, len(smooth_buf) > 0, "tracked smooth encode must succeed")
	delete(smooth_buf, alloc)

	flat_buf := glb_encode(&src, "hw_cad_mesh", {0.72, 0.71, 0.68, 1.0}, false, 45.0, alloc)
	testing.expect(t, len(flat_buf) > 0, "tracked flat encode must succeed")
	delete(flat_buf, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
