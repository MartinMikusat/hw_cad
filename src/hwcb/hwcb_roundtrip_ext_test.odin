package hwcb

import "core:mem"
import "core:testing"
import ir "hwcad:ir"

// Zero-leak gate. Called from the outer @(test) proc after every helper and `defer` cleanup has
// unwound, so the snapshot describes a fully released allocation graph.
hre_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, leak in track.allocation_map {
		testing.expectf(t, false, "leaked allocation on hwcb roundtrip path: %v", leak)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v at %v on hwcb roundtrip path", entry.memory, entry.location)
	}
}

// Byte-exact slice equality; avoids pulling in another import for a four-line comparison.
hre_bytes_equal :: proc(a: []byte, b: []byte) -> bool {
	if len(a) != len(b) { return false }
	for i in 0..<len(a) {
		if a[i] != b[i] { return false }
	}
	return true
}

// Byte-exact string equality for the escaped-name roundtrip test.
hre_strings_equal :: proc(a: string, b: string) -> bool {
	if len(a) != len(b) { return false }
	for i in 0..<len(a) {
		if a[i] != b[i] { return false }
	}
	return true
}

// Builds a multi-feature document whose allocations all use `alloc`.
hre_build_doc :: proc(t: ^testing.T, alloc: mem.Allocator) -> ir.Document {
	doc: ir.Document
	ir.document_init(&doc, "multifeature_plate", ir.DEFAULT_TOLERANCE, alloc)

	_, p1 := ir.document_add_param_float(&doc, "stock_w", 80.0, 10.0, 200.0, "mm")
	testing.expect_value(t, p1.kind, ir.Error_Kind.None)
	_, p2 := ir.document_add_param_float(&doc, "corner_r", 5.0, 0.0, 50.0, "mm")
	testing.expect_value(t, p2.kind, ir.Error_Kind.None)
	_, p3 := ir.document_add_param_float(&doc, "hole_r_1", 3.2, 0.5, 20.0, "mm")
	testing.expect_value(t, p3.kind, ir.Error_Kind.None)

	pts := ir.document_add_pts_2d(&doc, {{0, 0}, {80, 0}, {80, 40}, {0, 40}})
	sk := ir.document_add_sketch(&doc, "profile", ir.PLANE_XY, true, {
		{local_id = 1, kind = .Line, pts = pts},
	})

	f_extrude := ir.document_add_feature(&doc, "base_plate", .Extrude, {4.0, 0, 0, 0, 0, 0}, nil, sk)
	f_transform := ir.document_add_feature(&doc, "shift_plate", .Transform, {2.5, 0, 0, 0, 0, 0}, []ir.Feature_Id{f_extrude})
	f_cylinder := ir.document_add_feature(&doc, "hole_1", .Cylinder, {3.2, 12.0, 0, 0, 0, 0})
	f_subtract := ir.document_add_feature(&doc, "cut_hole", .Boolean_Subtract, {0, 0, 0, 0, 0, 0}, []ir.Feature_Id{f_transform, f_cylinder})
	_ = ir.document_add_node(&doc, "plate_node", 0, f_subtract, ir.IDENTITY_MAT4, 0)

	return doc
}

// Decodes a malformed snapshot and requires a typed error without leaking or writing `out^`.
hre_expect_decode_error :: proc(t: ^testing.T, blob: []byte, alloc: mem.Allocator, label: string) {
	out: ir.Document
	err := decode(blob, &out, alloc)
	testing.expectf(t, err.kind != .None, "%s: decode must reject the malformed snapshot", label)
	if err.kind == .None {
		ir.document_destroy(&out)
		testing.expectf(t, false, "%s: malformed snapshot decoded as a valid document", label)
	}
	free_all(context.temp_allocator)
}

@(test)
test_hre_multifeature_roundtrip_exact :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		hre_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	src := hre_build_doc(t, alloc)
	defer ir.document_destroy(&src)

	blob := encode(&src, alloc)
	defer delete(blob, alloc)
	testing.expectf(t, len(blob) > HEADER_SIZE, "encoded snapshot must exceed the header size")

	dst: ir.Document
	dec_err := decode(blob, &dst, alloc)
	testing.expect_value(t, dec_err.kind, ir.Error_Kind.None)
	if dec_err.kind != .None {
		testing.expectf(t, false, "decode failed: %s", dec_err.message)
		free_all(context.temp_allocator)
		return
	}
	defer ir.document_destroy(&dst)

	testing.expect_value(t, dst.name, src.name)
	testing.expect_value(t, dst.name, "multifeature_plate")

	testing.expect_value(t, len(dst.params), len(src.params))
	testing.expect_value(t, len(dst.params), 3)
	if len(dst.params) == len(src.params) {
		for i in 0..<len(src.params) {
			testing.expect_value(t, dst.params[i].key, src.params[i].key)
			testing.expect_value(t, dst.params[i].kind, src.params[i].kind)
			testing.expect_value(t, dst.params[i].float_val, src.params[i].float_val)
			testing.expect_value(t, dst.params[i].min_val, src.params[i].min_val)
			testing.expect_value(t, dst.params[i].max_val, src.params[i].max_val)
			testing.expect_value(t, dst.params[i].unit, src.params[i].unit)
		}
	}
	if len(dst.params) == 3 {
		testing.expect_value(t, dst.params[0].key, "stock_w")
		testing.expect_value(t, dst.params[0].float_val, 80.0)
		testing.expect_value(t, dst.params[1].key, "corner_r")
		testing.expect_value(t, dst.params[1].float_val, 5.0)
		testing.expect_value(t, dst.params[2].key, "hole_r_1")
		testing.expect_value(t, dst.params[2].float_val, 3.2)
	}

	expected_kinds := [4]ir.Feature_Kind{.Extrude, .Transform, .Cylinder, .Boolean_Subtract}
	testing.expect_value(t, len(dst.features), len(src.features))
	testing.expect_value(t, len(dst.features), 4)
	if len(dst.features) == len(src.features) {
		for i in 0..<len(src.features) {
			testing.expect_value(t, dst.features[i].id, src.features[i].id)
			testing.expect_value(t, dst.features[i].label, src.features[i].label)
			testing.expect_value(t, dst.features[i].kind, src.features[i].kind)
			testing.expect_value(t, dst.features[i].params, src.features[i].params)
			testing.expect_value(t, dst.features[i].sketch, src.features[i].sketch)
			testing.expect_value(t, dst.features[i].ref_path, src.features[i].ref_path)
			testing.expect_value(t, dst.features[i].cache_key, src.features[i].cache_key)
			testing.expect_value(t, dst.features[i].deps, src.features[i].deps)
		}
	}
	if len(dst.features) == 4 {
		for i in 0..<4 {
			testing.expect_value(t, dst.features[i].kind, expected_kinds[i])
		}
	}

	testing.expect_value(t, len(dst.nodes), len(src.nodes))
	testing.expect_value(t, len(dst.nodes), 1)
	if len(dst.nodes) == 1 && len(src.nodes) == 1 {
		testing.expect_value(t, dst.nodes[0].id, src.nodes[0].id)
		testing.expect_value(t, dst.nodes[0].label, src.nodes[0].label)
		testing.expect_value(t, dst.nodes[0].parent, src.nodes[0].parent)
		testing.expect_value(t, dst.nodes[0].body_feature, src.nodes[0].body_feature)
		testing.expect_value(t, dst.nodes[0].transform, src.nodes[0].transform)
		testing.expect_value(t, dst.nodes[0].material_idx, src.nodes[0].material_idx)
	}
}

@(test)
test_hre_encoding_is_deterministic :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		hre_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	src := hre_build_doc(t, alloc)
	defer ir.document_destroy(&src)

	first := encode(&src, alloc)
	defer delete(first, alloc)
	second := encode(&src, alloc)
	defer delete(second, alloc)

	testing.expectf(t, len(first) > HEADER_SIZE, "encoded snapshot must exceed the header size")
	testing.expect_value(t, len(second), len(first))
	testing.expect(
		t,
		hre_bytes_equal(first, second),
		"encoding the same document twice must yield byte-identical slices",
	)
}

@(test)
test_hre_truncated_and_corrupt_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		hre_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	src := hre_build_doc(t, alloc)
	defer ir.document_destroy(&src)

	blob := encode(&src, alloc)
	defer delete(blob, alloc)
	testing.expectf(t, len(blob) > HEADER_SIZE, "encoded snapshot must exceed the header size")

	// Empty slice and a 4-byte slice are both shorter than the header.
	hre_expect_decode_error(t, []byte{}, alloc, "empty slice")
	if len(blob) >= 4 {
		hre_expect_decode_error(t, blob[:4], alloc, "4-byte prefix")
	}

	// Truncated in the middle of the payload.
	if len(blob) > HEADER_SIZE {
		cut := HEADER_SIZE + (len(blob) - HEADER_SIZE) / 2
		testing.expect(t, cut < len(blob), "mid-payload cut must be shorter than the snapshot")
		hre_expect_decode_error(t, blob[:cut], alloc, "truncated mid-payload")
	}

	// Flipped magic byte.
	blob[0] ~= 0xff
	hre_expect_decode_error(t, blob, alloc, "flipped magic byte")
	blob[0] ~= 0xff

	// Corrupted checksum header field.
	blob[16] ~= 0xff
	hre_expect_decode_error(t, blob, alloc, "corrupted checksum field")
	blob[16] ~= 0xff

	// Corrupted payload byte with the original checksum still in place.
	if len(blob) > HEADER_SIZE {
		blob[HEADER_SIZE] ~= 0x01
		hre_expect_decode_error(t, blob, alloc, "corrupted payload byte")
		blob[HEADER_SIZE] ~= 0x01
	}

	// Sanity: once restored, the pristine snapshot still decodes cleanly.
	dst: ir.Document
	err := decode(blob, &dst, alloc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind == .None {
		ir.document_destroy(&dst)
	} else {
		testing.expectf(t, false, "restored snapshot must decode: %s", err.message)
	}
	free_all(context.temp_allocator)
}

@(test)
test_hre_escaped_name_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		hre_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	doc_name := "bracket \"left\" \\ v2"
	labels := [4]string{
		"extrude \"web\" \\ 8 mm",
		"shift \"x\" \\ +2.5",
		"cylinder \"hole 1\" \\ r3.2",
		"cut \"hole 1\" \\ subtract",
	}
	node_label := "node \"plate\" \\ root"

	src: ir.Document
	ir.document_init(&src, doc_name, ir.DEFAULT_TOLERANCE, alloc)
	defer ir.document_destroy(&src)

	f_extrude := ir.document_add_feature(&src, labels[0], .Extrude, {4.0, 0, 0, 0, 0, 0})
	f_transform := ir.document_add_feature(&src, labels[1], .Transform, {2.5, 0, 0, 0, 0, 0}, []ir.Feature_Id{f_extrude})
	f_cylinder := ir.document_add_feature(&src, labels[2], .Cylinder, {3.2, 12.0, 0, 0, 0, 0})
	f_subtract := ir.document_add_feature(&src, labels[3], .Boolean_Subtract, {0, 0, 0, 0, 0, 0}, []ir.Feature_Id{f_transform, f_cylinder})
	_ = ir.document_add_node(&src, node_label, 0, f_subtract, ir.IDENTITY_MAT4, 0)

	blob := encode(&src, alloc)
	defer delete(blob, alloc)
	testing.expectf(t, len(blob) > HEADER_SIZE, "encoded snapshot must exceed the header size")

	dst: ir.Document
	dec_err := decode(blob, &dst, alloc)
	testing.expect_value(t, dec_err.kind, ir.Error_Kind.None)
	if dec_err.kind != .None {
		testing.expectf(t, false, "decode failed: %s", dec_err.message)
		free_all(context.temp_allocator)
		return
	}
	defer ir.document_destroy(&dst)

	testing.expect(
		t,
		hre_strings_equal(dst.name, doc_name),
		"document name must round-trip byte-for-byte",
	)
	testing.expect_value(t, dst.name, doc_name)

	testing.expect_value(t, len(dst.features), len(labels))
	if len(dst.features) == len(labels) {
		for i in 0..<len(labels) {
			testing.expectf(
				t,
				hre_strings_equal(dst.features[i].label, labels[i]),
				"feature %d label must round-trip byte-for-byte",
				i,
			)
			testing.expect_value(t, dst.features[i].label, labels[i])
		}
	}

	testing.expect_value(t, len(dst.nodes), 1)
	if len(dst.nodes) == 1 {
		testing.expect(
			t,
			hre_strings_equal(dst.nodes[0].label, node_label),
			"node label must round-trip byte-for-byte",
		)
		testing.expect_value(t, dst.nodes[0].label, node_label)
	}
	free_all(context.temp_allocator)
}
