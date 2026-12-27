package hwcb

import "core:encoding/endian"
import "core:testing"
import ir "hwcad:ir"

@(test)
test_hwcb_round_trip_and_checksum :: proc(t: ^testing.T) {
	src: ir.Document
	ir.document_init(&src, "dirigera_cleat")
	defer ir.document_destroy(&src)

	_, err := ir.document_add_param_float(&src, "cleat_length", 40.0, 20.0, 80.0, "mm")
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	mat := ir.document_add_material(&src, "pla_fdm", {0.92, 0.91, 0.89, 1.0}, 1240.0, "fdm")

	pts := ir.document_add_pts_2d(&src, {{0, 0}, {40, 0}, {40, 23.6}, {0, 23.6}})
	sk := ir.document_add_sketch(&src, "base_profile", ir.PLANE_XY, true, {
		{local_id = 1, kind = .Line, pts = pts},
	})
	f1 := ir.document_add_feature(&src, "base_plate", .Extrude, {4.0, 0, 0, 0, 0, 0}, nil, sk)
	e_cap := ir.derive_entity_id(f1, ir.ROLE_CAP_END, 0, 0)
	ir.document_record_provenance(&src, f1, .Created, .Face, e_cap, nil, ir.ROLE_CAP_END)
	_ = ir.document_add_node(&src, "wall_cleat", 0, f1, ir.IDENTITY_MAT4, mat)

	blob := encode(&src)
	defer delete(blob)

	dst: ir.Document
	dec_err := decode(blob, &dst)
	testing.expect_value(t, dec_err.kind, ir.Error_Kind.None)
	defer ir.document_destroy(&dst)

	testing.expect_value(t, dst.name, "dirigera_cleat")
	testing.expect_value(t, len(dst.params), 1)
	testing.expect_value(t, dst.params[0].float_val, 40.0)
	testing.expect_value(t, len(dst.sketches), 1)
	testing.expect_value(t, len(dst.features), 1)
	testing.expect_value(t, dst.features[0].id, f1)
	testing.expect_value(t, dst.features[0].cache_key, src.features[0].cache_key)
	testing.expect_value(t, len(dst.provenance), 1)
	testing.expect_value(t, dst.provenance[0].out_id, e_cap)
	testing.expect_value(t, len(dst.nodes), 1)
	testing.expect_value(t, dst.nodes[0].material_idx, mat)

	// Flip one payload byte and verify checksum catches corruption.
	blob[len(blob) - 1] ~= 0xFF
	bad: ir.Document
	bad_err := decode(blob, &bad)
	testing.expect_value(t, bad_err.kind, ir.Error_Kind.Checksum_Mismatch)
}

@(test)
test_hwcb_decode_malformed_param_kind_no_leak :: proc(t: ^testing.T) {
	src: ir.Document
	ir.document_init(&src, "bad_param")
	defer ir.document_destroy(&src)
	_, err := ir.document_add_param_float(&src, "width", 10.0)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)

	blob := encode(&src)
	defer delete(blob)

	// Locate payload bytes right after the 24-byte header:
	// doc name (4 + len), tolerance (32), n_params (4), param key (4 + len), param kind (1).
	// Corrupt param.kind to 99 (> Param_Kind.Color) and recompute checksum so decode frees partial key.
	hdr := HEADER_SIZE
	name_len := len("bad_param")
	kind_off := hdr + (4 + name_len) + 32 + 4 + (4 + len("width"))
	blob[kind_off] = 99
	payload := blob[hdr:]
	new_sum := ir.hash64_bytes(payload)
	endian.put_u64(blob[16:24], .Little, new_sum)

	dst: ir.Document
	dec_err := decode(blob, &dst)
	testing.expect_value(t, dec_err.kind, ir.Error_Kind.Parse_Failed)
}
