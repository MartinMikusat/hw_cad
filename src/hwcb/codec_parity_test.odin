package hwcb

import "core:encoding/endian"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"

// Role: Binary snapshot parity + adversarial tests for src/hwcb/codec.odin (encode/decode).
// Wiring: Owns its own `core:mem` Tracking_Allocator gates. Every helper (hcp_*) releases what it
//         allocates before returning, so the outer @(test) proc asserts the zero-leak snapshot only
//         AFTER the helper has fully unwound its `defer`s.
//
// The decode contract checks the header in a fixed order (magic -> version -> payload_len ->
// checksum) and then parses the payload with zero-trust length handling, so the guard tests assert
// the *specific* rejection instead of a generic "something failed".

// Column-major 4x4 (30 deg Z rotation + translation) proving node transforms survive verbatim.
HCP_TRANSFORM :: [16]f64{
	0.8660254037844387,
	0.4999999999999999,
	0.0,
	0.0,
	-0.4999999999999999,
	0.8660254037844387,
	0.0,
	0.0,
	0.0,
	0.0,
	1.0,
	0.0,
	10.5,
	3.25,
	-7.75,
	1.0,
}

// Bit positions flipped inside each sampled byte: low, middle, and 0x80 bit.
HCP_FLIP_BITS :: [3]uint{0, 3, 7}

// Zero-leak gate. Must be called from the outer @(test) proc AFTER the helper procs (which own all
// `defer` cleanups) have returned, so the snapshot describes a fully unwound allocation graph.
hcp_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	for _, leak in tracker.allocation_map {
		testing.expectf(t, false, "leaked allocation on decode/encode path: %v", leak)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// Appends a param of any kind (`ir` only exposes a float authoring helper) while cloning its strings
// with the document's own arena allocator, so `ir.document_destroy` frees exactly what was allocated.
hcp_add_param :: proc(doc: ^ir.Document, p: ir.Param, alloc: mem.Allocator) {
	q := p
	q.key = strings.clone(p.key, alloc)
	q.str_val = strings.clone(p.str_val, alloc)
	q.unit = strings.clone(p.unit, alloc)
	append(&doc.params, q)
}

// Rich fixture: every decodable block is populated at least once (params of all five kinds with
// bounds + units, expr bytecode, 2D points, sketch segs/ops, two sketches, feature deps, features
// covering Box/Cylinder/Boolean_Subtract/Fillet/Linear_Pattern, prov_in_ids, four provenance ops,
// two materials, and a three-node assembly with a non-identity transform).
hcp_build_rich_doc :: proc(t: ^testing.T, alloc: mem.Allocator) -> ir.Document {
	doc: ir.Document
	ir.document_init(
		&doc,
		"bracket_assembly_v2",
		ir.Tolerance_Config{
			linear_mm = 1e-5,
			angular_rad = 2.5e-7,
			chordal_mm = 0.02,
			polygon_scale_inv = 100_000,
		},
		alloc,
	)

	_, e_wall := ir.document_add_param_float(&doc, "wall", 2.4, 0.8, 6.0, "mm")
	testing.expect_value(t, e_wall.kind, ir.Error_Kind.None)
	_, e_hole := ir.document_add_param_float(&doc, "hole_d", 3.2, 0.1, 12.0, "mm")
	testing.expect_value(t, e_hole.kind, ir.Error_Kind.None)
	_, e_ratio := ir.document_add_param_float(&doc, "ratio", 0.75, 0.0, 1.0, "")
	testing.expect_value(t, e_ratio.kind, ir.Error_Kind.None)

	// Non-float kinds must round-trip their own payload slots (int/bool/string/color).
	hcp_add_param(
		&doc,
		ir.Param{
			key = "teeth",
			kind = .Int,
			float_val = 17.0,
			int_val = 17,
			min_val = 1.0,
			max_val = 200.0,
			unit = "count",
		},
		alloc,
	)
	hcp_add_param(
		&doc,
		ir.Param{
			key = "vented",
			kind = .Bool,
			bool_val = true,
			min_val = 0.0,
			max_val = 1.0,
			unit = "flag",
		},
		alloc,
	)
	hcp_add_param(
		&doc,
		ir.Param{
			key = "stamp_text",
			kind = .String,
			str_val = "LEFT-HAND",
			min_val = 0.0,
			max_val = 0.0,
			unit = "",
		},
		alloc,
	)
	hcp_add_param(
		&doc,
		ir.Param{
			key = "accent",
			kind = .Color,
			color_val = {0.1, 0.2, 0.3, 1.0},
			min_val = 0.0,
			max_val = 1.0,
			unit = "rgba",
		},
		alloc,
	)

	expr := ir.document_push_expr_ops(
		&doc,
		[]ir.Expr_Op{
			{kind = .Push_Param, param_id = 0},
			{kind = .Push_Lit, lit = 2.0},
			{kind = .Mul},
			{kind = .Push_Param, param_id = 1},
			{kind = .Add},
		},
	)
	testing.expect_value(t, expr.count, u32(5))

	ring := ir.document_add_pts_2d(&doc, [][2]f64{{0, 0}, {40, 0}, {40, 24}, {0, 24}})
	cut := ir.document_add_pts_2d(&doc, [][2]f64{{20, 12}, {30, 12}})

	sk_base := ir.document_add_sketch(
		&doc,
		"base_profile",
		ir.PLANE_XY,
		true,
		[]ir.Sketch_Seg{
			{local_id = 1, kind = .Line, pts = ring},
			{local_id = 2, kind = .Arc, pts = ring, params = {2.5, 0.0, 1.5707963, 0.0}},
		},
		[]ir.Sketch_Op{
			{kind = .Fillet_Vertex, target_id = 1, amount = 1.5, other_index = 0},
		},
	)
	sk_cut := ir.document_add_sketch(
		&doc,
		"cut_profile",
		ir.Plane_Ref{
			origin = {0, 0, 12},
			x_dir = {1, 0, 0},
			y_dir = {0, 0, 1},
			z_dir = {0, -1, 0},
			anchor = ir.Entity_Id(0xDEAD_BEEF_1234),
		},
		false,
		[]ir.Sketch_Seg{
			{local_id = 7, kind = .Spline, pts = cut, tangents = cut},
		},
	)

	f_box := ir.document_add_feature(&doc, "base_block", .Box, {40, 24, 6, 0, 0, 0}, nil, sk_base)
	f_cyl := ir.document_add_feature(&doc, "bore", .Cylinder, {3.2, 0, 12, 0, 0, 0}, nil, sk_cut)
	f_sub := ir.document_add_feature(
		&doc,
		"bore_cut",
		.Boolean_Subtract,
		{0, 0, 0, 0, 0, 0},
		[]ir.Feature_Id{f_box, f_cyl},
		ir.Sketch_Id(0),
	)
	f_fil := ir.document_add_feature(
		&doc,
		"edge_break",
		.Fillet,
		{1.2, 0, 0, 0, 0, 0},
		[]ir.Feature_Id{f_sub},
		ir.Sketch_Id(0),
	)
	f_pat := ir.document_add_feature(
		&doc,
		"bolt_row",
		.Linear_Pattern,
		{3, 0, 0, 12, 0, 0},
		[]ir.Feature_Id{f_fil},
		ir.Sketch_Id(0),
	)

	e_body := ir.derive_entity_id(f_box, ir.ROLE_BODY, 0, 0)
	e_cap := ir.derive_entity_id(f_box, ir.ROLE_CAP_END, 1, 0)
	e_cut := ir.derive_entity_id(f_sub, ir.ROLE_BOOLEAN_CUT, 0, 0)
	ir.document_record_provenance(&doc, f_box, .Created, .Body, e_body, nil, ir.ROLE_BODY)
	ir.document_record_provenance(
		&doc,
		f_box,
		.Modified,
		.Face,
		e_cap,
		[]ir.Entity_Id{e_body},
		ir.ROLE_CAP_END,
	)
	ir.document_record_provenance(
		&doc,
		f_sub,
		.Created,
		.Face,
		e_cut,
		[]ir.Entity_Id{e_cap},
		ir.ROLE_BOOLEAN_CUT,
	)
	// Deleted entries carry out_id == 0 by contract; they must survive the round-trip as-is.
	ir.document_record_provenance(
		&doc,
		f_sub,
		.Deleted,
		.Face,
		0,
		[]ir.Entity_Id{e_cut},
		ir.ROLE_CHAMFER_FACE,
	)

	m_pla := ir.document_add_material(&doc, "pla_matte", {0.91, 0.89, 0.86, 1.0}, 1240.0, "fdm")
	m_alu := ir.document_add_material(&doc, "alu_6061", {0.72, 0.74, 0.76, 1.0}, 2700.0, "cnc")

	_ = ir.document_add_node(&doc, "bracket_root", 0, ir.Feature_Id(0), ir.IDENTITY_MAT4, u32(0))
	_ = ir.document_add_node(&doc, "left_arm", 1, f_pat, HCP_TRANSFORM, m_alu)
	_ = ir.document_add_node(
		&doc,
		"right_arm",
		1,
		f_box,
		ir.IDENTITY_MAT4,
		m_pla,
		[3]f64{0, 0, 12.5},
	)

	return doc
}

// Field-for-field comparison of a decoded document against the authored one. Length mismatches are
// asserted first and each per-element loop is bounds-guarded so a short decode cannot panic.
hcp_expect_docs_equal :: proc(t: ^testing.T, want, got: ^ir.Document) {
	testing.expect_value(t, got.name, want.name)
	testing.expect_value(t, got.tolerance, want.tolerance)

	testing.expect_value(t, len(got.params), len(want.params))
	for p, i in want.params {
		if i >= len(got.params) {
			break
		}
		q := got.params[i]
		testing.expect_value(t, q.key, p.key)
		testing.expect_value(t, q.kind, p.kind)
		testing.expect_value(t, q.float_val, p.float_val)
		testing.expect_value(t, q.int_val, p.int_val)
		testing.expect_value(t, q.bool_val, p.bool_val)
		testing.expect_value(t, q.str_val, p.str_val)
		testing.expect_value(t, q.color_val, p.color_val)
		testing.expect_value(t, q.min_val, p.min_val)
		testing.expect_value(t, q.max_val, p.max_val)
		testing.expect_value(t, q.unit, p.unit)
	}

	testing.expect_value(t, len(got.expr_ops), len(want.expr_ops))
	for op, i in want.expr_ops {
		if i >= len(got.expr_ops) {
			break
		}
		testing.expect_value(t, got.expr_ops[i].kind, op.kind)
		testing.expect_value(t, got.expr_ops[i].lit, op.lit)
		testing.expect_value(t, got.expr_ops[i].param_id, op.param_id)
	}

	testing.expect_value(t, len(got.pts_2d), len(want.pts_2d))
	for pt, i in want.pts_2d {
		if i >= len(got.pts_2d) {
			break
		}
		testing.expect_value(t, got.pts_2d[i], pt)
	}

	testing.expect_value(t, len(got.sketch_segs), len(want.sketch_segs))
	for seg, i in want.sketch_segs {
		if i >= len(got.sketch_segs) {
			break
		}
		g := got.sketch_segs[i]
		testing.expect_value(t, g.local_id, seg.local_id)
		testing.expect_value(t, g.kind, seg.kind)
		testing.expect_value(t, g.pts.offset, seg.pts.offset)
		testing.expect_value(t, g.pts.count, seg.pts.count)
		testing.expect_value(t, g.tangents.offset, seg.tangents.offset)
		testing.expect_value(t, g.tangents.count, seg.tangents.count)
		testing.expect_value(t, g.params, seg.params)
	}

	testing.expect_value(t, len(got.sketch_ops), len(want.sketch_ops))
	for op, i in want.sketch_ops {
		if i >= len(got.sketch_ops) {
			break
		}
		g := got.sketch_ops[i]
		testing.expect_value(t, g.kind, op.kind)
		testing.expect_value(t, g.target_id, op.target_id)
		testing.expect_value(t, g.amount, op.amount)
		testing.expect_value(t, g.other_index, op.other_index)
	}

	testing.expect_value(t, len(got.sketches), len(want.sketches))
	for sk, i in want.sketches {
		if i >= len(got.sketches) {
			break
		}
		g := got.sketches[i]
		testing.expect_value(t, g.name, sk.name)
		testing.expect_value(t, g.plane.origin, sk.plane.origin)
		testing.expect_value(t, g.plane.x_dir, sk.plane.x_dir)
		testing.expect_value(t, g.plane.y_dir, sk.plane.y_dir)
		testing.expect_value(t, g.plane.z_dir, sk.plane.z_dir)
		testing.expect_value(t, g.plane.anchor, sk.plane.anchor)
		testing.expect_value(t, g.closed, sk.closed)
		testing.expect_value(t, g.segs.offset, sk.segs.offset)
		testing.expect_value(t, g.segs.count, sk.segs.count)
		testing.expect_value(t, g.ops.offset, sk.ops.offset)
		testing.expect_value(t, g.ops.count, sk.ops.count)
	}

	testing.expect_value(t, len(got.feature_deps), len(want.feature_deps))
	for dep, i in want.feature_deps {
		if i >= len(got.feature_deps) {
			break
		}
		testing.expect_value(t, got.feature_deps[i], dep)
	}

	testing.expect_value(t, len(got.features), len(want.features))
	for f, i in want.features {
		if i >= len(got.features) {
			break
		}
		g := got.features[i]
		testing.expect_value(t, g.id, f.id)
		testing.expect_value(t, g.label, f.label)
		testing.expect_value(t, g.kind, f.kind)
		testing.expect_value(t, g.deps.offset, f.deps.offset)
		testing.expect_value(t, g.deps.count, f.deps.count)
		testing.expect_value(t, g.params, f.params)
		testing.expect_value(t, g.sketch, f.sketch)
		testing.expect_value(t, g.ref_path, f.ref_path)
		testing.expect_value(t, g.cache_key, f.cache_key)
	}

	testing.expect_value(t, len(got.prov_in_ids), len(want.prov_in_ids))
	for id, i in want.prov_in_ids {
		if i >= len(got.prov_in_ids) {
			break
		}
		testing.expect_value(t, got.prov_in_ids[i], id)
	}

	testing.expect_value(t, len(got.provenance), len(want.provenance))
	for p, i in want.provenance {
		if i >= len(got.provenance) {
			break
		}
		g := got.provenance[i]
		testing.expect_value(t, g.feature_id, p.feature_id)
		testing.expect_value(t, g.op, p.op)
		testing.expect_value(t, g.kind, p.kind)
		testing.expect_value(t, g.out_id, p.out_id)
		testing.expect_value(t, g.in_ids.offset, p.in_ids.offset)
		testing.expect_value(t, g.in_ids.count, p.in_ids.count)
		testing.expect_value(t, g.role_tag, p.role_tag)
	}

	testing.expect_value(t, len(got.materials), len(want.materials))
	for m, i in want.materials {
		if i >= len(got.materials) {
			break
		}
		g := got.materials[i]
		testing.expect_value(t, g.key, m.key)
		testing.expect_value(t, g.color_rgba, m.color_rgba)
		testing.expect_value(t, g.density_kg_m3, m.density_kg_m3)
		testing.expect_value(t, g.process_hint, m.process_hint)
	}

	testing.expect_value(t, len(got.nodes), len(want.nodes))
	for n, i in want.nodes {
		if i >= len(got.nodes) {
			break
		}
		g := got.nodes[i]
		testing.expect_value(t, g.id, n.id)
		testing.expect_value(t, g.label, n.label)
		testing.expect_value(t, g.parent, n.parent)
		testing.expect_value(t, g.body_feature, n.body_feature)
		testing.expect_value(t, g.transform, n.transform)
		testing.expect_value(t, g.material_idx, n.material_idx)
		testing.expect_value(t, g.explode_vec, n.explode_vec)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Full-document encode -> decode parity, plus bit-exact re-encode determinism.
// ---------------------------------------------------------------------------------------------

@(test)
test_hwcb_full_document_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	hcp_check_full_roundtrip(t, mem.tracking_allocator(&tracker))

	hcp_expect_no_leaks(t, &tracker)
}

hcp_check_full_roundtrip :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	src := hcp_build_rich_doc(t, alloc)
	defer ir.document_destroy(&src)

	blob := encode(&src, alloc)
	defer delete(blob, alloc)
	testing.expectf(t, len(blob) > HEADER_SIZE, "encoded snapshot must exceed the header size")

	// Header layout: magic(4) version(4) payload_len(8) checksum(8).
	testing.expect_value(t, string(blob[0:4]), "HWCB")
	version, vok := endian.get_u32(blob[4:8], .Little)
	testing.expect(t, vok, "header version field must be readable")
	testing.expect_value(t, version, VERSION)
	payload_len, pok := endian.get_u64(blob[8:16], .Little)
	testing.expect(t, pok, "header payload_len field must be readable")
	testing.expect_value(t, payload_len, u64(len(blob) - HEADER_SIZE))
	sum, sok := endian.get_u64(blob[16:24], .Little)
	testing.expect(t, sok, "header checksum field must be readable")
	testing.expect_value(t, sum, ir.hash64_bytes(blob[HEADER_SIZE:]))

	dst: ir.Document
	dec_err := decode(blob, &dst, alloc)
	testing.expectf(
		t,
		dec_err.kind == .None,
		"decode of a self-produced snapshot must succeed: %s",
		dec_err.message,
	)
	if dec_err.kind != .None {
		return
	}
	defer ir.document_destroy(&dst)

	// Guard against a vacuous comparison: the fixture must actually populate every block.
	testing.expectf(t, len(dst.params) >= 7, "expected >= 7 params, got %d", len(dst.params))
	testing.expectf(t, len(dst.features) >= 5, "expected >= 5 features, got %d", len(dst.features))
	testing.expectf(t, len(dst.nodes) >= 3, "expected >= 3 nodes, got %d", len(dst.nodes))
	testing.expectf(t, len(dst.provenance) >= 4, "expected >= 4 provenance entries")

	hcp_expect_docs_equal(t, &src, &dst)

	// The codec is deterministic: re-encoding the decoded document must be bit-identical.
	again := encode(&dst, alloc)
	defer delete(again, alloc)
	testing.expect_value(t, len(again), len(blob))
	if len(again) != len(blob) {
		return
	}
	differed := false
	for i in 0..<len(blob) {
		if blob[i] != again[i] {
			differed = true
			testing.expectf(t, false, "re-encoded snapshot diverges at byte %d", i)
			break
		}
	}
	testing.expect(t, !differed, "re-encode of the decoded document must be bit-identical")
}

// ---------------------------------------------------------------------------------------------
// 2. Single-bit corruption is rejected everywhere in the file (header, mid payload, tail).
// ---------------------------------------------------------------------------------------------

@(test)
test_hwcb_bitflip_checksum_detection :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	hcp_check_bitflips(t, mem.tracking_allocator(&tracker))

	hcp_expect_no_leaks(t, &tracker)
}

// Flips one bit, decodes, restores the byte, and reports whether the mutation was rejected cleanly.
hcp_check_one_bitflip :: proc(
	t: ^testing.T,
	blob: []byte,
	off: int,
	bit: uint,
	alloc: mem.Allocator,
) -> bool {
	// decode() formats its error with context.temp_allocator; dropping that scratch area on every
	// iteration keeps the sweep allocation-flat without ever touching the tracked allocator.
	free_all(context.temp_allocator)

	mask := u8(1) << bit
	blob[off] ~= mask
	dst: ir.Document
	err := decode(blob, &dst, alloc)
	blob[off] ~= mask

	if err.kind == .None {
		ir.document_destroy(&dst)
		testing.expectf(t, false, "single-bit flip at byte %d bit %d was accepted", off, bit)
		return false
	}
	if len(err.message) == 0 {
		testing.expectf(t, false, "bit flip at byte %d bit %d rejected without a message", off, bit)
		return false
	}
	if len(dst.params) != 0 {
		testing.expectf(t, false, "bit flip at byte %d bit %d partially wrote out^", off, bit)
		return false
	}
	return true
}

hcp_check_bitflips :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := hcp_build_rich_doc(t, alloc)
	defer ir.document_destroy(&src)

	blob := encode(&src, alloc)
	defer delete(blob, alloc)

	// Local copy so the sweep iterates a value, not the file-scope constant.
	bits := HCP_FLIP_BITS

	// Sanity: the unmutated snapshot must decode, otherwise the sweep would prove nothing.
	pristine: ir.Document
	pristine_err := decode(blob, &pristine, alloc)
	testing.expectf(
		t,
		pristine_err.kind == .None,
		"baseline snapshot must decode: %s",
		pristine_err.message,
	)
	if pristine_err.kind != .None {
		return
	}
	ir.document_destroy(&pristine)

	checked := 0
	survived := 0

	// (a) Header bytes: magic, version, payload_len, checksum.
	for off in 0..<HEADER_SIZE {
		for bit in bits {
			checked += 1
			if !hcp_check_one_bitflip(t, blob, off, bit, alloc) {
				survived += 1
			}
		}
	}

	// (b) Middle payload: evenly strided sample across the authored blocks.
	tail_lo := len(blob) - 8
	stride := (tail_lo - HEADER_SIZE) / 96
	if stride < 1 {
		stride = 1
	}
	for off := HEADER_SIZE; off < tail_lo; off += stride {
		for bit in bits {
			checked += 1
			if !hcp_check_one_bitflip(t, blob, off, bit, alloc) {
				survived += 1
			}
		}
	}

	// (c) Tail bytes.
	for off in tail_lo..<len(blob) {
		for bit in bits {
			checked += 1
			if !hcp_check_one_bitflip(t, blob, off, bit, alloc) {
				survived += 1
			}
		}
	}

	testing.expectf(t, checked >= 100, "expected a broad sweep, only %d mutations ran", checked)
	testing.expectf(t, survived == 0, "%d of %d single-bit mutations survived decode", survived, checked)

	// Every mutation was restored, so the original bytes must still decode cleanly.
	restored: ir.Document
	restored_err := decode(blob, &restored, alloc)
	testing.expectf(
		t,
		restored_err.kind == .None,
		"restored snapshot must decode again: %s",
		restored_err.message,
	)
	if restored_err.kind == .None {
		ir.document_destroy(&restored)
	}
}

// ---------------------------------------------------------------------------------------------
// 3. Every truncated prefix fails cleanly (no panic, no partial out^, no leak).
// ---------------------------------------------------------------------------------------------

@(test)
test_hwcb_truncation_every_prefix_sample :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	hcp_check_truncation(t, mem.tracking_allocator(&tracker))

	hcp_expect_no_leaks(t, &tracker)
}

// Asserts one cut-down input is rejected with a typed, explained error and no partial output.
hcp_expect_truncated :: proc(
	t: ^testing.T,
	bytes: []byte,
	alloc: mem.Allocator,
	label: string,
) -> bool {
	free_all(context.temp_allocator)

	dst: ir.Document
	err := decode(bytes, &dst, alloc)
	if err.kind == .None {
		ir.document_destroy(&dst)
		testing.expectf(t, false, "%s (%d bytes) must be rejected", label, len(bytes))
		return false
	}
	// A cut-down buffer trips the length/checksum guards before parsing; both are typed rejections
	// that must carry an actionable message.
	testing.expectf(
		t,
		len(err.message) > 0,
		"%s (%d bytes) rejected (%v) without a message",
		label,
		len(bytes),
		err.kind,
	)
	if len(dst.params) != 0 {
		testing.expectf(t, false, "%s (%d bytes) partially wrote out^", label, len(bytes))
		return false
	}
	return true
}

hcp_check_truncation :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := hcp_build_rich_doc(t, alloc)
	defer ir.document_destroy(&src)

	blob := encode(&src, alloc)
	defer delete(blob, alloc)

	failures := 0
	cases := 0

	// Empty buffer.
	cases += 1
	if !hcp_expect_truncated(t, blob[:0], alloc, "empty buffer") {
		failures += 1
	}

	// 1 .. header_len-1 byte prefixes: never even a complete header.
	for n in 1..<HEADER_SIZE {
		cases += 1
		if !hcp_expect_truncated(t, blob[:n], alloc, "header prefix") {
			failures += 1
		}
	}

	// Exact header with no payload at all.
	cases += 1
	if !hcp_expect_truncated(t, blob[:HEADER_SIZE], alloc, "header only") {
		failures += 1
	}

	// Half length, one byte short, and a payload cut after the first block boundary.
	cases += 1
	if !hcp_expect_truncated(t, blob[:HEADER_SIZE + 1], alloc, "header + 1 payload byte") {
		failures += 1
	}
	cases += 1
	if !hcp_expect_truncated(t, blob[:len(blob) / 2], alloc, "half length") {
		failures += 1
	}
	cases += 1
	if !hcp_expect_truncated(t, blob[:len(blob) - 1], alloc, "len-1") {
		failures += 1
	}
	cases += 1
	if !hcp_expect_truncated(t, blob[:len(blob) - 8], alloc, "last 8 bytes cut") {
		failures += 1
	}

	testing.expectf(t, cases >= HEADER_SIZE + 3, "expected many truncation cases, ran %d", cases)
	testing.expectf(t, failures == 0, "%d of %d truncation cases were not rejected cleanly", failures, cases)

	// The untouched snapshot must still decode: truncation tests must not have mutated it.
	dst: ir.Document
	err := decode(blob, &dst, alloc)
	testing.expectf(t, err.kind == .None, "baseline snapshot must still decode: %s", err.message)
	if err.kind == .None {
		ir.document_destroy(&dst)
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Magic and version guards fire (and name the mismatch) even with a recomputed checksum.
// ---------------------------------------------------------------------------------------------

@(test)
test_hwcb_bad_magic_and_version_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	hcp_check_magic_and_version(t, mem.tracking_allocator(&tracker))

	hcp_expect_no_leaks(t, &tracker)
}

// Writes `v` into the header version field (checksum deliberately left stale) and asserts the decode
// names the version mismatch instead of falling through to the checksum or the payload parser.
hcp_expect_version_rejected :: proc(
	t: ^testing.T,
	blob: []byte,
	v: u32,
	alloc: mem.Allocator,
	label: string,
) {
	free_all(context.temp_allocator)

	endian.put_u32(blob[4:8], .Little, v)
	dst: ir.Document
	err := decode(blob, &dst, alloc)
	testing.expectf(t, err.kind == .Parse_Failed, "%s must be Parse_Failed", label)
	testing.expectf(
		t,
		strings.contains(err.message, "version"),
		"%s must name the version mismatch, got %q",
		label,
		err.message,
	)
	testing.expect_value(t, err.measured, f64(v))
	testing.expect_value(t, err.limit, f64(VERSION))
	testing.expectf(t, len(dst.params) == 0, "%s must not write out^", label)
}

hcp_check_magic_and_version :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	src := hcp_build_rich_doc(t, alloc)
	defer ir.document_destroy(&src)

	blob := encode(&src, alloc)
	defer delete(blob, alloc)

	// (a) Every magic byte, one at a time, plus a fully replaced magic word.
	for i in 0..<4 {
		original := blob[i]
		blob[i] = original ~ 0xFF
		dst: ir.Document
		err := decode(blob, &dst, alloc)
		blob[i] = original
		testing.expectf(t, err.kind == .Parse_Failed, "corrupt magic byte %d must be Parse_Failed", i)
		testing.expectf(
			t,
			strings.contains(err.message, "magic"),
			"corrupt magic byte %d must name the magic mismatch, got %q",
			i,
			err.message,
		)
		testing.expectf(t, len(dst.params) == 0, "corrupt magic byte %d must not write out^", i)
	}

	original_magic := [4]byte{blob[0], blob[1], blob[2], blob[3]}
	blob[0] = 'X'
	blob[1] = 'W'
	blob[2] = 'C'
	blob[3] = 'B'
	whole_dst: ir.Document
	whole_magic_err := decode(blob, &whole_dst, alloc)
	blob[0] = original_magic[0]
	blob[1] = original_magic[1]
	blob[2] = original_magic[2]
	blob[3] = original_magic[3]
	testing.expectf(
		t,
		whole_magic_err.kind == .Parse_Failed,
		"fully replaced magic must be rejected",
	)
	testing.expectf(
		t,
		strings.contains(whole_magic_err.message, "magic"),
		"fully replaced magic must name the mismatch, got %q",
		whole_magic_err.message,
	)

	// (b) Version bump without re-checksumming: the version guard runs before the checksum guard.
	hcp_expect_version_rejected(t, blob, VERSION + 1, alloc, "version+1")
	hcp_expect_version_rejected(t, blob, u32(0), alloc, "version 0")
	hcp_expect_version_rejected(t, blob, u32(0xDEAD_BEEF), alloc, "version 0xDEADBEEF")

	// (c) Hostile future version WITH a valid checksum must still be refused, never decoded.
	endian.put_u32(blob[4:8], .Little, u32(9999))
	endian.put_u64(blob[16:24], .Little, ir.hash64_bytes(blob[HEADER_SIZE:]))
	summed: ir.Document
	summed_err := decode(blob, &summed, alloc)
	testing.expectf(
		t,
		summed_err.kind == .Parse_Failed,
		"future version with a valid checksum must still be rejected",
	)
	testing.expectf(
		t,
		strings.contains(summed_err.message, "version"),
		"future version must name the version mismatch, got %q",
		summed_err.message,
	)

	// (d) Restore version + checksum and confirm the snapshot decodes again.
	endian.put_u32(blob[4:8], .Little, VERSION)
	endian.put_u64(blob[16:24], .Little, ir.hash64_bytes(blob[HEADER_SIZE:]))
	dst: ir.Document
	err := decode(blob, &dst, alloc)
	testing.expectf(t, err.kind == .None, "restored snapshot must decode: %s", err.message)
	if err.kind != .None {
		return
	}
	defer ir.document_destroy(&dst)
	testing.expect_value(t, dst.name, src.name)
	testing.expect_value(t, len(dst.features), len(src.features))
}
