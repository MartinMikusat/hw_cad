package hwcb

import "core:encoding/endian"
import "core:fmt"
import "core:strings"
import ir "hwcad:ir"

// Role: Flat binary snapshot codec (.hwcb) for instant cold load and zero-JSON IPC.
// Wiring: Encodes/decodes ir.Document with magic header, version, and deterministic 64-bit checksum.

MAGIC :: [4]byte{'H', 'W', 'C', 'B'}
VERSION :: u32(1)
HEADER_SIZE :: 4 + 4 + 8 + 8 // magic(4) + version(4) + payload_len(8) + checksum(8)

Writer :: struct {
	buf: [dynamic]byte,
}

Reader :: struct {
	data: []byte,
	pos:  int,
}

write_u8 :: proc(w: ^Writer, v: u8) { append(&w.buf, v) }
write_bool :: proc(w: ^Writer, v: bool) { append(&w.buf, 1 if v else 0) }

write_u16 :: proc(w: ^Writer, v: u16) {
	b: [2]byte
	endian.put_u16(b[:], .Little, v)
	append(&w.buf, ..b[:])
}

write_u32 :: proc(w: ^Writer, v: u32) {
	b: [4]byte
	endian.put_u32(b[:], .Little, v)
	append(&w.buf, ..b[:])
}

write_u64 :: proc(w: ^Writer, v: u64) {
	b: [8]byte
	endian.put_u64(b[:], .Little, v)
	append(&w.buf, ..b[:])
}

write_i64 :: proc(w: ^Writer, v: i64) { write_u64(w, u64(v)) }
write_f32 :: proc(w: ^Writer, v: f32) { write_u32(w, transmute(u32)v) }
write_f64 :: proc(w: ^Writer, v: f64) { write_u64(w, transmute(u64)v) }

write_string :: proc(w: ^Writer, s: string) {
	write_u32(w, u32(len(s)))
	if len(s) > 0 {
		append(&w.buf, ..transmute([]byte)s)
	}
}

write_span :: proc(w: ^Writer, sp: ir.Span_U32) {
	write_u32(w, sp.offset)
	write_u32(w, sp.count)
}

read_u8 :: proc(r: ^Reader) -> (u8, bool) {
	if r.pos + 1 > len(r.data) { return 0, false }
	v := r.data[r.pos]
	r.pos += 1
	return v, true
}

read_bool :: proc(r: ^Reader) -> (bool, bool) {
	v, ok := read_u8(r)
	if !ok || v > 1 { return false, false }
	return v == 1, true
}

read_u16 :: proc(r: ^Reader) -> (u16, bool) {
	if r.pos + 2 > len(r.data) { return 0, false }
	v, ok := endian.get_u16(r.data[r.pos:r.pos + 2], .Little)
	if !ok { return 0, false }
	r.pos += 2
	return v, true
}

read_u32 :: proc(r: ^Reader) -> (u32, bool) {
	if r.pos + 4 > len(r.data) { return 0, false }
	v, ok := endian.get_u32(r.data[r.pos:r.pos + 4], .Little)
	if !ok { return 0, false }
	r.pos += 4
	return v, true
}

read_u64 :: proc(r: ^Reader) -> (u64, bool) {
	if r.pos + 8 > len(r.data) { return 0, false }
	v, ok := endian.get_u64(r.data[r.pos:r.pos + 8], .Little)
	if !ok { return 0, false }
	r.pos += 8
	return v, true
}

read_i64 :: proc(r: ^Reader) -> (i64, bool) {
	v, ok := read_u64(r)
	return i64(v), ok
}

read_f32 :: proc(r: ^Reader) -> (f32, bool) {
	v, ok := read_u32(r)
	return transmute(f32)v, ok
}

read_f64 :: proc(r: ^Reader) -> (f64, bool) {
	v, ok := read_u64(r)
	return transmute(f64)v, ok
}

read_string :: proc(r: ^Reader, allocator := context.allocator) -> (string, bool) {
	n, ok := read_u32(r)
	if !ok || u64(r.pos) + u64(n) > u64(len(r.data)) { return "", false }
	if n == 0 {
		return "", true
	}
	s := strings.clone(string(r.data[r.pos:r.pos + int(n)]), allocator)
	r.pos += int(n)
	return s, true
}

read_span :: proc(r: ^Reader) -> (ir.Span_U32, bool) {
	off, ok1 := read_u32(r)
	cnt, ok2 := read_u32(r)
	return ir.Span_U32{offset = off, count = cnt}, ok1 && ok2
}

// Encodes doc into a contiguous little-endian byte slice owned by allocator.
encode :: proc(doc: ^ir.Document, allocator := context.allocator) -> []byte {
	w := Writer{buf = make([dynamic]byte, 0, 256, allocator)}
	// Reserve header
	for _ in 0..<HEADER_SIZE {
		append(&w.buf, 0)
	}

	write_string(&w, doc.name)
	write_f64(&w, doc.tolerance.linear_mm)
	write_f64(&w, doc.tolerance.angular_rad)
	write_f64(&w, doc.tolerance.chordal_mm)
	write_i64(&w, doc.tolerance.polygon_scale_inv)

	write_u32(&w, u32(len(doc.params)))
	for p in doc.params {
		write_string(&w, p.key)
		write_u8(&w, u8(p.kind))
		write_f64(&w, p.float_val)
		write_i64(&w, p.int_val)
		write_bool(&w, p.bool_val)
		write_string(&w, p.str_val)
		for c in p.color_val { write_f32(&w, c) }
		write_f64(&w, p.min_val)
		write_f64(&w, p.max_val)
		write_string(&w, p.unit)
	}

	write_u32(&w, u32(len(doc.expr_ops)))
	for op in doc.expr_ops {
		write_u8(&w, u8(op.kind))
		write_f64(&w, op.lit)
		write_u32(&w, u32(op.param_id))
	}

	write_u32(&w, u32(len(doc.pts_2d)))
	for pt in doc.pts_2d {
		write_f64(&w, pt[0])
		write_f64(&w, pt[1])
	}

	write_u32(&w, u32(len(doc.sketch_segs)))
	for seg in doc.sketch_segs {
		write_u32(&w, seg.local_id)
		write_u8(&w, u8(seg.kind))
		write_span(&w, seg.pts)
		write_span(&w, seg.tangents)
		for v in seg.params { write_f64(&w, v) }
	}

	write_u32(&w, u32(len(doc.sketch_ops)))
	for op in doc.sketch_ops {
		write_u8(&w, u8(op.kind))
		write_u32(&w, op.target_id)
		write_f64(&w, op.amount)
		write_u32(&w, op.other_index)
	}

	write_u32(&w, u32(len(doc.sketches)))
	for sk in doc.sketches {
		write_string(&w, sk.name)
		for v in sk.plane.origin { write_f64(&w, v) }
		for v in sk.plane.x_dir { write_f64(&w, v) }
		for v in sk.plane.y_dir { write_f64(&w, v) }
		for v in sk.plane.z_dir { write_f64(&w, v) }
		write_u64(&w, u64(sk.plane.anchor))
		write_bool(&w, sk.closed)
		write_span(&w, sk.segs)
		write_span(&w, sk.ops)
	}

	write_u32(&w, u32(len(doc.feature_deps)))
	for d in doc.feature_deps { write_u64(&w, u64(d)) }

	write_u32(&w, u32(len(doc.features)))
	for f in doc.features {
		write_u64(&w, u64(f.id))
		write_string(&w, f.label)
		write_u8(&w, u8(f.kind))
		write_span(&w, f.deps)
		for v in f.params { write_f64(&w, v) }
		write_u32(&w, u32(f.sketch))
		write_string(&w, f.ref_path)
		write_u64(&w, f.cache_key)
	}

	write_u32(&w, u32(len(doc.prov_in_ids)))
	for id in doc.prov_in_ids { write_u64(&w, u64(id)) }

	write_u32(&w, u32(len(doc.provenance)))
	for p in doc.provenance {
		write_u64(&w, u64(p.feature_id))
		write_u8(&w, u8(p.op))
		write_u8(&w, u8(p.kind))
		write_u64(&w, u64(p.out_id))
		write_span(&w, p.in_ids)
		write_u16(&w, p.role_tag)
	}

	write_u32(&w, u32(len(doc.materials)))
	for m in doc.materials {
		write_string(&w, m.key)
		for c in m.color_rgba { write_f32(&w, c) }
		write_f64(&w, m.density_kg_m3)
		write_string(&w, m.process_hint)
	}

	write_u32(&w, u32(len(doc.nodes)))
	for n in doc.nodes {
		write_u64(&w, u64(n.id))
		write_string(&w, n.label)
		write_u32(&w, n.parent)
		write_u64(&w, u64(n.body_feature))
		for v in n.transform { write_f64(&w, v) }
		write_u32(&w, n.material_idx)
		for v in n.explode_vec { write_f64(&w, v) }
	}

	payload := w.buf[HEADER_SIZE:]
	checksum := ir.hash64_bytes(payload)
	magic := MAGIC
	copy(w.buf[0:4], magic[:])
	endian.put_u32(w.buf[4:8], .Little, VERSION)
	endian.put_u64(w.buf[8:16], .Little, u64(len(payload)))
	endian.put_u64(w.buf[16:24], .Little, checksum)
	return w.buf[:]
}

decode :: proc(bytes: []byte, out: ^ir.Document, allocator := context.allocator) -> ir.Eval_Error {
	if len(bytes) < HEADER_SIZE {
		return ir.Eval_Error{kind = .Parse_Failed, message = "hwcb buffer shorter than header"}
	}
	if bytes[0] != MAGIC[0] || bytes[1] != MAGIC[1] || bytes[2] != MAGIC[2] || bytes[3] != MAGIC[3] {
		return ir.Eval_Error{kind = .Parse_Failed, message = "invalid hwcb magic bytes"}
	}
	ver, _ := endian.get_u32(bytes[4:8], .Little)
	if ver != VERSION {
		return ir.Eval_Error{
			kind     = .Parse_Failed,
			measured = f64(ver),
			limit    = f64(VERSION),
			message  = fmt.tprintf("unsupported hwcb version %d (expected %d)", ver, VERSION),
		}
	}
	payload_len, _ := endian.get_u64(bytes[8:16], .Little)
	expected_sum, _ := endian.get_u64(bytes[16:24], .Little)
	if payload_len != u64(len(bytes) - HEADER_SIZE) {
		return ir.Eval_Error{kind = .Parse_Failed, message = "hwcb payload length mismatch"}
	}
	payload := bytes[HEADER_SIZE:]
	got_sum := ir.hash64_bytes(payload)
	if got_sum != expected_sum {
		return ir.Eval_Error{
			kind    = .Checksum_Mismatch,
			message = fmt.tprintf("hwcb checksum mismatch (expected 0x%x, got 0x%x)", expected_sum, got_sum),
		}
	}

	r := Reader{data = payload}
	name, ok := read_string(&r, allocator)
	if !ok { return ir.Eval_Error{kind = .Parse_Failed, message = "truncated document name"} }

	doc: ir.Document
	ir.document_init(&doc, name, ir.DEFAULT_TOLERANCE, allocator)
	delete(name, allocator)

	fail :: proc(doc: ^ir.Document, msg: string) -> ir.Eval_Error {
		ir.document_destroy(doc)
		return ir.Eval_Error{kind = .Parse_Failed, message = msg}
	}

	ok1, ok2, ok3, ok4: bool
	doc.tolerance.linear_mm, ok1 = read_f64(&r)
	doc.tolerance.angular_rad, ok2 = read_f64(&r)
	doc.tolerance.chordal_mm, ok3 = read_f64(&r)
	doc.tolerance.polygon_scale_inv, ok4 = read_i64(&r)
	if !(ok1 && ok2 && ok3 && ok4) { return fail(&doc, "truncated tolerance config") }

	n_params, ok_n := read_u32(&r)
	if !ok_n { return fail(&doc, "truncated params count") }
	for _ in 0..<n_params {
		append(&doc.params, ir.Param{})
		p := &doc.params[len(doc.params) - 1]
		p.key, ok = read_string(&r, allocator); if !ok { return fail(&doc, "truncated param key") }
		kv, okk := read_u8(&r); if !okk || kv > u8(ir.Param_Kind.Color) { return fail(&doc, "invalid param kind") }
		p.kind = ir.Param_Kind(kv)
		p.float_val, ok1 = read_f64(&r)
		p.int_val, ok2 = read_i64(&r)
		p.bool_val, ok3 = read_bool(&r)
		p.str_val, ok4 = read_string(&r, allocator)
		if !(ok1 && ok2 && ok3 && ok4) { return fail(&doc, "truncated param value") }
		for &c in p.color_val {
			c, ok = read_f32(&r); if !ok { return fail(&doc, "truncated param color") }
		}
		p.min_val, ok1 = read_f64(&r)
		p.max_val, ok2 = read_f64(&r)
		p.unit, ok3 = read_string(&r, allocator)
		if !(ok1 && ok2 && ok3) { return fail(&doc, "truncated param bounds") }
	}

	n_expr, ok_e := read_u32(&r)
	if !ok_e { return fail(&doc, "truncated expr count") }
	for _ in 0..<n_expr {
		op: ir.Expr_Op
		kv, okk := read_u8(&r); if !okk || kv > u8(ir.Expr_Op_Kind.Tan) { return fail(&doc, "invalid expr op") }
		op.kind = ir.Expr_Op_Kind(kv)
		op.lit, ok1 = read_f64(&r)
		pid, okp := read_u32(&r)
		if !(ok1 && okp) { return fail(&doc, "truncated expr op") }
		op.param_id = ir.Param_Id(pid)
		append(&doc.expr_ops, op)
	}

	n_pts, ok_pt := read_u32(&r)
	if !ok_pt { return fail(&doc, "truncated pts_2d count") }
	for _ in 0..<n_pts {
		x, okx := read_f64(&r)
		y, oky := read_f64(&r)
		if !(okx && oky) { return fail(&doc, "truncated pt_2d") }
		append(&doc.pts_2d, [2]f64{x, y})
	}

	n_segs, ok_sg := read_u32(&r)
	if !ok_sg { return fail(&doc, "truncated sketch_segs count") }
	for _ in 0..<n_segs {
		seg: ir.Sketch_Seg
		seg.local_id, ok1 = read_u32(&r)
		kv, okk := read_u8(&r); if !okk || kv > u8(ir.Sketch_Seg_Kind.Spline) { return fail(&doc, "invalid seg kind") }
		seg.kind = ir.Sketch_Seg_Kind(kv)
		seg.pts, ok2 = read_span(&r)
		seg.tangents, ok3 = read_span(&r)
		if !(ok1 && ok2 && ok3) { return fail(&doc, "truncated sketch seg") }
		for &v in seg.params {
			v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated seg params") }
		}
		append(&doc.sketch_segs, seg)
	}

	n_sops, ok_so := read_u32(&r)
	if !ok_so { return fail(&doc, "truncated sketch_ops count") }
	for _ in 0..<n_sops {
		op: ir.Sketch_Op
		kv, okk := read_u8(&r); if !okk || kv > u8(ir.Sketch_Op_Kind.Offset_2D) { return fail(&doc, "invalid sketch op") }
		op.kind = ir.Sketch_Op_Kind(kv)
		op.target_id, ok1 = read_u32(&r)
		op.amount, ok2 = read_f64(&r)
		op.other_index, ok3 = read_u32(&r)
		if !(ok1 && ok2 && ok3) { return fail(&doc, "truncated sketch op") }
		append(&doc.sketch_ops, op)
	}

	n_sk, ok_sk := read_u32(&r)
	if !ok_sk { return fail(&doc, "truncated sketches count") }
	for _ in 0..<n_sk {
		append(&doc.sketches, ir.Sketch{})
		sk := &doc.sketches[len(doc.sketches) - 1]
		sk.name, ok = read_string(&r, allocator); if !ok { return fail(&doc, "truncated sketch name") }
		for &v in sk.plane.origin { v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated plane origin") } }
		for &v in sk.plane.x_dir { v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated plane x") } }
		for &v in sk.plane.y_dir { v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated plane y") } }
		for &v in sk.plane.z_dir { v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated plane z") } }
		anc, oka := read_u64(&r); if !oka { return fail(&doc, "truncated plane anchor") }
		sk.plane.anchor = ir.Entity_Id(anc)
		sk.closed, ok1 = read_bool(&r)
		sk.segs, ok2 = read_span(&r)
		sk.ops, ok3 = read_span(&r)
		if !(ok1 && ok2 && ok3) { return fail(&doc, "truncated sketch spans") }
	}

	n_deps, ok_d := read_u32(&r)
	if !ok_d { return fail(&doc, "truncated feature_deps count") }
	for _ in 0..<n_deps {
		v, okv := read_u64(&r); if !okv { return fail(&doc, "truncated feature dep") }
		append(&doc.feature_deps, ir.Feature_Id(v))
	}

	n_feat, ok_f := read_u32(&r)
	if !ok_f { return fail(&doc, "truncated features count") }
	for _ in 0..<n_feat {
		append(&doc.features, ir.Feature{})
		f := &doc.features[len(doc.features) - 1]
		idv, oki := read_u64(&r); if !oki { return fail(&doc, "truncated feature id") }
		f.id = ir.Feature_Id(idv)
		f.label, ok1 = read_string(&r, allocator)
		kv, okk := read_u8(&r); if !okk || kv > u8(ir.Feature_Kind.Import_Ref) { return fail(&doc, "invalid feature kind") }
		f.kind = ir.Feature_Kind(kv)
		f.deps, ok2 = read_span(&r)
		if !(ok1 && ok2) { return fail(&doc, "truncated feature header") }
		for &v in f.params { v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated feature params") } }
		sk_i, oks := read_u32(&r); if !oks { return fail(&doc, "truncated feature sketch") }
		f.sketch = ir.Sketch_Id(sk_i)
		f.ref_path, ok3 = read_string(&r, allocator)
		f.cache_key, ok4 = read_u64(&r)
		if !(ok3 && ok4) { return fail(&doc, "truncated feature tail") }
	}

	n_pin, ok_pi := read_u32(&r)
	if !ok_pi { return fail(&doc, "truncated prov_in_ids count") }
	for _ in 0..<n_pin {
		v, okv := read_u64(&r); if !okv { return fail(&doc, "truncated prov_in_id") }
		append(&doc.prov_in_ids, ir.Entity_Id(v))
	}

	n_prov, ok_pr := read_u32(&r)
	if !ok_pr { return fail(&doc, "truncated provenance count") }
	for _ in 0..<n_prov {
		p: ir.Provenance_Entry
		fid, okf := read_u64(&r)
		opv, oko := read_u8(&r)
		kv, okk := read_u8(&r)
		oid, ooi := read_u64(&r)
		sp, oks := read_span(&r)
		rt, okr := read_u16(&r)
		if !(okf && oko && okk && ooi && oks && okr) || opv > u8(ir.Prov_Op.Deleted) || kv > u8(ir.Entity_Kind.Vertex) {
			return fail(&doc, "truncated or invalid provenance entry")
		}
		p.feature_id = ir.Feature_Id(fid)
		p.op = ir.Prov_Op(opv)
		p.kind = ir.Entity_Kind(kv)
		p.out_id = ir.Entity_Id(oid)
		p.in_ids = sp
		p.role_tag = rt
		append(&doc.provenance, p)
	}

	n_mat, ok_m := read_u32(&r)
	if !ok_m { return fail(&doc, "truncated materials count") }
	for _ in 0..<n_mat {
		append(&doc.materials, ir.Material_Spec{})
		m := &doc.materials[len(doc.materials) - 1]
		m.key, ok = read_string(&r, allocator); if !ok { return fail(&doc, "truncated material key") }
		for &c in m.color_rgba { c, ok = read_f32(&r); if !ok { return fail(&doc, "truncated material color") } }
		m.density_kg_m3, ok1 = read_f64(&r)
		m.process_hint, ok2 = read_string(&r, allocator)
		if !(ok1 && ok2) { return fail(&doc, "truncated material tail") }
	}

	n_nodes, ok_nd := read_u32(&r)
	if !ok_nd { return fail(&doc, "truncated nodes count") }
	for _ in 0..<n_nodes {
		append(&doc.nodes, ir.Assembly_Node{})
		n := &doc.nodes[len(doc.nodes) - 1]
		idv, oki := read_u64(&r)
		n.id = ir.Node_Id(idv)
		n.label, ok1 = read_string(&r, allocator)
		n.parent, ok2 = read_u32(&r)
		bf, okb := read_u64(&r)
		n.body_feature = ir.Feature_Id(bf)
		if !(oki && ok1 && ok2 && okb) { return fail(&doc, "truncated node header") }
		for &v in n.transform { v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated node transform") } }
		n.material_idx, ok3 = read_u32(&r)
		if !ok3 { return fail(&doc, "truncated node material") }
		for &v in n.explode_vec { v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated node explode") } }
	}

	if r.pos != len(payload) {
		return fail(&doc, "unexpected trailing bytes in hwcb payload")
	}
	if err := ir.document_validate_spans(&doc); err.kind != .None {
		ir.document_destroy(&doc)
		return err
	}
	out^ = doc
	return {}
}
