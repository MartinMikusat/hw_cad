package hwcb

import "core:encoding/endian"
import "core:fmt"
import "core:math"
import "core:strings"
import "core:unicode/utf8"
import ir "hwcad:ir"

// Role: Flat binary snapshot codec (.hwcb) for instant cold load and zero-JSON IPC.
// Wiring: Encodes/decodes ir.Document with magic header, version, and deterministic 64-bit checksum.
//
// Trust model: the header checksum is a *corruption* detector (bit rot, truncation, torn writes),
// NOT an authentication tag or signature. It is unkeyed, so anyone able to rewrite the payload can
// recompute it. .hwcb bytes from an untrusted source must be treated as untrusted input: decode
// never trusts a length or count field (see MAX_HWCB_BYTES / plausible_count), rejects malformed
// text, and rejects non-finite floats instead of letting NaN/Inf reach geometry code.
//
// `decode` contract (L17): `out^` must be zero-initialized or already destroyed via
// `ir.document_destroy`; decode overwrites it with a freshly built document and does not destroy
// whatever it held before.

MAGIC :: [4]byte{'H', 'W', 'C', 'B'}
VERSION :: u32(1)
HEADER_SIZE :: 4 + 4 + 8 + 8 // magic(4) + version(4) + payload_len(8) + checksum(8)

// Hard input cap (M8): 1 GiB snapshot. Rejected before any read/allocation so a hostile header or
// oversized file cannot make the decoder allocate gigabytes.
MAX_HWCB_BYTES :: 1 << 30

MAX_U32 :: u32(0xFFFF_FFFF)

// Minimum encoded byte size of a single entry of each decoded array (M5/L11). A decoded count must
// satisfy `n <= remaining_payload / MIN_*_BYTES`, so a forged u32 count on a tiny payload is
// rejected before we reserve() or iterate.
MIN_PARAM_BYTES :: u64(4 + 1 + 8 + 8 + 1 + 4 + 16 + 8 + 8 + 4) // key-len, kind, f64, i64, bool, str-len, 4*f32, min, max, unit-len
MIN_EXPR_BYTES :: u64(1 + 8 + 4) // kind, lit, param_id
MIN_PT_BYTES :: u64(8 + 8) // x, y
MIN_SEG_BYTES :: u64(4 + 1 + 8 + 8 + 32) // local_id, kind, 2 spans, 4*f64 params
MIN_SKETCH_OP_BYTES :: u64(1 + 4 + 8 + 4) // kind, target_id, amount, other_index
MIN_SKETCH_BYTES :: u64(4 + 96 + 8 + 1 + 8 + 8) // name-len, 12*f64 plane, anchor, closed, 2 spans
MIN_ID_BYTES :: u64(8) // one u64 id
MIN_FEATURE_BYTES :: u64(8 + 4 + 1 + 8 + 48 + 4 + 4 + 8) // id, label-len, kind, deps, 6*f64 params, sketch, ref-len, cache_key
MIN_PROV_BYTES :: u64(8 + 1 + 1 + 8 + 8 + 2) // feature_id, op, kind, out_id, span, role_tag
MIN_MATERIAL_BYTES :: u64(4 + 16 + 8 + 4) // key-len, 4*f32, density, hint-len
MIN_NODE_BYTES :: u64(8 + 4 + 4 + 8 + 128 + 4 + 24) // id, label-len, parent, body, 16*f64, material, 3*f64 explode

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

// L10: a length prefix is a u32, so a string longer than u32 can never be represented. Clamp to the
// representable maximum rather than wrapping the cast and writing a bogus length (which would
// desynchronize the stream). Strings that large are not reachable in practice.
write_string :: proc(w: ^Writer, s: string) {
	n := len(s)
	if n > int(MAX_U32) { n = int(MAX_U32) }
	write_u32(w, u32(n))
	if n > 0 {
		raw := transmute([]byte)s
		append(&w.buf, ..raw[:n])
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

// M4: decoded text must be well-formed UTF-8 and free of NUL / CR bytes. NUL would silently
// truncate C-string consumers; CR would smuggle line breaks into logs. LF is preserved so
// escaped `\n` labels round-trip losslessly between hwcad_text and hwcb.
decode_string_ok :: proc(s: string) -> bool {
	if !utf8.valid_string(s) { return false }
	// Byte loop (not `for c in s`): `utf8.valid_string` already guaranteed ASCII bytes are single
	// characters, but indexing keeps the check independent of decoding cost on hostile input.
	for i in 0..<len(s) {
		c := s[i]
		if c == 0 || c == '\r' { return false }
	}
	return true
}

// M5/L11: bounds a decoded element count by the bytes left in the payload, so a forged count cannot
// drive a huge reserve()/loop from a handful of bytes.
plausible_count :: proc(r: ^Reader, n: u32, min_entry: u64) -> bool {
	if min_entry == 0 { return false }
	remaining := u64(len(r.data) - r.pos)
	return u64(n) <= remaining / min_entry
}

// M5/L11: plausible_count bounds only the *encoded* size of one entry, while the decoded struct is
// often larger (a param is 62 encoded bytes but 112 bytes of ir.Param). Reserving the forged count in
// full would commit ~2x the payload in RAM before the first entry is ever rejected, so cap the
// requested capacity to the entries whose in-memory size fits in the bytes left to parse. Appending
// past that cap simply re-grows the array as parsing progresses.
clamp_reserve :: proc(r: ^Reader, n: u32, min_entry: u64, entry_size: u64) -> int {
	count := int(n)
	if entry_size <= min_entry { return count }
	remaining := u64(len(r.data) - r.pos)
	limit := remaining / entry_size
	if u64(count) > limit { return int(limit) }
	return count
}

// H1: NaN/Inf must never reach geometry, transforms, or material density.
is_finite_f64 :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

is_finite_f32 :: proc(v: f32) -> bool {
	// Widen first: f64 retains every f32 NaN/Inf, so one predicate covers both widths.
	return is_finite_f64(f64(v))
}

plane_ref_finite :: proc(p: ir.Plane_Ref) -> bool {
	for v in p.origin { if !is_finite_f64(v) { return false } }
	for v in p.x_dir { if !is_finite_f64(v) { return false } }
	for v in p.y_dir { if !is_finite_f64(v) { return false } }
	for v in p.z_dir { if !is_finite_f64(v) { return false } }
	return true
}

// Reads a length-prefixed string as a *view into the payload* (no allocation). The view is valid only
// while `r.data` lives, so callers that need ownership must clone it exactly once. Returns false on
// truncation *or* invalid text (non-UTF-8 / embedded NUL / CR; LF is preserved).
read_string_view :: proc(r: ^Reader) -> (string, bool) {
	n, ok := read_u32(r)
	if !ok || u64(r.pos) + u64(n) > u64(len(r.data)) { return "", false }
	if n == 0 {
		return "", true
	}
	raw := string(r.data[r.pos:r.pos + int(n)])
	if !decode_string_ok(raw) { return "", false }
	r.pos += int(n)
	return raw, true
}

// Reads a length-prefixed string into a fresh allocation owned by allocator.
read_string :: proc(r: ^Reader, allocator := context.allocator) -> (string, bool) {
	view, ok := read_string_view(r)
	if !ok || len(view) == 0 { return "", ok }
	return strings.clone(view, allocator), true
}

read_span :: proc(r: ^Reader) -> (ir.Span_U32, bool) {
	off, ok1 := read_u32(r)
	cnt, ok2 := read_u32(r)
	return ir.Span_U32{offset = off, count = cnt}, ok1 && ok2
}

// L10: every block element count is written as a u32. A document with more than u32 elements of any
// kind can never be represented, so encode refuses up front (returns nil) rather than writing a
// wrapped count that would desynchronize the stream for every reader.
encode_counts_fit :: proc(doc: ^ir.Document) -> bool {
	counts := [12]int{
		len(doc.params),
		len(doc.expr_ops),
		len(doc.pts_2d),
		len(doc.sketch_segs),
		len(doc.sketch_ops),
		len(doc.sketches),
		len(doc.feature_deps),
		len(doc.features),
		len(doc.prov_in_ids),
		len(doc.provenance),
		len(doc.materials),
		len(doc.nodes),
	}
	for n in counts {
		if n < 0 || n > int(MAX_U32) { return false }
	}
	return true
}

// Encodes doc into a contiguous little-endian byte slice owned by allocator.
// Returns nil (after releasing its scratch buffer) if the document cannot be represented: more than
// u32 elements in a block, or a snapshot larger than MAX_HWCB_BYTES (which `decode` would reject).
encode :: proc(doc: ^ir.Document, allocator := context.allocator) -> []byte {
	w := Writer{buf = make([dynamic]byte, 0, 256, allocator)}
	if !encode_counts_fit(doc) {
		delete(w.buf)
		return nil
	}
	// L12: reserve the header in one step; all HEADER_SIZE bytes are overwritten with
	// magic/version/payload_len/checksum once the payload is complete.
	resize(&w.buf, HEADER_SIZE)

	write_string(&w, doc.name)
	write_f64(&w, doc.tolerance.linear_mm)
	write_f64(&w, doc.tolerance.angular_rad)
	write_f64(&w, doc.tolerance.chordal_mm)
	write_i64(&w, doc.tolerance.polygon_scale_inv)

	write_u32(&w, u32(len(doc.params)))
	for &p in doc.params {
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
	for &op in doc.expr_ops {
		write_u8(&w, u8(op.kind))
		write_f64(&w, op.lit)
		write_u32(&w, u32(op.param_id))
	}

	write_u32(&w, u32(len(doc.pts_2d)))
	for &pt in doc.pts_2d {
		write_f64(&w, pt[0])
		write_f64(&w, pt[1])
	}

	write_u32(&w, u32(len(doc.sketch_segs)))
	for &seg in doc.sketch_segs {
		write_u32(&w, seg.local_id)
		write_u8(&w, u8(seg.kind))
		write_span(&w, seg.pts)
		write_span(&w, seg.tangents)
		for v in seg.params { write_f64(&w, v) }
	}

	write_u32(&w, u32(len(doc.sketch_ops)))
	for &op in doc.sketch_ops {
		write_u8(&w, u8(op.kind))
		write_u32(&w, op.target_id)
		write_f64(&w, op.amount)
		write_u32(&w, op.other_index)
	}

	write_u32(&w, u32(len(doc.sketches)))
	for &sk in doc.sketches {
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
	for &f in doc.features {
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

	// M8: mirror the decoder's input cap, so encode can never produce a snapshot `decode` refuses.
	if len(w.buf) > MAX_HWCB_BYTES {
		delete(w.buf)
		return nil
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

// decode restores `out^` from a .hwcb snapshot produced by `encode`.
//
// L17: `out^` must be zero-initialized or already destroyed — decode assigns a freshly built
// document over it and never destroys prior contents. The checksum only detects corruption; a
// matching checksum is not proof of trustworthy or authenticated content.
decode :: proc(bytes: []byte, out: ^ir.Document, allocator := context.allocator) -> ir.Eval_Error {
	if out == nil {
		return ir.Eval_Error{kind = .Parse_Failed, message = "hwcb decode requires a non-nil output document"}
	}
	// M8: reject oversized inputs before touching the header or allocating.
	if len(bytes) > MAX_HWCB_BYTES {
		return ir.Eval_Error{
			kind     = .Parse_Failed,
			measured = f64(len(bytes)),
			limit    = f64(MAX_HWCB_BYTES),
			message  = fmt.tprintf("hwcb buffer of %d bytes exceeds the %d byte limit", len(bytes), MAX_HWCB_BYTES),
		}
	}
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
	// Perf: validate the name as a view into `payload`; document_init clones it exactly once, so there
	// is no throwaway clone + delete per decode.
	name, ok := read_string_view(&r)
	if !ok { return ir.Eval_Error{kind = .Parse_Failed, message = "truncated or invalid document name"} }

	doc: ir.Document
	ir.document_init(&doc, name, ir.DEFAULT_TOLERANCE, allocator)

	fail :: proc(doc: ^ir.Document, msg: string) -> ir.Eval_Error {
		ir.document_destroy(doc)
		return ir.Eval_Error{kind = .Parse_Failed, message = msg}
	}

	ok1, ok2, ok3, ok4: bool
	// M6: decode into a local and assign atomically, so a truncated/invalid block never leaves the
	// document with a half-written tolerance config.
	tol: ir.Tolerance_Config
	tol.linear_mm, ok1 = read_f64(&r)
	tol.angular_rad, ok2 = read_f64(&r)
	tol.chordal_mm, ok3 = read_f64(&r)
	tol.polygon_scale_inv, ok4 = read_i64(&r)
	if !(ok1 && ok2 && ok3 && ok4) { return fail(&doc, "truncated tolerance config") }
	if !is_finite_f64(tol.linear_mm) || !is_finite_f64(tol.angular_rad) || !is_finite_f64(tol.chordal_mm) {
		return fail(&doc, "non-finite tolerance config")
	}
	doc.tolerance = tol

	n_params, ok_n := read_u32(&r)
	if !ok_n { return fail(&doc, "truncated params count") }
	if !plausible_count(&r, n_params, MIN_PARAM_BYTES) { return fail(&doc, "implausible params count") }
	reserve(&doc.params, clamp_reserve(&r, n_params, MIN_PARAM_BYTES, size_of(ir.Param)))
	for _ in 0..<n_params {
		append(&doc.params, ir.Param{})
		p := &doc.params[len(doc.params) - 1]
		p.key, ok = read_string(&r, allocator); if !ok { return fail(&doc, "truncated or invalid param key") }
		kv, okk := read_u8(&r); if !okk || kv > u8(ir.Param_Kind.Color) { return fail(&doc, "invalid param kind") }
		p.kind = ir.Param_Kind(kv)
		p.float_val, ok1 = read_f64(&r)
		p.int_val, ok2 = read_i64(&r)
		p.bool_val, ok3 = read_bool(&r)
		p.str_val, ok4 = read_string(&r, allocator)
		if !(ok1 && ok2 && ok3 && ok4) { return fail(&doc, "truncated or invalid param value") }
		if !is_finite_f64(p.float_val) { return fail(&doc, "non-finite param value") }
		for &c in p.color_val {
			c, ok = read_f32(&r); if !ok { return fail(&doc, "truncated param color") }
			if !is_finite_f32(c) { return fail(&doc, "non-finite param color") }
		}
		p.min_val, ok1 = read_f64(&r)
		p.max_val, ok2 = read_f64(&r)
		p.unit, ok3 = read_string(&r, allocator)
		if !(ok1 && ok2 && ok3) { return fail(&doc, "truncated or invalid param bounds") }
		// Bounds are optional (NaN marks "unset"), but Inf would silently disable clamping.
		if (!math.is_nan(p.min_val) && !is_finite_f64(p.min_val)) || (!math.is_nan(p.max_val) && !is_finite_f64(p.max_val)) {
			return fail(&doc, "non-finite param bound")
		}
		// Only a fully finite pair must be ordered.
		if is_finite_f64(p.min_val) && is_finite_f64(p.max_val) && p.min_val > p.max_val {
			return fail(&doc, "param minimum bound exceeds maximum bound")
		}
	}

	n_expr, ok_e := read_u32(&r)
	if !ok_e { return fail(&doc, "truncated expr count") }
	if !plausible_count(&r, n_expr, MIN_EXPR_BYTES) { return fail(&doc, "implausible expr count") }
	reserve(&doc.expr_ops, clamp_reserve(&r, n_expr, MIN_EXPR_BYTES, size_of(ir.Expr_Op)))
	for _ in 0..<n_expr {
		op: ir.Expr_Op
		kv, okk := read_u8(&r); if !okk || kv > u8(ir.Expr_Op_Kind.Tan) { return fail(&doc, "invalid expr op") }
		op.kind = ir.Expr_Op_Kind(kv)
		op.lit, ok1 = read_f64(&r)
		pid, okp := read_u32(&r)
		if !(ok1 && okp) { return fail(&doc, "truncated expr op") }
		// H1: a NaN/Inf literal would flow straight into the RPN evaluator's geometry results.
		if !is_finite_f64(op.lit) { return fail(&doc, "non-finite expr literal") }
		op.param_id = ir.Param_Id(pid)
		append(&doc.expr_ops, op)
	}

	n_pts, ok_pt := read_u32(&r)
	if !ok_pt { return fail(&doc, "truncated pts_2d count") }
	if !plausible_count(&r, n_pts, MIN_PT_BYTES) { return fail(&doc, "implausible pts_2d count") }
	reserve(&doc.pts_2d, clamp_reserve(&r, n_pts, MIN_PT_BYTES, size_of([2]f64)))
	for _ in 0..<n_pts {
		x, okx := read_f64(&r)
		y, oky := read_f64(&r)
		if !(okx && oky) { return fail(&doc, "truncated pt_2d") }
		if !is_finite_f64(x) || !is_finite_f64(y) { return fail(&doc, "non-finite pt_2d") }
		append(&doc.pts_2d, [2]f64{x, y})
	}

	n_segs, ok_sg := read_u32(&r)
	if !ok_sg { return fail(&doc, "truncated sketch_segs count") }
	if !plausible_count(&r, n_segs, MIN_SEG_BYTES) { return fail(&doc, "implausible sketch_segs count") }
	reserve(&doc.sketch_segs, clamp_reserve(&r, n_segs, MIN_SEG_BYTES, size_of(ir.Sketch_Seg)))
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
			if !is_finite_f64(v) { return fail(&doc, "non-finite seg param") }
		}
		append(&doc.sketch_segs, seg)
	}

	n_sops, ok_so := read_u32(&r)
	if !ok_so { return fail(&doc, "truncated sketch_ops count") }
	if !plausible_count(&r, n_sops, MIN_SKETCH_OP_BYTES) { return fail(&doc, "implausible sketch_ops count") }
	reserve(&doc.sketch_ops, clamp_reserve(&r, n_sops, MIN_SKETCH_OP_BYTES, size_of(ir.Sketch_Op)))
	for _ in 0..<n_sops {
		op: ir.Sketch_Op
		kv, okk := read_u8(&r); if !okk || kv > u8(ir.Sketch_Op_Kind.Offset_2D) { return fail(&doc, "invalid sketch op") }
		op.kind = ir.Sketch_Op_Kind(kv)
		op.target_id, ok1 = read_u32(&r)
		op.amount, ok2 = read_f64(&r)
		op.other_index, ok3 = read_u32(&r)
		if !(ok1 && ok2 && ok3) { return fail(&doc, "truncated sketch op") }
		if !is_finite_f64(op.amount) { return fail(&doc, "non-finite sketch op amount") }
		append(&doc.sketch_ops, op)
	}

	n_sk, ok_sk := read_u32(&r)
	if !ok_sk { return fail(&doc, "truncated sketches count") }
	if !plausible_count(&r, n_sk, MIN_SKETCH_BYTES) { return fail(&doc, "implausible sketches count") }
	reserve(&doc.sketches, clamp_reserve(&r, n_sk, MIN_SKETCH_BYTES, size_of(ir.Sketch)))
	for _ in 0..<n_sk {
		append(&doc.sketches, ir.Sketch{})
		sk := &doc.sketches[len(doc.sketches) - 1]
		sk.name, ok = read_string(&r, allocator); if !ok { return fail(&doc, "truncated or invalid sketch name") }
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
		if !plane_ref_finite(sk.plane) { return fail(&doc, "non-finite sketch plane") }
	}

	n_deps, ok_d := read_u32(&r)
	if !ok_d { return fail(&doc, "truncated feature_deps count") }
	if !plausible_count(&r, n_deps, MIN_ID_BYTES) { return fail(&doc, "implausible feature_deps count") }
	reserve(&doc.feature_deps, clamp_reserve(&r, n_deps, MIN_ID_BYTES, size_of(ir.Feature_Id)))
	for _ in 0..<n_deps {
		v, okv := read_u64(&r); if !okv { return fail(&doc, "truncated feature dep") }
		append(&doc.feature_deps, ir.Feature_Id(v))
	}

	n_feat, ok_f := read_u32(&r)
	if !ok_f { return fail(&doc, "truncated features count") }
	if !plausible_count(&r, n_feat, MIN_FEATURE_BYTES) { return fail(&doc, "implausible features count") }
	reserve(&doc.features, clamp_reserve(&r, n_feat, MIN_FEATURE_BYTES, size_of(ir.Feature)))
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
		for &v in f.params {
			v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated feature params") }
			if !is_finite_f64(v) { return fail(&doc, "non-finite feature param") }
		}
		sk_i, oks := read_u32(&r); if !oks { return fail(&doc, "truncated feature sketch") }
		f.sketch = ir.Sketch_Id(sk_i)
		f.ref_path, ok3 = read_string(&r, allocator)
		f.cache_key, ok4 = read_u64(&r)
		if !(ok3 && ok4) { return fail(&doc, "truncated or invalid feature tail") }
	}

	n_pin, ok_pi := read_u32(&r)
	if !ok_pi { return fail(&doc, "truncated prov_in_ids count") }
	if !plausible_count(&r, n_pin, MIN_ID_BYTES) { return fail(&doc, "implausible prov_in_ids count") }
	reserve(&doc.prov_in_ids, clamp_reserve(&r, n_pin, MIN_ID_BYTES, size_of(ir.Entity_Id)))
	for _ in 0..<n_pin {
		v, okv := read_u64(&r); if !okv { return fail(&doc, "truncated prov_in_id") }
		append(&doc.prov_in_ids, ir.Entity_Id(v))
	}

	n_prov, ok_pr := read_u32(&r)
	if !ok_pr { return fail(&doc, "truncated provenance count") }
	if !plausible_count(&r, n_prov, MIN_PROV_BYTES) { return fail(&doc, "implausible provenance count") }
	reserve(&doc.provenance, clamp_reserve(&r, n_prov, MIN_PROV_BYTES, size_of(ir.Provenance_Entry)))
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
	if !plausible_count(&r, n_mat, MIN_MATERIAL_BYTES) { return fail(&doc, "implausible materials count") }
	reserve(&doc.materials, clamp_reserve(&r, n_mat, MIN_MATERIAL_BYTES, size_of(ir.Material_Spec)))
	for _ in 0..<n_mat {
		append(&doc.materials, ir.Material_Spec{})
		m := &doc.materials[len(doc.materials) - 1]
		m.key, ok = read_string(&r, allocator); if !ok { return fail(&doc, "truncated or invalid material key") }
		for &c in m.color_rgba {
			c, ok = read_f32(&r); if !ok { return fail(&doc, "truncated material color") }
			if !is_finite_f32(c) { return fail(&doc, "non-finite material color") }
		}
		m.density_kg_m3, ok1 = read_f64(&r)
		m.process_hint, ok2 = read_string(&r, allocator)
		if !(ok1 && ok2) { return fail(&doc, "truncated or invalid material tail") }
		if !is_finite_f64(m.density_kg_m3) || m.density_kg_m3 < 0 {
			return fail(&doc, "invalid material density")
		}
	}

	n_nodes, ok_nd := read_u32(&r)
	if !ok_nd { return fail(&doc, "truncated nodes count") }
	if !plausible_count(&r, n_nodes, MIN_NODE_BYTES) { return fail(&doc, "implausible nodes count") }
	reserve(&doc.nodes, clamp_reserve(&r, n_nodes, MIN_NODE_BYTES, size_of(ir.Assembly_Node)))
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
		for &v in n.transform {
			v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated node transform") }
			if !is_finite_f64(v) { return fail(&doc, "non-finite node transform") }
		}
		n.material_idx, ok3 = read_u32(&r)
		if !ok3 { return fail(&doc, "truncated node material") }
		for &v in n.explode_vec {
			v, ok = read_f64(&r); if !ok { return fail(&doc, "truncated node explode") }
			if !is_finite_f64(v) { return fail(&doc, "non-finite node explode") }
		}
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
