package mesh

import "core:math"
import "core:mem"
import "core:strconv"
import "core:testing"

// Role: Tests for the pure-Odin 3MF (ZIP STORED) exporter in threemf_export.odin.
// The ZIP structure, per-entry CRC-32 values, and model XML are re-derived here with an
// independent table-driven CRC so a mirrored bug in the encoder cannot hide.

// Little-endian readers over a raw byte buffer (bounds are asserted by the tests themselves).
@(private = "file")
threemf_test_u16 :: proc(b: []byte, off: int) -> u16 {
	return u16(b[off]) | u16(b[off + 1]) << 8
}

@(private = "file")
threemf_test_u32 :: proc(b: []byte, off: int) -> u32 {
	return u32(b[off]) | u32(b[off + 1]) << 8 | u32(b[off + 2]) << 16 | u32(b[off + 3]) << 24
}

// Independent table-driven IEEE 802.3 CRC-32 used as the test oracle.
@(private = "file")
threemf_test_crc32 :: proc(data: []byte) -> u32 {
	table: [256]u32
	for i in 0 ..< 256 {
		c := u32(i)
		for _ in 0 ..< 8 {
			if c & 1 != 0 {
				c = u32(0xEDB88320) ~ (c >> 1)
			} else {
				c >>= 1
			}
		}
		table[i] = c
	}
	crc := u32(0xFFFFFFFF)
	for i := 0; i < len(data); i += 1 {
		crc = table[(crc ~ u32(data[i])) & 0xFF] ~ (crc >> 8)
	}
	return ~crc
}

// Compares buf[off..off+n) against an ASCII name without allocating.
@(private = "file")
threemf_test_name_eq :: proc(buf: []byte, off, n: int, want: string) -> bool {
	if len(want) != n || off < 0 || off + n > len(buf) {
		return false
	}
	for i := 0; i < n; i += 1 {
		if buf[off + i] != want[i] {
			return false
		}
	}
	return true
}

// Substring search over a raw payload (no allocation).
@(private = "file")
threemf_test_contains :: proc(hay: []byte, needle: string) -> bool {
	return threemf_test_count(hay, needle) > 0
}

// Non-overlapping occurrence count of an ASCII needle inside a raw payload.
@(private = "file")
threemf_test_count :: proc(hay: []byte, needle: string) -> int {
	n := len(needle)
	if n == 0 || len(hay) < n {
		return 0
	}
	count := 0
	i := 0
	for i + n <= len(hay) {
		matched := true
		for k := 0; k < n; k += 1 {
			if hay[i + k] != needle[k] {
				matched = false
				break
			}
		}
		if matched {
			count += 1
			i += n
		} else {
			i += 1
		}
	}
	return count
}

// Snapshot of one archive member found while walking the ZIP.
ThreeMf_Test_Entry :: struct {
	name_off: int,
	name_len: int,
	data_off: int,
	data_len: int,
	local:    int,
	crc:      u32,
}

@(test)
test_threemf_encode_box_archive :: proc(t: ^testing.T) {
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	buf := threemf_encode(&m)
	defer delete(buf)
	testing.expect(t, len(buf) > 22, "3mf encode must produce a non-trivial archive")

	// Local file header signature at offset 0.
	testing.expect_value(t, threemf_test_u32(buf, 0), u32(0x04034b50))

	// Walk every local file header (they are contiguous, followed by the central directory).
	locals: [8]ThreeMf_Test_Entry
	locals_n := 0
	p := 0
	for p + THREEMF_LOCAL_HEADER_BYTES <= len(buf) && locals_n < 8 {
		if threemf_test_u32(buf, p) != u32(0x04034b50) {
			break
		}
		testing.expect_value(t, threemf_test_u16(buf, p + 4), u16(20)) // version needed
		testing.expect_value(t, threemf_test_u16(buf, p + 8), u16(0)) // STORED
		crc := threemf_test_u32(buf, p + 14)
		csize := int(threemf_test_u32(buf, p + 18))
		usize := int(threemf_test_u32(buf, p + 22))
		testing.expect_value(t, csize, usize)
		name_len := int(threemf_test_u16(buf, p + 26))
		extra_len := int(threemf_test_u16(buf, p + 28))
		name_off := p + THREEMF_LOCAL_HEADER_BYTES
		data_off := name_off + name_len + extra_len
		testing.expect(t, data_off + csize <= len(buf), "local payload must stay in bounds")
		e := ThreeMf_Test_Entry{
			name_off = name_off,
			name_len = name_len,
			data_off = data_off,
			data_len = usize,
			local    = p,
			crc      = crc,
		}
		locals[locals_n] = e
		locals_n += 1
		p = data_off + csize
	}
	testing.expect_value(t, locals_n, 3)

	// All three required OPC/3MF parts must be present as local entries.
	found_ct := false
	found_rels := false
	found_model := false
	model_index := -1
	for i := 0; i < locals_n; i += 1 {
		e := locals[i]
		if threemf_test_name_eq(buf, e.name_off, e.name_len, "[Content_Types].xml") {
			found_ct = true
		}
		if threemf_test_name_eq(buf, e.name_off, e.name_len, "_rels/.rels") {
			found_rels = true
		}
		if threemf_test_name_eq(buf, e.name_off, e.name_len, "3D/3dmodel.model") {
			found_model = true
			model_index = i
		}
	}
	testing.expect(t, found_ct, "[Content_Types].xml entry missing")
	testing.expect(t, found_rels, "_rels/.rels entry missing")
	testing.expect(t, found_model, "3D/3dmodel.model entry missing")
	testing.expect(t, model_index >= 0, "model entry index must be resolvable")

	// Every local entry's stored CRC must equal the CRC recomputed over its payload.
	for i := 0; i < locals_n; i += 1 {
		e := locals[i]
		payload := buf[e.data_off:e.data_off + e.data_len]
		testing.expect_value(t, e.crc, threemf_test_crc32(payload))
	}

	// Locate the end of central directory record and validate the archive totals.
	eocd := len(buf) - THREEMF_EOCD_BYTES
	testing.expect_value(t, threemf_test_u32(buf, eocd), u32(0x06054b50))
	testing.expect_value(t, int(threemf_test_u16(buf, eocd + 10)), 3)
	cd_size := int(threemf_test_u32(buf, eocd + 12))
	cd_off := int(threemf_test_u32(buf, eocd + 16))
	testing.expect_value(t, cd_off, p) // local records end exactly where the directory starts
	testing.expect_value(t, cd_off + cd_size + THREEMF_EOCD_BYTES, len(buf))

	// Walk the central directory: each header must agree with its local header.
	cd := cd_off
	cd_seen := 0
	for cd_seen < 3 && cd + THREEMF_CENTRAL_HEADER_BYTES <= len(buf) {
		testing.expect_value(t, threemf_test_u32(buf, cd), u32(0x02014b50))
		testing.expect_value(t, threemf_test_u16(buf, cd + 10), u16(0)) // STORED
		central_crc := threemf_test_u32(buf, cd + 16)
		central_usize := int(threemf_test_u32(buf, cd + 24))
		name_len := int(threemf_test_u16(buf, cd + 28))
		extra_len := int(threemf_test_u16(buf, cd + 30))
		comment_len := int(threemf_test_u16(buf, cd + 32))
		local_off := int(threemf_test_u32(buf, cd + 42))
		name_off := cd + THREEMF_CENTRAL_HEADER_BYTES
		matched := -1
		for i := 0; i < locals_n; i += 1 {
			if locals[i].local == local_off {
				matched = i
			}
		}
		testing.expect(t, matched >= 0, "central directory must point at a known local header")
		if matched >= 0 {
			testing.expect_value(t, central_crc, locals[matched].crc)
			testing.expect_value(t, central_usize, locals[matched].data_len)
			testing.expect(t, threemf_test_name_eq(buf, name_off, name_len, "[Content_Types].xml") ||
				threemf_test_name_eq(buf, name_off, name_len, "_rels/.rels") ||
				threemf_test_name_eq(buf, name_off, name_len, "3D/3dmodel.model"),
				"central directory name must be one of the three parts")
		}
		cd += THREEMF_CENTRAL_HEADER_BYTES + name_len + extra_len + comment_len
		cd_seen += 1
	}
	testing.expect_value(t, cd_seen, 3)
}

@(test)
test_threemf_model_xml_welded_box :: proc(t: ^testing.T) {
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	buf := threemf_encode(&m)
	defer delete(buf)
	testing.expect(t, len(buf) > 0, "3mf encode must produce bytes for a box")

	// Find the model part payload by walking local headers.
	model_off := -1
	model_len := 0
	p := 0
	for p + THREEMF_LOCAL_HEADER_BYTES <= len(buf) {
		if threemf_test_u32(buf, p) != u32(0x04034b50) {
			break
		}
		csize := int(threemf_test_u32(buf, p + 18))
		name_len := int(threemf_test_u16(buf, p + 26))
		extra_len := int(threemf_test_u16(buf, p + 28))
		name_off := p + THREEMF_LOCAL_HEADER_BYTES
		data_off := name_off + name_len + extra_len
		if threemf_test_name_eq(buf, name_off, name_len, "3D/3dmodel.model") {
			model_off = data_off
			model_len = csize
		}
		p = data_off + csize
	}
	testing.expect(t, model_off >= 0, "3D/3dmodel.model payload must exist")
	if model_off < 0 {
		return
	}
	xml := buf[model_off:model_off + model_len]

	testing.expect(t, threemf_test_contains(xml, `unit="millimeter"`), "unit must be millimeter")
	testing.expect(
		t,
		threemf_test_contains(xml, `xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"`),
		"core 2015/02 namespace required",
	)
	testing.expect(t, threemf_test_contains(xml, `<build><item objectid="1"/></build>`), "build item required")
	// A 10x20x30 box must weld down to 8 vertices and keep its 12 triangles.
	testing.expect_value(t, threemf_test_count(xml, "<vertex "), 8)
	testing.expect_value(t, threemf_test_count(xml, "<triangle "), 12)
}

@(test)
test_threemf_encode_empty_mesh_is_nil :: proc(t: ^testing.T) {
	testing.expect_value(t, len(threemf_encode(nil)), 0)

	empty := Tri_Mesh{}
	testing.expect_value(t, len(threemf_encode(&empty)), 0)

	degen := Tri_Mesh{
		vx  = []f32{0, 1},
		vy  = []f32{0, 1},
		vz  = []f32{0, 1},
		idx = []u32{0, 1},
	}
	testing.expect_value(t, len(threemf_encode(&degen)), 0)
}

@(test)
test_threemf_encode_no_leaks :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	buf := threemf_encode(&src, "hw_cad_part", alloc)
	testing.expect(t, len(buf) > 0, "tracked 3mf encode must succeed")
	delete(buf, alloc)

	empty := Tri_Mesh{}
	testing.expect_value(t, len(threemf_encode(&empty, "hw_cad_part", alloc)), 0)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// Regression tests for the precision / rejection / CRC-table / escaping fixes in
// threemf_export.odin. They parse the emitted XML back with the same independent helpers used
// by the archive tests above, so a formatting or escaping regression cannot hide.
// ---------------------------------------------------------------------------------------------

// Index of `needle` inside `hay` at or after `from`, or -1 when absent.
@(private = "file")
threemf_test_index_from :: proc(hay: []byte, from: int, needle: string) -> int {
	n := len(needle)
	if n == 0 || len(hay) < n {
		return -1
	}
	i := from
	for i + n <= len(hay) {
		matched := true
		for k := 0; k < n; k += 1 {
			if hay[i + k] != needle[k] {
				matched = false
				break
			}
		}
		if matched {
			return i
		}
		i += 1
	}
	return -1
}

// Raw value bytes of attribute `want` inside one tag body (`x="..."`), or false when absent.
@(private = "file")
threemf_test_attr_bytes :: proc(tag: []byte, want: string) -> ([]byte, bool) {
	i := 0
	for i < len(tag) {
		at := threemf_test_index_from(tag, i, want)
		if at < 0 {
			return nil, false
		}
		j := at + len(want)
		for j < len(tag) && (tag[j] == ' ' || tag[j] == '\t') {
			j += 1
		}
		if j < len(tag) && tag[j] == '=' {
			j += 1
			for j < len(tag) && (tag[j] == ' ' || tag[j] == '\t') {
				j += 1
			}
			if j >= len(tag) || (tag[j] != '"' && tag[j] != '\'') {
				return nil, false
			}
			quote := tag[j]
			start := j + 1
			k := start
			for k < len(tag) && tag[k] != quote {
				k += 1
			}
			if k >= len(tag) {
				return nil, false
			}
			return tag[start:k], true
		}
		i = at + len(want)
	}
	return nil, false
}

// Collect up to len(dst) vertex positions, in document order, from a model payload.
@(private = "file")
threemf_test_parse_vertices :: proc(xml: []byte, dst: [][3]f32) -> int {
	n := 0
	i := 0
	for n < len(dst) {
		at := threemf_test_index_from(xml, i, "<vertex ")
		if at < 0 {
			break
		}
		end := at
		for end < len(xml) && xml[end] != '>' {
			end += 1
		}
		if end >= len(xml) {
			break
		}
		tag := xml[at:end]
		xs, okx := threemf_test_attr_bytes(tag, "x")
		ys, oky := threemf_test_attr_bytes(tag, "y")
		zs, okz := threemf_test_attr_bytes(tag, "z")
		if okx && oky && okz {
			vx, px := strconv.parse_f32(string(xs))
			vy, py := strconv.parse_f32(string(ys))
			vz, pz := strconv.parse_f32(string(zs))
			if px && py && pz {
				dst[n] = [3]f32{vx, vy, vz}
				n += 1
			}
		}
		i = end + 1
	}
	return n
}

// The `3D/3dmodel.model` payload of an encoded archive, or nil when the part is missing.
@(private = "file")
threemf_test_model_payload :: proc(buf: []byte) -> []byte {
	p := 0
	for p + THREEMF_LOCAL_HEADER_BYTES <= len(buf) {
		if threemf_test_u32(buf, p) != u32(0x04034b50) {
			return nil
		}
		csize := int(threemf_test_u32(buf, p + 18))
		name_len := int(threemf_test_u16(buf, p + 26))
		extra_len := int(threemf_test_u16(buf, p + 28))
		name_off := p + THREEMF_LOCAL_HEADER_BYTES
		data_off := name_off + name_len + extra_len
		if data_off + csize > len(buf) {
			return nil
		}
		if threemf_test_name_eq(buf, name_off, name_len, "3D/3dmodel.model") {
			return buf[data_off:data_off + csize]
		}
		p = data_off + csize
	}
	return nil
}

@(test)
test_threemf_vertex_f32_round_trip :: proc(t: ^testing.T) {
	// Coordinates that need eight or nine significant digits: `%.6g` truncated these, so the
	// reloaded mesh no longer matched the exported one.
	want := [3][3]f32{
		{f32(0.123456789), f32(1.23456789), f32(12.3456789)},
		{f32(123.456789), f32(1234.56789), f32(12345.6789)},
		{f32(0.333333334), f32(0.666666667), f32(2.71828183)},
	}
	m := Tri_Mesh {
		vx  = []f32{want[0][0], want[1][0], want[2][0]},
		vy  = []f32{want[0][1], want[1][1], want[2][1]},
		vz  = []f32{want[0][2], want[1][2], want[2][2]},
		idx = []u32{0, 1, 2},
	}

	buf := threemf_encode(&m)
	defer delete(buf)
	if !testing.expect(t, len(buf) > 0, "3mf encode must succeed for finite vertices") {
		return
	}
	xml := threemf_test_model_payload(buf)
	if !testing.expect(t, len(xml) > 0, "3D/3dmodel.model payload must exist") {
		return
	}

	got: [8][3]f32
	n := threemf_test_parse_vertices(xml, got[:])
	testing.expect_value(t, n, 3)

	// Welding may permute the vertex order, so compare as a set of exact coordinate triples.
	for i := 0; i < n; i += 1 {
		found := false
		for w in want {
			if got[i][0] == w[0] && got[i][1] == w[1] && got[i][2] == w[2] {
				found = true
				break
			}
		}
		testing.expect(t, found, "vertex must round-trip bit-exactly through the model XML")
	}
}

@(test)
test_threemf_encode_rejects_non_finite_vertices :: proc(t: ^testing.T) {
	// NaN and ±Inf cannot be printed as XML floats, so the encoder must refuse the mesh instead
	// of emitting a part no consumer can parse.
	bad := [3]f32{math.nan_f32(), math.inf_f32(+1), math.inf_f32(-1)}
	for v in bad {
		m := Tri_Mesh {
			vx  = []f32{v, 1, 0},
			vy  = []f32{0, 5, 0},
			vz  = []f32{0, 0, 5},
			idx = []u32{0, 1, 2},
		}
		buf := threemf_encode(&m)
		testing.expect_value(t, len(buf), 0)
		if len(buf) > 0 {
			delete(buf)
		}
	}

	// The same rejection must fire on the y and z axes, not just x.
	off_axis := [3]f32{math.inf_f32(+1), math.nan_f32(), math.nan_f32()}
	my := Tri_Mesh {
		vx  = []f32{0, 1, 0},
		vy  = []f32{off_axis[0], 5, 0},
		vz  = []f32{0, 0, 5},
		idx = []u32{0, 1, 2},
	}
	buf_y := threemf_encode(&my)
	testing.expect_value(t, len(buf_y), 0)
	if len(buf_y) > 0 {
		delete(buf_y)
	}

	mz := Tri_Mesh {
		vx  = []f32{0, 1, 0},
		vy  = []f32{0, 5, 0},
		vz  = []f32{0, 0, off_axis[1]},
		idx = []u32{0, 1, 2},
	}
	buf_z := threemf_encode(&mz)
	testing.expect_value(t, len(buf_z), 0)
	if len(buf_z) > 0 {
		delete(buf_z)
	}

	// A finite mesh with the same topology still encodes, so the guard is not over-eager.
	ok := Tri_Mesh {
		vx  = []f32{0, 1, 0},
		vy  = []f32{0, 5, 0},
		vz  = []f32{0, 0, 5},
		idx = []u32{0, 1, 2},
	}
	buf_ok := threemf_encode(&ok)
	defer delete(buf_ok)
	testing.expect(t, len(buf_ok) > 0, "finite vertices must still encode")
}

@(test)
test_threemf_negative_zero_is_canonicalised :: proc(t: ^testing.T) {
	// `-0.0` would print as `-0`; the exporter normalises it so identical meshes produce
	// byte-identical archives.
	zero := f32(0)
	neg_zero := -zero

	m := Tri_Mesh {
		vx  = []f32{neg_zero, neg_zero, neg_zero},
		vy  = []f32{0, 5, 0},
		vz  = []f32{0, 0, 5},
		idx = []u32{0, 1, 2},
	}
	buf := threemf_encode(&m)
	defer delete(buf)
	if !testing.expect(t, len(buf) > 0, "3mf encode must succeed for zero coordinates") {
		return
	}
	xml := threemf_test_model_payload(buf)
	if !testing.expect(t, len(xml) > 0, "3D/3dmodel.model payload must exist") {
		return
	}
	testing.expect(t, threemf_test_contains(xml, `x="0`), "negative zero must print as zero")
	testing.expect(t, !threemf_test_contains(xml, `x="-0`), "negative zero must not reach the XML")
}

@(test)
test_threemf_crc32_table_parity :: proc(t: ^testing.T) {
	// Published IEEE 802.3 check value for "123456789": proves the lookup table carries the
	// reflected 0xEDB88320 polynomial in the right bit order.
	testing.expect_value(t, threemf_crc32("123456789"), u32(0xCBF43926))
	testing.expect_value(t, threemf_crc32(""), u32(0))

	// Walk several lengths of a byte pattern that exercises most of the 256 table rows, and
	// require bit-identical results from the bit-by-bit oracle.
	src: [512]byte
	for i in 0 ..< len(src) {
		src[i] = byte((i * 37 + 11) & 0xFF)
	}
	lengths := [6]int{0, 1, 2, 3, 97, len(src)}
	for n in lengths {
		slice := src[:n]
		testing.expect_value(t, threemf_crc32(string(slice)), threemf_test_crc32(slice))
	}

	// ... and the same parity over the real archive payloads.
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)
	buf := threemf_encode(&m)
	defer delete(buf)
	xml := threemf_test_model_payload(buf)
	if !testing.expect(t, len(xml) > 0, "3D/3dmodel.model payload must exist") {
		return
	}
	testing.expect_value(t, threemf_crc32(string(xml)), threemf_test_crc32(xml))
}

@(test)
test_threemf_object_name_control_chars_filtered :: proc(t: ^testing.T) {
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	// XML 1.0 forbids C0 controls other than TAB/LF/CR even as escaped entities: they must be
	// dropped, while the escapable punctuation still becomes an entity and the TAB survives.
	name := "w\x01i\x1fl\tg&<>\"'"
	buf := threemf_encode(&m, name)
	defer delete(buf)
	if !testing.expect(t, len(buf) > 0, "3mf encode must succeed") {
		return
	}
	xml := threemf_test_model_payload(buf)
	if !testing.expect(t, len(xml) > 0, "3D/3dmodel.model payload must exist") {
		return
	}

	want_name := `name="wil` + "\t" + `g&amp;&lt;&gt;&quot;&apos;"`
	testing.expect(t, threemf_test_contains(xml, want_name), "object name must be escaped with C0 controls removed")
	testing.expect(t, !threemf_test_contains(xml, "\x01"), "0x01 must not reach the XML")
	testing.expect(t, !threemf_test_contains(xml, "\x1f"), "0x1F must not reach the XML")
}
