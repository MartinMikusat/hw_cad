package mesh

import "core:mem"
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
