package mesh

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Pure-Odin 3MF (`.3mf`) model archive exporter for Tri_Mesh.
// Wiring: Companion to stl.odin / glb_export.odin; consumed by CLI and MCP export paths.
// The archive is an OPC ZIP written with STORED (method 0) entries so no compressor is needed;
// every byte, CRC, offset, and count is derived from explicit allocator-owned buffers.

// ZIP signatures (little-endian on disk).
THREEMF_ZIP_LOCAL :: u32(0x04034b50)
THREEMF_ZIP_CENTRAL :: u32(0x02014b50)
THREEMF_ZIP_EOCD :: u32(0x06054b50)

// Local header is 30 bytes, central directory header is 46 bytes, EOCD is 22 bytes.
THREEMF_LOCAL_HEADER_BYTES :: int(30)
THREEMF_CENTRAL_HEADER_BYTES :: int(46)
THREEMF_EOCD_BYTES :: int(22)

// Version needed / made-by: 2.0 (STORED support level).
THREEMF_ZIP_VERSION :: u16(20)
THREEMF_ZIP_METHOD_STORED :: u16(0)
// Fixed MS-DOS timestamp: 1980-01-01 00:00:00 (deterministic output, no wall clock).
THREEMF_DOS_TIME :: u16(0x0000)
THREEMF_DOS_DATE :: u16(0x0021)

// Part names in the order they are written into the archive.
THREEMF_PART_CONTENT_TYPES :: string("[Content_Types].xml")
THREEMF_PART_RELS :: string("_rels/.rels")
THREEMF_PART_MODEL :: string("3D/3dmodel.model")

// One archive member: fixed ASCII name plus its uncompressed payload.
Threemf_Entry :: struct {
	name: string,
	data: string,
	crc:  u32,
}

// Write a u16 little-endian at dst[off..off+2).
@(private = "file")
threemf_put_u16 :: proc(dst: []byte, off: int, v: u16) {
	dst[off + 0] = byte(v & 0xFF)
	dst[off + 1] = byte((v >> 8) & 0xFF)
}

// Write a u32 little-endian at dst[off..off+4).
@(private = "file")
threemf_put_u32 :: proc(dst: []byte, off: int, v: u32) {
	dst[off + 0] = byte(v & 0xFF)
	dst[off + 1] = byte((v >> 8) & 0xFF)
	dst[off + 2] = byte((v >> 16) & 0xFF)
	dst[off + 3] = byte((v >> 24) & 0xFF)
}

// 256-entry IEEE 802.3 CRC-32 table for reflected polynomial 0xEDB88320 (no init, no allocation):
// one lookup + shift per input byte instead of eight conditional branches.
@(private = "file")
@(rodata)
threemf_crc32_table := [256]u32{
	0x00000000, 0x77073096, 0xee0e612c, 0x990951ba,
	0x076dc419, 0x706af48f, 0xe963a535, 0x9e6495a3,
	0x0edb8832, 0x79dcb8a4, 0xe0d5e91e, 0x97d2d988,
	0x09b64c2b, 0x7eb17cbd, 0xe7b82d07, 0x90bf1d91,
	0x1db71064, 0x6ab020f2, 0xf3b97148, 0x84be41de,
	0x1adad47d, 0x6ddde4eb, 0xf4d4b551, 0x83d385c7,
	0x136c9856, 0x646ba8c0, 0xfd62f97a, 0x8a65c9ec,
	0x14015c4f, 0x63066cd9, 0xfa0f3d63, 0x8d080df5,
	0x3b6e20c8, 0x4c69105e, 0xd56041e4, 0xa2677172,
	0x3c03e4d1, 0x4b04d447, 0xd20d85fd, 0xa50ab56b,
	0x35b5a8fa, 0x42b2986c, 0xdbbbc9d6, 0xacbcf940,
	0x32d86ce3, 0x45df5c75, 0xdcd60dcf, 0xabd13d59,
	0x26d930ac, 0x51de003a, 0xc8d75180, 0xbfd06116,
	0x21b4f4b5, 0x56b3c423, 0xcfba9599, 0xb8bda50f,
	0x2802b89e, 0x5f058808, 0xc60cd9b2, 0xb10be924,
	0x2f6f7c87, 0x58684c11, 0xc1611dab, 0xb6662d3d,
	0x76dc4190, 0x01db7106, 0x98d220bc, 0xefd5102a,
	0x71b18589, 0x06b6b51f, 0x9fbfe4a5, 0xe8b8d433,
	0x7807c9a2, 0x0f00f934, 0x9609a88e, 0xe10e9818,
	0x7f6a0dbb, 0x086d3d2d, 0x91646c97, 0xe6635c01,
	0x6b6b51f4, 0x1c6c6162, 0x856530d8, 0xf262004e,
	0x6c0695ed, 0x1b01a57b, 0x8208f4c1, 0xf50fc457,
	0x65b0d9c6, 0x12b7e950, 0x8bbeb8ea, 0xfcb9887c,
	0x62dd1ddf, 0x15da2d49, 0x8cd37cf3, 0xfbd44c65,
	0x4db26158, 0x3ab551ce, 0xa3bc0074, 0xd4bb30e2,
	0x4adfa541, 0x3dd895d7, 0xa4d1c46d, 0xd3d6f4fb,
	0x4369e96a, 0x346ed9fc, 0xad678846, 0xda60b8d0,
	0x44042d73, 0x33031de5, 0xaa0a4c5f, 0xdd0d7cc9,
	0x5005713c, 0x270241aa, 0xbe0b1010, 0xc90c2086,
	0x5768b525, 0x206f85b3, 0xb966d409, 0xce61e49f,
	0x5edef90e, 0x29d9c998, 0xb0d09822, 0xc7d7a8b4,
	0x59b33d17, 0x2eb40d81, 0xb7bd5c3b, 0xc0ba6cad,
	0xedb88320, 0x9abfb3b6, 0x03b6e20c, 0x74b1d29a,
	0xead54739, 0x9dd277af, 0x04db2615, 0x73dc1683,
	0xe3630b12, 0x94643b84, 0x0d6d6a3e, 0x7a6a5aa8,
	0xe40ecf0b, 0x9309ff9d, 0x0a00ae27, 0x7d079eb1,
	0xf00f9344, 0x8708a3d2, 0x1e01f268, 0x6906c2fe,
	0xf762575d, 0x806567cb, 0x196c3671, 0x6e6b06e7,
	0xfed41b76, 0x89d32be0, 0x10da7a5a, 0x67dd4acc,
	0xf9b9df6f, 0x8ebeeff9, 0x17b7be43, 0x60b08ed5,
	0xd6d6a3e8, 0xa1d1937e, 0x38d8c2c4, 0x4fdff252,
	0xd1bb67f1, 0xa6bc5767, 0x3fb506dd, 0x48b2364b,
	0xd80d2bda, 0xaf0a1b4c, 0x36034af6, 0x41047a60,
	0xdf60efc3, 0xa867df55, 0x316e8eef, 0x4669be79,
	0xcb61b38c, 0xbc66831a, 0x256fd2a0, 0x5268e236,
	0xcc0c7795, 0xbb0b4703, 0x220216b9, 0x5505262f,
	0xc5ba3bbe, 0xb2bd0b28, 0x2bb45a92, 0x5cb36a04,
	0xc2d7ffa7, 0xb5d0cf31, 0x2cd99e8b, 0x5bdeae1d,
	0x9b64c2b0, 0xec63f226, 0x756aa39c, 0x026d930a,
	0x9c0906a9, 0xeb0e363f, 0x72076785, 0x05005713,
	0x95bf4a82, 0xe2b87a14, 0x7bb12bae, 0x0cb61b38,
	0x92d28e9b, 0xe5d5be0d, 0x7cdcefb7, 0x0bdbdf21,
	0x86d3d2d4, 0xf1d4e242, 0x68ddb3f8, 0x1fda836e,
	0x81be16cd, 0xf6b9265b, 0x6fb077e1, 0x18b74777,
	0x88085ae6, 0xff0f6a70, 0x66063bca, 0x11010b5c,
	0x8f659eff, 0xf862ae69, 0x616bffd3, 0x166ccf45,
	0xa00ae278, 0xd70dd2ee, 0x4e048354, 0x3903b3c2,
	0xa7672661, 0xd06016f7, 0x4969474d, 0x3e6e77db,
	0xaed16a4a, 0xd9d65adc, 0x40df0b66, 0x37d83bf0,
	0xa9bcae53, 0xdebb9ec5, 0x47b2cf7f, 0x30b5ffe9,
	0xbdbdf21c, 0xcabac28a, 0x53b39330, 0x24b4a3a6,
	0xbad03605, 0xcdd70693, 0x54de5729, 0x23d967bf,
	0xb3667a2e, 0xc4614ab8, 0x5d681b02, 0x2a6f2b94,
	0xb40bbe37, 0xc30c8ea1, 0x5a05df1b, 0x2d02ef8d,
}

// IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320) via the 256-entry table above.
threemf_crc32 :: proc(data: string) -> u32 {
	crc := u32(0xFFFFFFFF)
	for i := 0; i < len(data); i += 1 {
		crc = threemf_crc32_table[(crc ~ u32(data[i])) & 0xFF] ~ (crc >> 8)
	}
	return ~crc
}

// True when v survives an XML float round trip (no NaN, no ±Inf).
@(private = "file")
threemf_finite_f32 :: #force_inline proc(v: f32) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Canonicalise an f32 for XML output: non-finite values collapse to zero so the model part can
// never carry an unparsable `nan`/`inf` token, and negative zero becomes positive zero so the
// archive is byte-identical regardless of which producer built the mesh.
@(private = "file")
threemf_xml_f32 :: #force_inline proc(v: f32) -> f32 {
	if !threemf_finite_f32(v) {
		return f32(0)
	}
	return v == 0 ? f32(0) : v
}

// Strict UTF-8 decode of one scalar value starting at s[i]. Returns a negative rune with size 1
// when the sequence is truncated, overlong, out of range, or a surrogate: those forms cannot
// appear in an XML 1.0 document, so the escaper drops them one byte at a time.
@(private = "file")
threemf_xml_decode :: proc(s: string, i: int) -> (cp: rune, size: int) {
	if i < 0 || i >= len(s) {
		return rune(-1), 1
	}
	b0 := u32(s[i])
	if b0 < 0x80 {
		return rune(b0), 1
	}
	n := 0
	acc := u32(0)
	switch {
	case b0 & 0xE0 == 0xC0:
		n, acc = 2, b0 & 0x1F
	case b0 & 0xF0 == 0xE0:
		n, acc = 3, b0 & 0x0F
	case b0 & 0xF8 == 0xF0:
		n, acc = 4, b0 & 0x07
	case:
		return rune(-1), 1
	}
	if n > len(s) - i {
		return rune(-1), 1
	}
	for k in 1 ..< n {
		b := u32(s[i + k])
		if b & 0xC0 != 0x80 {
			return rune(-1), 1
		}
		acc = (acc << 6) | (b & 0x3F)
	}
	if (n == 2 && acc < 0x80) || (n == 3 && acc < 0x800) || (n == 4 && acc < 0x10000) || acc > 0x10FFFF {
		return rune(-1), 1
	}
	return rune(acc), n
}

// True when the code point is in the XML 1.0 `Char` production. TAB/LF/CR are the only C0
// controls allowed; DEL, the C1 range, surrogates, and the noncharacter blocks are excluded.
@(private = "file")
threemf_xml_rune_ok :: proc(cp: rune) -> bool {
	if cp < 0 {
		return false
	}
	if cp == '\t' || cp == '\n' || cp == '\r' {
		return true
	}
	if cp < 0x20 || cp == 0x7F {
		return false
	}
	if cp >= 0x80 && cp <= 0x9F {
		return false
	}
	if cp >= 0xD800 && cp <= 0xDFFF {
		return false
	}
	if cp >= 0xFDD0 && cp <= 0xFDEF {
		return false
	}
	if cp > 0x10FFFF {
		return false
	}
	// U+xFFFE / U+xFFFF are noncharacters in every plane.
	if cp & 0xFFFE == 0xFFFE {
		return false
	}
	return true
}

// XML escaping for the object name attribute. Metacharacters become entities; every byte that
// cannot be represented in a 1.0 document (invalid UTF-8, C0/DEL/C1 controls, surrogates,
// noncharacters) is dropped so the part always parses and never carries a raw control byte.
// CR/LF are written as character references because attribute-value normalisation would fold a
// literal one into a space and the name would no longer round-trip; TAB stays literal, which is
// the byte existing consumers of this attribute match on.
@(private = "file")
threemf_xml_escape :: proc(sb: ^strings.Builder, s: string) {
	i := 0
	for i < len(s) {
		cp, size := threemf_xml_decode(s, i)
		if size < 1 || size > len(s) - i {
			size = 1
		}
		if threemf_xml_rune_ok(cp) {
			switch cp {
			case '&':
				strings.write_string(sb, "&amp;")
			case '<':
				strings.write_string(sb, "&lt;")
			case '>':
				strings.write_string(sb, "&gt;")
			case '"':
				strings.write_string(sb, "&quot;")
			case '\'':
				strings.write_string(sb, "&apos;")
			case '\r':
				strings.write_string(sb, "&#13;")
			case '\n':
				strings.write_string(sb, "&#10;")
			case:
				strings.write_string(sb, s[i:i + size])
			}
		}
		i += size
	}
}

// `[Content_Types].xml` — declares the relationship and 3D model part types.
@(private = "file")
threemf_write_content_types :: proc(sb: ^strings.Builder) {
	strings.write_string(sb, `<?xml version="1.0" encoding="UTF-8"?>` + "\n")
	strings.write_string(
		sb,
		`<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">` + "\n",
	)
	strings.write_string(
		sb,
		`<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>` +
		"\n",
	)
	strings.write_string(
		sb,
		`<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>` +
		"\n",
	)
	strings.write_string(sb, "</Types>\n")
}

// `_rels/.rels` — points the package root at the 3D model part.
@(private = "file")
threemf_write_rels :: proc(sb: ^strings.Builder) {
	strings.write_string(sb, `<?xml version="1.0" encoding="UTF-8"?>` + "\n")
	strings.write_string(
		sb,
		`<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">` +
		"\n",
	)
	strings.write_string(
		sb,
		`<Relationship Target="/3D/3dmodel.model" Id="rel0"` +
		` Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>` +
		"\n",
	)
	strings.write_string(sb, "</Relationships>\n")
}

// Byte budget for the `3D/3dmodel.model` part, shared by the pre-weld ZIP32 size check and the
// model builder's initial capacity so the two can never disagree. A vertex line is ~72 bytes and
// a triangle line up to 60 at worst-case 10-digit indices, plus 512 for the fixed XML
// and name_len * 6 for worst-case attribute escaping. All products use i64 so a huge mesh cannot
// wrap into a small budget, and a budget beyond the ZIP32 u32 limit is rejected rather than
// truncated. `ok` is false when the estimate cannot be represented.
@(private = "file")
threemf_model_cap :: proc(vertex_count: int, tri_count: int, name_len: int) -> (cap: int, ok: bool) {
	total := i64(vertex_count) * 72 + i64(tri_count) * 60 + i64(name_len) * 6 + 512
	if total < 0 || total > i64(max(u32)) || total > i64(max(int)) {
		return 0, false
	}
	return int(total), true
}

// Worst-case `<triangle v1="4294967295" v2="4294967295" v3="4294967295"/>` plus the newline:
// 14 + 10 + 6 + 10 + 6 + 10 + 4 = 60 bytes, rounded up to the next multiple of 8.
THREEMF_TRIANGLE_LINE_MAX :: int(64)

// Append the decimal form of v to dst at off and return the offset just past it. Digits come out
// of a reversed stack buffer, so a triangle line costs three u32 divides instead of a format-string
// parse plus interface boxing per element. The caller must have reserved the space.
@(private = "file")
threemf_append_dec :: proc(dst: []byte, off: int, v: u32) -> (next: int) {
	digits: [10]u8
	d := 0
	x := v
	for {
		digits[d] = u8('0' + x % 10)
		d += 1
		x /= 10
		if x == 0 {
			break
		}
	}
	for k := 0; k < d; k += 1 {
		dst[off + k] = digits[d - 1 - k]
	}
	return off + d
}

// Format `<triangle v1=".." v2=".." v3=".."/>\n` into dst (at least THREEMF_TRIANGLE_LINE_MAX
// bytes) and return the line length, so the builder pays exactly one growth check per line.
@(private = "file")
threemf_triangle_line :: proc(dst: []byte, v1: u32, v2: u32, v3: u32) -> (n: int) {
	assert(len(dst) >= THREEMF_TRIANGLE_LINE_MAX, "threemf_triangle_line needs 64 bytes of scratch")
	off := copy(dst[0:], `<triangle v1="`)
	off = threemf_append_dec(dst, off, v1)
	off += copy(dst[off:], `" v2="`)
	off = threemf_append_dec(dst, off, v2)
	off += copy(dst[off:], `" v3="`)
	off = threemf_append_dec(dst, off, v3)
	off += copy(dst[off:], "\"/>\n")
	return off
}

// `3D/3dmodel.model` — millimetre-unit model with one indexed mesh object and a build item.
// Coordinates use `%.9g` so every f32 survives the text round trip bit-exactly; each line is
// formatted into a stack buffer so the builder only pays its growth check once per line.
@(private = "file")
threemf_write_model :: proc(sb: ^strings.Builder, w: ^Tri_Mesh, name: string) {
	strings.write_string(sb, `<?xml version="1.0" encoding="UTF-8"?>` + "\n")
	strings.write_string(
		sb,
		`<model unit="millimeter" xml:lang="en-US"` +
		` xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">` +
		"\n",
	)
	strings.write_string(sb, "<resources>\n")
	strings.write_string(sb, `<object id="1" type="model" name="`)
	threemf_xml_escape(sb, name)
	strings.write_string(sb, `">` + "\n")
	strings.write_string(sb, "<mesh>\n<vertices>\n")
	line_buf: [128]u8
	for i := 0; i < len(w.vx); i += 1 {
		s := fmt.bprintf(
			line_buf[:],
			`<vertex x="%.9g" y="%.9g" z="%.9g"/>` + "\n",
			threemf_xml_f32(w.vx[i]),
			threemf_xml_f32(w.vy[i]),
			threemf_xml_f32(w.vz[i]),
		)
		// A truncated format (buffer too small) yields nothing: skip it instead of writing a
		// malformed line into the part.
		if len(s) > 0 {
			strings.write_string(sb, s)
		}
	}
	strings.write_string(sb, "</vertices>\n<triangles>\n")
	tc := len(w.idx) / 3
	for t := 0; t < tc; t += 1 {
		n := threemf_triangle_line(line_buf[:], w.idx[t * 3 + 0], w.idx[t * 3 + 1], w.idx[t * 3 + 2])
		if n > 0 {
			strings.write_string(sb, string(line_buf[:n]))
		}
	}
	strings.write_string(sb, "</triangles>\n</mesh>\n</object>\n</resources>\n")
	strings.write_string(sb, `<build><item objectid="1"/></build>` + "\n")
	strings.write_string(sb, "</model>\n")
}

// Encode m as an uncompressed 3MF archive. Vertices are welded so the stored mesh is minimal
// and watertight-indexed. Returns nil for a nil or degenerately small mesh, for a SoA layout
// mismatch (vy/vz shorter than vx, indices outside the vertex array, cached triangle count
// exceeding the index buffer), for non-finite vertex coordinates, or when the archive would
// exceed the ZIP32 field limits.
threemf_encode :: proc(m: ^Tri_Mesh, name := "hw_cad_part", allocator := context.allocator) -> []byte {
	if allocator.procedure == nil || m == nil || len(m.vx) == 0 || len(m.idx) < 3 {
		return nil
	}
	if len(m.vy) != len(m.vx) || len(m.vz) != len(m.vx) {
		return nil
	}
	// A positive cached triangle count is authoritative: it may describe fewer triangles than
	// `len(idx)` holds when the tail of the buffer is scratch, so honour it and slice. A
	// non-positive count means "not computed yet" (hand-built meshes leave it at 0), in which case
	// the index buffer alone defines the surface — and a truncated final triangle then means the
	// export could not be faithful, so reject instead of silently dropping it.
	src_tri_count := 0
	if m.tri_count > 0 {
		// `tri_count * 3` must fit an int and stay inside the index buffer; a cached count that
		// overruns either would make the export silently short or out of bounds.
		if m.tri_count > max(int) / 3 || m.tri_count * 3 > len(m.idx) {
			return nil
		}
		src_tri_count = m.tri_count
	} else {
		if len(m.idx) % 3 != 0 {
			return nil
		}
		src_tri_count = len(m.idx) / 3
	}
	if src_tri_count < 1 {
		return nil
	}
	// Reject anything whose model part cannot fit the ZIP32 u32 size fields *before* allocating or
	// welding: the welded mesh is never larger than the source, so this bound also holds later.
	if _, cap_ok := threemf_model_cap(len(m.vx), src_tri_count, len(name)); !cap_ok {
		return nil
	}
	// NaN/Inf would print as `nan`/`inf` and produce a model part no consumer can parse. The
	// weld below only averages these finite inputs in f64, so the welded copy stays finite too.
	for i := 0; i < len(m.vx); i += 1 {
		x, y, z := m.vx[i], m.vy[i], m.vz[i]
		if !threemf_finite_f32(x) || !threemf_finite_f32(y) || !threemf_finite_f32(z) {
			return nil
		}
	}

	// 3MF triangle indices are 0-based and must address an existing vertex of the same object.
	// Corrupt indices cannot be repaired by welding — the weld would silently drop the affected
	// triangles — so validate the whole index buffer against the source vertices *before* welding.
	// The shallow `src` view only narrows `idx`/`tri_count`; it owns nothing and is never destroyed.
	src := m^
	src.idx = m.idx[:src_tri_count * 3]
	src.tri_count = src_tri_count
	src_vertex_count := u64(len(src.vx))
	for i := 0; i < len(src.idx); i += 1 {
		if u64(src.idx[i]) >= src_vertex_count {
			return nil
		}
	}

	// Weld on a tight tolerance, scratch-backed so no heap churn escapes this call.
	w := mesh_weld_vertices(&src, f64(1e-4), context.temp_allocator)
	defer mesh_destroy(&w)
	if len(w.vx) == 0 || len(w.idx) < 3 {
		return nil
	}
	if len(w.vy) != len(w.vx) || len(w.vz) != len(w.vx) {
		return nil
	}
	tri_count := len(w.idx) / 3
	if tri_count < 1 {
		return nil
	}
	// Re-validate the welded copy: the remap is only as trustworthy as the weld itself.
	vertex_count := u64(len(w.vx))
	for i := 0; i < tri_count * 3; i += 1 {
		if u64(w.idx[i]) >= vertex_count {
			return nil
		}
	}

	sb_ct := strings.builder_make_len_cap(0, 512, allocator)
	defer strings.builder_destroy(&sb_ct)
	threemf_write_content_types(&sb_ct)

	sb_rels := strings.builder_make_len_cap(0, 512, allocator)
	defer strings.builder_destroy(&sb_rels)
	threemf_write_rels(&sb_rels)

	// Pre-size the model part from the welded vertex/triangle counts, through the same budget
	// helper used above, so the builder never reallocates mid-line while streaming out several
	// hundred thousand elements.
	model_cap, model_cap_ok := threemf_model_cap(len(w.vx), tri_count, len(name))
	if !model_cap_ok {
		return nil
	}
	sb_model := strings.builder_make_len_cap(0, model_cap, allocator)
	defer strings.builder_destroy(&sb_model)
	threemf_write_model(&sb_model, &w, name)

	entries := [3]Threemf_Entry {
		{name = THREEMF_PART_CONTENT_TYPES, data = strings.to_string(sb_ct)},
		{name = THREEMF_PART_RELS, data = strings.to_string(sb_rels)},
		{name = THREEMF_PART_MODEL, data = strings.to_string(sb_model)},
	}
	// Payload lengths and CRCs are captured before any builder is released: the model builder is
	// destroyed as soon as its bytes are copied into `out`, so its string must not be read after
	// that point.
	data_lens: [3]int
	for e, i in entries {
		data_lens[i] = len(e.data)
		entries[i].crc = threemf_crc32(e.data)
	}

	// Layout: local headers + payloads, then the central directory, then the EOCD record.
	// Every count/size/offset lands in a ZIP32 u32 field (names in a u16 field), so accumulate in
	// i64 and reject anything that would truncate a field instead of writing a corrupt archive.
	local_bytes := i64(0)
	central_bytes := i64(0)
	for e, i in entries {
		if len(e.name) == 0 || len(e.name) > int(max(u16)) || i64(data_lens[i]) > i64(max(u32)) {
			return nil
		}
		local_bytes += i64(THREEMF_LOCAL_HEADER_BYTES + len(e.name) + data_lens[i])
		central_bytes += i64(THREEMF_CENTRAL_HEADER_BYTES + len(e.name))
	}
	central_off := local_bytes
	total := local_bytes + central_bytes + i64(THREEMF_EOCD_BYTES)
	if total > i64(max(u32)) || central_bytes > i64(max(u32)) || central_off > i64(max(u32)) {
		return nil
	}
	if total < i64(THREEMF_EOCD_BYTES) {
		return nil
	}

	out := make([]byte, int(total), allocator)

	offsets: [3]int
	p := 0
	for e, i in entries {
		offsets[i] = p
		threemf_put_u32(out, p + 0, THREEMF_ZIP_LOCAL)
		threemf_put_u16(out, p + 4, THREEMF_ZIP_VERSION)
		threemf_put_u16(out, p + 6, u16(0)) // general purpose flags
		threemf_put_u16(out, p + 8, THREEMF_ZIP_METHOD_STORED)
		threemf_put_u16(out, p + 10, THREEMF_DOS_TIME)
		threemf_put_u16(out, p + 12, THREEMF_DOS_DATE)
		threemf_put_u32(out, p + 14, e.crc)
		threemf_put_u32(out, p + 18, u32(data_lens[i]))
		threemf_put_u32(out, p + 22, u32(data_lens[i]))
		threemf_put_u16(out, p + 26, u16(len(e.name)))
		threemf_put_u16(out, p + 28, u16(0)) // extra field length
		name_off := p + THREEMF_LOCAL_HEADER_BYTES
		copy(out[name_off:], e.name)
		data_off := name_off + len(e.name)
		copy(out[data_off:], e.data)
		p = data_off + data_lens[i]
	}
	// The model payload — by far the largest of the three — now lives inside `out`, so its builder
	// is released here instead of being held live next to `out` until the function returns. The
	// builder is reset so the deferred destroy above stays a no-op, and the entry keeps no
	// dangling string: only `data_lens` is consulted from here on.
	strings.builder_destroy(&sb_model)
	sb_model = strings.Builder{}
	entries[2].data = ""
	// The local-header walk must land exactly where the central directory begins; a mismatch
	// would produce offsets that no unpacker could follow.
	if p != int(central_off) {
		delete(out, allocator)
		return nil
	}

	cd := int(central_off)
	for e, i in entries {
		threemf_put_u32(out, cd + 0, THREEMF_ZIP_CENTRAL)
		threemf_put_u16(out, cd + 4, THREEMF_ZIP_VERSION) // version made by
		threemf_put_u16(out, cd + 6, THREEMF_ZIP_VERSION) // version needed
		threemf_put_u16(out, cd + 8, u16(0)) // flags
		threemf_put_u16(out, cd + 10, THREEMF_ZIP_METHOD_STORED)
		threemf_put_u16(out, cd + 12, THREEMF_DOS_TIME)
		threemf_put_u16(out, cd + 14, THREEMF_DOS_DATE)
		threemf_put_u32(out, cd + 16, e.crc)
		threemf_put_u32(out, cd + 20, u32(data_lens[i]))
		threemf_put_u32(out, cd + 24, u32(data_lens[i]))
		threemf_put_u16(out, cd + 28, u16(len(e.name)))
		threemf_put_u16(out, cd + 30, u16(0)) // extra length
		threemf_put_u16(out, cd + 32, u16(0)) // comment length
		threemf_put_u16(out, cd + 34, u16(0)) // disk number start
		threemf_put_u16(out, cd + 36, u16(0)) // internal attributes
		threemf_put_u32(out, cd + 38, u32(0)) // external attributes
		threemf_put_u32(out, cd + 42, u32(offsets[i]))
		copy(out[cd + THREEMF_CENTRAL_HEADER_BYTES:], e.name)
		cd += THREEMF_CENTRAL_HEADER_BYTES + len(e.name)
	}

	eocd := int(total) - THREEMF_EOCD_BYTES
	// The central directory must end exactly where the EOCD record starts.
	if cd != eocd {
		delete(out, allocator)
		return nil
	}
	threemf_put_u32(out, eocd + 0, THREEMF_ZIP_EOCD)
	threemf_put_u16(out, eocd + 4, u16(0)) // this disk
	threemf_put_u16(out, eocd + 6, u16(0)) // disk with central directory
	threemf_put_u16(out, eocd + 8, u16(len(entries)))
	threemf_put_u16(out, eocd + 10, u16(len(entries)))
	threemf_put_u32(out, eocd + 12, u32(central_bytes))
	threemf_put_u32(out, eocd + 16, u32(central_off))
	threemf_put_u16(out, eocd + 20, u16(0)) // comment length

	return out
}

// Write the .3mf encoding of m to path, returning true on success.
threemf_write_file :: proc(path: string, m: ^Tri_Mesh, name := "hw_cad_part") -> bool {
	if len(path) == 0 || m == nil {
		return false
	}
	buf := threemf_encode(m, name, context.allocator)
	if buf == nil {
		return false
	}
	defer delete(buf)
	if len(buf) == 0 {
		return false
	}
	// Write beside the destination and rename over it, so an interrupted or failed write can never
	// truncate a good archive that is already on disk. The scratch name is released on both paths.
	tmp_path := strings.concatenate({path, ".tmp"}, context.temp_allocator)
	defer delete(tmp_path, context.temp_allocator)
	if os.write_entire_file_from_bytes(tmp_path, buf) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	if os.rename(tmp_path, path) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	return true
}
