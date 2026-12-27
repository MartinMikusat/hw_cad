package mesh

import "core:fmt"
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

// IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320), bitwise so no table is allocated.
threemf_crc32 :: proc(data: string) -> u32 {
	crc := u32(0xFFFFFFFF)
	for i := 0; i < len(data); i += 1 {
		crc ~= u32(data[i])
		for _ in 0 ..< 8 {
			if crc & 1 != 0 {
				crc = (crc >> 1) ~ u32(0xEDB88320)
			} else {
				crc >>= 1
			}
		}
	}
	return ~crc
}

// Minimal XML escaping for the object name attribute.
@(private = "file")
threemf_xml_escape :: proc(sb: ^strings.Builder, s: string) {
	for i := 0; i < len(s); i += 1 {
		switch s[i] {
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
		case:
			strings.write_string(sb, s[i:i + 1])
		}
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

// `3D/3dmodel.model` — millimetre-unit model with one indexed mesh object and a build item.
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
	for i := 0; i < len(w.vx); i += 1 {
		fmt.sbprintf(
			sb,
			`<vertex x="%.6g" y="%.6g" z="%.6g"/>` + "\n",
			w.vx[i],
			w.vy[i],
			w.vz[i],
		)
	}
	strings.write_string(sb, "</vertices>\n<triangles>\n")
	tc := len(w.idx) / 3
	for t := 0; t < tc; t += 1 {
		fmt.sbprintf(
			sb,
			`<triangle v1="%d" v2="%d" v3="%d"/>` + "\n",
			w.idx[t * 3 + 0],
			w.idx[t * 3 + 1],
			w.idx[t * 3 + 2],
		)
	}
	strings.write_string(sb, "</triangles>\n</mesh>\n</object>\n</resources>\n")
	strings.write_string(sb, `<build><item objectid="1"/></build>` + "\n")
	strings.write_string(sb, "</model>\n")
}

// Copy a payload string into dst[p..p+len(s)).
@(private = "file")
threemf_copy :: proc(dst: []byte, off: int, s: string) {
	for i := 0; i < len(s); i += 1 {
		dst[off + i] = s[i]
	}
}

// Encode m as an uncompressed 3MF archive. Vertices are welded so the stored mesh is minimal
// and watertight-indexed. Returns nil for a nil or degenerately small mesh.
threemf_encode :: proc(m: ^Tri_Mesh, name := "hw_cad_part", allocator := context.allocator) -> []byte {
	if m == nil || len(m.vx) == 0 || len(m.idx) < 3 {
		return nil
	}
	if len(m.vy) != len(m.vx) || len(m.vz) != len(m.vx) {
		return nil
	}

	// Weld on a tight tolerance, scratch-backed so no heap churn escapes this call.
	w := mesh_weld_vertices(m, f64(1e-4), context.temp_allocator)
	defer mesh_destroy(&w)
	if len(w.vx) == 0 || len(w.idx) < 3 {
		return nil
	}

	sb_ct := strings.builder_make(allocator)
	defer strings.builder_destroy(&sb_ct)
	threemf_write_content_types(&sb_ct)

	sb_rels := strings.builder_make(allocator)
	defer strings.builder_destroy(&sb_rels)
	threemf_write_rels(&sb_rels)

	sb_model := strings.builder_make(allocator)
	defer strings.builder_destroy(&sb_model)
	threemf_write_model(&sb_model, &w, name)

	entries := [3]Threemf_Entry {
		{name = THREEMF_PART_CONTENT_TYPES, data = strings.to_string(sb_ct)},
		{name = THREEMF_PART_RELS, data = strings.to_string(sb_rels)},
		{name = THREEMF_PART_MODEL, data = strings.to_string(sb_model)},
	}
	for i := 0; i < len(entries); i += 1 {
		entries[i].crc = threemf_crc32(entries[i].data)
	}

	// Layout: local headers + payloads, then the central directory, then the EOCD record.
	local_bytes := 0
	central_bytes := 0
	for e in entries {
		local_bytes += THREEMF_LOCAL_HEADER_BYTES + len(e.name) + len(e.data)
		central_bytes += THREEMF_CENTRAL_HEADER_BYTES + len(e.name)
	}
	central_off := local_bytes
	total := local_bytes + central_bytes + THREEMF_EOCD_BYTES

	out := make([]byte, total, allocator)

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
		threemf_put_u32(out, p + 18, u32(len(e.data)))
		threemf_put_u32(out, p + 22, u32(len(e.data)))
		threemf_put_u16(out, p + 26, u16(len(e.name)))
		threemf_put_u16(out, p + 28, u16(0)) // extra field length
		name_off := p + THREEMF_LOCAL_HEADER_BYTES
		threemf_copy(out, name_off, e.name)
		data_off := name_off + len(e.name)
		threemf_copy(out, data_off, e.data)
		p = data_off + len(e.data)
	}

	cd := central_off
	for e, i in entries {
		threemf_put_u32(out, cd + 0, THREEMF_ZIP_CENTRAL)
		threemf_put_u16(out, cd + 4, THREEMF_ZIP_VERSION) // version made by
		threemf_put_u16(out, cd + 6, THREEMF_ZIP_VERSION) // version needed
		threemf_put_u16(out, cd + 8, u16(0)) // flags
		threemf_put_u16(out, cd + 10, THREEMF_ZIP_METHOD_STORED)
		threemf_put_u16(out, cd + 12, THREEMF_DOS_TIME)
		threemf_put_u16(out, cd + 14, THREEMF_DOS_DATE)
		threemf_put_u32(out, cd + 16, e.crc)
		threemf_put_u32(out, cd + 20, u32(len(e.data)))
		threemf_put_u32(out, cd + 24, u32(len(e.data)))
		threemf_put_u16(out, cd + 28, u16(len(e.name)))
		threemf_put_u16(out, cd + 30, u16(0)) // extra length
		threemf_put_u16(out, cd + 32, u16(0)) // comment length
		threemf_put_u16(out, cd + 34, u16(0)) // disk number start
		threemf_put_u16(out, cd + 36, u16(0)) // internal attributes
		threemf_put_u32(out, cd + 38, u32(0)) // external attributes
		threemf_put_u32(out, cd + 42, u32(offsets[i]))
		threemf_copy(out, cd + THREEMF_CENTRAL_HEADER_BYTES, e.name)
		cd += THREEMF_CENTRAL_HEADER_BYTES + len(e.name)
	}

	eocd := total - THREEMF_EOCD_BYTES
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
	buf := threemf_encode(m, name, context.allocator)
	if len(buf) == 0 {
		return false
	}
	defer delete(buf)
	return os.write_entire_file_from_bytes(path, buf) == nil
}
