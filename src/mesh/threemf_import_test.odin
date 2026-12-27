package mesh

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

// Role: Tests for the pure-Odin 3MF (ZIP STORED) importer in threemf_import.odin.
// The archive under test is produced by threemf_encode, so the importer is exercised against
// the exact byte layout the exporter emits (local headers, CRC-32 fields, model XML).

// Little-endian readers used to re-derive the archive layout independently of the importer.
// Callers keep every offset in bounds before reading.
@(private = "file")
threemf_imp_test_u16 :: proc(b: []byte, off: int) -> u16 {
	return u16(b[off]) | u16(b[off + 1]) << 8
}

@(private = "file")
threemf_imp_test_u32 :: proc(b: []byte, off: int) -> u32 {
	lo := u32(b[off + 0]) | u32(b[off + 1]) << 8
	hi := u32(b[off + 2]) | u32(b[off + 3]) << 8
	return lo | hi << 16
}

// Compares buf[off..off+n) against an ASCII name without allocating.
@(private = "file")
threemf_imp_test_name_eq :: proc(b: []byte, off, n: int, want: string) -> bool {
	if len(want) != n || off < 0 || off + n > len(b) {
		return false
	}
	for i := 0; i < n; i += 1 {
		if b[off + i] != want[i] {
			return false
		}
	}
	return true
}

// One archive member located by walking the local file headers.
ThreeMf_Imp_Test_Part :: struct {
	header_off: int,
	data_off:   int,
	data_len:   int,
}

// Find the `3D/3dmodel.model` local entry in an archive produced by threemf_encode.
@(private = "file")
threemf_imp_test_find_model :: proc(b: []byte) -> (part: ThreeMf_Imp_Test_Part, found: bool) {
	p := 0
	for p + THREEMF_LOCAL_HEADER_BYTES <= len(b) {
		if threemf_imp_test_u32(b, p) != THREEMF_ZIP_LOCAL {
			break
		}
		csize := int(threemf_imp_test_u32(b, p + 18))
		name_len := int(threemf_imp_test_u16(b, p + 26))
		extra_len := int(threemf_imp_test_u16(b, p + 28))
		name_off := p + THREEMF_LOCAL_HEADER_BYTES
		data_off := name_off + name_len + extra_len
		if data_off + csize > len(b) {
			break
		}
		if threemf_imp_test_name_eq(b, name_off, name_len, THREEMF_PART_MODEL) {
			return ThreeMf_Imp_Test_Part{header_off = p, data_off = data_off, data_len = csize}, true
		}
		p = data_off + csize
	}
	return {}, false
}

@(test)
test_threemf_import_box_roundtrip :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	buf := threemf_encode(&src)
	defer delete(buf)
	testing.expect(t, len(buf) > 0, "encode must produce a 3mf archive")

	m, err, ok := threemf_load_bytes(buf, context.allocator, true)
	defer mesh_destroy(&m)
	testing.expectf(t, ok, "3mf import must succeed, got: %s", err)
	if !ok {
		return
	}

	testing.expect_value(t, m.tri_count, 12)
	testing.expect_value(t, len(m.idx), 36)
	testing.expect(t, m.watertight, "imported box must be watertight")

	testing.expectf(
		t,
		math.abs(m.volume_mm3 - 6000.0) < 1e-2,
		"volume %.6f must be 6000.0",
		m.volume_mm3,
	)
	testing.expectf(
		t,
		math.abs(m.surface_area_mm2 - 2200.0) < 1e-2,
		"surface area %.6f must be 2200.0",
		m.surface_area_mm2,
	)

	testing.expect_value(t, m.bounds_min, [3]f32{0, 0, 0})
	testing.expect_value(t, m.bounds_max, [3]f32{10, 20, 30})
}

@(test)
test_threemf_import_crc_mismatch_rejected :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	buf := threemf_encode(&src)
	defer delete(buf)

	part, found := threemf_imp_test_find_model(buf)
	testing.expect(t, found, "encoded archive must contain the 3D/3dmodel.model part")
	testing.expect(t, part.data_len > 8, "model payload must be non-trivial")
	if !found || part.data_len <= 8 {
		return
	}

	// Flip every bit of one payload byte: the ZIP CRC-32 can no longer match.
	buf[part.data_off + part.data_len / 2] ~= 0xFF

	m, err, ok := threemf_load_bytes(buf)
	defer mesh_destroy(&m)
	testing.expect(t, !ok, "a corrupted model payload must be rejected")
	testing.expect_value(t, len(m.idx), 0)
	testing.expect_value(t, len(m.vx), 0)
	testing.expect(
		t,
		strings.contains(err, "CRC"),
		"rejection must name the CRC-32 mismatch it detected",
	)
}

@(test)
test_threemf_import_rejects_bad_archives :: proc(t: ^testing.T) {
	// Empty input.
	m0, err0, ok0 := threemf_load_bytes([]byte{})
	defer mesh_destroy(&m0)
	testing.expect(t, !ok0, "an empty archive must be rejected")
	testing.expect_value(t, len(m0.idx), 0)
	testing.expect(t, strings.contains(err0, "empty"), "empty input must be reported as empty")

	// Not a ZIP at all.
	junk_s := "PK this is definitely not a zip local file header"
	junk := transmute([]byte)junk_s
	m1, err1, ok1 := threemf_load_bytes(junk)
	defer mesh_destroy(&m1)
	testing.expect(t, !ok1, "non-ZIP input must be rejected")
	testing.expect_value(t, len(m1.idx), 0)
	testing.expect(t, strings.contains(err1, "ZIP"), "non-ZIP input must name the ZIP signature")

	// Truncated archive: keep only the first local header's first bytes.
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)
	buf := threemf_encode(&src)
	defer delete(buf)
	short := buf[:THREEMF_LOCAL_HEADER_BYTES + 4]
	m2, err2, ok2 := threemf_load_bytes(short)
	defer mesh_destroy(&m2)
	testing.expect(t, !ok2, "a truncated archive must be rejected")
	testing.expect_value(t, len(m2.idx), 0)
	testing.expect(t, len(err2) > 0, "truncated input must carry a descriptive error")
}

@(test)
test_threemf_import_rejects_compressed_model :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	buf := threemf_encode(&src)
	defer delete(buf)

	part, found := threemf_imp_test_find_model(buf)
	testing.expect(t, found, "encoded archive must contain the 3D/3dmodel.model part")
	if !found {
		return
	}

	// Rewrite method field to ZSTD (93) in both local header (+8) and Central Directory entry (+10).
	buf[part.header_off + 8] = 93
	buf[part.header_off + 9] = 0
	for i := 0; i + 46 <= len(buf); i += 1 {
		if threemf_imp_test_u32(buf, i) == THREEMF_ZIP_CD_FILE_HDR {
			nlen := int(threemf_imp_test_u16(buf, i + 28))
			if threemf_imp_test_name_eq(buf, i + 46, nlen, THREEMF_PART_MODEL) {
				buf[i + 10] = 93
				buf[i + 11] = 0
				break
			}
		}
	}

	m, err, ok := threemf_load_bytes(buf)
	defer mesh_destroy(&m)
	testing.expect(t, !ok, "an unsupported compressed model part must be rejected")
	testing.expect_value(t, len(m.idx), 0)
	testing.expect(
		t,
		strings.contains(err, "ZSTD"),
		"rejection must name the unsupported compression method",
	)
	testing.expect(t, strings.contains(err, "STORED"), "rejection must name the supported method")
	testing.expect(t, strings.contains(err, "DEFLATE"), "rejection must name DEFLATE support")
}

@(test)
test_threemf_import_real_deflate_corpus :: proc(t: ^testing.T) {
	paths := [3]string{
		"../../references/corpus/planetary-nema17/CAD files/Sun Gear V1.3.3mf",
		"../../references/corpus/planetary-nema17/CAD files/Planet Gear V1.3mf",
		"../../references/corpus/planetary-nema17/CAD files/Planetary Gearbox base V1.3mf",
	}
	loaded := 0
	for p in paths {
		if !os.exists(p) { continue }
		m, err, ok := threemf_load_file(p, context.allocator, true)
		defer mesh_destroy(&m)
		testing.expectf(t, ok, "DEFLATE 3MF %s must load, got: %s", p, err)
		if ok {
			testing.expect(t, m.tri_count > 100, "real gear 3MF must contain > 100 tris")
			testing.expect(t, m.volume_mm3 > 0, "real gear 3MF must have positive volume")
			loaded += 1
		}
	}
	// Pass cleanly when optional gitignored corpus is absent; when present all 3 must load.
	if os.exists(paths[0]) {
		testing.expect_value(t, loaded, 3)
	}
}

@(test)
test_threemf_import_no_leaks :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	buf := threemf_encode(&src, "hw_cad_part", alloc)
	testing.expect(t, len(buf) > 0, "tracked 3mf encode must succeed")
	if len(buf) == 0 {
		return
	}

	m, err, ok := threemf_load_bytes(buf, alloc, true)
	testing.expectf(t, ok, "tracked 3mf import must succeed, got: %s", err)
	testing.expect_value(t, m.tri_count, 12)
	mesh_destroy(&m)

	// Failure paths must not leak either.
	bad, bad_err, bad_ok := threemf_load_bytes([]byte{0x50, 0x4B, 0x03}, alloc)
	testing.expect(t, !bad_ok, "malformed tracked input must be rejected")
	testing.expect(t, len(bad_err) > 0, "rejection must carry a message")
	mesh_destroy(&bad)

	delete(buf, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// Little-endian writers, mirroring the export-side helpers (which are file-private).
@(private = "file")
threemf_imp_test_put_u16 :: proc(b: []byte, off: int, v: u16) {
	b[off + 0] = byte(v & 0xFF)
	b[off + 1] = byte((v >> 8) & 0xFF)
}

@(private = "file")
threemf_imp_test_put_u32 :: proc(b: []byte, off: int, v: u32) {
	b[off + 0] = byte(v & 0xFF)
	b[off + 1] = byte((v >> 8) & 0xFF)
	b[off + 2] = byte((v >> 16) & 0xFF)
	b[off + 3] = byte((v >> 24) & 0xFF)
}

@(private = "file")
threemf_imp_test_put_u64 :: proc(b: []byte, off: int, v: u64) {
	threemf_imp_test_put_u32(b, off + 0, u32(v & 0xFFFF_FFFF))
	threemf_imp_test_put_u32(b, off + 4, u32(v >> 32))
}

// Wrap an arbitrary model payload in a minimal single-part STORED 3MF archive, so importer
// regressions can be driven by hand-written XML instead of only round-tripped meshes.
@(private = "file")
threemf_imp_test_archive :: proc(xml: string, allocator := context.allocator) -> []byte {
	name := THREEMF_PART_MODEL
	crc := threemf_crc32(xml)
	payload_len := u32(len(xml))
	total := THREEMF_LOCAL_HEADER_BYTES + len(name) + len(xml) + THREEMF_CENTRAL_HEADER_BYTES + len(name) + THREEMF_EOCD_BYTES
	buf := make([]byte, total, allocator)

	// Local file header.
	threemf_imp_test_put_u32(buf, 0, THREEMF_ZIP_LOCAL)
	threemf_imp_test_put_u16(buf, 4, THREEMF_ZIP_VERSION)
	threemf_imp_test_put_u16(buf, 6, 0) // no data descriptor
	threemf_imp_test_put_u16(buf, 8, THREEMF_ZIP_METHOD_STORED)
	threemf_imp_test_put_u16(buf, 10, THREEMF_DOS_TIME)
	threemf_imp_test_put_u16(buf, 12, THREEMF_DOS_DATE)
	threemf_imp_test_put_u32(buf, 14, crc)
	threemf_imp_test_put_u32(buf, 18, payload_len)
	threemf_imp_test_put_u32(buf, 22, payload_len)
	threemf_imp_test_put_u16(buf, 26, u16(len(name)))
	threemf_imp_test_put_u16(buf, 28, 0)
	name_off := THREEMF_LOCAL_HEADER_BYTES
	for i := 0; i < len(name); i += 1 {
		buf[name_off + i] = name[i]
	}
	data_off := name_off + len(name)
	for i := 0; i < len(xml); i += 1 {
		buf[data_off + i] = xml[i]
	}

	// Central directory entry.
	cd_off := data_off + len(xml)
	threemf_imp_test_put_u32(buf, cd_off + 0, THREEMF_ZIP_CENTRAL)
	threemf_imp_test_put_u16(buf, cd_off + 4, THREEMF_ZIP_VERSION)
	threemf_imp_test_put_u16(buf, cd_off + 6, THREEMF_ZIP_VERSION)
	threemf_imp_test_put_u16(buf, cd_off + 8, 0)
	threemf_imp_test_put_u16(buf, cd_off + 10, THREEMF_ZIP_METHOD_STORED)
	threemf_imp_test_put_u16(buf, cd_off + 12, THREEMF_DOS_TIME)
	threemf_imp_test_put_u16(buf, cd_off + 14, THREEMF_DOS_DATE)
	threemf_imp_test_put_u32(buf, cd_off + 16, crc)
	threemf_imp_test_put_u32(buf, cd_off + 20, payload_len)
	threemf_imp_test_put_u32(buf, cd_off + 24, payload_len)
	threemf_imp_test_put_u16(buf, cd_off + 28, u16(len(name)))
	threemf_imp_test_put_u16(buf, cd_off + 30, 0)
	threemf_imp_test_put_u16(buf, cd_off + 32, 0)
	threemf_imp_test_put_u16(buf, cd_off + 34, 0)
	threemf_imp_test_put_u16(buf, cd_off + 36, 0)
	threemf_imp_test_put_u32(buf, cd_off + 38, 0)
	threemf_imp_test_put_u32(buf, cd_off + 42, 0) // local header offset
	for i := 0; i < len(name); i += 1 {
		buf[cd_off + THREEMF_CENTRAL_HEADER_BYTES + i] = name[i]
	}

	// End of central directory.
	eocd_off := cd_off + THREEMF_CENTRAL_HEADER_BYTES + len(name)
	threemf_imp_test_put_u32(buf, eocd_off + 0, THREEMF_ZIP_EOCD)
	threemf_imp_test_put_u16(buf, eocd_off + 8, 1)
	threemf_imp_test_put_u16(buf, eocd_off + 10, 1)
	threemf_imp_test_put_u32(buf, eocd_off + 12, u32(THREEMF_CENTRAL_HEADER_BYTES + len(name)))
	threemf_imp_test_put_u32(buf, eocd_off + 16, u32(cd_off))
	return buf
}

// A single-triangle model payload with the given `<model ...>` attributes and vertex list.
@(private = "file")
threemf_imp_test_model_xml :: proc(model_attrs: string, body: string) -> string {
	return fmt.tprintf(
		"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model %s xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n%s\n</model>\n",
		model_attrs,
		body,
	)
}

@(test)
test_threemf_import_multi_object_vertex_base :: proc(t: ^testing.T) {
	// Two objects, each with its own three vertices and its own 0-based indices. The second
	// object's triangle must be lifted by the 3-vertex base of the first one.
	body := "<resources>" +
		"<object id=\"1\" type=\"model\"><mesh><vertices>" +
		"<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>" +
		"</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>" +
		"<object id=\"2\" type=\"model\"><mesh><vertices>" +
		"<vertex x=\"0\" y=\"0\" z=\"10\"/><vertex x=\"2\" y=\"0\" z=\"10\"/><vertex x=\"0\" y=\"2\" z=\"10\"/>" +
		"</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>" +
		"</resources><build><item objectid=\"1\"/><item objectid=\"2\"/></build>"
	xml := threemf_imp_test_model_xml("unit=\"millimeter\"", body)
	buf := threemf_imp_test_archive(xml)
	defer delete(buf)

	m, err, ok := threemf_load_bytes(buf, context.allocator, false)
	defer mesh_destroy(&m)
	testing.expectf(t, ok, "multi-object 3MF must load, got: %s", err)
	if !ok {
		return
	}
	testing.expect_value(t, m.tri_count, 2)
	// The second object's vertices live at z = 10 and extend to x/y = 2; a missing per-object
	// base offset would instead reuse the first object's vertices (z = 0, x/y = 1).
	testing.expectf(t, m.bounds_max[2] > 9.9, "bounds_max.z %.4f must reach the second object", m.bounds_max[2])
	testing.expectf(t, m.bounds_max[0] > 1.9, "bounds_max.x %.4f must reach the second object", m.bounds_max[0])
	testing.expectf(t, m.bounds_max[1] > 1.9, "bounds_max.y %.4f must reach the second object", m.bounds_max[1])
}

@(test)
test_threemf_import_unit_inch_scaling :: proc(t: ^testing.T) {
	body := "<resources><object id=\"1\" type=\"model\"><mesh><vertices>" +
		"<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>" +
		"</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object></resources>"
	xml := threemf_imp_test_model_xml("unit=\"inch\"", body)
	buf := threemf_imp_test_archive(xml)
	defer delete(buf)

	m, err, ok := threemf_load_bytes(buf, context.allocator, false)
	defer mesh_destroy(&m)
	testing.expectf(t, ok, "inch-unit 3MF must load, got: %s", err)
	if !ok {
		return
	}
	// 1 inch == 25.4 mm; every coordinate must be scaled into millimetres.
	testing.expectf(t, math.abs(m.bounds_max[0] - 25.4) < 1e-3, "bounds_max.x %.4f must be 25.4 mm", m.bounds_max[0])
	testing.expectf(t, math.abs(m.bounds_max[1] - 25.4) < 1e-3, "bounds_max.y %.4f must be 25.4 mm", m.bounds_max[1])
	testing.expect_value(t, m.bounds_max[2], f32(0))
	testing.expect_value(t, m.bounds_min, [3]f32{0, 0, 0})
}

@(test)
test_threemf_import_rejects_bad_unit :: proc(t: ^testing.T) {
	body := "<resources><object id=\"1\" type=\"model\"><mesh><vertices>" +
		"<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>" +
		"</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object></resources>"
	xml := threemf_imp_test_model_xml("unit=\"furlong\"", body)
	buf := threemf_imp_test_archive(xml)
	defer delete(buf)

	m, err, ok := threemf_load_bytes(buf)
	defer mesh_destroy(&m)
	testing.expect(t, !ok, "an unknown model unit must be rejected")
	testing.expect_value(t, len(m.idx), 0)
	testing.expect(t, strings.contains(err, "furlong"), "rejection must name the unsupported unit")
}

@(test)
test_threemf_import_rejects_non_finite_coords :: proc(t: ^testing.T) {
	// Both a literal NaN and an overflowing exponent must be rejected before they reach the kernel.
	coords := [2]string{"nan", "1e400"}
	for bad in coords {
		body := fmt.tprintf(
			"<resources><object id=\"1\" type=\"model\"><mesh><vertices>" +
			"<vertex x=\"%s\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>" +
			"</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object></resources>",
			bad,
		)
		xml := threemf_imp_test_model_xml("unit=\"millimeter\"", body)
		buf := threemf_imp_test_archive(xml)
		defer delete(buf)

		m, err, ok := threemf_load_bytes(buf)
		mesh_destroy(&m)
		testing.expect(t, !ok, "a non-finite vertex coordinate must be rejected")
		testing.expect_value(t, len(m.idx), 0)
		testing.expect(
			t,
			strings.contains(err, "vertex #0"),
			"rejection must name the offending vertex index",
		)
	}
}

@(test)
test_threemf_import_zip64_local_offset_overflow :: proc(t: ^testing.T) {
	// A ZIP64 EOCD locator pointing at ~UINT64_MAX used to wrap the `z64_off + 56` bounds test and
	// then index the buffer at a negative offset. The archive must be rejected, not crash.
	pad := 100
	buf := make([]byte, pad + 20 + THREEMF_EOCD_BYTES)
	defer delete(buf)
	loc_off := pad
	threemf_imp_test_put_u32(buf, loc_off + 0, THREEMF_ZIP64_EOCD_LOC)
	threemf_imp_test_put_u64(buf, loc_off + 8, 0xFFFF_FFFF_FFFF_FFF0)
	threemf_imp_test_put_u32(buf, loc_off + 16, 1)

	eocd_off := loc_off + 20
	threemf_imp_test_put_u32(buf, eocd_off + 0, THREEMF_ZIP_EOCD)
	threemf_imp_test_put_u16(buf, eocd_off + 10, 0) // no entries
	threemf_imp_test_put_u32(buf, eocd_off + 12, 0) // empty central directory
	threemf_imp_test_put_u32(buf, eocd_off + 16, 0)

	m, err, ok := threemf_load_bytes(buf)
	defer mesh_destroy(&m)
	testing.expect(t, !ok, "a wrapping ZIP64 EOCD offset must be rejected")
	testing.expect_value(t, len(m.idx), 0)
	testing.expect(t, len(err) > 0, "rejection must carry a descriptive error")
}

@(test)
test_threemf_import_cd_local_method_mismatch :: proc(t: ^testing.T) {
	// Rewrite only the local header method: the central directory still says STORED, so the
	// mismatch must be reported instead of reading a mislabelled payload.
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	buf := threemf_encode(&src)
	defer delete(buf)
	part, found := threemf_imp_test_find_model(buf)
	testing.expect(t, found, "encoded archive must contain the 3D/3dmodel.model part")
	if !found {
		return
	}
	buf[part.header_off + 8] = 8 // DEFLATE in the local header only
	buf[part.header_off + 9] = 0

	m, err, ok := threemf_load_bytes(buf)
	defer mesh_destroy(&m)
	testing.expect(t, !ok, "a local/CD compression method mismatch must be rejected")
	testing.expect_value(t, len(m.idx), 0)
	testing.expect(
		t,
		strings.contains(err, "local header"),
		"rejection must name the local header disagreement",
	)
}
