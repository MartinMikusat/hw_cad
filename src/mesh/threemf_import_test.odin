package mesh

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
