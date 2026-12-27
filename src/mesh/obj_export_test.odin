package mesh

import "core:math"
import "core:strconv"
import "core:strings"
import "core:testing"

// Role: Regression tests for obj_encode's smooth `vn` deduplication and for its NaN/Inf
//       sanitization of positions and normals.
// Wiring: Consumed by `odin test src/mesh`; complements obj_test.odin (normals/creases) and
//         obj_import_test.odin (round-trip parsing, which ignores `vn` lines entirely).

// Count lines starting with prefix, scanning without allocating.
@(private = "file")
objx_count_prefix :: proc(txt: string, prefix: string) -> int {
	n := 0
	rest := txt
	for len(rest) > 0 {
		nl := strings.index_byte(rest, '\n')
		line: string
		if nl < 0 {
			line = rest
			rest = ""
		} else {
			line = rest[:nl]
			rest = rest[nl + 1:]
		}
		if strings.has_prefix(line, prefix) {
			n += 1
		}
	}
	return n
}

// Parse one `vn x y z` line into its three components.
@(private = "file")
objx_parse_vn :: proc(line: string) -> (out: [3]f32, ok: bool) {
	f := strings.fields(line, context.allocator)
	defer delete(f, context.allocator)
	if len(f) < 4 {
		return {}, false
	}
	for k in 0 ..< 3 {
		v, pok := strconv.parse_f32(f[k + 1])
		if !pok {
			return {}, false
		}
		out[k] = v
	}
	return out, true
}

// Parse one `f v//vn v//vn v//vn` line into 0-based normal indices (positions are already
// covered by obj_test.odin, so only the normal references matter here).
@(private = "file")
objx_parse_face :: proc(line: string) -> (ref: [3]int, ok: bool) {
	f := strings.fields(line, context.allocator)
	defer delete(f, context.allocator)
	if len(f) != 4 {
		return {}, false
	}
	for k in 0 ..< 3 {
		tok := f[k + 1]
		sp := strings.index(tok, "//")
		if sp < 0 {
			return {}, false
		}
		ni, pok := strconv.parse_int(tok[sp + 2:])
		if !pok || ni < 1 {
			return {}, false
		}
		ref[k] = ni - 1
	}
	return ref, true
}

// Parse the encoded normals (`vn`) and the per-corner normal references (`f v//vn ...`) so a
// test can verify the deduplicated indices still resolve to the original corner normals.
@(private = "file")
objx_parse :: proc(normals: ^[dynamic][3]f32, faces: ^[dynamic][3]int, txt: string) -> bool {
	rest := txt
	for len(rest) > 0 {
		nl := strings.index_byte(rest, '\n')
		line: string
		if nl < 0 {
			line = rest
			rest = ""
		} else {
			line = rest[:nl]
			rest = rest[nl + 1:]
		}
		if strings.has_prefix(line, "vn ") {
			n, ok := objx_parse_vn(line)
			if !ok {
				return false
			}
			append(normals, n)
		} else if strings.has_prefix(line, "f ") {
			ref, ok := objx_parse_face(line)
			if !ok {
				return false
			}
			append(faces, ref)
		}
	}
	return true
}

@(test)
test_obj_encode_smooth_dedups_vn_and_keeps_face_normals :: proc(t: ^testing.T) {
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	txt := obj_encode(&m, true)
	defer delete(txt)

	// 12 triangles * 3 corners = 36 corners, but a box has only 6 distinct face normals: the
	// deduplicated encoder must emit each one once instead of 36 `vn` lines.
	testing.expect_value(t, objx_count_prefix(txt, "v "), 36)
	testing.expect_value(t, objx_count_prefix(txt, "f "), 12)
	vn_lines := objx_count_prefix(txt, "vn ")
	testing.expect_value(t, vn_lines, 6)
	testing.expect(t, vn_lines < m.tri_count * 3, "smooth encode must not emit one vn per corner")

	normals: [dynamic][3]f32
	defer delete(normals)
	faces: [dynamic][3]int
	defer delete(faces)
	if !testing.expect(t, objx_parse(&normals, &faces, txt), "encoded OBJ must parse") {
		return
	}
	testing.expect_value(t, len(normals), 6)
	if !testing.expect_value(t, len(faces), m.tri_count) {
		return
	}

	// Deduplication must be lossless: every face corner still resolves to its face normal.
	for tr in 0 ..< m.tri_count {
		want := [3]f32{m.nx[tr], m.ny[tr], m.nz[tr]}
		for k in 0 ..< 3 {
			ni := faces[tr][k]
			if !testing.expect(t, ni >= 0 && ni < len(normals), "face normal index must be in range") {
				return
			}
			got := normals[ni]
			ok := math.abs(f64(got[0] - want[0])) < 1e-5 &&
				math.abs(f64(got[1] - want[1])) < 1e-5 &&
				math.abs(f64(got[2] - want[2])) < 1e-5
			testing.expect(t, ok, "deduplicated vn index must preserve the corner's face normal")
		}
	}
}

@(test)
test_obj_encode_smooth_dedups_curved_normals :: proc(t: ^testing.T) {
	// Two triangles sharing an edge blend into a handful of distinct smooth normals; without
	// dedup the encoder emits one `vn` per corner (6), with dedup strictly fewer.
	tri0 := [3][3]f32{
		{f32(0.0), f32(0.0), f32(0.0)},
		{f32(1.0), f32(0.0), f32(0.0)},
		{f32(0.5), f32(1.0), f32(0.0)},
	}
	tri1 := [3][3]f32{
		{f32(0.0), f32(0.0), f32(0.0)},
		{f32(1.0), f32(0.0), f32(0.0)},
		{f32(0.5), f32(0.8660254), f32(0.5)},
	}
	tris := [2][3][3]f32{tri0, tri1}
	m := mesh_from_triangles(tris[:], context.allocator, false)
	defer mesh_destroy(&m)

	txt := obj_encode(&m, true, f32(45.0))
	defer delete(txt)

	testing.expect_value(t, objx_count_prefix(txt, "f "), 2)
	testing.expect(
		t,
		objx_count_prefix(txt, "vn ") < m.tri_count * 3,
		"blended smooth normals must be deduplicated across shared positions",
	)

	normals: [dynamic][3]f32
	defer delete(normals)
	faces: [dynamic][3]int
	defer delete(faces)
	if !testing.expect(t, objx_parse(&normals, &faces, txt), "encoded OBJ must parse") {
		return
	}

	// Corners 0 and 3 share a position and blend to the same normal, so they must share one
	// `vn` index even though they belong to different triangles.
	if !testing.expect_value(t, len(faces), 2) {
		return
	}
	testing.expect_value(t, faces[0][0], faces[1][0])

	for n in normals {
		length := math.sqrt(f64(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]))
		testing.expect(t, math.abs(length - 1.0) < 1e-4, "emitted vn must stay unit length")
	}
}

@(test)
test_obj_encode_sanitizes_non_finite_positions_and_normals :: proc(t: ^testing.T) {
	nan := transmute(f32)(u32(0x7FC00000))
	pos_inf := transmute(f32)(u32(0x7F800000))
	neg_inf := transmute(f32)(u32(0xFF800000))

	tri0 := [3][3]f32{
		{nan, f32(0.0), f32(0.0)},
		{f32(1.0), pos_inf, f32(0.0)},
		{f32(0.0), f32(1.0), neg_inf},
	}
	tri1 := [3][3]f32{
		{f32(0.0), f32(0.0), f32(-0.0)},
		{f32(1.0), f32(0.0), f32(0.0)},
		{f32(0.0), f32(1.0), f32(0.5)},
	}
	tris := [2][3][3]f32{tri0, tri1}
	m := mesh_from_triangles(tris[:], context.allocator, false)
	defer mesh_destroy(&m)

	txt := obj_encode(&m, true)
	defer delete(txt)

	lower := strings.to_lower(txt, context.allocator)
	defer delete(lower, context.allocator)

	// A `nan`/`inf` token makes the file unloadable for strict readers, so the encoder must
	// never write one even when the mesh carries poisoned coordinates.
	testing.expect(t, !strings.contains(lower, "nan"), "encoded OBJ must not contain a NaN token")
	testing.expect(t, !strings.contains(lower, "inf"), "encoded OBJ must not contain an Inf token")
	testing.expect(t, !strings.contains(txt, "-0 "), "signed zero must fold to +0")

	testing.expect_value(t, objx_count_prefix(txt, "v "), 6)
	testing.expect_value(t, objx_count_prefix(txt, "f "), 2)
	testing.expect(t, objx_count_prefix(txt, "vn ") >= 1, "smooth encode must still emit vn lines")

	normals: [dynamic][3]f32
	defer delete(normals)
	faces: [dynamic][3]int
	defer delete(faces)
	if !testing.expect(t, objx_parse(&normals, &faces, txt), "encoded OBJ must parse") {
		return
	}
	for n, i in normals {
		finite := true
		for k in 0 ..< 3 {
			if math.is_nan(f64(n[k])) || math.is_inf(f64(n[k])) {
				finite = false
			}
		}
		testing.expectf(t, finite, "vn %d must be finite, got %v", i + 1, n)
	}
	// Every corner reference must point at an emitted normal: a sanitized mesh still yields a
	// structurally valid file.
	for f, tr in faces {
		for k in 0 ..< 3 {
			ni := f[k]
			testing.expectf(
				t,
				ni >= 0 && ni < len(normals),
				"face %d corner %d must reference an emitted vn, got %d",
				tr,
				k,
				ni + 1,
			)
		}
	}
}
