package mesh

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Pure-Odin glTF 2.0 Binary (.glb) exporter for Tri_Mesh.
// Wiring: Consumed by CLI/MCP export paths; normals reuse compute_vertex_normals so GLB and
//         OBJ exports agree on crease behavior. Every buffer is arena/allocator explicit.

// Container constants (little-endian on disk, per the glTF 2.0 Binary spec).
GLB_MAGIC :: u32(0x46546C67) // "glTF"
GLB_VERSION :: u32(2)
GLB_CHUNK_JSON :: u32(0x4E4F534A) // "JSON"
GLB_CHUNK_BIN :: u32(0x004E4942) // "BIN\0"
GLB_ALIGN :: int(4)
GLB_HEADER_BYTES :: int(12)
GLB_CHUNK_HEADER_BYTES :: int(8)

// glTF component/target/mode enumerants used by the single primitive we emit.
GLB_COMPONENT_F32 :: 5126
GLB_COMPONENT_U32 :: 5125
GLB_TARGET_ARRAY_BUFFER :: 34962
GLB_TARGET_ELEMENT_ARRAY_BUFFER :: 34963
GLB_MODE_TRIANGLES :: 4
GLB_PAD_JSON :: byte(0x20) // space

// Bytes each per-corner vertex contributes to the BIN chunk: POSITION(3*f32) + NORMAL(3*f32)
// + INDICES(1*u32). Used to prove the whole BIN chunk still fits a u32 length.
GLB_BYTES_PER_CORNER :: int(28)

// U+FFFD replacement character (UTF-8 bytes), substituted for malformed input sequences so the
// JSON chunk is always decodable by strict parsers.
GLB_REPLACEMENT_UTF8 :: "\xEF\xBF\xBD"

// Fallback material colour, also used per-component when input is NaN/Inf.
GLB_DEFAULT_BASE_COLOR :: [4]f32{0.72, 0.71, 0.68, 1.0}

// Lower-case hex digit for a nibble (0..15), used by the JSON control-char escaper.
@(private = "file")
glb_hex_digit :: proc(v: u8) -> u8 {
	if v < 10 {
		return u8('0') + v
	}
	return u8('a') + (v - 10)
}

// Hard cap on encoded GLB container size (matches STL/OBJ loader caps) so untrusted
// meshes cannot trigger a multi-GB allocation abort inside make().
GLB_MAX_BYTES :: i64(512 << 20)

// True when v is neither NaN nor +-Inf (guards every float that reaches JSON or BIN).
@(private = "file")
glb_is_finite :: #force_inline proc(v: f32) -> bool {
	return (transmute(u32)v & 0x7F800000) != 0x7F800000
}

// Pass through a finite normal re-normalized to unit length (the glTF 2.0 spec requires unit
// normals); degenerate or non-finite input falls back to +Z so the BIN stream never carries NaN.
@(private = "file")
glb_safe_normal :: proc(x, y, z: f32) -> [3]f32 {
	if !glb_is_finite(x) || !glb_is_finite(y) || !glb_is_finite(z) {
		return {0, 0, 1}
	}
	// f64 accumulation keeps the squared length from overflowing for large finite inputs.
	l := f64(x) * f64(x) + f64(y) * f64(y) + f64(z) * f64(z)
	if !(l > 1e-24) {
		// Zero-length (or denormal-squared) normal: pick a stable axis instead of emitting 0,0,0.
		return {0, 0, 1}
	}
	inv := 1.0 / math.sqrt(l)
	return {f32(f64(x) * inv), f32(f64(y) * inv), f32(f64(z) * inv)}
}

// Write a u32 as four little-endian bytes (explicit, endian-agnostic).
@(private = "file")
glb_put_u32 :: proc(dst: []byte, off: int, v: u32) {
	dst[off + 0] = byte(v & 0xFF)
	dst[off + 1] = byte((v >> 8) & 0xFF)
	dst[off + 2] = byte((v >> 16) & 0xFF)
	dst[off + 3] = byte((v >> 24) & 0xFF)
}

// Write an f32 as its IEEE-754 bit pattern, little-endian.
@(private = "file")
glb_put_f32 :: proc(dst: []byte, off: int, v: f32) {
	glb_put_u32(dst, off, transmute(u32)v)
}

// Geometric (right-hand, outward for CCW winding) face normal of one triangle.
// Degenerate triangles fall back to +Z so the emitted stream never contains NaN.
@(private = "file")
glb_face_normal :: proc(a, b, c: [3]f32) -> [3]f32 {
	e1x, e1y, e1z := f64(b[0]) - f64(a[0]), f64(b[1]) - f64(a[1]), f64(b[2]) - f64(a[2])
	e2x, e2y, e2z := f64(c[0]) - f64(a[0]), f64(c[1]) - f64(a[1]), f64(c[2]) - f64(a[2])
	nx := e1y * e2z - e1z * e2y
	ny := e1z * e2x - e1x * e2z
	nz := e1x * e2y - e1y * e2x
	l := math.sqrt(nx * nx + ny * ny + nz * nz)
	if l <= 1e-18 {
		return {0, 0, 1}
	}
	inv := 1.0 / l
	return {f32(nx * inv), f32(ny * inv), f32(nz * inv)}
}

// Byte width of the well-formed UTF-8 sequence starting at s[i], or 0 when it is malformed
// (overlong, surrogate, > U+10FFFF, truncated, or a stray continuation byte). Rejects exactly
// what a strict JSON/UTF-8 decoder rejects, without allocating or importing a decoder.
@(private = "file")
glb_utf8_width :: proc(s: string, i: int) -> int {
	b0 := s[i]
	n := 0
	lo := byte(0x80) // allowed range for the second byte of the sequence
	hi := byte(0xBF)
	switch {
	case b0 >= 0xC2 && b0 <= 0xDF:
		n = 2
	case b0 == 0xE0:
		n, lo = 3, 0xA0 // exclude overlong 3-byte forms
	case b0 >= 0xE1 && b0 <= 0xEC:
		n = 3
	case b0 == 0xED:
		n, hi = 3, 0x9F // exclude UTF-16 surrogates
	case b0 >= 0xEE && b0 <= 0xEF:
		n = 3
	case b0 == 0xF0:
		n, lo = 4, 0x90 // exclude overlong 4-byte forms
	case b0 >= 0xF1 && b0 <= 0xF3:
		n = 4
	case b0 == 0xF4:
		n, hi = 4, 0x8F // exclude > U+10FFFF
	case:
		return 0
	}
	if n > len(s) - i {
		return 0 // truncated sequence
	}
	for k := 1; k < n; k += 1 {
		b := s[i + k]
		l, h := byte(0x80), byte(0xBF)
		if k == 1 {
			l, h = lo, hi
		}
		if b < l || b > h {
			return 0
		}
	}
	return n
}

// Emit s as a JSON string body (escaped, no surrounding quotes appended here).
@(private = "file")
glb_json_escape :: proc(sb: ^strings.Builder, s: string) {
	for i := 0; i < len(s); {
		ch := s[i]
		if ch < 0x80 {
			switch ch {
			case '"':
				strings.write_string(sb, "\\\"")
			case '\\':
				strings.write_string(sb, "\\\\")
			case '\n':
				strings.write_string(sb, "\\n")
			case '\r':
				strings.write_string(sb, "\\r")
			case '\t':
				strings.write_string(sb, "\\t")
			case:
				if ch < 0x20 {
					// Stack-only \u00XX escape: no allocation, no format machinery.
					hex := [6]u8{'\\', 'u', '0', '0', glb_hex_digit(ch >> 4), glb_hex_digit(ch & 0xF)}
					strings.write_string(sb, string(hex[:]))
				} else {
					strings.write_byte(sb, ch)
				}
			}
			i += 1
			continue
		}
		// Multi-byte text: valid UTF-8 is copied verbatim, malformed bytes become U+FFFD so the
		// glTF JSON chunk can never contain illegal UTF-8.
		w := glb_utf8_width(s, i)
		if w == 0 {
			strings.write_string(sb, GLB_REPLACEMENT_UTF8)
			i += 1
			continue
		}
		strings.write_string(sb, s[i:i + w])
		i += w
	}
}

// Number of padding bytes needed to reach the next 4-byte boundary.
@(private = "file")
glb_pad_for :: proc(n: int) -> int {
	rem := n % GLB_ALIGN
	if rem == 0 {
		return 0
	}
	return GLB_ALIGN - rem
}

// Encode m as a glTF 2.0 Binary (.glb) byte buffer.
// Returns nil (never panics) for nil, empty, or internally inconsistent meshes.
// POSITION/NORMAL are per-corner (tri_count * 3 vertices) so unwelded STL input and indexed
// input both export correctly; INDICES are then simply 0 .. corners-1.
// Coordinates are emitted verbatim: the source frame is already right-handed, and no axis is
// mirrored, so CCW source winding stays CCW (front-facing) in the glTF primitive.
glb_encode :: proc(
	m: ^Tri_Mesh,
	name := "hw_cad_mesh",
	base_color := [4]f32{0.72, 0.71, 0.68, 1.0},
	smooth := true,
	crease_deg: f32 = 45.0,
	allocator := context.allocator,
) -> []byte {
	if m == nil {
		return nil
	}
	if m.tri_count <= 0 || len(m.vx) == 0 || len(m.vy) == 0 || len(m.vz) == 0 {
		return nil
	}
	// tri_count * 3 must not wrap before it is compared against len(m.idx).
	if m.tri_count > max(int) / 3 {
		return nil
	}
	corners := m.tri_count * 3
	if len(m.idx) < corners {
		return nil
	}
	// u32 container guard: every chunk length and bufferView offset is 32-bit on disk, so bail
	// out before allocating anything rather than truncating a huge mesh silently.
	if i64(corners) > i64(max(u32)) / i64(GLB_BYTES_PER_CORNER) - i64(GLB_ALIGN) {
		return nil
	}
	// Reject out-of-range indices and non-finite positions in a single pass, accumulating
	// the exact POSITION accessor min/max from referenced finite vertices only.
	nverts := min(len(m.vx), min(len(m.vy), len(m.vz)))
	i0 := int(m.idx[0])
	if i0 >= nverts {
		return nil
	}
	// baseColorFactor must stay a finite [0, 1] quadruple: NaN/Inf would emit an invalid
	// JSON literal, so fall back to the exporter default per offending component.
	color := base_color
	defaults := GLB_DEFAULT_BASE_COLOR
	for &comp, i in color {
		if !glb_is_finite(comp) {
			comp = defaults[i]
		} else {
			comp = clamp(comp, 0.0, 1.0)
		}
	}

	pos_len := corners * (3 * 4)
	nrm_len := pos_len
	idx_len := corners * 4
	bin_len := pos_len + nrm_len + idx_len
	if i64(bin_len) > GLB_MAX_BYTES {
		return nil
	}

	bmin := [3]f32{m.vx[i0], m.vy[i0], m.vz[i0]}
	bmax := bmin
	for c := 0; c < corners; c += 1 {
		vi := int(m.idx[c])
		if vi >= nverts {
			return nil
		}
		x := m.vx[vi]
		y := m.vy[vi]
		z := m.vz[vi]
		// Non-finite positions would poison accessor min/max JSON and the BIN payload.
		if !glb_is_finite(x) || !glb_is_finite(y) || !glb_is_finite(z) {
			return nil
		}
		bmin[0] = min(bmin[0], x)
		bmin[1] = min(bmin[1], y)
		bmin[2] = min(bmin[2], z)
		bmax[0] = max(bmax[0], x)
		bmax[1] = max(bmax[1], y)
		bmax[2] = max(bmax[2], z)
	}

	// Minimal glTF 2.0 JSON document (single mesh/scene/node/material/primitive).
	// Fixed text peaks around 1,048 bytes with 10-digit counts and full %.9g floats, so
	// reserve 1,536 bytes plus both escaped name slots (capped against absurdly large names).
	name_budget := min(len(name), 64 << 10)
	json_cap := 1536 + 12 * name_budget
	sb := strings.builder_make_len_cap(0, json_cap, allocator)
	defer strings.builder_destroy(&sb)

	strings.write_string(&sb, `{"asset":{"version":"2.0","generator":"hw_cad glTF 2.0 binary exporter"}`)
	strings.write_string(&sb, `,"scene":0`)
	strings.write_string(&sb, `,"scenes":[{"nodes":[0]}]`)
	strings.write_string(&sb, `,"nodes":[{"mesh":0,"name":"`)
	glb_json_escape(&sb, name)
	strings.write_string(&sb, `"}]`)
	fmt.sbprintf(
		&sb,
		`,"materials":[{{"name":"hw_cad_material","doubleSided":true,` +
		`"pbrMetallicRoughness":{{"baseColorFactor":[%.9g,%.9g,%.9g,%.9g],` +
		`"metallicFactor":0.1,"roughnessFactor":0.55}}}}]`,
		color[0],
		color[1],
		color[2],
		color[3],
	)
	strings.write_string(&sb, `,"meshes":[{"name":"`)
	glb_json_escape(&sb, name)
	fmt.sbprintf(
		&sb,
		`","primitives":[{{"attributes":{{"POSITION":0,"NORMAL":1}},"indices":2,` +
		`"material":0,"mode":%d}}]}}]`,
		GLB_MODE_TRIANGLES,
	)
	fmt.sbprintf(&sb, `,"buffers":[{{"byteLength":%d}}]`, bin_len)
	fmt.sbprintf(
		&sb,
		`,"bufferViews":[{{"buffer":0,"byteOffset":0,"byteLength":%d,"target":%d}},` +
		`{{"buffer":0,"byteOffset":%d,"byteLength":%d,"target":%d}},` +
		`{{"buffer":0,"byteOffset":%d,"byteLength":%d,"target":%d}}]`,
		pos_len,
		GLB_TARGET_ARRAY_BUFFER,
		pos_len,
		nrm_len,
		GLB_TARGET_ARRAY_BUFFER,
		pos_len + nrm_len,
		idx_len,
		GLB_TARGET_ELEMENT_ARRAY_BUFFER,
	)
	fmt.sbprintf(
		&sb,
		`,"accessors":[{{"bufferView":0,"componentType":%d,"count":%d,"type":"VEC3",` +
		`"min":[%.9g,%.9g,%.9g],"max":[%.9g,%.9g,%.9g]}},` +
		`{{"bufferView":1,"componentType":%d,"count":%d,"type":"VEC3"}},` +
		`{{"bufferView":2,"componentType":%d,"count":%d,"type":"SCALAR"}}]}}`,
		GLB_COMPONENT_F32,
		corners,
		bmin[0],
		bmin[1],
		bmin[2],
		bmax[0],
		bmax[1],
		bmax[2],
		GLB_COMPONENT_F32,
		corners,
		GLB_COMPONENT_U32,
		corners,
	)

	json_str := strings.to_string(sb)
	json_len := len(json_str)
	json_pad := glb_pad_for(json_len)
	json_total := json_len + json_pad
	bin_pad := glb_pad_for(bin_len)
	bin_total := bin_len + bin_pad

	total := GLB_HEADER_BYTES + GLB_CHUNK_HEADER_BYTES + json_total + GLB_CHUNK_HEADER_BYTES + bin_total
	// The header stores the file length as u32; also enforce GLB_MAX_BYTES before allocating.
	if total <= 0 || i64(total) > i64(max(u32)) || i64(total) > GLB_MAX_BYTES {
		return nil
	}
	out := make([]byte, total, allocator)

	glb_put_u32(out, 0, GLB_MAGIC)
	glb_put_u32(out, 4, GLB_VERSION)
	glb_put_u32(out, 8, u32(total))

	glb_put_u32(out, 12, u32(json_total))
	glb_put_u32(out, 16, GLB_CHUNK_JSON)
	json_base := GLB_HEADER_BYTES + GLB_CHUNK_HEADER_BYTES
	copy(out[json_base:], json_str)
	for &b in out[json_base + json_len:json_base + json_total] {
		b = GLB_PAD_JSON
	}

	bin_hdr := json_base + json_total
	glb_put_u32(out, bin_hdr, u32(bin_total))
	glb_put_u32(out, bin_hdr + 4, GLB_CHUNK_BIN)
	bin_base := bin_hdr + GLB_CHUNK_HEADER_BYTES

	// BufferView 0: POSITION, streamed straight into the container (no intermediate copy).
	for c := 0; c < corners; c += 1 {
		vi := int(m.idx[c])
		off := bin_base + c * 12
		glb_put_f32(out, off + 0, m.vx[vi])
		glb_put_f32(out, off + 4, m.vy[vi])
		glb_put_f32(out, off + 8, m.vz[vi])
	}

	// BufferView 1: NORMAL. Crease-aware smooth normals when available, else flat face normals.
	wrote_normals := false
	if smooth {
		vnx, vny, vnz := compute_vertex_normals(m, crease_deg, allocator)
		defer delete(vnx, allocator)
		defer delete(vny, allocator)
		defer delete(vnz, allocator)
		if len(vnx) >= corners && len(vny) >= corners && len(vnz) >= corners {
			for c := 0; c < corners; c += 1 {
				off := bin_base + pos_len + c * 12
				n := glb_safe_normal(vnx[c], vny[c], vnz[c])
				glb_put_f32(out, off + 0, n[0])
				glb_put_f32(out, off + 4, n[1])
				glb_put_f32(out, off + 8, n[2])
			}
			wrote_normals = true
		}
	}
	if !wrote_normals {
		for t := 0; t < m.tri_count; t += 1 {
			a := [3]f32{m.vx[int(m.idx[t * 3 + 0])], m.vy[int(m.idx[t * 3 + 0])], m.vz[int(m.idx[t * 3 + 0])]}
			b := [3]f32{m.vx[int(m.idx[t * 3 + 1])], m.vy[int(m.idx[t * 3 + 1])], m.vz[int(m.idx[t * 3 + 1])]}
			c := [3]f32{m.vx[int(m.idx[t * 3 + 2])], m.vy[int(m.idx[t * 3 + 2])], m.vz[int(m.idx[t * 3 + 2])]}
			n := glb_face_normal(a, b, c)
			for k := 0; k < 3; k += 1 {
				off := bin_base + pos_len + (t * 3 + k) * 12
				glb_put_f32(out, off + 0, n[0])
				glb_put_f32(out, off + 4, n[1])
				glb_put_f32(out, off + 8, n[2])
			}
		}
	}

	// BufferView 2: INDICES (u32, trivial because vertices are already per-corner).
	for c := 0; c < corners; c += 1 {
		glb_put_u32(out, bin_base + pos_len + nrm_len + c * 4, u32(c))
	}
	// Remaining bin_pad bytes stay zero (already so from make).

	return out
}

// Write the .glb encoding of m to path, returning true on success.
glb_write_file :: proc(
	path: string,
	m: ^Tri_Mesh,
	name := "hw_cad_mesh",
	base_color := [4]f32{0.72, 0.71, 0.68, 1.0},
	smooth := true,
	crease_deg: f32 = 45.0,
) -> bool {
	// An empty path would reach the OS as an invalid argument: reject it before encoding.
	if len(path) == 0 || m == nil {
		return false
	}
	buf := glb_encode(m, name, base_color, smooth, crease_deg, context.allocator)
	if len(buf) == 0 {
		return false
	}
	defer delete(buf)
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
