package mesh

import "core:encoding/endian"
import "core:fmt"
import "core:os"
import "core:strconv"
import "core:strings"

// Role: Binary and ASCII STL loader/writer targeting Tri_Mesh SoA buffers.
// Wiring: Auto-detects binary STL via exact byte length before inspecting ASCII "solid" prefix.

stl_load_bytes :: proc(data: []byte, allocator := context.allocator, check_watertight := true) -> (Tri_Mesh, string, bool) {
	if len(data) >= 84 {
		tri_count, _ := endian.get_u32(data[80:84], .Little)
		expected := u64(84) + u64(tri_count) * 50
		if expected == u64(len(data)) {
			return stl_load_binary(data, int(tri_count), allocator, check_watertight)
		}
	}
	return stl_load_ascii(string(data), allocator, check_watertight)
}

STL_MAX_FILE_BYTES :: i64(512 * 1024 * 1024)

stl_load_file :: proc(path: string, allocator := context.allocator, check_watertight := true) -> (Tri_Mesh, string, bool) {
	fi, serr := os.stat(path, context.temp_allocator)
	if serr != nil {
		return {}, fmt.tprintf("failed to stat STL '%s': %v", path, serr), false
	}
	if fi.type != .Regular {
		return {}, fmt.tprintf("STL path '%s' is not a regular file", path), false
	}
	if fi.size > STL_MAX_FILE_BYTES {
		return {}, fmt.tprintf("STL '%s' exceeds maximum size (%d bytes > %d bytes)", path, fi.size, STL_MAX_FILE_BYTES), false
	}
	data, err := os.read_entire_file_from_path(path, context.temp_allocator)
	if err != nil {
		return {}, fmt.tprintf("failed to read STL '%s': %v", path, err), false
	}
	defer delete(data, context.temp_allocator)
	if i64(len(data)) > STL_MAX_FILE_BYTES {
		return {}, fmt.tprintf("STL '%s' grew past maximum size during read (%d bytes)", path, len(data)), false
	}
	return stl_load_bytes(data, allocator, check_watertight)
}

read_f32_le :: proc(b: []byte) -> f32 {
	u, _ := endian.get_u32(b, .Little)
	return transmute(f32)u
}

stl_load_binary :: proc(data: []byte, tc: int, allocator := context.allocator, check_watertight := true) -> (Tri_Mesh, string, bool) {
	vc := tc * 3
	m := Tri_Mesh{
		vx        = make([]f32, vc, allocator),
		vy        = make([]f32, vc, allocator),
		vz        = make([]f32, vc, allocator),
		idx       = make([]u32, vc, allocator),
		allocator = allocator,
	}
	off := 84
	for t := 0; t < tc; t += 1 {
		// Skip stored normal (12 bytes); compute accurate unit normal from vertices.
		voff := off + 12
		base := t * 3
		m.vx[base + 0] = read_f32_le(data[voff + 0:voff + 4])
		m.vy[base + 0] = read_f32_le(data[voff + 4:voff + 8])
		m.vz[base + 0] = read_f32_le(data[voff + 8:voff + 12])
		m.vx[base + 1] = read_f32_le(data[voff + 12:voff + 16])
		m.vy[base + 1] = read_f32_le(data[voff + 16:voff + 20])
		m.vz[base + 1] = read_f32_le(data[voff + 20:voff + 24])
		m.vx[base + 2] = read_f32_le(data[voff + 24:voff + 28])
		m.vy[base + 2] = read_f32_le(data[voff + 28:voff + 32])
		m.vz[base + 2] = read_f32_le(data[voff + 32:voff + 36])
		m.idx[base + 0] = u32(base + 0)
		m.idx[base + 1] = u32(base + 1)
		m.idx[base + 2] = u32(base + 2)
		off += 50
	}
	mesh_compute_derived(&m)
	if check_watertight {
		_ = mesh_check_watertight(&m)
	}
	return m, "", true
}

stl_load_ascii :: proc(src: string, allocator := context.allocator, check_watertight := true) -> (Tri_Mesh, string, bool) {
	vx := make([dynamic]f32, context.temp_allocator)
	vy := make([dynamic]f32, context.temp_allocator)
	vz := make([dynamic]f32, context.temp_allocator)

	rest := src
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
		trimmed := strings.trim_space(line)
		if !strings.has_prefix(trimmed, "vertex") || len(trimmed) <= 6 || (trimmed[6] != ' ' && trimmed[6] != '\t') {
			continue
		}
		fields := strings.fields(trimmed[6:], context.temp_allocator)
		if len(fields) < 3 {
			return {}, "malformed ASCII STL vertex line", false
		}
		x, okx := strconv.parse_f32(fields[0])
		y, oky := strconv.parse_f32(fields[1])
		z, okz := strconv.parse_f32(fields[2])
		if !(okx && oky && okz) {
			return {}, "invalid float in ASCII STL vertex line", false
		}
		append(&vx, x)
		append(&vy, y)
		append(&vz, z)
	}
	if len(vx) == 0 || len(vx) % 3 != 0 {
		return {}, fmt.tprintf("ASCII STL vertex count %d is empty or not divisible by 3", len(vx)), false
	}
	vc := len(vx)
	m := Tri_Mesh{
		vx        = make([]f32, vc, allocator),
		vy        = make([]f32, vc, allocator),
		vz        = make([]f32, vc, allocator),
		idx       = make([]u32, vc, allocator),
		allocator = allocator,
	}
	copy(m.vx, vx[:])
	copy(m.vy, vy[:])
	copy(m.vz, vz[:])
	for i := 0; i < vc; i += 1 {
		m.idx[i] = u32(i)
	}
	mesh_compute_derived(&m)
	if check_watertight {
		_ = mesh_check_watertight(&m)
	}
	return m, "", true
}

stl_encode_binary :: proc(m: ^Tri_Mesh, header := "hw_cad binary STL", allocator := context.allocator) -> []byte {
	out := make([]byte, 84 + m.tri_count * 50, allocator)
	hlen := min(len(header), 80)
	copy(out[:hlen], transmute([]byte)header[:hlen])
	endian.put_u32(out[80:84], .Little, u32(m.tri_count))
	off := 84
	for t := 0; t < m.tri_count; t += 1 {
		endian.put_u32(out[off + 0:off + 4], .Little, transmute(u32)m.nx[t])
		endian.put_u32(out[off + 4:off + 8], .Little, transmute(u32)m.ny[t])
		endian.put_u32(out[off + 8:off + 12], .Little, transmute(u32)m.nz[t])
		voff := off + 12
		for k := 0; k < 3; k += 1 {
			vi := m.idx[t * 3 + k]
			endian.put_u32(out[voff + 0:voff + 4], .Little, transmute(u32)m.vx[vi])
			endian.put_u32(out[voff + 4:voff + 8], .Little, transmute(u32)m.vy[vi])
			endian.put_u32(out[voff + 8:voff + 12], .Little, transmute(u32)m.vz[vi])
			voff += 12
		}
		off += 50
	}
	return out
}
