package mesh

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Crease-aware smooth vertex normals and Wavefront OBJ export for Tri_Mesh.
// Wiring: Consumed by CLI/export paths; vertices are grouped by quantized position so
//         STL-derived (unwelded) and indexed meshes both smooth identically across seams.

// Largest magnitude the quantized key may take: keeps the f64 -> i32 cast well inside the
// i32 range (2_147_483_647) so round-trip rounding can never overflow (UB in Odin).
OBJ_QUANT_LIMIT :: 2147483000.0

// Quantize a position component to a fixed-point grid key, clamping non-finite or
// out-of-range inputs instead of letting the cast produce undefined values.
@(private = "file")
obj_quantize :: proc(v: f32, inv: f64) -> i32 {
	x := f64(v) * inv
	if math.is_nan(x) || math.is_inf(x) {
		return 0
	}
	if x > OBJ_QUANT_LIMIT {
		x = OBJ_QUANT_LIMIT
	} else if x < -OBJ_QUANT_LIMIT {
		x = -OBJ_QUANT_LIMIT
	}
	return i32(math.round(x))
}

// Compute per-corner (length = tri_count * 3) unit normals by area-weighted averaging of
// neighboring face normals whose angle with the corner's own face normal is <= crease_deg.
// Returns empty slices (never panics) when the mesh is empty or internally inconsistent.
compute_vertex_normals :: proc(
	m: ^Tri_Mesh,
	crease_deg: f32 = 45.0,
	allocator := context.allocator,
) -> (vnx, vny, vnz: []f32) {
	corners := m.tri_count * 3
	if corners <= 0 || len(m.vx) == 0 || len(m.idx) < corners {
		return
	}
	if len(m.nx) < m.tri_count || len(m.ny) < m.tri_count || len(m.nz) < m.tri_count {
		return
	}
	if len(m.tri_area) < m.tri_count {
		return
	}
	// Reject out-of-range indices up front so the hot loops never bounds-panic.
	for c := 0; c < corners; c += 1 {
		if int(m.idx[c]) >= len(m.vx) {
			return
		}
	}

	vnx = make([]f32, corners, allocator)
	vny = make([]f32, corners, allocator)
	vnz = make([]f32, corners, allocator)

	QPt :: struct {
		x, y, z: i32,
	}

	quant_inv: f64 = 1000.0
	// Maps grow amortized; reserving a quarter of the corner count avoids huge wasted
	// bucket memory on welded indexed meshes while staying cheap for split STL corners.
	head := make(map[QPt]i32, max(16, corners / 4), allocator)
	defer delete(head)
	next := make([]i32, corners, allocator)
	defer delete(next, allocator)
	key_of := make([]QPt, corners, allocator)
	defer delete(key_of, allocator)

	// Build a per-position linked list of corner indices.
	for c := 0; c < corners; c += 1 {
		vi := m.idx[c]
		k := QPt {
			x = obj_quantize(m.vx[vi], quant_inv),
			y = obj_quantize(m.vy[vi], quant_inv),
			z = obj_quantize(m.vz[vi], quant_inv),
		}
		key_of[c] = k
		if h, exists := head[k]; exists {
			next[c] = h
		} else {
			next[c] = -1
		}
		head[k] = i32(c)
	}

	cos_crease := f64(math.cos(crease_deg * math.PI / 180.0))
	for t := 0; t < m.tri_count; t += 1 {
		fnx := f64(m.nx[t])
		fny := f64(m.ny[t])
		fnz := f64(m.nz[t])
		flen := math.sqrt(fnx * fnx + fny * fny + fnz * fnz)
		for k := 0; k < 3; k += 1 {
			c := t * 3 + k
			// Degenerate own-face normal: no crease reference exists, so blending across
			// neighbors would smear hard edges. Emit the +Z fallback and move on.
			if flen <= 1e-12 {
				vnx[c] = 0
				vny[c] = 0
				vnz[c] = 1
				continue
			}
			sx: f64 = 0
			sy: f64 = 0
			sz: f64 = 0
			for j := head[key_of[c]]; j >= 0; j = next[j] {
				t2 := int(j) / 3
				w := f64(m.tri_area[t2])
				if w <= 0 {
					continue
				}
				n2x := f64(m.nx[t2])
				n2y := f64(m.ny[t2])
				n2z := f64(m.nz[t2])
				dot := (fnx * n2x + fny * n2y + fnz * n2z) / flen
				if dot >= cos_crease - 1e-6 {
					sx += n2x * w
					sy += n2y * w
					sz += n2z * w
				}
			}
			slen := math.sqrt(sx * sx + sy * sy + sz * sz)
			if slen > 1e-12 {
				inv := 1.0 / slen
				vnx[c] = f32(sx * inv)
				vny[c] = f32(sy * inv)
				vnz[c] = f32(sz * inv)
			} else {
				vnx[c] = 0
				vny[c] = 0
				vnz[c] = 1
			}
		}
	}
	return
}

// Encode a Tri_Mesh as Wavefront OBJ. When smooth is true, per-corner normals are emitted
// and faces reference normals (`f v//vn ...`); otherwise faces are position-only (`f v ...`).
obj_encode :: proc(
	m: ^Tri_Mesh,
	smooth := true,
	crease_deg: f32 = 45.0,
	allocator := context.allocator,
) -> string {
	corners := m.tri_count * 3
	est := len(m.vx) * 44 + corners * 40 + m.tri_count * 26
	sb := strings.builder_make_len_cap(0, est, allocator)
	// Each line is formatted into a stack buffer and copied in, so the builder never
	// re-runs its growth checks per field (large meshes no longer double ~17 times).
	line_buf: [128]u8

	strings.write_string(&sb, "# hw_cad Wavefront OBJ\n")
	s := fmt.bprintf(line_buf[:], "# vertices: %d triangles: %d\n", len(m.vx), m.tri_count)
	strings.write_string(&sb, s)

	for i := 0; i < len(m.vx); i += 1 {
		s = fmt.bprintf(line_buf[:], "v %.9g %.9g %.9g\n", m.vx[i], m.vy[i], m.vz[i])
		strings.write_string(&sb, s)
	}

	tri_ok := len(m.idx) >= corners
	wrote_faces := false
	if smooth && m.tri_count > 0 && len(m.vx) > 0 && tri_ok {
		vnx, vny, vnz := compute_vertex_normals(m, crease_deg, allocator)
		defer delete(vnx, allocator)
		defer delete(vny, allocator)
		defer delete(vnz, allocator)
		if len(vnx) >= corners {
			for i := 0; i < corners; i += 1 {
				s = fmt.bprintf(line_buf[:], "vn %.9g %.9g %.9g\n", vnx[i], vny[i], vnz[i])
				strings.write_string(&sb, s)
			}
			for t := 0; t < m.tri_count; t += 1 {
				i0 := int(m.idx[t * 3 + 0]) + 1
				i1 := int(m.idx[t * 3 + 1]) + 1
				i2 := int(m.idx[t * 3 + 2]) + 1
				n0 := t * 3 + 1
				n1 := t * 3 + 2
				n2 := t * 3 + 3
				s = fmt.bprintf(line_buf[:], "f %d//%d %d//%d %d//%d\n", i0, n0, i1, n1, i2, n2)
				strings.write_string(&sb, s)
			}
			wrote_faces = true
		}
	}

	if !wrote_faces && tri_ok {
		for t := 0; t < m.tri_count; t += 1 {
			i0 := int(m.idx[t * 3 + 0]) + 1
			i1 := int(m.idx[t * 3 + 1]) + 1
			i2 := int(m.idx[t * 3 + 2]) + 1
			s = fmt.bprintf(line_buf[:], "f %d %d %d\n", i0, i1, i2)
			strings.write_string(&sb, s)
		}
	}

	return strings.to_string(sb)
}

// Write the OBJ encoding of m to path, returning true on success.
obj_write_file :: proc(
	path: string,
	m: ^Tri_Mesh,
	smooth := true,
	crease_deg: f32 = 45.0,
) -> bool {
	txt := obj_encode(m, smooth, crease_deg, context.allocator)
	defer delete(txt)
	return os.write_entire_file_from_string(path, txt) == nil
}
