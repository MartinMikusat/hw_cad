package mesh

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Crease-aware smooth vertex normals and Wavefront OBJ export for Tri_Mesh.
// Wiring: Consumed by CLI/export paths; vertices are grouped by quantized position so
//         STL-derived (unwelded) and indexed meshes both smooth identically across seams.

// Compute per-corner (length = tri_count * 3) unit normals by area-weighted averaging of
// neighboring face normals whose angle with the corner's own face normal is <= crease_deg.
compute_vertex_normals :: proc(
	m: ^Tri_Mesh,
	crease_deg: f32 = 45.0,
	allocator := context.allocator,
) -> (vnx, vny, vnz: []f32) {
	corners := m.tri_count * 3
	vnx = make([]f32, corners, allocator)
	vny = make([]f32, corners, allocator)
	vnz = make([]f32, corners, allocator)
	if corners == 0 {
		return
	}

	QPt :: struct {
		x, y, z: i32,
	}

	quant_inv: f64 = 1000.0
	head := make(map[QPt]i32, corners, allocator)
	defer delete(head)
	next := make([]i32, corners, allocator)
	defer delete(next, allocator)
	key_of := make([]QPt, corners, allocator)
	defer delete(key_of, allocator)

	// Build a per-position linked list of corner indices.
	for c := 0; c < corners; c += 1 {
		vi := m.idx[c]
		k := QPt{
			x = i32(math.round(f64(m.vx[vi]) * quant_inv)),
			y = i32(math.round(f64(m.vy[vi]) * quant_inv)),
			z = i32(math.round(f64(m.vz[vi]) * quant_inv)),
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
				dot: f64 = 1.0
				if flen > 1e-12 {
					dot = (fnx * n2x + fny * n2y + fnz * n2z) / flen
				}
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
			} else if flen > 1e-12 {
				inv := 1.0 / flen
				vnx[c] = f32(fnx * inv)
				vny[c] = f32(fny * inv)
				vnz[c] = f32(fnz * inv)
			} else {
				// Degenerate triangle with no usable neighbors: default +Z.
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
	sb := strings.builder_make(allocator)
	strings.write_string(&sb, "# hw_cad Wavefront OBJ\n")
	fmt.sbprintf(&sb, "# vertices: %d triangles: %d\n", len(m.vx), m.tri_count)

	for i := 0; i < len(m.vx); i += 1 {
		fmt.sbprintf(&sb, "v %.9g %.9g %.9g\n", m.vx[i], m.vy[i], m.vz[i])
	}

	if smooth {
		vnx, vny, vnz := compute_vertex_normals(m, crease_deg, context.allocator)
		defer delete(vnx)
		defer delete(vny)
		defer delete(vnz)

		for i := 0; i < len(vnx); i += 1 {
			fmt.sbprintf(&sb, "vn %.9g %.9g %.9g\n", vnx[i], vny[i], vnz[i])
		}
		for t := 0; t < m.tri_count; t += 1 {
			i0 := int(m.idx[t * 3 + 0]) + 1
			i1 := int(m.idx[t * 3 + 1]) + 1
			i2 := int(m.idx[t * 3 + 2]) + 1
			n0 := t * 3 + 1
			n1 := t * 3 + 2
			n2 := t * 3 + 3
			fmt.sbprintf(&sb, "f %d//%d %d//%d %d//%d\n", i0, n0, i1, n1, i2, n2)
		}
	} else {
		for t := 0; t < m.tri_count; t += 1 {
			i0 := int(m.idx[t * 3 + 0]) + 1
			i1 := int(m.idx[t * 3 + 1]) + 1
			i2 := int(m.idx[t * 3 + 2]) + 1
			fmt.sbprintf(&sb, "f %d %d %d\n", i0, i1, i2)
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
