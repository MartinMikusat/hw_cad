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

// Fold a position/normal component into a value that is safe to print: NaN and Inf collapse to
// 0 and -0.0 folds to +0.0, so an encoded OBJ never contains `nan`, `inf`, or a signed-zero token
// (importers and downstream solvers reject or mis-transform those tokens).
@(private = "file")
obj_finite :: proc(v: f32) -> f32 {
	if math.is_nan(f64(v)) || math.is_inf(f64(v)) {
		return 0
	}
	if v == 0 {
		return 0
	}
	return v
}

// Canonicalize one corner normal: any non-finite component collapses the whole normal to the +Z
// fallback used by the degenerate-face path, so `vn` lines can never carry NaN/Inf.
@(private = "file")
obj_safe_normal :: proc(x: f32, y: f32, z: f32) -> [3]f32 {
	if math.is_nan(f64(x)) || math.is_inf(f64(x)) ||
	   math.is_nan(f64(y)) || math.is_inf(f64(y)) ||
	   math.is_nan(f64(z)) || math.is_inf(f64(z)) {
		return {0, 0, 1}
	}
	return {x, y, z}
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

	// Precompute per-triangle usability so the hot neighbor loop only tests one bool: a face
	// whose area or normal is non-finite (NaN/Inf from a poisoned vertex) must never contribute
	// to a corner blend, and an infinite weight would turn the blend into Inf * 0 = NaN.
	tri_usable := make([]bool, m.tri_count, allocator)
	defer delete(tri_usable, allocator)
	for t := 0; t < m.tri_count; t += 1 {
		w := m.tri_area[t]
		nx := m.nx[t]
		ny := m.ny[t]
		nz := m.nz[t]
		tri_usable[t] = w > 0 &&
			!math.is_inf(f64(w)) &&
			!math.is_nan(f64(nx)) && !math.is_inf(f64(nx)) &&
			!math.is_nan(f64(ny)) && !math.is_inf(f64(ny)) &&
			!math.is_nan(f64(nz)) && !math.is_inf(f64(nz))
	}

	cos_crease := f64(math.cos(crease_deg * math.PI / 180.0))
	for t := 0; t < m.tri_count; t += 1 {
		fnx := f64(m.nx[t])
		fny := f64(m.ny[t])
		fnz := f64(m.nz[t])
		flen := math.sqrt(fnx * fnx + fny * fny + fnz * fnz)
		// Degenerate or non-finite own-face normal: no crease reference exists, so blending
		// across neighbors would smear hard edges or propagate NaNs.
		own_bad := math.is_nan(flen) || math.is_inf(flen) || flen <= 1e-12
		for k := 0; k < 3; k += 1 {
			c := t * 3 + k
			// Emit the +Z fallback and move on.
			if own_bad {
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
				if !tri_usable[t2] {
					continue
				}
				w := f64(m.tri_area[t2])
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
			if slen > 1e-12 && !math.is_inf(slen) {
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

// Encode a Tri_Mesh as Wavefront OBJ. When smooth is true, per-corner normals are emitted —
// deduplicated, so each unique normal appears once — and faces reference normals
// (`f v//vn ...`); otherwise faces are position-only (`f v ...`).
obj_encode :: proc(
	m: ^Tri_Mesh,
	smooth := true,
	crease_deg: f32 = 45.0,
	allocator := context.allocator,
) -> string {
	corners := m.tri_count * 3
	est := len(m.vx) * 44 + corners * 24 + m.tri_count * 26
	sb := strings.builder_make_len_cap(0, est, allocator)
	// Each line is formatted into a stack buffer and copied in, so the builder never
	// re-runs its growth checks per field (large meshes no longer double ~17 times).
	line_buf: [128]u8

	strings.write_string(&sb, "# hw_cad Wavefront OBJ\n")
	s := fmt.bprintf(line_buf[:], "# vertices: %d triangles: %d\n", len(m.vx), m.tri_count)
	strings.write_string(&sb, s)

	for i := 0; i < len(m.vx); i += 1 {
		s = fmt.bprintf(
			line_buf[:],
			"v %.9g %.9g %.9g\n",
			obj_finite(m.vx[i]),
			obj_finite(m.vy[i]),
			obj_finite(m.vz[i]),
		)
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
			QN :: struct {
				x, y, z: i32,
			}
			// 1e-4 grid on the unit normal: welded/indexed meshes repeat the same smooth
			// direction across thousands of corners, so emitting each unique `vn` once and
			// referencing it by index removes the tri_count * 3 normal-line bloat (a box
			// drops 36 -> 6 lines). The i32 keys canonicalize -0.0 to +0.0 for free.
			quant_inv: f64 = 10000.0
			norm_idx := make([]u32, corners, allocator)
			defer delete(norm_idx, allocator)
			seen := make(map[QN]u32, max(16, min(corners, 4096)), allocator)
			defer delete(seen)
			// Emission order follows first use, so the output stays deterministic.
			n_emitted: u32 = 0
			for i := 0; i < corners; i += 1 {
				n := obj_safe_normal(vnx[i], vny[i], vnz[i])
				key := QN {
					x = obj_quantize(n[0], quant_inv),
					y = obj_quantize(n[1], quant_inv),
					z = obj_quantize(n[2], quant_inv),
				}
				if known, exists := seen[key]; exists {
					norm_idx[i] = known
					continue
				}
				n_emitted += 1
				seen[key] = n_emitted
				norm_idx[i] = n_emitted
				s = fmt.bprintf(
					line_buf[:],
					"vn %.9g %.9g %.9g\n",
					obj_finite(n[0]),
					obj_finite(n[1]),
					obj_finite(n[2]),
				)
				strings.write_string(&sb, s)
			}
			for t := 0; t < m.tri_count; t += 1 {
				i0 := int(m.idx[t * 3 + 0]) + 1
				i1 := int(m.idx[t * 3 + 1]) + 1
				i2 := int(m.idx[t * 3 + 2]) + 1
				n0 := norm_idx[t * 3 + 0]
				n1 := norm_idx[t * 3 + 1]
				n2 := norm_idx[t * 3 + 2]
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
