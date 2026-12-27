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

// Upper bound on the builder capacity guessed from the mesh size. The guess only saves
// reallocations; anything larger is left to the builder's own growth so a bogus/huge mesh
// header can never turn into a single multi-gigabyte reservation.
OBJ_MAX_PRESIZE :: 256 << 20

// Longest object/material name token that is copied into the file (longer names are truncated).
OBJ_NAME_MAX :: 200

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

// True when the component is a usable finite number (no NaN, no Inf).
@(private = "file")
obj_ok :: proc(v: f32) -> bool {
	x := f64(v)
	return !math.is_nan(x) && !math.is_inf(x)
}

// Canonicalize one corner normal: any non-finite component collapses the whole normal to the +Z
// fallback used by the degenerate-face path, so `vn` lines can never carry NaN/Inf.
@(private = "file")
obj_safe_normal :: proc(x: f32, y: f32, z: f32) -> [3]f32 {
	if !obj_ok(x) || !obj_ok(y) || !obj_ok(z) {
		return {0, 0, 1}
	}
	return {x, y, z}
}

// Number of vertices the SoA position arrays can jointly supply: every emitted index must be
// inside all three of `vx`/`vy`/`vz`, so a mesh with ragged arrays must not be read past them.
@(private = "file")
obj_vertex_count :: proc(m: ^Tri_Mesh) -> int {
	if m == nil {
		return 0
	}
	n := min(len(m.vx), len(m.vy))
	return min(n, len(m.vz))
}

// True when triangle `t` references only in-range vertices. Out-of-range indices would otherwise
// be emitted as OBJ faces pointing past the `v` block, which is silently corrupt geometry.
@(private = "file")
obj_tri_sane :: proc(m: ^Tri_Mesh, vcount: int, t: int) -> bool {
	if m == nil || t < 0 || vcount <= 0 {
		return false
	}
	c := t * 3
	if c < 0 || c + 2 >= len(m.idx) {
		return false
	}
	return int(m.idx[c]) < vcount &&
		int(m.idx[c + 1]) < vcount &&
		int(m.idx[c + 2]) < vcount
}

// Overflow-checked multiply/add used for the builder's capacity guess and corner counts.
@(private = "file")
obj_sat_mul :: proc(a: int, b: int) -> int {
	if a <= 0 || b <= 0 {
		return 0
	}
	if a > max(int) / b {
		return max(int)
	}
	return a * b
}

@(private = "file")
obj_sat_add :: proc(a: int, b: int) -> int {
	if b <= 0 {
		return a
	}
	if a > max(int) - b {
		return max(int)
	}
	return a + b
}

// Copy an object/material name into `dst` as a single safe token: C0 controls, DEL, and UTF-8
// encoded C1 controls are dropped (a raw '\n' would inject an arbitrary OBJ statement), tabs and
// spaces fold to '_', and the result is truncated to the destination size. Never allocates.
@(private = "file")
obj_sanitize_name :: proc(dst: []u8, name: string) -> string {
	if len(name) == 0 || len(dst) == 0 {
		return ""
	}
	n := 0
	i := 0
	for i < len(name) {
		c := name[i]
		i += 1
		if c < 0x20 || c == 0x7F {
			// C0 control (includes '\n', '\r', '\t') and DEL.
			continue
		}
		if c == 0xC2 && i < len(name) {
			// C1 controls are UTF-8 encoded as 0xC2 0x80..0x9F.
			nxt := name[i]
			if nxt >= 0x80 && nxt <= 0x9F {
				i += 1
				continue
			}
		}
		if c == ' ' {
			c = '_'
		}
		if n >= len(dst) {
			break
		}
		dst[n] = c
		n += 1
	}
	return string(dst[:n])
}

// Compute per-corner (length = tri_count * 3) unit normals by area-weighted averaging of
// neighboring face normals whose angle with the corner's own face normal is <= crease_deg.
// Returns empty slices (never panics) when the mesh is empty or internally inconsistent.
compute_vertex_normals :: proc(
	m: ^Tri_Mesh,
	crease_deg: f32 = 45.0,
	allocator := context.allocator,
) -> (vnx, vny, vnz: []f32) {
	if m == nil || m.tri_count <= 0 {
		return
	}
	// A corner count that overflows int would silently size every buffer below incorrectly.
	if m.tri_count > (max(int) - 4) / 3 {
		return
	}
	corners := m.tri_count * 3
	// The linked-list indices are i32, so the corner count must fit that range.
	if corners <= 0 || corners > int(max(i32)) {
		return
	}
	vcount := obj_vertex_count(m)
	if vcount == 0 || len(m.idx) < corners {
		return
	}
	if len(m.nx) < m.tri_count || len(m.ny) < m.tri_count || len(m.nz) < m.tri_count {
		return
	}
	if len(m.tri_area) < m.tri_count {
		return
	}

	// Per-triangle gates, computed once so the hot neighbor loop tests a bool:
	//  - `sane`   : every corner index is inside the position arrays (safe to read `vx/vy/vz`);
	//  - `usable` : the cached normal and area are finite and the area is strictly positive
	//               (an infinite weight would turn the blend into Inf * 0 = NaN).
	tri_sane := make([]bool, m.tri_count, allocator)
	defer delete(tri_sane, allocator)
	tri_usable := make([]bool, m.tri_count, allocator)
	defer delete(tri_usable, allocator)
	any_sane := false
	for t := 0; t < m.tri_count; t += 1 {
		sane := obj_tri_sane(m, vcount, t)
		tri_sane[t] = sane
		if sane {
			any_sane = true
		}
		w := m.tri_area[t]
		tri_usable[t] = sane &&
			w > 0 &&
			obj_ok(w) &&
			obj_ok(m.nx[t]) &&
			obj_ok(m.ny[t]) &&
			obj_ok(m.nz[t])
	}
	if !any_sane {
		return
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

	// Build a per-position linked list of corner indices. Corners of out-of-range triangles
	// or non-finite positions are left out (next[c] = -1) so non-finite vertices can never
	// pile into bucket (0,0,0) and trigger O(corners^2) neighbor walks.
	for c := 0; c < corners; c += 1 {
		next[c] = -1
		if !tri_sane[c / 3] {
			continue
		}
		vi := int(m.idx[c])
		px := m.vx[vi]
		py := m.vy[vi]
		pz := m.vz[vi]
		if math.is_nan(f64(px)) || math.is_inf(f64(px)) ||
		   math.is_nan(f64(py)) || math.is_inf(f64(py)) ||
		   math.is_nan(f64(pz)) || math.is_inf(f64(pz)) {
			continue
		}
		k := QPt {
			x = obj_quantize(px, quant_inv),
			y = obj_quantize(py, quant_inv),
			z = obj_quantize(pz, quant_inv),
		}
		if h, exists := head[k]; exists {
			next[c] = h
		}
		head[k] = i32(c)
	}

	// A NaN/Inf crease angle would poison every comparison below; fall back to the default.
	crease := f64(crease_deg)
	if math.is_nan(crease) || math.is_inf(crease) {
		crease = 45.0
	}
	cos_crease := math.cos(crease * math.PI / 180.0)
	for t := 0; t < m.tri_count; t += 1 {
		fnx: f64 = 0
		fny: f64 = 0
		fnz: f64 = 0
		flen: f64 = 0
		// Degenerate, out-of-range or non-finite own-face normal: no crease reference exists, so
		// blending across neighbors would smear hard edges or propagate NaNs.
		own_bad := !tri_sane[t]
		if !own_bad {
			fnx = f64(m.nx[t])
			fny = f64(m.ny[t])
			fnz = f64(m.nz[t])
			flen = math.sqrt(fnx * fnx + fny * fny + fnz * fnz)
			own_bad = math.is_nan(flen) || math.is_inf(flen) || flen <= 1e-12
		}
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
			vi := int(m.idx[c])
			px := m.vx[vi]
			py := m.vy[vi]
			pz := m.vz[vi]
			if math.is_nan(f64(px)) || math.is_inf(f64(px)) ||
			   math.is_nan(f64(py)) || math.is_inf(f64(py)) ||
			   math.is_nan(f64(pz)) || math.is_inf(f64(pz)) {
				vnx[c] = f32(fnx / flen)
				vny[c] = f32(fny / flen)
				vnz[c] = f32(fnz / flen)
				continue
			}
			ck := QPt {
				x = obj_quantize(px, quant_inv),
				y = obj_quantize(py, quant_inv),
				z = obj_quantize(pz, quant_inv),
			}
			if start, exists := head[ck]; exists {
				for j := start; j >= 0; j = next[j] {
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
			}
			slen := math.sqrt(sx * sx + sy * sy + sz * sz)
			if slen > 1e-12 && !math.is_inf(slen) && !math.is_nan(slen) {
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
// Non-finite positions/normals are folded to finite values, out-of-range faces are skipped, and
// `object_name` (when non-empty) is emitted as a sanitized `o` statement.
obj_encode :: proc(
	m: ^Tri_Mesh,
	smooth := true,
	crease_deg: f32 = 45.0,
	allocator := context.allocator,
	object_name: string = "",
) -> string {
	if m == nil || m.tri_count < 0 {
		return ""
	}
	// `tri_count * 3` sizes every corner buffer and index computation; refuse a count whose
	// product would overflow int instead of emitting a corrupt file.
	if m.tri_count > (max(int) - 4) / 3 {
		return ""
	}
	corners := m.tri_count * 3
	vcount := obj_vertex_count(m)
	tri_ok := len(m.idx) >= corners

	// Pre-size the builder from the SoA sizes (overflow-checked, then capped) so large meshes do
	// not re-run the growth checks ~17 times.
	est: int = 128
	est = obj_sat_add(est, obj_sat_mul(vcount, 44))
	est = obj_sat_add(est, obj_sat_mul(corners, 26))
	est = obj_sat_add(est, obj_sat_mul(m.tri_count, 26))
	est = min(est, OBJ_MAX_PRESIZE)
	sb := strings.builder_make_len_cap(0, est, allocator)
	// Each line is formatted into a stack buffer and copied in, so the builder never
	// re-runs its growth checks per field (large meshes no longer double ~17 times).
	line_buf: [192]u8

	strings.write_string(&sb, "# hw_cad Wavefront OBJ\n")
	s := fmt.bprintf(line_buf[:], "# vertices: %d triangles: %d\n", vcount, m.tri_count)
	strings.write_string(&sb, s)

	// A raw '\n' (or other control byte) in a name would inject an arbitrary OBJ statement.
	if len(object_name) > 0 {
		name_buf: [OBJ_NAME_MAX]u8
		name := obj_sanitize_name(name_buf[:], object_name)
		if len(name) > 0 {
			strings.write_string(&sb, "o ")
			strings.write_string(&sb, name)
			strings.write_byte(&sb, '\n')
		}
	}

	for i := 0; i < vcount; i += 1 {
		s = fmt.bprintf(
			line_buf[:],
			"v %.9g %.9g %.9g\n",
			obj_finite(m.vx[i]),
			obj_finite(m.vy[i]),
			obj_finite(m.vz[i]),
		)
		strings.write_string(&sb, s)
	}

	wrote_faces := false
	if tri_ok && vcount > 0 && m.tri_count > 0 && smooth {
		vnx, vny, vnz := compute_vertex_normals(m, crease_deg, allocator)
		defer delete(vnx, allocator)
		defer delete(vny, allocator)
		defer delete(vnz, allocator)
		if len(vnx) >= corners && len(vny) >= corners && len(vnz) >= corners {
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
				// Skip faces referencing vertices that were never emitted.
				if !obj_tri_sane(m, vcount, t) {
					continue
				}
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

	if !wrote_faces && tri_ok && vcount > 0 {
		for t := 0; t < m.tri_count; t += 1 {
			if !obj_tri_sane(m, vcount, t) {
				continue
			}
			i0 := int(m.idx[t * 3 + 0]) + 1
			i1 := int(m.idx[t * 3 + 1]) + 1
			i2 := int(m.idx[t * 3 + 2]) + 1
			s = fmt.bprintf(line_buf[:], "f %d %d %d\n", i0, i1, i2)
			strings.write_string(&sb, s)
		}
	}

	return strings.to_string(sb)
}

// Write the OBJ encoding of m to path, returning true on success. An empty path or an
// unencodable mesh reports failure instead of touching the filesystem.
obj_write_file :: proc(
	path: string,
	m: ^Tri_Mesh,
	smooth := true,
	crease_deg: f32 = 45.0,
	object_name: string = "",
) -> bool {
	if len(path) == 0 || m == nil {
		return false
	}
	txt := obj_encode(m, smooth, crease_deg, context.allocator, object_name)
	defer delete(txt)
	if len(txt) == 0 {
		return false
	}
	tmp_path := strings.concatenate({path, ".tmp"}, context.temp_allocator)
	defer delete(tmp_path, context.temp_allocator)
	if os.write_entire_file_from_string(tmp_path, txt) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	if os.rename(tmp_path, path) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	return true
}
