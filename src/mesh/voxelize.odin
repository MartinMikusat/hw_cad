package mesh

import "core:math"
import "core:slice"

// Role: Sample closed solids at voxel centers and estimate vertical FDM supports.
// Wiring: Traverse the mesh BVH by column and export exposed cells as a Tri_Mesh.

Voxel_Grid :: struct {
	nx, ny, nz:     int,
	pitch_mm:       f32,
	origin_mm:      [3]f32,
	solid:          []u8, // X varies fastest. 0 = air, 1 = solid, 2 = support.
	solid_count:    int,
	support_count:  int,
	odd_columns:    int, // Columns with an unpaired entry/exit crossing (open mesh).
	pitch_clamped:  bool, // Requested pitch_mm was silently coarsened to fit max_dim.
	allocator:      type_of(context.allocator),
}

voxel_grid_destroy :: proc(vg: ^Voxel_Grid) {
	if vg == nil {
		return
	}
	if vg.solid != nil {
		delete(vg.solid, vg.allocator)
	}
	vg^ = {}
}

voxel_index :: #force_inline proc(vg: ^Voxel_Grid, x, y, z: int) -> int {
	return x + vg.nx * (y + vg.ny * z)
}

voxel_get :: #force_inline proc(vg: ^Voxel_Grid, x, y, z: int) -> u8 {
	if x < 0 || x >= vg.nx || y < 0 || y >= vg.ny || z < 0 || z >= vg.nz {
		return 0
	}
	return vg.solid[voxel_index(vg, x, y, z)]
}

// Project onto XY relative to the ray. Reversing a shared edge negates its
// determinant. Apply the same half-open rule to both projected windings.
voxel_crossing :: proc(m: ^Tri_Mesh, tri: u32, x, y: f64) -> (f64, bool) {
	px, py, pz: [3]f64
	for k in 0 ..< 3 {
		v := m.idx[3 * int(tri) + k]
		px[k] = f64(m.vx[v]) - x
		py[k] = f64(m.vy[v]) - y
		pz[k] = f64(m.vz[v])
	}
	w := [3]f64{
		px[1] * py[2] - py[1] * px[2],
		px[2] * py[0] - py[2] * px[0],
		px[0] * py[1] - py[0] * px[1],
	}
	area := w[0] + w[1] + w[2]
	// Relative degeneracy guard: an absolute epsilon is meaningless once the
	// column sits far from the origin, so scale by the largest vertex magnitude.
	scale2: f64 = 0
	for k in 0 ..< 3 {
		r2 := px[k] * px[k] + py[k] * py[k]
		if r2 > scale2 {
			scale2 = r2
		}
	}
	if !(math.abs(area) > 1e-12 * scale2) {
		return 0, false
	}
	for weight, k in w {
		if weight == 0 {
			a, b := (k + 1) % 3, (k + 2) % 3
			if area < 0 {
				a, b = b, a
			}
			if py[a] > py[b] || (py[a] == py[b] && px[a] >= px[b]) {
				return 0, false
			}
		} else if (weight < 0) != (area < 0) {
			return 0, false
		}
	}
	z := pz[0] + (w[1] * (pz[1] - pz[0]) + w[2] * (pz[2] - pz[0])) / area
	// Sliver triangles can extrapolate to a non-finite height; such hits are noise.
	if math.is_nan(z) || math.is_inf(z, 0) {
		return 0, false
	}
	return z, true
}

voxel_column_hits :: proc(m: ^Tri_Mesh, b: ^BVH, x, y: f64, hits: ^[dynamic]f64) {
	clear(hits)
	// bvh_subdivide caps depth below BVH_MAX_STACK, but keep the same push guard
	// used by the ray traversal so a malformed tree cannot overflow the stack.
	stack: [BVH_MAX_STACK]u32
	stack[0] = 0
	top := 1
	for top > 0 {
		top -= 1
		node := &b.nodes[stack[top]]
		if x < f64(node.bmin[0]) || x > f64(node.bmax[0]) ||
		   y < f64(node.bmin[1]) || y > f64(node.bmax[1]) {
			continue
		}
		if node.tri_count == 0 {
			if top + 2 <= BVH_MAX_STACK {
				stack[top] = node.left_first + 1
				stack[top + 1] = node.left_first
				top += 2
			}
			continue
		}
		for i in node.left_first ..< node.left_first + node.tri_count {
			if z, hit := voxel_crossing(m, b.tri_indices[i], x, y); hit {
				append(hits, z)
			}
		}
	}
	slice.sort(hits^[:])
}

voxelize_solid_bvh :: proc(
	m: ^Tri_Mesh,
	b: ^BVH,
	pitch_mm: f32,
	max_dim := 128,
	allocator := context.allocator,
) -> (vg: Voxel_Grid, ok: bool) {
	if m == nil || m.tri_count == 0 || b == nil || b.nodes_used == 0 ||
	   len(b.tri_indices) != m.tri_count || max_dim <= 0 ||
	   !(pitch_mm > 0 && pitch_mm <= math.F32_MAX) {
		return {}, false
	}
	// Validate every referenced vertex up front: a corrupt index must fail loudly
	// instead of sampling unrelated memory in the column loop below.
	vertex_count := len(m.vx)
	for v in m.idx {
		if int(v) >= vertex_count {
			return {}, false
		}
	}

	// Include the build plate below elevated parts. Preserve negative geometry.
	origin := m.bounds_min
	origin[2] = min(origin[2], 0)
	span: [3]f64
	pitch := pitch_mm
	clamped := false
	for axis in 0 ..< 3 {
		span[axis] = f64(m.bounds_max[axis]) - f64(origin[axis])
		if !(span[axis] > 0 && span[axis] <= f64(math.F32_MAX) * 2) {
			return {}, false
		}
		required := span[axis] / f64(max_dim)
		if required > f64(pitch) {
			pitch = f32(required)
			clamped = true
			// Round upward by one representable step if conversion rounded down.
			if f64(pitch) < required {
				bits := transmute(u32)pitch + 1
				pitch = transmute(f32)bits
			}
		}
	}
	if pitch > math.F32_MAX {
		return {}, false
	}
	step := f64(pitch)
	dims: [3]int
	count := 1
	for extent, axis in span {
		n := math.ceil(extent / step)
		if n >= f64(max(int)) {
			return {}, false
		}
		dims[axis] = min(int(n), max_dim)
		if count > max(int) / dims[axis] {
			return {}, false
		}
		count *= dims[axis]
	}
	vg = Voxel_Grid{
		nx            = dims[0],
		ny            = dims[1],
		nz            = dims[2],
		pitch_mm      = pitch,
		origin_mm     = origin,
		solid         = make([]u8, count, allocator),
		pitch_clamped = clamped,
		allocator     = allocator,
	}
	hits := make([dynamic]f64, 0, 8, allocator)
	defer delete(hits)
	for y in 0 ..< vg.ny {
		cy := f64(origin[1]) + (f64(y) + 0.5) * step
		for x in 0 ..< vg.nx {
			cx := f64(origin[0]) + (f64(x) + 0.5) * step
			voxel_column_hits(m, b, cx, cy, &hits)
			// An unpaired crossing means the mesh is open here; count it instead of
			// silently dropping the hit (which would leave holes in the solid).
			if len(hits) % 2 == 1 {
				vg.odd_columns += 1
			}
			// Each [entry, exit) span contains centers at origin + (z + 0.5) * pitch.
			for i := 0; i + 1 < len(hits); i += 2 {
				lo := (hits[i] - f64(origin[2])) / step - 0.5
				hi := (hits[i + 1] - f64(origin[2])) / step - 0.5
				// Clamp in f64 *before* the int cast: ARM64 fcvtzs saturates garbage
				// (NaN/out-of-range) instead of clamping, so int(math.ceil(...)) first
				// can produce an inverted or huge span.
				first := int(clamp(math.ceil(lo), 0.0, f64(vg.nz)))
				end := int(clamp(math.ceil(hi), 0.0, f64(vg.nz)))
				if !(end > first) {
					continue
				}
				for z in first ..< end {
					vg.solid[voxel_index(&vg, x, y, z)] = 1
				}
				vg.solid_count += end - first
			}
		}
	}
	return vg, true
}

voxel_mark_fdm_supports :: proc(vg: ^Voxel_Grid) -> (support_volume_mm3: f64) {
	vg.support_count = 0
	p := f64(vg.pitch_mm)
	base := f64(vg.origin_mm[2])
	for y in 0 ..< vg.ny {
		for x in 0 ..< vg.nx {
			// Each solid ends the drop above it and starts a new one below.
			covered := false
			for z := vg.nz - 1; z >= 0; z -= 1 {
				i := voxel_index(vg, x, y, z)
				if vg.solid[i] == 1 {
					covered = true
				} else if covered && base + (f64(z) + 0.5) * p >= 0 {
					// Supports are only real above the build plate; cells whose center
					// dips below z = 0 are phantom geometry, not printable support.
					vg.solid[i] = 2
					vg.support_count += 1
				} else {
					vg.solid[i] = 0
				}
			}
		}
	}
	return f64(vg.support_count) * p * p * p
}

voxel_to_mesh :: proc(vg: ^Voxel_Grid, include_supports := false, allocator := context.allocator) -> Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, min(max(vg.solid_count * 2 + 6, 16), 4_000_000), allocator)
	defer delete(tris)
	nx, ny, nz := vg.nx, vg.ny, vg.nz
	plane := nx * ny
	if nx <= 0 || ny <= 0 || nz <= 0 || len(vg.solid) < plane * nz {
		return mesh_from_triangles(tris[:], allocator, true)
	}
	pitch := vg.pitch_mm
	base := f64(vg.origin_mm[2])
	for z in 0 ..< nz {
		z_row := z * plane
		// Cell centers sit at origin + (index + 0.5) * pitch.
		center_z := base + (f64(z) + 0.5) * f64(pitch)
		for y in 0 ..< ny {
			row := z_row + y * nx
			for x in 0 ..< nx {
				i := row + x
				cell := vg.solid[i]
				if cell != 1 && !(include_supports && cell == 2) {
					continue
				}
				// Never emit the phantom supports that dip below the build plate.
				if cell == 2 && center_z < 0 {
					continue
				}
				pos := [3]int{x, y, z}
				lo, hi: [3]f32
				for k in 0 ..< 3 {
					lo[k] = vg.origin_mm[k] + f32(pos[k]) * pitch
					hi[k] = vg.origin_mm[k] + f32(pos[k] + 1) * pitch
				}
				for axis in 0 ..< 3 {
					for side in 0 ..< 2 {
						// Neighbour lookups are inlined against the linear index to keep
						// the inner loop free of per-voxel division and modulo.
						ni := i - plane
						in_bounds := z > 0
						switch axis {
						case 0:
							if side == 0 {
								ni, in_bounds = i - 1, x > 0
							} else {
								ni, in_bounds = i + 1, x + 1 < nx
							}
						case 1:
							if side == 0 {
								ni, in_bounds = i - nx, y > 0
							} else {
								ni, in_bounds = i + nx, y + 1 < ny
							}
						case 2:
							if side == 1 {
								ni, in_bounds = i + plane, z + 1 < nz
							}
						}
						if in_bounds {
							value := vg.solid[ni]
							if value == 1 || (include_supports && value == 2) {
								continue
							}
						}
						// Cyclic axes give u cross v = +axis. Swap them for the low face.
						u, v := (axis + 1) % 3, (axis + 2) % 3
						a := lo
						if side == 0 {
							u, v = v, u
						} else {
							a[axis] = hi[axis]
						}
						b, c, d := a, a, a
						b[u] = hi[u]
						c[u], c[v] = hi[u], hi[v]
						d[v] = hi[v]
						append(&tris, [3][3]f32{a, b, c}, [3][3]f32{a, c, d})
					}
				}
			}
		}
	}
	return mesh_from_triangles(tris[:], allocator, true)
}
