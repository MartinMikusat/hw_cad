package mesh

import "core:math"
import "core:slice"

// Role: Sample closed solids at voxel centers and estimate vertical FDM supports.
// Wiring: Traverse the mesh BVH by column and export exposed cells as a Tri_Mesh.

// Hard caps, checked *before* any allocation: hostile or corrupt inputs (absurd
// bounds, sub-normal pitch, adversarial max_dim) must neither overflow the cell
// count nor OOM the process.
VOXEL_GRID_MAX_DIM    :: 1024
VOXEL_GRID_MAX_CELLS  :: 32 * 1024 * 1024
// An open/degenerate mesh can emit one crossing per triangle in a column; capping
// the scratch list keeps per-column memory bounded.
VOXEL_COLUMN_MAX_HITS :: 4096

// core:math has no is_finite, and both NaN and +-Inf must be rejected explicitly.
voxel_finite :: #force_inline proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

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
	if m == nil || m.tri_count <= 0 || int(tri) >= m.tri_count {
		return 0, false
	}
	first := 3 * int(tri)
	if first + 2 >= len(m.idx) {
		return 0, false
	}
	// vy/vz are indexed with the same vertex id, so all three arrays must agree.
	vertex_count := min(len(m.vx), min(len(m.vy), len(m.vz)))
	px, py, pz: [3]f64
	for k in 0 ..< 3 {
		v := int(m.idx[first + k])
		if v >= vertex_count {
			return 0, false
		}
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
	if !voxel_finite(z) {
		return 0, false
	}
	return z, true
}

voxel_column_hits :: proc(m: ^Tri_Mesh, b: ^BVH, x, y: f64, hits: ^[dynamic]f64) {
	if hits == nil {
		return
	}
	clear(hits)
	if m == nil || b == nil || m.tri_count <= 0 || len(b.nodes) == 0 || len(b.tri_indices) == 0 {
		return
	}
	// Only the nodes the build actually produced are meaningful; the arena may be
	// larger than nodes_used and its tail is uninitialised.
	node_count := min(len(b.nodes), int(b.nodes_used))
	if node_count <= 0 {
		return
	}
	tri_len := len(b.tri_indices)
	tri_count := m.tri_count
	// bvh_subdivide caps depth below BVH_MAX_STACK, but keep the same push guard
	// used by the ray traversal so a malformed tree cannot overflow the stack.
	stack: [BVH_MAX_STACK]u32
	stack[0] = 0
	top := 1
	for top > 0 {
		top -= 1
		pi := int(stack[top])
		if pi < 0 || pi >= node_count {
			continue
		}
		node := &b.nodes[pi]
		if x < f64(node.bmin[0]) || x > f64(node.bmax[0]) ||
		   y < f64(node.bmin[1]) || y > f64(node.bmax[1]) {
			continue
		}
		if node.tri_count == 0 {
			// Children must move forward (left_first > parent) and stay in range;
			// otherwise a corrupt/self-referential interior node loops forever.
			child := int(node.left_first)
			if child > pi && child + 1 < node_count && top + 2 <= BVH_MAX_STACK {
				stack[top] = u32(child + 1)
				stack[top + 1] = u32(child)
				top += 2
			}
			continue
		}
		// Clamp the leaf range to the tri_indices length: a stale node must not read
		// outside the payload.
		leaf_first := int(node.left_first)
		if leaf_first < 0 || leaf_first >= tri_len {
			continue
		}
		leaf_end := min(leaf_first + int(node.tri_count), tri_len)
		for i in leaf_first ..< leaf_end {
			t := b.tri_indices[i]
			if int(t) >= tri_count {
				continue
			}
			if z, hit := voxel_crossing(m, t, x, y); hit {
				// Degenerate meshes can produce a crossing per triangle; stop growing
				// instead of allocating without bound.
				if len(hits) >= VOXEL_COLUMN_MAX_HITS {
					break
				}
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
	if m == nil || b == nil || allocator.procedure == nil || max_dim <= 0 ||
	   m.tri_count <= 0 || b.nodes_used == 0 || len(b.nodes) == 0 ||
	   len(b.tri_indices) != m.tri_count || !(pitch_mm > 0) ||
	   !voxel_finite(f64(pitch_mm)) {
		return {}, false
	}
	// Validate every referenced vertex up front: a corrupt index must fail loudly
	// instead of sampling unrelated memory in the column loop below. vy/vz are
	// indexed with the same vertex id, so all three arrays must agree.
	if m.tri_count > len(m.idx) / 3 {
		return {}, false
	}
	vertex_count := min(len(m.vx), min(len(m.vy), len(m.vz)))
	for v in m.idx {
		if int(v) >= vertex_count {
			return {}, false
		}
	}
	// Bounds must be finite and ordered per axis: NaN/Inf would poison span/origin
	// and produce an enormous or inverted grid.
	for axis in 0 ..< 3 {
		mn := f64(m.bounds_min[axis])
		mx := f64(m.bounds_max[axis])
		if !voxel_finite(mn) || !voxel_finite(mx) || !(mx > mn) {
			return {}, false
		}
	}

	// Include the build plate below elevated parts. Preserve negative geometry.
	origin := m.bounds_min
	origin[2] = min(origin[2], 0)
	res := min(max_dim, VOXEL_GRID_MAX_DIM)
	span: [3]f64
	pitch := pitch_mm
	clamped := false
	for axis in 0 ..< 3 {
		span[axis] = f64(m.bounds_max[axis]) - f64(origin[axis])
		if !(span[axis] > 0) || !voxel_finite(span[axis]) {
			return {}, false
		}
		required := span[axis] / f64(res)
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
	if !(pitch > 0) || !voxel_finite(f64(pitch)) {
		return {}, false
	}
	step := f64(pitch)
	inv_step := 1.0 / step
	dims: [3]int
	count := 1
	for extent, axis in span {
		n := math.ceil(extent * inv_step)
		if !voxel_finite(n) || n < 1 || n >= f64(max(int)) {
			return {}, false
		}
		axis_dim := min(int(n), res)
		// Checked multiply against the hard cell cap: no int overflow, no OOM.
		if axis_dim <= 0 || count > VOXEL_GRID_MAX_CELLS / axis_dim {
			return {}, false
		}
		count *= axis_dim
		dims[axis] = axis_dim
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
	// Hoist every invariant out of the per-column loop.
	ox := f64(origin[0])
	oy := f64(origin[1])
	oz := f64(origin[2])
	half := 0.5 * step
	plane := vg.nx * vg.ny
	nz_f := f64(vg.nz)
	for y in 0 ..< vg.ny {
		cy := oy + f64(y) * step + half
		for x in 0 ..< vg.nx {
			cx := ox + f64(x) * step + half
			voxel_column_hits(m, b, cx, cy, &hits)
			// An unpaired crossing means the mesh is open here; count it instead of
			// silently dropping the hit (which would leave holes in the solid).
			if len(hits) % 2 == 1 {
				vg.odd_columns += 1
			}
			col := x + vg.nx * y
			// Each [entry, exit) span contains centers at origin + (z + 0.5) * pitch.
			for i := 0; i + 1 < len(hits); i += 2 {
				lo := (hits[i] - oz) * inv_step - 0.5
				hi := (hits[i + 1] - oz) * inv_step - 0.5
				if !voxel_finite(lo) || !voxel_finite(hi) {
					continue
				}
				// Clamp in f64 *before* the int cast: ARM64 fcvtzs saturates garbage
				// (NaN/out-of-range) instead of clamping, so int(math.ceil(...)) first
				// can produce an inverted or huge span.
				first := int(clamp(math.ceil(lo), 0.0, nz_f))
				end := int(clamp(math.ceil(hi), 0.0, nz_f))
				if !(end > first) {
					continue
				}
				// Count filled cells, not spans: overlapping spans (duplicate or
				// shared-edge crossings) must not inflate solid_count past nx*ny*nz.
				idx := col + plane * first
				for _ in first ..< end {
					if vg.solid[idx] != 1 {
						vg.solid[idx] = 1
						vg.solid_count += 1
					}
					idx += plane
				}
			}
		}
	}
	return vg, true
}

voxel_mark_fdm_supports :: proc(vg: ^Voxel_Grid) -> (support_volume_mm3: f64) {
	if vg == nil {
		return 0
	}
	vg.support_count = 0
	p := f64(vg.pitch_mm)
	base := f64(vg.origin_mm[2])
	if vg.nx <= 0 || vg.ny <= 0 || vg.nz <= 0 || !(p > 0) ||
	   !voxel_finite(p) || !voxel_finite(base) {
		return 0
	}
	// Extent checks come first so nx * ny * nz can never wrap.
	if vg.ny > max(int) / vg.nx {
		return 0
	}
	plane := vg.nx * vg.ny
	if vg.nz > max(int) / plane || len(vg.solid) < plane * vg.nz {
		return 0
	}
	for y in 0 ..< vg.ny {
		for x in 0 ..< vg.nx {
			// Each solid ends the drop above it and starts a new one below.
			covered := false
			i := x + vg.nx * y + plane * (vg.nz - 1)
			for z := vg.nz - 1; z >= 0; z -= 1 {
				cell := vg.solid[i]
				if cell == 1 {
					covered = true
				} else if covered && base + (f64(z) + 0.5) * p >= 0 {
					// Supports are only real above the build plate; cells whose center
					// dips below z = 0 are phantom geometry, not printable support.
					vg.solid[i] = 2
					vg.support_count += 1
				} else {
					vg.solid[i] = 0
				}
				i -= plane
			}
		}
	}
	return f64(vg.support_count) * p * p * p
}

voxel_to_mesh :: proc(vg: ^Voxel_Grid, include_supports := false, allocator := context.allocator) -> Tri_Mesh {
	if vg == nil || allocator.procedure == nil {
		return {}
	}
	nx, ny, nz := vg.nx, vg.ny, vg.nz
	pitch := vg.pitch_mm
	// Cell extents must be finite and positive, else every emitted face is garbage
	// (and the neighbour index arithmetic can leave the array).
	valid := nx > 0 && ny > 0 && nz > 0 && pitch > 0 && voxel_finite(f64(pitch))
	if valid {
		for axis in 0 ..< 3 {
			if !voxel_finite(f64(vg.origin_mm[axis])) {
				valid = false
			}
		}
	}
	plane := 0
	if valid {
		if ny > max(int) / nx {
			valid = false
		} else {
			plane = nx * ny
			if nz > max(int) / plane || len(vg.solid) < plane * nz {
				valid = false
			}
		}
	}
	// Pre-allocate against the real cell count: solid_count of a hand-built grid can
	// be arbitrary, and this capacity must never overflow.
	cells := min(vg.solid_count, len(vg.solid))
	if cells > 2_000_000 {
		cells = 2_000_000
	}
	prealloc := 16
	if cells > 0 {
		prealloc = max(cells * 2 + 6, 16)
	}
	tris := make([dynamic][3][3]f32, 0, prealloc, allocator)
	defer delete(tris)
	if !valid {
		return mesh_from_triangles(tris[:], allocator, true)
	}
	p := f64(pitch)
	o := vg.origin_mm
	base := f64(o[2])
	for z in 0 ..< nz {
		z_row := z * plane
		// Cell centers sit at origin + (index + 0.5) * pitch.
		center_z := base + (f64(z) + 0.5) * p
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
					lo[k] = o[k] + f32(pos[k]) * pitch
					hi[k] = o[k] + f32(pos[k] + 1) * pitch
				}
				for axis in 0 ..< 3 {
					for side in 0 ..< 2 {
						// Neighbour lookups are inlined against the linear index to keep
						// the inner loop free of per-voxel division and modulo.
						ni := i - plane
						in_bounds := z > 0
						nc := z - 1 // neighbour z, for the below-plate test below
						switch axis {
						case 0:
							nc = z
							if side == 0 {
								ni, in_bounds = i - 1, x > 0
							} else {
								ni, in_bounds = i + 1, x + 1 < nx
							}
						case 1:
							nc = z
							if side == 0 {
								ni, in_bounds = i - nx, y > 0
							} else {
								ni, in_bounds = i + nx, y + 1 < ny
							}
						case 2:
							if side == 1 {
								ni, in_bounds, nc = i + plane, z + 1 < nz, z + 1
							}
						}
						if in_bounds {
							neighbour := vg.solid[ni]
							filled := neighbour == 1
							// A support cell below the plate is never exported, so it must
							// not occlude the face separating it from real geometry.
							if include_supports && neighbour == 2 {
								filled = base + (f64(nc) + 0.5) * p >= 0
							}
							if filled {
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
