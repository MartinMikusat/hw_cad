package mesh

import "core:math"

// Role: Deterministic spatial vertex-clustering LOD simplifier for previewing huge assemblies
//       (e.g. a 1M-triangle STEP tessellation) without mutating the authored geometry.
// Wiring: Companion to mesh.odin (Tri_Mesh, mesh_from_triangles, mesh_destroy); reuses the
//         double-precision triangle-area helper from repair.odin. All scratch state lives in
//         context.temp_allocator; the returned mesh owns storage from the caller's allocator.

// Outcome of one simplification pass. `mesh` owns its own storage: release it with mesh_destroy.
Simplify_Result :: struct {
	mesh:            Tri_Mesh,
	src_tris:        int,
	dst_tris:        int,
	cell_mm:         f32,
	reduction_ratio: f64, // dst_tris / src_tris
}

// Integer cluster cell key: floor((p - origin) / cell_mm) on every axis.
Simplify_Cell_Key :: [3]i64

// Cell index sentinel for vertices that cannot be clustered (NaN/Inf coordinates or a value
// that would saturate the i64 cell grid). Triangles referencing it are dropped.
SIMPLIFY_INVALID_CELL :: i32(-1)

// Cell coordinates at or beyond this magnitude are refused: the f64 -> i64 cast stays far inside
// max(i64) = 9.22e18, so clustered keys can never wrap.
SIMPLIFY_CELL_LIMIT :: 4.0e18

// Per-cell accumulator. Positions are summed twice so a cell holding only zero-area (isolated)
// vertices still gets a sane representative instead of a 0/0 NaN.
Simplify_Cell :: struct {
	sx, sy, sz: f64, // area-weighted position sums
	sw:         f64, // accumulated incident-triangle area (weight total)
	ax, ay, az: f64, // unweighted position sums
	n:          i32, // vertices folded into this cell
	px, py, pz: f32, // representative position used by the output triangles
}

simplify_is_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// True only for a fully finite triple; non-finite vertices never enter the cluster grid.
simplify_triple_finite :: proc(x, y, z: f32) -> bool {
	return simplify_is_finite(f64(x)) && simplify_is_finite(f64(y)) && simplify_is_finite(f64(z))
}

// Shared shape validation: the SoA axes must agree in length and every referenced triangle
// index must be in range. Kept separate so both entry points reject the same bad inputs.
simplify_mesh_valid :: proc(m: ^Tri_Mesh) -> bool {
	if m == nil {
		return false
	}
	vn := len(m.vx)
	if vn == 0 || len(m.vy) != vn || len(m.vz) != vn {
		return false
	}
	tc := m.tri_count
	if tc <= 0 || len(m.idx) < tc * 3 {
		return false
	}
	return true
}

// Cluster origin: the mesh bounds when they are usable, else the first finite vertex, else the
// world origin. Any origin produces the same clusters; bounds only keep the cell keys small.
simplify_origin :: proc(m: ^Tri_Mesh) -> (ox, oy, oz: f64) {
	if simplify_triple_finite(m.bounds_min[0], m.bounds_min[1], m.bounds_min[2]) &&
	   simplify_triple_finite(m.bounds_max[0], m.bounds_max[1], m.bounds_max[2]) {
		return f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])
	}
	for i := 0; i < len(m.vx); i += 1 {
		if simplify_triple_finite(m.vx[i], m.vy[i], m.vz[i]) {
			return f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])
		}
	}
	return 0.0, 0.0, 0.0
}

// Bounding-box diagonal in millimeters (falls back to a vertex scan when the cached bounds are
// stale or non-finite). Zero/inf for a degenerate mesh; callers must reject those.
simplify_bounds_diag :: proc(m: ^Tri_Mesh) -> f64 {
	bmin := m.bounds_min
	bmax := m.bounds_max
	if !simplify_triple_finite(bmin[0], bmin[1], bmin[2]) ||
	   !simplify_triple_finite(bmax[0], bmax[1], bmax[2]) {
		have := false
		for i := 0; i < len(m.vx); i += 1 {
			if !simplify_triple_finite(m.vx[i], m.vy[i], m.vz[i]) {
				continue
			}
			p := [3]f32{m.vx[i], m.vy[i], m.vz[i]}
			if !have {
				bmin = p
				bmax = p
				have = true
				continue
			}
			bmin[0] = min(bmin[0], p[0])
			bmin[1] = min(bmin[1], p[1])
			bmin[2] = min(bmin[2], p[2])
			bmax[0] = max(bmax[0], p[0])
			bmax[1] = max(bmax[1], p[1])
			bmax[2] = max(bmax[2], p[2])
		}
		if !have {
			return 0.0
		}
	}
	dx := f64(bmax[0]) - f64(bmin[0])
	dy := f64(bmax[1]) - f64(bmin[1])
	dz := f64(bmax[2]) - f64(bmin[2])
	return math.sqrt(dx * dx + dy * dy + dz * dz)
}

// Floor-quantizes one coordinate, relative to `origin`, onto the integer cell grid.
simplify_cell_coord :: proc(v, origin, cell: f64) -> (c: i64, ok: bool) {
	d := v - origin
	if !simplify_is_finite(d) {
		return 0, false
	}
	q := math.floor(d / cell)
	if !simplify_is_finite(q) || math.abs(q) >= SIMPLIFY_CELL_LIMIT {
		return 0, false
	}
	return i64(q), true
}

// Cell key of one vertex; `ok` is false for non-finite coordinates and grid saturation.
simplify_cell_key :: proc(
	x, y, z: f32,
	ox, oy, oz, cell: f64,
) -> (
	k: Simplify_Cell_Key,
	ok: bool,
) {
	cx, okx := simplify_cell_coord(f64(x), ox, cell)
	if !okx {
		return {}, false
	}
	cy, oky := simplify_cell_coord(f64(y), oy, cell)
	if !oky {
		return {}, false
	}
	cz, okz := simplify_cell_coord(f64(z), oz, cell)
	if !okz {
		return {}, false
	}
	return Simplify_Cell_Key{cx, cy, cz}, true
}

// Full-detail copy rebuilt from triangle positions: derived data is recomputed and no storage is
// shared with `m`, so the clone is independently destroyable.
simplify_clone_mesh :: proc(m: ^Tri_Mesh, allocator: type_of(context.allocator)) -> (out: Tri_Mesh, ok: bool) {
	src_tc := m.tri_count
	vn := len(m.vx)
	tris := make([][3][3]f32, src_tc, context.temp_allocator)
	for t := 0; t < src_tc; t += 1 {
		for k := 0; k < 3; k += 1 {
			i := m.idx[t * 3 + k]
			if int(i) >= vn {
				return {}, false
			}
			tris[t][k] = [3]f32{m.vx[i], m.vy[i], m.vz[i]}
		}
	}
	return mesh_from_triangles(tris[:], allocator, m.watertight), true
}

// Deterministic vertex clustering to a uniform `cell_mm` grid.
//
// Each vertex is floor-quantized to an integer cell key; every occupied cell is folded into one
// representative position (incident-triangle-area weighted, so flat faces and curved silhouettes
// keep accurate centroids instead of drifting toward the cell center). Triangles are then
// re-mapped onto the representatives and every triangle whose corners land in fewer than three
// distinct cells is dropped, which is exactly the collapsed-triangle test.
//
// Returns ok = false for a nil/empty/inconsistent mesh or a non-finite, non-positive `cell_mm`.
// `res.mesh` is empty only when every triangle collapses (degenerate input).
mesh_simplify_cluster :: proc(
	m: ^Tri_Mesh,
	cell_mm: f32,
	allocator := context.allocator,
) -> (
	res: Simplify_Result,
	ok: bool,
) {
	res.cell_mm = cell_mm
	if !simplify_mesh_valid(m) {
		return res, false
	}
	cell := f64(cell_mm)
	if !simplify_is_finite(cell) || !(cell > 0.0) {
		return res, false
	}
	src_tc := m.tri_count
	vn := len(m.vx)
	ox, oy, oz := simplify_origin(m)

	// 1) Per-vertex weight: the summed area of its incident triangles. Zero for isolated vertices
	// and for triangles touching a non-finite vertex (those are dropped below anyway).
	w := make([]f64, vn, context.temp_allocator)
	for t := 0; t < src_tc; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		if int(i0) >= vn || int(i1) >= vn || int(i2) >= vn {
			continue
		}
		if !simplify_triple_finite(m.vx[i0], m.vy[i0], m.vz[i0]) ||
		   !simplify_triple_finite(m.vx[i1], m.vy[i1], m.vz[i1]) ||
		   !simplify_triple_finite(m.vx[i2], m.vy[i2], m.vz[i2]) {
			continue
		}
		a := repair_tri_area(m, i0, i1, i2)
		w[i0] += a
		w[i1] += a
		w[i2] += a
	}

	// 2) Bucket every vertex into its cell (map lookup keeps this O(V) and fully deterministic:
	//    cell indices are handed out in first-encounter order, which follows vertex order).
	cells := make([dynamic]Simplify_Cell, 0, max(vn / 4, 16), context.temp_allocator)
	key_to_cell := make(map[Simplify_Cell_Key]i32, vn, context.temp_allocator)
	defer delete(key_to_cell)
	vcell := make([]i32, vn, context.temp_allocator)
	for i := 0; i < vn; i += 1 {
		vcell[i] = SIMPLIFY_INVALID_CELL
		key, key_ok := simplify_cell_key(m.vx[i], m.vy[i], m.vz[i], ox, oy, oz, cell)
		if !key_ok {
			continue
		}
		ci, found := key_to_cell[key]
		if !found {
			ci = i32(len(cells))
			append(&cells, Simplify_Cell{})
			key_to_cell[key] = ci
		}
		c := &cells[ci]
		x := f64(m.vx[i])
		y := f64(m.vy[i])
		z := f64(m.vz[i])
		wi := w[i]
		c.sx += x * wi
		c.sy += y * wi
		c.sz += z * wi
		c.sw += wi
		c.ax += x
		c.ay += y
		c.az += z
		c.n += 1
		vcell[i] = ci
	}

	// 3) Representative position per occupied cell: area-weighted centroid, unweighted mean when
	//    the cell only holds zero-area geometry.
	for i := 0; i < len(cells); i += 1 {
		c := &cells[i]
		rx, ry, rz: f64
		if c.sw > 0.0 {
			inv := 1.0 / c.sw
			rx = c.sx * inv
			ry = c.sy * inv
			rz = c.sz * inv
		} else if c.n > 0 {
			inv := 1.0 / f64(c.n)
			rx = c.ax * inv
			ry = c.ay * inv
			rz = c.az * inv
		} else {
			continue
		}
		c.px = f32(rx)
		c.py = f32(ry)
		c.pz = f32(rz)
	}

	// 4) Remap triangles onto representatives, dropping collapsed and non-finite faces.
	//    Cell indices are 1:1 with cell keys, so `c0 == c1` is exactly `k0 == k1`.
	out_tris := make([dynamic][3][3]f32, 0, src_tc, context.temp_allocator)
	for t := 0; t < src_tc; t += 1 {
		c0 := vcell[m.idx[t * 3 + 0]]
		c1 := vcell[m.idx[t * 3 + 1]]
		c2 := vcell[m.idx[t * 3 + 2]]
		if c0 == SIMPLIFY_INVALID_CELL || c1 == SIMPLIFY_INVALID_CELL || c2 == SIMPLIFY_INVALID_CELL {
			continue
		}
		if c0 == c1 || c1 == c2 || c0 == c2 {
			continue
		}
		p0 := cells[c0]
		p1 := cells[c1]
		p2 := cells[c2]
		if !simplify_triple_finite(p0.px, p0.py, p0.pz) ||
		   !simplify_triple_finite(p1.px, p1.py, p1.pz) ||
		   !simplify_triple_finite(p2.px, p2.py, p2.pz) {
			continue
		}
		append(
			&out_tris,
			[3][3]f32{
				{p0.px, p0.py, p0.pz},
				{p1.px, p1.py, p1.pz},
				{p2.px, p2.py, p2.pz},
			},
		)
	}

	res.mesh = mesh_from_triangles(out_tris[:], allocator, false)
	res.src_tris = src_tc
	res.dst_tris = res.mesh.tri_count
	res.reduction_ratio = f64(res.dst_tris) / f64(src_tc)
	return res, true
}

// Simplifies until the triangle count fits `target_tris`, keeping as much detail as possible.
//
// A short binary search (10 halvings of the log cell range, i.e. ~1% final cell precision) over
// cell_mm in [diag/1000, diag/2] finds the smallest cell whose output still fits the budget; the
// smallest fitting cell is the highest-detail answer. Meshes already inside the budget are cloned
// at full detail instead of being touched.
//
// Returns ok = false for a nil/empty/inconsistent mesh or `target_tris <= 0`. When the budget is
// unreachable (degenerate geometry) the closest over-budget result is returned rather than an
// empty mesh.
mesh_simplify_target :: proc(
	m: ^Tri_Mesh,
	target_tris: int,
	allocator := context.allocator,
) -> (
	res: Simplify_Result,
	ok: bool,
) {
	if target_tris <= 0 || !simplify_mesh_valid(m) {
		return res, false
	}
	src_tc := m.tri_count

	if src_tc <= target_tris {
		clone, clone_ok := simplify_clone_mesh(m, allocator)
		if !clone_ok {
			return res, false
		}
		res.mesh = clone
		res.src_tris = src_tc
		res.dst_tris = clone.tri_count
		res.cell_mm = 0.0
		res.reduction_ratio = 1.0
		return res, true
	}

	diag := simplify_bounds_diag(m)
	if !simplify_is_finite(diag) || !(diag > 0.0) {
		return res, false
	}

	lo := diag / 1000.0
	hi := diag / 2.0

	best: Simplify_Result
	has_best := false
	fallback: Simplify_Result
	has_fallback := false

	for _ in 0 ..< 10 {
		mid := 0.5 * (lo + hi)
		cand, cand_ok := mesh_simplify_cluster(m, f32(mid), allocator)
		if !cand_ok {
			if has_best {
				mesh_destroy(&best.mesh)
			}
			if has_fallback {
				mesh_destroy(&fallback.mesh)
			}
			return res, false
		}
		if cand.dst_tris > 0 && cand.dst_tris <= target_tris {
			// Inside budget: remember it and try a finer cell to preserve more detail.
			if has_best {
				mesh_destroy(&best.mesh)
			}
			best = cand
			has_best = true
			hi = mid
			continue
		}
		// Over budget: keep the closest attempt so an unreachable budget still degrades gracefully.
		if cand.dst_tris > 0 && (!has_fallback || cand.dst_tris < fallback.dst_tris) {
			if has_fallback {
				mesh_destroy(&fallback.mesh)
			}
			fallback = cand
			has_fallback = true
		} else {
			mesh_destroy(&cand.mesh)
		}
		lo = mid
	}

	if has_best {
		if has_fallback {
			mesh_destroy(&fallback.mesh)
		}
		res = best
		return res, true
	}
	if has_fallback {
		res = fallback
		return res, true
	}

	// Fully degenerate: every cell collapsed every triangle away.
	res.mesh = {}
	res.src_tris = src_tc
	res.dst_tris = 0
	res.cell_mm = f32(hi)
	res.reduction_ratio = 0.0
	return res, true
}
