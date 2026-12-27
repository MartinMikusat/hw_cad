package mesh

import "core:math"

// Role: Deterministic spatial vertex-clustering LOD simplifier for previewing huge assemblies
//       (e.g. a 1M-triangle STEP tessellation) without mutating the authored geometry.
// Wiring: Companion to mesh.odin (Tri_Mesh, mesh_from_triangles, mesh_destroy); reuses the
//         double-precision triangle-area helper from repair.odin. Per-probe scratch (cell table,
//         key map, vertex->cell map, dedup set) is allocated from context.allocator and freed again
//         inside each probe, so a 12-step budget search releases every transient buffer as it goes;
//         the returned mesh owns storage from the caller's allocator.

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
	// Division form on purpose: `tc * 3` wraps for a corrupt/oversized `tri_count`, and the wrapped
	// bound would then accept a short `idx` so every later pass reads past its end.
	if tc <= 0 || tc > len(m.idx) / 3 {
		return false
	}
	// Every referenced index must be in range, otherwise the `vcell[...]` / vertex reads below
	// would run off the end of the SoA storage. `tc <= len(idx)/3` keeps `tc * 3` overflow-free.
	for t in 0 ..< tc * 3 {
		if int(m.idx[t]) >= vn {
			return false
		}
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
// non-finite or not a valid min/max pair). Zero/inf for a degenerate mesh; callers must reject those.
simplify_bounds_diag :: proc(m: ^Tri_Mesh) -> f64 {
	bmin := m.bounds_min
	bmax := m.bounds_max
	if !simplify_triple_finite(bmin[0], bmin[1], bmin[2]) ||
	   !simplify_triple_finite(bmax[0], bmax[1], bmax[2]) ||
	   !(bmax[0] >= bmin[0] && bmax[1] >= bmin[1] && bmax[2] >= bmin[2]) {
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

// Full-detail copy that keeps the welded indexed SoA layout: vertices, indices and the cached
// watertight flag are copied straight across (no triangle-soup unpacking, so vertex sharing and
// memory stay identical) and only the derived per-triangle data is recomputed.
simplify_clone_mesh :: proc(m: ^Tri_Mesh, allocator: type_of(context.allocator)) -> (out: Tri_Mesh, ok: bool) {
	// Same gate as the entry points, so the copy can never read a short `idx` or an out-of-range
	// index even when it is called directly.
	if !simplify_mesh_valid(m) {
		return {}, false
	}
	src_tc := m.tri_count
	vn := len(m.vx)
	out = Tri_Mesh{
		vx        = make([]f32, vn, allocator),
		vy        = make([]f32, vn, allocator),
		vz        = make([]f32, vn, allocator),
		idx       = make([]u32, src_tc * 3, allocator),
		allocator = allocator,
	}
	copy(out.vx, m.vx)
	copy(out.vy, m.vy)
	copy(out.vz, m.vz)
	copy(out.idx, m.idx[:src_tc * 3])
	mesh_compute_derived(&out)
	out.watertight = m.watertight
	return out, true
}

// Per-vertex weight: the summed area of its incident triangles. Zero for isolated vertices and for
// triangles touching a non-finite or out-of-range vertex (the remap drops those anyway). Computed
// once per simplify call and shared by every budget probe. The caller owns the returned slice and
// must `delete(it, allocator)` with the same allocator.
simplify_vertex_weights :: proc(
	m: ^Tri_Mesh,
	allocator := context.temp_allocator,
) -> []f64 {
	if m == nil {
		return nil
	}
	vn := len(m.vx)
	if len(m.vy) != vn || len(m.vz) != vn {
		return nil
	}
	src_tc := m.tri_count
	w := make([]f64, vn, allocator)
	// `tc <= len(idx)/3` was enforced by simplify_mesh_valid; re-derive it locally so a direct call
	// with a corrupt mesh cannot walk off `idx`.
	limit := len(m.idx) / 3
	if src_tc > limit {
		src_tc = limit
	}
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
	return w
}

// Representative cell position as f32. A non-finite f64 (NaN/Inf centroid from a hostile mesh) is
// mapped to 0 so the cell stays finite instead of poisoning every triangle that touches it, and the
// magnitude is clamped to SIMPLIFY_CELL_LIMIT so the f64 -> f32 narrowing is always defined.
simplify_rep_coord :: proc(v: f64) -> f32 {
	if !simplify_is_finite(v) {
		return 0.0
	}
	if v > SIMPLIFY_CELL_LIMIT {
		return f32(SIMPLIFY_CELL_LIMIT)
	}
	if v < -SIMPLIFY_CELL_LIMIT {
		return f32(-SIMPLIFY_CELL_LIMIT)
	}
	return f32(v)
}

// Winding-independent key of a cell triangle, so duplicated faces collapse onto one entry.
simplify_cell_triple_key :: proc(a, b, c: u32) -> [3]u32 {
	x, y, z := a, b, c
	if x > y {
		x, y = y, x
	}
	if y > z {
		y, z = z, y
	}
	if x > y {
		x, y = y, x
	}
	return [3]u32{x, y, z}
}

// Cluster `m` onto `cell` and return the surviving triangles as triples of cell indices.
// `cells` holds one accumulator/representative per occupied cell; `tri_cells` is deduplicated and
// free of collapsed, non-finite, collinear (zero-area) and folded (inverted-normal) faces. Only
// cell indices are emitted, so a count-only budget probe needs no positions and no Tri_Mesh at all.
//
// `stop_above` is a budget probe early-out: when it is > 0 the triangle pass stops as soon as the
// survivor count exceeds it, so an over-budget probe never scans or deduplicates the rest of the
// mesh. A count above `stop_above` is then a lower bound, which is all the bisection needs (it only
// asks "over budget?"); pass 0 to build the complete list.
simplify_cluster_cells :: proc(
	m: ^Tri_Mesh,
	cell: f64,
	w: []f64,
	stop_above := 0,
) -> (
	cells: [dynamic]Simplify_Cell,
	tri_cells: [dynamic][3]u32,
	ok: bool,
) {
	if m == nil || !simplify_is_finite(cell) || !(cell > 0) {
		return [dynamic]Simplify_Cell{}, [dynamic][3]u32{}, false
	}
	src_tc := m.tri_count
	vn := len(m.vx)
	if len(m.vy) != vn || len(m.vz) != vn || len(w) < vn {
		return [dynamic]Simplify_Cell{}, [dynamic][3]u32{}, false
	}
	// Clamp against `idx`: `mesh_compute_derived` always keeps these equal, but a hand-built mesh
	// must never make the triangle pass read past the index buffer.
	if limit := len(m.idx) / 3; src_tc > limit {
		src_tc = limit
	}
	if src_tc <= 0 {
		return [dynamic]Simplify_Cell{}, [dynamic][3]u32{}, false
	}
	ox, oy, oz := simplify_origin(m)

	// 1) Bucket every vertex into its cell (map lookup keeps this O(V) and fully deterministic:
	//    cell indices are handed out in first-encounter order, which follows vertex order).
	//
	//    `cells`/`tri_cells` are returned and freed by the caller with `delete`, so they take the
	//    real `context.allocator`; the three purely local tables are freed by the defers below.
	//    Using `context.temp_allocator` here would accumulate 12 copies of the whole cell table
	//    across a 12-step budget search.
	cells = make([dynamic]Simplify_Cell, 0, vn, context.allocator)
	key_to_cell := make(map[Simplify_Cell_Key]i32, vn, context.allocator)
	defer delete(key_to_cell)
	vcell := make([]i32, vn, context.allocator)
	defer delete(vcell, context.allocator)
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

	// 2) Representative position per occupied cell: area-weighted centroid, unweighted mean when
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
		c.px = simplify_rep_coord(rx)
		c.py = simplify_rep_coord(ry)
		c.pz = simplify_rep_coord(rz)
	}

	// 3) Remap triangles onto representatives, dropping collapsed, non-finite, zero-area and
	//    inverted faces. Cell indices are 1:1 with cell keys, so `c0 == c1` is exactly `k0 == k1`.
	//    Both containers are bounded by the stop budget so a probe that is already over budget does
	//    not reserve the full source triangle count.
	cap_hint := src_tc
	if stop_above > 0 && stop_above < cap_hint {
		cap_hint = stop_above + 1
	}
	tri_cells = make([dynamic][3]u32, 0, cap_hint, context.allocator)
	seen := make(map[[3]u32]bool, cap_hint, context.allocator)
	defer delete(seen)
	// A clustered face is collinear when |e1 x e2|^2 falls under a cell-relative epsilon: edges are
	// O(cell) long, so |cross|^2 is O(cell^4). The per-face `scale2` term below adds the same test
	// relative to the face's own edge lengths, so a sliver whose normal is below f64 resolution of
	// its own size is dropped instead of poisoning the downstream normals.
	collinear_eps := 1e-24 * cell * cell * cell * cell
	for t := 0; t < src_tc; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		// `simplify_mesh_valid` already rejects out-of-range indices, but this proc is reachable
		// directly: keep the read of `vcell` below provably in range.
		if int(i0) >= vn || int(i1) >= vn || int(i2) >= vn {
			continue
		}
		c0 := vcell[i0]
		c1 := vcell[i1]
		c2 := vcell[i2]
		if c0 == SIMPLIFY_INVALID_CELL || c1 == SIMPLIFY_INVALID_CELL || c2 == SIMPLIFY_INVALID_CELL {
			continue
		}
		if c0 == c1 || c1 == c2 || c0 == c2 {
			continue
		}
		// Pointers, not copies: Simplify_Cell is ~90 bytes and this loop is the hot path.
		p0 := &cells[c0]
		p1 := &cells[c1]
		p2 := &cells[c2]
		if !simplify_triple_finite(p0.px, p0.py, p0.pz) ||
		   !simplify_triple_finite(p1.px, p1.py, p1.pz) ||
		   !simplify_triple_finite(p2.px, p2.py, p2.pz) {
			continue
		}
		key := simplify_cell_triple_key(u32(c0), u32(c1), u32(c2))
		if seen[key] {
			continue
		}
		e1x := f64(p1.px) - f64(p0.px)
		e1y := f64(p1.py) - f64(p0.py)
		e1z := f64(p1.pz) - f64(p0.pz)
		e2x := f64(p2.px) - f64(p0.px)
		e2y := f64(p2.py) - f64(p0.py)
		e2z := f64(p2.pz) - f64(p0.pz)
		crx := e1y * e2z - e1z * e2y
		cry := e1z * e2x - e1x * e2z
		crz := e1x * e2y - e1y * e2x
		cross2 := crx * crx + cry * cry + crz * crz
		if !(cross2 > collinear_eps) {
			continue
		}
		scale2 := e1x * e1x + e1y * e1y + e1z * e1z + e2x * e2x + e2y * e2y + e2z * e2z
		if !(cross2 > 1e-30 * scale2 * scale2) {
			continue
		}
		// Orientation guard: clustering moves every corner inside its own cell, which can invert a
		// face on tight curvature. The clustered normal must still point the way the authored
		// triangle pointed, otherwise the folded face is dropped rather than emitted with a normal
		// that points into the part (and flips the sign of volume/DFM results downstream).
		ax, ay, az := f64(m.vx[i0]), f64(m.vy[i0]), f64(m.vz[i0])
		bx, by, bz := f64(m.vx[i1]), f64(m.vy[i1]), f64(m.vz[i1])
		cx, cy, cz := f64(m.vx[i2]), f64(m.vy[i2]), f64(m.vz[i2])
		srx := (by - ay) * (cz - az) - (bz - az) * (cy - ay)
		sry := (bz - az) * (cx - ax) - (bx - ax) * (cz - az)
		srz := (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
		src_cross2 := srx * srx + sry * sry + srz * srz
		// A degenerate authored triangle (exactly zero area, e.g. a duplicate vertex) has no normal
		// to compare against, so the orientation cannot be judged: keep the face. Otherwise the dot
		// product is compared against a length-relative epsilon, so the test is scale invariant
		// instead of hiding in an absolute 0 comparison.
		if src_cross2 > 0.0 {
			dot := crx * srx + cry * sry + crz * srz
			if dot < -1e-12 * math.sqrt(cross2 * src_cross2) {
				continue
			}
		}
		seen[key] = true
		append(&tri_cells, [3]u32{u32(c0), u32(c1), u32(c2)})
		if stop_above > 0 && len(tri_cells) > stop_above {
			break
		}
	}
	return cells, tri_cells, true
}

// Count-only probe: how many triangles survive clustering at `cell`. Used by the bisection so it
// never builds a throwaway Tri_Mesh; `cell` is f32 so the probe measures exactly what
// mesh_simplify_cluster would emit. `stop_above` is forwarded to the early-out: a returned count
// above it is a lower bound, which is still exactly "over budget".
simplify_count_out_tris :: proc(m: ^Tri_Mesh, cell: f32, w: []f64, stop_above := 0) -> (n: int, ok: bool) {
	cells, tri_cells, cells_ok := simplify_cluster_cells(m, f64(cell), w, stop_above)
	n = len(tri_cells)
	// Both are `[dynamic]`, so `delete` takes no allocator (they carry their own).
	delete(cells)
	delete(tri_cells)
	if !cells_ok {
		return 0, false
	}
	return n, true
}

// Deterministic vertex clustering to a uniform `cell_mm` grid.
//
// Each vertex is floor-quantized to an integer cell key; every occupied cell is folded into one
// representative position (incident-triangle-area weighted, so flat faces and curved silhouettes
// keep accurate centroids instead of drifting toward the cell center). Triangles are then
// re-mapped onto the representatives and every triangle whose corners land in fewer than three
// distinct cells is dropped, which is exactly the collapsed-triangle test. Duplicated faces,
// collinear (zero-area) faces and folded faces (clustered normal opposed to the authored normal)
// are dropped too, and the output is emitted as welded indexed SoA
// (one vertex per referenced cell), so vertex memory stays ~3x smaller than a triangle soup and
// `watertight` is recomputed on the shared vertices.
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

	// Weights are shared with the count-only budget probe so the target search pays for exactly one
	// weighting pass; the winning cell is then clustered with that very same `w`.
	w := simplify_vertex_weights(m, context.temp_allocator)
	defer delete(w, context.temp_allocator)
	return simplify_cluster_with_weights(m, cell_mm, w, allocator)
}

// Shared body of mesh_simplify_cluster for callers that already hold the per-vertex weights `w`
// (simplify_vertex_weights): mesh_simplify_target passes the weights it computed for the bisection
// instead of recomputing every incident-area sum a second time for the winning cell. `w` stays owned
// by the caller: this proc only reads it, and it must cover every vertex.
simplify_cluster_with_weights :: proc(
	m: ^Tri_Mesh,
	cell_mm: f32,
	w: []f64,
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
	if len(w) < len(m.vx) {
		return res, false
	}
	src_tc := m.tri_count

	cells, tri_cells, cells_ok := simplify_cluster_cells(m, cell, w)
	defer delete(cells)
	defer delete(tri_cells)
	if !cells_ok {
		return res, false
	}

	// 4) Emit welded indexed SoA: one vertex per surviving cell (unreferenced cells are compacted
	//    away) keeps vertex memory ~3x smaller than a triangle soup and lets the watertight check
	//    see shared vertices, so a closed simplified mesh stays watertight.
	ref := make([]bool, len(cells), context.temp_allocator)
	defer delete(ref, context.temp_allocator)
	for tri in tri_cells {
		ref[tri[0]] = true
		ref[tri[1]] = true
		ref[tri[2]] = true
	}
	remap := make([]u32, len(cells), context.temp_allocator)
	defer delete(remap, context.temp_allocator)
	out_vn := 0
	for i := 0; i < len(cells); i += 1 {
		if !ref[i] {
			continue
		}
		remap[i] = u32(out_vn)
		out_vn += 1
	}

	out := Tri_Mesh{
		vx        = make([]f32, out_vn, allocator),
		vy        = make([]f32, out_vn, allocator),
		vz        = make([]f32, out_vn, allocator),
		idx       = make([]u32, len(tri_cells) * 3, allocator),
		allocator = allocator,
	}
	for i := 0; i < len(cells); i += 1 {
		if !ref[i] {
			continue
		}
		c := cells[i]
		out.vx[remap[i]] = c.px
		out.vy[remap[i]] = c.py
		out.vz[remap[i]] = c.pz
	}
	for tri, t in tri_cells {
		out.idx[t * 3 + 0] = remap[tri[0]]
		out.idx[t * 3 + 1] = remap[tri[1]]
		out.idx[t * 3 + 2] = remap[tri[2]]
	}
	mesh_compute_derived(&out)
	_ = mesh_check_watertight(&out)

	res.mesh = out
	res.src_tris = src_tc
	res.dst_tris = res.mesh.tri_count
	res.reduction_ratio = f64(res.dst_tris) / f64(src_tc)
	return res, true
}

// Simplifies until the triangle count fits `target_tris`, keeping as much detail as possible.
//
// Twelve log-space bisection steps over cell_mm in [diag/10000, diag/2] (midpoint `sqrt(lo*hi)`,
// ~0.2% final cell precision) find the finest cell whose output still fits the budget, so high
// `target_tris / src_tris` ratios stay accurate. Every probe is count-only, so the search allocates
// no Tri_Mesh at all; the winning cell is built exactly once. Meshes already inside the budget are
// cloned at full detail (keeping their welded indices) instead of being touched.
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

	// One weighting pass for the whole search; every probe reuses it.
	w := simplify_vertex_weights(m, context.temp_allocator)
	defer delete(w, context.temp_allocator)

	lo := diag / 10000.0
	hi := diag * 0.5

	best_cell: f32
	best_tris := 0
	has_best := false
	fallback_cell: f32
	has_fallback := false

	for _ in 0 ..< 12 {
		mid := math.sqrt(lo * hi)
		cand_cell := f32(mid)
		// `stop_above = target_tris`: an over-budget probe stops as soon as it exceeds the budget
		// instead of finishing the whole triangle pass, and still reports "over budget" exactly.
		cand_tris, cand_ok := simplify_count_out_tris(m, cand_cell, w, target_tris)
		if !cand_ok {
			return res, false
		}
		// Total collapse: this cell is far too coarse, not too fine. NARROW THE UPPER BOUND so the
		// search moves toward finer cells; treating it as "inside budget" (which `0 <= target`
		// literally is) or as an over-budget fallback would end the search coarser still and return
		// an empty mesh with ok = true.
		if cand_tris == 0 {
			hi = mid
			continue
		}
		if cand_tris <= target_tris {
			// Inside budget: keep the finest under-budget probe seen so far (most surviving
			// triangles) and look for an even finer cell.
			if !has_best || cand_tris >= best_tris {
				best_cell = cand_cell
				best_tris = cand_tris
				has_best = true
			}
			hi = mid
			continue
		}
		// Over budget: keep the closest attempt so an unreachable budget still degrades gracefully.
		// Ranked by the COARSEST probe, not by `cand_tris`: with `stop_above = target_tris` every
		// over-budget probe reports exactly `target_tris + 1`, so the counts are all equal (and
		// useless for ranking), while the coarsest cell is the one that came closest to fitting.
		if !has_fallback || cand_cell > fallback_cell {
			fallback_cell = cand_cell
			has_fallback = true
		}
		lo = mid
	}

	// Build the winning mesh exactly once: the probe used the very same `cell` value and the very
	// same weights, so its count is exactly what this call emits (no second weighting pass).
	if has_best {
		return simplify_cluster_with_weights(m, best_cell, w, allocator)
	}
	if has_fallback {
		return simplify_cluster_with_weights(m, fallback_cell, w, allocator)
	}

	// Fully degenerate: every cell collapsed every triangle away.
	res.mesh = {}
	res.src_tris = src_tc
	res.dst_tris = 0
	res.cell_mm = f32(hi)
	res.reduction_ratio = 0.0
	return res, true
}
