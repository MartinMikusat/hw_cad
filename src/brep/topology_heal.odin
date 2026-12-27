package brep

import "core:math"
import "hwcad:mesh"

// Role: Hairline-crack diagnosis (open/non-manifold edge census plus nearest
//       opposite-directed edge pairing) and a deterministic Union-Find boundary welder
//       that sews B-rep/mesh tessellation cracks back to watertight.
// Wiring: Consumes mesh.Tri_Mesh and rebuilds through mesh.mesh_from_triangles, so a
//         healed mesh is judged by the same 0.001 mm quantized weld grid that
//         mesh.mesh_check_watertight uses. All scratch state comes from `allocator`
//         and is released before return; there are no globals or hidden heap churn.

TH_QUANT_INV :: 1000.0 // 0.001 mm vertex-identity grid, mirrors mesh_check_watertight
TH_MIN_CELL :: 1e-6 // Smallest spatial-hash cell; keeps the grid finite for tol 0.
TH_AREA_EPS :: 1e-12 // Cross-product length below which a triangle is a collapsed sliver.
TH_COORD_LIMIT :: 2.0e9 // Quantized coordinates beyond this cannot be trusted as i32.

// Per-undirected-edge census: how many triangles use it and in which net direction.
TH_Edge_State :: struct {
	count: i32, // Number of triangle edges mapped onto this undirected edge.
	net:   i32, // +1 per a -> b use, -1 per b -> a use; 0 means consistent winding.
}

// One directed triangle edge with both its quantized identity and exact endpoints.
TH_Dir_Edge :: struct {
	ka: [3]i32, // Quantized origin (edge identity, tolerance 0.001 mm)
	kb: [3]i32, // Quantized destination
	pa: [3]f64, // Exact origin position for gap measurement
	pb: [3]f64, // Exact destination position
}

Gap_Diagnostics :: struct {
	open_edges:         int, // Undirected edges used by exactly one triangle.
	non_manifold_edges: int, // Edges used by 3+ triangles, or twice in the same direction.
	paired_gaps:        int, // Opposite-directed open edges that pair within the search radius.
	max_gap_mm:         f64, // Largest paired crack width, 0 when nothing paired.
	mean_gap_mm:        f64, // Mean paired crack width, 0 when nothing paired.
	watertight:         bool,
}

Heal_Result :: struct {
	mesh_data:       mesh.Tri_Mesh,
	before:          Gap_Diagnostics,
	after:           Gap_Diagnostics,
	vertices_merged: int,
	dropped_slivers: int,
	healed:          bool, // true if after.watertight (or after.open_edges < before.open_edges)
}

// --- scratch helpers -------------------------------------------------------------

// Quantizes one vertex onto the 0.001 mm identity grid. `ok` is false for NaN/Inf or
// coordinates that would overflow i32, so those vertices are never welded.
th_quant :: proc(x, y, z: f32, inv: f64) -> (key: [3]i32, ok: bool) {
	fx, fy, fz := f64(x), f64(y), f64(z)
	if math.is_nan(fx) || math.is_inf(fx, 0) {
		return {}, false
	}
	if math.is_nan(fy) || math.is_inf(fy, 0) {
		return {}, false
	}
	if math.is_nan(fz) || math.is_inf(fz, 0) {
		return {}, false
	}
	qx, qy, qz := math.round(fx * inv), math.round(fy * inv), math.round(fz * inv)
	if math.abs(qx) > TH_COORD_LIMIT || math.abs(qy) > TH_COORD_LIMIT || math.abs(qz) > TH_COORD_LIMIT {
		return {}, false
	}
	return [3]i32{i32(qx), i32(qy), i32(qz)}, true
}

// Total order on quantized points so undirected edges get a canonical orientation.
th_key_less :: proc(a, b: [3]i32) -> bool {
	if a[0] != b[0] {
		return a[0] < b[0]
	}
	if a[1] != b[1] {
		return a[1] < b[1]
	}
	return a[2] < b[2]
}

// Canonical undirected edge key plus whether the input ran in key order.
th_edge_key :: proc(a, b: [3]i32) -> (key: [2][3]i32, forward: bool) {
	if th_key_less(a, b) {
		return [2][3]i32{a, b}, true
	}
	return [2][3]i32{b, a}, false
}

th_dist2 :: proc(a, b: [3]f64) -> f64 {
	dx, dy, dz := a[0] - b[0], a[1] - b[1], a[2] - b[2]
	return dx * dx + dy * dy + dz * dz
}

th_dist :: proc(a, b: [3]f64) -> f64 {
	return math.sqrt(th_dist2(a, b))
}

th_mid :: proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5}
}

// Integer cell of a point for a grid whose cell size equals the search radius, so any
// two points within `cell` of each other differ by at most one cell per axis.
th_cell :: proc(p: [3]f64, cell: f64) -> [3]i64 {
	return [3]i64{
		i64(math.floor(p[0] / cell)),
		i64(math.floor(p[1] / cell)),
		i64(math.floor(p[2] / cell)),
	}
}

// Length of the triangle's doubled area normal; used to detect collapsed slivers.
th_dbl_area :: proc(p0, p1, p2: [3]f32) -> f64 {
	e1 := [3]f64{f64(p1[0] - p0[0]), f64(p1[1] - p0[1]), f64(p1[2] - p0[2])}
	e2 := [3]f64{f64(p2[0] - p0[0]), f64(p2[1] - p0[1]), f64(p2[2] - p0[2])}
	cx := e1[1] * e2[2] - e1[2] * e2[1]
	cy := e1[2] * e2[0] - e1[0] * e2[2]
	cz := e1[0] * e2[1] - e1[1] * e2[0]
	return math.sqrt(cx * cx + cy * cy + cz * cz)
}

th_point_finite :: proc(p: [3]f32) -> bool {
	for c in p {
		v := f64(c)
		if math.is_nan(v) || math.is_inf(v, 0) {
			return false
		}
	}
	return true
}

// Union-Find over original vertex indices, with path halving and union by rank.
th_uf_find :: proc(parent: []int, x: int) -> int {
	root := x
	for parent[root] != root {
		root = parent[root]
	}
	cur := x
	for parent[cur] != root {
		next := parent[cur]
		parent[cur] = root
		cur = next
	}
	return root
}

th_uf_union :: proc(parent, rank: []int, a, b: int) {
	ra := th_uf_find(parent, a)
	rb := th_uf_find(parent, b)
	if ra == rb {
		return
	}
	if rank[ra] < rank[rb] {
		ra, rb = rb, ra
	}
	parent[rb] = ra
	if rank[ra] == rank[rb] {
		rank[ra] += 1
	}
}

// Clamps a caller-supplied search radius into a usable non-negative value.
th_search_radius :: proc(max_search_mm: f64) -> f64 {
	if math.is_nan(max_search_mm) || math.is_inf(max_search_mm, 0) || max_search_mm <= 0.0 {
		return 0.0
	}
	return max_search_mm
}

// --- public API ------------------------------------------------------------------

// Measures open/non-manifold edges and pairs nearest opposite-directed open edges
// whose endpoints sit within `max_search_mm` to quantify hairline cracks.
// `non_manifold_edges` also counts edges used twice in the same direction (inconsistent
// winding), since those break watertightness exactly like a 3-way shared edge does.
diagnose_mesh_gaps :: proc(
	m: ^mesh.Tri_Mesh,
	max_search_mm := 1.0,
	allocator := context.allocator,
) -> Gap_Diagnostics {
	res: Gap_Diagnostics
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	if m == nil {
		return res
	}
	nv := len(m.vx)
	tc := m.tri_count
	if tc <= 0 {
		tc = len(m.idx) / 3
	}
	if len(m.idx) / 3 < tc {
		tc = len(m.idx) / 3
	}
	if nv == 0 || tc == 0 {
		return res
	}
	search := th_search_radius(max_search_mm)

	vkeys := make([][3]i32, nv, alloc)
	vok := make([]bool, nv, alloc)
	defer delete(vkeys, alloc)
	defer delete(vok, alloc)
	for i := 0; i < nv; i += 1 {
		k, good := th_quant(m.vx[i], m.vy[i], m.vz[i], TH_QUANT_INV)
		vkeys[i] = k
		vok[i] = good
	}

	counts := make(map[[2][3]i32]TH_Edge_State, tc * 2 + 1, alloc)
	defer delete(counts)
	dir_edges := make([dynamic]TH_Dir_Edge, 0, tc * 3, alloc)
	defer delete(dir_edges)

	skipped_tris := 0
	for t := 0; t < tc; t += 1 {
		i0 := int(m.idx[t * 3 + 0])
		i1 := int(m.idx[t * 3 + 1])
		i2 := int(m.idx[t * 3 + 2])
		if i0 >= nv || i1 >= nv || i2 >= nv || !vok[i0] || !vok[i1] || !vok[i2] {
			skipped_tris += 1
			continue
		}
		idxs := [3]int{i0, i1, i2}
		for k := 0; k < 3; k += 1 {
			a, b := idxs[k], idxs[(k + 1) % 3]
			ka, kb := vkeys[a], vkeys[b]
			if ka == kb {
				continue
			}
			key, forward := th_edge_key(ka, kb)
			st := counts[key]
			st.count += 1
			if forward {
				st.net += 1
			} else {
				st.net -= 1
			}
			counts[key] = st
			append(&dir_edges, TH_Dir_Edge{
				ka = ka,
				kb = kb,
				pa = [3]f64{f64(m.vx[a]), f64(m.vy[a]), f64(m.vz[a])},
				pb = [3]f64{f64(m.vx[b]), f64(m.vy[b]), f64(m.vz[b])},
			})
		}
	}

	for _, st in counts {
		if st.count == 1 {
			res.open_edges += 1
		} else if st.count >= 3 || st.net != 0 {
			res.non_manifold_edges += 1
		}
	}

	// Deterministic open-edge order: triangle order, then corner order.
	open_edges := make([dynamic]TH_Dir_Edge, 0, len(dir_edges) / 4 + 1, alloc)
	defer delete(open_edges)
	for e in dir_edges {
		key, _ := th_edge_key(e.ka, e.kb)
		st := counts[key]
		if st.count == 1 {
			append(&open_edges, e)
		}
	}

	n_open := len(open_edges)
	if n_open >= 2 && search > 0.0 {
		cell := max(search, TH_MIN_CELL)
		heads := make(map[[3]i64]int, n_open * 2 + 1, alloc)
		defer delete(heads)
		nexts := make([]int, n_open, alloc)
		defer delete(nexts, alloc)
		paired := make([]bool, n_open, alloc)
		defer delete(paired, alloc)
		for e, i in open_edges {
			nexts[i] = -1
			c := th_cell(th_mid(e.pa, e.pb), cell)
			if head, has := heads[c]; has {
				nexts[i] = head
			}
			heads[c] = i
		}
		gap_sum: f64
		for i := 0; i < n_open; i += 1 {
			if paired[i] {
				continue
			}
			best_j := -1
			best_gap := search
			ci := th_cell(th_mid(open_edges[i].pa, open_edges[i].pb), cell)
			for dz := i64(-1); dz <= 1; dz += 1 {
				for dy := i64(-1); dy <= 1; dy += 1 {
					for dx := i64(-1); dx <= 1; dx += 1 {
						nk := [3]i64{ci[0] + dx, ci[1] + dy, ci[2] + dz}
						head, has := heads[nk]
						if !has {
							continue
						}
						for j := head; j >= 0; j = nexts[j] {
							if j == i || paired[j] {
								continue
							}
							// Opposite-directed: i's start pairs with j's end and vice versa.
							gap := max(
								th_dist(open_edges[i].pa, open_edges[j].pb),
								th_dist(open_edges[i].pb, open_edges[j].pa),
							)
							if gap > search {
								continue
							}
							if best_j < 0 || gap < best_gap - 1e-12 {
								best_gap = gap
								best_j = j
							}
						}
					}
				}
			}
			if best_j >= 0 {
				paired[i] = true
				paired[best_j] = true
				res.paired_gaps += 1
				gap_sum += best_gap
				if best_gap > res.max_gap_mm {
					res.max_gap_mm = best_gap
				}
			}
		}
		if res.paired_gaps > 0 {
			res.mean_gap_mm = gap_sum / f64(res.paired_gaps)
		}
	}

	res.watertight = skipped_tris == 0 && res.open_edges == 0 && res.non_manifold_edges == 0 && len(counts) > 0
	return res
}

// Deterministically clusters near-coincident boundary vertices within `tol_mm`
// using Union-Find on a spatial hash grid (27-neighbor lookup), averages each
// cluster to its centroid, drops triangles that collapse to degenerate slivers,
// and rebuilds `Tri_Mesh` with watertight check.
// Only vertices incident to an open edge take part in clustering, so clean interior
// geometry never shifts. Large intentional gaps (wider than `tol_mm`) stay open.
heal_mesh_gaps :: proc(
	m: ^mesh.Tri_Mesh,
	tol_mm := 0.05,
	allocator := context.allocator,
) -> (res: Heal_Result, err_msg: string, ok: bool) {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	if m == nil {
		return res, "heal_mesh_gaps: mesh pointer is nil", false
	}
	if math.is_nan(tol_mm) || math.is_inf(tol_mm, 0) || tol_mm < 0.0 {
		return res, "heal_mesh_gaps: tol_mm must be finite and non-negative", false
	}
	// Gap reporting radius tracks the weld tolerance so `after` describes the same scale.
	search := max(tol_mm, TH_MIN_CELL) * 4.0
	res.before = diagnose_mesh_gaps(m, search, alloc)

	nv := len(m.vx)
	tc := m.tri_count
	if tc <= 0 {
		tc = len(m.idx) / 3
	}
	if len(m.idx) / 3 < tc {
		tc = len(m.idx) / 3
	}
	if nv == 0 || tc == 0 {
		// An empty input heals into an empty, safely destroyable mesh.
		res.mesh_data = mesh.Tri_Mesh{allocator = alloc}
		res.healed = false
		return res, "", true
	}

	vkeys := make([][3]i32, nv, alloc)
	vok := make([]bool, nv, alloc)
	defer delete(vkeys, alloc)
	defer delete(vok, alloc)
	for i := 0; i < nv; i += 1 {
		k, good := th_quant(m.vx[i], m.vy[i], m.vz[i], TH_QUANT_INV)
		vkeys[i] = k
		vok[i] = good
	}

	// Pass 1: undirected edge census, identical to the diagnostic pass.
	counts := make(map[[2][3]i32]TH_Edge_State, tc * 2 + 1, alloc)
	defer delete(counts)
	for t := 0; t < tc; t += 1 {
		i0 := int(m.idx[t * 3 + 0])
		i1 := int(m.idx[t * 3 + 1])
		i2 := int(m.idx[t * 3 + 2])
		if i0 >= nv || i1 >= nv || i2 >= nv || !vok[i0] || !vok[i1] || !vok[i2] {
			continue
		}
		idxs := [3]int{i0, i1, i2}
		for k := 0; k < 3; k += 1 {
			a, b := idxs[k], idxs[(k + 1) % 3]
			ka, kb := vkeys[a], vkeys[b]
			if ka == kb {
				continue
			}
			key, forward := th_edge_key(ka, kb)
			st := counts[key]
			st.count += 1
			if forward {
				st.net += 1
			} else {
				st.net -= 1
			}
			counts[key] = st
		}
	}

	// Pass 2: mark the vertices incident to at least one open edge, AND propagate
	// across identical quantized coordinates so unwelded triangle-soup corners move together.
	boundary := make([]bool, nv, alloc)
	defer delete(boundary, alloc)
	boundary_keys := make(map[[3]i32]bool, nv + 1, alloc)
	defer delete(boundary_keys)
	for t := 0; t < tc; t += 1 {
		i0 := int(m.idx[t * 3 + 0])
		i1 := int(m.idx[t * 3 + 1])
		i2 := int(m.idx[t * 3 + 2])
		if i0 >= nv || i1 >= nv || i2 >= nv || !vok[i0] || !vok[i1] || !vok[i2] {
			continue
		}
		idxs := [3]int{i0, i1, i2}
		for k := 0; k < 3; k += 1 {
			a, b := idxs[k], idxs[(k + 1) % 3]
			ka, kb := vkeys[a], vkeys[b]
			if ka == kb {
				continue
			}
			key, _ := th_edge_key(ka, kb)
			if counts[key].count == 1 {
				boundary_keys[ka] = true
				boundary_keys[kb] = true
			}
		}
	}
	for i := 0; i < nv; i += 1 {
		if vok[i] && boundary_keys[vkeys[i]] {
			boundary[i] = true
		}
	}

	parent := make([]int, nv, alloc)
	defer delete(parent, alloc)
	ranks := make([]int, nv, alloc)
	defer delete(ranks, alloc)
	for i := 0; i < nv; i += 1 {
		parent[i] = i
	}

	// Spatial hash over boundary vertices only; cell == tol_mm makes the 27-cell
	// neighborhood exhaustive for anything within tol_mm (O(N) instead of O(N^2)).
	cell := max(tol_mm, TH_MIN_CELL)
	heads := make(map[[3]i64]int, nv + 1, alloc)
	defer delete(heads)
	nexts := make([]int, nv, alloc)
	defer delete(nexts, alloc)
	any_boundary := false
	for i := 0; i < nv; i += 1 {
		nexts[i] = -1
		if !boundary[i] || !vok[i] {
			continue
		}
		any_boundary = true
		c := th_cell([3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}, cell)
		if head, has := heads[c]; has {
			nexts[i] = head
		}
		heads[c] = i
	}

	tol2 := tol_mm * tol_mm
	if any_boundary && tol_mm > 0.0 {
		for i := 0; i < nv; i += 1 {
			if !boundary[i] || !vok[i] {
				continue
			}
			pi := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
			ci := th_cell(pi, cell)
			for dz := i64(-1); dz <= 1; dz += 1 {
				for dy := i64(-1); dy <= 1; dy += 1 {
					for dx := i64(-1); dx <= 1; dx += 1 {
						nk := [3]i64{ci[0] + dx, ci[1] + dy, ci[2] + dz}
						head, has := heads[nk]
						if !has {
							continue
						}
						for j := head; j >= 0; j = nexts[j] {
							if j == i {
								continue
							}
							pj := [3]f64{f64(m.vx[j]), f64(m.vy[j]), f64(m.vz[j])}
							if th_dist2(pi, pj) <= tol2 {
								th_uf_union(parent, ranks, i, j)
							}
						}
					}
				}
			}
		}
	}

	// Cluster centroids, in f64 so averaging many members cannot drift.
	sums := make([][3]f64, nv, alloc)
	defer delete(sums, alloc)
	counts_per_root := make([]int, nv, alloc)
	defer delete(counts_per_root, alloc)
	for i := 0; i < nv; i += 1 {
		r := th_uf_find(parent, i)
		sums[r][0] += f64(m.vx[i])
		sums[r][1] += f64(m.vy[i])
		sums[r][2] += f64(m.vz[i])
		counts_per_root[r] += 1
	}
	pos := make([][3]f32, nv, alloc)
	defer delete(pos, alloc)
	for i := 0; i < nv; i += 1 {
		r := th_uf_find(parent, i)
		c := counts_per_root[r]
		if c == 0 {
			pos[i] = [3]f32{f32(m.vx[i]), f32(m.vy[i]), f32(m.vz[i])}
			continue
		}
		inv := 1.0 / f64(c)
		pos[i] = [3]f32{f32(sums[r][0] * inv), f32(sums[r][1] * inv), f32(sums[r][2] * inv)}
	}
	for r := 0; r < nv; r += 1 {
		if counts_per_root[r] > 1 {
			res.vertices_merged += counts_per_root[r] - 1
		}
	}

	tris := make([dynamic][3][3]f32, 0, tc, alloc)
	defer delete(tris)
	for t := 0; t < tc; t += 1 {
		i0 := int(m.idx[t * 3 + 0])
		i1 := int(m.idx[t * 3 + 1])
		i2 := int(m.idx[t * 3 + 2])
		if i0 >= nv || i1 >= nv || i2 >= nv {
			res.dropped_slivers += 1
			continue
		}
		r0 := th_uf_find(parent, i0)
		r1 := th_uf_find(parent, i1)
		r2 := th_uf_find(parent, i2)
		if r0 == r1 || r1 == r2 || r0 == r2 {
			res.dropped_slivers += 1
			continue
		}
		p0, p1, p2 := pos[i0], pos[i1], pos[i2]
		if !th_point_finite(p0) || !th_point_finite(p1) || !th_point_finite(p2) {
			res.dropped_slivers += 1
			continue
		}
		if th_dbl_area(p0, p1, p2) <= TH_AREA_EPS {
			res.dropped_slivers += 1
			continue
		}
		append(&tris, [3][3]f32{p0, p1, p2})
	}

	if len(tris) == 0 {
		res.mesh_data = mesh.Tri_Mesh{allocator = alloc}
	} else {
		res.mesh_data = mesh.mesh_from_triangles(tris[:], alloc, true)
	}
	res.after = diagnose_mesh_gaps(&res.mesh_data, search, alloc)
	res.healed = res.after.watertight || res.after.open_edges < res.before.open_edges
	return res, "", true
}
