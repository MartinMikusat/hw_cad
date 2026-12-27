package mesh

import "core:math"

// Role: Mesh topology diagnostics, vertex welding, and winding repair for imported/scanned meshes.
// Wiring: Companion to mesh.odin (Tri_Mesh); consumed by STL/OBJ import fixups, DFM checks, and MCP repair tools.
// All scratch state lives in caller-supplied or context.temp_allocator storage; no hidden globals.

// Structured topology description of a (welded) triangle mesh.
Topology_Report :: struct {
	vertex_count:       int,
	unique_edge_count:  int,
	face_count:         int,
	boundary_edges:     int, // edges used by exactly 1 triangle
	non_manifold_edges: int, // edges used by >= 3 triangles
	degenerate_tris:    int, // area <= 1e-12
	components:         int, // connected face components (by shared welded edge)
	euler_chi:          int, // V - E + F (on welded topology)
	is_closed_manifold: bool, // boundary_edges == 0 && non_manifold_edges == 0 && face_count > 0
}

// Quantized integer vertex identity used for welding.
Repair_Key :: [3]i64

// Undirected welded edge key (ordered so that a < b lexicographically).
Repair_Edge_Key :: [2][3]i64

// Inverse grid scale for a tolerance in millimeters; non-positive tolerances degrade to 1/1mm.
repair_quant_inv :: proc(quant_mm: f64) -> f64 {
	if !(quant_mm > 0.0) {
		return 1.0
	}
	return 1.0 / quant_mm
}

repair_quantize :: proc(x, y, z: f32, inv: f64) -> Repair_Key {
	return Repair_Key{
		i64(math.round(f64(x) * inv)),
		i64(math.round(f64(y) * inv)),
		i64(math.round(f64(z) * inv)),
	}
}

repair_key_less :: proc(a, b: Repair_Key) -> bool {
	if a[0] != b[0] {
		return a[0] < b[0]
	}
	if a[1] != b[1] {
		return a[1] < b[1]
	}
	return a[2] < b[2]
}

// Double-precision triangle area (mm^2) from the mesh positions.
repair_tri_area :: proc(m: ^Tri_Mesh, i0, i1, i2: u32) -> f64 {
	ax, ay, az := f64(m.vx[i0]), f64(m.vy[i0]), f64(m.vz[i0])
	bx, by, bz := f64(m.vx[i1]), f64(m.vy[i1]), f64(m.vz[i1])
	cx, cy, cz := f64(m.vx[i2]), f64(m.vy[i2]), f64(m.vz[i2])
	e1x, e1y, e1z := bx - ax, by - ay, bz - az
	e2x, e2y, e2z := cx - ax, cy - ay, cz - az
	crx := e1y * e2z - e1z * e2y
	cry := e1z * e2x - e1x * e2z
	crz := e1x * e2y - e1y * e2x
	return 0.5 * math.sqrt(crx * crx + cry * cry + crz * crz)
}

// Maps every source vertex to a welded index; returns the welded index table and the welded count.
// The map itself is freed before returning, so the caller only owns `remap`.
repair_weld_indices :: proc(
	m: ^Tri_Mesh,
	quant_mm: f64,
	allocator: type_of(context.allocator),
) -> (
	remap: []u32,
	unique: int,
) {
	vc := len(m.vx)
	unique = 0
	remap = make([]u32, vc, allocator)
	if vc == 0 {
		return remap, unique
	}
	inv := repair_quant_inv(quant_mm)
	key_to_new := make(map[Repair_Key]u32, vc, allocator)
	next: u32 = 0
	for i := 0; i < vc; i += 1 {
		k := repair_quantize(m.vx[i], m.vy[i], m.vz[i], inv)
		if got, ok := key_to_new[k]; ok {
			remap[i] = got
			continue
		}
		key_to_new[k] = next
		remap[i] = next
		next += 1
	}
	delete(key_to_new)
	return remap, int(next)
}

repair_uf_find :: proc(parent: []u32, x: u32) -> u32 {
	root := x
	for parent[root] != root {
		root = parent[root]
	}
	// Path compression (iterative, no recursion).
	y := x
	for parent[y] != root {
		n := parent[y]
		parent[y] = root
		y = n
	}
	return root
}

repair_uf_union :: proc(parent: []u32, a, b: u32) {
	ra := repair_uf_find(parent, a)
	rb := repair_uf_find(parent, b)
	if ra == rb {
		return
	}
	// Deterministic: the lower index always wins.
	if ra < rb {
		parent[rb] = ra
	} else {
		parent[ra] = rb
	}
}

repair_free_derived :: proc(m: ^Tri_Mesh) {
	a := m.allocator
	delete(m.nx, a)
	delete(m.ny, a)
	delete(m.nz, a)
	delete(m.cx, a)
	delete(m.cy, a)
	delete(m.cz, a)
	delete(m.tri_area, a)
	m.nx = nil
	m.ny = nil
	m.nz = nil
	m.cx = nil
	m.cy = nil
	m.cz = nil
	m.tri_area = nil
}

// Welds vertices whose quantized coordinates coincide, remaps indices, and drops triangles that
// collapse to an edge or point. The result owns fresh allocations from `allocator`.
mesh_weld_vertices :: proc(
	m: ^Tri_Mesh,
	quant_mm: f64 = f64(1e-4),
	allocator := context.allocator,
) -> Tri_Mesh {
	out := Tri_Mesh{
		allocator = allocator,
	}
	if m == nil {
		return out
	}
	vc := len(m.vx)
	tc := len(m.idx) / 3
	if vc == 0 || tc == 0 {
		return out
	}
	if len(m.vy) != vc || len(m.vz) != vc {
		return out
	}

	remap, uniq := repair_weld_indices(m, quant_mm, context.temp_allocator)
	defer delete(remap, context.temp_allocator)
	if uniq == 0 {
		return out
	}

	// First source vertex seen for each welded index supplies the representative position.
	src_of := make([]u32, uniq, context.temp_allocator)
	defer delete(src_of, context.temp_allocator)
	filled := make([]bool, uniq, context.temp_allocator)
	defer delete(filled, context.temp_allocator)
	for i := 0; i < vc; i += 1 {
		w := int(remap[i])
		if w >= uniq || filled[w] {
			continue
		}
		filled[w] = true
		src_of[w] = u32(i)
	}

	// Two passes over triangles: count survivors, then fill exactly-sized storage.
	kept := 0
	for t := 0; t < tc; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		if !repair_idx_in_range(i0, vc) || !repair_idx_in_range(i1, vc) || !repair_idx_in_range(i2, vc) {
			continue
		}
		a, b, c := remap[i0], remap[i1], remap[i2]
		if a == b || b == c || a == c {
			continue
		}
		kept += 1
	}

	out.vx = make([]f32, uniq, allocator)
	out.vy = make([]f32, uniq, allocator)
	out.vz = make([]f32, uniq, allocator)
	for u := 0; u < uniq; u += 1 {
		s := src_of[u]
		out.vx[u] = m.vx[s]
		out.vy[u] = m.vy[s]
		out.vz[u] = m.vz[s]
	}

	out.idx = make([]u32, kept * 3, allocator)
	k := 0
	for t := 0; t < tc; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		if !repair_idx_in_range(i0, vc) || !repair_idx_in_range(i1, vc) || !repair_idx_in_range(i2, vc) {
			continue
		}
		a, b, c := remap[i0], remap[i1], remap[i2]
		if a == b || b == c || a == c {
			continue
		}
		out.idx[k + 0] = a
		out.idx[k + 1] = b
		out.idx[k + 2] = c
		k += 3
	}
	out.tri_count = kept

	mesh_compute_derived(&out)
	_ = mesh_check_watertight(&out)
	return out
}

repair_idx_in_range :: proc(i: u32, vc: int) -> bool {
	return int(i) < vc
}

// Counts edge incidence, degenerate faces, face components, and Euler characteristic on the
// welded topology. Scratch memory comes from context.temp_allocator.
mesh_analyze_topology :: proc(
	m: ^Tri_Mesh,
	quant_mm: f64 = f64(1e-4),
	allocator := context.allocator,
) -> Topology_Report {
	report := Topology_Report{}
	// All diagnostics scratch state is transient and lives in context.temp_allocator.
	_ = allocator
	if m == nil {
		return report
	}
	vc := len(m.vx)
	tc := len(m.idx) / 3
	if vc == 0 || tc == 0 || len(m.vy) != vc || len(m.vz) != vc {
		return report
	}

	Edge_Info :: struct {
		count: int,
		face:  u32,
	}

	remap, uniq := repair_weld_indices(m, quant_mm, context.temp_allocator)
	defer delete(remap, context.temp_allocator)

	edges := make(map[Repair_Edge_Key]Edge_Info, tc * 2, context.temp_allocator)
	defer delete(edges)

	parent := make([]u32, tc, context.temp_allocator)
	defer delete(parent, context.temp_allocator)
	used := make([]bool, tc, context.temp_allocator)
	defer delete(used, context.temp_allocator)
	for t := 0; t < tc; t += 1 {
		parent[t] = u32(t)
	}

	inv := repair_quant_inv(quant_mm)
	face_count := 0
	degenerate := 0
	for t := 0; t < tc; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		if !repair_idx_in_range(i0, vc) || !repair_idx_in_range(i1, vc) || !repair_idx_in_range(i2, vc) {
			continue
		}
		face_count += 1
		used[t] = true
		if repair_tri_area(m, i0, i1, i2) <= 1e-12 {
			degenerate += 1
		}

		p := [3]Repair_Key{
			repair_quantize(m.vx[i0], m.vy[i0], m.vz[i0], inv),
			repair_quantize(m.vx[i1], m.vy[i1], m.vz[i1], inv),
			repair_quantize(m.vx[i2], m.vy[i2], m.vz[i2], inv),
		}
		pairs := [3][2]int{{0, 1}, {1, 2}, {2, 0}}
		for pair in pairs {
			u := p[pair[0]]
			v := p[pair[1]]
			if u == v {
				continue
			}
			key := Repair_Edge_Key{u, v} if repair_key_less(u, v) else Repair_Edge_Key{v, u}
			if info, exists := edges[key]; exists {
				info.count += 1
				edges[key] = info
				repair_uf_union(parent, info.face, u32(t))
			} else {
				edges[key] = Edge_Info{
					count = 1,
					face  = u32(t),
				}
			}
		}
	}

	boundary := 0
	non_manifold := 0
	for _, info in edges {
		if info.count == 1 {
			boundary += 1
		} else if info.count >= 3 {
			non_manifold += 1
		}
	}

	components := 0
	for t := 0; t < tc; t += 1 {
		if !used[t] {
			continue
		}
		if repair_uf_find(parent, u32(t)) == u32(t) {
			components += 1
		}
	}

	report.vertex_count = uniq
	report.unique_edge_count = len(edges)
	report.face_count = face_count
	report.boundary_edges = boundary
	report.non_manifold_edges = non_manifold
	report.degenerate_tris = degenerate
	report.components = components
	report.euler_chi = uniq - len(edges) + face_count
	report.is_closed_manifold = boundary == 0 && non_manifold == 0 && face_count > 0
	return report
}

// Reverses triangle orientation in place and refreshes derived geometry (normals, volume).
mesh_flip_winding :: proc(m: ^Tri_Mesh) {
	if m == nil {
		return
	}
	tc := len(m.idx) / 3
	for t := 0; t < tc; t += 1 {
		tmp := m.idx[t * 3 + 1]
		m.idx[t * 3 + 1] = m.idx[t * 3 + 2]
		m.idx[t * 3 + 2] = tmp
	}
	repair_free_derived(m)
	mesh_compute_derived(m)
}

// Flips a closed mesh whose signed volume came out negative (inside-out normals).
// Returns true when a flip was applied.
mesh_ensure_outward_winding :: proc(m: ^Tri_Mesh) -> bool {
	if m == nil {
		return false
	}
	if m.watertight && m.volume_mm3 < 0.0 {
		mesh_flip_winding(m)
		return true
	}
	return false
}
