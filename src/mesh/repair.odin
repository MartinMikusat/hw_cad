package mesh

import "core:math"

// Role: Mesh topology diagnostics, vertex welding, and winding repair for imported/scanned meshes.
// Wiring: Companion to mesh.odin (Tri_Mesh); consumed by STL/OBJ import fixups, DFM checks, and MCP repair tools.
// All scratch state lives in caller-supplied or context.temp_allocator storage; no hidden globals.

// Structured topology description of a (welded) triangle mesh.
Topology_Report :: struct {
	vertex_count:       int, // vertices actually referenced by a surviving face
	unique_edge_count:  int,
	face_count:         int,
	boundary_edges:     int, // edges used by exactly 1 triangle
	non_manifold_edges: int, // edges used by >= 3 triangles
	inconsistent_edges: int, // edges whose two uses run the same direction (inverted winding)
	degenerate_tris:    int, // collapsed to a welded point/edge, or area <= 1e-12
	components:         int, // connected face components (by shared welded edge)
	euler_chi:          int, // V - E + F (on welded topology, referenced vertices only)
	is_closed_manifold: bool, // boundary == 0 && non_manifold == 0 && inconsistent == 0 && face_count > 0
}

// Quantized integer vertex identity used for welding.
Repair_Key :: [3]i64

// Sentinel welded index for vertices that cannot be welded: NaN/±Inf coordinates or values
// that would saturate the i64 quantized grid. Consumers drop triangles that reference it.
REPAIR_INVALID_INDEX :: u32(0xFFFF_FFFF)

// Inverse grid scale for a tolerance in millimeters; non-positive tolerances return 0 so
// callers can reject them instead of silently welding on a 1 mm grid.
repair_quant_inv :: proc(quant_mm: f64) -> f64 {
	if !(quant_mm > 0.0) {
		return 0.0
	}
	return 1.0 / quant_mm
}

// True only for finite coordinates that stay well inside the i64 quantized grid; the 4.6e18
// bound is under max(i64) = 9.22e18 so the later `math.round` can never saturate or trap.
repair_coord_weldable :: proc(x: f32, inv: f64) -> bool {
	v := f64(x)
	if math.is_nan(v) || math.is_inf(v, 0) {
		return false
	}
	return math.abs(v) * inv < 4.6e18
}

repair_quantize :: proc(x, y, z: f32, inv: f64) -> Repair_Key {
	return Repair_Key{
		i64(math.round(f64(x) * inv)),
		i64(math.round(f64(y) * inv)),
		i64(math.round(f64(z) * inv)),
	}
}

// Resolves one source vertex index to its welded class. `ok` is false for out-of-range indices
// and for vertices marked unweldable (NaN/±Inf or quantized-grid saturation).
repair_welded_of :: proc(remap: []u32, i: u32, vc: int) -> (wc: u32, ok: bool) {
	if !repair_idx_in_range(i, vc) || int(i) >= len(remap) {
		return 0, false
	}
	w := remap[i]
	if w == REPAIR_INVALID_INDEX {
		return 0, false
	}
	return w, true
}

// Double-precision triangle area (mm^2) from the mesh positions. Returns 0 for a nil mesh,
// a short SoA table, or out-of-range corners so callers never read past the arrays.
repair_tri_area :: proc(m: ^Tri_Mesh, i0, i1, i2: u32) -> f64 {
	if m == nil {
		return 0.0
	}
	vc := len(m.vx)
	if !repair_idx_in_range(i0, vc) || !repair_idx_in_range(i1, vc) || !repair_idx_in_range(i2, vc) {
		return 0.0
	}
	if len(m.vy) < vc || len(m.vz) < vc {
		return 0.0
	}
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
// The map itself is freed before returning, so the caller only owns `remap`. Vertices with
// non-finite or grid-saturating coordinates get `REPAIR_INVALID_INDEX` and never join a class.
repair_weld_indices :: proc(
	m: ^Tri_Mesh,
	quant_mm: f64,
	allocator: type_of(context.allocator),
) -> (
	remap: []u32,
	unique: int,
) {
	unique = 0
	if m == nil {
		return remap, unique
	}
	vc := len(m.vx)
	if vc == 0 {
		return remap, unique
	}
	remap = make([]u32, vc, allocator)
	// The returned table is always `len(m.vx)` long so callers can index it by source vertex;
	// a short `vy`/`vz` pair marks the tail unweldable rather than reading out of bounds.
	ny := len(m.vy)
	nz := len(m.vz)
	inv := repair_quant_inv(quant_mm)
	if !(inv > 0.0) {
		return remap, unique
	}
	key_to_new := make(map[Repair_Key]u32, vc, allocator)
	next: u32 = 0
	for i := 0; i < vc; i += 1 {
		if i >= ny || i >= nz {
			remap[i] = REPAIR_INVALID_INDEX
			continue
		}
		// Reject NaN/±Inf and grid saturation before rounding: rounding garbage used to mint
		// bogus welded classes and put an out-of-range f64 -> i64 cast on the fast path.
		if !repair_coord_weldable(m.vx[i], inv) ||
		   !repair_coord_weldable(m.vy[i], inv) ||
		   !repair_coord_weldable(m.vz[i], inv) {
			remap[i] = REPAIR_INVALID_INDEX
			continue
		}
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
	// Ids come from welded classes and face slots, but a malformed caller id used to read past
	// the table; clamping here keeps the pass total instead of faulting.
	if len(parent) == 0 || int(x) >= len(parent) {
		return x
	}
	root := x
	steps := 0
	for parent[root] != root {
		root = parent[root]
		// A cycle means a corrupt table: bail out instead of spinning forever.
		steps += 1
		if steps > len(parent) {
			return x
		}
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

// Union by size keeps find() shallow on dense non-manifold fans; ties resolve on the lower
// root index so the resulting components stay deterministic.
repair_uf_union :: proc(parent: []u32, size: []u32, a, b: u32) {
	// `parent` and `size` are indexed in lockstep, so both must cover the id space.
	if len(parent) == 0 || len(size) != len(parent) {
		return
	}
	if int(a) >= len(parent) || int(b) >= len(parent) {
		return
	}
	ra := repair_uf_find(parent, a)
	rb := repair_uf_find(parent, b)
	if ra == rb {
		return
	}
	keep, drop := ra, rb
	if size[rb] > size[ra] || (size[rb] == size[ra] && rb < ra) {
		keep, drop = rb, ra
	}
	parent[drop] = keep
	size[keep] = size[keep] + size[drop]
	size[drop] = 0
}

repair_free_derived :: proc(m: ^Tri_Mesh) {
	a := m.allocator
	if a.procedure == nil {
		return
	}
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

// Per-edge welded incidence: use count, a representative incident face, and signed winding
// parity (`net == 0` exactly when the uses of a manifold edge run in opposite directions).
Repair_Edge_Info :: struct {
	count: int,
	face:  u32,
	net:   i32,
}

// Builds welded-index edge incidence over `idx` (welded vertex indices, 3 per face). `face_ids`
// optionally maps each face slot back to a caller face index, and `parent`/`size` optionally
// receive union-find merges so every face touching an edge — including non-manifold fans —
// lands in one component. The returned map lives in context.temp_allocator.
repair_build_edges :: proc(
	idx: []u32,
	face_ids: []u32 = nil,
	parent: []u32 = nil,
	size: []u32 = nil,
) -> map[[2]u32]Repair_Edge_Info {
	tc := len(idx) / 3
	edges := make(map[[2]u32]Repair_Edge_Info, tc + tc / 2, context.temp_allocator)
	if tc == 0 {
		return edges
	}
	union_ok := parent != nil && size != nil
	pairs := [3][2]int{{0, 1}, {1, 2}, {2, 0}}
	for t := 0; t < tc; t += 1 {
		tri := [3]u32{idx[t * 3 + 0], idx[t * 3 + 1], idx[t * 3 + 2]}
		face := u32(t)
		if face_ids != nil && t < len(face_ids) {
			face = face_ids[t]
		}
		for pair in pairs {
			u := tri[pair[0]]
			v := tri[pair[1]]
			if u == v {
				continue
			}
			delta: i32 = 1
			if u > v {
				delta = -1
			}
			key := [2]u32{u, v} if u < v else [2]u32{v, u}
			if info, exists := edges[key]; exists {
				info.count += 1
				info.net += delta
				if union_ok {
					repair_uf_union(parent, size, info.face, face)
					// Non-manifold fans: re-point the hub so later duplicates join the same set.
					if info.count >= 3 {
						info.face = face
					}
				} else {
					info.face = face
				}
				edges[key] = info
			} else {
				edges[key] = Repair_Edge_Info {
					count = 1,
					face  = face,
					net   = delta,
				}
			}
		}
	}
	return edges
}

// Counts welded-edge incidence classes. `inconsistent` flags manifold-paired edges whose two
// uses run the same direction, i.e. one face is wound inside out relative to its neighbour.
repair_edge_stats :: proc(idx: []u32) -> (boundary: int, non_manifold: int, inconsistent: int) {
	edges := repair_build_edges(idx)
	defer delete(edges)
	for _, info in edges {
		if info.count == 1 {
			boundary += 1
		} else if info.count >= 3 {
			non_manifold += 1
		} else if info.net != 0 {
			inconsistent += 1
		}
	}
	return
}

// Welds vertices whose quantized coordinates coincide, averages each welded class centroid in
// f64, drops non-finite/collapsed/duplicate triangles, and derives watertightness straight from
// the welded edge pass instead of a second quantized scan. The result owns `allocator` storage.
mesh_weld_vertices :: proc(
	m: ^Tri_Mesh,
	quant_mm: f64 = f64(1e-4),
	allocator := context.allocator,
) -> Tri_Mesh {
	out := Tri_Mesh {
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

	// f64 centroid of every welded class: order-independent, and free of the first-seen
	// representative bias that skewed normals on tolerance-straddling sewn seams.
	sum_x := make([]f64, uniq, context.temp_allocator)
	sum_y := make([]f64, uniq, context.temp_allocator)
	sum_z := make([]f64, uniq, context.temp_allocator)
	hits := make([]u32, uniq, context.temp_allocator)
	defer delete(sum_x, context.temp_allocator)
	defer delete(sum_y, context.temp_allocator)
	defer delete(sum_z, context.temp_allocator)
	defer delete(hits, context.temp_allocator)
	for i := 0; i < vc; i += 1 {
		w := int(remap[i])
		if w >= uniq {
			continue // invalid/unweldable source vertex
		}
		sum_x[w] += f64(m.vx[i])
		sum_y[w] += f64(m.vy[i])
		sum_z[w] += f64(m.vz[i])
		hits[w] += 1
	}

	out.vx = make([]f32, uniq, allocator)
	out.vy = make([]f32, uniq, allocator)
	out.vz = make([]f32, uniq, allocator)
	for u := 0; u < uniq; u += 1 {
		n := hits[u]
		if n == 0 {
			continue
		}
		inv_n := 1.0 / f64(n)
		out.vx[u] = f32(sum_x[u] * inv_n)
		out.vy[u] = f32(sum_y[u] * inv_n)
		out.vz[u] = f32(sum_z[u] * inv_n)
	}

	// Survivor pass: invalid/collapsed triangles are dropped, and coincident duplicates are
	// rejected with a 12-byte sorted welded-triple key (min, mid, max). The sort makes a
	// reversed duplicate collide with its twin too. First-wins is deliberate: cancelling the
	// pair would punch a hole in an otherwise closed shell.
	seen := make(map[[3]u32]struct{}, tc, context.temp_allocator)
	defer delete(seen)
	triples := make([dynamic][3]u32, 0, tc, context.temp_allocator)
	defer delete(triples)
	for t := 0; t < tc; t += 1 {
		a, ok_a := repair_welded_of(remap, m.idx[t * 3 + 0], vc)
		b, ok_b := repair_welded_of(remap, m.idx[t * 3 + 1], vc)
		c, ok_c := repair_welded_of(remap, m.idx[t * 3 + 2], vc)
		if !ok_a || !ok_b || !ok_c {
			continue
		}
		if a == b || b == c || a == c {
			continue
		}
		lo, mid, hi := a, b, c
		if lo > mid {
			lo, mid = mid, lo
		}
		if mid > hi {
			mid, hi = hi, mid
		}
		if lo > mid {
			lo, mid = mid, lo
		}
		key := [3]u32{lo, mid, hi}
		if _, exists := seen[key]; exists {
			continue
		}
		seen[key] = {}
		triple := [3]u32{a, b, c}
		append(&triples, triple)
	}

	kept := len(triples)
	out.idx = make([]u32, kept * 3, allocator)
	for tr, t in triples {
		out.idx[t * 3 + 0] = tr[0]
		out.idx[t * 3 + 1] = tr[1]
		out.idx[t * 3 + 2] = tr[2]
	}
	out.tri_count = kept

	mesh_compute_derived(&out)

	// Watertightness from the welded index edge pass: no redundant second quantization sweep.
	boundary, non_manifold, inconsistent := repair_edge_stats(out.idx)
	out.watertight = kept > 0 && boundary == 0 && non_manifold == 0 && inconsistent == 0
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

	remap, uniq := repair_weld_indices(m, quant_mm, context.temp_allocator)
	defer delete(remap, context.temp_allocator)
	if uniq == 0 {
		return report
	}

	parent := make([]u32, tc, context.temp_allocator)
	size := make([]u32, tc, context.temp_allocator)
	used := make([]bool, tc, context.temp_allocator)
	// Welded triples of surviving faces plus their caller face ids, so the edge pass consumes
	// welded indices directly instead of re-rounding 9 coordinates per triangle.
	welded := make([dynamic]u32, 0, tc * 3, context.temp_allocator)
	face_ids := make([dynamic]u32, 0, tc, context.temp_allocator)
	referenced := make([]bool, uniq, context.temp_allocator)
	defer delete(parent, context.temp_allocator)
	defer delete(size, context.temp_allocator)
	defer delete(used, context.temp_allocator)
	defer delete(welded)
	defer delete(face_ids)
	defer delete(referenced, context.temp_allocator)
	for t := 0; t < tc; t += 1 {
		parent[t] = u32(t)
		size[t] = 1
	}

	// Reuse cached per-face areas when the caller already ran mesh_compute_derived.
	have_areas := m.tri_count == tc && len(m.tri_area) == tc
	face_count := 0
	degenerate := 0
	for t := 0; t < tc; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		a, ok_a := repair_welded_of(remap, i0, vc)
		b, ok_b := repair_welded_of(remap, i1, vc)
		c, ok_c := repair_welded_of(remap, i2, vc)
		if !ok_a || !ok_b || !ok_c {
			continue // out-of-range or non-finite: neither geometry nor topology is trustworthy
		}
		// Collapsed faces carry no edges. Counting them as faces used to emit a phantom
		// zero-edge component; fold them into `degenerate_tris` instead.
		if a == b || b == c || a == c {
			degenerate += 1
			continue
		}
		face_count += 1
		used[t] = true
		area: f64
		if have_areas {
			area = f64(m.tri_area[t])
		} else {
			area = repair_tri_area(m, i0, i1, i2)
		}
		// `!(area > tol)` instead of `area <= tol` so a NaN area (poisoned cached value or a
		// degenerate cross product) counts as degenerate instead of slipping through.
		if !(area > 1e-12) {
			degenerate += 1
		}
		append(&welded, a, b, c)
		append(&face_ids, u32(t))
		referenced[a] = true
		referenced[b] = true
		referenced[c] = true
	}

	edges := repair_build_edges(welded[:], face_ids[:], parent, size)
	defer delete(edges)

	boundary := 0
	non_manifold := 0
	inconsistent := 0
	for _, info in edges {
		if info.count == 1 {
			boundary += 1
		} else if info.count >= 3 {
			non_manifold += 1
		} else if info.net != 0 {
			inconsistent += 1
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

	ref_count := 0
	for flag in referenced {
		if flag {
			ref_count += 1
		}
	}

	report.vertex_count = ref_count
	report.unique_edge_count = len(edges)
	report.face_count = face_count
	report.boundary_edges = boundary
	report.non_manifold_edges = non_manifold
	report.inconsistent_edges = inconsistent
	report.degenerate_tris = degenerate
	report.components = components
	report.euler_chi = ref_count - len(edges) + face_count
	report.is_closed_manifold = boundary == 0 && non_manifold == 0 && inconsistent == 0 && face_count > 0
	return report
}

// Reverses triangle orientation in place and refreshes derived geometry (normals, volume).
// Reordering `idx` needs no allocation, so the flip still happens when the mesh has no
// allocator; only the derived-array refresh is skipped in that case.
mesh_flip_winding :: proc(m: ^Tri_Mesh) {
	if m == nil {
		return
	}
	tc := len(m.idx) / 3
	if tc == 0 {
		return
	}
	for t := 0; t < tc; t += 1 {
		tmp := m.idx[t * 3 + 1]
		m.idx[t * 3 + 1] = m.idx[t * 3 + 2]
		m.idx[t * 3 + 2] = tmp
	}
	if m.allocator.procedure == nil {
		m.volume_mm3 = -m.volume_mm3
		return
	}
	repair_free_derived(m)
	mesh_compute_derived(m)
}

// Flips only the connected shells whose signed volume came out negative (inside-out normals),
// leaving correctly wound shells untouched. Shells are connected components over shared welded
// edges; components with any open or non-manifold edge (count != 2 or net != 0) are skipped so
// open patches are never inverted on a meaningless volume sign. Returns true when at least one
// triangle was flipped.
mesh_ensure_outward_winding :: proc(m: ^Tri_Mesh) -> bool {
	if m == nil {
		return false
	}
	vc := len(m.vx)
	tc := len(m.idx) / 3
	if vc == 0 || tc == 0 || len(m.vy) != vc || len(m.vz) != vc {
		return false
	}

	remap, uniq := repair_weld_indices(m, f64(1e-4), context.temp_allocator)
	defer delete(remap, context.temp_allocator)
	if uniq == 0 {
		return false
	}

	parent := make([]u32, tc, context.temp_allocator)
	size := make([]u32, tc, context.temp_allocator)
	bad := make([]bool, tc, context.temp_allocator)
	seen_edge := make([]bool, tc, context.temp_allocator)
	vol6 := make([]f64, tc, context.temp_allocator)
	welded := make([dynamic]u32, 0, tc * 3, context.temp_allocator)
	face_ids := make([dynamic]u32, 0, tc, context.temp_allocator)
	defer delete(parent, context.temp_allocator)
	defer delete(size, context.temp_allocator)
	defer delete(bad, context.temp_allocator)
	defer delete(seen_edge, context.temp_allocator)
	defer delete(vol6, context.temp_allocator)
	defer delete(welded)
	defer delete(face_ids)
	for t := 0; t < tc; t += 1 {
		parent[t] = u32(t)
		size[t] = 1
	}
	for t := 0; t < tc; t += 1 {
		a, ok_a := repair_welded_of(remap, m.idx[t * 3 + 0], vc)
		b, ok_b := repair_welded_of(remap, m.idx[t * 3 + 1], vc)
		c, ok_c := repair_welded_of(remap, m.idx[t * 3 + 2], vc)
		if !ok_a || !ok_b || !ok_c {
			continue
		}
		append(&welded, a, b, c)
		append(&face_ids, u32(t))
	}
	edges := repair_build_edges(welded[:], face_ids[:], parent, size)
	defer delete(edges)
	for _, info in edges {
		root := repair_uf_find(parent, info.face)
		seen_edge[root] = true
		if info.count != 2 || info.net != 0 {
			bad[root] = true
		}
	}

	// Signed volume x6 accumulated per shell, shifted to a reference vertex to keep f64
	// cancellation low far from the origin. The reference must be a *weldable* vertex: taking
	// vx[0] blindly let one NaN/Inf import vertex poison every shell sum, so nothing ever
	// flipped. Falls back to (0,0,0) when no vertex is weldable (then no triangle is counted).
	ox, oy, oz: f64
	for i := 0; i < vc; i += 1 {
		if _, weldable := repair_welded_of(remap, u32(i), vc); !weldable {
			continue
		}
		ox, oy, oz = f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])
		break
	}
	for t := 0; t < tc; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		_, ok_a := repair_welded_of(remap, i0, vc)
		_, ok_b := repair_welded_of(remap, i1, vc)
		_, ok_c := repair_welded_of(remap, i2, vc)
		if !ok_a || !ok_b || !ok_c {
			continue
		}
		ax, ay, az := f64(m.vx[i0]), f64(m.vy[i0]), f64(m.vz[i0])
		bx, by, bz := f64(m.vx[i1]), f64(m.vy[i1]), f64(m.vz[i1])
		cx, cy, cz := f64(m.vx[i2]), f64(m.vy[i2]), f64(m.vz[i2])
		rax, ray, raz := ax - ox, ay - oy, az - oz
		rbx, rby, rbz := bx - ox, by - oy, bz - oz
		rcx, rcy, rcz := cx - ox, cy - oy, cz - oz
		vol6[repair_uf_find(parent, u32(t))] +=
			rax * (rby * rcz - rbz * rcy) +
			ray * (rbz * rcx - rbx * rcz) +
			raz * (rbx * rcy - rby * rcx)
	}

	flipped := 0
	has_allocator := m.allocator.procedure != nil
	negate_normals := !has_allocator && len(m.nx) == tc && len(m.ny) == tc && len(m.nz) == tc
	for t := 0; t < tc; t += 1 {
		_, ok_a := repair_welded_of(remap, m.idx[t * 3 + 0], vc)
		_, ok_b := repair_welded_of(remap, m.idx[t * 3 + 1], vc)
		_, ok_c := repair_welded_of(remap, m.idx[t * 3 + 2], vc)
		if !ok_a || !ok_b || !ok_c {
			continue
		}
		root := repair_uf_find(parent, u32(t))
		if !seen_edge[root] || bad[root] || !(vol6[root] < 0.0) {
			continue
		}
		tmp := m.idx[t * 3 + 1]
		m.idx[t * 3 + 1] = m.idx[t * 3 + 2]
		m.idx[t * 3 + 2] = tmp
		if negate_normals {
			m.nx[t] = -m.nx[t]
			m.ny[t] = -m.ny[t]
			m.nz[t] = -m.nz[t]
		}
		flipped += 1
	}
	if flipped > 0 {
		if has_allocator {
			repair_free_derived(m)
			mesh_compute_derived(m)
		} else {
			m.volume_mm3 = -m.volume_mm3
		}
		return true
	}
	return false
}
