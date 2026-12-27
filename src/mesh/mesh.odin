package mesh

import "core:math"

// Role: SoA triangle mesh representation with bounds, signed volume, and watertightness metrics.
// Wiring: Loaded by stl.odin, indexed by bvh.odin, consumed by dfm and future Metal viewport/compute.

// Compile-time reciprocals: replaces per-triangle f64 divides with multiplies
// (identical to the /3.0 and /6.0 forms to within one f64 ulp).
INV_3 :: 1.0 / 3.0
INV_6 :: 1.0 / 6.0

// Squared double-area threshold equivalent to the degenerate test `sqrt(l2) > 1e-18`.
AREA_EPS_SQ :: 1e-36

Tri_Mesh :: struct {
	// Per-vertex positions (SoA for SIMD / zero-copy GPU upload)
	vx: []f32,
	vy: []f32,
	vz: []f32,

	// Per-triangle vertex indices (length = tri_count * 3)
	idx: []u32,

	// Per-triangle cached derived geometry (SoA)
	nx:        []f32,
	ny:        []f32,
	nz:        []f32,
	cx:        []f32,
	cy:        []f32,
	cz:        []f32,
	tri_area:  []f32,
	tri_count: int,

	bounds_min:       [3]f32,
	bounds_max:       [3]f32,
	volume_mm3:       f64,
	surface_area_mm2: f64,
	watertight:       bool,
	allocator:        type_of(context.allocator),
}

mesh_destroy :: proc(m: ^Tri_Mesh) {
	a := m.allocator
	if a.procedure == nil {
		return
	}
	delete(m.vx, a)
	delete(m.vy, a)
	delete(m.vz, a)
	delete(m.idx, a)
	delete(m.nx, a)
	delete(m.ny, a)
	delete(m.nz, a)
	delete(m.cx, a)
	delete(m.cy, a)
	delete(m.cz, a)
	delete(m.tri_area, a)
	m^ = {}
}

mesh_compute_derived :: proc(m: ^Tri_Mesh) {
	a := m.allocator
	if a.procedure == nil {
		a = context.allocator
		m.allocator = a
	}
	// Release previously derived slices so recomputing after edits never leaks.
	if m.nx != nil { delete(m.nx, a) }
	if m.ny != nil { delete(m.ny, a) }
	if m.nz != nil { delete(m.nz, a) }
	if m.cx != nil { delete(m.cx, a) }
	if m.cy != nil { delete(m.cy, a) }
	if m.cz != nil { delete(m.cz, a) }
	if m.tri_area != nil { delete(m.tri_area, a) }
	m.watertight = false

	tc := len(m.idx) / 3
	m.tri_count = tc
	m.nx = make([]f32, tc, a)
	m.ny = make([]f32, tc, a)
	m.nz = make([]f32, tc, a)
	m.cx = make([]f32, tc, a)
	m.cy = make([]f32, tc, a)
	m.cz = make([]f32, tc, a)
	m.tri_area = make([]f32, tc, a)

	if len(m.vx) == 0 || len(m.vy) != len(m.vx) || len(m.vz) != len(m.vx) || tc == 0 {
		m.bounds_min = {0, 0, 0}
		m.bounds_max = {0, 0, 0}
		m.volume_mm3 = 0
		m.surface_area_mm2 = 0
		return
	}

	// Hoist slice headers once; the compiler then indexes locals instead of reloading m fields.
	vx, vy, vz := m.vx, m.vy, m.vz
	idx := m.idx
	tnx, tny, tnz := m.nx, m.ny, m.nz
	tcx, tcy, tcz := m.cx, m.cy, m.cz
	tarea := m.tri_area

	vc := len(vx)
	bminx, bminy, bminz := vx[0], vy[0], vz[0]
	bmaxx, bmaxy, bmaxz := bminx, bminy, bminz
	for i := 1; i < vc; i += 1 {
		x := vx[i]
		y := vy[i]
		z := vz[i]
		bminx = min(bminx, x)
		bminy = min(bminy, y)
		bminz = min(bminz, z)
		bmaxx = max(bmaxx, x)
		bmaxy = max(bmaxy, y)
		bmaxz = max(bmaxz, z)
	}
	m.bounds_min = {bminx, bminy, bminz}
	m.bounds_max = {bmaxx, bmaxy, bmaxz}

	// Shift tetrahedron origin to v0 to avoid catastrophic cancellation far from (0,0,0).
	ox, oy, oz := f64(vx[0]), f64(vy[0]), f64(vz[0])
	vol6: f64 = 0
	area_sum: f64 = 0
	// Single fused pass: normal, centroid, area, and signed volume per triangle.
	for t := 0; t < tc; t += 1 {
		b := t * 3
		i0 := int(idx[b + 0])
		i1 := int(idx[b + 1])
		i2 := int(idx[b + 2])
		if i0 >= vc || i1 >= vc || i2 >= vc {
			continue
		}
		ax, ay, az := f64(vx[i0]), f64(vy[i0]), f64(vz[i0])
		bx, by, bz := f64(vx[i1]), f64(vy[i1]), f64(vz[i1])
		cx, cy, cz := f64(vx[i2]), f64(vy[i2]), f64(vz[i2])

		e1x, e1y, e1z := bx - ax, by - ay, bz - az
		e2x, e2y, e2z := cx - ax, cy - ay, cz - az

		crx := e1y * e2z - e1z * e2y
		cry := e1z * e2x - e1x * e2z
		crz := e1x * e2y - e1y * e2x

		l2 := crx * crx + cry * cry + crz * crz
		area: f64 = 0
		// Degenerate triangle: skip the sqrt/divide entirely and leave the (zeroed) normal at 0.
		if l2 > AREA_EPS_SQ {
			dbl_area := math.sqrt(l2)
			area = dbl_area * 0.5
			inv_len := 1.0 / dbl_area
			tnx[t] = f32(crx * inv_len)
			tny[t] = f32(cry * inv_len)
			tnz[t] = f32(crz * inv_len)
		}
		area_sum += area
		// One reciprocal multiply instead of three divides.
		tcx[t] = f32((ax + bx + cx) * INV_3)
		tcy[t] = f32((ay + by + cy) * INV_3)
		tcz[t] = f32((az + bz + cz) * INV_3)
		tarea[t] = f32(area)

		// Signed tetrahedron volume * 6 relative to shifted origin.
		rax, ray, raz := ax - ox, ay - oy, az - oz
		rbx, rby, rbz := bx - ox, by - oy, bz - oz
		rcx, rcy, rcz := cx - ox, cy - oy, cz - oz
		vol6 += rax * (rby * rcz - rbz * rcy) + ray * (rbz * rcx - rbx * rcz) + raz * (rbx * rcy - rby * rcx)
	}
	m.volume_mm3 = vol6 * INV_6
	m.surface_area_mm2 = area_sum
}

// Fast edge-count manifold/watertight check using quantized vertex keys.
// Expects every undirected edge to appear exactly twice (once in each direction) in a closed mesh.
mesh_check_watertight :: proc(m: ^Tri_Mesh, quant_inv: f64 = 1000.0) -> bool {
	if m.tri_count == 0 {
		m.watertight = false
		return false
	}
	QPt :: struct { x, y, z: i32 }
	Edge :: struct { a, b: QPt }
	Edge_State :: struct { count: u16, net: i16 }
	// Open-addressed slot. `count == 0` is the empty sentinel: every inserted edge starts at
	// count 1, so a zeroed allocation is already a valid empty table (no init pass).
	Edge_Slot :: struct { k: Edge, count: u16, net: i16 }

	quantize :: proc(x, y, z: f32, s: f64) -> QPt {
		return QPt{
			x = i32(math.round(f64(x) * s)),
			y = i32(math.round(f64(y) * s)),
			z = i32(math.round(f64(z) * s)),
		}
	}
	qpt_less :: proc(a, b: QPt) -> bool {
		if a.x != b.x { return a.x < b.x }
		if a.y != b.y { return a.y < b.y }
		return a.z < b.z
	}
	// splitmix64 finalizer: branch-free avalanche, ~5 cycles on ARM64.
	mix64 :: #force_inline proc(x: u64) -> u64 {
		y := x
		y ~= y >> 30
		y *= 0xBF58_476D_1CE4_E5B9
		y ~= y >> 27
		y *= 0x94D0_49BB_1331_11EB
		y ~= y >> 31
		return y
	}
	// Pack the six i32 coordinates into three u64 words, then fold into one hash.
	edge_hash :: #force_inline proc(e: Edge) -> u64 {
		w0 := u64(u32(e.a.x)) | (u64(u32(e.a.y)) << 32)
		w1 := u64(u32(e.a.z)) | (u64(u32(e.b.x)) << 32)
		w2 := u64(u32(e.b.y)) | (u64(u32(e.b.z)) << 32)
		return mix64(w0 * 0x9E37_79B9_7F4A_7C15 ~ w1 * 0xC2B2_AE3D_27D4_EB4F ~ w2)
	}

	// Linear probing: at load factor <= 0.5 (~0.37 for closed manifolds) this is ~1.2 probes/insert.
	edge_add_slot :: #force_inline proc(slots: []Edge_Slot, mask: int, u, v: QPt) {
		if u == v {
			return
		}
		forward := qpt_less(u, v)
		e := Edge{a = u, b = v}
		if !forward {
			e = Edge{a = v, b = u}
		}
		dnet: i16 = 1 if forward else -1
		h := int(edge_hash(e)) & mask
		for {
			slot := &slots[h]
			if slot.count == 0 {
				slot^ = Edge_Slot{k = e, count = 1, net = dnet}
				return
			}
			if slot.k == e {
				slot.count += 1
				slot.net += dnet
				return
			}
			h = (h + 1) & mask
		}
	}

	run_hash :: proc(m: ^Tri_Mesh, s: f64, nslots: int) -> bool {
		slots := make([]Edge_Slot, nslots, context.temp_allocator)
		defer delete(slots, context.temp_allocator)
		mask := nslots - 1
		vx, vy, vz := m.vx, m.vy, m.vz
		idx := m.idx
		vc := min(len(vx), min(len(vy), len(vz)))
		tc := min(m.tri_count, len(idx) / 3)
		for t := 0; t < tc; t += 1 {
			b := t * 3
			i0 := int(idx[b + 0])
			i1 := int(idx[b + 1])
			i2 := int(idx[b + 2])
			if i0 >= vc || i1 >= vc || i2 >= vc {
				return false
			}
			q0 := quantize(vx[i0], vy[i0], vz[i0], s)
			q1 := quantize(vx[i1], vy[i1], vz[i1], s)
			q2 := quantize(vx[i2], vy[i2], vz[i2], s)
			// Unrolled edges (0,1), (1,2), (2,0): no temporary pair array, no inner loop.
			edge_add_slot(slots, mask, q0, q1)
			edge_add_slot(slots, mask, q1, q2)
			edge_add_slot(slots, mask, q2, q0)
		}
		wt := false
		for i := 0; i < nslots; i += 1 {
			st := slots[i]
			if st.count == 0 {
				continue
			}
			if st.count != 2 || st.net != 0 {
				return false
			}
			wt = true
		}
		return wt
	}

	// Fallback for absurdly large meshes: never over-allocate the slot table.
	map_add :: proc(counts: ^map[Edge]Edge_State, u, v: QPt) {
		if u == v {
			return
		}
		forward := qpt_less(u, v)
		e := Edge{a = u, b = v}
		if !forward {
			e = Edge{a = v, b = u}
		}
		st := counts^[e]
		st.count += 1
		st.net += 1 if forward else -1
		counts^[e] = st
	}
	run_map :: proc(m: ^Tri_Mesh, s: f64) -> bool {
		// A closed manifold has precisely tri_count * 3 / 2 distinct undirected edges,
		// so pre-reserving removes every rehash/regrow during the insert loop.
		counts := make(map[Edge]Edge_State, m.tri_count * 3 / 2 + 1, context.temp_allocator)
		vx, vy, vz := m.vx, m.vy, m.vz
		idx := m.idx
		vc := min(len(vx), min(len(vy), len(vz)))
		tc := min(m.tri_count, len(idx) / 3)
		for t := 0; t < tc; t += 1 {
			b := t * 3
			i0 := int(idx[b + 0])
			i1 := int(idx[b + 1])
			i2 := int(idx[b + 2])
			if i0 >= vc || i1 >= vc || i2 >= vc {
				return false
			}
			q0 := quantize(vx[i0], vy[i0], vz[i0], s)
			q1 := quantize(vx[i1], vy[i1], vz[i1], s)
			q2 := quantize(vx[i2], vy[i2], vz[i2], s)
			map_add(&counts, q0, q1)
			map_add(&counts, q1, q2)
			map_add(&counts, q2, q0)
		}
		wt := len(counts) != 0
		if wt {
			for _, st in counts {
				if st.count != 2 || st.net != 0 {
					wt = false
					break
				}
			}
		}
		// Release the scratch map before returning instead of leaving it to the temp scope.
		delete(counts)
		return wt
	}

	s := quant_inv
	// ~1.5 * tri_count unique undirected edges => next_pow2(3 * tri_count) slots keeps
	// the load factor at or below 0.5 (typically ~0.37). Cap at 1<<22 (~117 MB) to avoid
	// 469 MB temp spikes on multi-million-triangle meshes.
	need := m.tri_count * 3
	nslots := 1
	for nslots < need {
		nslots <<= 1
	}
	wt: bool
	if nslots > (1 << 22) {
		wt = run_map(m, s)
	} else {
		wt = run_hash(m, s, nslots)
	}
	m.watertight = wt
	return wt
}

mesh_from_triangles :: proc(tris: [][3][3]f32, allocator := context.allocator, check_watertight := false) -> Tri_Mesh {
	tc := len(tris)
	vc := tc * 3
	m := Tri_Mesh{
		vx        = make([]f32, vc, allocator),
		vy        = make([]f32, vc, allocator),
		vz        = make([]f32, vc, allocator),
		idx       = make([]u32, vc, allocator),
		allocator = allocator,
	}
	// Hoist slice headers; writes go straight into the exact-sized allocations.
	vx, vy, vz, idx := m.vx, m.vy, m.vz, m.idx
	// Indexed fill (no per-element inner loop): 1M-tri STEP meshes fill in one linear sweep.
	for t := 0; t < tc; t += 1 {
		tri := tris[t]
		b := t * 3
		vx[b + 0] = tri[0][0]
		vy[b + 0] = tri[0][1]
		vz[b + 0] = tri[0][2]
		idx[b + 0] = u32(b + 0)
		vx[b + 1] = tri[1][0]
		vy[b + 1] = tri[1][1]
		vz[b + 1] = tri[1][2]
		idx[b + 1] = u32(b + 1)
		vx[b + 2] = tri[2][0]
		vy[b + 2] = tri[2][1]
		vz[b + 2] = tri[2][2]
		idx[b + 2] = u32(b + 2)
	}
	mesh_compute_derived(&m)
	if check_watertight {
		_ = mesh_check_watertight(&m)
	}
	return m
}
