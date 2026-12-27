package mesh

import "core:math"

// Role: SoA triangle mesh representation with bounds, signed volume, and watertightness metrics.
// Wiring: Loaded by stl.odin, indexed by bvh.odin, consumed by dfm and future Metal viewport/compute.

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
	tc := len(m.idx) / 3
	m.tri_count = tc
	m.nx = make([]f32, tc, a)
	m.ny = make([]f32, tc, a)
	m.nz = make([]f32, tc, a)
	m.cx = make([]f32, tc, a)
	m.cy = make([]f32, tc, a)
	m.cz = make([]f32, tc, a)
	m.tri_area = make([]f32, tc, a)

	if len(m.vx) == 0 || tc == 0 {
		m.bounds_min = {0, 0, 0}
		m.bounds_max = {0, 0, 0}
		m.volume_mm3 = 0
		m.surface_area_mm2 = 0
		m.watertight = false
		return
	}

	bmin := [3]f32{m.vx[0], m.vy[0], m.vz[0]}
	bmax := bmin
	for i := 1; i < len(m.vx); i += 1 {
		bmin[0] = min(bmin[0], m.vx[i])
		bmin[1] = min(bmin[1], m.vy[i])
		bmin[2] = min(bmin[2], m.vz[i])
		bmax[0] = max(bmax[0], m.vx[i])
		bmax[1] = max(bmax[1], m.vy[i])
		bmax[2] = max(bmax[2], m.vz[i])
	}
	m.bounds_min = bmin
	m.bounds_max = bmax

	// Shift tetrahedron origin to v0 to avoid catastrophic cancellation far from (0,0,0).
	ox, oy, oz := f64(m.vx[0]), f64(m.vy[0]), f64(m.vz[0])
	vol6: f64 = 0
	area_sum: f64 = 0
	for t := 0; t < tc; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		ax, ay, az := f64(m.vx[i0]), f64(m.vy[i0]), f64(m.vz[i0])
		bx, by, bz := f64(m.vx[i1]), f64(m.vy[i1]), f64(m.vz[i1])
		cx, cy, cz := f64(m.vx[i2]), f64(m.vy[i2]), f64(m.vz[i2])

		e1x, e1y, e1z := bx - ax, by - ay, bz - az
		e2x, e2y, e2z := cx - ax, cy - ay, cz - az

		crx := e1y * e2z - e1z * e2y
		cry := e1z * e2x - e1x * e2z
		crz := e1x * e2y - e1y * e2x
		dbl_area := math.sqrt(crx * crx + cry * cry + crz * crz)
		area := dbl_area * 0.5
		area_sum += area

		if dbl_area > 1e-18 {
			inv := 1.0 / dbl_area
			m.nx[t] = f32(crx * inv)
			m.ny[t] = f32(cry * inv)
			m.nz[t] = f32(crz * inv)
		}
		m.cx[t] = f32((ax + bx + cx) / 3.0)
		m.cy[t] = f32((ay + by + cy) / 3.0)
		m.cz[t] = f32((az + bz + cz) / 3.0)
		m.tri_area[t] = f32(area)

		// Signed tetrahedron volume * 6 relative to shifted origin.
		rax, ray, raz := ax - ox, ay - oy, az - oz
		rbx, rby, rbz := bx - ox, by - oy, bz - oz
		rcx, rcy, rcz := cx - ox, cy - oy, cz - oz
		vol6 += rax * (rby * rcz - rbz * rcy) + ray * (rbz * rcx - rbx * rcz) + raz * (rbx * rcy - rby * rcx)
	}
	m.volume_mm3 = vol6 / 6.0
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

	Edge_State :: struct { count: u16, net: i16 }
	counts := make(map[Edge]Edge_State, m.tri_count * 2, context.temp_allocator)
	for t := 0; t < m.tri_count; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		p := [3]QPt{
			quantize(m.vx[i0], m.vy[i0], m.vz[i0], quant_inv),
			quantize(m.vx[i1], m.vy[i1], m.vz[i1], quant_inv),
			quantize(m.vx[i2], m.vy[i2], m.vz[i2], quant_inv),
		}
		pairs := [3][2]QPt{{p[0], p[1]}, {p[1], p[2]}, {p[2], p[0]}}
		for pair in pairs {
			u, v := pair[0], pair[1]
			if u == v { continue }
			forward := qpt_less(u, v)
			e := Edge{a = u, b = v} if forward else Edge{a = v, b = u}
			st := counts[e]
			st.count += 1
			st.net += 1 if forward else -1
			counts[e] = st
		}
	}
	if len(counts) == 0 {
		m.watertight = false
		return false
	}
	for _, st in counts {
		if st.count != 2 || st.net != 0 {
			m.watertight = false
			return false
		}
	}
	m.watertight = true
	return true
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
	for tri, t in tris {
		for k := 0; k < 3; k += 1 {
			v := t * 3 + k
			m.vx[v] = tri[k][0]
			m.vy[v] = tri[k][1]
			m.vz[v] = tri[k][2]
			m.idx[v] = u32(v)
		}
	}
	mesh_compute_derived(&m)
	if check_watertight {
		_ = mesh_check_watertight(&m)
	}
	return m
}
