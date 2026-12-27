package mesh

import "core:math"
import "core:mem"

// Negative values denote the solid interior.
SDF_Proc :: proc(p: [3]f64, user: rawptr) -> f64

sdf_sphere :: proc(p, center: [3]f64, r: f64) -> f64 {
	d := p - center
	return math.sqrt(sdf_dot(d, d)) - r
}

sdf_box :: proc(p, center, half_ext: [3]f64) -> f64 {
	d := p - center
	q := [3]f64{abs(d[0]), abs(d[1]), abs(d[2])} - half_ext
	excess := [3]f64{max(q[0], 0), max(q[1], 0), max(q[2], 0)}
	return math.sqrt(sdf_dot(excess, excess)) + min(max(q[0], q[1], q[2]), 0)
}

sdf_smooth_union :: proc(a, b, k: f64) -> f64 {
	if k <= 0 {
		return min(a, b)
	}
	h := max(k - abs(a - b), 0) / k
	return min(a, b) - 0.25 * k * h * h
}

// The periodic field approximates shell thickness. Its gradient varies across the cell.
sdf_gyroid_shell :: proc(p: [3]f64, cell_mm, thickness_mm: f64) -> f64 {
	scale := 2.0 * math.PI / cell_mm
	x, y, z := p[0] * scale, p[1] * scale, p[2] * scale
	g := math.sin(x) * math.cos(y) + math.sin(y) * math.cos(z) + math.sin(z) * math.cos(x)
	return abs(g) - thickness_mm * scale
}

// Sample positions are stored in the local frame centred on the sampling box,
// so small features far from the world origin keep full f32 precision.
@(private = "file")
MT_Sample :: struct {
	p: [3]f64,
	v: f64,
}

// Always interpolate from inside to outside so adjacent tets round identically.
@(private = "file")
mt_crossing :: proc(a, b: MT_Sample, iso: f64) -> [3]f64 {
	if b.v == iso {
		return b.p
	}
	span := b.v - a.v
	t := (iso - a.v) / span
	if math.is_inf(span) {
		t = (iso * 0.5 - a.v * 0.5) / (b.v * 0.5 - a.v * 0.5)
	}
	return a.p + (b.p - a.p) * t
}

@(private = "file")
mt_emit :: proc(tris: ^[dynamic][3][3]f32, a, b, c, outward, center: [3]f64) {
	e1 := b - a
	e2 := c - a
	n := sdf_cross(e1, e2)
	// Relative f64 degeneracy test: exact level hits can collapse a cut to a
	// single edge or point, and f64 keeps tiny-but-real features alive.
	max_edge_sq := max(sdf_dot(e1, e1), sdf_dot(e2, e2))
	if sdf_dot(n, n) <= 1e-24 * max_edge_sq * max_edge_sq {
		return
	}
	local := [3][3]f64{a, b, c}
	if sdf_dot(n, outward) < 0 {
		local[1], local[2] = local[2], local[1]
	}
	tri := [3][3]f32{
		{f32(local[0][0] + center[0]), f32(local[0][1] + center[1]), f32(local[0][2] + center[2])},
		{f32(local[1][0] + center[0]), f32(local[1][1] + center[1]), f32(local[1][2] + center[2])},
		{f32(local[2][0] + center[0]), f32(local[2][1] + center[1]), f32(local[2][2] + center[2])},
	}
	append(tris, tri)
}

@(private = "file")
mt_cut :: proc(tris: ^[dynamic][3][3]f32, corners: [4]MT_Sample, iso: f64, center: [3]f64) {
	inside, outside: [4]MT_Sample
	ni, no := 0, 0
	for s in corners {
		if s.v < iso {
			inside[ni] = s
			ni += 1
		} else {
			outside[no] = s
			no += 1
		}
	}
	if ni == 0 || no == 0 {
		return
	}
	inside_sum, outside_sum: [3]f64
	for i in 0 ..< ni {
		inside_sum += inside[i].p
	}
	for i in 0 ..< no {
		outside_sum += outside[i].p
	}
	// Mean-to-mean direction is far better conditioned than a single corner pair
	// for near-tangential cuts and non-planar quads.
	outward := outside_sum * (1.0 / f64(no)) - inside_sum * (1.0 / f64(ni))
	a := mt_crossing(inside[0], outside[0], iso)
	if ni == 1 {
		b := mt_crossing(inside[0], outside[1], iso)
		c := mt_crossing(inside[0], outside[2], iso)
		mt_emit(tris, a, b, c, outward, center)
	} else if no == 1 {
		b := mt_crossing(inside[1], outside[0], iso)
		c := mt_crossing(inside[2], outside[0], iso)
		mt_emit(tris, a, b, c, outward, center)
	} else {
		// Traverse the quadrilateral in edge order 00, 01, 11, 10.
		b := mt_crossing(inside[0], outside[1], iso)
		c := mt_crossing(inside[1], outside[1], iso)
		d := mt_crossing(inside[1], outside[0], iso)
		mt_emit(tris, a, b, c, outward, center)
		mt_emit(tris, a, c, d, outward, center)
	}
}

// Enclose the solid in the sampling bounds to get a closed surface.
// The caller owns the returned mesh and releases it with mesh_destroy.
marching_tet_isosurface :: proc(
	fn: SDF_Proc,
	user: rawptr,
	bmin, bmax: [3]f64,
	nx, ny, nz: int,
	iso := 0.0,
	allocator := context.allocator,
) -> (m: Tri_Mesh, ok: bool) {
	if fn == nil || math.is_nan(iso) || math.is_inf(iso) {
		return {}, false
	}
	// A single NaN/Inf bound would poison every sample in the grid.
	for i in 0 ..< 3 {
		if math.is_nan(bmin[i]) || math.is_inf(bmin[i]) || math.is_nan(bmax[i]) || math.is_inf(bmax[i]) {
			return {}, false
		}
	}
	count := 1
	for dim, axis in ([3]int{nx, ny, nz}) {
		// Check before adding one or multiplying, even for maximum-sized ints.
		if dim < 1 || dim >= 2_000_000 / count {
			return {}, false
		}
		count *= dim + 1
		if !(bmin[axis] < bmax[axis]) {
			return {}, false
		}
	}

	row := nx + 1
	layer := row * (ny + 1)

	// March in a local frame centred on the box so f32 emission never loses
	// small features that sit far from the world origin.
	center := (bmin + bmax) * 0.5
	extent := bmax - bmin
	step := extent / [3]f64{f64(nx), f64(ny), f64(nz)}
	lo_local := bmin - center

	// 1D coordinate slices instead of a per-sample struct grid: 4x less traffic.
	coords := make([]f64, (nx + 1) + (ny + 1) + (nz + 1), allocator)
	defer delete(coords, allocator)
	xs := coords[0:nx + 1]
	ys := coords[nx + 1:nx + 1 + ny + 1]
	zs := coords[nx + 1 + ny + 1:]
	for x in 0 ..= nx {
		xs[x] = lo_local[0] + step[0] * f64(x)
	}
	for y in 0 ..= ny {
		ys[y] = lo_local[1] + step[1] * f64(y)
	}
	for z in 0 ..= nz {
		zs[z] = lo_local[2] + step[2] * f64(z)
	}
	// Snap the far end to the local bmax so the box is enclosed exactly.
	xs[nx] = bmax[0] - center[0]
	ys[ny] = bmax[1] - center[1]
	zs[nz] = bmax[2] - center[2]

	grid := make([]f64, count, allocator)
	defer delete(grid, allocator)
	for z in 0 ..= nz {
		lz := zs[z]
		for y in 0 ..= ny {
			ly := ys[y]
			base_y := z * layer + y * row
			for x in 0 ..= nx {
				v := fn([3]f64{xs[x], ly, lz} + center, user)
				if math.is_nan(v) || math.is_inf(v) {
					return {}, false
				}
				grid[base_y + x] = v
			}
		}
	}

	tris := make([dynamic][3][3]f32, allocator)
	defer delete(tris)
	// Pre-size to the expected surface cell count to avoid repeated reallocs.
	reserve(&tris, min(2 * (nx * ny + ny * nz + nz * nx), 1 << 20))

	// Walk the six remaining corners around the 000 -> 111 diagonal.
	// Each face uses the diagonal from its componentwise minimum to maximum.
	// Corner index = x + 2*y + 4*z for the bitmask, ring holds the Kuhn order.
	ring := [7]int{1, 3, 2, 6, 4, 5, 1}
	for z in 0 ..< nz {
		for y in 0 ..< ny {
			for x in 0 ..< nx {
				base := z * layer + y * row + x
				g := [8]f64{
					grid[base],
					grid[base + 1],
					grid[base + row],
					grid[base + row + 1],
					grid[base + layer],
					grid[base + layer + 1],
					grid[base + layer + row],
					grid[base + layer + row + 1],
				}
				// Classify the eight corners once; fully in/out cells cost nothing.
				mask: u32
				for v, i in g {
					if v < iso {
						mask |= u32(1) << u32(i)
					}
				}
				if mask == 0 || mask == 0xff {
					continue
				}
				cs: [8]MT_Sample
				for i in 0 ..< 8 {
					cs[i] = MT_Sample{{xs[x + (i & 1)], ys[y + ((i >> 1) & 1)], zs[z + ((i >> 2) & 1)]}, g[i]}
				}
				for i in 0 ..< 6 {
					mt_cut(&tris, {cs[0], cs[ring[i]], cs[ring[i + 1]], cs[7]}, iso, center)
				}
			}
		}
	}

	if len(tris) == 0 {
		return {}, false
	}

	// mesh_check_watertight allocates its edge map through the temporary allocator.
	context.allocator = allocator
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena)
	defer mem.dynamic_arena_destroy(&arena)
	context.temp_allocator = mem.dynamic_arena_allocator(&arena)

	// Keep the i32 quantized vertex keys in range: at least sub-cell resolution,
	// but never so fine that f64(x) * quant_inv overflows i32.
	min_cell := min(extent[0] / f64(nx), min(extent[1] / f64(ny), extent[2] / f64(nz)))
	max_coord := max(abs(bmin[0]), max(abs(bmin[1]), abs(bmin[2])))
	max_coord = max(max_coord, max(abs(bmax[0]), max(abs(bmax[1]), abs(bmax[2]))))
	quant_inv := 1000.0
	if min_cell > 0 && 8.0 / min_cell > quant_inv {
		quant_inv = 8.0 / min_cell
	}
	if max_coord > 0 && 1.0e9 / max_coord < quant_inv {
		quant_inv = 1.0e9 / max_coord
	}
	if !(quant_inv > 0) || math.is_nan(quant_inv) || math.is_inf(quant_inv) {
		quant_inv = 1000.0
	}

	m = mesh_from_triangles(tris[:], allocator, false)
	if m.tri_count == 0 {
		mesh_destroy(&m)
		return {}, false
	}
	_ = mesh_check_watertight(&m, quant_inv)
	return m, true
}
