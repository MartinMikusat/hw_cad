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
mt_emit :: proc(tris: ^[dynamic][3][3]f32, a, b, c, outward: [3]f64) {
	n := sdf_cross(b - a, c - a)
	tri := [3][3]f32{
		{f32(a[0]), f32(a[1]), f32(a[2])},
		{f32(b[0]), f32(b[1]), f32(b[2])},
		{f32(c[0]), f32(c[1]), f32(c[2])},
	}
	// Exact level hits can collapse a cut to a single edge or point.
	if tri[0] == tri[1] || tri[1] == tri[2] || tri[2] == tri[0] || sdf_dot(n, n) == 0 {
		return
	}
	if sdf_dot(n, outward) < 0 {
		tri[1], tri[2] = tri[2], tri[1]
	}
	append(tris, tri)
}

@(private = "file")
mt_cut :: proc(tris: ^[dynamic][3][3]f32, corners: [4]MT_Sample, iso: f64) {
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
	outward := outside[0].p - inside[0].p
	a := mt_crossing(inside[0], outside[0], iso)
	if ni == 1 {
		b := mt_crossing(inside[0], outside[1], iso)
		c := mt_crossing(inside[0], outside[2], iso)
		mt_emit(tris, a, b, c, outward)
	} else if no == 1 {
		b := mt_crossing(inside[1], outside[0], iso)
		c := mt_crossing(inside[2], outside[0], iso)
		mt_emit(tris, a, b, c, outward)
	} else {
		// Traverse the quadrilateral in edge order 00, 01, 11, 10.
		b := mt_crossing(inside[0], outside[1], iso)
		c := mt_crossing(inside[1], outside[1], iso)
		d := mt_crossing(inside[1], outside[0], iso)
		mt_emit(tris, a, b, c, outward)
		mt_emit(tris, a, c, d, outward)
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
	count := 1
	for dim, axis in ([3]int{nx, ny, nz}) {
		// Check before adding one or multiplying, even for maximum-sized ints.
		if dim < 1 || dim >= 2_000_000 / count {
			return {}, false
		}
		count *= dim + 1
		lo, hi := bmin[axis], bmax[axis]
		if !(lo < hi) || math.is_inf(f32(lo)) || math.is_inf(f32(hi)) {
			return {}, false
		}
	}

	row := nx + 1
	layer := row * (ny + 1)
	grid := make([]MT_Sample, count, allocator)
	defer delete(grid, allocator)
	step := (bmax - bmin) / [3]f64{f64(nx), f64(ny), f64(nz)}
	for z in 0 ..= nz {
		for y in 0 ..= ny {
			for x in 0 ..= nx {
				p := bmin + step * [3]f64{f64(x), f64(y), f64(z)}
				if x == nx {p[0] = bmax[0]}
				if y == ny {p[1] = bmax[1]}
				if z == nz {p[2] = bmax[2]}
				v := fn(p, user)
				if math.is_nan(v) || math.is_inf(v) {
					return {}, false
				}
				grid[z * layer + y * row + x] = MT_Sample{p, v}
			}
		}
	}

	tris := make([dynamic][3][3]f32, allocator)
	defer delete(tris)
	// Walk the six remaining corners around the 000 -> 111 diagonal.
	// Each face uses the diagonal from its componentwise minimum to maximum.
	ring := [7]int{1, 1 + row, row, row + layer, layer, layer + 1, 1}
	for z in 0 ..< nz {
		for y in 0 ..< ny {
			for x in 0 ..< nx {
				base := z * layer + y * row + x
				first := grid[base]
				last := grid[base + layer + row + 1]
				for i in 0 ..< 6 {
					mt_cut(&tris, {first, grid[base + ring[i]], grid[base + ring[i + 1]], last}, iso)
				}
			}
		}
	}

	// mesh_check_watertight allocates its edge map through the temporary allocator.
	context.allocator = allocator
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena)
	defer mem.dynamic_arena_destroy(&arena)
	context.temp_allocator = mem.dynamic_arena_allocator(&arena)
	return mesh_from_triangles(tris[:], allocator, true), true
}
