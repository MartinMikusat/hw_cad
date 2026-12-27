package brep

import "core:math"
import "core:mem"
import "hwcad:mesh"
import "hwcad:sketch2d"
import poly "polygon:"

// Role: Intersect a triangle mesh with a plane in millimetres.
// Wiring: Weld on the sketch grid and normalize closed contours with hw_polygon.

Slice_Result :: struct {
	z_mm:      f64,
	loops:     [][][2]f64, // First point repeated at the end. Outer CCW, holes CW.
	area_mm2:  f64,
	allocator: type_of(context.allocator),
}

slice_result_destroy :: proc(sr: ^Slice_Result) {
	if sr == nil || sr.allocator.procedure == nil {
		return
	}
	for loop in sr.loops {
		delete(loop, sr.allocator)
	}
	delete(sr.loops, sr.allocator)
	sr^ = {}
}

SLICE_SCALE_INV :: 10_000

slice_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}

slice_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return {
		a[1]*b[2] - a[2]*b[1],
		a[2]*b[0] - a[0]*b[2],
		a[0]*b[1] - a[1]*b[0],
	}
}

// Non-finite input would poison mm_to_grid quantization downstream, so every
// caller-facing number passes through this gate before any arithmetic.
slice_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

// Each pair stores one undirected segment. Heads and links are one-based
// so a missing map entry ends the list. Never iterate the map for ordering.
Slice_End :: struct {
	point: poly.Point64,
	next:  int,
}

// Coordinates are relative to plane_origin. Project world Y onto the plane
// for V (world Z near the Y axis), with U x V pointing along plane_normal.
slice_mesh_plane :: proc(
	m: ^mesh.Tri_Mesh,
	plane_origin, plane_normal: [3]f64,
	eps := 1e-6,
	allocator := context.allocator,
) -> (sr: Slice_Result, ok: bool) {
	if m == nil || len(m.idx) == 0 || len(m.idx)%3 != 0 ||
	   len(m.vx) != len(m.vy) || len(m.vx) != len(m.vz) ||
	   !slice_finite(eps) || !(eps >= 0) {
		return {}, false
	}
	for i in 0 ..< 3 {
		if !slice_finite(plane_origin[i]) || !slice_finite(plane_normal[i]) {
			return {}, false
		}
	}
	scale := max(abs(plane_normal[0]), abs(plane_normal[1]), abs(plane_normal[2]))
	if !(scale > 0) {
		return {}, false
	}
	n := plane_normal / scale
	n /= math.sqrt(slice_dot(n, n))
	ref := [3]f64{0, 1, 0}
	if abs(n[1]) > 0.9 {
		ref = {0, 0, 1}
	}
	u := slice_cross(ref, n)
	u /= math.sqrt(slice_dot(u, u))
	v := slice_cross(n, u)

	// Every transient buffer dies with this arena, so a 1,000-layer stack keeps
	// the caller's allocator (and context.temp_allocator) free of per-layer churn.
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena)
	defer mem.dynamic_arena_destroy(&arena)
	scratch := mem.dynamic_arena_allocator(&arena)

	// Scratch lives in the arena: individual buffers are reclaimed wholesale by
	// dynamic_arena_destroy, so nothing here is freed one allocation at a time.
	capacity := max(len(m.idx)/12, 16)
	heads := make(map[poly.Point64]int, capacity, scratch)
	ends := make([dynamic]Slice_End, 0, capacity, scratch)
	for tri in 0 ..< len(m.idx)/3 {
		p: [3][3]f64
		d: [3]f64
		for i in 0 ..< 3 {
			id := m.idx[3*tri + i]
			if int(id) >= len(m.vx) {
				return {}, false
			}
			raw := [3]f64{f64(m.vx[id]), f64(m.vy[id]), f64(m.vz[id])}
			if !slice_finite(raw[0]) || !slice_finite(raw[1]) || !slice_finite(raw[2]) {
				return {}, false // Degenerate geometry: never interpolate from a NaN vertex.
			}
			p[i] = raw - plane_origin
			d[i] = slice_dot(p[i], n)
			if abs(d[i]) <= eps {
				d[i] = 0
			}
		}

		// Treat on-plane vertices as nonnegative. Always interpolate from
		// the negative endpoint so adjacent triangles round identically.
		hits: [2]poly.Point64
		count := 0
		for i in 0 ..< 3 {
			a, b := i, (i + 1)%3
			if (d[a] < 0) == (d[b] < 0) {
				continue
			}
			if d[b] < 0 {
				a, b = b, a
			}
			q := p[b]
			if d[b] != 0 {
				q = p[a] + (p[b] - p[a]) * (-d[a] / (d[b] - d[a]))
			}
			x, y := slice_dot(q, u), slice_dot(q, v)
			limit :: f64(poly.COORDINATE_MAX) / SLICE_SCALE_INV
			if !(abs(x) < limit && abs(y) < limit) {
				return {}, false
			}
			hits[count] = {
				x = sketch2d.mm_to_grid(x, SLICE_SCALE_INV),
				y = sketch2d.mm_to_grid(y, SLICE_SCALE_INV),
			}
			count += 1
		}
		if count != 2 || hits[0] == hits[1] {
			continue
		}
		for point in hits {
			append(&ends, Slice_End{point = point, next = heads[point]})
			heads[point] = len(ends)
		}
	}
	if len(ends) == 0 {
		return {}, false
	}

	// Each segment contributes one point. Keep the backing slice fixed
	// so paths can borrow spans even when several contours touch.
	used := make([]bool, len(ends)/2, scratch)
	points := make(poly.Path64, len(used), scratch)
	paths := make([dynamic]poly.Path64, 0, len(used)/4 + 1, scratch)
	cursor := 0
	for seed in 0 ..< len(used) {
		if used[seed] {
			continue
		}
		begin := cursor
		start := ends[2*seed].point
		at := start
		for {
			link := heads[at]
			for link != 0 && used[(link - 1)/2] {
				link = ends[link - 1].next
			}
			if link == 0 {
				return {}, false // Never close an open chain with an invented edge.
			}
			index := link - 1
			heads[at] = ends[index].next
			used[index/2] = true
			points[cursor] = at
			cursor += 1
			at = ends[index ~ 1].point
			if at == start {
				break
			}
		}
		if cursor - begin >= 3 {
			append(&paths, points[begin:cursor])
		}
	}
	if len(paths) == 0 {
		return {}, false
	}
	clean, valid := poly.boolean(.Union, .Even_Odd, paths[:], nil, scratch, preserve_collinear = false)
	if !valid || len(clean) == 0 {
		return {}, false
	}
	area := sketch2d.paths_area_mm2(clean, SLICE_SCALE_INV)
	if area <= 0 {
		return {}, false
	}
	// Only the returned contours touch the caller's allocator.
	sr.loops = make([][][2]f64, len(clean), allocator)
	if sr.loops == nil {
		return {}, false
	}
	for path, i in clean {
		loop := make([][2]f64, len(path) + 1, allocator)
		if loop == nil {
			for prev in 0 ..< i {
				delete(sr.loops[prev], allocator)
			}
			delete(sr.loops, allocator)
			return {}, false
		}
		for point, j in path {
			loop[j] = {
				sketch2d.grid_to_mm(point.x, SLICE_SCALE_INV),
				sketch2d.grid_to_mm(point.y, SLICE_SCALE_INV),
			}
		}
		loop[len(path)] = loop[0]
		sr.loops[i] = loop
	}
	sr.z_mm = plane_origin[2]
	sr.area_mm2 = area
	sr.allocator = allocator
	return sr, true
}

slice_mesh_z :: proc(
	m: ^mesh.Tri_Mesh,
	z_mm: f64,
	eps := 1e-6,
	allocator := context.allocator,
) -> (sr: Slice_Result, ok: bool) {
	return slice_mesh_plane(m, {0, 0, z_mm}, {0, 0, 1}, eps, allocator)
}

// Keep empty layers at their original heights. Destroy each entry before
// deleting the returned slice with the same allocator.
slice_stack_z :: proc(
	m: ^mesh.Tri_Mesh,
	layer_height_mm: f64,
	allocator := context.allocator,
) -> []Slice_Result {
	if m == nil || !(layer_height_mm > 0) || !slice_finite(layer_height_mm) {
		return nil
	}
	bottom := f64(m.bounds_min[2])
	height := f64(m.bounds_max[2]) - bottom
	if !slice_finite(bottom) || !slice_finite(height) || !(height > 0) {
		return nil // A NaN/Inf bounding box must not invent a layer count.
	}
	count := math.floor(height / layer_height_mm + 0.5)
	if !slice_finite(count) || !(count >= 1 && count < f64(max(int) / size_of(Slice_Result))) {
		return nil
	}
	stack := make([]Slice_Result, int(count), allocator)
	if stack == nil {
		return nil
	}
	for k in 0 ..< len(stack) {
		z := bottom + (f64(k) + 0.5) * layer_height_mm
		layer, ok := slice_mesh_z(m, z, allocator = allocator)
		if !ok {
			layer.z_mm = z
		}
		stack[k] = layer
	}
	return stack
}
