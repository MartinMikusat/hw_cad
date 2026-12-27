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

// Hard cap on the layer count. A sub-micron layer height on a tall part would
// otherwise turn into a multi-gigabyte Slice_Result allocation before a single
// triangle is read; the request is rejected instead of becoming an allocation
// DoS. Matches the toolpath layer budget so a valid toolpath request still fits.
SLICE_MAX_LAYERS :: 10_000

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

// Shared plane slicer. When `arena` is non-nil the caller owns and resets it
// between layers, and `verts_validated` tells the Z-plane fast path that every
// vertex coordinate and triangle index has already passed validation.
slice_mesh_plane_impl :: proc(
	m: ^mesh.Tri_Mesh,
	plane_origin, plane_normal: [3]f64,
	eps: f64,
	allocator: mem.Allocator,
	arena: ^mem.Dynamic_Arena,
	vdist_buf: []f64,
	is_z_plane: bool,
	verts_validated: bool,
) -> (sr: Slice_Result, ok: bool) {
	if m == nil || len(m.idx) == 0 || len(m.idx)%3 != 0 ||
	   len(m.vx) != len(m.vy) || len(m.vx) != len(m.vz) ||
	   !slice_finite(eps) || !(eps >= 0) {
		return {}, false
	}
	u := [3]f64{1, 0, 0}
	v := [3]f64{0, 1, 0}
	n := [3]f64{0, 0, 1}
	if !is_z_plane {
		for i in 0 ..< 3 {
			if !slice_finite(plane_origin[i]) || !slice_finite(plane_normal[i]) {
				return {}, false
			}
		}
		scale := max(abs(plane_normal[0]), abs(plane_normal[1]), abs(plane_normal[2]))
		if !(scale > 0) || !slice_finite(scale) {
			return {}, false
		}
		n = plane_normal / scale
		n /= math.sqrt(slice_dot(n, n))
		ref := [3]f64{0, 1, 0}
		if abs(n[1]) > 0.9 {
			ref = {0, 0, 1}
		}
		u = slice_cross(ref, n)
		uu := slice_dot(u, u)
		if !(uu > 0) || !slice_finite(uu) {
			return {}, false // A degenerate basis would divide by zero into Inf coordinates.
		}
		u /= math.sqrt(uu)
		v = slice_cross(n, u)
		if !(slice_dot(v, v) > 0) {
			return {}, false
		}
	} else if !slice_finite(plane_origin[2]) {
		return {}, false
	}

	// Grid-space gate on the projected millimetre coordinates: anything at or
	// past it would clip inside mm_to_grid and weld unrelated contours together.
	limit :: f64(poly.COORDINATE_MAX) / f64(SLICE_SCALE_INV)

	// Every transient buffer dies with this arena, so a 1,000-layer stack keeps
	// the caller's allocator (and context.temp_allocator) free of per-layer churn.
	local_arena: mem.Dynamic_Arena
	active_arena := arena
	if active_arena == nil {
		mem.dynamic_arena_init(&local_arena)
		active_arena = &local_arena
	}
	defer if arena == nil {
		mem.dynamic_arena_destroy(&local_arena)
	}
	scratch := mem.dynamic_arena_allocator(active_arena)

	// One pass over the shared vertex array: validate the coordinates once and
	// cache each plane distance, instead of repeating subtract+dot per triangle
	// corner (an indexed mesh touches every vertex about six times).
	vcount := len(m.vx)
	vdist := vdist_buf
	if len(vdist) < vcount {
		vdist = make([]f64, vcount, scratch)
		if vcount > 0 && vdist == nil {
			return {}, false
		}
	}
	if is_z_plane {
		z0 := plane_origin[2]
		if verts_validated {
			for i in 0 ..< vcount {
				d := f64(m.vz[i]) - z0
				if abs(d) <= eps {
					d = 0
				}
				vdist[i] = d
			}
		} else {
			for i in 0 ..< vcount {
				x := f64(m.vx[i]) - plane_origin[0]
				y := f64(m.vy[i]) - plane_origin[1]
				z := f64(m.vz[i]) - z0
				if !slice_finite(x) || !slice_finite(y) || !slice_finite(z) {
					return {}, false
				}
				d := z
				if abs(d) <= eps {
					d = 0
				}
				vdist[i] = d
			}
		}
	} else {
		for i in 0 ..< vcount {
			x := f64(m.vx[i]) - plane_origin[0]
			y := f64(m.vy[i]) - plane_origin[1]
			z := f64(m.vz[i]) - plane_origin[2]
			// Degenerate geometry: never interpolate from a NaN vertex.
			if !slice_finite(x) || !slice_finite(y) || !slice_finite(z) {
				return {}, false
			}
			d := x*n[0] + y*n[1] + z*n[2]
			if abs(d) <= eps {
				d = 0
			}
			vdist[i] = d
		}
	}

	// Scratch lives in the arena: individual buffers are reclaimed wholesale by
	// dynamic_arena_destroy, so nothing here is freed one allocation at a time.
	capacity := max(len(m.idx)/12, 16)
	heads := make(map[poly.Point64]int, capacity, scratch)
	ends := make([dynamic]Slice_End, 0, capacity, scratch)
	trigrams := len(m.idx) / 3
	for tri in 0 ..< trigrams {
		vidx: [3]int
		if verts_validated {
			vidx = {int(m.idx[3*tri]), int(m.idx[3*tri + 1]), int(m.idx[3*tri + 2])}
		} else {
			for i in 0 ..< 3 {
				id := m.idx[3*tri + i]
				if id >= u32(vcount) {
					return {}, false // Out-of-range index: the mesh is corrupt.
				}
				vidx[i] = int(id)
			}
		}
		d := [3]f64{vdist[vidx[0]], vdist[vidx[1]], vdist[vidx[2]]}
		// Half-open [lo, hi) rule: an on-plane vertex counts as "above", so an
		// edge from below to a plane vertex is a crossing while the reverse edge
		// is not. A triangle whose three vertices share a side contributes
		// nothing, which also skips work for every triangle outside the band.
		if (d[0] < 0) == (d[1] < 0) && (d[1] < 0) == (d[2] < 0) {
			continue
		}

		hits: [2]poly.Point64
		count := 0
		for i in 0 ..< 3 {
			a, b := i, (i + 1)%3
			if (d[a] < 0) == (d[b] < 0) {
				continue
			}
			// Always interpolate from the below-plane endpoint so the two
			// triangles sharing this edge produce bit-identical crossings.
			if d[b] < 0 {
				a, b = b, a
			}
			ia, ib := vidx[a], vidx[b]
			x, y: f64
			if is_z_plane {
				x = f64(m.vx[ib])
				y = f64(m.vy[ib])
				if d[b] != 0 {
					ax := f64(m.vx[ia])
					ay := f64(m.vy[ia])
					t := -d[a] / (d[b] - d[a])
					x = ax + (x - ax) * t
					y = ay + (y - ay) * t
				}
			} else {
				qx := f64(m.vx[ib]) - plane_origin[0]
				qy := f64(m.vy[ib]) - plane_origin[1]
				qz := f64(m.vz[ib]) - plane_origin[2]
				if d[b] != 0 {
					// The crossing is inside the edge; t == 0 at the below endpoint.
					ax := f64(m.vx[ia]) - plane_origin[0]
					ay := f64(m.vy[ia]) - plane_origin[1]
					az := f64(m.vz[ia]) - plane_origin[2]
					t := -d[a] / (d[b] - d[a])
					qx = ax + (qx - ax) * t
					qy = ay + (qy - ay) * t
					qz = az + (qz - az) * t
				}
				x = qx*u[0] + qy*u[1] + qz*u[2]
				y = qx*v[0] + qy*v[1] + qz*v[2]
			}
			if !slice_finite(x) || !slice_finite(y) || !(abs(x) < limit && abs(y) < limit) {
				return {}, false
			}
			hits[count] = {
				x = sketch2d.mm_to_grid(x, SLICE_SCALE_INV),
				y = sketch2d.mm_to_grid(y, SLICE_SCALE_INV),
			}
			count += 1
		}
		if count != 2 || hits[0] == hits[1] {
			continue // Empty or quantized-degenerate segment.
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
	if used == nil || points == nil {
		return {}, false
	}
	cursor := 0
	for seed in 0 ..< len(used) {
		if used[seed] {
			continue
		}
		begin := cursor
		start := ends[2*seed].point
		at := start
		for {
	// Skip already-consumed links and persist the pruned head so repeated visits
			// to a high-valence vertex never re-walk dead entries (O(d^2) -> O(d)).
			link := heads[at]
			for link != 0 && used[(link - 1)/2] {
				link = ends[link - 1].next
			}
			heads[at] = link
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
	clean, valid_union := poly.boolean(.Union, .Even_Odd, paths[:], nil, scratch, preserve_collinear = false)
	if !valid_union || len(clean) == 0 {
		return {}, false
	}
	// Count usable contours first: the returned array must be exactly sized for
	// the loops it owns, so a failure path never has to free phantom entries.
	kept := 0
	for path in clean {
		if len(path) >= 3 {
			kept += 1
		}
	}
	if kept == 0 {
		return {}, false
	}
	area := sketch2d.paths_area_mm2(clean, SLICE_SCALE_INV)
	if !slice_finite(area) || area <= 0 {
		return {}, false
	}
	// Only the returned contours touch the caller's allocator.
	sr.loops = make([][][2]f64, kept, allocator)
	if sr.loops == nil {
		return {}, false
	}
	written := 0
	for path in clean {
		if len(path) < 3 {
			continue
		}
		loop := make([][2]f64, len(path) + 1, allocator)
		if loop == nil {
			for prev in 0 ..< written {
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
		sr.loops[written] = loop
		written += 1
	}
	sr.z_mm = plane_origin[2]
	sr.area_mm2 = area
	sr.allocator = allocator
	return sr, true
}

slice_mesh_plane :: proc(
	m: ^mesh.Tri_Mesh,
	plane_origin, plane_normal: [3]f64,
	eps := 1e-6,
	allocator := context.allocator,
) -> (sr: Slice_Result, ok: bool) {
	return slice_mesh_plane_impl(m, plane_origin, plane_normal, eps, allocator, nil, nil, false, false)
}

slice_mesh_z :: proc(
	m: ^mesh.Tri_Mesh,
	z_mm: f64,
	eps := 1e-6,
	allocator := context.allocator,
) -> (sr: Slice_Result, ok: bool) {
	if !slice_finite(z_mm) {
		return {}, false
	}
	return slice_mesh_plane_impl(m, {0, 0, z_mm}, {0, 0, 1}, eps, allocator, nil, nil, true, false)
}

// Keep empty layers at their original heights. Destroy each entry before
// deleting the returned slice with the same allocator.
slice_stack_z :: proc(
	m: ^mesh.Tri_Mesh,
	layer_height_mm: f64,
	allocator := context.allocator,
) -> []Slice_Result {
	if m == nil || !slice_finite(layer_height_mm) || !(layer_height_mm > 0) {
		return nil
	}
	bottom := f64(m.bounds_min[2])
	top := f64(m.bounds_max[2])
	if !slice_finite(bottom) || !slice_finite(top) {
		return nil // A NaN/Inf bounding box must not invent a layer count.
	}
	height := top - bottom
	if !slice_finite(height) || !(height > 0) {
		return nil // An inverted or degenerate span yields no layers.
	}
	// Reject before allocating: a 1e-9 mm layer height over a 100 mm part would
	// otherwise ask for 1e11 layers and a multi-gigabyte Slice_Result array.
	ratio := height / layer_height_mm
	if !slice_finite(ratio) || ratio > f64(SLICE_MAX_LAYERS) + 0.5 {
		return nil
	}
	count := math.floor(ratio + 0.5)
	if !slice_finite(count) || !(count >= 1) || count > f64(SLICE_MAX_LAYERS) {
		return nil
	}
	n := int(count)
	if n <= 0 || n > SLICE_MAX_LAYERS {
		return nil
	}
	stack := make([]Slice_Result, n, allocator)
	if stack == nil {
		return nil
	}
	// Validate vertices and triangle indices once for the whole stack, and
	// reuse both the scratch arena and the vertex-distance buffer across layers.
	vcount := len(m.vx)
	mesh_valid := len(m.idx) > 0 && len(m.idx)%3 == 0 && len(m.vy) == vcount && len(m.vz) == vcount
	if mesh_valid {
		for i in 0 ..< vcount {
			if !slice_finite(f64(m.vx[i])) || !slice_finite(f64(m.vy[i])) || !slice_finite(f64(m.vz[i])) {
				mesh_valid = false
				break
			}
		}
	}
	if mesh_valid {
		for id in m.idx {
			if id >= u32(vcount) {
				mesh_valid = false
				break
			}
		}
	}
	if !mesh_valid {
		for k in 0 ..< len(stack) {
			stack[k].z_mm = bottom + (f64(k) + 0.5) * layer_height_mm
		}
		return stack
	}
	layer_arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&layer_arena)
	defer mem.dynamic_arena_destroy(&layer_arena)
	vdist_buf := make([]f64, vcount)
	defer delete(vdist_buf)
	if vcount > 0 && vdist_buf == nil {
		delete(stack, allocator)
		return nil
	}
	for k in 0 ..< len(stack) {
		mem.dynamic_arena_reset(&layer_arena)
		// Mid-plane cut, so every layer has material from both sides of it.
		z := bottom + (f64(k) + 0.5) * layer_height_mm
		layer, ok := slice_mesh_plane_impl(m, {0, 0, z}, {0, 0, 1}, 1e-6, allocator, &layer_arena, vdist_buf, true, true)
		if !ok {
			// Empty layers keep their height; a failed slice returns a zero
			// record, so slice_result_destroy stays a no-op on them.
			layer.z_mm = z
		}
		stack[k] = layer
	}
	return stack
}
