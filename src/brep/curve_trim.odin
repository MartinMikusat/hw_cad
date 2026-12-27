package brep

import "core:math"
import "core:mem"
import "hwcad:nurbs"
import poly "polygon:"

conformal_trim_stats :: struct {
	full_cells:    int,
	clipped_cells: int,
	skipped_cells: int,
	tris:          int,
}

// Translate each axis to zero before scaling. Independent positive scales
// preserve containment and give even the shorter span a full grid of precision.
CONFORMAL_TRIM_SPAN :: 1 << 20

// Upper bound on grid cells: protects the upfront grid allocations from a
// caller-requested nu * nv that would otherwise ask for multi-terabyte makes.
CONFORMAL_TRIM_MAX_CELLS :: 1 << 20

conformal_trim_grid :: struct {
	surf:       ^nurbs.Surface,
	origin:     [2]f64,
	step:       [2]f64,
	same_sense: bool,
	output:     [dynamic][3][3]f32,
	// Cached regular grid vertex samples indexed by j * (nu + 1) + i.
	nu, nv:     int,
	grid_pos:   [][3]f32,
	grid_nrm:   [][3]f64,
	grid_has_n: []bool,
}

conformal_trim_loop_bbox :: struct {
	lo, hi: poly.Point64,
}

// Adjacent clipped triangles in one clipped cell share most of their corners,
// so a tiny fixed-size per-cell cache removes the repeated surface evaluations
// with zero heap traffic. The linear scan stays cheaper than hashing at this cap.
CELL_VERT_CACHE_CAP :: 64

// Largest clipped ring that is fan-triangulated without `poly.triangulate`.
// Clipped NURBS boundary cells are 3- to 8-gons in practice, so this cap keeps
// the whole convex fan path stack-only (16 * 16 B) and leaves pathological
// clips to the general ear-clipping/Delaunay fallback.
CONFORMAL_TRIM_FAN_MAX :: 16

// Largest single ring that gets the pairwise self-intersection check before
// taking the no-boolean fast path. Bigger rings fall through to the sweep.
CONFORMAL_TRIM_SIMPLE_CHECK_MAX :: 256

// f32 -> f64 widening is exact, so the widened position needs no cache slot:
// it is rebuilt from `pos_f32` only where the negative-space cross product runs.
conformal_trim_cached_vert :: struct {
	pt:       poly.Point64,
	pos_f32:  [3]f32,
	norm:     [3]f64,
	has_norm: bool,
}

conformal_trim_vert_cache :: struct {
	verts: [CELL_VERT_CACHE_CAP]conformal_trim_cached_vert,
	count: int,
}

// The box axes and the segment normal are the three separating axes.
// If no edge touches the closed cell, all four corners share one location.
conformal_trim_cell :: proc(
	quad: [4]poly.Point64,
	region: poly.Paths64,
	bboxes: []conformal_trim_loop_bbox,
) -> poly.Location {
	lo, hi := quad[0], quad[2]
	// A loop that lies strictly inside the cell crosses no edge, so the scan
	// below cannot see it. Treat the cell as a boundary cell instead of silently
	// dropping a small interior island (or hole and the island it encloses).
	// A single-loop region (by far the common case) needs one test, not a loop.
	if len(region) == 1 && len(bboxes) == 1 {
		bb := bboxes[0]
		sane := bb.lo.x <= bb.hi.x && bb.lo.y <= bb.hi.y
		if sane {
			// Sole loop disjoint from the cell: it cannot cross any edge and
			// cannot contain the cell corner, so the cell is empty. One bbox
			// test replaces the whole edge scan below (the common far cell).
			if bb.hi.x < lo.x || bb.lo.x > hi.x || bb.hi.y < lo.y || bb.lo.y > hi.y {
				return .Outside
			}
			if bb.lo.x > lo.x && bb.hi.x < hi.x && bb.lo.y > lo.y && bb.hi.y < hi.y {
				return .On_Boundary
			}
		}
	} else {
		for bb in bboxes {
			if bb.lo.x > bb.hi.x || bb.lo.y > bb.hi.y {
				continue // inverted sentinel of an empty loop
			}
			if bb.lo.x > lo.x && bb.hi.x < hi.x && bb.lo.y > lo.y && bb.hi.y < hi.y {
				return .On_Boundary
			}
		}
	}
	inside := false
	for path, pi in region {
		bb := bboxes[pi]
		if bb.hi.x < lo.x || bb.lo.x > hi.x || bb.hi.y < lo.y || bb.lo.y > hi.y {
			continue
		}
		if len(path) == 0 {
			continue
		}
		// Hoisted wrap-around vertex: no modulo in the per-edge hot loop.
		a := path[len(path) - 1]
		for b in path {
			if max(a.x, b.x) >= lo.x && min(a.x, b.x) <= hi.x &&
			   max(a.y, b.y) >= lo.y && min(a.y, b.y) <= hi.y {
				low := poly.cross(a, b, lo)
				high := low
				for k in 1 ..< 4 {
					side := poly.cross(a, b, quad[k])
					low, high = min(low, side), max(high, side)
				}
				if low <= 0 && high >= 0 {
					return .On_Boundary
				}
			}
			a = b
		}
		if poly.point_location(lo, path) == .Inside {
			inside = !inside
		}
	}
	return .Inside if inside else .Outside
}

conformal_trim_emit_grid_tri :: proc(grid: ^conformal_trim_grid, i0, i1, i2: int) -> bool {
	p0 := grid.grid_pos[i0]
	p1 := grid.grid_pos[i1]
	p2 := grid.grid_pos[i2]
	// f32 -> f64 widening is exact, so the edge vectors can be formed straight
	// from the f32 samples: no `rounded` copy, and only the six components the
	// cross product actually needs get widened.
	ax := f64(p1[0]) - f64(p0[0])
	ay := f64(p1[1]) - f64(p0[1])
	az := f64(p1[2]) - f64(p0[2])
	bx := f64(p2[0]) - f64(p0[0])
	by := f64(p2[1]) - f64(p0[1])
	bz := f64(p2[2]) - f64(p0[2])
	nx := ay * bz - az * by
	ny := az * bx - ax * bz
	nz := ax * by - ay * bx
	if nx == 0 && ny == 0 && nz == 0 {
		return true
	}
	tri := [3][3]f32{p0, p1, p2}
	ref_n: [3]f64
	has_ref := false
	if grid.grid_has_n[i0] || grid.grid_has_n[i1] || grid.grid_has_n[i2] {
		if grid.grid_has_n[i0] { ref_n += grid.grid_nrm[i0] }
		if grid.grid_has_n[i1] { ref_n += grid.grid_nrm[i1] }
		if grid.grid_has_n[i2] { ref_n += grid.grid_nrm[i2] }
		has_ref = ref_n[0] != 0 || ref_n[1] != 0 || ref_n[2] != 0
	}
	reversed := has_ref && nx * ref_n[0] + ny * ref_n[1] + nz * ref_n[2] < 0
	if reversed == grid.same_sense {
		tri[1], tri[2] = tri[2], tri[1]
	}
	append(&grid.output, tri)
	return true
}

// `cache` is shared by every triangle of one clipped cell (reset per cell) and
// holds the surface samples of the corners already evaluated in that cell.
// The surface was validated by `nurbs.validate_tess_grid` in
// `conformal_trim_tessellate_nurbs`, so the unchecked evaluator is safe here.
conformal_trim_emit :: proc(
	grid: ^conformal_trim_grid,
	points: [3]poly.Point64,
	cache: ^conformal_trim_vert_cache,
) -> bool {
	if poly.cross(points[0], points[1], points[2]) == 0 {
		return true
	}
	tri: [3][3]f32
	// Sum of the corner normals replaces the redundant centroid evaluation.
	ref_n: [3]f64
	has_ref := false
	origin := grid.origin
	step := grid.step
	for p, i in points {
		hit := -1
		// `&c` scans the entries in place instead of copying a 64 B entry per test.
		for &c, ci in cache.verts[:cache.count] {
			if c.pt == p {
				hit = ci
				break
			}
		}
		if hit >= 0 {
			cached := &cache.verts[hit]
			tri[i] = cached.pos_f32
			if cached.has_norm {
				ref_n += cached.norm
				has_ref = true
			}
			continue
		}
		// `origin + {x, y} * step` unrolled: one conversion and one multiply per
		// axis, no temporary vector to build and no indexing on the hot path.
		u := origin[0] + f64(p.x) * step[0]
		v := origin[1] + f64(p.y) * step[1]
		sample, err := nurbs.surface_eval_sample_unchecked(grid.surf, u, v)
		if err != .None {
			return false
		}
		pt := f32_pt(sample.pos)
		for x in pt {
			if math.is_nan(x) || math.is_inf(x, 0) {
				return false
			}
		}
		tri[i] = pt
		if sample.has_norm {
			ref_n += sample.normal
			has_ref = true
		}
		if cache.count < CELL_VERT_CACHE_CAP {
			cache.verts[cache.count] = conformal_trim_cached_vert{
				pt       = p,
				pos_f32  = pt,
				norm     = sample.normal,
				has_norm = sample.has_norm,
			}
			cache.count += 1
		}
	}
	// Check the actual output precision, including collapse during f32 conversion.
	ax := f64(tri[1][0]) - f64(tri[0][0])
	ay := f64(tri[1][1]) - f64(tri[0][1])
	az := f64(tri[1][2]) - f64(tri[0][2])
	bx := f64(tri[2][0]) - f64(tri[0][0])
	by := f64(tri[2][1]) - f64(tri[0][1])
	bz := f64(tri[2][2]) - f64(tri[0][2])
	nx := ay * bz - az * by
	ny := az * bx - ax * bz
	nz := ax * by - ay * bx
	if nx == 0 && ny == 0 && nz == 0 {
		return true
	}
	// Poles and singular regions expose no corner normal; only that rare
	// fallback pays for the centroid evaluation.
	if !has_ref {
		center: [2]f64
		for p in points {
			center[0] += (origin[0] + f64(p.x) * step[0]) / 3.0
			center[1] += (origin[1] + f64(p.y) * step[1]) / 3.0
		}
		ref, err := nurbs.surface_eval_sample_unchecked(grid.surf, center[0], center[1])
		if err != .None {
			return false
		}
		if ref.has_norm {
			ref_n = ref.normal
			has_ref = true
		}
	}
	// Both CDT and the regular grid use positive UV winding at singularities.
	reversed := has_ref && nx * ref_n[0] + ny * ref_n[1] + nz * ref_n[2] < 0
	if reversed == grid.same_sense {
		tri[1], tri[2] = tri[2], tri[1]
	}
	append(&grid.output, tri)
	return true
}

// A single even-odd ring is already normalized when it has three distinct
// vertices and nonzero doubled signed area; the sign is its orientation.
conformal_trim_ring_doubled_area :: proc(ring: poly.Path64) -> (area: i64, ok: bool) {
	if len(ring) < 3 {
		return 0, false
	}
	unique_count := 0
	for p, i in ring {
		unique := true
		for q in ring[:i] {
			if q == p {
				unique = false
				break
			}
		}
		if unique {
			unique_count += 1
			if unique_count >= 3 {
				break
			}
		}
	}
	if unique_count < 3 {
		return 0, false
	}
	for a, i in ring {
		b := ring[(i + 1) % len(ring)]
		area += a.x * b.y - b.x * a.y
	}
	return area, area != 0
}

// A single even-odd ring is only safe to copy verbatim when it does not cross
// itself; otherwise the boolean sweep has to split it into simple loops. The
// pairwise check is bounded so pathological rings just take the sweep path.
conformal_trim_ring_is_simple :: proc(ring: poly.Path64) -> bool {
	n := len(ring)
	if n < 3 || n > CONFORMAL_TRIM_SIMPLE_CHECK_MAX {
		return false
	}
	for i in 0 ..< n {
		a := poly.Segment64{ring[i], ring[(i + 1) % n]}
		for j in i + 1 ..< n {
			if j == i + 1 || (i == 0 && j == n - 1) {
				continue // adjacent edges share an endpoint by construction
			}
			b := poly.Segment64{ring[j], ring[(j + 1) % n]}
			if poly.segments_intersection(a, b).kind != .None {
				return false
			}
		}
	}
	return true
}

// A simple ring is convex exactly when every consecutive cross product keeps
// one strict sign; a zero product means a collinear (or duplicated) run, which
// also rules out the fan because the fan triangle would be degenerate there.
// Strict convexity makes the `(0, i, i + 1)` fan cover exactly the interior, so
// no ear clipping or CDT is needed on the clipped-cell hot path.
conformal_trim_ring_strictly_convex :: proc(ring: poly.Path64) -> bool {
	n := len(ring)
	if n < 3 || n > CONFORMAL_TRIM_FAN_MAX {
		return false
	}
	pos, neg: bool
	for i in 0 ..< n {
		c := poly.cross(ring[i], ring[(i + 1) % n], ring[(i + 2) % n])
		if c == 0 {
			return false
		}
		if c > 0 {
			pos = true
		} else {
			neg = true
		}
		if pos && neg {
			return false
		}
	}
	return true
}

// The caller owns the returned slice. The normalized rings and per-cell
// polygons live only for this call, including when a later cell fails.
conformal_trim_tessellate_nurbs :: proc(
	surf: ^nurbs.Surface,
	loops: [][][2]f64,
	nu, nv: int,
	same_sense := true,
	allocator := context.allocator,
) -> (tris: [][3][3]f32, stats: conformal_trim_stats, ok: bool) {
	if surf == nil || len(loops) == 0 || nu < 1 || nv < 1 ||
	   nu > CONFORMAL_TRIM_SPAN || nv > CONFORMAL_TRIM_SPAN {
		return nil, {}, false
	}
	if u64(nu) * u64(nv) > CONFORMAL_TRIM_MAX_CELLS {
		return nil, {}, false
	}
	// One validation up front (knots finite/monotone, degrees, control points and
	// weights sane) makes every later `surface_eval_sample_unchecked` in this
	// function safe: the grid cells and clipped vertices share exactly the same
	// surface data, only their (u, v) differ.
	if nurbs.validate_tess_grid(surf, nu, nv) != .None {
		return nil, {}, false
	}
	lo, hi: [2]f64
	for loop, li in loops {
		if len(loop) < 3 {
			return nil, {}, false
		}
		if li == 0 {
			lo, hi = loop[0], loop[0]
		}
		for p in loop {
			for x, axis in p {
				if math.is_nan(x) || math.is_inf(x, 0) {
					return nil, {}, false
				}
				lo[axis], hi[axis] = min(lo[axis], x), max(hi[axis], x)
			}
		}
	}
	span := hi - lo
	step := span / f64(CONFORMAL_TRIM_SPAN)
	for x in step {
		if x <= 0 || math.is_inf(x, 0) {
			return nil, {}, false
		}
	}
	temp := context.temp_allocator
	paths := make(poly.Paths64, len(loops), temp)
	defer poly.destroy_paths(paths, temp)
	for loop, li in loops {
		paths[li] = make(poly.Path64, len(loop), temp)
		for uv, i in loop {
			p := (uv - lo) / span * f64(CONFORMAL_TRIM_SPAN)
			paths[li][i] = {i64(math.round(p[0])), i64(math.round(p[1]))}
		}
	}
	// A lone ring needs no boolean sweep at all: copy it out (oriented like the
	// boolean output would be) when it is already a valid normalized region.
	region: poly.Paths64
	normalized := false
	if len(paths) == 1 {
		ring := make(poly.Path64, len(paths[0]), temp)
		rn := 0
		for p in paths[0] {
			if rn > 0 && ring[rn - 1] == p {
				continue // rounded duplicates would be zero-length edges
			}
			ring[rn] = p
			rn += 1
		}
		if rn > 1 && ring[rn - 1] == ring[0] {
			rn -= 1
		}
		if area, ring_ok := conformal_trim_ring_doubled_area(ring[:rn]); ring_ok && conformal_trim_ring_is_simple(ring[:rn]) {
			if area < 0 {
				for k in 0 ..< rn / 2 {
					ring[k], ring[rn - 1 - k] = ring[rn - 1 - k], ring[k]
				}
			}
			region = make(poly.Paths64, 1, temp)
			region[0] = ring[:rn]
			normalized = true
		} else {
			delete(ring, temp)
		}
	}
	if !normalized {
		region, normalized = poly.boolean(.Union, .Even_Odd, paths, nil, temp)
	}
	defer poly.destroy_paths(region, temp)
	if !normalized || len(region) == 0 {
		return nil, {}, false
	}
	// Precompute region loop bboxes to skip disjoint loops per cell.
	bboxes := make([]conformal_trim_loop_bbox, len(region), temp)
	defer delete(bboxes, temp)
	for path, pi in region {
		// Inverted sentinel keeps an empty path out of every overlap test.
		b := conformal_trim_loop_bbox{lo = {max(i64), max(i64)}, hi = {min(i64), min(i64)}}
		for p in path {
			b.lo.x = min(b.lo.x, p.x)
			b.lo.y = min(b.lo.y, p.y)
			b.hi.x = max(b.hi.x, p.x)
			b.hi.y = max(b.hi.y, p.y)
		}
		bboxes[pi] = b
	}

	cols := nu + 1
	rows := nv + 1
	grid_count := cols * rows
	grid_valid := make([]bool, grid_count, temp)
	defer delete(grid_valid, temp)
	cap_hint := nu * nv * 2 + 4 * (nu + nv)
	grid := conformal_trim_grid{
		surf = surf, origin = lo, step = step, same_sense = same_sense,
		output     = make([dynamic][3][3]f32, 0, cap_hint, temp),
		nu         = nu,
		nv         = nv,
		grid_pos   = make([][3]f32, grid_count, temp),
		grid_nrm   = make([][3]f64, grid_count, temp),
		grid_has_n = make([]bool, grid_count, temp),
	}
	defer delete(grid.output)
	defer delete(grid.grid_pos, temp)
	defer delete(grid.grid_nrm, temp)
	defer delete(grid.grid_has_n, temp)

	ensure_grid_vertex :: proc(g: ^conformal_trim_grid, valid: []bool, i, j: int, u, v: f64) -> bool {
		idx := j * (g.nu + 1) + i
		if valid[idx] { return true }
		sample, err := nurbs.surface_eval_sample_unchecked(g.surf, u, v)
		if err != .None { return false }
		pt := f32_pt(sample.pos)
		for x in pt {
			if math.is_nan(x) || math.is_inf(x, 0) { return false }
		}
		g.grid_pos[idx] = pt
		g.grid_nrm[idx] = sample.normal
		g.grid_has_n[idx] = sample.has_norm
		valid[idx] = true
		return true
	}

	// Precompute grid coordinate ticks once (avoids repeating integer division per cell).
	xs := make([]i64, cols, temp)
	defer delete(xs, temp)
	ys := make([]i64, rows, temp)
	defer delete(ys, temp)
	for i in 0 ..= nu { xs[i] = (i64(i) * CONFORMAL_TRIM_SPAN + i64(nu / 2)) / i64(nu) }
	for j in 0 ..= nv { ys[j] = (i64(j) * CONFORMAL_TRIM_SPAN + i64(nv / 2)) / i64(nv) }
	xs[nu] = CONFORMAL_TRIM_SPAN
	ys[nv] = CONFORMAL_TRIM_SPAN

	// One reused container for the per-cell overlapping loops. Boundary cells
	// previously allocated and freed a fresh `poly.Paths64` each, which is
	// thousands of make/delete pairs per face for a few pointer slots.
	near_buf := make(poly.Paths64, len(region), temp)
	defer delete(near_buf, temp)

	// Boundary-cell clip/triangulate scratch lives in one reusable arena so peak
	// dead temporaries are released per cell instead of accumulating on `temp`.
	cell_cache: conformal_trim_vert_cache
	cell_arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&cell_arena)
	defer mem.dynamic_arena_destroy(&cell_arena)
	cell_scratch := mem.dynamic_arena_allocator(&cell_arena)

	for j in 0..<nv {
		y0, y1 := ys[j], ys[j + 1]
		// Row-constant v coordinates: hoisted out of the inner `i` loop.
		uy0 := lo[1] + f64(y0) * step[1]
		uy1 := lo[1] + f64(y1) * step[1]
		for i in 0..<nu {
			x0, x1 := xs[i], xs[i + 1]
			quad := [4]poly.Point64{{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}
			switch conformal_trim_cell(quad, region, bboxes) {
			case .Outside:
				stats.skipped_cells += 1
			case .Inside:
				ux0 := lo[0] + f64(x0) * step[0]
				ux1 := lo[0] + f64(x1) * step[0]
				i00 := j * cols + i
				i10 := i00 + 1
				i01 := i00 + cols
				i11 := i01 + 1
				if !ensure_grid_vertex(&grid, grid_valid, i, j, ux0, uy0) ||
				   !ensure_grid_vertex(&grid, grid_valid, i + 1, j, ux1, uy0) ||
				   !ensure_grid_vertex(&grid, grid_valid, i + 1, j + 1, ux1, uy1) ||
				   !ensure_grid_vertex(&grid, grid_valid, i, j + 1, ux0, uy1) ||
				   !conformal_trim_emit_grid_tri(&grid, i00, i10, i11) ||
				   !conformal_trim_emit_grid_tri(&grid, i00, i11, i01) {
					return nil, {}, false
				}
				stats.full_cells += 1
			case .On_Boundary:
				// Only loops overlapping this cell matter to the clip; passing the
				// whole region would make every boundary cell scan all loops.
				cell_cache.count = 0
				nn := 0
				if len(region) == 1 {
					// Single-loop region: one hoisted bbox test instead of a scan.
					bb := bboxes[0]
					if !(bb.hi.x < x0 || bb.lo.x > x1 || bb.hi.y < y0 || bb.lo.y > y1) {
						near_buf[0] = region[0]
						nn = 1
					}
				} else {
					for path, pi in region {
						bb := bboxes[pi]
						if bb.hi.x < x0 || bb.lo.x > x1 || bb.hi.y < y0 || bb.lo.y > y1 {
							continue
						}
						near_buf[nn] = path
						nn += 1
					}
				}
				near := near_buf[:nn]
				// rect_clip clips individual loops independently (no even-odd hole subtraction),
				// so use the fast rect_clip path when the face has a single outer loop and fall
				// back to boolean(.Intersection) on the overlapping loops when holes are present.
				cut: poly.Paths64
				clipped: bool
				if len(region) == 1 {
					cut, clipped = poly.rect_clip(poly.BBox{min_x = x0, min_y = y0, max_x = x1, max_y = y1}, near, cell_scratch)
				} else {
					cell := [1]poly.Path64{quad[:]}
					cut, clipped = poly.boolean(.Intersection, .Even_Odd, cell[:], near, cell_scratch)
				}
				if !clipped {
					mem.dynamic_arena_reset(&cell_arena)
					return nil, {}, false
				}
				if len(cut) == 0 {
					mem.dynamic_arena_reset(&cell_arena)
					stats.skipped_cells += 1
					continue
				}
				// A clipped cell is nearly always a single small convex ring. Fan
				// triangulating it inline skips `poly.triangulate` (scratch arena
				// create/destroy, ear-clipping, active-list memmoves) entirely.
				if len(cut) == 1 {
					cring := cut[0]
					// A degenerate ring is an empty cell, not a face failure. Check
					// both the raw clip and the branch before spending work on it.
					if _, ring_ok := conformal_trim_ring_doubled_area(cring); !ring_ok {
						mem.dynamic_arena_reset(&cell_arena)
						stats.skipped_cells += 1
						continue
					}
					if len(cring) <= CONFORMAL_TRIM_FAN_MAX {
						// Clipping on a cell edge repeats points; a duplicate would
						// make a degenerate fan triangle and a zero cross product.
						fan: [CONFORMAL_TRIM_FAN_MAX]poly.Point64
						fn_n := 0
						for p in cring {
							if fn_n > 0 && fan[fn_n - 1] == p {
								continue
							}
							fan[fn_n] = p
							fn_n += 1
						}
						if fn_n > 1 && fan[fn_n - 1] == fan[0] {
							fn_n -= 1 // closing duplicate
						}
						if fn_n >= 3 && conformal_trim_ring_strictly_convex(fan[:fn_n]) {
							fan_ok := true
							for k in 1 ..< fn_n - 1 {
								if !conformal_trim_emit(&grid, {fan[0], fan[k], fan[k + 1]}, &cell_cache) {
									fan_ok = false
									break
								}
							}
							mem.dynamic_arena_reset(&cell_arena)
							if !fan_ok {
								return nil, {}, false
							}
							stats.clipped_cells += 1
							continue
						}
					}
				}
				// Ear clipping is far cheaper than Delaunay on tiny clips.
				max_len := 0
				for path in cut {
					if len(path) > max_len {
						max_len = len(path)
					}
				}
				faces, triangulated := poly.triangulate(cut, cell_scratch, max_len > 4)
				if !triangulated || len(faces) == 0 {
					// A zero-area sliver can defeat triangulation; skip the empty
					// cell instead of discarding the whole face.
					degenerate := true
					for path in cut {
						if _, ring_ok := conformal_trim_ring_doubled_area(path); ring_ok {
							degenerate = false
							break
						}
					}
					mem.dynamic_arena_reset(&cell_arena)
					if degenerate {
						stats.skipped_cells += 1
						continue
					}
					return nil, {}, false
				}
				emit_ok := true
				for face in faces {
					if len(face) != 3 || !conformal_trim_emit(&grid, {face[0], face[1], face[2]}, &cell_cache) {
						emit_ok = false
						break
					}
				}
				mem.dynamic_arena_reset(&cell_arena)
				if !emit_ok {
					return nil, {}, false
				}
				stats.clipped_cells += 1
			}
		}
	}
	stats.tris = len(grid.output)
	if stats.tris == 0 {
		return nil, {}, false
	}
	tris = make([][3][3]f32, stats.tris, allocator)
	copy(tris, grid.output[:])
	return tris, stats, true
}
