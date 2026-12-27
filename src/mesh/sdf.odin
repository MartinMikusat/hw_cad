package mesh

import "core:math"

// Role: Exact nearest-surface queries and sampled symmetric surface deviation.
// Wiring: Query a BVH built for the supplied mesh. Closed meshes support Z parity.

sdf_dot :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

sdf_cross :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return {
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

sdf_segment :: proc(p, a, b: [3]f64) -> [3]f64 {
	edge := b - a
	length_sq := sdf_dot(edge, edge)
	if length_sq == 0 {
		return a
	}
	return a + edge * clamp(sdf_dot(p - a, edge) / length_sq, 0.0, 1.0)
}

point_to_triangle_closest :: proc(p, a, b, c: [3]f64) -> (closest: [3]f64, dist_sq: f64) {
	ab, ac := b - a, c - a
	n := sdf_cross(ab, ac)
	n2 := sdf_dot(n, n)
	// Relative sliver guard: `n2 == 0` only catches exactly degenerate triangles,
	// but needle/sliver triangles produce a tiny non-zero normal where the plane
	// projection is ill-conditioned. Comparing against the edge lengths falls
	// through to the exact segment-union distance for those.
	if !(n2 > 1e-24 * sdf_dot(ab, ab) * sdf_dot(ac, ac)) {
		// The union of the segments also covers repeated vertices and singletons.
		closest = sdf_segment(p, a, b)
		dist_sq = sdf_dot(p - closest, p - closest)
		for q in ([2][3]f64{sdf_segment(p, b, c), sdf_segment(p, c, a)}) {
			d2 := sdf_dot(p - q, p - q)
			if d2 < dist_sq {
				closest, dist_sq = q, d2
			}
		}
		return
	}

	// Ericson's seven Voronoi regions. Evaluate the signed subareas with
	// cross products to avoid subtracting nearly equal products of dot products.
	ap, bp, cp := p - a, p - b, p - c
	bc := c - b
	switch {
	case sdf_dot(ab, ap) <= 0 && sdf_dot(ac, ap) <= 0:
		closest = a
	case sdf_dot(ab, bp) >= 0 && sdf_dot(bc, bp) <= 0:
		closest = b
	case sdf_dot(ac, cp) >= 0 && sdf_dot(bc, cp) >= 0:
		closest = c
	case sdf_dot(n, sdf_cross(ab, ap)) <= 0 && sdf_dot(ab, ap) >= 0 && sdf_dot(ab, bp) <= 0:
		closest = sdf_segment(p, a, b)
	case sdf_dot(n, sdf_cross(ap, ac)) <= 0 && sdf_dot(ac, ap) >= 0 && sdf_dot(ac, cp) <= 0:
		closest = sdf_segment(p, a, c)
	case sdf_dot(n, sdf_cross(bc, bp)) <= 0 && sdf_dot(bc, bp) >= 0 && sdf_dot(bc, cp) <= 0:
		closest = sdf_segment(p, b, c)
	case:
		closest = p - n * (sdf_dot(ap, n) / n2)
	}
	delta := p - closest
	return closest, sdf_dot(delta, delta)
}

sdf_finite3 :: #force_inline proc(p: [3]f64) -> bool {
	for x in p {
		if math.is_nan(x) || math.is_inf(x, 0) {
			return false
		}
	}
	return true
}

// O(1) header checks (shapes, spans, allocator). Single-query entry points use
// this plus the checked traversal; bulk queries use sdf_deep_valid once.
sdf_valid :: proc(m: ^Tri_Mesh, b: ^BVH) -> bool {
	if m == nil || b == nil {
		return false
	}
	return m.tri_count > 0 && len(m.idx) == 3 * m.tri_count &&
	       len(m.vx) > 0 && len(m.vy) == len(m.vx) && len(m.vz) == len(m.vx) &&
	       b.nodes_used > 0 && int(b.nodes_used) <= len(b.nodes) && len(b.tri_indices) == m.tri_count
}

// One-time payload validation: every triangle index is < tri_count, every vertex
// index is < len(vx), and every node either points at a forward interior child
// pair or at an in-range leaf span inside tri_indices. After this passes the
// inner traversal loops can run unchecked, which removes per-triangle checks
// from the hot path instead of paying them per query.
sdf_deep_valid :: proc(m: ^Tri_Mesh, b: ^BVH) -> bool {
	if !sdf_valid(m, b) {
		return false
	}
	vertex_count := len(m.vx)
	tri_count := m.tri_count
	for id in b.tri_indices {
		if int(id) >= tri_count {
			return false
		}
	}
	for i in 0 ..< tri_count {
		for k in 0 ..< 3 {
			if int(m.idx[3 * i + k]) >= vertex_count {
				return false
			}
		}
	}
	index_count := u64(len(b.tri_indices))
	for i in 0 ..< int(b.nodes_used) {
		node := &b.nodes[i]
		if node.tri_count == 0 {
			// Interior: children must be forward-allocated so traversal terminates.
			if node.left_first <= u32(i) || u64(node.left_first) + 1 >= u64(b.nodes_used) {
				return false
			}
		} else if u64(node.left_first) + u64(node.tri_count) > index_count {
			return false
		}
	}
	return true
}

sdf_vertex :: #force_inline proc(m: ^Tri_Mesh, i: int) -> [3]f64 {
	return {f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
}

sdf_box_dist_sq :: #force_inline proc(node: ^BVH_Node, p: [3]f64) -> f64 {
	sum: f64
	for x, k in p {
		d := x - clamp(x, f64(node.bmin[k]), f64(node.bmax[k]))
		sum += d * d
	}
	return sum
}

// Keep centroids and distance bounds in double precision throughout traversal.
SDF_Entry :: struct {
	index: u32,
	bound: f64,
}

// Traversal core. `validate` adds per-triangle index validation for callers that
// cannot afford a one-time sdf_deep_valid pass; bulk callers pass false after
// validating the payload once, so the index compares leave the inner loop.
sdf_nearest_impl :: proc(
	m: ^Tri_Mesh,
	b: ^BVH,
	p: [3]f64,
	validate: bool,
) -> (
	point: [3]f64,
	best: f64,
	tri: u32,
	found: bool,
) {
	stack: [BVH_MAX_STACK]SDF_Entry
	stack[0] = {0, sdf_box_dist_sq(&b.nodes[0], p)}
	top := 1
	best = math.F64_MAX
	best_tri := ~u32(0)
	for top > 0 {
		top -= 1
		entry := stack[top]
		if entry.bound >= best {
			continue
		}
		node := &b.nodes[entry.index]
		if node.tri_count == 0 {
			left := node.left_first
			if left <= entry.index || left + 1 >= b.nodes_used {
				continue // malformed interior link: skip it, keep the best hit
			}
			near := SDF_Entry{left, sdf_box_dist_sq(&b.nodes[left], p)}
			far := SDF_Entry{left + 1, sdf_box_dist_sq(&b.nodes[left + 1], p)}
			if far.bound < near.bound {
				near, far = far, near
			}
			// Only the entries actually pushed need stack room. On exhaustion we
			// stop descending and return the best hit found so far rather than
			// discarding a valid answer.
			if far.bound < best {
				if top >= BVH_MAX_STACK - 1 {
					break
				}
				stack[top] = far
				top += 1
			}
			if near.bound < best {
				if top >= BVH_MAX_STACK {
					break
				}
				stack[top] = near
				top += 1
			}
			continue
		}
		start := int(node.left_first)
		end := start + int(node.tri_count)
		if end > len(b.tri_indices) {
			continue
		}
		for id in b.tri_indices[start:end] {
			if validate && int(id) >= m.tri_count {
				return {}, 0, 0, false
			}
			v: [3][3]f64
			for k in 0 ..< 3 {
				index := int(m.idx[3 * int(id) + k])
				if validate && index >= len(m.vx) {
					return {}, 0, 0, false
				}
				v[k] = sdf_vertex(m, index)
			}
			q, d2 := point_to_triangle_closest(p, v[0], v[1], v[2])
			// Deterministic tie-break: equal distances resolve to the lower triangle id.
			if d2 < best || (d2 == best && (!found || id < best_tri)) {
				point, best, tri, found = q, d2, id, true
				best_tri = id
			}
		}
	}
	return
}

// Unchecked: caller must have run sdf_deep_valid (or sdf_valid + trusted data).
sdf_nearest_unchecked :: proc(
	m: ^Tri_Mesh,
	b: ^BVH,
	p: [3]f64,
) -> (
	point: [3]f64,
	best: f64,
	tri: u32,
	found: bool,
) {
	return sdf_nearest_impl(m, b, p, false)
}

sdf_nearest :: proc(m: ^Tri_Mesh, b: ^BVH, p: [3]f64) -> (point: [3]f64, best: f64, tri: u32, found: bool) {
	if !sdf_valid(m, b) || !sdf_finite3(p) {
		return {}, 0, 0, false
	}
	return sdf_nearest_impl(m, b, p, true)
}

bvh_closest_point :: proc(m: ^Tri_Mesh, b: ^BVH, p: [3]f32) -> (closest: [3]f32, dist: f32, tri_idx: u32, ok: bool) {
	if !sdf_valid(m, b) {
		return {}, 0, 0, false
	}
	pq := [3]f64{f64(p[0]), f64(p[1]), f64(p[2])}
	// A NaN/Inf query poisons every box test, so reject it immediately.
	if !sdf_finite3(pq) {
		return {}, 0, 0, false
	}
	q, d2, id, found := sdf_nearest_impl(m, b, pq, true)
	if !found {
		return {}, 0, 0, false
	}
	return {f32(q[0]), f32(q[1]), f32(q[2])}, f32(math.sqrt(d2)), id, true
}

bvh_signed_distance :: proc(m: ^Tri_Mesh, b: ^BVH, p: [3]f32) -> (sd: f32, ok: bool) {
	// Validate the payload once here; the traversal and column loops below then
	// run without per-index checks.
	if !sdf_deep_valid(m, b) {
		return 0, false
	}
	pq := [3]f64{f64(p[0]), f64(p[1]), f64(p[2])}
	if !sdf_finite3(pq) {
		return 0, false
	}
	_, d2, _, found := sdf_nearest_unchecked(m, b, pq)
	if !found {
		return 0, false
	}
	d := f32(math.sqrt(d2))
	if d == 0 {
		return 0, true
	}
	// Scratch lives in the temp allocator: no per-query heap churn.
	hits := make([dynamic]f64, 0, 16, context.temp_allocator)
	defer delete(hits)
	voxel_column_hits(m, b, pq[0], pq[1], &hits)
	// Odd parity means the column crossed an open crack or a sliver edge, so the
	// inside/outside signal is unreliable: report the unsigned distance instead
	// of a bogus zero.
	if len(hits) % 2 != 0 {
		return d, false
	}
	for z, i in hits {
		if z > pq[2] {
			return i % 2 == 1 ? -d : d, true
		}
	}
	return d, true
}

Hausdorff_Report :: struct {
	max_dist_mm:  f64,
	rms_dist_mm:  f64,
	mean_dist_mm: f64,
	samples:      int,
	a_to_b_max:   f64,
	b_to_a_max:   f64,
}

sdf_gcd :: proc(a, b: int) -> int {
	x, y := a, b
	for y != 0 {
		x, y = y, x % y
	}
	return x
}

// Deterministic coprime stride. A plain `i * n / k` ramp aliases on
// grid-structured meshes (every sampled row lands on the same columns), so walk
// the domain by a step coprime to the element count: bijective, reproducible,
// and no RNG involved.
sdf_coprime_stride :: proc(n: int) -> int {
	if n <= 2 {
		return 1
	}
	s := int(f64(n) * 0.6180339887498949) // golden-ratio low-discrepancy start
	if s <= 0 {
		s = 1
	}
	if s % 2 == 0 {
		s += 1
	}
	for s < n && sdf_gcd(s, n) != 1 {
		s += 2
	}
	if s >= n || sdf_gcd(s, n) != 1 {
		s = 1
	}
	return s
}

// Sample vertices first, then spread the remaining budget over triangle centers.
// The maximum bounds the sampled distances only, not the continuous surfaces.
mesh_hausdorff_deviation :: proc(
	a: ^Tri_Mesh,
	ba: ^BVH,
	b: ^Tri_Mesh,
	bb: ^BVH,
	max_samples := 2048,
) -> (rep: Hausdorff_Report, ok: bool) {
	// One deep pass per mesh keeps the sampling loop free of index checks.
	if max_samples <= 0 || !sdf_deep_valid(a, ba) || !sdf_deep_valid(b, bb) {
		return {}, false
	}
	sum, sum_sq: f64
	peaks: [2]f64
	src, dst, tree := a, b, bb
	for direction in 0 ..< 2 {
		// Split the sample budget so face centers are never starved when len(vx) >= max_samples.
		v_budget := (max_samples + 1) / 2
		nv := min(len(src.vx), v_budget)
		nc := min(src.tri_count, max_samples - nv)
		if nc < max_samples - nv {
			nv = min(len(src.vx), max_samples - nc)
		}
		stride_v := sdf_coprime_stride(len(src.vx))
		stride_c := sdf_coprime_stride(src.tri_count)
		for i in 0 ..< nv + nc {
			p: [3]f64
			if i < nv {
				p = sdf_vertex(src, (i * stride_v) % len(src.vx))
			} else {
				face := ((i - nv) * stride_c) % src.tri_count
				for k in 0 ..< 3 {
					index := int(src.idx[3 * face + k])
					if index >= len(src.vx) {
						return {}, false
					}
					p += sdf_vertex(src, index)
				}
				p /= 3.0
			}
			_, d2, _, found := sdf_nearest_unchecked(dst, tree, p)
			if !found {
				return {}, false
			}
			d := math.sqrt(d2)
			peaks[direction] = max(peaks[direction], d)
			sum += d
			sum_sq += d2
			rep.samples += 1
		}
		src, dst, tree = b, a, ba
	}
	rep.a_to_b_max, rep.b_to_a_max = peaks[0], peaks[1]
	rep.max_dist_mm = max(peaks[0], peaks[1])
	rep.mean_dist_mm = sum / f64(rep.samples)
	rep.rms_dist_mm = math.sqrt(sum_sq / f64(rep.samples))
	return rep, true
}
