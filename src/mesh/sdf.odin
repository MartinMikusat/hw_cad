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
	if n2 == 0 {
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

sdf_valid :: proc(m: ^Tri_Mesh, b: ^BVH) -> bool {
	return m != nil && b != nil && m.tri_count > 0 && len(m.idx) == 3 * m.tri_count &&
	       len(m.vx) > 0 && len(m.vy) == len(m.vx) && len(m.vz) == len(m.vx) &&
	       b.nodes_used > 0 && int(b.nodes_used) <= len(b.nodes) && len(b.tri_indices) == m.tri_count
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
sdf_nearest :: proc(m: ^Tri_Mesh, b: ^BVH, p: [3]f64) -> (point: [3]f64, best: f64, tri: u32, found: bool) {
	Entry :: struct {
		index: u32,
		bound: f64,
	}
	stack: [BVH_MAX_STACK]Entry
	stack[0] = {0, sdf_box_dist_sq(&b.nodes[0], p)}
	top := 1
	best = math.F64_MAX
	for top > 0 {
		top -= 1
		entry := stack[top]
		if entry.bound >= best {
			continue
		}
		node := &b.nodes[entry.index]
		if node.tri_count == 0 {
			left := node.left_first
			if left <= entry.index || left + 1 >= b.nodes_used || top + 2 > BVH_MAX_STACK {
				return {}, 0, 0, false
			}
			near := Entry{left, sdf_box_dist_sq(&b.nodes[left], p)}
			far := Entry{left + 1, sdf_box_dist_sq(&b.nodes[left + 1], p)}
			if far.bound < near.bound {
				near, far = far, near
			}
			if far.bound < best {
				stack[top] = far
				top += 1
			}
			if near.bound < best {
				stack[top] = near
				top += 1
			}
			continue
		}
		start := int(node.left_first)
		end := start + int(node.tri_count)
		if end > len(b.tri_indices) {
			return {}, 0, 0, false
		}
		for id in b.tri_indices[start:end] {
			if int(id) >= m.tri_count {
				return {}, 0, 0, false
			}
			v: [3][3]f64
			for k in 0 ..< 3 {
				i := int(m.idx[3 * int(id) + k])
				if i >= len(m.vx) {
					return {}, 0, 0, false
				}
				v[k] = sdf_vertex(m, i)
			}
			q, d2 := point_to_triangle_closest(p, v[0], v[1], v[2])
			if d2 < best {
				point, best, tri, found = q, d2, id, true
			}
		}
	}
	return
}

bvh_closest_point :: proc(m: ^Tri_Mesh, b: ^BVH, p: [3]f32) -> (closest: [3]f32, dist: f32, tri_idx: u32, ok: bool) {
	if !sdf_valid(m, b) {
		return {}, 0, 0, false
	}
	q, d2, id, found := sdf_nearest(m, b, {f64(p[0]), f64(p[1]), f64(p[2])})
	if !found {
		return {}, 0, 0, false
	}
	return {f32(q[0]), f32(q[1]), f32(q[2])}, f32(math.sqrt(d2)), id, true
}

bvh_signed_distance :: proc(m: ^Tri_Mesh, b: ^BVH, p: [3]f32) -> (sd: f32, ok: bool) {
	_, d, _, found := bvh_closest_point(m, b, p)
	if !found || d == 0 {
		return d, found
	}
	hits := make([dynamic]f64, 0, 8, b.allocator)
	defer delete(hits)
	voxel_column_hits(m, b, f64(p[0]), f64(p[1]), &hits)
	if len(hits) % 2 != 0 {
		return 0, false
	}
	for z, i in hits {
		if z > f64(p[2]) {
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

// Sample vertices first, then spread the remaining budget over triangle centers.
// The maximum bounds the sampled distances only, not the continuous surfaces.
mesh_hausdorff_deviation :: proc(
	a: ^Tri_Mesh,
	ba: ^BVH,
	b: ^Tri_Mesh,
	bb: ^BVH,
	max_samples := 2048,
) -> (rep: Hausdorff_Report, ok: bool) {
	if max_samples <= 0 || !sdf_valid(a, ba) || !sdf_valid(b, bb) {
		return {}, false
	}
	sum, sum_sq: f64
	peaks: [2]f64
	src, dst, tree := a, b, bb
	for direction in 0 ..< 2 {
		nv := min(len(src.vx), max_samples)
		nc := min(src.tri_count, max_samples - nv)
		for i in 0 ..< nv + nc {
			p: [3]f64
			if i < nv {
				p = sdf_vertex(src, i * len(src.vx) / nv)
			} else {
				face := (i - nv) * src.tri_count / nc
				for k in 0 ..< 3 {
					index := int(src.idx[3 * face + k])
					if index >= len(src.vx) {
						return {}, false
					}
					p += sdf_vertex(src, index)
				}
				p /= 3.0
			}
			_, d2, _, found := sdf_nearest(dst, tree, p)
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
