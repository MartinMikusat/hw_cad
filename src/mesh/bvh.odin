package mesh

import "core:math"

// Role: Cache-friendly 32-byte flat BVH for fast ray casting, wall thickness, occlusion, and interference queries.
// Wiring: Built from Tri_Mesh, queried by dfm and future viewport picking/collision.

BVH_LEAF_SIZE :: 8

BVH_Node :: struct {
	bmin:        [3]f32,
	left_first:  u32, // Leaf: start offset into tri_indices; Inner: left child index (right = left + 1)
	bmax:        [3]f32,
	tri_count:   u32, // 0 = interior node; >0 = leaf
}
#assert(size_of(BVH_Node) == 32)

BVH :: struct {
	nodes:       []BVH_Node,
	tri_indices: []u32,
	allocator:   type_of(context.allocator),
}

Ray_Hit :: struct {
	hit:   bool,
	t:     f32,
	tri:   u32,
	u, v:  f32,
}

bvh_destroy :: proc(b: ^BVH) {
	a := b.allocator
	if a.procedure == nil {
		return
	}
	delete(b.nodes, a)
	delete(b.tri_indices, a)
	b^ = {}
}

tri_bounds :: proc(m: ^Tri_Mesh, t: u32) -> ([3]f32, [3]f32) {
	i0 := m.idx[int(t) * 3 + 0]
	i1 := m.idx[int(t) * 3 + 1]
	i2 := m.idx[int(t) * 3 + 2]
	mn := [3]f32{
		min(m.vx[i0], min(m.vx[i1], m.vx[i2])),
		min(m.vy[i0], min(m.vy[i1], m.vy[i2])),
		min(m.vz[i0], min(m.vz[i1], m.vz[i2])),
	}
	mx := [3]f32{
		max(m.vx[i0], max(m.vx[i1], m.vx[i2])),
		max(m.vy[i0], max(m.vy[i1], m.vy[i2])),
		max(m.vz[i0], max(m.vz[i1], m.vz[i2])),
	}
	return mn, mx
}

node_update_bounds :: proc(b: ^BVH, m: ^Tri_Mesh, node_idx: u32) {
	node := &b.nodes[node_idx]
	start := int(node.left_first)
	end := start + int(node.tri_count)
	mn := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	mx := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	for i := start; i < end; i += 1 {
		tmn, tmx := tri_bounds(m, b.tri_indices[i])
		mn[0] = min(mn[0], tmn[0]); mn[1] = min(mn[1], tmn[1]); mn[2] = min(mn[2], tmn[2])
		mx[0] = max(mx[0], tmx[0]); mx[1] = max(mx[1], tmx[1]); mx[2] = max(mx[2], tmx[2])
	}
	node.bmin = mn
	node.bmax = mx
}

tri_centroid_axis :: proc(m: ^Tri_Mesh, t: u32, axis: int) -> f32 {
	switch axis {
	case 0: return m.cx[t]
	case 1: return m.cy[t]
	case:   return m.cz[t]
	}
}

bvh_subdivide :: proc(b: ^BVH, m: ^Tri_Mesh, nodes_used: ^u32, node_idx: u32) {
	node := &b.nodes[node_idx]
	if node.tri_count <= BVH_LEAF_SIZE {
		return
	}
	extent := [3]f32{
		node.bmax[0] - node.bmin[0],
		node.bmax[1] - node.bmin[1],
		node.bmax[2] - node.bmin[2],
	}
	axis := 0
	if extent[1] > extent[0] { axis = 1 }
	if extent[2] > extent[axis] { axis = 2 }
	if extent[axis] <= 1e-12 {
		return
	}
	split_pos := node.bmin[axis] + extent[axis] * 0.5

	i := int(node.left_first)
	j := i + int(node.tri_count) - 1
	for i <= j {
		if tri_centroid_axis(m, b.tri_indices[i], axis) < split_pos {
			i += 1
		} else {
			b.tri_indices[i], b.tri_indices[j] = b.tri_indices[j], b.tri_indices[i]
			j -= 1
		}
	}
	left_count := u32(i - int(node.left_first))
	if left_count == 0 || left_count == node.tri_count {
		// Fall back to balanced midpoint split so degenerate centroid clusters never stall.
		left_count = node.tri_count / 2
	}
	left_idx := nodes_used^
	nodes_used^ += 2
	b.nodes[left_idx].left_first = node.left_first
	b.nodes[left_idx].tri_count = left_count
	b.nodes[left_idx + 1].left_first = node.left_first + left_count
	b.nodes[left_idx + 1].tri_count = node.tri_count - left_count
	node.left_first = left_idx
	node.tri_count = 0

	node_update_bounds(b, m, left_idx)
	node_update_bounds(b, m, left_idx + 1)
	bvh_subdivide(b, m, nodes_used, left_idx)
	bvh_subdivide(b, m, nodes_used, left_idx + 1)
}

bvh_build :: proc(m: ^Tri_Mesh, allocator := context.allocator) -> BVH {
	if m.tri_count == 0 {
		return BVH{allocator = allocator}
	}
	max_nodes := m.tri_count * 2
	b := BVH{
		nodes       = make([]BVH_Node, max_nodes, allocator),
		tri_indices = make([]u32, m.tri_count, allocator),
		allocator   = allocator,
	}
	for i := 0; i < m.tri_count; i += 1 {
		b.tri_indices[i] = u32(i)
	}
	nodes_used: u32 = 1
	b.nodes[0].left_first = 0
	b.nodes[0].tri_count = u32(m.tri_count)
	node_update_bounds(&b, m, 0)
	bvh_subdivide(&b, m, &nodes_used, 0)
	// Keep nodes slice tightly sized view? Keep backing allocation intact for clean delete.
	return b
}

ray_aabb_hit :: proc(orig, inv_dir: [3]f32, bmin, bmax: [3]f32, max_t: f32) -> (f32, bool) {
	tx1 := (bmin[0] - orig[0]) * inv_dir[0]
	tx2 := (bmax[0] - orig[0]) * inv_dir[0]
	tmin := min(tx1, tx2)
	tmax := max(tx1, tx2)

	ty1 := (bmin[1] - orig[1]) * inv_dir[1]
	ty2 := (bmax[1] - orig[1]) * inv_dir[1]
	tmin = max(tmin, min(ty1, ty2))
	tmax = min(tmax, max(ty1, ty2))

	tz1 := (bmin[2] - orig[2]) * inv_dir[2]
	tz2 := (bmax[2] - orig[2]) * inv_dir[2]
	tmin = max(tmin, min(tz1, tz2))
	tmax = min(tmax, max(tz1, tz2))

	ok := tmax >= max(tmin, 0.0) && tmin <= max_t
	return tmin, ok
}

ray_tri_intersect :: proc(m: ^Tri_Mesh, tri: u32, orig, dir: [3]f32, max_t: f32) -> (t, u, v: f32, ok: bool) {
	i0 := m.idx[int(tri) * 3 + 0]
	i1 := m.idx[int(tri) * 3 + 1]
	i2 := m.idx[int(tri) * 3 + 2]
	v0 := [3]f32{m.vx[i0], m.vy[i0], m.vz[i0]}
	e1 := [3]f32{m.vx[i1] - v0[0], m.vy[i1] - v0[1], m.vz[i1] - v0[2]}
	e2 := [3]f32{m.vx[i2] - v0[0], m.vy[i2] - v0[1], m.vz[i2] - v0[2]}
	h := [3]f32{
		dir[1] * e2[2] - dir[2] * e2[1],
		dir[2] * e2[0] - dir[0] * e2[2],
		dir[0] * e2[1] - dir[1] * e2[0],
	}
	a := e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2]
	if a > -1e-7 && a < 1e-7 {
		return 0, 0, 0, false
	}
	f := 1.0 / a
	s := [3]f32{orig[0] - v0[0], orig[1] - v0[1], orig[2] - v0[2]}
	u = f * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2])
	if u < 0.0 || u > 1.0 {
		return 0, 0, 0, false
	}
	q := [3]f32{
		s[1] * e1[2] - s[2] * e1[1],
		s[2] * e1[0] - s[0] * e1[2],
		s[0] * e1[1] - s[1] * e1[0],
	}
	v = f * (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2])
	if v < 0.0 || u + v > 1.0 {
		return 0, 0, 0, false
	}
	t = f * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2])
	if t <= 1e-5 || t >= max_t {
		return 0, 0, 0, false
	}
	return t, u, v, true
}

safe_inv_dir :: proc(dir: [3]f32) -> [3]f32 {
	inv: [3]f32
	for k := 0; k < 3; k += 1 {
		inv[k] = 1.0 / dir[k] if math.abs(dir[k]) > 1e-12 else 1e30
	}
	return inv
}

bvh_ray_nearest :: proc(b: ^BVH, m: ^Tri_Mesh, orig, dir: [3]f32, max_t: f32 = 1e30, skip_tri := max(u32)) -> Ray_Hit {
	if len(b.nodes) == 0 {
		return {}
	}
	inv_dir := safe_inv_dir(dir)
	best := Ray_Hit{t = max_t}
	stack: [64]u32
	sp := 0
	stack[sp] = 0
	sp += 1

	for sp > 0 {
		sp -= 1
		node := &b.nodes[stack[sp]]
		if _, ok := ray_aabb_hit(orig, inv_dir, node.bmin, node.bmax, best.t); !ok {
			continue
		}
		if node.tri_count > 0 {
			start := int(node.left_first)
			end := start + int(node.tri_count)
			for i := start; i < end; i += 1 {
				tri := b.tri_indices[i]
				if tri == skip_tri { continue }
				if t, u, v, ok := ray_tri_intersect(m, tri, orig, dir, best.t); ok {
					best = Ray_Hit{hit = true, t = t, tri = tri, u = u, v = v}
				}
			}
		} else if sp + 2 <= len(stack) {
			stack[sp] = node.left_first
			stack[sp + 1] = node.left_first + 1
			sp += 2
		}
	}
	return best
}

bvh_ray_occluded :: proc(b: ^BVH, m: ^Tri_Mesh, orig, dir: [3]f32, max_t: f32 = 1e30, skip_tri := max(u32)) -> bool {
	if len(b.nodes) == 0 {
		return false
	}
	inv_dir := safe_inv_dir(dir)
	stack: [64]u32
	sp := 0
	stack[sp] = 0
	sp += 1

	for sp > 0 {
		sp -= 1
		node := &b.nodes[stack[sp]]
		if _, ok := ray_aabb_hit(orig, inv_dir, node.bmin, node.bmax, max_t); !ok {
			continue
		}
		if node.tri_count > 0 {
			start := int(node.left_first)
			end := start + int(node.tri_count)
			for i := start; i < end; i += 1 {
				tri := b.tri_indices[i]
				if tri == skip_tri { continue }
				if _, _, _, ok := ray_tri_intersect(m, tri, orig, dir, max_t); ok {
					return true
				}
			}
		} else if sp + 2 <= len(stack) {
			stack[sp] = node.left_first
			stack[sp + 1] = node.left_first + 1
			sp += 2
		}
	}
	return false
}
