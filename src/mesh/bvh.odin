package mesh

import "core:math"

// Role: Cache-friendly 32-byte flat BVH with binned SAH build, front-to-back traversal, and fast Z-axis occlusion.
// Wiring: Built from Tri_Mesh, queried by dfm and future viewport picking/collision.

BVH_LEAF_SIZE :: 8
SAH_BINS      :: 8
BVH_MAX_STACK :: 128

BVH_Node :: struct {
	bmin:       [3]f32,
	left_first: u32, // Leaf: start offset into tri_indices; Inner: left child index (right = left + 1)
	bmax:       [3]f32,
	tri_count:  u32, // 0 = interior node; >0 = leaf
}
#assert(size_of(BVH_Node) == 32)

BVH :: struct {
	nodes:       []BVH_Node,
	tri_indices: []u32,
	nodes_used:  u32,
	allocator:   type_of(context.allocator),
}

Ray_Hit :: struct {
	hit:  bool,
	t:    f32,
	tri:  u32,
	u, v: f32,
}

Build_Scratch :: struct {
	bmin: [][3]f32,
	bmax: [][3]f32,
}

SAH_Bin :: struct {
	bmin:  [3]f32,
	bmax:  [3]f32,
	count: u32,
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

aabb_surface_area :: #force_inline proc(mn, mx: [3]f32) -> f32 {
	dx := max(mx[0] - mn[0], 0.0)
	dy := max(mx[1] - mn[1], 0.0)
	dz := max(mx[2] - mn[2], 0.0)
	return dx * dy + dy * dz + dz * dx // half-area is proportional to full surface area
}

aabb_grow :: #force_inline proc(mn, mx: ^[3]f32, pmn, pmx: [3]f32) {
	mn[0] = min(mn[0], pmn[0]); mn[1] = min(mn[1], pmn[1]); mn[2] = min(mn[2], pmn[2])
	mx[0] = max(mx[0], pmx[0]); mx[1] = max(mx[1], pmx[1]); mx[2] = max(mx[2], pmx[2])
}

node_update_bounds_cached :: proc(b: ^BVH, sc: ^Build_Scratch, node_idx: u32) {
	node := &b.nodes[node_idx]
	start := int(node.left_first)
	end := start + int(node.tri_count)
	mn := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	mx := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	for i := start; i < end; i += 1 {
		ti := b.tri_indices[i]
		aabb_grow(&mn, &mx, sc.bmin[ti], sc.bmax[ti])
	}
	node.bmin = mn
	node.bmax = mx
}

tri_centroid_axis :: #force_inline proc(m: ^Tri_Mesh, t: u32, axis: int) -> f32 {
	switch axis {
	case 0: return m.cx[t]
	case 1: return m.cy[t]
	case:   return m.cz[t]
	}
}

find_best_sah_split :: proc(b: ^BVH, m: ^Tri_Mesh, sc: ^Build_Scratch, node: ^BVH_Node) -> (best_axis: int, best_pos: f32, found: bool) {
	start := int(node.left_first)
	end := start + int(node.tri_count)
	best_cost := f32(node.tri_count) * aabb_surface_area(node.bmin, node.bmax)
	if best_cost <= 0 {
		return 0, 0, false
	}

	// Only bin on the longest axis for fast build + strong mechanical-CAD tree quality.
	extent := [3]f32{
		node.bmax[0] - node.bmin[0],
		node.bmax[1] - node.bmin[1],
		node.bmax[2] - node.bmin[2],
	}
	axis := 0
	if extent[1] > extent[0] { axis = 1 }
	if extent[2] > extent[axis] { axis = 2 }
	if extent[axis] <= 1e-12 {
		return 0, 0, false
	}

	cmin := f32(math.F32_MAX)
	cmax := f32(-math.F32_MAX)
	for i := start; i < end; i += 1 {
		c := tri_centroid_axis(m, b.tri_indices[i], axis)
		cmin = min(cmin, c)
		cmax = max(cmax, c)
	}
	cext := cmax - cmin
	if cext <= 1e-12 {
		return axis, cmin, false
	}

	bins: [SAH_BINS]SAH_Bin
	for &bin in bins {
		bin.bmin = {math.F32_MAX, math.F32_MAX, math.F32_MAX}
		bin.bmax = {-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	}
	scale := f32(SAH_BINS) / cext
	for i := start; i < end; i += 1 {
		ti := b.tri_indices[i]
		c := tri_centroid_axis(m, ti, axis)
		bi := clamp(int((c - cmin) * scale), 0, SAH_BINS - 1)
		bins[bi].count += 1
		aabb_grow(&bins[bi].bmin, &bins[bi].bmax, sc.bmin[ti], sc.bmax[ti])
	}

	left_area: [SAH_BINS - 1]f32
	left_cnt: [SAH_BINS - 1]u32
	lmin := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	lmax := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	lacc: u32 = 0
	for k := 0; k < SAH_BINS - 1; k += 1 {
		if bins[k].count > 0 {
			aabb_grow(&lmin, &lmax, bins[k].bmin, bins[k].bmax)
			lacc += bins[k].count
		}
		left_cnt[k] = lacc
		left_area[k] = aabb_surface_area(lmin, lmax) if lacc > 0 else 0
	}

	rmin := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	rmax := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	racc: u32 = 0
	for k := SAH_BINS - 2; k >= 0; k -= 1 {
		if bins[k + 1].count > 0 {
			aabb_grow(&rmin, &rmax, bins[k + 1].bmin, bins[k + 1].bmax)
			racc += bins[k + 1].count
		}
		if left_cnt[k] == 0 || racc == 0 {
			continue
		}
		cost := f32(left_cnt[k]) * left_area[k] + f32(racc) * aabb_surface_area(rmin, rmax)
		if cost < best_cost {
			best_cost = cost
			best_axis = axis
			best_pos = cmin + (f32(k + 1) / f32(SAH_BINS)) * cext
			found = true
		}
	}
	return best_axis, best_pos, found
}

bvh_subdivide :: proc(b: ^BVH, m: ^Tri_Mesh, sc: ^Build_Scratch, node_idx: u32, depth: int) {
	node := &b.nodes[node_idx]
	if node.tri_count <= BVH_LEAF_SIZE || depth >= BVH_MAX_STACK - 2 {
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
	if node.tri_count >= 16 {
		if sah_axis, sah_pos, ok := find_best_sah_split(b, m, sc, node); ok {
			axis = sah_axis
			split_pos = sah_pos
		}
	}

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
	left_idx := b.nodes_used
	b.nodes_used += 2
	b.nodes[left_idx].left_first = node.left_first
	b.nodes[left_idx].tri_count = left_count
	b.nodes[left_idx + 1].left_first = node.left_first + left_count
	b.nodes[left_idx + 1].tri_count = node.tri_count - left_count
	node.left_first = left_idx
	node.tri_count = 0

	node_update_bounds_cached(b, sc, left_idx)
	node_update_bounds_cached(b, sc, left_idx + 1)
	bvh_subdivide(b, m, sc, left_idx, depth + 1)
	bvh_subdivide(b, m, sc, left_idx + 1, depth + 1)
}

bvh_build :: proc(m: ^Tri_Mesh, allocator := context.allocator) -> BVH {
	if m.tri_count == 0 {
		return BVH{allocator = allocator}
	}
	max_nodes := m.tri_count * 2
	b := BVH{
		nodes       = make([]BVH_Node, max_nodes, allocator),
		tri_indices = make([]u32, m.tri_count, allocator),
		nodes_used  = 1,
		allocator   = allocator,
	}
	// Precompute per-triangle AABBs once so subdivision avoids repeated scattered vertex gathers.
	sc := Build_Scratch{
		bmin = make([][3]f32, m.tri_count, context.temp_allocator),
		bmax = make([][3]f32, m.tri_count, context.temp_allocator),
	}
	for t := 0; t < m.tri_count; t += 1 {
		b.tri_indices[t] = u32(t)
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		sc.bmin[t] = {
			min(m.vx[i0], min(m.vx[i1], m.vx[i2])),
			min(m.vy[i0], min(m.vy[i1], m.vy[i2])),
			min(m.vz[i0], min(m.vz[i1], m.vz[i2])),
		}
		sc.bmax[t] = {
			max(m.vx[i0], max(m.vx[i1], m.vx[i2])),
			max(m.vy[i0], max(m.vy[i1], m.vy[i2])),
			max(m.vz[i0], max(m.vz[i1], m.vz[i2])),
		}
	}
	b.nodes[0].left_first = 0
	b.nodes[0].tri_count = u32(m.tri_count)
	node_update_bounds_cached(&b, &sc, 0)
	bvh_subdivide(&b, m, &sc, 0, 0)
	return b
}

ray_aabb_hit :: #force_inline proc(orig, inv_dir: [3]f32, bmin, bmax: [3]f32, max_t: f32) -> (f32, bool) {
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

ray_tri_intersect :: #force_inline proc(m: ^Tri_Mesh, tri: u32, orig, dir: [3]f32, max_t: f32) -> (t, u, v: f32, ok: bool) {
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

// Fast specialized +/-Z ray-triangle intersection using 2D XY barycentrics.
ray_tri_intersect_z :: #force_inline proc(m: ^Tri_Mesh, tri: u32, ox, oy, oz: f32, dir_z: f32, max_t: f32) -> bool {
	i0 := m.idx[int(tri) * 3 + 0]
	i1 := m.idx[int(tri) * 3 + 1]
	i2 := m.idx[int(tri) * 3 + 2]
	x0, y0, z0 := m.vx[i0], m.vy[i0], m.vz[i0]
	e1x, e1y := m.vx[i1] - x0, m.vy[i1] - y0
	e2x, e2y := m.vx[i2] - x0, m.vy[i2] - y0
	det := e1x * e2y - e1y * e2x
	if det > -1e-8 && det < 1e-8 {
		return false
	}
	inv := 1.0 / det
	dx := ox - x0
	dy := oy - y0
	u := (dx * e2y - dy * e2x) * inv
	if u < 0.0 || u > 1.0 {
		return false
	}
	v := (e1x * dy - e1y * dx) * inv
	if v < 0.0 || u + v > 1.0 {
		return false
	}
	z_hit := z0 + u * (m.vz[i1] - z0) + v * (m.vz[i2] - z0)
	t := (z_hit - oz) * dir_z
	return t > 1e-5 && t < max_t
}

safe_inv_dir :: #force_inline proc(dir: [3]f32) -> [3]f32 {
	inv: [3]f32
	for k := 0; k < 3; k += 1 {
		if math.abs(dir[k]) > 1e-12 {
			inv[k] = 1.0 / dir[k]
		} else {
			inv[k] = 1e30 if dir[k] >= 0 else -1e30
		}
	}
	return inv
}

bvh_ray_nearest :: proc(b: ^BVH, m: ^Tri_Mesh, orig, dir: [3]f32, max_t: f32 = 1e30, skip_tri := max(u32)) -> Ray_Hit {
	if b.nodes_used == 0 {
		return {}
	}
	inv_dir := safe_inv_dir(dir)
	best := Ray_Hit{t = max_t}
	if _, root_ok := ray_aabb_hit(orig, inv_dir, b.nodes[0].bmin, b.nodes[0].bmax, best.t); !root_ok {
		return best
	}

	stack: [BVH_MAX_STACK]u32
	node_idx: u32 = 0
	sp := 0
	for {
		node := &b.nodes[node_idx]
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
			if sp == 0 { break }
			sp -= 1
			node_idx = stack[sp]
			continue
		}

		c1 := node.left_first
		c2 := c1 + 1
		d1, ok1 := ray_aabb_hit(orig, inv_dir, b.nodes[c1].bmin, b.nodes[c1].bmax, best.t)
		d2, ok2 := ray_aabb_hit(orig, inv_dir, b.nodes[c2].bmin, b.nodes[c2].bmax, best.t)
		if ok1 && ok2 {
			// Visit closer child first so best.t shrinks before testing the farther subtree.
			if d1 > d2 {
				c1, c2 = c2, c1
			}
			if sp < BVH_MAX_STACK {
				stack[sp] = c2
				sp += 1
			}
			node_idx = c1
		} else if ok1 {
			node_idx = c1
		} else if ok2 {
			node_idx = c2
		} else {
			if sp == 0 { break }
			sp -= 1
			node_idx = stack[sp]
		}
	}
	return best
}

bvh_ray_occluded :: proc(b: ^BVH, m: ^Tri_Mesh, orig, dir: [3]f32, max_t: f32 = 1e30, skip_tri := max(u32)) -> bool {
	if b.nodes_used == 0 {
		return false
	}
	inv_dir := safe_inv_dir(dir)
	if _, root_ok := ray_aabb_hit(orig, inv_dir, b.nodes[0].bmin, b.nodes[0].bmax, max_t); !root_ok {
		return false
	}

	stack: [BVH_MAX_STACK]u32
	node_idx: u32 = 0
	sp := 0
	for {
		node := &b.nodes[node_idx]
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
			if sp == 0 { break }
			sp -= 1
			node_idx = stack[sp]
			continue
		}

		c1 := node.left_first
		c2 := c1 + 1
		_, ok1 := ray_aabb_hit(orig, inv_dir, b.nodes[c1].bmin, b.nodes[c1].bmax, max_t)
		_, ok2 := ray_aabb_hit(orig, inv_dir, b.nodes[c2].bmin, b.nodes[c2].bmax, max_t)
		if ok1 && ok2 {
			if sp < BVH_MAX_STACK {
				stack[sp] = c2
				sp += 1
			}
			node_idx = c1
		} else if ok1 {
			node_idx = c1
		} else if ok2 {
			node_idx = c2
		} else {
			if sp == 0 { break }
			sp -= 1
			node_idx = stack[sp]
		}
	}
	return false
}

// Fast axis-aligned +Z (dir_z = +1) or -Z (dir_z = -1) occlusion query without slab division.
bvh_ray_occluded_z :: proc(b: ^BVH, m: ^Tri_Mesh, orig: [3]f32, dir_z: f32, max_t: f32 = 1e30, skip_tri := max(u32)) -> bool {
	if b.nodes_used == 0 {
		return false
	}
	ox, oy, oz := orig[0], orig[1], orig[2]
	z_lo := oz if dir_z >= 0 else oz - max_t
	z_hi := oz + max_t if dir_z >= 0 else oz

	stack: [BVH_MAX_STACK]u32
	node_idx: u32 = 0
	sp := 0
	for {
		node := &b.nodes[node_idx]
		if ox >= node.bmin[0] && ox <= node.bmax[0] &&
		   oy >= node.bmin[1] && oy <= node.bmax[1] &&
		   node.bmax[2] >= z_lo && node.bmin[2] <= z_hi {
			if node.tri_count > 0 {
				start := int(node.left_first)
				end := start + int(node.tri_count)
				for i := start; i < end; i += 1 {
					tri := b.tri_indices[i]
					if tri == skip_tri { continue }
					if ray_tri_intersect_z(m, tri, ox, oy, oz, dir_z, max_t) {
						return true
					}
				}
			} else {
				c1 := node.left_first
				if sp < BVH_MAX_STACK {
					stack[sp] = c1 + 1
					sp += 1
				}
				node_idx = c1
				continue
			}
		}
		if sp == 0 { break }
		sp -= 1
		node_idx = stack[sp]
	}
	return false
}
