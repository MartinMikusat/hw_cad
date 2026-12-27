package mesh

import "core:math"

// Role: Exact triangle-triangle and dual-BVH mesh-mesh interference queries for clash detection.
// Wiring: Consumes Tri_Mesh and BVH from mesh.odin/bvh.odin; used by DFM and assembly checks.

Tri_Pair :: struct {
	a: u32,
	b: u32,
}

Interference_Result :: struct {
	intersects: bool,
	pairs:      []Tri_Pair,
	allocator:  type_of(context.allocator),
}

degen_axis_len_sq :: 1e-24

interference_destroy :: proc(r: ^Interference_Result) {
	a := r.allocator
	if a.procedure == nil {
		return
	}
	delete(r.pairs, a)
	r^ = {}
}

aabb_overlap :: proc(a_min, a_max, b_min, b_max: [3]f32, tol: f32 = 0.0) -> bool {
	for i in 0 ..< 3 {
		if a_min[i] > b_max[i] + tol || b_min[i] > a_max[i] + tol {
			return false
		}
	}
	return true
}

iv_dot :: proc(a, b: [3]f32) -> f32 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

iv_sub :: proc(a, b: [3]f32) -> [3]f32 {
	return [3]f32{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

iv_cross :: proc(a, b: [3]f32) -> [3]f32 {
	return [3]f32{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

axis_separates :: proc(
	axis: [3]f32,
	a0, a1, a2: [3]f32,
	b0, b1, b2: [3]f32,
	eps: f32,
) -> bool {
	len_sq := iv_dot(axis, axis)
	if len_sq <= degen_axis_len_sq {
		return false
	}
	inv_len := 1.0 / math.sqrt(len_sq)
	n := [3]f32{axis[0] * inv_len, axis[1] * inv_len, axis[2] * inv_len}

	ad0 := f32(0.0)
	ad1 := iv_dot(iv_sub(a1, a0), n)
	ad2 := iv_dot(iv_sub(a2, a0), n)
	bd0 := iv_dot(iv_sub(b0, a0), n)
	bd1 := iv_dot(iv_sub(b1, a0), n)
	bd2 := iv_dot(iv_sub(b2, a0), n)

	amin := min(ad0, min(ad1, ad2))
	amax := max(ad0, max(ad1, ad2))
	bmin := min(bd0, min(bd1, bd2))
	bmax := max(bd0, max(bd1, bd2))
	return amax < bmin - eps || bmax < amin - eps
}

// tri_tri_intersect uses a separating-axis test: 2 face normals + 9 edge-pair
// cross products, with an in-plane edge-normal fallback for coplanar triangles.
tri_tri_intersect :: proc(
	a0, a1, a2, b0, b1, b2: [3]f32,
	eps: f32 = 1e-6,
) -> bool {
	ea := [3][3]f32{iv_sub(a1, a0), iv_sub(a2, a1), iv_sub(a0, a2)}
	eb := [3][3]f32{iv_sub(b1, b0), iv_sub(b2, b1), iv_sub(b0, b2)}

	na_raw := iv_cross(ea[0], ea[1])
	nb_raw := iv_cross(eb[0], eb[1])
	na_sq := iv_dot(na_raw, na_raw)
	nb_sq := iv_dot(nb_raw, nb_raw)
	has_na := na_sq > degen_axis_len_sq
	has_nb := nb_sq > degen_axis_len_sq

	na: [3]f32
	nb: [3]f32
	if has_na {
		inv := 1.0 / math.sqrt(na_sq)
		na = [3]f32{na_raw[0] * inv, na_raw[1] * inv, na_raw[2] * inv}
	}
	if has_nb {
		inv := 1.0 / math.sqrt(nb_sq)
		nb = [3]f32{nb_raw[0] * inv, nb_raw[1] * inv, nb_raw[2] * inv}
	}

	db0: f32 = 0.0
	db1: f32 = 0.0
	db2: f32 = 0.0
	da0: f32 = 0.0
	da1: f32 = 0.0
	da2: f32 = 0.0

	if has_na {
		db0 = iv_dot(iv_sub(b0, a0), na)
		db1 = iv_dot(iv_sub(b1, a0), na)
		db2 = iv_dot(iv_sub(b2, a0), na)
		if (db0 > eps && db1 > eps && db2 > eps) || (db0 < -eps && db1 < -eps && db2 < -eps) {
			return false
		}
	}
	if has_nb {
		da0 = iv_dot(iv_sub(a0, b0), nb)
		da1 = iv_dot(iv_sub(a1, b0), nb)
		da2 = iv_dot(iv_sub(a2, b0), nb)
		if (da0 > eps && da1 > eps && da2 > eps) || (da0 < -eps && da1 < -eps && da2 < -eps) {
			return false
		}
	}

	coplanar := has_na && has_nb
	if coplanar {
		if abs(db0) > eps || abs(db1) > eps || abs(db2) > eps || abs(da0) > eps || abs(da1) > eps || abs(da2) > eps {
			coplanar = false
		}
	}

	if has_na && axis_separates(na, a0, a1, a2, b0, b1, b2, eps) {
		return false
	}
	if has_nb && axis_separates(nb, a0, a1, a2, b0, b1, b2, eps) {
		return false
	}
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			axis := iv_cross(ea[i], eb[j])
			if axis_separates(axis, a0, a1, a2, b0, b1, b2, eps) {
				return false
			}
		}
	}

	if coplanar {
		for i in 0 ..< 3 {
			axis_a := iv_cross(ea[i], na)
			if axis_separates(axis_a, a0, a1, a2, b0, b1, b2, eps) {
				return false
			}
			axis_b := iv_cross(eb[i], na)
			if axis_separates(axis_b, a0, a1, a2, b0, b1, b2, eps) {
				return false
			}
		}
	}
	return true
}

mesh_tri_verts :: proc(
	m: ^Tri_Mesh,
	tri: u32,
	offset := [3]f32{0, 0, 0},
) -> ([3]f32, [3]f32, [3]f32) {
	base := int(tri) * 3
	i0 := m.idx[base + 0]
	i1 := m.idx[base + 1]
	i2 := m.idx[base + 2]
	p0 := [3]f32{m.vx[i0] + offset[0], m.vy[i0] + offset[1], m.vz[i0] + offset[2]}
	p1 := [3]f32{m.vx[i1] + offset[0], m.vy[i1] + offset[1], m.vz[i1] + offset[2]}
	p2 := [3]f32{m.vx[i2] + offset[0], m.vy[i2] + offset[1], m.vz[i2] + offset[2]}
	return p0, p1, p2
}

bvh_interference :: proc(
	bvh_a: ^BVH,
	mesh_a: ^Tri_Mesh,
	bvh_b: ^BVH,
	mesh_b: ^Tri_Mesh,
	offset_b := [3]f32{0, 0, 0},
	max_pairs := 1024,
	tol: f32 = 0.0,
	allocator := context.allocator,
) -> Interference_Result {
	r := Interference_Result{allocator = allocator}
	if len(bvh_a.nodes) == 0 || len(bvh_b.nodes) == 0 || max_pairs <= 0 {
		return r
	}

	initial_cap := 16
	if max_pairs < initial_cap {
		initial_cap = max_pairs
	}
	pairs := make([dynamic]Tri_Pair, 0, initial_cap, allocator)

	tri_eps: f32 = 1e-6
	if tol > tri_eps {
		tri_eps = tol
	}

	stack: [256][2]u32
	top := 0
	stack[0] = [2]u32{0, 0}
	top = 1
	done := false

	for top > 0 && !done {
		top -= 1
		cur := stack[top]
		na := cur[0]
		nb := cur[1]

		node_a := &bvh_a.nodes[na]
		node_b := &bvh_b.nodes[nb]
		b_min := [3]f32{
			node_b.bmin[0] + offset_b[0],
			node_b.bmin[1] + offset_b[1],
			node_b.bmin[2] + offset_b[2],
		}
		b_max := [3]f32{
			node_b.bmax[0] + offset_b[0],
			node_b.bmax[1] + offset_b[1],
			node_b.bmax[2] + offset_b[2],
		}
		if !aabb_overlap(node_a.bmin, node_a.bmax, b_min, b_max, tol) {
			continue
		}

		a_leaf := node_a.tri_count > 0
		b_leaf := node_b.tri_count > 0
		if a_leaf && b_leaf {
			a_start := int(node_a.left_first)
			a_end := a_start + int(node_a.tri_count)
			b_start := int(node_b.left_first)
			b_end := b_start + int(node_b.tri_count)
			for i := a_start; i < a_end && !done; i += 1 {
				ta := bvh_a.tri_indices[i]
				a0, a1, a2 := mesh_tri_verts(mesh_a, ta)
				for j := b_start; j < b_end; j += 1 {
					tb := bvh_b.tri_indices[j]
					b0, b1, b2 := mesh_tri_verts(mesh_b, tb, offset_b)
					if tri_tri_intersect(a0, a1, a2, b0, b1, b2, tri_eps) {
						append(&pairs, Tri_Pair{a = ta, b = tb})
						if len(pairs) >= max_pairs {
							done = true
							break
						}
					}
				}
			}
		} else if a_leaf {
			left := node_b.left_first
			if top + 2 <= len(stack) {
				stack[top] = [2]u32{na, left}
				stack[top + 1] = [2]u32{na, left + 1}
				top += 2
			}
		} else if b_leaf {
			left := node_a.left_first
			if top + 2 <= len(stack) {
				stack[top] = [2]u32{left, nb}
				stack[top + 1] = [2]u32{left + 1, nb}
				top += 2
			}
		} else {
			ax := node_a.bmax[0] - node_a.bmin[0]
			ay := node_a.bmax[1] - node_a.bmin[1]
			az := node_a.bmax[2] - node_a.bmin[2]
			bx := node_b.bmax[0] - node_b.bmin[0]
			by := node_b.bmax[1] - node_b.bmin[1]
			bz := node_b.bmax[2] - node_b.bmin[2]
			area_a := ax * ay + ay * az + az * ax
			area_b := bx * by + by * bz + bz * bx
			if top + 2 <= len(stack) {
				if area_a >= area_b {
					left := node_a.left_first
					stack[top] = [2]u32{left, nb}
					stack[top + 1] = [2]u32{left + 1, nb}
				} else {
					left := node_b.left_first
					stack[top] = [2]u32{na, left}
					stack[top + 1] = [2]u32{na, left + 1}
				}
				top += 2
			}
		}
	}

	r.pairs = pairs[:]
	r.intersects = len(r.pairs) > 0
	return r
}
