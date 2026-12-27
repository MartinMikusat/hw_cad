// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"

// Role: Classify UV trim loops and approximate a trimmed face with whole grid cells.
// Wiring: Borrow the surface and loops. Reuse tess_vertex for analytic normals.

Trim_Class :: enum u8 { Outside, On_Boundary, Inside }

Trim_Loop_2D :: struct {
	pts:         [][2]f64,
	bmin, bmax:  [2]f64,
	signed_area: f64,
	is_hole:     bool,
}

Trimmed_Surface :: struct {
	surf:                       ^Surface,
	loops:                      []Trim_Loop_2D,
	u_min, u_max, v_min, v_max: f64,
	u_periodic, v_periodic:     bool,
	tol:                        f64,
}

trim_loop_make :: proc(pts: [][2]f64, is_hole: bool, allocator := context.allocator) -> Trim_Loop_2D {
	loop := Trim_Loop_2D{is_hole = is_hole}
	n := len(pts)
	if n == 0 { return loop }
	for n > 1 && pts[n - 1] == pts[0] {
		n -= 1
	}
	loop.pts = make([][2]f64, n, allocator)
	copy(loop.pts, pts[:n])
	loop.bmin, loop.bmax = pts[0], pts[0]
	// Translate the shoelace sum to the first vertex to reduce cancellation.
	a := pts[n - 1] - pts[0]
	for p in loop.pts {
		for d in 0 ..< 2 {
			loop.bmin[d] = min(loop.bmin[d], p[d])
			loop.bmax[d] = max(loop.bmax[d], p[d])
		}
		b := p - pts[0]
		loop.signed_area += a[0] * b[1] - a[1] * b[0]
		a = b
	}
	loop.signed_area *= 0.5
	return loop
}

trim_loop_destroy :: proc(loop: ^Trim_Loop_2D, allocator := context.allocator) {
	if loop == nil { return }
	delete(loop.pts, allocator)
	loop^ = {}
}

trim_point_to_segment_dist_sq :: proc(p, a, b: [2]f64) -> f64 {
	edge := b - a
	delta := p - a
	length_sq := edge[0] * edge[0] + edge[1] * edge[1]
	projection := delta[0] * edge[0] + delta[1] * edge[1]
	if projection >= length_sq {
		delta = p - b
	} else if projection > 0 {
		cross := edge[0] * delta[1] - edge[1] * delta[0]
		return cross * cross / length_sq
	}
	return delta[0] * delta[0] + delta[1] * delta[1]
}

trim_loop_classify :: proc(loop: ^Trim_Loop_2D, uv: [2]f64, tol: f64) -> Trim_Class {
	if loop == nil || len(loop.pts) < 3 { return .Outside }
	for d in 0 ..< 2 {
		if uv[d] < loop.bmin[d] - tol || uv[d] > loop.bmax[d] + tol {
			return .Outside
		}
	}
	winding := 0
	a := loop.pts[len(loop.pts) - 1]
	for b in loop.pts {
		if trim_point_to_segment_dist_sq(uv, a, b) <= tol * tol {
			return .On_Boundary
		}
		// Half-open crossings count a shared vertex once and skip horizontal edges.
		if (a[1] <= uv[1]) != (b[1] <= uv[1]) {
			side := (b[0] - a[0]) * (uv[1] - a[1]) - (uv[0] - a[0]) * (b[1] - a[1])
			if b[1] > a[1] && side > 0 {
				winding += 1
			} else if b[1] < a[1] && side < 0 {
				winding -= 1
			}
		}
		a = b
	}
	if winding != 0 { return .Inside }
	return .Outside
}

// Loops use continuous (possibly unwrapped) UV coordinates. Check adjacent
// images at seams, counting each loop once even if multiple images match.
trim_loop_periodic_classify :: proc(loop: ^Trim_Loop_2D, uv, period: [2]f64, tol: f64) -> Trim_Class {
	p := uv
	radius: [2]int
	for span, d in period {
		if span > 0 {
			mid := loop.bmin[d] * 0.5 + loop.bmax[d] * 0.5
			p[d] += math.round((mid - p[d]) / span) * span
			radius[d] = 1
		}
	}
	result := Trim_Class.Outside
	for i in -radius[0] ..= radius[0] {
		for j in -radius[1] ..= radius[1] {
			q := p + [2]f64{f64(i) * period[0], f64(j) * period[1]}
			c := trim_loop_classify(loop, q, tol)
			if c == .On_Boundary { return c }
			if c == .Inside { result = c }
		}
	}
	return result
}

// Unmarked loops alternate by depth. With any explicit hole, each outer
// contributes +1 and each hole -1, so an island restores positive coverage.
trimmed_surface_classify :: proc(ts: ^Trimmed_Surface, uv: [2]f64) -> Trim_Class {
	if ts == nil { return .Outside }
	period: [2]f64
	if ts.u_periodic { period[0] = ts.u_max - ts.u_min }
	if ts.v_periodic { period[1] = ts.v_max - ts.v_min }
	explicit_holes := false
	coverage := 0
	for &loop in ts.loops {
		explicit_holes = explicit_holes || loop.is_hole
		c := trim_loop_periodic_classify(&loop, uv, period, ts.tol)
		if c == .On_Boundary { return c }
		if c == .Inside {
			coverage += -1 if loop.is_hole else 1
		}
	}
	if !explicit_holes { coverage %= 2 }
	if coverage > 0 { return .Inside }
	return .Outside
}

trim_keep_cell :: proc(ts: ^Trimmed_Surface, lo, hi: [2]f64) -> bool {
	c := trimmed_surface_classify(ts, lo + (hi - lo) * 0.5)
	if c != .On_Boundary { return c == .Inside }
	count := 0
	for corner in ([4][2]f64{lo, {hi[0], lo[1]}, hi, {lo[0], hi[1]}}) {
		if trimmed_surface_classify(ts, corner) != .Outside { count += 1 }
	}
	return count >= 3
}

// The caller owns all three slices. Delete each with the supplied allocator.
trimmed_surface_tessellate :: proc(
	ts: ^Trimmed_Surface, nu, nv: int, allocator := context.allocator,
) -> (verts: [][3]f64, norms: [][3]f64, tris: [][3]u32, ok: bool) {
	if ts == nil || validate_tess_grid(ts.surf, nu, nv) != .None ||
	   !(ts.u_max > ts.u_min && ts.v_max > ts.v_min) ||
	   !(ts.u_max - ts.u_min <= max(f64) && ts.v_max - ts.v_min <= max(f64)) ||
	   (nu + 1) > int(max(u32)) / (nv + 1) {
		return nil, nil, nil, false
	}
	stride := nv + 1
	indices := make([]u32, (nu + 1) * stride, allocator)
	defer delete(indices, allocator)
	keep := make([]bool, nu * nv, allocator)
	defer delete(keep, allocator)
	cell_count, vertex_count := 0, 0
	for i in 0 ..< nu {
		u0 := tess_parameter(ts.u_min, ts.u_max, i, nu)
		u1 := tess_parameter(ts.u_min, ts.u_max, i + 1, nu)
		for j in 0 ..< nv {
			v0 := tess_parameter(ts.v_min, ts.v_max, j, nv)
			v1 := tess_parameter(ts.v_min, ts.v_max, j + 1, nv)
			if !trim_keep_cell(ts, {u0, v0}, {u1, v1}) { continue }
			keep[i * nv + j] = true
			cell_count += 1
			k := i * stride + j
			for idx in ([4]int{k, k + stride, k + stride + 1, k + 1}) {
				if indices[idx] == 0 {
					indices[idx] = 1
					vertex_count += 1
				}
			}
		}
	}
	verts = make([][3]f64, vertex_count, allocator)
	norms = make([][3]f64, vertex_count, allocator)
	next := 0
	for i in 0 ..= nu {
		u := tess_parameter(ts.u_min, ts.u_max, i, nu)
		for j in 0 ..= nv {
			v := tess_parameter(ts.v_min, ts.v_max, j, nv)
			vertex, err := tess_vertex(ts.surf, u, v)
			if err != .None {
				delete(verts, allocator)
				delete(norms, allocator)
				return nil, nil, nil, false
			}
			k := i * stride + j
			if indices[k] == 0 { continue }
			indices[k] = u32(next)
			verts[next], norms[next] = vertex.pos, vertex.normal
			next += 1
		}
	}
	tris = make([][3]u32, 2 * cell_count, allocator)
	out := 0
	for kept, cell in keep {
		if !kept { continue }
		k := cell + cell / nv
		a, b := indices[k], indices[k + stride]
		c, d := indices[k + stride + 1], indices[k + 1]
		tris[out] = {a, b, c}
		tris[out + 1] = {a, c, d}
		out += 2
	}
	return verts, norms, tris, true
}
