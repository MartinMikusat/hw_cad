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

trim_is_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

// Usable knot domain [knots[deg], knots[n]] of one axis. Reports false for a
// malformed or non-finite axis instead of returning a poisoned interval.
trim_domain_bounds :: proc(knots: []f64, deg, n: int) -> (lo, hi: f64, ok: bool) {
	if deg < 0 || n < 0 || len(knots) < n + deg + 1 { return 0, 0, false }
	lo, hi = knots[deg], knots[n]
	return lo, hi, trim_is_finite(lo) && trim_is_finite(hi) && hi > lo
}

trim_loop_make :: proc(pts: [][2]f64, is_hole: bool, allocator := context.allocator) -> Trim_Loop_2D {
	loop := Trim_Loop_2D{is_hole = is_hole}
	n := len(pts)
	if n == 0 { return loop }
	for n > 1 && pts[n - 1] == pts[0] {
		n -= 1
	}
	// A non-finite vertex would poison the bbox and the shoelace sum, so report
	// the loop as empty (pts stays nil) rather than propagating NaN downstream.
	for p in pts[:n] {
		if !(trim_is_finite(p[0]) && trim_is_finite(p[1])) {
			return Trim_Loop_2D{is_hole = is_hole}
		}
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
	// Non-finite queries or tolerances can never be answered reliably.
	if !(trim_is_finite(uv[0]) && trim_is_finite(uv[1]) && trim_is_finite(tol)) { return .Outside }
	safe_tol := max(tol, 0)
	for d in 0 ..< 2 {
		if uv[d] < loop.bmin[d] - safe_tol || uv[d] > loop.bmax[d] + safe_tol {
			return .Outside
		}
	}
	winding := 0
	a := loop.pts[len(loop.pts) - 1]
	for b in loop.pts {
		if trim_point_to_segment_dist_sq(uv, a, b) <= safe_tol * safe_tol {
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
	if loop == nil || len(loop.pts) < 3 { return .Outside }
	if !(trim_is_finite(uv[0]) && trim_is_finite(uv[1]) && trim_is_finite(tol)) { return .Outside }
	safe_tol := max(tol, 0)
	p := uv
	radius: [2]int
	for span, d in period {
		if !(span > 0) || !trim_is_finite(span) { continue }
		mid := loop.bmin[d] * 0.5 + loop.bmax[d] * 0.5
		p[d] += math.round((mid - p[d]) / span) * span
		// Neighbour images only change the answer when the aligned query sits on
		// the loop bbox edge, or when the loop is wider than half a period and the
		// closest image is ambiguous. Otherwise the probe is a single classify.
		near_edge := p[d] >= loop.bmin[d] - safe_tol && p[d] <= loop.bmax[d] + safe_tol
		wide := (loop.bmax[d] - loop.bmin[d]) > span * 0.5
		if near_edge || wide { radius[d] = 1 }
	}
	result := Trim_Class.Outside
	for i in -radius[0] ..= radius[0] {
		for j in -radius[1] ..= radius[1] {
			q := p + [2]f64{f64(i) * period[0], f64(j) * period[1]}
			c := trim_loop_classify(loop, q, safe_tol)
			if c == .On_Boundary { return c }
			if c == .Inside { result = c }
		}
	}
	return result
}

// Wrap period per axis: the surface's full knot domain when a surface is
// attached (a trimmed window is only a sub-range of it), else the window span.
trimmed_surface_period :: proc(ts: ^Trimmed_Surface) -> [2]f64 {
	period: [2]f64
	if ts == nil { return period }
	window := [2]f64{ts.u_max - ts.u_min, ts.v_max - ts.v_min}
	periodic := [2]bool{ts.u_periodic, ts.v_periodic}
	for d in 0 ..< 2 {
		if !periodic[d] { continue }
		span, have_span := window[d], false
		if ts.surf != nil {
			knots := ts.surf.knots_u if d == 0 else ts.surf.knots_v
			deg := ts.surf.deg_u if d == 0 else ts.surf.deg_v
			count := ts.surf.nu if d == 0 else ts.surf.nv
			lo, hi, valid := trim_domain_bounds(knots, deg, count)
			if valid {
				span, have_span = hi - lo, true
			}
		}
		if !have_span || !trim_is_finite(span) { span = window[d] }
		if trim_is_finite(span) && span > 0 { period[d] = span }
	}
	return period
}

// Unmarked loops alternate by depth. With any explicit hole, each outer
// contributes +1 and each hole -1, so an island restores positive coverage.
trimmed_surface_classify :: proc(ts: ^Trimmed_Surface, uv: [2]f64) -> Trim_Class {
	if ts == nil { return .Outside }
	period := trimmed_surface_period(ts)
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
	if c == .Inside { return true }
	corners := [4][2]f64{lo, {hi[0], lo[1]}, hi, {lo[0], hi[1]}}
	if c == .On_Boundary {
		count := 0
		for corner in corners {
			if trimmed_surface_classify(ts, corner) != .Outside { count += 1 }
		}
		return count >= 3
	}
	// Symmetric fallback: an outside center can still belong to a cell that is
	// mostly covered (e.g. a loop corner cutting through it). Keep it when at
	// least three corners are strictly inside so those slivers are not dropped.
	count := 0
	for corner in corners {
		if trimmed_surface_classify(ts, corner) == .Inside { count += 1 }
	}
	return count >= 3
}

// The caller owns all three slices. Delete each with the supplied allocator.
trimmed_surface_tessellate :: proc(
	ts: ^Trimmed_Surface, nu, nv: int, allocator := context.allocator,
) -> (verts: [][3]f64, norms: [][3]f64, tris: [][3]u32, ok: bool) {
	if ts == nil || validate_tess_grid(ts.surf, nu, nv) != .None ||
	   !trim_is_finite(ts.u_min) || !trim_is_finite(ts.u_max) ||
	   !trim_is_finite(ts.v_min) || !trim_is_finite(ts.v_max) ||
	   !(ts.u_max > ts.u_min && ts.v_max > ts.v_min) ||
	   !trim_is_finite(ts.tol) || ts.tol < 0 ||
	   !(ts.u_max - ts.u_min <= max(f64) && ts.v_max - ts.v_min <= max(f64)) ||
	   (nu + 1) > int(max(u32)) / (nv + 1) {
		return nil, nil, nil, false
	}
	// Keep the requested window inside the surface knot domain, allowing a tiny
	// relative slack that is clamped back onto the domain endpoints.
	u_lo, u_hi, u_ok := trim_domain_bounds(ts.surf.knots_u, ts.surf.deg_u, ts.surf.nu)
	v_lo, v_hi, v_ok := trim_domain_bounds(ts.surf.knots_v, ts.surf.deg_v, ts.surf.nv)
	if !u_ok || !v_ok { return nil, nil, nil, false }
	u_slack := 1e-9 * (u_hi - u_lo)
	v_slack := 1e-9 * (v_hi - v_lo)
	if ts.u_min < u_lo - u_slack || ts.u_max > u_hi + u_slack ||
	   ts.v_min < v_lo - v_slack || ts.v_max > v_hi + v_slack {
		return nil, nil, nil, false
	}
	u_min, u_max := clamp(ts.u_min, u_lo, u_hi), clamp(ts.u_max, u_lo, u_hi)
	v_min, v_max := clamp(ts.v_min, v_lo, v_hi), clamp(ts.v_max, v_lo, v_hi)
	if !(u_max > u_min && v_max > v_min) { return nil, nil, nil, false }
	stride := nv + 1
	// Sample the grid parameters once instead of 2*nu*nv times.
	us := make([]f64, nu + 1, context.temp_allocator)
	defer delete(us, context.temp_allocator)
	vs := make([]f64, nv + 1, context.temp_allocator)
	defer delete(vs, context.temp_allocator)
	for i in 0 ..= nu { us[i] = tess_parameter(u_min, u_max, i, nu) }
	for j in 0 ..= nv { vs[j] = tess_parameter(v_min, v_max, j, nv) }
	indices := make([]u32, (nu + 1) * stride, allocator)
	defer delete(indices, allocator)
	used := make([]bool, (nu + 1) * stride, allocator)
	defer delete(used, allocator)
	keep := make([]bool, nu * nv, allocator)
	defer delete(keep, allocator)
	// Union AABB of the usable loops, dilated by tol, to reject far cells cheaply.
	box_min, box_max: [2]f64
	have_box := false
	for &loop in ts.loops {
		if len(loop.pts) < 3 { continue }
		if !have_box {
			box_min, box_max = loop.bmin, loop.bmax
			have_box = true
			continue
		}
		for d in 0 ..< 2 {
			box_min[d] = min(box_min[d], loop.bmin[d])
			box_max[d] = max(box_max[d], loop.bmax[d])
		}
	}
	// Periodic seams classify through neighbouring loop images, so the box
	// shortcut is only sound when neither axis wraps.
	box_active := have_box && !ts.u_periodic && !ts.v_periodic
	if box_active {
		for d in 0 ..< 2 {
			box_min[d] -= ts.tol
			box_max[d] += ts.tol
		}
	}
	cell_count, vertex_count := 0, 0
	for i in 0 ..< nu {
		u0, u1 := us[i], us[i + 1]
		for j in 0 ..< nv {
			v0, v1 := vs[j], vs[j + 1]
			if box_active &&
			   (u1 < box_min[0] || u0 > box_max[0] || v1 < box_min[1] || v0 > box_max[1]) {
				continue
			}
			if !trim_keep_cell(ts, {u0, v0}, {u1, v1}) { continue }
			keep[i * nv + j] = true
			cell_count += 1
			k := i * stride + j
			for idx in ([4]int{k, k + stride, k + stride + 1, k + 1}) {
				if !used[idx] {
					used[idx] = true
					vertex_count += 1
				}
			}
		}
	}
	verts = make([][3]f64, vertex_count, allocator)
	norms = make([][3]f64, vertex_count, allocator)
	next := 0
	for i in 0 ..= nu {
		for j in 0 ..= nv {
			k := i * stride + j
			// Vertices of rejected cells are never evaluated, so unused exterior or
			// hole grid points (collapsed poles, degenerate normals) cannot abort a
			// face whose kept cells stay in the interior.
			if !used[k] { continue }
			vertex, err := tess_vertex(ts.surf, us[i], vs[j])
			if err != .None {
				delete(verts, allocator)
				delete(norms, allocator)
				return nil, nil, nil, false
			}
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
