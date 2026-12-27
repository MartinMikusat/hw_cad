package brep

import "core:math"
import "core:slice"
import "hwcad:mesh"

// Role: Exact f64 plane-solid splitter. Slices one watertight mesh.Tri_Mesh by an arbitrary plane
// (origin, normal) into two closed halves with triangulated planar cross-section caps. No BSP, no
// tree: one linear triangle pass clips the straddling triangles along exact f64 crossings, chains
// the cut segments into closed 2D loops, and ear-clips each loop (with hole bridging) back into
// both caps. Every predicate is f64; f32 is only the storage format of the input and the output.
// Wiring: Consumes mesh.Tri_Mesh / mesh.mesh_from_triangles / mesh.mesh_destroy. Sibling of
// bvh_bool_split.odin (that path needs two meshes plus a BVH, this one needs one mesh and a plane).

// Doubled-area / cross-product floor for "is this corner real" decisions, in mm^2.
BPS_AREA_TOL :: 1e-12
// Endpoint-matching grid used to chain cut segments (1e-4 mm).
BPS_QUANT_SCALE :: 1e4
// Greedy fallback radius when two adjacent halves round a shared crossing point into the same
// cell under a different rounding path. Four quantization cells wide: any point that really is the
// same crossing lands well inside this, and anything farther is a genuinely different vertex.
BPS_SNAP_TOL :: 4.0 / BPS_QUANT_SCALE
// Loop-closure radius in mm. Tight on purpose: a watertight mesh closes a contour exactly, so a
// loose radius would only risk stopping a contour at a nearby but distinct vertex.
BPS_CLOSE_TOL :: 1e-6
// Two f64 points closer than this (mm) are the same cut point, so a clip that lands a crossing
// point on an existing corner emits three vertices instead of a degenerate quad.
BPS_SAME_EPS :: 1e-10

Plane_Split_Result :: struct {
	// Above the plane ((p - origin) . n >= 0), closed, outward winding.
	pos: mesh.Tri_Mesh,
	// Below the plane ((p - origin) . n <= 0), closed, outward winding.
	neg: mesh.Tri_Mesh,
	// Total cross-section cap area in mm^2.
	cut_area: f64,
	// Number of directed intersection segments found on the cut plane.
	cut_segs: int,
	// Number of closed contour loops extracted from those segments.
	cap_loops: int,
}

// ---------------------------------------------------------------------------------------------
// Local f64 vector helpers (every file-private helper is bps_-prefixed)
// ---------------------------------------------------------------------------------------------

@(private = "file")
bps_sub :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

@(private = "file")
bps_scale :: #force_inline proc(v: [3]f64, s: f64) -> [3]f64 {
	return [3]f64{v[0] * s, v[1] * s, v[2] * s}
}

@(private = "file")
bps_dot :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
bps_cross :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

@(private = "file")
bps_len :: #force_inline proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
}

@(private = "file")
bps_lerp :: #force_inline proc(a, b: [3]f64, s: f64) -> [3]f64 {
	return [3]f64{
		a[0] + (b[0] - a[0]) * s,
		a[1] + (b[1] - a[1]) * s,
		a[2] + (b[2] - a[2]) * s,
	}
}

@(private = "file")
bps_dist2 :: #force_inline proc(a, b: [3]f64) -> f64 {
	d := bps_sub(a, b)
	return bps_dot(d, d)
}

// core:math has no is_finite; NaN fails every comparison and the magnitude test catches +-Inf.
@(private = "file")
bps_finite :: #force_inline proc(x: f64) -> bool {
	return x == x && math.abs(x) < math.INF_F64
}

@(private = "file")
bps_vec_finite :: #force_inline proc(v: [3]f64) -> bool {
	return bps_finite(v[0]) && bps_finite(v[1]) && bps_finite(v[2])
}

@(private = "file")
bps_to_f32 :: #force_inline proc(v: [3]f64) -> [3]f32 {
	return [3]f32{f32(v[0]), f32(v[1]), f32(v[2])}
}

@(private = "file")
bps_tri_f32 :: #force_inline proc(t: [3][3]f64) -> [3][3]f32 {
	return [3][3]f32{bps_to_f32(t[0]), bps_to_f32(t[1]), bps_to_f32(t[2])}
}

@(private = "file")
bps_tri_area :: #force_inline proc(a, b, c: [3]f64) -> f64 {
	return 0.5 * bps_len(bps_cross(bps_sub(b, a), bps_sub(c, a)))
}

// 2D helpers on the cut plane, in the orthonormal (u, v) frame where u x v = n.
@(private = "file")
bps_cross2 :: #force_inline proc(a, b: [2]f64) -> f64 {
	return a[0] * b[1] - a[1] * b[0]
}

@(private = "file")
bps_sub2 :: #force_inline proc(a, b: [2]f64) -> [2]f64 {
	return [2]f64{a[0] - b[0], a[1] - b[1]}
}

@(private = "file")
bps_dot2 :: #force_inline proc(a, b: [2]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1]
}

@(private = "file")
bps_same_point :: #force_inline proc(a, b: [3]f64) -> bool {
	return bps_dist2(a, b) <= BPS_SAME_EPS * BPS_SAME_EPS
}

// `d >= 0` on the pos side, `d <= 0` on the neg side (shared plane points belong to both).
@(private = "file")
bps_inside :: #force_inline proc(d: f64, keep_pos: bool) -> bool {
	if keep_pos {
		return d >= 0
	}
	return d <= 0
}

// ---------------------------------------------------------------------------------------------
// Cut-plane frame and 2D points
// ---------------------------------------------------------------------------------------------

@(private = "file")
BPS_Frame :: struct {
	o: [3]f64,
	u: [3]f64,
	v: [3]f64,
}

@(private = "file")
BPS_Pt :: struct {
	p: [3]f64,
	x: f64,
	y: f64,
}

@(private = "file")
BPS_QP :: struct {
	x, y: i64,
}

@(private = "file")
BPS_Cell :: struct {
	q:  BPS_QP,
	si: int,
}

@(private = "file")
BPS_Seg :: struct {
	a:  [3]f64,
	b:  [3]f64,
	qa: BPS_QP,
	qb: BPS_QP,
}

@(private = "file")
BPS_Loop :: struct {
	pts: [dynamic]BPS_Pt,
	// Signed area in the (u, v) frame: > 0 outer (CCW from +n), < 0 hole (CW from +n).
	area: f64,
}

// Orthonormal in-plane basis around `origin`: u = normalize(cross(ref, n)), v = cross(n, u), so
// (u, v, n) is right-handed and positive 2D area means counter-clockwise seen from +n.
@(private = "file")
bps_basis :: proc(n: [3]f64) -> (u: [3]f64, v: [3]f64) {
	ax := math.abs(n[0])
	ay := math.abs(n[1])
	az := math.abs(n[2])
	ref: [3]f64 = {1, 0, 0}
	if ay <= ax && ay <= az {
		ref = [3]f64{0, 1, 0}
	} else if az <= ax && az <= ay {
		ref = [3]f64{0, 0, 1}
	}
	c := bps_cross(ref, n)
	cl := bps_len(c)
	if cl <= 0 {
		// Unreachable for a unit n, but a degenerate basis must never emit NaNs.
		return [3]f64{1, 0, 0}, [3]f64{0, 1, 0}
	}
	u = bps_scale(c, 1.0 / cl)
	v = bps_cross(n, u)
	return u, v
}

@(private = "file")
bps_mkpt :: #force_inline proc(f: BPS_Frame, p: [3]f64) -> BPS_Pt {
	d := bps_sub(p, f.o)
	return BPS_Pt{p = p, x = bps_dot(d, f.u), y = bps_dot(d, f.v)}
}

@(private = "file")
bps_qpt :: #force_inline proc(p: [3]f64, frame: BPS_Frame, scale: f64) -> BPS_QP {
	d := bps_sub(p, frame.o)
	x := bps_dot(d, frame.u) * scale
	y := bps_dot(d, frame.v) * scale
	// Clamp before the i64 cast: a non-finite or huge coordinate would make i64(math.round(...))
	// undefined (trap or wrap), and a wrapped key silently welds two distant points together.
	if !bps_finite(x) {
		x = 0
	} else if math.abs(x) > 1e14 {
		x = 1e14 if x > 0 else -1e14
	}
	if !bps_finite(y) {
		y = 0
	} else if math.abs(y) > 1e14 {
		y = 1e14 if y > 0 else -1e14
	}
	return BPS_QP{
		x = i64(math.round(x)),
		y = i64(math.round(y)),
	}
}

// ---------------------------------------------------------------------------------------------
// Triangle access and clipping
// ---------------------------------------------------------------------------------------------

// Triangle corners as f64, indices clamped so a partially repaired mesh degrades into a
// degenerate (never a crashing) triangle.
@(private = "file")
bps_tri_verts :: proc(m: ^mesh.Tri_Mesh, t: int) -> [3][3]f64 {
	out: [3][3]f64
	vc := len(m.vx)
	b := t * 3
	for k in 0 ..< 3 {
		i := int(m.idx[b + k])
		if i < 0 || i >= vc {
			i = 0
		}
		out[k] = [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
	}
	return out
}

// Sutherland-Hodgman clip of one triangle by the cut plane, keeping one half. The crossing points
// are passed in (not recomputed) so both halves sample bit-identical f64 points. Winding is
// preserved, so the emitted fragments keep the source triangle's outward orientation.
@(private = "file")
bps_clip_tri :: proc(
	p: [3][3]f64,
	d: [3]f64,
	cross_pt: [3][3]f64,
	keep_pos: bool,
	out: ^[4][3]f64,
) -> int {
	n := 0
	for k in 0 ..< 3 {
		i := k
		j := (k + 1) % 3
		in_i := bps_inside(d[i], keep_pos)
		in_j := bps_inside(d[j], keep_pos)
		if in_i && n < 4 {
			if n == 0 || !bps_same_point(out^[n - 1], p[i]) {
				out^[n] = p[i]
				n += 1
			}
		}
		if in_i != in_j && n < 4 {
			if n == 0 || !bps_same_point(out^[n - 1], cross_pt[k]) {
				out^[n] = cross_pt[k]
				n += 1
			}
		}
	}
	// A crossing point that landed on the first corner closes the ring degenerately.
	if n >= 2 && bps_same_point(out^[0], out^[n - 1]) {
		n -= 1
	}
	return n
}

// ---------------------------------------------------------------------------------------------
// Loop extraction
// ---------------------------------------------------------------------------------------------

@(private = "file")
bps_cell_less :: proc(a, b: BPS_Cell) -> bool {
	if a.q.x != b.q.x {
		return a.q.x < b.q.x
	}
	if a.q.y != b.q.y {
		return a.q.y < b.q.y
	}
	return a.si < b.si
}

// Direction of one cut segment in the (u, v) frame.
@(private = "file")
bps_seg_dir2 :: #force_inline proc(frame: BPS_Frame, s: BPS_Seg) -> [2]f64 {
	d := bps_sub(s.b, s.a)
	return [2]f64{bps_dot(d, frame.u), bps_dot(d, frame.v)}
}

// Continuation search from one chain endpoint. Among the unused segments starting in `key` this
// picks the smallest left turn relative to `prev_dir` (turn angles map to [0, 2pi), so a straight
// continuation beats any reversal), instead of taking whichever index the cell sort happens to
// list first. That matters at a vertex where more than two segments share a quantized cell.
@(private = "file")
bps_find_start :: proc(
	cells: []BPS_Cell,
	segs: []BPS_Seg,
	key: BPS_QP,
	used: []bool,
	frame: BPS_Frame,
	prev_dir: [2]f64,
) -> int {
	lo := 0
	hi := len(cells)
	for lo < hi {
		mid := (lo + hi) / 2
		if bps_cell_less(cells[mid], BPS_Cell{q = key, si = -1}) {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	best := -1
	best_turn := math.INF_F64
	for i := lo; i < len(cells); i += 1 {
		if cells[i].q != key {
			break
		}
		si := cells[i].si
		if used[si] {
			continue
		}
		dir := bps_seg_dir2(frame, segs[si])
		turn := math.PI
		if dir[0] != 0 || dir[1] != 0 {
			turn = math.atan2(bps_cross2(prev_dir, dir), bps_dot2(prev_dir, dir))
			if turn < 0 {
				turn += 2 * math.PI
			}
		}
		// Ties keep the first candidate in sorted cell order, so the result stays deterministic.
		if turn < best_turn {
			best_turn = turn
			best = si
		}
	}
	return best
}

// Greedy nearest-start fallback for the (rare) case where the two halves of a shared crossing
// point quantize into different cells.
@(private = "file")
bps_find_nearest :: proc(segs: []BPS_Seg, used: []bool, p: [3]f64, tol: f64) -> int {
	best := -1
	best_d := tol * tol
	for s in 0 ..< len(segs) {
		if used[s] {
			continue
		}
		d := bps_dist2(segs[s].a, p)
		if d < best_d {
			best_d = d
			best = s
		}
	}
	return best
}

@(private = "file")
bps_loop_area :: proc(pts: []BPS_Pt) -> f64 {
	n := len(pts)
	if n < 3 {
		return 0
	}
	s: f64 = 0
	j := n - 1
	for i in 0 ..< n {
		s += pts[j].x * pts[i].y - pts[i].x * pts[j].y
		j = i
	}
	return s * 0.5
}

// ---------------------------------------------------------------------------------------------
// 2D polygon predicates and triangulation
// ---------------------------------------------------------------------------------------------

@(private = "file")
bps_point_in_poly :: proc(p: [2]f64, poly: []BPS_Pt) -> bool {
	n := len(poly)
	if n < 3 {
		return false
	}
	inside := false
	j := n - 1
	for i in 0 ..< n {
		yi := poly[i].y
		yj := poly[j].y
		if (yi > p.y) != (yj > p.y) {
			t := (p.y - yi) / (yj - yi)
			xin := poly[i].x + (poly[j].x - poly[i].x) * t
			if p.x < xin {
				inside = !inside
			}
		}
		j = i
	}
	return inside
}

// A probe point strictly inside a hole ring (hole winding is CW: area < 0). A short inward step
// from a convex corner along the interior bisector, validated by a containment test against the
// ring itself. `pts[0]` sits exactly on the boundary, where containment against a candidate outer
// loop is ambiguous, so the probe must never be a boundary vertex.
@(private = "file")
bps_hole_probe :: proc(pts: []BPS_Pt) -> (probe: [2]f64, ok: bool) {
	n := len(pts)
	if n < 3 {
		return {0, 0}, false
	}
	cx, cy := 0.0, 0.0
	for k in 0 ..< n {
		cx += pts[k].x
		cy += pts[k].y
	}
	cx /= f64(n)
	cy /= f64(n)
	for k in 0 ..< n {
		a := pts[(k + n - 1) % n]
		b := pts[k]
		c := pts[(k + 1) % n]
		cr := (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
		// CW ring: only a negative turn is a convex corner.
		if cr >= -BPS_AREA_TOL {
			continue
		}
		e0x := a.x - b.x
		e0y := a.y - b.y
		e1x := c.x - b.x
		e1y := c.y - b.y
		l0 := math.sqrt(e0x * e0x + e0y * e0y)
		l1 := math.sqrt(e1x * e1x + e1y * e1y)
		if l0 <= 0 || l1 <= 0 {
			continue
		}
		bx := e0x / l0 + e1x / l1
		by := e0y / l0 + e1y / l1
		bl := math.sqrt(bx * bx + by * by)
		if bl <= 0 {
			continue
		}
		step := 0.05 * min(l0, l1)
		p := [2]f64{b.x + bx / bl * step, b.y + by / bl * step}
		if !bps_finite(p[0]) || !bps_finite(p[1]) {
			continue
		}
		if bps_point_in_poly(p, pts) {
			return p, true
		}
	}
	// No usable convex corner (degenerate collar): the centroid is the next best strict-inside
	// candidate, still validated against the ring.
	cp := [2]f64{cx, cy}
	if bps_finite(cp[0]) && bps_finite(cp[1]) && bps_point_in_poly(cp, pts) {
		return cp, true
	}
	return {0, 0}, false
}

// Strictly inside (boundary contact does not count), so duplicated bridge vertices never block an
// ear.
@(private = "file")
bps_point_in_tri :: proc(p: BPS_Pt, a, b, c: BPS_Pt) -> bool {
	d1 := (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x)
	if d1 <= BPS_AREA_TOL {
		return false
	}
	d2 := (c.x - b.x) * (p.y - b.y) - (c.y - b.y) * (p.x - b.x)
	if d2 <= BPS_AREA_TOL {
		return false
	}
	d3 := (a.x - c.x) * (p.y - c.y) - (a.y - c.y) * (p.x - c.x)
	return d3 > BPS_AREA_TOL
}

// Proper (transversal) crossing only: shared endpoints and touching stay free, which is exactly
// what a bridge needs.
@(private = "file")
bps_seg_cross :: proc(a, b, c, d: [2]f64) -> bool {
	ba := bps_sub2(b, a)
	dc := bps_sub2(d, c)
	d1 := bps_cross2(ba, bps_sub2(c, a))
	d2 := bps_cross2(ba, bps_sub2(d, a))
	if !((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) {
		return false
	}
	d3 := bps_cross2(dc, bps_sub2(a, c))
	d4 := bps_cross2(dc, bps_sub2(b, c))
	return (d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)
}

@(private = "file")
bps_seg_crosses_ring :: proc(a, b: [2]f64, ring: []BPS_Pt) -> bool {
	n := len(ring)
	if n < 2 {
		return false
	}
	j := n - 1
	for i in 0 ..< n {
		c := [2]f64{ring[j].x, ring[j].y}
		d := [2]f64{ring[i].x, ring[i].y}
		if bps_seg_cross(a, b, c, d) {
			return true
		}
		j = i
	}
	return false
}

@(private = "file")
bps_emit_cap :: proc(poly: []BPS_Pt, i0, i1, i2: int, out_tris: ^[dynamic][3][3]f64) {
	a := poly[i0]
	b := poly[i1]
	c := poly[i2]
	cr := (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
	if math.abs(cr) <= BPS_AREA_TOL {
		return
	}
	append(out_tris, [3][3]f64{a.p, b.p, c.p})
}

// Fast, exact, T-junction-free cap for convex rings (including rings with collinear side
// midpoints): a centroid fan keeps every single boundary vertex intact with zero slivers.
@(private = "file")
bps_try_convex_fan :: proc(poly: []BPS_Pt, idx: []int, out_tris: ^[dynamic][3][3]f64) -> bool {
	rem := len(idx)
	if rem < 3 {
		return false
	}
	has_pos := false
	for k in 0 ..< rem {
		a := poly[idx[(k + rem - 1) % rem]]
		b := poly[idx[k]]
		c := poly[idx[(k + 1) % rem]]
		cr := (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
		if cr < -BPS_AREA_TOL {
			return false
		}
		if cr > BPS_AREA_TOL {
			has_pos = true
		}
	}
	if !has_pos {
		return false
	}
	cx, cy := 0.0, 0.0
	cp: [3]f64
	inv_n := 1.0 / f64(rem)
	for k in 0 ..< rem {
		pk := poly[idx[k]]
		cx += pk.x
		cy += pk.y
		cp += pk.p
	}
	cp *= inv_n
	cx *= inv_n
	cy *= inv_n
	for k in 0 ..< rem {
		a := poly[idx[k]]
		b := poly[idx[(k + 1) % rem]]
		cr := (a.x - cx) * (b.y - cy) - (a.y - cy) * (b.x - cx)
		if cr > BPS_AREA_TOL {
			append(out_tris, [3][3]f64{cp, a.p, b.p})
		}
	}
	return true
}

// Ear clipping for a general (convex or concave) simple CCW polygon. Convex rings (or convex
// remainders) finish through a centroid fan so collinear midpoints never punch T-junctions.
// Returns false when the polygon defeats the clipper (guard exhausted, or no ear and no collinear
// corner to drop): the caller must then treat the cap as missing instead of trusting a fan over an
// unverified remainder, which would emit overlapping cap triangles.
@(private = "file")
bps_ear_clip :: proc(poly: []BPS_Pt, out_tris: ^[dynamic][3][3]f64, alloc: type_of(context.allocator)) -> bool {
	n := len(poly)
	if n < 3 {
		return true
	}
	idx := make([]int, n, alloc)
	defer delete(idx, alloc)
	rem := n
	for k in 0 ..< n {
		idx[k] = k
	}
	guard := 0
	for rem > 3 {
		if bps_try_convex_fan(poly, idx[:rem], out_tris) {
			return true
		}
		guard += 1
		if guard > n * 3 + 16 {
			return false
		}
		clipped := false
		for k in 0 ..< rem {
			i0 := idx[(k + rem - 1) % rem]
			i1 := idx[k]
			i2 := idx[(k + 1) % rem]
			a := poly[i0]
			b := poly[i1]
			c := poly[i2]
			cr := (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
			if cr <= BPS_AREA_TOL {
				continue
			}
			blocked := false
			for m in 0 ..< rem {
				v := idx[m]
				if v == i0 || v == i1 || v == i2 {
					continue
				}
				// Skip duplicate bridge-seam copies of the ear's own three corners.
				pv := poly[v]
				if (math.abs(pv.x - a.x) <= 1e-9 && math.abs(pv.y - a.y) <= 1e-9) ||
				   (math.abs(pv.x - b.x) <= 1e-9 && math.abs(pv.y - b.y) <= 1e-9) ||
				   (math.abs(pv.x - c.x) <= 1e-9 && math.abs(pv.y - c.y) <= 1e-9) {
					continue
				}
				if bps_point_in_tri(pv, a, b, c) {
					blocked = true
					break
				}
			}
			if blocked {
				continue
			}
			bps_emit_cap(poly, i0, i1, i2, out_tris)
			for m in k ..< rem - 1 {
				idx[m] = idx[m + 1]
			}
			rem -= 1
			clipped = true
			break
		}
		if clipped {
			continue
		}
		// No ear: remove a degenerate (collinear) corner so bridge vertices cannot stall us.
		dropped := false
		for k in 0 ..< rem {
			i0 := idx[(k + rem - 1) % rem]
			i1 := idx[k]
			i2 := idx[(k + 1) % rem]
			a := poly[i0]
			b := poly[i1]
			c := poly[i2]
			cr := (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
			if math.abs(cr) > BPS_AREA_TOL {
				continue
			}
			for m in k ..< rem - 1 {
				idx[m] = idx[m + 1]
			}
			rem -= 1
			dropped = true
			break
		}
		if !dropped {
			return false
		}
	}
	if rem >= 3 {
		for k in 1 ..< rem - 1 {
			bps_emit_cap(poly, idx[0], idx[k], idx[k + 1], out_tris)
		}
	}
	return true
}

// Splices one CW hole into a CCW polygon through the shortest bridge whose endpoints can see each
// other, turning an annulus into a single simple polygon that plain ear clipping can handle.
// Returns false (hole left out) when no bridge exists, which keeps the caller allocation-safe.
@(private = "file")
bps_merge_hole :: proc(
	outer: ^[dynamic]BPS_Pt,
	hole: []BPS_Pt,
	peers: [][]BPS_Pt,
	alloc: type_of(context.allocator),
) -> bool {
	on := len(outer)
	hn := len(hole)
	if on < 3 || hn < 3 {
		return false
	}
	best_i := -1
	best_j := -1
	best_d := math.INF_F64
	for i in 0 ..< on {
		ai := [2]f64{outer[i].x, outer[i].y}
		for j in 0 ..< hn {
			bj := [2]f64{hole[j].x, hole[j].y}
			dx := ai[0] - bj[0]
			dy := ai[1] - bj[1]
			d := dx * dx + dy * dy
			if d >= best_d {
				continue
			}
			if bps_seg_crosses_ring(ai, bj, outer[:]) {
				continue
			}
			blocked := false
			for peer in peers {
				if bps_seg_crosses_ring(ai, bj, peer) {
					blocked = true
					break
				}
			}
			if blocked {
				continue
			}
			best_d = d
			best_i = i
			best_j = j
		}
	}
	if best_i < 0 || best_j < 0 {
		return false
	}
	rest := make([dynamic]BPS_Pt, 0, on + hn + 2, alloc)
	defer delete(rest)
	for k in 0 ..= best_i {
		append(&rest, outer[k])
	}
	for k in 0 ..= hn {
		append(&rest, hole[(best_j + k) % hn])
	}
	append(&rest, outer[best_i])
	for k in best_i + 1 ..< on {
		append(&rest, outer[k])
	}
	clear(outer)
	for p in rest {
		append(outer, p)
	}
	return true
}

// ---------------------------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------------------------

// Exact f64 plane-solid split. `normal` need not be unit length. `eps` only decides which side a
// triangle that touches the plane without straddling it belongs to; triangles that truly straddle
// are always clipped on their exact linear crossings.
split_mesh_by_plane :: proc(
	m: ^mesh.Tri_Mesh,
	origin: [3]f64,
	normal: [3]f64,
	eps := 1e-7,
	allocator := context.allocator,
) -> (res: Plane_Split_Result, ok: bool) {
	if m == nil {
		return {}, false
	}
	if m.tri_count <= 0 || len(m.idx) < m.tri_count * 3 {
		return {}, false
	}
	vc := len(m.vx)
	if vc == 0 || len(m.vy) < vc || len(m.vz) < vc {
		return {}, false
	}
	if !bps_vec_finite(origin) || !bps_vec_finite(normal) {
		return {}, false
	}
	nl := bps_len(normal)
	if !bps_finite(nl) || nl <= 0 {
		return {}, false
	}
	n := bps_scale(normal, 1.0 / nl)
	bu, bv := bps_basis(n)
	frame := BPS_Frame{o = origin, u = bu, v = bv}
	if !bps_finite(eps) || !(eps > 0) {
		return {}, false
	}
	tol := eps

	pos_tris := make([dynamic][3][3]f64, 0, m.tri_count + 32, allocator)
	neg_tris := make([dynamic][3][3]f64, 0, m.tri_count + 32, allocator)
	segs := make([dynamic]BPS_Seg, 0, 64, allocator)

	// -----------------------------------------------------------------------------------------
	// 1-3. Classify and clip every triangle, recording the directed cut segments.
	// -----------------------------------------------------------------------------------------
	pos_poly: [4][3]f64
	neg_poly: [4][3]f64
	for t in 0 ..< m.tri_count {
		p := bps_tri_verts(m, t)
		d: [3]f64
		d[0] = bps_dot(bps_sub(p[0], origin), n)
		d[1] = bps_dot(bps_sub(p[1], origin), n)
		d[2] = bps_dot(bps_sub(p[2], origin), n)
		// A non-finite sample (NaN vertex, overflowed plane distance) has no side: route it
		// nowhere rather than letting the comparisons below drop it into neg_tris.
		if !bps_finite(d[0]) || !bps_finite(d[1]) || !bps_finite(d[2]) {
			continue
		}
		dmin := min(d[0], min(d[1], d[2]))
		dmax := max(d[0], max(d[1], d[2]))

		if dmin >= -tol && dmax <= tol {
			// Fully coplanar: the triangle is a sliver of both surfaces, so each half needs its
			// own copy (opposite winding for neg) or both halves stay open along the plane.
			append(&pos_tris, p)
			append(&neg_tris, [3][3]f64{p[2], p[1], p[0]})
			continue
		}
		if dmin >= -tol {
			append(&pos_tris, p)
			// If exactly one edge lies on the cut plane (two vertices within tol, third strictly
			// positive), emit that edge once from the pos side so diagonal splits passing right
			// through mesh edges still close their cap loop cleanly.
			on0 := math.abs(d[0]) <= tol
			on1 := math.abs(d[1]) <= tol
			on2 := math.abs(d[2]) <= tol
			on_n := int(on0) + int(on1) + int(on2)
			if on_n == 2 {
				c0, c1: [3]f64
				if on0 && on1 {
					c0, c1 = p[0], p[1]
				} else if on1 && on2 {
					c0, c1 = p[1], p[2]
				} else {
					c0, c1 = p[2], p[0]
				}
				if bps_dist2(c0, c1) > BPS_AREA_TOL * BPS_AREA_TOL {
					nt := bps_cross(bps_sub(p[1], p[0]), bps_sub(p[2], p[0]))
					if bps_len(nt) > 0 {
						e := bps_sub(c1, c0)
						start, end := c0, c1
						if bps_dot(bps_cross(n, e), nt) > 0 {
							start, end = c1, c0
						}
						append(&segs, BPS_Seg{
							a = start,
							b = end,
							qa = bps_qpt(start, frame, BPS_QUANT_SCALE),
							qb = bps_qpt(end, frame, BPS_QUANT_SCALE),
						})
					}
				}
			}
			continue
		}
		if dmax <= tol {
			append(&neg_tris, p)
			continue
		}
		if !(dmax > tol && dmin < -tol) {
			// Unreachable by construction; keep the fragment on its dominant side, never drop it.
			if dmax >= -dmin {
				append(&pos_tris, p)
			} else {
				append(&neg_tris, p)
			}
			continue
		}

		// Exact crossing points per edge, canonical order a->b, b->c, c->a: both halves and the
		// neighbouring triangle sample the same expression, so the loops chain bit-exactly.
		cross_pt: [3][3]f64
		for k in 0 ..< 3 {
			ei := k
			ej := (k + 1) % 3
			if d[ei] == d[ej] {
				cross_pt[k] = p[ei]
			} else {
				s := clamp(d[ei] / (d[ei] - d[ej]), 0.0, 1.0)
				cross_pt[k] = bps_lerp(p[ei], p[ej], s)
			}
		}

		np := bps_clip_tri(p, d, cross_pt, true, &pos_poly)
		if np >= 3 {
			for k in 1 ..< np - 1 {
				t0, t1, t2 := pos_poly[0], pos_poly[k], pos_poly[k + 1]
				if bps_len(bps_cross(bps_sub(t1, t0), bps_sub(t2, t0))) > BPS_AREA_TOL {
					append(&pos_tris, [3][3]f64{t0, t1, t2})
				}
			}
		}
		nn := bps_clip_tri(p, d, cross_pt, false, &neg_poly)
		if nn >= 3 {
			for k in 1 ..< nn - 1 {
				t0, t1, t2 := neg_poly[0], neg_poly[k], neg_poly[k + 1]
				if bps_len(bps_cross(bps_sub(t1, t0), bps_sub(t2, t0))) > BPS_AREA_TOL {
					append(&neg_tris, [3][3]f64{t0, t1, t2})
				}
			}
		}

		// The two on-plane points where the pos half gained a crossing vertex.
		cp: [2][3]f64
		ncp := 0
		for k in 0 ..< 3 {
			ei := k
			ej := (k + 1) % 3
			if (d[ei] >= 0) != (d[ej] >= 0) {
				if ncp < 2 {
					cp[ncp] = cross_pt[k]
					ncp += 1
				}
			}
		}
		if ncp != 2 {
			continue
		}
		if bps_dist2(cp[0], cp[1]) <= BPS_AREA_TOL * BPS_AREA_TOL {
			continue
		}
		// Orient the segment so the solid interior stays on its left in the (u, v) frame: the
		// interior of the half lies on the -outward-normal side of this face, so flip until
		// cross(n, e) . Nt < 0 holds.
		nt := bps_cross(bps_sub(p[1], p[0]), bps_sub(p[2], p[0]))
		ntl := bps_len(nt)
		if ntl <= 0 {
			continue
		}
		e := bps_sub(cp[1], cp[0])
		sgn := bps_dot(bps_cross(n, e), nt)
		start := cp[0]
		end := cp[1]
		if sgn > 0 {
			start = cp[1]
			end = cp[0]
		}
		append(&segs, BPS_Seg{
			a = start,
			b = end,
			qa = bps_qpt(start, frame, BPS_QUANT_SCALE),
			qb = bps_qpt(end, frame, BPS_QUANT_SCALE),
		})
	}

	res.cut_segs = len(segs)

	// -----------------------------------------------------------------------------------------
	// 4. Chain the directed 2D segments into closed loops.
	// -----------------------------------------------------------------------------------------
	loops := make([dynamic]BPS_Loop, 0, 8, allocator)
	nseg := len(segs)
	cap_ok := true
	if nseg > 0 {
		used := make([]bool, nseg, allocator)
		cells := make([]BPS_Cell, nseg, allocator)
		for si in 0 ..< nseg {
			cells[si] = BPS_Cell{q = segs[si].qa, si = si}
		}
		slice.sort_by(cells, bps_cell_less)

		for s in 0 ..< nseg {
			if used[s] {
				continue
			}
			used[s] = true
			lp := BPS_Loop{pts = make([dynamic]BPS_Pt, 0, 16, allocator)}
			append(&lp.pts, bps_mkpt(frame, segs[s].a))
			cur := segs[s].b
			cur_q := segs[s].qb
			head := segs[s].a
			prev_dir := bps_seg_dir2(frame, segs[s])
			closed := false
			for guard := 0; guard < nseg + 1; guard += 1 {
				// Closing test is geometric and tight: on a watertight mesh the last segment
				// ends exactly on the first one. Matching quantized cells alone must not close a
				// loop, or a contour can stop at a distinct vertex that shares one cell.
				if len(lp.pts) >= 3 {
					if bps_dist2(cur, head) <= BPS_CLOSE_TOL * BPS_CLOSE_TOL {
						closed = true
						break
					}
				}
				next := bps_find_start(cells, segs[:], cur_q, used, frame, prev_dir)
				if next < 0 {
					next = bps_find_nearest(segs[:], used, cur, BPS_SNAP_TOL)
				}
				if next < 0 {
					break
				}
				used[next] = true
				append(&lp.pts, bps_mkpt(frame, segs[next].a))
				prev_dir = bps_seg_dir2(frame, segs[next])
				cur = segs[next].b
				cur_q = segs[next].qb
			}
			if closed && len(lp.pts) >= 3 {
				lp.area = bps_loop_area(lp.pts[:])
				append(&loops, lp)
			} else {
				cap_ok = false
				delete(lp.pts)
			}
		}
		delete(cells, allocator)
		delete(used, allocator)
	}

	// -----------------------------------------------------------------------------------------
	// 5-6. Merge holes into their outer loops, ear-clip, and emit caps onto both halves.
	// -----------------------------------------------------------------------------------------
	n_loops := len(loops)
	hole_parent := make([]int, n_loops, allocator)
	for li in 0 ..< n_loops {
		hole_parent[li] = -1
	}
	for li in 0 ..< n_loops {
		if loops[li].area >= -BPS_AREA_TOL {
			continue
		}
		best := -1
		best_area := math.INF_F64
		// Probe strictly inside the hole: a boundary vertex (pts[0]) is ambiguous under the
		// containment test and can pick the wrong parent when loops touch.
		probe, have_probe := bps_hole_probe(loops[li].pts[:])
		if !have_probe {
			cap_ok = false
			continue
		}
		for lj in 0 ..< n_loops {
			if loops[lj].area <= BPS_AREA_TOL {
				continue
			}
			if loops[lj].area >= best_area {
				continue
			}
			if bps_point_in_poly(probe, loops[lj].pts[:]) {
				best_area = loops[lj].area
				best = lj
			}
		}
		if best < 0 {
			cap_ok = false
		}
		hole_parent[li] = best
	}
	res.cap_loops = n_loops

	cap_tris := make([dynamic][3][3]f64, 0, 32, allocator)
	for oi in 0 ..< n_loops {
		if loops[oi].area <= BPS_AREA_TOL {
			continue
		}
		mine := make([dynamic]int, 0, 8, allocator)
		for li in 0 ..< n_loops {
			if hole_parent[li] == oi {
				append(&mine, li)
			}
		}
		merged := make([dynamic]BPS_Pt, 0, len(loops[oi].pts) + 16, allocator)
		for k in 0 ..< len(loops[oi].pts) {
			append(&merged, loops[oi].pts[k])
		}
		if len(mine) > 0 {
			peers := make([][]BPS_Pt, len(mine), allocator)
			for k in 0 ..< len(mine) {
				peers[k] = loops[mine[k]].pts[:]
			}
			for k in 0 ..< len(mine) {
				// A hole that cannot be bridged leaves this cap incomplete: report it instead of
				// emitting a silently unperforated outer face.
				if !bps_merge_hole(&merged, loops[mine[k]].pts[:], peers, allocator) {
					cap_ok = false
					break
				}
			}
			delete(peers, allocator)
		}
		if !bps_ear_clip(merged[:], &cap_tris, allocator) {
			cap_ok = false
		}
		delete(merged)
		delete(mine)
	}

	for tri in cap_tris {
		// Cap of the neg half faces +n (the loop winding already matches); the pos cap is the
		// same triangles reversed, so it faces -n.
		append(&neg_tris, tri)
		append(&pos_tris, [3][3]f64{tri[2], tri[1], tri[0]})
		res.cut_area += bps_tri_area(tri[0], tri[1], tri[2])
	}

	// -----------------------------------------------------------------------------------------
	// 7-8. Build both halves, then release every scratch allocation.
	// -----------------------------------------------------------------------------------------
	pos32 := make([dynamic][3][3]f32, 0, len(pos_tris), allocator)
	for tri in pos_tris {
		append(&pos32, bps_tri_f32(tri))
	}
	neg32 := make([dynamic][3][3]f32, 0, len(neg_tris), allocator)
	for tri in neg_tris {
		append(&neg32, bps_tri_f32(tri))
	}
	res.pos = mesh.mesh_from_triangles(pos32[:], allocator, true)
	res.neg = mesh.mesh_from_triangles(neg32[:], allocator, true)

	delete(pos32)
	delete(neg32)
	delete(pos_tris)
	delete(neg_tris)
	delete(segs)
	delete(cap_tris)
	delete(hole_parent, allocator)
	for &lp in loops {
		delete(lp.pts)
	}
	delete(loops)

	// Both halves were still built (the geometry is usable and the caller frees it), but an
	// incomplete cap or a bailed triangulation is never reported as success.
	return res, cap_ok
}

// Releases both halves of a split result and zeroes the record.
plane_split_result_destroy :: proc(res: ^Plane_Split_Result) {
	if res == nil {
		return
	}
	mesh.mesh_destroy(&res.pos)
	mesh.mesh_destroy(&res.neg)
	res^ = {}
}
