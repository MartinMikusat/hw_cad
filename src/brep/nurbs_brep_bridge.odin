package brep

import "core:math"
import "core:mem"
import ir "hwcad:ir"
import "hwcad:nurbs"

// Role:   NURBS <-> trimmed B-Rep bridge. Adds `nurbs.Surface` patches to a
//         `TBRep_Solid` as first-class faces (deep-cloned into
//         `s.nurbs_surfaces` with `s.allocator` so `tbrep_destroy` frees them),
//         keeps the outer/hole UV trim loops in that same allocator, and
//         tessellates a NURBS face by sampling a regular (u, v) grid and
//         clipping cell centroids against the trim loops.
// Wiring: `tbrep_make_bilinear_nurbs_solid_patch` (tests/convenience) or any
//         caller with a `nurbs.Surface` -> `tbrep_add_nurbs_face` ->
//         `tbrep_tessellate_nurbs_face` -> caller-owned `[][3][3]f32` triangles.

@(private = "file")
nbb_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
nbb_finite3 :: proc(p: [3]f64) -> bool {
	return nbb_finite(p[0]) && nbb_finite(p[1]) && nbb_finite(p[2])
}

@(private = "file")
nbb_clone_f64s :: proc(src: []f64, alloc: mem.Allocator) -> []f64 {
	if len(src) == 0 {
		return nil
	}
	dst := make([]f64, len(src), alloc)
	copy(dst, src)
	return dst
}

@(private = "file")
nbb_clone_ctrl :: proc(src: [][3]f64, alloc: mem.Allocator) -> [][3]f64 {
	if len(src) == 0 {
		return nil
	}
	dst := make([][3]f64, len(src), alloc)
	copy(dst, src)
	return dst
}

@(private = "file")
nbb_clone_uv_ring :: proc(src: [][2]f64, alloc: mem.Allocator) -> [][2]f64 {
	if len(src) == 0 {
		return nil
	}
	dst := make([][2]f64, len(src), alloc)
	copy(dst, src)
	return dst
}

@(private = "file")
nbb_knots_sane :: proc(knots: []f64) -> bool {
	if len(knots) == 0 {
		return false
	}
	prev := knots[0]
	if !nbb_finite(prev) {
		return false
	}
	for k in knots[1:] {
		if !nbb_finite(k) || k < prev {
			return false
		}
		prev = k
	}
	return true
}

// Structural validation shared by the add / tessellate entry points. Rejects
// nil-sized control nets, malformed knot vectors, non-positive rational weights
// and non-finite geometry instead of letting a downstream kernel trip on it.
@(private = "file")
nbb_surface_valid :: proc(surf: ^nurbs.Surface) -> bool {
	if surf == nil {
		return false
	}
	du, dv := surf.deg_u, surf.deg_v
	if du < 0 || dv < 0 || du > nurbs.MAX_DEGREE || dv > nurbs.MAX_DEGREE {
		return false
	}
	nu, nv := surf.nu, surf.nv
	if nu <= du || nv <= dv {
		return false
	}
	if len(surf.ctrl) != nu * nv {
		return false
	}
	if len(surf.knots_u) != nu + du + 1 || len(surf.knots_v) != nv + dv + 1 {
		return false
	}
	if !nbb_knots_sane(surf.knots_u) || !nbb_knots_sane(surf.knots_v) {
		return false
	}
	if len(surf.weights) > 0 && len(surf.weights) != nu * nv {
		return false
	}
	for p in surf.ctrl {
		if !nbb_finite3(p) {
			return false
		}
	}
	for w in surf.weights {
		if !nbb_finite(w) || !(w > 0.0) {
			return false
		}
	}
	return true
}

// Active parameter domain of a clamped knot vector: [knots[p], knots[len-p-1]].
@(private = "file")
nbb_knot_domain :: proc(knots: []f64, degree: int) -> (lo, hi: f64, ok: bool) {
	last := len(knots) - degree - 1
	if degree < 0 || last <= degree || last >= len(knots) {
		return 0, 0, false
	}
	lo = knots[degree]
	hi = knots[last]
	if !nbb_finite(lo) || !nbb_finite(hi) || !(hi > lo) {
		return 0, 0, false
	}
	return lo, hi, true
}

// Even-odd ray casting in the UV plane. Vertex `j` trails `i` and the crossing
// test skips horizontal edges, so no division by a zero edge delta happens.
@(private = "file")
nbb_point_in_ring :: proc(ring: [][2]f64, p: [2]f64) -> bool {
	n := len(ring)
	if n < 3 {
		return false
	}
	inside := false
	j := n - 1
	for i in 0 ..< n {
		a := ring[i]
		b := ring[j]
		if (a[1] > p[1]) != (b[1] > p[1]) {
			x_cross := (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
			if p[0] < x_cross {
				inside = !inside
			}
		}
		j = i
	}
	return inside
}

// A UV point is retained when it lies inside some outer loop and outside every
// hole loop; a face without outer loops keeps nothing. Precomputed loop bboxes
// skip ray-casting for loops far from `uv`.
@(private = "file")
nbb_uv_in_trim_bbox :: proc(loops: []TBRep_Loop, bboxes: [][4]f64, uv: [2]f64) -> bool {
	in_outer := false
	for lp, i in loops {
		if !lp.is_outer {
			continue
		}
		bb := bboxes[i]
		if uv[0] < bb[0] || uv[0] > bb[1] || uv[1] < bb[2] || uv[1] > bb[3] {
			continue
		}
		if nbb_point_in_ring(lp.uv_pts, uv) {
			in_outer = true
			break
		}
	}
	if !in_outer {
		return false
	}
	for lp, i in loops {
		if lp.is_outer {
			continue
		}
		bb := bboxes[i]
		if uv[0] < bb[0] || uv[0] > bb[1] || uv[1] < bb[2] || uv[1] > bb[3] {
			continue
		}
		if nbb_point_in_ring(lp.uv_pts, uv) {
			return false
		}
	}
	return true
}

@(private = "file")
nbb_uv_bounds :: proc(ring: [][2]f64) -> (u_min, u_max, v_min, v_max: f64, ok: bool) {
	if len(ring) == 0 {
		return 0, 0, 0, 0, false
	}
	u_min, u_max = ring[0][0], ring[0][0]
	v_min, v_max = ring[0][1], ring[0][1]
	for p in ring[1:] {
		u_min = min(u_min, p[0])
		u_max = max(u_max, p[0])
		v_min = min(v_min, p[1])
		v_max = max(v_max, p[1])
	}
	if !nbb_finite(u_min) || !nbb_finite(u_max) || !nbb_finite(v_min) || !nbb_finite(v_max) {
		return 0, 0, 0, 0, false
	}
	if !(u_max > u_min) || !(v_max > v_min) {
		return 0, 0, 0, 0, false
	}
	return u_min, u_max, v_min, v_max, true
}

// Adds `surf` to `s` as a `.NURBS` face. The patch is deep-copied with
// `s.allocator` (the same allocator `tbrep_destroy` uses when it calls
// `nurbs.surface_destroy` on each entry of `nurbs_surfaces`), and the trim
// loops are copied with that allocator too. With an empty `outer_uv` the
// implicit rectangular loop is the full knot domain, giving an untrimmed patch.
tbrep_add_nurbs_face :: proc(
	s: ^TBRep_Solid,
	surf: nurbs.Surface,
	outer_uv: [][2]f64 = nil,
	hole_uvs: [][][2]f64 = nil,
	same_sense := true,
	id: ir.Entity_Id = 0,
) -> bool {
	if s == nil {
		return false
	}
	if len(surf.ctrl) == 0 || len(surf.knots_u) == 0 || len(surf.knots_v) == 0 {
		return false
	}
	surf_local := surf
	if !nbb_surface_valid(&surf_local) {
		return false
	}

	alloc := s.allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	// Trim loop inputs: all rings need >= 3 finite vertices, else the face would
	// silently tessellate as if untrimmed.
	for p in outer_uv {
		if !nbb_finite(p[0]) || !nbb_finite(p[1]) {
			return false
		}
	}
	if len(outer_uv) > 0 && len(outer_uv) < 3 {
		return false
	}
	for h in hole_uvs {
		if len(h) < 3 {
			return false
		}
		for p in h {
			if !nbb_finite(p[0]) || !nbb_finite(p[1]) {
				return false
			}
		}
	}

	// Parameter bounds: always intersect trim loop bounds with the active knot
	// domain so out-of-domain parameters cannot silently clamp and pancake.
	du0, du1, dok_u := nbb_knot_domain(surf.knots_u, surf.deg_u)
	dv0, dv1, dok_v := nbb_knot_domain(surf.knots_v, surf.deg_v)
	if !dok_u || !dok_v {
		return false
	}
	u_min, u_max, v_min, v_max := du0, du1, dv0, dv1
	if len(outer_uv) > 0 {
		bu0, bu1, bv0, bv1, bok := nbb_uv_bounds(outer_uv)
		if !bok {
			return false
		}
		u_min = max(bu0, du0)
		u_max = min(bu1, du1)
		v_min = max(bv0, dv0)
		v_max = min(bv1, dv1)
		if !(u_max > u_min) || !(v_max > v_min) {
			return false
		}
	}

	// Deep clone: the clone owns its slices under `alloc` and records `alloc`, which
	// is exactly what `nurbs.surface_destroy` deletes with.
	clone := surf
	clone.knots_u = nbb_clone_f64s(surf.knots_u, alloc)
	clone.knots_v = nbb_clone_f64s(surf.knots_v, alloc)
	clone.ctrl = nbb_clone_ctrl(surf.ctrl, alloc)
	clone.weights = nbb_clone_f64s(surf.weights, alloc)
	clone.allocator = alloc
	if clone.knots_u == nil || clone.knots_v == nil || clone.ctrl == nil {
		nurbs.surface_destroy(&clone)
		return false
	}
	if len(surf.weights) > 0 && clone.weights == nil {
		nurbs.surface_destroy(&clone)
		return false
	}

	// Build the loops before mutating `s` so a failure leaves it untouched.
	loops := make([]TBRep_Loop, 1 + len(hole_uvs), alloc)
	if loops == nil {
		nurbs.surface_destroy(&clone)
		return false
	}

	// Resolve face_id before loop ids so faces using the default id=0 get unique
	// deterministic loop provenance.
	face_id := id
	if face_id == 0 {
		face_id = ir.Entity_Id(ir.hash64_mix(u64(len(s.faces)) ~ ir.hash64_string(s.name)))
	}

	outer_src := outer_uv
	implicit_buf: [4][2]f64
	if len(outer_uv) == 0 {
		// Implicit rectangular loop, CCW in (u, v).
		implicit_buf[0] = [2]f64{u_min, v_min}
		implicit_buf[1] = [2]f64{u_max, v_min}
		implicit_buf[2] = [2]f64{u_max, v_max}
		implicit_buf[3] = [2]f64{u_min, v_max}
		outer_src = implicit_buf[:]
	}
	outer_copy := nbb_clone_uv_ring(outer_src, alloc)
	if outer_copy == nil {
		delete(loops, alloc)
		nurbs.surface_destroy(&clone)
		return false
	}
	loops[0] = TBRep_Loop{
		uv_pts    = outer_copy,
		is_outer  = true,
		entity_id = ir.Entity_Id(ir.hash64_mix(u64(face_id) ~ 0x101)),
	}
	for h, hi in hole_uvs {
		hcopy := nbb_clone_uv_ring(h, alloc)
		if hcopy == nil {
			for k in 0 ..< 1 + hi {
				delete(loops[k].uv_pts, alloc)
			}
			delete(loops, alloc)
			nurbs.surface_destroy(&clone)
			return false
		}
		loops[1 + hi] = TBRep_Loop{
			uv_pts    = hcopy,
			is_outer  = false,
			entity_id = ir.Entity_Id(ir.hash64_mix(u64(face_id) ~ u64(0x200 + hi))),
		}
	}

	if cap(s.nurbs_surfaces) == 0 {
		s.nurbs_surfaces = make([dynamic]nurbs.Surface, 0, 4, alloc)
	}
	nurbs_index := len(s.nurbs_surfaces)
	append(&s.nurbs_surfaces, clone)

	if cap(s.faces) == 0 {
		s.faces = make([dynamic]TBRep_Face, 0, 8, alloc)
	}
	append(&s.faces, TBRep_Face{
		id          = face_id,
		surf_kind   = .NURBS,
		nurbs_index = nurbs_index,
		same_sense  = same_sense,
		loops       = loops,
		u_min       = u_min,
		u_max       = u_max,
		v_min       = v_min,
		v_max       = v_max,
	})
	return true
}

// Tessellates NURBS face `face_idx` over `[u_min, u_max] x [v_min, v_max]` on a
// regular (u_segs+1) x (v_segs+1) sample grid, keeping cells whose UV centroid
// survives the trim loops. Triangles are returned in `allocator` (caller-owned);
// winding is reversed for a reversed face sense and cells touching a non-finite
// sample are dropped.
tbrep_tessellate_nurbs_face :: proc(
	s: ^TBRep_Solid,
	face_idx: int,
	u_segs := 16,
	v_segs := 16,
	allocator := context.allocator,
) -> (tris: [][3][3]f32, ok: bool) {
	if s == nil || face_idx < 0 || face_idx >= len(s.faces) {
		return nil, false
	}
	if u_segs < 1 || v_segs < 1 {
		return nil, false
	}
	face := &s.faces[face_idx]
	if face.surf_kind != .NURBS {
		return nil, false
	}
	idx := face.nurbs_index
	if idx < 0 || idx >= len(s.nurbs_surfaces) {
		return nil, false
	}
	surf := &s.nurbs_surfaces[idx]
	if !nbb_surface_valid(surf) {
		return nil, false
	}
	if !nbb_finite(face.u_min) || !nbb_finite(face.u_max) {
		return nil, false
	}
	if !nbb_finite(face.v_min) || !nbb_finite(face.v_max) {
		return nil, false
	}
	if !(face.u_max > face.u_min) || !(face.v_max > face.v_min) {
		return nil, false
	}

	nu := u_segs + 1
	nv := v_segs + 1

	grid_u := make([]f64, nu, context.temp_allocator)
	grid_v := make([]f64, nv, context.temp_allocator)
	pts := make([][3]f64, nu * nv, context.temp_allocator)
	live := make([]bool, nu * nv, context.temp_allocator)
	if grid_u == nil || grid_v == nil || pts == nil || live == nil {
		return nil, false
	}

	du_step := (face.u_max - face.u_min) / f64(u_segs)
	dv_step := (face.v_max - face.v_min) / f64(v_segs)
	for i in 0 ..< nu {
		grid_u[i] = face.u_min + du_step * f64(i)
	}
	for j in 0 ..< nv {
		grid_v[j] = face.v_min + dv_step * f64(j)
	}
	// Snap final grid coordinates to exact domain bounds (avoids ULP overshoot).
	grid_u[nu - 1] = face.u_max
	grid_v[nv - 1] = face.v_max

	// `nbb_surface_valid` already verified degree <= MAX_DEGREE, lengths and knot
	// monotonicity, so the unchecked kernel skips redundant per-sample scans.
	for i in 0 ..< nu {
		for j in 0 ..< nv {
			smp, err := nurbs.surface_eval_sample_unchecked(surf, grid_u[i], grid_v[j])
			k := i * nv + j
			if err == .None && nbb_finite3(smp.pos) {
				pts[k] = smp.pos
				live[k] = true
			}
		}
	}

	// Precompute per-loop UV bounding boxes once before scanning cells.
	loop_bboxes := make([][4]f64, len(face.loops), context.temp_allocator)
	for lp, li in face.loops {
		if len(lp.uv_pts) == 0 {
			loop_bboxes[li] = {1, 0, 1, 0}
			continue
		}
		bu0, bu1 := lp.uv_pts[0][0], lp.uv_pts[0][0]
		bv0, bv1 := lp.uv_pts[0][1], lp.uv_pts[0][1]
		for p in lp.uv_pts[1:] {
			bu0 = min(bu0, p[0])
			bu1 = max(bu1, p[0])
			bv0 = min(bv0, p[1])
			bv1 = max(bv1, p[1])
		}
		loop_bboxes[li] = {bu0, bu1, bv0, bv1}
	}

	out := make([dynamic][3][3]f32, 0, u_segs * v_segs * 2, allocator)
	if out == nil {
		return nil, false
	}
	for i in 0 ..< u_segs {
		for j in 0 ..< v_segs {
			cuv := [2]f64{(grid_u[i] + grid_u[i + 1]) * 0.5, (grid_v[j] + grid_v[j + 1]) * 0.5}
			if !nbb_uv_in_trim_bbox(face.loops, loop_bboxes, cuv) {
				continue
			}
			k00 := i * nv + j
			k10 := (i + 1) * nv + j
			k01 := i * nv + j + 1
			k11 := (i + 1) * nv + j + 1
			if !live[k00] || !live[k10] || !live[k11] || !live[k01] {
				continue
			}
			p00 := nbb_to_f32_3(pts[k00])
			p10 := nbb_to_f32_3(pts[k10])
			p01 := nbb_to_f32_3(pts[k01])
			p11 := nbb_to_f32_3(pts[k11])
			t0 := [3][3]f32{p00, p10, p11} if face.same_sense else [3][3]f32{p00, p11, p10}
			t1 := [3][3]f32{p00, p11, p01} if face.same_sense else [3][3]f32{p00, p01, p11}
			if nbb_tri_area2(t0) > 1e-24 {
				append(&out, t0)
			}
			if nbb_tri_area2(t1) > 1e-24 {
				append(&out, t1)
			}
		}
	}
	if len(out) == 0 {
		delete(out)
		return nil, false
	}
	return out[:], true
}

@(private = "file")
nbb_tri_area2 :: proc(t: [3][3]f32) -> f64 {
	e1x := f64(t[1][0] - t[0][0])
	e1y := f64(t[1][1] - t[0][1])
	e1z := f64(t[1][2] - t[0][2])
	e2x := f64(t[2][0] - t[0][0])
	e2y := f64(t[2][1] - t[0][1])
	e2z := f64(t[2][2] - t[0][2])
	cx := e1y*e2z - e1z*e2y
	cy := e1z*e2x - e1x*e2z
	cz := e1x*e2y - e1y*e2x
	return cx*cx + cy*cy + cz*cz
}

@(private = "file")
nbb_to_f32_3 :: proc(p: [3]f64) -> [3]f32 {
	return [3]f32{f32(p[0]), f32(p[1]), f32(p[2])}
}

// Convenience builder: a degree-(1,1) polynomial (bilinear) B-spline patch over
// the four corners, `p00` at (u=0, v=0), `p10` at (1, 0), `p01` at (0, 1) and
// `p11` at (1, 1), added untrimmed as the first NURBS face of the solid.
tbrep_make_bilinear_nurbs_solid_patch :: proc(
	name: string,
	p00, p10, p01, p11: [3]f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	if !nbb_finite3(p00) || !nbb_finite3(p10) || !nbb_finite3(p01) || !nbb_finite3(p11) {
		return {}, false
	}
	// Reject degenerate corners: they would give a zero-area, unorientable patch.
	edge_u := [3]f64{p10[0] - p00[0], p10[1] - p00[1], p10[2] - p00[2]}
	edge_v := [3]f64{p01[0] - p00[0], p01[1] - p00[1], p01[2] - p00[2]}
	cx := edge_u[1] * edge_v[2] - edge_u[2] * edge_v[1]
	cy := edge_u[2] * edge_v[0] - edge_u[0] * edge_v[2]
	cz := edge_u[0] * edge_v[1] - edge_u[1] * edge_v[0]
	area2 := cx * cx + cy * cy + cz * cz
	if !(area2 > 1e-24) {
		return {}, false
	}

	ctrl := make([][3]f64, 4, alloc)
	ctrl[0] = p00 // (u=0, v=0)
	ctrl[1] = p01 // (u=0, v=1)
	ctrl[2] = p10 // (u=1, v=0)
	ctrl[3] = p11 // (u=1, v=1)
	knots := []f64{0.0, 0.0, 1.0, 1.0}
	knots_u := make([]f64, 4, alloc)
	knots_v := make([]f64, 4, alloc)
	copy(knots_u, knots)
	copy(knots_v, knots)

	surf := nurbs.Surface{
		deg_u     = 1,
		deg_v     = 1,
		nu        = 2,
		nv        = 2,
		knots_u   = knots_u,
		knots_v   = knots_v,
		ctrl      = ctrl,
		weights   = nil,
		allocator = alloc,
	}

	tbrep_init(&s, name, alloc)
	if !tbrep_add_nurbs_face(&s, surf, nil, nil, true, 0) {
		nurbs.surface_destroy(&surf)
		tbrep_destroy(&s)
		return {}, false
	}
	// `tbrep_add_nurbs_face` deep-copied the patch; the scratch one is now ours to free.
	nurbs.surface_destroy(&surf)
	return s, true
}
