package brep

import "core:fmt"
import "core:math"
import "core:mem"
import ir "hwcad:ir"

// Role:   Mechanical analytic B-Rep primitives on top of the trimmed B-Rep data model:
//         hollow tubes / bushings (two annular PLANE caps plus outward/inward
//         CYLINDRICAL_SURFACE walls) and stepped counterbore plates (6 PLANE plate faces
//         plus 3 faces per counterbore: upper bore, annular shelf, lower bore), with
//         closed-form volume and surface-area helpers.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_add_cylinder_face,
//         tbrep_make_box, tbrep_destroy) -> trimmed_brep_bool.odin (tbrep_validate_holes,
//         tbrep_circle_uv_loop, tbrep_free_loop_scratch) -> callers that export or
//         tessellate the resulting watertight analytic shell.

// Stepped circular counterbore in a rectangular plate. `center` is in world XY (the same
// frame `tbrep_validate_holes` expects); `hole_r` is the through-hole radius open at the
// bottom face, `cb_r` the wider counterbore radius sunk `cb_depth` below the top face.
TBRep_Counterbore :: struct {
	center:   [2]f64,
	hole_r:   f64,
	cb_r:     f64,
	cb_depth: f64,
}

@(private = "file")
tbmech_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbmech_finite2 :: proc(p: [2]f64) -> bool {
	return tbmech_finite(p[0]) && tbmech_finite(p[1])
}

@(private = "file")
tbmech_finite3 :: proc(p: [3]f64) -> bool {
	return tbmech_finite(p[0]) && tbmech_finite(p[1]) && tbmech_finite(p[2])
}

// Counter-clockwise circular trim loop in a planar face's UV frame (the cap outer loops),
// mirroring tbrep_circle_uv_loop which emits the clockwise hole loops.
@(private = "file")
tbmech_circle_uv_ccw :: proc(center_uv: [2]f64, radius: f64, segs: int, alloc: mem.Allocator) -> [][2]f64 {
	pts := make([][2]f64, segs, alloc)
	if len(pts) != segs {
		return nil
	}
	step := 2.0 * math.PI / f64(segs)
	for i in 0 ..< segs {
		ang := step * f64(i)
		pts[i] = {center_uv[0] + radius * math.cos(ang), center_uv[1] + radius * math.sin(ang)}
	}
	return pts
}

// tbrep_tube_volume returns the closed-form material volume of a hollow cylinder /
// bushing (0 for invalid/non-finite radii or heights).
tbrep_tube_volume :: proc(outer_r, inner_r, h: f64) -> f64 {
	if !tbmech_finite(outer_r) || !tbmech_finite(inner_r) || !tbmech_finite(h) {
		return 0
	}
	if !(inner_r > 0 && inner_r < outer_r && h > 0) {
		return 0
	}
	v := math.PI * (outer_r * outer_r - inner_r * inner_r) * h
	return v if tbmech_finite(v) && v > 0 else 0
}

// tbrep_tube_area returns the closed-form total surface area of a hollow cylinder
// (0 for invalid/non-finite radii or heights).
tbrep_tube_area :: proc(outer_r, inner_r, h: f64) -> f64 {
	if !tbmech_finite(outer_r) || !tbmech_finite(inner_r) || !tbmech_finite(h) {
		return 0
	}
	if !(inner_r > 0 && inner_r < outer_r && h > 0) {
		return 0
	}
	a := 2.0 * math.PI * (outer_r * outer_r - inner_r * inner_r) + 2.0 * math.PI * (outer_r + inner_r) * h
	return a if tbmech_finite(a) && a > 0 else 0
}

// tbrep_make_tube builds a closed 4-face hollow-cylinder / bushing solid along +Z starting
// at `origin`: a +Z annular PLANE cap at `z = oz + h`, a mirrored -Z annular PLANE cap at
// `z = oz`, the outward lateral CYLINDRICAL_SURFACE of radius `outer_r` (same_sense = true)
// and the inward bore CYLINDRICAL_SURFACE of radius `inner_r` (same_sense = false). Both
// caps carry a CCW outer circle of `outer_r` and a CW inner trim loop of `inner_r`.
// Non-finite origin/radii/height, non-positive radii or height, and `inner_r >= outer_r`
// are rejected before any allocation is handed to the caller.
tbrep_make_tube :: proc(
	name: string,
	origin: [3]f64,
	outer_r, inner_r, h: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbmech_finite3(origin) || !tbmech_finite(outer_r) || !tbmech_finite(inner_r) || !tbmech_finite(h) {
		return {}, false
	}
	if !(outer_r > 0 && inner_r > 0 && h > 0) {
		return {}, false
	}
	if !(inner_r < outer_r) {
		return {}, false
	}
	if !tbmech_finite(origin[2] + h) || !tbmech_finite(origin[0] + outer_r) || !tbmech_finite(origin[0] - outer_r) ||
	   !tbmech_finite(origin[1] + outer_r) || !tbmech_finite(origin[1] - outer_r) {
		return {}, false
	}
	n := clamp(segs, 8, 256)

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	// Caps share the same UV discs: top (u, v) = (x - ox, y - oy) and bottom
	// (u, v) = (y - oy, x - ox); both circles are centred on (0, 0), so the outer CCW
	// loop and the inner CW trim loop are identical in both cap frames.
	outer_uv := make([][2]f64, n, alloc)
	if outer_uv == nil {
		return {}, false
	}
	defer delete(outer_uv, alloc)
	inner_uv := make([][2]f64, n, alloc)
	if inner_uv == nil {
		return {}, false
	}
	defer delete(inner_uv, alloc)
	step := 2.0 * math.PI / f64(n)
	for i in 0 ..< n {
		ang := step * f64(i)
		outer_uv[i] = {outer_r * math.cos(ang), outer_r * math.sin(ang)}
		inner_uv[i] = {inner_r * math.cos(-ang), inner_r * math.sin(-ang)}
	}
	hole_uvs := [1][][2]f64{inner_uv[:]}

	ox, oy, oz := origin[0], origin[1], origin[2]
	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 4)

	top_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + h},
		{1, 0, 0},
		{0, 0, 1},
		outer_uv[:],
		hole_uvs[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74755F7A7001)),
	)
	bot_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		outer_uv[:],
		hole_uvs[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74755F7A6E02)),
	)
	outer_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		outer_r,
		h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74755F6F7503)),
	)
	inner_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		inner_r,
		h,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74755F696E04)),
	)
	if !(top_ok && bot_ok && outer_ok && inner_ok) {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// tbrep_counterbore_plate_volume returns the closed-form material volume of a
// `w x d x h` rectangular plate carrying `cbores` (0 for invalid/non-finite inputs).
tbrep_counterbore_plate_volume :: proc(w, d, h: f64, cbores: []TBRep_Counterbore) -> f64 {
	if !tbmech_finite(w) || !tbmech_finite(d) || !tbmech_finite(h) || !(w > 0 && d > 0 && h > 0) {
		return 0
	}
	vol := w * d * h
	for cb in cbores {
		if !tbmech_finite(cb.hole_r) || !tbmech_finite(cb.cb_r) || !tbmech_finite(cb.cb_depth) {
			return 0
		}
		if !(cb.hole_r > 0 && cb.hole_r < cb.cb_r && cb.cb_depth > 0 && cb.cb_depth < h) {
			return 0
		}
		vol -= math.PI * cb.hole_r * cb.hole_r * (h - cb.cb_depth) + math.PI * cb.cb_r * cb.cb_r * cb.cb_depth
	}
	return vol if tbmech_finite(vol) && vol > 0 else 0
}

// tbrep_make_counterbore_plate builds a closed analytic shell for a `size` rectangular
// plate with N stepped circular counterbores (SHCS / M3-M16 mounting plates): one +Z
// PLANE cap with N CW trim loops of radius `cb_r`, one -Z PLANE cap with N mirrored CW
// loops of radius `hole_r`, 4 outer vertical PLANE walls, and per counterbore the upper
// inward CYLINDRICAL_SURFACE (`cb_r`), a +Z annular PLANE shelf at `z = oz + h - cb_depth`
// (`cb_r` outer CCW / `hole_r` inner CW) and the lower inward CYLINDRICAL_SURFACE
// (`hole_r`) — `6 + 3 * N` faces in total. Non-finite origin/size, non-positive extents,
// counterbores with `hole_r >= cb_r` or a `cb_depth` outside `(0, h)`, counterbores
// rejected by tbrep_validate_holes (containment inside the plate with margin
// `TBREP_BOOL_EPS`, or overlapping `cb_r` circles) and allocation failures are reported
// as actionable errors. No counterbores degrades to tbrep_make_box.
tbrep_make_counterbore_plate :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	cbores: []TBRep_Counterbore,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbmech_finite3(origin) {
		return {}, fmt.tprintf("tbrep_make_counterbore_plate: origin %v must be finite in all 3 axes", origin), false
	}
	if !tbmech_finite3(size) || !(size[0] > 0 && size[1] > 0 && size[2] > 0) {
		return {}, fmt.tprintf("tbrep_make_counterbore_plate: size %v must be finite and strictly positive on every axis", size), false
	}
	if !tbmech_finite(origin[0] + size[0]) || !tbmech_finite(origin[1] + size[1]) || !tbmech_finite(origin[2] + size[2]) {
		return {}, fmt.tprintf("tbrep_make_counterbore_plate: origin %v + size %v overflows f64", origin, size), false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	if len(cbores) == 0 {
		plain, plain_ok := tbrep_make_box(name, origin, size, alloc)
		if !plain_ok {
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: no counterbores given and the plain box (origin %v, size %v) could not be built; check the finite origin and strictly positive size",
				origin,
				size,
			), false
		}
		return plain, "", true
	}

	sx, sy, sz := size[0], size[1], size[2]
	for cb, hi in cbores {
		if !tbmech_finite2(cb.center) || !tbmech_finite(cb.hole_r) || !tbmech_finite(cb.cb_r) || !tbmech_finite(cb.cb_depth) {
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: counterbore[%d] must have a finite center, hole_r=%v, cb_r=%v and cb_depth=%v",
				hi,
				cb.hole_r,
				cb.cb_r,
				cb.cb_depth,
			), false
		}
		if !(cb.hole_r > 0) || !(cb.cb_r > 0) {
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: counterbore[%d] hole_r=%v and cb_r=%v must both be strictly positive",
				hi,
				cb.hole_r,
				cb.cb_r,
			), false
		}
		if !(cb.hole_r < cb.cb_r) {
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: counterbore[%d] hole_r=%v must be smaller than cb_r=%v; shrink hole_r or enlarge cb_r",
				hi,
				cb.hole_r,
				cb.cb_r,
			), false
		}
		if !(cb.cb_depth > 0) || !(cb.cb_depth < sz) {
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: counterbore[%d] cb_depth=%v must satisfy 0 < cb_depth < plate height %v",
				hi,
				cb.cb_depth,
				sz,
			), false
		}
	}

	// tbrep_validate_holes takes world-space hole centres, the plate origin and full size:
	// using cb_r as the hole radius enforces both the TBREP_BOOL_EPS plate margin and the
	// non-overlap of every pair of counterbore circles.
	nh := len(cbores)
	cb_holes := make([]TBRep_Hole, nh, alloc)
	if cb_holes == nil {
		return {}, fmt.tprintf("tbrep_make_counterbore_plate: could not allocate %d counterbore validation records", nh), false
	}
	defer delete(cb_holes, alloc)
	for cb, hi in cbores {
		cb_holes[hi] = {center = {cb.center[0], cb.center[1]}, radius = cb.cb_r}
	}
	if verr, vok := tbrep_validate_holes(origin, size, cb_holes); !vok {
		return {}, verr, false
	}

	n := clamp(segs, 8, 128)
	ox, oy, oz := origin[0], origin[1], origin[2]

	top_holes := make([][][2]f64, nh, alloc)
	if top_holes == nil {
		return {}, fmt.tprintf("tbrep_make_counterbore_plate: could not allocate %d top cap trim-loop slots", nh), false
	}
	defer tbrep_free_loop_scratch(top_holes, alloc)
	bot_holes := make([][][2]f64, nh, alloc)
	if bot_holes == nil {
		return {}, fmt.tprintf("tbrep_make_counterbore_plate: could not allocate %d bottom cap trim-loop slots", nh), false
	}
	defer tbrep_free_loop_scratch(bot_holes, alloc)
	shelf_outer := make([][][2]f64, nh, alloc)
	if shelf_outer == nil {
		return {}, fmt.tprintf("tbrep_make_counterbore_plate: could not allocate %d shelf outer trim-loop slots", nh), false
	}
	defer tbrep_free_loop_scratch(shelf_outer, alloc)
	shelf_inner := make([][][2]f64, nh, alloc)
	if shelf_inner == nil {
		return {}, fmt.tprintf("tbrep_make_counterbore_plate: could not allocate %d shelf inner trim-loop slots", nh), false
	}
	defer tbrep_free_loop_scratch(shelf_inner, alloc)

	// Top cap (+Z): (u, v) = (x - ox, y - oy). Bottom cap (-Z): x_dir = (0, 1, 0),
	// z_dir = (0, 0, -1) -> (u, v) = (y - oy, x - ox), so both the top counterbore loops
	// (radius cb_r) and the mirrored bottom through-hole loops (radius hole_r) are CW in
	// their cap UV frames. The stepped shelf is a local +Z frame centred on the bore axis.
	for cb, hi in cbores {
		top_holes[hi] = tbrep_circle_uv_loop({cb.center[0] - ox, cb.center[1] - oy}, cb.cb_r, n, alloc)
		bot_holes[hi] = tbrep_circle_uv_loop({cb.center[1] - oy, cb.center[0] - ox}, cb.hole_r, n, alloc)
		shelf_outer[hi] = tbmech_circle_uv_ccw({0, 0}, cb.cb_r, n, alloc)
		shelf_inner[hi] = tbrep_circle_uv_loop({0, 0}, cb.hole_r, n, alloc)
		if top_holes[hi] == nil || bot_holes[hi] == nil || shelf_outer[hi] == nil || shelf_inner[hi] == nil {
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: could not allocate %d-segment trim loops for counterbore[%d] at (%v, %v) hole_r=%v cb_r=%v",
				n,
				hi,
				cb.center[0],
				cb.center[1],
				cb.hole_r,
				cb.cb_r,
			), false
		}
	}

	r_xy := [4][2]f64{{0, 0}, {sx, 0}, {sx, sy}, {0, sy}}
	r_yx := [4][2]f64{{0, 0}, {sy, 0}, {sy, sx}, {0, sx}}
	r_xz := [4][2]f64{{0, 0}, {sx, 0}, {sx, sz}, {0, sz}}
	r_zx := [4][2]f64{{0, 0}, {sz, 0}, {sz, sx}, {0, sx}}
	r_yz := [4][2]f64{{0, 0}, {sy, 0}, {sy, sz}, {0, sz}}
	r_zy := [4][2]f64{{0, 0}, {sz, 0}, {sz, sy}, {0, sy}}

	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 6 + 3 * nh)

	ok_zp := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + sz},
		{1, 0, 0},
		{0, 0, 1},
		r_xy[:],
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F7A7001)),
	)
	ok_zn := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		r_yx[:],
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F7A6E02)),
	)
	ok_yn := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, -1, 0},
		r_xz[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F796E03)),
	)
	ok_yp := tbrep_add_plane_face(
		&s,
		{ox, oy + sy, oz},
		{0, 0, 1},
		{0, 1, 0},
		r_zx[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F797004)),
	)
	ok_xp := tbrep_add_plane_face(
		&s,
		{ox + sx, oy, oz},
		{0, 1, 0},
		{1, 0, 0},
		r_yz[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F787005)),
	)
	ok_xn := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 0, 1},
		{-1, 0, 0},
		r_zy[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F786E06)),
	)
	if !(ok_zp && ok_zn && ok_yn && ok_yp && ok_xp && ok_xn) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_counterbore_plate: could not build the 6 plate boundary faces for %q (origin %v, size %v); check for a degenerate axis-aligned frame or trim loops",
			name,
			origin,
			size,
		), false
	}

	// Per counterbore: upper inward bore, +Z annular step shelf, lower inward through bore.
	for cb, hi in cbores {
		cx, cy := cb.center[0], cb.center[1]
		z_shelf := oz + sz - cb.cb_depth
		if !(z_shelf > oz) || !(z_shelf < oz + sz) || !(sz - cb.cb_depth > 0) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: counterbore[%d] cb_depth=%v collapses shelf z after rounding",
				hi,
				cb.cb_depth,
			), false
		}
		if !tbrep_add_cylinder_face(
			&s,
			{cx, cy, z_shelf},
			{1, 0, 0},
			{0, 0, 1},
			cb.cb_r,
			cb.cb_depth,
			2.0 * math.PI,
			false,
			ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F757007 ~ u64(hi))),
		) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: could not build the upper counterbore cylinder for counterbore[%d] (center (%v, %v) cb_r=%v, depth %v)",
				hi,
				cx,
				cy,
				cb.cb_r,
				cb.cb_depth,
			), false
		}
		if !tbrep_add_plane_face(
			&s,
			{cx, cy, z_shelf},
			{1, 0, 0},
			{0, 0, 1},
			shelf_outer[hi][:],
			shelf_inner[hi:hi + 1],
			true,
			ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F736808 ~ u64(hi))),
		) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: could not build the annular step shelf for counterbore[%d] (center (%v, %v), z=%v, cb_r=%v, hole_r=%v)",
				hi,
				cx,
				cy,
				z_shelf,
				cb.cb_r,
				cb.hole_r,
			), false
		}
		if !tbrep_add_cylinder_face(
			&s,
			{cx, cy, oz},
			{1, 0, 0},
			{0, 0, 1},
			cb.hole_r,
			sz - cb.cb_depth,
			2.0 * math.PI,
			false,
			ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6362705F6C6F09 ~ u64(hi))),
		) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_counterbore_plate: could not build the lower through-bore cylinder for counterbore[%d] (center (%v, %v) hole_r=%v, depth %v)",
				hi,
				cx,
				cy,
				cb.hole_r,
				sz - cb.cb_depth,
			), false
		}
	}

	want := 6 + 3 * nh
	if len(s.faces) != want {
		got := len(s.faces)
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_counterbore_plate: expected %d faces (6 plate + 3 per counterbore x %d) but built %d",
			want,
			nh,
			got,
		), false
	}
	return s, "", true
}
