package brep

import "core:fmt"
import "core:math"
import "core:mem"
import ir "hwcad:ir"

// Role:   Analytic B-Rep flange / boss mechanical primitives on top of the trimmed
//         B-Rep data model: a stepped coaxial flanged bushing (3 annular PLANE faces +
//         3 CYLINDRICAL_SURFACE faces) and a rectangular plate with one raised coaxial
//         boss and full through-bore (7 PLANE faces + 2 CYLINDRICAL_SURFACE faces),
//         plus closed-form volume and surface-area helpers for the flanged bushing.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_add_cylinder_face,
//         tbrep_destroy) -> trimmed_brep_bool.odin (tbrep_circle_uv_loop) -> callers that
//         export or tessellate the resulting watertight analytic shell.

@(private = "file")
tbfl_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbfl_finite2 :: proc(p: [2]f64) -> bool {
	return tbfl_finite(p[0]) && tbfl_finite(p[1])
}

@(private = "file")
tbfl_finite3 :: proc(p: [3]f64) -> bool {
	return tbfl_finite(p[0]) && tbfl_finite(p[1]) && tbfl_finite(p[2])
}

// Counter-clockwise circular loop in a planar face's UV frame (the annular face outer
// loops), opposite the clockwise hole loops emitted by tbrep_circle_uv_loop.
@(private = "file")
tbfl_circle_uv_ccw :: proc(center_uv: [2]f64, radius: f64, segs: int, alloc: mem.Allocator) -> [][2]f64 {
	pts := make([][2]f64, segs, alloc)
	if len(pts) != segs {
		return nil
	}
	for i in 0 ..< segs {
		ang := 2.0 * math.PI * f64(i) / f64(segs)
		pts[i] = {center_uv[0] + radius * math.cos(ang), center_uv[1] + radius * math.sin(ang)}
	}
	return pts
}

// tbrep_flange_bushing_volume returns the closed-form material volume of a stepped
// coaxial flanged bushing: the flange disk of radius `flange_r` and height `flange_h`,
// plus the raised boss of radius `boss_r` and height `boss_h`, minus the full through
// bore of radius `bore_r` spanning both heights.
tbrep_flange_bushing_volume :: proc(flange_r, boss_r, bore_r, flange_h, boss_h: f64) -> f64 {
	return math.PI * (flange_r * flange_r * flange_h + boss_r * boss_r * boss_h - bore_r * bore_r * (flange_h + boss_h))
}

// tbrep_flange_bushing_area returns the closed-form total surface area of the stepped
// flanged bushing: the three annular horizontal faces (bottom, flange shoulder, boss
// top), the flange and boss outer lateral walls, and the full through-bore wall.
tbrep_flange_bushing_area :: proc(flange_r, boss_r, bore_r, flange_h, boss_h: f64) -> f64 {
	return 2.0 * math.PI * (flange_r * flange_r - bore_r * bore_r) +
		2.0 * math.PI * flange_r * flange_h +
		2.0 * math.PI * boss_r * boss_h +
		2.0 * math.PI * bore_r * (flange_h + boss_h)
}

// tbrep_make_flange_bushing builds a closed 6-face stepped coaxial flanged bushing
// along +Z starting at `origin`: a mirrored -Z annular PLANE bottom cap at `z = oz`,
// an outward +Z CYLINDRICAL_SURFACE flange wall of `flange_r` over `[oz, oz+flange_h]`,
// a +Z annular PLANE flange shoulder at `z = oz + flange_h`, an outward +Z
// CYLINDRICAL_SURFACE boss wall of `boss_r` over `[oz + flange_h, oz + flange_h + boss_h]`,
// a +Z annular PLANE boss top at `z = oz + flange_h + boss_h`, and the inward +Z
// CYLINDRICAL_SURFACE through-bore of `bore_r` over the full height. Non-finite
// origin/radii/heights, non-positive radii/heights, and radii that do not satisfy
// `bore_r < boss_r < flange_r` are rejected before any solid is returned.
tbrep_make_flange_bushing :: proc(
	name: string,
	origin: [3]f64,
	flange_r, boss_r, bore_r, flange_h, boss_h: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbfl_finite3(origin) || !tbfl_finite(flange_r) || !tbfl_finite(boss_r) || !tbfl_finite(bore_r) ||
	   !tbfl_finite(flange_h) || !tbfl_finite(boss_h) {
		return {}, false
	}
	if !(flange_r > 0 && boss_r > 0 && bore_r > 0 && flange_h > 0 && boss_h > 0) {
		return {}, false
	}
	if !(bore_r < boss_r && boss_r < flange_r) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	z_shoulder := oz + flange_h
	z_top := z_shoulder + boss_h
	if !tbfl_finite(z_shoulder) || !tbfl_finite(z_top) {
		return {}, false
	}
	n := clamp(segs, 8, 256)

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	flange_uv := tbfl_circle_uv_ccw({0, 0}, flange_r, n, alloc)
	if flange_uv == nil {
		return {}, false
	}
	defer delete(flange_uv, alloc)
	boss_uv := tbfl_circle_uv_ccw({0, 0}, boss_r, n, alloc)
	if boss_uv == nil {
		return {}, false
	}
	defer delete(boss_uv, alloc)
	bore_uv := tbrep_circle_uv_loop({0, 0}, bore_r, n, alloc)
	if bore_uv == nil {
		return {}, false
	}
	defer delete(bore_uv, alloc)

	bore_holes := [1][][2]f64{bore_uv[:]}
	boss_holes := [1][][2]f64{boss_uv[:]}

	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 6)

	ok_bot := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		flange_uv[:],
		bore_holes[:],
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:flange:-z", name))),
	)
	ok_flange_cyl := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		flange_r,
		flange_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:flange:outer", name))),
	)
	ok_shoulder := tbrep_add_plane_face(
		&s,
		{ox, oy, z_shoulder},
		{1, 0, 0},
		{0, 0, 1},
		flange_uv[:],
		boss_holes[:],
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:flange:shoulder", name))),
	)
	ok_boss_cyl := tbrep_add_cylinder_face(
		&s,
		{ox, oy, z_shoulder},
		{1, 0, 0},
		{0, 0, 1},
		boss_r,
		boss_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:flange:boss", name))),
	)
	ok_top := tbrep_add_plane_face(
		&s,
		{ox, oy, z_top},
		{1, 0, 0},
		{0, 0, 1},
		boss_uv[:],
		bore_holes[:],
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:flange:+z", name))),
	)
	ok_bore := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		bore_r,
		flange_h + boss_h,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:flange:bore", name))),
	)
	if !(ok_bot && ok_flange_cyl && ok_shoulder && ok_boss_cyl && ok_top && ok_bore) {
		tbrep_destroy(&s)
		return {}, false
	}
	if len(s.faces) != 6 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// tbrep_make_boss_plate builds a closed 9-face analytic shell for a `size` rectangular
// plate with ONE raised coaxial boss and a full through-bore: a +Z plate top cap with a
// CW trim loop of `boss_r` around `boss_center`, a mirrored -Z bottom cap with a CW trim
// loop of `bore_r`, 4 outer vertical PLANE walls, a +Z annular boss-top PLANE at
// `z = oz + size[2] + boss_h` (`boss_r` outer CCW / `bore_r` inner CW), the outward boss
// CYLINDRICAL_SURFACE (`boss_r` over `[oz + size[2], oz + size[2] + boss_h]`) and the
// inward through-bore CYLINDRICAL_SURFACE (`bore_r` over the full plate plus boss
// height). Non-finite inputs, non-positive sizes, radii/heights violating
// `0 < bore_r < boss_r` or `boss_h > 0`, and a boss that does not fit strictly inside
// the plate XY bounds with `TBREP_BOOL_EPS` margin are reported as actionable errors.
tbrep_make_boss_plate :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	boss_center: [2]f64,
	boss_r, boss_h, bore_r: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbfl_finite3(origin) {
		return {}, fmt.tprintf("tbrep_make_boss_plate: origin %v must be finite in all 3 axes", origin), false
	}
	if !tbfl_finite3(size) || !(size[0] > 0 && size[1] > 0 && size[2] > 0) {
		return {}, fmt.tprintf("tbrep_make_boss_plate: size %v must be finite and strictly positive on every axis", size), false
	}
	if !tbfl_finite(origin[0] + size[0]) || !tbfl_finite(origin[1] + size[1]) {
		return {}, fmt.tprintf("tbrep_make_boss_plate: origin %v + size %v overflows f64 in XY", origin, size), false
	}
	if !tbfl_finite2(boss_center) {
		return {}, fmt.tprintf("tbrep_make_boss_plate: boss_center (%v, %v) must be finite in both XY axes", boss_center[0], boss_center[1]), false
	}
	if !tbfl_finite(boss_r) || !tbfl_finite(boss_h) || !tbfl_finite(bore_r) {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: boss_r=%v, boss_h=%v and bore_r=%v must all be finite",
			boss_r,
			boss_h,
			bore_r,
		), false
	}
	if !(boss_r > 0) || !(bore_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: boss_r=%v and bore_r=%v must both be strictly positive",
			boss_r,
			bore_r,
		), false
	}
	if !(bore_r < boss_r) {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: bore_r=%v must be smaller than boss_r=%v; shrink bore_r or enlarge boss_r",
			bore_r,
			boss_r,
		), false
	}
	if !(boss_h > 0) {
		return {}, fmt.tprintf("tbrep_make_boss_plate: boss_h=%v must be strictly positive", boss_h), false
	}

	sx, sy, sz := size[0], size[1], size[2]
	ox, oy, oz := origin[0], origin[1], origin[2]
	bx, by := boss_center[0], boss_center[1]
	z_plate_top := oz + sz
	z_boss_top := z_plate_top + boss_h
	if !tbfl_finite(z_plate_top) || !tbfl_finite(z_boss_top) {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: origin z %v + size z %v + boss_h %v overflows f64",
			oz,
			sz,
			boss_h,
		), false
	}
	x0, y0 := ox, oy
	x1, y1 := ox + sx, oy + sy
	if bx - boss_r < x0 + TBREP_BOOL_EPS || bx + boss_r > x1 - TBREP_BOOL_EPS ||
	   by - boss_r < y0 + TBREP_BOOL_EPS || by + boss_r > y1 - TBREP_BOOL_EPS {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: boss at (%v, %v) r=%v does not fit strictly inside the plate XY bounds x=[%v, %v], y=[%v, %v] with margin %v; shrink boss_r or move boss_center inward",
			bx,
			by,
			boss_r,
			x0,
			x1,
			y0,
			y1,
			TBREP_BOOL_EPS,
		), false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	n := clamp(segs, 8, 128)

	// Plate top cap (+Z): (u, v) = (x - ox, y - oy), so the boss hole trim loop is
	// centred at (bx - ox, by - oy). Bottom cap (-Z): x_dir = (0, 1, 0),
	// z_dir = (0, 0, -1) -> (u, v) = (y - oy, x - ox), so the bore trim loop is centred
	// at (by - oy, bx - ox). The boss top annulus is a local +Z frame on the boss axis.
	top_hole := tbrep_circle_uv_loop({bx - ox, by - oy}, boss_r, n, alloc)
	if top_hole == nil {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: could not allocate the %d-segment plate top boss trim loop at (%v, %v) r=%v",
			n,
			bx,
			by,
			boss_r,
		), false
	}
	defer delete(top_hole, alloc)
	bot_hole := tbrep_circle_uv_loop({by - oy, bx - ox}, bore_r, n, alloc)
	if bot_hole == nil {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: could not allocate the %d-segment bottom bore trim loop at (%v, %v) r=%v",
			n,
			bx,
			by,
			bore_r,
		), false
	}
	defer delete(bot_hole, alloc)
	boss_outer := tbfl_circle_uv_ccw({0, 0}, boss_r, n, alloc)
	if boss_outer == nil {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: could not allocate the %d-segment boss top outer trim loop r=%v",
			n,
			boss_r,
		), false
	}
	defer delete(boss_outer, alloc)
	boss_inner := tbrep_circle_uv_loop({0, 0}, bore_r, n, alloc)
	if boss_inner == nil {
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: could not allocate the %d-segment boss top bore trim loop r=%v",
			n,
			bore_r,
		), false
	}
	defer delete(boss_inner, alloc)

	top_holes := [1][][2]f64{top_hole[:]}
	bot_holes := [1][][2]f64{bot_hole[:]}
	boss_holes := [1][][2]f64{boss_inner[:]}

	r_xy := [4][2]f64{{0, 0}, {sx, 0}, {sx, sy}, {0, sy}}
	r_yx := [4][2]f64{{0, 0}, {sy, 0}, {sy, sx}, {0, sx}}
	r_xz := [4][2]f64{{0, 0}, {sx, 0}, {sx, sz}, {0, sz}}
	r_zx := [4][2]f64{{0, 0}, {sz, 0}, {sz, sx}, {0, sx}}
	r_yz := [4][2]f64{{0, 0}, {sy, 0}, {sy, sz}, {0, sz}}
	r_zy := [4][2]f64{{0, 0}, {sz, 0}, {sz, sy}, {0, sy}}

	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 9)

	ok_zp := tbrep_add_plane_face(
		&s,
		{ox, oy, z_plate_top},
		{1, 0, 0},
		{0, 0, 1},
		r_xy[:],
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:+z", name))),
	)
	ok_zn := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		r_yx[:],
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:-z", name))),
	)
	ok_yn := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, -1, 0},
		r_xz[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:-y", name))),
	)
	ok_yp := tbrep_add_plane_face(
		&s,
		{ox, oy + sy, oz},
		{0, 0, 1},
		{0, 1, 0},
		r_zx[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:+y", name))),
	)
	ok_xp := tbrep_add_plane_face(
		&s,
		{ox + sx, oy, oz},
		{0, 1, 0},
		{1, 0, 0},
		r_yz[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:+x", name))),
	)
	ok_xn := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 0, 1},
		{-1, 0, 0},
		r_zy[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:-x", name))),
	)
	if !(ok_zp && ok_zn && ok_yn && ok_yp && ok_xp && ok_xn) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: could not build the 6 plate boundary faces for %q (origin %v, size %v); check for a degenerate axis-aligned frame or trim loop",
			name,
			origin,
			size,
		), false
	}

	ok_boss_top := tbrep_add_plane_face(
		&s,
		{bx, by, z_boss_top},
		{1, 0, 0},
		{0, 0, 1},
		boss_outer[:],
		boss_holes[:],
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:boss-top", name))),
	)
	if !ok_boss_top {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: could not build the annular boss top face at (%v, %v, %v) with boss_r=%v and bore_r=%v",
			bx,
			by,
			z_boss_top,
			boss_r,
			bore_r,
		), false
	}
	ok_boss_cyl := tbrep_add_cylinder_face(
		&s,
		{bx, by, z_plate_top},
		{1, 0, 0},
		{0, 0, 1},
		boss_r,
		boss_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:boss-cyl", name))),
	)
	if !ok_boss_cyl {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: could not build the outward boss cylinder at (%v, %v, %v) with boss_r=%v and height %v",
			bx,
			by,
			z_plate_top,
			boss_r,
			boss_h,
		), false
	}
	ok_bore := tbrep_add_cylinder_face(
		&s,
		{bx, by, oz},
		{1, 0, 0},
		{0, 0, 1},
		bore_r,
		sz + boss_h,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:bp:bore", name))),
	)
	if !ok_bore {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: could not build the inward through-bore cylinder at (%v, %v, %v) with bore_r=%v and height %v",
			bx,
			by,
			oz,
			bore_r,
			sz + boss_h,
		), false
	}

	want := 9
	if len(s.faces) != want {
		got := len(s.faces)
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_boss_plate: expected %d faces (7 plate/boss planes + 2 cylinders) but built %d",
			want,
			got,
		), false
	}
	return s, "", true
}
