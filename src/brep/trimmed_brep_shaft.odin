package brep

import "core:math"
import "core:mem"
import ir "hwcad:ir"

// Role:   Analytic B-Rep mechanical primitives on top of the trimmed B-Rep data model:
//         a 3-stage coaxial stepped solid shaft (4 PLANE + 3 CYLINDRICAL_SURFACE faces,
//         genus 0) and a rectangular plate with ONE rectangular through-slot (10 PLANE
//         faces, genus 1), both 100% lossless AP242 ADVANCED_FACE exportable.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_add_cylinder_face,
//         tbrep_destroy) -> trimmed_brep_bool.odin (tbrep_circle_uv_loop) -> callers that
//         export or tessellate the resulting watertight analytic shell.

@(private = "file")
tbsh_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbsh_finite3 :: proc(p: [3]f64) -> bool {
	return tbsh_finite(p[0]) && tbsh_finite(p[1]) && tbsh_finite(p[2])
}

// Counter-clockwise circular loop in a planar face's UV frame (the cap outer loops and
// the annular shoulder outer loops), opposite the clockwise hole loops emitted by
// tbrep_circle_uv_loop.
@(private = "file")
tbsh_circle_uv_ccw :: proc(center_uv: [2]f64, radius: f64, segs: int, alloc: mem.Allocator) -> [][2]f64 {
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

// Axis-aligned planar rectangle [0..u_len] x [0..v_len] in the frame (x_dir, normal),
// with the right-handed frame y_dir = cross(normal, x_dir) completing the UV basis.
@(private = "file")
tbsh_quad :: proc(s: ^TBRep_Solid, origin, x_dir, normal: [3]f64, u_len, v_len: f64, id: ir.Entity_Id) -> bool {
	uv := [4][2]f64{{0, 0}, {u_len, 0}, {u_len, v_len}, {0, v_len}}
	return tbrep_add_plane_face(s, origin, x_dir, normal, uv[:], nil, true, id)
}

// tbrep_stepped_shaft_volume returns the closed-form material volume of the ideal
// 3-stage coaxial stepped shaft (0 for non-finite or non-positive radii/heights).
tbrep_stepped_shaft_volume :: proc(r1, h1, r2, h2, r3, h3: f64) -> f64 {
	if !tbsh_finite(r1) || !tbsh_finite(h1) || !tbsh_finite(r2) || !tbsh_finite(h2) ||
	   !tbsh_finite(r3) || !tbsh_finite(h3) {
		return 0
	}
	if !(r1 > 0 && h1 > 0 && r2 > 0 && h2 > 0 && r3 > 0 && h3 > 0) {
		return 0
	}
	v := math.PI * (r1 * r1 * h1 + r2 * r2 * h2 + r3 * r3 * h3)
	return v if tbsh_finite(v) && v > 0 else 0
}

// tbrep_make_stepped_shaft builds a closed 7-face coaxial stepped solid shaft along +Z
// starting at `origin`: a mirrored -Z circular PLANE bottom cap of `r1` at `z = oz`, an
// outward +Z CYLINDRICAL_SURFACE stage-1 wall of `r1` over `[oz, oz+h1]`, a +Z annular
// PLANE shoulder (outer CCW `r1`, inner CW `r2`) at `z = oz+h1`, an outward stage-2
// CYLINDRICAL_SURFACE wall of `r2` over `[oz+h1, oz+h1+h2]`, a +Z annular PLANE shoulder
// (outer CCW `r2`, inner CW `r3`) at `z = oz+h1+h2`, an outward stage-3 CYLINDRICAL_SURFACE
// wall of `r3` over `[oz+h1+h2, oz+h1+h2+h3]`, and a +Z circular PLANE top cap of `r3` at
// `z = oz+h1+h2+h3`. Non-finite origin/radii/heights, non-positive radii/heights, overflow
// in the stage elevations, and radii that do not satisfy `r1 > r2 > r3 > 0` are rejected
// before any solid is returned. `segs` is clamped to 8..256.
tbrep_make_stepped_shaft :: proc(
	name: string,
	origin: [3]f64,
	r1, h1, r2, h2, r3, h3: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbsh_finite3(origin) || !tbsh_finite(r1) || !tbsh_finite(h1) || !tbsh_finite(r2) ||
	   !tbsh_finite(h2) || !tbsh_finite(r3) || !tbsh_finite(h3) {
		return {}, false
	}
	if !(r1 > 0 && h1 > 0 && r2 > 0 && h2 > 0 && r3 > 0 && h3 > 0) {
		return {}, false
	}
	if !(r1 > r2 && r2 > r3) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	z1 := oz + h1
	z2 := z1 + h2
	z3 := z2 + h3
	if !tbsh_finite(z1) || !tbsh_finite(z2) || !tbsh_finite(z3) || !tbsh_finite(h1 + h2) ||
	   !tbsh_finite(h1 + h2 + h3) {
		return {}, false
	}
	n := clamp(segs, 8, 256)

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	// Cap and shoulder UV discs: all centred on (0, 0) in both cap frames, so the outer
	// CCW loops and the CW trim loops are identical in the +Z and mirrored -Z frames.
	uv1 := tbsh_circle_uv_ccw({0, 0}, r1, n, alloc)
	if uv1 == nil {
		return {}, false
	}
	defer delete(uv1, alloc)
	uv2 := tbsh_circle_uv_ccw({0, 0}, r2, n, alloc)
	if uv2 == nil {
		return {}, false
	}
	defer delete(uv2, alloc)
	uv3 := tbsh_circle_uv_ccw({0, 0}, r3, n, alloc)
	if uv3 == nil {
		return {}, false
	}
	defer delete(uv3, alloc)
	hole2 := tbrep_circle_uv_loop({0, 0}, r2, n, alloc)
	if hole2 == nil {
		return {}, false
	}
	defer delete(hole2, alloc)
	hole3 := tbrep_circle_uv_loop({0, 0}, r3, n, alloc)
	if hole3 == nil {
		return {}, false
	}
	defer delete(hole3, alloc)
	hole2s := [1][][2]f64{hole2[:]}
	hole3s := [1][][2]f64{hole3[:]}

	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 7)

	ok_bot := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		uv1[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473685F6E01)),
	)
	ok_c1 := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		r1,
		h1,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473685F6302)),
	)
	ok_sh1 := tbrep_add_plane_face(
		&s,
		{ox, oy, z1},
		{1, 0, 0},
		{0, 0, 1},
		uv1[:],
		hole2s[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473685F7303)),
	)
	ok_c2 := tbrep_add_cylinder_face(
		&s,
		{ox, oy, z1},
		{1, 0, 0},
		{0, 0, 1},
		r2,
		h2,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473685F6304)),
	)
	ok_sh2 := tbrep_add_plane_face(
		&s,
		{ox, oy, z2},
		{1, 0, 0},
		{0, 0, 1},
		uv2[:],
		hole3s[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473685F7305)),
	)
	ok_c3 := tbrep_add_cylinder_face(
		&s,
		{ox, oy, z2},
		{1, 0, 0},
		{0, 0, 1},
		r3,
		h3,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473685F6306)),
	)
	ok_top := tbrep_add_plane_face(
		&s,
		{ox, oy, z3},
		{1, 0, 0},
		{0, 0, 1},
		uv3[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473685F7407)),
	)
	if !(ok_bot && ok_c1 && ok_sh1 && ok_c2 && ok_sh2 && ok_c3 && ok_top) || len(s.faces) != 7 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// tbrep_make_slotted_plate builds a closed 10-face analytic shell for a `w x d x h`
// rectangular plate starting at `origin` carrying ONE rectangular through-slot at local
// `[sx..sx+sw] x [sy..sy+sd]`: a +Z top cap PLANE (CCW outer `[0..w]x[0..d]`, CW slot hole),
// a mirrored -Z bottom cap PLANE (CCW outer `[0..d]x[0..w]` in its (y, x) UV frame, CW slot
// hole), 4 outward outer wall PLANEs, and 4 inward slot wall PLANEs whose normals point into
// the slot void. Non-finite origin/dimensions/slot parameters, non-positive plate dimensions,
// a non-positive slot size, and a slot that does not sit strictly inside the plate XY bounds
// (`sx > 0`, `sy > 0`, `sx + sw < w`, `sy + sd < d`) are rejected before any solid is returned.
tbrep_make_slotted_plate :: proc(
	name: string,
	origin: [3]f64,
	w, d, h: f64,
	sx, sy, sw, sd: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbsh_finite3(origin) || !tbsh_finite(w) || !tbsh_finite(d) || !tbsh_finite(h) ||
	   !tbsh_finite(sx) || !tbsh_finite(sy) || !tbsh_finite(sw) || !tbsh_finite(sd) {
		return {}, false
	}
	if !(w > 0 && d > 0 && h > 0) {
		return {}, false
	}
	if !(sx > 0 && sy > 0 && sw > 0 && sd > 0) {
		return {}, false
	}
	if !tbsh_finite(sx + sw) || !tbsh_finite(sy + sd) || !tbsh_finite(origin[0] + w) ||
	   !tbsh_finite(origin[1] + d) || !tbsh_finite(origin[2] + h) {
		return {}, false
	}
	if !(sx + sw < w && sy + sd < d) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 10)

	id_base := ir.hash64_string(name)

	// Top cap (+Z): outer CCW [0..w]x[0..d] in (x-ox, y-oy), inner CW slot hole.
	top_outer := [4][2]f64{{0, 0}, {w, 0}, {w, d}, {0, d}}
	top_hole := [4][2]f64{{sx, sy}, {sx, sy + sd}, {sx + sw, sy + sd}, {sx + sw, sy}}
	top_holes := [1][][2]f64{top_hole[:]}
	ok_top := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + h},
		{1, 0, 0},
		{0, 0, 1},
		top_outer[:],
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F7A7001)),
	)

	// Bottom cap (-Z): x_dir=(0,1,0), normal=(0,0,-1) -> y_dir=(1,0,0), so (u,v)=(y-oy, x-ox).
	bot_outer := [4][2]f64{{0, 0}, {d, 0}, {d, w}, {0, w}}
	bot_hole := [4][2]f64{{sy, sx}, {sy, sx + sw}, {sy + sd, sx + sw}, {sy + sd, sx}}
	bot_holes := [1][][2]f64{bot_hole[:]}
	ok_bot := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		bot_outer[:],
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F7A6E02)),
	)

	// 4 outer walls (outward normals; right-handed frames give y_dir = +Z).
	ok_os := tbsh_quad(&s, {ox, oy, oz}, {1, 0, 0}, {0, -1, 0}, w, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F6F7303)))
	ok_oe := tbsh_quad(&s, {ox + w, oy, oz}, {0, 1, 0}, {1, 0, 0}, d, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F6F6504)))
	ok_on := tbsh_quad(&s, {ox + w, oy + d, oz}, {-1, 0, 0}, {0, 1, 0}, w, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F6F6E05)))
	ok_ow := tbsh_quad(&s, {ox, oy + d, oz}, {0, -1, 0}, {-1, 0, 0}, d, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F6F7706)))

	// 4 slot walls (normals pointing INTO the slot void; right-handed frames give y_dir = +Z).
	ok_is := tbsh_quad(&s, {ox + sx + sw, oy + sy, oz}, {-1, 0, 0}, {0, 1, 0}, sw, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F697307)))
	ok_ie := tbsh_quad(&s, {ox + sx + sw, oy + sy + sd, oz}, {0, -1, 0}, {-1, 0, 0}, sd, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F696508)))
	ok_in := tbsh_quad(&s, {ox + sx, oy + sy + sd, oz}, {1, 0, 0}, {0, -1, 0}, sw, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F696E09)))
	ok_iw := tbsh_quad(&s, {ox + sx, oy + sy, oz}, {0, 1, 0}, {1, 0, 0}, sd, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x7473705F69770A)))

	if !(ok_top && ok_bot && ok_os && ok_oe && ok_on && ok_ow && ok_is && ok_ie && ok_in && ok_iw) || len(s.faces) != 10 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}
