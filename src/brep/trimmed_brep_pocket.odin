package brep

import "core:fmt"
import ir "hwcad:ir"

// Role:   Analytic B-Rep builder for a rectangular plate with one blind rectangular CNC
//         pocket machined from the top (+Z) face: 100% lossless AP242 PLANE geometry
//         (11 exact PLANE faces, no cylinders or NURBS) plus closed-form volume/area.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_destroy) ->
//         trimmed_brep_pocket_test.odin (validation, analytic props, STEP round trip).

@(private = "file")
tbpk_finite2 :: proc(p: [2]f64) -> bool {
	return tbrep_finite(p[0]) && tbrep_finite(p[1])
}

@(private = "file")
tbpk_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_finite(p[0]) && tbrep_finite(p[1]) && tbrep_finite(p[2])
}

// tbrep_pocket_plate_volume returns the closed-form material volume of a `w x d x h`
// rectangular plate with one `pw x pd x pdepth` blind pocket removed from its top face
// (0 for invalid/non-finite/non-positive dimensions or pocket exceeding plate bounds).
tbrep_pocket_plate_volume :: proc(w, d, h, pw, pd, pdepth: f64) -> f64 {
	if !tbrep_finite(w) || !tbrep_finite(d) || !tbrep_finite(h) ||
	   !tbrep_finite(pw) || !tbrep_finite(pd) || !tbrep_finite(pdepth) {
		return 0
	}
	if !(w > 0 && d > 0 && h > 0 && pw > 0 && pw < w && pd > 0 && pd < d && pdepth > 0 && pdepth < h) {
		return 0
	}
	v := w * d * h - pw * pd * pdepth
	return v if tbrep_finite(v) && v > 0 else 0
}

// tbrep_pocket_plate_area returns the closed-form total surface area of a `w x d x h`
// rectangular plate with one `pw x pd x pdepth` blind pocket in its top face: the outer
// box area plus the four pocket walls (the lost top patch and gained floor cancel).
tbrep_pocket_plate_area :: proc(w, d, h, pw, pd, pdepth: f64) -> f64 {
	if !tbrep_finite(w) || !tbrep_finite(d) || !tbrep_finite(h) ||
	   !tbrep_finite(pw) || !tbrep_finite(pd) || !tbrep_finite(pdepth) {
		return 0
	}
	if !(w > 0 && d > 0 && h > 0 && pw > 0 && pw < w && pd > 0 && pd < d && pdepth > 0 && pdepth < h) {
		return 0
	}
	a := 2.0 * (w * d + w * h + d * h) + 2.0 * (pw + pd) * pdepth
	return a if tbrep_finite(a) && a > 0 else 0
}

// tbrep_make_pocket_plate builds a closed analytic shell for a rectangular plate with a
// single blind rectangular pocket sunk from the top (+Z) face: 11 PLANE faces total.
//   - top +Z outer frame cap at `oz + h` with one CW pocket trim loop,
//   - bottom -Z full cap at `oz`,
//   - 4 outward outer vertical walls (same orientation as tbrep_make_box),
//   - pocket floor +Z plane at `oz + h - pocket_depth`,
//   - 4 inward pocket vertical walls (south +Y, north -Y, west +X, east -X).
// `pocket_origin_xy` is world-space XY (matching TBRep_Hole.center). Every pocket wall
// frame is right-handed (`y_dir = cross(z_dir, x_dir) = +Z`) so its CCW UV loop
// `[0..span] x [0..pocket_depth]` maps onto the exact 3D pocket wall rectangle.
// Non-finite inputs, non-positive extents, a pocket depth outside `(0, h)`, and a pocket
// that does not fit strictly inside the plate with margin `TBREP_BOOL_EPS` are rejected
// with actionable errors. Any face-construction failure destroys the partial solid.
tbrep_make_pocket_plate :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	pocket_origin_xy: [2]f64,
	pocket_size_xy: [2]f64,
	pocket_depth: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbpk_finite3(origin) {
		return {}, fmt.tprintf("tbrep_make_pocket_plate: origin %v must be finite in all 3 axes", origin), false
	}
	if !tbpk_finite3(size) || !(size[0] > 0 && size[1] > 0 && size[2] > 0) {
		return {}, fmt.tprintf("tbrep_make_pocket_plate: size %v must be finite and strictly positive on every axis", size), false
	}
	w, d, h := size[0], size[1], size[2]
	ox, oy, oz := origin[0], origin[1], origin[2]
	if !tbrep_finite(ox + w) || !tbrep_finite(oy + d) || !tbrep_finite(oz + h) {
		return {}, fmt.tprintf("tbrep_make_pocket_plate: origin %v + size %v overflows f64", origin, size), false
	}
	if !tbpk_finite2(pocket_origin_xy) {
		return {}, fmt.tprintf(
			"tbrep_make_pocket_plate: pocket_origin_xy %v must be finite in both XY axes",
			pocket_origin_xy,
		), false
	}
	if !tbpk_finite2(pocket_size_xy) || !(pocket_size_xy[0] > 0 && pocket_size_xy[1] > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_pocket_plate: pocket_size_xy %v must be finite and strictly positive on both axes",
			pocket_size_xy,
		), false
	}
	d_eps := max(TBREP_BOOL_EPS, 1.0e-9 * h)
	if !tbrep_finite(pocket_depth) || !(pocket_depth > d_eps) || !(pocket_depth < h - d_eps) {
		return {}, fmt.tprintf(
			"tbrep_make_pocket_plate: pocket_depth %v must be finite and satisfy %v < pocket_depth < plate height %v - %v",
			pocket_depth,
			d_eps,
			h,
			d_eps,
		), false
	}
	pw, pd := pocket_size_xy[0], pocket_size_xy[1]
	px := pocket_origin_xy[0]
	py := pocket_origin_xy[1]
	if !tbrep_finite(px + pw) || !tbrep_finite(py + pd) {
		return {}, fmt.tprintf(
			"tbrep_make_pocket_plate: pocket_origin_xy %v + pocket_size_xy %v overflows f64 in XY",
			pocket_origin_xy,
			pocket_size_xy,
		), false
	}
	lx := px - ox
	ly := py - oy
	margin := max(TBREP_BOOL_EPS, 1.0e-9 * max(w, d))
	if !(pw > margin) || !(pd > margin) || !(lx > margin) || !(lx + pw < w - margin) || !(ly > margin) || !(ly + pd < d - margin) {
		return {}, fmt.tprintf(
			"tbrep_make_pocket_plate: pocket [%v, %v] x [%v, %v] does not fit strictly inside plate [%v, %v] x [%v, %v] with margin %v; shrink the pocket or move it inward",
			px,
			px + pw,
			py,
			py + pd,
			ox,
			ox + w,
			oy,
			oy + d,
			margin,
		), false
	}

	x0, y0 := px, py
	x1, y1 := px + pw, py + pd
	z_top := oz + h
	z_floor := z_top - pocket_depth
	if !(x1 > x0) || !(y1 > y0) || !(z_floor < z_top) || !(z_floor > oz) {
		return {}, fmt.tprintf(
			"tbrep_make_pocket_plate: pocket extents collapsed after floating-point rounding for %q",
			name,
		), false
	}

	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 11)

	// Cap and floor loops in their face UV frames.
	r_xy := [4][2]f64{{0, 0}, {w, 0}, {w, d}, {0, d}}
	r_yx := [4][2]f64{{0, 0}, {d, 0}, {d, w}, {0, w}}
	top_hole := [4][2]f64{{lx, ly}, {lx, ly + pd}, {lx + pw, ly + pd}, {lx + pw, ly}}
	top_holes := [1][][2]f64{top_hole[:]}
	pocket_floor_uv := [4][2]f64{{0, 0}, {pw, 0}, {pw, pd}, {0, pd}}

	// Outer wall loops (identical to tbrep_make_box).
	r_xz := [4][2]f64{{0, 0}, {w, 0}, {w, h}, {0, h}}
	r_zx := [4][2]f64{{0, 0}, {h, 0}, {h, w}, {0, w}}
	r_yz := [4][2]f64{{0, 0}, {d, 0}, {d, h}, {0, h}}
	r_zy := [4][2]f64{{0, 0}, {h, 0}, {h, d}, {0, d}}

	// Pocket wall loops: u spans the wall width, v runs upward over pocket_depth.
	wall_x := [4][2]f64{{0, 0}, {pw, 0}, {pw, pocket_depth}, {0, pocket_depth}}
	wall_y := [4][2]f64{{0, 0}, {pd, 0}, {pd, pocket_depth}, {0, pocket_depth}}

	ok_top := tbrep_add_plane_face(
		&s,
		{ox, oy, z_top},
		{1, 0, 0},
		{0, 0, 1},
		r_xy[:],
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F7A7001)),
	)
	ok_bot := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		r_yx[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F7A6E02)),
	)
	ok_yn := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, -1, 0},
		r_xz[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F796E03)),
	)
	ok_yp := tbrep_add_plane_face(
		&s,
		{ox, oy + d, oz},
		{0, 0, 1},
		{0, 1, 0},
		r_zx[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F797004)),
	)
	ok_xp := tbrep_add_plane_face(
		&s,
		{ox + w, oy, oz},
		{0, 1, 0},
		{1, 0, 0},
		r_yz[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F787005)),
	)
	ok_xn := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 0, 1},
		{-1, 0, 0},
		r_zy[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F786E06)),
	)
	if !(ok_top && ok_bot && ok_yn && ok_yp && ok_xp && ok_xn) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_pocket_plate: could not build the 6 outer plate faces for %q (origin %v, size %v)",
			name,
			origin,
			size,
		), false
	}

	// Pocket floor (+Z normal, pointing up into the cavity).
	ok_floor := tbrep_add_plane_face(
		&s,
		{x0, y0, z_floor},
		{1, 0, 0},
		{0, 0, 1},
		pocket_floor_uv[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F666C07)),
	)
	// South pocket wall at y = y0, normal (0, +1, 0): x_dir=(-1,0,0), y_dir=+Z.
	ok_south := tbrep_add_plane_face(
		&s,
		{x1, y0, z_floor},
		{-1, 0, 0},
		{0, 1, 0},
		wall_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F736F08)),
	)
	// North pocket wall at y = y1, normal (0, -1, 0): x_dir=(1,0,0), y_dir=+Z.
	ok_north := tbrep_add_plane_face(
		&s,
		{x0, y1, z_floor},
		{1, 0, 0},
		{0, -1, 0},
		wall_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F6E6F09)),
	)
	// West pocket wall at x = x0, normal (+1, 0, 0): x_dir=(0,1,0), y_dir=+Z.
	ok_west := tbrep_add_plane_face(
		&s,
		{x0, y0, z_floor},
		{0, 1, 0},
		{1, 0, 0},
		wall_y[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F77650A)),
	)
	// East pocket wall at x = x1, normal (-1, 0, 0): x_dir=(0,-1,0), y_dir=+Z.
	ok_east := tbrep_add_plane_face(
		&s,
		{x1, y1, z_floor},
		{0, -1, 0},
		{-1, 0, 0},
		wall_y[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x706B5F65610B)),
	)
	if !(ok_floor && ok_south && ok_north && ok_west && ok_east) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_pocket_plate: could not build the pocket floor or 4 inward pocket walls for %q (pocket origin (%v, %v), size (%v, %v), depth %v)",
			name,
			x0,
			y0,
			pw,
			pd,
			pocket_depth,
		), false
	}

	if len(s.faces) != 11 {
		got := len(s.faces)
		tbrep_destroy(&s)
		return {}, fmt.tprintf("tbrep_make_pocket_plate: expected 11 PLANE faces but built %d", got), false
	}
	return s, "", true
}
