package brep

import "core:fmt"
import ir "hwcad:ir"

// Role:   Analytic B-Rep builders for two extruded structural profiles: an L-bracket
//         (8 exact PLANE faces) and a U-channel (10 exact PLANE faces). Both are 100%
//         lossless AP242 ADVANCED_FACE PLANE geometry with closed-form volume.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_destroy) ->
//         trimmed_brep_brackets_test.odin (validation, analytic props, STEP round trip).

@(private = "file")
tbbrk_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_finite(p[0]) && tbrep_finite(p[1]) && tbrep_finite(p[2])
}

// tbrep_l_bracket_volume returns the closed-form material volume of an L-bracket
// cross-section (legs `leg_x` and `leg_z`, wall thickness `t`) extruded across `width`.
tbrep_l_bracket_volume :: proc(width, leg_x, leg_z, t: f64) -> f64 {
	return width * t * (leg_x + leg_z - t)
}

// tbrep_l_bracket_area returns the closed-form total surface area of an L-bracket:
// the two L-shaped end caps plus the extruded wall perimeter.
tbrep_l_bracket_area :: proc(width, leg_x, leg_z, t: f64) -> f64 {
	return 2.0 * t * (leg_x + leg_z - t) + 2.0 * width * (leg_x + leg_z)
}

// tbrep_make_l_bracket builds a closed analytic shell for an L-bracket extruded along
// +Y (`y in [oy, oy + width]`) from the CCW 6-vertex L-profile in XZ
// `(0,0) -> (leg_x,0) -> (leg_x,t) -> (t,t) -> (t,leg_z) -> (0,leg_z)`.
// 8 PLANE faces total: 2 L-shaped end caps (y = oy with -Y normal, y = oy + width with
// +Y normal) plus 6 rectangular walls with outward normals. Every face frame is
// right-handed (`y_dir = cross(z_dir, x_dir)`), so each CCW UV loop maps onto the exact
// 3D polygon. Non-finite origin, non-positive/non-finite extents, and `t` not strictly
// smaller than both legs are rejected; any face-construction failure destroys the solid.
tbrep_make_l_bracket :: proc(
	name: string,
	origin: [3]f64,
	width, leg_x, leg_z, t: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbbrk_finite3(origin) {
		return {}, false
	}
	if !tbrep_finite(width) || !tbrep_finite(leg_x) || !tbrep_finite(leg_z) || !tbrep_finite(t) {
		return {}, false
	}
	if !(width > 0 && leg_x > 0 && leg_z > 0 && t > 0) {
		return {}, false
	}
	if !(t < leg_x) || !(t < leg_z) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	if !tbrep_finite(ox + leg_x) || !tbrep_finite(oy + width) || !tbrep_finite(oz + leg_z) ||
	   !tbrep_finite(ox + t) || !tbrep_finite(oz + t) {
		return {}, false
	}

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 8)

	// End-cap loops in their face UV frames.
	// -Y cap: origin {ox, oy, oz}, x_dir=+X, y_dir=+Z -> (u, v) = (x-ox, z-oz).
	cap_neg_y := [6][2]f64{
		{0, 0},
		{leg_x, 0},
		{leg_x, t},
		{t, t},
		{t, leg_z},
		{0, leg_z},
	}
	// +Y cap: origin {ox, oy+width, oz+leg_z}, x_dir=+X, y_dir=-Z ->
	// (u, v) = (x-ox, leg_z-(z-oz)); reversed profile order keeps the loop CCW.
	cap_pos_y := [6][2]f64{
		{0, leg_z},
		{0, 0},
		{t, 0},
		{t, leg_z - t},
		{leg_x, leg_z - t},
		{leg_x, leg_z},
	}

	// Wall loops: u runs along the profile edge, v runs along -Y from oy+width to oy.
	w_bottom := [4][2]f64{{0, 0}, {leg_x, 0}, {leg_x, width}, {0, width}}
	w_end := [4][2]f64{{0, 0}, {t, 0}, {t, width}, {0, width}}
	w_top_h := [4][2]f64{{0, 0}, {leg_x - t, 0}, {leg_x - t, width}, {0, width}}
	w_inner := [4][2]f64{{0, 0}, {leg_z - t, 0}, {leg_z - t, width}, {0, width}}
	w_top_v := [4][2]f64{{0, 0}, {t, 0}, {t, width}, {0, width}}
	w_left := [4][2]f64{{0, 0}, {leg_z, 0}, {leg_z, width}, {0, width}}

	ok_neg_y := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, -1, 0},
		cap_neg_y[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:lbrk:-y", name))),
	)
	ok_pos_y := tbrep_add_plane_face(
		&s,
		{ox, oy + width, oz + leg_z},
		{1, 0, 0},
		{0, 1, 0},
		cap_pos_y[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:lbrk:+y", name))),
	)
	// Bottom wall at z = oz, outward normal -Z.
	ok_bottom := tbrep_add_plane_face(
		&s,
		{ox, oy + width, oz},
		{1, 0, 0},
		{0, 0, -1},
		w_bottom[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:lbrk:bottom", name))),
	)
	// Outer end wall at x = ox + leg_x, outward normal +X.
	ok_end := tbrep_add_plane_face(
		&s,
		{ox + leg_x, oy + width, oz},
		{0, 0, 1},
		{1, 0, 0},
		w_end[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:lbrk:end_x", name))),
	)
	// Top of the horizontal leg at z = oz + t, outward normal +Z.
	ok_top_h := tbrep_add_plane_face(
		&s,
		{ox + leg_x, oy + width, oz + t},
		{-1, 0, 0},
		{0, 0, 1},
		w_top_h[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:lbrk:top_h", name))),
	)
	// Inner vertical-wall face at x = ox + t, outward normal +X.
	ok_inner := tbrep_add_plane_face(
		&s,
		{ox + t, oy + width, oz + t},
		{0, 0, 1},
		{1, 0, 0},
		w_inner[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:lbrk:inner", name))),
	)
	// Top of the vertical leg at z = oz + leg_z, outward normal +Z.
	ok_top_v := tbrep_add_plane_face(
		&s,
		{ox + t, oy + width, oz + leg_z},
		{-1, 0, 0},
		{0, 0, 1},
		w_top_v[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:lbrk:top_v", name))),
	)
	// Outer left wall at x = ox, outward normal -X.
	ok_left := tbrep_add_plane_face(
		&s,
		{ox, oy + width, oz + leg_z},
		{0, 0, -1},
		{-1, 0, 0},
		w_left[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:lbrk:left", name))),
	)
	if !(ok_neg_y && ok_pos_y && ok_bottom && ok_end && ok_top_h && ok_inner && ok_top_v && ok_left) {
		tbrep_destroy(&s)
		return {}, false
	}
	if len(s.faces) != 8 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// tbrep_u_channel_volume returns the closed-form material volume of a U-channel
// cross-section (outer `width x height`, wall thickness `t`) extruded across `length`.
tbrep_u_channel_volume :: proc(length, width, height, t: f64) -> f64 {
	return length * (width * height - (width - 2.0 * t) * (height - t))
}

// tbrep_make_u_channel builds a closed analytic shell for a U-channel (opening toward
// +Z) extruded along +X (`x in [ox, ox + length]`) from the CCW 8-vertex U-profile in YZ
// `(0,0) -> (width,0) -> (width,height) -> (width-t,height) -> (width-t,t) -> (t,t) ->
// (t,height) -> (0,height)`.
// 10 PLANE faces total: 2 U-shaped end caps (x = ox with -X normal, x = ox + length with
// +X normal) plus 8 rectangular walls with outward normals. Every face frame is
// right-handed (`y_dir = cross(z_dir, x_dir)`), so each CCW UV loop maps onto the exact
// 3D polygon. Non-finite origin, non-positive/non-finite extents, `2*t >= width`, and
// `t >= height` are rejected; any face-construction failure destroys the solid.
tbrep_make_u_channel :: proc(
	name: string,
	origin: [3]f64,
	length, width, height, t: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbbrk_finite3(origin) {
		return {}, false
	}
	if !tbrep_finite(length) || !tbrep_finite(width) || !tbrep_finite(height) || !tbrep_finite(t) {
		return {}, false
	}
	if !(length > 0 && width > 0 && height > 0 && t > 0) {
		return {}, false
	}
	if !(2.0 * t < width) || !(t < height) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	if !tbrep_finite(ox + length) || !tbrep_finite(oy + width) || !tbrep_finite(oz + height) ||
	   !tbrep_finite(oz + t) || !tbrep_finite(oy + t) || !tbrep_finite(oy + width - t) {
		return {}, false
	}

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 10)

	// End-cap loops in their face UV frames.
	// -X cap: origin {ox, oy, oz+height}, x_dir=+Y, y_dir=-Z ->
	// (u, v) = (y-oy, height-(z-oz)); reversed profile order keeps the loop CCW.
	cap_neg_x := [8][2]f64{
		{0, 0},
		{t, 0},
		{t, height - t},
		{width - t, height - t},
		{width - t, 0},
		{width, 0},
		{width, height},
		{0, height},
	}
	// +X cap: origin {ox+length, oy, oz}, x_dir=+Y, y_dir=+Z -> (u, v) = (y-oy, z-oz).
	cap_pos_x := [8][2]f64{
		{0, 0},
		{width, 0},
		{width, height},
		{width - t, height},
		{width - t, t},
		{t, t},
		{t, height},
		{0, height},
	}

	// Wall loops: u runs along the profile edge, v runs along +X from ox to ox+length.
	w_bottom := [4][2]f64{{0, 0}, {width, 0}, {width, length}, {0, length}}
	w_right := [4][2]f64{{0, 0}, {height, 0}, {height, length}, {0, length}}
	w_top_r := [4][2]f64{{0, 0}, {t, 0}, {t, length}, {0, length}}
	w_inner_r := [4][2]f64{{0, 0}, {height - t, 0}, {height - t, length}, {0, length}}
	w_floor := [4][2]f64{{0, 0}, {width - 2.0 * t, 0}, {width - 2.0 * t, length}, {0, length}}
	w_inner_l := [4][2]f64{{0, 0}, {height - t, 0}, {height - t, length}, {0, length}}
	w_top_l := [4][2]f64{{0, 0}, {t, 0}, {t, length}, {0, length}}
	w_left := [4][2]f64{{0, 0}, {height, 0}, {height, length}, {0, length}}

	ok_neg_x := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + height},
		{0, 1, 0},
		{-1, 0, 0},
		cap_neg_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:-x", name))),
	)
	ok_pos_x := tbrep_add_plane_face(
		&s,
		{ox + length, oy, oz},
		{0, 1, 0},
		{1, 0, 0},
		cap_pos_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:+x", name))),
	)
	// Bottom wall at z = oz, outward normal -Z.
	ok_bottom := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		w_bottom[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:bottom", name))),
	)
	// Outer right wall at y = oy + width, outward normal +Y.
	ok_right := tbrep_add_plane_face(
		&s,
		{ox, oy + width, oz},
		{0, 0, 1},
		{0, 1, 0},
		w_right[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:right", name))),
	)
	// Top of the right leg at z = oz + height, outward normal +Z.
	ok_top_r := tbrep_add_plane_face(
		&s,
		{ox, oy + width, oz + height},
		{0, -1, 0},
		{0, 0, 1},
		w_top_r[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:top_right", name))),
	)
	// Inner right leg face at y = oy + width - t, outward normal -Y.
	ok_inner_r := tbrep_add_plane_face(
		&s,
		{ox, oy + width - t, oz + height},
		{0, 0, -1},
		{0, -1, 0},
		w_inner_r[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:inner_right", name))),
	)
	// Channel floor at z = oz + t, outward normal +Z.
	ok_floor := tbrep_add_plane_face(
		&s,
		{ox, oy + width - t, oz + t},
		{0, -1, 0},
		{0, 0, 1},
		w_floor[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:floor", name))),
	)
	// Inner left leg face at y = oy + t, outward normal +Y.
	ok_inner_l := tbrep_add_plane_face(
		&s,
		{ox, oy + t, oz + t},
		{0, 0, 1},
		{0, 1, 0},
		w_inner_l[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:inner_left", name))),
	)
	// Top of the left leg at z = oz + height, outward normal +Z.
	ok_top_l := tbrep_add_plane_face(
		&s,
		{ox, oy + t, oz + height},
		{0, -1, 0},
		{0, 0, 1},
		w_top_l[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:top_left", name))),
	)
	// Outer left wall at y = oy, outward normal -Y.
	ok_left := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + height},
		{0, 0, -1},
		{0, -1, 0},
		w_left[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:uch:left", name))),
	)
	if !(ok_neg_x && ok_pos_x && ok_bottom && ok_right && ok_top_r && ok_inner_r && ok_floor &&
	     ok_inner_l && ok_top_l && ok_left) {
		tbrep_destroy(&s)
		return {}, false
	}
	if len(s.faces) != 10 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}
