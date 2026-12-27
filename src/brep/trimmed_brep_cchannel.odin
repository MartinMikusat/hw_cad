package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"

// Role:   Analytic B-Rep builders for two extruded CNC/molding profiles: a lipped C-channel
//         (14 exact PLANE faces: 2 twelve-vertex end caps + 12 walls, YZ profile extruded
//         along +X) and a right-triangle angle gusset (5 exact PLANE faces: 2 triangular end
//         caps + 3 walls, XZ profile extruded along +Y). Both are 100% lossless AP242
//         ADVANCED_FACE PLANE geometry with closed-form volume (and surface area for the
//         gusset).
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_destroy) ->
//         trimmed_brep_cchannel_test.odin (validation, analytic props, STEP round trip,
//         rigid transforms, DFM pull-axis check).

@(private = "file")
tbcc_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_finite(p[0]) && tbrep_finite(p[1]) && tbrep_finite(p[2])
}

// tbcc_add_yz_walls adds one rectangular PLANE wall per edge of a CCW profile given in
// local (y, z) coordinates, extruded along +X from `ox` to `ox + length`. For an edge
// `a -> b`, x_dir is the unit edge tangent, the outward normal is the tangent rotated
// -90 degrees in (y, z), and y_dir = cross(normal, x_dir) = +X, so the CCW UV loop
// `{0,0} -> {L,0} -> {L,length} -> {0,length}` maps to the exact outward-facing wall.
@(private = "file")
tbcc_add_yz_walls :: proc(
	s: ^TBRep_Solid,
	name: string,
	tag: string,
	ox, oy, oz, length: f64,
	profile: [][2]f64,
) -> bool {
	n := len(profile)
	if n < 3 {
		return false
	}
	for i in 0 ..< n {
		a := profile[i]
		b := profile[(i + 1) % n]
		dy := b[0] - a[0]
		dz := b[1] - a[1]
		edge_len := math.sqrt(dy * dy + dz * dz)
		if !(edge_len > 0) {
			return false
		}
		inv := 1.0 / edge_len
		x_dir := [3]f64{0, dy * inv, dz * inv}
		normal := [3]f64{0, dz * inv, -dy * inv}
		loop := [4][2]f64{{0, 0}, {edge_len, 0}, {edge_len, length}, {0, length}}
		if !tbrep_add_plane_face(
			s,
			{ox, oy + a[0], oz + a[1]},
			x_dir,
			normal,
			loop[:],
			nil,
			true,
			ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:%s:w%v", name, tag, i))),
		) {
			return false
		}
	}
	return true
}

// tbcc_add_xz_walls adds one rectangular PLANE wall per edge of a CCW profile given in
// local (x, z) coordinates, extruded along +Y from `oy` to `oy + thickness`. For an edge
// `a -> b`, x_dir is the unit edge tangent, the outward normal is the tangent rotated
// -90 degrees in (x, z), and y_dir = cross(normal, x_dir) = -Y, so the wall origin sits
// at `oy + thickness` and the CCW UV loop `{0,0} -> {L,0} -> {L,thickness} -> {0,thickness}`
// maps to the exact outward-facing wall.
@(private = "file")
tbcc_add_xz_walls :: proc(
	s: ^TBRep_Solid,
	name: string,
	tag: string,
	ox, oy, oz, thickness: f64,
	profile: [][2]f64,
) -> bool {
	n := len(profile)
	if n < 3 {
		return false
	}
	for i in 0 ..< n {
		a := profile[i]
		b := profile[(i + 1) % n]
		dx := b[0] - a[0]
		dz := b[1] - a[1]
		edge_len := math.sqrt(dx * dx + dz * dz)
		if !(edge_len > 0) {
			return false
		}
		inv := 1.0 / edge_len
		x_dir := [3]f64{dx * inv, 0, dz * inv}
		normal := [3]f64{dz * inv, 0, -dx * inv}
		loop := [4][2]f64{{0, 0}, {edge_len, 0}, {edge_len, thickness}, {0, thickness}}
		if !tbrep_add_plane_face(
			s,
			{ox + a[0], oy + thickness, oz + a[1]},
			x_dir,
			normal,
			loop[:],
			nil,
			true,
			ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:%s:w%v", name, tag, i))),
		) {
			return false
		}
	}
	return true
}

// tbrep_c_channel_volume returns the closed-form material volume of a lipped C-channel
// (0 for invalid/non-finite extents or a profile that violates `2*t < height`,
// `t < lip`, `2*lip < width`). The YZ cross-section is the base slab `width*t` plus the
// two vertical walls `2*(height - t)*t` plus the two inward top lips `2*(lip - t)*t`, i.e.
// `t * (width + 2*(height - t) + 2*(lip - t))`, which equals
// `width*height - (width - 2*t)*(height - t) + 2*(lip - t)*t` (outer rectangle minus the
// open cavity and the two lip overhangs), extruded across `length`.
tbrep_c_channel_volume :: proc(length, width, height, lip, t: f64) -> f64 {
	if !tbrep_finite(length) || !tbrep_finite(width) || !tbrep_finite(height) ||
	   !tbrep_finite(lip) || !tbrep_finite(t) {
		return 0
	}
	if !(length > 0 && width > 0 && height > 0 && lip > 0 && t > 0) {
		return 0
	}
	if !(2.0 * t < height) || !(t < lip) || !(2.0 * lip < width) {
		return 0
	}
	v := length * t * (width + 2.0 * (height - t) + 2.0 * (lip - t))
	return v if tbrep_finite(v) && v > 0 else 0
}

// tbrep_make_c_channel builds a closed analytic shell for a lipped C-channel extruded along
// +X (`x in [ox, ox + length]`) from the CCW 12-vertex profile in YZ (opening toward +Z at
// `z = oz + height`, width `width`, wall thickness `t`, inward top lips of width `lip` each):
// `(0,0) -> (width,0) -> (width,height) -> (width-lip,height) -> (width-lip,height-t) ->
// (width-t,height-t) -> (width-t,t) -> (t,t) -> (t,height-t) -> (lip,height-t) ->
// (lip,height) -> (0,height)`.
// 14 PLANE faces total: 2 twelve-vertex end caps (x = ox with -X normal, x = ox + length
// with +X normal) plus 12 rectangular walls with outward normals. Every face frame is
// right-handed (`y_dir = cross(z_dir, x_dir)`), so each CCW UV loop maps onto the exact
// 3D polygon. Requires a finite origin, positive finite `length`, `width`, `height`, `lip`,
// `t`, `2*t < height`, `t < lip`, and `2*lip < width`; any face-construction failure
// destroys the solid.
tbrep_make_c_channel :: proc(
	name: string,
	origin: [3]f64,
	length, width, height, lip, t: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbcc_finite3(origin) {
		return {}, false
	}
	if !tbrep_finite(length) || !tbrep_finite(width) || !tbrep_finite(height) ||
	   !tbrep_finite(lip) || !tbrep_finite(t) {
		return {}, false
	}
	if !(length > 0 && width > 0 && height > 0 && lip > 0 && t > 0) {
		return {}, false
	}
	if !(2.0 * t < height) || !(t < lip) || !(2.0 * lip < width) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	if !tbrep_finite(ox + length) || !tbrep_finite(oy + width) || !tbrep_finite(oz + height) ||
	   !tbrep_finite(oy + t) || !tbrep_finite(oy + lip) || !tbrep_finite(oy + width - lip) ||
	   !tbrep_finite(oy + width - t) || !tbrep_finite(oz + t) || !tbrep_finite(oz + height - t) {
		return {}, false
	}
	// Guard against extents swallowed by large origins (e.g. oz = 1e16, t = 1.0 -> oz + t == oz).
	if !(ox + length > ox) || !(oy + t > oy) || !(oy + lip > oy + t) ||
	   !(oy + width - lip > oy + lip) || !(oy + width - t > oy + width - lip) ||
	   !(oy + width > oy + width - t) || !(oz + t > oz) || !(oz + height - t > oz + t) ||
	   !(oz + height > oz + height - t) {
		return {}, false
	}

	// Local YZ profile, CCW in (y, z).
	profile := [12][2]f64{
		{0, 0},
		{width, 0},
		{width, height},
		{width - lip, height},
		{width - lip, height - t},
		{width - t, height - t},
		{width - t, t},
		{t, t},
		{t, height - t},
		{lip, height - t},
		{lip, height},
		{0, height},
	}

	// -X cap: frame x_dir=+Y, y_dir=-Z -> (u, v) = (y-oy, height-(z-oz)); reversed profile
	// order keeps the loop CCW.
	cap_neg_x: [12][2]f64
	for i in 0 ..< 12 {
		p := profile[11 - i]
		cap_neg_x[i] = {p[0], height - p[1]}
	}

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 14)

	ok_neg_x := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + height},
		{0, 1, 0},
		{-1, 0, 0},
		cap_neg_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:cchannel:-x", name))),
	)
	// +X cap: frame x_dir=+Y, y_dir=+Z -> (u, v) = (y-oy, z-oz).
	ok_pos_x := tbrep_add_plane_face(
		&s,
		{ox + length, oy, oz},
		{0, 1, 0},
		{1, 0, 0},
		profile[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:cchannel:+x", name))),
	)
	ok_walls := tbcc_add_yz_walls(&s, name, "cchannel", ox, oy, oz, length, profile[:])
	if !(ok_neg_x && ok_pos_x && ok_walls) {
		tbrep_destroy(&s)
		return {}, false
	}
	if len(s.faces) != 14 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// tbrep_angle_gusset_volume returns the closed-form material volume of a right-triangle
// angle gusset: `0.5 * leg_x * leg_z * thickness` (0 for invalid/non-finite extents).
tbrep_angle_gusset_volume :: proc(thickness, leg_x, leg_z: f64) -> f64 {
	if !tbrep_finite(thickness) || !tbrep_finite(leg_x) || !tbrep_finite(leg_z) {
		return 0
	}
	if !(thickness > 0 && leg_x > 0 && leg_z > 0) {
		return 0
	}
	v := 0.5 * leg_x * leg_z * thickness
	return v if tbrep_finite(v) && v > 0 else 0
}

// tbrep_angle_gusset_area returns the closed-form total surface area of a right-triangle
// angle gusset: two triangular caps `leg_x * leg_z` plus the three rectangular walls
// `thickness * (leg_x + leg_z + hypot(leg_x, leg_z))` (0 for invalid/non-finite extents).
tbrep_angle_gusset_area :: proc(thickness, leg_x, leg_z: f64) -> f64 {
	if !tbrep_finite(thickness) || !tbrep_finite(leg_x) || !tbrep_finite(leg_z) {
		return 0
	}
	if !(thickness > 0 && leg_x > 0 && leg_z > 0) {
		return 0
	}
	a := leg_x * leg_z + thickness * (leg_x + leg_z + math.sqrt(leg_x * leg_x + leg_z * leg_z))
	return a if tbrep_finite(a) && a > 0 else 0
}

// tbrep_make_angle_gusset builds a closed analytic shell for a right-triangle angle gusset
// extruded along +Y (`y in [oy, oy + thickness]`) from the CCW 3-vertex XZ profile
// `(0,0) -> (leg_x,0) -> (0,leg_z)`.
// 5 PLANE faces total: 2 triangular end caps (y = oy with -Y normal, y = oy + thickness
// with +Y normal) plus 3 rectangular walls with outward normals. Every face frame is
// right-handed (`y_dir = cross(z_dir, x_dir)`), so each CCW UV loop maps onto the exact
// 3D polygon. Requires a finite origin and positive finite `thickness`, `leg_x`, `leg_z`;
// any face-construction failure destroys the solid.
tbrep_make_angle_gusset :: proc(
	name: string,
	origin: [3]f64,
	thickness, leg_x, leg_z: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbcc_finite3(origin) {
		return {}, false
	}
	if !tbrep_finite(thickness) || !tbrep_finite(leg_x) || !tbrep_finite(leg_z) {
		return {}, false
	}
	if !(thickness > 0 && leg_x > 0 && leg_z > 0) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	if !tbrep_finite(ox + leg_x) || !tbrep_finite(oy + thickness) || !tbrep_finite(oz + leg_z) {
		return {}, false
	}
	// Guard against extents swallowed by large origins (e.g. oz = 1e16, leg_z = 1.0 -> oz + leg_z == oz).
	if !(ox + leg_x > ox) || !(oy + thickness > oy) || !(oz + leg_z > oz) {
		return {}, false
	}

	// Local XZ profile, CCW in (x, z).
	profile := [3][2]f64{{0, 0}, {leg_x, 0}, {0, leg_z}}
	// +Y cap: frame x_dir=+X, y_dir=-Z -> (u, v) = (x-ox, leg_z-(z-oz)); reversed profile
	// order keeps the loop CCW: {0,0} -> {leg_x, leg_z} -> {0, leg_z}.
	cap_pos_y := [3][2]f64{{0, 0}, {leg_x, leg_z}, {0, leg_z}}

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 5)

	ok_neg_y := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, -1, 0},
		profile[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:gusset:-y", name))),
	)
	ok_pos_y := tbrep_add_plane_face(
		&s,
		{ox, oy + thickness, oz + leg_z},
		{1, 0, 0},
		{0, 1, 0},
		cap_pos_y[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:gusset:+y", name))),
	)
	ok_walls := tbcc_add_xz_walls(&s, name, "gusset", ox, oy, oz, thickness, profile[:])
	if !(ok_neg_y && ok_pos_y && ok_walls) {
		tbrep_destroy(&s)
		return {}, false
	}
	if len(s.faces) != 5 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}
