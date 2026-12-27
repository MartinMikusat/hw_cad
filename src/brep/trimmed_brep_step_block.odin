package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"

// Role:   Analytic B-Rep builders for two CNC-style blocks: a T-slot plate (14 exact PLANE
//         faces: 2 twelve-vertex end caps + 12 walls, YZ profile extruded along +X) and a
//         staircase block (`2 + 2 + 2*steps` exact PLANE faces, XZ profile extruded along
//         +Y). Both are 100% lossless AP242 ADVANCED_FACE PLANE geometry with closed-form
//         volume.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_destroy) ->
//         trimmed_brep_step_block_test.odin (validation, analytic props, STEP round trip).

@(private = "file")
tbsb_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_finite(p[0]) && tbrep_finite(p[1]) && tbrep_finite(p[2])
}

// tbsb_add_yz_walls adds one rectangular PLANE wall per edge of a CCW profile given in
// local (y, z) coordinates, extruded along +X from `ox` to `ox + length`. For an edge
// `a -> b`, x_dir is the unit edge tangent, the outward normal is the tangent rotated
// -90 degrees in (y, z), and y_dir = cross(normal, x_dir) = +X, so the CCW UV loop
// `{0,0} -> {L,0} -> {L,length} -> {0,length}` maps to the exact outward-facing wall.
@(private = "file")
tbsb_add_yz_walls :: proc(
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

// tbsb_add_xz_walls adds one rectangular PLANE wall per edge of a CCW profile given in
// local (x, z) coordinates, extruded along +Y from `oy` to `oy + width`. For an edge
// `a -> b`, x_dir is the unit edge tangent, the outward normal is the tangent rotated
// -90 degrees in (x, z), and y_dir = cross(normal, x_dir) = -Y, so the CCW UV loop
// `{0,0} -> {L,0} -> {L,width} -> {0,width}` maps to the exact outward-facing wall with
// v running along -Y from `oy + width` down to `oy`.
@(private = "file")
tbsb_add_xz_walls :: proc(
	s: ^TBRep_Solid,
	name: string,
	tag: string,
	ox, oy, oz, width: f64,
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
		loop := [4][2]f64{{0, 0}, {edge_len, 0}, {edge_len, width}, {0, width}}
		if !tbrep_add_plane_face(
			s,
			{ox + a[0], oy + width, oz + a[1]},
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

// tbrep_tslot_plate_volume returns the closed-form material volume of a T-slot plate:
// the outer `width x height` rectangle minus the `mouth_w x neck_h` mouth and the
// `slot_w x slot_h` undercut, extruded across `length`.
tbrep_tslot_plate_volume :: proc(length, width, height, mouth_w, neck_h, slot_w, slot_h: f64) -> f64 {
	return length * (width * height - mouth_w * neck_h - slot_w * slot_h)
}

// tbrep_make_tslot_plate builds a closed analytic shell for a T-slot plate extruded along
// +X (`x in [ox, ox + length]`) from the CCW 12-vertex T-slot profile in YZ (centered at
// `y = oy + width / 2`, opening toward +Z at `z = oz + height`):
// `(0,0) -> (width,0) -> (width,height) -> (yc+m,height) -> (yc+m,height-neck_h) ->
// (yc+sw,height-neck_h) -> (yc+sw,height-neck_h-slot_h) -> (yc-sw,height-neck_h-slot_h) ->
// (yc-sw,height-neck_h) -> (yc-m,height-neck_h) -> (yc-m,height) -> (0,height)`
// with `m = mouth_w / 2` and `sw = slot_w / 2`.
// 14 PLANE faces total: 2 twelve-vertex end caps (x = ox with -X normal, x = ox + length
// with +X normal) plus 12 rectangular walls with outward normals. Every face frame is
// right-handed (`y_dir = cross(z_dir, x_dir)`), so each CCW UV loop maps onto the exact
// 3D polygon. Requires `0 < mouth_w < slot_w < width`, `neck_h > 0`, `slot_h > 0`,
// `neck_h + slot_h < height`, `length > 0`, and a finite origin; any face-construction
// failure destroys the solid.
tbrep_make_tslot_plate :: proc(
	name: string,
	origin: [3]f64,
	length, width, height, mouth_w, neck_h, slot_w, slot_h: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbsb_finite3(origin) {
		return {}, false
	}
	if !tbrep_finite(length) || !tbrep_finite(width) || !tbrep_finite(height) ||
	   !tbrep_finite(mouth_w) || !tbrep_finite(neck_h) || !tbrep_finite(slot_w) || !tbrep_finite(slot_h) {
		return {}, false
	}
	if !(length > 0 && width > 0 && height > 0) {
		return {}, false
	}
	if !(mouth_w > 0) || !(mouth_w < slot_w) || !(slot_w < width) {
		return {}, false
	}
	if !(neck_h > 0 && slot_h > 0) || !(neck_h + slot_h < height) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	yc := width * 0.5
	m := mouth_w * 0.5
	sw := slot_w * 0.5
	top_z := oz + height
	neck_z := oz + height - neck_h
	slot_z := oz + height - neck_h - slot_h
	right_y := oy + yc
	if !tbrep_finite(ox + length) || !tbrep_finite(oy + width) || !tbrep_finite(top_z) ||
	   !tbrep_finite(neck_z) || !tbrep_finite(slot_z) || !tbrep_finite(right_y + sw) ||
	   !tbrep_finite(right_y - sw) {
		return {}, false
	}

	// Local YZ profile, CCW in (y, z).
	profile := [12][2]f64{
		{0, 0},
		{width, 0},
		{width, height},
		{yc + m, height},
		{yc + m, height - neck_h},
		{yc + sw, height - neck_h},
		{yc + sw, height - neck_h - slot_h},
		{yc - sw, height - neck_h - slot_h},
		{yc - sw, height - neck_h},
		{yc - m, height - neck_h},
		{yc - m, height},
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
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:tslot:-x", name))),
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
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:tslot:+x", name))),
	)
	ok_walls := tbsb_add_yz_walls(&s, name, "tslot", ox, oy, oz, length, profile[:])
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

// tbrep_stair_block_volume returns the closed-form material volume of a staircase block
// with `steps` treads of `run_x x rise_z` extruded across `width`.
tbrep_stair_block_volume :: proc(width, run_x, rise_z: f64, steps: int) -> f64 {
	return width * run_x * rise_z * f64(steps * (steps + 1) / 2)
}

// tbrep_make_stair_block builds a closed analytic shell for a staircase block extruded
// along +Y (`y in [oy, oy + width]`) from the CCW staircase profile in XZ: base along
// z = 0 from x = 0 to x = steps*run_x, vertically up the right edge x = steps*run_x to
// z = steps*rise_z, then stepping left and down back to (0, rise_z) and down to (0, 0).
// `2 + 2 + 2*steps` PLANE faces total (`steps = 3` gives 10): 2 staircase end caps
// (y = oy with -Y normal, y = oy + width with +Y normal) plus `2 + 2*steps` rectangular
// walls with outward normals. Every face frame is right-handed
// (`y_dir = cross(z_dir, x_dir)`), so each CCW UV loop maps onto the exact 3D polygon.
// Requires a finite origin, positive finite `width`, `run_x`, `rise_z`, and
// `2 <= steps <= 8`; any face-construction failure destroys the solid.
tbrep_make_stair_block :: proc(
	name: string,
	origin: [3]f64,
	width, run_x, rise_z: f64,
	steps: int,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbsb_finite3(origin) {
		return {}, false
	}
	if !tbrep_finite(width) || !tbrep_finite(run_x) || !tbrep_finite(rise_z) {
		return {}, false
	}
	if !(width > 0 && run_x > 0 && rise_z > 0) {
		return {}, false
	}
	if steps < 2 || steps > 8 {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	sf := f64(steps)
	max_x := sf * run_x
	max_z := sf * rise_z
	if !tbrep_finite(ox + max_x) || !tbrep_finite(oy + width) || !tbrep_finite(oz + max_z) {
		return {}, false
	}

	// Local XZ profile, CCW in (x, z). `steps = 3` yields:
	// (0,0) -> (3r,0) -> (3r,3h) -> (2r,3h) -> (2r,2h) -> (r,2h) -> (r,h) -> (0,h).
	profile: [18][2]f64
	n := 0
	profile[n] = {0, 0}
	n += 1
	profile[n] = {max_x, 0}
	n += 1
	profile[n] = {max_x, max_z}
	n += 1
	for k in 0 ..< steps - 1 {
		kk := steps - 1 - k
		profile[n] = {f64(kk) * run_x, f64(kk + 1) * rise_z}
		n += 1
		profile[n] = {f64(kk) * run_x, f64(kk) * rise_z}
		n += 1
	}
	profile[n] = {0, rise_z}
	n += 1

	// +Y cap: frame x_dir=+X, y_dir=-Z -> (u, v) = (x-ox, max_z-(z-oz)); reversed profile
	// order keeps the loop CCW.
	cap_pos_y: [18][2]f64
	for i in 0 ..< n {
		p := profile[n - 1 - i]
		cap_pos_y[i] = {p[0], max_z - p[1]}
	}

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 4 + 2 * steps)

	// -Y cap: frame x_dir=+X, y_dir=+Z -> (u, v) = (x-ox, z-oz).
	ok_neg_y := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, -1, 0},
		profile[:n],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:stair:-y", name))),
	)
	ok_pos_y := tbrep_add_plane_face(
		&s,
		{ox, oy + width, oz + max_z},
		{1, 0, 0},
		{0, 1, 0},
		cap_pos_y[:n],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:stair:+y", name))),
	)
	ok_walls := tbsb_add_xz_walls(&s, name, "stair", ox, oy, oz, width, profile[:n])
	if !(ok_neg_y && ok_pos_y && ok_walls) {
		tbrep_destroy(&s)
		return {}, false
	}
	if len(s.faces) != 4 + 2 * steps {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}
