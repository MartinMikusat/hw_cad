package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"

// Role:   Analytic B-Rep builders for two CNC-style fixture plates: a dovetail-slot plate
//         (10 exact PLANE faces: 2 eight-vertex end caps + 8 walls, YZ profile extruded
//         along +X) and a ribbed plate (10 exact PLANE faces: 2 eight-vertex end caps + 8
//         walls, inverted-T YZ profile extruded along +X). Both are 100% lossless AP242
//         ADVANCED_FACE PLANE geometry with closed-form volume.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_destroy) ->
//         trimmed_brep_dovetail_test.odin (validation, analytic props, STEP round trip).

@(private = "file")
tbdt_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_finite(p[0]) && tbrep_finite(p[1]) && tbrep_finite(p[2])
}

// tbdt_add_yz_walls adds one rectangular PLANE wall per edge of a CCW profile given in
// local (y, z) coordinates, extruded along +X from `ox` to `ox + length`. For an edge
// `a -> b`, x_dir is the unit edge tangent, the outward normal is the tangent rotated
// -90 degrees in (y, z), and y_dir = cross(normal, x_dir) = +X, so the CCW UV loop
// `{0,0} -> {L,0} -> {L,length} -> {0,length}` maps to the exact outward-facing wall.
@(private = "file")
tbdt_add_yz_walls :: proc(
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

// tbrep_dovetail_plate_volume returns the closed-form material volume of a dovetail-slot
// plate: the outer `width x height` rectangle minus the `(top_w + bot_w) / 2 * slot_depth`
// trapezoid slot, extruded across `length`.
tbrep_dovetail_plate_volume :: proc(length, width, height, top_w, bot_w, slot_depth: f64) -> f64 {
	return length * (width * height - 0.5 * (top_w + bot_w) * slot_depth)
}

// tbrep_make_dovetail_plate builds a closed analytic shell for a dovetail-slot plate
// extruded along +X (`x in [ox, ox + length]`) from the CCW 8-vertex dovetail profile in
// YZ (centered at `y = oy + width / 2`, opening toward +Z at `z = oz + height`, narrower
// `top_w` at the mouth and wider `bot_w` at the floor `z = oz + height - slot_depth`):
// `(0,0) -> (width,0) -> (width,height) -> (yc+tw,height) -> (yc+bw,height-slot_depth) ->
// (yc-bw,height-slot_depth) -> (yc-tw,height) -> (0,height)` with `tw = top_w / 2` and
// `bw = bot_w / 2`.
// 10 PLANE faces total: 2 eight-vertex end caps (x = ox with -X normal, x = ox + length
// with +X normal) plus 8 rectangular walls with outward normals. Every face frame is
// right-handed (`y_dir = cross(z_dir, x_dir)`), so each CCW UV loop maps onto the exact
// 3D polygon. Requires a finite origin, positive finite `length`, `width`, `height`,
// `top_w`, `bot_w`, `slot_depth`, `top_w < bot_w < width`, and `slot_depth < height`; any
// face-construction failure destroys the solid.
tbrep_make_dovetail_plate :: proc(
	name: string,
	origin: [3]f64,
	length, width, height, top_w, bot_w, slot_depth: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbdt_finite3(origin) {
		return {}, false
	}
	if !tbrep_finite(length) || !tbrep_finite(width) || !tbrep_finite(height) ||
	   !tbrep_finite(top_w) || !tbrep_finite(bot_w) || !tbrep_finite(slot_depth) {
		return {}, false
	}
	if !(length > 0 && width > 0 && height > 0) {
		return {}, false
	}
	if !(top_w > 0 && bot_w > 0 && slot_depth > 0) {
		return {}, false
	}
	if !(top_w < bot_w) || !(bot_w < width) {
		return {}, false
	}
	if !(slot_depth < height) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	yc := width * 0.5
	tw := top_w * 0.5
	bw := bot_w * 0.5
	top_z := oz + height
	floor_z := oz + height - slot_depth
	right_y := oy + yc
	if !tbrep_finite(ox + length) || !tbrep_finite(oy + width) || !tbrep_finite(top_z) ||
	   !tbrep_finite(floor_z) || !tbrep_finite(right_y + bw) || !tbrep_finite(right_y - bw) ||
	   !tbrep_finite(right_y + tw) || !tbrep_finite(right_y - tw) {
		return {}, false
	}

	// Local YZ profile, CCW in (y, z).
	profile := [8][2]f64{
		{0, 0},
		{width, 0},
		{width, height},
		{yc + tw, height},
		{yc + bw, height - slot_depth},
		{yc - bw, height - slot_depth},
		{yc - tw, height},
		{0, height},
	}

	// -X cap: frame x_dir=+Y, y_dir=-Z -> (u, v) = (y-oy, height-(z-oz)); reversed profile
	// order keeps the loop CCW.
	cap_neg_x: [8][2]f64
	for i in 0 ..< 8 {
		p := profile[7 - i]
		cap_neg_x[i] = {p[0], height - p[1]}
	}

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 10)

	ok_neg_x := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + height},
		{0, 1, 0},
		{-1, 0, 0},
		cap_neg_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:dovetail:-x", name))),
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
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:dovetail:+x", name))),
	)
	ok_walls := tbdt_add_yz_walls(&s, name, "dovetail", ox, oy, oz, length, profile[:])
	if !(ok_neg_x && ok_pos_x && ok_walls) {
		tbrep_destroy(&s)
		return {}, false
	}
	if len(s.faces) != 10 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// tbrep_rib_plate_volume returns the closed-form material volume of a ribbed plate: the
// `w x d x base_h` base slab plus the `w x rib_t x rib_h` vertical rib.
tbrep_rib_plate_volume :: proc(w, d, base_h, rib_t, rib_h: f64) -> f64 {
	return w * d * base_h + w * rib_t * rib_h
}

// tbrep_make_rib_plate builds a closed analytic shell for a ribbed plate extruded along +X
// (`x in [ox, ox + w]`) from the CCW 8-vertex inverted-T profile in YZ: base
// `[0..d] x [0..base_h]` plus a centered vertical rib of thickness `rib_t` and height
// `rib_h` on top (`yc = d / 2`, `ht = rib_t / 2`):
// `(0,0) -> (d,0) -> (d,base_h) -> (yc+ht,base_h) -> (yc+ht,base_h+rib_h) ->
// (yc-ht,base_h+rib_h) -> (yc-ht,base_h) -> (0,base_h)`.
// 10 PLANE faces total: 2 eight-vertex end caps (x = ox with -X normal, x = ox + w with
// +X normal) plus 8 rectangular walls with outward normals. Every face frame is
// right-handed (`y_dir = cross(z_dir, x_dir)`), so each CCW UV loop maps onto the exact
// 3D polygon. Requires a finite origin, positive finite `w`, `d`, `base_h`, `rib_t`,
// `rib_h`, and `rib_t < d`; any face-construction failure destroys the solid.
tbrep_make_rib_plate :: proc(
	name: string,
	origin: [3]f64,
	w, d, base_h, rib_t, rib_h: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbdt_finite3(origin) {
		return {}, false
	}
	if !tbrep_finite(w) || !tbrep_finite(d) || !tbrep_finite(base_h) ||
	   !tbrep_finite(rib_t) || !tbrep_finite(rib_h) {
		return {}, false
	}
	if !(w > 0 && d > 0 && base_h > 0 && rib_t > 0 && rib_h > 0) {
		return {}, false
	}
	if !(rib_t < d) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	yc := d * 0.5
	ht := rib_t * 0.5
	max_z := base_h + rib_h
	if !tbrep_finite(ox + w) || !tbrep_finite(oy + d) || !tbrep_finite(oz + max_z) ||
	   !tbrep_finite(oy + yc + ht) || !tbrep_finite(oy + yc - ht) {
		return {}, false
	}

	// Local YZ profile, CCW in (y, z): base slab plus centered vertical rib.
	profile := [8][2]f64{
		{0, 0},
		{d, 0},
		{d, base_h},
		{yc + ht, base_h},
		{yc + ht, max_z},
		{yc - ht, max_z},
		{yc - ht, base_h},
		{0, base_h},
	}

	// -X cap: frame x_dir=+Y, y_dir=-Z -> (u, v) = (y-oy, max_z-(z-oz)); reversed profile
	// order keeps the loop CCW.
	cap_neg_x: [8][2]f64
	for i in 0 ..< 8 {
		p := profile[7 - i]
		cap_neg_x[i] = {p[0], max_z - p[1]}
	}

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 10)

	ok_neg_x := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + max_z},
		{0, 1, 0},
		{-1, 0, 0},
		cap_neg_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:rib:-x", name))),
	)
	// +X cap: frame x_dir=+Y, y_dir=+Z -> (u, v) = (y-oy, z-oz).
	ok_pos_x := tbrep_add_plane_face(
		&s,
		{ox + w, oy, oz},
		{0, 1, 0},
		{1, 0, 0},
		profile[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:rib:+x", name))),
	)
	ok_walls := tbdt_add_yz_walls(&s, name, "rib", ox, oy, oz, w, profile[:])
	if !(ok_neg_x && ok_pos_x && ok_walls) {
		tbrep_destroy(&s)
		return {}, false
	}
	if len(s.faces) != 10 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}
