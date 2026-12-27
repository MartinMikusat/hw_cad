package brep

import "core:fmt"
import "core:math"

import ir "hwcad:ir"

// Role:   Analytic B-Rep U-clevis / double-ear yoke bracket on top of the trimmed B-Rep
//         data model: a U-channel profile (opening toward +Z) extruded along +X with one
//         horizontal pin bore drilled through each ear wall. 12 exact faces total
//         (10 PLANE + 2 coaxial inward CYLINDRICAL_SURFACE pin bores), genus 2.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_add_cylinder_face,
//         tbrep_destroy, tbrep_make_frame) -> trimmed_brep_bool.odin (tbrep_circle_uv_loop)
//         -> callers that export or tessellate the watertight analytic shell.
// Note:   Every plane frame is right-handed with `y_dir = cross(normal, x_dir)`
//         (tbrep_make_frame), matching the verified `tbrep_make_u_channel` frames in
//         trimmed_brep_brackets.odin. Each pin-bore hole loop is emitted CW in the exact
//         UV frame of the ear wall it trims, so the outward-normal planes stay consistent.

@(private = "file")
tbcl_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbcl_finite3 :: proc(p: [3]f64) -> bool {
	return tbcl_finite(p[0]) && tbcl_finite(p[1]) && tbcl_finite(p[2])
}

// tbrep_clevis_volume returns the closed-form material volume of a U-clevis: a solid base
// slab of `base_h` under two `wall_t`-thick ear walls of `ear_h`, minus the two horizontal
// pin bores of radius `pin_r` through the wall thickness. Returns 0 for non-finite or
// non-positive dimensions, `2*wall_t >= depth`, a `pin_r` that does not fit inside the ear
// face, or a non-positive/ non-finite result.
tbrep_clevis_volume :: proc(width, depth, base_h, ear_h, wall_t, pin_r: f64) -> f64 {
	if !tbcl_finite(width) || !tbcl_finite(depth) || !tbcl_finite(base_h) ||
	   !tbcl_finite(ear_h) || !tbcl_finite(wall_t) || !tbcl_finite(pin_r) {
		return 0
	}
	if !(width > 0 && depth > 0 && base_h > 0 && ear_h > 0 && wall_t > 0 && pin_r > 0) {
		return 0
	}
	if !(2.0 * wall_t < depth) {
		return 0
	}
	if !(pin_r + TBREP_BOOL_EPS < 0.5 * min(width, ear_h)) {
		return 0
	}
	v := width * depth * base_h + 2.0 * width * wall_t * ear_h - 2.0 * math.PI * pin_r * pin_r * wall_t
	return v if tbcl_finite(v) && v > 0 else 0
}

// tbrep_make_clevis builds a closed 12-face analytic shell for a U-clevis / double-ear
// yoke bracket rooted at `origin`: `width` along +X, `depth` along +Y, `base_h + ear_h`
// along +Z (total height `H = base_h + ear_h`), ear wall thickness `wall_t` along +Y.
// The CCW U-profile in YZ is
// `(0,0) -> (depth,0) -> (depth,H) -> (depth-wall_t,H) -> (depth-wall_t,base_h) ->
// (wall_t,base_h) -> (wall_t,H) -> (0,H)`, extruded along +X over `[ox, ox + width]`.
// Faces: 2 U-shaped end PLANE caps (x = ox with -X normal, x = ox + width with +X normal),
// 4 rectangular ear-wall PLANEs at y = oy (-Y), oy + wall_t (+Y), oy + depth - wall_t (-Y),
// oy + depth (+Y) each carrying one CW pin-bore hole loop, the base bottom (z = oz, -Z),
// the channel floor (z = oz + base_h, +Z) and the two ear tops (z = oz + H, +Z), plus two
// coaxial inward CYLINDRICAL_SURFACE pin bores of radius `pin_r` along +Y:
// the left ear bore at y = oy and the right ear bore at y = oy + depth - wall_t, both with
// height `wall_t` and centred on `(ox + width*0.5, oz + base_h + ear_h*0.5)`.
// Every rejection reason (non-finite origin/dimensions, non-positive dimensions,
// `2*wall_t >= depth`, `segs < 8`, a `pin_r` that does not fit inside the ear face with a
// `TBREP_BOOL_EPS` margin, or a face that could not be built) is reported as an actionable
// message, and any face-construction failure destroys the partially built solid.
tbrep_make_clevis :: proc(
	name: string,
	origin: [3]f64,
	width, depth, base_h, ear_h, wall_t, pin_r: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbcl_finite3(origin) {
		return {}, fmt.tprintf("tbrep_make_clevis: origin %v must be finite in all 3 axes", origin), false
	}
	if !tbcl_finite(width) || !tbcl_finite(depth) || !tbcl_finite(base_h) ||
	   !tbcl_finite(ear_h) || !tbcl_finite(wall_t) || !tbcl_finite(pin_r) {
		return {}, fmt.tprintf(
			"tbrep_make_clevis: width=%v, depth=%v, base_h=%v, ear_h=%v, wall_t=%v and pin_r=%v must all be finite",
			width,
			depth,
			base_h,
			ear_h,
			wall_t,
			pin_r,
		), false
	}
	if !(width > 0 && depth > 0 && base_h > 0 && ear_h > 0 && wall_t > 0 && pin_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_clevis: width=%v, depth=%v, base_h=%v, ear_h=%v, wall_t=%v and pin_r=%v must all be strictly positive",
			width,
			depth,
			base_h,
			ear_h,
			wall_t,
			pin_r,
		), false
	}
	if !(2.0 * wall_t < depth) {
		return {}, fmt.tprintf(
			"tbrep_make_clevis: wall_t=%v must satisfy 2*wall_t (%v) < depth=%v; thin the ear walls or increase depth",
			wall_t,
			2.0 * wall_t,
			depth,
		), false
	}
	ear_limit := 0.5 * min(width, ear_h)
	if !(pin_r + TBREP_BOOL_EPS < ear_limit) {
		return {}, fmt.tprintf(
			"tbrep_make_clevis: pin_r=%v + margin %v must be smaller than 0.5*min(width=%v, ear_h=%v)=%v; shrink pin_r or enlarge the ears",
			pin_r,
			TBREP_BOOL_EPS,
			width,
			ear_h,
			ear_limit,
		), false
	}
	if segs < 8 {
		return {}, fmt.tprintf(
			"tbrep_make_clevis: segs=%d must be at least 8 (values above 256 are clamped); raise segs for a finer pin-bore loop",
			segs,
		), false
	}

	ox, oy, oz := origin[0], origin[1], origin[2]
	H := base_h + ear_h
	z_pin := oz + base_h + 0.5 * ear_h
	x_pin := ox + 0.5 * width
	if !tbcl_finite(ox + width) || !tbcl_finite(oy + depth) || !tbcl_finite(H) ||
	   !tbcl_finite(oz + H) || !tbcl_finite(z_pin) || !tbcl_finite(x_pin) {
		return {}, fmt.tprintf(
			"tbrep_make_clevis: origin %v + width=%v/depth=%v/base_h=%v+ear_h=%v overflows f64",
			origin,
			width,
			depth,
			base_h,
			ear_h,
		), false
	}
	// Guard against extents swallowed by a large origin (e.g. oz = 1e16, base_h = 1.0).
	if !(ox + width > ox) || !(oy + wall_t > oy) || !(oy + depth - wall_t > oy + wall_t) ||
	   !(oy + depth > oy + depth - wall_t) || !(oz + base_h > oz) || !(oz + H > oz + base_h) ||
	   !(depth - 2.0 * wall_t > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_clevis: origin %v is too large relative to width=%v, depth=%v, base_h=%v, ear_h=%v, wall_t=%v; the extents collapse to zero in f64",
			origin,
			width,
			depth,
			base_h,
			ear_h,
			wall_t,
		), false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	n := clamp(segs, 8, 256)

	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 12)

	// CW pin-bore hole loops in each ear wall's own UV frame. Three of the four walls put
	// their frame origin on the `z = oz + H` edge with u decreasing in z, so the hole centre
	// lands at u = ear_h/2; the outer +Y wall starts at `z = oz` with u increasing in z, so
	// its centre lands at u = base_h + ear_h/2. Every wall has v = x - ox, centre width/2.
	hole_ear := tbrep_circle_uv_loop({0.5 * ear_h, 0.5 * width}, pin_r, n, alloc)
	if hole_ear == nil {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_clevis: could not allocate the %d-segment ear-wall pin-bore trim loops at u=%v, v=%v, r=%v",
			n,
			0.5 * ear_h,
			0.5 * width,
			pin_r,
		), false
	}
	defer delete(hole_ear, alloc)
	hole_outer_y := tbrep_circle_uv_loop({base_h + 0.5 * ear_h, 0.5 * width}, pin_r, n, alloc)
	if hole_outer_y == nil {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_clevis: could not allocate the %d-segment outer +Y pin-bore trim loop at u=%v, v=%v, r=%v",
			n,
			base_h + 0.5 * ear_h,
			0.5 * width,
			pin_r,
		), false
	}
	defer delete(hole_outer_y, alloc)

	ear_holes := [1][][2]f64{hole_ear[:]}
	outer_y_holes := [1][][2]f64{hole_outer_y[:]}

	// U-profile extrude loops, in each face's exact UV frame.
	// -X cap: origin {ox, oy, oz+H}, x_dir=+Y, y_dir=-Z -> (u, v) = (y-oy, H-(z-oz)); the
	// reversed profile order keeps the loop CCW against the -X normal.
	cap_neg_x := [8][2]f64{
		{0, 0},
		{wall_t, 0},
		{wall_t, ear_h},
		{depth - wall_t, ear_h},
		{depth - wall_t, 0},
		{depth, 0},
		{depth, H},
		{0, H},
	}
	// +X cap: origin {ox+width, oy, oz}, x_dir=+Y, y_dir=+Z -> (u, v) = (y-oy, z-oz).
	cap_pos_x := [8][2]f64{
		{0, 0},
		{depth, 0},
		{depth, H},
		{depth - wall_t, H},
		{depth - wall_t, base_h},
		{wall_t, base_h},
		{wall_t, H},
		{0, H},
	}
	// Wall loops: u runs across the wall face, v runs along +X from ox to ox+width.
	w_bottom := [4][2]f64{{0, 0}, {depth, 0}, {depth, width}, {0, width}}
	w_side := [4][2]f64{{0, 0}, {H, 0}, {H, width}, {0, width}}
	w_top := [4][2]f64{{0, 0}, {wall_t, 0}, {wall_t, width}, {0, width}}
	w_inner := [4][2]f64{{0, 0}, {ear_h, 0}, {ear_h, width}, {0, width}}
	w_floor := [4][2]f64{{0, 0}, {depth - 2.0 * wall_t, 0}, {depth - 2.0 * wall_t, width}, {0, width}}

	ok_neg_x := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + H},
		{0, 1, 0},
		{-1, 0, 0},
		cap_neg_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F786E01)),
	)
	ok_pos_x := tbrep_add_plane_face(
		&s,
		{ox + width, oy, oz},
		{0, 1, 0},
		{1, 0, 0},
		cap_pos_x[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F787002)),
	)
	// Base bottom at z = oz, outward normal -Z.
	ok_bottom := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		w_bottom[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F626F03)),
	)
	// Outer right ear wall at y = oy + depth, outward normal +Y, one pin-bore hole.
	ok_right := tbrep_add_plane_face(
		&s,
		{ox, oy + depth, oz},
		{0, 0, 1},
		{0, 1, 0},
		w_side[:],
		outer_y_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F726904)),
	)
	// Top of the right ear at z = oz + H, outward normal +Z.
	ok_top_r := tbrep_add_plane_face(
		&s,
		{ox, oy + depth, oz + H},
		{0, -1, 0},
		{0, 0, 1},
		w_top[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F747205)),
	)
	// Inner right ear wall at y = oy + depth - wall_t, outward normal -Y, one pin-bore hole.
	ok_inner_r := tbrep_add_plane_face(
		&s,
		{ox, oy + depth - wall_t, oz + H},
		{0, 0, -1},
		{0, -1, 0},
		w_inner[:],
		ear_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F697206)),
	)
	// Channel floor at z = oz + base_h, outward normal +Z.
	ok_floor := tbrep_add_plane_face(
		&s,
		{ox, oy + depth - wall_t, oz + base_h},
		{0, -1, 0},
		{0, 0, 1},
		w_floor[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F666C07)),
	)
	// Inner left ear wall at y = oy + wall_t, outward normal +Y, one pin-bore hole.
	ok_inner_l := tbrep_add_plane_face(
		&s,
		{ox, oy + wall_t, oz + base_h},
		{0, 0, 1},
		{0, 1, 0},
		w_inner[:],
		ear_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F696C08)),
	)
	// Top of the left ear at z = oz + H, outward normal +Z.
	ok_top_l := tbrep_add_plane_face(
		&s,
		{ox, oy + wall_t, oz + H},
		{0, -1, 0},
		{0, 0, 1},
		w_top[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F746C09)),
	)
	// Outer left ear wall at y = oy, outward normal -Y, one pin-bore hole.
	ok_left := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + H},
		{0, 0, -1},
		{0, -1, 0},
		w_side[:],
		ear_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F6C650A)),
	)
	if !(ok_neg_x && ok_pos_x && ok_bottom && ok_right && ok_top_r && ok_inner_r && ok_floor &&
	     ok_inner_l && ok_top_l && ok_left) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_clevis: could not build the 10 planar U-channel faces for %q (origin %v, width=%v, depth=%v, base_h=%v, ear_h=%v, wall_t=%v); check for a degenerate frame or trim loop",
			name,
			origin,
			width,
			depth,
			base_h,
			ear_h,
			wall_t,
		), false
	}

	// Left ear pin bore, drilled inward along +Y from the outer -Y wall.
	ok_bore_l := tbrep_add_cylinder_face(
		&s,
		{x_pin, oy, z_pin},
		{1, 0, 0},
		{0, 1, 0},
		pin_r,
		wall_t,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F626C0B)),
	)
	if !ok_bore_l {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_clevis: could not build the left ear pin bore at (%v, %v, %v) with pin_r=%v and height wall_t=%v",
			x_pin,
			oy,
			z_pin,
			pin_r,
			wall_t,
		), false
	}
	// Right ear pin bore: coaxial with the left one, drilled inward along +Y from
	// y = oy + depth - wall_t.
	ok_bore_r := tbrep_add_cylinder_face(
		&s,
		{x_pin, oy + depth - wall_t, z_pin},
		{1, 0, 0},
		{0, 1, 0},
		pin_r,
		wall_t,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x636C765F62720C)),
	)
	if !ok_bore_r {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_clevis: could not build the right ear pin bore at (%v, %v, %v) with pin_r=%v and height wall_t=%v",
			x_pin,
			oy + depth - wall_t,
			z_pin,
			pin_r,
			wall_t,
		), false
	}

	want := 12
	if len(s.faces) != want {
		got := len(s.faces)
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_clevis: expected %d faces (10 U-channel planes + 2 pin bores) but built %d",
			want,
			got,
		), false
	}
	return s, "", true
}
