package brep

import "core:math"
import ir "hwcad:ir"

// Role:   Exact analytic hexagonal prism (8 PLANE faces, genus 0) and hexagonal spacer /
//         standoff with coaxial circular through-bore (9 analytic faces, genus 1, 100%
//         lossless AP242 ADVANCED_FACE export).
// Wiring: Reuses tbrep_init, tbrep_add_plane_face, tbrep_add_cylinder_face, tbrep_circle_uv_loop,
//         and tbrep_destroy.

tbrep_hex_prism_volume :: proc(across_flats, h: f64) -> f64 {
	return 0.5 * math.SQRT_THREE * across_flats * across_flats * h
}

tbrep_hex_prism_area :: proc(across_flats, h: f64) -> f64 {
	return math.SQRT_THREE * across_flats * across_flats + 2.0 * math.SQRT_THREE * across_flats * h
}

tbrep_hex_standoff_volume :: proc(across_flats, bore_r, h: f64) -> f64 {
	return tbrep_hex_prism_volume(across_flats, h) - math.PI * bore_r * bore_r * h
}

@(private = "file")
tbhx_build :: proc(
	name: string,
	center_xy: [2]f64,
	z0, across_flats, bore_r, h: f64,
	with_bore: bool,
	segs: int,
	allocator: type_of(context.allocator),
) -> (s: TBRep_Solid, ok: bool) {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	if !tbrep_finite(center_xy[0]) || !tbrep_finite(center_xy[1]) || !tbrep_finite(z0) {
		return {}, false
	}
	if !tbrep_finite(across_flats) || !tbrep_finite(h) || !(across_flats > 0 && h > 0) {
		return {}, false
	}
	if with_bore {
		if !tbrep_finite(bore_r) || !(bore_r > 0) || !(across_flats * 0.5 - bore_r >= 1e-4) {
			return {}, false
		}
		if segs < 8 || segs > 256 {
			return {}, false
		}
	}
	cx, cy := center_xy[0], center_xy[1]
	r_circ := across_flats / math.SQRT_THREE
	if !tbrep_finite(r_circ) || !tbrep_finite(z0 + h) ||
	   !tbrep_finite(cx + r_circ) || !tbrep_finite(cx - r_circ) ||
	   !tbrep_finite(cy + r_circ) || !tbrep_finite(cy - r_circ) {
		return {}, false
	}

	verts: [6][2]f64
	bot_verts: [6][2]f64
	for k in 0 ..< 6 {
		ang := f64(k) * (math.PI / 3.0)
		verts[k] = {r_circ * math.cos(ang), r_circ * math.sin(ang)}
	}
	// Bottom cap frame: x_dir=(0,1,0), z_dir=(0,0,-1) -> y_dir=(1,0,0), so (u,v)=(y-cy, x-cx).
	for k in 0 ..< 6 {
		p := verts[5 - k]
		bot_verts[k] = {p[1], p[0]}
	}

	tbrep_init(&s, name, alloc)
	reserve(&s.faces, 9 if with_bore else 8)

	top_holes_buf: [1][][2]f64
	bot_holes_buf: [1][][2]f64
	top_holes: [][][2]f64
	bot_holes: [][][2]f64
	top_loop: [][2]f64
	bot_loop: [][2]f64
	if with_bore {
		top_loop = make([][2]f64, segs, alloc)
		bot_loop = make([][2]f64, segs, alloc)
		for i in 0 ..< segs {
			ang := -2.0 * math.PI * f64(i) / f64(segs) // CW trim hole on +Z cap
			top_loop[i] = {bore_r * math.cos(ang), bore_r * math.sin(ang)}
			// Bottom frame swaps (u,v)=(y,x) (reflects chirality), so +ang keeps CW orientation.
			bang := 2.0 * math.PI * f64(i) / f64(segs)
			bot_loop[i] = {bore_r * math.sin(bang), bore_r * math.cos(bang)}
		}
		top_holes_buf[0] = top_loop
		bot_holes_buf[0] = bot_loop
		top_holes = top_holes_buf[:]
		bot_holes = bot_holes_buf[:]
	}
	defer {
		if len(top_loop) > 0 { delete(top_loop, alloc) }
		if len(bot_loop) > 0 { delete(bot_loop, alloc) }
	}

	base_id := ir.hash64_string(name)
	f_top := tbrep_add_plane_face(&s, {cx, cy, z0 + h}, {1, 0, 0}, {0, 0, 1}, verts[:], top_holes, true,
		ir.Entity_Id(ir.hash64_mix(base_id ~ ir.hash64_string(":hx:+z"))))
	f_bot := tbrep_add_plane_face(&s, {cx, cy, z0}, {0, 1, 0}, {0, 0, -1}, bot_verts[:], bot_holes, true,
		ir.Entity_Id(ir.hash64_mix(base_id ~ ir.hash64_string(":hx:-z"))))
	if !(f_top && f_bot) {
		tbrep_destroy(&s)
		return {}, false
	}

	for k in 0 ..< 6 {
		p0 := verts[k]
		p1 := verts[(k + 1) % 6]
		dx := p1[0] - p0[0]
		dy := p1[1] - p0[1]
		seg_len := math.sqrt(dx * dx + dy * dy)
		if !(seg_len > 0) {
			tbrep_destroy(&s)
			return {}, false
		}
		x_dir := [3]f64{dx / seg_len, dy / seg_len, 0}
		z_dir := [3]f64{dy / seg_len, -dx / seg_len, 0} // outward normal for CCW profile
		quad := [4][2]f64{{0, 0}, {seg_len, 0}, {seg_len, h}, {0, h}}
		w_ok := tbrep_add_plane_face(
			&s,
			{cx + p0[0], cy + p0[1], z0},
			x_dir,
			z_dir,
			quad[:],
			nil,
			true,
			ir.Entity_Id(ir.hash64_mix(base_id ~ (u64(0x9e3779b97f4a7c15) * u64(k + 1)))),
		)
		if !w_ok {
			tbrep_destroy(&s)
			return {}, false
		}
	}

	if with_bore {
		bore_ok := tbrep_add_cylinder_face(
			&s,
			{cx, cy, z0},
			{1, 0, 0},
			{0, 0, 1},
			bore_r,
			h,
			2.0 * math.PI,
			false,
			ir.Entity_Id(ir.hash64_mix(base_id ~ ir.hash64_string(":hx:bore"))),
		)
		if !bore_ok {
			tbrep_destroy(&s)
			return {}, false
		}
	}
	return s, true
}

tbrep_make_hex_prism :: proc(
	name: string,
	center_xy: [2]f64,
	z0, across_flats, h: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	return tbhx_build(name, center_xy, z0, across_flats, 0, h, false, 0, allocator)
}

tbrep_make_hex_standoff :: proc(
	name: string,
	center_xy: [2]f64,
	z0, across_flats, bore_r, h: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	return tbhx_build(name, center_xy, z0, across_flats, bore_r, h, true, segs, allocator)
}
