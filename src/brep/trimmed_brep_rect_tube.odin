package brep

import "core:fmt"
import ir "hwcad:ir"

// Role:   Hollow rectangular box-beam / frame tube TBRep_Solid builder (10 exact PLANE faces,
//         genus 1, 100% lossless AP242 ADVANCED_FACE export).
// Wiring: Uses tbrep_init, tbrep_add_plane_face, tbrep_destroy from trimmed_brep.odin.

tbrep_rect_tube_volume :: proc(w, d, h, wall: f64) -> f64 {
	return (w * d - (w - 2.0 * wall) * (d - 2.0 * wall)) * h
}

tbrep_rect_tube_area :: proc(w, d, h, wall: f64) -> f64 {
	iw := w - 2.0 * wall
	id := d - 2.0 * wall
	return 2.0 * (w * d - iw * id) + 2.0 * (w + d + iw + id) * h
}

@(private = "file")
tbrt_quad :: proc(s: ^TBRep_Solid, origin, x_dir, z_dir: [3]f64, u_len, v_len: f64, tag: string) -> bool {
	uv := [4][2]f64{{0, 0}, {u_len, 0}, {u_len, v_len}, {0, v_len}}
	return tbrep_add_plane_face(s, origin, x_dir, z_dir, uv[:], nil, true, ir.Entity_Id(ir.hash64_string(tag)))
}

tbrep_make_rect_tube :: proc(
	name: string,
	origin: [3]f64,
	w, d, h, wall: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbrep_finite(origin[0]) || !tbrep_finite(origin[1]) || !tbrep_finite(origin[2]) {
		return {}, false
	}
	if !tbrep_finite(w) || !tbrep_finite(d) || !tbrep_finite(h) || !tbrep_finite(wall) {
		return {}, false
	}
	if !(w > 0 && d > 0 && h > 0 && wall > 0) || !(2.0 * wall < min(w, d)) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	if !tbrep_finite(ox + w) || !tbrep_finite(oy + d) || !tbrep_finite(oz + h) {
		return {}, false
	}

	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 10)

	// Top cap (+Z): outer CCW [0..w]x[0..d], inner CW hole [wall..w-wall]x[wall..d-wall].
	top_outer := [4][2]f64{{0, 0}, {w, 0}, {w, d}, {0, d}}
	top_hole := [4][2]f64{{wall, wall}, {wall, d - wall}, {w - wall, d - wall}, {w - wall, wall}}
	top_holes := [1][][2]f64{top_hole[:]}
	f1 := tbrep_add_plane_face(&s, {ox, oy, oz + h}, {1, 0, 0}, {0, 0, 1}, top_outer[:], top_holes[:], true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:rt:+z", name))))

	// Bottom cap (-Z): x_dir=(0,1,0), z_dir=(0,0,-1) -> y_dir=(1,0,0), so (u,v)=(y-oy, x-ox).
	bot_outer := [4][2]f64{{0, 0}, {d, 0}, {d, w}, {0, w}}
	bot_hole := [4][2]f64{{wall, wall}, {wall, w - wall}, {d - wall, w - wall}, {d - wall, wall}}
	bot_holes := [1][][2]f64{bot_hole[:]}
	f2 := tbrep_add_plane_face(&s, {ox, oy, oz}, {0, 1, 0}, {0, 0, -1}, bot_outer[:], bot_holes[:], true,
		ir.Entity_Id(ir.hash64_string(fmt.tprintf("%s:rt:-z", name))))

	// 4 outer walls (right-handed frames: y_dir = cross(z_dir, x_dir) = +Z).
	f3 := tbrt_quad(&s, {ox, oy, oz}, {1, 0, 0}, {0, -1, 0}, w, h, fmt.tprintf("%s:rt:os", name))
	f4 := tbrt_quad(&s, {ox + w, oy, oz}, {0, 1, 0}, {1, 0, 0}, d, h, fmt.tprintf("%s:rt:oe", name))
	f5 := tbrt_quad(&s, {ox + w, oy + d, oz}, {-1, 0, 0}, {0, 1, 0}, w, h, fmt.tprintf("%s:rt:on", name))
	f6 := tbrt_quad(&s, {ox, oy + d, oz}, {0, -1, 0}, {-1, 0, 0}, d, h, fmt.tprintf("%s:rt:ow", name))

	// 4 inner hollow core walls (normals pointing INTO the cavity, y_dir = +Z).
	iw := w - 2.0 * wall
	id := d - 2.0 * wall
	f7 := tbrt_quad(&s, {ox + w - wall, oy + wall, oz}, {-1, 0, 0}, {0, 1, 0}, iw, h, fmt.tprintf("%s:rt:is", name))
	f8 := tbrt_quad(&s, {ox + w - wall, oy + d - wall, oz}, {0, -1, 0}, {-1, 0, 0}, id, h, fmt.tprintf("%s:rt:ie", name))
	f9 := tbrt_quad(&s, {ox + wall, oy + d - wall, oz}, {1, 0, 0}, {0, -1, 0}, iw, h, fmt.tprintf("%s:rt:in", name))
	f10 := tbrt_quad(&s, {ox + wall, oy + wall, oz}, {0, 1, 0}, {1, 0, 0}, id, h, fmt.tprintf("%s:rt:iw", name))

	if !(f1 && f2 && f3 && f4 && f5 && f6 && f7 && f8 && f9 && f10) || len(s.faces) != 10 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}
