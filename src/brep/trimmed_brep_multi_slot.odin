package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"

// Role:   Analytic B-Rep primitives for a rectangular plate with N disjoint rectangular
//         through-slots (6 + 4*N PLANE faces, genus N) and a hollow sphere with a closed
//         internal spherical void (2 concentric SPHERICAL_SURFACE faces, outer same_sense =
//         true, inner same_sense = false). Both are 100% lossless AP242 exportable.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_add_sphere_face,
//         tbrep_make_box, tbrep_destroy) -> callers that validate, export, or tessellate the
//         resulting watertight analytic shells.

// Local rectangular through-slot [x..x+w] x [y..y+d] in the plate's [0..W] x [0..D] frame.
TBRep_Slot :: struct {
	x, y, w, d: f64,
}

@(private = "file")
tbms_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbms_finite3 :: proc(p: [3]f64) -> bool {
	return tbms_finite(p[0]) && tbms_finite(p[1]) && tbms_finite(p[2])
}

// Axis-aligned planar rectangle [0..u_len] x [0..v_len] in the frame (x_dir, normal),
// with the right-handed frame y_dir = cross(normal, x_dir) completing the UV basis.
@(private = "file")
tbms_quad :: proc(s: ^TBRep_Solid, origin, x_dir, normal: [3]f64, u_len, v_len: f64, id: ir.Entity_Id) -> bool {
	uv := [4][2]f64{{0, 0}, {u_len, 0}, {u_len, v_len}, {0, v_len}}
	return tbrep_add_plane_face(s, origin, x_dir, normal, uv[:], nil, true, id)
}

// tbrep_multi_slot_plate_volume returns the closed-form material volume of a `w x d x h`
// plate carrying the given through-slots: w*d*h - sum(slot.w * slot.d * h).
tbrep_multi_slot_plate_volume :: proc(w, d, h: f64, slots: []TBRep_Slot) -> f64 {
	v := w * d * h
	for slot in slots {
		v -= slot.w * slot.d * h
	}
	return v
}

// tbrep_multi_slot_plate_area returns the closed-form surface area of a `w x d x h` plate
// carrying the given through-slots: the plate's six-face area plus, per slot, the four
// inward walls of area 2*(slot.w + slot.d)*h minus the two cap holes of area 2*slot.w*slot.d.
tbrep_multi_slot_plate_area :: proc(w, d, h: f64, slots: []TBRep_Slot) -> f64 {
	a := 2.0 * (w * d + w * h + d * h)
	for slot in slots {
		a += 2.0 * (slot.w + slot.d) * h - 2.0 * slot.w * slot.d
	}
	return a
}

// tbrep_make_multi_slot_plate builds a closed analytic shell for a `w x d x h` rectangular
// plate starting at `origin` carrying N pairwise-disjoint rectangular through-slots: a +Z
// top cap PLANE (CCW outer `[0..w]x[0..d]`, N CW slot holes), a mirrored -Z bottom cap PLANE
// (CCW outer `[0..d]x[0..w]` in its (y, x) UV frame, N CW slot holes), 4 outward outer wall
// PLANEs, and 4 inward slot wall PLANEs per slot whose normals point into the slot void —
// 6 + 4*N faces total and genus N (Euler characteristic 2 - 2*N). Non-finite origin or
// dimensions, non-positive plate dimensions, overflowing origin+size, and any slot that is
// non-finite, non-positive, not strictly inside the plate with a TBREP_BOOL_EPS margin, or
// separated from another slot by less than TBREP_BOOL_EPS on both X and Y are rejected with
// an actionable error naming the offending slot index before any solid is returned. Zero
// slots delegates to tbrep_make_box.
tbrep_make_multi_slot_plate :: proc(
	name: string,
	origin: [3]f64,
	w, d, h: f64,
	slots: []TBRep_Slot,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbms_finite3(origin) {
		return {}, fmt.tprintf("tbrep_make_multi_slot_plate: origin %v must be finite in all 3 axes", origin), false
	}
	if !tbms_finite(w) || !tbms_finite(d) || !tbms_finite(h) {
		return {}, fmt.tprintf("tbrep_make_multi_slot_plate: w=%v, d=%v and h=%v must all be finite", w, d, h), false
	}
	if !(w > 0 && d > 0 && h > 0) {
		return {}, fmt.tprintf("tbrep_make_multi_slot_plate: w=%v, d=%v and h=%v must all be strictly positive", w, d, h), false
	}
	if !tbms_finite(origin[0] + w) || !tbms_finite(origin[1] + d) || !tbms_finite(origin[2] + h) {
		return {}, fmt.tprintf("tbrep_make_multi_slot_plate: origin %v + (%v, %v, %v) overflows f64", origin, w, d, h), false
	}

	margin := TBREP_BOOL_EPS
	for slot, i in slots {
		if !tbms_finite(slot.x) || !tbms_finite(slot.y) || !tbms_finite(slot.w) || !tbms_finite(slot.d) {
			return {}, fmt.tprintf(
				"tbrep_make_multi_slot_plate: slot[%d] (x=%v, y=%v, w=%v, d=%v) must be finite",
				i,
				slot.x,
				slot.y,
				slot.w,
				slot.d,
			), false
		}
		if !(slot.w > 0 && slot.d > 0) {
			return {}, fmt.tprintf(
				"tbrep_make_multi_slot_plate: slot[%d] (x=%v, y=%v, w=%v, d=%v) must have strictly positive w and d",
				i,
				slot.x,
				slot.y,
				slot.w,
				slot.d,
			), false
		}
		x1 := slot.x + slot.w
		y1 := slot.y + slot.d
		if !tbms_finite(x1) || !tbms_finite(y1) {
			return {}, fmt.tprintf(
				"tbrep_make_multi_slot_plate: slot[%d] (x=%v, y=%v, w=%v, d=%v) overflows f64",
				i,
				slot.x,
				slot.y,
				slot.w,
				slot.d,
			), false
		}
		if slot.x < margin || slot.y < margin || x1 > w - margin || y1 > d - margin {
			return {}, fmt.tprintf(
				"tbrep_make_multi_slot_plate: slot[%d] spans [%v..%v] x [%v..%v], which is not strictly inside the plate [0..%v] x [0..%v] with a %v margin; shrink the slot or move it inward",
				i,
				slot.x,
				x1,
				slot.y,
				y1,
				w,
				d,
				margin,
			), false
		}
	}
	for a in 0 ..< len(slots) {
		for b in a + 1 ..< len(slots) {
			sa, sb := slots[a], slots[b]
			sep_x := max(sa.x - (sb.x + sb.w), sb.x - (sa.x + sa.w))
			sep_y := max(sa.y - (sb.y + sb.d), sb.y - (sa.y + sa.d))
			if sep_x < margin && sep_y < margin {
				return {}, fmt.tprintf(
					"tbrep_make_multi_slot_plate: slot[%d] (x=%v, y=%v, w=%v, d=%v) overlaps or touches slot[%d] (x=%v, y=%v, w=%v, d=%v); separate them by at least %v on X or Y",
					a,
					sa.x,
					sa.y,
					sa.w,
					sa.d,
					b,
					sb.x,
					sb.y,
					sb.w,
					sb.d,
					margin,
				), false
			}
		}
	}

	if len(slots) == 0 {
		box, box_ok := tbrep_make_box(name, origin, [3]f64{w, d, h}, allocator)
		if !box_ok {
			return {}, fmt.tprintf(
				"tbrep_make_multi_slot_plate: no slots given and tbrep_make_box rejected the %v x %v x %v plate at origin %v",
				w,
				d,
				h,
				origin,
			), false
		}
		return box, "", true
	}

	ox, oy, oz := origin[0], origin[1], origin[2]
	n := len(slots)
	expected := 6 + 4 * n

	tbrep_init(&s, name, allocator)
	alloc := s.allocator
	reserve(&s.faces, expected)

	id_base := ir.hash64_string(name)

	// Cap hole loops: CW rectangles in the top (x, y) frame and the mirrored bottom (y, x)
	// frame. tbrep_add_plane_face copies the loop points, so these scratch buffers are freed
	// on return.
	top_rects := make([][4][2]f64, n, alloc)
	defer delete(top_rects, alloc)
	bot_rects := make([][4][2]f64, n, alloc)
	defer delete(bot_rects, alloc)
	top_holes := make([][][2]f64, n, alloc)
	defer delete(top_holes, alloc)
	bot_holes := make([][][2]f64, n, alloc)
	defer delete(bot_holes, alloc)
	for slot, i in slots {
		x0, y0 := slot.x, slot.y
		x1, y1 := slot.x + slot.w, slot.y + slot.d
		top_rects[i] = [4][2]f64{{x0, y0}, {x0, y1}, {x1, y1}, {x1, y0}}
		bot_rects[i] = [4][2]f64{{y0, x0}, {y0, x1}, {y1, x1}, {y1, x0}}
		top_holes[i] = top_rects[i][:]
		bot_holes[i] = bot_rects[i][:]
	}

	// Top cap (+Z): outer CCW [0..w]x[0..d] in (x-ox, y-oy), N CW slot holes.
	top_outer := [4][2]f64{{0, 0}, {w, 0}, {w, d}, {0, d}}
	ok_top := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + h},
		{1, 0, 0},
		{0, 0, 1},
		top_outer[:],
		top_holes,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74626D7300000001)),
	)

	// Bottom cap (-Z): x_dir=(0,1,0), normal=(0,0,-1) -> y_dir=(1,0,0), so (u,v)=(y-oy, x-ox).
	bot_outer := [4][2]f64{{0, 0}, {d, 0}, {d, w}, {0, w}}
	ok_bot := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		bot_outer[:],
		bot_holes,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74626D7300000002)),
	)

	// 4 outer walls (outward normals; right-handed frames give y_dir = +Z).
	ok_os := tbms_quad(&s, {ox, oy, oz}, {1, 0, 0}, {0, -1, 0}, w, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74626D7300000003)))
	ok_oe := tbms_quad(&s, {ox + w, oy, oz}, {0, 1, 0}, {1, 0, 0}, d, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74626D7300000004)))
	ok_on := tbms_quad(&s, {ox + w, oy + d, oz}, {-1, 0, 0}, {0, 1, 0}, w, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74626D7300000005)))
	ok_ow := tbms_quad(&s, {ox, oy + d, oz}, {0, -1, 0}, {-1, 0, 0}, d, h, ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74626D7300000006)))

	// 4 slot walls per slot (normals pointing INTO the slot void; right-handed frames give
	// y_dir = +Z). Each slot owns four consecutive name-derived face ids.
	ok_walls := true
	for slot, i in slots {
		x0, y0 := slot.x, slot.y
		x1, y1 := slot.x + slot.w, slot.y + slot.d
		code := u64(0x74626D7300000100) + u64(i) * 4
		w0 := tbms_quad(&s, {ox + x1, oy + y0, oz}, {-1, 0, 0}, {0, 1, 0}, slot.w, h, ir.Entity_Id(ir.hash64_mix(id_base ~ (code + 0))))
		w1 := tbms_quad(&s, {ox + x1, oy + y1, oz}, {0, -1, 0}, {-1, 0, 0}, slot.d, h, ir.Entity_Id(ir.hash64_mix(id_base ~ (code + 1))))
		w2 := tbms_quad(&s, {ox + x0, oy + y1, oz}, {1, 0, 0}, {0, -1, 0}, slot.w, h, ir.Entity_Id(ir.hash64_mix(id_base ~ (code + 2))))
		w3 := tbms_quad(&s, {ox + x0, oy + y0, oz}, {0, 1, 0}, {1, 0, 0}, slot.d, h, ir.Entity_Id(ir.hash64_mix(id_base ~ (code + 3))))
		if !(w0 && w1 && w2 && w3) {
			ok_walls = false
			break
		}
	}

	built := len(s.faces)
	if !(ok_top && ok_bot && ok_os && ok_oe && ok_on && ok_ow && ok_walls) || built != expected {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_multi_slot_plate: failed to build all %d faces (6 outer + 4 per slot) for %d slot(s); only %d were built; check the plate and slot parameters",
			expected,
			n,
			built,
		), false
	}
	return s, "", true
}

// tbrep_hollow_sphere_volume returns the closed-form material volume of a hollow sphere:
// (4/3) * pi * (outer_r^3 - inner_r^3).
tbrep_hollow_sphere_volume :: proc(outer_r, inner_r: f64) -> f64 {
	return (4.0 / 3.0) * math.PI * (outer_r * outer_r * outer_r - inner_r * inner_r * inner_r)
}

// tbrep_make_hollow_sphere builds a closed analytic shell for a sphere of `outer_r` around
// `center` with a closed concentric internal spherical void of `inner_r`: the outer
// SPHERICAL_SURFACE face has `same_sense = true` (outward normal) and the inner void face
// has `same_sense = false` (normal pointing into the void, i.e. toward the center). Non-finite
// center or radii and radii that do not satisfy `0 < inner_r < outer_r` are rejected before
// any solid is returned.
tbrep_make_hollow_sphere :: proc(
	name: string,
	center: [3]f64,
	outer_r, inner_r: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbms_finite3(center) || !tbms_finite(outer_r) || !tbms_finite(inner_r) {
		return {}, false
	}
	if !(inner_r > 0 && inner_r < outer_r) {
		return {}, false
	}
	tbrep_init(&s, name, allocator)
	reserve(&s.faces, 2)
	id_base := ir.hash64_string(name)
	ok_outer := tbrep_add_sphere_face(
		&s,
		center,
		outer_r,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74626D7350483001)),
	)
	ok_inner := tbrep_add_sphere_face(
		&s,
		center,
		inner_r,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x74626D7350483002)),
	)
	if !(ok_outer && ok_inner) || len(s.faces) != 2 {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}
