package brep

import "core:fmt"
import "core:math"
import "core:mem"
import ir "hwcad:ir"
import "hwcad:step_brep"

// Role:   Trimmed B-Rep boolean helpers — multi-hole plate construction and
//         through-hole subtraction on prismatic Z-aligned TBRep_Solid bodies.
// Wiring: tbrep_validate_holes -> tbrep_make_plate_with_holes (6 exact PLANE caps
//         + N inward CYLINDRICAL_SURFACE bores) and tbrep_subtract_through_hole
//         (appends a circular trim loop to both caps plus the bore face).

// Minimum clearance between a hole and a plate cap outer loop, and between
// two neighbouring holes (kept configurable at the call sites via TBREP_BOOL_EPS).
TBREP_BOOL_EPS :: 1e-6

TBRep_Hole :: struct {
	center: [2]f64,
	radius: f64,
}

@(private = "file")
tbrep_bool_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbrep_bool_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_bool_finite(p[0]) && tbrep_bool_finite(p[1]) && tbrep_bool_finite(p[2])
}

@(private = "file")
tbrep_bool_dot3 :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

// Clockwise (as seen in the face UV frame) circular trim loop, matching the hole
// winding convention of tbrep_make_box_with_through_hole (opposite the CCW outer loop).
tbrep_circle_uv_loop :: proc(center_uv: [2]f64, radius: f64, segs: int, alloc: mem.Allocator) -> [][2]f64 {
	pts := make([][2]f64, segs, alloc)
	if len(pts) != segs {
		return nil
	}
	for i in 0 ..< segs {
		ang := -2.0 * math.PI * f64(i) / f64(segs)
		pts[i] = {center_uv[0] + radius * math.cos(ang), center_uv[1] + radius * math.sin(ang)}
	}
	return pts
}

tbrep_free_loop_scratch :: proc(loops: [][][2]f64, alloc: mem.Allocator) {
	for l in loops {
		if len(l) > 0 {
			delete(l, alloc)
		}
	}
	if len(loops) > 0 {
		delete(loops, alloc)
	}
}

@(private = "file")
tbrep_bool_uv :: proc(frame: step_brep.Axis2_Placement_3D, p: [3]f64) -> [2]f64 {
	d := [3]f64{p[0] - frame.origin[0], p[1] - frame.origin[1], p[2] - frame.origin[2]}
	return {tbrep_bool_dot3(d, frame.x_dir), tbrep_bool_dot3(d, frame.y_dir)}
}

@(private = "file")
tbrep_bool_loop_center_half :: proc(uv_pts: [][2]f64) -> (center: [2]f64, half: f64) {
	u_min, u_max := uv_pts[0][0], uv_pts[0][0]
	v_min, v_max := uv_pts[0][1], uv_pts[0][1]
	for p in uv_pts[1:] {
		u_min = min(u_min, p[0])
		u_max = max(u_max, p[0])
		v_min = min(v_min, p[1])
		v_max = max(v_max, p[1])
	}
	return {(u_min + u_max) * 0.5, (v_min + v_max) * 0.5}, max(u_max - u_min, v_max - v_min) * 0.5
}

// Checks that a circular hole at `uv` (in `f`'s UV frame) fits strictly inside the
// cap face outer loop box and does not overlap/touch any existing hole trim loop.
@(private = "file")
tbrep_bool_cap_clearance :: proc(f: TBRep_Face, uv: [2]f64, radius: f64, cap_name: string) -> (err: string, ok: bool) {
	if uv[0] - radius < f.u_min + TBREP_BOOL_EPS || uv[0] + radius > f.u_max - TBREP_BOOL_EPS ||
	   uv[1] - radius < f.v_min + TBREP_BOOL_EPS || uv[1] + radius > f.v_max - TBREP_BOOL_EPS {
		return fmt.tprintf(
			"tbrep_subtract_through_hole: hole does not fit inside the %s cap (face id %v, u=[%v, %v], v=[%v, %v], radius %v, margin %v); shrink the radius or move the hole center inward",
			cap_name,
			u64(f.id),
			f.u_min,
			f.u_max,
			f.v_min,
			f.v_max,
			radius,
			TBREP_BOOL_EPS,
		), false
	}
	for lp, li in f.loops {
		if lp.is_outer || len(lp.uv_pts) < 3 {
			continue
		}
		lc, lhalf := tbrep_bool_loop_center_half(lp.uv_pts)
		du := uv[0] - lc[0]
		dv := uv[1] - lc[1]
		d := math.sqrt(du * du + dv * dv)
		if d <= radius + lhalf + TBREP_BOOL_EPS {
			return fmt.tprintf(
				"tbrep_subtract_through_hole: new hole at (%v, %v) r=%v on the %s cap overlaps existing hole loop[%d] (face id %v, loop entity %v, center (%v, %v)); move the hole or shrink the radius",
				uv[0],
				uv[1],
				radius,
				cap_name,
				li,
				u64(f.id),
				u64(lp.entity_id),
				lc[0],
				lc[1],
			), false
		}
	}
	return "", true
}

// Allocates a grown loop array for `f` without mutating it, so both caps can be
// committed together. Ownership of `uv_pts` transfers to the returned array.
@(private = "file")
tbrep_bool_grow_loops :: proc(f: ^TBRep_Face, uv_pts: [][2]f64, salt: u64, alloc: mem.Allocator) -> (loops: []TBRep_Loop, ok: bool) {
	if f == nil || len(uv_pts) < 3 {
		return nil, false
	}
	n := len(f.loops)
	out := make([]TBRep_Loop, n + 1, alloc)
	if len(out) != n + 1 {
		return nil, false
	}
	if n > 0 {
		copy(out, f.loops)
	}
	out[n] = TBRep_Loop{
		uv_pts    = uv_pts,
		is_outer  = false,
		entity_id = ir.Entity_Id(ir.hash64_mix(u64(f.id) ~ salt)),
	}
	return out, true
}

tbrep_validate_holes :: proc(origin: [3]f64, size: [3]f64, holes: []TBRep_Hole) -> (err: string, ok: bool) {
	if !tbrep_bool_finite3(origin) {
		return fmt.tprintf("tbrep_validate_holes: origin %v must be finite in all 3 axes", origin), false
	}
	if !tbrep_bool_finite3(size) || !(size[0] > 0 && size[1] > 0 && size[2] > 0) {
		return fmt.tprintf("tbrep_validate_holes: size %v must be finite and strictly positive on every axis", size), false
	}
	x0 := origin[0]
	y0 := origin[1]
	x1 := origin[0] + size[0]
	y1 := origin[1] + size[1]
	if !tbrep_bool_finite(x1) || !tbrep_bool_finite(y1) {
		return fmt.tprintf("tbrep_validate_holes: origin+size overflows f64 (%v + %v)", origin, size), false
	}
	margin := TBREP_BOOL_EPS
	for h, hi in holes {
		if !tbrep_bool_finite(h.center[0]) || !tbrep_bool_finite(h.center[1]) {
			return fmt.tprintf(
				"tbrep_validate_holes: hole[%d] center (%v, %v) must be finite in both XY axes",
				hi,
				h.center[0],
				h.center[1],
			), false
		}
		if !tbrep_bool_finite(h.radius) || !(h.radius > 0) {
			return fmt.tprintf(
				"tbrep_validate_holes: hole[%d] radius %v must be finite and > 0; set a positive bore radius",
				hi,
				h.radius,
			), false
		}
		if h.center[0] - h.radius < x0 + margin ||
		   h.center[0] + h.radius > x1 - margin ||
		   h.center[1] - h.radius < y0 + margin ||
		   h.center[1] + h.radius > y1 - margin {
			return fmt.tprintf(
				"tbrep_validate_holes: hole[%d] at (%v, %v) r=%v does not fit inside x=[%v, %v], y=[%v, %v] with margin %v; shrink the radius or move the hole inward",
				hi,
				h.center[0],
				h.center[1],
				h.radius,
				x0,
				x1,
				y0,
				y1,
				margin,
			), false
		}
	}
	for i in 0 ..< len(holes) {
		for j in i + 1 ..< len(holes) {
			du := holes[i].center[0] - holes[j].center[0]
			dv := holes[i].center[1] - holes[j].center[1]
			need := holes[i].radius + holes[j].radius + margin
			if du*du + dv*dv <= need*need {
				d := math.sqrt(du * du + dv * dv)
				return fmt.tprintf(
					"tbrep_validate_holes: hole[%d] (%v, %v, r=%v) and hole[%d] (%v, %v, r=%v) overlap or touch (center distance %v, required > %v); separate the holes or shrink their radii",
					i,
					holes[i].center[0],
					holes[i].center[1],
					holes[i].radius,
					j,
					holes[j].center[0],
					holes[j].center[1],
					holes[j].radius,
					d,
					need,
				), false
			}
		}
	}
	return "", true
}

tbrep_make_plate_with_holes :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	holes: []TBRep_Hole,
	hole_segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if verr, vok := tbrep_validate_holes(origin, size, holes); !vok {
		return {}, verr, false
	}
	segs := clamp(hole_segs, 8, 128)
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	sx, sy, sz := size[0], size[1], size[2]
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	base := ir.hash64_string(name)
	nh := len(holes)

	// Top face (+Z): x_dir=(1,0,0), y_dir=(0,1,0) -> (u,v) = (x-ox, y-oy).
	// Bottom face (-Z): x_dir=(0,1,0), y_dir=(1,0,0) -> (u,v) = (y-oy, x-ox).
	top_holes := make([][][2]f64, nh, alloc)
	bot_holes := make([][][2]f64, nh, alloc)
	defer tbrep_free_loop_scratch(top_holes, alloc)
	defer tbrep_free_loop_scratch(bot_holes, alloc)
	for h, hi in holes {
		top_holes[hi] = tbrep_circle_uv_loop({h.center[0] - ox, h.center[1] - oy}, h.radius, segs, alloc)
		bot_holes[hi] = tbrep_circle_uv_loop({h.center[1] - oy, h.center[0] - ox}, h.radius, segs, alloc)
		if top_holes[hi] == nil || bot_holes[hi] == nil {
			tbrep_destroy(&s)
			return {}, fmt.tprintf("tbrep_make_plate_with_holes: could not allocate trim loops for hole[%d] (%d segments)", hi, segs), false
		}
	}
	top_arg: [][][2]f64 = nil
	bot_arg: [][][2]f64 = nil
	if nh > 0 {
		top_arg = top_holes[:]
		bot_arg = bot_holes[:]
	}

	r_xy := [4][2]f64{{0, 0}, {sx, 0}, {sx, sy}, {0, sy}}
	r_yx := [4][2]f64{{0, 0}, {sy, 0}, {sy, sx}, {0, sx}}
	r_xz := [4][2]f64{{0, 0}, {sx, 0}, {sx, sz}, {0, sz}}
	r_zx := [4][2]f64{{0, 0}, {sz, 0}, {sz, sx}, {0, sx}}
	r_yz := [4][2]f64{{0, 0}, {sy, 0}, {sy, sz}, {0, sz}}
	r_zy := [4][2]f64{{0, 0}, {sz, 0}, {sz, sy}, {0, sy}}

	ok_zp := tbrep_add_plane_face(&s, {ox, oy, oz + sz}, {1, 0, 0}, {0, 0, 1}, r_xy[:], top_arg, true, ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("plate:+z"))))
	ok_zn := tbrep_add_plane_face(&s, {ox, oy, oz}, {0, 1, 0}, {0, 0, -1}, r_yx[:], bot_arg, true, ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("plate:-z"))))
	ok_yn := tbrep_add_plane_face(&s, {ox, oy, oz}, {1, 0, 0}, {0, -1, 0}, r_xz[:], nil, true, ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("plate:-y"))))
	ok_yp := tbrep_add_plane_face(&s, {ox, oy + sy, oz}, {0, 0, 1}, {0, 1, 0}, r_zx[:], nil, true, ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("plate:+y"))))
	ok_xp := tbrep_add_plane_face(&s, {ox + sx, oy, oz}, {0, 1, 0}, {1, 0, 0}, r_yz[:], nil, true, ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("plate:+x"))))
	ok_xn := tbrep_add_plane_face(&s, {ox, oy, oz}, {0, 0, 1}, {-1, 0, 0}, r_zy[:], nil, true, ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("plate:-x"))))
	if !(ok_zp && ok_zn && ok_yn && ok_yp && ok_xp && ok_xn) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf("tbrep_make_plate_with_holes: could not build the 6 plate boundary faces for %q (origin %v, size %v); check for a degenerate axis-aligned frame", name, origin, size), false
	}

	// Inward cylindrical bore faces (same_sense = false -> normal points toward the bore axis).
	bore_salt := ir.hash64_mix(base ~ ir.hash64_string("plate:bore"))
	for h, hi in holes {
		bid := ir.Entity_Id(ir.hash64_mix(bore_salt ~ u64(hi)))
		bores_ok := tbrep_add_cylinder_face(&s, {h.center[0], h.center[1], oz}, {1, 0, 0}, {0, 0, 1}, h.radius, sz, 2.0 * math.PI, false, bid)
		if !bores_ok {
			tbrep_destroy(&s)
			return {}, fmt.tprintf("tbrep_make_plate_with_holes: could not build the cylindrical bore face for hole[%d] (center (%v, %v), radius %v, height %v)", hi, h.center[0], h.center[1], h.radius, sz), false
		}
	}
	want := 6 + nh
	if len(s.faces) != want {
		got := len(s.faces)
		tbrep_destroy(&s)
		return {}, fmt.tprintf("tbrep_make_plate_with_holes: expected %d faces (6 plate + %d bores) but built %d", want, nh, got), false
	}
	return s, "", true
}

tbrep_subtract_through_hole :: proc(s: ^TBRep_Solid, cx, cy, radius: f64, hole_segs := 32) -> (err: string, ok: bool) {
	if s == nil {
		return "tbrep_subtract_through_hole: solid is nil; construct it with tbrep_make_plate_with_holes or tbrep_make_box first", false
	}
	if !tbrep_bool_finite(cx) || !tbrep_bool_finite(cy) || !tbrep_bool_finite(radius) || !(radius > 0) {
		return fmt.tprintf(
			"tbrep_subtract_through_hole: hole center (%v, %v) and radius %v must be finite with radius > 0",
			cx,
			cy,
			radius,
		), false
	}
	// Pick the outermost -Z (lowest z) and +Z (highest z) planar caps respecting same_sense.
	bot_idx, top_idx := -1, -1
	bot_z, top_z := math.inf_f64(1), math.inf_f64(-1)
	for f, fi in s.faces {
		if f.surf_kind != .Analytic || f.analytic.kind != .Plane {
			continue
		}
		sign := 1.0 if f.same_sense else -1.0
		zn := [3]f64{f.analytic.frame.z_dir[0] * sign, f.analytic.frame.z_dir[1] * sign, f.analytic.frame.z_dir[2] * sign}
		fz := f.analytic.frame.origin[2]
		if tbrep_bool_dot3(zn, [3]f64{0, 0, -1}) > 1.0 - 1e-9 && fz < bot_z {
			bot_idx = fi
			bot_z = fz
		}
		if tbrep_bool_dot3(zn, [3]f64{0, 0, 1}) > 1.0 - 1e-9 && fz > top_z {
			top_idx = fi
			top_z = fz
		}
	}
	if bot_idx < 0 || top_idx < 0 {
		missing := "missing -Z plane"
		if bot_idx < 0 && top_idx < 0 {
			missing = "neither -Z nor +Z plane found"
		} else if top_idx < 0 {
			missing = "missing +Z plane"
		}
		return fmt.tprintf(
			"tbrep_subtract_through_hole: solid %q has no prismatic Z-aligned caps (%s); through-hole subtraction needs a bottom (-Z) and top (+Z) planar face built by tbrep_make_box / tbrep_make_plate_with_holes",
			s.name,
			missing,
		), false
	}
	z_bot := s.faces[bot_idx].analytic.frame.origin[2]
	z_top := s.faces[top_idx].analytic.frame.origin[2]
	z_min := min(z_bot, z_top)
	z_max := max(z_bot, z_top)
	if !(z_max - z_min > TBREP_BOOL_EPS) {
		return fmt.tprintf(
			"tbrep_subtract_through_hole: cap planes at z=%v and z=%v are degenerate (thickness %v <= %v); give the plate a positive Z extent",
			z_bot,
			z_top,
			z_max - z_min,
			TBREP_BOOL_EPS,
		), false
	}
	p_bot := [3]f64{cx, cy, z_bot}
	p_top := [3]f64{cx, cy, z_top}
	uv_bot := tbrep_bool_uv(s.faces[bot_idx].analytic.frame, p_bot)
	uv_top := tbrep_bool_uv(s.faces[top_idx].analytic.frame, p_top)
	if cerr, cok := tbrep_bool_cap_clearance(s.faces[bot_idx], uv_bot, radius, "bottom (-Z)"); !cok {
		return cerr, false
	}
	if cerr, cok := tbrep_bool_cap_clearance(s.faces[top_idx], uv_top, radius, "top (+Z)"); !cok {
		return cerr, false
	}

	segs := clamp(hole_segs, 8, 128)
	alloc := s.allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	// Allocate trim loops and grown loop arrays BEFORE mutating `s`, so any
	// failure leaves the solid completely untouched (no orphaned bore face).
	bot_pts := tbrep_circle_uv_loop(uv_bot, radius, segs, alloc)
	top_pts := tbrep_circle_uv_loop(uv_top, radius, segs, alloc)
	if bot_pts == nil || top_pts == nil {
		if bot_pts != nil {
			delete(bot_pts, alloc)
		}
		if top_pts != nil {
			delete(top_pts, alloc)
		}
		return fmt.tprintf("tbrep_subtract_through_hole: could not allocate %d-segment circular trim loops", segs), false
	}
	base := ir.hash64_string(s.name)
	loop_salt := ir.hash64_mix(base ~ ir.hash64_string("hole:trim"))
	bot_salt := ir.hash64_mix(loop_salt ~ u64(0x110) ~ u64(len(s.faces[bot_idx].loops)))
	top_salt := ir.hash64_mix(loop_salt ~ u64(0x120) ~ u64(len(s.faces[top_idx].loops)))
	bot_new, bot_ok := tbrep_bool_grow_loops(&s.faces[bot_idx], bot_pts, bot_salt, alloc)
	top_new, top_ok := tbrep_bool_grow_loops(&s.faces[top_idx], top_pts, top_salt, alloc)
	if !(bot_ok && top_ok) {
		if bot_ok {
			delete(bot_new, alloc)
		}
		if top_ok {
			delete(top_new, alloc)
		}
		delete(bot_pts, alloc)
		delete(top_pts, alloc)
		return "tbrep_subtract_through_hole: could not grow the cap trim-loop arrays (out of memory)", false
	}
	bore_salt := ir.hash64_mix(base ~ ir.hash64_string("hole:bore"))
	bid := ir.Entity_Id(ir.hash64_mix(bore_salt ~ u64(len(s.faces))))
	if !tbrep_add_cylinder_face(s, {cx, cy, z_min}, {1, 0, 0}, {0, 0, 1}, radius, z_max - z_min, 2.0 * math.PI, false, bid) {
		delete(bot_new, alloc)
		delete(top_new, alloc)
		delete(bot_pts, alloc)
		delete(top_pts, alloc)
		return fmt.tprintf(
			"tbrep_subtract_through_hole: could not append the inward cylindrical bore face (center (%v, %v), radius %v, height %v)",
			cx,
			cy,
			radius,
			z_max - z_min,
		), false
	}
	// Commit: free the old loop slices on the solid's allocator, then install the grown ones.
	if len(s.faces[bot_idx].loops) > 0 {
		delete(s.faces[bot_idx].loops, alloc)
	}
	s.faces[bot_idx].loops = bot_new
	if len(s.faces[top_idx].loops) > 0 {
		delete(s.faces[top_idx].loops, alloc)
	}
	s.faces[top_idx].loops = top_new
	return "", true
}
