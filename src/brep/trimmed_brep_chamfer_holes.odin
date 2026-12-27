package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"

// Role:   Chamfered-plate (4 corner 45-degree bevels) solids with N circular
//         through-holes: the octagonal CCW footprint (4-corner box when chamfer == 0)
//         from trimmed_brep_chamfer.odin plus CW circular trim loops on both PLANE caps
//         and one inward CYLINDRICAL_SURFACE bore per hole.
// Wiring: tbrep_validate_holes (rectangle containment + hole/hole separation) ->
//         tbrep_chamfered_plate_clearance (corner-bevel line clearance) ->
//         tbrep_make_chamfered_plate_with_holes; zero holes delegates verbatim to
//         tbrep_make_chamfered_plate, and the analytic volume is
//         tbrep_chamfered_plate_with_holes_volume.

@(private = "file")
tbchh_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbchh_finite3 :: proc(p: [3]f64) -> bool {
	return tbchh_finite(p[0]) && tbchh_finite(p[1]) && tbchh_finite(p[2])
}

// Checks that every hole disc lies strictly clear of all four 45-degree corner bevel
// lines of the [0..w] x [0..d] footprint: the signed distance from the center to a
// bevel line (x + y - c for bottom-left, etc.) must exceed r * sqrt(2) + TBREP_BOOL_EPS.
// `holes` are in local plate coordinates (already origin-relative).
tbrep_chamfered_plate_clearance :: proc(w, d, chamfer: f64, holes: []TBRep_Hole) -> (err: string, ok: bool) {
	if !(chamfer > 0) || len(holes) == 0 {
		return "", true
	}
	if !tbchh_finite(w) || !tbchh_finite(d) || !tbchh_finite(chamfer) {
		return fmt.tprintf(
			"tbrep_make_chamfered_plate_with_holes: w=%v, d=%v and chamfer=%v must all be finite",
			w,
			d,
			chamfer,
		), false
	}
	c := chamfer
	for hl, hi in holes {
		lx := hl.center[0]
		ly := hl.center[1]
		if !tbchh_finite(lx) || !tbchh_finite(ly) || !tbchh_finite(hl.radius) || !(hl.radius > 0) {
			return fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: hole[%d] has non-finite or non-positive parameters (%v, %v, r=%v)",
				hi,
				lx,
				ly,
				hl.radius,
			), false
		}
		need := hl.radius * math.sqrt(2.0) + TBREP_BOOL_EPS
		// Bottom-left bevel (0, c)-(c, 0): line x + y = c.
		bl := lx + ly - c
		if !(bl > need) {
			return fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: hole[%d] at local (%v, %v) r=%v clips the bottom-left corner bevel (0, %v)-(%v, 0): bevel-line distance %v must exceed r*sqrt(2)+eps=%v; move the hole inward, shrink its radius, or reduce the chamfer",
				hi,
				lx,
				ly,
				hl.radius,
				c,
				c,
				bl,
				need,
			), false
		}
		// Bottom-right bevel (w-c, 0)-(w, c): line (w - x) + y = c.
		br := (w - lx) + ly - c
		if !(br > need) {
			return fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: hole[%d] at local (%v, %v) r=%v clips the bottom-right corner bevel (%v, 0)-(%v, %v): bevel-line distance %v must exceed r*sqrt(2)+eps=%v; move the hole inward, shrink its radius, or reduce the chamfer",
				hi,
				lx,
				ly,
				hl.radius,
				w - c,
				w,
				c,
				br,
				need,
			), false
		}
		// Top-right bevel (w, d-c)-(w-c, d): line (w - x) + (d - y) = c.
		tr := (w - lx) + (d - ly) - c
		if !(tr > need) {
			return fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: hole[%d] at local (%v, %v) r=%v clips the top-right corner bevel (%v, %v)-(%v, %v): bevel-line distance %v must exceed r*sqrt(2)+eps=%v; move the hole inward, shrink its radius, or reduce the chamfer",
				hi,
				lx,
				ly,
				hl.radius,
				w,
				d - c,
				w - c,
				d,
				tr,
				need,
			), false
		}
		// Top-left bevel (c, d)-(0, d-c): line x + (d - y) = c.
		tl := lx + (d - ly) - c
		if !(tl > need) {
			return fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: hole[%d] at local (%v, %v) r=%v clips the top-left corner bevel (%v, %v)-(0, %v): bevel-line distance %v must exceed r*sqrt(2)+eps=%v; move the hole inward, shrink its radius, or reduce the chamfer",
				hi,
				lx,
				ly,
				hl.radius,
				c,
				d,
				d - c,
				tl,
				need,
			), false
		}
	}
	return "", true
}

// tbrep_make_chamfered_plate_with_holes builds a closed analytic shell for the chamfered
// plate footprint with N circular through-holes: one +Z PLANE cap (CW circular trim loops),
// one -Z PLANE cap (likewise), one PLANE wall per footprint segment (8 for chamfer > 0,
// 4 for chamfer == 0) and one inward CYLINDRICAL_SURFACE bore per hole.
// Non-finite or non-positive w/d/h, a chamfer with 2*chamfer >= min(w, d), a hole rejected
// by tbrep_validate_holes or a hole clipping a corner bevel is reported as an actionable
// error naming the offending hole index. No holes degrades to tbrep_make_chamfered_plate.
tbrep_make_chamfered_plate_with_holes :: proc(
	name: string,
	origin: [3]f64,
	w, d, h, chamfer: f64,
	holes: []TBRep_Hole,
	hole_segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbchh_finite3(origin) {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: origin %v must be finite in all 3 axes", origin), false
	}
	if !tbchh_finite(w) || !tbchh_finite(d) || !tbchh_finite(h) {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: w=%v, d=%v and h=%v must all be finite", w, d, h), false
	}
	if !(w > 0 && d > 0 && h > 0) {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: w=%v, d=%v and h=%v must all be strictly positive", w, d, h), false
	}
	if !tbchh_finite(origin[0] + w) || !tbchh_finite(origin[1] + d) || !tbchh_finite(origin[2] + h) {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: origin %v + extents (%v, %v, %v) overflows f64", origin, w, d, h), false
	}
	if !tbchh_finite(chamfer) || chamfer < 0 {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: chamfer=%v must be finite and >= 0", chamfer), false
	}
	if chamfer > 0 && !(chamfer * math.sqrt(2.0) > 1e-12) {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: chamfer=%v produces a degenerate bevel segment (<= 1e-12)", chamfer), false
	}
	short := min(w, d)
	if !(2.0 * chamfer < short) {
		return {}, fmt.tprintf(
			"tbrep_make_chamfered_plate_with_holes: chamfer=%v is too large for a %v x %v footprint (requires 2*chamfer < %v); shrink chamfer below %v",
			chamfer,
			w,
			d,
			short,
			short * 0.5,
		), false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	if len(holes) == 0 {
		plain, plain_ok := tbrep_make_chamfered_plate(name, origin, w, d, h, chamfer, alloc)
		if !plain_ok {
			return {}, fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: no holes given and the plain chamfered plate (origin %v, %v x %v x %v, chamfer %v) could not be built; check the footprint",
				origin,
				w,
				d,
				h,
				chamfer,
			), false
		}
		return plain, "", true
	}

	if verr, vok := tbrep_validate_holes(origin, {w, d, h}, holes); !vok {
		return {}, verr, false
	}
	local_holes := make([]TBRep_Hole, len(holes), alloc)
	if local_holes == nil {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: could not allocate %d local hole records", len(holes)), false
	}
	defer delete(local_holes, alloc)
	for hl, hi in holes {
		local_holes[hi] = {center = {hl.center[0] - origin[0], hl.center[1] - origin[1]}, radius = hl.radius}
	}
	if ferr, fok := tbrep_chamfered_plate_clearance(w, d, chamfer, local_holes); !fok {
		return {}, ferr, false
	}

	n := 8 if chamfer > 0 else 4
	profile := make([][2]f64, n, alloc)
	if profile == nil {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: could not allocate the %d-point plate profile", n), false
	}
	defer delete(profile, alloc)
	if chamfer > 0 {
		profile[0] = {0, chamfer}
		profile[1] = {chamfer, 0}
		profile[2] = {w - chamfer, 0}
		profile[3] = {w, chamfer}
		profile[4] = {w, d - chamfer}
		profile[5] = {w - chamfer, d}
		profile[6] = {chamfer, d}
		profile[7] = {0, d - chamfer}
	} else {
		profile[0] = {0, 0}
		profile[1] = {w, 0}
		profile[2] = {w, d}
		profile[3] = {0, d}
	}

	segs := clamp(hole_segs, 8, 128)
	ox, oy, oz := origin[0], origin[1], origin[2]

	// Bottom cap (-Z): x_dir=(0,1,0), z_dir=(0,0,-1) -> (u, v) = (y - oy, x - ox), which
	// mirrors chirality, so the reversed profile is CCW in this UV space. The top cap
	// passes `profile[:]` directly because tbrep_add_plane_face copies its input loops.
	bot_uv := make([][2]f64, n, alloc)
	if bot_uv == nil {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: could not allocate the %d-point bottom cap loop", n), false
	}
	defer delete(bot_uv, alloc)
	for i in 0 ..< n {
		q := profile[n - 1 - i]
		bot_uv[i] = {q[1], q[0]}
	}

	nh := len(local_holes)
	top_holes := make([][][2]f64, nh, alloc)
	if top_holes == nil {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: could not allocate %d top cap trim-loop slots", nh), false
	}
	defer tbrep_free_loop_scratch(top_holes, alloc)
	bot_holes := make([][][2]f64, nh, alloc)
	if bot_holes == nil {
		return {}, fmt.tprintf("tbrep_make_chamfered_plate_with_holes: could not allocate %d bottom cap trim-loop slots", nh), false
	}
	defer tbrep_free_loop_scratch(bot_holes, alloc)
	for hl, hi in local_holes {
		top_holes[hi] = tbrep_circle_uv_loop({hl.center[0], hl.center[1]}, hl.radius, segs, alloc)
		bot_holes[hi] = tbrep_circle_uv_loop({hl.center[1], hl.center[0]}, hl.radius, segs, alloc)
		if top_holes[hi] == nil || bot_holes[hi] == nil {
			return {}, fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: could not allocate %d-segment trim loops for hole[%d] at (%v, %v) r=%v",
				segs,
				hi,
				hl.center[0],
				hl.center[1],
				hl.radius,
			), false
		}
	}

	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	face_capacity := 2 + n + nh
	reserve(&s.faces, face_capacity)

	top_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + h},
		{1, 0, 0},
		{0, 0, 1},
		profile[:],
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6368685F7A7001)),
	)
	bot_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		bot_uv[:],
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6368685F7A6E02)),
	)
	if !(top_ok && bot_ok) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_chamfered_plate_with_holes: could not build the %d-point capped plate faces for %q (origin %v, %v x %v x %v, chamfer %v); check the footprint and the hole trim loops",
			n,
			name,
			origin,
			w,
			d,
			h,
			chamfer,
		), false
	}

	// One planar wall per profile segment: u runs along the chord, v runs up in Z, and the
	// face normal is the CCW outward right normal (dy, -dx, 0) / len.
	walls := 0
	for i in 0 ..< n {
		a := profile[i]
		b := profile[(i + 1) % n]
		dx := b[0] - a[0]
		dy := b[1] - a[1]
		seg_len := math.sqrt(dx * dx + dy * dy)
		if !(seg_len > 1e-12) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: profile segment %d/%d is degenerate (length %v); increase the footprint or reduce the chamfer",
				i,
				n,
				seg_len,
			), false
		}
		tangent := [3]f64{dx / seg_len, dy / seg_len, 0}
		normal := [3]f64{dy / seg_len, -dx / seg_len, 0}
		wall_uv := [4][2]f64{{0, 0}, {seg_len, 0}, {seg_len, h}, {0, h}}
		wall_origin := [3]f64{ox + a[0], oy + a[1], oz}
		if !tbrep_add_plane_face(
			&s,
			wall_origin,
			tangent,
			normal,
			wall_uv[:],
			nil,
			true,
			ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6368685F776103 ~ u64(i))),
		) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: could not build the side wall for profile segment %d/%d (origin (%v, %v, %v), length %v); the profile is degenerate",
				i,
				n,
				wall_origin[0],
				wall_origin[1],
				wall_origin[2],
				seg_len,
			), false
		}
		walls += 1
	}

	// Inward cylindrical bore faces (same_sense = false -> normal points toward the bore axis).
	for hl, hi in local_holes {
		if !tbrep_add_cylinder_face(
			&s,
			{hl.center[0] + ox, hl.center[1] + oy, oz},
			{1, 0, 0},
			{0, 0, 1},
			hl.radius,
			h,
			2.0 * math.PI,
			false,
			ir.Entity_Id(ir.hash64_mix(id_base ~ 0x6368685F626F04 ~ u64(hi))),
		) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_chamfered_plate_with_holes: could not build the cylindrical bore face for hole[%d] (center (%v, %v) r=%v, depth %v)",
				hi,
				hl.center[0] + ox,
				hl.center[1] + oy,
				hl.radius,
				h,
			), false
		}
	}

	want := 2 + walls + nh
	if len(s.faces) != want {
		got := len(s.faces)
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_chamfered_plate_with_holes: expected %d faces (%d caps + %d walls + %d bores) but built %d",
			want,
			2,
			walls,
			nh,
			got,
		), false
	}
	return s, "", true
}

// tbrep_chamfered_plate_with_holes_volume returns the exact analytic volume of the solid
// built by tbrep_make_chamfered_plate_with_holes: the chamfered plate volume minus the
// through-hole discs times the plate height. Invalid inputs (non-finite or negative
// extents, negative chamfer, or a chamfer that swallows the footprint) yield 0.
tbrep_chamfered_plate_with_holes_volume :: proc(w, d, h, chamfer: f64, holes: []TBRep_Hole) -> f64 {
	if !tbchh_finite(w) || !tbchh_finite(d) || !tbchh_finite(h) || !tbchh_finite(chamfer) {
		return 0
	}
	if !(w > 0 && d > 0 && h > 0) || chamfer < 0 {
		return 0
	}
	if !(2.0 * chamfer < min(w, d)) {
		return 0
	}
	vol := tbrep_chamfered_plate_volume(w, d, h, chamfer)
	for hl in holes {
		if !tbchh_finite(hl.center[0]) || !tbchh_finite(hl.center[1]) || !tbchh_finite(hl.radius) || !(hl.radius > 0) {
			return 0
		}
		vol -= math.PI * hl.radius * hl.radius * h
	}
	if !tbchh_finite(vol) || !(vol > 0) {
		return 0
	}
	return vol
}
