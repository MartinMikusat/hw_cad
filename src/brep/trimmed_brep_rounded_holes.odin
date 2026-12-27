package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"

// Role:   Rounded-plate (filletted corner / stadium) solids with N circular
//         through-holes: the arc-sampled footprint from
//         reverse_build_rounded_plate_profile plus CW circular trim loops on both
//         PLANE caps and one inward CYLINDRICAL_SURFACE bore per hole.
// Wiring: tbrep_validate_holes (rectangle containment + hole/hole separation) ->
//         tbrep_rounded_plate_fillet_clearance (corner-arc containment) ->
//         tbrep_make_rounded_plate_with_holes; zero holes delegates verbatim to
//         tbrep_make_rounded_plate, and the analytic volume is
//         tbrep_rounded_plate_with_holes_volume.

@(private = "file")
tbrep_rh_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbrep_rh_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_rh_finite(p[0]) && tbrep_rh_finite(p[1]) && tbrep_rh_finite(p[2])
}

// Checks that every hole disc lies strictly inside the inscribed chord polyline
// produced by reverse_build_rounded_plate_profile (not just the ideal arc),
// accounting for the corner-arc sagitta `corner_r * (1 - cos(pi / (4 * arc_segs)))`.
tbrep_rounded_plate_fillet_clearance :: proc(
	w, d, corner_r: f64,
	holes: []TBRep_Hole,
	arc_segs := 12,
) -> (err: string, ok: bool) {
	if !(corner_r > 0) || len(holes) == 0 {
		return "", true
	}
	eff_segs := arc_segs if arc_segs > 0 else RVX_PROFILE_DEFAULT_SEGS
	eff_segs = clamp(eff_segs, 4, RVX_PROFILE_MAX_SEGS)
	chord_r := corner_r * math.cos(0.25 * math.PI / f64(eff_segs))
	margin := TBREP_BOOL_EPS
	for hl, hi in holes {
		lx := hl.center[0]
		ly := hl.center[1]
		if !tbrep_rh_finite(lx) || !tbrep_rh_finite(ly) || !tbrep_rh_finite(hl.radius) || !(hl.radius > 0) {
			return fmt.tprintf("tbrep_make_rounded_plate_with_holes: hole[%d] has non-finite or non-positive parameters (%v, %v, r=%v)", hi, lx, ly, hl.radius), false
		}
		in_left := lx < corner_r
		in_right := lx > w - corner_r
		in_bot := ly < corner_r
		in_top := ly > d - corner_r
		arc_x := corner_r
		arc_y := corner_r
		if in_right {
			arc_x = w - corner_r
		}
		if in_top {
			arc_y = d - corner_r
		}
		if !((in_left || in_right) && (in_bot || in_top)) {
			continue
		}
		du := lx - arc_x
		dv := ly - arc_y
		dist := math.sqrt(du * du + dv * dv)
		if !(dist + hl.radius < chord_r - margin) {
			return fmt.tprintf(
				"tbrep_make_rounded_plate_with_holes: hole[%d] at local (%v, %v) r=%v clips the rounded corner chord centered at (%v, %v) (radius %v, inscribed chord radius %v at arc_segs=%d; center distance %v requires %v < %v); move the hole inward, increase arc_segs, or shrink its radius / the corner radius",
				hi,
				hl.center[0],
				hl.center[1],
				hl.radius,
				arc_x,
				arc_y,
				corner_r,
				chord_r,
				eff_segs,
				dist,
				dist + hl.radius,
				chord_r - margin,
			), false
		}
	}
	return "", true
}

// tbrep_make_rounded_plate_with_holes builds a closed analytic shell for the rounded
// plate footprint produced by reverse_build_rounded_plate_profile, with N circular
// through-holes: one +Z PLANE cap (CW circular trim loops), one -Z PLANE cap (likewise),
// one PLANE wall per profile segment and one inward CYLINDRICAL_SURFACE bore per hole.
// Non-finite or non-positive w/d/h, a corner radius with 2*corner_r >= min(w, d), a hole
// rejected by tbrep_validate_holes or a hole clipping a corner fillet is reported as an
// actionable error naming the offending hole index. No holes degrades to
// tbrep_make_rounded_plate.
tbrep_make_rounded_plate_with_holes :: proc(
	name: string,
	origin: [3]f64,
	w, d, h, corner_r: f64,
	holes: []TBRep_Hole,
	arc_segs := 12,
	hole_segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbrep_rh_finite3(origin) {
		return {}, fmt.tprintf("tbrep_make_rounded_plate_with_holes: origin %v must be finite in all 3 axes", origin), false
	}
	if !tbrep_rh_finite(w) || !tbrep_rh_finite(d) || !tbrep_rh_finite(h) {
		return {}, fmt.tprintf("tbrep_make_rounded_plate_with_holes: w=%v, d=%v and h=%v must all be finite", w, d, h), false
	}
	if !(w > 0 && d > 0 && h > 0) {
		return {}, fmt.tprintf("tbrep_make_rounded_plate_with_holes: w=%v, d=%v and h=%v must all be strictly positive", w, d, h), false
	}
	if !tbrep_rh_finite(corner_r) || corner_r < 0 {
		return {}, fmt.tprintf("tbrep_make_rounded_plate_with_holes: corner_r=%v must be finite and >= 0", corner_r), false
	}
	short := min(w, d)
	if !(2.0 * corner_r < short) {
		return {}, fmt.tprintf(
			"tbrep_make_rounded_plate_with_holes: corner_r=%v is too large for a %v x %v footprint (requires 2*corner_r < %v); shrink corner_r below %v",
			corner_r,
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
		plain, plain_ok := tbrep_make_rounded_plate(name, origin, w, d, h, corner_r, arc_segs, alloc)
		if !plain_ok {
			return {}, fmt.tprintf(
				"tbrep_make_rounded_plate_with_holes: no holes given and the plain rounded plate (origin %v, %v x %v x %v, corner_r %v) could not be built; check the footprint and arc_segs",
				origin,
				w,
				d,
				h,
				corner_r,
			), false
		}
		return plain, "", true
	}

	if verr, vok := tbrep_validate_holes(origin, {w, d, h}, holes); !vok {
		return {}, verr, false
	}
	local_holes := make([]TBRep_Hole, len(holes), alloc)
	if local_holes == nil {
		return {}, fmt.tprintf("tbrep_make_rounded_plate_with_holes: could not allocate %d local hole records", len(holes)), false
	}
	defer delete(local_holes, alloc)
	for hl, hi in holes {
		local_holes[hi] = {center = {hl.center[0] - origin[0], hl.center[1] - origin[1]}, radius = hl.radius}
	}
	eff_arc_segs := arc_segs if arc_segs > 0 else RVX_PROFILE_DEFAULT_SEGS
	eff_arc_segs = clamp(eff_arc_segs, 4, RVX_PROFILE_MAX_SEGS)
	if ferr, fok := tbrep_rounded_plate_fillet_clearance(w, d, corner_r, local_holes, eff_arc_segs); !fok {
		return {}, ferr, false
	}

	profile := reverse_build_rounded_plate_profile(w, d, corner_r, eff_arc_segs, alloc)
	if profile == nil {
		return {}, fmt.tprintf(
			"tbrep_make_rounded_plate_with_holes: reverse_build_rounded_plate_profile failed for %v x %v with corner_r %v and arc_segs %d; check the footprint and the segment count",
			w,
			d,
			corner_r,
			arc_segs,
		), false
	}
	defer delete(profile, alloc)
	n := len(profile)
	if n < 4 {
		return {}, fmt.tprintf(
			"tbrep_make_rounded_plate_with_holes: the rounded plate profile produced %d points (need >= 4); increase arc_segs above %d",
			n,
			arc_segs,
		), false
	}

	segs := clamp(hole_segs, 8, 128)
	ox, oy, oz := origin[0], origin[1], origin[2]

	// Bottom cap (-Z): x_dir=(0,1,0), z_dir=(0,0,-1) -> (u, v) = (y - oy, x - ox), which
	// mirrors chirality, so the reversed profile is CCW in this UV space. The top cap
	// passes `profile[:]` directly because tbrep_add_plane_face copies its input loops.
	bot_uv := make([][2]f64, n, alloc)
	if bot_uv == nil {
		return {}, fmt.tprintf("tbrep_make_rounded_plate_with_holes: could not allocate the %d-point bottom cap loop", n), false
	}
	defer delete(bot_uv, alloc)
	for i in 0 ..< n {
		q := profile[n - 1 - i]
		bot_uv[i] = {q[1], q[0]}
	}

	nh := len(local_holes)
	top_holes := make([][][2]f64, nh, alloc)
	if top_holes == nil {
		return {}, fmt.tprintf("tbrep_make_rounded_plate_with_holes: could not allocate %d top cap trim-loop slots", nh), false
	}
	defer tbrep_free_loop_scratch(top_holes, alloc)
	bot_holes := make([][][2]f64, nh, alloc)
	if bot_holes == nil {
		return {}, fmt.tprintf("tbrep_make_rounded_plate_with_holes: could not allocate %d bottom cap trim-loop slots", nh), false
	}
	defer tbrep_free_loop_scratch(bot_holes, alloc)
	for hl, hi in local_holes {
		top_holes[hi] = tbrep_circle_uv_loop({hl.center[0], hl.center[1]}, hl.radius, segs, alloc)
		bot_holes[hi] = tbrep_circle_uv_loop({hl.center[1], hl.center[0]}, hl.radius, segs, alloc)
		if top_holes[hi] == nil || bot_holes[hi] == nil {
			return {}, fmt.tprintf(
				"tbrep_make_rounded_plate_with_holes: could not allocate %d-segment trim loops for hole[%d] at (%v, %v) r=%v",
				segs,
				hi,
				hl.center[0],
				hl.center[1],
				hl.radius,
			), false
		}
	}

	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 2 + n + nh)
	base := ir.hash64_string(name)

	top_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + h},
		{1, 0, 0},
		{0, 0, 1},
		profile[:],
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("rhp:+z"))),
	)
	bot_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		bot_uv[:],
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("rhp:-z"))),
	)
	if !(top_ok && bot_ok) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_rounded_plate_with_holes: could not build the %d-point capped plate faces for %q (origin %v, %v x %v x %v, corner_r %v); check the footprint and the hole trim loops",
			n,
			name,
			origin,
			w,
			d,
			h,
			corner_r,
		), false
	}

	// One planar wall per profile segment: u runs along the chord, v runs up in Z, and the
	// face normal is the CCW outward right normal (dy, -dx, 0) / len.
	wall_id_base := ir.hash64_mix(base ~ ir.hash64_string("rhp:wall"))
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
				"tbrep_make_rounded_plate_with_holes: profile segment %d/%d is degenerate (length %v); increase footprint or reduce arc_segs",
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
			ir.Entity_Id(ir.hash64_mix(u64(i) ~ wall_id_base)),
		) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_rounded_plate_with_holes: could not build the side wall for profile segment %d/%d (origin (%v, %v, %v), length %v); the profile is degenerate",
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
	bore_salt := ir.hash64_mix(base ~ ir.hash64_string("rhp:bore"))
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
			ir.Entity_Id(ir.hash64_mix(bore_salt ~ u64(hi))),
		) {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_rounded_plate_with_holes: could not build the cylindrical bore face for hole[%d] (center (%v, %v) r=%v, depth %v)",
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
			"tbrep_make_rounded_plate_with_holes: expected %d faces (%d caps + %d walls + %d bores) but built %d",
			want,
			2,
			walls,
			nh,
			got,
		), false
	}
	return s, "", true
}

// tbrep_rounded_plate_with_holes_volume returns the exact analytic volume of the solid
// built by tbrep_make_rounded_plate_with_holes: the rectangle area minus the four corner
// fillet cut-outs (each corner_r^2 * (1 - pi/4)) minus the through-hole discs, times the
// plate height. Invalid inputs (non-finite or negative extents, or a corner radius that
// swallows the footprint) yield 0.
tbrep_rounded_plate_with_holes_volume :: proc(w, d, h, corner_r: f64, holes: []TBRep_Hole) -> f64 {
	if !tbrep_rh_finite(w) || !tbrep_rh_finite(d) || !tbrep_rh_finite(h) || !tbrep_rh_finite(corner_r) {
		return 0
	}
	if !(w > 0 && d > 0 && h > 0) || corner_r < 0 {
		return 0
	}
	r := corner_r
	if !(2.0 * r < min(w, d)) {
		return 0
	}
	area := w * d - 4.0 * r * r * (1.0 - math.PI * 0.25)
	for hl in holes {
		if !tbrep_rh_finite(hl.center[0]) || !tbrep_rh_finite(hl.center[1]) || !tbrep_rh_finite(hl.radius) {
			continue
		}
		area -= math.PI * hl.radius * hl.radius
	}
	if !(area > 0) {
		return 0
	}
	return area * h
}
