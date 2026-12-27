package brep

import "core:math"
import ir "hwcad:ir"

// Role:   Analytic B-Rep chamfered-plate builder: closed 10-face shell for the CCW
//         octagonal footprint [0..w] x [0..d] with a 45-degree chamfer cut from every
//         corner (6-face box when chamfer == 0), plus exact analytic volume and surface
//         area formulas.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_plane_face, tbrep_destroy) ->
//         callers that need a watertight analytic shell bound before tessellation.
// Conventions: matches tbrep_make_rounded_plate in trimmed_brep_primitives.odin — +Z
//         cap built directly from the CCW profile, -Z cap built from the mirrored
//         reversed profile, and one PLANE wall per footprint segment whose normal is
//         the CCW outward right normal (dy, -dx, 0) / seg_len.

@(private = "file")
tbc_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbc_finite3 :: proc(p: [3]f64) -> bool {
	return tbc_finite(p[0]) && tbc_finite(p[1]) && tbc_finite(p[2])
}

// tbrep_make_chamfered_plate builds a closed analytic shell for the chamfered plate
// footprint: one +Z PLANE cap, one -Z PLANE cap and one PLANE wall per footprint
// segment (4 straight flats + 4 45-degree bevels when chamfer > 0, 4 flats only when
// chamfer == 0). The result is watertight for every chamfer in [0, min(w, d) * 0.5).
// Non-finite origin, non-finite or non-positive w/d/h, negative chamfer and a chamfer
// with 2*chamfer >= min(w, d) are rejected.
tbrep_make_chamfered_plate :: proc(
	name: string,
	origin: [3]f64,
	w, d, h, chamfer: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbc_finite3(origin) || !tbc_finite(w) || !tbc_finite(d) || !tbc_finite(h) {
		return {}, false
	}
	if !(w > 0 && d > 0 && h > 0) {
		return {}, false
	}
	if !tbc_finite(chamfer) || chamfer < 0 {
		return {}, false
	}
	short := min(w, d)
	if !(2.0 * chamfer < short) {
		return {}, false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	n := 8 if chamfer > 0 else 4
	profile := make([][2]f64, n, alloc)
	if profile == nil {
		return {}, false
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

	// Top cap (+Z): (u, v) = (x - ox, y - oy); profile is already CCW there.
	top_uv := make([][2]f64, n, alloc)
	if top_uv == nil {
		return {}, false
	}
	defer delete(top_uv, alloc)
	// Bottom cap (-Z): x_dir=(0,1,0), z_dir=(0,0,-1) -> (u, v) = (y - oy, x - ox), which
	// mirrors chirality, so the reversed profile is CCW in this UV space.
	bot_uv := make([][2]f64, n, alloc)
	if bot_uv == nil {
		return {}, false
	}
	defer delete(bot_uv, alloc)
	for p, i in profile {
		top_uv[i] = {p[0], p[1]}
		q := profile[n - 1 - i]
		bot_uv[i] = {q[1], q[0]}
	}

	tbrep_init(&s, name, alloc)
	top_ok := tbrep_add_plane_face(
		&s,
		{origin[0], origin[1], origin[2] + h},
		{1, 0, 0},
		{0, 0, 1},
		top_uv[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string("cp:+z")),
	)
	bot_ok := tbrep_add_plane_face(
		&s,
		{origin[0], origin[1], origin[2]},
		{0, 1, 0},
		{0, 0, -1},
		bot_uv[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_string("cp:-z")),
	)
	if !(top_ok && bot_ok) {
		tbrep_destroy(&s)
		return {}, false
	}

	// One planar wall per profile segment: u runs along the chord, v runs up in Z, and the
	// face normal is the CCW outward right normal (dy, -dx, 0) / len.
	wall_id_base := ir.hash64_string("cp:wall")
	for i in 0 ..< n {
		a := profile[i]
		b := profile[(i + 1) % n]
		dx := b[0] - a[0]
		dy := b[1] - a[1]
		seg_len := math.sqrt(dx * dx + dy * dy)
		if !(seg_len > 1e-12) {
			tbrep_destroy(&s)
			return {}, false
		}
		tangent := [3]f64{dx / seg_len, dy / seg_len, 0}
		normal := [3]f64{dy / seg_len, -dx / seg_len, 0}
		wall_uv := [4][2]f64{{0, 0}, {seg_len, 0}, {seg_len, h}, {0, h}}
		wall_origin := [3]f64{origin[0] + a[0], origin[1] + a[1], origin[2]}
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
			return {}, false
		}
	}
	return s, true
}

// tbrep_chamfered_plate_volume returns the exact analytic volume of a chamfered plate:
// each of the 4 corners removes a right triangle of area 0.5 * chamfer^2, so the
// footprint area is w*d - 2*chamfer^2 and the volume is (w*d - 2*chamfer^2) * h.
tbrep_chamfered_plate_volume :: proc(w, d, h, chamfer: f64) -> f64 {
	return (w * d - 2.0 * chamfer * chamfer) * h
}

// tbrep_chamfered_plate_area returns the exact analytic surface area of a chamfered
// plate: two caps of area w*d - 2*chamfer^2 plus the swept wall perimeter
// (2*(w + d) - 8*chamfer + 4*sqrt(2)*chamfer) * h.
tbrep_chamfered_plate_area :: proc(w, d, h, chamfer: f64) -> f64 {
	cap_area := w * d - 2.0 * chamfer * chamfer
	perimeter := 2.0 * (w + d) - 8.0 * chamfer + 4.0 * math.sqrt(2.0) * chamfer
	return 2.0 * cap_area + perimeter * h
}
