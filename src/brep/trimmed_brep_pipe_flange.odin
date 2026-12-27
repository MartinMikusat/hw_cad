package brep

import "core:fmt"
import "core:math"
import "core:mem"

import ir "hwcad:ir"

// Role:   True lossless AP242 circular pipe / spindle flange (TBRep_Solid) — an exact outer
//         CYLINDRICAL_SURFACE wall (same_sense = true), two exact annular PLANE caps (+Z / -Z)
//         whose single CCW outer rim circle is trimmed by a CW centre-bore loop plus `bolt_count`
//         CW bolt-circle loops, an exact inward centre-bore CYLINDRICAL_SURFACE (same_sense =
//         false) and `bolt_count` exact inward bolt-hole CYLINDRICAL_SURFACEs (same_sense =
//         false).
// Wiring: tbpf_circle_uv + tbrep_circle_uv_loop -> tbrep_add_plane_face /
//         tbrep_add_cylinder_face -> export_tbrep_solid_step (every face is an ADVANCED_FACE
//         carried by an exact ANALYTIC surface, so the export is 100% lossless) ->
//         analyze_step_brep_dfm.
// Note:   Total faces = 4 + bolt_count (2 PLANE caps + 2 + bolt_count cylinders) and the genus is
//         bolt_count + 1: the centre bore plus every bolt hole is a through hole.

// Volume of the ideal circular flange, chord error excluded: the material is the outer disc
// minus the centre bore and every bolt hole, extruded through `thickness`. Returns 0 for
// non-finite or non-positive inputs so callers can guard without a second check.
tbrep_pipe_flange_volume :: proc(outer_r, bore_r, thickness: f64, bolt_count: int, bolt_r: f64) -> f64 {
	if !tbpf_finite(outer_r) || !tbpf_finite(bore_r) || !tbpf_finite(thickness) || !tbpf_finite(bolt_r) {
		return 0
	}
	if !(outer_r > 0 && bore_r > 0 && thickness > 0 && bolt_r > 0) || bolt_count < 0 {
		return 0
	}
	return math.PI * (outer_r * outer_r - bore_r * bore_r - f64(bolt_count) * bolt_r * bolt_r) * thickness
}

@(private = "file")
tbpf_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbpf_finite3 :: proc(p: [3]f64) -> bool {
	return tbpf_finite(p[0]) && tbpf_finite(p[1]) && tbpf_finite(p[2])
}

// Counter-clockwise (in the cap UV frame) circular loop, used for the disc rim of both caps. The
// hole loops use the CW tbrep_circle_uv_loop, so every trim loop winds against the outer loop.
@(private = "file")
tbpf_circle_uv :: proc(center_uv: [2]f64, radius: f64, segs: int, alloc: mem.Allocator) -> [][2]f64 {
	pts := make([][2]f64, segs, alloc)
	if len(pts) != segs {
		return nil
	}
	for i in 0 ..< segs {
		ang := 2.0 * math.PI * f64(i) / f64(segs)
		pts[i] = {center_uv[0] + radius * math.cos(ang), center_uv[1] + radius * math.sin(ang)}
	}
	return pts
}

// Builds the exact closed circular flange: 2 annular PLANE caps, the outer CYLINDRICAL_SURFACE,
// the inward centre bore and `bolt_count` inward bolt-hole cylinders. Every rejection happens
// before the first face is appended and carries an actionable message naming the offending
// parameter and the concrete fix.
tbrep_make_pipe_flange :: proc(
	name: string,
	origin: [3]f64,
	outer_r, bore_r, thickness: f64,
	bolt_count: int,
	pcd_r, bolt_r: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbpf_finite3(origin) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: origin %v must be finite on all 3 axes; pass a finite XYZ placement",
			origin,
		), false
	}
	if !tbpf_finite(outer_r) || !(outer_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: outer_r %v must be finite and > 0; set the radius of the flange rim",
			outer_r,
		), false
	}
	if !tbpf_finite(bore_r) || !(bore_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: bore_r %v must be finite and > 0; set a positive centre-bore radius",
			bore_r,
		), false
	}
	if !tbpf_finite(thickness) || !(thickness > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: thickness %v must be finite and > 0; set the axial height of the flange",
			thickness,
		), false
	}
	if !tbpf_finite(pcd_r) || !(pcd_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: pcd_r %v must be finite and > 0; set the bolt-circle pitch radius",
			pcd_r,
		), false
	}
	if !tbpf_finite(bolt_r) || !(bolt_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: bolt_r %v must be finite and > 0; set a positive bolt-hole radius",
			bolt_r,
		), false
	}
	if !(bore_r < outer_r) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: bore_r %v must be smaller than outer_r %v; shrink the bore or enlarge the outer radius",
			bore_r,
			outer_r,
		), false
	}
	if bolt_count < 2 || bolt_count > 24 {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: bolt_count %d must be in 2..24; use at least 2 bolt holes and at most 24",
			bolt_count,
		), false
	}
	if segs < 8 {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: segs %d must be >= 8; raise the cap/cylinder resolution to at least an octagon",
			segs,
		), false
	}

	// Clearance margins, all in the XY plane: the bolts must not graze the centre bore, must stay
	// strictly inside the outer rim, and must not overlap their angular neighbours.
	if !(bore_r + TBREP_BOOL_EPS < pcd_r - bolt_r) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: bolt holes at r=%v on pitch radius pcd_r=%v touch the centre bore r=%v (need pcd_r - bolt_r > bore_r by %v); enlarge pcd_r, shrink bolt_r or shrink bore_r",
			bolt_r,
			pcd_r,
			bore_r,
			TBREP_BOOL_EPS,
		), false
	}
	if !(pcd_r + bolt_r + TBREP_BOOL_EPS < outer_r) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: bolt holes reach pcd_r + bolt_r = %v past the outer rim r=%v; shrink pcd_r or bolt_r, or enlarge outer_r by at least %v",
			pcd_r + bolt_r,
			outer_r,
			TBREP_BOOL_EPS,
		), false
	}
	chord := 2.0 * pcd_r * math.sin(math.PI / f64(bolt_count))
	if !(chord > 2.0 * bolt_r + TBREP_BOOL_EPS) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: %d bolt holes of r=%v on pitch radius %v are only %v apart and overlap (need > %v); reduce bolt_count or bolt_r, or enlarge pcd_r",
			bolt_count,
			bolt_r,
			pcd_r,
			chord,
			2.0 * bolt_r,
		), false
	}
	if !tbpf_finite(origin[2] + thickness) ||
	   !tbpf_finite(origin[0] + outer_r) ||
	   !tbpf_finite(origin[0] - outer_r) ||
	   !tbpf_finite(origin[1] + outer_r) ||
	   !tbpf_finite(origin[1] - outer_r) ||
	   !tbpf_finite(origin[0] + pcd_r + bolt_r) ||
	   !tbpf_finite(origin[1] + pcd_r + bolt_r) {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: origin %v plus the flange extents (outer_r=%v, pcd_r=%v, bolt_r=%v, thickness=%v) overflows f64; move the placement toward the origin",
			origin,
			outer_r,
			pcd_r,
			bolt_r,
			thickness,
		), false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	n := clamp(segs, 8, 256)

	// Both caps share the same centred disc rim: the outer CCW circle is centred on the cap
	// origin in either UV frame, so one loop serves both faces.
	outer_uv := tbpf_circle_uv({0, 0}, outer_r, n, alloc)
	if outer_uv == nil {
		return {}, fmt.tprintf("tbrep_make_pipe_flange: could not allocate a %d-segment outer rim loop", n), false
	}
	defer delete(outer_uv, alloc)

	// Hole slots per cap: [0] is the centre bore, [1..bolt_count] are the bolt holes. Each entry
	// owns its own loop so the scratch teardown cannot double free.
	slots := 1 + bolt_count
	top_holes := make([][][2]f64, slots, alloc)
	if top_holes == nil {
		return {}, fmt.tprintf("tbrep_make_pipe_flange: could not allocate %d top-cap trim-loop slots", slots), false
	}
	defer tbrep_free_loop_scratch(top_holes, alloc)
	bot_holes := make([][][2]f64, slots, alloc)
	if bot_holes == nil {
		return {}, fmt.tprintf("tbrep_make_pipe_flange: could not allocate %d bottom-cap trim-loop slots", slots), false
	}
	defer tbrep_free_loop_scratch(bot_holes, alloc)

	top_holes[0] = tbrep_circle_uv_loop({0, 0}, bore_r, n, alloc)
	bot_holes[0] = tbrep_circle_uv_loop({0, 0}, bore_r, n, alloc)
	if top_holes[0] == nil || bot_holes[0] == nil {
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: could not allocate %d-segment centre-bore trim loops (bore_r=%v)",
			n,
			bore_r,
		), false
	}

	ox, oy, oz := origin[0], origin[1], origin[2]
	step := 2.0 * math.PI / f64(bolt_count)
	for i in 0 ..< bolt_count {
		ang := step * f64(i)
		bx := ox + pcd_r * math.cos(ang)
		by := oy + pcd_r * math.sin(ang)
		// Top cap (+Z): x_dir = (1, 0, 0), z_dir = (0, 0, 1), y_dir = cross(z, x) = (0, 1, 0),
		// so (u, v) = (x - ox, y - oy).
		top_holes[1 + i] = tbrep_circle_uv_loop({bx - ox, by - oy}, bolt_r, n, alloc)
		// Bottom cap (-Z): x_dir = (0, 1, 0), z_dir = (0, 0, -1), y_dir = cross(z, x) = (1, 0, 0),
		// so (u, v) = (y - oy, x - ox): the hole centre swaps its axes (see tbrep_make_tube).
		bot_holes[1 + i] = tbrep_circle_uv_loop({by - oy, bx - ox}, bolt_r, n, alloc)
		if top_holes[1 + i] == nil || bot_holes[1 + i] == nil {
			return {}, fmt.tprintf(
				"tbrep_make_pipe_flange: could not allocate %d-segment trim loops for bolt[%d] at (%v, %v) r=%v",
				n,
				i,
				bx,
				by,
				bolt_r,
			), false
		}
	}

	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 4 + bolt_count)

	top_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz + thickness},
		{1, 0, 0},
		{0, 0, 1},
		outer_uv,
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746270665F7A7001)),
	)
	bot_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		outer_uv,
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746270665F7A6E02)),
	)
	outer_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		outer_r,
		thickness,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746270665F6F7503)),
	)
	bore_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		bore_r,
		thickness,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746270665F696E04)),
	)
	if !(top_ok && bot_ok && outer_ok && bore_ok) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_pipe_flange: could not build the exact cap/cylinder faces for %q (outer_r=%v, bore_r=%v, thickness=%v); check that the radii and thickness are finite and positive",
			name,
			outer_r,
			bore_r,
			thickness,
		), false
	}

	for i in 0 ..< bolt_count {
		ang := step * f64(i)
		bx := ox + pcd_r * math.cos(ang)
		by := oy + pcd_r * math.sin(ang)
		bolt_ok := tbrep_add_cylinder_face(
			&s,
			{bx, by, oz},
			{1, 0, 0},
			{0, 0, 1},
			bolt_r,
			thickness,
			2.0 * math.PI,
			false,
			ir.Entity_Id(ir.hash64_mix(id_base ~ (0x746270665F626F00 + u64(i)))),
		)
		if !bolt_ok {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_pipe_flange: could not build the inward bolt-hole cylinder[%d] at (%v, %v) r=%v h=%v",
				i,
				bx,
				by,
				bolt_r,
				thickness,
			), false
		}
	}

	return s, "", true
}
