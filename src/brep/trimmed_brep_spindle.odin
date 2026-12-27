package brep

import "core:fmt"
import "core:math"
import "core:mem"
import ir "hwcad:ir"

// Role:   Lossless AP242 rotational mechanical primitives on the trimmed analytic B-Rep model:
//         a stepped bearing housing (3 annular PLANE faces + 3 CYLINDRICAL_SURFACEs: outer wall,
//         upper bearing seat and lower through-bore) and a double-flanged bobbin / I-spool with a
//         coaxial through-bore (4 annular PLANE faces + 4 CYLINDRICAL_SURFACEs: two flange rims,
//         the middle barrel and the full-height bore). Both are genus 1 with Euler chi == 0 and
//         export 100% lossless AP242 ADVANCED_FACE geometry, with closed-form volume helpers.
// Wiring: tbrep_init, tbrep_add_plane_face, tbrep_add_cylinder_face, tbrep_destroy
//         (trimmed_brep.odin) + tbrep_circle_uv_loop (trimmed_brep_bool.odin) ->
//         export_tbrep_solid_step -> p21.parse -> analyze_step_brep_dfm.

@(private = "file")
tbsp_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbsp_finite3 :: proc(p: [3]f64) -> bool {
	return tbsp_finite(p[0]) && tbsp_finite(p[1]) && tbsp_finite(p[2])
}

// Counter-clockwise circular trim loop in a planar face's UV frame (the annular face outer
// loops), mirroring tbrep_circle_uv_loop which emits the clockwise hole loops.
@(private = "file")
tbsp_circle_uv_ccw :: proc(center_uv: [2]f64, radius: f64, segs: int, alloc: mem.Allocator) -> [][2]f64 {
	pts := make([][2]f64, segs, alloc)
	if len(pts) != segs {
		return nil
	}
	step := 2.0 * math.PI / f64(segs)
	for i in 0 ..< segs {
		ang := step * f64(i)
		pts[i] = {center_uv[0] + radius * math.cos(ang), center_uv[1] + radius * math.sin(ang)}
	}
	return pts
}

// tbrep_bearing_housing_volume returns the closed-form material volume of a stepped bearing
// housing (0 for invalid/non-finite radii or depths).
tbrep_bearing_housing_volume :: proc(outer_r, seat_r, bore_r, seat_depth, web_h: f64) -> f64 {
	if !tbsp_finite(outer_r) || !tbsp_finite(seat_r) || !tbsp_finite(bore_r) ||
	   !tbsp_finite(seat_depth) || !tbsp_finite(web_h) {
		return 0
	}
	if !(bore_r > 0 && bore_r < seat_r && seat_r < outer_r && seat_depth > 0 && web_h > 0) {
		return 0
	}
	v := math.PI * ((outer_r * outer_r - seat_r * seat_r) * seat_depth + (outer_r * outer_r - bore_r * bore_r) * web_h)
	return v if tbsp_finite(v) && v > 0 else 0
}

// tbrep_flange_spool_volume returns the closed-form material volume of a double-flanged
// bobbin / I-spool with a central through-bore (0 for invalid/non-finite radii or heights).
tbrep_flange_spool_volume :: proc(flange_r, barrel_r, bore_r, flange_h, barrel_h: f64) -> f64 {
	if !tbsp_finite(flange_r) || !tbsp_finite(barrel_r) || !tbsp_finite(bore_r) ||
	   !tbsp_finite(flange_h) || !tbsp_finite(barrel_h) {
		return 0
	}
	if !(bore_r > 0 && bore_r < barrel_r && barrel_r < flange_r && flange_h > 0 && barrel_h > 0) {
		return 0
	}
	v := math.PI * (2.0 * (flange_r * flange_r - bore_r * bore_r) * flange_h + (barrel_r * barrel_r - bore_r * bore_r) * barrel_h)
	return v if tbsp_finite(v) && v > 0 else 0
}

// tbrep_make_bearing_housing builds a closed 6-face analytic shell for a stepped bearing
// housing along +Z starting at `origin` with total height `seat_depth + web_h`: an outward
// CYLINDRICAL_SURFACE of radius `outer_r` (`same_sense = true`), a top +Z annular PLANE cap at
// `z = oz + seat_depth + web_h` (CCW `outer_r`, CW `seat_r`), an inward upper bearing-seat
// CYLINDRICAL_SURFACE of radius `seat_r` (`same_sense = false`) over `seat_depth`, a +Z annular
// shoulder PLANE at `z = oz + web_h` (CCW `seat_r`, CW `bore_r`), an inward lower through-bore
// CYLINDRICAL_SURFACE of radius `bore_r` (`same_sense = false`) over `web_h`, and a -Z bottom
// annular PLANE cap at `z = oz` (CCW `outer_r`, CW `bore_r`). Non-finite origin/dimensions,
// non-positive dimensions, radii that do not satisfy `bore_r < seat_r < outer_r`, and
// `segs < 8` (clamped to 256 above) are rejected with an actionable error and no leaks.
tbrep_make_bearing_housing :: proc(
	name: string,
	origin: [3]f64,
	outer_r, seat_r, bore_r, seat_depth, web_h: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbsp_finite3(origin) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: origin %v must be finite in all 3 axes; pass a finite placement",
			origin,
		), false
	}
	if !tbsp_finite(outer_r) || !(outer_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: outer_r %v must be finite and > 0; set the outer housing radius",
			outer_r,
		), false
	}
	if !tbsp_finite(seat_r) || !(seat_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: seat_r %v must be finite and > 0; set the upper bearing-seat radius",
			seat_r,
		), false
	}
	if !tbsp_finite(bore_r) || !(bore_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: bore_r %v must be finite and > 0; set the lower through-bore radius",
			bore_r,
		), false
	}
	if !tbsp_finite(seat_depth) || !(seat_depth > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: seat_depth %v must be finite and > 0; set the axial depth of the bearing seat",
			seat_depth,
		), false
	}
	if !tbsp_finite(web_h) || !(web_h > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: web_h %v must be finite and > 0; set the axial height of the lower web / through-bore section",
			web_h,
		), false
	}
	if !(bore_r < seat_r) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: bore_r %v must be smaller than seat_r %v; shrink the through-bore or enlarge the bearing seat",
			bore_r,
			seat_r,
		), false
	}
	if !(seat_r < outer_r) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: seat_r %v must be smaller than outer_r %v; the bearing seat has to sit inside the outer wall",
			seat_r,
			outer_r,
		), false
	}
	if segs < 8 {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: segs %d must be >= 8; raise the cap/cylinder resolution to at least an octagon",
			segs,
		), false
	}

	ox, oy, oz := origin[0], origin[1], origin[2]
	total_h := seat_depth + web_h
	z_shoulder := oz + web_h
	z_top := z_shoulder + seat_depth
	if !tbsp_finite(total_h) || !tbsp_finite(z_shoulder) || !tbsp_finite(z_top) ||
	   !tbsp_finite(ox + outer_r) || !tbsp_finite(ox - outer_r) ||
	   !tbsp_finite(oy + outer_r) || !tbsp_finite(oy - outer_r) {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: origin %v plus dimensions (outer_r=%v, seat_depth=%v, web_h=%v) overflow f64; move the placement toward the origin or shrink the dimensions",
			origin,
			outer_r,
			seat_depth,
			web_h,
		), false
	}
	n := clamp(segs, 8, 256)
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	// One loop allocation per distinct trim circle; tbrep_add_plane_face copies every input loop,
	// so the shared outer/seat/bore scratch buffers can be reused across the three caps safely.
	outer_uv := tbsp_circle_uv_ccw({0, 0}, outer_r, n, alloc)
	if outer_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: could not allocate a %d-segment outer rim loop (outer_r=%v)",
			n,
			outer_r,
		), false
	}
	defer delete(outer_uv, alloc)
	seat_ccw_uv := tbsp_circle_uv_ccw({0, 0}, seat_r, n, alloc)
	if seat_ccw_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: could not allocate a %d-segment bearing-seat shoulder rim loop (seat_r=%v)",
			n,
			seat_r,
		), false
	}
	defer delete(seat_ccw_uv, alloc)
	seat_cw_uv := tbrep_circle_uv_loop({0, 0}, seat_r, n, alloc)
	if seat_cw_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: could not allocate a %d-segment bearing-seat top trim loop (seat_r=%v)",
			n,
			seat_r,
		), false
	}
	defer delete(seat_cw_uv, alloc)
	bore_cw_uv := tbrep_circle_uv_loop({0, 0}, bore_r, n, alloc)
	if bore_cw_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: could not allocate a %d-segment through-bore trim loop (bore_r=%v)",
			n,
			bore_r,
		), false
	}
	defer delete(bore_cw_uv, alloc)

	top_holes := [1][][2]f64{seat_cw_uv}
	shoulder_holes := [1][][2]f64{bore_cw_uv}
	bot_holes := [1][][2]f64{bore_cw_uv}

	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 6)

	top_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, z_top},
		{1, 0, 0},
		{0, 0, 1},
		outer_uv,
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273705F7A7001)),
	)
	shoulder_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, z_shoulder},
		{1, 0, 0},
		{0, 0, 1},
		seat_ccw_uv,
		shoulder_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273705F7A7302)),
	)
	bot_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		outer_uv,
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273705F7A6E03)),
	)
	outer_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		outer_r,
		total_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273705F6F6F04)),
	)
	seat_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, z_shoulder},
		{1, 0, 0},
		{0, 0, 1},
		seat_r,
		seat_depth,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273705F6F7305)),
	)
	bore_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		bore_r,
		web_h,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273705F6F6206)),
	)
	if !(top_ok && shoulder_ok && bot_ok && outer_ok && seat_ok && bore_ok) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_bearing_housing: could not build the exact 6-face shell for %q (outer_r=%v, seat_r=%v, bore_r=%v, seat_depth=%v, web_h=%v); check that the radii and depths are finite and positive",
			name,
			outer_r,
			seat_r,
			bore_r,
			seat_depth,
			web_h,
		), false
	}
	return s, "", true
}

// tbrep_make_flange_spool builds a closed 8-face analytic shell for a double-flanged bobbin /
// I-spool along +Z starting at `origin` with total height `2 * flange_h + barrel_h`: a bottom
// outward flange CYLINDRICAL_SURFACE of radius `flange_r` (`same_sense = true`) over
// `flange_h`, a middle outward barrel CYLINDRICAL_SURFACE of radius `barrel_r`
// (`same_sense = true`) over `barrel_h`, a top outward flange cylinder of radius `flange_r`
// over `flange_h`, and a full-height inward through-bore CYLINDRICAL_SURFACE of radius `bore_r`
// (`same_sense = false`). Four annular PLANE faces close the solid: a -Z bottom cap at `z = oz`
// (CCW `flange_r`, CW `bore_r`), a +Z lower flange shoulder at `z = oz + flange_h` (CCW
// `flange_r`, CW `barrel_r`), a -Z upper flange shoulder at `z = oz + flange_h + barrel_h`
// (CCW `flange_r`, CW `barrel_r`; the -Z frame swaps axes but circles are symmetric), and a +Z
// top cap at `z = oz + h` (CCW `flange_r`, CW `bore_r`). Non-finite origin/dimensions,
// non-positive dimensions, radii that do not satisfy `bore_r < barrel_r < flange_r`, and
// `segs < 8` (clamped to 256 above) are rejected with an actionable error and no leaks.
tbrep_make_flange_spool :: proc(
	name: string,
	origin: [3]f64,
	flange_r, barrel_r, bore_r, flange_h, barrel_h: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbsp_finite3(origin) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: origin %v must be finite in all 3 axes; pass a finite placement",
			origin,
		), false
	}
	if !tbsp_finite(flange_r) || !(flange_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: flange_r %v must be finite and > 0; set the outer radius of both flanges",
			flange_r,
		), false
	}
	if !tbsp_finite(barrel_r) || !(barrel_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: barrel_r %v must be finite and > 0; set the radius of the middle barrel",
			barrel_r,
		), false
	}
	if !tbsp_finite(bore_r) || !(bore_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: bore_r %v must be finite and > 0; set the central through-bore radius",
			bore_r,
		), false
	}
	if !tbsp_finite(flange_h) || !(flange_h > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: flange_h %v must be finite and > 0; set the axial height of each flange",
			flange_h,
		), false
	}
	if !tbsp_finite(barrel_h) || !(barrel_h > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: barrel_h %v must be finite and > 0; set the axial height of the middle barrel",
			barrel_h,
		), false
	}
	if !(bore_r < barrel_r) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: bore_r %v must be smaller than barrel_r %v; shrink the through-bore or enlarge the barrel",
			bore_r,
			barrel_r,
		), false
	}
	if !(barrel_r < flange_r) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: barrel_r %v must be smaller than flange_r %v; the barrel has to sit between the two flanges",
			barrel_r,
			flange_r,
		), false
	}
	if segs < 8 {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: segs %d must be >= 8; raise the cap/cylinder resolution to at least an octagon",
			segs,
		), false
	}

	ox, oy, oz := origin[0], origin[1], origin[2]
	h := 2.0 * flange_h + barrel_h
	z_lower := oz + flange_h
	z_upper := z_lower + barrel_h
	z_top := z_upper + flange_h
	if !tbsp_finite(h) || !tbsp_finite(z_lower) || !tbsp_finite(z_upper) || !tbsp_finite(z_top) ||
	   !tbsp_finite(ox + flange_r) || !tbsp_finite(ox - flange_r) ||
	   !tbsp_finite(oy + flange_r) || !tbsp_finite(oy - flange_r) {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: origin %v plus dimensions (flange_r=%v, flange_h=%v, barrel_h=%v) overflow f64; move the placement toward the origin or shrink the dimensions",
			origin,
			flange_r,
			flange_h,
			barrel_h,
		), false
	}
	n := clamp(segs, 8, 256)
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	flange_uv := tbsp_circle_uv_ccw({0, 0}, flange_r, n, alloc)
	if flange_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: could not allocate a %d-segment flange rim loop (flange_r=%v)",
			n,
			flange_r,
		), false
	}
	defer delete(flange_uv, alloc)
	barrel_ccw_uv := tbsp_circle_uv_ccw({0, 0}, barrel_r, n, alloc)
	if barrel_ccw_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: could not allocate a %d-segment barrel shoulder rim loop (barrel_r=%v)",
			n,
			barrel_r,
		), false
	}
	defer delete(barrel_ccw_uv, alloc)
	barrel_cw_uv := tbrep_circle_uv_loop({0, 0}, barrel_r, n, alloc)
	if barrel_cw_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: could not allocate a %d-segment barrel shoulder trim loop (barrel_r=%v)",
			n,
			barrel_r,
		), false
	}
	defer delete(barrel_cw_uv, alloc)
	bore_cw_uv := tbrep_circle_uv_loop({0, 0}, bore_r, n, alloc)
	if bore_cw_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: could not allocate a %d-segment through-bore trim loop (bore_r=%v)",
			n,
			bore_r,
		), false
	}
	defer delete(bore_cw_uv, alloc)

	bot_holes := [1][][2]f64{bore_cw_uv}
	lower_holes := [1][][2]f64{barrel_cw_uv}
	upper_holes := [1][][2]f64{barrel_cw_uv}
	top_holes := [1][][2]f64{bore_cw_uv}

	id_base := ir.hash64_string(name)
	tbrep_init(&s, name, alloc)
	alloc = s.allocator
	reserve(&s.faces, 8)

	bot_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		flange_uv,
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273735F7A6E01)),
	)
	lower_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, z_lower},
		{1, 0, 0},
		{0, 0, 1},
		flange_uv,
		lower_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273735F7A6C02)),
	)
	upper_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, z_upper},
		{0, 1, 0},
		{0, 0, -1},
		flange_uv,
		upper_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273735F7A7503)),
	)
	top_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, z_top},
		{1, 0, 0},
		{0, 0, 1},
		flange_uv,
		top_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273735F7A7004)),
	)
	bflange_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		flange_r,
		flange_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273735F6F6605)),
	)
	barrel_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, z_lower},
		{1, 0, 0},
		{0, 0, 1},
		barrel_r,
		barrel_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273735F6F6206)),
	)
	tflange_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, z_upper},
		{1, 0, 0},
		{0, 0, 1},
		flange_r,
		flange_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273735F6F7407)),
	)
	bore_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		bore_r,
		h,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746273735F696E08)),
	)
	if !(bot_ok && lower_ok && upper_ok && top_ok && bflange_ok && barrel_ok && tflange_ok && bore_ok) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_flange_spool: could not build the exact 8-face shell for %q (flange_r=%v, barrel_r=%v, bore_r=%v, flange_h=%v, barrel_h=%v); check that the radii and heights are finite and positive",
			name,
			flange_r,
			barrel_r,
			bore_r,
			flange_h,
			barrel_h,
		), false
	}
	return s, "", true
}
