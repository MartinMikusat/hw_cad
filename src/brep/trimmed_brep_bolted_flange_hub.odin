package brep

import "core:fmt"
import "core:math"
import "core:mem"

import ir "hwcad:ir"

// Role:   True lossless AP242 bolted flange hub (TBRep_Solid) — a circular mounting flange carrying
//         `bolt_count` through bolt holes plus a concentric raised cylindrical hub / boss and one
//         full-length central through-bore. Every face is carried by an exact ANALYTIC surface:
//         3 PLANE rings (mirrored -Z bottom flange cap, +Z flange shoulder ring, +Z hub top ring)
//         and 3 + bolt_count CYLINDRICAL_SURFACEs (outward flange wall, outward hub wall, inward
//         full-length bore, inward bolt holes), so the export is 100% lossless AP242.
// Wiring: tbpfh_circle_uv_ccw + tbrep_circle_uv_loop -> tbrep_add_plane_face /
//         tbrep_add_cylinder_face -> export_tbrep_solid_step (every face is an ADVANCED_FACE on an
//         exact analytic surface) -> p21.parse -> analyze_step_brep_dfm.
// Note:   Total faces = 6 + bolt_count (3 planes, 3 + bolt_count cylinders) and the genus is
//         bolt_count + 1: the centre bore and every bolt hole run clean through the solid.
// Frame:  +Z cap faces use x_dir = (1, 0, 0), normal = (0, 0, 1) so (u, v) = (x - ox, y - oy); the
//         -Z bottom cap uses x_dir = (0, 1, 0), normal = (0, 0, -1) so (u, v) = (y - oy, x - ox).

@(private = "file")
tbpfh_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbpfh_finite3 :: proc(p: [3]f64) -> bool {
	return tbpfh_finite(p[0]) && tbpfh_finite(p[1]) && tbpfh_finite(p[2])
}

// Counter-clockwise (in the owning planar face's UV frame) circular loop, used for every annular
// face's material-side rim. The trim holes use the CW tbrep_circle_uv_loop, so each hole winds
// against the outer loop of its face.
@(private = "file")
tbpfh_circle_uv_ccw :: proc(center_uv: [2]f64, radius: f64, segs: int, alloc: mem.Allocator) -> [][2]f64 {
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

// Volume of the ideal bolted flange hub, chord error excluded: the flange disc minus the bore and
// every bolt hole swept through `flange_h`, plus the hub annulus (hub bore removed) swept through
// `hub_h`. Returns 0 for non-finite, non-positive or non-nested inputs so callers can guard without
// a second check.
tbrep_bolted_flange_hub_volume :: proc(
	flange_r, hub_r, bore_r, flange_h, hub_h: f64,
	bolt_count: int,
	bolt_r: f64,
) -> f64 {
	if !tbpfh_finite(flange_r) || !tbpfh_finite(hub_r) || !tbpfh_finite(bore_r) ||
	   !tbpfh_finite(flange_h) || !tbpfh_finite(hub_h) || !tbpfh_finite(bolt_r) {
		return 0
	}
	if !(flange_r > 0 && hub_r > 0 && bore_r > 0 && flange_h > 0 && hub_h > 0 && bolt_r > 0) {
		return 0
	}
	if bolt_count < 0 {
		return 0
	}
	if !(bore_r < hub_r && hub_r < flange_r) {
		return 0
	}
	flange_area := flange_r * flange_r - bore_r * bore_r - f64(bolt_count) * bolt_r * bolt_r
	hub_area := hub_r * hub_r - bore_r * bore_r
	v := math.PI * (flange_area * flange_h + hub_area * hub_h)
	return v if tbpfh_finite(v) && v > 0 else 0
}

// Builds the exact closed bolted flange hub: a mirrored -Z flange cap at `z = oz`, the outward
// flange wall over `[oz, oz + flange_h]`, a +Z flange shoulder ring at `z = oz + flange_h` (outer
// `flange_r`, inner `hub_r`), the outward hub wall over `[oz + flange_h, oz + flange_h + hub_h]`, a
// +Z hub top ring at `z = oz + flange_h + hub_h` and the inward full-length bore over the whole
// height, plus `bolt_count` inward bolt-hole cylinders through the flange. Every rejection happens
// before the first face is appended and carries an actionable message naming the offending
// parameter and the concrete fix.
tbrep_make_bolted_flange_hub :: proc(
	name: string,
	origin: [3]f64,
	flange_r, hub_r, bore_r, flange_h, hub_h: f64,
	bolt_count: int,
	pcd_r, bolt_r: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	if !tbpfh_finite3(origin) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: origin %v must be finite on all 3 axes; pass a finite XYZ placement",
			origin,
		), false
	}
	if !tbpfh_finite(flange_r) || !(flange_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: flange_r %v must be finite and > 0; set the radius of the mounting-flange rim",
			flange_r,
		), false
	}
	if !tbpfh_finite(hub_r) || !(hub_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: hub_r %v must be finite and > 0; set the radius of the raised hub",
			hub_r,
		), false
	}
	if !tbpfh_finite(bore_r) || !(bore_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: bore_r %v must be finite and > 0; set a positive centre-bore radius",
			bore_r,
		), false
	}
	if !tbpfh_finite(flange_h) || !(flange_h > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: flange_h %v must be finite and > 0; set the axial height of the flange plate",
			flange_h,
		), false
	}
	if !tbpfh_finite(hub_h) || !(hub_h > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: hub_h %v must be finite and > 0; set the axial height of the raised hub",
			hub_h,
		), false
	}
	if !tbpfh_finite(pcd_r) || !(pcd_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: pcd_r %v must be finite and > 0; set the bolt-circle pitch radius",
			pcd_r,
		), false
	}
	if !tbpfh_finite(bolt_r) || !(bolt_r > 0) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: bolt_r %v must be finite and > 0; set a positive bolt-hole radius",
			bolt_r,
		), false
	}
	if !(bore_r < hub_r) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: bore_r %v must be smaller than hub_r %v; shrink the bore or enlarge the hub",
			bore_r,
			hub_r,
		), false
	}
	if !(hub_r < flange_r) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: hub_r %v must be smaller than flange_r %v; the hub has to sit on the flange plate",
			hub_r,
			flange_r,
		), false
	}
	if bolt_count < 2 || bolt_count > 24 {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: bolt_count %d must be in 2..24; use at least 2 bolt holes and at most 24",
			bolt_count,
		), false
	}
	if segs < 8 {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: segs %d must be >= 8; raise the cap/cylinder resolution to at least an octagon",
			segs,
		), false
	}

	// Clearance margins in the XY plane: the bolts must clear the raised hub, must stay strictly
	// inside the flange rim, and must not overlap their angular neighbours (grazing the previous
	// bolt or the bore is a construction error, not something the shell can absorb).
	if !(hub_r + TBREP_BOOL_EPS < pcd_r - bolt_r) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: bolt holes at r=%v on pitch radius pcd_r=%v bite into the raised hub r=%v (need pcd_r - bolt_r > hub_r + %v); enlarge pcd_r, shrink bolt_r or shrink hub_r",
			bolt_r,
			pcd_r,
			hub_r,
			TBREP_BOOL_EPS,
		), false
	}
	if !(pcd_r + bolt_r + TBREP_BOOL_EPS < flange_r) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: bolt holes reach pcd_r + bolt_r = %v past the flange rim r=%v; shrink pcd_r or bolt_r, or enlarge flange_r by at least %v",
			pcd_r + bolt_r,
			flange_r,
			TBREP_BOOL_EPS,
		), false
	}
	chord := 2.0 * pcd_r * math.sin(math.PI / f64(bolt_count))
	if !(chord > 2.0 * bolt_r + TBREP_BOOL_EPS) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: %d bolt holes of r=%v on pitch radius %v are only %v apart and overlap (need > %v); reduce bolt_count or bolt_r, or enlarge pcd_r",
			bolt_count,
			bolt_r,
			pcd_r,
			chord,
			2.0 * bolt_r,
		), false
	}

	ox, oy, oz := origin[0], origin[1], origin[2]
	z_shoulder := oz + flange_h
	z_top := z_shoulder + hub_h
	if !tbpfh_finite(z_shoulder) || !tbpfh_finite(z_top) ||
	   !tbpfh_finite(oz + flange_h + hub_h) ||
	   !tbpfh_finite(ox + flange_r) || !tbpfh_finite(ox - flange_r) ||
	   !tbpfh_finite(oy + flange_r) || !tbpfh_finite(oy - flange_r) ||
	   !tbpfh_finite(ox + pcd_r + bolt_r) || !tbpfh_finite(oy + pcd_r + bolt_r) {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: origin %v plus the hub extents (flange_r=%v, hub_r=%v, flange_h=%v, hub_h=%v, pcd_r=%v, bolt_r=%v) overflows f64; move the placement toward the origin",
			origin,
			flange_r,
			hub_r,
			flange_h,
			hub_h,
			pcd_r,
			bolt_r,
		), false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	n := clamp(segs, 8, 256)

	// One CCW rim loop per annular PLANE face. Every loop is its own allocation so the scratch
	// teardown cannot double free, even where two faces share the same radius.
	flange_uv_bot := tbpfh_circle_uv_ccw({0, 0}, flange_r, n, alloc)
	if flange_uv_bot == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: could not allocate a %d-segment bottom flange rim loop (flange_r=%v)",
			n,
			flange_r,
		), false
	}
	defer delete(flange_uv_bot, alloc)
	flange_uv_top := tbpfh_circle_uv_ccw({0, 0}, flange_r, n, alloc)
	if flange_uv_top == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: could not allocate a %d-segment flange shoulder rim loop (flange_r=%v)",
			n,
			flange_r,
		), false
	}
	defer delete(flange_uv_top, alloc)
	hub_uv := tbpfh_circle_uv_ccw({0, 0}, hub_r, n, alloc)
	if hub_uv == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: could not allocate a %d-segment hub top rim loop (hub_r=%v)",
			n,
			hub_r,
		), false
	}
	defer delete(hub_uv, alloc)

	// Hole slots per cap: the bottom cap trims the centre bore plus every bolt hole, the flange
	// shoulder ring trims the raised hub plus every bolt hole, and the hub top ring trims the bore.
	slots := 1 + bolt_count
	bot_holes := make([][][2]f64, slots, alloc)
	if bot_holes == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: could not allocate %d bottom-cap trim-loop slots",
			slots,
		), false
	}
	defer tbrep_free_loop_scratch(bot_holes, alloc)
	shoulder_holes := make([][][2]f64, slots, alloc)
	if shoulder_holes == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: could not allocate %d flange-shoulder trim-loop slots",
			slots,
		), false
	}
	defer tbrep_free_loop_scratch(shoulder_holes, alloc)
	hub_holes := make([][][2]f64, 1, alloc)
	if hub_holes == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: could not allocate the hub-top trim-loop slot",
		), false
	}
	defer tbrep_free_loop_scratch(hub_holes, alloc)

	bot_holes[0] = tbrep_circle_uv_loop({0, 0}, bore_r, n, alloc)
	shoulder_holes[0] = tbrep_circle_uv_loop({0, 0}, hub_r, n, alloc)
	hub_holes[0] = tbrep_circle_uv_loop({0, 0}, bore_r, n, alloc)
	if bot_holes[0] == nil || shoulder_holes[0] == nil || hub_holes[0] == nil {
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: could not allocate the %d-segment centre-bore / hub trim loops (bore_r=%v, hub_r=%v)",
			n,
			bore_r,
			hub_r,
		), false
	}

	step := 2.0 * math.PI / f64(bolt_count)
	for i in 0 ..< bolt_count {
		ang := step * f64(i)
		bx := ox + pcd_r * math.cos(ang)
		by := oy + pcd_r * math.sin(ang)
		// Flange shoulder (+Z): x_dir = (1, 0, 0), z_dir = (0, 0, 1), y_dir = cross(z, x) = (0, 1, 0),
		// so (u, v) = (x - ox, y - oy).
		shoulder_holes[1 + i] = tbrep_circle_uv_loop({bx - ox, by - oy}, bolt_r, n, alloc)
		// Bottom cap (-Z): x_dir = (0, 1, 0), z_dir = (0, 0, -1), y_dir = cross(z, x) = (1, 0, 0),
		// so (u, v) = (y - oy, x - ox): the hole centre swaps its axes.
		bot_holes[1 + i] = tbrep_circle_uv_loop({by - oy, bx - ox}, bolt_r, n, alloc)
		if shoulder_holes[1 + i] == nil || bot_holes[1 + i] == nil {
			return {}, fmt.tprintf(
				"tbrep_make_bolted_flange_hub: could not allocate %d-segment trim loops for bolt[%d] at (%v, %v) r=%v",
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
	reserve(&s.faces, 6 + bolt_count)

	bot_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, oz},
		{0, 1, 0},
		{0, 0, -1},
		flange_uv_bot,
		bot_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746266685F7A6E01)),
	)
	shoulder_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, z_shoulder},
		{1, 0, 0},
		{0, 0, 1},
		flange_uv_top,
		shoulder_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746266685F7A7302)),
	)
	top_ok := tbrep_add_plane_face(
		&s,
		{ox, oy, z_top},
		{1, 0, 0},
		{0, 0, 1},
		hub_uv,
		hub_holes[:],
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746266685F7A7403)),
	)
	flange_cyl_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		flange_r,
		flange_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746266685F6F6604)),
	)
	hub_cyl_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, z_shoulder},
		{1, 0, 0},
		{0, 0, 1},
		hub_r,
		hub_h,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746266685F6F6805)),
	)
	bore_cyl_ok := tbrep_add_cylinder_face(
		&s,
		{ox, oy, oz},
		{1, 0, 0},
		{0, 0, 1},
		bore_r,
		flange_h + hub_h,
		2.0 * math.PI,
		false,
		ir.Entity_Id(ir.hash64_mix(id_base ~ 0x746266685F696E06)),
	)
	if !(bot_ok && shoulder_ok && top_ok && flange_cyl_ok && hub_cyl_ok && bore_cyl_ok) {
		tbrep_destroy(&s)
		return {}, fmt.tprintf(
			"tbrep_make_bolted_flange_hub: could not build the exact cap/cylinder faces for %q (flange_r=%v, hub_r=%v, bore_r=%v, flange_h=%v, hub_h=%v); check that the radii and heights are finite and positive",
			name,
			flange_r,
			hub_r,
			bore_r,
			flange_h,
			hub_h,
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
			flange_h,
			2.0 * math.PI,
			false,
			ir.Entity_Id(ir.hash64_mix(id_base ~ (0x746266685F626F00 + u64(i)))),
		)
		if !bolt_ok {
			tbrep_destroy(&s)
			return {}, fmt.tprintf(
				"tbrep_make_bolted_flange_hub: could not build the inward bolt-hole cylinder[%d] at (%v, %v) r=%v h=%v",
				i,
				bx,
				by,
				bolt_r,
				flange_h,
			), false
		}
	}

	return s, "", true
}
