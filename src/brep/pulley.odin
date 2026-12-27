package brep

import "core:math"
import "hwcad:mesh"

// Role: Parametric GT2 timing-belt pulley solids — the 2 mm-pitch rounded tooth
//       profile used by CoreXY and 3D-printer axes — with an optional center
//       bore and optional bottom/top belt-retention flanges.
// Wiring: The unflanged body reuses the plate extrusion in pattern_holes.odin
//         (integer outline union + triangulated prism, already proven
//         watertight); the flanged body is emitted facet by facet so the
//         flange/tooth stack stays one genus-1 manifold instead of two solids
//         welded onto a toothed core. No ir.Document is touched: the caller
//         owns the returned mesh and its allocator release.

GT2_PULLEY_MIN_TEETH :: 12
GT2_PULLEY_MAX_TEETH :: 120
GT2_PULLEY_DEFAULT_PITCH_MM :: 2.0
GT2_PULLEY_DEFAULT_TOOTH_DEPTH_MM :: 0.75
GT2_PULLEY_DEFAULT_PTS_PER_TOOTH :: 8
GT2_PULLEY_MIN_PTS_PER_TOOTH :: 4
GT2_PULLEY_MAX_PTS_PER_TOOTH :: 24
GT2_PULLEY_DEFAULT_FLANGE_ADD_MM :: 1.5

// hw_polygon caps one closed loop at 65536 vertices. The tooth grid is bounded
// far below that by the teeth * pts_per_tooth clamps, but the guard keeps a
// future limit raise from silently truncating or overflowing the outline.
GT2_PULLEY_MAX_POLY_VERTS :: 65536

// GT2 addendum slack: the belt rides on the pitch line, so the tooth tip sits
// 0.254 * pitch / 2 inside the pitch radius (0.254 mm at the 2 mm pitch).
GT2_PULLEY_TIP_INSET :: 0.254

// One tooth period is split into a flat land at the tip radius, a smooth
// cosine flank down, a flat root valley and the mirrored cosine flank up. The
// three shares must sum to 1: land + 2 * flank + valley = 1, with the land
// centred on the tooth axis so it straddles the period seam.
GT2_PULLEY_LAND_FRACTION :: 0.40
GT2_PULLEY_FLANK_FRACTION :: 0.15
GT2_PULLEY_VALLEY_FRACTION :: 0.30

// The flange stack is emitted from the same f32 sample coordinates it was
// measured from, so the only drift against the analytic prism volume is f32
// rounding; 1e-4 relative is already generous.
GT2_PULLEY_VOLUME_REL_TOL :: 1.0e-4

// GT2 timing-belt pulley in millimetres. `teeth` sets the pitch radius
// teeth * pitch / (2*pi); `belt_width_mm` is the toothed face width and
// `flange_t_mm` the axial thickness of each retention flange.
GT2_Pulley_Spec :: struct {
	teeth:          int, // 12..120 (classic CoreXY: 16 or 20)
	pitch_mm:       f64, // default 2.0 (GT2)
	belt_width_mm:  f64, // tooth face width, e.g. 6.0 or 9.0 mm
	bore_r_mm:      f64, // center shaft bore radius (0 = solid; must fit inside root radius)
	flange_t_mm:    f64, // 0 = no flanges; >0 adds top+bottom retention flanges
	flange_add_mm:  f64, // radial overhang past outer radius (default 1.5 mm when flange_t_mm > 0)
	tooth_depth_mm: f64, // default 0.75 mm (GT2 spec)
	pts_per_tooth:  int, // default 8 (clamp 4..24)
}

// gt2_pulley_pts_per_tooth resolves the caller's tessellation hint: <= 0 means
// "use the default", and the result is clamped so a tooth never collapses to a
// triangle nor explodes the triangle count.
gt2_pulley_pts_per_tooth :: proc(requested: int) -> int {
	segs := requested if requested > 0 else GT2_PULLEY_DEFAULT_PTS_PER_TOOTH
	return min(max(segs, GT2_PULLEY_MIN_PTS_PER_TOOTH), GT2_PULLEY_MAX_PTS_PER_TOOTH)
}

// gt2_pulley_flange_add resolves the radial overhang: a flanged pulley with no
// explicit overhang gets the GT2 belt-retention default, an unflanged one
// keeps zero so the flange radius never leaves the tooth tip.
gt2_pulley_flange_add :: proc(spec: GT2_Pulley_Spec) -> f64 {
	if !(spec.flange_t_mm > 0) {
		return 0
	}
	if spec.flange_add_mm > 0 {
		return spec.flange_add_mm
	}
	return GT2_PULLEY_DEFAULT_FLANGE_ADD_MM
}

// gt2_pulley_tooth_fraction maps the position inside one tooth period
// (t in [0, 1), 0 = middle of the tip land) onto the 0..1 blend between the
// root radius and the outer radius. Land and valley share the same flat
// treatment; the cosine flanks keep the silhouette C1-smooth so the sampled
// wall never folds.
gt2_pulley_tooth_fraction :: proc(t: f64) -> f64 {
	half_land := GT2_PULLEY_LAND_FRACTION * 0.5
	if t < half_land {
		return 1.0
	}
	down_end := half_land + GT2_PULLEY_FLANK_FRACTION
	if t < down_end {
		u := (t - half_land) / GT2_PULLEY_FLANK_FRACTION
		return 0.5 * (1.0 + math.cos(math.PI * u))
	}
	up_start := down_end + GT2_PULLEY_VALLEY_FRACTION
	if t < up_start {
		return 0.0
	}
	up_end := up_start + GT2_PULLEY_FLANK_FRACTION
	if t < up_end {
		u := (t - up_start) / GT2_PULLEY_FLANK_FRACTION
		return 0.5 * (1.0 - math.cos(math.PI * u))
	}
	// The trailing half land wraps across the period seam into the next tooth.
	return 1.0
}

// gt2_pulley_tooth_loop samples one counter-clockwise revolution of the toothed
// silhouette: teeth * pts_per_tooth points, starting on a tip land at +X, so
// the loop index k always sits at theta = 2*pi*k / (teeth * pts_per_tooth).
// That shared angular grid is what lets the flange annulus stitch index-to-index
// onto the tooth silhouette without any search.
gt2_pulley_tooth_loop :: proc(
	teeth: int,
	pts_per_tooth: int,
	outer_r, root_r: f64,
	allocator := context.temp_allocator,
) -> [][2]f64 {
	// Defensive: the tooth fraction table is indexed by pts_per_tooth, so a
	// degenerate request must not reach the division below.
	if teeth < 1 || pts_per_tooth < 1 {
		return make([][2]f64, 0, allocator)
	}
	n := teeth * pts_per_tooth
	loop := make([][2]f64, n, allocator)
	span := outer_r - root_r
	pitch_angle := 2.0 * math.PI / f64(teeth)
	inv_pts := 1.0 / f64(pts_per_tooth)

	// The radius depends only on the position inside one period, so the tooth
	// profile is resolved once per period instead of once per tooth.
	radii := make([]f64, pts_per_tooth, allocator)
	defer delete(radii, allocator)
	for j in 0 ..< pts_per_tooth {
		radii[j] = root_r + span * gt2_pulley_tooth_fraction(f64(j) * inv_pts)
	}

	base := 0
	for tooth in 0 ..< teeth {
		tooth_f := f64(tooth)
		for j in 0 ..< pts_per_tooth {
			r := radii[j]
			theta := pitch_angle * (tooth_f + f64(j) * inv_pts)
			loop[base + j] = [2]f64{r * math.cos(theta), r * math.sin(theta)}
		}
		base += pts_per_tooth
	}
	return loop
}

// gt2_pulley_samples_to_f32 converts a rim loop once, up front, so every facet
// that touches a rim vertex reads the *same* f32 bits and the watertight weld
// (1 um quantization in mesh_check_watertight) has nothing to reconcile.
gt2_pulley_samples_to_f32 :: proc(
	loop: [][2]f64,
	allocator := context.temp_allocator,
) -> [][2]f32 {
	pts := make([][2]f32, len(loop), allocator)
	for p, i in loop {
		pts[i] = [2]f32{f32(p[0]), f32(p[1])}
	}
	return pts
}

// gt2_pulley_loop_area is the shoelace area of a sampled rim loop in mm^2;
// counter-clockwise loops are positive, clockwise ones negative.
gt2_pulley_loop_area :: proc(loop: [][2]f32) -> f64 {
	n := len(loop)
	if n < 3 {
		return 0
	}
	acc: f64 = 0
	prev := loop[n - 1]
	for p in loop {
		acc += f64(prev[0]) * f64(p[1]) - f64(p[0]) * f64(prev[1])
		prev = p
	}
	return acc * 0.5
}

gt2_pulley_vertex :: proc(p: [2]f32, z: f32) -> [3]f32 {
	return [3]f32{p[0], p[1], z}
}

// gt2_pulley_ring appends the flat annulus between `inner` and `outer` at
// height z as 2 * n triangle facets. Both rims must carry the same sample count
// at the same angles; an empty `inner` rim means a solid disk fanned from the
// axis. `up` selects the +Z or -Z normal.
gt2_pulley_ring :: proc(
	inner: [][2]f32,
	outer: [][2]f32,
	z: f64,
	up: bool,
	tris: ^[dynamic][3][3]f32,
) {
	n := len(outer)
	zf := f32(z)
	if len(inner) == 0 {
		apex := [3]f32{0, 0, zf}
		for j in 0 ..< n {
			k := (j + 1) % n
			a := gt2_pulley_vertex(outer[j], zf)
			b := gt2_pulley_vertex(outer[k], zf)
			if up {
				append(tris, [3][3]f32{a, b, apex})
			} else {
				append(tris, [3][3]f32{b, a, apex})
			}
		}
		return
	}
	for j in 0 ..< n {
		k := (j + 1) % n
		a0 := gt2_pulley_vertex(inner[j], zf)
		a1 := gt2_pulley_vertex(inner[k], zf)
		b0 := gt2_pulley_vertex(outer[j], zf)
		b1 := gt2_pulley_vertex(outer[k], zf)
		if up {
			append(tris, [3][3]f32{a0, b0, b1}, [3][3]f32{a0, b1, a1})
		} else {
			append(tris, [3][3]f32{a0, b1, b0}, [3][3]f32{a0, a1, b1})
		}
	}
}

// gt2_pulley_wall appends the quad band sweeping `loop` from z0 up to z1.
// `flip` turns the band inside out, which is how the center bore wall faces the
// axis while the flange and tooth walls face away from it.
gt2_pulley_wall :: proc(
	loop: [][2]f32,
	z0, z1: f64,
	flip: bool,
	tris: ^[dynamic][3][3]f32,
) {
	n := len(loop)
	z_lo, z_hi := f32(z0), f32(z1)
	for j in 0 ..< n {
		k := (j + 1) % n
		a := gt2_pulley_vertex(loop[j], z_lo)
		b := gt2_pulley_vertex(loop[k], z_lo)
		c := gt2_pulley_vertex(loop[k], z_hi)
		d := gt2_pulley_vertex(loop[j], z_hi)
		if flip {
			append(tris, [3][3]f32{a, c, b}, [3][3]f32{a, d, c})
		} else {
			append(tris, [3][3]f32{a, b, c}, [3][3]f32{a, c, d})
		}
	}
}

// make_gt2_pulley_mesh builds a watertight GT2 timing-belt pulley centered on
// XY with Z in [0, total_h], where total_h = belt_width_mm + 2 * flange_t_mm.
//
// The tooth silhouette blends a flat tip land at outer_r with a flat root
// valley at root_r through cosine flanks, with
// pitch_r = teeth * pitch / (2*pi), outer_r = pitch_r - 0.254 * pitch / 2 and
// root_r = outer_r - tooth_depth_mm.
//
// flanged == false extrudes that silhouette (minus the optional bore) into a
// plain prism. flanged == true emits one closed genus-1 surface directly:
// bottom flange cap (-Z), bore wall (inward), bottom flange wall, bottom step
// annulus at z = flange_t (+Z), toothed wall, top step annulus at
// z = flange_t + belt_width (-Z), top flange wall and top flange cap (+Z).
// Every edge of that stack is shared by exactly two facets, so it is a single
// manifold with no internal faces and no overlapping rims.
make_gt2_pulley_mesh :: proc(
	spec: GT2_Pulley_Spec,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err_msg: string, ok: bool) {
	if spec.teeth < GT2_PULLEY_MIN_TEETH || spec.teeth > GT2_PULLEY_MAX_TEETH {
		return {}, "GT2 pulley teeth must stay in 12..120, use 16 or 20 teeth for a CoreXY axis", false
	}
	if !plate_dim_ok(spec.pitch_mm) {
		return {}, "GT2 pulley pitch_mm must be a finite positive belt pitch, use 2.0 mm for GT2 belting", false
	}
	if !plate_dim_ok(spec.belt_width_mm) {
		return {}, "GT2 pulley belt_width_mm must be a finite positive tooth face width, use 6.0 or 9.0 mm", false
	}
	if !plate_dim_ok(spec.tooth_depth_mm) {
		return {}, "GT2 pulley tooth_depth_mm must be a finite positive radial depth, use 0.75 mm for GT2", false
	}
	if !plate_finite(spec.bore_r_mm) || spec.bore_r_mm < 0 {
		return {}, "GT2 pulley bore_r_mm must be finite and >= 0, use 0 for a solid pulley or 2.5 mm for a 5 mm shaft", false
	}
	if !plate_finite(spec.flange_t_mm) || spec.flange_t_mm < 0 {
		return {}, "GT2 pulley flange_t_mm must be finite and >= 0, use 0 for a plain pulley or 1.2 mm per flange", false
	}
	if !plate_finite(spec.flange_add_mm) || spec.flange_add_mm < 0 {
		return {}, "GT2 pulley flange_add_mm must be finite and >= 0, use 1.5 mm of radial overhang past the tooth tip", false
	}

	pitch_r := f64(spec.teeth) * spec.pitch_mm / (2.0 * math.PI)
	outer_r := pitch_r - GT2_PULLEY_TIP_INSET * spec.pitch_mm * 0.5
	root_r := outer_r - spec.tooth_depth_mm
	if !(outer_r > 0) || !(root_r > 0) {
		return {}, "GT2 pulley tooth_depth_mm cuts past the tooth tip, lower tooth_depth_mm so the root radius stays positive", false
	}
	// The tip radius comes from teeth * pitch, so a legal pitch can still
	// describe a pulley far past the plate size cap: check the real diameter.
	if 2.0 * outer_r > PLATE_MAX_DIM_MM {
		return {}, "GT2 pulley teeth * pitch_mm puts the tip diameter past the plate size cap, lower teeth or pitch_mm", false
	}
	if spec.bore_r_mm >= root_r {
		return {}, "GT2 pulley bore_r_mm must fit strictly inside the root radius, lower bore_r_mm or raise teeth/pitch_mm", false
	}
	if spec.belt_width_mm < PLATE_MIN_THICK_MM {
		return {}, "GT2 pulley belt_width_mm is under the minimum plate thickness, raise belt_width_mm to the real belt face width", false
	}
	if spec.flange_t_mm > 0 && spec.flange_t_mm < PLATE_MIN_THICK_MM {
		return {}, "GT2 pulley flange_t_mm is under the minimum plate thickness, raise flange_t_mm or set it to 0 for a plain pulley", false
	}

	pts_per_tooth := gt2_pulley_pts_per_tooth(spec.pts_per_tooth)
	flange_t := spec.flange_t_mm
	total_h := spec.belt_width_mm + 2.0 * flange_t
	if total_h > PLATE_MAX_DIM_MM {
		return {}, "GT2 pulley belt_width_mm + 2 * flange_t_mm exceeds the plate size cap, lower belt_width_mm or flange_t_mm", false
	}
	n := spec.teeth * pts_per_tooth
	if n > GT2_PULLEY_MAX_POLY_VERTS {
		return {}, "GT2 pulley outline exceeds the 65536 vertex polygon cap, lower teeth or pts_per_tooth", false
	}
	temp := context.temp_allocator

	if !(flange_t > 0) {
		// Plain pulley: hand the outline to the shared plate extrusion. The bore
		// ring is tessellated for the boolean, not for the tooth grid, because
		// poly.boolean re-triangulates both rims anyway.
		profile := gt2_pulley_tooth_loop(spec.teeth, pts_per_tooth, outer_r, root_r, temp)
		defer delete(profile, temp)
		plain_loops := make([dynamic][][2]f64, 0, 2, temp)
		defer delete(plain_loops)
		append(&plain_loops, profile)
		// Odin defers are block scoped, so the bore ring must be released at
		// procedure scope: freeing it inside the `if` would hand
		// plate_mesh_from_loops a dangling loop.
		bore_ring: [][2]f64
		if spec.bore_r_mm > 0 {
			bore_ring = plate_circle_loop([2]f64{}, spec.bore_r_mm, plate_segs(4 * pts_per_tooth), true, temp)
			append(&plain_loops, bore_ring)
		}
		defer delete(bore_ring, temp)
		return plate_mesh_from_loops(plain_loops[:], spec.belt_width_mm, allocator)
	}

	// Flanged pulley: every rim shares the tooth grid so the step annuli can be
	// stitched index-to-index, which is what keeps the stack a single manifold.
	flange_r := outer_r + gt2_pulley_flange_add(spec)
	if 2.0 * flange_r > PLATE_MAX_DIM_MM {
		return {}, "GT2 pulley flange diameter exceeds the plate size cap, lower flange_add_mm or use fewer teeth", false
	}
	if !(flange_r > outer_r) || !(f32(flange_r) > f32(outer_r)) {
		return {}, "GT2 pulley flange_add_mm leaves no overhang past the tooth tip at f32 precision, raise flange_add_mm or set flange_t_mm to 0", false
	}
	tooth_f64 := gt2_pulley_tooth_loop(spec.teeth, pts_per_tooth, outer_r, root_r, temp)
	defer delete(tooth_f64, temp)
	flange_f64 := plate_circle_loop([2]f64{}, flange_r, n, false, temp)
	defer delete(flange_f64, temp)
	// These releases stay at procedure scope: a `defer` inside the `if` below
	// would free the bore rims before the facet stack reads them.
	bore_f64: [][2]f64
	if spec.bore_r_mm > 0 {
		bore_f64 = plate_circle_loop([2]f64{}, spec.bore_r_mm, n, false, temp)
	}
	defer delete(bore_f64, temp)

	tooth := gt2_pulley_samples_to_f32(tooth_f64, temp)
	defer delete(tooth, temp)
	flange := gt2_pulley_samples_to_f32(flange_f64, temp)
	defer delete(flange, temp)
	bore: [][2]f32
	if spec.bore_r_mm > 0 {
		bore = gt2_pulley_samples_to_f32(bore_f64, temp)
	}
	defer delete(bore, temp)

	z_step_bot := flange_t
	z_step_top := flange_t + spec.belt_width_mm

	// Four annulus caps (2 * n facets each) plus three wall bands (2 * n each).
	tris := make([dynamic][3][3]f32, 0, 14 * n, temp)
	defer delete(tris)

	gt2_pulley_ring(bore, flange, 0, false, &tris)
	gt2_pulley_wall(bore, 0, total_h, true, &tris)
	gt2_pulley_wall(flange, 0, z_step_bot, false, &tris)
	gt2_pulley_ring(tooth, flange, z_step_bot, true, &tris)
	gt2_pulley_wall(tooth, z_step_bot, z_step_top, false, &tris)
	gt2_pulley_ring(tooth, flange, z_step_top, false, &tris)
	gt2_pulley_wall(flange, z_step_top, total_h, false, &tris)
	gt2_pulley_ring(bore, flange, total_h, true, &tris)

	// The stack is three prisms: flange ring, toothed ring, flange ring.
	area_flange := math.abs(gt2_pulley_loop_area(flange))
	area_tooth := math.abs(gt2_pulley_loop_area(tooth))
	area_bore := math.abs(gt2_pulley_loop_area(bore))
	expected := (area_flange - area_bore) * 2.0 * flange_t + (area_tooth - area_bore) * spec.belt_width_mm
	if !(expected > 0) {
		return {}, "GT2 pulley flange stack encloses no volume, raise flange_add_mm or lower bore_r_mm", false
	}

	m = mesh.mesh_from_triangles(tris[:], allocator, true)
	if !m.watertight || !(m.volume_mm3 > 0) || math.abs(m.volume_mm3 - expected) > expected * GT2_PULLEY_VOLUME_REL_TOL {
		mesh.mesh_destroy(&m)
		return {}, "GT2 pulley flange stack failed closure or volume checks, raise pts_per_tooth or lower flange_add_mm", false
	}
	return m, "", true
}
