package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:step_brep"

// Role:   Analytic B-Rep primitive builders on top of the trimmed B-Rep data model:
//         closed 3-face cylinder, closed 1-face sphere, closed rounded plate (top/bottom
//         PLANE caps + one PLANE wall per profile segment), plus analytic face census and
//         exact conservative analytic AABB queries.
// Wiring: trimmed_brep.odin (tbrep_init, tbrep_add_*_face, tbrep_destroy) ->
//         reverse_corners.odin (reverse_build_rounded_plate_profile) -> callers that need
//         a watertight analytic shell bound before tessellation.

TBRep_Face_Counts :: struct {
	total:    int,
	plane:    int,
	cylinder: int,
	sphere:   int,
	cone:     int,
	torus:    int,
	nurbs:    int,
}

@(private = "file")
tbp_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbp_finite3 :: proc(p: [3]f64) -> bool {
	return tbp_finite(p[0]) && tbp_finite(p[1]) && tbp_finite(p[2])
}

@(private = "file")
tbp_bounds_include :: proc(lo, hi: ^[3]f64, p: [3]f64) {
	for i in 0 ..< 3 {
		lo[i] = min(lo[i], p[i])
		hi[i] = max(hi[i], p[i])
	}
}

// tbrep_face_counts returns the per-surface-kind face census of `s`. A nil solid reports
// an all-zero census instead of faulting, so callers can use it as a cheap validity probe.
tbrep_face_counts :: proc(s: ^TBRep_Solid) -> (c: TBRep_Face_Counts) {
	if s == nil {
		return {}
	}
	for &f in s.faces {
		c.total += 1
		if f.surf_kind == .NURBS {
			c.nurbs += 1
			continue
		}
		switch f.analytic.kind {
		case .Plane:
			c.plane += 1
		case .Cylinder:
			c.cylinder += 1
		case .Sphere:
			c.sphere += 1
		case .Cone:
			c.cone += 1
		case .Torus:
			c.torus += 1
		}
	}
	return c
}

// tbrep_make_cylinder builds a closed 3-face analytic cylinder: the lateral
// CYLINDRICAL_SURFACE (same_sense = true, implicit [0, 2*pi] x [0, height] UV domain) plus
// the bottom (-Z) and top (+Z) PLANE disc caps. `segs` only controls cap disc resolution;
// the lateral patch stays analytic. Returns ok = false for non-finite or non-positive
// radius/height.
tbrep_make_cylinder :: proc(
	name: string,
	base_center: [3]f64,
	radius: f64,
	height: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbp_finite3(base_center) || !tbp_finite(radius) || !(radius > 0) {
		return {}, false
	}
	if !tbp_finite(height) || !(height > 0) {
		return {}, false
	}
	n := clamp(segs, 8, 256)

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	// Caps share the same UV disc: both frames use (u, v) = (x, y) around the axis.
	disc := make([][2]f64, n, alloc)
	if disc == nil {
		return {}, false
	}
	defer delete(disc, alloc)
	for i in 0 ..< n {
		ang := 2.0 * math.PI * f64(i) / f64(n)
		disc[i] = {radius * math.cos(ang), radius * math.sin(ang)}
	}

	tbrep_init(&s, name, alloc)
	base := ir.hash64_string(name)
	ok_lat := tbrep_add_cylinder_face(
		&s,
		base_center,
		{1, 0, 0},
		{0, 0, 1},
		radius,
		height,
		2.0 * math.PI,
		true,
		ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("cyl:lat"))),
	)
	bottom_origin := [3]f64{base_center[0], base_center[1], base_center[2]}
	top_origin := [3]f64{base_center[0], base_center[1], base_center[2] + height}
	ok_bot := tbrep_add_plane_face(
		&s,
		bottom_origin,
		{1, 0, 0},
		{0, 0, -1},
		disc[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("cyl:-z"))),
	)
	ok_top := tbrep_add_plane_face(
		&s,
		top_origin,
		{1, 0, 0},
		{0, 0, 1},
		disc[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("cyl:+z"))),
	)
	if !(ok_lat && ok_bot && ok_top) {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// tbrep_make_sphere builds a closed 1-face analytic sphere centred at `center` (full
// [0, 2*pi] x [-pi/2, pi/2] UV domain, same_sense = true).
tbrep_make_sphere :: proc(
	name: string,
	center: [3]f64,
	radius: f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbp_finite3(center) || !tbp_finite(radius) || !(radius > 0) {
		return {}, false
	}
	tbrep_init(&s, name, allocator)
	if !tbrep_add_sphere_face(&s, center, radius, true, ir.Entity_Id(ir.hash64_mix(ir.hash64_string(name) ~ ir.hash64_string("sph:surf")))) {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

// tbrep_make_rounded_plate builds a closed analytic shell for the rounded plate footprint
// produced by reverse_build_rounded_plate_profile: one +Z PLANE cap, one -Z PLANE cap and
// exactly one PLANE wall per profile segment (so the shell is watertight for every
// corner_r in [0, min(w, d) * 0.5) — sharp rectangle, filleted corners or full stadium).
// Non-finite or non-positive w/d/h and a corner radius with 2*corner_r >= min(w, d) are
// rejected.
tbrep_make_rounded_plate :: proc(
	name: string,
	origin: [3]f64,
	w, d, h, corner_r: f64,
	arc_segs := 12,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbp_finite3(origin) || !tbp_finite(w) || !tbp_finite(d) || !tbp_finite(h) {
		return {}, false
	}
	if !(w > 0 && d > 0 && h > 0) {
		return {}, false
	}
	if !tbp_finite(corner_r) || corner_r < 0 {
		return {}, false
	}
	short := min(w, d)
	if !(2.0 * corner_r < short) {
		return {}, false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	profile := reverse_build_rounded_plate_profile(w, d, corner_r, arc_segs, alloc)
	if profile == nil {
		return {}, false
	}
	defer delete(profile, alloc)
	n := len(profile)
	if n < 4 {
		return {}, false
	}

	// Bottom cap (-Z): x_dir=(0,1,0), z_dir=(0,0,-1) -> (u, v) = (y - oy, x - ox), which
	// mirrors chirality, so the reversed profile is CCW in this UV space. Top cap passes
	// `profile[:]` directly because tbrep_add_plane_face deep-copies its input loop.
	bot_uv := make([][2]f64, n, alloc)
	if bot_uv == nil {
		return {}, false
	}
	defer delete(bot_uv, alloc)
	for i in 0 ..< n {
		q := profile[n - 1 - i]
		bot_uv[i] = {q[1], q[0]}
	}

	tbrep_init(&s, name, alloc)
	reserve(&s.faces, 2 + n)
	base := ir.hash64_string(name)
	top_ok := tbrep_add_plane_face(
		&s,
		{origin[0], origin[1], origin[2] + h},
		{1, 0, 0},
		{0, 0, 1},
		profile[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("rp:+z"))),
	)
	bot_ok := tbrep_add_plane_face(
		&s,
		{origin[0], origin[1], origin[2]},
		{0, 1, 0},
		{0, 0, -1},
		bot_uv[:],
		nil,
		true,
		ir.Entity_Id(ir.hash64_mix(base ~ ir.hash64_string("rp:-z"))),
	)
	if !(top_ok && bot_ok) {
		tbrep_destroy(&s)
		return {}, false
	}

	// One planar wall per profile segment: u runs along the chord, v runs up in Z, and the
	// face normal is the CCW outward right normal (dy, -dx, 0) / len.
	wall_id_base := ir.hash64_mix(base ~ ir.hash64_string("rp:wall"))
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

// tbrep_analytic_bounds returns an exact conservative world-space AABB for an all-analytic
// solid: PLANE faces contribute their frame + UV box corners, CYLINDER/CONE faces their
// axial extent swept by the maximal radius, SPHERE/TORUS faces a centre + radius box.
// A nil solid, an empty face list or any NURBS face reports ok = false.
tbrep_analytic_bounds :: proc(s: ^TBRep_Solid) -> (lo, hi: [3]f64, ok: bool) {
	if s == nil || len(s.faces) == 0 {
		return {}, {}, false
	}
	seeded := false
	for &f in s.faces {
		if f.surf_kind == .NURBS {
			return {}, {}, false
		}
		frame := f.analytic.frame
		r := f.analytic.radius
		flo, fhi: [3]f64
		switch f.analytic.kind {
		case .Plane:
			u_lo, u_hi := f.u_min, f.u_max
			v_lo, v_hi := f.v_min, f.v_max
			if !(u_hi >= u_lo) || !(v_hi >= v_lo) {
				return {}, {}, false
			}
			uv_corners := [4][2]f64{{u_lo, v_lo}, {u_hi, v_lo}, {u_hi, v_hi}, {u_lo, v_hi}}
			for uv, ci in uv_corners {
				p := [3]f64 {
					frame.origin[0] + uv[0] * frame.x_dir[0] + uv[1] * frame.y_dir[0],
					frame.origin[1] + uv[0] * frame.x_dir[1] + uv[1] * frame.y_dir[1],
					frame.origin[2] + uv[0] * frame.x_dir[2] + uv[1] * frame.y_dir[2],
				}
				if ci == 0 {
					flo = p
					fhi = p
				} else {
					tbp_bounds_include(&flo, &fhi, p)
				}
			}
		case .Cylinder:
			r_max := math.abs(r)
			axial_bounds(&flo, &fhi, frame, f.v_min, f.v_max, r_max)
		case .Cone:
			// STEP CONICAL_SURFACE parameterizes v as generator arc length: z(v) = v*cos(a), r(v) = r0 + v*sin(a).
			cos_ang := math.cos(f.analytic.semi_angle)
			sin_ang := math.sin(f.analytic.semi_angle)
			z0 := f.v_min * cos_ang
			z1 := f.v_max * cos_ang
			r0 := math.abs(r + f.v_min * sin_ang)
			r1 := math.abs(r + f.v_max * sin_ang)
			axial_bounds(&flo, &fhi, frame, z0, z1, max(r0, r1))
		case .Sphere:
			fill_radial_bounds(&flo, &fhi, frame.origin, math.abs(r))
		case .Torus:
			fill_radial_bounds(&flo, &fhi, frame.origin, math.abs(r) + math.abs(f.analytic.radius_minor))
		}
		if !seeded {
			lo = flo
			hi = fhi
			seeded = true
		} else {
			tbp_bounds_include(&lo, &hi, flo)
			tbp_bounds_include(&lo, &hi, fhi)
		}
	}
	if !seeded {
		return {}, {}, false
	}
	if !tbp_finite3(lo) || !tbp_finite3(hi) {
		return {}, {}, false
	}
	return lo, hi, true
}

@(private = "file")
fill_radial_bounds :: proc(lo, hi: ^[3]f64, center: [3]f64, radius: f64) {
	for i in 0 ..< 3 {
		lo[i] = center[i] - radius
		hi[i] = center[i] + radius
	}
}

// axial_bounds boxes the sweep of a circular cross-section of radius `r_max` along the
// frame axis between the axial parameters `v0` and `v1` (conservative over the full 2*pi
// revolution, exact for full-turn faces).
@(private = "file")
axial_bounds :: proc(lo, hi: ^[3]f64, frame: step_brep.Axis2_Placement_3D, v0, v1, r_max: f64) {
	axis := frame.z_dir
	alen := math.sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2])
	u_axis := axis
	if alen > 1e-12 && tbp_finite(alen) {
		inv := 1.0 / alen
		u_axis = {axis[0] * inv, axis[1] * inv, axis[2] * inv}
	}
	r := max(0.0, r_max)
	for i in 0 ..< 3 {
		axial0 := frame.origin[i] + v0 * axis[i]
		axial1 := frame.origin[i] + v1 * axis[i]
		perp := r * math.sqrt(max(0.0, 1.0 - u_axis[i] * u_axis[i]))
		lo[i] = min(axial0, axial1) - perp
		hi[i] = max(axial0, axial1) + perp
	}
}
