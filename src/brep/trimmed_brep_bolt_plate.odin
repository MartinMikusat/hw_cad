package brep

import "core:fmt"
import "core:math"

// Role:   Lossless analytic AP242 B-Rep mechanical mounting primitives built on top of
//         tbrep_make_plate_with_holes: a bolt-circle plate (N equally spaced through-holes on
//         a pitch circle, optional central pilot bore) and a four-corner mounting plate
//         (optional central bore). Both are exact PLANE caps + inward CYLINDRICAL_SURFACE
//         bores with zero tessellation error and genus equal to the hole count.
// Wiring: tbrep_make_plate_with_holes (trimmed_brep_bool.odin: 6 exact PLANE caps + N inward
//         bores, plus its non-overlap / edge-margin validation) -> callers that validate
//         (tbrep_validate_solid), measure (tbrep_analytic_volume), export
//         (export_tbrep_solid_step) or analyze (analyze_step_brep_dfm) the resulting shell.
// Note:   Hole centers are expressed in the plate frame, i.e. absolute XY coordinates, so
//         every pattern is offset by `origin` before it reaches tbrep_make_plate_with_holes.

// Upper bound on the bolt-circle hole count (plus the optional central bore).
TBBP_MAX_BOLTS :: 24

@(private = "file")
tbbp_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbbp_finite3 :: proc(p: [3]f64) -> bool {
	return tbbp_finite(p[0]) && tbbp_finite(p[1]) && tbbp_finite(p[2])
}

// Shared plate-frame validation: finite origin, strictly positive finite size that does not
// overflow f64 when added to the origin.
@(private = "file")
tbbp_check_plate :: proc(who: string, origin: [3]f64, size: [3]f64) -> (err: string, ok: bool) {
	if !tbbp_finite3(origin) {
		return fmt.tprintf("%s: origin %v must be finite on all 3 axes", who, origin), false
	}
	if !tbbp_finite3(size) {
		return fmt.tprintf("%s: size %v must be finite on all 3 axes", who, size), false
	}
	if !(size[0] > 0 && size[1] > 0 && size[2] > 0) {
		return fmt.tprintf("%s: size %v must be strictly positive on every axis", who, size), false
	}
	if !tbbp_finite(origin[0] + size[0]) || !tbbp_finite(origin[1] + size[1]) || !tbbp_finite(origin[2] + size[2]) {
		return fmt.tprintf("%s: origin %v + size %v overflows f64", who, origin, size), false
	}
	return "", true
}

// Closed-form material volume of a `sx x sy x sz` plate carrying `bolt_count` through-holes of
// radius `bolt_r` on any pitch circle plus an optional central bore (`center_bore_r > 0`).
tbrep_bolt_circle_plate_volume :: proc(size: [3]f64, bolt_count: int, bolt_r, center_bore_r: f64) -> f64 {
	h := size[2]
	v := size[0] * size[1] * h
	n := max(bolt_count, 0)
	v -= f64(n) * math.PI * bolt_r * bolt_r * h
	if center_bore_r > 0 {
		v -= math.PI * center_bore_r * center_bore_r * h
	}
	return v
}

// Closed-form material volume of a `sx x sy x sz` plate carrying four corner through-holes of
// radius `corner_r` plus an optional central bore (`center_bore_r > 0`).
tbrep_mounting_plate_volume :: proc(size: [3]f64, corner_r, center_bore_r: f64) -> f64 {
	h := size[2]
	v := size[0] * size[1] * h
	v -= 4.0 * math.PI * corner_r * corner_r * h
	if center_bore_r > 0 {
		v -= math.PI * center_bore_r * center_bore_r * h
	}
	return v
}

// tbrep_make_bolt_circle_plate builds a closed analytic shell for the `size` plate starting at
// `origin` carrying `bolt_count` equally spaced through-holes of radius `bolt_r` on a pitch
// circle of radius `pcd_radius` centered on the plate, plus an optional central bore of radius
// `center_bore_r` when it is > 0. Hole i sits at 2*pi*i/bolt_count, measured from +X. The face
// census is 6 PLANE caps + `bolt_count` (+1 with the bore) inward CYLINDRICAL_SURFACE bores,
// i.e. genus `bolt_count` without the bore and `bolt_count + 1` with it (Euler characteristic
// 2 - 2*genus). Non-finite origin, non-finite or non-positive size, `bolt_count` outside
// 2..24, non-finite or non-positive `pcd_radius` / `bolt_r`, and a non-finite or negative
// `center_bore_r` are rejected before any solid is built; holes that overlap each other or
// leave the plate edge margin are rejected by tbrep_make_plate_with_holes, whose actionable
// error is returned unchanged and prefixed with this builder's name.
tbrep_make_bolt_circle_plate :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	bolt_count: int,
	pcd_radius, bolt_r, center_bore_r: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	WHO :: "tbrep_make_bolt_circle_plate"

	plate_err_msg, plate_dim_ok := tbbp_check_plate(WHO, origin, size)
	if !plate_dim_ok {
		return {}, plate_err_msg, false
	}
	if bolt_count < 2 || bolt_count > TBBP_MAX_BOLTS {
		return {}, fmt.tprintf(
			"%s: bolt_count %d must be in 2..%d; use tbrep_make_mounting_plate for four corner holes",
			WHO,
			bolt_count,
			TBBP_MAX_BOLTS,
		), false
	}
	if !tbbp_finite(pcd_radius) || !(pcd_radius > 0) {
		return {}, fmt.tprintf(
			"%s: pcd_radius %v must be finite and > 0; pass the pitch-circle radius, not the pitch-circle diameter",
			WHO,
			pcd_radius,
		), false
	}
	if !tbbp_finite(bolt_r) || !(bolt_r > 0) {
		return {}, fmt.tprintf("%s: bolt_r %v must be finite and > 0; pass the bolt clearance radius", WHO, bolt_r), false
	}
	if !tbbp_finite(center_bore_r) || center_bore_r < 0 {
		return {}, fmt.tprintf(
			"%s: center_bore_r %v must be finite and >= 0; pass 0 to omit the central bore",
			WHO,
			center_bore_r,
		), false
	}

	holes: [TBBP_MAX_BOLTS + 1]TBRep_Hole
	nh := 0
	cx := origin[0] + size[0] * 0.5
	cy := origin[1] + size[1] * 0.5
	for i in 0 ..< bolt_count {
		ang := 2.0 * math.PI * f64(i) / f64(bolt_count)
		holes[nh] = TBRep_Hole {
			center = {cx + pcd_radius * math.cos(ang), cy + pcd_radius * math.sin(ang)},
			radius = bolt_r,
		}
		nh += 1
	}
	if center_bore_r > 0 {
		holes[nh] = TBRep_Hole {
			center = {cx, cy},
			radius = center_bore_r,
		}
		nh += 1
	}

	plate, plate_err, plate_ok := tbrep_make_plate_with_holes(name, origin, size, holes[:nh], segs, allocator)
	if !plate_ok {
		return {}, fmt.tprintf(
			"%s: %s (size %v, bolt_count %d, pcd_radius %v, bolt_r %v, center_bore_r %v)",
			WHO,
			plate_err,
			size,
			bolt_count,
			pcd_radius,
			bolt_r,
			center_bore_r,
		), false
	}
	return plate, "", true
}

// tbrep_make_mounting_plate builds a closed analytic shell for the `size` plate starting at
// `origin` carrying four symmetric corner through-holes of radius `corner_r` at
// (inset, inset), (sx-inset, inset), (sx-inset, sy-inset) and (inset, sy-inset), plus an
// optional central bore of radius `center_bore_r` when it is > 0. The face census is 6 PLANE
// caps + 4 (+1 with the bore) inward CYLINDRICAL_SURFACE bores, i.e. genus 4 without the bore
// and genus 5 with it (Euler characteristic -6 / -8). Non-finite origin, non-finite or
// non-positive size, non-finite or non-positive `inset` / `corner_r`, `2*inset >= min(sx, sy)`,
// and a non-finite or negative `center_bore_r` are rejected before any solid is built; holes
// that overlap the bore or leave the plate edge margin are rejected by
// tbrep_make_plate_with_holes, whose actionable error is returned unchanged and prefixed with
// this builder's name.
tbrep_make_mounting_plate :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	inset, corner_r, center_bore_r: f64,
	segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, err: string, ok: bool) {
	WHO :: "tbrep_make_mounting_plate"

	plate_err_msg, plate_dim_ok := tbbp_check_plate(WHO, origin, size)
	if !plate_dim_ok {
		return {}, plate_err_msg, false
	}
	if !tbbp_finite(inset) || !(inset > 0) {
		return {}, fmt.tprintf("%s: inset %v must be finite and > 0; it is the hole-center distance from the plate edge", WHO, inset), false
	}
	min_side := min(size[0], size[1])
	if !(2.0 * inset < min_side) {
		return {}, fmt.tprintf(
			"%s: inset %v places the corner holes past the plate center (2*inset = %v must be < min(sx, sy) = %v); shrink the inset to strictly less than %v",
			WHO,
			inset,
			2.0 * inset,
			min_side,
			min_side * 0.5,
		), false
	}
	if !tbbp_finite(corner_r) || !(corner_r > 0) {
		return {}, fmt.tprintf("%s: corner_r %v must be finite and > 0; pass the hole radius", WHO, corner_r), false
	}
	if !tbbp_finite(center_bore_r) || center_bore_r < 0 {
		return {}, fmt.tprintf(
			"%s: center_bore_r %v must be finite and >= 0; pass 0 to omit the central bore",
			WHO,
			center_bore_r,
		), false
	}

	holes: [5]TBRep_Hole
	x0 := origin[0] + inset
	y0 := origin[1] + inset
	x1 := origin[0] + size[0] - inset
	y1 := origin[1] + size[1] - inset
	holes[0] = TBRep_Hole {
		center = {x0, y0},
		radius = corner_r,
	}
	holes[1] = TBRep_Hole {
		center = {x1, y0},
		radius = corner_r,
	}
	holes[2] = TBRep_Hole {
		center = {x1, y1},
		radius = corner_r,
	}
	holes[3] = TBRep_Hole {
		center = {x0, y1},
		radius = corner_r,
	}
	nh := 4
	if center_bore_r > 0 {
		holes[nh] = TBRep_Hole {
			center = {origin[0] + size[0] * 0.5, origin[1] + size[1] * 0.5},
			radius = center_bore_r,
		}
		nh += 1
	}

	plate, plate_err, plate_ok := tbrep_make_plate_with_holes(name, origin, size, holes[:nh], segs, allocator)
	if !plate_ok {
		return {}, fmt.tprintf(
			"%s: %s (size %v, inset %v, corner_r %v, center_bore_r %v)",
			WHO,
			plate_err,
			size,
			inset,
			corner_r,
			center_bore_r,
		), false
	}
	return plate, "", true
}
