package sketch2d

import "core:fmt"
import "core:math"

// Role: Turns a solved closed 2D contour into a validated, revolve-ready `(r, z)` profile for
// lathe/axisymmetric features (bushings, pulleys, bowls, nozzles, vases) and reports the exact
// Pappus-Guldinus volume of the full 360-degree revolve.
// Wiring: Consumes the CCW polygon loop produced by `extract_closed_loop` (loop_extract.odin) or
// `discretize_sketch`, projects it onto an arbitrary in-plane axis (`axis_origin` + normalized
// `axis_dir`), rejects axis-crossing contours, mirrors a purely negative-side profile onto `r >= 0`
// and hands the result to `brep.make_revolve_solid` / `brep.make_revolve_solid_from_profile`.
// Every allocation is explicit and owned by the caller (`revolve_profile_destroy`); no globals.

// Axisymmetric profile expressed in a cylindrical frame: `pts_rz[i] = {radius, axial_z}` with
// radius always `>= 0`, ordered so the signed shoelace area is positive (CCW in the (r, z) plane).
// `pappus_volume` is the exact volume swept by a full 360-degree revolve about the axis.
Revolve_Profile_Result :: struct {
	pts_rz:        [][2]f64, // ordered (radius >= 0, axial_z) profile, owned by allocator
	min_r:         f64, // minimum radial distance from axis
	max_r:         f64, // maximum radial distance from axis
	axial_height:  f64, // max_z - min_z
	pappus_volume: f64, // exact 2*pi * integral(r dA) for full 360-deg revolve
}

// False for NaN, +Inf and -Inf so profile rejection stays a single explicit test. Local to this
// file: loop_extract.odin keeps its own `loop_finite_*` helpers file-scoped.
@(private = "file")
revolve_finite_f64 :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

@(private = "file")
revolve_finite_pt :: proc(p: [2]f64) -> bool {
	return revolve_finite_f64(p[0]) && revolve_finite_f64(p[1])
}

// Projects a closed CCW 2D contour onto a revolve axis defined by (axis_origin, axis_dir).
// Rejects profiles that strictly cross the axis (both `r > axis_tol` and `r < -axis_tol`) with an
// actionable error naming the radial span, and mirrors purely negative-side profiles onto `r >= 0`
// so both sides of the axis work cleanly. `axis_dir` need not be unit length; it is normalized here.
// The caller owns `err_msg` (free it when `!ok`) and `res.pts_rz` (free it with
// `revolve_profile_destroy` when `ok`).
prepare_revolve_profile :: proc(
	loop: ^Loop_Extract_Result,
	axis_origin := [2]f64{0, 0},
	axis_dir := [2]f64{0, 1},
	axis_tol := 1e-6,
	allocator := context.allocator,
) -> (res: Revolve_Profile_Result, err_msg: string, ok: bool) {
	// A nil loop is a programming error, not an empty profile: say so before dereferencing.
	if loop == nil {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: nil loop; pass a Loop_Extract_Result from extract_closed_loop",
			allocator = allocator), false
	}
	if !loop.is_closed {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: contour is not closed; close the sketch (every endpoint must match within weld_tol) before revolving it",
			allocator = allocator), false
	}

	src_n := len(loop.pts)
	if src_n < 3 {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: contour has %d vertex/vertices; a revolve profile needs at least 3 (add lines to close the section)",
			src_n, allocator = allocator), false
	}

	if !revolve_finite_pt(axis_origin) {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: axis_origin (%v, %v) is not finite; pass real mm coordinates",
			axis_origin[0], axis_origin[1], allocator = allocator), false
	}
	if !revolve_finite_pt(axis_dir) {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: axis_dir (%v, %v) is not finite; pass a real direction such as {0, 1}",
			axis_dir[0], axis_dir[1], allocator = allocator), false
	}
	if !revolve_finite_f64(axis_tol) || axis_tol < 0 {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: axis_tol must be a finite, non-negative mm distance (got %v)",
			axis_tol, allocator = allocator), false
	}

	dir_scale := max(math.abs(axis_dir[0]), math.abs(axis_dir[1]))
	if dir_scale <= 0 {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: axis_dir is a zero-length vector; pass a direction such as {0, 1}",
			allocator = allocator), false
	}
	// Scale before squaring so large finite direction vectors (e.g. {1e200, 0}) never overflow to Inf/NaN.
	sx := axis_dir[0] / dir_scale
	sy := axis_dir[1] / dir_scale
	dir_len := math.sqrt(sx * sx + sy * sy)
	// Unit axis `a` and its in-plane perpendicular `nrm`, so `r = dot(p - origin, nrm)` is the
	// signed radial distance and `z = dot(p - origin, a)` the axial coordinate.
	a := [2]f64{sx / dir_len, sy / dir_len}
	nrm := [2]f64{a[1], -a[0]}

	// A contour may repeat its first vertex at the end; drop that trailing duplicate so the
	// profile has no zero-length closing edge and the shoelace sums stay exact.
	count := src_n
	if count > 3 {
		dx := loop.pts[count - 1][0] - loop.pts[0][0]
		dy := loop.pts[count - 1][1] - loop.pts[0][1]
		if dx * dx + dy * dy <= axis_tol * axis_tol {
			count -= 1
		}
	}

	pts := make([][2]f64, count, allocator)
	keep_pts := false
	defer {
		if !keep_pts {
			delete(pts, allocator)
		}
	}

	for i in 0 ..< count {
		p := loop.pts[i]
		if !revolve_finite_pt(p) {
			return {}, fmt.aprintf(
				"prepare_revolve_profile: contour vertex %d (%v, %v) is not finite; fix the sketch coordinates",
				i, p[0], p[1], allocator = allocator), false
		}
		rel := [2]f64{p[0] - axis_origin[0], p[1] - axis_origin[1]}
		r := rel[0] * nrm[0] + rel[1] * nrm[1]
		z := rel[0] * a[0] + rel[1] * a[1]
		pts[i] = [2]f64{r, z}
	}

	// Signed radial span first, because the axis-crossing decision and the mirroring both need it.
	min_r := pts[0][0]
	max_r := pts[0][0]
	for pt in pts {
		if pt[0] < min_r {
			min_r = pt[0]
		}
		if pt[0] > max_r {
			max_r = pt[0]
		}
	}

	// A contour that has geometry strictly on both sides of the axis would self-intersect when
	// revolved, so reject it by name instead of silently producing an inverted solid.
	if max_r > axis_tol && min_r < -axis_tol {
		return {}, fmt.aprintf(
			"revolve profile crosses the revolve axis: radial span [%v, %v] lies on both sides of the axis (axis_tol %v); move the contour fully to one side, or pick an axis outside the profile",
			min_r, max_r, axis_tol, allocator = allocator), false
	}

	// Entirely on the `-nrm` side: mirror it across the axis so every radius is non-negative.
	if max_r <= axis_tol {
		for &pt in pts {
			pt[0] = -pt[0]
		}
	}

	// Sub-tolerance negatives are the axis itself, not a sign flip; clamp them to exactly zero.
	for &pt in pts {
		if pt[0] < 0 && pt[0] >= -axis_tol {
			pt[0] = 0
		}
	}

	min_r = pts[0][0]
	max_r = pts[0][0]
	min_z := pts[0][1]
	max_z := pts[0][1]
	for pt in pts {
		if pt[0] < min_r {
			min_r = pt[0]
		}
		if pt[0] > max_r {
			max_r = pt[0]
		}
		if pt[1] < min_z {
			min_z = pt[1]
		}
		if pt[1] > max_z {
			max_z = pt[1]
		}
	}

	// Winding: the (r, z) shoelace area must be positive (CCW) for downstream revolve/CSG code.
	// Shift z by z0 (shift-invariant for both area and Pappus volume) to prevent cancellation at large z.
	z0 := pts[0][1]
	area2 := 0.0
	nn := len(pts)
	for i in 0 ..< nn {
		pa := pts[i]
		pb := pts[(i + 1) % nn]
		area2 += pa[0] * (pb[1] - z0) - pb[0] * (pa[1] - z0)
	}
	if !revolve_finite_f64(area2) {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: projected (r, z) area overflowed to a non-finite value; check the sketch coordinates and the axis",
			allocator = allocator), false
	}
	if area2 < 0 {
		for i in 0 ..< nn / 2 {
			j := nn - 1 - i
			tmp := pts[i]
			pts[i] = pts[j]
			pts[j] = tmp
		}
		area2 = -area2
	}

	// Degenerate sections cannot become a solid: the sweep volume and the mirrored faces are both
	// undefined for a zero-area profile, so reject it before the centroid divides by `A`.
	area := 0.5 * area2
	area_eps := 1e-12
	if axis_tol > 0 {
		area_eps = axis_tol * axis_tol
	}
	if math.abs(area) <= area_eps {
		return {}, fmt.aprintf(
			"degenerate revolve profile: projected (r, z) area %v mm^2 is within %v of zero; give the section radial thickness and axial extent",
			area, area_eps, allocator = allocator), false
	}

	// Exact Pappus-Guldinus: V = 2*pi*A*r_centroid = (pi/3) * sum((r_i + r_j) * cross_ij).
	z0 = pts[0][1]
	rw_sum := 0.0
	for i in 0 ..< nn {
		pa := pts[i]
		pb := pts[(i + 1) % nn]
		cross := pa[0] * (pb[1] - z0) - pb[0] * (pa[1] - z0)
		rw_sum += (pa[0] + pb[0]) * cross
	}
	volume := (math.PI / 3.0) * rw_sum
	if !revolve_finite_f64(volume) || volume <= 0 {
		return {}, fmt.aprintf(
			"prepare_revolve_profile: Pappus volume (%v) is non-finite or non-positive; check for self-intersecting profile loops",
			volume, allocator = allocator), false
	}

	keep_pts = true
	res.pts_rz = pts
	res.min_r = min_r
	res.max_r = max_r
	res.axial_height = max_z - min_z
	res.pappus_volume = volume
	return res, "", true
}

// Frees the profile owned by a successful `prepare_revolve_profile` result (no-op on a zero result).
revolve_profile_destroy :: proc(res: ^Revolve_Profile_Result, allocator := context.allocator) {
	if res == nil {
		return
	}
	if len(res.pts_rz) > 0 {
		delete(res.pts_rz, allocator)
	}
	res^ = {}
}
