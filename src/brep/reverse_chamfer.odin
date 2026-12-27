package brep

import "core:math"
import "hwcad:mesh"

// Role:   Vertical 45-degree corner-chamfer detector for reverse engineering. Reads only the
//         XY/Z vertices and bounds of a prismatic mesh and recovers the plan-view corner
//         bevel setback c of a chamfered plate (e.g. a 40 x 30 x 6 plate with 4 mm corner
//         bevels). A sharp box misses such a bevel by c * (sqrt(2) - 1) / 2 in the corner,
//         so the corner chamfer must be recovered alongside the corner fillet radius.
// Wiring: Reads mesh.Tri_Mesh only (no feature/derived arrays are trusted, so it works on a
//         freshly imported STL). `detect_vertical_corner_chamfer` is pure, zero-allocation
//         and never mutates `m`; the caller keeps ownership of `m`.
//
// The estimate is exact, not fitted: walk inward from each corner along (sx, sy) and take
// c_est = min(dx + dy) over the corner quadrant. On a 45-degree bevel every bevel vertex
// satisfies the constant diagonal sum
//
//     dx + dy = c
//
// with endpoints (0, c) and (c, 0) and no material outside that line. A round prism or a
// corner fillet is refused up front by `detect_vertical_corner_radius`, so a quarter arc can
// never read as a straight bevel; the bevel endpoint and interior-arc checks keep any other
// sagging corner out as well.

// A 45-degree bevel needs at least its two endpoints (0, c_est) and (c_est, 0) as distinct XY
// positions; extruded vertical edges repeat them at z = 0 and z = h.
RVC_MIN_BEVEL_VERTS :: 2

// Result of a successful (or refused) corner-chamfer detection. `detected == false` always
// means every other field is zero, so a caller can branch on `detected` alone.
Corner_Chamfer_Result :: struct {
	detected:        bool,
	chamfer_mm:      f64, // mean 45-degree corner chamfer setback across the 4 corners
	max_residual_mm: f64, // worst distance from a bevel vertex to dx + dy = c_est
	corners_matched: int, // corners that passed every check (4 on success)
}

// Per-corner bevel statistics: how many distinct XY positions sit on the 45-degree bevel line
// dx + dy = c_est, whether both bevel endpoints (0, c_est) and (c_est, 0) are present, the
// worst residual from a bevel vertex to that line, and how many vertices falsify the bevel
// (material outside the line, or interior points sagging off it).
Rvc_Chamfer_Stats :: struct {
	distinct_xy: int,
	outside:     int,
	max_res:     f64,
	has_x_end:   bool,
	has_y_end:   bool,
}

// rvc_chamfer_corner_stats measures one corner against the 45-degree bevel line
// dx + dy = ce (ce = c_est for that corner). Vertices with dx, dy >= 0 inside the corner
// quadrant are classified: the bevel box [0..ce+tol] x [0..ce+tol] must contain no vertex
// outside the line (dx + dy < ce - tol), must expose at least RVC_MIN_BEVEL_VERTS distinct
// quantized XY positions on the line and both bevel endpoints; and every vertex in the
// inner corner region (dx, dy <= ce, dx + dy <= 1.3*ce) must stay within tol of the line,
// which rejects an interior arc such as a rounded fillet.
rvc_chamfer_corner_stats :: proc(
	m: ^mesh.Tri_Mesh,
	nv: int,
	cx, cy, sx, sy, ce, tol: f64,
) -> Rvc_Chamfer_Stats {
	stats := Rvc_Chamfer_Stats{}
	if !(ce > 0) || !(tol > 0) || !rvx_finite(ce) || !rvx_finite(tol) {
		return stats
	}
	box := ce + tol
	inv_sqrt2 := 1.0 / math.sqrt(2.0)
	// Track up to RVC_MIN_BEVEL_VERTS distinct quantized XY positions on the bevel so
	// extruded vertical edges (repeated at z=0 and z=h) never fake an endpoint pair.
	seen_xy: [RVC_MIN_BEVEL_VERTS][2]f64
	seen_n := 0
	xy_eps := max(1e-6, tol * 0.25)
	xy_eps2 := xy_eps * xy_eps
	for i in 0 ..< nv {
		x := f64(m.vx[i])
		y := f64(m.vy[i])
		dx := (x - cx) * sx
		dy := (y - cy) * sy
		// Inward quadrant only: an outward vertex belongs to no corner of this plate.
		if !(dx >= 0) || !(dy >= 0) {
			continue
		}
		diag := dx + dy
		res := math.abs(diag - ce) * inv_sqrt2
		if dx <= box && dy <= box {
			// Protruding material outside the bevel line falsifies the setback.
			if diag < ce - tol {
				stats.outside += 1
			}
			if res <= tol {
				stats.max_res = max(stats.max_res, res)
				if seen_n < RVC_MIN_BEVEL_VERTS {
					dup := false
					for k in 0 ..< seen_n {
						ex := dx - seen_xy[k][0]
						ey := dy - seen_xy[k][1]
						if ex * ex + ey * ey <= xy_eps2 {
							dup = true
							break
						}
					}
					if !dup {
						seen_xy[seen_n] = {dx, dy}
						seen_n += 1
					}
				}
			}
			if dy <= tol && math.abs(dx - ce) <= tol {
				stats.has_x_end = true
			}
			if dx <= tol && math.abs(dy - ce) <= tol {
				stats.has_y_end = true
			}
		}
		// A straight 45-degree bevel carries no material between its two endpoints off the
		// line: a rounded fillet's arc vertices sag off dx + dy = ce (and its tangent points
		// at (0, r) / (r, 0) miss the bevel endpoints above).
		if dx <= ce && dy <= ce && diag <= ce + 0.3 * ce && res > tol {
			stats.outside += 1
		}
	}
	stats.distinct_xy = seen_n
	return stats
}

// detect_vertical_corner_chamfer recovers the plan-view 45-degree corner chamfer setback of
// a prismatic mesh. It is exact (see the file header), deterministic, and allocates nothing.
// `detected == false` on a sharp rectangle, a rounded plate, a flat sheet, a non-finite or
// empty mesh, or any mesh whose four corners do not share one setback within tol.
detect_vertical_corner_chamfer :: proc(m: ^mesh.Tri_Mesh, tol := RVX_DEFAULT_TOL_MM) -> Corner_Chamfer_Result {
	result := Corner_Chamfer_Result{}
	if m == nil {
		return result
	}
	nv := len(m.vx)
	if nv == 0 || len(m.vy) != nv || len(m.vz) != nv {
		return result
	}
	if !rvx_finite(tol) || !(tol > RVX_MIN_TOL_MM) {
		return result
	}

	// Bounds come straight from the mesh (never mutated) and must be finite on every axis.
	lo_x := f64(m.bounds_min[0])
	lo_y := f64(m.bounds_min[1])
	lo_z := f64(m.bounds_min[2])
	hi_x := f64(m.bounds_max[0])
	hi_y := f64(m.bounds_max[1])
	hi_z := f64(m.bounds_max[2])
	if !rvx_finite(lo_x) || !rvx_finite(lo_y) || !rvx_finite(lo_z) {
		return result
	}
	if !rvx_finite(hi_x) || !rvx_finite(hi_y) || !rvx_finite(hi_z) {
		return result
	}
	w := hi_x - lo_x
	d := hi_y - lo_y
	h := hi_z - lo_z
	// A flat sheet has no height and therefore no vertical corner bevel walls.
	if !(w > 0) || !(d > 0) || !(h > 0) {
		return result
	}

	// A plan-view corner fillet is a quarter arc, not a 45-degree bevel: let the radius
	// detector claim it first so rounded plates never read as chamfers.
	if detect_vertical_corner_radius(m, tol).detected {
		return result
	}

	short := min(w, d)
	if !(short > 0) || !rvx_finite(short) {
		return result
	}
	lim := short * RVX_CORNER_REGION_FRAC
	if !(lim > 0) || !rvx_finite(lim) {
		return result
	}

	corner_x := [4]f64{lo_x, hi_x, hi_x, lo_x}
	corner_y := [4]f64{lo_y, lo_y, hi_y, hi_y}
	corner_sx := [4]f64{1, -1, -1, 1}
	corner_sy := [4]f64{1, 1, -1, -1}

	// Minimum inward diagonal sum per corner: along a 45-degree bevel dx + dy is constant
	// and equals the corner chamfer setback.
	c_est := [4]f64{0, 0, 0, 0}
	c_seen := [4]bool{false, false, false, false}
	for i in 0 ..< nv {
		x := f64(m.vx[i])
		y := f64(m.vy[i])
		if !rvx_finite(x) || !rvx_finite(y) {
			continue
		}
		for c in 0 ..< 4 {
			dx := (x - corner_x[c]) * corner_sx[c]
			dy := (y - corner_y[c]) * corner_sy[c]
			if !(dx >= 0) || !(dy >= 0) {
				continue
			}
			if !(dx <= lim) || !(dy <= lim) {
				continue
			}
			diag := dx + dy
			if !c_seen[c] || diag < c_est[c] {
				c_est[c] = diag
			}
			c_seen[c] = true
		}
	}

	max_c := short * RVX_MAX_RADIUS_FRAC
	matched := 0
	sum := 0.0
	max_res := 0.0
	for c in 0 ..< 4 {
		if !c_seen[c] {
			continue
		}
		ce := c_est[c]
		if !rvx_finite(ce) || !(ce > max(tol, 1e-4)) || !(ce < max_c) {
			continue
		}
		stats := rvc_chamfer_corner_stats(m, nv, corner_x[c], corner_y[c], corner_sx[c], corner_sy[c], ce, tol)
		if !stats.has_x_end || !stats.has_y_end || stats.distinct_xy < RVC_MIN_BEVEL_VERTS || stats.outside > 0 {
			continue
		}
		matched += 1
		sum += ce
		max_res = max(max_res, stats.max_res)
	}
	if matched < 4 {
		return result
	}

	mean_c := sum / 4.0
	if !(mean_c > tol) || !rvx_finite(mean_c) {
		return result
	}
	agree := max(tol, RVX_CORNER_AGREE_REL * mean_c)
	for c in 0 ..< 4 {
		if math.abs(c_est[c] - mean_c) > agree {
			return result
		}
	}

	result.detected = true
	result.chamfer_mm = mean_c
	result.max_residual_mm = max_res
	result.corners_matched = matched
	return result
}
