package brep

import "core:math"
import "hwcad:mesh"

// Role: Vertical corner-fillet radius detector for reverse engineering. Reads only the
//       XY/Z bounds and vertices of a prismatic mesh and recovers the plan-view corner
//       radius R of a rounded mounting plate (e.g. a NEMA-17 42.3 x 42.3 x 5 plate with
//       R = 3 mm), which the box + cylinder reverse path cannot express: a sharp box
//       misses the rounded corner by 3 * (sqrt(2) - 1) = 1.24 mm of Hausdorff error.
// Wiring: Reads mesh.Tri_Mesh only (no feature/derived arrays are trusted, so it works on
//         a freshly imported STL). `detect_vertical_corner_radius` is pure and allocates
//         nothing; `reverse_build_rounded_plate_profile` returns a caller-owned CCW loop
//         for wiring into eval_doc / reverse_hwcad. The caller keeps ownership of `m`.
//
// The estimate is exact, not fitted: walk inward from each corner along the diagonal
// (sx, sy) / sqrt(2). On a sharp rectangle the corner vertex sits at projection 0, while
// on a corner rounded with radius R no vertex comes closer to the corner than the arc apex
// at R * (1 - 1/sqrt(2)) per axis, i.e. projection R * (sqrt(2) - 1). Hence
//
//     R_est = d_min / (sqrt(2) - 1)
//
// with d_min the minimum inward diagonal projection over every vertex of the corner
// quadrant. A full circle is the one degenerate prism: there W = H = 2R makes R_est = W/2,
// which RVX_MAX_RADIUS_FRAC rejects, so a bore or a round boss never reads as a fillet.

// Default vertex-to-arc tolerance: a 24-segment quarter arc of a 3 mm fillet sags only
// 0.0064 mm, and an f32 vertex store rounds at < 1e-3 mm, so 0.15 mm only ever admits
// real geometry.
RVX_DEFAULT_TOL_MM :: f64(0.15)

// A caller tolerance at or below this is meaningless (it would match every vertex).
RVX_MIN_TOL_MM :: f64(1.0e-6)

// A corner quadrant is the square of this fraction of the short side around each corner:
// half the plate minus a margin, so opposite corner regions can never overlap.
RVX_CORNER_REGION_FRAC :: f64(0.49)

// Corner radii above this fraction of the short side are rejected: it is exactly the
// test that keeps a full circular prism (R_est = 0.5 * short side) out.
RVX_MAX_RADIUS_FRAC :: f64(0.49)

// The four per-corner estimates must agree within max(tol, this relative band); a real
// prism shares one radius, so only a mis-detection spreads them.
RVX_CORNER_AGREE_REL :: f64(0.08)

// A quarter arc carrying fewer than three vertices is not a measurable arc.
RVX_MIN_ARC_VERTS :: 3

// Side walls are "vertical" when the XY part of their normal is at most this fraction of
// the full normal length (|nz| below ~0.99 through this tangent-free ratio form):
// |n_xy| / |n| <= sin(17 deg) keeps every side facet of an extruded profile in, while a
// cap facet (|n_xy| = 0, |nz| = 1) is out.
RVX_VERTICAL_SLOPE :: f64(0.3)

// Profile helpers: an omitted segment count means a smooth quarter arc, and the count is
// clamped so a caller can neither collapse an arc to a chord nor blow up the loop.
RVX_PROFILE_DEFAULT_SEGS :: 24
RVX_PROFILE_MAX_SEGS :: 512

// Result of a successful (or refused) corner-radius detection. `detected == false` always
// means every other field is zero, so a caller can branch on `detected` alone.
Corner_Fillet_Result :: struct {
	detected:        bool,
	radius_mm:       f64, // mean plan-view corner radius of the four corners
	max_residual_mm: f64, // worst vertex distance to the fitted quarter arc
	corners_matched: int, // corners that passed every check (4 on success)
}

// Per-corner arc statistics: how many vertices sit on the fitted quarter arc, how many
// distinct XY positions form that arc, and how many sit strictly outside it (protruding
// corner material that falsifies the radius). Also tracks the diagonal span `dx + dy`
// across matched arc vertices so a flat chamfer (constant `dx + dy`) is rejected.
Rvx_Arc_Stats :: struct {
	matched:     int,
	distinct_xy: int,
	outside:     int,
	max_res:     f64,
	diag_min:    f64,
	diag_max:    f64,
}

rvx_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// rvx_corner_arc_stats measures one corner against the quarter arc centered at
// (cx + sx * radius, cy + sy * radius). Only vertices inside the arc's own bounding box
// are considered: the straight tangent flats of the plate run out of that box immediately,
// so they cannot be mistaken for material outside the fillet.
rvx_corner_arc_stats :: proc(
	m: ^mesh.Tri_Mesh,
	nv: int,
	cx, cy, sx, sy, radius, tol: f64,
) -> Rvx_Arc_Stats {
	stats := Rvx_Arc_Stats{}
	if !(radius > 0) || !(tol > 0) || !rvx_finite(radius) {
		return stats
	}
	box := radius + tol
	// Track up to RVX_MIN_ARC_VERTS distinct quantized XY positions on the arc so
	// extruded vertical edges (repeated at z=0 and z=h) never fake a 3-point arc.
	seen_xy: [RVX_MIN_ARC_VERTS][2]f64
	seen_n := 0
	xy_eps := max(1e-6, tol * 0.25)
	xy_eps2 := xy_eps * xy_eps
	for i in 0 ..< nv {
		dx := (f64(m.vx[i]) - cx) * sx
		dy := (f64(m.vy[i]) - cy) * sy
		// Inward quadrant only: an outward vertex belongs to no corner of this plate.
		if !(dx >= 0) || !(dy >= 0) {
			continue
		}
		if !(dx <= box) || !(dy <= box) {
			continue
		}
		// Only vertices inside the corner wedge (between corner and tangent chord)
		// can falsify a fillet; deeper plate interior points belong to bores/bosses.
		ax := dx - radius
		ay := dy - radius
		dist := math.sqrt(ax * ax + ay * ay)
		res := math.abs(dist - radius)
		if res <= tol {
			diag := dx + dy
			if stats.matched == 0 {
				stats.diag_min = diag
				stats.diag_max = diag
			} else {
				stats.diag_min = min(stats.diag_min, diag)
				stats.diag_max = max(stats.diag_max, diag)
			}
			stats.matched += 1
			stats.max_res = max(stats.max_res, res)
			if seen_n < RVX_MIN_ARC_VERTS {
				dup := false
				for k in 0 ..< seen_n {
					ex := dx - seen_xy[k][0]
					ey := dy - seen_xy[k][1]
					if ex*ex + ey*ey <= xy_eps2 {
						dup = true
						break
					}
				}
				if !dup {
					seen_xy[seen_n] = {dx, dy}
					seen_n += 1
				}
			}
		} else if dist > radius + tol && dx <= radius && dy <= radius {
			// Only outside the circular arc in the outer corner quadrant (protruding
			// corner material); deeper interior vertices may belong to bolt holes.
			stats.outside += 1
		}
	}
	stats.distinct_xy = seen_n
	return stats
}

// rvx_corner_wall_hits reports, per corner, whether the mesh has at least one vertical
// (near-|nz| = 0) triangle with a vertex in that corner quadrant. A plan-view fillet only
// exists as an extruded side wall, so this keeps a flat sheet or a chamfered cap from
// reading as a vertical corner radius. Normals are recomputed from the triangle corners
// because the cached mesh.nz array may be absent on an imported mesh.
rvx_corner_wall_hits :: proc(
	m: ^mesh.Tri_Mesh,
	nv: int,
	corner_x, corner_y, corner_sx, corner_sy: [4]f64,
	lim: f64,
) -> [4]bool {
	hits := [4]bool{false, false, false, false}
	if !(lim > 0) || !(nv > 0) {
		return hits
	}
	tc := min(m.tri_count, len(m.idx) / 3)
	if tc <= 0 {
		return hits
	}
	limit_nv := u32(nv)
	for t in 0 ..< tc {
		i0 := m.idx[3 * t + 0]
		i1 := m.idx[3 * t + 1]
		i2 := m.idx[3 * t + 2]
		if i0 >= limit_nv || i1 >= limit_nv || i2 >= limit_nv {
			continue
		}
		p0 := [3]f64{f64(m.vx[i0]), f64(m.vy[i0]), f64(m.vz[i0])}
		p1 := [3]f64{f64(m.vx[i1]), f64(m.vy[i1]), f64(m.vz[i1])}
		p2 := [3]f64{f64(m.vx[i2]), f64(m.vy[i2]), f64(m.vz[i2])}
		u := [3]f64{p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]}
		w := [3]f64{p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]}
		gx := u[1] * w[2] - u[2] * w[1]
		gy := u[2] * w[0] - u[0] * w[2]
		gz := u[0] * w[1] - u[1] * w[0]
		flat := math.sqrt(gx * gx + gy * gy)
		total := math.sqrt(flat * flat + gz * gz)
		if !(total > 0) || !rvx_finite(total) {
			continue
		}
		// Keep near-vertical side facets (|nz| / |n| <= RVX_VERTICAL_SLOPE); reject horizontal caps.
		if math.abs(gz) > RVX_VERTICAL_SLOPE * total {
			continue
		}
		verts := [3][3]f64{p0, p1, p2}
		for v in verts {
			for c in 0 ..< 4 {
				if hits[c] {
					continue
				}
				dx := (v[0] - corner_x[c]) * corner_sx[c]
				dy := (v[1] - corner_y[c]) * corner_sy[c]
				if !(dx >= 0) || !(dy >= 0) {
					continue
				}
				if !(dx < lim) || !(dy < lim) {
					continue
				}
				hits[c] = true
			}
		}
		if hits[0] && hits[1] && hits[2] && hits[3] {
			break
		}
	}
	return hits
}

// detect_vertical_corner_radius recovers the plan-view corner fillet radius of a
// prismatic mesh. It is exact (see the file header), deterministic, and allocates nothing.
// `detected == false` on a sharp rectangle, a flat sheet, a round prism, or any mesh whose
// four corners do not share one radius within tol_mm.
detect_vertical_corner_radius :: proc(m: ^mesh.Tri_Mesh, tol_mm := RVX_DEFAULT_TOL_MM) -> Corner_Fillet_Result {
	result := Corner_Fillet_Result{}
	if m == nil {
		return result
	}
	if m.tri_count <= 0 {
		return result
	}
	nv := min(len(m.vx), min(len(m.vy), len(m.vz)))
	if nv < 3 {
		return result
	}
	tol := tol_mm
	if !rvx_finite(tol) || !(tol > RVX_MIN_TOL_MM) {
		tol = RVX_DEFAULT_TOL_MM
	}

	// Exact XY/Z bounds straight from the vertices: cached bounds may be stale or absent on
	// an imported mesh, and a non-finite vertex would silently poison every comparison.
	lo := [3]f64{f64(m.vx[0]), f64(m.vy[0]), f64(m.vz[0])}
	hi := lo
	for k in 0 ..< 3 {
		if !rvx_finite(lo[k]) {
			return result
		}
	}
	for i in 1 ..< nv {
		v := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
		for k in 0 ..< 3 {
			if !rvx_finite(v[k]) {
				return result
			}
			lo[k] = min(lo[k], v[k])
			hi[k] = max(hi[k], v[k])
		}
	}
	ext_w := hi[0] - lo[0]
	ext_d := hi[1] - lo[1]
	ext_h := hi[2] - lo[2]
	// A flat sheet has no height and therefore no vertical corner walls.
	if !(ext_w > 0) || !(ext_d > 0) || !(ext_h > 0) {
		return result
	}

	short := min(ext_w, ext_d)
	lim := RVX_CORNER_REGION_FRAC * short
	if !(lim > 0) || !rvx_finite(lim) {
		return result
	}

	sqrt2 := math.sqrt(2.0)
	inv_diag := 1.0 / sqrt2
	sq2m1 := sqrt2 - 1.0
	if !(sq2m1 > 0) {
		return result
	}

	corner_x := [4]f64{lo[0], hi[0], hi[0], lo[0]}
	corner_y := [4]f64{lo[1], lo[1], hi[1], hi[1]}
	corner_sx := [4]f64{1, -1, -1, 1}
	corner_sy := [4]f64{1, 1, -1, -1}

	// Minimum inward diagonal projection per corner. A settled 0 (the sharp corner vertex
	// itself) can never improve, so that corner stops being scanned.
	d_min := [4]f64{0, 0, 0, 0}
	d_seen := [4]bool{false, false, false, false}
	for i in 0 ..< nv {
		x := f64(m.vx[i])
		y := f64(m.vy[i])
		for c in 0 ..< 4 {
			if d_seen[c] && !(d_min[c] > 0) {
				continue
			}
			dx := (x - corner_x[c]) * corner_sx[c]
			dy := (y - corner_y[c]) * corner_sy[c]
			if !(dx >= 0) || !(dy >= 0) {
				continue
			}
			if !(dx < lim) || !(dy < lim) {
				continue
			}
			p := (dx + dy) * inv_diag
			if !d_seen[c] {
				d_seen[c] = true
				d_min[c] = p
				continue
			}
			d_min[c] = min(d_min[c], p)
		}
	}

	max_radius := RVX_MAX_RADIUS_FRAC * short
	r_est := [4]f64{0, 0, 0, 0}
	r_ok := [4]bool{false, false, false, false}
	for c in 0 ..< 4 {
		if !d_seen[c] {
			continue
		}
		r := d_min[c] / sq2m1
		if !rvx_finite(r) {
			continue
		}
		// Sharp corners (r ~ 0) and round prisms (r = short / 2) both land outside this band.
		if !(r > tol) || !(r < max_radius) {
			continue
		}
		stats := rvx_corner_arc_stats(m, nv, corner_x[c], corner_y[c], corner_sx[c], corner_sy[c], r, tol)
		// A true quarter arc spans (sqrt(2)-1)*R = 0.414*R along the diagonal; a flat chamfer spans 0.
		if stats.distinct_xy < RVX_MIN_ARC_VERTS || stats.outside > 0 || (stats.diag_max - stats.diag_min) <= 0.1*r {
			continue
		}
		r_est[c] = r
		r_ok[c] = true
	}

	matched := 0
	sum := 0.0
	for c in 0 ..< 4 {
		if !r_ok[c] {
			continue
		}
		matched += 1
		sum += r_est[c]
	}
	if matched < 4 {
		return result
	}
	mean := sum / 4.0
	if !(mean > tol) || !rvx_finite(mean) {
		return result
	}
	agree := max(tol, RVX_CORNER_AGREE_REL * mean)
	for c in 0 ..< 4 {
		if math.abs(r_est[c] - mean) > agree {
			return result
		}
	}

	// Second pass: every corner must still hold its arc under the averaged radius, so a
	// corner cannot pass on its own estimate and then disagree with the reported one.
	max_residual := 0.0
	for c in 0 ..< 4 {
		stats := rvx_corner_arc_stats(m, nv, corner_x[c], corner_y[c], corner_sx[c], corner_sy[c], mean, tol)
		if stats.distinct_xy < RVX_MIN_ARC_VERTS || stats.outside > 0 || (stats.diag_max - stats.diag_min) <= 0.1*mean {
			return result
		}
		max_residual = max(max_residual, stats.max_res)
	}

	// The fillet must be an extruded (vertical) wall at all four corners.
	wall_hits := rvx_corner_wall_hits(m, nv, corner_x, corner_y, corner_sx, corner_sy, lim)
	for c in 0 ..< 4 {
		if !wall_hits[c] {
			return result
		}
	}

	result.detected = true
	result.radius_mm = mean
	result.max_residual_mm = max_residual
	result.corners_matched = matched
	return result
}

// reverse_build_rounded_plate_profile returns the counter-clockwise, implicitly closed
// plan-view loop of a plate spanning [0, w] x [0, h] with corner radius `corner_r`: four
// quarter arcs of `segs` segments each, joined by straight tangent flats, so the loop
// touches exactly x = 0, x = w, y = 0 and y = h. A non-positive radius gives the sharp
// four-corner rectangle; a radius above half the short side is clamped to it (stadium).
// The loop is owned by `allocator` (free with `delete(loop, allocator)`); invalid
// dimensions return nil.
reverse_build_rounded_plate_profile :: proc(
	w, h, corner_r: f64,
	segs := RVX_PROFILE_DEFAULT_SEGS,
	allocator := context.allocator,
) -> [][2]f64 {
	if !rvx_finite(w) || !rvx_finite(h) || !rvx_finite(corner_r) {
		return nil
	}
	if !(w > 0) || !(h > 0) {
		return nil
	}
	requested := segs if segs > 0 else RVX_PROFILE_DEFAULT_SEGS
	n := clamp(requested, 1, RVX_PROFILE_MAX_SEGS)
	r := corner_r
	if r < 0 {
		r = 0
	}
	limit := min(w, h) * 0.5
	if r > limit {
		r = limit
	}
	if r <= 1e-6 * min(w, h) {
		rect := make([][2]f64, 4, allocator)
		if rect == nil {
			return nil
		}
		rect[0] = [2]f64{0, 0}
		rect[1] = [2]f64{w, 0}
		rect[2] = [2]f64{w, h}
		rect[3] = [2]f64{0, h}
		return rect
	}

	at_stadium := r == limit
	pts_per_corner := n if at_stadium else n + 1
	loop := make([][2]f64, 4 * pts_per_corner, allocator)
	if loop == nil {
		return nil
	}
	// Corner arc centers in CCW order, starting at the south-east corner.
	centers := [4][2]f64{{w - r, r}, {w - r, h - r}, {r, h - r}, {r, r}}
	step := (math.PI * 0.5) / f64(n)
	idx := 0
	for c, k in centers {
		// The south-east arc starts at -90 degrees; each further corner adds 90.
		base := -math.PI * 0.5 + f64(k) * math.PI * 0.5
		for j in 0 ..< pts_per_corner {
			theta := base + step * f64(j)
			loop[idx] = [2]f64{c[0] + r * math.cos(theta), c[1] + r * math.sin(theta)}
			idx += 1
		}
	}
	return loop
}
