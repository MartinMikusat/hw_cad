package mesh

import "core:math"

// Role: Symmetric 3x3 Jacobi PCA Oriented Bounding Box (OBB) and 6-axis FDM auto-orientation scorer.
// Wiring: Consumes Tri_Mesh SoA arrays directly; zero external deps, zero heap churn.

OBB :: struct {
	center:   [3]f64,
	axes:     [3][3]f64, // Orthonormal principal axes (rows = axis 0, 1, 2), right-handed (det = +1)
	half_ext: [3]f64,    // Half-extents along each principal axis (sorted descending)
	volume:   f64,
}

Orient_Candidate :: struct {
	name:             string,
	up_dir:           [3]f64, // World axis that becomes +Z in this build orientation
	bed_contact_area: f64,
	overhang_area:    f64,
	support_height:   f64,
	score:            f64,    // Lower is better (minimizes overhang, rewards bed contact)
}

Orient_Report :: struct {
	best_idx:   int,
	candidates: [6]Orient_Candidate,
}

// Lower bound of a "flat" down-facing bed contact (predominantly -Z normal).
ORIENT_BED_NORMAL_COS :: -0.9
// Bed slab thickness above the true vertex minimum, in model units.
ORIENT_BED_SLAB :: 0.15

@(private = "file")
orient_dot3 :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
orient_cross3 :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}
}

@(private = "file")
orient_finite :: #force_inline proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
orient_mat3_finite :: #force_inline proc(a: [3][3]f64) -> bool {
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			if !orient_finite(a[i][j]) { return false }
		}
	}
	return true
}

@(private = "file")
orient_vec3_finite :: #force_inline proc(a: [3]f64) -> bool {
	for i in 0 ..< 3 {
		if !orient_finite(a[i]) { return false }
	}
	return true
}

// Symmetric 3x3 Jacobi eigendecomposition returning eigenvalues and orthonormal eigenvectors (columns of v).
// Convergence is scale invariant: the off-diagonal threshold is normalised by the matrix trace magnitude so
// millimetre- and metre-scale covariance inputs converge to the same relative accuracy.
orient_jacobi_3x3 :: proc(a_in: [3][3]f64) -> (evals: [3]f64, evecs: [3][3]f64) {
	a := a_in
	evecs = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
	scale := math.abs(a[0][0]) + math.abs(a[1][1]) + math.abs(a[2][2])
	if !(scale > 0) || !orient_finite(scale) {
		return
	}
	tol := 1e-15 * scale
	for _ in 0 ..< 32 {
		// Find largest off-diagonal element.
		p, q := 0, 1
		max_off := math.abs(a[0][1])
		if math.abs(a[0][2]) > max_off { p, q = 0, 2; max_off = math.abs(a[0][2]) }
		if math.abs(a[1][2]) > max_off { p, q = 1, 2; max_off = math.abs(a[1][2]) }
		if max_off <= tol { break }

		app, aqq, apq := a[p][p], a[q][q], a[p][q]
		tau := (aqq - app) / (2.0 * apq)
		// Never zero a[p][q] without a corresponding rotation: an overflowing/NaN tau
		// would silently destroy the matrix instead of stopping the sweep.
		if !orient_finite(tau) { break }
		t := 1.0 / (math.abs(tau) + math.sqrt(1.0 + tau * tau))
		if tau < 0 { t = -t }
		if !orient_finite(t) { break }
		c := 1.0 / math.sqrt(1.0 + t * t)
		s := t * c

		a[p][p] = app - t * apq
		a[q][q] = aqq + t * apq
		a[p][q] = 0
		a[q][p] = 0
		for r in 0 ..< 3 {
			if r == p || r == q { continue }
			arp, arq := a[r][p], a[r][q]
			a[r][p] = c * arp - s * arq
			a[p][r] = a[r][p]
			a[r][q] = s * arp + c * arq
			a[q][r] = a[r][q]
		}
		for r in 0 ..< 3 {
			vrp, vrq := evecs[r][p], evecs[r][q]
			evecs[r][p] = c * vrp - s * vrq
			evecs[r][q] = s * vrp + c * vrq
		}
	}
	evals = {a[0][0], a[1][1], a[2][2]}
	return
}

// Compute an area-weighted PCA Oriented Bounding Box (OBB) for `m`.
// Returns ok = false for empty, truncated SoA, or non-finite geometry instead of emitting a NaN box.
mesh_compute_obb :: proc(m: ^Tri_Mesh) -> (obb: OBB, ok: bool) {
	if m == nil || m.tri_count <= 0 || len(m.vx) == 0 {
		return {}, false
	}
	nt := m.tri_count
	if len(m.vy) < len(m.vx) || len(m.vz) < len(m.vx) ||
	   len(m.tri_area) < nt || len(m.cx) < nt || len(m.cy) < nt || len(m.cz) < nt ||
	   len(m.idx) < nt * 3 {
		return {}, false
	}

	mean: [3]f64
	total_w := 0.0
	for t in 0 ..< nt {
		w := f64(m.tri_area[t])
		if !(w > 0) { continue }
		mean[0] += f64(m.cx[t]) * w
		mean[1] += f64(m.cy[t]) * w
		mean[2] += f64(m.cz[t]) * w
		total_w += w
	}
	if !(total_w > 0) {
		return {}, false
	}
	mean /= total_w

	// Exact area-weighted triangle-surface second moment (Gottschalk-style continuous integral):
	// invariant to diagonal face triangulation so boxes recover exact principal axes.
	// Only the 6 upper-triangle entries are accumulated; the lower triangle is mirrored once below.
	cov: [3][3]f64
	for t in 0 ..< nt {
		w := f64(m.tri_area[t])
		if !(w > 0) { continue }
		i0, i1, i2 := m.idx[t * 3], m.idx[t * 3 + 1], m.idx[t * 3 + 2]
		a := [3]f64{f64(m.vx[i0]) - mean[0], f64(m.vy[i0]) - mean[1], f64(m.vz[i0]) - mean[2]}
		b := [3]f64{f64(m.vx[i1]) - mean[0], f64(m.vy[i1]) - mean[1], f64(m.vz[i1]) - mean[2]}
		c := [3]f64{f64(m.vx[i2]) - mean[0], f64(m.vy[i2]) - mean[1], f64(m.vz[i2]) - mean[2]}
		mc := (a + b + c) / 3.0
		k := w / 12.0
		cov[0][0] += k * (9.0 * mc[0] * mc[0] + a[0] * a[0] + b[0] * b[0] + c[0] * c[0])
		cov[0][1] += k * (9.0 * mc[0] * mc[1] + a[0] * a[1] + b[0] * b[1] + c[0] * c[1])
		cov[0][2] += k * (9.0 * mc[0] * mc[2] + a[0] * a[2] + b[0] * b[2] + c[0] * c[2])
		cov[1][1] += k * (9.0 * mc[1] * mc[1] + a[1] * a[1] + b[1] * b[1] + c[1] * c[1])
		cov[1][2] += k * (9.0 * mc[1] * mc[2] + a[1] * a[2] + b[1] * b[2] + c[1] * c[2])
		cov[2][2] += k * (9.0 * mc[2] * mc[2] + a[2] * a[2] + b[2] * b[2] + c[2] * c[2])
	}
	cov[1][0] = cov[0][1]
	cov[2][0] = cov[0][2]
	cov[2][1] = cov[1][2]
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			cov[i][j] /= total_w
		}
	}
	if !orient_mat3_finite(cov) {
		return {}, false
	}

	_, evecs := orient_jacobi_3x3(cov)
	if !orient_mat3_finite(evecs) {
		return {}, false
	}
	axes: [3][3]f64
	for i in 0 ..< 3 {
		axes[i] = {evecs[0][i], evecs[1][i], evecs[2][i]}
		if !orient_vec3_finite(axes[i]) {
			return {}, false
		}
	}

	lo := [3]f64{math.F64_MAX, math.F64_MAX, math.F64_MAX}
	hi := [3]f64{-math.F64_MAX, -math.F64_MAX, -math.F64_MAX}
	for v in 0 ..< len(m.vx) {
		p := [3]f64{f64(m.vx[v]), f64(m.vy[v]), f64(m.vz[v])}
		if !orient_vec3_finite(p) {
			return {}, false
		}
		for i in 0 ..< 3 {
			proj := orient_dot3(p, axes[i])
			if proj < lo[i] { lo[i] = proj }
			if proj > hi[i] { hi[i] = proj }
		}
	}

	he: [3]f64
	for i in 0 ..< 3 {
		he[i] = (hi[i] - lo[i]) * 0.5
	}
	// Sort axes by descending half-extent for deterministic canonical output.
	for i in 0 ..< 3 {
		for j in i + 1 ..< 3 {
			if he[j] > he[i] {
				he[i], he[j] = he[j], he[i]
				lo[i], lo[j] = lo[j], lo[i]
				hi[i], hi[j] = hi[j], hi[i]
				axes[i], axes[j] = axes[j], axes[i]
			}
		}
	}
	// Enforce a right-handed basis (det = +1) so downstream consumers can rely on
	// cross(axes[0], axes[1]) == axes[2]; lo/hi are flipped with the axis, keeping
	// half-extents and center identical.
	if orient_dot3(axes[0], orient_cross3(axes[1], axes[2])) < 0 {
		for k in 0 ..< 3 {
			axes[2][k] = -axes[2][k]
		}
		lo[2], hi[2] = -hi[2], -lo[2]
	}

	center: [3]f64
	for i in 0 ..< 3 {
		mid := (lo[i] + hi[i]) * 0.5
		center += axes[i] * mid
	}
	for i in 0 ..< 3 {
		if !orient_finite(he[i]) || !(he[i] >= 0) {
			return {}, false
		}
	}
	volume := (2.0 * he[0]) * (2.0 * he[1]) * (2.0 * he[2])
	if !orient_vec3_finite(center) || !orient_finite(volume) {
		return {}, false
	}
	return OBB{
		center   = center,
		axes     = axes,
		half_ext = he,
		volume   = volume,
	}, true
}

// Score the 6 canonical axis-aligned build orientations (+Z, -Z, +X, -X, +Y, -Y up)
// for FDM 3D printing: lower score minimizes overhang area and rewards first-layer bed contact.
// `overhang_deg` is the steepest self-supporting wall angle measured from the build plate,
// so a face is an overhang when its +up normal component is below -sin(overhang_deg).
mesh_suggest_fdm_orientation :: proc(m: ^Tri_Mesh, overhang_deg := 45.0) -> (rep: Orient_Report, ok: bool) {
	if m == nil || m.tri_count <= 0 {
		return {}, false
	}
	if !orient_finite(overhang_deg) || !(overhang_deg > 0 && overhang_deg < 180) {
		return {}, false
	}
	nt := m.tri_count
	if len(m.tri_area) < nt || len(m.cx) < nt || len(m.cy) < nt || len(m.cz) < nt ||
	   len(m.nx) < nt || len(m.ny) < nt || len(m.nz) < nt {
		return {}, false
	}
	nv := len(m.vx)
	if nv == 0 || len(m.vy) < nv || len(m.vz) < nv {
		return {}, false
	}

	names := [6]string{"+Z", "-Z", "+X", "-X", "+Y", "-Y"}
	ups := [6][3]f64{
		{0, 0, 1}, {0, 0, -1},
		{1, 0, 0}, {-1, 0, 0},
		{0, 1, 0}, {0, -1, 0},
	}
	// Candidate -> (world axis index, sign) so one triangle pass serves all 6 orientations.
	cand_axis := [6]int{2, 2, 0, 0, 1, 1}
	cand_sign := [6]f64{1, -1, 1, -1, 1, -1}
	oh_cos := -math.sin(overhang_deg * math.PI / 180.0)

	// Pass 1: true vertex extents per world axis (triangle centroids understate the real
	// silhouette of coarse or graded meshes).
	vmin := [3]f64{math.F64_MAX, math.F64_MAX, math.F64_MAX}
	vmax := [3]f64{-math.F64_MAX, -math.F64_MAX, -math.F64_MAX}
	for v in 0 ..< nv {
		p := [3]f64{f64(m.vx[v]), f64(m.vy[v]), f64(m.vz[v])}
		if !orient_vec3_finite(p) {
			return {}, false
		}
		for i in 0 ..< 3 {
			if p[i] < vmin[i] { vmin[i] = p[i] }
			if p[i] > vmax[i] { vmax[i] = p[i] }
		}
	}

	z_min, z_max, z_floor, bed_area, oh_area: [6]f64
	for c in 0 ..< 6 {
		ax, sg := cand_axis[c], cand_sign[c]
		if sg > 0 {
			z_min[c] = vmin[ax]
			z_max[c] = vmax[ax]
		} else {
			z_min[c] = -vmax[ax]
			z_max[c] = -vmin[ax]
		}
		z_floor[c] = z_min[c] + ORIENT_BED_SLAB
	}

	// Pass 2: single sweep over the triangle SoA accumulating bed contact and overhang
	// for all 6 candidates at once (the +/- projections share |c| and |n|).
	for t in 0 ..< nt {
		area := f64(m.tri_area[t])
		if !(area > 0) { continue }
		cc := [3]f64{f64(m.cx[t]), f64(m.cy[t]), f64(m.cz[t])}
		nn := [3]f64{f64(m.nx[t]), f64(m.ny[t]), f64(m.nz[t])}
		// A single broken triangle is skipped rather than poisoning every score.
		if !orient_vec3_finite(cc) || !orient_vec3_finite(nn) { continue }
		for c in 0 ..< 6 {
			ax, sg := cand_axis[c], cand_sign[c]
			z := sg * cc[ax]
			n_up := sg * nn[ax]
			// Bed contact and overhang are evaluated independently: a tilted bottom-slab face
			// whose normal lies between the flat threshold and the overhang threshold is still
			// bed contact, never dropped from the score.
			if z <= z_floor[c] && (n_up < oh_cos || n_up < ORIENT_BED_NORMAL_COS) {
				bed_area[c] += area
			}
			if z > z_floor[c] && n_up < oh_cos {
				oh_area[c] += area
			}
		}
	}

	best_idx := -1
	best_score := math.F64_MAX
	have_best := false
	for c in 0 ..< 6 {
		height := max(z_max[c] - z_min[c], 0.0)
		// Favor large flat bed contact and minimal overhang area, with small height tie-breaker.
		score := oh_area[c] * 4.0 - bed_area[c] * 1.5 + height * 0.25
		rep.candidates[c] = Orient_Candidate{
			name             = names[c],
			up_dir           = ups[c],
			bed_contact_area = bed_area[c],
			overhang_area    = oh_area[c],
			support_height   = height,
			score            = score,
		}
		if !orient_finite(score) { continue }
		if !have_best || score < best_score {
			best_score = score
			best_idx = c
			have_best = true
		}
	}
	// Never report candidate 0 as the winner when every score is NaN/invalid.
	if !have_best {
		return rep, false
	}
	rep.best_idx = best_idx
	return rep, true
}
