package mesh

import "core:math"

// Role: Symmetric 3x3 Jacobi PCA Oriented Bounding Box (OBB) and 6-axis FDM auto-orientation scorer.
// Wiring: Consumes Tri_Mesh SoA arrays directly; zero external deps, zero heap churn.

OBB :: struct {
	center:   [3]f64,
	axes:     [3][3]f64, // Orthonormal principal axes (rows = axis 0, 1, 2)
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

@(private = "file")
orient_dot3 :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

// Symmetric 3x3 Jacobi eigendecomposition returning eigenvalues and orthonormal eigenvectors (columns of v).
orient_jacobi_3x3 :: proc(a_in: [3][3]f64) -> (evals: [3]f64, evecs: [3][3]f64) {
	a := a_in
	evecs = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
	for _ in 0 ..< 32 {
		// Find largest off-diagonal element.
		p, q := 0, 1
		max_off := math.abs(a[0][1])
		if math.abs(a[0][2]) > max_off { p, q = 0, 2; max_off = math.abs(a[0][2]) }
		if math.abs(a[1][2]) > max_off { p, q = 1, 2; max_off = math.abs(a[1][2]) }
		if max_off < 1e-14 { break }

		app, aqq, apq := a[p][p], a[q][q], a[p][q]
		tau := (aqq - app) / (2.0 * apq)
		t := 1.0 / (math.abs(tau) + math.sqrt(1.0 + tau * tau))
		if tau < 0 { t = -t }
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
mesh_compute_obb :: proc(m: ^Tri_Mesh) -> (obb: OBB, ok: bool) {
	if m == nil || m.tri_count <= 0 || len(m.vx) == 0 {
		return {}, false
	}
	mean: [3]f64
	total_w := 0.0
	for t in 0 ..< m.tri_count {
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

	// Exact Gottschalk OBBTree continuous triangle-surface covariance:
	// invariant to diagonal face triangulation so boxes recover exact principal axes.
	cov: [3][3]f64
	for t in 0 ..< m.tri_count {
		w := f64(m.tri_area[t])
		if !(w > 0) { continue }
		i0, i1, i2 := m.idx[t * 3], m.idx[t * 3 + 1], m.idx[t * 3 + 2]
		a := [3]f64{f64(m.vx[i0]) - mean[0], f64(m.vy[i0]) - mean[1], f64(m.vz[i0]) - mean[2]}
		b := [3]f64{f64(m.vx[i1]) - mean[0], f64(m.vy[i1]) - mean[1], f64(m.vz[i1]) - mean[2]}
		c := [3]f64{f64(m.vx[i2]) - mean[0], f64(m.vy[i2]) - mean[1], f64(m.vz[i2]) - mean[2]}
		mc := (a + b + c) / 3.0
		k := w / 12.0
		for i in 0 ..< 3 {
			for j in 0 ..< 3 {
				cov[i][j] += k * (9.0 * mc[i] * mc[j] + a[i] * a[j] + b[i] * b[j] + c[i] * c[j])
			}
		}
	}
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			cov[i][j] /= total_w
		}
	}

	_, evecs := orient_jacobi_3x3(cov)
	axes: [3][3]f64
	for i in 0 ..< 3 {
		axes[i] = {evecs[0][i], evecs[1][i], evecs[2][i]}
	}

	lo := [3]f64{math.F64_MAX, math.F64_MAX, math.F64_MAX}
	hi := [3]f64{-math.F64_MAX, -math.F64_MAX, -math.F64_MAX}
	for v in 0 ..< len(m.vx) {
		p := [3]f64{f64(m.vx[v]), f64(m.vy[v]), f64(m.vz[v])}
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
	center: [3]f64
	for i in 0 ..< 3 {
		mid := (lo[i] + hi[i]) * 0.5
		center += axes[i] * mid
	}
	return OBB{
		center   = center,
		axes     = axes,
		half_ext = he,
		volume   = (2.0 * he[0]) * (2.0 * he[1]) * (2.0 * he[2]),
	}, true
}

// Score the 6 canonical axis-aligned build orientations (+Z, -Z, +X, -X, +Y, -Y up)
// for FDM 3D printing: lower score minimizes overhang area and rewards first-layer bed contact.
mesh_suggest_fdm_orientation :: proc(m: ^Tri_Mesh, overhang_deg := 45.0) -> (rep: Orient_Report, ok: bool) {
	if m == nil || m.tri_count <= 0 {
		return {}, false
	}
	names := [6]string{"+Z", "-Z", "+X", "-X", "+Y", "-Y"}
	ups := [6][3]f64{
		{0, 0, 1}, {0, 0, -1},
		{1, 0, 0}, {-1, 0, 0},
		{0, 1, 0}, {0, -1, 0},
	}
	oh_cos := -math.sin(overhang_deg * math.PI / 180.0)
	best_idx := 0
	best_score := math.F64_MAX

	for c_idx in 0 ..< 6 {
		up := ups[c_idx]
		z_min := math.F64_MAX
		z_max := -math.F64_MAX
		for t in 0 ..< m.tri_count {
			z := orient_dot3({f64(m.cx[t]), f64(m.cy[t]), f64(m.cz[t])}, up)
			if z < z_min { z_min = z }
			if z > z_max { z_max = z }
		}
		z_floor := z_min + 0.15
		bed_area := 0.0
		oh_area := 0.0
		for t in 0 ..< m.tri_count {
			area := f64(m.tri_area[t])
			if !(area > 0) { continue }
			n_up := orient_dot3({f64(m.nx[t]), f64(m.ny[t]), f64(m.nz[t])}, up)
			z := orient_dot3({f64(m.cx[t]), f64(m.cy[t]), f64(m.cz[t])}, up)
			if z <= z_floor && n_up < -0.9 {
				bed_area += area
			} else if z > z_floor && n_up < oh_cos {
				oh_area += area
			}
		}
		height := max(z_max - z_min, 0.0)
		// Favor large flat bed contact and minimal overhang area, with small height tie-breaker.
		score := oh_area * 4.0 - bed_area * 1.5 + height * 0.25
		rep.candidates[c_idx] = Orient_Candidate{
			name             = names[c_idx],
			up_dir           = up,
			bed_contact_area = bed_area,
			overhang_area    = oh_area,
			support_height   = height,
			score            = score,
		}
		if score < best_score {
			best_score = score
			best_idx = c_idx
		}
	}
	rep.best_idx = best_idx
	return rep, true
}
