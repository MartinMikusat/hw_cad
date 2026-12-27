package mesh

import "core:math"

// Role: Exact 3D mass properties (volume, surface area, centroid, unit-density inertia tensor about the
//       centroid) for closed triangle meshes, plus engineering material mass/cost estimation.
// Wiring: Depends on Tri_Mesh only; consumed by DFM checks, CLI reports and MCP mass-property tools.
//
// Numerics: every triangle contributes one signed tetrahedron (apex at a reference point near the part,
// e.g. `bounds_min`) so that vertices far from the world origin (10 m fixtures) lose no precision to
// catastrophic cancellation. Second moments are accumulated about that reference point and then shifted
// to the exact centroid with the parallel-axis theorem.

// Engineering material presets with nominal density (g/cm^3) and stock cost (USD per kg).
Material_Preset :: enum u8 {
	PLA,
	PETG,
	ABS,
	PA12,
	Al6061,
	Steel_304,
	Brass,
	Ti6Al4V,
}

Material_Info :: struct {
	name:            string,
	density_g_cm3:   f64,
	cost_usd_per_kg: f64,
}

// Nominal datasheet values; kept as configurable data, never scattered magic constants in hot loops.
material_info :: proc(preset: Material_Preset) -> Material_Info {
	switch preset {
	case .PLA:
		return Material_Info{name = "PLA", density_g_cm3 = 1.24, cost_usd_per_kg = 22.0}
	case .PETG:
		return Material_Info{name = "PETG", density_g_cm3 = 1.27, cost_usd_per_kg = 25.0}
	case .ABS:
		return Material_Info{name = "ABS", density_g_cm3 = 1.05, cost_usd_per_kg = 24.0}
	case .PA12:
		return Material_Info{name = "PA12", density_g_cm3 = 1.01, cost_usd_per_kg = 80.0}
	case .Al6061:
		return Material_Info{name = "Al6061", density_g_cm3 = 2.70, cost_usd_per_kg = 6.0}
	case .Steel_304:
		return Material_Info{name = "Steel_304", density_g_cm3 = 8.00, cost_usd_per_kg = 5.0}
	case .Brass:
		return Material_Info{name = "Brass", density_g_cm3 = 8.50, cost_usd_per_kg = 11.0}
	case .Ti6Al4V:
		return Material_Info{name = "Ti6Al4V", density_g_cm3 = 4.43, cost_usd_per_kg = 65.0}
	}
	return Material_Info{name = "unknown", density_g_cm3 = 0.0, cost_usd_per_kg = 0.0}
}

Mass_Properties :: struct {
	volume_mm3:      f64,
	surface_area_mm2: f64,
	centroid_mm:     [3]f64,
	// Unit-density (rho = 1) inertia tensor about the centroid, in mm^5:
	// [0][0] = Ixx, [1][1] = Iyy, [2][2] = Izz, off-diagonal = -integral(x_i * x_j dV).
	inertia_com: [3][3]f64,
	valid:       bool,
}

Material_Estimate :: struct {
	mass_g:       f64,
	mass_kg:      f64,
	est_cost_usd: f64,
	// Physical inertia tensor scaled by density, in g*mm^2.
	inertia_g_mm2: [3][3]f64,
}

// Exact signed-tetrahedron integration over all triangles.
// Returns valid = false (and all-zero fields) for empty or degenerate (|V| <= 1e-9 mm^3) meshes.
compute_mass_properties :: proc(m: ^Tri_Mesh) -> Mass_Properties {
	res: Mass_Properties
	tc := len(m.idx) / 3
	vc := min(len(m.vx), min(len(m.vy), len(m.vz)))
	if tc == 0 || vc == 0 {
		return res
	}

	// Reference point near the geometry: shifting the tetrahedron apex here avoids precision loss.
	ref := [3]f64{f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}

	vol: f64 = 0
	area_sum: f64 = 0
	// First moments (integral x_i dV) and second moments (integral x_i x_j dV) about `ref`.
	m1 := [3]f64{}
	m2 := [3][3]f64{}

	for t in 0 ..< tc {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		if int(i0) >= vc || int(i1) >= vc || int(i2) >= vc {
			continue
		}

		v := [3][3]f64{
			{f64(m.vx[i0]) - ref[0], f64(m.vy[i0]) - ref[1], f64(m.vz[i0]) - ref[2]},
			{f64(m.vx[i1]) - ref[0], f64(m.vy[i1]) - ref[1], f64(m.vz[i1]) - ref[2]},
			{f64(m.vx[i2]) - ref[0], f64(m.vy[i2]) - ref[1], f64(m.vz[i2]) - ref[2]},
		}

		// Exact triangle area from the shifted edges (independent of stored caches).
		e1x, e1y, e1z := v[1][0] - v[0][0], v[1][1] - v[0][1], v[1][2] - v[0][2]
		e2x, e2y, e2z := v[2][0] - v[0][0], v[2][1] - v[0][1], v[2][2] - v[0][2]
		crx := e1y * e2z - e1z * e2y
		cry := e1z * e2x - e1x * e2z
		crz := e1x * e2y - e1y * e2x
		area_sum += 0.5 * math.sqrt(crx * crx + cry * cry + crz * crz)

		// 6 * signed tetrahedron volume (scalar triple product, apex at `ref`).
		det :=
			v[0][0] * (v[1][1] * v[2][2] - v[1][2] * v[2][1]) -
			v[0][1] * (v[1][0] * v[2][2] - v[1][2] * v[2][0]) +
			v[0][2] * (v[1][0] * v[2][1] - v[1][1] * v[2][0])
		if det == 0 {
			continue
		}

		vol += det / 6.0

		// integral(x_i dV) = det/24 * sum of the three non-apex vertex coordinates.
		for i in 0 ..< 3 {
			m1[i] += det * (v[0][i] + v[1][i] + v[2][i]) / 24.0
		}

		// Exact tetrahedral second moments:
		// integral(x_i x_j dV) = det/120 * sum_{k,l} (1 + delta_kl) * v_k[i] * v_l[j]
		// Diagonal terms double (k == l), off-diagonal terms appear twice (k != l).
		for i in 0 ..< 3 {
			for j in 0 ..< 3 {
				s: f64 = 0
				for k in 0 ..< 3 {
					for l in 0 ..< 3 {
						w: f64 = 2.0 if k == l else 1.0
						s += w * v[k][i] * v[l][j]
					}
				}
				m2[i][j] += det * s / 120.0
			}
		}
	}

	// Inward-wound meshes integrate to negative volume: flip everything so volume and Ixx..Izz stay positive.
	if vol < 0 {
		vol = -vol
		for i in 0 ..< 3 {
			m1[i] = -m1[i]
		}
		for i in 0 ..< 3 {
			for j in 0 ..< 3 {
				m2[i][j] = -m2[i][j]
			}
		}
	}

	if vol <= 1e-9 {
		return res
	}

	// Centroid in local (reference-relative) and world coordinates.
	c := [3]f64{m1[0] / vol, m1[1] / vol, m1[2] / vol}

	// Parallel-axis shift of the second moments from `ref` to the exact centroid:
	// integral((x_i - c_i)(x_j - c_j) dV) = integral(x_i x_j dV) - V * c_i * c_j.
	q := m2
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			q[i][j] -= vol * c[i] * c[j]
		}
	}

	res.volume_mm3 = vol
	res.surface_area_mm2 = area_sum
	res.centroid_mm = [3]f64{c[0] + ref[0], c[1] + ref[1], c[2] + ref[2]}
	res.inertia_com = [3][3]f64{
		{q[1][1] + q[2][2], -q[0][1], -q[0][2]},
		{-q[1][0], q[0][0] + q[2][2], -q[1][2]},
		{-q[2][0], -q[2][1], q[0][0] + q[1][1]},
	}
	res.valid = true
	return res
}

// Mass, stock cost and physical inertia for a material preset.
// Returns all zeros when `mp` is not valid.
estimate_material :: proc(mp: Mass_Properties, preset: Material_Preset) -> Material_Estimate {
	res: Material_Estimate
	if !mp.valid {
		return res
	}
	info := material_info(preset)
	if info.density_g_cm3 <= 0 {
		return res
	}

	// mm^3 -> cm^3 is /1000; density is g/cm^3, so g/mm^3 is density/1000.
	rho_g_mm3 := info.density_g_cm3 * 0.001
	res.mass_g = mp.volume_mm3 * rho_g_mm3
	res.mass_kg = res.mass_g * 0.001
	res.est_cost_usd = res.mass_kg * info.cost_usd_per_kg
	// Unit-density inertia (mm^5) * g/mm^3 -> g*mm^2.
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			res.inertia_g_mm2[i][j] = mp.inertia_com[i][j] * rho_g_mm3
		}
	}
	return res
}
