package mesh

import "core:math"

// Role: Exact 3D mass properties (volume, surface area, centroid, unit-density inertia tensor about the
//       centroid) for closed triangle meshes, plus engineering material mass/cost estimation.
// Wiring: Depends on Tri_Mesh only; consumed by DFM checks, CLI reports and MCP mass-property tools.
//
// Numerics: every triangle contributes one signed tetrahedron (apex at a reference point near the part —
// the first finite triangle vertex, never the caller-provided `bounds_min`) so that vertices far from the
// world origin (10 m fixtures) lose no precision to catastrophic cancellation. Second moments are
// accumulated about that reference point and then shifted to the exact centroid with the parallel-axis
// theorem. Non-finite geometry is rejected instead of poisoning the accumulated moments.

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

// True only for three finite (neither NaN nor +-Inf) coordinates.
@(private)
mp_finite :: #force_inline proc(x, y, z: f64) -> bool {
	if math.is_nan(x) || math.is_nan(y) || math.is_nan(z) {
		return false
	}
	return !math.is_inf(x, 0) && !math.is_inf(y, 0) && !math.is_inf(z, 0)
}

// True when vertex `i` (already bounds-checked against the coordinate arrays) is finite.
@(private)
mp_vertex_finite :: #force_inline proc(m: ^Tri_Mesh, i: u32) -> bool {
	return mp_finite(f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i]))
}

// Folded reciprocals for the tetrahedral moment integrals (no per-triangle division).
@(private)
MP_INV6 :: 1.0 / 6.0
@(private)
MP_INV24 :: 1.0 / 24.0
@(private)
MP_INV120 :: 1.0 / 120.0

// Fetch triangle `t`'s vertex indices, rejecting any reference outside [0, vc).
// `vc` is the minimum vertex-array length, so a success implies all three `m.vx/vy/vz` reads are in range.
@(private)
mp_tri_indices :: #force_inline proc(m: ^Tri_Mesh, t: int, vc: int) -> (i0, i1, i2: u32, ok: bool) {
	base := t * 3
	i0 = m.idx[base + 0]
	i1 = m.idx[base + 1]
	i2 = m.idx[base + 2]
	ok = int(i0) < vc && int(i1) < vc && int(i2) < vc
	return
}

// Exact signed-tetrahedron integration over all triangles.
// Returns valid = false (and all-zero fields) for empty, non-finite or degenerate (sheet-like) meshes.
compute_mass_properties :: proc(m: ^Tri_Mesh) -> Mass_Properties {
	res: Mass_Properties
	if m == nil {
		return res
	}
	tc := len(m.idx) / 3
	vc := min(len(m.vx), min(len(m.vy), len(m.vz)))
	if tc == 0 || vc == 0 {
		return res
	}

	// Reference point near the geometry: shifting the tetrahedron apex here avoids precision loss.
	// `m.bounds_min` is not trusted (zero, stale or non-finite when the caller never computed bounds),
	// so the apex comes from the first triangle whose three vertex references are in range and finite.
	ref := [3]f64{}
	have_ref := false
	for t in 0 ..< tc {
		i0, _, _, ok := mp_tri_indices(m, t, vc)
		if !ok {
			continue
		}
		if !mp_vertex_finite(m, i0) {
			continue
		}
		ref = [3]f64{f64(m.vx[i0]), f64(m.vy[i0]), f64(m.vz[i0])}
		have_ref = true
		break
	}
	if !have_ref {
		// No usable geometry: every triangle is out of range or non-finite.
		return res
	}

	vol: f64 = 0
	area_sum: f64 = 0
	// First moments (integral x_i dV) and second moments (integral x_i x_j dV) about `ref`.
	m1 := [3]f64{}
	m2 := [3][3]f64{}

	for t in 0 ..< tc {
		i0, i1, i2, ok := mp_tri_indices(m, t, vc)
		if !ok {
			continue
		}

		v := [3][3]f64{
			{f64(m.vx[i0]) - ref[0], f64(m.vy[i0]) - ref[1], f64(m.vz[i0]) - ref[2]},
			{f64(m.vx[i1]) - ref[0], f64(m.vy[i1]) - ref[1], f64(m.vz[i1]) - ref[2]},
			{f64(m.vx[i2]) - ref[0], f64(m.vy[i2]) - ref[1], f64(m.vz[i2]) - ref[2]},
		}
		// Reject NaN/Inf geometry before it poisons every accumulated moment. `ref` is finite, so a
		// non-finite shifted coordinate means the source vertex itself was non-finite.
		if !mp_finite(v[0][0], v[0][1], v[0][2]) ||
		   !mp_finite(v[1][0], v[1][1], v[1][2]) ||
		   !mp_finite(v[2][0], v[2][1], v[2][2]) {
			continue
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

		vol += det * MP_INV6

		// Vertex sums s = v0 + v1 + v2 are shared by both moment integrals below.
		sv := [3]f64{
			v[0][0] + v[1][0] + v[2][0],
			v[0][1] + v[1][1] + v[2][1],
			v[0][2] + v[1][2] + v[2][2],
		}

		// integral(x_i dV) = det/24 * sum of the three non-apex vertex coordinates.
		dt24 := det * MP_INV24
		for i in 0 ..< 3 {
			m1[i] += dt24 * sv[i]
		}

		// Exact tetrahedral second moments:
		// integral(x_i x_j dV) = det/120 * sum_{k,l} (1 + delta_kl) * v_k[i] * v_l[j].
		// The double sum folds into  sum(v_k[i]*v_k[j]) + s[i]*s[j]  where s = v0 + v1 + v2
		// (81 multiply-adds collapse to 6 per component); the matrix is symmetric, so only i <= j
		// is evaluated and mirrored after the loop.
		d120 := det * MP_INV120
		for i in 0 ..< 3 {
			for j in i ..< 3 {
				m2[i][j] +=
					d120 * (v[0][i] * v[0][j] + v[1][i] * v[1][j] + v[2][i] * v[2][j] + sv[i] * sv[j])
			}
		}
	}

	// The second-moment tensor is mathematically symmetric: complete the lower triangle exactly.
	for i in 0 ..< 3 {
		for j in i + 1 ..< 3 {
			m2[j][i] = m2[i][j]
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

	// Reject non-finite accumulations (overflowing coordinates) and non-positive volume: those are open
	// shells or fully cancelled geometry, not solids.
	if !mp_finite(vol, area_sum, 0) || !(vol > 0) {
		return res
	}

	// Degeneracy floor: an absolute allowance keeps legitimate micro-parts (sub-micron features) valid,
	// while the relative term area^(3/2) * 1e-12 rejects flat sheets whose signed tetrahedra cancel.
	// area_sum * sqrt(area_sum) is used instead of area_sum^3: it still overflows only beyond
	// area_sum ~ 1e205 (versus 1e102) and the overflow is rejected below instead of silently flooring.
	vol_floor := 1e-18
	if area_sum > 0 {
		vol_floor = max(vol_floor, area_sum * math.sqrt(area_sum) * 1e-12)
	}
	if !(vol_floor >= 0) || !mp_finite(vol_floor, 0, 0) || !(vol > vol_floor) {
		return res
	}

	// Centroid in local (reference-relative) and world coordinates.
	c := [3]f64{m1[0] / vol, m1[1] / vol, m1[2] / vol}
	if !mp_finite(c[0], c[1], c[2]) {
		return res
	}

	// Parallel-axis shift of the second moments from `ref` to the exact centroid:
	// integral((x_i - c_i)(x_j - c_j) dV) = integral(x_i x_j dV) - V * c_i * c_j.
	q := m2
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			q[i][j] -= vol * c[i] * c[j]
		}
	}

	tensor := [3][3]f64{
		{q[1][1] + q[2][2], -q[0][1], -q[0][2]},
		{-q[1][0], q[0][0] + q[2][2], -q[1][2]},
		{-q[2][0], -q[2][1], q[0][0] + q[1][1]},
	}

	// Physical sanity: the tensor must be finite, symmetric (it is by construction, verified here so a
	// future edit cannot silently break it) and positive semi-definite on its diagonal.
	// Ixx = integral(y^2 + z^2 dV) >= 0, so a negative diagonal means cancellation won over the data.
	trace := tensor[0][0] + tensor[1][1] + tensor[2][2]
	if !mp_finite(trace, 0, 0) || !(trace > 0) {
		return res
	}
	// Relative slack absorbs rounding in the parallel-axis subtraction, not real cancellation.
	diag_floor := -1e-9 * trace
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			if !mp_finite(tensor[i][j], 0, 0) {
				return res
			}
			if i != j && math.abs(tensor[i][j] - tensor[j][i]) > 1e-9 * trace {
				return res
			}
		}
		if !(tensor[i][i] > diag_floor) {
			return res
		}
	}

	world_c := [3]f64{c[0] + ref[0], c[1] + ref[1], c[2] + ref[2]}
	if !mp_finite(world_c[0], world_c[1], world_c[2]) {
		return res
	}

	res.volume_mm3 = vol
	res.surface_area_mm2 = area_sum
	res.centroid_mm = world_c
	res.inertia_com = tensor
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
	density := info.density_g_cm3
	if !mp_finite(density, 0, 0) || !(density > 0) {
		return res
	}
	// A non-finite or negative stock cost is meaningless: report mass/inertia and no cost rather than
	// propagating a NaN price to the caller.
	cost_usd_per_kg := info.cost_usd_per_kg
	if !mp_finite(cost_usd_per_kg, 0, 0) || cost_usd_per_kg < 0 {
		cost_usd_per_kg = 0
	}

	// mm^3 -> cm^3 is /1000; density is g/cm^3, so g/mm^3 is density/1000.
	rho_g_mm3 := density * 0.001
	mass_g := mp.volume_mm3 * rho_g_mm3
	mass_kg := mass_g * 0.001
	cost_usd := mass_kg * cost_usd_per_kg
	// Absurdly large (or already non-finite) inputs would overflow the f64 range: report nothing rather
	// than handing an Inf mass/cost to engineering reports.
	if !mp_finite(mass_g, mass_kg, cost_usd) {
		return res
	}
	// Unit-density inertia (mm^5) * g/mm^3 -> g*mm^2.
	inertia := [3][3]f64{}
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			inertia[i][j] = mp.inertia_com[i][j] * rho_g_mm3
			if !mp_finite(inertia[i][j], 0, 0) {
				return res
			}
		}
	}
	res.mass_g = mass_g
	res.mass_kg = mass_kg
	res.est_cost_usd = cost_usd
	res.inertia_g_mm2 = inertia
	return res
}
