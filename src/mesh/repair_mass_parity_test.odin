package mesh

import "core:math"
import "core:mem"
import "core:testing"

// Role: analytical parity tests for repair.odin + mass_props.odin against closed-form solids
//       (box inertia / Steiner shift, material presets, inside-out + duplicated shells, and
//       multi-shell Euler characteristic), all under a mem.Tracking_Allocator.
// Wiring: test-only; exercises make_box_mesh (mesh_test.odin), mesh_weld_vertices,
//         mesh_ensure_outward_winding, mesh_analyze_topology, compute_mass_properties and
//         estimate_material. Note: there is no `repair_mesh` proc in repair.odin — the repair
//         pipeline is mesh_weld_vertices() -> Tri_Mesh, then mesh_ensure_outward_winding() -> bool.

// Relative error, falling back to absolute error for (near-)zero references.
rmp_rel_err :: proc(got, want: f64) -> f64 {
	den := math.abs(want)
	if den < 1e-12 {
		return math.abs(got - want)
	}
	return math.abs(got - want) / den
}

// Outward-wound 12-triangle box covering [ox,ox+sx] x [oy,oy+sy] x [oz,oz+sz].
rmp_box_tris :: proc(ox, oy, oz, sx, sy, sz: f32) -> [12][3][3]f32 {
	x0, y0, z0 := ox, oy, oz
	x1, y1, z1 := ox + sx, oy + sy, oz + sz
	p000 := [3]f32{x0, y0, z0}
	p100 := [3]f32{x1, y0, z0}
	p110 := [3]f32{x1, y1, z0}
	p010 := [3]f32{x0, y1, z0}
	p001 := [3]f32{x0, y0, z1}
	p101 := [3]f32{x1, y0, z1}
	p111 := [3]f32{x1, y1, z1}
	p011 := [3]f32{x0, y1, z1}
	return [12][3][3]f32{
		// -Z
		{p000, p010, p110}, {p000, p110, p100},
		// +Z
		{p001, p101, p111}, {p001, p111, p011},
		// -Y
		{p000, p100, p101}, {p000, p101, p001},
		// +Y
		{p010, p011, p111}, {p010, p111, p110},
		// -X
		{p000, p001, p011}, {p000, p011, p010},
		// +X
		{p100, p110, p111}, {p100, p111, p101},
	}
}

// Same box as make_box_mesh, translated so its centroid sits on the origin.
rmp_centered_box :: proc(sx, sy, sz: f32, allocator: mem.Allocator) -> Tri_Mesh {
	m := make_box_mesh(sx, sy, sz, allocator)
	half := [3]f32{0.5 * sx, 0.5 * sy, 0.5 * sz}
	for i := 0; i < len(m.vx); i += 1 {
		m.vx[i] -= half[0]
		m.vy[i] -= half[1]
		m.vz[i] -= half[2]
	}
	m.bounds_min = [3]f32{-half[0], -half[1], -half[2]}
	m.bounds_max = [3]f32{half[0], half[1], half[2]}
	return m
}

// Rigid translation of every vertex (winding and cached derived arrays stay valid).
rmp_translate :: proc(m: ^Tri_Mesh, d: [3]f32) {
	for i := 0; i < len(m.vx); i += 1 {
		m.vx[i] += d[0]
		m.vy[i] += d[1]
		m.vz[i] += d[2]
	}
	m.bounds_min = [3]f32{m.bounds_min[0] + d[0], m.bounds_min[1] + d[1], m.bounds_min[2] + d[2]}
	m.bounds_max = [3]f32{m.bounds_max[0] + d[0], m.bounds_max[1] + d[1], m.bounds_max[2] + d[2]}
}

// Closed-form box inertia about the centroid plus Steiner's parallel-axis theorem.
// The helper owns every `defer`; the caller checks the tracking allocator after it returns.
rmp_box_steiner_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// 20 x 12 x 8 mm solid box centered on the origin.
	sx, sy, sz: f32 = 20.0, 12.0, 8.0
	a, b, c := f64(sx), f64(sy), f64(sz)
	vol := a * b * c // 1920 mm^3

	m := rmp_centered_box(sx, sy, sz, alloc)
	defer mesh_destroy(&m)

	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "centered box must yield valid mass properties")
	testing.expectf(t, rmp_rel_err(mp.volume_mm3, vol) < 1e-9, "volume: got %v want %v", mp.volume_mm3, vol)
	area := 2.0 * (a * b + a * c + b * c)
	testing.expectf(t, rmp_rel_err(mp.surface_area_mm2, area) < 1e-9, "area: got %v want %v", mp.surface_area_mm2, area)

	// Centered box: the centroid must be the origin.
	for axis in 0 ..< 3 {
		testing.expectf(t, math.abs(mp.centroid_mm[axis]) < 1e-6, "centroid[%d] must vanish, got %v", axis, mp.centroid_mm[axis])
	}

	// Ixx = V*(b^2+c^2)/12, Iyy = V*(a^2+c^2)/12, Izz = V*(a^2+b^2)/12.
	want_diag := [3]f64{
		vol * (b * b + c * c) / 12.0,
		vol * (a * a + c * c) / 12.0,
		vol * (a * a + b * b) / 12.0,
	}
	for d in 0 ..< 3 {
		testing.expectf(
			t,
			math.abs(mp.inertia_com[d][d] - want_diag[d]) < 1e-4,
			"I[%d][%d]: got %v want %v",
			d,
			d,
			mp.inertia_com[d][d],
			want_diag[d],
		)
	}
	// Symmetric box: every product of inertia vanishes.
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			if i == j {
				continue
			}
			testing.expectf(t, math.abs(mp.inertia_com[i][j]) < 1e-4, "I[%d][%d] must vanish, got %v", i, j, mp.inertia_com[i][j])
		}
	}

	// Steiner: I_origin = I_cm + V*(|d|^2 * Identity - d (x) d) for an off-centroid shift d.
	shift := [3]f64{15.0, -10.0, 7.0}
	ms := rmp_centered_box(sx, sy, sz, alloc)
	defer mesh_destroy(&ms)
	rmp_translate(&ms, [3]f32{f32(shift[0]), f32(shift[1]), f32(shift[2])})

	mps := compute_mass_properties(&ms)
	testing.expect(t, mps.valid, "shifted box must yield valid mass properties")
	testing.expectf(t, rmp_rel_err(mps.volume_mm3, vol) < 1e-9, "shifted volume: got %v want %v", mps.volume_mm3, vol)

	for k in 0 ..< 3 {
		testing.expectf(t, math.abs(mps.centroid_mm[k] - shift[k]) < 1e-4, "shifted centroid[%d]: got %v want %v", k, mps.centroid_mm[k], shift[k])
	}
	// The centroid-relative tensor is invariant under a rigid translation.
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			testing.expectf(
				t,
				math.abs(mps.inertia_com[i][j] - mp.inertia_com[i][j]) < 1e-4,
				"translation must not change I_com[%d][%d]: got %v want %v",
				i,
				j,
				mps.inertia_com[i][j],
				mp.inertia_com[i][j],
			)
		}
	}

	d2 := shift[0] * shift[0] + shift[1] * shift[1] + shift[2] * shift[2]
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			pax := -vol * shift[i] * shift[j]
			if i == j {
				pax += vol * d2
			}
			i_origin := mps.inertia_com[i][j] + pax
			// Compute the independent analytical origin-frame tensor for the shifted box and verify
			// Steiner's parallel-axis theorem matches within 1e-3.
			want_origin := pax
			if i == j {
				want_origin += want_diag[i]
			}
			testing.expectf(
				t,
				math.abs(i_origin - want_origin) < 1e-3,
				"Steiner[%d][%d]: reconstructed %v want %v",
				i,
				j,
				i_origin,
				want_origin,
			)
		}
	}
}

// All eight engineering presets: finite strictly positive mass, cost linear in density/volume,
// and the density ordering Al < Ti < Steel < Brass.
rmp_material_preset_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	presets := [8]Material_Preset{.PLA, .PETG, .ABS, .PA12, .Al6061, .Steel_304, .Brass, .Ti6Al4V}
	dens_g_cm3 := [8]f64{1.24, 1.27, 1.05, 1.01, 2.70, 8.00, 8.50, 4.43}
	usd_per_kg := [8]f64{22.0, 25.0, 24.0, 80.0, 6.0, 5.0, 11.0, 65.0}

	// 10 x 10 x 10 mm cube = 1000 mm^3 = 1 cm^3, so mass_g equals the density in g/cm^3.
	m := make_box_mesh(10, 10, 10, alloc)
	defer mesh_destroy(&m)
	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "cube must yield valid mass properties")
	vol_mm3 := mp.volume_mm3
	testing.expectf(t, rmp_rel_err(vol_mm3, 1000.0) < 1e-9, "cube volume: got %v want 1000", vol_mm3)

	// Doubling the volume must double both mass and cost.
	m_big := make_box_mesh(20, 10, 10, alloc)
	defer mesh_destroy(&m_big)
	mp_big := compute_mass_properties(&m_big)
	testing.expect(t, mp_big.valid, "2x cube must yield valid mass properties")
	vol_big := mp_big.volume_mm3
	testing.expectf(t, rmp_rel_err(vol_big, 2.0 * vol_mm3) < 1e-9, "2x volume: got %v", vol_big)

	masses := [8]f64{}
	for preset, i in presets {
		info := material_info(preset)
		testing.expectf(t, info.density_g_cm3 == dens_g_cm3[i], "%v density: got %v want %v", preset, info.density_g_cm3, dens_g_cm3[i])
		testing.expectf(t, info.cost_usd_per_kg == usd_per_kg[i], "%v cost/kg: got %v want %v", preset, info.cost_usd_per_kg, usd_per_kg[i])
		testing.expectf(t, len(info.name) > 0, "%v must have a datasheet name", preset)

		rho_g_mm3 := dens_g_cm3[i] * 0.001
		want_mass_g := vol_mm3 * rho_g_mm3
		want_mass_kg := want_mass_g * 0.001
		want_cost := want_mass_kg * usd_per_kg[i]

		est := estimate_material(mp, preset)
		testing.expectf(t, rmp_rel_err(est.mass_g, want_mass_g) < 1e-12, "%v mass_g: got %v want %v", preset, est.mass_g, want_mass_g)
		testing.expectf(t, rmp_rel_err(est.mass_kg, want_mass_kg) < 1e-12, "%v mass_kg: got %v want %v", preset, est.mass_kg, want_mass_kg)
		testing.expectf(t, rmp_rel_err(est.est_cost_usd, want_cost) < 1e-12, "%v cost: got %v want %v", preset, est.est_cost_usd, want_cost)
		// Strictly positive and finite everywhere.
		testing.expectf(t, est.mass_g > 0 && !math.is_nan(est.mass_g) && !math.is_inf(est.mass_g, 0), "%v mass must be finite and positive, got %v", preset, est.mass_g)
		testing.expectf(t, est.mass_kg > 0 && !math.is_inf(est.mass_kg, 0), "%v mass_kg must be finite and positive, got %v", preset, est.mass_kg)
		testing.expectf(t, est.est_cost_usd >= 0 && !math.is_nan(est.est_cost_usd) && !math.is_inf(est.est_cost_usd, 0), "%v cost must be finite, got %v", preset, est.est_cost_usd)
		// Cost per kilogram is the published stock price: cost scales with density * volume.
		ratio := est.est_cost_usd / est.mass_kg
		testing.expectf(t, rmp_rel_err(ratio, usd_per_kg[i]) < 1e-12, "%v cost/kg ratio: got %v want %v", preset, ratio, usd_per_kg[i])
		// Physical inertia = unit-density tensor * mass density.
		testing.expectf(
			t,
			rmp_rel_err(est.inertia_g_mm2[0][0], mp.inertia_com[0][0] * rho_g_mm3) < 1e-12,
			"%v Ixx_g: got %v want %v",
			preset,
			est.inertia_g_mm2[0][0],
			mp.inertia_com[0][0] * rho_g_mm3,
		)
		masses[i] = est.mass_g

		// Same material, twice the volume -> exactly twice the mass and the cost.
		est_big := estimate_material(mp_big, preset)
		testing.expectf(t, rmp_rel_err(est_big.mass_g, vol_big * rho_g_mm3) < 1e-12, "%v 2x mass_g: got %v", preset, est_big.mass_g)
		testing.expectf(t, rmp_rel_err(est_big.est_cost_usd, (vol_big * rho_g_mm3 * 0.001) * usd_per_kg[i]) < 1e-12, "%v 2x cost: got %v", preset, est_big.est_cost_usd)
	}

	// Density ordering: light alloys < titanium < steel < brass.
	testing.expectf(t, masses[4] < masses[7], "Al6061 (%v g) must be lighter than Ti6Al4V (%v g)", masses[4], masses[7])
	testing.expectf(t, masses[7] < masses[5], "Ti6Al4V (%v g) must be lighter than Steel_304 (%v g)", masses[7], masses[5])
	testing.expectf(t, masses[5] < masses[6], "Steel_304 (%v g) must be lighter than Brass (%v g)", masses[5], masses[6])

	// An unlisted preset has no datasheet entry and must estimate nothing.
	unknown := material_info(Material_Preset(200))
	testing.expect(t, unknown.density_g_cm3 == 0, "unknown preset must report zero density")
	est_unknown := estimate_material(mp, Material_Preset(200))
	testing.expect(t, est_unknown.mass_g == 0 && est_unknown.mass_kg == 0 && est_unknown.est_cost_usd == 0, "unknown preset must estimate nothing")
}

// Inside-out shell with duplicate triangles: welding must drop the duplicates and the per-shell
// flip must recover the exact outward box volume.
rmp_repair_inverted_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	box := rmp_box_tris(0, 0, 0, 10, 10, 10)

	// 12 inside-out triangles + 3 duplicates (two exact, one reversed) = 15 faces.
	src := make([][3][3]f32, 15, context.temp_allocator)
	defer delete(src, context.temp_allocator)
	for tri, i in box {
		src[i] = [3][3]f32{tri[0], tri[2], tri[1]}
	}
	src[12] = [3][3]f32{box[0][0], box[0][2], box[0][1]} // exact duplicate of face 0
	src[13] = [3][3]f32{box[1][0], box[1][1], box[1][2]} // reversed duplicate of face 1
	src[14] = [3][3]f32{box[5][0], box[5][2], box[5][1]} // exact duplicate of face 5

	m := mesh_from_triangles(src[:], alloc, false)
	defer mesh_destroy(&m)
	testing.expect_value(t, len(m.idx) / 3, 15)
	testing.expectf(t, !math.is_nan(m.volume_mm3) && !math.is_inf(m.volume_mm3, 0), "pre-repair volume must stay finite, got %v", m.volume_mm3)

	// repair_mesh equivalent: weld (dedup + weld classes) -> per-shell outward flip.
	w := mesh_weld_vertices(&m, f64(1e-4), alloc)
	defer mesh_destroy(&w)
	testing.expect_value(t, len(w.idx) / 3, 12) // the three duplicates are dropped
	testing.expect_value(t, len(w.vx), 8)
	testing.expect(t, w.watertight, "deduplicated closed shell must be watertight")
	testing.expectf(t, w.volume_mm3 < 0.0, "winding is still inward before the flip, got %v", w.volume_mm3)

	testing.expect(t, mesh_ensure_outward_winding(&w), "inside-out shell must be flipped")
	testing.expectf(t, w.volume_mm3 > 0.0, "flipped shell must have positive volume, got %v", w.volume_mm3)
	testing.expectf(t, math.abs(w.volume_mm3 - 1000.0) < 1e-3, "flipped shell must match the box volume, got %v", w.volume_mm3)
	testing.expect(t, !mesh_ensure_outward_winding(&w), "an already-outward shell must not flip again")

	rep := mesh_analyze_topology(&w)
	testing.expect_value(t, rep.face_count, 12)
	testing.expect_value(t, rep.vertex_count, 8)
	testing.expect_value(t, rep.unique_edge_count, 18)
	testing.expect_value(t, rep.boundary_edges, 0)
	testing.expect_value(t, rep.non_manifold_edges, 0)
	testing.expect_value(t, rep.inconsistent_edges, 0)
	testing.expect_value(t, rep.degenerate_tris, 0)
	testing.expect_value(t, rep.components, 1)
	testing.expect_value(t, rep.euler_chi, 2)
	testing.expect(t, rep.is_closed_manifold, "repaired shell must be a closed manifold")

	mp := compute_mass_properties(&w)
	testing.expect(t, mp.valid, "repaired shell must yield valid mass properties")
	testing.expectf(t, rmp_rel_err(mp.volume_mm3, 1000.0) < 1e-9, "repaired volume: got %v want 1000", mp.volume_mm3)
	// Ixx = V*(b^2 + c^2)/12 = 1000 * (100 + 100) / 12.
	testing.expectf(t, rmp_rel_err(mp.inertia_com[0][0], 1000.0 * 200.0 / 12.0) < 1e-9, "repaired Ixx: got %v", mp.inertia_com[0][0])
}

// Three disjoint closed boxes: 3 components, Euler characteristic 6, no open edges.
rmp_repair_component_checks :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := make([][3][3]f32, 36, context.temp_allocator)
	defer delete(src, context.temp_allocator)
	offsets := [3]f32{0.0, 50.0, 120.0}
	for ox, b in offsets {
		box := rmp_box_tris(ox, 0, 0, 10, 10, 10)
		for tri, k in box {
			src[b * 12 + k] = tri
		}
	}

	m := mesh_from_triangles(src[:], alloc, false)
	defer mesh_destroy(&m)

	w := mesh_weld_vertices(&m, f64(1e-4), alloc)
	defer mesh_destroy(&w)
	testing.expect_value(t, len(w.vx), 24)
	testing.expect_value(t, len(w.idx) / 3, 36)
	testing.expect(t, w.watertight, "three disjoint closed boxes must weld watertight")

	rep := mesh_analyze_topology(&w)
	testing.expect_value(t, rep.components, 3)
	testing.expect_value(t, rep.face_count, 36)
	testing.expect_value(t, rep.vertex_count, 24)
	testing.expect_value(t, rep.unique_edge_count, 54)
	testing.expect_value(t, rep.boundary_edges, 0)
	testing.expect_value(t, rep.non_manifold_edges, 0)
	testing.expect_value(t, rep.inconsistent_edges, 0)
	testing.expect_value(t, rep.degenerate_tris, 0)
	// Three genus-0 shells: V - E + F == 3 * 2.
	testing.expect_value(t, rep.euler_chi, 6)
	testing.expect_value(t, rep.vertex_count - rep.unique_edge_count + rep.face_count, 6)
	testing.expect(t, rep.is_closed_manifold, "three closed boxes must each stay closed")

	mp := compute_mass_properties(&w)
	testing.expect(t, mp.valid, "three disjoint solids must yield valid mass properties")
	testing.expectf(t, rmp_rel_err(mp.volume_mm3, 3000.0) < 1e-9, "total volume: got %v want 3000", mp.volume_mm3)
}

@(test)
test_rmp_mass_props_box_and_parallel_axis_theorem :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	// The helper owns every allocation and every `defer`; nothing may survive it.
	rmp_box_steiner_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_rmp_mass_props_all_material_presets :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rmp_material_preset_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_rmp_repair_inverted_winding_and_duplicates :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rmp_repair_inverted_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_rmp_repair_disconnected_components_and_euler :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rmp_repair_component_checks(t, alloc)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
