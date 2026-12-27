package mesh

import "core:math"
import "core:testing"

// Relative error helper; falls back to absolute error for (near-)zero references.
mp_rel_err :: proc(got, want: f64) -> f64 {
	den := math.abs(want)
	if den < 1e-12 {
		return math.abs(got - want)
	}
	return math.abs(got - want) / den
}

@(test)
test_mass_props_box_exact_volume_centroid_inertia :: proc(t: ^testing.T) {
	// 10 x 20 x 30 mm box spanning [0,10] x [0,20] x [0,30].
	m := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&m)

	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "closed box must yield valid mass properties")
	testing.expectf(t, mp_rel_err(mp.volume_mm3, 6000.0) < 1e-9, "volume: got %v want 6000", mp.volume_mm3)
	testing.expectf(t, mp_rel_err(mp.surface_area_mm2, 2200.0) < 1e-9, "area: got %v want 2200", mp.surface_area_mm2)

	testing.expectf(t, mp_rel_err(mp.centroid_mm[0], 5.0) < 1e-9, "cx: got %v want 5", mp.centroid_mm[0])
	testing.expectf(t, mp_rel_err(mp.centroid_mm[1], 10.0) < 1e-9, "cy: got %v want 10", mp.centroid_mm[1])
	testing.expectf(t, mp_rel_err(mp.centroid_mm[2], 15.0) < 1e-9, "cz: got %v want 15", mp.centroid_mm[2])

	// Ixx = V*(b^2+c^2)/12, Iyy = V*(a^2+c^2)/12, Izz = V*(a^2+b^2)/12.
	testing.expectf(t, mp_rel_err(mp.inertia_com[0][0], 650000.0) < 1e-9, "Ixx: got %v want 650000", mp.inertia_com[0][0])
	testing.expectf(t, mp_rel_err(mp.inertia_com[1][1], 500000.0) < 1e-9, "Iyy: got %v want 500000", mp.inertia_com[1][1])
	testing.expectf(t, mp_rel_err(mp.inertia_com[2][2], 250000.0) < 1e-9, "Izz: got %v want 250000", mp.inertia_com[2][2])

	// Symmetric box: no products of inertia (allow absolute slack vs the largest diagonal term).
	slack := 1e-6 * 650000.0
	testing.expectf(t, math.abs(mp.inertia_com[0][1]) < slack, "Ixy must vanish, got %v", mp.inertia_com[0][1])
	testing.expectf(t, math.abs(mp.inertia_com[0][2]) < slack, "Ixz must vanish, got %v", mp.inertia_com[0][2])
	testing.expectf(t, math.abs(mp.inertia_com[1][0]) < slack, "Iyx must vanish, got %v", mp.inertia_com[1][0])
	testing.expectf(t, math.abs(mp.inertia_com[1][2]) < slack, "Iyz must vanish, got %v", mp.inertia_com[1][2])
	testing.expectf(t, math.abs(mp.inertia_com[2][0]) < slack, "Izx must vanish, got %v", mp.inertia_com[2][0])
	testing.expectf(t, math.abs(mp.inertia_com[2][1]) < slack, "Izy must vanish, got %v", mp.inertia_com[2][1])
}

@(test)
test_mass_props_box_far_from_origin :: proc(t: ^testing.T) {
	// Same box translated 10 m from the world origin: the origin-shifted integration must recover the
	// exact same volume and centroid-relative inertia (f32 storage cost ~1e-3 mm at that magnitude).
	m := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&m)

	off: f32 = 10000.0
	for i in 0 ..< len(m.vx) {
		m.vx[i] += off
		m.vy[i] += off
		m.vz[i] += off
	}
	m.bounds_min = [3]f32{off, off, off}
	m.bounds_max = [3]f32{off + 10.0, off + 20.0, off + 30.0}

	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "far-shifted box must yield valid mass properties")
	testing.expectf(t, mp_rel_err(mp.volume_mm3, 6000.0) < 1e-4, "far volume: got %v want 6000", mp.volume_mm3)
	testing.expectf(t, mp_rel_err(mp.centroid_mm[0], 10005.0) < 1e-4, "far cx: got %v", mp.centroid_mm[0])
	testing.expectf(t, mp_rel_err(mp.centroid_mm[1], 10010.0) < 1e-4, "far cy: got %v", mp.centroid_mm[1])
	testing.expectf(t, mp_rel_err(mp.centroid_mm[2], 10015.0) < 1e-4, "far cz: got %v", mp.centroid_mm[2])

	testing.expectf(t, mp_rel_err(mp.inertia_com[0][0], 650000.0) < 1e-4, "far Ixx: got %v", mp.inertia_com[0][0])
	testing.expectf(t, mp_rel_err(mp.inertia_com[1][1], 500000.0) < 1e-4, "far Iyy: got %v", mp.inertia_com[1][1])
	testing.expectf(t, mp_rel_err(mp.inertia_com[2][2], 250000.0) < 1e-4, "far Izz: got %v", mp.inertia_com[2][2])
}

@(test)
test_mass_props_stale_and_nonfinite_bounds_are_ignored :: proc(t: ^testing.T) {
	// The caller never computed bounds: `bounds_min` stays {0,0,0} (and may even be NaN/Inf) while the
	// geometry sits 10 m away. The integration must pick its own apex from a real triangle vertex.
	m := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&m)

	off: f32 = 10000.0
	for i in 0 ..< len(m.vx) {
		m.vx[i] += off
		m.vy[i] += off
		m.vz[i] += off
	}
	m.bounds_min = [3]f32{0, 0, 0}
	m.bounds_max = [3]f32{0, 0, 0}

	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "stale zero bounds must not invalidate the integration")
	testing.expectf(t, mp_rel_err(mp.volume_mm3, 6000.0) < 1e-4, "stale-bounds volume: got %v want 6000", mp.volume_mm3)
	testing.expectf(t, mp_rel_err(mp.centroid_mm[0], 10005.0) < 1e-4, "stale-bounds cx: got %v", mp.centroid_mm[0])
	testing.expectf(t, mp_rel_err(mp.centroid_mm[2], 10015.0) < 1e-4, "stale-bounds cz: got %v", mp.centroid_mm[2])

	// Non-finite bounds are equally untrusted.
	z: f32 = 0
	inf := 1 / z
	m.bounds_min = [3]f32{inf, -inf, inf}
	m.bounds_max = [3]f32{inf, inf, inf}

	mp2 := compute_mass_properties(&m)
	testing.expect(t, mp2.valid, "non-finite bounds must not invalidate the integration")
	testing.expectf(t, mp_rel_err(mp2.volume_mm3, 6000.0) < 1e-4, "inf-bounds volume: got %v want 6000", mp2.volume_mm3)
	testing.expectf(t, mp_rel_err(mp2.centroid_mm[1], 10010.0) < 1e-4, "inf-bounds cy: got %v", mp2.centroid_mm[1])
	testing.expect(t, mp_finite(mp2.inertia_com[0][0], mp2.inertia_com[1][1], mp2.inertia_com[2][2]), "inf-bounds inertia must stay finite")
}

@(test)
test_mass_props_nonfinite_vertices_are_rejected :: proc(t: ^testing.T) {
	z: f32 = 0
	inf := 1 / z
	nan := inf - inf

	m := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&m)

	// One corner becomes NaN: every triangle touching it must be dropped, and no NaN may leak into the
	// volume, centroid or inertia of the surviving shell.
	m.vx[0] = nan
	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "partially non-finite mesh must still integrate its finite triangles")
	testing.expect(t, mp_finite(mp.volume_mm3, mp.surface_area_mm2, mp.centroid_mm[0]), "volume/area/cx must be finite")
	testing.expect(t, mp_finite(mp.centroid_mm[1], mp.centroid_mm[2], mp.inertia_com[0][0]), "cy/cz/Ixx must be finite")
	// Dropping one bottom-face triangle leaves surface area strictly below 2200 mm^2 and finite volume.
	testing.expectf(t, mp.surface_area_mm2 > 0 && mp.surface_area_mm2 < 2200.0, "poisoned triangle must drop surface area, got %v", mp.surface_area_mm2)
	testing.expectf(t, mp.volume_mm3 > 0 && mp.volume_mm3 <= 6000.0, "degenerate triangles must not increase volume, got %v", mp.volume_mm3)

	// An Inf corner is rejected the same way.
	fresh := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&fresh)
	fresh.vy[0] = inf
	mp_inf := compute_mass_properties(&fresh)
	testing.expect(t, mp_inf.valid, "Inf corner must not invalidate the whole part")
	testing.expect(t, mp_finite(mp_inf.volume_mm3, mp_inf.centroid_mm[1], mp_inf.inertia_com[1][1]), "Inf corner must not emit non-finite moments")

	// When nothing is finite there is no solid to report.
	nan_tris := [2][3][3]f32{
		{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}},
		{{0, 0, 0}, {1, 1, 0}, {0, 1, 0}},
	}
	dead := mesh_from_triangles(nan_tris[:], context.allocator, false)
	defer mesh_destroy(&dead)
	for i in 0 ..< len(dead.vx) {
		dead.vx[i] = nan
		dead.vy[i] = nan
		dead.vz[i] = nan
	}
	mp_dead := compute_mass_properties(&dead)
	testing.expect(t, !mp_dead.valid, "all-NaN mesh must be invalid")
	testing.expect(t, mp_dead.volume_mm3 == 0, "all-NaN mesh must report zero volume")
}

@(test)
test_mass_props_micro_part_volume :: proc(t: ^testing.T) {
	// 1e-3 mm cube = 1e-9 mm^3: a real (if tiny) solid that the old absolute volume floor rejected.
	m := make_box_mesh(0.001, 0.001, 0.001)
	defer mesh_destroy(&m)

	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "micro-part must be reported as valid")
	testing.expectf(t, mp_rel_err(mp.volume_mm3, 1e-9) < 1e-4, "micro volume: got %v want 1e-9", mp.volume_mm3)
	testing.expectf(t, mp_rel_err(mp.surface_area_mm2, 6e-6) < 1e-4, "micro area: got %v want 6e-6", mp.surface_area_mm2)
	testing.expectf(t, mp_rel_err(mp.centroid_mm[0], 5e-4) < 1e-4, "micro cx: got %v", mp.centroid_mm[0])
	// Ixx = V*(b^2 + c^2)/12 = 1e-9 * 2e-6 / 12.
	testing.expectf(t, mp_rel_err(mp.inertia_com[0][0], 1e-9 * 2e-6 / 12.0) < 1e-3, "micro Ixx: got %v", mp.inertia_com[0][0])
}

@(test)
test_mass_props_flat_sheet_has_no_volume :: proc(t: ^testing.T) {
	// Two coplanar triangles: surface area exists, signed volume cancels to zero.
	tris := [2][3][3]f32{
		{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}},
		{{0, 0, 0}, {1, 1, 0}, {0, 1, 0}},
	}
	m := mesh_from_triangles(tris[:], context.allocator, false)
	defer mesh_destroy(&m)

	mp := compute_mass_properties(&m)
	testing.expect(t, !mp.valid, "flat sheet must not report a volume")
	testing.expectf(t, mp.volume_mm3 == 0, "flat sheet volume must be 0, got %v", mp.volume_mm3)
}

@(test)
test_material_estimate_al6061_box :: proc(t: ^testing.T) {
	m := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&m)

	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "box must be valid before material estimation")

	info := material_info(.Al6061)
	testing.expectf(t, info.density_g_cm3 == 2.70, "Al6061 density: got %v", info.density_g_cm3)

	est := estimate_material(mp, .Al6061)
	// 6000 mm^3 = 6 cm^3; 6 cm^3 * 2.70 g/cm^3 = 16.2 g.
	testing.expectf(t, mp_rel_err(est.mass_g, 16.2) < 1e-9, "mass: got %v want 16.2", est.mass_g)
	testing.expectf(t, mp_rel_err(est.mass_kg, 0.0162) < 1e-9, "mass_kg: got %v want 0.0162", est.mass_kg)
	// 0.0162 kg * $6/kg = $0.0972.
	testing.expectf(t, mp_rel_err(est.est_cost_usd, 0.0972) < 1e-9, "cost: got %v want 0.0972", est.est_cost_usd)
	// Physical inertia: 650000 mm^5 * 0.0027 g/mm^3 = 1755 g*mm^2.
	testing.expectf(t, mp_rel_err(est.inertia_g_mm2[0][0], 1755.0) < 1e-9, "Ixx_g: got %v want 1755", est.inertia_g_mm2[0][0])
	testing.expectf(t, mp_rel_err(est.inertia_g_mm2[1][1], 1350.0) < 1e-9, "Iyy_g: got %v want 1350", est.inertia_g_mm2[1][1])
	testing.expectf(t, mp_rel_err(est.inertia_g_mm2[2][2], 675.0) < 1e-9, "Izz_g: got %v want 675", est.inertia_g_mm2[2][2])
}

@(test)
test_mass_props_empty_mesh_is_invalid :: proc(t: ^testing.T) {
	empty: Tri_Mesh
	mp := compute_mass_properties(&empty)
	testing.expect(t, !mp.valid, "empty mesh must not be valid")
	testing.expect(t, mp.volume_mm3 == 0, "empty mesh volume must be 0")
	testing.expect(t, mp.centroid_mm == [3]f64{0, 0, 0}, "empty mesh centroid must be the zero vector")
	testing.expect(t, mp.inertia_com == [3][3]f64{}, "empty mesh inertia must be all zeroes")

	est := estimate_material(mp, .PLA)
	testing.expect(t, est.mass_g == 0 && est.mass_kg == 0 && est.est_cost_usd == 0, "invalid input must estimate nothing")
}

@(test)
test_mass_props_inverted_winding_stays_positive :: proc(t: ^testing.T) {
	// Reversing every triangle inverts the sign of each tetrahedron: volume and Ixx..Izz must stay positive.
	m := make_box_mesh(10, 20, 30)
	defer mesh_destroy(&m)
	for tri := 0; tri < m.tri_count; tri += 1 {
		a := m.idx[tri * 3 + 1]
		m.idx[tri * 3 + 1] = m.idx[tri * 3 + 2]
		m.idx[tri * 3 + 2] = a
	}

	mp := compute_mass_properties(&m)
	testing.expect(t, mp.valid, "inverted box must still be valid")
	testing.expectf(t, mp_rel_err(mp.volume_mm3, 6000.0) < 1e-9, "inverted volume: got %v want 6000", mp.volume_mm3)
	testing.expectf(t, mp_rel_err(mp.inertia_com[0][0], 650000.0) < 1e-9, "inverted Ixx: got %v want 650000", mp.inertia_com[0][0])
	testing.expectf(t, mp_rel_err(mp.inertia_com[2][2], 250000.0) < 1e-9, "inverted Izz: got %v want 250000", mp.inertia_com[2][2])
	testing.expectf(t, mp_rel_err(mp.centroid_mm[0], 5.0) < 1e-9, "inverted cx: got %v want 5", mp.centroid_mm[0])
}
