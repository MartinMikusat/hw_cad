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
