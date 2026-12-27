package mesh

import "core:math"
import "core:testing"

@(test)
test_obb_axis_aligned_and_rotated_box :: proc(t: ^testing.T) {
	m := make_box_mesh(40, 20, 10)
	defer mesh_destroy(&m)

	obb, ok := mesh_compute_obb(&m)
	testing.expect(t, ok)
	testing.expect(t, math.abs(obb.half_ext[0] - 20.0) < 1e-4)
	testing.expect(t, math.abs(obb.half_ext[1] - 10.0) < 1e-4)
	testing.expect(t, math.abs(obb.half_ext[2] - 5.0) < 1e-4)
	testing.expect(t, math.abs(obb.volume - 8000.0) < 1e-2)

	// Rotate the same box by 37 degrees around Z; AABB balloons, OBB stays exact 8000 mm^3!
	ang := 37.0 * math.PI / 180.0
	ca, sa := f32(math.cos(ang)), f32(math.sin(ang))
	for i in 0 ..< len(m.vx) {
		x, y := m.vx[i], m.vy[i]
		m.vx[i] = ca * x - sa * y
		m.vy[i] = sa * x + ca * y
	}
	mesh_compute_derived(&m)
	aabb_vol := f64(m.bounds_max[0] - m.bounds_min[0]) * f64(m.bounds_max[1] - m.bounds_min[1]) * f64(m.bounds_max[2] - m.bounds_min[2])
	obb_r, ok_r := mesh_compute_obb(&m)
	testing.expect(t, ok_r)
	testing.expect(t, aabb_vol > 11000.0)
	testing.expectf(t, math.abs(obb_r.volume - 8000.0) < 1.0, "rotated OBB volume %.3f != 8000", obb_r.volume)
}

@(test)
test_fdm_auto_orient_tall_plate :: proc(t: ^testing.T) {
	// Tall thin plate standing upright (4x30x40): lying flat (+X or -X up) gives huge bed contact and lowest height.
	m := make_box_mesh(4, 30, 40)
	defer mesh_destroy(&m)
	rep, ok := mesh_suggest_fdm_orientation(&m)
	testing.expect(t, ok)
	best := rep.candidates[rep.best_idx]
	testing.expectf(t, best.name == "+X" || best.name == "-X", "expected flat +/-X orientation, got %s (score=%.2f)", best.name, best.score)
	testing.expect(t, best.bed_contact_area > 1190.0)
	testing.expect(t, best.overhang_area < 1e-4)
}

@(test)
test_orient_invalid_empty :: proc(t: ^testing.T) {
	empty: Tri_Mesh
	_, ok_obb := mesh_compute_obb(&empty)
	_, ok_ori := mesh_suggest_fdm_orientation(&empty)
	testing.expect(t, !ok_obb && !ok_ori)
}
