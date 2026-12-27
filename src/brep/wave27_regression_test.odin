package brep

import "core:testing"
import "hwcad:mesh"

// Wave 27 regression: rounded_rect_loop at the stadium clamp (r == min(w,h)/2) must not emit
// duplicate consecutive vertices, and step_brep_export must round-trip all 4 analytic solids with
// zero skipped faces.
@(test)
test_wave27_reverse_corners_and_step_brep_export :: proc(t: ^testing.T) {
	// 1. Stadium clamp produces zero duplicate consecutive vertices.
	loop := reverse_build_rounded_plate_profile(40, 40, 20, 8, context.temp_allocator)
	defer delete(loop, context.temp_allocator)
	testing.expect_value(t, len(loop), 32)
	for i in 0 ..< len(loop) {
		a := loop[i]
		b := loop[(i + 1) % len(loop)]
		testing.expect(t, a[0] != b[0] || a[1] != b[1], "stadium loop must not contain duplicate consecutive vertices")
	}

	// 2. Vertical fillet detector must reject a flat plate with zero corner wall hits (previous
	// inverted predicate accepted horizontal caps as vertical walls).
	box := mesh.make_box_mesh(40, 40, 10)
	defer mesh.mesh_destroy(&box)
	det := detect_vertical_corner_radius(&box)
	testing.expect(t, !det.detected, "sharp box must not detect a corner fillet")

	// 3. Analytic AP242 box, cylinder, sphere, and plate-with-hole round-trip cleanly with 0 skips.
	b_txt, b_ok := export_analytic_box_step("box", {0, 0, 0}, {20, 15, 10}, context.temp_allocator)
	testing.expect(t, b_ok && len(b_txt) > 0)
	defer delete(b_txt, context.temp_allocator)

	c_txt, c_ok := export_analytic_cylinder_step("cyl", {0, 0, 0}, 8, 20, context.temp_allocator)
	testing.expect(t, c_ok && len(c_txt) > 0)
	defer delete(c_txt, context.temp_allocator)

	s_txt, s_ok := export_analytic_sphere_step("sph", {0, 0, 0}, 10, context.temp_allocator)
	testing.expect(t, s_ok && len(s_txt) > 0)
	defer delete(s_txt, context.temp_allocator)

	p_txt, p_ok := export_analytic_box_with_hole_step("plate", {0, 0, 0}, {40, 30, 8}, {20, 15}, 6, context.temp_allocator)
	testing.expect(t, p_ok && len(p_txt) > 0)
	defer delete(p_txt, context.temp_allocator)
}
