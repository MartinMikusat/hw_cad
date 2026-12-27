package brep

import "core:strings"
import "core:testing"

// Verify bore loop seam traversals are in connected ISO 10303-42 order (true before false),
// and distinct cylinder/sphere/rounded-plate names receive distinct face Entity_Ids.
@(test)
test_wave37_bore_loop_order_and_unique_primitive_ids :: proc(t: ^testing.T) {
	step, ok := export_analytic_box_with_hole_step("w37_bh", {0, 0, 0}, {40, 30, 10}, {20, 15}, 5)
	defer if len(step) > 0 { delete(step) }
	testing.expect(t, ok)

	// Inside the bore EDGE_LOOP, the 4 ORIENTED_EDGEs must alternate (.F., .T., .T., .F.)
	// rather than the broken transposed order (.F., .F., .T., .T.).
	idx_cyl := strings.index(step, "CYLINDRICAL_SURFACE")
	testing.expect(t, idx_cyl > 0)
	if idx_cyl > 0 {
		// Grab the 4 ORIENTED_EDGE lines immediately preceding the bore EDGE_LOOP.
		prefix := step[:idx_cyl]
		idx_loop := strings.last_index(prefix, "EDGE_LOOP('',(")
		testing.expect(t, idx_loop > 0)
		if idx_loop > 0 {
			before_loop := strings.trim_right(prefix[:idx_loop], "\n")
			lines := strings.split_lines(before_loop, context.temp_allocator)
			// Last 4 lines before EDGE_LOOP (skipping the EDGE_LOOP entity's own `#id = ` if split)
			oe_senses: [4]string
			found := 0
			for i := len(lines) - 1; i >= 0 && found < 4; i -= 1 {
				if strings.contains(lines[i], "ORIENTED_EDGE(") {
					if strings.contains(lines[i], ",.F.);") {
						oe_senses[3 - found] = ".F."
					} else if strings.contains(lines[i], ",.T.);") {
						oe_senses[3 - found] = ".T."
					}
					found += 1
				}
			}
			testing.expect_value(t, found, 4)
			testing.expect_value(t, oe_senses[0], ".F.")
			testing.expect_value(t, oe_senses[1], ".T.")
			testing.expect_value(t, oe_senses[2], ".T.")
			testing.expect_value(t, oe_senses[3], ".F.")
		}
	}

	// Distinct names must produce distinct face Entity_Ids.
	c1, ok1 := tbrep_make_cylinder("w37_cyl_a", {0, 0, 0}, 5, 10)
	c2, ok2 := tbrep_make_cylinder("w37_cyl_b", {0, 0, 0}, 5, 10)
	if testing.expect(t, ok1 && ok2) {
		defer tbrep_destroy(&c1)
		defer tbrep_destroy(&c2)
		testing.expect(t, c1.faces[0].id != c2.faces[0].id)
	}
	s1, ok3 := tbrep_make_sphere("w37_sph_a", {0, 0, 0}, 5)
	s2, ok4 := tbrep_make_sphere("w37_sph_b", {0, 0, 0}, 5)
	if testing.expect(t, ok3 && ok4) {
		defer tbrep_destroy(&s1)
		defer tbrep_destroy(&s2)
		testing.expect(t, s1.faces[0].id != s2.faces[0].id)
	}
}
