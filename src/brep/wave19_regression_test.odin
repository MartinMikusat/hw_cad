package brep

import "core:testing"
import "hwcad:mesh"

// Wave 19 regression: overflow-sized tol_mm (1e200) must be rejected by heal_mesh_gaps,
// and overflow-sized normal ({1e200,0,0}) must be rejected by split_mesh_by_plane.
@(test)
test_heal_and_plane_split_overflow_guards :: proc(t: ^testing.T) {
	m := mesh.make_box_mesh(10, 10, 10)
	defer mesh.mesh_destroy(&m)

	_, _, hok := heal_mesh_gaps(&m, 1.0e200)
	testing.expect(t, !hok, "heal_mesh_gaps must reject tol_mm whose square overflows to +Inf")

	_, sok := split_mesh_by_plane(&m, {5, 5, 5}, {1.0e200, 0, 0})
	testing.expect(t, !sok, "split_mesh_by_plane must reject normal whose length overflows to +Inf")
}
