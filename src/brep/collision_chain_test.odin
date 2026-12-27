package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

// Role: Verify kinematic chain self-collision screening: clear versus folded poses, the
// parent/child adjacency filter, typed error paths and allocator ownership.
// Wiring: Exercises check_kinematic_chain_collisions against solve_kinematic_fk poses and
// mesh.bvh_interference narrow-phase results.

// chain_test_box_mesh builds an axis-aligned, outward-wound box mesh so the tests own plain
// geometry with no document or solid dependency. Two triangles share a vertex only by value, which
// is enough for exact SAT interference.
@(private = "file")
chain_test_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
	corners := [8][3]f32{
		{lo[0], lo[1], lo[2]},
		{hi[0], lo[1], lo[2]},
		{hi[0], hi[1], lo[2]},
		{lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]},
		{hi[0], lo[1], hi[2]},
		{hi[0], hi[1], hi[2]},
		{lo[0], hi[1], hi[2]},
	}
	faces := [36]int{
		0, 3, 2, 0, 2, 1, // -z
		4, 5, 6, 4, 6, 7, // +z
		0, 1, 5, 0, 5, 4, // -y
		3, 7, 6, 3, 6, 2, // +y
		0, 4, 7, 0, 7, 3, // -x
		1, 2, 6, 1, 6, 5, // +x
	}
	tris := make([][3][3]f32, 12, allocator)
	defer delete(tris, allocator)
	for t in 0 ..< 12 {
		for k in 0 ..< 3 {
			tris[t][k] = corners[faces[t * 3 + k]]
		}
	}
	return mesh.mesh_from_triangles(tris, allocator)
}

// chain_test_straight_joints lays three 100 mm links end to end along +X.
@(private = "file")
chain_test_straight_joints :: proc() -> [3]Joint_Spec {
	return [3]Joint_Spec{
		{name = "base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "elbow", kind = .Fixed, parent_idx = 0, child_idx = 1, origin = {100, 0, 0}},
		{name = "wrist", kind = .Fixed, parent_idx = 1, child_idx = 2, origin = {100, 0, 0}},
	}
}

@(test)
test_chain_collision_clear_arm :: proc(t: ^testing.T) {
	lo := [3]f32{0, -5, -5}
	hi := [3]f32{100, 5, 5}
	links := [3]mesh.Tri_Mesh{
		chain_test_box_mesh(lo, hi),
		chain_test_box_mesh(lo, hi),
		chain_test_box_mesh(lo, hi),
	}
	defer {
		for &m in links { mesh.mesh_destroy(&m) }
	}
	ptrs := [?]^mesh.Tri_Mesh{&links[0], &links[1], &links[2]}

	// Straight arm: link 0 spans x in [0, 100], link 1 [100, 200], link 2 [200, 300]. Only the
	// non-adjacent pair (0, 2) is screened, and it is far apart.
	joints := chain_test_straight_joints()
	report, msg, ok := check_kinematic_chain_collisions(ptrs[:], joints[:])
	defer chain_collision_report_destroy(&report)
	testing.expect(t, ok, msg)
	testing.expect_value(t, report.checked_pairs, 1)
	testing.expect_value(t, len(report.colliding), 0)
}

@(test)
test_chain_collision_folded_self_hit :: proc(t: ^testing.T) {
	lo := [3]f32{0, -5, -5}
	hi := [3]f32{100, 5, 5}
	links := [3]mesh.Tri_Mesh{
		chain_test_box_mesh(lo, hi),
		chain_test_box_mesh(lo, hi),
		chain_test_box_mesh(lo, hi),
	}
	defer {
		for &m in links { mesh.mesh_destroy(&m) }
	}
	ptrs := [?]^mesh.Tri_Mesh{&links[0], &links[1], &links[2]}

	// Two 180 degree folds about +Z: the arm doubles back over the base, so link 2 lands on link 0
	// while the adjacent pairs (0, 1) and (1, 2) stay filtered out.
	joints := [?]Joint_Spec{
		{name = "base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "elbow", kind = .Revolute, parent_idx = 0, child_idx = 1, origin = {100, 0, 0}, axis = {0, 0, 1}, angle_rad = math.PI},
		{name = "wrist", kind = .Revolute, parent_idx = 1, child_idx = 2, origin = {100, 0, 0}, axis = {0, 0, 1}, angle_rad = math.PI},
	}
	report, msg, ok := check_kinematic_chain_collisions(ptrs[:], joints[:])
	defer chain_collision_report_destroy(&report)
	testing.expect(t, ok, msg)
	testing.expect_value(t, report.checked_pairs, 1)
	if !testing.expect_value(t, len(report.colliding), 1) {
		return
	}
	hit := report.colliding[0]
	testing.expect_value(t, hit.link_a, 0)
	testing.expect_value(t, hit.link_b, 2)
	testing.expect(t, hit.intersect_tris > 0, "folded links must report clashing triangles")
}

@(test)
test_chain_collision_ignore_adjacent_toggle :: proc(t: ^testing.T) {
	lo := [3]f32{0, -5, -5}
	hi := [3]f32{100, 5, 5}
	links := [2]mesh.Tri_Mesh{
		chain_test_box_mesh(lo, hi),
		chain_test_box_mesh(lo, hi),
	}
	defer {
		for &m in links { mesh.mesh_destroy(&m) }
	}
	ptrs := [?]^mesh.Tri_Mesh{&links[0], &links[1]}

	// Both links sit at the same pose, so they fully interpenetrate. They are parent and child, so
	// the only thing separating "clear" from "colliding" is the adjacency filter.
	joints := [?]Joint_Spec{
		{name = "base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "stacked", kind = .Fixed, parent_idx = 0, child_idx = 1},
	}

	filtered, filtered_msg, filtered_ok := check_kinematic_chain_collisions(ptrs[:], joints[:], true)
	defer chain_collision_report_destroy(&filtered)
	testing.expect(t, filtered_ok, filtered_msg)
	testing.expect_value(t, filtered.checked_pairs, 0)
	testing.expect_value(t, len(filtered.colliding), 0)

	raw, raw_msg, raw_ok := check_kinematic_chain_collisions(ptrs[:], joints[:], false)
	defer chain_collision_report_destroy(&raw)
	testing.expect(t, raw_ok, raw_msg)
	testing.expect_value(t, raw.checked_pairs, 1)
	testing.expect_value(t, len(raw.colliding), 1)
	if len(raw.colliding) == 1 {
		testing.expect_value(t, raw.colliding[0].link_a, 0)
		testing.expect_value(t, raw.colliding[0].link_b, 1)
		testing.expect(t, raw.colliding[0].intersect_tris > 0, "stacked links must report clashing triangles")
	}
}

@(test)
test_chain_collision_errors_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	lo := [3]f32{0, -5, -5}
	hi := [3]f32{100, 5, 5}
	links := [3]mesh.Tri_Mesh{
		chain_test_box_mesh(lo, hi, alloc),
		chain_test_box_mesh(lo, hi, alloc),
		chain_test_box_mesh(lo, hi, alloc),
	}
	ptrs := [?]^mesh.Tri_Mesh{&links[0], &links[1], &links[2]}

	// Every link needs one incoming joint: a short joint list is a typed rejection, not a crash.
	short := [?]Joint_Spec{
		{name = "base", kind = .Fixed, parent_idx = -1, child_idx = 0},
	}
	short_report, short_msg, short_ok := check_kinematic_chain_collisions(ptrs[:], short[:], true, alloc)
	chain_collision_report_destroy(&short_report, alloc)
	testing.expect(t, !short_ok)
	testing.expect(t, strings.contains(short_msg, "Joint"))
	testing.expect_value(t, len(short_report.colliding), 0)

	// A joint cycle is rejected by the shared FK solver and keeps its own typed message.
	cyclic := [?]Joint_Spec{
		{name = "spin_a", kind = .Fixed, parent_idx = 1, child_idx = 0},
		{name = "spin_b", kind = .Fixed, parent_idx = 0, child_idx = 1},
	}
	cycle_report, cycle_msg, cycle_ok := check_kinematic_chain_collisions(ptrs[:2], cyclic[:], true, alloc)
	chain_collision_report_destroy(&cycle_report, alloc)
	testing.expect(t, !cycle_ok)
	testing.expect(t, strings.contains(cycle_msg, "cycle"))

	// A well-formed chain must free the posed meshes, the BVHs and the report slice.
	joints := chain_test_straight_joints()
	report, msg, ok := check_kinematic_chain_collisions(ptrs[:], joints[:], true, alloc)
	testing.expect(t, ok, msg)
	testing.expect_value(t, report.checked_pairs, 1)
	chain_collision_report_destroy(&report, alloc)
	// Destroying twice must stay a no-op rather than a double free.
	chain_collision_report_destroy(&report, alloc)

	// The link meshes were the only other live allocations, so everything must be back to zero.
	for &m in links { mesh.mesh_destroy(&m) }

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
