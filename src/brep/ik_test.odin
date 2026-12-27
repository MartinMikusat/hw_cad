package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// Builds the planar two-link arm used by several IK tests: world -> base -> shoulder -> elbow ->
// tool, with the 80 mm tool offset carried by a fixed joint so the tip is the 3rd link origin.
@(private = "file")
ik_test_planar_arm :: proc() -> [4]Joint_Spec {
	return {
		{name = "base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "shoulder", kind = .Revolute, parent_idx = 0, child_idx = 1, axis = {0, 0, 1}, angle_rad = 0.3},
		{name = "elbow", kind = .Revolute, parent_idx = 1, child_idx = 2, origin = {100, 0, 0}, axis = {0, 0, 1}, angle_rad = -0.2},
		{name = "tool", kind = .Fixed, parent_idx = 2, child_idx = 3, origin = {80, 0, 0}},
	}
}

// Rebuilds the chain from returned joint values and reports the FK tip position, so every test
// checks the solver against the same forward model it optimizes.
@(private = "file")
ik_test_tip :: proc(joints: []Joint_Spec, values: []f64, tip_idx: int) -> (p: [3]f64, ok: bool) {
	if len(joints) != len(values) { return {}, false }
	work := make([]Joint_Spec, len(joints), context.temp_allocator)
	defer delete(work, context.temp_allocator)
	copy(work, joints)
	for i := 0; i < len(work); i += 1 {
		work[i].angle_rad = values[i]
		work[i].offset_mm = values[i]
	}
	world, _, solved := solve_kinematic_fk(tip_idx + 1, work, context.temp_allocator)
	if !solved { return {}, false }
	defer delete(world, context.temp_allocator)
	p = {world[tip_idx].m[0][3], world[tip_idx].m[1][3], world[tip_idx].m[2][3]}
	return p, asm_triple_finite(p)
}

@(private = "file")
ik_test_dist :: proc(a, b: [3]f64) -> f64 {
	d := a - b
	return math.sqrt(d[0]*d[0] + d[1]*d[1] + d[2]*d[2])
}

@(test)
test_ik_two_link_planar_arm :: proc(t: ^testing.T) {
	joints := ik_test_planar_arm()
	before := joints
	target := [3]f64{120, 60, 0}
	res, msg, ok := solve_kinematic_ik(4, joints[:], 3, target)
	defer ik_result_destroy(&res)
	testing.expect(t, ok, msg)
	if !ok { return }
	testing.expect(t, res.converged, "two-link arm target must be reachable")
	testing.expect(t, asm_finite(res.err_mm) && res.err_mm < 1e-2)
	testing.expect_value(t, len(res.joint_values), 4)
	testing.expect(t, joints == before, "solver must not mutate the caller's joint slice")

	tip, fk_ok := ik_test_tip(joints[:], res.joint_values, 3)
	testing.expect(t, fk_ok)
	if fk_ok { testing.expect(t, ik_test_dist(tip, target) < 1e-2) }
	// The fixed joints carry no motion, so their returned values stay zero.
	testing.expect_value(t, res.joint_values[0], 0.0)
	testing.expect_value(t, res.joint_values[3], 0.0)
}

@(test)
test_ik_mixed_revolute_prismatic :: proc(t: ^testing.T) {
	// Telescoping arm tilted so the reachable cone passes through the target direction.
	joints := [?]Joint_Spec{
		{name = "base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{
			name = "shoulder",
			kind = .Revolute,
			parent_idx = 0,
			child_idx = 1,
			axis = {0, 0, 1},
			angle_rad = 0.4,
			limit_min = -math.PI,
			limit_max = math.PI,
		},
		{
			name = "telescope",
			kind = .Prismatic,
			parent_idx = 1,
			child_idx = 2,
			axis = {0, 130, 50},
			offset_mm = 60,
			limit_min = 0,
			limit_max = 200,
		},
	}
	target := [3]f64{0, 130, 50}
	res, msg, ok := solve_kinematic_ik(3, joints[:], 2, target)
	defer ik_result_destroy(&res)
	testing.expect(t, ok, msg)
	if !ok { return }
	testing.expect(t, res.converged, "mixed target must be reachable")
	testing.expect(t, asm_finite(res.err_mm) && res.err_mm < 1e-2)

	tip, fk_ok := ik_test_tip(joints[:], res.joint_values, 2)
	testing.expect(t, fk_ok)
	if fk_ok { testing.expect(t, ik_test_dist(tip, target) < 1e-2) }
	// Prismatic travel must stay inside the configured limits.
	testing.expect(t, res.joint_values[2] >= 0 && res.joint_values[2] <= 200)
	testing.expect(t, res.joint_values[1] >= -math.PI && res.joint_values[1] <= math.PI)
}

@(test)
test_ik_unreachable_target_and_limits :: proc(t: ^testing.T) {
	joints := ik_test_planar_arm()
	// Tight joint limits keep the 500 mm target out of reach; the solver must report that.
	joints[1].limit_min = -0.5
	joints[1].limit_max = 0.5
	joints[2].limit_min = -0.5
	joints[2].limit_max = 0.5
	res, msg, ok := solve_kinematic_ik(4, joints[:], 3, [3]f64{500, 0, 0})
	defer ik_result_destroy(&res)
	testing.expect(t, ok, msg)
	if !ok { return }
	testing.expect(t, !res.converged, "500 mm target is outside the limited workspace")
	testing.expect(t, asm_finite(res.err_mm))
	testing.expect(t, res.err_mm > DEFAULT_IK_OPTIONS.pos_tol_mm)
	testing.expect_value(t, len(res.joint_values), 4)
	for v, i in res.joint_values {
		testing.expect(t, asm_finite(v))
		if joints[i].limit_max > joints[i].limit_min {
			testing.expect(t, v >= joints[i].limit_min && v <= joints[i].limit_max)
		}
	}
}

@(test)
test_ik_invalid_inputs_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	joints := ik_test_planar_arm()
	bad_target := [3]f64{math.nan_f64(), 0, 0}
	res_bounds, bounds_msg, bounds_ok := solve_kinematic_ik(4, joints[:], 9, [3]f64{10, 10, 10}, DEFAULT_IK_OPTIONS, alloc)
	if bounds_ok { ik_result_destroy(&res_bounds, alloc) }
	testing.expect(t, !bounds_ok && strings.contains(bounds_msg, "Target link"))

	res_nan, nan_msg, nan_ok := solve_kinematic_ik(4, joints[:], 3, bad_target, DEFAULT_IK_OPTIONS, alloc)
	if nan_ok { ik_result_destroy(&res_nan, alloc) }
	testing.expect(t, !nan_ok && strings.contains(nan_msg, "finite"))

	cyclic := [?]Joint_Spec{
		{parent_idx = 0, child_idx = 1},
		{parent_idx = 1, child_idx = 0},
	}
	zero := [3]f64{0, 0, 0}
	res_cycle, cycle_msg, cycle_ok := solve_kinematic_ik(2, cyclic[:], 0, zero, DEFAULT_IK_OPTIONS, alloc)
	if cycle_ok { ik_result_destroy(&res_cycle, alloc) }
	testing.expect(t, !cycle_ok && strings.contains(cycle_msg, "cycle"))

	// Rejected requests must not leave scratch buffers behind either.
	testing.expect_value(t, len(tracker.allocation_map), 0)

	reachable := [3]f64{120, 60, 0}
	res, msg, ok := solve_kinematic_ik(4, joints[:], 3, reachable, DEFAULT_IK_OPTIONS, alloc)
	testing.expect(t, ok, msg)
	if ok {
		testing.expect(t, len(res.joint_values) > 0)
		ik_result_destroy(&res, alloc)
		testing.expect(t, len(res.joint_values) == 0)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
}
