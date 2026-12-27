package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

// Role: End-to-end robotics kinematics parity suite covering mates.odin (FK + URDF export),
//       ik.odin (damped-least-squares position IK) and collision_chain.odin (self-collision
//       screening), all against closed-form planar-arm geometry and allocator accounting.
// Wiring: Drives solve_kinematic_fk, export_assembly_urdf, solve_kinematic_ik and
//         check_kinematic_chain_collisions with kp_-prefixed fixtures so nothing in package
//         brep is shadowed.
//
// Reference geometry: a 3R planar arm in the z = 0 plane with link lengths L1 = 100 mm,
// L2 = 80 mm and L3 = 50 mm. Three revolute joints about +Z set the joint angles and a trailing
// Fixed joint carries the tool frame to the tip, so link 3's frame origin IS the tip point.

KP_L1 :: 100.0
KP_L2 :: 80.0
KP_L3 :: 50.0

// Exact analytic tip position of the 3R arm: the sum of the three rotated link vectors.
@(private = "file")
kp_planar_tip :: proc(t1, t2, t3: f64) -> [3]f64 {
	return {
		KP_L1 * math.cos(t1) + KP_L2 * math.cos(t1 + t2) + KP_L3 * math.cos(t1 + t2 + t3),
		KP_L1 * math.sin(t1) + KP_L2 * math.sin(t1 + t2) + KP_L3 * math.sin(t1 + t2 + t3),
		0,
	}
}

@(private = "file")
kp_deg :: proc(degrees: f64) -> f64 {
	return degrees * math.PI / 180.0
}

// kp_planar_arm_joints builds the 4-link / 4-joint chain (one incoming joint per link, base
// attached to world) that places link 3's frame origin at the analytic tip.
@(private = "file")
kp_planar_arm_joints :: proc(t1, t2, t3: f64) -> [4]Joint_Spec {
	return [4]Joint_Spec{
		{name = "kp_shoulder", kind = .Revolute, parent_idx = -1, child_idx = 0, axis = {0, 0, 1}, angle_rad = t1},
		{name = "kp_elbow", kind = .Revolute, parent_idx = 0, child_idx = 1, origin = {KP_L1, 0, 0}, axis = {0, 0, 1}, angle_rad = t2},
		{name = "kp_wrist", kind = .Revolute, parent_idx = 1, child_idx = 2, origin = {KP_L2, 0, 0}, axis = {0, 0, 1}, angle_rad = t3},
		{name = "kp_tip", kind = .Fixed, parent_idx = 2, child_idx = 3, origin = {KP_L3, 0, 0}},
	}
}

// kp_translation reads the world-frame origin of a pose matrix (column-major translation column).
@(private = "file")
kp_translation :: proc(m: Mat4_F64) -> [3]f64 {
	return {m.m[0][3], m.m[1][3], m.m[2][3]}
}

// kp_count counts non-overlapping occurrences of `needle`, so tag balance can be asserted on the
// exported XML without a parser dependency.
@(private = "file")
kp_count :: proc(s, needle: string) -> int {
	if len(needle) == 0 { return 0 }
	n := 0
	rest := s
	for {
		i := strings.index(rest, needle)
		if i < 0 { break }
		n += 1
		rest = rest[i + len(needle):]
	}
	return n
}

@(test)
test_kp_3r_fk_and_urdf :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	t1 := kp_deg(30)
	t2 := kp_deg(45)
	t3 := kp_deg(-30)

	joints := kp_planar_arm_joints(t1, t2, t3)
	world, msg, ok := solve_kinematic_fk(4, joints[:], context.temp_allocator)
	if !testing.expect(t, ok, msg) { return }

	// Primary FK parity: the tip frame must land on the closed-form position.
	want := kp_planar_tip(t1, t2, t3)
	got := kp_translation(world[3])
	for axis in 0 ..< 3 {
		delta := abs(got[axis] - want[axis])
		testing.expectf(t, delta < 1e-6, "tip axis %d off by %v mm (want %v, got %v)", axis, delta, want[axis], got[axis])
	}
	// Intermediate frames must agree too: the elbow frame sits at L1 rotated by t1 only.
	elbow := kp_translation(world[1])
	testing.expectf(t, abs(elbow[0] - KP_L1 * math.cos(t1)) < 1e-9, "elbow x mismatch: %v", elbow[0])
	testing.expectf(t, abs(elbow[1] - KP_L1 * math.sin(t1)) < 1e-9, "elbow y mismatch: %v", elbow[1])

	// URDF export of the same chain: tags must balance and the document must be well formed.
	links := [4]string{"kp_link1", "kp_link2", "kp_link3", "kp_tip"}
	xml, exported := export_assembly_urdf("kp_3r_arm", links[:], joints[:], context.temp_allocator)
	if !testing.expect(t, exported, "URDF export of a valid 3R chain must succeed") { return }

	testing.expect_value(t, kp_count(xml, "<robot "), 1)
	testing.expect_value(t, kp_count(xml, "</robot>"), 1)
	// The exporter also emits the synthetic `world` root link, so link elements outnumber the
	// declared links by one.
	testing.expect_value(t, kp_count(xml, "<link "), len(links) + 1)
	testing.expect_value(t, kp_count(xml, "</link>"), 0) // links are self-closing
	testing.expect_value(t, kp_count(xml, "<joint "), len(joints))
	testing.expect_value(t, kp_count(xml, "</joint>"), len(joints))
	testing.expect(t, strings.has_prefix(xml, "<robot name=\"kp_3r_arm\">"), "robot element must open the document")
	testing.expect(t, strings.has_suffix(xml, "</robot>\n"), "robot element must close the document")
	// Unbounded revolute joints export as continuous joints, never as locked ones.
	testing.expect_value(t, kp_count(xml, "type=\"continuous\""), 3)
	testing.expect_value(t, kp_count(xml, "type=\"fixed\""), 1)
	for name in links {
		testing.expectf(t, strings.contains(xml, name), "link name %s must appear in the export", name)
	}
}

// KP_IK_OPTS gives the solver enough iterations to close a sub-0.1 mm residual from a zero seed.
KP_IK_OPTS :: IK_Options{max_iters = 256, pos_tol_mm = 1e-4, damping = 1.0, step_size = 1.0, fd_eps = 1e-5}

@(test)
test_kp_ik_multi_target_convergence :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	// Four reachable interior poses generated by the closed form itself, so every target is
	// exactly attainable by the chain.
	seed_angles := [4][3]f64{
		{10, 20, 10},
		{45, -30, 25},
		{-35, 55, -20},
		{70, 40, -60},
	}
	for triple in seed_angles {
		target := kp_planar_tip(kp_deg(triple[0]), kp_deg(triple[1]), kp_deg(triple[2]))
		joints := kp_planar_arm_joints(0, 0, 0)
		res, msg, ok := solve_kinematic_ik(4, joints[:], 3, target, KP_IK_OPTS, context.temp_allocator)
		if !testing.expect(t, ok, msg) { continue }
		testing.expectf(t, res.converged, "IK must converge for reachable target %v", target)
		testing.expectf(t, res.err_mm <= 0.1, "reported residual %v mm exceeds 0.1 mm for %v", res.err_mm, target)
		testing.expect_value(t, len(res.joint_values), 4)

		// Independent verification: re-run the closed form on the solved angles and compare.
		if len(res.joint_values) == 4 {
			v := res.joint_values
			for value in v {
				testing.expectf(t, asm_finite(value), "solved joint value must be finite, got %v", value)
			}
			solved_tip := kp_planar_tip(v[0], v[1], v[2])
			delta := solved_tip - target
			dist := math.sqrt(delta[0]*delta[0] + delta[1]*delta[1] + delta[2]*delta[2])
			testing.expectf(t, dist <= 0.1, "solved tip is %v mm from target %v", dist, target)
			testing.expect(t, abs(v[3]) == 0, "the Fixed tip joint must hold no coordinate")
		}
		ik_result_destroy(&res, context.temp_allocator)
	}

	// Far unreachable target: the solver must report non-convergence cleanly, with finite state.
	far := [3]f64{5000, 5000, 0}
	joints := kp_planar_arm_joints(0, 0, 0)
	res, msg, ok := solve_kinematic_ik(4, joints[:], 3, far, KP_IK_OPTS, context.temp_allocator)
	defer ik_result_destroy(&res, context.temp_allocator)
	if !testing.expect(t, ok, msg) { return }
	testing.expect(t, !res.converged, "an unreachable target must never claim convergence")
	testing.expect(t, asm_finite(res.err_mm), "residual must stay finite for an unreachable target")
	testing.expect(t, res.err_mm > 100, "residual must stay large for an unreachable target")
	testing.expect_value(t, len(res.joint_values), 4)
	for value in res.joint_values {
		testing.expectf(t, asm_finite(value), "joint value must stay finite, got %v", value)
	}
}

// kp_box_mesh builds an outward-wound axis-aligned box, so the tests own plain geometry with no
// document or solid dependency.
@(private = "file")
kp_box_mesh :: proc(lo, hi: [3]f32, allocator: mem.Allocator) -> mesh.Tri_Mesh {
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
	for tri in 0 ..< 12 {
		for k in 0 ..< 3 {
			tris[tri][k] = corners[faces[tri * 3 + k]]
		}
	}
	return mesh.mesh_from_triangles(tris, allocator)
}

// kp_chain_straight_joints lays three 100 mm boxes end to end along +X with no joint motion.
@(private = "file")
kp_chain_straight_joints :: proc() -> [3]Joint_Spec {
	return [3]Joint_Spec{
		{name = "kp_base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "kp_mid", kind = .Fixed, parent_idx = 0, child_idx = 1, origin = {100, 0, 0}},
		{name = "kp_out", kind = .Fixed, parent_idx = 1, child_idx = 2, origin = {100, 0, 0}},
	}
}

// kp_chain_folded_joints folds twice by 180 degrees, so link 2 doubles back onto link 0.
@(private = "file")
kp_chain_folded_joints :: proc() -> [3]Joint_Spec {
	return [3]Joint_Spec{
		{name = "kp_base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "kp_mid", kind = .Revolute, parent_idx = 0, child_idx = 1, origin = {100, 0, 0}, axis = {0, 0, 1}, angle_rad = math.PI},
		{name = "kp_out", kind = .Revolute, parent_idx = 1, child_idx = 2, origin = {100, 0, 0}, axis = {0, 0, 1}, angle_rad = math.PI},
	}
}

// kp_collision_probe owns every allocation it makes and releases all of them before returning, so
// the caller can assert leak freedom on the tracker without ordering hazards against `defer`.
@(private = "file")
kp_collision_probe :: proc(
	alloc: mem.Allocator,
) -> (
	straight_hits: int,
	straight_checked: int,
	folded_hits: int,
	folded_checked: int,
	folded_tris: int,
	folded_a: int,
	folded_b: int,
	ok: bool,
	msg: string,
) {
	lo := [3]f32{0, -5, -5}
	hi := [3]f32{100, 5, 5}
	links := [3]mesh.Tri_Mesh{
		kp_box_mesh(lo, hi, alloc),
		kp_box_mesh(lo, hi, alloc),
		kp_box_mesh(lo, hi, alloc),
	}
	defer {
		for &m in links { mesh.mesh_destroy(&m) }
	}
	ptrs := [3]^mesh.Tri_Mesh{&links[0], &links[1], &links[2]}

	// Straight arm: pair (0, 2) is the only screened pair and the boxes are 100 mm apart.
	straight := kp_chain_straight_joints()
	straight_report, straight_msg, straight_ok := check_kinematic_chain_collisions(ptrs[:], straight[:], true, alloc)
	defer chain_collision_report_destroy(&straight_report, alloc)
	if !straight_ok {
		msg = straight_msg
		return
	}
	straight_checked = straight_report.checked_pairs
	straight_hits = len(straight_report.colliding)

	// Folded arm: link 2 lands on link 0, while the adjacent pairs stay filtered out.
	folded := kp_chain_folded_joints()
	folded_report, folded_msg, folded_ok := check_kinematic_chain_collisions(ptrs[:], folded[:], true, alloc)
	defer chain_collision_report_destroy(&folded_report, alloc)
	if !folded_ok {
		msg = folded_msg
		return
	}
	folded_checked = folded_report.checked_pairs
	folded_hits = len(folded_report.colliding)
	if folded_hits > 0 {
		hit := folded_report.colliding[0]
		folded_tris = hit.intersect_tris
		folded_a = hit.link_a
		folded_b = hit.link_b
	}
	ok = true
	return
}

@(test)
test_kp_chain_self_collision_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	straight_hits, straight_checked, folded_hits, folded_checked, folded_tris, folded_a, folded_b, ok, msg := kp_collision_probe(alloc)
	if !testing.expect(t, ok, msg) { return }

	// A straight arm must never self-collide.
	testing.expect_value(t, straight_checked, 1)
	testing.expect_value(t, straight_hits, 0)

	// A tightly folded, overlapping arm must report exactly the (0, 2) clash.
	testing.expect_value(t, folded_checked, 1)
	if testing.expect_value(t, folded_hits, 1) {
		testing.expect_value(t, folded_a, 0)
		testing.expect_value(t, folded_b, 2)
		testing.expectf(t, folded_tris > 0, "folded links must report clashing triangles, got %d", folded_tris)
	}

	// The probe released everything it took: nothing may survive and no free may be unknown.
	for name, stats in tracker.allocation_map {
		testing.expectf(t, false, "leaked %v bytes from %v", stats.size, name)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
