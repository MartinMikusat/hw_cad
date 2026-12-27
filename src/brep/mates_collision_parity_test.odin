package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

// Role: Analytical FK / DLS-IK / URDF-XML / self-collision parity suite for mates.odin, ik.odin and
//       collision_chain.odin, driven off closed-form planar-arm geometry under a tracking allocator.
// Wiring: Exercises solve_kinematic_fk, export_assembly_urdf, solve_kinematic_ik and
//         check_kinematic_chain_collisions. Every local symbol carries the kmc_ prefix so nothing in
//         package brep is shadowed and the sibling kp_ suite stays independent. Each helper owns and
//         releases all of its own allocations, so the outer @(test) procs assert leak freedom only
//         after the helper's defers have run.
//
// Reference geometry: a 2R planar arm with L1 = 100 mm and L2 = 60 mm in the z = 0 plane. Joint 0 is
// the world-anchored shoulder, joint 1 the elbow one L1 out along +X, and a trailing Fixed joint
// carries the tool frame to the tip, so link 2's frame origin IS the end-effector point.

KMC_L1 :: 100.0
KMC_L2 :: 60.0

// KMC_IK_OPTS gives the damped-least-squares solver enough iterations to close a sub-0.1 mm residual
// from a zero seed while keeping the per-iteration damping at its documented default.
KMC_IK_OPTS :: IK_Options{
	max_iters  = 256,
	pos_tol_mm = 1e-4,
	damping    = 1.0,
	step_size  = 1.0,
	fd_eps     = 1e-5,
}

@(private = "file")
kmc_deg :: proc(degrees: f64) -> f64 {
	return degrees * math.PI / 180.0
}

// kmc_translation reads the world-frame translation column of a pose matrix.
@(private = "file")
kmc_translation :: proc(m: Mat4_F64) -> [3]f64 {
	return {m.m[0][3], m.m[1][3], m.m[2][3]}
}

// kmc_planar_tip is the exact closed-form end-effector position of the 2R arm.
@(private = "file")
kmc_planar_tip :: proc(q1, q2: f64) -> [3]f64 {
	return {
		KMC_L1*math.cos(q1) + KMC_L2*math.cos(q1 + q2),
		KMC_L1*math.sin(q1) + KMC_L2*math.sin(q1 + q2),
		0,
	}
}

// kmc_two_link_joints builds the 3-link / 3-joint chain (one incoming joint per link, base attached
// to world) that places link 2's frame origin exactly at the analytic tip. Revolute joints stay
// unbounded (limit_min == limit_max), so no angle is clamped during the solve.
@(private = "file")
kmc_two_link_joints :: proc(q1, q2: f64) -> [3]Joint_Spec {
	return [3]Joint_Spec{
		{name = "kmc_shoulder", kind = .Revolute, parent_idx = -1, child_idx = 0, axis = {0, 0, 1}, angle_rad = q1},
		{name = "kmc_elbow", kind = .Revolute, parent_idx = 0, child_idx = 1, origin = {KMC_L1, 0, 0}, axis = {0, 0, 1}, angle_rad = q2},
		{name = "kmc_tip", kind = .Fixed, parent_idx = 1, child_idx = 2, origin = {KMC_L2, 0, 0}},
	}
}

// kmc_norm is the Euclidean norm of a 3-vector, used for residual and reach checks.
@(private = "file")
kmc_norm :: proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
}

// kmc_unit normalizes a non-degenerate vector so direction can be compared independently of reach.
@(private = "file")
kmc_unit :: proc(v: [3]f64) -> [3]f64 {
	n := kmc_norm(v)
	if !asm_finite(n) || n == 0 { return {} }
	return v / n
}

// kmc_count counts non-overlapping occurrences of `needle`, so tag balance and attribute counts can
// be asserted on exported XML without a parser dependency.
@(private = "file")
kmc_count :: proc(s, needle: string) -> int {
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

// kmc_fk_sweep checks analytic FK parity across 8 joint-angle pairs, including the identity pose,
// negative angles and a half-turn, at 1e-9 mm tolerance on every axis.
@(private = "file")
kmc_fk_sweep :: proc(t: ^testing.T, alloc: mem.Allocator) {
	angles := [8][2]f64{
		{0, 0},
		{kmc_deg(30), kmc_deg(45)},
		{kmc_deg(-25), kmc_deg(60)},
		{kmc_deg(90), 0},
		{kmc_deg(45), kmc_deg(-90)},
		{kmc_deg(135), kmc_deg(30)},
		{kmc_deg(-60), kmc_deg(-120)},
		{kmc_deg(180), kmc_deg(-45)},
	}

	for pair, i in angles {
		q1, q2 := pair[0], pair[1]
		joints := kmc_two_link_joints(q1, q2)
		world, msg, ok := solve_kinematic_fk(3, joints[:], alloc)
		if !testing.expectf(t, ok, "FK solve %d failed: %s", i, msg) { continue }

		shoulder := kmc_translation(world[0])
		elbow := kmc_translation(world[1])
		tip := kmc_translation(world[2])
		delete(world, alloc)

		want := kmc_planar_tip(q1, q2)
		for axis in 0 ..< 3 {
			delta := abs(tip[axis] - want[axis])
			testing.expectf(t, delta < 1e-9, "pair %d axis %d: FK off by %v mm (want %v, got %v)", i, axis, delta, want[axis], tip[axis])
		}

		// The shoulder frame is a pure rotation at the world origin, so it must stay at zero.
		for axis in 0 ..< 3 {
			testing.expectf(t, abs(shoulder[axis]) < 1e-12, "pair %d: shoulder frame must sit at the origin, axis %d = %v", i, axis, shoulder[axis])
		}

		// The elbow frame is one L1 link rotated by q1 only.
		testing.expectf(t, abs(elbow[0] - KMC_L1*math.cos(q1)) < 1e-9, "pair %d: elbow x = %v", i, elbow[0])
		testing.expectf(t, abs(elbow[1] - KMC_L1*math.sin(q1)) < 1e-9, "pair %d: elbow y = %v", i, elbow[1])

		// A planar arm never leaves z = 0 and never exceeds its fully extended reach.
		testing.expectf(t, abs(tip[2]) < 1e-12, "pair %d: tip must stay in the z = 0 plane, got %v", i, tip[2])
		testing.expectf(t, kmc_norm(tip) <= KMC_L1 + KMC_L2 + 1e-9, "pair %d: tip reach %v exceeds L1 + L2", i, kmc_norm(tip))
	}
}

// kmc_ik_probe solves one reachable target (must land within 0.1 mm, verified twice) and two
// unreachable targets (must stay finite and point the arm straight at the target).
@(private = "file")
kmc_ik_probe :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Reachable interior pose generated by the closed form itself, so the target is exactly
	// attainable by the chain.
	target := kmc_planar_tip(kmc_deg(35), kmc_deg(50))
	seed := kmc_two_link_joints(0, 0)
	res, msg, ok := solve_kinematic_ik(3, seed[:], 2, target, KMC_IK_OPTS, alloc)
	if !testing.expect(t, ok, msg) { return }

	converged := res.converged
	err_mm := res.err_mm
	value_count := len(res.joint_values)
	v0, v1, v2 := 0.0, 0.0, 0.0
	if value_count == 3 {
		v0 = res.joint_values[0]
		v1 = res.joint_values[1]
		v2 = res.joint_values[2]
	}
	ik_result_destroy(&res, alloc)

	testing.expect(t, converged, "IK must converge for a reachable target")
	testing.expectf(t, err_mm < 0.1, "reported IK residual %v mm exceeds 0.1 mm", err_mm)
	if !testing.expect_value(t, value_count, 3) { return }
	testing.expectf(t, asm_finite(v0) && asm_finite(v1) && asm_finite(v2), "solved coordinates must be finite, got %v %v %v", v0, v1, v2)
	testing.expectf(t, abs(v2) == 0, "the Fixed tip joint must hold no coordinate, got %v", v2)

	// Independent verification: rebuild the chain from the solved coordinates and re-solve FK.
	verified := kmc_two_link_joints(v0, v1)
	vworld, vmsg, vok := solve_kinematic_fk(3, verified[:], alloc)
	if !testing.expect(t, vok, vmsg) { return }
	reached := kmc_translation(vworld[2])
	delete(vworld, alloc)
	testing.expectf(t, kmc_norm(reached - target) < 0.1, "re-solved tip %v is not within 0.1 mm of target %v", reached, target)

	// Unreachable targets: the residual cannot be closed, but the solver must still return bounded
	// finite coordinates and leave the arm stretched straight toward the target.
	unreachable := [2][3]f64{
		{5000, 0, 0},
		{0, 5000, 0},
	}
	for far, i in unreachable {
		seed_far := kmc_two_link_joints(0, 0)
		far_res, far_msg, far_ok := solve_kinematic_ik(3, seed_far[:], 2, far, KMC_IK_OPTS, alloc)
		if !testing.expectf(t, far_ok, "unreachable solve %d failed: %s", i, far_msg) { continue }

		far_converged := far_res.converged
		far_err := far_res.err_mm
		far_count := len(far_res.joint_values)
		f0, f1 := 0.0, 0.0
		if far_count == 3 {
			f0 = far_res.joint_values[0]
			f1 = far_res.joint_values[1]
		}
		ik_result_destroy(&far_res, alloc)

		testing.expectf(t, !far_converged, "unreachable target %v must never claim convergence", far)
		testing.expectf(t, asm_finite(far_err), "unreachable residual must stay finite, got %v", far_err)
		testing.expectf(t, far_err > KMC_L1 + KMC_L2, "unreachable residual %v must exceed the arm's reach", far_err)
		if !testing.expectf(t, far_count == 3, "unreachable solve %d must still report one value per joint", i) { continue }

		// Bounded, finite joint angles: a limit-free revolute pair may not run away or go NaN/Inf.
		solved_pair := [2]f64{f0, f1}
		for value, k in solved_pair {
			testing.expectf(t, asm_finite(value), "unreachable solve %d joint %d is not finite: %v", i, k, value)
			testing.expectf(t, abs(value) < 1.0e6, "unreachable solve %d joint %d ran away: %v rad", i, k, value)
		}

		// The end-effector must point straight toward the unreachable target and sit at full reach.
		tip := kmc_planar_tip(f0, f1)
		tip_dir := kmc_unit(tip)
		want_dir := kmc_unit(far)
		align := tip_dir[0]*want_dir[0] + tip_dir[1]*want_dir[1] + tip_dir[2]*want_dir[2]
		testing.expectf(t, align > 0.95, "unreachable solve %d: arm points along %v instead of %v (alignment %v)", i, tip_dir, want_dir, align)
		reach := kmc_norm(tip)
		testing.expectf(t, reach > KMC_L1 + KMC_L2 - 2.0, "unreachable solve %d: arm only reaches %v mm of %v mm", i, reach, KMC_L1 + KMC_L2)
		testing.expectf(t, reach <= KMC_L1 + KMC_L2 + 1e-6, "unreachable solve %d: arm over-reaches to %v mm", i, reach)
	}
}

// kmc_box_mesh builds an outward-wound axis-aligned box, so the collision fixtures own plain
// geometry with no document or solid dependency.
@(private = "file")
kmc_box_mesh :: proc(lo, hi: [3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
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
	tris := make([][3][3]f32, 12, alloc)
	defer delete(tris, alloc)
	for tri in 0 ..< 12 {
		for k in 0 ..< 3 {
			tris[tri][k] = corners[faces[tri * 3 + k]]
		}
	}
	return mesh.mesh_from_triangles(tris, alloc)
}

// kmc_extended_joints lays four 100 mm links end to end along +X with no joint motion, so no link
// pair can touch.
@(private = "file")
kmc_extended_joints :: proc() -> [4]Joint_Spec {
	return [4]Joint_Spec{
		{name = "kmc_ext_base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "kmc_ext_mid", kind = .Fixed, parent_idx = 0, child_idx = 1, origin = {100, 0, 0}},
		{name = "kmc_ext_out", kind = .Fixed, parent_idx = 1, child_idx = 2, origin = {100, 0, 0}},
		{name = "kmc_ext_tip", kind = .Fixed, parent_idx = 2, child_idx = 3, origin = {100, 0, 0}},
	}
}

// kmc_folded_joints rotates three joints by a half turn each. Links 1 and 2 are lifted out of the
// base link's slab by their origin z offsets, so the only surviving clash is link 3 folding back
// onto link 0 (z = 2 mm slab, 2 mm above the base box's top face, so the surfaces truly cross).
@(private = "file")
kmc_folded_joints :: proc() -> [4]Joint_Spec {
	return [4]Joint_Spec{
		{name = "kmc_fold_base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "kmc_fold_a", kind = .Revolute, parent_idx = 0, child_idx = 1, origin = {100, 0, 40}, axis = {0, 0, 1}, angle_rad = math.PI},
		{name = "kmc_fold_b", kind = .Revolute, parent_idx = 1, child_idx = 2, origin = {100, 0, 80}, axis = {0, 0, 1}, angle_rad = math.PI},
		{name = "kmc_fold_c", kind = .Revolute, parent_idx = 2, child_idx = 3, origin = {100, 0, -118}, axis = {0, 0, 1}, angle_rad = math.PI},
	}
}

// kmc_collision_probe compares a fully extended chain against a folded-back one. It owns every
// allocation it makes (link meshes plus both reports) and releases all of them before returning.
@(private = "file")
kmc_collision_probe :: proc(t: ^testing.T, alloc: mem.Allocator) {
	lo := [3]f32{0, -5, -5}
	hi := [3]f32{100, 5, 5}
	links := [4]mesh.Tri_Mesh{
		kmc_box_mesh(lo, hi, alloc),
		kmc_box_mesh(lo, hi, alloc),
		kmc_box_mesh(lo, hi, alloc),
		kmc_box_mesh(lo, hi, alloc),
	}
	defer {
		for &m in links { mesh.mesh_destroy(&m) }
	}
	ptrs := [4]^mesh.Tri_Mesh{&links[0], &links[1], &links[2], &links[3]}

	// Extended arm: with adjacent pairs filtered out, pairs (0, 2), (0, 3) and (1, 3) are screened
	// and every one of them is 100 mm clear.
	extended := kmc_extended_joints()
	ext_report, ext_msg, ext_ok := check_kinematic_chain_collisions(ptrs[:], extended[:], true, alloc)
	if !testing.expect(t, ext_ok, ext_msg) { return }
	ext_checked := ext_report.checked_pairs
	ext_hits := len(ext_report.colliding)
	chain_collision_report_destroy(&ext_report, alloc)
	testing.expect_value(t, ext_checked, 3)
	testing.expect_value(t, ext_hits, 0)

	// Folded arm: link 3 doubles back over link 0 while links 1 and 2 stay in their own z slabs.
	folded := kmc_folded_joints()
	fold_report, fold_msg, fold_ok := check_kinematic_chain_collisions(ptrs[:], folded[:], true, alloc)
	if !testing.expect(t, fold_ok, fold_msg) { return }
	fold_checked := fold_report.checked_pairs
	fold_hits := len(fold_report.colliding)
	fold_truncated := fold_report.truncated
	hit_a, hit_b, hit_tris := -1, -1, 0
	if fold_hits > 0 {
		hit := fold_report.colliding[0]
		hit_a = hit.link_a
		hit_b = hit.link_b
		hit_tris = hit.intersect_tris
	}
	chain_collision_report_destroy(&fold_report, alloc)

	testing.expect_value(t, fold_checked, 3)
	if !testing.expect_value(t, fold_hits, 1) { return }
	// The reported pair must name exactly the folded links, never an adjacent (joint-touching) pair.
	testing.expect_value(t, hit_a, 0)
	testing.expect_value(t, hit_b, 3)
	testing.expectf(t, hit_tris > 0, "a reported collision must carry clashing triangle pairs, got %d", hit_tris)
	testing.expectf(t, !fold_truncated, "a single folded link pair must not saturate the triangle cap")
}

// kmc_urdf_probe exports a 2-link URDF chain whose names carry every XML metacharacter and asserts
// document structure, escaping, limits, origins and axis output.
@(private = "file")
kmc_urdf_probe :: proc(t: ^testing.T, alloc: mem.Allocator) {
	joints := [2]Joint_Spec{
		{
			name = "kmc_shoulder",
			kind = .Revolute,
			parent_idx = -1,
			child_idx = 0,
			axis = {0, 0, 1},
			limit_min = -1.5,
			limit_max = 1.5,
		},
		{
			name = "kmc_elbow",
			kind = .Revolute,
			parent_idx = 0,
			child_idx = 1,
			origin = {KMC_L1, 0, 0},
			axis = {0, 0, 1},
			limit_min = -2.0,
			limit_max = 2.0,
		},
	}
	links := [2]string{"kmc_a<b&c\"d", "kmc_arm'2"}

	xml, ok := export_assembly_urdf("kmc_2r&arm", links[:], joints[:], alloc)
	if !testing.expect(t, ok, "URDF export of a valid 2-link chain must succeed") { return }
	defer delete(xml, alloc)

	// Document envelope.
	testing.expect(t, strings.has_prefix(xml, "<robot name=\"kmc_2r&amp;arm\">"), "escaped robot element must open the document")
	testing.expect(t, strings.has_suffix(xml, "</robot>\n"), "robot element must close the document")
	testing.expect_value(t, kmc_count(xml, "<robot "), 1)
	testing.expect_value(t, kmc_count(xml, "</robot>"), 1)
	// The exporter prepends the synthetic `world` root link, so links outnumber declared names by one.
	testing.expect_value(t, kmc_count(xml, "<link "), len(links) + 1)
	testing.expect_value(t, kmc_count(xml, "</link>"), 0)
	testing.expect_value(t, kmc_count(xml, "<joint "), len(joints))
	testing.expect_value(t, kmc_count(xml, "</joint>"), len(joints))
	testing.expect_value(t, kmc_count(xml, "<origin xyz="), len(joints))
	testing.expect_value(t, kmc_count(xml, "<axis xyz=\"0 0 1\"/>"), len(joints))
	testing.expect_value(t, kmc_count(xml, "type=\"revolute\""), len(joints))
	testing.expect_value(t, kmc_count(xml, "type=\"fixed\""), 0)

	// Every metacharacter in a link name must be escaped, and no raw form may survive.
	testing.expect(t, strings.contains(xml, "kmc_a&lt;b&amp;c&quot;d"), "link name must be XML-escaped")
	testing.expect(t, strings.contains(xml, "kmc_arm&apos;2"), "apostrophes in link names must be escaped")
	testing.expect(t, !strings.contains(xml, "<b&c"), "raw metacharacters must never reach the document")
	testing.expect(t, strings.contains(xml, "<link name=\"world\"/>"), "the synthetic world root link must be emitted")

	// Origins convert mm to metres in shortest round-tripping form, and limits stay in radians.
	testing.expect(t, strings.contains(xml, "<origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>"), "a world-anchored joint needs a zero origin")
	testing.expect(t, strings.contains(xml, "<origin xyz=\"0.1 0 0\" rpy=\"0 0 0\"/>"), "the elbow origin must convert 100 mm to 0.1 m")
	testing.expect(t, strings.contains(xml, "lower=\"-1.5\" upper=\"1.5\""), "the shoulder limits must be exported in radians")
	testing.expect(t, strings.contains(xml, "lower=\"-2\" upper=\"2\""), "the elbow limits must be exported in radians")

	// No numeric formatting may leak a NaN or an infinity into a consumer's XML parser.
	testing.expect(t, !strings.contains(xml, "nan"), "exported XML must not contain NaN")
	testing.expect(t, !strings.contains(xml, "NaN"), "exported XML must not contain NaN")
	testing.expect(t, !strings.contains(xml, "inf"), "exported XML must not contain Inf")
}

// kmc_expect_clean asserts that a helper released everything it took, with no unknown frees.
@(private = "file")
kmc_expect_clean :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	for name, stats in tracker.allocation_map {
		testing.expectf(t, false, "leaked %v bytes from %v", stats.size, name)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_kmc_2r_analytic_fk_sweep :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	kmc_fk_sweep(t, alloc)

	// The helper returned, so every defer inside it has run: nothing may survive.
	kmc_expect_clean(t, &tracker)
}

@(test)
test_kmc_ik_unreachable_and_roundtrip :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	kmc_ik_probe(t, alloc)

	kmc_expect_clean(t, &tracker)
}

@(test)
test_kmc_self_collision_folded_vs_extended :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	kmc_collision_probe(t, alloc)

	kmc_expect_clean(t, &tracker)
}

@(test)
test_kmc_urdf_xml_well_formed :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	kmc_urdf_probe(t, alloc)

	kmc_expect_clean(t, &tracker)
}
