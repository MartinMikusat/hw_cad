package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

@(test)
test_fk_two_link_arm :: proc(t: ^testing.T) {
	// Supply the tip first to exercise traversal independent of input order.
	joints := [?]Joint_Spec{
		{name = "elbow", kind = .Prismatic, parent_idx = 1, child_idx = 2, axis = {1, 0, 0}, offset_mm = 50},
		{name = "base", kind = .Fixed, parent_idx = -1, child_idx = 0},
		{name = "shoulder", kind = .Revolute, parent_idx = 0, child_idx = 1, origin = {0, 0, 100}, axis = {0, 0, 1}, angle_rad = math.PI / 2},
	}
	world, msg, ok := solve_kinematic_fk(3, joints[:])
	testing.expect(t, ok, msg)
	if !ok { return }
	defer delete(world)
	want := [3]f64{0, 50, 100}
	for value, i in want {
		testing.expect(t, abs(world[2].m[i][3] - value) < 1e-9)
	}
}

@(test)
test_fk_limits_and_cylindrical :: proc(t: ^testing.T) {
	j := Joint_Spec{
		kind = .Cylindrical, origin = {10, 0, 5}, axis = {0, 0, 2},
		angle_rad = math.PI, offset_mm = 30, limit_min = 0, limit_max = math.PI / 2,
	}
	xf, ok := joint_local_transform(&j)
	testing.expect(t, ok)
	pt := mat4_apply_pt(xf, {1, 0, 0})
	testing.expect(t, pt == ([3]f32{10, 1, 35}))
	j.kind = .Prismatic
	j.offset_mm = -50
	j.limit_min = -10
	slide, valid := joint_local_transform(&j)
	testing.expect(t, valid && slide.m[2][3] == -5)
	j.axis = {}
	_, accepted := joint_local_transform(&j)
	testing.expect(t, !accepted)
}

@(test)
test_fk_rejects_cycle_and_oob :: proc(t: ^testing.T) {
	joints := [?]Joint_Spec{
		{parent_idx = 0, child_idx = 1},
		{parent_idx = 1, child_idx = 0},
	}
	_, cycle, solved := solve_kinematic_fk(2, joints[:])
	testing.expect(t, !solved && strings.contains(cycle, "cycle"))
	joints[1].child_idx = 2
	_, bounds, accepted := solve_kinematic_fk(2, joints[:])
	testing.expect(t, !accepted && strings.contains(bounds, "child"))
	joints[1].child_idx = 1
	_, duplicate, valid := solve_kinematic_fk(2, joints[:])
	testing.expect(t, !valid && strings.contains(duplicate, "Duplicate"))
}

@(test)
test_urdf_export_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	links := [?]string{"base&", "tip<"}
	joints := [?]Joint_Spec{
		{name = "mount", parent_idx = -1, child_idx = 0},
		{name = "pin>", kind = .Cylindrical, parent_idx = 0, child_idx = 1, origin = {100, 0, 0}, axis = {0, 0, 1}},
	}
	xml, ok := export_assembly_urdf("A<>&\"'", links[:], joints[:], alloc)
	testing.expect(t, ok)
	if ok {
		defer delete(xml, alloc)
		testing.expect(t, strings.contains(xml, "<robot name=\"A&lt;&gt;&amp;&quot;&apos;\">"))
		testing.expect(t, strings.contains(xml, "<joint name=\"pin&gt;\" type=\"continuous\""))
		testing.expect(t, strings.contains(xml, "<parent link=\"base&amp;\""))
		testing.expect(t, strings.contains(xml, "<child link=\"tip&lt;\""))
		testing.expect(t, strings.contains(xml, "<origin xyz=\"0.1"))
		testing.expect(t, strings.contains(xml, "type=\"prismatic\""))
	}
	links[1] = "pin>__rotor"
	bad_xml, accepted := export_assembly_urdf("arm", links[:], joints[:], alloc)
	if accepted { delete(bad_xml, alloc) }
	testing.expect(t, !accepted)
	testing.expect_value(t, len(tracker.allocation_map), 0)
}
