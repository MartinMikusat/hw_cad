package brep

import "core:fmt"
import "core:math"
import "core:strings"

Joint_Kind :: enum u8 {
	Fixed,
	Revolute,
	Prismatic,
	Cylindrical,
}

Joint_Spec :: struct {
	name:       string,
	kind:       Joint_Kind,
	parent_idx: int, // -1 attaches to world
	child_idx:  int,
	origin:     [3]f64, // parent frame, mm
	axis:       [3]f64, // parent frame
	angle_rad:  f64,
	offset_mm:  f64,
	// Limits use mm for prismatic joints and radians for both rotating kinds.
	limit_min:  f64,
	limit_max:  f64,
}

@(private = "file")
mate_unit_axis :: proc(axis: [3]f64) -> ([3]f64, bool) {
	scale := max(abs(axis[0]), abs(axis[1]), abs(axis[2]))
	if !asm_triple_finite(axis) || scale == 0 { return {}, false }
	v := axis / scale
	return v / math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]), true
}

joint_local_transform :: proc(j: ^Joint_Spec) -> (m: Mat4_F64, ok: bool) {
	if j == nil || !asm_triple_finite(j.origin) { return {}, false }
	m = mat4_translation(j.origin[0], j.origin[1], j.origin[2])
	if j.kind == .Fixed { return m, true }
	axis, valid := mate_unit_axis(j.axis)
	if !valid || !asm_finite(j.limit_min) || !asm_finite(j.limit_max) { return {}, false }
	limited := j.limit_max > j.limit_min
	if j.kind == .Revolute || j.kind == .Cylindrical {
		angle := j.angle_rad
		if !asm_finite(angle) { return {}, false }
		if limited { angle = clamp(angle, j.limit_min, j.limit_max) }
		rotation, rotated := mat4_rotation_axis_angle({0, 0, 0}, j.axis, angle)
		if !rotated { return {}, false }
		m = mat4_mul(m, rotation)
	}
	if j.kind == .Prismatic || j.kind == .Cylindrical {
		offset := j.offset_mm
		if !asm_finite(offset) { return {}, false }
		if limited && j.kind == .Prismatic {
			offset = clamp(offset, j.limit_min, j.limit_max)
		}
		t := axis * offset
		m = mat4_mul(m, mat4_translation(t[0], t[1], t[2]))
	}
	return m, mat4_is_finite(m)
}

// Each link needs one incoming joint, including world attachments. The caller
// owns the returned slice. Error messages have static storage.
solve_kinematic_fk :: proc(num_links: int, joints: []Joint_Spec, allocator := context.allocator) -> (world: []Mat4_F64, err_msg: string, ok: bool) {
	if num_links < 0 { return nil, "Link count must be nonnegative", false }
	// Store joint indices plus one so zero terminates each adjacency list.
	Node :: struct {
		first, next: int,
		attached:    bool,
	}
	nodes := make([]Node, num_links, allocator)
	defer delete(nodes, allocator)
	queue := make([]int, num_links, allocator)
	defer delete(queue, allocator)
	tail := 0
	for &j, i in joints {
		p, c := j.parent_idx, j.child_idx
		if c < 0 || c >= num_links { return nil, "Joint child index out of bounds", false }
		if p < -1 || p >= num_links { return nil, "Joint parent index out of bounds", false }
		if nodes[c].attached { return nil, "Duplicate child joint: use one parent per link", false }
		nodes[c].attached = true
		if p == -1 {
			queue[tail] = i
			tail += 1
		} else {
			nodes[c].next = nodes[p].first
			nodes[p].first = i + 1
		}
	}
	if len(joints) != num_links {
		return nil, "Missing incoming joint: attach each root to world with parent_idx -1", false
	}
	result := make([]Mat4_F64, num_links, allocator)
	defer {
		if !ok { delete(result, allocator) }
	}
	for head := 0; head < tail; head += 1 {
		j := &joints[queue[head]]
		local, valid := joint_local_transform(j)
		if !valid { return nil, "Invalid joint transform: use finite values and a nonzero motion axis", false }
		c := j.child_idx
		result[c] = local
		if j.parent_idx != -1 {
			result[c] = mat4_mul(result[j.parent_idx], local)
			if !mat4_is_finite(result[c]) { return nil, "Joint chain overflow: reduce translation distances", false }
		}
		for edge := nodes[c].first; edge != 0; {
			queue[tail] = edge - 1
			tail += 1
			edge = nodes[joints[edge - 1].child_idx].next
		}
	}
	if tail != num_links { return nil, "Joint cycle: reconnect the loop to a world root", false }
	return result, "", true
}

@(private = "file")
mate_xml_name :: proc(b: ^strings.Builder, name: string) {
	for i in 0..<len(name) {
		switch name[i] {
		case '&':  strings.write_string(b, "&amp;")
		case '<':  strings.write_string(b, "&lt;")
		case '>':  strings.write_string(b, "&gt;")
		case '"':  strings.write_string(b, "&quot;")
		case 39:   strings.write_string(b, "&apos;")
		case:      strings.write_byte(b, name[i])
		}
	}
}

@(private = "file")
mate_write_link :: proc(b: ^strings.Builder, name: string) {
	strings.write_string(b, "  <link name=\"")
	mate_xml_name(b, name)
	strings.write_string(b, "\"/>\n")
}

@(private = "file")
mate_write_joint :: proc(b: ^strings.Builder, j: ^Joint_Spec, parent, child: string) {
	limited := j.limit_max > j.limit_min
	kind := "fixed"
	lo, hi := j.limit_min, j.limit_max
	switch j.kind {
	case .Fixed:
	case .Revolute, .Cylindrical:
		kind = limited ? "revolute" : "continuous"
	case .Prismatic:
		kind = "prismatic"
		lo *= 0.001
		hi *= 0.001
	}
	strings.write_string(b, "  <joint name=\"")
	mate_xml_name(b, j.name)
	fmt.sbprintf(b, "\" type=\"%s\">\n    <parent link=\"", kind)
	mate_xml_name(b, parent)
	strings.write_string(b, "\"/>\n    <child link=\"")
	mate_xml_name(b, child)
	xyz := j.origin * 0.001
	fmt.sbprintf(b, "\"/>\n    <origin xyz=\"%v %v %v\" rpy=\"0 0 0\"/>\n", xyz[0], xyz[1], xyz[2])
	if j.kind != .Fixed {
		u, _ := mate_unit_axis(j.axis)
		fmt.sbprintf(b, "    <axis xyz=\"%v %v %v\"/>\n", u[0], u[1], u[2])
		strings.write_string(b, "    <limit effort=\"0\" velocity=\"0\"")
		if limited {
			fmt.sbprintf(b, " lower=\"%v\" upper=\"%v\"", lo, hi)
		}
		strings.write_string(b, "/>\n")
	}
	strings.write_string(b, "  </joint>\n")
}

@(private = "file")
mate_valid_name :: proc(name: string) -> bool {
	if len(name) == 0 { return false }
	for r in name {
		if r < 32 || r == 0xfffe || r == 0xffff || r == 0xfffd { return false }
	}
	return true
}

// Export zero poses. Effort and velocity are skeleton placeholders. Reserve
// generated names within their respective namespaces. Caller owns the XML.
export_assembly_urdf :: proc(robot_name: string, link_names: []string, joints: []Joint_Spec, allocator := context.allocator) -> (xml: string, ok: bool) {
	if !mate_valid_name(robot_name) { return "", false }
	poses, _, solved := solve_kinematic_fk(len(link_names), joints, allocator)
	if !solved { return "", false }
	delete(poses, allocator)

	links := make(map[string]bool, allocator)
	defer delete(links)
	names := make(map[string]bool, allocator)
	defer delete(names)
	for name in link_names {
		if !mate_valid_name(name) || links[name] { return "", false }
		links[name] = true
	}
	for &j in joints {
		if !mate_valid_name(j.name) || names[j.name] { return "", false }
		names[j.name] = true
	}
	root := "world"
	if links[root] { root = "__world" }
	if links[root] { return "", false }

	b := strings.builder_make(256, allocator)
	defer {
		if !ok { strings.builder_destroy(&b) }
	}
	strings.write_string(&b, "<robot name=\"")
	mate_xml_name(&b, robot_name)
	strings.write_string(&b, "\">\n")
	mate_write_link(&b, root)
	for name in link_names { mate_write_link(&b, name) }
	for &j in joints {
		parent := root
		if j.parent_idx >= 0 { parent = link_names[j.parent_idx] }
		child := link_names[j.child_idx]
		if j.kind == .Cylindrical {
			// URDF represents the two independent coordinates in series.
			middle := fmt.aprintf("%s__rotor", j.name, allocator = allocator)
			defer delete(middle, allocator)
			slide := fmt.aprintf("%s__slide", j.name, allocator = allocator)
			defer delete(slide, allocator)
			if links[middle] || names[slide] { return "", false }
			mate_write_link(&b, middle)
			mate_write_joint(&b, &j, parent, middle)
			linear := Joint_Spec{name = slide, kind = .Prismatic, axis = j.axis}
			mate_write_joint(&b, &linear, middle, child)
		} else {
			mate_write_joint(&b, &j, parent, child)
		}
	}
	strings.write_string(&b, "</robot>\n")
	return strings.to_string(b), true
}
