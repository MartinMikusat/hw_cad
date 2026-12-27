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
	// `limit_min == limit_max` means "unbounded" (continuous / free slide); an
	// inverted pair is a data error and is rejected, never treated as unbounded.
	limit_min:  f64,
	limit_max:  f64,
}

// URDF requires finite bounds on prismatic joints and defaults them to [0, 0]
// (a locked joint). Joints without an explicit travel range therefore declare
// this documented placeholder free-travel range in metres instead of a silent
// lock. Effort/velocity remain skeleton placeholders and are not modelled yet.
MATE_PLACEHOLDER_TRAVEL_M :: 1.0

// Synthesized helper links/joints append at most this many bytes, and 64 bytes
// keeps every exported name inside URDF name limits and our fixed buffers.
MATE_MAX_NAME_BYTES :: 64

@(private = "file")
mate_unit_axis :: proc(axis: [3]f64) -> ([3]f64, bool) {
	scale := max(abs(axis[0]), abs(axis[1]), abs(axis[2]))
	if !asm_triple_finite(axis) || scale == 0 { return {}, false }
	v := axis / scale
	return v / math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]), true
}

@(private = "file")
mate_limits_valid :: proc(j: Joint_Spec) -> bool {
	if !asm_finite(j.limit_min) || !asm_finite(j.limit_max) { return false }
	// Equal bounds are the "unbounded" convention; inverted bounds are an error.
	return j.limit_max >= j.limit_min
}

@(private = "file")
mate_limited :: proc(j: Joint_Spec) -> bool {
	return j.limit_max > j.limit_min
}

@(private = "file")
mate_joint_valid :: proc(j: ^Joint_Spec) -> bool {
	if j == nil || !asm_triple_finite(j.origin) || !mate_limits_valid(j^) { return false }
	if j.kind == .Fixed { return true }
	if _, axis_ok := mate_unit_axis(j.axis); !axis_ok { return false }
	return asm_finite(j.angle_rad) && asm_finite(j.offset_mm)
}

joint_local_transform :: proc(j: ^Joint_Spec) -> (m: Mat4_F64, ok: bool) {
	if j == nil || !asm_triple_finite(j.origin) { return {}, false }
	m = mat4_translation(j.origin[0], j.origin[1], j.origin[2])
	if j.kind == .Fixed { return m, true }
	axis, valid := mate_unit_axis(j.axis)
	if !valid || !mate_limits_valid(j^) { return {}, false }
	limited := mate_limited(j^)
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

@(private = "file")
Mate_Node :: struct {
	// Joint index plus one so zero terminates both lists.
	first:    int,
	next:     int,
	attached: bool,
}

// Shared structural validation for FK and URDF export: bounds, self joints,
// inverted limits, one parent per link, and acyclicity. Fills `order` (caller
// sized both slices to the link count) with a topological traversal. No
// matrices are computed, so exporters do not pay for an FK solve they discard.
@(private = "file")
mate_build_graph :: proc(num_links: int, joints: []Joint_Spec, nodes: []Mate_Node, order: []int) -> (err_msg: string, ok: bool) {
	for i in 0..<num_links { nodes[i] = {} }
	tail := 0
	for &j, i in joints {
		p, c := j.parent_idx, j.child_idx
		if c < 0 || c >= num_links { return "Joint child index out of bounds", false }
		if p < -1 || p >= num_links { return "Joint parent index out of bounds", false }
		// Duplicate attachment is reported first so a parent==child frame that
		// reuses an already attached child keeps the duplicate diagnostic.
		if nodes[c].attached { return "Duplicate child joint: use one parent per link", false }
		if p == c { return "Self joint: parent_idx and child_idx must name different links", false }
		if !mate_limits_valid(j) {
			return "Inverted joint limits: limit_max must be greater than or equal to limit_min", false
		}
		nodes[c].attached = true
		if p == -1 {
			order[tail] = i
			tail += 1
		} else {
			nodes[c].next = nodes[p].first
			nodes[p].first = i + 1
		}
	}
	if len(joints) != num_links {
		return "Missing incoming joint: attach each root to world with parent_idx -1", false
	}
	for head := 0; head < tail; head += 1 {
		c := joints[order[head]].child_idx
		for edge := nodes[c].first; edge != 0; {
			order[tail] = edge - 1
			tail += 1
			edge = nodes[joints[edge - 1].child_idx].next
		}
	}
	if tail != num_links { return "Joint cycle: reconnect the loop to a world root", false }
	return "", true
}

// Each link needs one incoming joint, including world attachments. The caller
// owns the returned slice. Error messages have static storage.
solve_kinematic_fk :: proc(num_links: int, joints: []Joint_Spec, allocator := context.allocator) -> (world: []Mat4_F64, err_msg: string, ok: bool) {
	if num_links < 0 { return nil, "Link count must be nonnegative", false }
	nodes := make([]Mate_Node, num_links, allocator)
	defer delete(nodes, allocator)
	order := make([]int, num_links, allocator)
	defer delete(order, allocator)
	if msg, graph_ok := mate_build_graph(num_links, joints, nodes, order); !graph_ok {
		return nil, msg, false
	}
	result := make([]Mat4_F64, num_links, allocator)
	defer {
		if !ok { delete(result, allocator) }
	}
	// `order` is topological, so a parent's world pose always precedes its child.
	for idx in order {
		j := &joints[idx]
		local, valid := joint_local_transform(j)
		if !valid { return nil, "Invalid joint transform: use finite values and a nonzero motion axis", false }
		c := j.child_idx
		if j.parent_idx == -1 {
			result[c] = local
		} else {
			result[c] = mat4_mul(result[j.parent_idx], local)
			if !mat4_is_finite(result[c]) { return nil, "Joint chain overflow: reduce translation distances", false }
		}
	}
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
	limited := mate_limited(j^)
	kind := "fixed"
	lo, hi := j.limit_min, j.limit_max
	switch j.kind {
	case .Fixed:
	case .Revolute, .Cylindrical:
		// Bounds stay in radians; an unbounded rotor is a continuous joint, which
		// carries no lower/upper (and so cannot read as a locked joint).
		kind = limited ? "revolute" : "continuous"
	case .Prismatic:
		kind = "prismatic"
		if limited {
			lo *= 0.001
			hi *= 0.001
		} else {
			// URDF defaults a prismatic limit to [0, 0], i.e. locked. Declare the
			// documented placeholder travel range rather than a silent lock.
			lo = -MATE_PLACEHOLDER_TRAVEL_M
			hi = MATE_PLACEHOLDER_TRAVEL_M
		}
	}
	strings.write_string(b, "  <joint name=\"")
	mate_xml_name(b, j.name)
	fmt.sbprintf(b, "\" type=\"%s\">\n    <parent link=\"", kind)
	mate_xml_name(b, parent)
	strings.write_string(b, "\"/>\n    <child link=\"")
	mate_xml_name(b, child)
	// Metres, shortest round-tripping form: micrometre-scale values must not
	// collapse to "0.000000" in an exporter consumed by physics tooling.
	xyz := j.origin * 0.001
	fmt.sbprintf(b, "\"/>\n    <origin xyz=\"%g %g %g\" rpy=\"0 0 0\"/>\n", xyz[0], xyz[1], xyz[2])
	if j.kind != .Fixed {
		u, _ := mate_unit_axis(j.axis)
		fmt.sbprintf(b, "    <axis xyz=\"%g %g %g\"/>\n", u[0], u[1], u[2])
		strings.write_string(b, "    <limit effort=\"0\" velocity=\"0\"")
		if limited || j.kind == .Prismatic {
			fmt.sbprintf(b, " lower=\"%g\" upper=\"%g\"", lo, hi)
		}
		strings.write_string(b, "/>\n")
	}
	strings.write_string(b, "  </joint>\n")
}

@(private = "file")
mate_valid_name :: proc(name: string) -> bool {
	if len(name) == 0 || len(name) > MATE_MAX_NAME_BYTES { return false }
	for r in name {
		if r < 32 || r == 0xfffe || r == 0xffff || r == 0xfffd { return false }
	}
	return true
}

// Suffixes appended to cylindrical joint names to synthesize the equivalent
// revolute-in-series-with-prismatic chain.
@(private = "file")
MATE_ROTOR_SUFFIX :: "__rotor"
@(private = "file")
MATE_SLIDE_SUFFIX :: "__slide"

// Export zero poses. Effort and velocity are skeleton placeholders. Generated
// names are reserved in both the link and joint namespaces before any XML is
// written, and the graph is validated structurally before any pose is computed.
// Caller owns the XML.
export_assembly_urdf :: proc(robot_name: string, link_names: []string, joints: []Joint_Spec, allocator := context.allocator) -> (xml: string, ok: bool) {
	// Validate every name first: a bad input must not cost a graph pass.
	if !mate_valid_name(robot_name) { return "", false }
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
		if !mate_joint_valid(&j) { return "", false }
	}
	// Topology (bounds, self joints, duplicate children, cycles) is checked
	// structurally, so no throwaway FK matrices are allocated or computed.
	nodes := make([]Mate_Node, len(link_names), allocator)
	defer delete(nodes, allocator)
	order := make([]int, len(link_names), allocator)
	defer delete(order, allocator)
	if _, graph_ok := mate_build_graph(len(link_names), joints, nodes, order); !graph_ok {
		return "", false
	}
	root := "world"
	if links[root] { root = "__world" }
	if links[root] { return "", false }
	// Reserve synthesized helper names in both namespaces so a collision can
	// never produce a half-written robot. Owned clones keep map keys valid
	// beyond the loop iteration's stack frame and are freed on return.
	owned_names := make([dynamic]string, allocator)
	defer {
		for s in owned_names { delete(s, allocator) }
		delete(owned_names)
	}
	for &j in joints {
		if j.kind != .Cylindrical { continue }
		rotor_buf: [MATE_MAX_NAME_BYTES + 8]u8 = ---
		rotor := fmt.bprintf(rotor_buf[:], "%s%s", j.name, MATE_ROTOR_SUFFIX)
		slide_buf: [MATE_MAX_NAME_BYTES + 8]u8 = ---
		slide := fmt.bprintf(slide_buf[:], "%s%s", j.name, MATE_SLIDE_SUFFIX)
		if links[rotor] || names[rotor] || links[slide] || names[slide] { return "", false }
		rotor_owned := strings.clone(rotor, allocator)
		append(&owned_names, rotor_owned)
		names[rotor_owned] = true
		slide_owned := strings.clone(slide, allocator)
		append(&owned_names, slide_owned)
		names[slide_owned] = true
	}

	b := strings.builder_make_len_cap(0, max(64, len(link_names)*40 + len(joints)*220), allocator)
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
			// URDF cannot express the two independent coordinates directly: emit a
			// revolute rotor in series with a prismatic slider via a helper link.
			// The rotor keeps this joint's angular limits; the slider carries the
			// documented placeholder travel range (see mate_write_joint).
			rotor_buf: [MATE_MAX_NAME_BYTES + 8]u8 = ---
			rotor := fmt.bprintf(rotor_buf[:], "%s%s", j.name, MATE_ROTOR_SUFFIX)
			slide_buf: [MATE_MAX_NAME_BYTES + 8]u8 = ---
			slide := fmt.bprintf(slide_buf[:], "%s%s", j.name, MATE_SLIDE_SUFFIX)
			mate_write_link(&b, rotor)
			mate_write_joint(&b, &j, parent, rotor)
			linear := Joint_Spec{name = slide, kind = .Prismatic, axis = j.axis}
			mate_write_joint(&b, &linear, rotor, child)
		} else {
			mate_write_joint(&b, &j, parent, child)
		}
	}
	strings.write_string(&b, "</robot>\n")
	return strings.to_string(b), true
}
