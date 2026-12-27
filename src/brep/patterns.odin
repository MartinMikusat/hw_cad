package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Transform and repeat indexed meshes, and build involute gear profiles.
// Wiring: Use the assembly affine matrices and the profile extrusion pipeline.

// Budgets so a hostile count, step or segment count fails with a typed, actionable error instead
// of reserving gigabytes: one pattern emits at most this many triangles, one gear profile at most
// this many outer vertices, and a gear accepts at most this many teeth / flank segments.
PATTERN_MAX_TRIANGLES :: 4_000_000
PATTERN_MAX_GEAR_POINTS :: 1_000_000
PATTERN_MAX_GEAR_TEETH :: 100_000
PATTERN_MAX_GEAR_FLANK_SEGS :: 4_096

mat4_translation :: proc(dx, dy, dz: f64) -> Mat4_F64 {
	xf := mat4_identity()
	xf.m[0][3], xf.m[1][3], xf.m[2][3] = dx, dy, dz
	return xf
}

pattern_finite :: proc(v: [3]f64) -> bool {
	for x in v {
		if math.is_nan(x) || math.is_inf(x, 0) {
			return false
		}
	}
	return true
}

// Vertices leave this module as f32, so a finite value can still overflow the exported mesh. The
// comparison is false for NaN as well, which keeps this a single intake guard.
pattern_f32_range :: proc(v: [3]f64) -> bool {
	for x in v {
		if !(math.abs(x) < 3.0e38) {
			return false
		}
	}
	return true
}

pattern_unit :: proc(v: [3]f64) -> ([3]f64, bool) {
	scale := max(math.abs(v[0]), math.abs(v[1]), math.abs(v[2]))
	if scale == 0 || !pattern_finite(v) {
		return {}, false
	}
	u := v / scale
	return u / math.sqrt(u[0]*u[0] + u[1]*u[1] + u[2]*u[2]), true
}

// Treat `linear` as an origin-about transform: `linear * p + (origin - linear * origin)`. The
// translation is built directly, which is exact and saves two 4x4 products per instance.
pattern_about_linear :: proc(origin: [3]f64, linear: Mat4_F64) -> Mat4_F64 {
	xf := linear
	ox, oy, oz := origin[0], origin[1], origin[2]
	for i in 0 ..< 3 {
		xf.m[i][3] = origin[i] - (linear.m[i][0]*ox + linear.m[i][1]*oy + linear.m[i][2]*oz)
	}
	return xf
}

pattern_about :: proc(origin: [3]f64, xf: Mat4_F64) -> Mat4_F64 {
	return pattern_about_linear(origin, xf)
}

// Rodrigues rotation about the already unit axis `n`, about `origin`. Callers normalize the axis
// once so a per-instance pattern loop never repeats the normalization or the 4x4 compositions.
pattern_rotate_about_unit :: proc(origin, n: [3]f64, angle_rad: f64) -> Mat4_F64 {
	x, y, z := n[0], n[1], n[2]
	c, s := math.cos(angle_rad), math.sin(angle_rad)
	d := 1.0 - c
	rot := Mat4_F64{m = {
		{c + d*x*x, d*x*y - s*z, d*x*z + s*y, 0},
		{d*y*x + s*z, c + d*y*y, d*y*z - s*x, 0},
		{d*z*x - s*y, d*z*y + s*x, c + d*z*z, 0},
		{0, 0, 0, 1},
	}}
	return pattern_about_linear(origin, rot)
}

mat4_rotation_axis_angle :: proc(origin, axis: [3]f64, angle_rad: f64) -> (Mat4_F64, bool) {
	n, ok := pattern_unit(axis)
	if !ok || !pattern_finite(origin) || math.is_nan(angle_rad) || math.is_inf(angle_rad, 0) {
		return {}, false
	}
	return pattern_rotate_about_unit(origin, n, angle_rad), true
}

mat4_mirror_plane :: proc(origin, normal: [3]f64) -> (Mat4_F64, bool) {
	n, ok := pattern_unit(normal)
	if !ok || !pattern_finite(origin) {
		return {}, false
	}
	xf := mat4_identity()
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			xf.m[i][j] -= 2.0 * n[i] * n[j]
		}
	}
	return pattern_about(origin, xf), true
}

mat4_det3 :: proc(xf: Mat4_F64) -> f64 {
	a, b, c := xf.m[0], xf.m[1], xf.m[2]
	return a[0] * (b[1]*c[2] - b[2]*c[1]) -
	       a[1] * (b[0]*c[2] - b[2]*c[0]) +
	       a[2] * (b[0]*c[1] - b[1]*c[0])
}

// Intake guard for an indexed source: the SoA arrays must be rectangular and `idx` must hold a
// full, in-range index triple per triangle, otherwise instancing would read past the arrays.
@(private = "file")
pattern_source_valid :: proc(src: ^mesh.Tri_Mesh) -> bool {
	if src == nil || src.tri_count <= 0 {
		return false
	}
	if len(src.vx) == 0 || len(src.vy) != len(src.vx) || len(src.vz) != len(src.vx) {
		return false
	}
	if src.tri_count > len(src.idx) / 3 {
		return false
	}
	for i in 0 ..< src.tri_count * 3 {
		if int(src.idx[i]) >= len(src.vx) {
			return false
		}
	}
	return true
}

pattern_instances_checked :: proc(
	src: ^mesh.Tri_Mesh,
	transforms: []Mat4_F64,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, ok: bool) {
	if !pattern_source_valid(src) || len(transforms) == 0 {
		return {}, false
	}
	tc := src.tri_count
	if len(transforms) > max(int) / tc {
		return {}, false
	}
	for xf in transforms {
		if !mat4_is_finite(xf) {
			return {}, false
		}
	}
	tris := make([][3][3]f32, tc * len(transforms), allocator)
	defer delete(tris, allocator)
	for xf, i in transforms {
		flip := mat4_det3(xf) < 0
		base := i * tc
		for t in 0 ..< tc {
			tri: [3][3]f32
			j := t * 3
			for k in 0 ..< 3 {
				v := int(src.idx[j + k])
				tri[k] = mat4_apply_pt(xf, {src.vx[v], src.vy[v], src.vz[v]})
			}
			// A negative-determinant transform (mirror) reverses orientation; swap two corners so
			// every instance keeps outward-facing winding.
			if flip {
				tri[1], tri[2] = tri[2], tri[1]
			}
			tris[base + t] = tri
		}
	}
	return mesh.mesh_from_triangles(tris, allocator, true), true
}

pattern_instances :: proc(
	src: ^mesh.Tri_Mesh,
	transforms: []Mat4_F64,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	m, _ := pattern_instances_checked(src, transforms, allocator)
	return m
}

transform_mesh :: proc(src: ^mesh.Tri_Mesh, xf: Mat4_F64, allocator := context.allocator) -> mesh.Tri_Mesh {
	if src == nil || src.tri_count <= 0 {
		return {}
	}
	instances := [1]Mat4_F64{xf}
	m, _ := pattern_instances_checked(src, instances[:], allocator)
	return m
}

pattern_input_error :: proc(doc: ^ir.Document, src: ^mesh.Tri_Mesh, count: int) -> ir.Eval_Error {
	if doc == nil {
		return {kind = .Param_Out_Of_Range, message = "pass an initialized ir.Document so the pattern can record provenance"}
	}
	if src == nil || src.tri_count <= 0 {
		return {kind = .Param_Out_Of_Range, message = "provide a nonempty source mesh for the pattern"}
	}
	// mesh_from_triangles assigns three consecutive u32 indices per triangle; the triangle budget
	// stops a hostile copy count before it ever reaches the allocator.
	limit := min(int(max(u32)) / 3 / src.tri_count, PATTERN_MAX_TRIANGLES / src.tri_count)
	if count < 1 || count > limit {
		return {
			kind = .Param_Out_Of_Range, measured = f64(count), limit = f64(limit),
			message = "use at least one copy and keep the pattern within the mesh index and triangle budget",
		}
	}
	return {}
}

pattern_record :: proc(
	doc: ^ir.Document,
	label: string,
	kind: ir.Feature_Kind,
	params: [6]f64,
	count: int,
) -> ir.Feature_Id {
	fid := ir.document_add_feature(doc, label, kind, params)
	for i in 0 ..< count {
		body := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, u32(i))
		ir.document_record_provenance(doc, fid, .Created, .Body, body, nil, ir.ROLE_BODY)
	}
	return fid
}

linear_pattern_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	src: ^mesh.Tri_Mesh,
	step_mm: [3]f64,
	count: int,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	err = pattern_input_error(doc, src, count)
	if err.kind != .None {
		return {}, 0, err
	}
	// The far copy must stay representable: an overflowing last instance would be exported as
	// +/-Inf and silently poison the mesh.
	if !pattern_f32_range(step_mm) || !pattern_f32_range(step_mm * f64(count - 1)) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "reduce the linear pattern step so the last copy stays inside the f32 coordinate range",
		}
	}
	instances := make([]Mat4_F64, count, allocator)
	defer delete(instances, allocator)
	for i in 0 ..< count {
		// Offset is `i * step`, never an accumulated sum, so copies cannot drift apart.
		p := step_mm * f64(i)
		instances[i] = mat4_translation(p[0], p[1], p[2])
	}
	built: bool
	m, built = pattern_instances_checked(src, instances, allocator)
	if !built {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "the source mesh or its instance transforms are not usable for a pattern",
		}
	}
	fid = pattern_record(doc, label, .Linear_Pattern, {step_mm[0], step_mm[1], step_mm[2], f64(count), 0, 0}, count)
	return m, fid, {}
}

circular_pattern_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	src: ^mesh.Tri_Mesh,
	origin, axis: [3]f64,
	count: int,
	total_angle_deg := 360.0,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	err = pattern_input_error(doc, src, count)
	if err.kind != .None {
		return {}, 0, err
	}
	n, ok := pattern_unit(axis)
	if !ok || !pattern_f32_range(origin) || math.is_inf(total_angle_deg, 0) || math.is_nan(total_angle_deg) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "use a nonzero rotation axis, a finite origin inside the f32 range, and a finite angle",
		}
	}
	divisor := count
	if math.abs(total_angle_deg) < 360.0 - 1e-9 && count > 1 {
		divisor -= 1
	}
	step := total_angle_deg * (math.PI / 180.0) / f64(divisor)
	instances := make([]Mat4_F64, count, allocator)
	defer delete(instances, allocator)
	for i in 0 ..< count {
		// Angle is `i * step` (never accumulated) and the axis is normalized once above, so a full
		// ring closes exactly and cannot drift.
		instances[i] = pattern_rotate_about_unit(origin, n, f64(i) * step)
	}
	built: bool
	m, built = pattern_instances_checked(src, instances, allocator)
	if !built {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "the source mesh or its instance transforms are not usable for a pattern",
		}
	}

	// Store the axis as azimuth, inclination and two perpendicular offsets.
	// Translation along the axis leaves the rotation unchanged.
	az := math.atan2(n[1], n[0]) if n[0] != 0 || n[1] != 0 else 0.0
	inc := math.acos(clamp(n[2], -1.0, 1.0))
	u := -math.sin(az)*origin[0] + math.cos(az)*origin[1]
	v := (math.cos(az)*origin[0] + math.sin(az)*origin[1])*n[2] - math.sin(inc)*origin[2]
	fid = pattern_record(doc, label, .Circular_Pattern, {az, inc, u, v, f64(count), total_angle_deg}, count)
	return m, fid, {}
}

mirror_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	src: ^mesh.Tri_Mesh,
	plane_origin, plane_normal: [3]f64,
	include_original := true,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	count := 2 if include_original else 1
	err = pattern_input_error(doc, src, count)
	if err.kind != .None {
		return {}, 0, err
	}
	xf, ok := mat4_mirror_plane(plane_origin, plane_normal)
	if !ok {
		return {}, 0, ir.Eval_Error{kind = .Param_Out_Of_Range, message = "use a finite mirror plane with a nonzero normal"}
	}
	instances := [2]Mat4_F64{mat4_identity(), xf}
	built: bool
	m, built = pattern_instances_checked(src, instances[2-count:], allocator)
	if !built {
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid, message = "the source mesh or its instance transforms are not usable for a mirror",
		}
	}
	n, _ := pattern_unit(plane_normal)
	offset := n[0]*plane_origin[0] + n[1]*plane_origin[1] + n[2]*plane_origin[2]
	fid = pattern_record(doc, label, .Mirror, {n[0], n[1], n[2], offset, f64(count - 1), 0}, count)
	return m, fid, {}
}

gear_point :: proc(radius, angle: f64) -> [2]f64 {
	return {radius * math.cos(angle), radius * math.sin(angle)}
}

gear_half_angle :: proc(radius, base, base_half: f64) -> f64 {
	// The involute starts at the base circle. Continue radially below it.
	if radius <= base {
		return base_half
	}
	beta := math.acos(base / radius)
	return base_half - (math.tan(beta) - beta)
}

make_involute_spur_gear_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	teeth: int,
	module_mm, width_mm: f64,
	pressure_angle_deg := 20.0,
	bore_radius_mm := 0.0,
	flank_segs := 6,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, message = "pass an initialized ir.Document so the gear can record provenance",
		}
	}
	if teeth < 3 || flank_segs < 1 || !(module_mm > 0 && width_mm > 0) ||
	   !pattern_f32_range({module_mm, width_mm, bore_radius_mm}) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "use at least three gear teeth, one segment per flank, positive module and width, and finite dimensions inside the f32 range",
		}
	}
	// Bound the parameters that drive storage before anything is reserved.
	if teeth > PATTERN_MAX_GEAR_TEETH || flank_segs > PATTERN_MAX_GEAR_FLANK_SEGS {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = f64(teeth), limit = f64(PATTERN_MAX_GEAR_TEETH),
			message = "reduce the gear tooth count or flank segments to fit the gear profile budget",
		}
	}
	if !(pressure_angle_deg > 0 && pressure_angle_deg < 90) {
		return {}, 0, ir.Eval_Error{kind = .Param_Out_Of_Range, message = "set the gear pressure angle between 0 and 90 degrees"}
	}
	alpha := pressure_angle_deg * (math.PI / 180.0)
	rp := 0.5 * module_mm * f64(teeth)
	rb := rp * math.cos(alpha)
	ra := rp + module_mm
	rd := max(rp - 1.25 * module_mm, 0.1 * module_mm)
	if bore_radius_mm < 0 || (bore_radius_mm > 0 && bore_radius_mm >= rd - 0.1 * module_mm) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = bore_radius_mm, limit = rd - 0.1 * module_mm,
			message = "use a nonnegative gear bore radius and leave more than 0.1 module below the root circle",
		}
	}
	pitch := 2.0 * math.PI / f64(teeth)
	base_half := pitch / 4.0 + math.tan(alpha) - alpha
	root_half := gear_half_angle(rd, rb, base_half)
	tip_half := gear_half_angle(ra, rb, base_half)
	// `ra` drives every exported gear coordinate, so it must also stay inside the f32 range; the
	// comparison is false for NaN and +Inf, which keeps this one guard.
	if !(tip_half > 0 && root_half < pitch / 2.0) || !(rb > 0 && ra > rp) || !(ra < 3.0e38) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, message = "adjust the pressure angle or tooth count to keep separate roots and positive tip thickness",
		}
	}

	tol := doc.tolerance
	turn := 2.0 * math.PI
	root_gap := pitch - 2.0 * root_half
	root_steps := max(1, int(math.ceil(root_gap * f64(circle_segments_for_chord(rd, tol.chordal_mm)) / turn)))
	tip_steps := max(1, int(math.ceil(2.0 * tip_half * f64(circle_segments_for_chord(ra, tol.chordal_mm)) / turn)))
	per_tooth := 2 * flank_segs + tip_steps + root_steps
	if rd < rb {
		per_tooth += 2
	}
	// Each profile vertex becomes roughly four triangles with three u32 indices each; reject an
	// index or storage overrun before any profile array is reserved.
	if teeth > int(max(u32)) / 12 / per_tooth || teeth > PATTERN_MAX_GEAR_POINTS / per_tooth {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = f64(teeth), limit = f64(PATTERN_MAX_GEAR_POINTS / per_tooth),
			message = "reduce gear teeth or flank segments to fit the mesh index and triangle budget",
		}
	}

	// Sample one flank in polar coordinates and reuse it for both sides of every tooth.
	start := max(rd, rb)
	flank := make([][2]f64, flank_segs + 1, allocator)
	defer delete(flank, allocator)
	for j in 0 ..= flank_segs {
		r := start + (ra - start) * (f64(j) / f64(flank_segs))
		flank[j] = {r, gear_half_angle(r, rb, base_half)}
	}
	outer := make([dynamic][2]f64, 0, teeth * per_tooth, allocator)
	defer delete(outer)
	for i in 0 ..< teeth {
		center := pitch * f64(i)
		if rd < rb {
			append(&outer, gear_point(rd, center - root_half))
		}
		for p in flank {
			append(&outer, gear_point(p[0], center - p[1]))
		}
		// Adjacent flanks already supply both arc endpoints.
		for j in 1 ..< tip_steps {
			append(&outer, gear_point(ra, center - tip_half + 2.0 * tip_half * f64(j) / f64(tip_steps)))
		}
		for j := flank_segs; j >= 0; j -= 1 {
			append(&outer, gear_point(flank[j][0], center + flank[j][1]))
		}
		if rd < rb {
			append(&outer, gear_point(rd, center + root_half))
		}
		for j in 1 ..< root_steps {
			append(&outer, gear_point(rd, center + root_half + root_gap * f64(j) / f64(root_steps)))
		}
	}

	loops := [2][][2]f64{outer[:], nil}
	if bore_radius_mm == 0 {
		return extrude_profile_mesh(doc, label, loops[:1], width_mm, tol = tol, allocator = allocator)
	}
	segments := max(64, circle_segments_for_chord(bore_radius_mm, tol.chordal_mm))
	loops[1] = make([][2]f64, segments, allocator)
	defer delete(loops[1], allocator)
	for j in 0 ..< segments {
		// Clockwise, so the even-odd union winds the bore opposite to the outer profile.
		loops[1][j] = gear_point(bore_radius_mm, -turn * f64(j) / f64(segments))
	}
	return extrude_profile_mesh(doc, label, loops[:], width_mm, tol = tol, allocator = allocator)
}
