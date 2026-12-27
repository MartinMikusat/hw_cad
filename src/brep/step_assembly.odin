package brep

import "core:math"
import "core:mem"
import "core:slice"
import "hwcad:mesh"
import "hwcad:nurbs"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Resolve ISO 10303 STEP assembly hierarchy (CONTEXT_DEPENDENT_SHAPE_REPRESENTATION + ITEM_DEFINED_TRANSFORMATION)
//       and instance cached per-part tessellations into world coordinates.
// Wiring: Consumes step_p21 + step_brep + brep/step_mesh.odin; falls back cleanly to flat face traversal for single parts.

Mat4_F64 :: struct {
	m: [4][4]f64, // Row-major affine 4x4: p' = m * p
}

mat4_identity :: proc() -> Mat4_F64 {
	return Mat4_F64{m = {
		{1, 0, 0, 0},
		{0, 1, 0, 0},
		{0, 0, 1, 0},
		{0, 0, 0, 1},
	}}
}

mat4_mul :: proc(a, b: Mat4_F64) -> Mat4_F64 {
	r: Mat4_F64
	for i := 0; i < 4; i += 1 {
		for j := 0; j < 4; j += 1 {
			s := 0.0
			for k := 0; k < 4; k += 1 {
				s += a.m[i][k] * b.m[k][j]
			}
			r.m[i][j] = s
		}
	}
	return r
}

// A single non-finite placement component would poison every instance tessellated below it,
// so transforms are validated before they enter the walk.
asm_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

asm_triple_finite :: proc(v: [3]f64) -> bool {
	return asm_finite(v[0]) && asm_finite(v[1]) && asm_finite(v[2])
}

mat4_is_finite :: proc(a: Mat4_F64) -> bool {
	for i := 0; i < 4; i += 1 {
		for j := 0; j < 4; j += 1 {
			if !asm_finite(a.m[i][j]) { return false }
		}
	}
	return true
}

// Builds the local->parent frame transform. Unresolved or non-finite Axis2_Placement_3D data
// degrades to the identity (geometry stays at its own coordinates) instead of spraying NaN.
mat4_from_frame :: proc(fr: step_brep.Axis2_Placement_3D) -> Mat4_F64 {
	if !asm_triple_finite(fr.x_dir) || !asm_triple_finite(fr.y_dir) ||
	   !asm_triple_finite(fr.z_dir) || !asm_triple_finite(fr.origin) {
		return mat4_identity()
	}
	return Mat4_F64{m = {
		{fr.x_dir[0], fr.y_dir[0], fr.z_dir[0], fr.origin[0]},
		{fr.x_dir[1], fr.y_dir[1], fr.z_dir[1], fr.origin[1]},
		{fr.x_dir[2], fr.y_dir[2], fr.z_dir[2], fr.origin[2]},
		{0, 0, 0, 1},
	}}
}

// Hard caps so a hostile or corrupt assembly cannot exhaust memory (assembly/zip bomb).
asm_max_faces_per_rep :: 250_000
asm_max_total_tris :: 8_000_000
asm_max_edges :: 100_000
asm_max_instances :: 10_000
asm_max_depth :: 16
// |m[i][j]| beyond this cannot be a real placement and would overflow f32 once applied to vertices.
asm_max_transform_magnitude :: 1.0e12

asm_abs :: proc(v: f64) -> f64 {
	if v < 0 { return -v }
	return v
}

mat4_is_sane :: proc(a: Mat4_F64) -> bool {
	for i := 0; i < 4; i += 1 {
		for j := 0; j < 4; j += 1 {
			v := a.m[i][j]
			if !asm_finite(v) { return false }
			if asm_abs(v) > asm_max_transform_magnitude { return false }
		}
	}
	return true
}

mat4_is_orthonormal :: proc(a: Mat4_F64) -> bool {
	tol :: 1.0e-6
	// Upper-left 3x3 columns hold the frame axes; unit length + mutually orthogonal lets the
	// inverse be a plain transpose.
	for c in 0 ..< 3 {
		cx := a.m[0][c]
		cy := a.m[1][c]
		cz := a.m[2][c]
		if asm_abs(cx*cx + cy*cy + cz*cz - 1.0) > tol { return false }
	}
	for c0 in 0 ..< 3 {
		for c1 in c0 + 1 ..< 3 {
			d := a.m[0][c0]*a.m[0][c1] + a.m[1][c0]*a.m[1][c1] + a.m[2][c0]*a.m[2][c1]
			if asm_abs(d) > tol { return false }
		}
	}
	return true
}

// General affine inverse (adjugate / det). Needed because exporters sometimes bake scale or
// shear into Axis2_Placement directions, where the rigid transpose inverse would be wrong.
mat4_inv_affine :: proc(a: Mat4_F64) -> Mat4_F64 {
	if !mat4_is_finite(a) { return mat4_identity() }
	det := mat4_det3(a)
	if !asm_finite(det) || (det < 1.0e-12 && det > -1.0e-12) {
		// Degenerate placement: identity keeps geometry at its own coordinates instead of NaN.
		return mat4_identity()
	}
	inv_det := 1.0 / det
	c00 := (a.m[1][1]*a.m[2][2] - a.m[1][2]*a.m[2][1]) * inv_det
	c01 := (a.m[0][2]*a.m[2][1] - a.m[0][1]*a.m[2][2]) * inv_det
	c02 := (a.m[0][1]*a.m[1][2] - a.m[0][2]*a.m[1][1]) * inv_det
	c10 := (a.m[1][2]*a.m[2][0] - a.m[1][0]*a.m[2][2]) * inv_det
	c11 := (a.m[0][0]*a.m[2][2] - a.m[0][2]*a.m[2][0]) * inv_det
	c12 := (a.m[0][2]*a.m[1][0] - a.m[0][0]*a.m[1][2]) * inv_det
	c20 := (a.m[1][0]*a.m[2][1] - a.m[1][1]*a.m[2][0]) * inv_det
	c21 := (a.m[0][1]*a.m[2][0] - a.m[0][0]*a.m[2][1]) * inv_det
	c22 := (a.m[0][0]*a.m[1][1] - a.m[0][1]*a.m[1][0]) * inv_det
	tx := a.m[0][3]
	ty := a.m[1][3]
	tz := a.m[2][3]
	return Mat4_F64{m = {
		{c00, c01, c02, -(c00*tx + c01*ty + c02*tz)},
		{c10, c11, c12, -(c10*tx + c11*ty + c12*tz)},
		{c20, c21, c22, -(c20*tx + c21*ty + c22*tz)},
		{0, 0, 0, 1},
	}}
}

mat4_inv_rigid :: proc(a: Mat4_F64) -> Mat4_F64 {
	// Transpose of upper-left 3x3, negated rotated translation.
	if !mat4_is_finite(a) { return mat4_identity() }
	if !mat4_is_orthonormal(a) {
		// Frames carrying baked scale/shear: use the general inverse so placements stay exact.
		return mat4_inv_affine(a)
	}
	tx := a.m[0][3]
	ty := a.m[1][3]
	tz := a.m[2][3]
	return Mat4_F64{m = {
		{a.m[0][0], a.m[1][0], a.m[2][0], -(a.m[0][0]*tx + a.m[1][0]*ty + a.m[2][0]*tz)},
		{a.m[0][1], a.m[1][1], a.m[2][1], -(a.m[0][1]*tx + a.m[1][1]*ty + a.m[2][1]*tz)},
		{a.m[0][2], a.m[1][2], a.m[2][2], -(a.m[0][2]*tx + a.m[1][2]*ty + a.m[2][2]*tz)},
		{0, 0, 0, 1},
	}}
}

mat4_apply_pt :: proc(xf: Mat4_F64, p: [3]f32) -> [3]f32 {
	x := f64(p[0]); y := f64(p[1]); z := f64(p[2])
	return {
		f32(xf.m[0][0]*x + xf.m[0][1]*y + xf.m[0][2]*z + xf.m[0][3]),
		f32(xf.m[1][0]*x + xf.m[1][1]*y + xf.m[1][2]*z + xf.m[1][3]),
		f32(xf.m[2][0]*x + xf.m[2][1]*y + xf.m[2][2]*z + xf.m[2][3]),
	}
}

Asm_Edge :: struct {
	child_rep: u32,
	xf:        Mat4_F64,
}

collect_shell_faces :: proc(
	f: ^p21.File,
	id: u32,
	out: ^[dynamic]u32,
	depth := 0,
	max_faces := asm_max_faces_per_rep,
	alloc := context.temp_allocator,
) {
	if f == nil || out == nil { return }
	if depth > 6 || len(out^) >= max_faces { return }
	ent, ok := p21.file_find_entity(f, id)
	if !ok { return }
	if !ent.is_complex {
		switch ent.type_name {
		case "ADVANCED_FACE":
			append(out, id)
		case "CLOSED_SHELL", "OPEN_SHELL":
			pa := p21.parse_args(ent.args_raw, alloc)
			args := pa.values[pa.top.offset:pa.top.offset + pa.top.count]
			if len(args) >= 2 && args[1].kind == .List {
				for r in pa.values[args[1].list.offset:args[1].list.offset + args[1].list.count] {
					if len(out^) >= max_faces { return }
					if r.kind == .Ref {
						append(out, r.ref_id)
					}
				}
			}
		case "MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS":
			pa := p21.parse_args(ent.args_raw, alloc)
			args := pa.values[pa.top.offset:pa.top.offset + pa.top.count]
			if len(args) >= 2 && args[1].kind == .Ref {
				collect_shell_faces(f, args[1].ref_id, out, depth + 1, max_faces, alloc)
			}
			if ent.type_name == "BREP_WITH_VOIDS" && len(args) >= 3 && args[2].kind == .List {
				for r in pa.values[args[2].list.offset:args[2].list.offset + args[2].list.count] {
					if len(out^) >= max_faces { return }
					if r.kind == .Ref {
						collect_shell_faces(f, r.ref_id, out, depth + 1, max_faces, alloc)
					}
				}
			}
		case "SHELL_BASED_SURFACE_MODEL", "FACETED_BREP_SHAPE_REPRESENTATION":
			pa := p21.parse_args(ent.args_raw, alloc)
			args := pa.values[pa.top.offset:pa.top.offset + pa.top.count]
			if len(args) >= 2 && args[1].kind == .List {
				for r in pa.values[args[1].list.offset:args[1].list.offset + args[1].list.count] {
					if len(out^) >= max_faces { return }
					if r.kind == .Ref {
						collect_shell_faces(f, r.ref_id, out, depth + 1, max_faces, alloc)
					}
				}
			}
		}
	}
}

tessellate_single_face :: proc(
	f: ^p21.File,
	ent: ^p21.Entity,
	length_scale_mm: f64,
	angle_scale_rad: f64,
	grid_res: int,
	tris: ^[dynamic][3][3]f32,
	stats: ^STEP_Tess_Stats,
) {
	if ent.type_name != "ADVANCED_FACE" { return }
	stats.faces_total += 1
	rf, ok_rf := step_brep.extract_face_loops_3d(f, ent, length_scale_mm, max(grid_res, 8), context.temp_allocator)
	if !ok_rf {
		stats.faces_skipped += 1
		return
	}
	surf_ent, ok_se := p21.file_find_entity(f, rf.surface_id)
	if !ok_se {
		stats.faces_skipped += 1
		return
	}
	if asum, ok_a := step_brep.extract_analytic_surface(f, surf_ent, length_scale_mm, angle_scale_rad); ok_a {
		drew := false
		switch asum.kind {
		case .Plane:
			drew = tessellate_planar_face(&asum, &rf, tris)
			if drew { stats.faces_plane += 1 }
		case .Cylinder:
			drew = tessellate_curved_analytic_face(&asum, &rf, max(grid_res, 8), tris)
			if drew { stats.faces_cyl += 1 }
		case .Cone:
			drew = tessellate_curved_analytic_face(&asum, &rf, max(grid_res, 8), tris)
			if drew { stats.faces_cone += 1 }
		case .Sphere:
			drew = tessellate_curved_analytic_face(&asum, &rf, max(grid_res, 8), tris)
			if drew { stats.faces_sphere += 1 }
		case .Torus:
			drew = tessellate_curved_analytic_face(&asum, &rf, max(grid_res, 8), tris)
			if drew { stats.faces_torus += 1 }
		}
		if !drew {
			stats.faces_skipped += 1
		}
		return
	}
	if bsurf, _, ok_b := step_brep.extract_bspline_surface(f, surf_ent, length_scale_mm, context.temp_allocator); ok_b {
		tb, terr := nurbs.surface_tessellate_grid(&bsurf, max(grid_res, 8), max(grid_res, 8), context.temp_allocator)
		if terr == .None && len(tb.tris) > 0 {
			// Bulk reserve: one growth instead of log2(n) incremental reallocations on huge surfaces.
			reserve(tris, len(tris^) + len(tb.tris))
			if rf.same_sense {
				for tri in tb.tris {
					append(tris, tri)
				}
			} else {
				// ADVANCED_FACE.same_sense = false: the face normal opposes the surface normal,
				// so flip the winding to keep outward-facing triangles outward.
				for tri in tb.tris {
					append(tris, [3][3]f32{tri[0], tri[2], tri[1]})
				}
			}
			stats.faces_bspline += 1
			return
		}
	}
	stats.faces_skipped += 1
}

// Checks whether a SHAPE_REPRESENTATION entity's item list directly references `item_id`.
rep_contains_item :: proc(f: ^p21.File, rep_id, item_id: u32, alloc := context.temp_allocator) -> bool {
	ent, ok := p21.file_find_entity(f, rep_id)
	if !ok || ent.is_complex { return false }
	pa := p21.parse_args(ent.args_raw, alloc)
	args := pa.values[pa.top.offset:pa.top.offset + pa.top.count]
	if len(args) < 2 || args[1].kind != .List { return false }
	for item in pa.values[args[1].list.offset:args[1].list.offset + args[1].list.count] {
		if item.kind == .Ref && item.ref_id == item_id {
			return true
		}
	}
	return false
}

// Representation entity types whose `items` list may hold geometry directly
// (shells, breps, surface models) without an intermediate relationship link.
rep_is_geometry_rep :: proc(type_name: string) -> bool {
	switch type_name {
	case "SHAPE_REPRESENTATION",
	     "ADVANCED_BREP_SHAPE_REPRESENTATION",
	     "MANIFOLD_SURFACE_SHAPE_REPRESENTATION",
	     "FACETED_BREP_SHAPE_REPRESENTATION",
	     "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION",
	     "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION":
		return true
	}
	return false
}

// Extracts the parent->child transform for a CONTEXT_DEPENDENT_SHAPE_REPRESENTATION.
// Uses NAUO (relating_pd = parent, related_pd = child) via `pd_to_rep` so both SolidWorks
// (parent, child) and CATIA/OCCT/Fusion (child, parent) REPRESENTATION_RELATIONSHIP orders work identically.
resolve_cdsr_edge :: proc(
	f: ^p21.File,
	cdsr_ent: ^p21.Entity,
	scale_mm: f64,
	pd_to_rep: ^map[u32]u32,
	alloc := context.temp_allocator,
) -> (parent_rep, child_rep: u32, xf: Mat4_F64, ok: bool) {
	pa := p21.parse_args(cdsr_ent.args_raw, alloc)
	args := pa.values[pa.top.offset:pa.top.offset + pa.top.count]
	if len(args) < 1 || args[0].kind != .Ref {
		return 0, 0, {}, false
	}
	rr_ent, found := p21.file_find_entity(f, args[0].ref_id)
	if !found {
		return 0, 0, {}, false
	}
	rep1, rep2, idt_id: u32
	if rr_ent.is_complex {
		// `parts` indexes `f.complex_parts`: a truncated/over-long span must not index out of range.
		if u64(rr_ent.parts.offset) + u64(rr_ent.parts.count) > u64(len(f.complex_parts)) {
			return 0, 0, {}, false
		}
		for i := u32(0); i < rr_ent.parts.count; i += 1 {
			part := f.complex_parts[rr_ent.parts.offset + i]
			if part.type_name == "REPRESENTATION_RELATIONSHIP" {
				rpa := p21.parse_args(part.args_raw, alloc)
				rargs := rpa.values[rpa.top.offset:rpa.top.offset + rpa.top.count]
				if len(rargs) >= 4 && rargs[2].kind == .Ref && rargs[3].kind == .Ref {
					rep1 = rargs[2].ref_id
					rep2 = rargs[3].ref_id
				}
			} else if part.type_name == "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" {
				tpa := p21.parse_args(part.args_raw, alloc)
				targs := tpa.values[tpa.top.offset:tpa.top.offset + tpa.top.count]
				if len(targs) >= 1 && targs[0].kind == .Ref {
					idt_id = targs[0].ref_id
				}
			}
		}
	} else if rr_ent.type_name == "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" {
		// Simple (non-complex) relationship: (name, description, rep_1, rep_2, transformation_operator).
		// Some exporters emit this shape instead of the complex instance.
		rpa := p21.parse_args(rr_ent.args_raw, alloc)
		rargs := rpa.values[rpa.top.offset:rpa.top.offset + rpa.top.count]
		if len(rargs) >= 5 && rargs[2].kind == .Ref && rargs[3].kind == .Ref && rargs[4].kind == .Ref {
			rep1 = rargs[2].ref_id
			rep2 = rargs[3].ref_id
			idt_id = rargs[4].ref_id
		}
	} else {
		return 0, 0, {}, false
	}
	if rep1 == 0 || rep2 == 0 || idt_id == 0 {
		return 0, 0, {}, false
	}
	idt_ent, ok_i := p21.file_find_entity(f, idt_id)
	if !ok_i || idt_ent.type_name != "ITEM_DEFINED_TRANSFORMATION" {
		return 0, 0, {}, false
	}
	ipa := p21.parse_args(idt_ent.args_raw, alloc)
	iargs := ipa.values[ipa.top.offset:ipa.top.offset + ipa.top.count]
	if len(iargs) < 4 || iargs[2].kind != .Ref || iargs[3].kind != .Ref {
		return 0, 0, {}, false
	}
	ax1_id := iargs[2].ref_id
	ax2_id := iargs[3].ref_id
	fr1, ok1 := step_brep.resolve_axis2_placement(f, ax1_id, scale_mm)
	fr2, ok2 := step_brep.resolve_axis2_placement(f, ax2_id, scale_mm)
	if !ok1 || !ok2 {
		return 0, 0, {}, false
	}

	p_rep := rep1
	c_rep := rep2
	resolved_nauo := false
	if len(args) >= 2 && args[1].kind == .Ref {
		pds_ent, ok_p := p21.file_find_entity(f, args[1].ref_id)
		if ok_p && pds_ent.type_name == "PRODUCT_DEFINITION_SHAPE" {
			ppa := p21.parse_args(pds_ent.args_raw, alloc)
			pargs := ppa.values[ppa.top.offset:ppa.top.offset + ppa.top.count]
			if len(pargs) >= 3 && pargs[2].kind == .Ref {
				nauo_ent, ok_n := p21.file_find_entity(f, pargs[2].ref_id)
				if ok_n && nauo_ent.type_name == "NEXT_ASSEMBLY_USAGE_OCCURRENCE" {
					npa := p21.parse_args(nauo_ent.args_raw, alloc)
					nargs := npa.values[npa.top.offset:npa.top.offset + npa.top.count]
					if len(nargs) >= 5 && nargs[3].kind == .Ref && nargs[4].kind == .Ref {
						rel_rep, has_rel := pd_to_rep[nargs[3].ref_id]
						cld_rep, has_cld := pd_to_rep[nargs[4].ref_id]
						if has_rel && has_cld {
							if rel_rep == rep2 && cld_rep == rep1 {
								p_rep = rep2
								c_rep = rep1
								resolved_nauo = true
							} else if rel_rep == rep1 && cld_rep == rep2 {
								p_rep = rep1
								c_rep = rep2
								resolved_nauo = true
							}
						}
					}
				}
			}
		}
	}

	m1 := mat4_from_frame(fr1)
	m2 := mat4_from_frame(fr2)
	// Map child local coords -> parent coords: xf = M(parent_frame) * inv(M(child_frame)).
	// Ownership comes from the resolved NAUO first: ITEM_DEFINED_TRANSFORMATION's item_1 (frame m1)
	// belongs to rep1 and item_2 (frame m2) to rep2, so `rep1 == c_rep` means m1 is the child-side
	// frame. When the NAUO chain did not resolve (or rep1 == rep2), fall back to `items` ownership.
	child_owns_first := rep1 == c_rep
	if !resolved_nauo || p_rep == c_rep {
		if rep_contains_item(f, c_rep, ax1_id, alloc) || rep_contains_item(f, p_rep, ax2_id, alloc) {
			child_owns_first = true
		} else if rep_contains_item(f, p_rep, ax1_id, alloc) || rep_contains_item(f, c_rep, ax2_id, alloc) {
			child_owns_first = false
			p_rep, c_rep = c_rep, p_rep
		}
	}
	if child_owns_first {
		xf = mat4_mul(m2, mat4_inv_rigid(m1))
	} else {
		xf = mat4_mul(m1, mat4_inv_rigid(m2))
	}
	// Reject placements that are non-finite, absurdly large or degenerate (zero-scaled frames):
	// a single such edge would otherwise poison every instance below it.
	if !mat4_is_sane(xf) { return 0, 0, {}, false }
	det := mat4_det3(xf)
	if !asm_finite(det) || (det < 1.0e-12 && det > -1.0e-12) {
		return 0, 0, {}, false
	}
	return p_rep, c_rep, xf, true
}

// Tessellates a STEP file with full assembly instancing if CONTEXT_DEPENDENT_SHAPE_REPRESENTATION edges exist.
// Returns used_assembly=false if no assembly links were found so the caller can run flat tessellation.
tessellate_step_assembly :: proc(
	f: ^p21.File,
	grid_res := 10,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, instances: int, used_assembly: bool, ok: bool) {
	if f == nil {
		return {}, {}, 0, false, false
	}
	// Keep the tessellation resolution in a range the surface kernels can actually honor.
	gr := grid_res
	if gr < 1 { gr = 1 }
	if gr > 512 { gr = 512 }
	// Unit scales only: a full summarize() walk would scan every entity in multi-million-entity files.
	length_scale_mm, angle_scale_rad := step_brep.detect_unit_scales(f)
	// All of the state below is call-local scratch, so it must die with the call: a dynamic arena
	// keeps ~288 MB of intermediate maps/slices out of `context.temp_allocator` (which callers do not
	// reset between assemblies) at a handful of allocations instead of thousands of them.
	// `mesh_from_triangles` copies `world_tris` into `allocator` before returning, so destroying the
	// arena on the way out never frees returned geometry.
	work_arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&work_arena)
	defer mem.dynamic_arena_destroy(&work_arena)
	work := mem.dynamic_arena_allocator(&work_arena)

	children := make(map[u32][dynamic]Asm_Edge, 64, work)
	is_child := make(map[u32]bool, 64, work)
	all_parents := make(map[u32]bool, 64, work)
	rep_to_brep := make(map[u32][dynamic]u32, 64, work)
	pd_to_rep := make(map[u32]u32, 64, work)

	// Pass 1: build PRODUCT_DEFINITION -> SHAPE_REPRESENTATION map + SRR links.
	for &ent in f.entities {
		if ent.is_complex { continue }
		if ent.type_name == "SHAPE_DEFINITION_REPRESENTATION" {
			pa := p21.parse_args(ent.args_raw, work)
			args := pa.values[pa.top.offset:pa.top.offset + pa.top.count]
			if len(args) >= 2 && args[0].kind == .Ref && args[1].kind == .Ref {
				pds_ent, ok_p := p21.file_find_entity(f, args[0].ref_id)
				if ok_p && pds_ent.type_name == "PRODUCT_DEFINITION_SHAPE" {
					ppa := p21.parse_args(pds_ent.args_raw, work)
					pargs := ppa.values[ppa.top.offset:ppa.top.offset + ppa.top.count]
					if len(pargs) >= 3 && pargs[2].kind == .Ref {
						// Prefer the primary SHAPE_REPRESENTATION over secondary ABSR entries.
						if rent, ok_r := p21.file_find_entity(f, args[1].ref_id); ok_r && rent.type_name == "SHAPE_REPRESENTATION" {
							pd_to_rep[pargs[2].ref_id] = args[1].ref_id
						} else if pargs[2].ref_id not_in pd_to_rep {
							pd_to_rep[pargs[2].ref_id] = args[1].ref_id
						}
					}
				}
			}
		} else if ent.type_name == "SHAPE_REPRESENTATION_RELATIONSHIP" {
			pa := p21.parse_args(ent.args_raw, work)
			args := pa.values[pa.top.offset:pa.top.offset + pa.top.count]
			if len(args) >= 4 && args[2].kind == .Ref && args[3].kind == .Ref {
				a := args[2].ref_id
				b := args[3].ref_id
				arr_a, has_a := rep_to_brep[a]
				if !has_a {
					arr_a = make([dynamic]u32, 0, 4, work)
				}
				append(&arr_a, b)
				rep_to_brep[a] = arr_a

				arr_b, has_b := rep_to_brep[b]
				if !has_b {
					arr_b = make([dynamic]u32, 0, 4, work)
				}
				append(&arr_b, a)
				rep_to_brep[b] = arr_b
			}
		}
	}

	// Pass 2: resolve CONTEXT_DEPENDENT_SHAPE_REPRESENTATION assembly edges.
	cdsr_count := 0
	for &ent in f.entities {
		if cdsr_count >= asm_max_edges { break }
		if ent.is_complex || ent.type_name != "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION" {
			continue
		}
		p_rep, c_rep, xf, ok_e := resolve_cdsr_edge(f, &ent, length_scale_mm, &pd_to_rep, work)
		if !ok_e { continue }
		cdsr_count += 1
		edges, has_edges := children[p_rep]
		if !has_edges {
			edges = make([dynamic]Asm_Edge, 0, 4, work)
		}
		append(&edges, Asm_Edge{child_rep = c_rep, xf = xf})
		children[p_rep] = edges
		is_child[c_rep] = true
		all_parents[p_rep] = true
	}
	if cdsr_count == 0 {
		return {}, {}, 0, false, false
	}

	// Tessellate each unique geometry-bearing representation once (cached by rep_id).
	rep_cache := make(map[u32][][3][3]f32, 64, work)

	get_rep_tris :: proc(
		f: ^p21.File,
		rep_id: u32,
		length_scale_mm: f64,
		angle_scale_rad: f64,
		grid_res: int,
		rep_to_brep: ^map[u32][dynamic]u32,
		rep_cache: ^map[u32][][3][3]f32,
		stats: ^STEP_Tess_Stats,
		alloc: mem.Allocator,
	) -> [][3][3]f32 {
		if cached, found := rep_cache[rep_id]; found {
			return cached
		}
		face_ids := make([dynamic]u32, alloc)
		// Inspect items directly on rep_id AND any linked ADVANCED_BREP_SHAPE_REPRESENTATION.
		// rep_id itself is always scanned: Fusion/Onshape exports put geometry items straight on a
		// plain SHAPE_REPRESENTATION without any SHAPE_REPRESENTATION_RELATIONSHIP link.
		cand_reps := make([dynamic]u32, 0, 4, alloc)
		cand_seen := make(map[u32]bool, 8, alloc)
		append(&cand_reps, rep_id)
		cand_seen[rep_id] = true
		if links, has := rep_to_brep[rep_id]; has {
			for lid in links {
				if cand_seen[lid] { continue }
				cand_seen[lid] = true
				append(&cand_reps, lid)
			}
		}
		for cid in cand_reps {
			if len(face_ids) >= asm_max_faces_per_rep { break }
			cent, ok_c := p21.file_find_entity(f, cid)
			if !ok_c || cent.is_complex { continue }
			if !rep_is_geometry_rep(cent.type_name) { continue }
			pa := p21.parse_args(cent.args_raw, alloc)
			args := pa.values[pa.top.offset:pa.top.offset + pa.top.count]
			if len(args) >= 2 && args[1].kind == .List {
				for item in pa.values[args[1].list.offset:args[1].list.offset + args[1].list.count] {
					if len(face_ids) >= asm_max_faces_per_rep { break }
					if item.kind == .Ref {
						collect_shell_faces(f, item.ref_id, &face_ids, 0, asm_max_faces_per_rep, alloc)
					}
				}
			}
		}
		// `local_tris` comes from the call-local arena: `rep_cache` hands out these slices, so they
		// must stay valid for the whole walk (they do, until the arena is destroyed on return).
		want := len(face_ids) * 4
		if want > asm_max_total_tris { want = asm_max_total_tris }
		local_tris := make([dynamic][3][3]f32, 0, want, alloc)
		seen := make(map[u32]bool, len(face_ids), alloc)
		face_arena: mem.Dynamic_Arena
		mem.dynamic_arena_init(&face_arena, context.allocator)
		defer mem.dynamic_arena_destroy(&face_arena)
		face_tmp := mem.dynamic_arena_allocator(&face_arena)
		saved_tmp := context.temp_allocator
		context.temp_allocator = face_tmp
		defer context.temp_allocator = saved_tmp
		emitted_faces := 0
		for fid in face_ids {
			if len(local_tris) >= asm_max_total_tris { break }
			if seen[fid] { continue }
			seen[fid] = true
			if fent, ok_f := p21.file_find_entity(f, fid); ok_f {
				tessellate_single_face(f, fent, length_scale_mm, angle_scale_rad, grid_res, &local_tris, stats)
				emitted_faces += 1
				if (emitted_faces & 63) == 0 {
					mem.dynamic_arena_free_all(&face_arena)
				}
			}
		}
		res := local_tris[:]
		rep_cache[rep_id] = res
		return res
	}

	world_tris := make([dynamic][3][3]f32, work)
	max_instances := asm_max_instances
	max_depth := asm_max_depth
	max_world_tris := asm_max_total_tris
	// Fixed path-local stack of active representations (depth <= max_depth).
	// Guards against looped CDSR graphs, which would otherwise blow up to 2^16 fan-out.
	path_stack: [asm_max_depth + 1]u32

	walk :: proc(
		f: ^p21.File,
		rep_id: u32,
		xf: Mat4_F64,
		depth: int,
		length_scale_mm: f64,
		angle_scale_rad: f64,
		grid_res: int,
		children: ^map[u32][dynamic]Asm_Edge,
		rep_to_brep: ^map[u32][dynamic]u32,
		rep_cache: ^map[u32][][3][3]f32,
		world_tris: ^[dynamic][3][3]f32,
		stats: ^STEP_Tess_Stats,
		instances: ^int,
		max_instances: int,
		max_depth: int,
		max_world_tris: int,
		path: ^[asm_max_depth + 1]u32,
		alloc: mem.Allocator,
	) {
		if world_tris == nil || path == nil || children == nil { return }
		depth_limit := max_depth
		if depth_limit > len(path^) - 1 { depth_limit = len(path^) - 1 }
		if depth > depth_limit || instances^ >= max_instances { return }
		if !mat4_is_sane(xf) { return }
		if len(world_tris^) >= max_world_tris {
			// Triangle budget exhausted: stop the walk instead of growing without bound.
			return
		}
		// Cycle check: this representation is already active on the current path.
		for i := 0; i < depth; i += 1 {
			if path[i] == rep_id { return }
		}
		path[depth] = rep_id
		local := get_rep_tris(f, rep_id, length_scale_mm, angle_scale_rad, grid_res, rep_to_brep, rep_cache, stats, alloc)
		if len(local) > 0 {
			room := max_world_tris - len(world_tris^)
			if len(local) > room {
				// Never slice mid-face and emit a holey mesh: stop before appending an incomplete instance.
				return
			}
			instances^ += 1
			reserve(world_tris, len(world_tris^) + len(local))
			// A mirrored placement (negative determinant) reverses handedness, so winding must flip
			// to keep outward-facing triangles outward.
			flip := mat4_det3(xf) < 0
			if flip {
				for tri in local {
					append(world_tris, [3][3]f32{
						mat4_apply_pt(xf, tri[0]),
						mat4_apply_pt(xf, tri[2]),
						mat4_apply_pt(xf, tri[1]),
					})
				}
			} else {
				for tri in local {
					append(world_tris, [3][3]f32{
						mat4_apply_pt(xf, tri[0]),
						mat4_apply_pt(xf, tri[1]),
						mat4_apply_pt(xf, tri[2]),
					})
				}
			}
		}
		if edges, has := children[rep_id]; has {
			for e in edges {
				walk(f, e.child_rep, mat4_mul(xf, e.xf), depth + 1, length_scale_mm, angle_scale_rad, grid_res, children, rep_to_brep, rep_cache, world_tris, stats, instances, max_instances, depth_limit, max_world_tris, path, alloc)
			}
		}
	}

	// Deterministic root traversal: map iteration order is not stable.
	roots := make([dynamic]u32, 0, 16, work)
	for p_rep in all_parents {
		if is_child[p_rep] { continue }
		append(&roots, p_rep)
	}
	slice.sort(roots[:])
	if len(roots) == 0 {
		// Fully cyclic graph: every parent is also someone's child, so no true root exists.
		// Fall back to the lowest representation id so the model is not silently dropped.
		smallest := max(u32)
		for p_rep in all_parents {
			if p_rep < smallest { smallest = p_rep }
		}
		if smallest != max(u32) {
			append(&roots, smallest)
		}
	}
	// Modest pre-size: each root instance contributes at least a few dozen triangles on average.
	pre := len(roots) * 64
	if pre > asm_max_total_tris { pre = asm_max_total_tris }
	reserve(&world_tris, pre)

	for p_rep in roots {
		walk(f, p_rep, mat4_identity(), 0, length_scale_mm, angle_scale_rad, gr, &children, &rep_to_brep, &rep_cache, &world_tris, &stats, &instances, max_instances, max_depth, max_world_tris, &path_stack, work)
	}

	if len(world_tris) == 0 {
		// The assembly graph resolved but produced no geometry: report `used_assembly = false` so the
		// caller falls back to flat face traversal instead of failing hard with 0 triangles.
		return {}, stats, instances, false, false
	}
	m = mesh.mesh_from_triangles(world_tris[:], allocator, false)
	return m, stats, instances, true, true
}
