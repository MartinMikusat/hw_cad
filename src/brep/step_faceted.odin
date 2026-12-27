package brep

import "core:math"
import "hwcad:mesh"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Tessellate STEP Part-21 FACETED_BREP / POLY_LOOP faces (e.g. AP242 files emitted by
//       step_export.odin or external mesh-backed STEP exporters) into a watertight Tri_Mesh.
// Wiring: Fallback invoked by tessellate_step_file (step_mesh.odin) when a file carries zero
//         ADVANCED_FACE triangles; reuses step_p21.parse_args and step_brep.extract_length_scale /
//         resolve_cartesian_point.

@(private = "file")
sf_resolve_point :: proc(
	f: ^p21.File,
	id: u32,
	scale_mm: f64,
	pos_cache: ^map[u32][3]f32,
) -> (p: [3]f32, ok: bool) {
	if pos_cache != nil {
		if cached, has := pos_cache^[id]; has {
			return cached, true
		}
	}
	ent, found := p21.file_find_entity(f, id)
	if !found {
		return {}, false
	}
	if ent.type_name == "VERTEX_POINT" {
		vpa := p21.parse_args(ent.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&vpa)
		if vpa.top.count < 2 {
			return {}, false
		}
		vvals := step_brep.step_values(&vpa, vpa.top)
		if vvals[1].kind != .Ref {
			return {}, false
		}
		ent, found = p21.file_find_entity(f, vvals[1].ref_id)
		if !found {
			return {}, false
		}
	}
	if ent.type_name != "CARTESIAN_POINT" {
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	if pa.top.count < 2 {
		return {}, false
	}
	vals := step_brep.step_values(&pa, pa.top)
	if vals[1].kind != .List || vals[1].list.count < 3 {
		return {}, false
	}
	coords := step_brep.step_values(&pa, vals[1].list)
	out: [3]f64
	for k in 0 ..< 3 {
		#partial switch coords[k].kind {
		case .Real: out[k] = coords[k].real_val * scale_mm
		case .Int:  out[k] = f64(coords[k].int_val) * scale_mm
		case: return {}, false
		}
	}
	res := [3]f32{f32(out[0]), f32(out[1]), f32(out[2])}
	for k in 0 ..< 3 {
		if math.is_nan(res[k]) || math.is_inf(res[k], 0) {
			return {}, false
		}
	}
	if pos_cache != nil {
		pos_cache^[id] = res
	}
	return res, true
}

@(private = "file")
sf_orient2d :: proc(a, b, c: [2]f64) -> f64 {
	return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

@(private = "file")
sf_newell_normal :: proc(pts: [][3]f32) -> [3]f64 {
	n: [3]f64
	for i in 0 ..< len(pts) {
		a := pts[i]
		b := pts[(i + 1) % len(pts)]
		ax, ay, az := f64(a[0]), f64(a[1]), f64(a[2])
		bx, by, bz := f64(b[0]), f64(b[1]), f64(b[2])
		n[0] += (ay - by) * (az + bz)
		n[1] += (az - bz) * (ax + bx)
		n[2] += (ax - bx) * (ay + by)
	}
	return n
}

// Emits one triangle unless it is degenerate (zero area / non-finite), flipping the winding
// when `flip` is set. Returns true when a triangle was appended.
@(private = "file")
sf_emit_tri :: proc(tris: ^[dynamic][3][3]f32, a, b, c: [3]f32, flip: bool) -> bool {
	ux := f64(b[0]) - f64(a[0])
	uy := f64(b[1]) - f64(a[1])
	uz := f64(b[2]) - f64(a[2])
	vx := f64(c[0]) - f64(a[0])
	vy := f64(c[1]) - f64(a[1])
	vz := f64(c[2]) - f64(a[2])
	nx := uy * vz - uz * vy
	ny := uz * vx - ux * vz
	nz := ux * vy - uy * vx
	area2 := nx * nx + ny * ny + nz * nz
	if !(area2 > 0) || math.is_nan(area2) || math.is_inf(area2, 0) {
		return false
	}
	if flip {
		append(tris, [3][3]f32{a, c, b})
	} else {
		append(tris, [3][3]f32{a, b, c})
	}
	return true
}

// Triangulates a planar (possibly non-convex) POLY_LOOP. Computes the Newell normal, projects
// onto an orthonormal in-plane 2D basis, fans provably convex loops, otherwise ear-clips.
// Degenerate (zero-area) triangles are dropped. Returns the number of triangles emitted.
@(private = "file")
sf_triangulate_loop :: proc(pts: [][3]f32, flip: bool, tris: ^[dynamic][3][3]f32) -> int {
	n := len(pts)
	if n < 3 {
		return 0
	}
	normal := sf_newell_normal(pts)
	nlen := normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]
	if !(nlen > 0) || math.is_nan(nlen) || math.is_inf(nlen, 0) {
		return 0
	}
	inv := 1.0 / math.sqrt(nlen)
	nn := [3]f64{normal[0] * inv, normal[1] * inv, normal[2] * inv}
	up := [3]f64{0, 0, 1}
	if abs(nn[2]) > 0.9 {
		up = [3]f64{1, 0, 0}
	}
	// e1 = normalize(up x nn); e2 = nn x e1, so (e1, e2, nn) is right-handed and CCW in the
	// projected 2D plane matches CCW about the Newell normal.
	e1 := [3]f64{
		up[1] * nn[2] - up[2] * nn[1],
		up[2] * nn[0] - up[0] * nn[2],
		up[0] * nn[1] - up[1] * nn[0],
	}
	e1len := math.sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2])
	if !(e1len > 0) {
		return 0
	}
	e1 = [3]f64{e1[0] / e1len, e1[1] / e1len, e1[2] / e1len}
	e2 := [3]f64{
		nn[1] * e1[2] - nn[2] * e1[1],
		nn[2] * e1[0] - nn[0] * e1[2],
		nn[0] * e1[1] - nn[1] * e1[0],
	}
	p2 := make([][2]f64, n, context.temp_allocator)
	defer delete(p2, context.temp_allocator)
	for i in 0 ..< n {
		px, py, pz := f64(pts[i][0]), f64(pts[i][1]), f64(pts[i][2])
		p2[i] = [2]f64{
			px * e1[0] + py * e1[1] + pz * e1[2],
			px * e2[0] + py * e2[1] + pz * e2[2],
		}
	}
	area2d: f64 = 0
	for i in 0 ..< n {
		j := (i + 1) % n
		area2d += p2[i][0] * p2[j][1] - p2[j][0] * p2[i][1]
	}
	if !(area2d > 0) {
		return 0
	}

	// Fan is only safe when the projected loop is provably convex.
	convex := true
	for i in 0 ..< n {
		a := p2[(i + n - 1) % n]
		b := p2[i]
		c := p2[(i + 1) % n]
		if sf_orient2d(a, b, c) < 0 {
			convex = false
			break
		}
	}
	emitted := 0
	if convex {
		for i in 1 ..< n - 1 {
			if sf_emit_tri(tris, pts[0], pts[i], pts[i + 1], flip) {
				emitted += 1
			}
		}
		return emitted
	}

	// Non-convex: ear clipping in the projected 2D plane.
	remaining := make([dynamic]int, 0, n, context.temp_allocator)
	defer delete(remaining)
	for i in 0 ..< n {
		append(&remaining, i)
	}
	guard := 0
	for len(remaining) > 3 && guard < n * n {
		guard += 1
		rn := len(remaining)
		found_ear := false
		for i in 0 ..< rn {
			ia := remaining[(i + rn - 1) % rn]
			ib := remaining[i]
			ic := remaining[(i + 1) % rn]
			if sf_orient2d(p2[ia], p2[ib], p2[ic]) <= 0 {
				continue
			}
			inside := false
			for j in 0 ..< rn {
				ij := remaining[j]
				if ij == ia || ij == ib || ij == ic {
					continue
				}
				// Use >= 0 so a reflex vertex sitting exactly ON the ear diagonal (e.g. an
				// L-shape notch corner) blocks the diagonal instead of cutting across the notch.
				if sf_orient2d(p2[ia], p2[ib], p2[ij]) >= 0 &&
				   sf_orient2d(p2[ib], p2[ic], p2[ij]) >= 0 &&
				   sf_orient2d(p2[ic], p2[ia], p2[ij]) >= 0 {
					inside = true
					break
				}
			}
			if inside {
				continue
			}
			if sf_emit_tri(tris, pts[ia], pts[ib], pts[ic], flip) {
				emitted += 1
			}
			ordered_remove(&remaining, i)
			found_ear = true
			break
		}
		if !found_ear {
			break
		}
	}
	if len(remaining) == 3 {
		if sf_emit_tri(tris, pts[remaining[0]], pts[remaining[1]], pts[remaining[2]], flip) {
			emitted += 1
		}
	}
	return emitted
}

// Walks FACE_SURFACE / FACE_OUTER_BOUND / POLY_LOOP records (or standalone POLY_LOOP records)
// and emits outward-wound triangles scaled to millimetres. Honors `same_sense` on FACE_SURFACE
// so closed FACETED_BREP round-trips preserve exact signed volume and winding. Faces carrying
// more than one bound (i.e. inner holes) are skipped rather than sealed solid.
tessellate_faceted_step_file :: proc(
	f: ^p21.File,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	if f == nil || len(f.entities) == 0 {
		return {}, {}, false
	}
	scale_mm, _ := step_brep.detect_unit_scales(f)
	if !(scale_mm > 0) {
		scale_mm = 1.0
	}

	tris := make([dynamic][3][3]f32, 0, len(f.entities) / 3 + 1, context.temp_allocator)
	defer delete(tris)

	// Shared point/vertex entities are referenced by many loops; parse each once.
	pos_cache := make(map[u32][3]f32, 64, context.temp_allocator)
	defer delete(pos_cache)

	// Collect per-POLY_LOOP orientation hint from enclosing FACE_SURFACE -> FACE_OUTER_BOUND.
	// Default is true (forward loop order).
	poly_pts := make([dynamic][3]f32, 0, 8, context.temp_allocator)
	defer delete(poly_pts)

	for &ent in f.entities {
		if ent.type_name != "FACE_SURFACE" {
			continue
		}
		stats.faces_total += 1
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&pa)
		if pa.top.count < 4 {
			stats.faces_skipped += 1
			continue
		}
		vals := step_brep.step_values(&pa, pa.top)
		if vals[1].kind != .List || vals[1].list.count == 0 {
			stats.faces_skipped += 1
			continue
		}
		// More than one bound means this face has inner hole loops; skip it instead of
		// filling the holes solid.
		if vals[1].list.count > 1 {
			stats.faces_skipped += 1
			continue
		}
		same_sense := true
		if vals[3].kind == .Enum && vals[3].str_val == "F" {
			same_sense = false
		}
		bounds := step_brep.step_values(&pa, vals[1].list)
		// Prefer FACE_OUTER_BOUND; fall back to the first referenced bound.
		sel_id: u32
		have_sel := false
		for bval in bounds {
			if bval.kind != .Ref {
				continue
			}
			if !have_sel {
				sel_id = bval.ref_id
				have_sel = true
			}
			bent, bok := p21.file_find_entity(f, bval.ref_id)
			if bok && bent.type_name == "FACE_OUTER_BOUND" {
				sel_id = bval.ref_id
				have_sel = true
				break
			}
		}
		emitted_any := false
		if have_sel {
			bent, bok := p21.file_find_entity(f, sel_id)
			if bok && (bent.type_name == "FACE_OUTER_BOUND" || bent.type_name == "FACE_BOUND") {
				bpa := p21.parse_args(bent.args_raw, context.temp_allocator)
				defer p21.parsed_args_destroy(&bpa)
				if bpa.top.count >= 3 {
					bvals := step_brep.step_values(&bpa, bpa.top)
					if bvals[1].kind == .Ref {
						b_sense := true
						if bvals[2].kind == .Enum && bvals[2].str_val == "F" {
							b_sense = false
						}
						lent, lok := p21.file_find_entity(f, bvals[1].ref_id)
						if lok && lent.type_name == "POLY_LOOP" {
							lpa := p21.parse_args(lent.args_raw, context.temp_allocator)
							defer p21.parsed_args_destroy(&lpa)
							if lpa.top.count >= 2 {
								lvals := step_brep.step_values(&lpa, lpa.top)
								if lvals[1].kind == .List && lvals[1].list.count >= 3 {
									refs := step_brep.step_values(&lpa, lvals[1].list)
									clear(&poly_pts)
									valid := true
									for rv in refs {
										if rv.kind != .Ref {
											valid = false
											break
										}
										pt, pok := sf_resolve_point(f, rv.ref_id, scale_mm, &pos_cache)
										if !pok {
											valid = false
											break
										}
										append(&poly_pts, pt)
									}
									if valid && len(poly_pts) >= 3 {
										flip := same_sense != b_sense
										if sf_triangulate_loop(poly_pts[:], flip, &tris) > 0 {
											emitted_any = true
										}
									}
								}
							}
						}
					}
				}
			}
		}
		if emitted_any {
			stats.faces_plane += 1
		} else {
			stats.faces_skipped += 1
		}
	}

	if stats.faces_plane == 0 && stats.faces_skipped == 0 {
		// Standalone POLY_LOOP records without FACE_SURFACE wrappers. Skipped FACE_SURFACE
		// records (e.g. faces with holes) must not be rescued as standalone loops.
		for &ent in f.entities {
			if ent.type_name != "POLY_LOOP" {
				continue
			}
			stats.faces_total += 1
			lpa := p21.parse_args(ent.args_raw, context.temp_allocator)
			defer p21.parsed_args_destroy(&lpa)
			if lpa.top.count < 2 {
				stats.faces_skipped += 1
				continue
			}
			lvals := step_brep.step_values(&lpa, lpa.top)
			if lvals[1].kind != .List || lvals[1].list.count < 3 {
				stats.faces_skipped += 1
				continue
			}
			refs := step_brep.step_values(&lpa, lvals[1].list)
			clear(&poly_pts)
			valid := true
			for rv in refs {
				if rv.kind != .Ref {
					valid = false
					break
				}
				pt, pok := sf_resolve_point(f, rv.ref_id, scale_mm, &pos_cache)
				if !pok {
					valid = false
					break
				}
				append(&poly_pts, pt)
			}
			if valid && len(poly_pts) >= 3 && sf_triangulate_loop(poly_pts[:], false, &tris) > 0 {
				stats.faces_plane += 1
			} else {
				stats.faces_skipped += 1
			}
		}
	}

	if stats.faces_plane == 0 && stats.faces_skipped > 0 {
		return {}, stats, false
	}
	if len(tris) == 0 {
		return {}, stats, false
	}
	m = mesh.mesh_from_triangles(tris[:], allocator, false)
	return m, stats, true
}
