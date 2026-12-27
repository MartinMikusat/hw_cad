package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"
import poly "polygon:"

// Role: Parametric watertight electronics project enclosure base (true single-manifold shell + optional 4 corner standoffs).
// Wiring: Uses sketch2d + hw_polygon exact-integer triangulation so every outer/inner/rim/floor edge has count 2
//         with zero hidden internal seam faces.

// A corner standoff is placed `standoff_inset_mm` in from each inner wall. When
// the inner profile is rounded, the corner arc centre sits closer to the corner
// than the boss centre, so the boss has to clear the arc by this much slack on top
// of the exact sqrt(2) reach; anything larger would hide a real pierce.
ENCLOSURE_CLEARANCE_SLACK_MM :: 1.0e-6

Enclosure_Spec :: struct {
	outer_w_mm:         f64, // X extent (> 0, <= PLATE_MAX_DIM_MM)
	outer_d_mm:         f64, // Y extent (> 0, <= PLATE_MAX_DIM_MM)
	outer_h_mm:         f64, // Z extent (> floor_mm, <= PLATE_MAX_DIM_MM)
	wall_mm:            f64, // side wall thickness (>= PLATE_MIN_THICK_MM)
	floor_mm:           f64, // bottom floor thickness (>= PLATE_MIN_THICK_MM, < outer_h_mm)
	corner_r_mm:        f64, // 0 = sharp rectangle; clamped < min(w,d)/2
	standoff_r_mm:      f64, // 0 = no corner standoffs
	standoff_h_mm:      f64, // height above floor (0 < h <= outer_h_mm - floor_mm)
	standoff_bore_r_mm: f64, // blind pilot bore radius (0 <= r < standoff_r_mm)
	standoff_inset_mm:  f64, // offset inward from inner wall edge (>= standoff_r_mm)
	segs:               int, // arc segments (default 24, clamp 8..128)
}

@(private = "file")
append_shifted_mesh :: proc(dst: ^[dynamic][3][3]f32, src: ^mesh.Tri_Mesh, dx, dy, dz: f32) {
	if src.tri_count <= 0 {
		return
	}
	// One reserve per standoff keeps the append path from reallocating (and
	// copying the whole shell) triangle after triangle.
	reserve(dst, len(dst) + src.tri_count)
	for t := 0; t < src.tri_count; t += 1 {
		i0 := src.idx[3 * t + 0]
		i1 := src.idx[3 * t + 1]
		i2 := src.idx[3 * t + 2]
		append(dst, [3][3]f32{
			{src.vx[i0] + dx, src.vy[i0] + dy, src.vz[i0] + dz},
			{src.vx[i1] + dx, src.vy[i1] + dy, src.vz[i1] + dz},
			{src.vx[i2] + dx, src.vy[i2] + dy, src.vz[i2] + dz},
		})
	}
}

// enclosure_path_vertex_count is the ring-vertex total the vertex budget and the
// triangle pre-reserve are sized from.
@(private = "file")
enclosure_path_vertex_count :: proc(paths: poly.Paths64) -> int {
	n := 0
	for path in paths {
		n += len(path)
	}
	return n
}

@(private = "file")
enclosure_emit_cap :: proc(
	dst: ^[dynamic][3][3]f32,
	outline: poly.Paths64,
	scale: i64,
	z_mm: f64,
	upward: bool,
	temp: type_of(context.allocator),
) -> bool {
	caps, ok_c := poly.triangulate(outline, temp, true)
	if !ok_c || len(caps) == 0 { return false }
	// The triangulation output is owned by `temp`; release it once the quads are
	// copied into the caller's triangle soup instead of leaking into the arena.
	defer poly.destroy_paths(caps, temp)
	for tri in caps {
		if len(tri) != 3 { continue }
		cross := f64(tri[0].x) * f64(tri[1].y - tri[2].y) +
			f64(tri[1].x) * f64(tri[2].y - tri[0].y) +
			f64(tri[2].x) * f64(tri[0].y - tri[1].y)
		if cross == 0 { continue }
		a := plate_vertex(tri[0], scale, z_mm)
		b := plate_vertex(tri[1], scale, z_mm)
		c := plate_vertex(tri[2], scale, z_mm)
		if cross < 0 { b, c = c, b }
		if upward {
			append(dst, [3][3]f32{a, b, c})
		} else {
			append(dst, [3][3]f32{c, b, a})
		}
	}
	return true
}

@(private = "file")
enclosure_emit_walls :: proc(
	dst: ^[dynamic][3][3]f32,
	outline: poly.Paths64,
	scale: i64,
	z0, z1: f64,
	inward: bool,
) -> bool {
	for path in outline {
		n := len(path)
		// A two-point ring would emit a zero-area wall quad that survives the
		// watertight quantizer as a pair of coincident edges; report it instead of
		// silently dropping the ring.
		if n < 3 { return false }
		for i in 0 ..< n {
			j := (i + 1) % n
			a0 := plate_vertex(path[i], scale, z0)
			b0 := plate_vertex(path[j], scale, z0)
			a1 := plate_vertex(path[i], scale, z1)
			b1 := plate_vertex(path[j], scale, z1)
			if inward {
				append(dst, [3][3]f32{a0, a1, b1})
				append(dst, [3][3]f32{a0, b1, b0})
			} else {
				append(dst, [3][3]f32{a0, b0, b1})
				append(dst, [3][3]f32{a0, b1, a1})
			}
		}
	}
	return true
}

@(private = "file")
enclosure_snap_loop :: proc(loop: [][2]f64, scale: i64, temp: type_of(context.allocator)) -> (poly.Paths64, bool) {
	if len(loop) < 3 { return nil, false }
	raw := make(poly.Paths64, 1, temp)
	raw[0] = sketch2d.loop_to_path64(loop, scale, temp)
	defer poly.destroy_paths(raw, temp)
	// preserve_collinear = false keeps the union's vertex set identical to the one
	// poly.triangulate produces (it drops collinear ring points too), so no wall
	// edge is left dangling against a cap that skipped its midpoint.
	out, ok_u := poly.boolean(.Union, .Even_Odd, raw, nil, temp, preserve_collinear = false)
	if !ok_u || len(out) == 0 { return nil, false }
	for path in out {
		// Snap drift can collapse a short ring below three vertices; a degenerate
		// ring cannot carry walls, so fail loudly rather than emit an open shell.
		if len(path) < 3 {
			poly.destroy_paths(out, temp)
			return nil, false
		}
	}
	// Ensure CCW winding on single outer/inner loop.
	if sketch2d.paths_area_mm2(out, scale) < 0 {
		for &p in out {
			n := len(p)
			for i in 0 ..< n / 2 { p[i], p[n - 1 - i] = p[n - 1 - i], p[i] }
		}
	}
	return out, true
}

// Builds a watertight electronics enclosure base centered on XY with Z in [0, outer_h_mm].
// Rejects non-finite, non-positive or oversized outer dimensions (<= PLATE_MAX_DIM_MM),
// walls/floors thinner than PLATE_MIN_THICK_MM, profile rings above the vertex budget, and
// standoffs that would pierce the (possibly rounded) inner or outer wall, with a typed error
// message naming the field and the concrete fix.
make_enclosure_base_mesh :: proc(
	spec: Enclosure_Spec,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err_msg: string, ok: bool) {
	if !plate_dim_bounded(spec.outer_w_mm) || !plate_dim_bounded(spec.outer_d_mm) || !plate_dim_bounded(spec.outer_h_mm) {
		return {}, fmt.tprintf(
			"enclosure outer_w_mm/outer_d_mm/outer_h_mm must be in (0, %g] mm (past that the i64 polygon grid and f32 vertices lose resolution), e.g. 80 x 60 x 25 mm",
			PLATE_MAX_DIM_MM,
		), false
	}
	if !plate_thick_bounded(spec.wall_mm) || !plate_thick_bounded(spec.floor_mm) {
		return {}, fmt.tprintf(
			"enclosure wall_mm and floor_mm must be finite and in [%g, %g] mm, e.g. 2.5 mm walls over a 3 mm floor; thinner shells collapse in the watertight quantizer",
			PLATE_MIN_THICK_MM,
			PLATE_MAX_DIM_MM,
		), false
	}
	if !(spec.floor_mm < spec.outer_h_mm) {
		return {}, "enclosure floor_mm must be strictly less than outer_h_mm, e.g. a 3 mm floor under a 25 mm shell", false
	}
	if !(2.0 * spec.wall_mm < spec.outer_w_mm && 2.0 * spec.wall_mm < spec.outer_d_mm) {
		return {}, "enclosure wall_mm is too thick for outer_w_mm/outer_d_mm (need 2*wall < outer), thin the walls or enlarge the outer extents", false
	}
	if !plate_finite(spec.corner_r_mm) || spec.corner_r_mm < 0 {
		return {}, "enclosure corner_r_mm must be finite and nonnegative, use 0 for sharp corners", false
	}
	if !plate_finite(spec.standoff_r_mm) || spec.standoff_r_mm < 0 {
		return {}, "enclosure standoff_r_mm must be finite and nonnegative, use 0 to omit the corner standoffs", false
	}

	segs := plate_segs(spec.segs)
	// Every round-rect profile carries 4 * (segs/4 + 1) = segs + 4 points per ring;
	// a sharp rectangle is smaller, so this covers both. Worst case the 2D pipeline
	// holds the outer ring, the inner ring and the rim union's two rings.
	ring_pts := segs + 4
	if !plate_vertex_budget_ok(4, ring_pts) {
		return {}, fmt.tprintf(
			"enclosure profile needs up to 4 rings x %d vertices, above the %d vertex budget of hw_polygon, lower segs",
			ring_pts,
			PLATE_MAX_VERTS,
		), false
	}

	hw := spec.outer_w_mm * 0.5
	hd := spec.outer_d_mm * 0.5
	ihw := hw - spec.wall_mm
	ihd := hd - spec.wall_mm
	outer_r := plate_corner_radius(spec.corner_r_mm, spec.outer_w_mm, spec.outer_d_mm)
	inner_r := plate_corner_radius(max(0.0, outer_r - spec.wall_mm), 2.0 * ihw, 2.0 * ihd)

	has_standoffs := spec.standoff_r_mm > 0
	if has_standoffs {
		if !plate_dim_bounded(spec.standoff_r_mm) || !plate_thick_bounded(spec.standoff_h_mm) {
			return {}, fmt.tprintf(
				"enclosure standoff_r_mm must be in (0, %g] mm and standoff_h_mm in [%g, %g] mm, e.g. 3.5 mm bosses 12 mm tall",
				PLATE_MAX_DIM_MM,
				PLATE_MIN_THICK_MM,
				PLATE_MAX_DIM_MM,
			), false
		}
		// A boss taller than the cavity pokes through the top rim. The 1e-9 keeps a
		// deliberately flush boss (top coplanar with outer_h_mm) valid while still
		// rejecting any real poke-through.
		if spec.standoff_h_mm > (spec.outer_h_mm - spec.floor_mm) + 1e-9 {
			return {}, "enclosure standoff_h_mm must fit inside outer_h_mm - floor_mm, lower standoff_h_mm or raise outer_h_mm", false
		}
		if !plate_finite(spec.standoff_bore_r_mm) || spec.standoff_bore_r_mm < 0 || spec.standoff_bore_r_mm >= spec.standoff_r_mm {
			return {}, "enclosure standoff_bore_r_mm must be finite and strictly less than standoff_r_mm, use 0 to omit the pilot bore", false
		}
		if !plate_dim_bounded(spec.standoff_inset_mm) || spec.standoff_inset_mm < spec.standoff_r_mm {
			return {}, "enclosure standoff_inset_mm must be >= standoff_r_mm to clear the inner walls, raise standoff_inset_mm", false
		}
		if !(spec.standoff_inset_mm < ihw && spec.standoff_inset_mm < ihd) {
			return {}, "enclosure standoffs overlap across the cavity centerline, lower standoff_inset_mm or raise outer_w_mm/outer_d_mm", false
		}
		// Rounded inner corner: the arc centre sits (inner_r - inset) closer to the
		// corner than the boss centre, so the boss only stays inside the arc while
		// (inner_r - inset) * sqrt(2) + standoff_r <= inner_r.
		if inner_r > 0 && spec.standoff_inset_mm < inner_r {
			reach := (inner_r - spec.standoff_inset_mm) * math.sqrt(2.0) + spec.standoff_r_mm
			if !(reach <= inner_r + ENCLOSURE_CLEARANCE_SLACK_MM) {
				return {}, fmt.tprintf(
					"enclosure standoffs pierce the rounded inner corner: (inner_r %.3f - inset %.3f) * sqrt(2) + standoff_r %.3f = %.3f mm exceeds inner_r, raise standoff_inset_mm above %.3f mm or lower standoff_r_mm/corner_r_mm",
					inner_r,
					spec.standoff_inset_mm,
					spec.standoff_r_mm,
					reach,
					inner_r,
				), false
			}
		}
		// Each standoff is extruded from its own outline plus bore ring.
		if !plate_vertex_budget_ok(2, segs) {
			return {}, fmt.tprintf(
				"enclosure standoff profile needs 2 rings x %d vertices, above the %d vertex budget, lower segs",
				segs,
				PLATE_MAX_VERTS,
			), false
		}
	}

	scale := ir.DEFAULT_TOLERANCE.polygon_scale_inv
	temp := context.temp_allocator
	outer_mm := plate_round_rect_loop(hw, hd, outer_r, segs, temp) if outer_r > 0 else plate_rect_loop(hw, hd, temp)
	defer delete(outer_mm, temp)
	inner_mm := plate_round_rect_loop(ihw, ihd, inner_r, segs, temp) if inner_r > 0 else plate_rect_loop(ihw, ihd, temp)
	defer delete(inner_mm, temp)

	outer_path, ok_o := enclosure_snap_loop(outer_mm, scale, temp)
	if !ok_o {
		return {}, "enclosure outer profile union failed, raise outer_w_mm/outer_d_mm or lower corner_r_mm", false
	}
	defer poly.destroy_paths(outer_path, temp)
	inner_path, ok_i := enclosure_snap_loop(inner_mm, scale, temp)
	if !ok_i {
		return {}, "enclosure inner profile union failed, thin wall_mm or lower corner_r_mm", false
	}
	defer poly.destroy_paths(inner_path, temp)

	// Build exact top rim ring = outer_path - inner_path (shares bit-identical vertices with both walls).
	rim_input := make(poly.Paths64, len(outer_path) + len(inner_path), temp)
	defer delete(rim_input, temp)
	copy(rim_input[:len(outer_path)], outer_path)
	for p, idx in inner_path {
		rev := make(poly.Path64, len(p), temp)
		for k in 0 ..< len(p) { rev[k] = p[len(p) - 1 - k] }
		rim_input[len(outer_path) + idx] = rev
	}
	// Only the reversed copies are owned here; the prefix aliases outer_path, which
	// is released by its own defer, so delete the ring paths one by one.
	defer {
		for p in rim_input[len(outer_path):] {
			delete(p, temp)
		}
	}
	rim_path, ok_r := poly.boolean(.Union, .Even_Odd, rim_input, nil, temp, preserve_collinear = false)
	if !ok_r || len(rim_path) == 0 {
		return {}, "enclosure rim ring union failed, thin wall_mm or enlarge outer_w_mm/outer_d_mm", false
	}
	// Same vertex-set contract: the rim cap must be triangulated from exactly the
	// vertices the inner/outer walls use.
	defer poly.destroy_paths(rim_path, temp)

	// Pre-reserve the soup: caps cost ~1 triangle per ring vertex and each wall
	// segment emits two, so 8 per vertex covers a 1.4x headroom; standoffs are
	// reserved per shell inside append_shifted_mesh.
	tri_budget := 8 * (enclosure_path_vertex_count(outer_path) +
		enclosure_path_vertex_count(inner_path) +
		enclosure_path_vertex_count(rim_path)) + 64
	all_tris := make([dynamic][3][3]f32, 0, tri_budget, temp)
	// 1. Bottom outer cap (z = 0, facing -Z)
	if !enclosure_emit_cap(&all_tris, outer_path, scale, 0, false, temp) {
		return {}, "enclosure bottom cap triangulation failed, lower segs or enlarge outer_w_mm/outer_d_mm", false
	}
	// 2. Outer walls (z = 0 .. outer_h_mm, facing outward)
	if !enclosure_emit_walls(&all_tris, outer_path, scale, 0, spec.outer_h_mm, false) {
		return {}, "enclosure outer wall profile degenerated below three points, raise segs or outer_w_mm/outer_d_mm", false
	}
	// 3. Top rim annulus (z = outer_h_mm, facing +Z)
	if !enclosure_emit_cap(&all_tris, rim_path, scale, spec.outer_h_mm, true, temp) {
		return {}, "enclosure top rim triangulation failed, thin wall_mm or lower segs", false
	}
	// 4. Inner cavity walls (z = floor_mm .. outer_h_mm, facing inward)
	if !enclosure_emit_walls(&all_tris, inner_path, scale, spec.floor_mm, spec.outer_h_mm, true) {
		return {}, "enclosure inner wall profile degenerated below three points, thin wall_mm or raise segs", false
	}
	// 5. Inner cavity floor (z = floor_mm, facing +Z)
	if !enclosure_emit_cap(&all_tris, inner_path, scale, spec.floor_mm, true, temp) {
		return {}, "enclosure cavity floor triangulation failed, thin wall_mm or lower segs", false
	}

	// 6. Optional 4 closed hollow-cylinder standoffs resting strictly inside cavity floor.
	if has_standoffs {
		// One unit-circle sampling serves every ring: the four bosses share the same
		// profile and only the placement offset differs, so the sin/cos sweep runs
		// once per ring instead of once per boss.
		unit_ccw := plate_unit_circle(segs, false, temp)
		so_loops := [2][][2]f64{
			plate_circle_loop_from_unit(unit_ccw, [2]f64{}, spec.standoff_r_mm, temp),
			nil,
		}
		loop_count := 1
		if spec.standoff_bore_r_mm > 0 {
			unit_cw := plate_unit_circle(segs, true, temp)
			so_loops[1] = plate_circle_loop_from_unit(unit_cw, [2]f64{}, spec.standoff_bore_r_mm, temp)
			loop_count = 2
		}
		so_mesh, so_err, so_ok := plate_mesh_from_loops(so_loops[:loop_count], spec.standoff_h_mm, temp)
		if !so_ok {
			return {}, so_err, false
		}
		// The standoff shells are allocated from `temp` too, and mesh_destroy frees
		// through the allocator the mesh recorded, so this is a clean release.
		defer mesh.mesh_destroy(&so_mesh)
		cx := f32(ihw - spec.standoff_inset_mm)
		cy := f32(ihd - spec.standoff_inset_mm)
		zf := f32(spec.floor_mm)
		offsets := [4][2]f32{{-cx, -cy}, {cx, -cy}, {cx, cy}, {-cx, cy}}
		for off in offsets {
			append_shifted_mesh(&all_tris, &so_mesh, off[0], off[1], zf)
		}
	}

	m = mesh.mesh_from_triangles(all_tris[:], allocator, true)
	if !m.watertight || !(m.volume_mm3 > 0) || math.is_nan(m.volume_mm3) {
		mesh.mesh_destroy(&m)
		return {}, "enclosure mesh failed watertight/volume validation, raise wall_mm/floor_mm or lower segs", false
	}
	return m, "", true
}
