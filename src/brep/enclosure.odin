package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"
import poly "polygon:"

// Role: Parametric watertight electronics project enclosure base (true single-manifold shell + optional 4 corner standoffs).
// Wiring: Uses sketch2d + hw_polygon exact-integer triangulation so every outer/inner/rim/floor edge has count 2
//         with zero hidden internal seam faces.

Enclosure_Spec :: struct {
	outer_w_mm:         f64, // X extent (> 0)
	outer_d_mm:         f64, // Y extent (> 0)
	outer_h_mm:         f64, // Z extent (> floor_mm)
	wall_mm:            f64, // side wall thickness (> 0)
	floor_mm:           f64, // bottom floor thickness (> 0, < outer_h_mm)
	corner_r_mm:        f64, // 0 = sharp rectangle; clamped < min(w,d)/2
	standoff_r_mm:      f64, // 0 = no corner standoffs
	standoff_h_mm:      f64, // height above floor (0 < h <= outer_h_mm - floor_mm)
	standoff_bore_r_mm: f64, // blind pilot bore radius (0 <= r < standoff_r_mm)
	standoff_inset_mm:  f64, // offset inward from inner wall edge (>= standoff_r_mm)
	segs:               int, // arc segments (default 24, clamp 8..128)
}

@(private = "file")
append_shifted_mesh :: proc(dst: ^[dynamic][3][3]f32, src: ^mesh.Tri_Mesh, dx, dy, dz: f32) {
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
) {
	for path in outline {
		n := len(path)
		if n < 3 { continue }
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
}

@(private = "file")
enclosure_snap_loop :: proc(loop: [][2]f64, scale: i64, temp: type_of(context.allocator)) -> (poly.Paths64, bool) {
	raw := make(poly.Paths64, 1, temp)
	raw[0] = sketch2d.loop_to_path64(loop, scale, temp)
	out, ok_u := poly.boolean(.Union, .Even_Odd, raw, nil, temp)
	if !ok_u || len(out) == 0 { return nil, false }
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
make_enclosure_base_mesh :: proc(
	spec: Enclosure_Spec,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err_msg: string, ok: bool) {
	if !plate_dim_ok(spec.outer_w_mm) || !plate_dim_ok(spec.outer_d_mm) || !plate_dim_ok(spec.outer_h_mm) {
		return {}, "enclosure outer_w_mm, outer_d_mm, and outer_h_mm must be finite and positive", false
	}
	if !plate_dim_ok(spec.wall_mm) || !plate_dim_ok(spec.floor_mm) {
		return {}, "enclosure wall_mm and floor_mm must be finite and positive", false
	}
	if !(spec.floor_mm < spec.outer_h_mm) {
		return {}, "enclosure floor_mm must be strictly less than outer_h_mm", false
	}
	if !(2.0 * spec.wall_mm < spec.outer_w_mm && 2.0 * spec.wall_mm < spec.outer_d_mm) {
		return {}, "enclosure wall_mm is too thick for outer_w_mm/outer_d_mm (need 2*wall < outer)", false
	}
	if !plate_finite(spec.corner_r_mm) || spec.corner_r_mm < 0 {
		return {}, "enclosure corner_r_mm must be finite and nonnegative", false
	}
	if !plate_finite(spec.standoff_r_mm) || spec.standoff_r_mm < 0 {
		return {}, "enclosure standoff_r_mm must be finite and nonnegative", false
	}

	segs := plate_segs(spec.segs)
	hw := spec.outer_w_mm * 0.5
	hd := spec.outer_d_mm * 0.5
	ihw := hw - spec.wall_mm
	ihd := hd - spec.wall_mm
	outer_r := plate_corner_radius(spec.corner_r_mm, spec.outer_w_mm, spec.outer_d_mm)
	inner_r := plate_corner_radius(max(0.0, outer_r - spec.wall_mm), 2.0 * ihw, 2.0 * ihd)

	has_standoffs := spec.standoff_r_mm > 0
	if has_standoffs {
		if !plate_dim_ok(spec.standoff_h_mm) || spec.standoff_h_mm > (spec.outer_h_mm - spec.floor_mm) + 1e-9 {
			return {}, "enclosure standoff_h_mm must be positive and fit inside outer_h_mm - floor_mm", false
		}
		if !plate_finite(spec.standoff_bore_r_mm) || spec.standoff_bore_r_mm < 0 || spec.standoff_bore_r_mm >= spec.standoff_r_mm {
			return {}, "enclosure standoff_bore_r_mm must be finite and strictly less than standoff_r_mm", false
		}
		if !plate_finite(spec.standoff_inset_mm) || spec.standoff_inset_mm < spec.standoff_r_mm {
			return {}, "enclosure standoff_inset_mm must be >= standoff_r_mm to clear inner walls", false
		}
		if !(spec.standoff_inset_mm < ihw && spec.standoff_inset_mm < ihd) {
			return {}, "enclosure standoffs overlap across cavity centerline; reduce standoff_inset_mm", false
		}
	}

	scale := ir.DEFAULT_TOLERANCE.polygon_scale_inv
	temp := context.temp_allocator
	outer_mm := plate_round_rect_loop(hw, hd, outer_r, segs, temp) if outer_r > 0 else plate_rect_loop(hw, hd, temp)
	inner_mm := plate_round_rect_loop(ihw, ihd, inner_r, segs, temp) if inner_r > 0 else plate_rect_loop(ihw, ihd, temp)

	outer_path, ok_o := enclosure_snap_loop(outer_mm, scale, temp)
	inner_path, ok_i := enclosure_snap_loop(inner_mm, scale, temp)
	if !ok_o || !ok_i {
		return {}, "enclosure profile union failed", false
	}

	// Build exact top rim ring = outer_path - inner_path (shares bit-identical vertices with both walls).
	rim_input := make(poly.Paths64, len(outer_path) + len(inner_path), temp)
	copy(rim_input[:len(outer_path)], outer_path)
	for p, idx in inner_path {
		rev := make(poly.Path64, len(p), temp)
		for k in 0 ..< len(p) { rev[k] = p[len(p) - 1 - k] }
		rim_input[len(outer_path) + idx] = rev
	}
	rim_path, ok_r := poly.boolean(.Union, .Even_Odd, rim_input, nil, temp)
	if !ok_r || len(rim_path) == 0 {
		return {}, "enclosure rim ring union failed", false
	}

	all_tris := make([dynamic][3][3]f32, 0, 1024, temp)
	// 1. Bottom outer cap (z = 0, facing -Z)
	if !enclosure_emit_cap(&all_tris, outer_path, scale, 0, false, temp) {
		return {}, "enclosure bottom cap triangulation failed", false
	}
	// 2. Outer walls (z = 0 .. outer_h_mm, facing outward)
	enclosure_emit_walls(&all_tris, outer_path, scale, 0, spec.outer_h_mm, false)
	// 3. Top rim annulus (z = outer_h_mm, facing +Z)
	if !enclosure_emit_cap(&all_tris, rim_path, scale, spec.outer_h_mm, true, temp) {
		return {}, "enclosure top rim triangulation failed", false
	}
	// 4. Inner cavity walls (z = floor_mm .. outer_h_mm, facing inward)
	enclosure_emit_walls(&all_tris, inner_path, scale, spec.floor_mm, spec.outer_h_mm, true)
	// 5. Inner cavity floor (z = floor_mm, facing +Z)
	if !enclosure_emit_cap(&all_tris, inner_path, scale, spec.floor_mm, true, temp) {
		return {}, "enclosure cavity floor triangulation failed", false
	}

	// 6. Optional 4 closed hollow-cylinder standoffs resting strictly inside cavity floor.
	if has_standoffs {
		so_outer := plate_circle_loop({0, 0}, spec.standoff_r_mm, segs, false, temp)
		so_mesh: mesh.Tri_Mesh
		so_err: string
		so_ok: bool
		if spec.standoff_bore_r_mm > 0 {
			so_hole := plate_circle_loop({0, 0}, spec.standoff_bore_r_mm, segs, true, temp)
			so_loops := [2][][2]f64{so_outer, so_hole}
			so_mesh, so_err, so_ok = plate_mesh_from_loops(so_loops[:], spec.standoff_h_mm, temp)
		} else {
			so_loops := [1][][2]f64{so_outer}
			so_mesh, so_err, so_ok = plate_mesh_from_loops(so_loops[:], spec.standoff_h_mm, temp)
		}
		if !so_ok {
			return {}, so_err, false
		}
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
		return {}, "enclosure mesh failed watertight/volume validation", false
	}
	return m, "", true
}
