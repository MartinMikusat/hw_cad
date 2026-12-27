package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Analytic and mesh hollow-shell solid builders (closed cavity + open-top enclosure).
// Wiring: Uses hwcad:mesh + hwcad:ir provenance; powers acid-1 torus shell and enclosure workflows.

// Hollows a closed box [0..sx, 0..sy, 0..sz] with uniform wall thickness `wall_mm`.
// When `open_top == true`, removes the +Z face and builds a watertight rim around the cavity.
make_box_shell_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	sx, sy, sz, wall_mm: f64,
	open_top := true,
	origin := [3]f64{0, 0, 0},
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	min_xy := min(sx, sy)
	min_z := sz if open_top else sz * 0.5
	finite_dims :=
		!math.is_inf(sx, 0) && !math.is_inf(sy, 0) && !math.is_inf(sz, 0) && !math.is_inf(wall_mm, 0) &&
		!math.is_nan(origin[0]) && !math.is_inf(origin[0], 0) &&
		!math.is_nan(origin[1]) && !math.is_inf(origin[1], 0) &&
		!math.is_nan(origin[2]) && !math.is_inf(origin[2], 0)
	if !finite_dims || !(sx > 0 && sy > 0 && sz > 0 && wall_mm > 0 && 2.0 * wall_mm < min_xy && wall_mm < min_z) {
		return {}, 0, ir.Eval_Error{
			kind    = .Param_Out_Of_Range,
			message = "shell wall thickness must be > 0 and leave a positive interior cavity",
		}
	}

	Tri :: [3][3]f32
	add_quad :: proc(out: ^[dynamic]Tri, a, b, c, d: [3]f64) {
		af := [3]f32{f32(a[0]), f32(a[1]), f32(a[2])}
		bf := [3]f32{f32(b[0]), f32(b[1]), f32(b[2])}
		cf := [3]f32{f32(c[0]), f32(c[1]), f32(c[2])}
		df := [3]f32{f32(d[0]), f32(d[1]), f32(d[2])}
		append(out, Tri{af, bf, cf}, Tri{af, cf, df})
	}

	x0, y0, z0 := origin[0], origin[1], origin[2]
	x1, y1, z1 := x0 + sx, y0 + sy, z0 + sz
	ix0, iy0, iz0 := x0 + wall_mm, y0 + wall_mm, z0 + wall_mm
	ix1, iy1 := x1 - wall_mm, y1 - wall_mm
	iz1 := z1 if open_top else z1 - wall_mm

	tris := make([dynamic]Tri, 0, 48, context.temp_allocator)
	// Outer walls (outward CCW)
	add_quad(&tris, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}) // -Z bottom
	add_quad(&tris, {x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}) // -Y
	add_quad(&tris, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}) // +X
	add_quad(&tris, {x1, y1, z0}, {x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}) // +Y
	add_quad(&tris, {x0, y1, z0}, {x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}) // -X

	// Inner cavity walls (inward winding -> faces cavity)
	add_quad(&tris, {ix0, iy0, iz0}, {ix1, iy0, iz0}, {ix1, iy1, iz0}, {ix0, iy1, iz0}) // +Z floor
	add_quad(&tris, {ix0, iy0, iz0}, {ix0, iy0, iz1}, {ix1, iy0, iz1}, {ix1, iy0, iz0}) // +Y
	add_quad(&tris, {ix1, iy0, iz0}, {ix1, iy0, iz1}, {ix1, iy1, iz1}, {ix1, iy1, iz0}) // -X
	add_quad(&tris, {ix1, iy1, iz0}, {ix1, iy1, iz1}, {ix0, iy1, iz1}, {ix0, iy1, iz0}) // -Y
	add_quad(&tris, {ix0, iy1, iz0}, {ix0, iy1, iz1}, {ix0, iy0, iz1}, {ix0, iy0, iz0}) // +X

	if open_top {
		// 4 top rim quads at z = z1 (+Z normal) connecting outer loop to inner loop.
		add_quad(&tris, {x0, y0, z1}, {x1, y0, z1}, {ix1, iy0, z1}, {ix0, iy0, z1}) // -Y rim
		add_quad(&tris, {x1, y0, z1}, {x1, y1, z1}, {ix1, iy1, z1}, {ix1, iy0, z1}) // +X rim
		add_quad(&tris, {x1, y1, z1}, {x0, y1, z1}, {ix0, iy1, z1}, {ix1, iy1, z1}) // +Y rim
		add_quad(&tris, {x0, y1, z1}, {x0, y0, z1}, {ix0, iy0, z1}, {ix0, iy1, z1}) // -X rim
	} else {
		// Closed hollow box: outer +Z top & inner -Z ceiling.
		add_quad(&tris, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1})
		add_quad(&tris, {ix0, iy0, iz1}, {ix0, iy1, iz1}, {ix1, iy1, iz1}, {ix1, iy0, iz1})
	}

	m = mesh.mesh_from_triangles(tris[:], allocator, true)
	if !m.watertight || !(m.volume_mm3 > 0) {
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error{kind = .Topology_Invalid, message = "box shell failed watertightness check"}
	}
	fid = ir.document_add_feature(doc, label, .Shell, {sx, sy, sz, wall_mm, 1.0 if open_top else 0.0, 0})
	body_id := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
	ir.document_record_provenance(doc, fid, .Created, .Body, body_id, nil, ir.ROLE_BODY)
	return m, fid, {}
}

// Hollow half-torus shell (Z >= 0, tube major R, outer minor r_out, wall thickness `wall_mm`).
// Directly exercises the acid-1 "Seamstress" periodic torus shell geometry.
make_half_torus_shell_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	major_r, minor_r, wall_mm: f64,
	u_segs := 64,
	v_segs := 24,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	inner_r := minor_r - wall_mm
	finite_dims := !math.is_inf(major_r, 0) && !math.is_inf(minor_r, 0) && !math.is_inf(wall_mm, 0)
	if !finite_dims || !(major_r > minor_r && inner_r > 0 && wall_mm > 0 && u_segs >= 12 && v_segs >= 6) {
		return {}, 0, ir.Eval_Error{
			kind    = .Param_Out_Of_Range,
			message = "half-torus shell requires major_r > minor_r > wall_mm > 0",
		}
	}

	Tri :: [3][3]f32
	pt :: proc(R, r, u, v: f64) -> [3]f32 {
		cu := math.cos(u); su := math.sin(u)
		cv := math.cos(v); sv := math.sin(v)
		rho := R + r * cv
		return {f32(rho * cu), f32(rho * su), f32(r * sv)}
	}

	tris := make([dynamic]Tri, 0, u_segs * (v_segs * 4 + 4), context.temp_allocator)
	for iu := 0; iu < u_segs; iu += 1 {
		u0 := 2.0 * math.PI * f64(iu) / f64(u_segs)
		u1 := 2.0 * math.PI * f64(iu + 1) / f64(u_segs)

		for iv := 0; iv < v_segs; iv += 1 {
			v0 := math.PI * f64(iv) / f64(v_segs)
			v1 := math.PI * f64(iv + 1) / f64(v_segs)

			// Outer dome (outward normal)
			o00 := pt(major_r, minor_r, u0, v0)
			o10 := pt(major_r, minor_r, u1, v0)
			o11 := pt(major_r, minor_r, u1, v1)
			o01 := pt(major_r, minor_r, u0, v1)
			append(&tris, Tri{o00, o10, o11}, Tri{o00, o11, o01})

			// Inner dome (inward normal toward tube centerline)
			i00 := pt(major_r, inner_r, u0, v0)
			i10 := pt(major_r, inner_r, u1, v0)
			i11 := pt(major_r, inner_r, u1, v1)
			i01 := pt(major_r, inner_r, u0, v1)
			append(&tris, Tri{i00, i11, i10}, Tri{i00, i01, i11})
		}

		// Two flat annular end-rings at z = 0 (v = 0 outer rim and v = pi inner rim), normal -Z.
		r0_o0 := pt(major_r, minor_r, u0, 0)
		r0_o1 := pt(major_r, minor_r, u1, 0)
		r0_i0 := pt(major_r, inner_r, u0, 0)
		r0_i1 := pt(major_r, inner_r, u1, 0)
		append(&tris, Tri{r0_o0, r0_i0, r0_i1}, Tri{r0_o0, r0_i1, r0_o1})

		rp_o0 := pt(major_r, minor_r, u0, math.PI)
		rp_o1 := pt(major_r, minor_r, u1, math.PI)
		rp_i0 := pt(major_r, inner_r, u0, math.PI)
		rp_i1 := pt(major_r, inner_r, u1, math.PI)
		append(&tris, Tri{rp_o0, rp_o1, rp_i1}, Tri{rp_o0, rp_i1, rp_i0})
	}

	m = mesh.mesh_from_triangles(tris[:], allocator, true)
	if !m.watertight || !(m.volume_mm3 > 0) {
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error{kind = .Topology_Invalid, message = "half-torus shell failed watertightness check"}
	}
	fid = ir.document_add_feature(doc, label, .Shell, {major_r, minor_r, wall_mm, 0, 0, 0})
	body_id := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
	ir.document_record_provenance(doc, fid, .Created, .Body, body_id, nil, ir.ROLE_BODY)
	return m, fid, {}
}
