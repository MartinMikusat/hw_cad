package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Analytic and mesh hollow-shell solid builders (closed cavity + open-top enclosure).
// Wiring: Uses hwcad:mesh + hwcad:ir provenance; powers acid-1 torus shell and enclosure workflows.

// mesh.mesh_check_watertight quantizes vertices at 1000 keys/mm, so a wall thinner
// than two steps collapses its inner and outer faces onto one key. Mirrors
// PLATE_MIN_THICK_MM.
SHELL_MIN_WALL_MM :: 2.0 / 1000.0

// World-space reach cap for a shell. Vertices are f32, and the same 1000 keys/mm
// quantizer packs coordinates into i32 (hard ceiling ~2.1e6 mm); staying at 1e6 mm
// leaves headroom on both while keeping every shell inside the f32 range.
SHELL_COORD_LIMIT_MM :: 1.0e6

// Tessellation caps for the half-torus shell: the triangle reserve multiplies these
// two counts, so unbounded segment hints would overflow the reserve and allocate
// gigabytes of triangles for garbage input. 1024 x 512 is already ~2.1M triangles.
SHELL_TORUS_MAX_U_SEGS :: 1024
SHELL_TORUS_MAX_V_SEGS :: 512

// core:math has no is_finite; NaN fails every comparison and infinity is caught here.
shell_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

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
	if doc == nil {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			message = "box shell requires an initialized ir.Document",
		}
	}
	if !shell_finite(sx) || !shell_finite(sy) || !shell_finite(sz) || !shell_finite(wall_mm) ||
	   !shell_finite(origin[0]) || !shell_finite(origin[1]) || !shell_finite(origin[2]) {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			message = "box shell needs a finite size, wall thickness and origin, e.g. 40 x 30 x 20 mm with a 2 mm wall; NaN or infinite input cannot produce a usable mesh",
		}
	}

	// Open-top shells hollow only from below; closed shells eat into both Z faces, so
	// the wall must stay below half the Z height to leave a cavity.
	min_z := sz if open_top else sz * 0.5
	max_wall := min(0.5 * min(sx, sy), min_z)
	if !(sx > 0 && sy > 0 && sz > 0) || wall_mm < SHELL_MIN_WALL_MM || !(wall_mm < max_wall) {
		return {}, 0, ir.Eval_Error {
			kind     = .Param_Out_Of_Range,
			measured = wall_mm,
			limit    = max_wall,
			message  = fmt.tprintf(
				"shell wall_mm must be in [%g, %g) mm: at least the %g mm quantizer step and strictly below half the smaller XY extent and the Z cavity height, e.g. a 2 mm wall in a 40 x 30 x 20 mm box",
				SHELL_MIN_WALL_MM,
				max_wall,
				SHELL_MIN_WALL_MM,
			),
		}
	}

	x0, y0, z0 := origin[0], origin[1], origin[2]
	x1, y1, z1 := x0 + sx, y0 + sy, z0 + sz
	reach := max(
		max(math.abs(x0), math.abs(x1)),
		max(max(math.abs(y0), math.abs(y1)), max(math.abs(z0), math.abs(z1))),
	)
	if !shell_finite(reach) || reach > SHELL_COORD_LIMIT_MM {
		return {}, 0, ir.Eval_Error {
			kind     = .Param_Out_Of_Range,
			measured = reach,
			limit    = SHELL_COORD_LIMIT_MM,
			message  = fmt.tprintf(
				"box shell reaches %.1f mm from the world origin, above the %.0f mm f32/quantizer limit; move the origin back toward 0,0,0 or shrink the box",
				reach,
				SHELL_COORD_LIMIT_MM,
			),
		}
	}
	if !(wall_mm > 1.0e-6 * reach) {
		return {}, 0, ir.Eval_Error {
			kind     = .Param_Out_Of_Range,
			measured = wall_mm,
			limit    = 1.0e-6 * reach,
			message  = "box shell wall_mm is below f32 resolution at this world reach; thicken wall_mm or move the box toward 0,0,0",
		}
	}

	ix0, iy0, iz0 := x0 + wall_mm, y0 + wall_mm, z0 + wall_mm
	ix1, iy1 := x1 - wall_mm, y1 - wall_mm
	iz1 := z1 if open_top else z1 - wall_mm

	Tri :: [3][3]f32
	add_quad :: proc(out: ^[dynamic]Tri, a, b, c, d: [3]f64) {
		af := [3]f32{f32(a[0]), f32(a[1]), f32(a[2])}
		bf := [3]f32{f32(b[0]), f32(b[1]), f32(b[2])}
		cf := [3]f32{f32(c[0]), f32(c[1]), f32(c[2])}
		df := [3]f32{f32(d[0]), f32(d[1]), f32(d[2])}
		append(out, Tri{af, bf, cf}, Tri{af, cf, df})
	}

	// 5 outer + 5 cavity quads, then 4 rim (open-top) or 2 top quads = 28 / 24 triangles.
	tris := make([dynamic]Tri, 0, 28, context.temp_allocator)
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
	if doc == nil {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			message = "half-torus shell requires an initialized ir.Document",
		}
	}
	if !shell_finite(major_r) || !shell_finite(minor_r) || !shell_finite(wall_mm) {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			message = "half-torus shell needs a finite major radius, minor radius and wall thickness, e.g. R=30 mm, r=8 mm, wall=1.5 mm; NaN or infinite input cannot produce a usable mesh",
		}
	}

	inner_r := minor_r - wall_mm
	if !(major_r > minor_r && inner_r > 0 && wall_mm >= SHELL_MIN_WALL_MM) {
		return {}, 0, ir.Eval_Error {
			kind     = .Param_Out_Of_Range,
			measured = wall_mm,
			limit    = minor_r,
			message  = fmt.tprintf(
				"half-torus shell requires major_r > minor_r > wall_mm >= %g mm, e.g. R=30, r=8, wall=1.5; the wall is measured inward from the outer tube radius",
				SHELL_MIN_WALL_MM,
			),
		}
	}
	// Outer reach of the swept tube: beyond the cap the f32 vertices and the i32
	// watertight keys both lose resolution.
	if major_r + minor_r > SHELL_COORD_LIMIT_MM {
		return {}, 0, ir.Eval_Error {
			kind     = .Param_Out_Of_Range,
			measured = major_r + minor_r,
			limit    = SHELL_COORD_LIMIT_MM,
			message  = fmt.tprintf(
				"half-torus shell reaches %.1f mm from the world origin, above the %.0f mm f32/quantizer limit; scale the torus down",
				major_r + minor_r,
				SHELL_COORD_LIMIT_MM,
			),
		}
	}
	if !(wall_mm > 1.0e-6 * (major_r + minor_r)) {
		return {}, 0, ir.Eval_Error {
			kind     = .Param_Out_Of_Range,
			measured = wall_mm,
			limit    = 1.0e-6 * (major_r + minor_r),
			message  = "half-torus wall_mm is below f32 resolution at this torus reach; thicken wall_mm or scale the torus down",
		}
	}
	if u_segs < 12 || v_segs < 6 || u_segs > SHELL_TORUS_MAX_U_SEGS || v_segs > SHELL_TORUS_MAX_V_SEGS {
		return {}, 0, ir.Eval_Error {
			kind     = .Param_Out_Of_Range,
			measured = f64(u_segs) * f64(v_segs),
			limit    = f64(SHELL_TORUS_MAX_U_SEGS) * f64(SHELL_TORUS_MAX_V_SEGS),
			message  = fmt.tprintf(
				"half-torus shell needs u_segs in [12, %d] and v_segs in [6, %d], e.g. 64 x 24; coarser rings fold the tube through itself and finer rings exhaust the triangle budget",
				SHELL_TORUS_MAX_U_SEGS,
				SHELL_TORUS_MAX_V_SEGS,
			),
		}
	}

	Tri :: [3][3]f32
	// p maps a tube cross-section point (radius offset `rho`, angle pair cos/sin, height z)
	// onto the half-torus; taking the trig as arguments keeps math.cos/math.sin out of the
	// O(u*v) loops and evaluates every shared ring vertex exactly once.
	p :: proc(rho, cos_u, sin_u, z: f64) -> [3]f32 {
		return {f32(rho * cos_u), f32(rho * sin_u), f32(z)}
	}

	// Periodic rings: the seam column (u = 2*pi) reuses the u = 0 trig exactly and the
	// v = pi cap snaps to z = 0, so the periodic borders land on identical f32 vertices
	// instead of drifting by ~1e-16 and straddling a quantizer step.
	cu := make([]f64, u_segs + 1, context.temp_allocator)
	su := make([]f64, u_segs + 1, context.temp_allocator)
	for iu in 0 ..= u_segs {
		a := 2.0 * math.PI * f64(iu) / f64(u_segs)
		cu[iu] = math.cos(a)
		su[iu] = math.sin(a)
	}
	cu[u_segs], su[u_segs] = 1.0, 0.0

	cv := make([]f64, v_segs + 1, context.temp_allocator)
	sv := make([]f64, v_segs + 1, context.temp_allocator)
	for iv in 0 ..= v_segs {
		a := math.PI * f64(iv) / f64(v_segs)
		cv[iv] = math.cos(a)
		sv[iv] = math.sin(a)
	}
	cv[0], sv[0] = 1.0, 0.0
	cv[v_segs], sv[v_segs] = -1.0, 0.0

	// Outer and inner tube profiles: radius offset and height per v ring.
	rho_out := make([]f64, v_segs + 1, context.temp_allocator)
	z_out := make([]f64, v_segs + 1, context.temp_allocator)
	rho_in := make([]f64, v_segs + 1, context.temp_allocator)
	z_in := make([]f64, v_segs + 1, context.temp_allocator)
	for iv in 0 ..= v_segs {
		rho_out[iv] = major_r + minor_r * cv[iv]
		z_out[iv] = minor_r * sv[iv]
		rho_in[iv] = major_r + inner_r * cv[iv]
		z_in[iv] = inner_r * sv[iv]
	}

	// Exact reserve: two outer + two inner triangles per cell, plus four end-ring triangles.
	tris := make([dynamic]Tri, 0, u_segs * (v_segs * 4 + 4), context.temp_allocator)
	for iu in 0 ..< u_segs {
		c0, s0 := cu[iu], su[iu]
		c1, s1 := cu[iu + 1], su[iu + 1]

		for iv in 0 ..< v_segs {
			// Outer dome (outward normal)
			ro0, ro1 := rho_out[iv], rho_out[iv + 1]
			zo0, zo1 := z_out[iv], z_out[iv + 1]
			o00 := p(ro0, c0, s0, zo0)
			o10 := p(ro0, c1, s1, zo0)
			o11 := p(ro1, c1, s1, zo1)
			o01 := p(ro1, c0, s0, zo1)
			append(&tris, Tri{o00, o10, o11}, Tri{o00, o11, o01})

			// Inner dome (inward normal toward the tube centerline)
			ri0, ri1 := rho_in[iv], rho_in[iv + 1]
			zi0, zi1 := z_in[iv], z_in[iv + 1]
			i00 := p(ri0, c0, s0, zi0)
			i10 := p(ri0, c1, s1, zi0)
			i11 := p(ri1, c1, s1, zi1)
			i01 := p(ri1, c0, s0, zi1)
			append(&tris, Tri{i00, i11, i10}, Tri{i00, i01, i11})
		}

		// Two flat annular end-rings at z = 0 (v = 0 outer rim and v = pi inner rim), normal -Z.
		base_ro, base_zo := rho_out[0], z_out[0]
		base_ri, base_zi := rho_in[0], z_in[0]
		r0_o0 := p(base_ro, c0, s0, base_zo)
		r0_o1 := p(base_ro, c1, s1, base_zo)
		r0_i0 := p(base_ri, c0, s0, base_zi)
		r0_i1 := p(base_ri, c1, s1, base_zi)
		append(&tris, Tri{r0_o0, r0_i0, r0_i1}, Tri{r0_o0, r0_i1, r0_o1})

		rp_ro, rp_zo := rho_out[v_segs], z_out[v_segs]
		rp_ri, rp_zi := rho_in[v_segs], z_in[v_segs]
		rp_o0 := p(rp_ro, c0, s0, rp_zo)
		rp_o1 := p(rp_ro, c1, s1, rp_zo)
		rp_i0 := p(rp_ri, c0, s0, rp_zi)
		rp_i1 := p(rp_ri, c1, s1, rp_zi)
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
