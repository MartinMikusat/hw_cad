package brep

import "core:math"
import "core:mem"
import "core:strings"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:nurbs"
import "hwcad:sketch2d"
import "hwcad:step_brep"

// Role:   Trimmed Analytic/NURBS B-Rep Solid Model v0 — clean data-model bridge
//         connecting exact step_brep.Analytic_Surface / nurbs.Surface patches,
//         outer+hole UV trim loops, deterministic ir.Entity_Id provenance,
//         analytic planar clipping (tbrep_cut_plane), and watertight tessellation
//         via sketch2d hole-aware CDT.
// Wiring: Builders (tbrep_make_box, tbrep_make_box_with_through_hole) ->
//         tbrep_cut_plane / tbrep_tessellate -> mesh.Tri_Mesh.

TBRep_Surface_Kind :: enum u8 {
	Analytic,
	NURBS,
}

TBRep_Loop :: struct {
	uv_pts:    [][2]f64,
	is_outer:  bool,
	entity_id: ir.Entity_Id,
}

TBRep_Face :: struct {
	id:          ir.Entity_Id,
	surf_kind:   TBRep_Surface_Kind,
	analytic:    step_brep.Analytic_Surface,
	nurbs_index: int, // index into TBRep_Solid.nurbs_surfaces when surf_kind == .NURBS
	same_sense:  bool,
	loops:       []TBRep_Loop,
	u_min:       f64,
	u_max:       f64,
	v_min:       f64,
	v_max:       f64,
}

TBRep_Solid :: struct {
	name:           string,
	faces:          [dynamic]TBRep_Face,
	nurbs_surfaces: [dynamic]nurbs.Surface,
	allocator:      mem.Allocator,
}

tbrep_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

@(private = "file")
tbrep_finite3 :: proc(p: [3]f64) -> bool {
	return tbrep_finite(p[0]) && tbrep_finite(p[1]) && tbrep_finite(p[2])
}

@(private = "file")
tbrep_dot3 :: #force_inline proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

@(private = "file")
tbrep_cross3 :: #force_inline proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

@(private = "file")
tbrep_norm3 :: proc(v: [3]f64) -> (u: [3]f64, ok: bool) {
	if !tbrep_finite3(v) {
		return {}, false
	}
	l := math.sqrt(tbrep_dot3(v, v))
	if !(l > 1e-12) || !tbrep_finite(l) {
		return {}, false
	}
	return [3]f64{v[0] / l, v[1] / l, v[2] / l}, true
}

@(private = "file")
tbrep_make_frame :: proc(origin, x_dir, z_dir: [3]f64) -> (f: step_brep.Axis2_Placement_3D, ok: bool) {
	if !tbrep_finite3(origin) {
		return {}, false
	}
	zn, zok := tbrep_norm3(z_dir)
	if !zok {
		return {}, false
	}
	xn_raw, xok := tbrep_norm3(x_dir)
	if !xok {
		return {}, false
	}
	// Gram-Schmidt orthogonalization against z_dir.
	proj := tbrep_dot3(xn_raw, zn)
	xo := [3]f64{xn_raw[0] - proj * zn[0], xn_raw[1] - proj * zn[1], xn_raw[2] - proj * zn[2]}
	xn, xok2 := tbrep_norm3(xo)
	if !xok2 {
		return {}, false
	}
	yn := tbrep_cross3(zn, xn)
	return step_brep.Axis2_Placement_3D{
		origin = origin,
		z_dir  = zn,
		x_dir  = xn,
		y_dir  = yn,
	}, true
}

tbrep_init :: proc(s: ^TBRep_Solid, name: string, allocator := context.allocator) {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	s^ = TBRep_Solid{
		name           = strings.clone(name, alloc),
		faces          = make([dynamic]TBRep_Face, 0, 8, alloc),
		nurbs_surfaces = make([dynamic]nurbs.Surface, 0, 0, alloc),
		allocator      = alloc,
	}
}

tbrep_destroy :: proc(s: ^TBRep_Solid) {
	if s == nil {
		return
	}
	alloc := s.allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	for &f in s.faces {
		for &lp in f.loops {
			delete(lp.uv_pts, alloc)
		}
		delete(f.loops, alloc)
	}
	delete(s.faces)
	for &ns in s.nurbs_surfaces {
		nurbs.surface_destroy(&ns)
	}
	delete(s.nurbs_surfaces)
	if len(s.name) > 0 {
		delete(s.name, alloc)
	}
	s^ = {}
}

tbrep_add_plane_face :: proc(
	s: ^TBRep_Solid,
	origin: [3]f64,
	x_dir: [3]f64,
	normal: [3]f64,
	outer_uv: [][2]f64,
	hole_uvs: [][][2]f64 = nil,
	same_sense := true,
	id: ir.Entity_Id = 0,
) -> bool {
	if s == nil || len(outer_uv) < 3 {
		return false
	}
	frame, fok := tbrep_make_frame(origin, x_dir, normal)
	if !fok {
		return false
	}
	for p in outer_uv {
		if !tbrep_finite(p[0]) || !tbrep_finite(p[1]) {
			return false
		}
	}
	for h in hole_uvs {
		if len(h) < 3 {
			return false
		}
		for p in h {
			if !tbrep_finite(p[0]) || !tbrep_finite(p[1]) {
				return false
			}
		}
	}

	face_id := id
	if face_id == 0 {
		face_id = ir.Entity_Id(ir.hash64_mix(u64(len(s.faces)) ~ ir.hash64_string(s.name)))
	}

	alloc := s.allocator
	loops := make([]TBRep_Loop, 1 + len(hole_uvs), alloc)
	outer_copy := make([][2]f64, len(outer_uv), alloc)
	copy(outer_copy, outer_uv)
	loops[0] = TBRep_Loop{uv_pts = outer_copy, is_outer = true, entity_id = ir.Entity_Id(ir.hash64_mix(u64(face_id) ~ 0x101))}

	u_min, u_max := outer_uv[0][0], outer_uv[0][0]
	v_min, v_max := outer_uv[0][1], outer_uv[0][1]
	for p in outer_uv[1:] {
		u_min = min(u_min, p[0])
		u_max = max(u_max, p[0])
		v_min = min(v_min, p[1])
		v_max = max(v_max, p[1])
	}
	for h, hi in hole_uvs {
		hcopy := make([][2]f64, len(h), alloc)
		copy(hcopy, h)
		loops[1 + hi] = TBRep_Loop{
			uv_pts    = hcopy,
			is_outer  = false,
			entity_id = ir.Entity_Id(ir.hash64_mix(u64(face_id) ~ u64(0x200 + hi))),
		}
	}

	append(&s.faces, TBRep_Face{
		id          = face_id,
		surf_kind   = .Analytic,
		analytic    = step_brep.Analytic_Surface{kind = .Plane, frame = frame},
		nurbs_index = -1,
		same_sense  = same_sense,
		loops       = loops,
		u_min       = u_min,
		u_max       = u_max,
		v_min       = v_min,
		v_max       = v_max,
	})
	return true
}

tbrep_add_cylinder_face :: proc(
	s: ^TBRep_Solid,
	base_origin: [3]f64,
	x_dir: [3]f64,
	axis_dir: [3]f64,
	radius: f64,
	height: f64,
	u_span := 2.0 * math.PI,
	same_sense := true,
	id: ir.Entity_Id = 0,
) -> bool {
	if s == nil || !tbrep_finite(radius) || !(radius > 0) || !tbrep_finite(height) || !(height > 0) {
		return false
	}
	if !tbrep_finite(u_span) || !(u_span > 0) || u_span > 2.0 * math.PI + 1e-9 {
		return false
	}
	frame, fok := tbrep_make_frame(base_origin, x_dir, axis_dir)
	if !fok {
		return false
	}
	alloc := s.allocator
	// Implicit rectangular UV domain [0, u_span] x [0, height].
	rect := make([][2]f64, 4, alloc)
	rect[0] = {0, 0}
	rect[1] = {u_span, 0}
	rect[2] = {u_span, height}
	rect[3] = {0, height}
	face_id := id
	if face_id == 0 {
		face_id = ir.Entity_Id(ir.hash64_mix(u64(len(s.faces)) ~ ir.hash64_string(s.name)))
	}
	loops := make([]TBRep_Loop, 1, alloc)
	loops[0] = TBRep_Loop{uv_pts = rect, is_outer = true, entity_id = ir.Entity_Id(ir.hash64_mix(u64(face_id) ~ 0x301))}
	append(&s.faces, TBRep_Face{
		id          = face_id,
		surf_kind   = .Analytic,
		analytic    = step_brep.Analytic_Surface{kind = .Cylinder, frame = frame, radius = radius},
		nurbs_index = -1,
		same_sense  = same_sense,
		loops       = loops,
		u_min       = 0,
		u_max       = u_span,
		v_min       = 0,
		v_max       = height,
	})
	return true
}

tbrep_add_sphere_face :: proc(
	s: ^TBRep_Solid,
	center: [3]f64,
	radius: f64,
	same_sense := true,
	id: ir.Entity_Id = 0,
) -> bool {
	if s == nil || !tbrep_finite(radius) || !(radius > 0) || !tbrep_finite3(center) {
		return false
	}
	frame := step_brep.Axis2_Placement_3D{
		origin = center,
		x_dir  = {1, 0, 0},
		y_dir  = {0, 1, 0},
		z_dir  = {0, 0, 1},
	}
	alloc := s.allocator
	rect := make([][2]f64, 4, alloc)
	rect[0] = {0, -math.PI * 0.5}
	rect[1] = {2.0 * math.PI, -math.PI * 0.5}
	rect[2] = {2.0 * math.PI, math.PI * 0.5}
	rect[3] = {0, math.PI * 0.5}
	face_id := id
	if face_id == 0 {
		face_id = ir.Entity_Id(ir.hash64_mix(u64(len(s.faces)) ~ ir.hash64_string(s.name)))
	}
	loops := make([]TBRep_Loop, 1, alloc)
	loops[0] = TBRep_Loop{uv_pts = rect, is_outer = true, entity_id = ir.Entity_Id(ir.hash64_mix(u64(face_id) ~ 0x401))}
	append(&s.faces, TBRep_Face{
		id          = face_id,
		surf_kind   = .Analytic,
		analytic    = step_brep.Analytic_Surface{kind = .Sphere, frame = frame, radius = radius},
		nurbs_index = -1,
		same_sense  = same_sense,
		loops       = loops,
		u_min       = 0,
		u_max       = 2.0 * math.PI,
		v_min       = -math.PI * 0.5,
		v_max       = math.PI * 0.5,
	})
	return true
}

tbrep_make_box :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbrep_finite3(origin) || !tbrep_finite3(size) || !(size[0] > 0 && size[1] > 0 && size[2] > 0) {
		return {}, false
	}
	tbrep_init(&s, name, allocator)
	ox, oy, oz := origin[0], origin[1], origin[2]
	sx, sy, sz := size[0], size[1], size[2]

	// Outward normals with right-handed (x_dir, y_dir = z_dir x x_dir, normal = z_dir).
	r_xy := [4][2]f64{{0, 0}, {sx, 0}, {sx, sy}, {0, sy}}
	r_yx := [4][2]f64{{0, 0}, {sy, 0}, {sy, sx}, {0, sx}}
	r_xz := [4][2]f64{{0, 0}, {sx, 0}, {sx, sz}, {0, sz}}
	r_zx := [4][2]f64{{0, 0}, {sz, 0}, {sz, sx}, {0, sx}}
	r_yz := [4][2]f64{{0, 0}, {sy, 0}, {sy, sz}, {0, sz}}
	r_zy := [4][2]f64{{0, 0}, {sz, 0}, {sz, sy}, {0, sy}}

	ok1 := tbrep_add_plane_face(&s, {ox, oy, oz + sz}, {1, 0, 0}, {0, 0, 1}, r_xy[:], nil, true, ir.Entity_Id(ir.hash64_string("box:+z")))
	ok2 := tbrep_add_plane_face(&s, {ox, oy, oz}, {0, 1, 0}, {0, 0, -1}, r_yx[:], nil, true, ir.Entity_Id(ir.hash64_string("box:-z")))
	ok3 := tbrep_add_plane_face(&s, {ox, oy, oz}, {1, 0, 0}, {0, -1, 0}, r_xz[:], nil, true, ir.Entity_Id(ir.hash64_string("box:-y")))
	ok4 := tbrep_add_plane_face(&s, {ox, oy + sy, oz}, {0, 0, 1}, {0, 1, 0}, r_zx[:], nil, true, ir.Entity_Id(ir.hash64_string("box:+y")))
	ok5 := tbrep_add_plane_face(&s, {ox + sx, oy, oz}, {0, 1, 0}, {1, 0, 0}, r_yz[:], nil, true, ir.Entity_Id(ir.hash64_string("box:+x")))
	ok6 := tbrep_add_plane_face(&s, {ox, oy, oz}, {0, 0, 1}, {-1, 0, 0}, r_zy[:], nil, true, ir.Entity_Id(ir.hash64_string("box:-x")))
	if !(ok1 && ok2 && ok3 && ok4 && ok5 && ok6) {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

tbrep_make_box_with_through_hole :: proc(
	name: string,
	origin: [3]f64,
	size: [3]f64,
	hole_xy: [2]f64,
	hole_r: f64,
	hole_segs := 32,
	allocator := context.allocator,
) -> (s: TBRep_Solid, ok: bool) {
	if !tbrep_finite3(origin) || !tbrep_finite3(size) || !(size[0] > 0 && size[1] > 0 && size[2] > 0) {
		return {}, false
	}
	if !tbrep_finite(hole_xy[0]) || !tbrep_finite(hole_xy[1]) || !tbrep_finite(hole_r) || !(hole_r > 0) {
		return {}, false
	}
	ox, oy, oz := origin[0], origin[1], origin[2]
	sx, sy, sz := size[0], size[1], size[2]
	if hole_xy[0] - hole_r <= ox || hole_xy[0] + hole_r >= ox + sx ||
	   hole_xy[1] - hole_r <= oy || hole_xy[1] + hole_r >= oy + sy {
		return {}, false
	}
	segs := clamp(hole_segs, 8, 128)
	tbrep_init(&s, name, allocator)

	alloc := s.allocator
	// Top face (+Z): x_dir=(1,0,0), y_dir=(0,1,0) -> (u,v) = (x-ox, y-oy).
	hole_top := make([][2]f64, segs, alloc)
	defer delete(hole_top, alloc)
	// Bottom face (-Z): x_dir=(0,1,0), y_dir=(1,0,0) -> (u,v) = (y-oy, x-ox).
	hole_bot := make([][2]f64, segs, alloc)
	defer delete(hole_bot, alloc)
	cx_l := hole_xy[0] - ox
	cy_l := hole_xy[1] - oy
	for i in 0 ..< segs {
		// CW in top UV (hole orientation opposite CCW outer).
		ang := -2.0 * math.PI * f64(i) / f64(segs)
		hx := cx_l + hole_r * math.cos(ang)
		hy := cy_l + hole_r * math.sin(ang)
		hole_top[i] = {hx, hy}
		// Mirror into bottom UV (swapping x/y flips chirality, so reverse index).
		ang_b := 2.0 * math.PI * f64(i) / f64(segs)
		hole_bot[i] = {cy_l + hole_r * math.sin(ang_b), cx_l + hole_r * math.cos(ang_b)}
	}

	r_xy := [4][2]f64{{0, 0}, {sx, 0}, {sx, sy}, {0, sy}}
	r_yx := [4][2]f64{{0, 0}, {sy, 0}, {sy, sx}, {0, sx}}
	r_xz := [4][2]f64{{0, 0}, {sx, 0}, {sx, sz}, {0, sz}}
	r_zx := [4][2]f64{{0, 0}, {sz, 0}, {sz, sx}, {0, sx}}
	r_yz := [4][2]f64{{0, 0}, {sy, 0}, {sy, sz}, {0, sz}}
	r_zy := [4][2]f64{{0, 0}, {sz, 0}, {sz, sy}, {0, sy}}
	top_holes := [1][][2]f64{hole_top}
	bot_holes := [1][][2]f64{hole_bot}

	ok1 := tbrep_add_plane_face(&s, {ox, oy, oz + sz}, {1, 0, 0}, {0, 0, 1}, r_xy[:], top_holes[:], true, ir.Entity_Id(ir.hash64_string("bh:+z")))
	ok2 := tbrep_add_plane_face(&s, {ox, oy, oz}, {0, 1, 0}, {0, 0, -1}, r_yx[:], bot_holes[:], true, ir.Entity_Id(ir.hash64_string("bh:-z")))
	ok3 := tbrep_add_plane_face(&s, {ox, oy, oz}, {1, 0, 0}, {0, -1, 0}, r_xz[:], nil, true, ir.Entity_Id(ir.hash64_string("bh:-y")))
	ok4 := tbrep_add_plane_face(&s, {ox, oy + sy, oz}, {0, 0, 1}, {0, 1, 0}, r_zx[:], nil, true, ir.Entity_Id(ir.hash64_string("bh:+y")))
	ok5 := tbrep_add_plane_face(&s, {ox + sx, oy, oz}, {0, 1, 0}, {1, 0, 0}, r_yz[:], nil, true, ir.Entity_Id(ir.hash64_string("bh:+x")))
	ok6 := tbrep_add_plane_face(&s, {ox, oy, oz}, {0, 0, 1}, {-1, 0, 0}, r_zy[:], nil, true, ir.Entity_Id(ir.hash64_string("bh:-x")))
	// Inward cylindrical bore face (same_sense = false -> normal points toward bore axis).
	ok7 := tbrep_add_cylinder_face(&s, {hole_xy[0], hole_xy[1], oz}, {1, 0, 0}, {0, 0, 1}, hole_r, sz, 2.0 * math.PI, false, ir.Entity_Id(ir.hash64_string("bh:bore")))
	if !(ok1 && ok2 && ok3 && ok4 && ok5 && ok6 && ok7) {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

@(private = "file")
tbrep_orient_append :: proc(out: ^[dynamic][3][3]f32, a, b, c, target_n: [3]f64) {
	e1 := [3]f64{b[0] - a[0], b[1] - a[1], b[2] - a[2]}
	e2 := [3]f64{c[0] - a[0], c[1] - a[1], c[2] - a[2]}
	n := tbrep_cross3(e1, e2)
	n2 := tbrep_dot3(n, n)
	if n2 <= 1e-24 {
		return
	}
	dn := tbrep_dot3(n, target_n)
	// Reject sliver triangles whose normal is rounding-noise dominated.
	if math.abs(dn) <= 1e-12*math.sqrt(n2) {
		return
	}
	v0 := [3]f32{f32(a[0]), f32(a[1]), f32(a[2])}
	v1 := [3]f32{f32(b[0]), f32(b[1]), f32(b[2])}
	v2 := [3]f32{f32(c[0]), f32(c[1]), f32(c[2])}
	if dn < 0 {
		append(out, [3][3]f32{v0, v2, v1})
	} else {
		append(out, [3][3]f32{v0, v1, v2})
	}
}

tbrep_tessellate :: proc(
	s: ^TBRep_Solid,
	grid_res := 32,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, ok: bool) {
	if s == nil || len(s.faces) == 0 {
		return {}, false
	}
	res := clamp(grid_res, 8, 128)
	out_tris := make([dynamic][3][3]f32, 0, len(s.faces) * 16, allocator)
	defer delete(out_tris)

	for &f in s.faces {
		if f.surf_kind != .Analytic {
			continue
		}
		sign := 1.0 if f.same_sense else -1.0
		#partial switch f.analytic.kind {
		case .Plane:
			if len(f.loops) == 0 {
				continue
			}
			loop_slices := make([][][2]f64, len(f.loops), context.temp_allocator)
			for lp, li in f.loops {
				loop_slices[li] = lp.uv_pts
			}
			tris_2d, tok := sketch2d.triangulate_loops_mm(loop_slices, ir.DEFAULT_TOLERANCE, allocator)
			if !tok || len(tris_2d) == 0 {
				delete(tris_2d, allocator)
				continue
			}
			fr := f.analytic.frame
			tn := [3]f64{fr.z_dir[0] * sign, fr.z_dir[1] * sign, fr.z_dir[2] * sign}
			for tri in tris_2d {
				p0 := fr.origin + tri[0][0] * fr.x_dir + tri[0][1] * fr.y_dir
				p1 := fr.origin + tri[1][0] * fr.x_dir + tri[1][1] * fr.y_dir
				p2 := fr.origin + tri[2][0] * fr.x_dir + tri[2][1] * fr.y_dir
				tbrep_orient_append(&out_tris, p0, p1, p2, tn)
			}
			delete(tris_2d, allocator)
		case .Cylinder, .Cone:
			nu := res
			nv := max(2, res / 4)
			for iv in 0 ..< nv {
				v0 := f.v_min + (f.v_max - f.v_min) * f64(iv) / f64(nv)
				v1 := f.v_min + (f.v_max - f.v_min) * f64(iv + 1) / f64(nv)
				vm := 0.5 * (v0 + v1)
				for iu in 0 ..< nu {
					u0 := f.u_min + (f.u_max - f.u_min) * f64(iu) / f64(nu)
					u1 := f.u_min + (f.u_max - f.u_min) * f64(iu + 1) / f64(nu)
					um := 0.5 * (u0 + u1)
					p00, _ := step_brep.analytic_surface_eval(&f.analytic, u0, v0)
					p10, _ := step_brep.analytic_surface_eval(&f.analytic, u1, v0)
					p11, _ := step_brep.analytic_surface_eval(&f.analytic, u1, v1)
					p01, _ := step_brep.analytic_surface_eval(&f.analytic, u0, v1)
					_, nm := step_brep.analytic_surface_eval(&f.analytic, um, vm)
					tn := [3]f64{nm[0] * sign, nm[1] * sign, nm[2] * sign}
					tbrep_orient_append(&out_tris, p00, p10, p11, tn)
					tbrep_orient_append(&out_tris, p00, p11, p01, tn)
				}
			}
		case .Sphere, .Torus:
			nu := res
			nv := max(8, res / 2)
			for iv in 0 ..< nv {
				v0 := f.v_min + (f.v_max - f.v_min) * f64(iv) / f64(nv)
				v1 := f.v_min + (f.v_max - f.v_min) * f64(iv + 1) / f64(nv)
				vm := 0.5 * (v0 + v1)
				for iu in 0 ..< nu {
					u0 := f.u_min + (f.u_max - f.u_min) * f64(iu) / f64(nu)
					u1 := f.u_min + (f.u_max - f.u_min) * f64(iu + 1) / f64(nu)
					um := 0.5 * (u0 + u1)
					p00, _ := step_brep.analytic_surface_eval(&f.analytic, u0, v0)
					p10, _ := step_brep.analytic_surface_eval(&f.analytic, u1, v0)
					p11, _ := step_brep.analytic_surface_eval(&f.analytic, u1, v1)
					p01, _ := step_brep.analytic_surface_eval(&f.analytic, u0, v1)
					_, nm := step_brep.analytic_surface_eval(&f.analytic, um, vm)
					tn := [3]f64{nm[0] * sign, nm[1] * sign, nm[2] * sign}
					tbrep_orient_append(&out_tris, p00, p10, p11, tn)
					tbrep_orient_append(&out_tris, p00, p11, p01, tn)
				}
			}
		}
	}
	if len(out_tris) == 0 {
		return {}, false
	}
	m = mesh.mesh_from_triangles(out_tris[:], allocator, true)
	return m, m.tri_count > 0
}

// Clips a purely-planar TBRep_Solid against an infinite plane (origin, normal),
// keeping the positive half (or negative when keep_pos=false) and synthesizing
// a capped planar face from the collected cut segments. Returns false when any
// curved face crosses the plane.
tbrep_cut_plane :: proc(
	s: ^TBRep_Solid,
	origin: [3]f64,
	normal: [3]f64,
	keep_pos := true,
	allocator := context.allocator,
) -> (out: TBRep_Solid, ok: bool) {
	if s == nil || len(s.faces) == 0 || !tbrep_finite3(origin) {
		return {}, false
	}
	un, nok := tbrep_norm3(normal)
	if !nok {
		return {}, false
	}
	n := un if keep_pos else [3]f64{-un[0], -un[1], -un[2]}
	tbrep_init(&out, s.name, allocator)

	// Cut plane basis for synthesizing cap face.
	ref := [3]f64{1, 0, 0} if math.abs(n[0]) < 0.9 else [3]f64{0, 1, 0}
	cap_x, cap_ok := tbrep_norm3(tbrep_cross3(ref, n))
	if !cap_ok {
		tbrep_destroy(&out)
		return {}, false
	}
	cap_n := [3]f64{-n[0], -n[1], -n[2]} // outward normal points out of kept half
	cap_y := tbrep_cross3(cap_n, cap_x)

	cut_pts := make([dynamic][3]f64, 0, 16, context.temp_allocator)
	defer delete(cut_pts)
	has_coplanar_cap := false

	for &f in s.faces {
		if f.surf_kind != .Analytic || f.analytic.kind != .Plane || len(f.loops) == 0 {
			tbrep_destroy(&out)
			return {}, false
		}
		if len(f.loops) > 1 {
			// Preserve hole-trimmed faces verbatim when strictly on the kept side.
			fr := f.analytic.frame
			all_in := true
			for p2 in f.loops[0].uv_pts {
				p3 := fr.origin + p2[0] * fr.x_dir + p2[1] * fr.y_dir
				d := tbrep_dot3(p3 - origin, n)
				if d < -1e-9 {
					all_in = false
					break
				}
			}
			if !all_in {
				tbrep_destroy(&out)
				return {}, false
			}
			holes := make([][][2]f64, len(f.loops) - 1, context.temp_allocator)
			defer delete(holes, context.temp_allocator)
			for hi in 1 ..< len(f.loops) {
				holes[hi - 1] = f.loops[hi].uv_pts
			}
			if !tbrep_add_plane_face(&out, fr.origin, fr.x_dir, fr.z_dir, f.loops[0].uv_pts, holes, f.same_sense, f.id) {
				tbrep_destroy(&out)
				return {}, false
			}
			continue
		}
		fr := f.analytic.frame
		ring := f.loops[0].uv_pts
		clipped := make([dynamic][2]f64, 0, len(ring) + 2, context.temp_allocator)
		defer delete(clipped)
		face_cuts := make([dynamic][3]f64, 0, 4, context.temp_allocator)
		defer delete(face_cuts)
		all_on_plane := true
		for i in 0 ..< len(ring) {
			j := (i + 1) % len(ring)
			a2, b2 := ring[i], ring[j]
			a3 := fr.origin + a2[0] * fr.x_dir + a2[1] * fr.y_dir
			b3 := fr.origin + b2[0] * fr.x_dir + b2[1] * fr.y_dir
			da := tbrep_dot3(a3 - origin, n)
			db := tbrep_dot3(b3 - origin, n)
			if math.abs(da) > 1e-9 {
				all_on_plane = false
			}
			in_a := da >= -1e-9
			in_b := db >= -1e-9
			if in_a {
				append(&clipped, a2)
				if math.abs(da) <= 1e-9 {
					append(&face_cuts, a3)
				}
			}
			if in_a != in_b {
				denom := da - db
				if math.abs(denom) > 1e-12 {
					tt := clamp(da / denom, 0.0, 1.0)
					p2 := [2]f64{a2[0] + tt * (b2[0] - a2[0]), a2[1] + tt * (b2[1] - a2[1])}
					p3 := a3 + tt * (b3 - a3)
					append(&clipped, p2)
					append(&face_cuts, p3)
				}
			}
		}
		// Deduplicate consecutive identical points so a face grazing the cut plane along
		// a single edge does not survive as a degenerate zero-area face.
		dedup := make([dynamic][2]f64, 0, len(clipped), context.temp_allocator)
		defer delete(dedup)
		for p in clipped {
			if len(dedup) > 0 {
				du := p[0] - dedup[len(dedup) - 1][0]
				dv := p[1] - dedup[len(dedup) - 1][1]
				if du * du + dv * dv <= 1e-12 {
					continue
				}
			}
			append(&dedup, p)
		}
		for len(dedup) > 1 {
			du := dedup[0][0] - dedup[len(dedup) - 1][0]
			dv := dedup[0][1] - dedup[len(dedup) - 1][1]
			if du * du + dv * dv <= 1e-12 {
				pop(&dedup)
			} else {
				break
			}
		}
		if len(dedup) >= 3 {
			if !tbrep_add_plane_face(&out, fr.origin, fr.x_dir, fr.z_dir, dedup[:], nil, f.same_sense, f.id) {
				tbrep_destroy(&out)
				return {}, false
			}
			// Only contribute cap vertices from surviving non-coplanar faces so a
			// coincident face or dropped grazing sliver never corrupts the cap.
			if all_on_plane {
				sign := 1.0 if f.same_sense else -1.0
				face_n := [3]f64{fr.z_dir[0] * sign, fr.z_dir[1] * sign, fr.z_dir[2] * sign}
				if tbrep_dot3(face_n, cap_n) > 1.0 - 1e-6 {
					has_coplanar_cap = true
				}
			} else {
				for p3 in face_cuts {
					append(&cut_pts, p3)
				}
			}
		}
	}

	// Deduplicate cut-plane intersection points and order CCW around centroid for convex cap.
	uniq := make([dynamic][2]f64, 0, len(cut_pts), context.temp_allocator)
	defer delete(uniq)
	for p3 in cut_pts {
		rel := p3 - origin
		u := tbrep_dot3(rel, cap_x)
		v := tbrep_dot3(rel, cap_y)
		dup := false
		for q in uniq {
			du, dv := u - q[0], v - q[1]
			if du * du + dv * dv <= 1e-10 {
				dup = true
				break
			}
		}
		if !dup {
			append(&uniq, [2]f64{u, v})
		}
	}
	if !has_coplanar_cap && len(uniq) >= 3 {
		cu, cv := 0.0, 0.0
		for q in uniq {
			cu += q[0]
			cv += q[1]
		}
		cu /= f64(len(uniq))
		cv /= f64(len(uniq))
		// Precompute polar angles once instead of calling atan2 per comparison.
		angles := make([]f64, len(uniq), context.temp_allocator)
		defer delete(angles, context.temp_allocator)
		for q, i in uniq {
			angles[i] = math.atan2(q[1] - cv, q[0] - cu)
		}
		for i := 1; i < len(uniq); i += 1 {
			key := uniq[i]
			ka := angles[i]
			j := i - 1
			for j >= 0 && angles[j] > ka {
				uniq[j + 1] = uniq[j]
				angles[j + 1] = angles[j]
				j -= 1
			}
			uniq[j + 1] = key
			angles[j + 1] = ka
		}
		cap_seed := ir.hash64_string("cut_cap") ~ ir.hash64_string(s.name) ~ u64(len(out.faces))
		cap_seed = ir.hash64_mix(cap_seed ~ transmute(u64)origin[0] ~ transmute(u64)origin[1] ~ transmute(u64)origin[2])
		cap_seed = ir.hash64_mix(cap_seed ~ transmute(u64)cap_n[0] ~ transmute(u64)cap_n[1] ~ transmute(u64)cap_n[2])
		if !tbrep_add_plane_face(&out, origin, cap_x, cap_n, uniq[:], nil, true, ir.Entity_Id(cap_seed)) {
			tbrep_destroy(&out)
			return {}, false
		}
	}
	if len(out.faces) == 0 {
		tbrep_destroy(&out)
		return {}, false
	}
	return out, true
}
