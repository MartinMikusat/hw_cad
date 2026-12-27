package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Revolve a rolling-ball section or a straight bevel around a cylinder.
// Wiring: Share the tangent rails and publish semantic faces after validation.

Blend_Profile :: enum u8 {
	Fillet_Concave,
	Chamfer_45,
}

Cyl_Plane_Fillet_Props :: struct {
	volume_mm3:       f64,
	surface_area_mm2: f64,
	outer_radius_mm:  f64,
	height_mm:        f64,
}

cyl_plane_fillet_analytic_props :: proc(
	r_cyl, r_blend: f64, profile: Blend_Profile,
) -> (props: Cyl_Plane_Fillet_Props, ok: bool) {
	outer := r_cyl + r_blend
	if !blend_positive(r_cyl) || !blend_positive(r_blend) || !(outer > r_cyl) {
		return {}, false
	}
	area, moment, skin: f64
	if profile == .Fillet_Concave {
		// x measures inward from the outer rail, so the rotation radius is
		// outer - x. The first moment in x is R^3/6.
		area = r_blend*r_blend*(1 - math.PI/4)
		moment = outer*area - r_blend*r_blend*r_blend/6
		// Integrate radius along the quarter circle, ds = R d(theta).
		skin = r_blend*(outer*math.PI/2 - r_blend)
	} else if profile == .Chamfer_45 {
		area = r_blend*r_blend/2
		moment = (r_cyl + r_blend/3)*area
		skin = (r_cyl + r_blend/2)*r_blend*math.sqrt(f64(2))
	} else {
		return {}, false
	}
	props.outer_radius_mm = outer
	props.height_mm = r_blend
	props.volume_mm3 = 2*math.PI*moment
	props.surface_area_mm2 = 2*math.PI*(skin + r_cyl*r_blend + (r_cyl + r_blend/2)*r_blend)
	if !blend_positive(props.volume_mm3) || !blend_positive(props.surface_area_mm2) {
		return {}, false
	}
	return props, true
}

make_cyl_plane_fillet_ring_mesh :: proc(
	doc: ^ir.Document, label: string, r_cyl, r_blend: f64, profile: Blend_Profile,
	origin: [3]f64 = {}, segs_u := 48, segs_v := 12, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	return fillet_rail_mesh(doc, label, r_cyl, 0, r_blend, profile, origin, segs_u, segs_v, allocator)
}

make_filleted_boss_mesh :: proc(
	doc: ^ir.Document, label: string, r_cyl, h_cyl, r_blend: f64,
	origin: [3]f64 = {}, segs_u := 48, segs_v := 12, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if !blend_positive(h_cyl) || !(h_cyl > r_blend) {
		return {}, 0, {kind = .Param_Out_Of_Range, measured = h_cyl, limit = r_blend,
		               message = "Set the boss height above the base fillet radius"}
	}
	return fillet_rail_mesh(doc, label, r_cyl, h_cyl, r_blend, .Fillet_Concave, origin, segs_u, segs_v, allocator)
}

fillet_rail_mesh :: proc(
	doc: ^ir.Document, label: string, r_cyl, h_cyl, r_blend: f64, profile: Blend_Profile,
	origin: [3]f64, nu, segs_v: int, allocator: type_of(context.allocator),
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	props, ok := cyl_plane_fillet_analytic_props(r_cyl, r_blend, profile)
	if !ok {
		return {}, 0, {kind = .Param_Out_Of_Range,
		               message = "Use finite positive cylinder and blend radii and a supported profile"}
	}
	for x in origin {
		if math.is_nan(x) || math.is_inf(x, 0) {
			return {}, 0, {kind = .Param_Out_Of_Range, message = "Use a finite blend origin"}
		}
	}
	nv := 1 if profile == .Chamfer_45 else segs_v
	if nu < 12 || (profile == .Fillet_Concave && nv < 2) {
		return {}, 0, {kind = .Param_Out_Of_Range,
		               message = "Use at least 12 segments around the cylinder and 2 along a fillet arc"}
	}
	if nv > 0xffff_fffd/nu - 2 {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "Reduce blend segments to fit 32-bit vertex indices"}
	}
	boss := h_cyl > 0
	rails := (nv + 2)*nu
	vc := rails + (2 if boss else 0)
	m = mesh.Tri_Mesh{
		vx = make([]f32, vc, allocator), vy = make([]f32, vc, allocator),
		vz = make([]f32, vc, allocator), idx = make([]u32, 6*rails, allocator),
		allocator = allocator,
	}
	// The last rail descends to the inner foot for a collar or rises to
	// the top rim for a boss. Only the boss needs two cap centers.
	if boss {
		for i in rails ..< vc {
			m.vx[i], m.vy[i] = f32(origin[0]), f32(origin[1])
		}
		m.vz[rails], m.vz[rails + 1] = f32(origin[2]), f32(origin[2] + h_cyl)
	}
	for j in 0 ..= nv + 1 {
		radius, z := r_cyl, h_cyl
		if j == 0 {
			radius, z = props.outer_radius_mm, 0
		} else if j == nv {
			z = r_blend
		} else if j < nv {
			theta := math.PI*0.5*f64(j)/f64(nv)
			radius = r_cyl + r_blend*(1 - math.sin(theta))
			z = r_blend*(1 - math.cos(theta))
		}
		for i in 0 ..< nu {
			k := j*nu + i
			angle := 2*math.PI*f64(i)/f64(nu)
			m.vx[k] = f32(origin[0] + radius*math.cos(angle))
			m.vy[k] = f32(origin[1] + radius*math.sin(angle))
			m.vz[k] = f32(origin[2] + z)
			next := (i + 1)%nu
			a, b := u32(k), u32(j*nu + next)
			if j <= nv {
				blend_quad(&m, a, b, b + u32(nu), a + u32(nu), false)
			} else if boss {
				blend_triangle(&m, u32(rails), u32(next), u32(i), false)
				blend_triangle(&m, u32(rails + 1), a, b, false)
			} else {
				blend_quad(&m, a, b, u32(next), u32(i), false)
			}
		}
	}
	mesh.mesh_compute_derived(&m)
	if !mesh.mesh_check_watertight(&m) || !profile_mesh_valid(&m) || !blend_positive(m.volume_mm3) {
		mesh.mesh_destroy(&m)
		return {}, 0, {kind = .Topology_Invalid,
		               message = "Increase blend clearance or move the cylinder closer to the origin"}
	}
	kind: ir.Feature_Kind = .Fillet
	role := ir.ROLE_FILLET_BLEND
	if profile == .Chamfer_45 {
		kind, role = .Chamfer, ir.ROLE_CHAMFER_FACE
	}
	fid = ir.document_add_feature(doc, label, kind, {r_blend, r_cyl, h_cyl, origin[0], origin[1], origin[2]})
	profile_record_faces(doc, fid, 1, boss)
	if !boss {
		base := ir.derive_entity_id(fid, ir.ROLE_CAP_START, 0, 0)
		ir.document_record_provenance(doc, fid, .Created, .Face, base, nil, ir.ROLE_CAP_START)
	}
	face := ir.derive_entity_id(fid, role, 0, 0)
	ir.document_record_provenance(doc, fid, .Created, .Face, face, nil, role)
	return m, fid, {}
}
