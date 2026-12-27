package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Revolve a rolling-ball section or a straight bevel around a cylinder.
// Wiring: Share the tangent rails and publish semantic faces after validation.

// A segment count of 0 means "derive from doc.tolerance.chordal_mm"; explicit
// requests are clamped into this window so a pathological tolerance cannot
// explode the rail vertex budget.
FILLET_RAIL_NU_MIN :: 12
FILLET_RAIL_NU_MAX :: 512
FILLET_RAIL_NV_MIN :: 2
FILLET_RAIL_NV_MAX :: 64
// Used only when the document carries no usable chordal tolerance.
FILLET_RAIL_NU_FALLBACK :: 48
FILLET_RAIL_NV_FALLBACK :: 12
// Reject origins and extents outside this window: the rails are stored as f32,
// so a millimetre-scale feature must stay well inside the representable range.
FILLET_RAIL_COORD_LIMIT_MM :: 1.0e7
// Weld-key quantization follows doc.tolerance.linear_mm; these bound the inverse
// so the i32 keys used by mesh_check_watertight stay valid for large or tiny bodies.
FILLET_RAIL_QUANT_INV_MIN :: 1.0
FILLET_RAIL_QUANT_INV_MAX :: 1.0e6
FILLET_RAIL_QUANT_KEY_LIMIT :: 1.0e9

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

// Chordal deflection to rail count: theta = 2 acos(1 - d/r) is the largest arc
// step whose sagitta stays inside d. Returns 0 when the inputs are unusable.
fillet_rail_arc_steps :: proc(radius, chordal_mm: f64) -> int {
	if !(radius > 0) || !(chordal_mm > 0) ||
	   math.is_nan(chordal_mm) || math.is_inf(chordal_mm, 0) {
		return 0
	}
	theta := 2.0*math.acos(clamp(1.0 - chordal_mm/radius, -1.0, 1.0))
	if !(theta > 1e-4) {
		return FILLET_RAIL_NU_MAX
	}
	return int(math.ceil(2.0*math.PI/theta))
}

// Resolve the rail counts for this blend: explicit requests win (clamped), a
// zero/negative request falls back to doc.tolerance.chordal_mm.
fillet_rail_segments :: proc(
	r_outer, r_blend, chordal_mm: f64, nu_req, nv_req: int, arc_profile: bool,
) -> (nu, nv: int) {
	nu, nv = FILLET_RAIL_NU_FALLBACK, FILLET_RAIL_NV_FALLBACK
	if full := fillet_rail_arc_steps(r_outer, chordal_mm); full > 0 {
		nu = clamp(full, FILLET_RAIL_NU_MIN, FILLET_RAIL_NU_MAX)
	}
	if arc_profile {
		if quarter := fillet_rail_arc_steps(r_blend, chordal_mm); quarter > 0 {
			nv = clamp(int(math.ceil(f64(quarter)/4.0)), FILLET_RAIL_NV_MIN, FILLET_RAIL_NV_MAX)
		}
	}
	if nu_req > 0 {
		nu = clamp(nu_req, FILLET_RAIL_NU_MIN, FILLET_RAIL_NU_MAX)
	}
	if arc_profile && nv_req > 0 {
		nv = clamp(nv_req, FILLET_RAIL_NV_MIN, FILLET_RAIL_NV_MAX)
	}
	return
}

// Invert doc.tolerance.linear_mm into a weld-key scale, then keep the
// coordinates inside the i32 key grid used by mesh_check_watertight.
fillet_rail_quant_inv :: proc(doc: ^ir.Document, extent_mm: f64) -> f64 {
	linear := ir.DEFAULT_TOLERANCE.linear_mm
	if doc != nil && doc.tolerance.linear_mm > 0 {
		linear = doc.tolerance.linear_mm
	}
	inv := 1.0/max(linear, 1e-6)
	if math.is_nan(inv) || math.is_inf(inv, 0) {
		inv = 1.0/max(ir.DEFAULT_TOLERANCE.linear_mm, 1e-6)
	}
	if extent_mm > 0 && !math.is_inf(extent_mm, 0) {
		inv = min(inv, FILLET_RAIL_QUANT_KEY_LIMIT/max(extent_mm, 1.0))
	}
	return clamp(inv, FILLET_RAIL_QUANT_INV_MIN, FILLET_RAIL_QUANT_INV_MAX)
}

// Volume the chord tessellation may lose or gain: an inscribed nu-gon shrinks
// the revolve, while flattening the concave arc overshoots the removed corner.
fillet_rail_volume_budget :: proc(
	mesh_volume_mm3, r_cyl, r_blend: f64, profile: Blend_Profile, nu, nv: int,
) -> f64 {
	if nu < 3 || !(mesh_volume_mm3 > 0) {
		return mesh_volume_mm3
	}
	poly := 1.0 - (f64(nu)/(2.0*math.PI))*math.sin(2.0*math.PI/f64(nu))
	budget := poly*mesh_volume_mm3
	if profile == .Fillet_Concave && nv >= 2 {
		theta := math.PI*0.5/f64(nv)
		deficit := f64(nv)*0.5*r_blend*r_blend*(theta - math.sin(theta))
		budget += 2.0*math.PI*(r_cyl + 0.5*r_blend)*deficit
	}
	return max(budget*1.25, 1e-9)
}

make_cyl_plane_fillet_ring_mesh :: proc(
	doc: ^ir.Document, label: string, r_cyl, r_blend: f64, profile: Blend_Profile,
	origin: [3]f64 = {}, segs_u := 0, segs_v := 0, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	return fillet_rail_mesh(doc, label, r_cyl, 0, r_blend, profile, origin, segs_u, segs_v, allocator)
}

make_filleted_boss_mesh :: proc(
	doc: ^ir.Document, label: string, r_cyl, h_cyl, r_blend: f64,
	origin: [3]f64 = {}, segs_u := 0, segs_v := 0, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	// Height/radius coupling is validated up front in fillet_rail_mesh, before
	// any geometry that assumes h_cyl > r_blend is built.
	return fillet_rail_mesh(doc, label, r_cyl, h_cyl, r_blend, .Fillet_Concave, origin, segs_u, segs_v, allocator)
}

fillet_rail_mesh :: proc(
	doc: ^ir.Document, label: string, r_cyl, h_cyl, r_blend: f64, profile: Blend_Profile,
	origin: [3]f64, segs_u, segs_v: int, allocator: type_of(context.allocator),
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil {
		return {}, 0, {kind = .Param_Out_Of_Range,
		               message = "Fillet rail requires an initialized ir.Document"}
	}
	props, ok := cyl_plane_fillet_analytic_props(r_cyl, r_blend, profile)
	if !ok {
		return {}, 0, {kind = .Param_Out_Of_Range,
		               message = "Use finite positive cylinder and blend radii and a supported profile"}
	}
	// Validate the boss height before allocating anything: the rails below place
	// the top rim at h_cyl above the base fillet at r_blend.
	if math.is_nan(h_cyl) || math.is_inf(h_cyl, 0) || h_cyl < 0 {
		return {}, 0, {kind = .Param_Out_Of_Range, measured = h_cyl, limit = 0,
		               message = "Use a finite non-negative boss height (0 builds a collar ring)"}
	}
	boss := h_cyl > 0
	if boss && !(h_cyl > r_blend) {
		return {}, 0, {kind = .Param_Out_Of_Range, measured = h_cyl, limit = r_blend,
		               message = "Set the boss height above the base fillet radius"}
	}
	// f32 rails: reject non-finite origins and anything that would flush the
	// millimetre detail out of the f32 mantissa.
	extent := props.outer_radius_mm + max(h_cyl, r_blend)
	for x in origin {
		if math.is_nan(x) || math.is_inf(x, 0) {
			return {}, 0, {kind = .Param_Out_Of_Range, measured = x,
			               message = "Use a finite blend origin"}
		}
		reach := math.abs(x) + extent
		if reach > FILLET_RAIL_COORD_LIMIT_MM {
			return {}, 0, {kind = .Param_Out_Of_Range, measured = x,
			               limit = FILLET_RAIL_COORD_LIMIT_MM,
			               message = "Move the blend origin back toward the world origin: the f32 mesh cannot represent this extent"}
		}
		min_blend := 1.0e-6 * reach
		if !(r_blend > min_blend) {
			return {}, 0, {kind = .Param_Out_Of_Range, measured = r_blend,
			               limit = min_blend,
			               message = "Blend radius is below f32 resolution at this origin offset; raise r_blend or move the origin closer to zero"}
		}
	}
	arc_profile := profile == .Fillet_Concave
	if segs_u > 0 && segs_u < FILLET_RAIL_NU_MIN {
		return {}, 0, {kind = .Param_Out_Of_Range, measured = f64(segs_u), limit = FILLET_RAIL_NU_MIN,
		               message = "Use at least 12 segments around the cylinder"}
	}
	if arc_profile && segs_v > 0 && segs_v < FILLET_RAIL_NV_MIN {
		return {}, 0, {kind = .Param_Out_Of_Range, measured = f64(segs_v), limit = FILLET_RAIL_NV_MIN,
		               message = "Use at least 2 segments along a fillet arc"}
	}
	chordal := ir.DEFAULT_TOLERANCE.chordal_mm
	if doc != nil && doc.tolerance.chordal_mm > 0 {
		chordal = doc.tolerance.chordal_mm
	}
	// nu/nv are clamped to FILLET_RAIL_NU_MAX/FILLET_RAIL_NV_MAX, so the rail
	// count always stays far below the 32-bit vertex-index ceiling.
	nu, nv := fillet_rail_segments(props.outer_radius_mm, r_blend, chordal, segs_u, segs_v, arc_profile)
	if !arc_profile {
		nv = 1
	}
	rails := (nv + 2)*nu
	vc := rails + (2 if boss else 0)
	m = mesh.Tri_Mesh{
		vx = make([]f32, vc, allocator), vy = make([]f32, vc, allocator),
		vz = make([]f32, vc, allocator), idx = make([]u32, 6*rails, allocator),
		allocator = allocator,
	}
	// The last rail descends to the inner foot for a collar or rises to
	// the top rim for a boss. Only the boss needs two cap centres.
	bottom_center := rails
	top_center := rails + 1
	if boss {
		for i in bottom_center ..< vc {
			m.vx[i], m.vy[i] = f32(origin[0]), f32(origin[1])
		}
		m.vz[bottom_center], m.vz[top_center] = f32(origin[2]), f32(origin[2] + h_cyl)
	}
	// Hoist the per-angle trig once: the revolve would otherwise evaluate
	// (nv+2)*nu cosines and sines.
	cos_t, sin_t: [FILLET_RAIL_NU_MAX]f64
	for i in 0 ..< nu {
		angle := 2*math.PI*f64(i)/f64(nu)
		cos_t[i] = math.cos(angle)
		sin_t[i] = math.sin(angle)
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
		ring := j*nu
		for i in 0 ..< nu {
			k := ring + i
			m.vx[k] = f32(origin[0] + radius*cos_t[i])
			m.vy[k] = f32(origin[1] + radius*sin_t[i])
			m.vz[k] = f32(origin[2] + z)
		}
	}
	// Side bands between consecutive rails (rail 0 is the outer rail at z = 0).
	for j in 0 ..= nv {
		ring := j*nu
		next_ring := ring + nu
		for i in 0 ..< nu {
			ni := (i + 1)%nu
			blend_quad(&m, u32(ring + i), u32(ring + ni), u32(next_ring + ni), u32(next_ring + i), false)
		}
	}
	// Explicit end coupling: the boss caps fan from the two cap centres to the
	// outer rail and to the rim rail; a collar closes with an annular bottom.
	outer_ring := 0
	rim_ring := (nv + 1)*nu
	if boss {
		for i in 0 ..< nu {
			ni := (i + 1)%nu
			blend_triangle(&m, u32(bottom_center), u32(outer_ring + ni), u32(outer_ring + i), false)
			blend_triangle(&m, u32(top_center), u32(rim_ring + i), u32(rim_ring + ni), false)
		}
	} else {
		for i in 0 ..< nu {
			ni := (i + 1)%nu
			blend_quad(&m, u32(rim_ring + i), u32(rim_ring + ni),
			           u32(outer_ring + ni), u32(outer_ring + i), false)
		}
	}
	mesh.mesh_compute_derived(&m)
	quant_inv := fillet_rail_quant_inv(doc, math.abs(origin[0]) + math.abs(origin[1]) + extent)
	if !mesh.mesh_check_watertight(&m, quant_inv) || !profile_mesh_valid(&m) || !blend_positive(m.volume_mm3) {
		mesh.mesh_destroy(&m)
		return {}, 0, {kind = .Topology_Invalid,
		               message = "Increase blend clearance or move the cylinder closer to the origin"}
	}
	// Keep the analytic rolling-ball volume (plus the boss core cylinder when
	// building a filleted boss) as a real oracle: the tessellated body may only
	// differ by the chord budget implied by nu/nv.
	expected_vol := props.volume_mm3 + (math.PI*r_cyl*r_cyl*h_cyl if boss else 0.0)
	budget := fillet_rail_volume_budget(expected_vol, r_cyl, r_blend, profile, nu, nv)
	if math.abs(m.volume_mm3 - expected_vol) > budget {
		mesh.mesh_destroy(&m)
		return {}, 0, {kind = .Topology_Invalid, measured = m.volume_mm3, limit = expected_vol,
		               message = "Blend mesh volume diverges from the analytic rolling-ball volume; check the blend radii and segment counts"}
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
