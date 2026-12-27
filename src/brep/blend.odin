// Rational quadratic circular-arc blend concept from NVIDIA-Omniverse/usd-brep
// source/SMLib/src/SmBlendSurface.cpp (v2.0.0, f5aa90d)
// SPDX-License-Identifier: Apache-2.0
package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:nurbs"

// Role: Construct convex edge blends and all-edge box offsets.
// Wiring: Emit analytic surfaces, IR provenance and indexed display meshes.

Mass_Props :: Mass_Properties

// Upper bound on the corner-lattice resolution. Each corner contributes
// (n + 1)*(n + 2)/2 vertices, so an unbounded arc_segs would overflow the u32
// index space (8*stride > 2^32) and request an unbounded allocation.
BLEND_MAX_ARC_SEGS :: 512

Box_Fillet_Solid :: struct {
	origin: [3]f64,
	size:   [3]f64,
	radius: f64,
}

blend_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}

// core:math has no is_finite; NaN fails every comparison and infinity is caught
// by the sign-agnostic is_inf.
blend_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

blend_positive :: proc(x: f64) -> bool {
	return x > 0 && blend_finite(x)
}

blend_vec_finite :: proc(v: [3]f64) -> bool {
	return blend_finite(v[0]) && blend_finite(v[1]) && blend_finite(v[2])
}

blend_unit :: proc(v: [3]f64) -> [3]f64 {
	scale := max(math.abs(v[0]), math.abs(v[1]), math.abs(v[2]))
	if !blend_positive(scale) {
		return {}
	}
	p := v / scale
	d := blend_dot(p, p)
	// The largest component of p is 1 in magnitude, so d is in [1, 3]: the
	// division below cannot see a zero or negative radicand.
	if !(d > 0) {
		return {}
	}
	return p / math.sqrt(d)
}

make_fillet_surface_between_planes :: proc(
	origin, axis_dir, n1, n2: [3]f64, radius, length: f64, allocator := context.allocator,
) -> (surf: nurbs.Surface, err: ir.Eval_Error) {
	return blend_patch(origin, axis_dir, n1, n2, radius, radius, length, true, allocator)
}

make_chamfer_surface_between_planes :: proc(
	origin, axis_dir, n1, n2: [3]f64, setback_1, setback_2, length: f64, allocator := context.allocator,
) -> (surf: nurbs.Surface, err: ir.Eval_Error) {
	return blend_patch(origin, axis_dir, n1, n2, setback_1, setback_2, length, false, allocator)
}

// The original edge passes through origin. Its two endpoints in V are
// also the intersections of the endpoint tangents in each arc section.
blend_patch :: proc(
	origin, axis_dir, n1, n2: [3]f64, d1, d2, length: f64, circular: bool, allocator: type_of(context.allocator),
) -> (surf: nurbs.Surface, err: ir.Eval_Error) {
	if !blend_vec_finite(origin) || !blend_positive(d1) || !blend_positive(d2) || !blend_positive(length) {
		return {}, {kind = .Param_Out_Of_Range, message = "Use a finite origin and finite positive blend distances and edge length"}
	}
	// Every tolerance below applies to dot products of unit vectors, so it is
	// dimensionless and therefore independent of the model scale.
	EPS :: 1e-12
	// Orthogonality tolerance for unit normals against the blend axis: 1e-12 rejects valid
	// OCCT/STEP round-trip inputs (~1e-10 drift), while 1e-9 still keeps the arc well-conditioned.
	ORTHO_EPS :: 1e-9
	// A near-parallel or near-antiparallel pair is a flat or folded corner,
	// not a blend, so the dihedral guard is far looser than the unit tolerance.
	MIN_SINE :: 1e-6
	MIN_WEIGHT :: 1e-6
	// A circular blend has one radius; allow only rounding-level asymmetry so a
	// caller passing the same radius twice is never rejected by a last-bit diff.
	if circular && math.abs(d1 - d2) > EPS*max(d1, d2) {
		return {}, {kind = .Param_Out_Of_Range, measured = d1, limit = d2,
		            message = "Use one radius for a circular blend; call the chamfer builder for symmetric or asymmetric setbacks"}
	}
	axis, a, b := blend_unit(axis_dir), blend_unit(n1), blend_unit(n2)
	// Clamp the cosine: rounding on a nearly parallel pair can push the dot
	// product outside [-1, 1] and make 1 - c^2 negative, which would turn the
	// sine into NaN and silently reject valid blends.
	c := clamp(blend_dot(a, b), -1, 1)
	t1, t2 := a*c - b, b*c - a
	sine := math.sqrt(1 - c*c)
	if !(blend_dot(axis, axis) > 0 && blend_dot(a, a) > 0 && blend_dot(b, b) > 0 &&
	     sine > MIN_SINE && math.abs(blend_dot(axis, a)) < ORTHO_EPS && math.abs(blend_dot(axis, b)) < ORTHO_EPS) {
		return {}, {kind = .Param_Out_Of_Range, message = "Use independent plane normals perpendicular to the blend axis"}
	}

	nu := 3 if circular else 2
	// Shared dihedral gate for both branches: it is the circular arc's center
	// weight, while the chamfer rail offset d/sine diverges like 1/w_dihedral.
	// Requiring it above MIN_WEIGHT keeps near-180-degree folded dihedrals from
	// emitting huge out-of-model patches.
	w_dihedral := math.sqrt(max((1.0 + c) * 0.5, 0.0))
	p0, p1: [3]f64
	weight := w_dihedral
	if circular {
		// Intersect the inward offset planes, then project back onto each plane.
		bisector := a + b
		den := blend_dot(bisector, bisector)
		// den = 2*(1 + c) collapses to zero for folded normals; the gate below
		// rejects that case, and the guard keeps the offset finite so no NaN is
		// formed while evaluating it.
		center := origin if !(den > 0) else origin - bisector*(2*d1/den)
		p0, p1 = center + a*d1, center + b*d1
	} else {
		weight = 1.0
		// Both endpoint tangents intersect on the original edge, so the
		// conical section needs its two rail points and unit middle weight.
		p0, p1 = origin + t1*(d1/sine), origin + t2*(d2/sine)
	}
	if !(w_dihedral > MIN_WEIGHT) {
		return {}, {kind = .Param_Out_Of_Range, measured = w_dihedral, limit = MIN_WEIGHT,
		            message = "Use plane normals that meet at a dihedral angle wide enough to blend"}
	}
	// A near-folded dihedral pushes the arc center (and with it both rails) far
	// outside the model; reject instead of emitting non-finite control points.
	top := origin + axis*length
	hi0, hi1 := p0 + axis*length, p1 + axis*length
	if !blend_vec_finite(p0) || !blend_vec_finite(p1) || !blend_vec_finite(top) ||
	   !blend_vec_finite(hi0) || !blend_vec_finite(hi1) {
		return {}, {kind = .Param_Out_Of_Range, measured = length,
		            message = "Reduce the blend distance or edge length; the blend control points are not finite"}
	}
	surf = nurbs.Surface{
		deg_u = nu - 1, deg_v = 1, nu = nu, nv = 2,
		knots_u = make([]f64, 2*nu, allocator),
		knots_v = make([]f64, 4, allocator),
		ctrl = make([][3]f64, 2*nu, allocator),
		weights = make([]f64, 2*nu, allocator),
		allocator = allocator,
	}
	surf.knots_v[2], surf.knots_v[3] = 1, 1
	for u in 0 ..< nu {
		surf.knots_u[nu + u] = 1
		p, w, q := origin, weight, top
		if u == 0 {
			p, w, q = p0, 1, hi0
		} else if u == nu - 1 {
			p, w, q = p1, 1, hi1
		}
		surf.ctrl[2*u], surf.ctrl[2*u + 1] = p, q
		surf.weights[2*u], surf.weights[2*u + 1] = w, w
	}
	return surf, {}
}

blend_box_valid :: proc(box: Box_Fillet_Solid) -> bool {
	if !blend_positive(box.radius) {
		return false
	}
	// Largest corner coordinate magnitude. Beyond 1e18 an f32 display mesh
	// overflows, and a radius below 1e-6 of the box scale collapses its
	// rounded band to a zero-width sliver in f32.
	MAX_COORD :: 1.0e18
	MIN_RADIUS_REL :: 1.0e-6
	max_coord := f64(1.0)
	for dim, i in box.size {
		// 2*radius overflows to +Inf for absurd radii, and Inf < dim is false, so
		// this single comparison covers both the range and the overflow case.
		if !blend_positive(dim) || !(2*box.radius < dim) || !blend_finite(box.origin[i]) {
			return false
		}
		// Reject placements whose far face is lost in the ulp of the origin.
		if !blend_positive((box.origin[i] + dim) - box.origin[i]) {
			return false
		}
		max_coord = max(max_coord, math.abs(box.origin[i]) + dim)
	}
	if !(max_coord <= MAX_COORD) || box.radius < MIN_RADIUS_REL * max_coord {
		return false
	}
	return true
}

// Each bit chooses the high end of one axis of the inset box.
blend_sign :: proc(corner, axis: int) -> f64 {
	return 1.0 if corner & (1 << uint(axis)) != 0 else -1.0
}

blend_center :: proc(box: Box_Fillet_Solid, corner: int) -> (p: [3]f64) {
	for dim, i in box.size {
		p[i] = box.origin[i] + (box.radius if blend_sign(corner, i) < 0 else dim - box.radius)
	}
	return p
}

// Keep the full placement in a base box because the IR stores six scalars per feature.
blend_feature :: proc(doc: ^ir.Document, label: string, box: Box_Fillet_Solid, kind: ir.Feature_Kind) -> ir.Feature_Id {
	d, p := box.size, box.origin
	base := ir.document_add_feature(doc, label, .Box, {d[0], d[1], d[2], p[0], p[1], p[2]}, scope_id = ir.hash64_string("blend.base"))
	return ir.document_add_feature(doc, label, kind, {box.radius, 0, 0, 0, 0, 0}, []ir.Feature_Id{base})
}

blend_face :: proc(doc: ^ir.Document, s: ^Solid, surf: Surface, role: u16) {
	idx := u32(len(s.faces))
	id := ir.derive_entity_id(s.feature_id, role, 0, idx)
	append(&s.surfaces, surf)
	append(&s.faces, Face{id = id, role = role, surf_idx = idx, outward = true})
	ir.document_record_provenance(doc, s.feature_id, .Created, .Face, id, nil, role)
}

blend_edge :: proc(doc: ^ir.Document, s: ^Solid, i, j: int) {
	id := ir.derive_entity_id(s.feature_id, ir.ROLE_NONE, 2, u32(len(s.edges)))
	append(&s.edges, Edge{id = id, v0 = u32(i), v1 = u32(j)})
	ir.document_record_provenance(doc, s.feature_id, .Created, .Edge, id)
}

make_box_all_edges_fillet :: proc(
	doc: ^ir.Document, label: string, sx, sy, sz, radius: f64,
	origin := [3]f64{0, 0, 0}, allocator := context.allocator,
) -> (s: Solid, err: ir.Eval_Error) {
	box := Box_Fillet_Solid{origin, {sx, sy, sz}, radius}
	if !blend_box_valid(box) {
		return {}, {kind = .Param_Out_Of_Range, measured = radius, limit = min(sx, sy, sz)/2,
		            message = "Use finite box dimensions and a positive radius below half the smallest dimension"}
	}
	fid := blend_feature(doc, label, box, .Fillet)
	solid_init(&s, fid, allocator)
	s.bmin, s.bmax = origin, origin + box.size
	ir.document_record_provenance(doc, fid, .Created, .Body, s.body_id, nil, ir.ROLE_BODY)

	// 24 vertices, 48 edges and 26 faces with no per-feature heap growth.
	reserve(&s.vertices, 24)
	reserve(&s.edges, 48)
	reserve(&s.surfaces, 26)
	reserve(&s.faces, 26)
	centers: [8][3]f64
	signs: [8][3]f64
	for corner in 0 ..< 8 {
		centers[corner] = blend_center(box, corner)
		for axis in 0 ..< 3 {
			signs[corner][axis] = blend_sign(corner, axis)
		}
	}

	for corner in 0 ..< 8 {
		for axis in 0 ..< 3 {
			p := centers[corner]
			p[axis] += radius * signs[corner][axis]
			id := ir.derive_entity_id(fid, ir.ROLE_NONE, 1, u32(3*corner + axis))
			append(&s.vertices, Vertex{id = id, pos = p})
			ir.document_record_provenance(doc, fid, .Created, .Vertex, id)
		}
	}
	for axis in 0 ..< 3 {
		for side in 0 ..< 2 {
			corner := side << uint(axis)
			normal: [3]f64
			normal[axis] = signs[corner][axis]
			role := ir.ROLE_SIDE_WALL
			if axis == 2 {
				role = ir.ROLE_CAP_START if side == 0 else ir.ROLE_CAP_END
			}
			p := s.vertices[3*corner + axis].pos
			blend_face(doc, &s, {kind = .Plane, origin = p, z_dir = normal}, role)
		}
	}
	for axis in 0 ..< 3 {
		dir: [3]f64
		dir[axis] = 1
		a, b := (axis + 1)%3, (axis + 2)%3
		for lo in 0 ..< 8 {
			if signs[lo][axis] > 0 {
				continue
			}
			hi := lo | (1 << uint(axis))
			blend_face(doc, &s, {kind = .Cylinder, origin = centers[lo], z_dir = dir,
			                     radius = radius, height = box.size[axis] - 2*radius}, ir.ROLE_FILLET_BLEND)
			// Two generators and two circular ends per quarter cylinder.
			blend_edge(doc, &s, 3*lo + a, 3*hi + a)
			blend_edge(doc, &s, 3*lo + b, 3*hi + b)
			blend_edge(doc, &s, 3*lo + a, 3*lo + b)
			blend_edge(doc, &s, 3*hi + a, 3*hi + b)
		}
	}
	for corner in 0 ..< 8 {
		blend_face(doc, &s, {kind = .Sphere, origin = centers[corner],
		                     z_dir = {0, 0, 1}, radius = radius}, ir.ROLE_FILLET_BLEND)
	}
	return s, {}
}

box_all_edges_fillet_mass_props :: proc(
	sx, sy, sz, radius: f64, origin := [3]f64{0, 0, 0},
) -> Mass_Props {
	return blend_mass_props(Box_Fillet_Solid{origin, {sx, sy, sz}, radius}, true)
}

box_all_edges_chamfer_mass_props :: proc(
	sx, sy, sz, setback: f64, origin := [3]f64{0, 0, 0},
) -> Mass_Props {
	return blend_mass_props(Box_Fillet_Solid{origin, {sx, sy, sz}, setback}, false)
}

// Add six face slabs, twelve edge prisms and eight corner regions to the core.
// The corner terms follow from the local corner solid: a quarter ball of
// volume pi*r^3/6 (fillet) or the region under the three bevel planes
// u + v <= r with volume r^3/4 (chamfer).
blend_mass_props :: proc(box: Box_Fillet_Solid, circular: bool) -> Mass_Props {
	if !blend_box_valid(box) {
		return {}
	}
	sx, sy, sz, r := box.size[0], box.size[1], box.size[2], box.radius
	x, y, z := sx - 2*r, sy - 2*r, sz - 2*r
	planes := 2*(x*y + y*z + z*x)
	edges := 4*(x + y + z)
	mp := Mass_Props{
		centroid = box.origin + box.size*0.5, bmin = box.origin, bmax = box.origin + box.size,
		face_count = 26, edge_count = 48, vertex_count = 24, euler_chi = 2,
		volume_mm3 = x*y*z + planes*r, surface_area_mm2 = planes,
	}
	if circular {
		mp.volume_mm3 += math.PI*r*r*(edges/4 + 4*r/3)
		mp.surface_area_mm2 += math.PI*r*(edges/2 + 4*r)
	} else {
		// Eight corners of r^3/4 and three sqrt(2)/4*r^2 bevel triangles each.
		mp.volume_mm3 += r*r*(edges/2 + 2*r)
		mp.surface_area_mm2 += math.sqrt(2.0)*r*edges + 6*math.sqrt(2.0)*r*r
	}
	// Extreme but individually finite inputs can still overflow the products
	// above; report a zeroed result instead of an infinite volume.
	if !blend_finite(mp.volume_mm3) || !blend_finite(mp.surface_area_mm2) ||
	   !blend_vec_finite(mp.centroid) || !blend_vec_finite(mp.bmax) {
		return {}
	}
	return mp
}

box_all_edges_fillet_signed_distance :: proc(sx, sy, sz, radius: f64, origin, pt: [3]f64) -> f64 {
	box := Box_Fillet_Solid{origin, {sx, sy, sz}, radius}
	// An invalid radius has no offset surface, and folding the cube distance with
	// a negative or oversized radius inverts the sign; report "outside" instead.
	if !blend_box_valid(box) || !blend_vec_finite(pt) {
		return math.inf_f64(+1)
	}
	half := box.size * 0.5
	q, outside: [3]f64
	for h, i in half {
		q[i] = math.abs(pt[i] - box.origin[i] - h) - (h - radius)
		outside[i] = max(q[i], 0)
	}
	return math.sqrt(blend_dot(outside, outside)) + min(max(q[0], q[1], q[2]), 0) - radius
}

// Pack the triangular lattice x + y + z = n in rows of decreasing length.
// Must stay in sync with the lattice loops and BLEND_MAX_ARC_SEGS: with n
// capped, corner*stride + x*(2n + 3 - x)/2 + y cannot overflow u32.
blend_index :: proc(n, corner, x, y: int) -> u32 {
	return u32(corner*((n + 1)*(n + 2)/2) + x*(2*n + 3 - x)/2 + y)
}

blend_rim :: proc(n, corner, axis, step: int) -> u32 {
	coords: [3]int
	coords[(axis + 1)%3] = n - step
	coords[(axis + 2)%3] = step
	return blend_index(n, corner, coords[0], coords[1])
}

// The pole of a corner along one axis is the lattice point n steps along it.
blend_pole :: proc(n, corner, axis: int) -> u32 {
	x := n if axis == 0 else 0
	y := n if axis == 1 else 0
	return blend_index(n, corner, x, y)
}

blend_triangle :: proc(m: ^mesh.Tri_Mesh, a, b, c: u32, flip: bool) {
	i := 3*m.tri_count
	// Defensive bounds: a miscounted lattice drops the triangle, which the
	// watertightness check then rejects, instead of corrupting the buffers.
	if i + 2 >= len(m.idx) || int(max(a, b, c)) >= len(m.vx) {
		return
	}
	m.idx[i] = a
	m.idx[i + 1] = c if flip else b
	m.idx[i + 2] = b if flip else c
	m.tri_count += 1
}

blend_quad :: proc(m: ^mesh.Tri_Mesh, a, b, c, d: u32, flip: bool) {
	blend_triangle(m, a, b, c, flip)
	blend_triangle(m, a, c, d, flip)
}

box_all_edges_fillet_mesh :: proc(
	sx, sy, sz, radius: f64, origin := [3]f64{0, 0, 0}, arc_segs := 12, allocator := context.allocator,
) -> mesh.Tri_Mesh {
	box := Box_Fillet_Solid{origin, {sx, sy, sz}, radius}
	if !blend_box_valid(box) {
		return {}
	}
	n := clamp(arc_segs, 1, BLEND_MAX_ARC_SEGS)
	// One chord per quadrant is a flat bevel. Its three bevel planes meet at the
	// triple point center + (r/2)*sign, which lies off the chord plane through
	// the three poles, so a bevel corner needs one apex vertex and three
	// triangles instead of the single recessed pole triangle.
	bevel := n == 1
	corner_tris := 3 if bevel else n*n
	stride := (n + 1)*(n + 2)/2
	vc := 8*stride + (8 if bevel else 0)
	tc := 8*corner_tris + 24*n + 12
	// The clamp above already keeps these in range; assert it here so a drift
	// between the count formulas and the loops below fails fast instead of
	// wrapping a vertex index modulo 2^32.
	if vc <= 0 || tc <= 0 || u64(vc) > u64(0xFFFF_FFFF) {
		return {}
	}
	m := mesh.Tri_Mesh{
		vx = make([]f32, vc, allocator), vy = make([]f32, vc, allocator),
		vz = make([]f32, vc, allocator), idx = make([]u32, 3*tc, allocator),
		allocator = allocator,
	}
	// Sine coordinates space the three boundary arcs uniformly. Each strip
	// uses those same vertices, including the four poles of each flat face.
	sines := make([]f64, n + 1, allocator)
	defer delete(sines, allocator)
	for i in 0 ..= n {
		sines[i] = math.sin(math.PI*0.5*f64(i)/f64(n))
	}
	centers: [8][3]f64
	signs: [8][3]f64
	for corner in 0 ..< 8 {
		centers[corner] = blend_center(box, corner)
		for axis in 0 ..< 3 {
			signs[corner][axis] = blend_sign(corner, axis)
		}
	}
	for corner in 0 ..< 8 {
		center := centers[corner]
		sign := signs[corner]
		flip := sign[0]*sign[1]*sign[2] < 0
		for x in 0 ..= n {
			// Row x starts here; row x + 1 begins n + 1 - x entries later, so
			// both lattice indices come from arithmetic instead of blend_index.
			row := corner*stride + x*(2*n + 3 - x)/2
			for y in 0 ..= n - x {
				i := u32(row + y)
				v := [3]f64{sines[x], sines[y], sines[n - x - y]}
				// n >= 1 keeps at least one sine positive, so the radicand is
				// never zero; the guard is a cheap invariant check for the
				// division below.
				norm := math.sqrt(blend_dot(v, v))
				if !(norm > 0) {
					continue
				}
				p := center + sign*v*(radius/norm)
				m.vx[i], m.vy[i], m.vz[i] = f32(p[0]), f32(p[1]), f32(p[2])
				if bevel || x + y >= n {
					continue
				}
				j := u32(row + y + n + 1 - x)
				blend_triangle(&m, i, j, i + 1, flip)
				if x + y + 1 < n {
					blend_triangle(&m, j, j + 1, i + 1, flip)
				}
			}
		}
		if bevel {
			// All three bevel planes pass through the apex: the local planes are
			// (r - u) + (r - v) = r, so u = v = w = r/2 measured from center.
			apex := u32(8*stride + corner)
			p := center + sign*(radius*0.5)
			m.vx[apex], m.vy[apex], m.vz[apex] = f32(p[0]), f32(p[1]), f32(p[2])
			for pair in 0 ..< 3 {
				blend_triangle(&m, apex, blend_pole(n, corner, pair),
				               blend_pole(n, corner, (pair + 1)%3), flip)
			}
		}
	}
	for axis in 0 ..< 3 {
		a, b := (axis + 1)%3, (axis + 2)%3
		for lo in 0 ..< 8 {
			if signs[lo][axis] > 0 {
				continue
			}
			hi := lo | (1 << uint(axis))
			flip := signs[lo][a]*signs[lo][b] < 0
			for i in 0 ..< n {
				blend_quad(&m, blend_rim(n, lo, axis, i), blend_rim(n, lo, axis, i + 1),
				           blend_rim(n, hi, axis, i + 1), blend_rim(n, hi, axis, i), flip)
			}
		}
		for side in 0 ..< 2 {
			c := side << uint(axis)
			ca, cb := c | (1 << uint(a)), c | (1 << uint(b))
			// The last point on rim a lies on the pole for this axis.
			blend_quad(&m, blend_rim(n, c, a, n), blend_rim(n, ca, a, n),
			           blend_rim(n, ca | cb, a, n), blend_rim(n, cb, a, n), side == 0)
		}
	}
	mesh.mesh_compute_derived(&m)
	// Keep the quantized weld keys in i32 range: at least sub-radius resolution,
	// but never so fine that f64(coord) * quant_inv overflows i32.
	max_abs := f64(0)
	for i in 0 ..< 3 {
		max_abs = max(max_abs, max(math.abs(origin[i]), math.abs(origin[i] + box.size[i])))
	}
	quant_inv := min(1.0e9 / max(max_abs, 1e-30), max(1000.0, 8.0 / max(radius, 1e-30)))
	if !blend_finite(quant_inv) || !(quant_inv > 0) {
		quant_inv = 1000.0
	}
	if !mesh.mesh_check_watertight(&m, quant_inv) || !profile_mesh_valid(&m) {
		mesh.mesh_destroy(&m)
		return {}
	}
	return m
}

make_box_all_edges_chamfer_mesh :: proc(
	doc: ^ir.Document, label: string, sx, sy, sz, setback: f64,
	origin := [3]f64{0, 0, 0}, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err: ir.Eval_Error) {
	box := Box_Fillet_Solid{origin, {sx, sy, sz}, setback}
	if !blend_box_valid(box) {
		return {}, {kind = .Param_Out_Of_Range, measured = setback, limit = min(sx, sy, sz)/2,
		            message = "Use finite box dimensions and a positive setback below half the smallest dimension"}
	}
	// One chord per quadrant gives a bevel strip; each corner closes with the
	// three triangles between its apex triple point and the axis poles.
	m = box_all_edges_fillet_mesh(sx, sy, sz, setback, origin, 1, allocator)
	if !profile_mesh_valid(&m) {
		mesh.mesh_destroy(&m)
		return {}, {kind = .Topology_Invalid, message = "Increase chamfer clearance or move the box closer to the origin"}
	}
	fid := blend_feature(doc, label, box, .Chamfer)
	body := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
	ir.document_record_provenance(doc, fid, .Created, .Body, body, nil, ir.ROLE_BODY)
	// Six box faces stay planar; the twelve edge bevels and eight corner patches
	// replace the fillet surfaces.
	SIDE_FACES :: 6
	BEVEL_FACES :: 20
	for i in 0 ..< SIDE_FACES + BEVEL_FACES {
		role := ir.ROLE_SIDE_WALL if i < SIDE_FACES else ir.ROLE_CHAMFER_FACE
		id := ir.derive_entity_id(fid, role, 0, u32(i))
		ir.document_record_provenance(doc, fid, .Created, .Face, id, nil, role)
	}
	return m, {}
}
