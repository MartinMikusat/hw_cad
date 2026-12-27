// Closed-form, SDF and guard parity checks for the rational blend builders in
// blend.odin and fillet_rail.odin.
// Every oracle below is re-derived from geometry (Steiner/Minkowski formula for
// the rolling-ball fillet, wedge/corner decomposition for the 45-degree chamfer,
// Pappus for the revolved ring) so the tests never restate the implementation.
package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// --- Closed-form oracles -----------------------------------------------------

// Relative difference used by every parity check (both operands are positive).
fbp_rel :: proc(got, want: f64) -> f64 {
	return math.abs(got - want)/math.abs(want)
}

// A box filleted on all twelve edges is the Minkowski sum of the inset box
// (x, y, z) = (w - 2r, d - 2r, h - 2r) with a ball of radius r. Steiner's
// formula V(K + rB) = V + S*r + pi*(sum of edge lengths)/2*r^2 + 4/3*pi*r^3
// then gives the volume directly.
fbp_fillet_volume :: proc(w, d, h, r: f64) -> f64 {
	x, y, z := w - 2*r, d - 2*r, h - 2*r
	return x*y*z + 2*r*(x*y + y*z + z*x) + math.PI*r*r*(x + y + z) + (4.0/3.0)*math.PI*r*r*r
}

// Surface area of the same Minkowski sum: the six inset faces, the twelve
// quarter cylinders of radius r along the inset edges, and the eight spherical
// octants.
fbp_fillet_area :: proc(w, d, h, r: f64) -> f64 {
	x, y, z := w - 2*r, d - 2*r, h - 2*r
	return 2*(x*y + y*z + z*x) + 2*math.PI*r*(x + y + z) + 4*math.PI*r*r
}

// All twelve edges beveled at 45 degrees with setback c: the raw box minus the
// twelve edge wedges and eight corner pieces, expanded in w, d, h. Equivalent to
// x*y*z + 2c(xy + yz + zx) + 2c^2(x + y + z) + 2c^3 for the inset box, but
// written without the inset so it stays an independent oracle.
fbp_chamfer_volume :: proc(w, d, h, c: f64) -> f64 {
	return w*d*h - 2*c*c*(w + d + h) + 6*c*c*c
}

// Concave ring: bottom annulus, quarter-torus arc and inner cylinder wall.
// The arc term is Pappus applied to the quarter circle of radius c centered at
// (r_cyl + c, c): the revolved radius is (r_cyl + c) - c*sin(theta).
fbp_concave_ring_area :: proc(r_cyl, c: f64) -> f64 {
	mean := r_cyl + c/2
	annulus := mean*c
	arc := c*((r_cyl + c)*math.PI/2 - c)
	inner := r_cyl*c
	return 2*math.PI*(annulus + arc + inner)
}

// 45-degree ring: bottom annulus, conical bevel band of slant length c*sqrt(2)
// at mean radius r_cyl + c/2, and the inner cylinder wall.
fbp_chamfer_ring_area :: proc(r_cyl, c: f64) -> f64 {
	mean := r_cyl + c/2
	annulus := mean*c
	bevel := mean*c*math.sqrt(f64(2))
	inner := r_cyl*c
	return 2*math.PI*(annulus + bevel + inner)
}

// --- All-edge fillet ---------------------------------------------------------

// Owns every defer so the calling @(test) can assert the tracking allocator
// only after this proc has returned.
fbp_check_fillet_case :: proc(t: ^testing.T, alloc: mem.Allocator, w, d, h, r: f64, origin: [3]f64) {
	doc: ir.Document
	ir.document_init(&doc, "fbp all-edges fillet", allocator = alloc)
	defer ir.document_destroy(&doc)

	s, err := make_box_all_edges_fillet(&doc, "fbp all-edges fillet", w, d, h, r, origin, allocator = alloc)
	defer solid_destroy(&s)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect_value(t, len(s.vertices), 24)
	testing.expect_value(t, len(s.edges), 48)
	testing.expect_value(t, len(s.faces), 26)
	testing.expect_value(t, len(s.vertices) - len(s.edges) + len(s.faces), 2)
	testing.expect_value(t, len(doc.features), 2)
	testing.expect_value(t, len(doc.provenance), 1 + 24 + 48 + 26)

	bmin := origin
	bmax := origin + [3]f64{w, d, h}
	testing.expect_value(t, s.bmin, bmin)
	testing.expect_value(t, s.bmax, bmax)

	kinds: [Surface_Kind]int
	for face in s.faces {
		testing.expect(t, face.outward)
		kinds[s.surfaces[face.surf_idx].kind] += 1
	}
	testing.expect_value(t, kinds[.Plane], 6)
	testing.expect_value(t, kinds[.Cylinder], 12)
	testing.expect_value(t, kinds[.Sphere], 8)

	// Independent analytic oracle.
	raw_vol := w*d*h
	want_vol := fbp_fillet_volume(w, d, h, r)
	want_area := fbp_fillet_area(w, d, h, r)
	testing.expect(t, raw_vol - want_vol > 0, "analytic fillet volume must sit below the raw box")

	mp := box_all_edges_fillet_mass_props(w, d, h, r, origin)
	testing.expect(t, raw_vol - mp.volume_mm3 > 0, "filleted solid must be smaller than the raw box")
	testing.expect(t, fbp_rel(mp.volume_mm3, want_vol) < 1e-12, "analytic volume vs Steiner formula")
	testing.expect(t, fbp_rel(mp.surface_area_mm2, want_area) < 1e-12, "analytic area vs Minkowski area")
	testing.expect_value(t, mp.face_count, 26)
	testing.expect_value(t, mp.edge_count, 48)
	testing.expect_value(t, mp.vertex_count, 24)
	testing.expect_value(t, mp.euler_chi, 2)
	testing.expect_value(t, mp.bmin, bmin)
	testing.expect_value(t, mp.bmax, bmax)
	for coord, i in mp.centroid {
		testing.expect(t, math.abs(coord - 0.5*(origin[i] + bmax[i])) < 1e-9)
	}

	// Tessellated body: closed, inside the raw box, and within 1% of the
	// closed form in both volume and area.
	m := box_all_edges_fillet_mesh(w, d, h, r, origin, 16, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, mesh.mesh_check_watertight(&m), "fillet mesh must be watertight")
	testing.expect(t, m.watertight)
	testing.expect(t, m.volume_mm3 > 0)
	testing.expect(t, raw_vol - m.volume_mm3 > 0, "fillet mesh must be smaller than the raw box")
	testing.expect(t, fbp_rel(m.volume_mm3, want_vol) < 0.01, "mesh volume within 1% of the closed form")
	testing.expect(t, fbp_rel(m.surface_area_mm2, want_area) < 0.01, "mesh area within 1% of the closed form")
	for i in 0 ..< 3 {
		testing.expect(t, math.abs(f64(m.bounds_min[i]) - bmin[i]) < 1e-6, "mesh bbox min matches the box")
		testing.expect(t, math.abs(f64(m.bounds_max[i]) - bmax[i]) < 1e-6, "mesh bbox max matches the box")
	}
}

@(test)
test_blend_box_all_edges_fillet_scaling :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	// Two sizes and two radii: the analytic identity must hold at both scales,
	// and the origin shift must not disturb the bounding box.
	fbp_check_fillet_case(t, alloc, 20, 16, 12, 2, [3]f64{})
	fbp_check_fillet_case(t, alloc, 30, 20, 10, 1.5, [3]f64{-5, 3, 7})

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// --- All-edge chamfer --------------------------------------------------------

fbp_check_chamfer_case :: proc(
	t: ^testing.T, alloc: mem.Allocator, w, d, h, setback: f64, origin: [3]f64,
) {
	doc: ir.Document
	ir.document_init(&doc, "fbp all-edges chamfer", allocator = alloc)
	defer ir.document_destroy(&doc)

	m, err := make_box_all_edges_chamfer_mesh(&doc, "fbp all-edges chamfer", w, d, h, setback, origin, allocator = alloc)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, mesh.mesh_check_watertight(&m), "chamfer mesh must be watertight")
	testing.expect(t, m.watertight)
	// One chord per quadrant: 3 axis poles plus one triple point per corner,
	// 3 bevel strips and 3 flat face patches: 8*3 + 12*2 + 6*2 = 60 triangles.
	testing.expect_value(t, len(m.vx), 32)
	testing.expect_value(t, m.tri_count, 60)

	bmin := origin
	bmax := origin + [3]f64{w, d, h}
	for i in 0 ..< 3 {
		testing.expect(t, math.abs(f64(m.bounds_min[i]) - bmin[i]) < 1e-6, "chamfer bbox min matches the box")
		testing.expect(t, math.abs(f64(m.bounds_max[i]) - bmax[i]) < 1e-6, "chamfer bbox max matches the box")
	}

	// Exact closed form: box minus 12 edge wedges minus 8 corner pieces.
	raw_vol := w*d*h
	want_vol := fbp_chamfer_volume(w, d, h, setback)
	testing.expect(t, raw_vol - want_vol > 0)
	testing.expect(t, fbp_rel(m.volume_mm3, want_vol) < 1e-3, "chamfer mesh volume within 0.1% of the closed form")

	mp := box_all_edges_chamfer_mass_props(w, d, h, setback, origin)
	testing.expect(t, fbp_rel(mp.volume_mm3, want_vol) < 1e-12, "analytic chamfer volume vs closed form")
	testing.expect(t, raw_vol - mp.volume_mm3 > 0)
	testing.expect_value(t, mp.bmin, bmin)
	testing.expect_value(t, mp.bmax, bmax)
	testing.expect_value(t, mp.euler_chi, 2)
	testing.expect_value(t, len(doc.features), 2)
}

@(test)
test_blend_box_all_edges_chamfer_exact_volume :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	fbp_check_chamfer_case(t, alloc, 20, 16, 12, 2, [3]f64{})
	fbp_check_chamfer_case(t, alloc, 30, 20, 10, 1.5, [3]f64{2, -6, 4})

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// --- Signed distance ---------------------------------------------------------

// The fillet SDF is the exact distance for the Minkowski sum of the inset box
// with a ball, so the centre is -min(half), every flat face, fillet edge and
// spherical corner patch is exactly on the surface, and everything outside is
// positive.
fbp_check_sdf_case :: proc(t: ^testing.T, w, d, h, r: f64, origin: [3]f64) {
	size := [3]f64{w, d, h}
	half := size*0.5
	min_half := min(half[0], half[1], half[2])
	center := origin + half

	at_center := box_all_edges_fillet_signed_distance(w, d, h, r, origin, center)
	testing.expect(t, at_center < 0, "centre must be strictly inside")
	testing.expect(t, math.abs(at_center + min_half) < 1e-12, "centre depth equals the smallest half dimension")

	// Mid-point of each of the six flat faces.
	for axis in 0 ..< 3 {
		for side in 0 ..< 2 {
			p := center
			p[axis] = origin[axis] + (size[axis] if side == 1 else 0.0)
			sd := box_all_edges_fillet_signed_distance(w, d, h, r, origin, p)
			testing.expect(t, math.abs(sd) < 1e-9, "flat face midpoint lies on the surface")
		}
	}

	// Mid-point of each of the twelve fillet edge arcs, at 45 degrees between
	// the two adjacent faces.
	edge_diag := r/math.sqrt(f64(2))
	for axis in 0 ..< 3 {
		a, b := (axis + 1)%3, (axis + 2)%3
		for sa in 0 ..< 2 {
			for sb in 0 ..< 2 {
				p := center
				p[axis] = origin[axis] + half[axis]
				lo_a, hi_a := origin[a] + r - edge_diag, origin[a] + size[a] - r + edge_diag
				lo_b, hi_b := origin[b] + r - edge_diag, origin[b] + size[b] - r + edge_diag
				p[a] = hi_a if sa == 1 else lo_a
				p[b] = hi_b if sb == 1 else lo_b
				sd := box_all_edges_fillet_signed_distance(w, d, h, r, origin, p)
				testing.expect(t, math.abs(sd) < 1e-9, "fillet edge midpoint lies on the surface")
			}
		}
	}

	// Mid-point of each of the eight spherical corner patches, along the body
	// diagonal at r/sqrt(3) from the inset corner centre.
	corner_diag := r/math.sqrt(f64(3))
	for corner in 0 ..< 8 {
		p := center
		for axis in 0 ..< 3 {
			lo := origin[axis] + r - corner_diag
			hi := origin[axis] + size[axis] - r + corner_diag
			p[axis] = hi if blend_sign(corner, axis) > 0 else lo
		}
		sd := box_all_edges_fillet_signed_distance(w, d, h, r, origin, p)
		testing.expect(t, math.abs(sd) < 1e-9, "spherical corner midpoint lies on the surface")
	}

	// Exterior probes: one face-normal step outward is exactly 1 away, and a
	// diagonal step off a corner is farther than that.
	for axis in 0 ..< 3 {
		for side in 0 ..< 2 {
			p := center
			lo := origin[axis] - 1.0
			hi := origin[axis] + size[axis] + 1.0
			p[axis] = hi if side == 1 else lo
			sd := box_all_edges_fillet_signed_distance(w, d, h, r, origin, p)
			testing.expect(t, sd > 0, "face exterior must be outside")
			testing.expect(t, math.abs(sd - 1) < 1e-12, "one millimetre off a flat face is exactly 1 away")
		}
	}
	outside_corner := origin + size + [3]f64{1, 1, 1}
	corner_sd := box_all_edges_fillet_signed_distance(w, d, h, r, origin, outside_corner)
	testing.expect(t, corner_sd > 1, "diagonal corner exterior is farther than one millimetre")
	testing.expect(t, math.abs(corner_sd - (math.sqrt(f64(3))*(1 + r) - r)) < 1e-12)
}

@(test)
test_blend_fillet_sdf_signs :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	fbp_check_sdf_case(t, 20, 16, 12, 2, [3]f64{})
	fbp_check_sdf_case(t, 30, 20, 10, 1.5, [3]f64{3, -4, 1})
	// A cube keeps the three fillet radii equal so the corner probes are symmetric.
	fbp_check_sdf_case(t, 8, 8, 8, 1, [3]f64{-2, -2, -2})

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// --- Guards ------------------------------------------------------------------

@(test)
test_blend_invalid_radius_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	{
		doc: ir.Document
		ir.document_init(&doc, "fbp guards", allocator = alloc)
		defer ir.document_destroy(&doc)

		zero := f64(0)
		nan := zero/zero
		inf := math.inf_f64(+1)
		empty_props := Mass_Props{}

		// Radius <= 0, NaN, Inf, and radius >= half the smallest dimension.
		for radius in ([9]f64{0, -0.5, -1, nan, inf, -inf, 6, 8, 1e9}) {
			s, err := make_box_all_edges_fillet(&doc, "fbp bad fillet", 20, 16, 12, radius, allocator = alloc)
			testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
			testing.expect_value(t, len(s.vertices), 0)
			solid_destroy(&s)

			m, mesh_err := make_box_all_edges_chamfer_mesh(&doc, "fbp bad chamfer", 20, 16, 12, radius, allocator = alloc)
			testing.expect_value(t, mesh_err.kind, ir.Error_Kind.Param_Out_Of_Range)
			testing.expect_value(t, len(m.idx), 0)
			mesh.mesh_destroy(&m)

			testing.expect_value(t, box_all_edges_fillet_mass_props(20, 16, 12, radius), empty_props)
			testing.expect_value(t, box_all_edges_chamfer_mass_props(20, 16, 12, radius), empty_props)
			bad_mesh := box_all_edges_fillet_mesh(20, 16, 12, radius, allocator = alloc)
			testing.expect_value(t, len(bad_mesh.vx), 0)
			mesh.mesh_destroy(&bad_mesh)

			// No blend surface exists for an invalid radius, so the distance
			// field reports "outside" instead of folding the sign.
			sd := box_all_edges_fillet_signed_distance(20, 16, 12, radius, [3]f64{}, [3]f64{10, 8, 6})
			testing.expect_value(t, sd, inf)
		}

		// Degenerate, non-finite and origin-swallowing dimensions.
		for dim in ([5]f64{0, -1, nan, inf, 1e-300}) {
			s, err := make_box_all_edges_fillet(&doc, "fbp bad dim", dim, 16, 12, 1, allocator = alloc)
			testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
			testing.expect_value(t, len(s.vertices), 0)
			solid_destroy(&s)
			testing.expect_value(t, box_all_edges_fillet_mass_props(dim, 16, 12, 1), empty_props)
		}
		// A radius that leaves no flat core (2r >= dim) is rejected on every axis.
		for tight in 0 ..< 3 {
			dims := [3]f64{20, 16, 12}
			dims[tight] = 4
			s, err := make_box_all_edges_fillet(&doc, "fbp tight core", dims[0], dims[1], dims[2], 2, allocator = alloc)
			testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
			solid_destroy(&s)
		}

		// Non-finite origins cannot be placed in an f32 display mesh.
		for bad in ([3][3]f64{{nan, 0, 0}, {0, inf, 0}, {0, 0, -inf}}) {
			s, err := make_box_all_edges_fillet(&doc, "fbp bad origin", 20, 16, 12, 1, bad, allocator = alloc)
			testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
			solid_destroy(&s)
			m, mesh_err := make_box_all_edges_chamfer_mesh(&doc, "fbp bad origin", 20, 16, 12, 1, bad, allocator = alloc)
			testing.expect_value(t, mesh_err.kind, ir.Error_Kind.Param_Out_Of_Range)
			mesh.mesh_destroy(&m)
		}

		// Rejected calls must leave the document pristine.
		testing.expect_value(t, len(doc.features), 0)
		testing.expect_value(t, len(doc.feature_deps), 0)
		testing.expect_value(t, len(doc.provenance), 0)
		testing.expect_value(t, len(doc.prov_in_ids), 0)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// --- Revolved blend rails ----------------------------------------------------

@(test)
test_blend_fillet_rail_surface_and_segments :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	{
		doc: ir.Document
		ir.document_init(&doc, "fbp rails", allocator = alloc)
		defer ir.document_destroy(&doc)

		r_cyl, c := f64(12), f64(2)
		// A looser chordal tolerance can only reduce the rail count.
		prev := fillet_rail_arc_steps(r_cyl + c, 1e-3)
		testing.expect(t, prev >= FILLET_RAIL_NU_MIN)
		testing.expect(t, prev <= FILLET_RAIL_NU_MAX)
		for chordal in ([3]f64{0.01, 0.1, 0.5}) {
			steps := fillet_rail_arc_steps(r_cyl + c, chordal)
			testing.expect(t, steps > 0 && steps <= prev, "rail count shrinks with the chordal tolerance")
			prev = steps
		}
		zero := f64(0)
		nan := zero/zero
		for chordal in ([4]f64{0, -1, nan, math.inf_f64(+1)}) {
			testing.expect_value(t, fillet_rail_arc_steps(r_cyl, chordal), 0)
		}
		// An unrepresentable sagitta saturates the segment window.
		testing.expect_value(t, fillet_rail_arc_steps(r_cyl, 1e-300), FILLET_RAIL_NU_MAX)

		// Explicit requests are clamped into the documented window.
		nu, nv := fillet_rail_segments(r_cyl + c, c, 0.01, 1, 1, true)
		testing.expect_value(t, nu, FILLET_RAIL_NU_MIN)
		testing.expect_value(t, nv, FILLET_RAIL_NV_MIN)
		nu, nv = fillet_rail_segments(r_cyl + c, c, 0.01, 1_000_000, 1_000_000, true)
		testing.expect_value(t, nu, FILLET_RAIL_NU_MAX)
		testing.expect_value(t, nv, FILLET_RAIL_NV_MAX)
		// A 45-degree bevel has one rail pair, so nv keeps the fallback count.
		_, flat_nv := fillet_rail_segments(r_cyl + c, c, 0.01, 64, 1_000, false)
		testing.expect_value(t, flat_nv, FILLET_RAIL_NV_FALLBACK)

		// Pappus-derived surface areas, independent of the implementation.
		concave, concave_ok := cyl_plane_fillet_analytic_props(r_cyl, c, .Fillet_Concave)
		testing.expect(t, concave_ok)
		testing.expect_value(t, concave.outer_radius_mm, r_cyl + c)
		testing.expect(t, fbp_rel(concave.surface_area_mm2, fbp_concave_ring_area(r_cyl, c)) < 1e-12)
		bevel, bevel_ok := cyl_plane_fillet_analytic_props(r_cyl, c, .Chamfer_45)
		testing.expect(t, bevel_ok)
		testing.expect(t, fbp_rel(bevel.surface_area_mm2, fbp_chamfer_ring_area(r_cyl, c)) < 1e-12)
		_, bad_props := cyl_plane_fillet_analytic_props(0, c, .Fillet_Concave)
		testing.expect(t, !bad_props, "a zero cylinder radius has no ring")

		for profile in ([2]Blend_Profile{.Fillet_Concave, .Chamfer_45}) {
			m, fid, err := make_cyl_plane_fillet_ring_mesh(&doc, "fbp ring", r_cyl, c, profile, [3]f64{3, -4, 1}, 64, 16, alloc)
			testing.expect(t, err.kind == .None && fid != 0)
			testing.expect(t, mesh.mesh_check_watertight(&m), "ring mesh must be watertight")
			want, want_ok := cyl_plane_fillet_analytic_props(r_cyl, c, profile)
			testing.expect(t, want_ok)
			testing.expect(t, fbp_rel(m.volume_mm3, want.volume_mm3) < 0.005, "ring volume within 0.5% of the rolling-ball volume")
			testing.expect(t, fbp_rel(m.surface_area_mm2, want.surface_area_mm2) < 0.01, "ring area within 1% of the analytic area")
			mesh.mesh_destroy(&m)
		}
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
