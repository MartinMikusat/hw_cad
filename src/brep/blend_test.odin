// Rational quadratic circular-arc blend concept from NVIDIA-Omniverse/usd-brep
// source/SMLib/src/SmBlendSurface.cpp (v2.0.0, f5aa90d)
// SPDX-License-Identifier: Apache-2.0
package brep

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:nurbs"

// Values from references/corpus/arris/tests/fixtures/blend/box-all-edges-fillet/expected.json.
// Keep the oracle independent of the gitignored corpus at test time.
@(test)
test_blend_arris_box_all_edges_fillet :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "arris")
	defer ir.document_destroy(&doc)
	s, err := make_box_all_edges_fillet(&doc, "box-all-edges-fillet", 2, 2, 2, 0.2)
	defer solid_destroy(&s)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect_value(t, len(s.vertices), 24)
	testing.expect_value(t, len(s.edges), 48)
	testing.expect_value(t, len(s.faces), 26)
	testing.expect_value(t, len(s.vertices) - len(s.edges) + len(s.faces), 2)
	testing.expect_value(t, len(doc.provenance), 1 + 24 + 48 + 26)
	counts: [Surface_Kind]int
	for face in s.faces {
		testing.expect(t, face.outward)
		counts[s.surfaces[face.surf_idx].kind] += 1
	}
	testing.expect_value(t, counts[.Plane], 6)
	testing.expect_value(t, counts[.Cylinder], 12)
	testing.expect_value(t, counts[.Sphere], 8)
	valence: [24]int
	for edge in s.edges {
		testing.expect(t, edge.v0 != edge.v1)
		valence[edge.v0] += 1
		valence[edge.v1] += 1
	}
	for degree in valence {
		testing.expect_value(t, degree, 4)
	}

	mp := box_all_edges_fillet_mass_props(2, 2, 2, 0.2)
	testing.expect(t, math.abs(mp.volume_mm3 - 7.80469611112753) < 1e-12)
	testing.expect(t, math.abs(mp.surface_area_mm2 - 21.89451271946677) < 1e-12)
	for v in mp.centroid {
		testing.expect(t, math.abs(v - 1) < 1e-12)
	}

	Probe :: struct {
		label: string,
		point: [3]f64,
		class: enum {Inside, Outside, On},
	}
	probes := [8]Probe{
		{"inside", {1, 1, 1}, .Inside},
		{"corner_gone", {1.95, 1.95, 1.95}, .Outside},
		{"origin_corner_gone", {0.05, 0.05, 0.05}, .Outside},
		{"edge_gone", {1.99, 1.99, 1}, .Outside},
		{"on_sphere", {1.9154700538379252, 1.9154700538379252, 1.9154700538379252}, .On},
		{"on_origin_sphere", {0.08452994616207485, 0.08452994616207485, 0.08452994616207485}, .On},
		{"on_vertical_blend", {1.9414213562373095, 1.9414213562373095, 1}, .On},
		{"on_face", {2, 1, 1}, .On},
	}
	for probe in probes {
		d := box_all_edges_fillet_signed_distance(2, 2, 2, 0.2, {}, probe.point)
		switch probe.class {
		case .Inside:
			testing.expect(t, d < -1e-6, probe.label)
		case .Outside:
			testing.expect(t, d > 1e-6, probe.label)
		case .On:
			testing.expect(t, math.abs(d) < 1e-12, probe.label)
		}
	}

	m := box_all_edges_fillet_mesh(2, 2, 2, 0.2)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, mesh.mesh_check_watertight(&m))
	testing.expect(t, m.volume_mm3 > 0)
	testing.expect(t, math.abs(m.volume_mm3/mp.volume_mm3 - 1) < 0.005)
	for i in 0 ..< m.tri_count {
		dot := (m.cx[i] - 1)*m.nx[i] + (m.cy[i] - 1)*m.ny[i] + (m.cz[i] - 1)*m.nz[i]
		testing.expect(t, dot > 0)
	}
}

@(test)
test_blend_rational_fillet_tangency :: proc(t: ^testing.T) {
	// A 60-degree sweep tests the general offset construction.
	a := [3]f64{1, 0, 0}
	b := [3]f64{0.5, math.sqrt(3.0)/2, 0}
	s, err := make_fillet_surface_between_planes({2, 3, 4}, {0, 0, 2}, a, b, 0.5, 3)
	defer nurbs.surface_destroy(&s)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect_value(t, s.deg_u, 2)
	testing.expect_value(t, s.deg_v, 1)
	testing.expect_value(t, s.nu, 3)
	testing.expect_value(t, s.nv, 2)
	for w, i in s.weights {
		expected := math.sqrt(3.0)/2 if i/2 == 1 else 1.0
		testing.expect(t, math.abs(w - expected) < 1e-12)
	}
	for i in 0 ..= 32 {
		for j in 0 ..= 4 {
			v := f64(j)/4
			p, status := nurbs.surface_eval_sample(&s, f64(i)/32, v)
			testing.expect_value(t, status, nurbs.Basis_Error.None)
			x, y := p.pos[0] - 1.5, p.pos[1] - (3 - 0.5/math.sqrt(3.0))
			testing.expect(t, math.abs(math.sqrt(x*x + y*y) - 0.5) < 1e-12)
			testing.expect(t, math.abs(p.pos[2] - (4 + 3*v)) < 1e-12)
			if i == 0 || i == 32 {
				normal := a if i == 0 else b
				testing.expect(t, math.abs(blend_dot(normal, p.pos - [3]f64{2, 3, 4})) < 1e-12)
				testing.expect(t, math.abs(blend_dot(normal, p.du)) < 1e-12)
				testing.expect(t, p.has_norm && math.abs(blend_dot(normal, p.normal) - 1) < 1e-12)
			}
		}
	}
}

@(test)
test_blend_chamfer :: proc(t: ^testing.T) {
	s, err := make_chamfer_surface_between_planes({}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, 2, 3, 4)
	defer nurbs.surface_destroy(&s)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect_value(t, s.deg_u, 1)
	testing.expect_value(t, s.deg_v, 1)
	p, status := nurbs.surface_eval_sample(&s, 0.25, 0.5)
	testing.expect_value(t, status, nurbs.Basis_Error.None)
	testing.expect(t, p.pos == [3]f64{-0.75, -1.5, 2})

	doc: ir.Document
	ir.document_init(&doc, "bevel")
	defer ir.document_destroy(&doc)
	origin, size, setback := [3]f64{-2, 1, 3}, [3]f64{2, 3, 4}, 0.25
	m, mesh_err := make_box_all_edges_chamfer_mesh(&doc, "chamfer", size[0], size[1], size[2], setback, origin)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, mesh_err.kind, ir.Error_Kind.None)
	// Three axis poles per corner plus one triple point, three bevel strips and
	// three corner triangles: 8*(3 + 3) + 12*2 + 6*2 = 60 triangles.
	testing.expect_value(t, len(m.vx), 32)
	testing.expect_value(t, m.tri_count, 60)
	testing.expect(t, mesh.mesh_check_watertight(&m))

	// Independent analytic chamfer solid: core, six slabs, twelve quarter
	// prisms of cross-section setback^2/2 and eight corner regions of
	// setback^3/4 bounded by the three bevel planes.
	x, y, z, r := size[0] - 2*setback, size[1] - 2*setback, size[2] - 2*setback, setback
	want_volume := x*y*z + 2*r*(x*y + y*z + z*x) + 2*r*r*(x + y + z) + 2*r*r*r
	want_area := 2*(x*y + y*z + z*x) + math.sqrt(2.0)*r*4*(x + y + z) + 6*math.sqrt(2.0)*r*r
	mp := box_all_edges_chamfer_mass_props(size[0], size[1], size[2], setback, origin)
	testing.expect(t, math.abs(mp.volume_mm3 - want_volume) < 1e-12)
	testing.expect(t, math.abs(mp.surface_area_mm2 - want_area) < 1e-12)
	testing.expect(t, math.abs(want_volume - 22.96875) < 1e-12)
	for v, i in mp.centroid {
		testing.expect(t, math.abs(v - (origin[i] + size[i]/2)) < 1e-12)
		testing.expect(t, mp.bmin[i] == origin[i] && mp.bmax[i] == origin[i] + size[i])
	}
	testing.expect(t, math.abs(m.volume_mm3 - mp.volume_mm3) < 1e-12)
	testing.expect(t, math.abs(m.surface_area_mm2 - mp.surface_area_mm2) < 1e-12)

	// The bevel planes of a corner are d_a + d_b = r from the outer box corner,
	// so their triple point lies exactly r/2 inside every adjacent face and each
	// of the twelve half-spaces is touched with zero signed error.
	box := Box_Fillet_Solid{origin, size, setback}
	for corner in 0 ..< 8 {
		sign := [3]f64{blend_sign(corner, 0), blend_sign(corner, 1), blend_sign(corner, 2)}
		apex := blend_center(box, corner) + sign*(setback*0.5)
		depth: [3]f64
		for axis in 0 ..< 3 {
			face := origin[axis] + (size[axis] if sign[axis] > 0 else 0.0)
			depth[axis] = sign[axis]*(face - apex[axis])
			testing.expect(t, math.abs(depth[axis] - setback/2) < 1e-12)
		}
		for pair in 0 ..< 3 {
			testing.expect(t, math.abs(depth[pair] + depth[(pair + 1)%3] - setback) < 1e-12)
		}
		found := false
		for i in 0 ..< len(m.vx) {
			if math.abs(f64(m.vx[i]) - apex[0]) < 1e-6 && math.abs(f64(m.vy[i]) - apex[1]) < 1e-6 &&
			   math.abs(f64(m.vz[i]) - apex[2]) < 1e-6 {
				found = true
				break
			}
		}
		testing.expect(t, found, "chamfer corner triple point must be a mesh vertex")
	}

	// A circular blend has one radius, so an asymmetric pair must be rejected.
	circular, circular_err := blend_patch({}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, 1, 2, 4, true, context.allocator)
	nurbs.surface_destroy(&circular)
	testing.expect_value(t, circular_err.kind, ir.Error_Kind.Param_Out_Of_Range)
	testing.expect_value(t, circular_err.measured, 1.0)
	testing.expect_value(t, circular_err.limit, 2.0)
	asymmetric, asymmetric_err := blend_patch({}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, 1, 2, 4, false, context.allocator)
	nurbs.surface_destroy(&asymmetric)
	testing.expect_value(t, asymmetric_err.kind, ir.Error_Kind.None)
}

@(test)
test_blend_invalid_parameters :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "invalid")
	defer ir.document_destroy(&doc)
	for r in ([4]f64{-1, 0, 1, 1.5}) {
		s, err := make_box_all_edges_fillet(&doc, "bad", 3, 2, 4, r)
		solid_destroy(&s)
		testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
	}
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.feature_deps), 0)
	testing.expect_value(t, len(doc.provenance), 0)
	testing.expect_value(t, len(doc.prov_in_ids), 0)
	a := [3]f64{1, 0, 0}
	z := [3]f64{0, 0, 1}
	for b in ([2][3]f64{a, -a}) {
		s, err := make_fillet_surface_between_planes({}, z, a, b, 1, 2)
		nurbs.surface_destroy(&s)
		testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
	}
	// Mass properties validate themselves and report a zero value rather than
	// silently integrating negative slabs for an impossible radius.
	for r in ([3]f64{-1, 1, 1.5}) {
		testing.expect_value(t, box_all_edges_fillet_mass_props(2, 2, 2, r), Mass_Props{})
		testing.expect_value(t, box_all_edges_chamfer_mass_props(2, 2, 2, r), Mass_Props{})
	}
	testing.expect_value(t, box_all_edges_fillet_mass_props(0, 2, 2, 0.1), Mass_Props{})
	placed := box_all_edges_fillet_mass_props(2, 2, 2, 0.2, {1, 2, 3})
	testing.expect_value(t, placed.bmin, [3]f64{1, 2, 3})
	testing.expect_value(t, placed.bmax, [3]f64{3, 4, 5})
	testing.expect_value(t, placed.centroid, [3]f64{2, 3, 4})
}
