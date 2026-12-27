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
	m, mesh_err := make_box_all_edges_chamfer_mesh(&doc, "chamfer", 2, 3, 4, 0.25, {-2, 1, 3})
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, mesh_err.kind, ir.Error_Kind.None)
	testing.expect_value(t, len(m.vx), 24)
	testing.expect_value(t, m.tri_count, 44)
	testing.expect(t, mesh.mesh_check_watertight(&m))
	mp := box_all_edges_chamfer_mass_props(2, 3, 4, 0.25)
	testing.expect(t, math.abs(m.volume_mm3 - mp.volume_mm3) < 1e-12)
	testing.expect(t, math.abs(m.surface_area_mm2 - mp.surface_area_mm2) < 1e-12)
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
}
