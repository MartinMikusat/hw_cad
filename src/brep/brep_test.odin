package brep

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

@(test)
test_analytic_primitives_euler_provenance_and_tess_parity :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "primitives_parity")
	defer ir.document_destroy(&doc)

	// Box
	box, b_err := make_box(&doc, "b1", 40, 20, 10)
	testing.expect_value(t, b_err.kind, ir.Error_Kind.None)
	defer solid_destroy(&box)
	bmp := solid_analytic_mass_props(&box)
	testing.expect_value(t, bmp.euler_chi, 2)
	testing.expect(t, math.abs(bmp.volume_mm3 - 8000.0) < 1e-9, "box analytic volume")
	bm := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&bm)
	testing.expect(t, bm.watertight, "tessellated box must be watertight")
	testing.expect(t, math.abs(bm.volume_mm3 - bmp.volume_mm3) < 1e-3, "box tess volume parity")

	// Cylinder
	cyl, c_err := make_cylinder(&doc, "c1", 10, 25)
	testing.expect_value(t, c_err.kind, ir.Error_Kind.None)
	defer solid_destroy(&cyl)
	cmp := solid_analytic_mass_props(&cyl)
	testing.expect_value(t, cmp.euler_chi, 2)
	cm := solid_tessellate(&cyl, 0.02)
	defer mesh.mesh_destroy(&cm)
	testing.expect(t, cm.watertight, "tessellated cylinder must be watertight")
	rel_cyl := math.abs(cm.volume_mm3 - cmp.volume_mm3) / cmp.volume_mm3
	testing.expect(t, rel_cyl < 0.005, "cylinder tess volume must match analytic within 0.5%")

	// Sphere
	sph, s_err := make_sphere(&doc, "s1", 12)
	testing.expect_value(t, s_err.kind, ir.Error_Kind.None)
	defer solid_destroy(&sph)
	smp := solid_analytic_mass_props(&sph)
	testing.expect_value(t, smp.euler_chi, 2)
	sm := solid_tessellate(&sph, 0.02)
	defer mesh.mesh_destroy(&sm)
	testing.expect(t, sm.watertight, "tessellated sphere must be watertight")
	testing.expect(t, sm.volume_mm3 > 0, "sphere winding must be outward (positive signed volume)")
	rel_sph := math.abs(sm.volume_mm3 - smp.volume_mm3) / smp.volume_mm3
	testing.expect(t, rel_sph < 0.006, "sphere tess volume must match analytic within 0.6%")

	// Cone frustum
	con, k_err := make_cone(&doc, "k1", 10, 4, 15)
	testing.expect_value(t, k_err.kind, ir.Error_Kind.None)
	defer solid_destroy(&con)
	kmp := solid_analytic_mass_props(&con)
	km := solid_tessellate(&con, 0.02)
	defer mesh.mesh_destroy(&km)
	testing.expect(t, km.watertight, "tessellated cone must be watertight")
	testing.expect(t, km.volume_mm3 > 0, "cone winding must be outward (positive signed volume)")
	rel_cone := math.abs(km.volume_mm3 - kmp.volume_mm3) / kmp.volume_mm3
	testing.expect(t, rel_cone < 0.005, "cone tess volume must match analytic within 0.5%")

	// Torus
	tor, t_err := make_torus(&doc, "t1", 20, 5)
	testing.expect_value(t, t_err.kind, ir.Error_Kind.None)
	defer solid_destroy(&tor)
	tmp := solid_analytic_mass_props(&tor)
	tm := solid_tessellate(&tor, 0.02)
	defer mesh.mesh_destroy(&tm)
	testing.expect(t, tm.watertight, "tessellated torus must be watertight")
	testing.expect(t, tm.volume_mm3 > 0, "torus winding must be outward (positive signed volume)")
	rel_tor := math.abs(tm.volume_mm3 - tmp.volume_mm3) / tmp.volume_mm3
	testing.expect(t, rel_tor < 0.01, "torus tess volume must match analytic within 1%")

	// Deterministic provenance records populated for every primitive.
	testing.expect(t, len(doc.features) == 5, "expected 5 recorded features")
	testing.expect(t, len(doc.provenance) >= 15, "expected body + face provenance entries")
}
