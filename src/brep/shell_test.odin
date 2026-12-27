package brep

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Unit tests for native hollow-box and acid-1 half-torus shell solid builders.
// Wiring: Verifies exact analytic volumes, watertightness, provenance, and zero leaks.

@(test)
test_box_shell_open_top_and_closed :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "shells")
	defer ir.document_destroy(&doc)

	m_open, _, err1 := make_box_shell_mesh(&doc, "enclosure", 40, 30, 20, 2, true)
	defer mesh.mesh_destroy(&m_open)
	testing.expect_value(t, err1.kind, ir.Error_Kind.None)
	testing.expect(t, m_open.watertight, "open-top shell must be watertight")
	expected_open := 40.0 * 30.0 * 20.0 - 36.0 * 26.0 * 18.0
	testing.expectf(t, math.abs(m_open.volume_mm3 - expected_open) < 1e-1, "open vol %.2f vs %.2f", m_open.volume_mm3, expected_open)

	m_closed, _, err2 := make_box_shell_mesh(&doc, "hollow_block", 40, 30, 20, 2, false)
	defer mesh.mesh_destroy(&m_closed)
	testing.expect_value(t, err2.kind, ir.Error_Kind.None)
	testing.expect(t, m_closed.watertight, "closed shell must be watertight")
	expected_closed := 40.0 * 30.0 * 20.0 - 36.0 * 26.0 * 16.0
	testing.expectf(t, math.abs(m_closed.volume_mm3 - expected_closed) < 1e-1, "closed vol %.2f vs %.2f", m_closed.volume_mm3, expected_closed)
	testing.expect_value(t, len(doc.features), 2)
}

@(test)
test_acid1_half_torus_shell :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "acid1")
	defer ir.document_destroy(&doc)

	// acid-1 Seamstress: Ø60 centre circle (R=30), Ø16 tube (r=8), inward shell wall=1.5 mm.
	m, _, err := make_half_torus_shell_mesh(&doc, "half_torus_shell", 30.0, 8.0, 1.5, 96, 32)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, m.watertight, "half-torus shell must be watertight")
	// Half torus volume = pi^2 * R * (r_out^2 - r_in^2)
	expected := math.PI * math.PI * 30.0 * (8.0 * 8.0 - 6.5 * 6.5)
	testing.expectf(t, math.abs(m.volume_mm3 - expected) < expected * 0.01, "torus shell vol %.2f vs %.2f", m.volume_mm3, expected)
}
