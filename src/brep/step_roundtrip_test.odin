package brep

import "core:fmt"
import "core:math"
import "core:os"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: End-to-end STEP AP242 write-back and round-trip parity suite (native mesh -> STEP AP242
//       FACETED_BREP file -> step_p21.parse -> tessellate_step_file -> volume/area parity).
// Wiring: write_step_ap242_file (step_export.odin) + p21.parse (src/step_p21) +
//         tessellate_step_file (step_mesh.odin) + make_box / make_cylinder / make_bolt_circle_plate_mesh.

@(private = "file")
srt_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, label: string) {
	if math.abs(want) <= 1e-12 {
		testing.expectf(t, math.abs(got) <= tol, "%s: got %.6f, want %.6f", label, got, want)
		return
	}
	rel := math.abs(got / want - 1.0)
	testing.expectf(t, rel <= tol, "%s: got %.6f, want %.6f (rel err %.3e > %.3e)", label, got, want, rel, tol)
}

@(private = "file")
srt_roundtrip :: proc(t: ^testing.T, src: ^mesh.Tri_Mesh, tag: string, vol_tol, area_tol: f64) {
	path := fmt.tprintf("/tmp/hwcad_srt_%s_%d.step", tag, os.get_pid())
	defer _ = os.remove(path)

	testing.expectf(t, write_step_ap242_file(path, src, tag), "%s: write_step_ap242_file failed", tag)
	data, rerr := os.read_entire_file_from_path(path, context.allocator)
	testing.expectf(t, rerr == nil, "%s: read back failed: %v", tag, rerr)
	if rerr != nil {
		return
	}
	defer delete(data)

	f: p21.File
	perr := p21.parse(data, &f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed line %d: %s", tag, perr.line, perr.message)
	if perr.message != "" {
		return
	}
	defer p21.file_destroy(&f)

	m_back, stats, ok := tessellate_step_file(&f, 16, context.allocator)
	defer mesh.mesh_destroy(&m_back)
	testing.expectf(t, ok, "%s: tessellate_step_file failed", tag)
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %d/%d", tag, stats.faces_skipped, stats.faces_total)
	testing.expectf(t, m_back.tri_count > 0, "%s: round-tripped mesh must have triangles", tag)
	srt_expect_rel(t, math.abs(m_back.volume_mm3), math.abs(src.volume_mm3), vol_tol, fmt.tprintf("%s volume", tag))
	srt_expect_rel(t, m_back.surface_area_mm2, src.surface_area_mm2, area_tol, fmt.tprintf("%s area", tag))
}

@(test)
test_step_roundtrip_box :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "srt_box")
	defer ir.document_destroy(&doc)

	s, err := make_box(&doc, "box", 10, 20, 30, {0, 0, 0})
	testing.expectf(t, err.kind == .None, "make_box failed: %s", err.message)
	defer solid_destroy(&s)
	m := solid_tessellate(&s, 0.05)
	defer mesh.mesh_destroy(&m)

	srt_roundtrip(t, &m, "box", 1e-3, 1e-3)
}

@(test)
test_step_roundtrip_cylinder :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "srt_cyl")
	defer ir.document_destroy(&doc)

	s, err := make_cylinder(&doc, "cyl", 5, 12, {0, 0, 0})
	testing.expectf(t, err.kind == .None, "make_cylinder failed: %s", err.message)
	defer solid_destroy(&s)
	m := solid_tessellate(&s, 0.05)
	defer mesh.mesh_destroy(&m)

	srt_roundtrip(t, &m, "cyl", 1e-3, 1e-3)
}

@(test)
test_step_roundtrip_nema17_plate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	m, msg, ok := make_bolt_circle_plate_mesh(pattern_holes_nema17_spec())
	testing.expectf(t, ok, "make_bolt_circle_plate_mesh failed: %s", msg)
	defer mesh.mesh_destroy(&m)

	srt_roundtrip(t, &m, "nema17", 1e-3, 1e-3)
}
