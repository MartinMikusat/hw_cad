package brep

import "core:os"
import "core:testing"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Regression tests for native STEP face-loop tessellation and exporter-agnostic assembly placement.
// Wiring: Exercises both SolidWorks (parent, child) and CATIA/OCCT (child, parent) RR/IDT conventions on real fixtures.

load_p21_for_test :: proc(t: ^testing.T, path: string, f: ^p21.File) -> ([]byte, bool) {
	if !os.exists(path) {
		testing.expect(t, false, path)
		return nil, false
	}
	data, err := os.read_entire_file_from_path(path, context.allocator)
	if err != nil {
		testing.expectf(t, false, "read failed for %s: %v", path, err)
		return nil, false
	}
	perr := p21.parse(data, f)
	if perr.message != "" {
		delete(data)
		testing.expectf(t, false, "parse failed for %s line %d: %s", path, perr.line, perr.message)
		return nil, false
	}
	return data, true
}

@(test)
test_step_tessellate_nist05_all_faces :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	f: p21.File
	data, ok := load_p21_for_test(t, "references/corpus/arris/tests/fixtures/real/nist-ctc-05/nist_ctc_05_asme1_rd.stp", &f)
	if !ok { return }
	defer delete(data)
	defer p21.file_destroy(&f)

	m, stats, ok_m := tessellate_step_file(&f, 8)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, ok_m, "nist_ctc_05 must tessellate")
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_total, 209)
	testing.expect(t, m.tri_count > 10_000, "nist_ctc_05 must produce dense triangle mesh")
}

@(test)
test_step_assembly_b16a1_catia_order :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	f: p21.File
	data, ok := load_p21_for_test(t, "references/corpus/honda-b16a1/B16A1.step", &f)
	if !ok { return }
	defer delete(data)
	defer p21.file_destroy(&f)

	m, stats, inst, used_asm, ok_m := tessellate_step_assembly(&f, 6)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, used_asm, "B16A1 must use assembly path")
	testing.expect(t, ok_m, "B16A1 assembly must tessellate")
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect(t, inst >= 40, "expected >= 40 assembly instances")
	ext_x := m.bounds_max[0] - m.bounds_min[0]
	ext_y := m.bounds_max[1] - m.bounds_min[1]
	ext_z := m.bounds_max[2] - m.bounds_min[2]
	max_ext := max(ext_x, max(ext_y, ext_z))
	// Inline-4 crankshaft + 4 pistons spans > 350 mm along the engine axis.
	testing.expectf(t, max_ext > 350.0, "B16A1 assembled span %.1f mm too small", max_ext)
}

@(test)
test_step_assembly_radial_engine_solidworks_order :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	f: p21.File
	data, ok := load_p21_for_test(t, "references/corpus/radial-engine/Radial Engine.STEP", &f)
	if !ok { return }
	defer delete(data)
	defer p21.file_destroy(&f)

	m, stats, inst, used_asm, ok_m := tessellate_step_assembly(&f, 6)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, used_asm, "Radial Engine must use assembly path")
	testing.expect(t, ok_m, "Radial Engine assembly must tessellate")
	testing.expect(t, stats.faces_total - stats.faces_skipped >= 3400, "expected >= 3400 unique faces tessellated")
	testing.expect(t, inst >= 200, "expected >= 200 assembly instances")
	ext_x := m.bounds_max[0] - m.bounds_min[0]
	ext_y := m.bounds_max[1] - m.bounds_min[1]
	max_ext := max(ext_x, ext_y)
	testing.expectf(t, max_ext > 150.0, "Radial Engine assembled span %.1f mm too small", max_ext)
}
