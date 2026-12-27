package brep

import "core:fmt"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Corpus-graceful regressions that drive the real STEP pipelines over the
//       gitignored `references/corpus/` tree: the NIST PMI AP242 part (flat
//       tessellation must skip no face) and the multi-instance Honda B16A1 /
//       Radial Engine assemblies (assembly instancing must place >= 1 instance).
// Wiring: step_p21 P21 parse -> tessellate_step_file / tessellate_step_assembly ->
//         mesh_destroy. Every fixture is optional, so a checkout without
//         `references/` logs and skips instead of failing.

// Joins one search prefix with the fixture-relative path. The result is heap-allocated
// on purpose: the tessellators call free_all(context.temp_allocator) per face, so fixture
// paths must never live in temp storage.
sart_candidate_path :: proc(prefix, rel: string) -> string {
	return strings.concatenate({prefix, "references/corpus/", rel}, context.allocator)
}

// First existing path for `rel` among the repo root, one level up (test binaries that run
// from a subdirectory) and the main checkout. Returns "" when the gitignored corpus is
// absent, so callers can skip cleanly instead of failing.
sart_fixture_path :: proc(rel: string) -> string {
	prefixes := [3]string{"", "../../", "/Users/martin/projects/hw_cad/"}
	found := ""
	for prefix in prefixes {
		candidate := sart_candidate_path(prefix, rel)
		if found == "" && os.exists(candidate) {
			found = candidate
		} else {
			delete(candidate)
		}
	}
	return found
}

// Parses `path` into `f`. Returns the owned file bytes, or nil after reporting why.
sart_parse_file :: proc(t: ^testing.T, path: string, f: ^p21.File) -> ([]byte, bool) {
	data, err := os.read_entire_file_from_path(path, context.allocator)
	if err != nil {
		testing.expectf(t, false, "%s: read failed: %v", path, err)
		return nil, false
	}
	perr := p21.parse(data, f)
	if perr.message != "" {
		delete(data)
		testing.expectf(t, false, "%s: parse failed on line %d: %s", path, perr.line, perr.message)
		return nil, false
	}
	return data, true
}

// True when both bounds corners are finite and ordered. NaN fails every comparison, so
// the explicit asm_finite check has to come first.
sart_bounds_finite :: proc(m: ^mesh.Tri_Mesh) -> bool {
	for v in m.bounds_min {
		if !asm_finite(f64(v)) { return false }
	}
	for v in m.bounds_max {
		if !asm_finite(f64(v)) { return false }
	}
	for axis in 0 ..< 3 {
		if m.bounds_max[axis] < m.bounds_min[axis] { return false }
	}
	return true
}

// NIST AP242 part: flat tessellation must consume every ADVANCED_FACE and yield a
// non-empty mesh with sane bounds.
@(test)
test_sart_nist_ctc_05 :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	rel := "nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp"
	path := sart_fixture_path(rel)
	if path == "" {
		fmt.printfln("sart: skipping %s, gitignored corpus fixture is absent", rel)
		return
	}
	defer delete(path)

	f: p21.File
	data, ok_load := sart_parse_file(t, path, &f)
	if !ok_load { return }
	defer delete(data)
	defer p21.file_destroy(&f)

	m, stats, ok_mesh := tessellate_step_file(&f, 8)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, ok_mesh, "%s: tessellate_step_file failed", rel)
	testing.expectf(t, stats.faces_total > 0, "%s: no ADVANCED_FACE found", rel)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expectf(t, m.tri_count > 0, "%s: empty triangle mesh", rel)
	testing.expectf(t, sart_bounds_finite(&m), "%s: non-finite or inverted bounds", rel)
}

// Runs the assembly path on one multi-instance fixture and asserts the instancing
// contract: at least one placement, a non-empty mesh, and more tessellated than
// skipped faces. A fixture that cannot be loaded is already reported by sart_parse_file.
sart_check_assembly_fixture :: proc(t: ^testing.T, rel, path: string) {
	f: p21.File
	data, ok_load := sart_parse_file(t, path, &f)
	if !ok_load { return }
	defer delete(data)
	defer p21.file_destroy(&f)

	m, stats, inst, _, _ := tessellate_step_assembly(&f, 6)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, inst >= 1, "%s: expected >= 1 assembly instance, got %d", rel, inst)
	testing.expectf(t, m.tri_count > 0, "%s: empty assembly mesh", rel)
	testing.expectf(
		t,
		stats.faces_total > stats.faces_skipped,
		"%s: all %d faces were skipped",
		rel,
		stats.faces_total,
	)
	testing.expectf(t, sart_bounds_finite(&m), "%s: non-finite or inverted bounds", rel)
}

// The two real multi-instance assemblies: whichever is present must instance cleanly.
@(test)
test_sart_honda_b16a1_or_radial :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	rels := [2]string{"honda-b16a1/B16A1.step", "radial-engine/Radial Engine.STEP"}
	checked := 0
	for rel in rels {
		path := sart_fixture_path(rel)
		if path == "" { continue }
		sart_check_assembly_fixture(t, rel, path)
		delete(path)
		checked += 1
	}
	if checked == 0 {
		fmt.println("sart: skipping Honda B16A1 / Radial Engine, gitignored corpus is absent")
	}
}
