package dfm

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:testing"
import "hwcad:mesh"

// Role: Corpus parity and invariant tests over real STL fixtures under test_fixtures/.
// Wiring: mesh.stl_load_file -> mesh.bvh_build -> check_all (1T vs 4T) under
//         mem.Tracking_Allocator; fixture-dependent cases are guarded by os.exists so the
//         suite stays valid when the corpus directory is not checked out.

DCP_FIXTURE_DIR :: "test_fixtures"

@(private = "file")
dcp_check_leaks :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator) {
	for ptr, info in tr.allocation_map {
		testing.expectf(t, false, "dcp: leaked %d bytes at %v (allocated at %s:%d)",
			info.size, ptr, info.location.file_path, info.location.line)
	}
	testing.expectf(t, len(tr.allocation_map) == 0, "dcp: leaked %d allocations", len(tr.allocation_map))
	for e in tr.bad_free_array {
		testing.expectf(t, false, "dcp: bad free at %s:%d (memory %v)",
			e.location.file_path, e.location.line, e.memory)
	}
	testing.expectf(t, len(tr.bad_free_array) == 0, "dcp: saw %d bad frees", len(tr.bad_free_array))
}

@(private = "file")
dcp_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

@(private = "file")
dcp_fixture_path :: proc(name: string) -> (string, bool) {
	path := fmt.tprintf("%s/%s", DCP_FIXTURE_DIR, name)
	return path, os.exists(path)
}

@(private = "file")
dcp_expect_report_finite :: proc(t: ^testing.T, label: string, r: ^Report) {
	testing.expectf(t, dcp_finite(r.volume_mm3), "%s (%v): volume_mm3 is not finite (%v)",
		label, r.process, r.volume_mm3)
	testing.expectf(t, dcp_finite(r.overhang_area_mm2), "%s (%v): overhang_area_mm2 is not finite (%v)",
		label, r.process, r.overhang_area_mm2)
	testing.expectf(t, dcp_finite(f64(r.thickness_min_mm)), "%s (%v): thickness_min_mm is not finite (%v)",
		label, r.process, r.thickness_min_mm)
	testing.expectf(t, dcp_finite(f64(r.thickness_med_mm)), "%s (%v): thickness_med_mm is not finite (%v)",
		label, r.process, r.thickness_med_mm)
	testing.expectf(t, dcp_finite(f64(r.thickness_p95_mm)), "%s (%v): thickness_p95_mm is not finite (%v)",
		label, r.process, r.thickness_p95_mm)
	testing.expectf(t, dcp_finite(f64(r.thickness_max_mm)), "%s (%v): thickness_max_mm is not finite (%v)",
		label, r.process, r.thickness_max_mm)
}

@(private = "file")
dcp_check_fixture_1t_vs_4t :: proc(t: ^testing.T, name: string, path: string, alloc: mem.Allocator) {
	m, load_err, ok := mesh.stl_load_file(path, alloc, true)
	if !ok {
		testing.expectf(t, false, "%s: failed to load STL '%s': %s", name, path, load_err)
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, m.tri_count > 0, "%s: loaded mesh has zero triangles", name)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	a1 := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&a1)
	a4 := check_all(&m, &b, DEFAULT_CONFIG, 4, alloc)
	defer all_reports_destroy(&a4)

	for i in 0 ..< MAX_PROCESS_WORKERS {
		r1 := report_slot(&a1, i)
		r4 := report_slot(&a4, i)
		testing.expectf(t, r1.process == r4.process, "%s: process mismatch at slot %d", name, i)
		testing.expectf(t, r4.overhang_tris == r1.overhang_tris,
			"%s (%v): overhang_tris 1T=%d 4T=%d", name, r1.process, r1.overhang_tris, r4.overhang_tris)
		testing.expectf(t, r4.undercut_tris == r1.undercut_tris,
			"%s (%v): undercut_tris 1T=%d 4T=%d", name, r1.process, r1.undercut_tris, r4.undercut_tris)
		testing.expectf(t, r4.thin_wall_hits == r1.thin_wall_hits,
			"%s (%v): thin_wall_hits 1T=%d 4T=%d", name, r1.process, r1.thin_wall_hits, r4.thin_wall_hits)
		testing.expectf(t, r4.zero_draft_tris == r1.zero_draft_tris,
			"%s (%v): zero_draft_tris 1T=%d 4T=%d", name, r1.process, r1.zero_draft_tris, r4.zero_draft_tris)
		dcp_expect_report_finite(t, name, r1)
		dcp_expect_report_finite(t, name, r4)
	}
}

@(private = "file")
dcp_check_counterbore_invariants :: proc(t: ^testing.T, path: string, alloc: mem.Allocator) {
	m, load_err, ok := mesh.stl_load_file(path, alloc, true)
	if !ok {
		testing.expectf(t, false, "counterbore_block.stl: failed to load STL '%s': %s", path, load_err)
		return
	}
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	ar := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&ar)
	r := &ar.printing
	dcp_expect_report_finite(t, "counterbore_block.stl", r)
	testing.expectf(t, r.thickness_samples > 0,
		"counterbore_block.stl: expected thickness_samples > 0, got %d", r.thickness_samples)
	testing.expectf(t, dcp_finite(f64(r.thickness_min_mm)) && r.thickness_min_mm > 0,
		"counterbore_block.stl: thickness_min_mm must be finite and positive (got %v)", r.thickness_min_mm)
	testing.expectf(t, dcp_finite(f64(r.thickness_med_mm)) && r.thickness_med_mm > 0,
		"counterbore_block.stl: thickness_med_mm must be finite and positive (got %v)", r.thickness_med_mm)
	testing.expectf(t, dcp_finite(f64(r.thickness_p95_mm)) && r.thickness_p95_mm > 0,
		"counterbore_block.stl: thickness_p95_mm must be finite and positive (got %v)", r.thickness_p95_mm)
	testing.expectf(t, dcp_finite(f64(r.thickness_max_mm)) && r.thickness_max_mm > 0,
		"counterbore_block.stl: thickness_max_mm must be finite and positive (got %v)", r.thickness_max_mm)
}

@(private = "file")
dcp_check_overhang_arch_invariants :: proc(t: ^testing.T, path: string, alloc: mem.Allocator) {
	m, load_err, ok := mesh.stl_load_file(path, alloc, true)
	if !ok {
		testing.expectf(t, false, "overhang_arch.stl: failed to load STL '%s': %s", path, load_err)
		return
	}
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	ar := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&ar)
	dcp_expect_report_finite(t, "overhang_arch.stl", &ar.printing)
	testing.expectf(t, ar.printing.overhang_tris > 0,
		"overhang_arch.stl: expected overhang_tris > 0, got %d", ar.printing.overhang_tris)
}

@(test)
test_dcp_real_stl_fixtures_1t_vs_4t :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dcp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	fixtures := [4]string{
		"counterbore_block.stl",
		"overhang_arch.stl",
		"thin_fin.stl",
		"c_frame.stl",
	}
	for name in fixtures {
		path, present := dcp_fixture_path(name)
		if !present {
			continue
		}
		dcp_check_fixture_1t_vs_4t(t, name, path, alloc)
	}
}

@(test)
test_dcp_corpus_invariants_summary :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dcp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	if path, present := dcp_fixture_path("counterbore_block.stl"); present {
		dcp_check_counterbore_invariants(t, path, alloc)
	}
	if path, present := dcp_fixture_path("overhang_arch.stl"); present {
		dcp_check_overhang_arch_invariants(t, path, alloc)
	}
}
