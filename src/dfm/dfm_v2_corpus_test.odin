package dfm

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:slice"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

// Role: v2 rule-engine regression suite over the gitignored real STL corpus under
//       DCP_FIXTURE_DIR (the `test_fixtures/` convention shared with dfm_corpus_parity_test.odin):
//       every process stays finite and bounded on real parts, resin overrides scale the clamp
//       estimate exactly, and rule codes stay namespaced by process.
// Wiring: local `dfmv2c_*` helpers -> mesh.stl_load_file -> mesh.bvh_build ->
//         sample_wall_thickness_stats + check_v1_metrics (destroy_v1_report) + check_v2
//         (v2_report_destroy) under mem.Tracking_Allocator. Fixture-dependent cases skip
//         gracefully when the corpus directory is absent; tests 2 and 3 fall back to a synthetic
//         60 x 40 x 3 box so they still exercise the rule engine on a corpus-less machine.

// Reports leaks and bad frees; called from the single `defer` of every test before the tracking
// allocator itself is destroyed, so the counters are still valid.
@(private = "file")
dfmv2c_check_leaks :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator) {
	for ptr, info in tr.allocation_map {
		testing.expectf(t, false, "dfmv2c: leaked %d bytes at %v (allocated at %s:%d)",
			info.size, ptr, info.location.file_path, info.location.line)
	}
	testing.expectf(t, len(tr.allocation_map) == 0, "dfmv2c: leaked %d allocations", len(tr.allocation_map))
	for e in tr.bad_free_array {
		testing.expectf(t, false, "dfmv2c: bad free at %s:%d (memory %v)",
			e.location.file_path, e.location.line, e.memory)
	}
	testing.expectf(t, len(tr.bad_free_array) == 0, "dfmv2c: saw %d bad frees", len(tr.bad_free_array))
}

// ASCII-case-insensitive `.stl` suffix check so `*.STL` fixtures are not skipped.
@(private = "file")
dfmv2c_has_stl_ext :: proc(name: string) -> bool {
	if len(name) < 4 {
		return false
	}
	base := len(name) - 4
	if name[base] != '.' {
		return false
	}
	c0 := name[base + 1]
	c1 := name[base + 2]
	c2 := name[base + 3]
	if c0 != 's' && c0 != 'S' {
		return false
	}
	if c1 != 't' && c1 != 'T' {
		return false
	}
	if c2 != 'l' && c2 != 'L' {
		return false
	}
	return true
}

// Lists the regular `.stl` fixtures under the shared corpus directory, sorted for deterministic
// runs. Returns an empty dynamic array when the gitignored directory is absent so callers skip.
@(private = "file")
dfmv2c_collect_corpus_paths :: proc(alloc: mem.Allocator) -> [dynamic]string {
	paths := make([dynamic]string, 0, 12, alloc)
	entries, err := os.read_all_directory_by_path(DCP_FIXTURE_DIR, alloc)
	if err != nil {
		return paths
	}
	defer os.file_info_slice_delete(entries, alloc)
	for e in entries {
		if e.type != .Regular || !dfmv2c_has_stl_ext(e.name) {
			continue
		}
		append(&paths, fmt.aprintf("%s/%s", DCP_FIXTURE_DIR, e.name, allocator = alloc))
	}
	slice.sort(paths[:])
	return paths
}

// Frees each heap-cloned path string and then the dynamic array itself.
@(private = "file")
dfmv2c_free_paths :: proc(paths: ^[dynamic]string, alloc: mem.Allocator) {
	for p in paths^ {
		delete(p, alloc)
	}
	delete(paths^)
}

// Axis-aligned box with outward-facing winding for all twelve triangles; the triangle soup is
// consumed by mesh_from_triangles, so the stack scratch never outlives this proc.
@(private = "file")
dfmv2c_box_mesh :: proc(lo, hi: [3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	c := [8][3]f32{
		{lo[0], lo[1], lo[2]},
		{hi[0], lo[1], lo[2]},
		{hi[0], hi[1], lo[2]},
		{lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]},
		{hi[0], lo[1], hi[2]},
		{hi[0], hi[1], hi[2]},
		{lo[0], hi[1], hi[2]},
	}
	f := [36]int{
		0, 3, 2, 0, 2, 1, // -Z
		4, 5, 6, 4, 6, 7, // +Z
		0, 1, 5, 0, 5, 4, // -Y
		3, 7, 6, 3, 6, 2, // +Y
		0, 4, 7, 0, 7, 3, // -X
		1, 2, 6, 1, 6, 5, // +X
	}
	tris: [12][3][3]f32
	for i in 0 ..< 12 {
		tris[i] = [3][3]f32{c[f[i * 3]], c[f[i * 3 + 1]], c[f[i * 3 + 2]]}
	}
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

// Loads the lexicographically first regular `.stl` fixture from the corpus directory, or falls
// back to a synthetic 60 x 40 x 3 plate when no fixture is checked out. The caller owns `m` and
// `b` and must release them with mesh_destroy / bvh_destroy.
@(private = "file")
dfmv2c_load_real_or_box :: proc(t: ^testing.T, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, b: mesh.BVH, real: bool) {
	paths := dfmv2c_collect_corpus_paths(alloc)
	defer dfmv2c_free_paths(&paths, alloc)
	for path in paths {
		loaded, load_err, ok := mesh.stl_load_file(path, alloc, true)
		if !ok {
			mesh.mesh_destroy(&loaded)
			testing.expectf(t, false, "dfmv2c: failed to load STL '%s': %s", path, load_err)
			continue
		}
		if loaded.tri_count <= 0 {
			mesh.mesh_destroy(&loaded)
			continue
		}
		return loaded, mesh.bvh_build(&loaded, alloc), true
	}
	m = dfmv2c_box_mesh({0, 0, 0}, {60, 40, 3}, alloc)
	b = mesh.bvh_build(&m, alloc)
	return m, b, false
}

// Every v2 metric the suite reads must be finite, and every finding must be actionable: a
// non-finite reading or an empty rule code/message is a silently corrupt report, never a valid one.
@(private = "file")
dfmv2c_expect_report_sane :: proc(t: ^testing.T, label: string, r: ^V2_Report) {
	testing.expectf(t, !dfm_non_finite(r.est_clamp_tons),
		"%s (%v): est_clamp_tons is not finite (%v)", label, r.process, r.est_clamp_tons)
	testing.expectf(t, !dfm_non_finite(r.est_clamp_kn),
		"%s (%v): est_clamp_kn is not finite (%v)", label, r.process, r.est_clamp_kn)
	testing.expectf(t, !dfm_non_finite(r.warp_diag_xy_mm),
		"%s (%v): warp_diag_xy_mm is not finite (%v)", label, r.process, r.warp_diag_xy_mm)
	testing.expectf(t, !dfm_non_finite(r.wall_transition_ratio),
		"%s (%v): wall_transition_ratio is not finite (%v)", label, r.process, r.wall_transition_ratio)
	testing.expectf(t, !dfm_non_finite(r.pull.best_undercut_area_mm2),
		"%s (%v): best_undercut_area_mm2 is not finite (%v)", label, r.process, r.pull.best_undercut_area_mm2)
	testing.expectf(t, !dfm_non_finite(r.pull.best_projected_area_mm2),
		"%s (%v): best_projected_area_mm2 is not finite (%v)", label, r.process, r.pull.best_projected_area_mm2)
	testing.expectf(t, !dfm_non_finite(r.cnc_unreachable_area_mm2),
		"%s (%v): cnc_unreachable_area_mm2 is not finite (%v)", label, r.process, r.cnc_unreachable_area_mm2)
	testing.expectf(t, r.cnc_setups_needed >= 0 && r.cnc_setups_needed <= 6,
		"%s (%v): cnc_setups_needed=%d is outside 0..=6", label, r.process, r.cnc_setups_needed)
	testing.expectf(t, r.pull.best_axis_index >= 0 && r.pull.best_axis_index <= 5,
		"%s (%v): pull.best_axis_index=%d is outside 0..=5", label, r.process, r.pull.best_axis_index)
	for f in r.findings {
		testing.expectf(t, len(f.code) > 0, "%s (%v): finding has an empty code", label, r.process)
		testing.expectf(t, len(f.message) > 0,
			"%s (%v): finding %q has an empty message", label, r.process, f.code)
	}
}

// Expected code namespace for each process's v2 rules.
@(private = "file")
dfmv2c_rule_prefix :: proc(p: Process) -> string {
	switch p {
	case .CNC:
		return "cnc."
	case .Molding:
		return "molding."
	case .Printing:
		return "printing."
	case .Sheet:
		return "sheet."
	}
	return ""
}

// Loads one STL fixture, builds its BVH, and runs thickness + v1 + v2 for all four processes.
// Every owned slice is released before returning so the caller's tracking allocator drains.
@(private = "file")
dfmv2c_check_stl_all_processes :: proc(t: ^testing.T, path: string, alloc: mem.Allocator) -> bool {
	m, load_err, ok := mesh.stl_load_file(path, alloc, true)
	defer mesh.mesh_destroy(&m)
	if !ok {
		testing.expectf(t, false, "dfmv2c: failed to load STL '%s': %s", path, load_err)
		return false
	}
	testing.expectf(t, m.tri_count > 0, "%s: loaded mesh has zero triangles", path)
	if m.tri_count <= 0 {
		return false
	}
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	thick := sample_wall_thickness_stats(&m, &b, DEFAULT_CONFIG.max_thickness_rays, alloc)
	defer delete(thick.samples, alloc)

	for p in PROCESS_ORDER {
		v1_report, v1_metrics := check_v1_metrics(&m, &b, p, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
		v2 := check_v2(&m, &b, p, thick, v1_metrics, DEFAULT_V2_CONFIG, alloc)
		dfmv2c_expect_report_sane(t, fmt.tprintf("%s (%v)", path, p), &v2)
		v2_report_destroy(&v2)
		destroy_v1_report(&v1_report)
	}
	return true
}

// 1. Real corpus sweep: up to 12 STL fixtures, each through thickness sampling, v1 metrics and all
// four v2 processes. Every metric finite, every finding actionable, bounded CNC setup/axis indices,
// and zero leaks after the report destroy paths run.
@(test)
test_dfmv2c_real_corpus_all_processes_finite_and_fast :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2c_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	paths := dfmv2c_collect_corpus_paths(alloc)
	defer dfmv2c_free_paths(&paths, alloc)
	if len(paths) == 0 {
		return
	}

	loaded := 0
	for path in paths {
		if loaded >= 12 {
			break
		}
		if dfmv2c_check_stl_all_processes(t, path, alloc) {
			loaded += 1
		}
	}
}

// 2. Resin override: ABS (3.25 tons/in^2) vs glass-filled nylon (5.0 tons/in^2) on the same mesh
// must scale est_clamp_tons by exactly 5.0 / 3.25, because the clamp estimate is the shared
// projected area times the resin's clamp factor.
@(test)
test_dfmv2c_resin_override_changes_molding_verdict :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2c_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b, real := dfmv2c_load_real_or_box(t, alloc)
	defer {
		mesh.bvh_destroy(&b)
		mesh.mesh_destroy(&m)
	}
	label := "corpus" if real else "synthetic_box_60x40x3"

	thick := sample_wall_thickness_stats(&m, &b, DEFAULT_CONFIG.max_thickness_rays, alloc)
	defer delete(thick.samples, alloc)
	v1_report, v1_metrics := check_v1_metrics(&m, &b, .Molding, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
	defer destroy_v1_report(&v1_report)

	cfg_abs := DEFAULT_V2_CONFIG
	cfg_abs.resin = "abs"
	cfg_gf := DEFAULT_V2_CONFIG
	cfg_gf.resin = "nylon_gf"

	r_abs := check_v2(&m, &b, .Molding, thick, v1_metrics, cfg_abs, alloc)
	defer v2_report_destroy(&r_abs)
	r_gf := check_v2(&m, &b, .Molding, thick, v1_metrics, cfg_gf, alloc)
	defer v2_report_destroy(&r_gf)

	dfmv2c_expect_report_sane(t, fmt.tprintf("%s/molding/abs", label), &r_abs)
	dfmv2c_expect_report_sane(t, fmt.tprintf("%s/molding/nylon_gf", label), &r_gf)

	testing.expectf(t, r_abs.pull.best_projected_area_mm2 > 0,
		"%s: molding projected area must be positive for clamp scaling (got %v)",
		label, r_abs.pull.best_projected_area_mm2)
	testing.expectf(t, r_abs.est_clamp_tons > 0,
		"%s: abs clamp estimate must be positive (got %v)", label, r_abs.est_clamp_tons)
	if r_abs.est_clamp_tons > 0 {
		got := r_gf.est_clamp_tons / r_abs.est_clamp_tons
		want := 5.0 / 3.25
		testing.expectf(t, math.abs(got - want) <= 1e-6,
			"%s: nylon_gf/abs clamp ratio got %.12f, want %.12f", label, got, want)
	}
}

// 3. Rule-code namespaces: every v2 finding emitted for a process must carry that process's prefix
// (`cnc.`, `molding.`, `printing.`, `sheet.`), and CNC setup counts stay within 0..=6.
@(test)
test_dfmv2c_cnc_setups_and_rule_code_prefixes :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmv2c_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m, b, real := dfmv2c_load_real_or_box(t, alloc)
	defer {
		mesh.bvh_destroy(&b)
		mesh.mesh_destroy(&m)
	}
	label := "corpus" if real else "synthetic_box_60x40x3"

	thick := sample_wall_thickness_stats(&m, &b, DEFAULT_CONFIG.max_thickness_rays, alloc)
	defer delete(thick.samples, alloc)

	for p in PROCESS_ORDER {
		v1_report, v1_metrics := check_v1_metrics(&m, &b, p, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
		r := check_v2(&m, &b, p, thick, v1_metrics, DEFAULT_V2_CONFIG, alloc)
		dfmv2c_expect_report_sane(t, fmt.tprintf("%s/%v", label, p), &r)
		prefix := dfmv2c_rule_prefix(p)
		for f in r.findings {
			testing.expectf(t, len(f.code) > 0 && strings.has_prefix(f.code, prefix),
				"%s (%v): finding code %q does not start with %q", label, p, f.code, prefix)
		}
		if p == .CNC {
			testing.expectf(t, r.cnc_setups_needed >= 0 && r.cnc_setups_needed <= 6,
				"%s (CNC): cnc_setups_needed=%d is outside 0..=6", label, r.cnc_setups_needed)
		}
		v2_report_destroy(&r)
		destroy_v1_report(&v1_report)
	}
}
