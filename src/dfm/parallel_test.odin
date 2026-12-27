package dfm

import "core:math"
import "core:testing"
import "hwcad:mesh"

// Role: Differential tests for the shared-thickness multi-process DFM sweep (check_all).
// Wiring: Reuses make_plate from dfm_test.odin, compares every process report against the
//         single-process dfm.check path, and verifies bundle ownership/destroy behaviour.

make_grid_slab :: proc(sx, sy, sz: f32, segs: int) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 2 * segs * segs * 2 + 8, context.temp_allocator)
	dx := sx / f32(segs)
	dy := sy / f32(segs)
	for j := 0; j < segs; j += 1 {
		y0 := f32(j) * dy
		y1 := y0 + dy
		for i := 0; i < segs; i += 1 {
			x0 := f32(i) * dx
			x1 := x0 + dx
			a := [3]f32{x0, y0, sz}
			b := [3]f32{x1, y0, sz}
			c := [3]f32{x1, y1, sz}
			d := [3]f32{x0, y1, sz}
			// Top cap, outward (+Z) winding.
			append(&tris, [3][3]f32{a, b, c})
			append(&tris, [3][3]f32{a, c, d})
			// Bottom cap, flipped winding so the normals oppose the top face (inward rays hit it).
			a0 := [3]f32{x0, y0, 0}
			b0 := [3]f32{x1, y0, 0}
			c0 := [3]f32{x1, y1, 0}
			d0 := [3]f32{x0, y1, 0}
			append(&tris, [3][3]f32{a0, c0, b0})
			append(&tris, [3][3]f32{a0, d0, c0})
		}
	}
	// Four outward side quads close the slab shell.
	sides := [4][4][3]f32{
		{{0, 0, 0}, {sx, 0, 0}, {sx, 0, sz}, {0, 0, sz}},
		{{sx, 0, 0}, {sx, sy, 0}, {sx, sy, sz}, {sx, 0, sz}},
		{{sx, sy, 0}, {0, sy, 0}, {0, sy, sz}, {sx, sy, sz}},
		{{0, sy, 0}, {0, 0, 0}, {0, 0, sz}, {0, sy, sz}},
	}
	for s in sides {
		append(&tris, [3][3]f32{s[0], s[1], s[2]})
		append(&tris, [3][3]f32{s[0], s[2], s[3]})
	}
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	delete(tris)
	return m
}

process_label :: proc(p: Process) -> string {
	switch p {
	case .Printing:
		return "printing"
	case .Molding:
		return "molding"
	case .CNC:
		return "cnc"
	case .Sheet:
		return "sheet"
	}
	return "unknown"
}

expect_report_matches :: proc(t: ^testing.T, label: string, got: Report, want: Report) {
	testing.expectf(t, got.process == want.process, "%s: process mismatch", label)
	testing.expectf(t, got.ok == want.ok, "%s: ok mismatch (%v vs %v)", label, got.ok, want.ok)
	testing.expectf(t, got.watertight == want.watertight, "%s: watertight mismatch", label)
	testing.expectf(t, got.tri_count == want.tri_count, "%s: tri_count mismatch", label)
	testing.expectf(t, got.overhang_tris == want.overhang_tris,
		"%s: overhang_tris mismatch (%d vs %d)", label, got.overhang_tris, want.overhang_tris)
	testing.expectf(t, got.low_draft_tris == want.low_draft_tris,
		"%s: low_draft_tris mismatch (%d vs %d)", label, got.low_draft_tris, want.low_draft_tris)
	testing.expectf(t, got.zero_draft_tris == want.zero_draft_tris,
		"%s: zero_draft_tris mismatch (%d vs %d)", label, got.zero_draft_tris, want.zero_draft_tris)
	testing.expectf(t, got.undercut_tris == want.undercut_tris,
		"%s: undercut_tris mismatch (%d vs %d)", label, got.undercut_tris, want.undercut_tris)
	testing.expectf(t, got.thin_wall_hits == want.thin_wall_hits,
		"%s: thin_wall_hits mismatch (%d vs %d)", label, got.thin_wall_hits, want.thin_wall_hits)
	testing.expectf(t, got.thickness_samples == want.thickness_samples,
		"%s: thickness_samples mismatch (%d vs %d)", label, got.thickness_samples, want.thickness_samples)
	testing.expectf(t, math.abs(got.thickness_min_mm - want.thickness_min_mm) <= 1e-6,
		"%s: thickness_min_mm mismatch (%.9f vs %.9f)", label, got.thickness_min_mm, want.thickness_min_mm)
	testing.expectf(t, math.abs(got.thickness_med_mm - want.thickness_med_mm) <= 1e-6,
		"%s: thickness_med_mm mismatch (%.9f vs %.9f)", label, got.thickness_med_mm, want.thickness_med_mm)
	testing.expectf(t, math.abs(got.thickness_p95_mm - want.thickness_p95_mm) <= 1e-6,
		"%s: thickness_p95_mm mismatch (%.9f vs %.9f)", label, got.thickness_p95_mm, want.thickness_p95_mm)
	testing.expectf(t, math.abs(got.thickness_max_mm - want.thickness_max_mm) <= 1e-6,
		"%s: thickness_max_mm mismatch (%.9f vs %.9f)", label, got.thickness_max_mm, want.thickness_max_mm)
	testing.expectf(t, len(got.findings) == len(want.findings),
		"%s: %d findings vs %d", label, len(got.findings), len(want.findings))
	for f, i in got.findings {
		if i >= len(want.findings) {
			break
		}
		testing.expectf(t, f.code == want.findings[i].code,
			"%s: finding %d code mismatch (%s vs %s)", label, i, f.code, want.findings[i].code)
		testing.expectf(t, f.severity == want.findings[i].severity,
			"%s: finding %d severity mismatch", label, i)
		testing.expectf(t, math.abs(f.measured - want.findings[i].measured) <= 1e-6,
			"%s: finding %d measured mismatch", label, i)
	}
}

expect_all_reports_match_check :: proc(
	t: ^testing.T,
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	ar: ^All_Reports,
) {
	for p, i in PROCESS_ORDER {
		want := check(m, b, p)
		defer report_destroy(&want)
		expect_report_matches(t, process_label(p), report_slot(ar, i)^, want)
	}
}

@(test)
test_check_all_single_thread_matches_check :: proc(t: ^testing.T) {
	m := make_plate(40, 20, 4)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	ar := check_all(&m, &b, DEFAULT_CONFIG, 1, context.allocator)
	defer all_reports_destroy(&ar)

	expect_all_reports_match_check(t, &m, &b, &ar)

	// Sanity: the shared thickness pass is the same one used by the sequential checks.
	testing.expect(t, ar.printing.thickness_samples == 12, "plate must yield 12 thickness samples")
	testing.expect(t, ar.molding.zero_draft_tris == 8, "plate must report 8 zero-draft side triangles")
}

@(test)
test_check_all_auto_threads_matches_check :: proc(t: ^testing.T) {
	m := make_plate(40, 20, 4)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	// Auto thread selection must stay on the calling thread for tiny meshes.
	ar := check_all(&m, &b, DEFAULT_CONFIG, 0, context.allocator)
	defer all_reports_destroy(&ar)

	expect_all_reports_match_check(t, &m, &b, &ar)
}

@(test)
test_check_all_threaded_matches_check :: proc(t: ^testing.T) {
	m := make_grid_slab(40, 20, 4, 32)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	testing.expect(t, m.tri_count >= PARALLEL_MIN_TRIS,
		"grid slab must be large enough to exercise the threaded path")

	ar := check_all(&m, &b, DEFAULT_CONFIG, 4, context.allocator)
	defer all_reports_destroy(&ar)

	expect_all_reports_match_check(t, &m, &b, &ar)

	// Threaded workers must produce the same sampled statistics as the direct path.
	for p, i in PROCESS_ORDER {
		want := check(&m, &b, p)
		defer report_destroy(&want)
		got := report_slot(&ar, i)^
		testing.expectf(t, got.thickness_samples == want.thickness_samples,
			"%s: threaded thickness_samples %d vs %d", process_label(p), got.thickness_samples, want.thickness_samples)
	}
}

@(test)
test_all_reports_destroy_releases_owned_memory :: proc(t: ^testing.T) {
	m := make_plate(40, 20, 4)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	ar := check_all(&m, &b, DEFAULT_CONFIG, 4, context.allocator)

	// The bundle owns each findings slice plus the cloned message strings in the caller allocator.
	testing.expect(t, len(ar.molding.findings) > 0, "molding must report the zero-draft finding")
	testing.expect(t, len(ar.molding.findings[0].message) > 0, "molding finding must carry an owned message")
	testing.expect(t, ar.printing.allocator.procedure != nil, "bundle reports must track their allocator")

	all_reports_destroy(&ar)

	// Zeroed slots mean nothing is retained: no leaked findings slice and no leaked message string.
	for p, i in PROCESS_ORDER {
		slot := report_slot(&ar, i)^
		testing.expectf(t, slot.allocator.procedure == nil, "%s: allocator must be cleared", process_label(p))
		testing.expectf(t, len(slot.findings) == 0, "%s: findings must be released", process_label(p))
		testing.expectf(t, !slot.ok, "%s: report must be zeroed", process_label(p))
		testing.expectf(t, slot.thickness_samples == 0, "%s: thickness samples must be cleared", process_label(p))
	}

	// Idempotent: destroying an already-destroyed (or zero-valued) bundle must not double free.
	all_reports_destroy(&ar)
	zero: All_Reports
	all_reports_destroy(&zero)
	all_reports_destroy(nil)
}
