package brep

import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

import p21 "hwcad:step_p21"

// Role: Real-corpus stress & parity suite for the exact analytic STEP B-rep DFM analyzer.
//       Sweeps gitignored `references/corpus/` fixtures plus optional `../text-to-CAD` STEP
//       exports through analyze_step_brep_dfm and asserts structural/finite invariants
//       (surface-class partition, hole diameter ordering, NURBS ratio, finding payloads),
//       then pins pull-axis sensitivity on an exact tall box.
// Wiring: os.read_entire_file_from_path -> step_p21.parse -> analyze_step_brep_dfm ->
//         brep_dfm_report_destroy, all under a mem.Tracking_Allocator (0 leaks/0 bad frees).
//         Fixtures are optional: a checkout without `references/` logs and skips.

@(private = "file")
bdfm_real_max_bytes :: 8 << 20

// Fails the test for any leaked allocation or double free. Called before destroy so the
// tracking map still holds every live block.
@(private = "file")
bdfm_real_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "bdfm real: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bdfm real: bad free of %v from %v", entry.memory, entry.location)
	}
}

// Resolves a repo-root-relative fixture path from the repo root, `src/` or `src/brep/`
// (both `hw-odin test src/brep` cwds). Returns "" when the file is absent, so the sweep
// skips cleanly instead of failing on a checkout without the gitignored corpora.
@(private = "file")
bdfm_real_resolve :: proc(rel: string, alloc: mem.Allocator) -> string {
	prefixes := [3]string{"", "../", "../../"}
	for prefix in prefixes {
		candidate := strings.concatenate({prefix, rel}, alloc)
		if os.exists(candidate) {
			return candidate
		}
		delete(candidate, alloc)
	}
	return ""
}

// Asserts the report-wide invariants that must hold for every real STEP file.
@(private = "file")
bdfm_real_check_report :: proc(t: ^testing.T, label: string, rep: ^BRep_DFM_Report) {
	testing.expectf(t, asm_finite(rep.bspline_ratio), "%s: bspline_ratio must be finite", label)
	testing.expectf(t, asm_finite(rep.min_hole_diam_mm), "%s: min_hole_diam_mm must be finite", label)
	testing.expectf(t, asm_finite(rep.max_hole_diam_mm), "%s: max_hole_diam_mm must be finite", label)
	testing.expectf(t, asm_finite(rep.min_fillet_r_mm), "%s: min_fillet_r_mm must be finite", label)
	testing.expectf(t, asm_finite(rep.min_cone_draft_deg), "%s: min_cone_draft_deg must be finite", label)

	testing.expectf(t, rep.bspline_ratio >= 0.0 && rep.bspline_ratio <= 1.0,
		"%s: bspline_ratio %v outside [0, 1]", label, rep.bspline_ratio)

	analytic := rep.faces_plane + rep.faces_cyl + rep.faces_cone + rep.faces_sphere + rep.faces_torus + rep.faces_bspline
	testing.expectf(t, analytic <= rep.faces_total,
		"%s: analytic face classes %v exceed faces_total %v", label, analytic, rep.faces_total)

	testing.expectf(t, rep.hole_count == 0 || (rep.min_hole_diam_mm > 0 && rep.min_hole_diam_mm <= rep.max_hole_diam_mm),
		"%s: hole_count %v with inconsistent diam range [%v, %v]",
		label, rep.hole_count, rep.min_hole_diam_mm, rep.max_hole_diam_mm)

	for fn in rep.findings {
		testing.expectf(t, len(fn.code) > 0, "%s: finding with empty code", label)
		testing.expectf(t, len(fn.message) > 0, "%s: finding %v has an empty message", label, fn.code)
		testing.expectf(t, asm_finite(fn.measured), "%s: finding %v measured is not finite", label, fn.code)
		testing.expectf(t, asm_finite(fn.limit), "%s: finding %v limit is not finite", label, fn.code)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Real corpus sweep: every fixture that parses must satisfy the analyzer invariants.
// ---------------------------------------------------------------------------------------------

@(test)
test_bdfm_real_corpus_step_files :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_real_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Root-relative; covers planes/cylinders/cones/spheres/tori (hd20 gear corpus, DN50 valve)
	// and real NURBS-bearing assemblies from text-to-CAD.
	fixtures := []string{
		"references/corpus/hd20/cad/step/hd17-circular-spline-base.step",
		"references/corpus/hd20/cad/step/hd17-flexspline-petg.step",
		"references/corpus/hd20/cad/step/hd17-wave-generator.step",
		"references/corpus/hd20/cad/step/hd17-shear-pin.step",
		"references/corpus/mechanical-assemblies/dn50-valves/Gate_Valve_DN50.step",
		"../text-to-CAD/projects/dirigera_mount/STEP/wall_cleat.step",
		"../text-to-CAD/projects/dirigera_mount/STEP/dirigera_holder.step",
	}

	available := 0
	scanned := 0
	for rel in fixtures {
		path := bdfm_real_resolve(rel, alloc)
		if len(path) == 0 {
			continue
		}
		available += 1
		raw, rerr := os.read_entire_file_from_path(path, alloc)
		if rerr != nil {
			testing.expectf(t, false, "%s: read failed: %v", path, rerr)
			delete(path, alloc)
			continue
		}
		if len(raw) > bdfm_real_max_bytes {
			delete(raw, alloc)
			delete(path, alloc)
			continue
		}

		// The loop body is one scope, so these defers fire per file and in LIFO order:
		// the parsed file (zero-copy views into `raw`) dies before `raw` and `path`.
		defer delete(path, alloc)
		defer delete(raw, alloc)

		f: p21.File
		perr := p21.parse(raw, &f, alloc)
		defer p21.file_destroy(&f)
		testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", path, perr.line, perr.message)
		if perr.message != "" {
			continue
		}

		rep := analyze_step_brep_dfm(&f, {0, 0, 1}, alloc)
		bdfm_real_check_report(t, path, &rep)
		brep_dfm_report_destroy(&rep)
		scanned += 1
	}

	if available == 0 {
		testing.expect(t, true, "bdfm real: no corpus fixtures present, sweep skipped")
		return
	}
	testing.expectf(t, scanned >= 1, "bdfm real: %v/%v present STEP fixtures scanned", scanned, available)
}

// ---------------------------------------------------------------------------------------------
// 2. Pull-axis sensitivity: axis-aligned walls only read as zero draft perpendicular to the
//    pull direction, and an unnormalized diagonal axis must still normalize correctly.
// ---------------------------------------------------------------------------------------------

@(test)
test_bdfm_pull_axis_sensitivity :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_real_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	box, bok := tbrep_make_box("bdfm_tall", {0, 0, 0}, {10, 40, 20}, alloc)
	testing.expect(t, bok, "bdfm real: tall box must build")
	if !bok { return }
	defer tbrep_destroy(&box)

	step, eok := export_tbrep_solid_step(&box, alloc)
	testing.expect(t, eok, "bdfm real: tall box must export")
	if !eok { return }
	defer delete(step, alloc)

	// `f` holds zero-copy slices into `step`: destroy it before the string is freed.
	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "bdfm real: tall box STEP parse failed: %s", perr.message)
	if perr.message != "" { return }

	cardinals := [3][3]f64{{0, 0, 1}, {1, 0, 0}, {0, 1, 0}}
	for pull in cardinals {
		rep := analyze_step_brep_dfm(&f, pull, alloc)
		defer brep_dfm_report_destroy(&rep)
		testing.expectf(t, rep.faces_plane == 6, "bdfm real: pull (%.0f, %.0f, %.0f) planes=%v, want 6", pull[0], pull[1], pull[2], rep.faces_plane)
		testing.expectf(t, rep.zero_draft_planes == 4, "bdfm real: pull (%.0f, %.0f, %.0f) zero_draft=%v, want 4", pull[0], pull[1], pull[2], rep.zero_draft_planes)
		testing.expectf(t, rep.bspline_ratio == 0, "bdfm real: planar box must report no B-spline faces, got ratio %v", rep.bspline_ratio)
	}

	// Unnormalized diagonal: no box face is perpendicular to (1, 1, 1).
	diag := analyze_step_brep_dfm(&f, {1, 1, 1}, alloc)
	defer brep_dfm_report_destroy(&diag)
	testing.expect_value(t, diag.faces_plane, 6)
	testing.expect_value(t, diag.zero_draft_planes, 0)
	testing.expect_value(t, diag.low_draft_planes, 0)
}
