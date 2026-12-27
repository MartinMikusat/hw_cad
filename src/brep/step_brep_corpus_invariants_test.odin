// Role:   Corpus, .hwcad, AP242 STEP and NURBS-patch invariants for the STEP summary and
//         trimmed B-rep stack, all under a mem.Tracking_Allocator that must report zero leaks.
// Wiring: step_brep_summary.odin (summarize_step_brep), step_brep.summarize, tbrep_to_hwcad_text,
//         hwcad_text.parse, evaluate_document, export_tbrep_solid_step, export_analytic_cone_step,
//         export_analytic_torus_step, tessellate_step_file, export_nurbs_patch_step, tbrep_make_*.
package brep

import "core:math"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

import "hwcad:hwcad_text"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:nurbs"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Isoline resolution for the analytic and NURBS STEP round-trips below.
SBCI_GRID_RES :: 16
SBCI_NURBS_GRID_RES :: 12

// Real fixture STEP paths under the gitignored corpus. Every entry is guarded with os.exists,
// so a checkout without references/ skips cleanly.
@(private = "file")
sbci_fixtures := [?]string{
	"references/corpus/arris/tests/fixtures/blend/split-dimple-rim-fillet/operand.step",
	"references/corpus/arris/tests/fixtures/blend/bicubic-top-box-edge-fillet/bicubic-top-box.step",
	"references/corpus/acid/acid-1/operand.step",
	"references/corpus/acid/acid-2/operand.step",
	"references/corpus/acid/acid-3/operand.step",
	"references/corpus/acid/acid-4/operand.step",
	"references/corpus/acid/acid-5/operand.step",
}

@(private = "file")
sbci_begin_tracking :: proc(track: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(track, context.allocator)
}

// Reports every surviving allocation and bad free. Runs inside the test's single defer, after
// all later defers have already released their resources.
@(private = "file")
sbci_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "sbci: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "sbci: bad free of %v from %v", entry.memory, entry.location)
	}
	testing.expectf(t, len(track.allocation_map) == 0, "sbci: %v outstanding allocations", len(track.allocation_map))
	testing.expectf(t, len(track.bad_free_array) == 0, "sbci: %v bad frees", len(track.bad_free_array))
}

// Frees an emitted string, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a non-owned pointer.
@(private = "file")
sbci_free_string :: proc(text: string, alloc: mem.Allocator) {
	if len(text) > 0 {
		delete(text, alloc)
	}
}

@(private = "file")
sbci_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// Compares every census counter of summarize_step_brep against step_brep.summarize field by field.
@(private = "file")
sbci_expect_summary_matches :: proc(
	t: ^testing.T,
	what: string,
	got: STEP_Analytic_Summary,
	want: step_brep.Summary,
) -> bool {
	ok := true
	fields := [?]struct {
		name: string,
		got:  int,
		want: int,
	}{
		{"advanced_faces", got.advanced_faces, want.advanced_faces},
		{"closed_shells", got.closed_shells, want.closed_shells},
		{"open_shells", got.open_shells, want.open_shells},
		{"manifold_solids", got.manifold_solids, want.manifold_solids},
		{"planes", got.planes, want.planes},
		{"cylinders", got.cylinders, want.cylinders},
		{"cones", got.cones, want.cones},
		{"spheres", got.spheres, want.spheres},
		{"tori", got.tori, want.tori},
		{"bspline_surfaces", got.bspline_surfaces, want.bspline_surfs},
	}
	for f in fields {
		if f.got != f.want {
			testing.expectf(
				t,
				false,
				"%s: %s: summarize_step_brep=%v step_brep.summarize=%v",
				what,
				f.name,
				f.got,
				f.want,
			)
			ok = false
		}
	}
	return ok
}

// Serializes `s`, parses the document back, and tessellates it, checking the three structural
// markers and the exact face count of the exported solid.
@(private = "file")
sbci_roundtrip_step :: proc(
	t: ^testing.T,
	what: string,
	step: string,
	want_faces: int,
	grid: int,
	alloc: mem.Allocator,
) -> bool {
	testing.expectf(t, strings.contains(step, "ISO-10303-21;"), "%s: STEP document has no ISO-10303-21; header", what)
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "%s: STEP document has no MANIFOLD_SOLID_BREP entity", what)
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "%s: STEP document has no ADVANCED_FACE entity", what)
	if len(step) == 0 {
		return false
	}

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", what, perr.line, perr.message)
	if perr.message != "" {
		return false
	}

	m, stats, tess_ok := tessellate_step_file(&f, grid, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", what)
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v", what, stats.faces_skipped)
	testing.expectf(t, stats.faces_total == want_faces, "%s: expected %v tessellated faces, got %v", what, want_faces, stats.faces_total)
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", what)
	return tess_ok
}

// Exports a TBRep solid through the shared AP242 writer and round-trips it.
@(private = "file")
sbci_roundtrip_tbrep_solid :: proc(
	t: ^testing.T,
	what: string,
	s: ^TBRep_Solid,
	want_faces: int,
	grid: int,
	alloc: mem.Allocator,
) -> bool {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer sbci_free_string(step, alloc)
	testing.expectf(t, exported, "%s: export_tbrep_solid_step rejected the solid", what)
	if !exported {
		return false
	}
	return sbci_roundtrip_step(t, what, step, want_faces, grid, alloc)
}

// Parses emitted .hwcad text, evaluates it, and returns the merged mesh volume and watertight flag.
@(private = "file")
sbci_hwcad_roundtrip :: proc(
	t: ^testing.T,
	what: string,
	text: string,
	alloc: mem.Allocator,
) -> (volume: f64, watertight: bool, ok: bool) {
	doc: ir.Document
	parse_err := hwcad_text.parse(text, &doc, alloc)
	testing.expectf(t, parse_err.kind == .None, "%s: emitted .hwcad text must parse, got \"%s\"", what, parse_err.message)
	if parse_err.kind != .None {
		return 0, false, false
	}
	defer ir.document_destroy(&doc)

	res, eval_err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)
	testing.expectf(t, eval_err.kind == .None, "%s: emitted document must evaluate, got \"%s\"", what, eval_err.message)
	if eval_err.kind != .None {
		return 0, false, false
	}

	testing.expectf(t, len(res.bodies) == 1, "%s: expected exactly one body, got %d", what, len(res.bodies))
	if len(res.bodies) != 1 {
		return 0, false, false
	}

	merged := eval_result_merge_mesh(&res, alloc)
	defer mesh.mesh_destroy(&merged)
	testing.expectf(t, merged.tri_count > 0, "%s: merged mesh has no triangles", what)
	return merged.volume_mm3, merged.watertight, true
}

// Asserts tbrep_to_hwcad_text refuses an unsupported solid with exactly ("", false).
@(private = "file")
sbci_expect_hwcad_reject :: proc(
	t: ^testing.T,
	what: string,
	text: string,
	emitted: bool,
	alloc: mem.Allocator,
) {
	defer sbci_free_string(text, alloc)
	testing.expectf(t, !emitted, "%s: tbrep_to_hwcad_text must reject this solid", what)
	testing.expectf(t, len(text) == 0, "%s: rejecting exporter must return an empty string, got %v bytes", what, len(text))
}

// ---------------------------------------------------------------------------------------------
// 1. Real corpus STEP files: summarize_step_brep must match step_brep.summarize counter-for-counter
//    and report no malformed complex-part spans. Skips cleanly when references/ is absent.
// ---------------------------------------------------------------------------------------------

@(test)
test_sbci_summary_matches_step_brep_on_acid_and_arris :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	track: mem.Tracking_Allocator
	sbci_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		sbci_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	for path in sbci_fixtures {
		if !os.exists(path) {
			continue
		}
		data, rerr := os.read_entire_file_from_path(path, alloc)
		if rerr != nil {
			testing.expectf(t, false, "%s: read failed: %v", path, rerr)
			continue
		}

		f: p21.File
		perr := p21.parse(data, &f, alloc)
		testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", path, perr.line, perr.message)
		if perr.message != "" {
			p21.file_destroy(&f)
			delete(data, alloc)
			continue
		}

		got := summarize_step_brep(&f)
		want := step_brep.summarize(&f)
		_ = sbci_expect_summary_matches(t, path, got, want)
		testing.expectf(t, got.malformed_spans == 0, "%s: malformed complex-part spans=%v, want 0", path, got.malformed_spans)
		testing.expectf(t, got.advanced_faces > 0, "%s: fixture summary reports no ADVANCED_FACE entities", path)

		p21.file_destroy(&f)
		delete(data, alloc)
	}
}

// ---------------------------------------------------------------------------------------------
// 2. .hwcad text round-trip: supported plane/through-bore solids serialize, parse, evaluate to a
//    watertight mesh and match their stock volume; unsupported face kinds are rejected cleanly.
// ---------------------------------------------------------------------------------------------

@(test)
test_sbci_chamfer_and_rounded_hwcad_text_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	track: mem.Tracking_Allocator
	sbci_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		sbci_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Supported primitive: plain box -> 40x20x10 stock.
	{
		solid, made := tbrep_make_box("sbci_hw_box", {2, -3, 5}, {40, 20, 10}, alloc)
		testing.expectf(t, made, "sbci_hw_box: tbrep_make_box must build the 40x20x10 box")
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			defer sbci_free_string(text, alloc)
			testing.expectf(t, emitted, "sbci_hw_box: tbrep_to_hwcad_text must serialize the box")
			if emitted {
				volume, watertight, rt_ok := sbci_hwcad_roundtrip(t, "sbci_hw_box", text, alloc)
				if rt_ok {
					testing.expectf(t, watertight, "sbci_hw_box: the round-tripped box must be watertight")
					testing.expectf(
						t,
						math.abs(volume - 8000.0) < 1.0,
						"sbci_hw_box: volume %.6f mm^3 must match 8000 mm^3 within 1 mm^3",
						volume,
					)
				}
			}
		}
	}

	// Supported primitive: plate with two through-holes.
	{
		holes := [2]TBRep_Hole{
			{center = {12.0, 15.0}, radius = 3.0},
			{center = {28.0, 15.0}, radius = 4.0},
		}
		solid, err, made := tbrep_make_plate_with_holes(
			"sbci_hw_plate",
			{0, 0, 0},
			{40, 30, 6},
			holes[:],
			32,
			alloc,
		)
		testing.expectf(t, made, "sbci_hw_plate: tbrep_make_plate_with_holes failed: %s", err)
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			defer sbci_free_string(text, alloc)
			testing.expectf(t, emitted, "sbci_hw_plate: tbrep_to_hwcad_text must serialize the plate")
			if emitted {
				volume, watertight, rt_ok := sbci_hwcad_roundtrip(t, "sbci_hw_plate", text, alloc)
				if rt_ok {
					testing.expectf(t, watertight, "sbci_hw_plate: the round-tripped plate must be watertight")
					want := 40.0 * 30.0 * 6.0 - math.PI * (9.0 + 16.0) * 6.0
					rel := sbci_rel_err(volume, want)
					testing.expectf(
						t,
						rel < 0.02,
						"sbci_hw_plate: volume %.3f mm^3 must match analytic %.3f mm^3 within 2%% (off %.4f%%)",
						volume,
						want,
						rel * 100.0,
					)
				}
			}
		}
	}

	// Chamfered plate: every face is an analytic PLANE, so tbrep_to_hwcad_text accepts it and
	// emits the AABB stock box (the parametric writer only models stock box + through-bores).
	// The document must still parse and evaluate to the watertight 40x30x6 stock volume.
	{
		solid, made := tbrep_make_chamfered_plate("sbci_hw_chamfer", {0, 0, 0}, 40, 30, 6, 4, alloc)
		testing.expectf(t, made, "sbci_hw_chamfer: tbrep_make_chamfered_plate must build the 40x30x6 c=4 plate")
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			defer sbci_free_string(text, alloc)
			testing.expectf(t, emitted, "sbci_hw_chamfer: tbrep_to_hwcad_text must serialize the plane-only chamfered plate")
			if emitted {
				volume, watertight, rt_ok := sbci_hwcad_roundtrip(t, "sbci_hw_chamfer", text, alloc)
				if rt_ok {
					testing.expectf(t, watertight, "sbci_hw_chamfer: the round-tripped stock must be watertight")
					testing.expectf(
						t,
						math.abs(volume - 7200.0) < 1.0,
						"sbci_hw_chamfer: stock volume %.6f mm^3 must match 7200 mm^3 within 1 mm^3",
						volume,
					)
				}
			}
		}
	}

	// Rounded plate with two through-holes: planes plus inward cylindrical bores are accepted.
	{
		holes := [2]TBRep_Hole{
			{center = {16.0, 20.0}, radius = 4.0},
			{center = {34.0, 20.0}, radius = 4.0},
		}
		solid, err, made := tbrep_make_rounded_plate_with_holes(
			"sbci_hw_rounded",
			{0, 0, 0},
			50,
			40,
			6,
			5,
			holes[:],
			12,
			32,
			alloc,
		)
		testing.expectf(t, made, "sbci_hw_rounded: tbrep_make_rounded_plate_with_holes failed: %s", err)
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			defer sbci_free_string(text, alloc)
			testing.expectf(t, emitted, "sbci_hw_rounded: tbrep_to_hwcad_text must serialize the rounded plate with holes")
			if emitted {
				testing.expectf(t, strings.contains(text, "hole_r_1"), "sbci_hw_rounded: emitted text must declare hole_r_1")
				// Equal-radius holes share the deduplicated param hole_r_1.
				testing.expectf(t, strings.count(text, "$hole_r_1") >= 2, "sbci_hw_rounded: emitted text must reuse $hole_r_1 for both equal-radius holes")
				volume, watertight, rt_ok := sbci_hwcad_roundtrip(t, "sbci_hw_rounded", text, alloc)
				if rt_ok {
					testing.expectf(t, watertight, "sbci_hw_rounded: the round-tripped plate must be watertight")
					want := 50.0 * 40.0 * 6.0 - 2.0 * math.PI * 16.0 * 6.0
					rel := sbci_rel_err(volume, want)
					testing.expectf(
						t,
						rel < 0.02,
						"sbci_hw_rounded: volume %.3f mm^3 must match stock box minus 2 bores %.3f mm^3 within 2%% (off %.4f%%)",
						volume,
						want,
						rel * 100.0,
					)
				}
			}
		}
	}

	// Unsupported face kinds: outward cylinders, cones, tori, spheres and NURBS solids are
	// refused cleanly instead of being flattened into a box.
	{
		solid, made := tbrep_make_cylinder("sbci_hw_cyl", {0, 0, 0}, 8, 20, 32, alloc)
		testing.expectf(t, made, "sbci_hw_cyl: tbrep_make_cylinder must build the r=8 h=20 cylinder")
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			sbci_expect_hwcad_reject(t, "sbci_hw_cyl", text, emitted, alloc)
		}
	}
	{
		solid, made := tbrep_make_cone("sbci_hw_cone", {0, 0, 0}, 8, 20, 32, alloc)
		testing.expectf(t, made, "sbci_hw_cone: tbrep_make_cone must build the r=8 h=20 cone")
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			sbci_expect_hwcad_reject(t, "sbci_hw_cone", text, emitted, alloc)
		}
	}
	{
		solid, made := tbrep_make_torus("sbci_hw_torus", {0, 0, 0}, 12, 4, alloc)
		testing.expectf(t, made, "sbci_hw_torus: tbrep_make_torus must build the R=12 r=4 torus")
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			sbci_expect_hwcad_reject(t, "sbci_hw_torus", text, emitted, alloc)
		}
	}
	{
		solid, made := tbrep_make_sphere("sbci_hw_sphere", {0, 0, 0}, 10, alloc)
		testing.expectf(t, made, "sbci_hw_sphere: tbrep_make_sphere must build the r=10 sphere")
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			sbci_expect_hwcad_reject(t, "sbci_hw_sphere", text, emitted, alloc)
		}
	}
	{
		solid, made := tbrep_make_bilinear_nurbs_solid_patch(
			"sbci_hw_nurbs",
			{0, 0, 0},
			{10, 0, 0},
			{0, 10, 0},
			{10, 10, 5},
			alloc,
		)
		testing.expectf(t, made, "sbci_hw_nurbs: tbrep_make_bilinear_nurbs_solid_patch must build the patch")
		if made {
			defer tbrep_destroy(&solid)
			text, emitted := tbrep_to_hwcad_text(&solid, true, alloc)
			sbci_expect_hwcad_reject(t, "sbci_hw_nurbs", text, emitted, alloc)
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 3. AP242 STEP export: box, cylinder, cone, torus and chamfered plate emit MANIFOLD_SOLID_BREP
//    docs that parse back and tessellate with 0 skipped faces and exact face counts (6, 3, 2, 1, 10).
//    export_tbrep_solid_step rejects Cone/Torus faces, so those two go through the dedicated
//    analytic writers while the tbrep rejection itself is asserted.
// ---------------------------------------------------------------------------------------------

@(test)
test_sbci_export_step_contains_manifold_solid_and_roundtrips :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	track: mem.Tracking_Allocator
	sbci_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		sbci_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Box: 6 planar faces.
	{
		solid, made := tbrep_make_box("sbci_step_box", {0, 0, 0}, {40, 20, 10}, alloc)
		testing.expectf(t, made, "sbci_step_box: tbrep_make_box must build the 40x20x10 box")
		if made {
			defer tbrep_destroy(&solid)
			_ = sbci_roundtrip_tbrep_solid(t, "sbci_step_box", &solid, 6, SBCI_GRID_RES, alloc)
		}
	}

	// Cylinder: 2 planar caps + 1 cylindrical lateral face.
	{
		solid, made := tbrep_make_cylinder("sbci_step_cyl", {0, 0, 0}, 8, 20, 32, alloc)
		testing.expectf(t, made, "sbci_step_cyl: tbrep_make_cylinder must build the r=8 h=20 cylinder")
		if made {
			defer tbrep_destroy(&solid)
			_ = sbci_roundtrip_tbrep_solid(t, "sbci_step_cyl", &solid, 3, SBCI_GRID_RES, alloc)
		}
	}

	// Cone: export_tbrep_solid_step rejects Cone faces; the dedicated cone writer emits the
	// conical lateral face + planar base cap (2 faces).
	{
		solid, made := tbrep_make_cone("sbci_step_cone", {0, 0, 0}, 10, 20, 32, alloc)
		testing.expectf(t, made, "sbci_step_cone: tbrep_make_cone must build the r=10 h=20 cone")
		if made {
			defer tbrep_destroy(&solid)
			rejected_step, rejected := export_tbrep_solid_step(&solid, alloc)
			defer sbci_free_string(rejected_step, alloc)
			testing.expectf(t, !rejected, "sbci_step_cone: export_tbrep_solid_step must reject a Cone face")
			testing.expectf(
				t,
				len(rejected_step) == 0,
				"sbci_step_cone: rejecting exporter must return an empty string, got %v bytes",
				len(rejected_step),
			)

			step, exported := export_analytic_cone_step("sbci_step_cone", {0, 0, 0}, 10, 20, alloc)
			defer sbci_free_string(step, alloc)
			testing.expectf(t, exported, "sbci_step_cone: export_analytic_cone_step rejected the cone")
			if exported {
				_ = sbci_roundtrip_step(t, "sbci_step_cone", step, 2, SBCI_GRID_RES, alloc)
			}
		}
	}

	// Torus: export_tbrep_solid_step rejects Torus faces; the dedicated torus writer emits the
	// single TOROIDAL_SURFACE face (1 face).
	{
		solid, made := tbrep_make_torus("sbci_step_torus", {0, 0, 0}, 12, 4, alloc)
		testing.expectf(t, made, "sbci_step_torus: tbrep_make_torus must build the R=12 r=4 torus")
		if made {
			defer tbrep_destroy(&solid)
			rejected_step, rejected := export_tbrep_solid_step(&solid, alloc)
			defer sbci_free_string(rejected_step, alloc)
			testing.expectf(t, !rejected, "sbci_step_torus: export_tbrep_solid_step must reject a Torus face")
			testing.expectf(
				t,
				len(rejected_step) == 0,
				"sbci_step_torus: rejecting exporter must return an empty string, got %v bytes",
				len(rejected_step),
			)

			step, exported := export_analytic_torus_step("sbci_step_torus", {0, 0, 0}, 12, 4, alloc)
			defer sbci_free_string(step, alloc)
			testing.expectf(t, exported, "sbci_step_torus: export_analytic_torus_step rejected the torus")
			if exported {
				_ = sbci_roundtrip_step(t, "sbci_step_torus", step, 1, SBCI_GRID_RES, alloc)
			}
		}
	}

	// Chamfered plate: 2 planar caps + 4 straight flats + 4 bevels = 10 planar faces.
	{
		solid, made := tbrep_make_chamfered_plate("sbci_step_chamfer", {0, 0, 0}, 40, 30, 6, 4, alloc)
		testing.expectf(t, made, "sbci_step_chamfer: tbrep_make_chamfered_plate must build the 40x30x6 c=4 plate")
		if made {
			defer tbrep_destroy(&solid)
			_ = sbci_roundtrip_tbrep_solid(t, "sbci_step_chamfer", &solid, 10, SBCI_GRID_RES, alloc)
		}
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Polynomial bicubic B-spline patch: export_nurbs_patch_step -> p21.parse -> summarize ->
//    tessellate_step_file with 0 skipped faces and at least one B-spline surface counted.
// ---------------------------------------------------------------------------------------------

@(test)
test_sbci_nurbs_patch_roundtrip_and_summary :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	track: mem.Tracking_Allocator
	sbci_begin_tracking(&track)
	alloc := mem.tracking_allocator(&track)
	defer {
		sbci_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Degree-(3,3) clamp-knot patch over [0,15] x [0,12] with a gentle bulge on the four inner
	// control points, so the corners stay distinct and the patch has no rational weights.
	knots := [8]f64{0, 0, 0, 0, 1, 1, 1, 1}
	ctrl: [16][3]f64
	for iu in 0 ..< 4 {
		for iv in 0 ..< 4 {
			bulge := 2.0 if (iu == 1 || iu == 2) && (iv == 1 || iv == 2) else 0.0
			ctrl[iu * 4 + iv] = {f64(iu) * 5.0, f64(iv) * 4.0, bulge}
		}
	}
	surf := nurbs.Surface{
		deg_u = 3,
		deg_v = 3,
		nu = 4,
		nv = 4,
		knots_u = knots[:],
		knots_v = knots[:],
		ctrl = ctrl[:],
	}

	step, exported := export_nurbs_patch_step("sbci_nurbs", &surf, alloc)
	defer sbci_free_string(step, alloc)
	testing.expectf(t, exported, "sbci_nurbs: export_nurbs_patch_step rejected the polynomial bicubic patch")
	if !exported {
		return
	}
	testing.expectf(
		t,
		strings.contains(step, "B_SPLINE_SURFACE_WITH_KNOTS"),
		"sbci_nurbs: STEP document has no B_SPLINE_SURFACE_WITH_KNOTS entity",
	)
	testing.expectf(
		t,
		!strings.contains(step, "RATIONAL_B_SPLINE_SURFACE"),
		"sbci_nurbs: polynomial patch must not be emitted as RATIONAL_B_SPLINE_SURFACE",
	)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "sbci_nurbs: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	summary := summarize_step_brep(&f)
	_ = sbci_expect_summary_matches(t, "sbci_nurbs", summary, step_brep.summarize(&f))
	testing.expectf(t, summary.malformed_spans == 0, "sbci_nurbs: malformed complex-part spans=%v, want 0", summary.malformed_spans)
	testing.expectf(t, summary.advanced_faces == 1, "sbci_nurbs: advanced_faces=%v, want 1", summary.advanced_faces)
	testing.expectf(t, summary.bspline_surfaces >= 1, "sbci_nurbs: bspline_surfaces=%v, want at least 1", summary.bspline_surfaces)
	testing.expectf(t, summary.bspline_surfaces == 1, "sbci_nurbs: bspline_surfaces=%v, want 1", summary.bspline_surfaces)

	m, stats, tess_ok := tessellate_step_file(&f, SBCI_NURBS_GRID_RES, alloc)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, tess_ok, "sbci_nurbs: tessellate_step_file rejected the exported document")
	if !tess_ok {
		return
	}
	testing.expectf(t, stats.faces_skipped == 0, "sbci_nurbs: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_bspline == 1, "sbci_nurbs: expected 1 B-spline face, got %v", stats.faces_bspline)
	testing.expectf(t, stats.faces_total == 1, "sbci_nurbs: expected 1 tessellated face, got %v", stats.faces_total)
	testing.expectf(t, m.tri_count > 0, "sbci_nurbs: tessellated mesh has no triangles")
}
