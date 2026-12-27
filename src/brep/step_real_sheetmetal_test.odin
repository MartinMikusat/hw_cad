package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

import "hwcad:dfm"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Real-corpus integration suite for the sheet-metal Raspberry-Pi-4 enclosure STEP deliverables
//       (lid / body / assembly): flat tessellation must skip no ADVANCED_FACE and yield a finite,
//       positively-oriented solid with a sane bounding box, assembly instancing must place at least
//       two instances whose bounds enclose the single-part bounds, and the pipelined DFM sweep must
//       return four finite, process-labelled reports. Every allocation runs through a
//       mem.Tracking_Allocator so the pipelines are proven leak-free, and every fixture is optional
//       so a checkout without the gitignored `references/` tree logs and skips instead of failing.
// Wiring: step_p21.parse -> tessellate_step_file / tessellate_step_assembly -> mesh.bvh_build ->
//         dfm.check_all -> mesh.mesh_destroy / mesh.bvh_destroy / dfm.all_reports_destroy.

// Sheet-metal enclosure deliverables, tessellated flat (lid + body) and as a placed assembly.
@(private = "file")
SRS_LID_REL :: "sheetmetal-rpi4/deliver/lid.step"

@(private = "file")
SRS_BODY_REL :: "sheetmetal-rpi4/deliver/body.step"

@(private = "file")
SRS_ASSEMBLY_REL :: "sheetmetal-rpi4/deliver/assembly.step"

// Cell size for the flat part pass (matches step_assembly_real_test.odin) and the coarser one the
// instanced assembly pass uses (one tessellation per unique face, then instanced).
@(private = "file")
SRS_PART_RES :: 8

@(private = "file")
SRS_ASSEMBLY_RES :: 6

// ---------------------------------------------------------------------------------------------
// Corpus plumbing (identical convention to sart_fixture_path / bpr_fixture_path).
// ---------------------------------------------------------------------------------------------

// Joins one search prefix with the fixture-relative path. Heap-allocated on purpose: the STEP
// tessellators call free_all(context.temp_allocator) per face batch, so fixture paths must never
// live in temp storage.
@(private = "file")
srs_candidate_path :: proc(prefix, rel: string) -> string {
	return strings.concatenate({prefix, "references/corpus/", rel}, context.allocator)
}

// First existing path for `rel` among the repo root, one level up (test binaries that run from a
// subdirectory) and the main checkout. Returns "" when the gitignored corpus is absent so callers
// skip cleanly instead of failing.
@(private = "file")
srs_fixture_path :: proc(rel: string) -> string {
	prefixes := [3]string{"", "../../", "/Users/martin/projects/hw_cad/"}
	found := ""
	for prefix in prefixes {
		candidate := srs_candidate_path(prefix, rel)
		if found == "" && os.exists(candidate) {
			found = candidate
		} else {
			delete(candidate)
		}
	}
	return found
}

// Parses `path` into `f` with `alloc`, returning the owned file bytes (nil after reporting why).
// The caller frees the bytes with the same allocator and destroys `f` first, so the zero-copy
// spans inside the file never outlive the buffer.
@(private = "file")
srs_parse_file :: proc(t: ^testing.T, path: string, f: ^p21.File, alloc := context.allocator) -> ([]byte, bool) {
	data, err := os.read_entire_file_from_path(path, alloc)
	if err != nil {
		testing.expectf(t, false, "%s: read failed: %v", path, err)
		return nil, false
	}
	perr := p21.parse(data, f, alloc)
	if len(perr.message) != 0 {
		testing.expectf(t, false, "%s: parse failed on line %d: %s", path, perr.line, perr.message)
		delete(data, alloc)
		return nil, false
	}
	return data, true
}

// Verifies the tracked pipeline released everything it allocated and never double-freed. Called
// from the outer test procs only, after the helpers that own all the defers have returned.
@(private = "file")
srs_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(tracker.allocation_map) == 0, "sheet-metal STEP pipeline leaked %d allocations", len(tracker.allocation_map))
	testing.expectf(t, len(tracker.bad_free_array) == 0, "sheet-metal STEP pipeline made %d bad frees", len(tracker.bad_free_array))
	mem.tracking_allocator_destroy(tracker)
}

// ---------------------------------------------------------------------------------------------
// Geometry validators.
// ---------------------------------------------------------------------------------------------

// True only for a finite (neither NaN nor +-Inf) value.
@(private = "file")
srs_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

// True when both bounds corners are finite and ordered. NaN fails every comparison, so the explicit
// finiteness check has to come first.
@(private = "file")
srs_bounds_finite :: proc(m: ^mesh.Tri_Mesh) -> bool {
	for v in m.bounds_min {
		if !srs_finite(f64(v)) {
			return false
		}
	}
	for v in m.bounds_max {
		if !srs_finite(f64(v)) {
			return false
		}
	}
	for axis in 0 ..< 3 {
		if m.bounds_max[axis] < m.bounds_min[axis] {
			return false
		}
	}
	return true
}

// Per-axis size of the mesh bounding box.
@(private = "file")
srs_extent :: proc(m: ^mesh.Tri_Mesh) -> [3]f32 {
	return {
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}
}

// Diagonal of the mesh bounding box; a rotation-invariant size, so a placed instance can never have
// a larger diagonal than the assembly bounds that contain it.
@(private = "file")
srs_diagonal :: proc(m: ^mesh.Tri_Mesh) -> f32 {
	e := srs_extent(m)
	return math.sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2])
}

// ---------------------------------------------------------------------------------------------
// (1) Real flat parts: lid.step + body.step.
// ---------------------------------------------------------------------------------------------

// Tessellates one flat part and asserts the tessellation contract: no skipped face, a non-empty
// mesh, an ordered finite bounding box, and finite positive exact volume + surface area.
@(private = "file")
srs_part_tess :: proc(t: ^testing.T, rel, path: string, alloc: mem.Allocator) {
	f: p21.File
	data, loaded := srs_parse_file(t, path, &f, alloc)
	if !loaded {
		return
	}
	// The tessellator keeps zero-copy spans into the Part-21 buffer, so the file outlives the mesh:
	// LIFO order destroys the mesh first, then the file, then the buffer.
	defer delete(data, alloc)
	defer p21.file_destroy(&f)

	m, stats, ok := tessellate_step_file(&f, SRS_PART_RES, alloc)
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, ok, "%s: tessellate_step_file failed", rel)
	testing.expectf(t, stats.faces_total > 0, "%s: no ADVANCED_FACE found", rel)
	testing.expectf(
		t,
		stats.faces_skipped == 0,
		"%s: %d of %d faces were skipped",
		rel,
		stats.faces_skipped,
		stats.faces_total,
	)
	testing.expectf(t, m.tri_count > 0, "%s: empty triangle mesh", rel)
	testing.expectf(t, srs_bounds_finite(&m), "%s: non-finite or inverted bounds", rel)

	ext := srs_extent(&m)
	for axis in 0 ..< 3 {
		testing.expectf(t, ext[axis] > 0, "%s: flat %d-extent %.6f mm, expected positive", rel, axis, ext[axis])
	}

	// Exact signed-tetrahedron integration: a sheet-metal part is a closed solid, so the volume and
	// the surface area must both be finite and strictly positive.
	mass := mesh.compute_mass_properties(&m)
	testing.expectf(t, mass.valid, "%s: mass properties marked invalid", rel)
	testing.expectf(t, srs_finite(mass.volume_mm3), "%s: non-finite volume %v", rel, mass.volume_mm3)
	testing.expectf(t, mass.volume_mm3 > 0, "%s: non-positive volume %v mm^3", rel, mass.volume_mm3)
	testing.expectf(t, srs_finite(mass.surface_area_mm2), "%s: non-finite surface area %v", rel, mass.surface_area_mm2)
	testing.expectf(
		t,
		mass.surface_area_mm2 > 0,
		"%s: non-positive surface area %v mm^2",
		rel,
		mass.surface_area_mm2,
	)
	for c in mass.centroid_mm {
		testing.expectf(t, srs_finite(c), "%s: non-finite centroid %v", rel, mass.centroid_mm)
	}
}

@(test)
test_real_sheetmetal_rpi4_lid_and_body_tess :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer srs_expect_no_leaks(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	rels := [2]string{SRS_LID_REL, SRS_BODY_REL}
	checked := 0
	for rel in rels {
		path := srs_fixture_path(rel)
		if path == "" {
			continue
		}
		srs_part_tess(t, rel, path, alloc)
		delete(path)
		checked += 1
	}
	if checked == 0 {
		fmt.printfln("srs: skipping %v, gitignored corpus is absent", rels)
	}
}

// ---------------------------------------------------------------------------------------------
// (2) Real placed assembly: assembly.step.
// ---------------------------------------------------------------------------------------------

// Tessellates `part_path` flat and checks the assembly bounds contain it. Union bounds always
// contain each member's bounds, so comparing diagonals is orientation-invariant.
@(private = "file")
srs_assembly_encloses_part :: proc(t: ^testing.T, rel, part_rel, part_path: string, asm_diag: f32, alloc: mem.Allocator) {
	f: p21.File
	data, loaded := srs_parse_file(t, part_path, &f, alloc)
	if !loaded {
		return
	}
	defer delete(data, alloc)
	defer p21.file_destroy(&f)

	pm, _, ok := tessellate_step_file(&f, SRS_PART_RES, alloc)
	defer mesh.mesh_destroy(&pm)
	if !ok {
		return
	}
	testing.expectf(t, srs_bounds_finite(&pm), "%s: part %s has non-finite bounds", rel, part_rel)
	part_diag := srs_diagonal(&pm)
	testing.expectf(t, part_diag > 0, "%s: part %s has an empty bounding box", rel, part_rel)
	// A millimetre of slack absorbs the coarser assembly grid without hiding a misplaced instance.
	testing.expectf(
		t,
		asm_diag + 1.0 >= part_diag,
		"%s: assembly bounds diagonal %.3f mm does not enclose %s at %.3f mm",
		rel,
		asm_diag,
		part_rel,
		part_diag,
	)
}

// Runs the instanced assembly path and asserts the placement contract: at least two instances, a
// non-empty mesh, no skipped face, finite ordered bounds, and bounds that enclose the single parts.
@(private = "file")
srs_assembly_tess :: proc(t: ^testing.T, rel, path: string, alloc: mem.Allocator) {
	f: p21.File
	data, loaded := srs_parse_file(t, path, &f, alloc)
	if !loaded {
		return
	}
	defer delete(data, alloc)
	defer p21.file_destroy(&f)

	m, stats, instances, used_assembly, ok := tessellate_step_assembly(&f, SRS_ASSEMBLY_RES, alloc)
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, ok, "%s: tessellate_step_assembly failed", rel)
	testing.expectf(t, used_assembly, "%s: no CONTEXT_DEPENDENT_SHAPE_REPRESENTATION links found", rel)
	testing.expectf(t, instances >= 2, "%s: expected >= 2 assembly instances, got %d", rel, instances)
	testing.expectf(t, m.tri_count > 0, "%s: empty assembly mesh", rel)
	testing.expectf(
		t,
		stats.faces_skipped == 0,
		"%s: %d of %d assembly faces were skipped",
		rel,
		stats.faces_skipped,
		stats.faces_total,
	)
	testing.expectf(t, srs_bounds_finite(&m), "%s: non-finite or inverted assembly bounds", rel)
	asm_diag := srs_diagonal(&m)
	testing.expectf(t, asm_diag > 0, "%s: empty assembly bounding box", rel)

	// The enclosure claim needs the single-part fixtures, which are optional: without them the
	// assembly assertions above still hold.
	part_rels := [2]string{SRS_LID_REL, SRS_BODY_REL}
	for part_rel in part_rels {
		part_path := srs_fixture_path(part_rel)
		if part_path == "" {
			continue
		}
		srs_assembly_encloses_part(t, rel, part_rel, part_path, asm_diag, alloc)
		delete(part_path)
	}
}

@(test)
test_real_sheetmetal_rpi4_assembly_tess :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	path := srs_fixture_path(SRS_ASSEMBLY_REL)
	if path == "" {
		fmt.printfln("srs: skipping %s, gitignored corpus fixture is absent", SRS_ASSEMBLY_REL)
		return
	}
	defer delete(path)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer srs_expect_no_leaks(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	srs_assembly_tess(t, SRS_ASSEMBLY_REL, path, alloc)
}

// ---------------------------------------------------------------------------------------------
// (3) DFM sweep over the real lid.
// ---------------------------------------------------------------------------------------------

// Validates one process report: correct process label, non-empty mesh, and finite plausibility
// metrics. `ok`/`watertight` are physical verdicts about the part, not invariants of the sweep, so
// they are deliberately left unasserted.
@(private = "file")
srs_dfm_report_valid :: proc(t: ^testing.T, rel: string, r: ^dfm.Report, want: dfm.Process) {
	testing.expectf(t, r.process == want, "%s: report process %v, expected %v", rel, r.process, want)
	testing.expectf(t, r.tri_count > 0, "%s: %v report saw no triangles", rel, want)
	testing.expectf(t, srs_finite(r.volume_mm3), "%s: %v report volume %v is not finite", rel, want, r.volume_mm3)
	testing.expectf(t, r.volume_mm3 >= 0, "%s: %v report volume %v is negative", rel, want, r.volume_mm3)
	testing.expectf(
		t,
		srs_finite(r.overhang_area_mm2) && r.overhang_area_mm2 >= 0,
		"%s: %v report overhang area %v is not a finite non-negative area",
		rel,
		want,
		r.overhang_area_mm2,
	)
	thickness := [4]f32{r.thickness_min_mm, r.thickness_med_mm, r.thickness_p95_mm, r.thickness_max_mm}
	for v in thickness {
		testing.expectf(t, srs_finite(f64(v)) && v >= 0, "%s: %v report wall thickness %v is not a finite length", rel, want, v)
	}
	testing.expectf(
		t,
		r.thickness_min_mm <= r.thickness_med_mm && r.thickness_med_mm <= r.thickness_max_mm,
		"%s: %v report thickness quartiles are unordered",
		rel,
		want,
	)

	// Every finding must carry an actionable code and finite measured/limit magnitudes — a bare
	// numeric code or a NaN leak into the message buffer is exactly what makes DFM output unusable.
	for &finding in r.findings {
		testing.expectf(t, len(finding.code) > 0, "%s: %v finding without a code (%q)", rel, want, finding.message)
		testing.expectf(t, srs_finite(finding.measured), "%s: %v finding %s measured %v is not finite", rel, want, finding.code, finding.measured)
		testing.expectf(t, srs_finite(finding.limit), "%s: %v finding %s limit %v is not finite", rel, want, finding.code, finding.limit)
	}
}

// Tessellates the part, builds the BVH the DFM sweep needs, and runs all four process checks on one
// worker so the tracking allocator stays single-threaded and deterministic.
@(private = "file")
srs_dfm_check_all :: proc(t: ^testing.T, rel, path: string, alloc: mem.Allocator) {
	f: p21.File
	data, loaded := srs_parse_file(t, path, &f, alloc)
	if !loaded {
		return
	}
	defer delete(data, alloc)
	defer p21.file_destroy(&f)

	m, stats, ok := tessellate_step_file(&f, SRS_PART_RES, alloc)
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, ok, "%s: tessellate_step_file failed", rel)
	testing.expectf(t, m.tri_count > 0, "%s: empty triangle mesh", rel)
	testing.expectf(
		t,
		stats.faces_skipped == 0,
		"%s: %d of %d faces were skipped",
		rel,
		stats.faces_skipped,
		stats.faces_total,
	)
	if m.tri_count == 0 {
		return
	}

	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)
	testing.expectf(t, b.nodes_used > 0, "%s: BVH build produced no nodes", rel)

	// One worker: the DFM sweep is a shared-thickness pipeline, and a serial run keeps the tracking
	// allocator's bookkeeping free of cross-thread races while still exercising check_all.
	reports := dfm.check_all(&m, &b, dfm.DEFAULT_CONFIG, 1, alloc)
	defer dfm.all_reports_destroy(&reports)

	srs_dfm_report_valid(t, rel, &reports.printing, .Printing)
	srs_dfm_report_valid(t, rel, &reports.molding, .Molding)
	srs_dfm_report_valid(t, rel, &reports.cnc, .CNC)
	srs_dfm_report_valid(t, rel, &reports.sheet, .Sheet)
}

@(test)
test_real_sheetmetal_rpi4_dfm_check_all :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	path := srs_fixture_path(SRS_LID_REL)
	if path == "" {
		fmt.printfln("srs: skipping %s, gitignored corpus fixture is absent", SRS_LID_REL)
		return
	}
	defer delete(path)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer srs_expect_no_leaks(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	srs_dfm_check_all(t, SRS_LID_REL, path, alloc)
}
