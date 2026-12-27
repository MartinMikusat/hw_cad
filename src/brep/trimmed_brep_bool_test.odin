// Role:   Behavioural tests for the multi-hole trimmed B-Rep helpers
//         (tbrep_validate_holes / tbrep_make_plate_with_holes / tbrep_subtract_through_hole):
//         hole-free degradation to tbrep_make_box, NEMA17 5-hole plate export round-trip, chained
//         through-hole subtraction, and the actionable rejection guards.
// Wiring: Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its FIRST
//         defer, so it runs after all solid/mesh/STEP-slice defers below it.
package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

TBB_PI :: 3.14159265358979323846

// Planar caps tessellate exactly on a coarse isoline grid; inscribed cylinder bores need the same
// denser grid the tbx_* exporter tests use so the volume stays inside the relative limits.
TBB_GRID_PLANAR :: 10
TBB_GRID_CURVED :: 16
TBB_HOLE_SEGS :: 32

// Thickest tessellated slice of an analytic plate: 1 mm3 of absolute slack for an exact prism.
TBB_PLANAR_VOL_TOL :: 1.0

// Inscribed-polygon trim loops plus a grid-sampled bore underestimate the removed material; 4 %
// covers chord and grid error for the plates exercised here.
TBB_CURVED_REL_TOL :: 0.04

@(private = "file")
tbb_near :: proc(got, want, tol: f64) -> bool {
	return math.abs(got - want) <= tol
}

// Signed-volume magnitude: the tessellator orients faces outward, but a test must not depend on the
// sign convention of a partly clipped solid.
@(private = "file")
tbb_abs_volume :: proc(m: ^mesh.Tri_Mesh) -> f64 {
	return math.abs(m.volume_mm3)
}

@(private = "file")
tbb_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// Must stay the first registered defer of a @(test): later defers (solid/mesh/STEP destruction)
// then run before the live allocation map is inspected.
@(private = "file")
tbb_check_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) {
	for _, entry in tracker.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
	}
	for entry in tracker.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v from %v", tag, entry.memory, entry.location)
	}
	testing.expectf(t, len(tracker.allocation_map) == 0, "%s: %v outstanding allocations", tag, len(tracker.allocation_map))
	testing.expectf(t, len(tracker.bad_free_array) == 0, "%s: %v bad frees", tag, len(tracker.bad_free_array))
}

@(private = "file")
tbb_begin_tracking :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Asserts a call succeeded and, on failure, that it named the concrete fix instead of returning a
// bare code or silently corrupting the solid.
@(private = "file")
tbb_expect_ok :: proc(t: ^testing.T, ok: bool, err: string, tag: string) -> bool {
	testing.expectf(t, ok, "%s: call failed with %q", tag, err)
	testing.expectf(t, ok || len(err) > 0, "%s: failure must carry an actionable message, got an empty one", tag)
	return ok
}

// Asserts a call was rejected with a non-empty explanation.
@(private = "file")
tbb_expect_rejected :: proc(t: ^testing.T, ok: bool, err: string, tag: string) -> bool {
	testing.expectf(t, !ok, "%s: call must be rejected", tag)
	testing.expectf(t, len(err) > 0, "%s: rejection must explain the concrete fix, got an empty message", tag)
	return !ok
}

@(private = "file")
tbb_adv_face_count :: proc(step: string) -> int {
	return strings.count(step, "ADVANCED_FACE")
}

// STEP_Tess_Stats has no aggregate "ok" counter; the sum of the per-kind counters is the number of
// tessellated faces, and faces_skipped is asserted separately against 0.
@(private = "file")
tbb_faces_ok :: proc(stats: STEP_Tess_Stats) -> int {
	return stats.faces_plane + stats.faces_cyl + stats.faces_cone + stats.faces_sphere + stats.faces_torus + stats.faces_bspline
}

// Serializes `s`, checks the ADVANCED_FACE count, parses the document back and tessellates it. The
// returned mesh is owned by the caller (`defer mesh.mesh_destroy`); the p21.File only lives for the
// duration of the tessellation call.
@(private = "file")
tbb_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	want_faces: int,
	tag: string,
	alloc: mem.Allocator,
) -> (
	m: mesh.Tri_Mesh,
	stats: STEP_Tess_Stats,
	ok: bool,
) {
	step, export_ok := export_tbrep_solid_step(s, alloc)
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}
	if !tbb_expect_ok(t, export_ok, "the exporter produced no message", tag) {
		return {}, {}, false
	}
	testing.expectf(
		t,
		tbb_adv_face_count(step) == want_faces,
		"%s: exported %v ADVANCED_FACE entities, want %v",
		tag,
		tbb_adv_face_count(step),
		want_faces,
	)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, {}, false
	}

	tess_ok: bool
	m, stats, tess_ok = tessellate_step_file(&f, grid, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v", tag, stats.faces_skipped)
	testing.expectf(t, stats.faces_total == want_faces, "%s: tessellated %v of %v faces", tag, stats.faces_total, want_faces)
	if !tess_ok {
		return {}, {}, false
	}
	testing.expectf(t, tbb_faces_ok(stats) == want_faces, "%s: resolved %v analytic faces, want %v", tag, tbb_faces_ok(stats), want_faces)
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// Asserts both the validator and the constructor refuse a hole set, and that a rejected plate does
// not leak the solid it would have built.
@(private = "file")
tbb_expect_holes_rejected :: proc(
	t: ^testing.T,
	origin: [3]f64,
	size: [3]f64,
	holes: []TBRep_Hole,
	tag: string,
	alloc: mem.Allocator,
) {
	verr, vok := tbrep_validate_holes(origin, size, holes)
	tbb_expect_rejected(t, vok, verr, tag)

	s, merr, mok := tbrep_make_plate_with_holes("tbb_rejected", origin, size, holes, TBB_HOLE_SEGS, alloc)
	tbb_expect_rejected(t, mok, merr, tag)
	if mok {
		// Guard regressed: still release the solid so the leak check reports the real defect.
		tbrep_destroy(&s)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. nil holes: the plate must degrade to the same 6-plane prism as tbrep_make_box.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbb_zero_holes_degrades_to_box :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbb_begin_tracking(&track)
	defer {
		tbb_check_leaks(t, &track, "zero_holes")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	PLATE_VOL :: 40.0 * 30.0 * 10.0

	s, err, ok := tbrep_make_plate_with_holes("tbb_box", {0, 0, 0}, {40, 30, 10}, nil, TBB_HOLE_SEGS, alloc)
	if !tbb_expect_ok(t, ok, err, "zero_holes: a hole-free plate must be accepted") {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 6)
	testing.expect_value(t, s.name, "tbb_box")
	for f, fi in s.faces {
		is_plane := f.surf_kind == .Analytic && f.analytic.kind == .Plane
		testing.expectf(t, is_plane, "zero_holes: face[%v] must stay an exact analytic plane", fi)
		testing.expectf(t, len(f.loops) == 1, "zero_holes: face[%v] must have exactly one outer loop, got %v", fi, len(f.loops))
	}

	m, mok := tbrep_tessellate(&s, TBB_GRID_PLANAR, alloc)
	testing.expect(t, mok, "zero_holes: tbrep_tessellate must produce triangles for a hole-free plate")
	if !mok {
		return
	}
	defer mesh.mesh_destroy(&m)

	vol := tbb_abs_volume(&m)
	testing.expectf(t, tbb_near(vol, PLATE_VOL, TBB_PLANAR_VOL_TOL), "zero_holes: volume %.6f, want %.6f (+-%.6f)", vol, PLATE_VOL, TBB_PLANAR_VOL_TOL)
	testing.expectf(t, tbb_near(f64(m.bounds_min[2]), 0.0, 1e-3), "zero_holes: bounds_min[2] = %.6f, want 0", f64(m.bounds_min[2]))
	testing.expectf(t, tbb_near(f64(m.bounds_max[2]), 10.0, 1e-3), "zero_holes: bounds_max[2] = %.6f, want 10", f64(m.bounds_max[2]))
}

// ---------------------------------------------------------------------------------------------
// 2. NEMA17 stepper faceplate: 42.3 x 42.3 x 5 with 4 corner M3 clearance holes and a 22.2 mm
//    central boss bore (r = 11.1), exported to AP242 and re-tessellated.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbb_nema17_five_hole_plate_export_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbb_begin_tracking(&track)
	defer {
		tbb_check_leaks(t, &track, "nema17")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	PLATE :: 42.3
	THICK :: 5.0
	CENTER :: 21.15
	OFFSET :: 15.5
	M3_R :: 1.6
	BORE_R :: 11.1

	holes := [5]TBRep_Hole{
		{{CENTER - OFFSET, CENTER - OFFSET}, M3_R},
		{{CENTER + OFFSET, CENTER - OFFSET}, M3_R},
		{{CENTER + OFFSET, CENTER + OFFSET}, M3_R},
		{{CENTER - OFFSET, CENTER + OFFSET}, M3_R},
		{{CENTER, CENTER}, BORE_R},
	}
	WANT_FACES :: 11 // 2 planar caps + 4 M3 bores + 1 central bore

	s, err, ok := tbrep_make_plate_with_holes("tbb_nema17", {0, 0, 0}, {PLATE, PLATE, THICK}, holes[:], TBB_HOLE_SEGS, alloc)
	if !tbb_expect_ok(t, ok, err, "nema17: the 5-hole faceplate must be accepted") {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), WANT_FACES)

	m, stats, rok := tbb_roundtrip(t, &s, TBB_GRID_CURVED, WANT_FACES, "nema17", alloc)
	if !rok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_plane == 6, "nema17: expected 6 planar faces, got %v", stats.faces_plane)
	testing.expectf(t, stats.faces_cyl == 5, "nema17: expected 5 cylindrical bores, got %v", stats.faces_cyl)

	// Drill the bores out of the stock: the trim loops are inscribed polygons, so the tessellated
	// volume only has to land inside the relative band around the exact value.
	stock := PLATE * PLATE * THICK
	removed := (TBB_PI * BORE_R * BORE_R + 4.0 * TBB_PI * M3_R * M3_R) * THICK
	want := stock - removed

	vol := tbb_abs_volume(&m)
	rel := tbb_rel_err(vol, want)
	testing.expectf(t, rel <= TBB_CURVED_REL_TOL, "nema17: volume %.6f, want %.6f (%.4f %% error, limit %.4f %%)", vol, want, rel * 100.0, TBB_CURVED_REL_TOL * 100.0)
	testing.expectf(t, vol < stock, "nema17: volume %.6f must be below the undrilled stock volume %.6f", vol, stock)
}

// ---------------------------------------------------------------------------------------------
// 3. Chained through-hole subtraction: each call appends exactly one bore face, and the exported
//    solid re-tessellates to the exact analytic volume of the box minus 3 cylinders.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbb_subtract_through_hole_chained :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbb_begin_tracking(&track)
	defer {
		tbb_check_leaks(t, &track, "chained")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	BOX_X :: 60.0
	BOX_Y :: 30.0
	BOX_Z :: 8.0
	WANT_FACES :: 9 // 6 box planes + 3 bores

	s, box_ok := tbrep_make_box("tbb_chain", {0, 0, 0}, {BOX_X, BOX_Y, BOX_Z}, alloc)
	testing.expect(t, box_ok, "chained: tbrep_make_box must accept a 60x30x8 box")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&s)
	testing.expect_value(t, len(s.faces), 6)

	err1, ok1 := tbrep_subtract_through_hole(&s, 12, 15, 4, TBB_HOLE_SEGS)
	tbb_expect_ok(t, ok1, err1, "chained: first bore (12, 15, r=4) must succeed")
	testing.expect_value(t, len(s.faces), 7)

	err2, ok2 := tbrep_subtract_through_hole(&s, 30, 15, 5, TBB_HOLE_SEGS)
	tbb_expect_ok(t, ok2, err2, "chained: second bore (30, 15, r=5) must succeed")
	testing.expect_value(t, len(s.faces), 8)

	err3, ok3 := tbrep_subtract_through_hole(&s, 48, 15, 3, TBB_HOLE_SEGS)
	tbb_expect_ok(t, ok3, err3, "chained: third bore (48, 15, r=3) must succeed")
	testing.expect_value(t, len(s.faces), 9)

	// Each cap must now carry its outer loop plus the three circular trim loops.
	for f, fi in s.faces {
		if !(f.surf_kind == .Analytic && f.analytic.kind == .Plane) {
			continue
		}
		zdir := f.analytic.frame.z_dir
		axial := math.abs(zdir[2]) > 0.999999
		if axial {
			testing.expectf(t, len(f.loops) == 4, "chained: cap face[%v] must hold 4 loops (outer + 3 bores), got %v", fi, len(f.loops))
		}
	}

	m, stats, rok := tbb_roundtrip(t, &s, TBB_GRID_CURVED, WANT_FACES, "chained", alloc)
	if !rok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_plane == 6, "chained: expected 6 planar faces, got %v", stats.faces_plane)
	testing.expectf(t, stats.faces_cyl == 3, "chained: expected 3 cylindrical bores, got %v", stats.faces_cyl)

	want := BOX_X * BOX_Y * BOX_Z - TBB_PI * (4.0 * 4.0 + 5.0 * 5.0 + 3.0 * 3.0) * BOX_Z
	vol := tbb_abs_volume(&m)
	rel := tbb_rel_err(vol, want)
	testing.expectf(t, rel <= TBB_CURVED_REL_TOL, "chained: volume %.6f, want %.6f (%.4f %% error, limit %.4f %%)", vol, want, rel * 100.0, TBB_CURVED_REL_TOL * 100.0)
}

// ---------------------------------------------------------------------------------------------
// 4. Hole-set guards: overlap, tangency, overhang, non-positive radius and NaN centres must all be
//    refused by tbrep_validate_holes *and* tbrep_make_plate_with_holes with actionable messages.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbb_overlap_and_boundary_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbb_begin_tracking(&track)
	defer {
		tbb_check_leaks(t, &track, "guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	ORIGIN :: [3]f64{0, 0, 0}
	SIZE :: [3]f64{40, 30, 10}

	overlapping := [2]TBRep_Hole{{{10, 10}, 5}, {{15, 10}, 5}}
	tbb_expect_holes_rejected(t, ORIGIN, SIZE, overlapping[:], "guards: overlapping holes", alloc)

	// Centre distance 10 == r1 + r2, i.e. the bores touch: rejected because it leaves zero wall.
	tangent := [2]TBRep_Hole{{{10, 10}, 5}, {{20, 10}, 5}}
	tbb_expect_holes_rejected(t, ORIGIN, SIZE, tangent[:], "guards: tangent holes", alloc)

	// r = 5 at (2, 2) reaches x = y = -3, outside the stock, and also outside the 0..40/0..30 cap.
	overhang := [1]TBRep_Hole{{{2, 2}, 5}}
	tbb_expect_holes_rejected(t, ORIGIN, SIZE, overhang[:], "guards: hole overhanging the plate edge", alloc)

	negative_radius := [1]TBRep_Hole{{{20, 15}, -1}}
	tbb_expect_holes_rejected(t, ORIGIN, SIZE, negative_radius[:], "guards: negative radius", alloc)

	zerod_radius := [1]TBRep_Hole{{{20, 15}, 0}}
	tbb_expect_holes_rejected(t, ORIGIN, SIZE, zerod_radius[:], "guards: zero radius", alloc)

	nan_center := [1]TBRep_Hole{{{math.nan_f64(), 15}, 3}}
	tbb_expect_holes_rejected(t, ORIGIN, SIZE, nan_center[:], "guards: NaN hole centre", alloc)

	// A valid hole set on the same stock must still be accepted (the guards are not blanket-deny).
	hole_ok := [1]TBRep_Hole{{{20, 15}, 4}}
	verr, vok := tbrep_validate_holes(ORIGIN, SIZE, hole_ok[:])
	tbb_expect_ok(t, vok, verr, "guards: interior hole must validate")
}

// ---------------------------------------------------------------------------------------------
// 5. tbrep_subtract_through_hole guards: nil solid, a bore that would cut an existing hole loop,
//    and a bore that leaves the cap outer loop. Every rejection must leave the solid untouched.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbb_subtract_overlap_and_nil_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbb_begin_tracking(&track)
	defer {
		tbb_check_leaks(t, &track, "subtract_guards")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nil_err, nil_ok := tbrep_subtract_through_hole(nil, 20, 15, 4)
	tbb_expect_rejected(t, nil_ok, nil_err, "subtract_guards: nil solid must be refused")

	s, box_ok := tbrep_make_box("tbb_subtract_guards", {0, 0, 0}, {60, 30, 8}, alloc)
	testing.expect(t, box_ok, "subtract_guards: tbrep_make_box must accept a 60x30x8 box")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&s)

	first_err, first_ok := tbrep_subtract_through_hole(&s, 20, 15, 5, TBB_HOLE_SEGS)
	if !tbb_expect_ok(t, first_ok, first_err, "subtract_guards: the first bore must succeed") {
		return
	}
	testing.expect_value(t, len(s.faces), 7)

	// Centre distance 6 <= 5 + 5: it would breach the existing bore wall.
	overlap_err, overlap_ok := tbrep_subtract_through_hole(&s, 26, 15, 5, TBB_HOLE_SEGS)
	tbb_expect_rejected(t, overlap_ok, overlap_err, "subtract_guards: a bore overlapping an existing hole loop must be refused")
	testing.expect_value(t, len(s.faces), 7)

	// 58 + 5 = 63 > 60: the bore escapes the cap outer loop.
	outside_err, outside_ok := tbrep_subtract_through_hole(&s, 58, 15, 5, TBB_HOLE_SEGS)
	tbb_expect_rejected(t, outside_ok, outside_err, "subtract_guards: a bore outside the cap outer loop must be refused")
	testing.expect_value(t, len(s.faces), 7)

	// Geometry-degenerate arguments are refused before any face is appended.
	nan_err, nan_ok := tbrep_subtract_through_hole(&s, math.nan_f64(), 15, 4, TBB_HOLE_SEGS)
	tbb_expect_rejected(t, nan_ok, nan_err, "subtract_guards: a NaN hole center must be refused")
	testing.expect_value(t, len(s.faces), 7)

	negative_err, negative_ok := tbrep_subtract_through_hole(&s, 45, 15, -2, TBB_HOLE_SEGS)
	tbb_expect_rejected(t, negative_ok, negative_err, "subtract_guards: a negative radius must be refused")
	testing.expect_value(t, len(s.faces), 7)

	// The guarded solid is still a valid prism: a legal bore far from the first one must succeed.
	last_err, last_ok := tbrep_subtract_through_hole(&s, 45, 15, 3, TBB_HOLE_SEGS)
	tbb_expect_ok(t, last_ok, last_err, "subtract_guards: a legal second bore must still be accepted")
	testing.expect_value(t, len(s.faces), 8)
}
