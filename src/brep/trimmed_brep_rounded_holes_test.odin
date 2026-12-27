// Role: Tests for rounded-plate (filleted/stadium) solids with N circular through-holes.
// Wiring: tbrep_make_rounded_plate_with_holes -> export_tbrep_solid_step -> p21.parse ->
//         tessellate_step_file (EXPORT path), plus tbrep_tessellate (in-memory path), the
//         fillet-clearance / hole-validation rejection guards, and the analytic volume
//         formula tbrep_rounded_plate_with_holes_volume.
// Note:   Every helper owns its `defer`s, so a @(test) only has to check one
//         mem.Tracking_Allocator once the work has returned.
package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

// Isoline resolution used for the exported STEP round trip. The rounded footprint is a chordal
// arc sample and every bore is an inscribed cylinder, so a 16x16 grid keeps the volume well
// inside the relative limits asserted below.
TRH_GRID_RES :: 16

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Diffs the live allocation map after the helpers have returned, so every `defer` in the test has
// already run. Reports each surviving allocation with its source location.
@(private = "file")
trh_check_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	for _, entry in tracker.allocation_map {
		testing.expectf(t, false, "trh: leaked %v bytes from %v", entry.size, entry.location)
	}
	for entry in tracker.bad_free_array {
		testing.expectf(t, false, "trh: bad free of %v from %v", entry.memory, entry.location)
	}
}

// Frees an exported document, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a non-owned pointer.
@(private = "file")
trh_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
trh_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// Serializes `s`, parses the document back and tessellates it. The returned mesh is owned by the
// caller (`defer mesh.mesh_destroy`); the p21.File is released here because the tessellator only
// reads it during the call.
@(private = "file")
trh_export_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (
	m: mesh.Tri_Mesh,
	stats: STEP_Tess_Stats,
	ok: bool,
) {
	step, export_ok := export_tbrep_solid_step(s, alloc)
	defer trh_free_step(step, alloc)
	testing.expectf(t, export_ok, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !export_ok {
		return {}, {}, false
	}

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
	if !tess_ok {
		return {}, {}, false
	}
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// Asserts a builder that must refuse its input reports ok == false with an actionable message.
@(private = "file")
trh_expect_reject :: proc(t: ^testing.T, tag: string, s: TBRep_Solid, err: string, ok: bool) {
	if ok {
		testing.expectf(t, false, "%s: builder must reject this input but returned ok", tag)
		leftover := s
		tbrep_destroy(&leftover)
		return
	}
	testing.expectf(t, len(err) > 0, "%s: rejecting builder must return an actionable error, got an empty string", tag)
}

// ---------------------------------------------------------------------------------------------
// 1. NEMA-17 style plate: 42.3 x 42.3 x 5.0, 3 mm corner fillets, four M3 clearance holes around
//    a central 22.2 mm pilot bore. The exported STEP document must tessellate with five
//    cylindrical bores and an analytic-comparable volume.
// ---------------------------------------------------------------------------------------------

@(test)
test_trh_nema17_rounded_five_hole_plate_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		trh_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	PLATE :: 42.3
	THICK :: 5.0
	HALF :: PLATE * 0.5
	OFFSET :: 15.5
	M3_R :: 1.6
	BORE_R :: 11.1

	holes := [5]TBRep_Hole{
		{center = {HALF + OFFSET, HALF + OFFSET}, radius = M3_R},
		{center = {HALF - OFFSET, HALF + OFFSET}, radius = M3_R},
		{center = {HALF - OFFSET, HALF - OFFSET}, radius = M3_R},
		{center = {HALF + OFFSET, HALF - OFFSET}, radius = M3_R},
		{center = {HALF, HALF}, radius = BORE_R},
	}

	s, err, made := tbrep_make_rounded_plate_with_holes(
		"trh_nema17",
		{0, 0, 0},
		PLATE,
		PLATE,
		THICK,
		3.0,
		holes[:],
		12,
		32,
		alloc,
	)
	testing.expectf(t, made, "trh_nema17: builder rejected the plate: %v", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expect_value(t, counts.cylinder, 5)

	m, stats, rt_ok := trh_export_roundtrip(t, &s, TRH_GRID_RES, "trh_nema17", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "trh_nema17: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_cyl == 5, "trh_nema17: expected 5 tessellated cylindrical faces, got %v", stats.faces_cyl)

	analytic := tbrep_rounded_plate_with_holes_volume(PLATE, PLATE, THICK, 3.0, holes[:])
	testing.expectf(t, analytic > 0, "trh_nema17: analytic volume must be positive, got %v", analytic)
	if analytic > 0 {
		got := math.abs(m.volume_mm3)
		rel := trh_rel_err(got, analytic)
		testing.expectf(
			t,
			rel <= 0.04,
			"trh_nema17: tessellated volume %v mm^3 vs analytic %v mm^3 (rel err %v, limit 0.04)",
			got,
			analytic,
			rel,
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Zero holes: the builder must degrade to the plain rounded plate, so the in-memory
//    tessellation matches the analytic volume and carries no cylindrical faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_trh_zero_holes_matches_rounded_plate :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		trh_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, err, made := tbrep_make_rounded_plate_with_holes("trh_plain", {0, 0, 0}, 50, 30, 6, 4.0, nil, 12, 32, alloc)
	testing.expectf(t, made, "trh_plain: builder rejected the hole-free plate: %v", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expectf(t, counts.cylinder == 0, "trh_plain: hole-free plate must have no cylindrical face, got %v", counts.cylinder)
	testing.expectf(t, counts.total >= 6, "trh_plain: hole-free plate needs at least 6 faces, got %v", counts.total)

	m, tess_ok := tbrep_tessellate(&s, 32, alloc)
	testing.expectf(t, tess_ok, "trh_plain: tbrep_tessellate rejected the hole-free rounded plate")
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	analytic := tbrep_rounded_plate_with_holes_volume(50, 30, 6, 4.0, nil)
	testing.expectf(t, analytic > 0, "trh_plain: analytic volume must be positive, got %v", analytic)
	if analytic > 0 {
		got := math.abs(m.volume_mm3)
		rel := trh_rel_err(got, analytic)
		testing.expectf(
			t,
			rel <= 0.01,
			"trh_plain: tessellated volume %v mm^3 vs analytic %v mm^3 (rel err %v, limit 0.01)",
			got,
			analytic,
			rel,
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 3. Corner-fillet clipping: (2.5, 2.5) is strictly inside the sharp 40 x 40 outline but its
//    r = 1.5 disc crosses the r = 8 corner arc (dist to the arc center 7.778 + 1.5 > 8), so the
//    builder must reject it instead of punching a hole through the fillet.
// ---------------------------------------------------------------------------------------------

@(test)
test_trh_corner_fillet_clipping_rejected :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		trh_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	holes := [1]TBRep_Hole{{center = {2.5, 2.5}, radius = 1.5}}
	s, err, made := tbrep_make_rounded_plate_with_holes("trh_clip", {0, 0, 0}, 40, 40, 5, 8.0, holes[:], 12, 32, alloc)
	trh_expect_reject(t, "trh_clip", s, err, made)
}

// ---------------------------------------------------------------------------------------------
// 4. Rejection guards: overlapping holes, a corner radius that swallows the footprint, a negative
//    corner radius and a NaN origin must all come back as (ok == false, non-empty error).
// ---------------------------------------------------------------------------------------------

@(test)
test_trh_overlap_and_bad_dims_rejected :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		trh_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// a) Two discs whose centers are 1 mm apart but whose radii sum to 4 mm: no material between.
	overlap := [2]TBRep_Hole{
		{center = {20, 20}, radius = 2.0},
		{center = {21, 20}, radius = 2.0},
	}
	ov_s, ov_err, ov_ok := tbrep_make_rounded_plate_with_holes("trh_overlap", {0, 0, 0}, 60, 60, 5, 3.0, overlap[:], 12, 32, alloc)
	trh_expect_reject(t, "trh_overlap", ov_s, ov_err, ov_ok)

	// b) 2 * corner_r == min(w, d): the fillets meet in the middle, so there is no straight edge.
	mild := [1]TBRep_Hole{{center = {10, 10}, radius = 1.0}}
	big_s, big_err, big_ok := tbrep_make_rounded_plate_with_holes("trh_big_fillet", {0, 0, 0}, 20, 20, 5, 10.0, mild[:], 12, 32, alloc)
	trh_expect_reject(t, "trh_big_fillet", big_s, big_err, big_ok)

	// c) Negative corner radius is not a fillet at all.
	neg_s, neg_err, neg_ok := tbrep_make_rounded_plate_with_holes("trh_neg_fillet", {0, 0, 0}, 50, 50, 5, -1.0, mild[:], 12, 32, alloc)
	trh_expect_reject(t, "trh_neg_fillet", neg_s, neg_err, neg_ok)

	// d) Non-finite origin must never reach the profile builder.
	nan_s, nan_err, nan_ok := tbrep_make_rounded_plate_with_holes("trh_nan_origin", {math.nan_f64(), 0, 0}, 50, 50, 5, 2.0, mild[:], 12, 32, alloc)
	trh_expect_reject(t, "trh_nan_origin", nan_s, nan_err, nan_ok)
}

// ---------------------------------------------------------------------------------------------
// 5. Analytic volume: the plate volume must be the rectangle area minus the four corner fillet
//    cut-outs (r^2 * (1 - pi/4) each) minus the hole discs, times the height. Checked against
//    hand-expanded closed forms for a sharp and a filleted plate.
// ---------------------------------------------------------------------------------------------

@(test)
test_trh_volume_formula_exact :: proc(t: ^testing.T) {
	holes := [2]TBRep_Hole{
		{center = {10, 10}, radius = 3.0},
		{center = {40, 20}, radius = 2.5},
	}
	hole_area := math.PI * 3.0 * 3.0 + math.PI * 2.5 * 2.5

	// Sharp plate: area = w*d - sum(pi*r^2), volume = area * h.
	sharp_want := 6.0 * (1500.0 - hole_area)
	sharp_got := tbrep_rounded_plate_with_holes_volume(50, 30, 6, 0, holes[:])
	testing.expectf(
		t,
		math.abs(sharp_got - sharp_want) <= 1e-9,
		"trh_volume: sharp plate volume %v, want %v (+-1e-9)",
		sharp_got,
		sharp_want,
	)

	// Filleted plate: -4*r^2*(1 - pi/4) = -4*r^2 + pi*r^2, so for corner_r = 4 the corner term
	// contributes -64 + 16*pi mm^2 and the hand-expanded area is (1436 + 16*pi - hole_area).
	round_want := 6.0 * (1500.0 - 4.0 * 4.0 * 4.0 + 16.0 * math.PI - hole_area)
	round_got := tbrep_rounded_plate_with_holes_volume(50, 30, 6, 4.0, holes[:])
	testing.expectf(
		t,
		math.abs(round_got - round_want) <= 1e-9,
		"trh_volume: rounded plate volume %v, want %v (+-1e-9)",
		round_got,
		round_want,
	)

	// The fillets remove material, so the rounded plate must be strictly smaller.
	testing.expectf(
		t,
		round_got < sharp_got,
		"trh_volume: rounded plate %v must be smaller than the sharp plate %v",
		round_got,
		sharp_got,
	)

	// Degenerate footprints report 0 rather than a negative or garbage volume.
	testing.expect_value(t, tbrep_rounded_plate_with_holes_volume(50, 30, 6, 15.0, holes[:]), 0.0)
	testing.expect_value(t, tbrep_rounded_plate_with_holes_volume(0, 30, 6, 1.0, holes[:]), 0.0)
}
