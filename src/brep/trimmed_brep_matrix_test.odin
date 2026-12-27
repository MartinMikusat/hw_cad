// Role: Parametric verification matrix for the analytic trimmed B-Rep (tbrep_*) constructors and
//       their AP242 ADVANCED_FACE export round trip.
// Wiring: tbrep_make_box / tbrep_make_plate_with_holes / tbrep_make_rounded_plate_with_holes ->
//         tbrep_analytic_bounds + tbrep_face_counts (pre-export census) ->
//         export_tbrep_solid_step -> p21.parse -> tessellate_step_file (Tri_Mesh volume).
// Note:   Every @(test) runs under a single mem.Tracking_Allocator and asserts 0 outstanding
//         allocations and 0 bad frees from the defer that also destroys the tracker, so every
//         solid, mesh and STEP buffer is released through a helper-owned `defer` before it runs.
package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import p21 "hwcad:step_p21"
import "hwcad:mesh"

// Isoline resolution for all-planar solids: those tessellate exactly, so a 10x10 grid keeps the
// asserted volume well inside 1e-3 relative error.
TMX_GRID_RES :: 10

// Curved faces (cylindrical bores) are inscribed by the grid, so they need a denser isoline set to
// stay inside the 4% relative volume limits asserted below.
TMX_CURVED_GRID_RES :: 16

// Arc segments used by the rounded-plate profile and segment count used by every bore loop.
TMX_ARC_SEGS :: 12
TMX_HOLE_SEGS :: 32

// One row of the box parametrisation table exercised by test_tmx_all_box_sizes_and_offsets.
Tmx_Box_Case :: struct {
	name:   string,
	origin: [3]f64,
	size:   [3]f64,
}

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Must run only after every solid, mesh and STEP document built with the tracking allocator has
// been released, i.e. from the deferred block that also destroys the tracker.
@(private = "file")
tmx_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tmx: leaked %v bytes from %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tmx: bad free of %v from %v", entry.memory, entry.location)
	}
}

// Frees an exported document, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a non-owned pointer.
@(private = "file")
tmx_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
tmx_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

// Exact AABB comparison against the constructor's own analytic bounds (planes are exact, so the
// tolerance only absorbs unrelated f64 rounding).
@(private = "file")
tmx_expect_bounds :: proc(t: ^testing.T, lo, hi, want_lo, want_hi: [3]f64, tag: string) {
	scale := 1.0
	for i in 0 ..< 3 {
		scale = max(scale, math.abs(want_lo[i]))
		scale = max(scale, math.abs(want_hi[i]))
	}
	tol := 1e-9 * scale
	for i in 0 ..< 3 {
		testing.expectf(
			t,
			math.abs(lo[i] - want_lo[i]) <= tol,
			"%s: bounds lo[%d] = %.12f, want %.12f (+-%v)",
			tag,
			i,
			lo[i],
			want_lo[i],
			tol,
		)
		testing.expectf(
			t,
			math.abs(hi[i] - want_hi[i]) <= tol,
			"%s: bounds hi[%d] = %.12f, want %.12f (+-%v)",
			tag,
			i,
			hi[i],
			want_hi[i],
			tol,
		)
	}
}

// Serializes `s` through the AP242 exporter, parses the document back and tessellates it. The
// returned mesh is owned by the caller (`defer mesh.mesh_destroy`); the p21.File and the STEP text
// are released here because nothing outlives the call.
@(private = "file")
tmx_roundtrip :: proc(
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
	step, exported := export_tbrep_solid_step(s, alloc)
	defer tmx_free_step(step, alloc)
	testing.expectf(t, exported, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !exported {
		return {}, {}, false
	}
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "%s: STEP document has no ADVANCED_FACE entity", tag)
	testing.expectf(t, strings.contains(step, "MANIFOLD_SOLID_BREP"), "%s: STEP document has no MANIFOLD_SOLID_BREP entity", tag)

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
	if !tess_ok {
		return {}, {}, false
	}
	faces_ok := stats.faces_plane + stats.faces_cyl + stats.faces_cone + stats.faces_sphere + stats.faces_torus + stats.faces_bspline
	testing.expectf(t, stats.faces_total == faces_ok, "%s: face census inconsistent (total %v, per-kind sum %v)", tag, stats.faces_total, faces_ok)
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// Builds, bounds-checks, exports and tessellates one box row of the parametrisation table.
@(private = "file")
tmx_box_case :: proc(t: ^testing.T, c: Tmx_Box_Case, alloc: mem.Allocator) {
	tag := c.name
	s, made := tbrep_make_box(tag, c.origin, c.size, alloc)
	testing.expectf(t, made, "%s: tbrep_make_box must build %v x %v x %v at %v", tag, c.size[0], c.size[1], c.size[2], c.origin)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expectf(t, counts.total == 6, "%s: box census reports %v faces, want 6", tag, counts.total)
	testing.expectf(t, counts.plane == 6, "%s: box census reports %v plane faces, want 6", tag, counts.plane)
	testing.expectf(
		t,
		counts.cylinder == 0 && counts.cone == 0 && counts.sphere == 0 && counts.torus == 0 && counts.nurbs == 0,
		"%s: box census must be planes only, got cyl=%v cone=%v sphere=%v torus=%v nurbs=%v",
		tag,
		counts.cylinder,
		counts.cone,
		counts.sphere,
		counts.torus,
		counts.nurbs,
	)

	want_lo := [3]f64{c.origin[0], c.origin[1], c.origin[2]}
	want_hi := [3]f64{c.origin[0] + c.size[0], c.origin[1] + c.size[1], c.origin[2] + c.size[2]}

	lo, hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expectf(t, bounds_ok, "%s: tbrep_analytic_bounds rejected the box", tag)
	if bounds_ok {
		tmx_expect_bounds(t, lo, hi, want_lo, want_hi, tag)
	}

	m, stats, ok := tmx_roundtrip(t, &s, TMX_GRID_RES, tag, alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_plane == 6, "%s: expected 6 planar faces in the export, got %v", tag, stats.faces_plane)
	testing.expectf(t, stats.faces_cyl == 0, "%s: expected 0 cylindrical faces in the export, got %v", tag, stats.faces_cyl)

	want_vol := c.size[0] * c.size[1] * c.size[2]
	rel := tmx_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 1e-3, "%s: volume %v mm^3 deviates %v from %v (limit 1e-3)", tag, m.volume_mm3, rel, want_vol)
}

// Expected planar wall count of the rounded-plate profile: a sharp rectangle has 4 segments, a
// filleted footprint has `arc_segs + 1` points per quarter arc (4 arcs).
@(private = "file")
tmx_rounded_wall_count :: proc(w, d, corner_r: f64, arc_segs: int) -> int {
	if corner_r <= 1e-6 * min(w, d) {
		return 4
	}
	return 4 * (arc_segs + 1)
}

// Builds, censuses, exports and tessellates one corner-radius row of the rounded-plate sweep.
@(private = "file")
tmx_rounded_case :: proc(
	t: ^testing.T,
	tag: string,
	w, d, h, corner_r: f64,
	holes: []TBRep_Hole,
	alloc: mem.Allocator,
) {
	s, err, made := tbrep_make_rounded_plate_with_holes(
		tag,
		{0, 0, 0},
		w,
		d,
		h,
		corner_r,
		holes,
		TMX_ARC_SEGS,
		TMX_HOLE_SEGS,
		alloc,
	)
	if !made {
		testing.expectf(
			t,
			false,
			"%s: tbrep_make_rounded_plate_with_holes rejected %v x %v x %v with corner_r %v: %v",
			tag,
			w,
			d,
			h,
			corner_r,
			err,
		)
		return
	}
	testing.expectf(t, len(err) == 0, "%s: successful build must return an empty error, got %v", tag, err)
	defer tbrep_destroy(&s)

	walls := tmx_rounded_wall_count(w, d, corner_r, TMX_ARC_SEGS)
	counts := tbrep_face_counts(&s)
	testing.expectf(t, counts.cylinder == 2, "%s: census reports %v cylindrical bores, want 2", tag, counts.cylinder)
	testing.expectf(
		t,
		counts.plane == 2 + walls,
		"%s: census reports %v planar faces, want %v (2 caps + %v walls)",
		tag,
		counts.plane,
		2 + walls,
		walls,
	)
	testing.expectf(
		t,
		counts.total == 2 + walls + 2,
		"%s: census reports %v faces, want %v (2 caps + %v walls + 2 bores)",
		tag,
		counts.total,
		2 + walls + 2,
		walls,
	)

	lo, hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expectf(t, bounds_ok, "%s: tbrep_analytic_bounds rejected the rounded plate", tag)
	if bounds_ok {
		want_lo := [3]f64{0, 0, 0}
		want_hi := [3]f64{w, d, h}
		tmx_expect_bounds(t, lo, hi, want_lo, want_hi, tag)
	}

	m, stats, ok := tmx_roundtrip(t, &s, TMX_CURVED_GRID_RES, tag, alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_cyl == 2, "%s: export tessellated %v cylindrical faces, want 2", tag, stats.faces_cyl)

	want_vol := tbrep_rounded_plate_with_holes_volume(w, d, h, corner_r, holes)
	testing.expectf(t, want_vol > 0, "%s: analytic volume helper returned %v for a valid plate", tag, want_vol)
	rel := tmx_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.04, "%s: volume %v mm^3 deviates %v from analytic %v (limit 0.04)", tag, m.volume_mm3, rel, want_vol)
}

// ---------------------------------------------------------------------------------------------
// 1. Box parametrisation table: the analytic AABB of every box must come back exactly and the
//    exported AP242 document must tessellate into 6 planes with a faithful volume.
// ---------------------------------------------------------------------------------------------

@(test)
test_tmx_all_box_sizes_and_offsets :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tmx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	cases := [6]Tmx_Box_Case {
		{name = "tmx_box_unit", origin = {0, 0, 0}, size = {1, 1, 1}},
		{name = "tmx_box_column", origin = {0, 0, 0}, size = {12, 12, 180}},
		{name = "tmx_box_sheet", origin = {-2, -3, 0}, size = {100, 80, 0.5}},
		{name = "tmx_box_negative_origin", origin = {-25, -15, -5}, size = {50, 30, 10}},
		{name = "tmx_box_large", origin = {100, -200, 50}, size = {500, 400, 300}},
		{name = "tmx_box_skewed_aspect", origin = {3, 7, -1}, size = {1, 200, 0.25}},
	}

	for c in cases {
		tmx_box_case(t, c, alloc)
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Multi-hole grid plate: 60 x 40 x 8 with a 2 x 3 grid of r=2.5 through holes. The solid must
//    census as 12 faces (6 plane caps/walls + 6 cylindrical bores) and survive the export.
// ---------------------------------------------------------------------------------------------

@(test)
test_tmx_multi_hole_grid_plate :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tmx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 60.0
	D :: 40.0
	H :: 8.0
	R :: 2.5

	holes := [6]TBRep_Hole {
		{center = {15, 12}, radius = R},
		{center = {30, 12}, radius = R},
		{center = {45, 12}, radius = R},
		{center = {15, 28}, radius = R},
		{center = {30, 28}, radius = R},
		{center = {45, 28}, radius = R},
	}

	tag := "tmx_grid_plate"
	s, err, made := tbrep_make_plate_with_holes(tag, {0, 0, 0}, {W, D, H}, holes[:], TMX_HOLE_SEGS, alloc)
	testing.expectf(t, made, "%s: tbrep_make_plate_with_holes rejected the %v x %v x %v plate with 6 holes: %v", tag, W, D, H, err)
	if !made {
		return
	}
	testing.expectf(t, len(err) == 0, "%s: successful build must return an empty error, got %v", tag, err)
	defer tbrep_destroy(&s)

	counts := tbrep_face_counts(&s)
	testing.expectf(t, counts.total == 12, "%s: census reports %v faces, want 12 (6 plane + 6 cyl)", tag, counts.total)
	testing.expectf(t, counts.plane == 6, "%s: census reports %v plane faces, want 6", tag, counts.plane)
	testing.expectf(t, counts.cylinder == 6, "%s: census reports %v cylindrical faces, want 6", tag, counts.cylinder)
	testing.expectf(t, counts.nurbs == 0, "%s: census reports %v NURBS faces, want 0", tag, counts.nurbs)

	lo, hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expectf(t, bounds_ok, "%s: tbrep_analytic_bounds rejected the grid plate", tag)
	if bounds_ok {
		want_lo := [3]f64{0, 0, 0}
		want_hi := [3]f64{W, D, H}
		tmx_expect_bounds(t, lo, hi, want_lo, want_hi, tag)
	}

	m, stats, ok := tmx_roundtrip(t, &s, TMX_CURVED_GRID_RES, tag, alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_cyl == 6, "%s: export tessellated %v cylindrical faces, want 6", tag, stats.faces_cyl)
	testing.expectf(t, stats.faces_plane == 6, "%s: export tessellated %v planar faces, want 6", tag, stats.faces_plane)

	want_vol := W * D * H - 6.0 * math.PI * R * R * H
	rel := tmx_rel_err(m.volume_mm3, want_vol)
	testing.expectf(t, rel < 0.04, "%s: volume %v mm^3 deviates %v from analytic %v (limit 0.04)", tag, m.volume_mm3, rel, want_vol)
}

// ---------------------------------------------------------------------------------------------
// 3. Rounded-plate corner-radius sweep: 50 x 30 x 6 with a centred pair of r=2.5 holes across
//    corner radii {0, 2, 5, 10}. Every radius must build, census 2 bores, export cleanly and land
//    within 4% of the analytic volume helper tbrep_rounded_plate_with_holes_volume.
// ---------------------------------------------------------------------------------------------

@(test)
test_tmx_rounded_plate_corner_radii_sweep :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tmx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	W :: 50.0
	D :: 30.0
	H :: 6.0
	R :: 2.5

	holes := [2]TBRep_Hole {
		{center = {15, 15}, radius = R},
		{center = {35, 15}, radius = R},
	}

	radii := [4]f64{0.0, 2.0, 5.0, 10.0}
	tags := [4]string{"tmx_rounded_r0", "tmx_rounded_r2", "tmx_rounded_r5", "tmx_rounded_r10"}

	for i in 0 ..< len(radii) {
		tmx_rounded_case(t, tags[i], W, D, H, radii[i], holes[:], alloc)
	}
}
