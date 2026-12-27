// Role: Round-trip tests for export_nurbs_patch_step (freeform NURBS patch -> AP242 STEP).
// Wiring: nurbs.Surface -> export_nurbs_patch_step -> p21.parse -> tessellate_step_file, plus the
//         rejection guards that must hand back ("", false).
package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import "hwcad:mesh"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

// Grid resolution handed to tessellate_step_file; the quadratic arch needs enough isolines for the
// apex to survive as a tessellated vertex.
TBNXT_GRID_RES :: 12

// Reports every surviving allocation and bad free, then destroys the tracker. Runs inside the
// test's single defer (after all later defers have already released their resources).
@(private = "file")
tbnxt_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v from %v", entry.memory, entry.location)
	}
}

// Frees an exported document, skipping the empty string a rejecting exporter hands back so the
// tracking allocator never sees a zero-length free of a non-owned pointer.
@(private = "file")
tbnxt_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

// Asserts an exporter that must refuse its input hands back exactly ("", false).
@(private = "file")
tbnxt_expect_reject :: proc(t: ^testing.T, tag: string, step: string, ok: bool, alloc: mem.Allocator) {
	defer tbnxt_free_step(step, alloc)
	testing.expectf(t, !ok, "%s: export_nurbs_patch_step must reject this surface", tag)
	testing.expectf(t, len(step) == 0, "%s: rejecting exporter must return an empty string, got %v bytes", tag, len(step))
}

// Parses the exported document and tessellates it. The p21.File is released here because the
// tessellator only reads it during the call; the returned mesh is owned by the caller.
@(private = "file")
tbnxt_parse_tessellate :: proc(t: ^testing.T, step: string, tag: string, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, {}, false
	}

	tess_ok: bool
	m, stats, tess_ok = tessellate_step_file(&f, TBNXT_GRID_RES, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		return {}, {}, false
	}
	return m, stats, true
}

// Builds the 3x3 quadratic arch shared by tests 1 and 2: corners at z=0, center at z=5.
@(private = "file")
tbnxt_arched_ctrl :: proc() -> [9][3]f64 {
	return {
		{0, 0, 0}, {0, 5, 0}, {0, 10, 0},
		{5, 0, 0}, {5, 5, 5}, {5, 10, 0},
		{10, 0, 0}, {10, 5, 0}, {10, 10, 0},
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Polynomial quadratic patch: no weights => plain B_SPLINE_SURFACE_WITH_KNOTS, round-trips
//    through the STEP reader and tessellates to an arch above z=2.0.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnx_polynomial_quadratic_patch_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnxt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	knots := [6]f64{0, 0, 0, 1, 1, 1}
	ctrl := tbnxt_arched_ctrl()
	s := nurbs.Surface{
		deg_u = 2,
		deg_v = 2,
		nu = 3,
		nv = 3,
		knots_u = knots[:],
		knots_v = knots[:],
		ctrl = ctrl[:],
	}

	step, export_ok := export_nurbs_patch_step("tbnx_poly", &s, alloc)
	defer tbnxt_free_step(step, alloc)
	testing.expect(t, export_ok, "tbnx_poly: export_nurbs_patch_step rejected the polynomial quadratic patch")
	if !export_ok {
		return
	}
	testing.expect(t, strings.contains(step, "B_SPLINE_SURFACE_WITH_KNOTS"), "tbnx_poly: STEP document has no B_SPLINE_SURFACE_WITH_KNOTS entity")
	testing.expect(t, !strings.contains(step, "RATIONAL_B_SPLINE_SURFACE"), "tbnx_poly: polynomial patch must not be emitted as RATIONAL_B_SPLINE_SURFACE")

	m, stats, tess_ok := tbnxt_parse_tessellate(t, step, "tbnx_poly", alloc)
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbnx_poly: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_bspline == 1, "tbnx_poly: expected 1 B-spline face, got %v", stats.faces_bspline)
	testing.expectf(t, m.tri_count > 0, "tbnx_poly: tessellated mesh has no triangles")
	// With only the center control point (1,1) at z=5 and all 8 perimeter points at z=0,
	// the exact quadratic Bernstein peak at (0.5, 0.5) is 0.5 * 0.5 * 5.0 = 1.25.
	testing.expectf(t, math.abs(f64(m.bounds_max[2]) - 1.25) < 0.05, "tbnx_poly: tessellated arch peak z must match exact 1.25, got %.4f", f64(m.bounds_max[2]))
}

// ---------------------------------------------------------------------------------------------
// 2. Rational patch: center weight 2.0 => complex RATIONAL_B_SPLINE_SURFACE, still round-trips.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnx_rational_weighted_patch_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnxt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	knots := [6]f64{0, 0, 0, 1, 1, 1}
	ctrl := tbnxt_arched_ctrl()
	weights := [9]f64{1, 1, 1, 1, 2.0, 1, 1, 1, 1}
	s := nurbs.Surface{
		deg_u = 2,
		deg_v = 2,
		nu = 3,
		nv = 3,
		knots_u = knots[:],
		knots_v = knots[:],
		ctrl = ctrl[:],
		weights = weights[:],
	}

	step, export_ok := export_nurbs_patch_step("tbnx_rat", &s, alloc)
	defer tbnxt_free_step(step, alloc)
	testing.expect(t, export_ok, "tbnx_rat: export_nurbs_patch_step rejected the rational quadratic patch")
	if !export_ok {
		return
	}
	testing.expect(t, strings.contains(step, "RATIONAL_B_SPLINE_SURFACE"), "tbnx_rat: weighted patch must be emitted as RATIONAL_B_SPLINE_SURFACE")

	m, stats, tess_ok := tbnxt_parse_tessellate(t, step, "tbnx_rat", alloc)
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbnx_rat: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_bspline == 1, "tbnx_rat: expected 1 B-spline face, got %v", stats.faces_bspline)
	testing.expectf(t, m.tri_count > 0, "tbnx_rat: tessellated mesh has no triangles")
}

// ---------------------------------------------------------------------------------------------
// 3. Bilinear flat patch: degree-(1,1) 10x6 plane at z=3 must round-trip with exact bounds.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnx_bilinear_flat_patch_bounds :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnxt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	knots := [4]f64{0, 0, 1, 1}
	ctrl := [4][3]f64{
		{0, 0, 3}, {0, 6, 3},
		{10, 0, 3}, {10, 6, 3},
	}
	s := nurbs.Surface{
		deg_u = 1,
		deg_v = 1,
		nu = 2,
		nv = 2,
		knots_u = knots[:],
		knots_v = knots[:],
		ctrl = ctrl[:],
	}

	step, export_ok := export_nurbs_patch_step("tbnx_flat", &s, alloc)
	defer tbnxt_free_step(step, alloc)
	testing.expect(t, export_ok, "tbnx_flat: export_nurbs_patch_step rejected the bilinear patch")
	if !export_ok {
		return
	}

	m, stats, tess_ok := tbnxt_parse_tessellate(t, step, "tbnx_flat", alloc)
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbnx_flat: expected 0 skipped faces, got %v", stats.faces_skipped)

	want_min := [3]f64{0, 0, 3}
	want_max := [3]f64{10, 6, 3}
	for axis in 0 ..< 3 {
		got_min := f64(m.bounds_min[axis])
		got_max := f64(m.bounds_max[axis])
		testing.expectf(t, math.abs(got_min - want_min[axis]) <= 0.1, "tbnx_flat: bounds_min[%d] = %.4f, expected %.1f within 0.1", axis, got_min, want_min[axis])
		testing.expectf(t, math.abs(got_max - want_max[axis]) <= 0.1, "tbnx_flat: bounds_max[%d] = %.4f, expected %.1f within 0.1", axis, got_max, want_max[axis])
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Rejection guards: nil surface, mismatched knot length, non-monotone knots, negative weight,
//    and NaN control point must all return ("", false) without allocating.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnx_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnxt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	knots := [6]f64{0, 0, 0, 1, 1, 1}
	ctrl := tbnxt_arched_ctrl()

	// Nil surface.
	{
		step, ok := export_nurbs_patch_step("tbnx_nil", nil, alloc)
		tbnxt_expect_reject(t, "tbnx_nil", step, ok, alloc)
	}

	// Mismatched knot length (needs nu + deg_u + 1 == 6, supplied 5).
	{
		bad_knots := [5]f64{0, 0, 0, 1, 1}
		s := nurbs.Surface{
			deg_u = 2,
			deg_v = 2,
			nu = 3,
			nv = 3,
			knots_u = bad_knots[:],
			knots_v = knots[:],
			ctrl = ctrl[:],
		}
		step, ok := export_nurbs_patch_step("tbnx_bad_knot_len", &s, alloc)
		tbnxt_expect_reject(t, "tbnx_bad_knot_len", step, ok, alloc)
	}

	// Non-monotone U knots.
	{
		bad_knots := [6]f64{0, 0, 0, 0.7, 0.5, 1}
		s := nurbs.Surface{
			deg_u = 2,
			deg_v = 2,
			nu = 3,
			nv = 3,
			knots_u = bad_knots[:],
			knots_v = knots[:],
			ctrl = ctrl[:],
		}
		step, ok := export_nurbs_patch_step("tbnx_non_monotone", &s, alloc)
		tbnxt_expect_reject(t, "tbnx_non_monotone", step, ok, alloc)
	}

	// Negative weight.
	{
		bad_weights := [9]f64{1, 1, 1, 1, -1.0, 1, 1, 1, 1}
		s := nurbs.Surface{
			deg_u = 2,
			deg_v = 2,
			nu = 3,
			nv = 3,
			knots_u = knots[:],
			knots_v = knots[:],
			ctrl = ctrl[:],
			weights = bad_weights[:],
		}
		step, ok := export_nurbs_patch_step("tbnx_neg_weight", &s, alloc)
		tbnxt_expect_reject(t, "tbnx_neg_weight", step, ok, alloc)
	}

	// NaN control point.
	{
		bad_ctrl := tbnxt_arched_ctrl()
		bad_ctrl[4] = {5, 5, math.nan_f64()}
		s := nurbs.Surface{
			deg_u = 2,
			deg_v = 2,
			nu = 3,
			nv = 3,
			knots_u = knots[:],
			knots_v = knots[:],
			ctrl = bad_ctrl[:],
		}
		step, ok := export_nurbs_patch_step("tbnx_nan_ctrl", &s, alloc)
		tbnxt_expect_reject(t, "tbnx_nan_ctrl", step, ok, alloc)
	}
}
