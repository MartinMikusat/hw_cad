// Role: Evaluation-parity tests for export_nurbs_patch_step: rational cylinder and sphere patches,
//       a bicubic saddle, and degenerate-surface rejection through STEP parse, summary, and
//       tessellation.
// Wiring: nurbs constructors -> export_nurbs_patch_step -> p21.parse -> summarize_step_brep /
//         tessellate_step_file, all under mem.Tracking_Allocator.
package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import "hwcad:mesh"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

// Grid resolution handed to tessellate_step_file for every patch in this file.
TBNEP_GRID_RES :: 12

// Radial / implicit residual budget in millimetres for tessellated vertices; STEP writes nine
// significant digits and the tessellator evaluates the parsed B-spline directly.
TBNEP_SURFACE_TOL :: 0.05

// Reports every surviving allocation and bad free, then destroys the tracker. Runs inside the
// test's single defer (after all later defers have already released their resources).
@(private = "file")
tbnep_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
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
tbnep_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

// Asserts an exporter that must refuse its input hands back exactly ("", false).
@(private = "file")
tbnep_expect_reject :: proc(t: ^testing.T, tag: string, step: string, ok: bool, alloc: mem.Allocator) {
	defer tbnep_free_step(step, alloc)
	testing.expectf(t, !ok, "%s: export_nurbs_patch_step must reject this surface", tag)
	testing.expectf(t, len(step) == 0, "%s: rejecting exporter must return an empty string, got %v bytes", tag, len(step))
}

// True when every coordinate is finite (rejects NaN and +/-Inf).
@(private = "file")
tbnep_finite :: proc(p: [3]f64) -> bool {
	for x in p {
		if math.is_nan(x) || math.is_inf(x, 0) {
			return false
		}
	}
	return true
}

// Parses the exported document, summarizes its B-rep, and tessellates it. The p21.File is released
// here because the tessellator only reads it during the call; the returned mesh is caller-owned.
@(private = "file")
tbnep_parse_and_tessellate :: proc(
	t: ^testing.T,
	step: string,
	tag: string,
	alloc: mem.Allocator,
) -> (mesh.Tri_Mesh, STEP_Tess_Stats, STEP_Analytic_Summary, bool) {
	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, {}, {}, false
	}
	summary := summarize_step_brep(&f)
	m, stats, tess_ok := tessellate_step_file(&f, TBNEP_GRID_RES, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		return {}, {}, summary, false
	}
	return m, stats, summary, true
}

// ---------------------------------------------------------------------------------------------
// 1. Rational quarter-cylinder patch: exports as a complex RATIONAL_B_SPLINE_SURFACE with an
//    inline weight grid, summarizes as one B-spline surface and one face, and tessellates to
//    vertices within 0.05 mm of the source cylinder radius.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnep_rational_cylinder_patch_export_eval_parity :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnep_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	center := [3]f64{0, 0, 0}
	radius := 5.0
	height := 10.0
	// Quarter-circle arc extruded along +Z: a rational (2,1) cylindrical patch whose four corner
	// edges are distinct, unlike the full-turn surface_cylinder_rational patch.
	arc, arc_err := nurbs.curve_circle_arc(center, {1, 0, 0}, {0, 1, 0}, radius, 0, math.PI / 2, alloc)
	defer nurbs.curve_destroy(&arc)
	testing.expect_value(t, arc_err, nurbs.Basis_Error.None)
	if arc_err != .None {
		return
	}
	cyl, cyl_err := nurbs.surface_extrude(&arc, {0, 0, 1}, height, alloc)
	defer nurbs.surface_destroy(&cyl)
	testing.expect_value(t, cyl_err, nurbs.Basis_Error.None)
	if cyl_err != .None {
		return
	}

	step, export_ok := export_nurbs_patch_step("tbnep_cyl", &cyl, alloc)
	defer tbnep_free_step(step, alloc)
	testing.expect(t, export_ok, "tbnep_cyl: export_nurbs_patch_step rejected the rational cylinder patch")
	if !export_ok {
		return
	}
	testing.expect(t, strings.contains(step, "RATIONAL_B_SPLINE_SURFACE"), "tbnep_cyl: STEP document has no RATIONAL_B_SPLINE_SURFACE entity")
	// This exporter encodes rational weights inline in RATIONAL_B_SPLINE_SURFACE((...)) rather
	// than as a separate WEIGHTS_DATA entity; assert the weight grid is present in that part.
	testing.expect(t, strings.contains(step, "RATIONAL_B_SPLINE_SURFACE(("), "tbnep_cyl: RATIONAL_B_SPLINE_SURFACE must carry an inline weight grid")

	m, stats, summary, tess_ok := tbnep_parse_and_tessellate(t, step, "tbnep_cyl", alloc)
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, summary.bspline_surfaces == 1, "tbnep_cyl: expected 1 B-spline surface in summary, got %v", summary.bspline_surfaces)
	testing.expectf(t, summary.advanced_faces == 1, "tbnep_cyl: expected 1 advanced face in summary, got %v", summary.advanced_faces)
	testing.expectf(t, stats.faces_skipped == 0, "tbnep_cyl: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_bspline == 1, "tbnep_cyl: expected 1 B-spline face, got %v", stats.faces_bspline)
	testing.expectf(t, len(m.vx) > 0, "tbnep_cyl: tessellated mesh has no vertices")
	testing.expectf(t, m.tri_count > 0, "tbnep_cyl: tessellated mesh has no triangles")

	for i in 0 ..< len(m.vx) {
		p := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
		testing.expectf(t, tbnep_finite(p), "tbnep_cyl: vertex %d is non-finite: %v", i, p)
		if !tbnep_finite(p) {
			continue
		}
		radial := math.sqrt(p[0] * p[0] + p[1] * p[1])
		testing.expectf(t, math.abs(radial - radius) <= TBNEP_SURFACE_TOL, "tbnep_cyl: vertex %d radius %.6f differs from %.3f by more than %.2f mm", i, radial, radius, TBNEP_SURFACE_TOL)
		testing.expectf(t, p[2] >= -TBNEP_SURFACE_TOL && p[2] <= height + TBNEP_SURFACE_TOL, "tbnep_cyl: vertex %d z=%.6f is outside the patch height [0, %.1f]", i, p[2], height)
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Rational sphere patch: a mid-latitude quarter arc revolved a quarter turn avoids the poles
//    and closed seam, round-trips through STEP, and tessellates to vertices satisfying the exact
//    sphere implicit equation.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnep_rational_sphere_or_torus_patch_export_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnep_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	center := [3]f64{1, -2, 3}
	radius := 4.0
	axis := [3]f64{0, 0, 1}
	// The profile arc and the U sweep are both partial, so all four exported corners are distinct
	// and every patch sample lies on the same sphere centred at `center`.
	profile, profile_err := nurbs.curve_circle_arc(center, -axis, {1, 0, 0}, radius, math.PI / 4, math.PI / 2, alloc)
	defer nurbs.curve_destroy(&profile)
	testing.expect_value(t, profile_err, nurbs.Basis_Error.None)
	if profile_err != .None {
		return
	}
	patch, patch_err := nurbs.surface_revolve(&profile, center, axis, math.PI / 2, alloc)
	defer nurbs.surface_destroy(&patch)
	testing.expect_value(t, patch_err, nurbs.Basis_Error.None)
	if patch_err != .None {
		return
	}

	step, export_ok := export_nurbs_patch_step("tbnep_sphere", &patch, alloc)
	defer tbnep_free_step(step, alloc)
	testing.expect(t, export_ok, "tbnep_sphere: export_nurbs_patch_step rejected the rational sphere patch")
	if !export_ok {
		return
	}
	testing.expect(t, strings.contains(step, "RATIONAL_B_SPLINE_SURFACE"), "tbnep_sphere: STEP document has no RATIONAL_B_SPLINE_SURFACE entity")

	m, stats, _, tess_ok := tbnep_parse_and_tessellate(t, step, "tbnep_sphere", alloc)
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbnep_sphere: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_bspline == 1, "tbnep_sphere: expected 1 B-spline face, got %v", stats.faces_bspline)
	testing.expectf(t, len(m.vx) > 0, "tbnep_sphere: tessellated mesh has no vertices")
	testing.expectf(t, m.tri_count > 0, "tbnep_sphere: tessellated mesh has no triangles")

	implicit_tol := 2.0 * radius * TBNEP_SURFACE_TOL + TBNEP_SURFACE_TOL * TBNEP_SURFACE_TOL
	for i in 0 ..< len(m.vx) {
		p := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
		testing.expectf(t, tbnep_finite(p), "tbnep_sphere: vertex %d is non-finite: %v", i, p)
		if !tbnep_finite(p) {
			continue
		}
		q := p - center
		implicit := q[0] * q[0] + q[1] * q[1] + q[2] * q[2] - radius * radius
		testing.expectf(t, math.abs(implicit) <= implicit_tol, "tbnep_sphere: vertex %d (%.5f, %.5f, %.5f) has sphere implicit residual %.6f above %.6f", i, p[0], p[1], p[2], implicit, implicit_tol)
	}
}

// ---------------------------------------------------------------------------------------------
// 3. Bicubic saddle z = 0.02*x*y: a degree-(3,3) Bézier net reproduces the bilinear height field;
//    export -> parse -> tessellate vertices must match the formula within 1e-2 and the mesh AABB
//    must match [0,10] x [0,10] x [0,2].
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnep_bicubic_saddle_eval_and_bbox_parity :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnep_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	span := 10.0
	knots := [8]f64{0, 0, 0, 0, 1, 1, 1, 1}
	ctrl: [16][3]f64
	for iu in 0 ..< 4 {
		for iv in 0 ..< 4 {
			x := span * f64(iu) / 3.0
			y := span * f64(iv) / 3.0
			ctrl[iu * 4 + iv] = {x, y, 0.02 * x * y}
		}
	}
	s := nurbs.Surface{
		deg_u = 3,
		deg_v = 3,
		nu = 4,
		nv = 4,
		knots_u = knots[:],
		knots_v = knots[:],
		ctrl = ctrl[:],
	}

	step, export_ok := export_nurbs_patch_step("tbnep_saddle", &s, alloc)
	defer tbnep_free_step(step, alloc)
	testing.expect(t, export_ok, "tbnep_saddle: export_nurbs_patch_step rejected the bicubic saddle patch")
	if !export_ok {
		return
	}
	testing.expect(t, !strings.contains(step, "RATIONAL_B_SPLINE_SURFACE"), "tbnep_saddle: polynomial patch must not be emitted as RATIONAL_B_SPLINE_SURFACE")

	m, stats, _, tess_ok := tbnep_parse_and_tessellate(t, step, "tbnep_saddle", alloc)
	if !tess_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbnep_saddle: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_bspline == 1, "tbnep_saddle: expected 1 B-spline face, got %v", stats.faces_bspline)
	testing.expectf(t, len(m.vx) > 0, "tbnep_saddle: tessellated mesh has no vertices")
	testing.expectf(t, m.tri_count > 0, "tbnep_saddle: tessellated mesh has no triangles")

	for i in 0 ..< len(m.vx) {
		p := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
		testing.expectf(t, tbnep_finite(p), "tbnep_saddle: vertex %d is non-finite: %v", i, p)
		if !tbnep_finite(p) {
			continue
		}
		want_z := 0.02 * p[0] * p[1]
		testing.expectf(t, math.abs(p[2] - want_z) <= 1e-2, "tbnep_saddle: vertex %d (%.5f, %.5f, %.5f) differs from z=0.02*x*y=%.5f by more than 1e-2", i, p[0], p[1], p[2], want_z)
	}

	want_min := [3]f64{0, 0, 0}
	want_max := [3]f64{span, span, 0.02 * span * span}
	for axis in 0 ..< 3 {
		got_min := f64(m.bounds_min[axis])
		got_max := f64(m.bounds_max[axis])
		testing.expectf(t, math.abs(got_min - want_min[axis]) <= TBNEP_SURFACE_TOL, "tbnep_saddle: bounds_min[%d] = %.4f, expected %.4f within %.2f", axis, got_min, want_min[axis], TBNEP_SURFACE_TOL)
		testing.expectf(t, math.abs(got_max - want_max[axis]) <= TBNEP_SURFACE_TOL, "tbnep_saddle: bounds_max[%d] = %.4f, expected %.4f within %.2f", axis, got_max, want_max[axis], TBNEP_SURFACE_TOL)
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Rejection guards: nil/empty surfaces, a NaN control point, and zero/negative weights must
//    all return ("", false) without allocating.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbnep_nurbs_export_rejects_degenerate_surfaces :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbnep_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	knots := [6]f64{0, 0, 0, 1, 1, 1}
	ctrl := [9][3]f64{
		{0, 0, 0}, {0, 5, 0}, {0, 10, 0},
		{5, 0, 0}, {5, 5, 1}, {5, 10, 0},
		{10, 0, 0}, {10, 5, 0}, {10, 10, 0},
	}

	// Nil surface.
	{
		step, ok := export_nurbs_patch_step("tbnep_nil", nil, alloc)
		tbnep_expect_reject(t, "tbnep_nil", step, ok, alloc)
	}

	// Empty (uninitialized) surface.
	{
		empty: nurbs.Surface
		step, ok := export_nurbs_patch_step("tbnep_empty", &empty, alloc)
		tbnep_expect_reject(t, "tbnep_empty", step, ok, alloc)
	}

	// NaN control point.
	{
		bad_ctrl := ctrl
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
		step, ok := export_nurbs_patch_step("tbnep_nan_ctrl", &s, alloc)
		tbnep_expect_reject(t, "tbnep_nan_ctrl", step, ok, alloc)
	}

	// Zero weight.
	{
		bad_weights := [9]f64{1, 1, 1, 1, 0.0, 1, 1, 1, 1}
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
		step, ok := export_nurbs_patch_step("tbnep_zero_weight", &s, alloc)
		tbnep_expect_reject(t, "tbnep_zero_weight", step, ok, alloc)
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
		step, ok := export_nurbs_patch_step("tbnep_neg_weight", &s, alloc)
		tbnep_expect_reject(t, "tbnep_neg_weight", step, ok, alloc)
	}
}
