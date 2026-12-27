package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Adversarial parity tests for the UV trim classifier and the compacted trimmed
// grid tessellator (src/nurbs/trim.odin).
// The `tp_` prefix keeps these names distinct from the test_trim_* suite.

TP_TWO_PI :: 2 * math.PI

// Local stack arrays replace tp_flat_surface so slices never outlive a callee frame.

// 1) Outer frame [0,10]^2 with hole [2,8]^2 and island [4,6]^2 inside the hole.
// Explicit holes flip coverage to +1 / -1 per loop, so the island must restore
// interior coverage while the moat between hole and island stays outside.
@(test)
test_tp_outer_hole_island_nesting :: proc(t: ^testing.T) {
	loops := [3]Trim_Loop_2D {
		trim_loop_make({{0, 0}, {10, 0}, {10, 10}, {0, 10}}, false),
		trim_loop_make({{2, 2}, {2, 8}, {8, 8}, {8, 2}}, true),
		trim_loop_make({{4, 4}, {6, 4}, {6, 6}, {4, 6}}, false),
	}
	defer {
		for &loop in loops { trim_loop_destroy(&loop) }
	}
	for &loop in loops {
		testing.expect(t, trim_loop_usable(&loop))
	}
	ts := Trimmed_Surface {
		loops = loops[:],
		tol   = 1e-12,
	}

	inside := [5][2]f64{{5, 5}, {1, 1}, {1, 5}, {9.5, 5}, {5, 9.5}}
	for uv in inside {
		testing.expectf(
			t,
			trimmed_surface_classify(&ts, uv) == .Inside,
			"uv %v must be inside the trimmed face",
			uv,
		)
	}
	// Hole moat: inside the outer frame, inside the hole, outside the island.
	outside := [5][2]f64{{3, 3}, {7, 5}, {5, 3}, {11, 11}, {-0.5, 5}}
	for uv in outside {
		testing.expectf(
			t,
			trimmed_surface_classify(&ts, uv) == .Outside,
			"uv %v must be outside the trimmed face",
			uv,
		)
	}
	// Boundaries of all three loops report On_Boundary, never Inside/Outside.
	boundary := [7][2]f64{{4, 5}, {5, 6}, {6, 5}, {2, 5}, {8, 5}, {0, 5}, {10, 10}}
	for uv in boundary {
		testing.expectf(
			t,
			trimmed_surface_classify(&ts, uv) == .On_Boundary,
			"uv %v must sit on a trim boundary",
			uv,
		)
	}
	// Corners of the island and of the outer frame are boundary hits too.
	for uv in ([2][2]f64{{4, 4}, {6, 6}}) {
		testing.expectf(
			t,
			trimmed_surface_classify(&ts, uv) == .On_Boundary,
			"corner %v must sit on a trim boundary",
			uv,
		)
	}
	// Explicit hole bookkeeping must not change the visible answer: without the
	// marking the same nesting resolves through depth parity (2 -> 0 for the
	// moat, 3 -> 1 for the island) instead of +1/-1 coverage.
	loops[1].is_hole = false
	testing.expect(t, trimmed_surface_classify(&ts, {5, 5}) == .Inside)
	loops[1].is_hole = true
	testing.expect(t, trimmed_surface_classify(&ts, {5, 5}) == .Inside)
	testing.expect(t, trimmed_surface_classify(&ts, {3, 3}) == .Outside)
}

// 2) Periodic U domain [0, 2*pi] with a loop straddling the u = 0 / 2*pi seam.
// Both images of the seam (u = 0.05 and u = 2*pi - 0.05) must classify the same.
@(test)
test_tp_periodic_seam_wrap :: proc(t: ^testing.T) {
	ku_p := [4]f64{0, 0, TP_TWO_PI, TP_TWO_PI}
	kv_p := [4]f64{0, 0, TP_TWO_PI, TP_TWO_PI}
	cp_p := [4][3]f64{{0, 0, 0}, {0, TP_TWO_PI, 0}, {TP_TWO_PI, 0, 0}, {TP_TWO_PI, TP_TWO_PI, 0}}
	s := Surface{deg_u = 1, deg_v = 1, nu = 2, nv = 2, knots_u = ku_p[:], knots_v = kv_p[:], ctrl = cp_p[:]}
	loops := [1]Trim_Loop_2D {
		// Stored unwrapped across the seam: u in [-0.5, 0.5].
		trim_loop_make({{-0.5, 2.5}, {0.5, 2.5}, {0.5, 3.5}, {-0.5, 3.5}}, false),
	}
	defer {
		for &loop in loops { trim_loop_destroy(&loop) }
	}
	ts := Trimmed_Surface {
		surf       = &s,
		loops      = loops[:],
		u_min      = 0,
		u_max      = TP_TWO_PI,
		v_min      = 0,
		v_max      = TP_TWO_PI,
		u_periodic = true,
		tol        = 1e-9,
	}
	period := trimmed_surface_period(&ts)
	testing.expect(t, math.abs(period[0] - TP_TWO_PI) <= 1e-12)
	testing.expect(t, period[1] == 0)

	near_zero := [2]f64{0.05, 3.0}
	near_top := [2]f64{TP_TWO_PI - 0.05, 3.0}
	testing.expectf(t, trimmed_surface_classify(&ts, near_zero) == .Inside, "seam low image")
	testing.expectf(t, trimmed_surface_classify(&ts, near_top) == .Inside, "seam high image")
	// Symmetry holds through the single-loop periodic classifier as well.
	testing.expect(t, trim_loop_periodic_classify(&loops[0], near_zero, period, 1e-9) == .Inside)
	testing.expect(t, trim_loop_periodic_classify(&loops[0], near_top, period, 1e-9) == .Inside)

	// The loop edge at u = 0.5 is the same physical edge seen from either side.
	testing.expect(t, trimmed_surface_classify(&ts, {0.5, 3.0}) == .On_Boundary)
	testing.expect(t, trimmed_surface_classify(&ts, {1.0, 3.0}) == .Outside)
	testing.expect(t, trimmed_surface_classify(&ts, {math.PI, 3.0}) == .Outside)
	testing.expect(t, trimmed_surface_classify(&ts, {0.05, 1.0}) == .Outside)

	// Without the periodic flag only the unwrapped image is probed, so the high
	// seam image must fall outside: that is exactly what wrapping fixes.
	ts.u_periodic = false
	testing.expect(t, trim_loop_periodic_classify(&loops[0], near_zero, {}, 1e-9) == .Inside)
	testing.expect(t, trimmed_surface_classify(&ts, near_zero) == .Inside)
	testing.expect(t, trimmed_surface_classify(&ts, near_top) == .Outside)
}

// 3) Tessellating a flat square with the [2,8]^2 hole removed must drop the grid
// cells that sit inside the hole, keep every centroid out of it, and produce only
// finite vertices. Grid lines land on the hole edges (10x10 cells over [0,10]^2).
@(test)
test_tp_trimmed_grid_compaction :: proc(t: ^testing.T) {
	ku := [4]f64{0, 0, 10, 10}
	kv := [4]f64{0, 0, 10, 10}
	cp := [4][3]f64{{0, 0, 0}, {0, 10, 0}, {10, 0, 0}, {10, 10, 0}}
	s := Surface{deg_u = 1, deg_v = 1, nu = 2, nv = 2, knots_u = ku[:], knots_v = kv[:], ctrl = cp[:]}
	loops := [2]Trim_Loop_2D {
		trim_loop_make({{0, 0}, {10, 0}, {10, 10}, {0, 10}}, false),
		trim_loop_make({{2, 2}, {2, 8}, {8, 8}, {8, 2}}, true),
	}
	defer {
		for &loop in loops { trim_loop_destroy(&loop) }
	}
	ts := Trimmed_Surface {
		surf  = &s,
		loops = loops[:],
		u_max = 10,
		v_max = 10,
		tol   = 1e-12,
	}
	nu, nv := 10, 10
	full_tris := 2 * nu * nv

	verts, norms, tris, ok := trimmed_surface_tessellate(&ts, nu, nv)
	defer delete(verts)
	defer delete(norms)
	defer delete(tris)
	testing.expect(t, ok)
	if !ok { return }

	testing.expectf(
		t,
		len(tris) < full_tris,
		"trimmed tri count %v must be < untrimmed %v",
		len(tris),
		full_tris,
	)
	testing.expect(t, len(tris) > 0)
	testing.expect(t, len(norms) == len(verts))
	// 36 of the 100 cells lie strictly inside the hole.
	testing.expectf(t, len(tris) == 2 * (100 - 36), "unexpected kept cell count: %v tris", len(tris))

	for v in verts {
		testing.expect(t, trim_is_finite(v[0]) && trim_is_finite(v[1]) && trim_is_finite(v[2]))
	}
	for n in norms {
		testing.expect(t, trim_is_finite(n[0]) && trim_is_finite(n[1]) && trim_is_finite(n[2]))
	}

	for tri in tris {
		for idx in tri {
			testing.expectf(t, int(idx) < len(verts), "index %v out of range (%v)", idx, len(verts))
		}
		a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
		center := (a + b + c) / 3.0
		uv := [2]f64{center[0], center[1]}
		testing.expectf(
			t,
			trim_loop_classify(&loops[1], uv, 0) != .Inside,
			"triangle centroid %v lies inside the hole",
			uv,
		)
		testing.expectf(
			t,
			trimmed_surface_classify(&ts, uv) != .Outside,
			"triangle centroid %v lies outside the trimmed face",
			uv,
		)
	}
}

// 4) The whole trim pipeline must be leak-free: construction, classification and
// compacted tessellation under a Tracking_Allocator, with the temp allocator also
// routed through it so the tessellator's scratch slices are accounted for.
@(test)
test_tp_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expectf(
			t,
			len(tracker.allocation_map) == 0,
			"%v allocations leaked",
			len(tracker.allocation_map),
		)
		testing.expectf(
			t,
			len(tracker.bad_free_array) == 0,
			"%v bad frees reported",
			len(tracker.bad_free_array),
		)
		mem.tracking_allocator_destroy(&tracker)
	}

	alloc := mem.tracking_allocator(&tracker)
	// The tessellator allocates its scratch parameter slices from the temp
	// allocator, so route that through the tracker as well (restored below) and
	// every temporary is then both accounted for and freed.
	previous_temp := context.temp_allocator
	context.temp_allocator = alloc
	defer context.temp_allocator = previous_temp

	ku := [4]f64{0, 0, 10, 10}
	kv := [4]f64{0, 0, 10, 10}
	cp := [4][3]f64{{0, 0, 0}, {0, 10, 0}, {10, 0, 0}, {10, 10, 0}}
	s := Surface{deg_u = 1, deg_v = 1, nu = 2, nv = 2, knots_u = ku[:], knots_v = kv[:], ctrl = cp[:]}
	loops := [3]Trim_Loop_2D {
		trim_loop_make({{0, 0}, {10, 0}, {10, 10}, {0, 10}}, false, alloc),
		trim_loop_make({{2, 2}, {2, 8}, {8, 8}, {8, 2}}, true, alloc),
		trim_loop_make({{4, 4}, {6, 4}, {6, 6}, {4, 6}}, false, alloc),
	}
	defer {
		for &loop in loops { trim_loop_destroy(&loop, alloc) }
	}
	ts := Trimmed_Surface {
		surf  = &s,
		loops = loops[:],
		u_max = 10,
		v_max = 10,
		tol   = 1e-10,
	}

	testing.expect(t, trimmed_surface_classify(&ts, {5, 5}) == .Inside)
	testing.expect(t, trimmed_surface_classify(&ts, {3, 3}) == .Outside)
	testing.expect(t, trimmed_surface_classify(&ts, {0, 5}) == .On_Boundary)

	verts, norms, tris, ok := trimmed_surface_tessellate(&ts, 8, 8, alloc)
	defer delete(verts, alloc)
	defer delete(norms, alloc)
	defer delete(tris, alloc)
	testing.expect(t, ok)
	testing.expect(t, len(tris) > 0 && len(tris) < 2 * 8 * 8)
	testing.expect(t, len(verts) == len(norms))

	// Rejected work must not leave partial allocations behind either.
	stale := Trimmed_Surface {
		surf  = &s,
		loops = loops[:],
		u_max = 11,
		v_max = 10,
		tol   = 1e-10,
	}
	_, _, _, rejected := trimmed_surface_tessellate(&stale, 8, 8, alloc)
	testing.expect(t, !rejected)
	testing.expect(t, len(tracker.allocation_map) > 0)
}
