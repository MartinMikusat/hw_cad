package sketch2d

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"

// Role: Differential checks for ir.Sketch discretization, loop triangulation, and DXF export.
// Wiring: Exercises src/sketch2d/discretize.odin against closed-form areas, Bezier midpoints,
// exact outer-minus-inner triangle areas, DXF group codes, and a tracking-allocator leak sweep.

@(private = "file")
test_loop_area :: proc(loop: [][2]f64) -> f64 {
	n := len(loop)
	if n < 3 {
		return 0
	}
	accum := 0.0
	for i in 0 ..< n {
		j := (i + 1) % n
		accum += loop[i][0] * loop[j][1] - loop[j][0] * loop[i][1]
	}
	return math.abs(accum) * 0.5
}

@(private = "file")
test_tri_area :: proc(tri: [3][2]f64) -> f64 {
	ux := tri[1][0] - tri[0][0]
	uy := tri[1][1] - tri[0][1]
	vx := tri[2][0] - tri[0][0]
	vy := tri[2][1] - tri[0][1]
	return math.abs(ux * vy - uy * vx) * 0.5
}

@(private = "file")
test_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// Rectangle 40x20 with a semicircular cap of radius 20 on top: area = W*H + 0.5*pi*R^2.
@(private = "file")
build_arc_rect_sketch :: proc(doc: ^ir.Document) -> ir.Sketch_Id {
	line_a := ir.document_add_pts_2d(doc, {{0, 0}, {40, 0}})
	line_b := ir.document_add_pts_2d(doc, {{40, 0}, {40, 20}})
	arc_center := ir.document_add_pts_2d(doc, {{20, 20}})
	line_c := ir.document_add_pts_2d(doc, {{0, 20}, {0, 0}})
	segs := []ir.Sketch_Seg{
		{kind = .Line, pts = line_a},
		{kind = .Line, pts = line_b},
		{
			kind = .Arc,
			pts = arc_center,
			params = {20, 0, math.PI, 0},
		},
		{kind = .Line, pts = line_c},
	}
	return ir.document_add_sketch(doc, "arc_rect", ir.PLANE_XY, true, segs)
}

@(test)
test_discretize_closed_rectangle_and_arc :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "arc_rect")
	defer ir.document_destroy(&doc)

	sk_id := build_arc_rect_sketch(&doc)
	loop, ok := discretize_sketch(&doc, sk_id)
	defer delete(loop, context.allocator)
	testing.expect(t, ok, "discretize_sketch failed for closed rectangle + semicircle")
	if !ok {
		return
	}
	testing.expect(t, len(loop) > 8, "arc was not tessellated")

	// Closing vertex must have been dropped for the closed sketch.
	testing.expect(t, loop[0] != loop[len(loop) - 1], "duplicate closing vertex was not removed")

	exact_area := 40.0 * 20.0 + 0.5 * math.PI * 20.0 * 20.0
	area := test_loop_area(loop)
	testing.expectf(
		t,
		math.abs(area - exact_area) <= 0.005 * exact_area,
		"area %.6f != exact %.6f",
		area,
		exact_area,
	)
}

@(test)
test_discretize_arc_chordal_bound :: proc(t: ^testing.T) {
	pts: [dynamic][2]f64
	defer delete(pts)
	discretize_arc({0, 0}, 10, 0, math.PI, 0.05, &pts)
	testing.expect(t, len(pts) >= 4, "arc segment count below the clamp minimum")
	for i in 1 ..< len(pts) {
		mid := [2]f64{(pts[i][0] + pts[i - 1][0]) * 0.5, (pts[i][1] + pts[i - 1][1]) * 0.5}
		// Sagitta = radius - distance(center, chord midpoint).
		sagitta := 10.0 - math.sqrt(mid[0] * mid[0] + mid[1] * mid[1])
		testing.expectf(t, sagitta <= 0.05 + 1e-9, "sagitta %.9f exceeds chordal tolerance", sagitta)
	}
	testing.expect(t, math.abs(pts[len(pts) - 1][0] + 10.0) < 1e-9, "arc end point is wrong")
}

// Runtime NaN/Inf so the tests never depend on compile-time folding of 0/0.
@(private = "file")
test_nan :: proc() -> f64 {
	zero := f64(0)
	return zero / zero
}

@(private = "file")
test_inf :: proc() -> f64 {
	zero := f64(0)
	return 1.0 / zero
}

@(private = "file")
test_count_occurrences :: proc(haystack, needle: string) -> int {
	if len(needle) == 0 {
		return 0
	}
	found := 0
	rest := haystack
	for {
		idx := strings.index(rest, needle)
		if idx < 0 {
			break
		}
		found += 1
		rest = rest[idx + len(needle):]
	}
	return found
}

// A 1 m-radius arc with a 0.05 mm chordal tolerance needs ~790 chords; the old 256-segment clamp
// silently produced ~0.48 mm of sagitta. Regression: the clamp must not bind before the tolerance.
@(test)
test_discretize_large_radius_arc_chordal :: proc(t: ^testing.T) {
	radius := 1.0e6
	chordal := 0.05
	sweep := 0.5

	pts: [dynamic][2]f64
	defer delete(pts)
	discretize_arc({0, 0}, radius, 0, sweep, chordal, &pts)

	testing.expect(t, len(pts) > 256, "large-radius arc was clamped before meeting chordal_mm")
	testing.expect(t, len(pts) <= ARC_MAX_SEGMENTS + 1, "arc segment count exceeded the clamp")

	n := len(pts) - 1
	if n <= 0 {
		return
	}
	// Analytic deflection bound: dtheta <= 2*acos(1 - chordal/r).
	limit := 2.0 * math.acos(1.0 - chordal / radius)
	testing.expectf(
		t,
		sweep / f64(n) <= limit * (1.0 + 1e-9),
		"angular step %.12e exceeds the deflection limit %.12e",
		sweep / f64(n),
		limit,
	)

	worst := 0.0
	for i in 1 ..< len(pts) {
		mid := [2]f64{(pts[i][0] + pts[i - 1][0]) * 0.5, (pts[i][1] + pts[i - 1][1]) * 0.5}
		sagitta := radius - math.sqrt(mid[0] * mid[0] + mid[1] * mid[1])
		worst = max(worst, sagitta)
	}
	// 1e-3 slack covers the ~1e-4 absolute precision of the 1e6-scale distance.
	testing.expectf(t, worst <= chordal + 1e-3, "worst sagitta %.9f exceeds chordal tolerance", worst)
}

@(test)
test_discretize_arc_rejects_invalid_inputs :: proc(t: ^testing.T) {
	nan := test_nan()
	inf := test_inf()

	pts: [dynamic][2]f64
	defer delete(pts)

	discretize_arc({0, 0}, nan, 0, math.PI, 0.05, &pts)
	discretize_arc({0, 0}, inf, 0, math.PI, 0.05, &pts)
	discretize_arc({nan, 0}, 10, 0, math.PI, 0.05, &pts)
	discretize_arc({0, inf}, 10, 0, math.PI, 0.05, &pts)
	discretize_arc({0, 0}, 10, nan, math.PI, 0.05, &pts)
	discretize_arc({0, 0}, 10, 0, inf, 0.05, &pts)
	discretize_arc({0, 0}, 10, 0, math.PI, nan, &pts)
	testing.expect_value(t, len(pts), 0)

	// Negative and zero radius must be rejected, never mirrored through the center.
	discretize_arc({0, 0}, -10, 0, math.PI, 0.05, &pts)
	discretize_arc({0, 0}, 0, 0, math.PI, 0.05, &pts)
	testing.expect_value(t, len(pts), 0)

	// The segment-count helper degenerates to a single chord for non-finite input.
	testing.expect_value(t, arc_segment_count(nan, math.PI, 0.05), 1)
	testing.expect_value(t, arc_segment_count(inf, math.PI, 0.05), 1)
	testing.expect_value(t, arc_segment_count(10, inf, 0.05), 1)

	// A valid arc still samples normally after the rejections.
	discretize_arc({0, 0}, 10, 0, math.PI, 0.05, &pts)
	testing.expect(t, len(pts) >= 4, "valid arc stopped sampling")
}

@(test)
test_discretize_spline_rejects_non_finite :: proc(t: ^testing.T) {
	nan := test_nan()
	pts: [dynamic][2]f64
	defer delete(pts)

	discretize_spline([][2]f64{{0, 0}, {nan, 1}, {2, 2}}, SPLINE_SEGS_PER_SPAN, &pts)
	testing.expect_value(t, len(pts), 0)

	// The stack-buffer path (quadratic, degree 2 <= 15) still yields span*degree + 1 samples.
	discretize_spline([][2]f64{{0, 0}, {1, 1}, {2, 0}}, SPLINE_SEGS_PER_SPAN, &pts)
	testing.expect_value(t, len(pts), SPLINE_SEGS_PER_SPAN * 2 + 1)
}

@(test)
test_discretize_closed_two_point_sketch_rejected :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "degenerate_closed")
	defer ir.document_destroy(&doc)

	line := ir.document_add_pts_2d(&doc, {{0, 0}, {10, 0}})
	segs := []ir.Sketch_Seg{{kind = .Line, pts = line}}

	closed_id := ir.document_add_sketch(&doc, "sliver", ir.PLANE_XY, true, segs)
	closed_loop, closed_ok := discretize_sketch(&doc, closed_id)
	defer delete(closed_loop, context.allocator)
	testing.expect(t, !closed_ok, "2-point closed sketch must be rejected")
	testing.expect_value(t, len(closed_loop), 0)

	// The same segment is a legitimate open polyline.
	open_id := ir.document_add_sketch(&doc, "open", ir.PLANE_XY, false, segs)
	open_loop, open_ok := discretize_sketch(&doc, open_id)
	defer delete(open_loop, context.allocator)
	testing.expect(t, open_ok, "2-point open sketch must still discretize")
	testing.expect_value(t, len(open_loop), 2)
}

@(test)
test_export_dxf_ascii_sanitizes_layer :: proc(t: ^testing.T) {
	loops := [][][2]f64{
		{{0, 0}, {10, 0}, {10, 10}},
	}
	dxf := export_dxf_ascii(loops, "PROFILE\n0\nLINE\n8\nEVIL\rX", true)
	defer delete(dxf, context.allocator)

	// Line breaks fold to `_`, so no injected group code survives.
	testing.expect(
		t,
		strings.contains(dxf, "8\nPROFILE_0_LINE_8_EVIL_X\n90\n3\n"),
		"layer name was not sanitized before being written",
	)
	testing.expect_value(t, test_count_occurrences(dxf, "LWPOLYLINE"), 1)
	testing.expect(t, !strings.contains(dxf, "\nLINE\n"), "layer newline injected a DXF group code")

	// Non-finite loops are skipped instead of corrupting the entity stream.
	nan := test_nan()
	poisoned := [][][2]f64{
		{{0, 0}, {nan, 0}, {10, 10}},
		{{1, 1}, {5, 1}, {5, 5}},
	}
	dxf_nan := export_dxf_ascii(poisoned, "0", true)
	defer delete(dxf_nan, context.allocator)
	testing.expect_value(t, test_count_occurrences(dxf_nan, "LWPOLYLINE"), 1)
	testing.expect(t, !strings.contains(dxf_nan, "nan"), "non-finite vertex was written to DXF")
}

@(test)
test_discretize_cubic_bezier :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "bezier")
	defer ir.document_destroy(&doc)

	ctrl_span := ir.document_add_pts_2d(&doc, {{0, 0}, {0, 100}, {100, 100}, {100, 0}})
	sk_id := ir.document_add_sketch(
		&doc,
		"bezier",
		ir.PLANE_XY,
		false,
		[]ir.Sketch_Seg{{kind = .Spline, pts = ctrl_span}},
	)
	loop, ok := discretize_sketch(&doc, sk_id)
	defer delete(loop, context.allocator)
	testing.expect(t, ok, "discretize_sketch failed for cubic spline")
	if !ok {
		return
	}
	testing.expect_value(t, len(loop), SPLINE_SEGS_PER_SPAN * 3 + 1)
	if len(loop) != SPLINE_SEGS_PER_SPAN * 3 + 1 {
		return
	}
	// Endpoints are reproduced exactly by de Casteljau.
	testing.expect_value(t, loop[0], [2]f64{0, 0})
	testing.expect_value(t, loop[len(loop) - 1], [2]f64{100, 0})

	// Analytic B(0.5) = (P0 + 3*P1 + 3*P2 + P3) / 8 = (50, 75).
	mid := loop[len(loop) / 2]
	testing.expectf(t, math.abs(mid[0] - 50.0) < 1e-9, "bezier midpoint x = %.9f", mid[0])
	testing.expectf(t, math.abs(mid[1] - 75.0) < 1e-9, "bezier midpoint y = %.9f", mid[1])
}

@(test)
test_triangulate_square_with_hole :: proc(t: ^testing.T) {
	loops := [][][2]f64{
		{{0, 0}, {40, 0}, {40, 40}, {0, 40}},
		{{10, 10}, {30, 10}, {30, 30}, {10, 30}},
	}
	tris, ok := triangulate_loops_mm(loops)
	defer delete(tris, context.allocator)
	testing.expect(t, ok, "triangulate_loops_mm failed for square with square hole")
	if !ok {
		return
	}
	total := 0.0
	for tri in tris {
		total += test_tri_area(tri)
	}
	// 40*40 - 20*20 = 1200 mm^2.
	testing.expectf(t, math.abs(total - 1200.0) < 1e-3, "triangle area %.9f != 1200", total)
}

@(test)
test_export_dxf_ascii :: proc(t: ^testing.T) {
	loops := [][][2]f64{
		{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}},
	}
	dxf := export_dxf_ascii(loops, "PROFILE", true)
	defer delete(dxf, context.allocator)

	testing.expect(t, strings.contains(dxf, "SECTION"), "missing SECTION")
	testing.expect(t, strings.contains(dxf, "HEADER"), "missing HEADER section")
	testing.expect(t, strings.contains(dxf, "$INSUNITS\n70\n4"), "missing $INSUNITS = 4 (mm)")
	testing.expect(t, strings.contains(dxf, "ENTITIES"), "missing ENTITIES section")
	testing.expect(t, strings.contains(dxf, "LWPOLYLINE"), "missing LWPOLYLINE entity")
	testing.expect(t, strings.contains(dxf, "8\nPROFILE"), "layer name was not written")
	testing.expect(t, strings.contains(dxf, "90\n5\n"), "vertex count group code 90 is wrong")
	testing.expect(t, strings.contains(dxf, "70\n1\n"), "closed flag group code 70 is wrong")
	testing.expect(t, strings.contains(dxf, "10\n0.000000\n20\n0.000000\n"), "missing first vertex")
	testing.expect(t, strings.contains(dxf, "EOF"), "missing EOF")
}

@(test)
test_discretize_pipeline_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer test_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "leaks", ir.DEFAULT_TOLERANCE, alloc)
	defer ir.document_destroy(&doc)

	sk_id := build_arc_rect_sketch(&doc)
	loop, ok := discretize_sketch(&doc, sk_id, ir.DEFAULT_TOLERANCE, alloc)
	defer delete(loop, alloc)
	testing.expect(t, ok, "discretize_sketch failed under tracking allocator")

	tris, tri_ok := triangulate_loops_mm([][][2]f64{loop}, ir.DEFAULT_TOLERANCE, alloc)
	defer delete(tris, alloc)
	testing.expect(t, tri_ok, "triangulate_loops_mm failed under tracking allocator")

	dxf := export_dxf_ascii([][][2]f64{loop}, "0", true, alloc)
	defer delete(dxf, alloc)
	testing.expect(t, len(dxf) > 0, "export_dxf_ascii returned an empty string")
}
