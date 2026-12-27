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
