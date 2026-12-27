package sketch2d

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"

// Role: Extended differential/leak checks for the DXF export -> import path and multi-hole
// triangulation in `src/sketch2d`. Every `@(test)` proc owns a `mem.Tracking_Allocator` and
// verifies zero leaks and zero bad frees inside its first `defer`.

@(private = "file")
sdge_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for ptr, alloc in track.allocation_map {
		testing.expectf(t, false, "leaked %d bytes at %v", alloc.size, ptr)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v at %v", entry.memory, entry.location)
	}
}

// Signed shoelace area (mm^2): positive for CCW loops, negative for CW holes.
@(private = "file")
sdge_signed_area :: proc(loop: [][2]f64) -> f64 {
	n := len(loop)
	if n < 3 {
		return 0
	}
	accum := 0.0
	for i in 0 ..< n {
		j := (i + 1) % n
		accum += loop[i][0] * loop[j][1] - loop[j][0] * loop[i][1]
	}
	return accum * 0.5
}

@(private = "file")
sdge_tri_area :: proc(tri: [3][2]f64) -> f64 {
	ax, ay := tri[0][0], tri[0][1]
	bx, by := tri[1][0], tri[1][1]
	cx, cy := tri[2][0], tri[2][1]
	return math.abs((bx - ax) * (cy - ay) - (cx - ax) * (by - ay)) * 0.5
}

// Copies a DXF string into a caller-owned byte slice for `dxf_parse_bytes`.
@(private = "file")
sdge_doc_bytes :: proc(doc: string, alloc: mem.Allocator) -> []byte {
	out := make([]byte, len(doc), alloc)
	for i in 0 ..< len(doc) {
		out[i] = doc[i]
	}
	return out
}

// Samples a circle clockwise (negative angles) into `segs` points; caller owns the result.
@(private = "file")
sdge_circle_cw :: proc(cx, cy, r: f64, segs: int, alloc: mem.Allocator) -> [][2]f64 {
	out := make([][2]f64, segs, alloc)
	for i in 0 ..< segs {
		a := -2.0 * math.PI * f64(i) / f64(segs)
		out[i] = {cx + r * math.cos(a), cy + r * math.sin(a)}
	}
	return out
}

@(test)
test_sdge_multi_hole_dxf_roundtrip_area :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer { sdge_check_leaks(t, &track); mem.tracking_allocator_destroy(&track) }
	alloc := mem.tracking_allocator(&track)

	outer := [4][2]f64{{0, 0}, {80, 0}, {80, 50}, {0, 50}}
	holes := [4][4][2]f64{
		{{8, 8}, {8, 16}, {16, 16}, {16, 8}},
		{{28, 8}, {28, 16}, {36, 16}, {36, 8}},
		{{48, 8}, {48, 16}, {56, 16}, {56, 8}},
		{{68, 8}, {68, 16}, {76, 16}, {76, 8}},
	}
	loops := [5][][2]f64{outer[:], holes[0][:], holes[1][:], holes[2][:], holes[3][:]}

	doc := export_dxf_ascii(loops[:], "PROFILE", true, alloc)
	defer delete(doc, alloc)
	testing.expect(t, len(doc) > 0, "export_dxf_ascii returned an empty document")

	data := sdge_doc_bytes(doc, alloc)
	defer delete(data, alloc)

	res, err_msg, ok := dxf_parse_bytes(data, 32, alloc)
	defer dxf_import_destroy(&res)
	testing.expectf(t, ok, "dxf_parse_bytes rejected the 5-loop plate: %s", err_msg)
	if !ok {
		return
	}

	testing.expect_value(t, len(res.loops), 5)
	testing.expect_value(t, len(res.is_closed), 5)
	if len(res.loops) != 5 || len(res.is_closed) != 5 {
		return
	}

	for closed, i in res.is_closed {
		testing.expectf(t, closed, "loop %d was not closed after round trip", i)
	}

	net := 0.0
	for loop in res.loops {
		net += sdge_signed_area(loop)
	}
	want := 4000.0 - 4.0 * 64.0
	testing.expectf(t, math.abs(net - want) < 1e-2, "net area %.6f != %.6f", net, want)
}

@(test)
test_sdge_triangulate_multi_hole_area :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer { sdge_check_leaks(t, &track); mem.tracking_allocator_destroy(&track) }
	alloc := mem.tracking_allocator(&track)

	W :: 60.0
	D :: 40.0
	outer := [4][2]f64{{0, 0}, {W, 0}, {W, D}, {0, D}}
	hole_a := sdge_circle_cw(15.0, 20.0, 5.0, 96, alloc)
	defer delete(hole_a, alloc)
	hole_b := sdge_circle_cw(45.0, 20.0, 8.0, 128, alloc)
	defer delete(hole_b, alloc)

	loops := [3][][2]f64{outer[:], hole_a, hole_b}
	tris, ok := triangulate_loops_mm(loops[:], ir.DEFAULT_TOLERANCE, alloc)
	defer delete(tris, alloc)
	testing.expect(t, ok, "triangulate_loops_mm failed for outer + 2 circular holes")
	if !ok {
		return
	}
	testing.expect(t, len(tris) > 0, "triangulate_loops_mm returned no triangles")

	total := 0.0
	for tri in tris {
		total += sdge_tri_area(tri)
	}
	want := W * D - math.PI * (25.0 + 64.0)
	rel := math.abs(total - want) / want
	testing.expectf(t, rel < 0.02, "triangulated area %.6f != %.6f (relative error %.6f)", total, want, rel)
}

@(test)
test_sdge_invalid_dxf_import_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer { sdge_check_leaks(t, &track); mem.tracking_allocator_destroy(&track) }
	alloc := mem.tracking_allocator(&track)

	empty_data := sdge_doc_bytes("", alloc)
	defer delete(empty_data, alloc)
	empty_res, _, empty_ok := dxf_parse_bytes(empty_data, 32, alloc)
	defer dxf_import_destroy(&empty_res)
	testing.expect(t, !empty_ok, "empty input must be rejected")

	garbage_data := sdge_doc_bytes("not a dxf document\nhello world\n42\n", alloc)
	defer delete(garbage_data, alloc)
	garbage_res, _, garbage_ok := dxf_parse_bytes(garbage_data, 32, alloc)
	defer dxf_import_destroy(&garbage_res)
	testing.expect(t, !garbage_ok, "non-DXF garbage must be rejected")

	truncated_data := sdge_doc_bytes(
		"0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n90\n4\n70\n1\n10\n0.0\n",
		alloc,
	)
	defer delete(truncated_data, alloc)
	trunc_res, _, _ := dxf_parse_bytes(truncated_data, 32, alloc)
	defer dxf_import_destroy(&trunc_res)
}

@(test)
test_sdge_polygon_signed_area_winding :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer { sdge_check_leaks(t, &track); mem.tracking_allocator_destroy(&track) }

	ccw_outer := [4][2]f64{{0, 0}, {10, 0}, {10, 10}, {0, 10}}
	cw_hole := [4][2]f64{{2, 2}, {2, 6}, {6, 6}, {6, 2}}
	degenerate := [2][2]f64{{3, 3}, {7, 7}}

	outer_area := sdge_signed_area(ccw_outer[:])
	hole_area := sdge_signed_area(cw_hole[:])
	degenerate_area := sdge_signed_area(degenerate[:])

	testing.expectf(t, outer_area > 0, "CCW rectangle area %.6f must be positive", outer_area)
	testing.expectf(t, math.abs(outer_area - 100.0) < 1e-9, "CCW rectangle area %.6f != 100", outer_area)
	testing.expectf(t, hole_area < 0, "CW hole area %.6f must be negative", hole_area)
	testing.expectf(t, math.abs(hole_area + 16.0) < 1e-9, "CW hole area %.6f != -16", hole_area)
	testing.expect_value(t, degenerate_area, 0.0)
}
