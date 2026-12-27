package sketch2d

import "core:fmt"
import "core:math"
import "core:mem"
import "core:testing"

// Role: Differential checks for the pure-Odin ASCII DXF importer in dxf_import.odin.
// Wiring: round-trips export_dxf_ascii -> dxf_parse_bytes, then exercises synthetic DXF text with
// CIRCLE / ARC / LWPOLYLINE-bulge / chained LINE entities under $INSUNITS = 1 (inches), and
// finishes with rejection plus tracking-allocator leak sweeps on both the success and the
// failure path.

// Line-formatting scratch for building synthetic DXF documents without any heap allocation.
@(private = "file")
DXF_Test_Writer :: struct {
	buf: [8192]byte,
	pos: int,
}

@(private = "file")
dxf_test_raw :: proc(w: ^DXF_Test_Writer, text: string) {
	if w.pos >= len(w.buf) {
		return
	}
	w.pos += copy(w.buf[w.pos:], text)
}

@(private = "file")
dxf_test_pair :: proc(w: ^DXF_Test_Writer, code: int, value: string) {
	if w.pos >= len(w.buf) {
		return
	}
	written := fmt.bprintf(w.buf[w.pos:], "%d\n%s\n", code, value)
	w.pos += len(written)
}

@(private = "file")
dxf_test_f64 :: proc(w: ^DXF_Test_Writer, code: int, value: f64) {
	if w.pos >= len(w.buf) {
		return
	}
	written := fmt.bprintf(w.buf[w.pos:], "%d\n%.6f\n", code, value)
	w.pos += len(written)
}

@(private = "file")
dxf_test_area :: proc(loop: [][2]f64) -> f64 {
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
dxf_test_bbox :: proc(loop: [][2]f64) -> (lo: [2]f64, hi: [2]f64) {
	if len(loop) == 0 {
		return {}, {}
	}
	lo = loop[0]
	hi = loop[0]
	for p in loop {
		lo[0] = min(lo[0], p[0])
		lo[1] = min(lo[1], p[1])
		hi[0] = max(hi[0], p[0])
		hi[1] = max(hi[1], p[1])
	}
	return lo, hi
}

@(private = "file")
dxf_test_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// Copies an exported DXF string into a byte slice the importer can read. Caller owns the result.
@(private = "file")
dxf_test_bytes :: proc(doc: string) -> []byte {
	out := make([]byte, len(doc), context.allocator)
	copy(out, doc)
	return out
}

// A 40 x 30 plate with a 20 x 10 rectangular hole, both closed, exported then re-imported.
@(test)
test_dxf_roundtrip_export_import :: proc(t: ^testing.T) {
	loops := [][][2]f64{
		{{0, 0}, {40, 0}, {40, 30}, {0, 30}},
		{{10, 10}, {10, 20}, {30, 20}, {30, 10}},
	}
	dxf := export_dxf_ascii(loops, "PROFILE", true)
	defer delete(dxf, context.allocator)
	testing.expect(t, len(dxf) > 0, "export_dxf_ascii returned an empty document")

	data := dxf_test_bytes(dxf)
	defer delete(data, context.allocator)

	res, err_msg, ok := dxf_parse_bytes(data)
	defer dxf_import_destroy(&res)
	testing.expectf(t, ok, "dxf_parse_bytes rejected its own exporter's output: %s", err_msg)
	if !ok {
		return
	}

	testing.expect_value(t, res.stats.insunits, 4)
	testing.expect_value(t, res.stats.scale_to_mm, 1.0)
	testing.expect_value(t, res.stats.lwpolylines, len(loops))
	testing.expect_value(t, res.stats.lines, 0)
	testing.expect_value(t, res.stats.circles, 0)
	testing.expect_value(t, res.stats.arcs, 0)
	testing.expect_value(t, res.stats.loops_closed, len(loops))
	testing.expect_value(t, res.stats.loops_open, 0)
	testing.expect_value(t, len(res.loops), len(loops))
	testing.expect_value(t, len(res.is_closed), len(loops))

	for loop, i in res.loops {
		testing.expect_value(t, res.is_closed[i], true)
		testing.expect_value(t, len(loop), len(loops[i]))

		// Coordinates survive the %.6f DXF text round trip.
		for p, k in loop {
			if k >= len(loops[i]) {
				break
			}
			testing.expectf(
				t,
				math.abs(p[0] - loops[i][k][0]) < 1e-5 && math.abs(p[1] - loops[i][k][1]) < 1e-5,
				"loop %d vertex %d: imported (%f, %f) != exported (%f, %f)",
				i,
				k,
				p[0],
				p[1],
				loops[i][k][0],
				loops[i][k][1],
			)
		}

		want_lo, want_hi := dxf_test_bbox(loops[i])
		got_lo, got_hi := dxf_test_bbox(loop)
		testing.expectf(
			t,
			math.abs(got_lo[0] - want_lo[0]) < 1e-5 &&
			math.abs(got_lo[1] - want_lo[1]) < 1e-5 &&
			math.abs(got_hi[0] - want_hi[0]) < 1e-5 &&
			math.abs(got_hi[1] - want_hi[1]) < 1e-5,
			"loop %d bounding box changed: got (%f, %f)-(%f, %f)",
			i,
			got_lo[0],
			got_lo[1],
			got_hi[0],
			got_hi[1],
		)

		want_area := dxf_test_area(loops[i])
		got_area := dxf_test_area(loop)
		testing.expectf(
			t,
			math.abs(got_area - want_area) <= 1e-4 * want_area,
			"loop %d signed area %f != %f",
			i,
			got_area,
			want_area,
		)
	}
}

// $INSUNITS = 1 (inches) with a CIRCLE, an ARC, a bulged LWPOLYLINE and four loose LINE segments
// that must chain into one closed 1 in x 1 in square (25.4 mm x 25.4 mm).
@(test)
test_dxf_entities_and_insunits :: proc(t: ^testing.T) {
	w := DXF_Test_Writer{}
	dxf_test_pair(&w, 0, "SECTION")
	dxf_test_pair(&w, 2, "HEADER")
	dxf_test_pair(&w, 9, "$ACADVER")
	dxf_test_pair(&w, 1, "AC1015")
	dxf_test_pair(&w, 9, "$INSUNITS")
	dxf_test_pair(&w, 70, "1")
	dxf_test_pair(&w, 0, "ENDSEC")
	dxf_test_pair(&w, 0, "SECTION")
	dxf_test_pair(&w, 2, "ENTITIES")

	// CIRCLE r = 0.5 in centered at (3, 3) in.
	dxf_test_pair(&w, 0, "CIRCLE")
	dxf_test_pair(&w, 8, "PROFILE")
	dxf_test_f64(&w, 10, 3.0)
	dxf_test_f64(&w, 20, 3.0)
	dxf_test_f64(&w, 40, 0.5)

	// Quarter ARC r = 0.5 in centered at (3, 0) in, from 0 deg to 90 deg.
	dxf_test_pair(&w, 0, "ARC")
	dxf_test_pair(&w, 8, "PROFILE")
	dxf_test_f64(&w, 10, 3.0)
	dxf_test_f64(&w, 20, 0.0)
	dxf_test_f64(&w, 40, 0.5)
	dxf_test_f64(&w, 50, 0.0)
	dxf_test_f64(&w, 51, 90.0)

	// Open LWPOLYLINE with a positive bulge of 0.5 on its first vertex: the arc from (0, -2) to
	// (1, -2) must sag below the chord by |bulge| * chord / 2 = 0.25 in.
	dxf_test_pair(&w, 0, "LWPOLYLINE")
	dxf_test_pair(&w, 8, "PROFILE")
	dxf_test_pair(&w, 90, "2")
	dxf_test_pair(&w, 70, "0")
	dxf_test_f64(&w, 10, 0.0)
	dxf_test_f64(&w, 20, -2.0)
	dxf_test_f64(&w, 42, 0.5)
	dxf_test_f64(&w, 10, 1.0)
	dxf_test_f64(&w, 20, -2.0)

	// Four loose LINE entities forming the unit square, deliberately out of order and with mixed
	// orientations so the importer has to weld and chain them.
	dxf_test_pair(&w, 0, "LINE")
	dxf_test_f64(&w, 10, 0.0)
	dxf_test_f64(&w, 20, 0.0)
	dxf_test_f64(&w, 11, 1.0)
	dxf_test_f64(&w, 21, 0.0)

	dxf_test_pair(&w, 0, "LINE")
	dxf_test_f64(&w, 10, 1.0)
	dxf_test_f64(&w, 20, 1.0)
	dxf_test_f64(&w, 11, 1.0)
	dxf_test_f64(&w, 21, 0.0)

	dxf_test_pair(&w, 0, "LINE")
	dxf_test_f64(&w, 10, 0.0)
	dxf_test_f64(&w, 20, 1.0)
	dxf_test_f64(&w, 11, 1.0)
	dxf_test_f64(&w, 21, 1.0)

	dxf_test_pair(&w, 0, "LINE")
	dxf_test_f64(&w, 10, 0.0)
	dxf_test_f64(&w, 20, 0.0)
	dxf_test_f64(&w, 11, 0.0)
	dxf_test_f64(&w, 21, 1.0)

	dxf_test_pair(&w, 0, "ENDSEC")
	dxf_test_pair(&w, 0, "EOF")
	testing.expect(t, w.pos > 0 && w.pos < len(w.buf), "synthetic DXF overflowed the scratch buffer")

	res, err_msg, ok := dxf_parse_bytes(w.buf[:w.pos])
	defer dxf_import_destroy(&res)
	testing.expectf(t, ok, "dxf_parse_bytes rejected the synthetic DXF: %s", err_msg)
	if !ok {
		return
	}

	testing.expect_value(t, res.stats.insunits, 1)
	testing.expect_value(t, res.stats.scale_to_mm, 25.4)
	testing.expect_value(t, res.stats.circles, 1)
	testing.expect_value(t, res.stats.arcs, 1)
	testing.expect_value(t, res.stats.lwpolylines, 1)
	testing.expect_value(t, res.stats.lines, 4)
	testing.expect_value(t, res.stats.loops_closed, 2)
	testing.expect_value(t, res.stats.loops_open, 2)
	testing.expect_value(t, len(res.loops), 4)
	if len(res.loops) != 4 {
		return
	}

	// 0: CIRCLE, closed, 32 segments (arc_segs) with radius 0.5 in = 12.7 mm.
	circle := res.loops[0]
	testing.expect_value(t, res.is_closed[0], true)
	testing.expect_value(t, len(circle), 32)
	radius_mm := 0.5 * 25.4
	exact_area := math.PI * radius_mm * radius_mm
	circle_area := dxf_test_area(circle)
	testing.expectf(
		t,
		math.abs(circle_area - exact_area) <= 0.01 * exact_area,
		"circle area %f != pi * r_mm^2 = %f",
		circle_area,
		exact_area,
	)
	circle_lo, circle_hi := dxf_test_bbox(circle)
	testing.expectf(
		t,
		math.abs(circle_lo[0] - (3.0 - 0.5) * 25.4) < 1e-6 &&
		math.abs(circle_lo[1] - (3.0 - 0.5) * 25.4) < 1e-6 &&
		math.abs(circle_hi[0] - (3.0 + 0.5) * 25.4) < 1e-6 &&
		math.abs(circle_hi[1] - (3.0 + 0.5) * 25.4) < 1e-6,
		"circle bounding box scaled wrong: (%f, %f)-(%f, %f)",
		circle_lo[0],
		circle_lo[1],
		circle_hi[0],
		circle_hi[1],
	)

	// 1: ARC, open, counterclockwise from (3.5, 0) in to (3, 0.5) in.
	arc := res.loops[1]
	testing.expect_value(t, res.is_closed[1], false)
	// A quarter turn gets about arc_segs / 4 = 8 chords; only the endpoints are exact.
	testing.expectf(t, len(arc) >= 5 && len(arc) <= 33, "quarter ARC emitted %d points", len(arc))
	if len(arc) >= 2 {
		last := arc[len(arc) - 1]
		testing.expectf(
			t,
			math.abs(arc[0][0] - 3.5 * 25.4) < 1e-9 && math.abs(arc[0][1]) < 1e-9,
			"arc start %f, %f != (88.9, 0)",
			arc[0][0],
			arc[0][1],
		)
		testing.expectf(
			t,
			math.abs(last[0] - 3.0 * 25.4) < 1e-9 && math.abs(last[1] - 0.5 * 25.4) < 1e-9,
			"arc end %f, %f != (76.2, 12.7)",
			last[0],
			last[1],
		)
		// Counterclockwise sweep: every sample stays on the circle of radius 0.5 in.
		for p in arc {
			dx := p[0] - 3.0 * 25.4
			dy := p[1]
			testing.expectf(
				t,
				math.abs(math.sqrt(dx * dx + dy * dy) - radius_mm) < 1e-9,
				"arc sample (%f, %f) is not on the arc radius",
				p[0],
				p[1],
			)
		}
	}

	// 2: bulged LWPOLYLINE, open, sagging below the chord at (0, -2) in -> (1, -2) in.
	poly := res.loops[2]
	testing.expect_value(t, res.is_closed[2], false)
	testing.expect(t, len(poly) > 3, "bulge arc was not tessellated")
	if len(poly) > 3 {
		testing.expectf(
			t,
			math.abs(poly[0][0]) < 1e-9 && math.abs(poly[0][1] + 2.0 * 25.4) < 1e-9,
			"bulge arc must start at the first vertex, got (%f, %f)",
			poly[0][0],
			poly[0][1],
		)
		testing.expectf(
			t,
			math.abs(poly[len(poly) - 1][0] - 25.4) < 1e-9 &&
			math.abs(poly[len(poly) - 1][1] + 2.0 * 25.4) < 1e-9,
			"bulge arc must end at the second vertex, got (%f, %f)",
			poly[len(poly) - 1][0],
			poly[len(poly) - 1][1],
		)
		poly_lo, poly_hi := dxf_test_bbox(poly)
		chord_y := -2.0 * 25.4
		// Sagitta = |bulge| * chord / 2 = 0.25 in = 6.35 mm, on the far side of the chord.
		testing.expectf(
			t,
			math.abs(poly_lo[1] - (chord_y - 6.35)) < 0.2,
			"bulge sagitta reaches %f, want ~%f",
			poly_lo[1],
			chord_y - 6.35,
		)
		testing.expectf(
			t,
			poly_hi[1] <= chord_y + 1e-6,
			"positive bulge must stay on one side of the chord, max y %f",
			poly_hi[1],
		)
		for p in poly {
			testing.expectf(t, p[1] <= chord_y + 1e-6, "positive bulge point %f rose above the chord", p[1])
		}
	}

	// 3: the four LINE entities chained into one closed 25.4 mm square.
	square := res.loops[3]
	testing.expect_value(t, res.is_closed[3], true)
	testing.expect_value(t, len(square), 4)
	if len(square) == 4 {
		square_lo, square_hi := dxf_test_bbox(square)
		testing.expectf(
			t,
			math.abs(square_lo[0]) < 1e-9 &&
			math.abs(square_lo[1]) < 1e-9 &&
			math.abs(square_hi[0] - 25.4) < 1e-9 &&
			math.abs(square_hi[1] - 25.4) < 1e-9,
			"chained LINE square is (%f, %f)-(%f, %f), want 0..25.4 mm",
			square_lo[0],
			square_lo[1],
			square_hi[0],
			square_hi[1],
		)
		square_area := dxf_test_area(square)
		testing.expectf(t, math.abs(square_area - 25.4 * 25.4) < 1e-3, "square area %f != 645.16", square_area)
	}
}

// Empty and garbage inputs are rejected with a message, and neither the success nor the failure
// path leaks under a tracking allocator.
@(test)
test_dxf_rejects_empty_and_no_leaks :: proc(t: ^testing.T) {
	empty_res, empty_msg, empty_ok := dxf_parse_bytes(nil)
	defer dxf_import_destroy(&empty_res)
	testing.expect(t, !empty_ok, "empty input must be rejected")
	testing.expect(t, len(empty_msg) > 0, "empty input must come with an error message")
	testing.expect_value(t, len(empty_res.loops), 0)

	// Text that is not a DXF stream at all.
	junk := DXF_Test_Writer{}
	dxf_test_raw(&junk, "this is not a DXF file\nneither is this\n")
	junk_res, junk_msg, junk_ok := dxf_parse_bytes(junk.buf[:junk.pos])
	defer dxf_import_destroy(&junk_res)
	testing.expect(t, !junk_ok, "garbage input must be rejected")
	testing.expect(t, len(junk_msg) > 0, "garbage input must come with an error message")
	testing.expect_value(t, len(junk_res.loops), 0)

	// Structurally valid DXF with an empty ENTITIES section: zero geometry.
	no_geo := DXF_Test_Writer{}
	dxf_test_pair(&no_geo, 0, "SECTION")
	dxf_test_pair(&no_geo, 2, "ENTITIES")
	dxf_test_pair(&no_geo, 0, "ENDSEC")
	dxf_test_pair(&no_geo, 0, "EOF")
	no_geo_res, no_geo_msg, no_geo_ok := dxf_parse_bytes(no_geo.buf[:no_geo.pos])
	defer dxf_import_destroy(&no_geo_res)
	testing.expect(t, !no_geo_ok, "a DXF with no geometry must be rejected")
	testing.expect(t, len(no_geo_msg) > 0, "no-geometry input must come with an error message")

	// A circle with a non-numeric radius must not become a silently zero-radius entity.
	broken := DXF_Test_Writer{}
	dxf_test_pair(&broken, 0, "SECTION")
	dxf_test_pair(&broken, 2, "ENTITIES")
	dxf_test_pair(&broken, 0, "CIRCLE")
	dxf_test_pair(&broken, 10, "0.0")
	dxf_test_pair(&broken, 20, "0.0")
	dxf_test_pair(&broken, 40, "not_a_number")
	dxf_test_pair(&broken, 0, "ENDSEC")
	dxf_test_pair(&broken, 0, "EOF")
	broken_res, _, broken_ok := dxf_parse_bytes(broken.buf[:broken.pos])
	defer dxf_import_destroy(&broken_res)
	testing.expect(t, !broken_ok, "a CIRCLE with a corrupt radius must be rejected")

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer dxf_test_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	// Success path: CIRCLE + two LINEs in millimeters, all allocations through the tracker.
	good := DXF_Test_Writer{}
	dxf_test_pair(&good, 0, "SECTION")
	dxf_test_pair(&good, 2, "HEADER")
	dxf_test_pair(&good, 9, "$INSUNITS")
	dxf_test_pair(&good, 70, "4")
	dxf_test_pair(&good, 0, "ENDSEC")
	dxf_test_pair(&good, 0, "SECTION")
	dxf_test_pair(&good, 2, "ENTITIES")
	dxf_test_pair(&good, 0, "CIRCLE")
	dxf_test_f64(&good, 10, 0.0)
	dxf_test_f64(&good, 20, 0.0)
	dxf_test_f64(&good, 40, 5.0)
	dxf_test_pair(&good, 0, "LINE")
	dxf_test_f64(&good, 10, 10.0)
	dxf_test_f64(&good, 20, 0.0)
	dxf_test_f64(&good, 11, 20.0)
	dxf_test_f64(&good, 21, 0.0)
	dxf_test_pair(&good, 0, "LINE")
	dxf_test_f64(&good, 10, 20.0)
	dxf_test_f64(&good, 20, 0.0)
	dxf_test_f64(&good, 11, 20.0)
	dxf_test_f64(&good, 21, 10.0)
	dxf_test_pair(&good, 0, "ENDSEC")
	dxf_test_pair(&good, 0, "EOF")

	leak_res, leak_msg, leak_ok := dxf_parse_bytes(good.buf[:good.pos], 32, alloc)
	testing.expectf(t, leak_ok, "tracked import failed: %s", leak_msg)
	testing.expect_value(t, leak_res.stats.scale_to_mm, 1.0)
	testing.expect_value(t, len(leak_res.loops), 2)
	testing.expect_value(t, len(leak_res.is_closed), 2)
	dxf_import_destroy(&leak_res)
	testing.expect_value(t, len(leak_res.loops), 0)
	testing.expect_value(t, len(leak_res.is_closed), 0)

	// Failure path: the rejected document must free everything it touched.
	fail_res, _, fail_ok := dxf_parse_bytes(broken.buf[:broken.pos], 32, alloc)
	testing.expect(t, !fail_ok, "corrupt CIRCLE must be rejected")
	dxf_import_destroy(&fail_res)
}
