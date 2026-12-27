package sketch2d

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// Role: Round-trip fidelity + zero-leak checks for the pure-Odin DXF layer, wiring
// `export_dxf_ascii` (discretize.odin) straight into `dxf_parse_bytes` (dxf_import.odin).
// Wiring: every `@(test)` proc owns a `mem.Tracking_Allocator`, hands it to a `dxfr_*` body helper
// and only inspects the tracker after that helper has returned, so every `defer`d free has already
// run and a leak is reported as a real assertion failure instead of a teardown artifact.

// Signed shoelace area (mm^2): positive for CCW loops, negative for CW holes. This is the same
// invariant the exporter and the importer both promise to preserve, so it doubles as a winding test.
@(private = "file")
dxfr_signed_area :: proc(loop: [][2]f64) -> f64 {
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
dxfr_bbox :: proc(loop: [][2]f64) -> (lo: [2]f64, hi: [2]f64) {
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

// Worst-case absolute corner deviation between two loops' bounding boxes, in millimeters.
@(private = "file")
dxfr_bbox_delta :: proc(a: [][2]f64, b: [][2]f64) -> f64 {
	if len(a) == 0 || len(b) == 0 {
		// No geometry at all on one side: report an unbounded deviation instead of a false pass.
		return 1e300
	}
	a_lo, a_hi := dxfr_bbox(a)
	b_lo, b_hi := dxfr_bbox(b)
	dx := max(math.abs(a_lo[0] - b_lo[0]), math.abs(a_hi[0] - b_hi[0]))
	dy := max(math.abs(a_lo[1] - b_lo[1]), math.abs(a_hi[1] - b_hi[1]))
	return max(dx, dy)
}

@(private = "file")
dxfr_dist :: proc(a: [2]f64, b: [2]f64) -> f64 {
	dx := a[0] - b[0]
	dy := a[1] - b[1]
	return math.sqrt(dx * dx + dy * dy)
}

// Asserts identical vertex counts and per-vertex Euclidean deviation within `tol` mm. The exporter
// writes `%.6f` coordinates, so a faithful round trip is bounded by the text precision, never by
// the geometry.
@(private = "file")
dxfr_expect_loop_parity :: proc(t: ^testing.T, label: string, got: [][2]f64, want: [][2]f64, tol: f64) {
	testing.expectf(t, len(got) == len(want), "%s: vertex count %d != %d", label, len(got), len(want))
	if len(got) != len(want) {
		return
	}
	worst := 0.0
	worst_at := 0
	for p, i in got {
		d := dxfr_dist(p, want[i])
		if d > worst {
			worst = d
			worst_at = i
		}
	}
	testing.expectf(
		t,
		worst <= tol,
		"%s: vertex %d deviates by %.9f mm (limit %.9f mm)",
		label,
		worst_at,
		worst,
		tol,
	)
}

// Copies an exported DXF string into the byte slice the importer reads. Caller owns the result.
@(private = "file")
dxfr_bytes :: proc(doc: string, alloc: mem.Allocator) -> []byte {
	out := make([]byte, len(doc), alloc)
	copy(out, doc)
	return out
}

// 60 x 40 mm CCW plate with a centered, clockwise 10 mm-radius hole sampled into exactly 64 points.
@(private = "file")
dxfr_rect_and_hole :: proc(t: ^testing.T, alloc: mem.Allocator) {
	rect := [4][2]f64{{0, 0}, {60, 0}, {60, 40}, {0, 40}}

	hole := make([][2]f64, 64, alloc)
	defer delete(hole, alloc)
	for i in 0 ..< 64 {
		// Negative angles sample the hole clockwise, the opposite winding to the outline.
		a := -2.0 * math.PI * f64(i) / 64.0
		hole[i] = {30.0 + 10.0 * math.cos(a), 20.0 + 10.0 * math.sin(a)}
	}

	loops := [2][][2]f64{rect[:], hole}
	doc := export_dxf_ascii(loops[:], "PROFILE", true, alloc)
	defer delete(doc, alloc)
	testing.expect(t, len(doc) > 0, "export_dxf_ascii returned an empty document")

	data := dxfr_bytes(doc, alloc)
	defer delete(data, alloc)

	res, err_msg, ok := dxf_parse_bytes(data, 32, alloc)
	defer dxf_import_destroy(&res)
	testing.expectf(t, ok, "dxf_parse_bytes rejected an exported plate-and-hole: %s", err_msg)
	if !ok {
		return
	}

	testing.expect_value(t, res.stats.insunits, 4)
	testing.expect_value(t, res.stats.scale_to_mm, 1.0)
	testing.expect_value(t, res.stats.lwpolylines, 2)
	testing.expect_value(t, res.stats.lines, 0)
	testing.expect_value(t, res.stats.loops_closed, 2)
	testing.expect_value(t, res.stats.loops_open, 0)
	testing.expect_value(t, len(res.loops), 2)
	testing.expect_value(t, len(res.is_closed), 2)
	if len(res.loops) != 2 || len(res.is_closed) != 2 {
		return
	}

	// Closed loops are adopted in entity order and do not repeat their first vertex.
	testing.expect_value(t, res.is_closed[0], true)
	testing.expect_value(t, res.is_closed[1], true)
	testing.expect_value(t, len(res.loops[0]), 4)
	testing.expect_value(t, len(res.loops[1]), 64)

	dxfr_expect_loop_parity(t, "plate outline", res.loops[0], rect[:], 1e-4)
	dxfr_expect_loop_parity(t, "hole", res.loops[1], hole, 1e-4)

	rect_bbox := dxfr_bbox_delta(res.loops[0], rect[:])
	hole_bbox := dxfr_bbox_delta(res.loops[1], hole)
	testing.expectf(t, rect_bbox < 1e-4, "plate bounding box drifted by %.9f mm", rect_bbox)
	testing.expectf(t, hole_bbox < 1e-4, "hole bounding box drifted by %.9f mm", hole_bbox)

	want_rect_area := dxfr_signed_area(rect[:])
	got_rect_area := dxfr_signed_area(res.loops[0])
	want_hole_area := dxfr_signed_area(hole)
	got_hole_area := dxfr_signed_area(res.loops[1])
	testing.expectf(
		t,
		math.abs(got_rect_area - want_rect_area) < 1e-3,
		"plate signed area %f != %f",
		got_rect_area,
		want_rect_area,
	)
	testing.expectf(
		t,
		math.abs(got_hole_area - want_hole_area) < 1e-3,
		"hole signed area %f != %f",
		got_hole_area,
		want_hole_area,
	)
	testing.expect(t, got_rect_area > 0, "CCW outline must keep its positive winding after a round trip")
	testing.expect(t, got_hole_area < 0, "CW hole must keep its negative winding after a round trip")
}

// A 60 x 40 mm outer profile with a 40 x 25 mm cutout: a concave 6-vertex L-bracket, area 1400 mm^2.
@(private = "file")
dxfr_l_bracket :: proc(t: ^testing.T, alloc: mem.Allocator) {
	bracket := [6][2]f64{{0, 0}, {60, 0}, {60, 40}, {40, 40}, {40, 15}, {0, 15}}
	want_area := 1400.0
	testing.expectf(
		t,
		math.abs(dxfr_signed_area(bracket[:]) - want_area) < 1e-9,
		"test fixture area %f != %f",
		dxfr_signed_area(bracket[:]),
		want_area,
	)

	loops := [1][][2]f64{bracket[:]}
	doc := export_dxf_ascii(loops[:], "LBRACKET", true, alloc)
	defer delete(doc, alloc)
	testing.expect(t, len(doc) > 0, "export_dxf_ascii returned an empty document")

	data := dxfr_bytes(doc, alloc)
	defer delete(data, alloc)

	res, err_msg, ok := dxf_parse_bytes(data, 32, alloc)
	defer dxf_import_destroy(&res)
	testing.expectf(t, ok, "dxf_parse_bytes rejected an exported L-bracket: %s", err_msg)
	if !ok {
		return
	}

	testing.expect_value(t, len(res.loops), 1)
	testing.expect_value(t, len(res.is_closed), 1)
	testing.expect_value(t, res.stats.loops_closed, 1)
	testing.expect_value(t, res.stats.loops_open, 0)
	testing.expect_value(t, res.stats.lwpolylines, 1)
	if len(res.loops) != 1 || len(res.is_closed) != 1 {
		return
	}
	testing.expect_value(t, res.is_closed[0], true)
	// A concave profile must survive verbatim: no welding, no extra vertices on the inner corner.
	testing.expect_value(t, len(res.loops[0]), 6)

	dxfr_expect_loop_parity(t, "L-bracket", res.loops[0], bracket[:], 1e-4)

	bbox := dxfr_bbox_delta(res.loops[0], bracket[:])
	testing.expectf(t, bbox < 1e-4, "L-bracket bounding box drifted by %.9f mm", bbox)

	got_area := dxfr_signed_area(res.loops[0])
	testing.expectf(
		t,
		math.abs(got_area - want_area) < 1e-3,
		"L-bracket signed area %f != %f",
		got_area,
		want_area,
	)
	testing.expect(t, got_area > 0, "CCW L-bracket must keep its positive winding after a round trip")
}

// An open 4-point polyline must come back open, with both endpoints preserved.
@(private = "file")
dxfr_open_polyline :: proc(t: ^testing.T, alloc: mem.Allocator) {
	open := [4][2]f64{{0, 0}, {50, 0}, {50, 25}, {15.5, 32.25}}

	loops := [1][][2]f64{open[:]}
	doc := export_dxf_ascii(loops[:], "CENTERLINE", false, alloc)
	defer delete(doc, alloc)
	testing.expect(t, len(doc) > 0, "export_dxf_ascii returned an empty document")

	data := dxfr_bytes(doc, alloc)
	defer delete(data, alloc)

	res, err_msg, ok := dxf_parse_bytes(data, 32, alloc)
	defer dxf_import_destroy(&res)
	testing.expectf(t, ok, "dxf_parse_bytes rejected an exported open polyline: %s", err_msg)
	if !ok {
		return
	}

	testing.expect_value(t, res.stats.loops_open, 1)
	testing.expect_value(t, res.stats.loops_closed, 0)
	testing.expect_value(t, res.stats.lwpolylines, 1)
	testing.expect_value(t, len(res.loops), 1)
	testing.expect_value(t, len(res.is_closed), 1)
	if len(res.loops) != 1 || len(res.is_closed) != 1 {
		return
	}
	testing.expect_value(t, res.is_closed[0], false)
	testing.expect_value(t, len(res.loops[0]), 4)

	dxfr_expect_loop_parity(t, "open polyline", res.loops[0], open[:], 1e-5)

	head := dxfr_dist(res.loops[0][0], open[0])
	tail := dxfr_dist(res.loops[0][len(res.loops[0]) - 1], open[len(open) - 1])
	testing.expectf(t, head < 1e-5, "open polyline start deviates by %.9f mm", head)
	testing.expectf(t, tail < 1e-5, "open polyline end deviates by %.9f mm", tail)
}

// A NaN-carrying loop must be dropped by the exporter while the surrounding document stays valid,
// and a layer name with embedded newlines must not be able to inject DXF group codes.
@(private = "file")
dxfr_layer_sanitize_and_skip_nan :: proc(t: ^testing.T, alloc: mem.Allocator) {
	tri := [3][2]f64{{0, 0}, {30, 0}, {0, 20}}
	poisoned := [3][2]f64{{5, 5}, {math.nan_f64(), 5}, {5, 40}}

	loops := [2][][2]f64{tri[:], poisoned[:]}
	doc := export_dxf_ascii(loops[:], "0\n8\nEVIL", true, alloc)
	defer delete(doc, alloc)
	testing.expect(t, len(doc) > 0, "export_dxf_ascii returned an empty document")

	// The exporter folds CR/LF in the layer name to '_', so the injected `8` pair never appears.
	testing.expect(t, strings.contains(doc, "0_8_EVIL"), "layer name was not sanitized on export")
	testing.expect(t, !strings.contains(doc, "\n8\nEVIL"), "a newline survived in the exported layer name")

	data := dxfr_bytes(doc, alloc)
	defer delete(data, alloc)

	res, err_msg, ok := dxf_parse_bytes(data, 32, alloc)
	defer dxf_import_destroy(&res)
	testing.expectf(t, ok, "dxf_parse_bytes rejected a document with one skipped NaN loop: %s", err_msg)
	if !ok {
		return
	}

	testing.expect_value(t, res.stats.insunits, 4)
	testing.expect_value(t, res.stats.scale_to_mm, 1.0)
	testing.expect_value(t, res.stats.lwpolylines, 1)
	testing.expect_value(t, res.stats.loops_closed, 1)
	testing.expect_value(t, len(res.loops), 1)
	testing.expect_value(t, len(res.is_closed), 1)
	if len(res.loops) != 1 || len(res.is_closed) != 1 {
		return
	}
	testing.expect_value(t, res.is_closed[0], true)
	testing.expect_value(t, len(res.loops[0]), 3)

	// The surviving loop is the triangle, so nothing of the skipped entity leaked into the stream.
	dxfr_expect_loop_parity(t, "surviving triangle", res.loops[0], tri[:], 1e-4)
}

@(test)
test_dxf_roundtrip_rect_and_hole :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer mem.tracking_allocator_destroy(&track)

	dxfr_rect_and_hole(t, mem.tracking_allocator(&track))

	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

@(test)
test_dxf_roundtrip_concave_l_bracket :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer mem.tracking_allocator_destroy(&track)

	dxfr_l_bracket(t, mem.tracking_allocator(&track))

	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

@(test)
test_dxf_roundtrip_open_polyline :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer mem.tracking_allocator_destroy(&track)

	dxfr_open_polyline(t, mem.tracking_allocator(&track))

	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

@(test)
test_dxf_roundtrip_layer_sanitize_and_skip_nan :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer mem.tracking_allocator_destroy(&track)

	dxfr_layer_sanitize_and_skip_nan(t, mem.tracking_allocator(&track))

	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}
