package render

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// 40 × 20 outer plate (closed, first == last) with a 10 × 8 through-hole.
section_test_plate :: proc() -> [2][5][2]f64 {
	outer := [5][2]f64{{0, 0}, {40, 0}, {40, 20}, {0, 20}, {0, 0}}
	hole := [5][2]f64{{12, 6}, {22, 6}, {22, 14}, {12, 14}, {12, 6}}
	return {outer, hole}
}

@(test)
test_section_svg_plate_with_hole :: proc(t: ^testing.T) {
	plate := section_test_plate()
	loops := [2][][2]f64{plate[0][:], plate[1][:]}
	opts := DEFAULT_SECTION_SVG_OPTIONS
	opts.title = `<tag>&"name"`
	opts.z_mm = 5
	svg, ok := render_section_svg(loops[:], opts)
	defer delete(svg)

	testing.expect(t, ok, "plate with hole must render")
	testing.expect(t, strings.contains(svg, "<svg"), "root element expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "closing root element expected")
	// ANSI 31 hatch pattern plus even-odd fill keeps the hole unhatched.
	testing.expect(t, strings.contains(svg, "ansi31"), "ANSI31 hatch pattern expected")
	testing.expect(t, strings.contains(svg, `fill-rule="evenodd"`), "even-odd fill expected")
	testing.expect(t, strings.contains(svg, `fill="url(#ansi31)"`), "hatch fill must reference the pattern")
	testing.expect(t, strings.contains(svg, `stroke="none"`), "hatch pass must not stroke")
	// Overall dimensions in millimetres.
	testing.expect(t, strings.contains(svg, "40.00"), "outer width readout expected")
	testing.expect(t, strings.contains(svg, "20.00"), "outer height readout expected")
	testing.expect(t, strings.contains(svg, "Z = 5.00 mm"), "Z slice label expected")
	testing.expect(t, strings.contains(svg, "SWISS GRID"), "title block header expected")
	testing.expect(t, strings.contains(svg, "2 LOOPS"), "loop count readout expected")
	// XML escaping of the metacharacters in the title.
	testing.expect(t, strings.contains(svg, "&lt;tag&gt;&amp;&quot;name&quot;"), "title must be XML-escaped")
	testing.expect(t, !strings.contains(svg, "<tag>"), "raw markup must not reach the sheet")
}

@(test)
test_section_svg_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// No loops at all.
	empty, empty_ok := render_section_svg(nil, DEFAULT_SECTION_SVG_OPTIONS, alloc)
	testing.expect(t, !empty_ok, "empty loop slice must be rejected")
	testing.expect_value(t, len(empty), 0)

	// Degenerate two-point loop: cannot bound an area or form a hatch region.
	line := [2][2]f64{{0, 0}, {10, 0}}
	line_loops := [1][][2]f64{line[:]}
	line_svg, line_ok := render_section_svg(line_loops[:], DEFAULT_SECTION_SVG_OPTIONS, alloc)
	testing.expect(t, !line_ok, "two-point loop must be rejected")
	testing.expect_value(t, len(line_svg), 0)

	// NaN and Inf vertices must be rejected, never printed into the sheet.
	poison := [2]f64{math.nan_f64(), math.inf_f64(1)}
	for bad in poison {
		quad := [4][2]f64{{0, 0}, {bad, 0}, {10, 10}, {0, 10}}
		quad_loops := [1][][2]f64{quad[:]}
		bad_svg, bad_ok := render_section_svg(quad_loops[:], DEFAULT_SECTION_SVG_OPTIONS, alloc)
		testing.expect(t, !bad_ok, "non-finite coordinate must be rejected")
		testing.expect_value(t, len(bad_svg), 0)
	}

	// Non-positive sheet sizes.
	plate := section_test_plate()
	loops := [2][][2]f64{plate[0][:], plate[1][:]}
	small := DEFAULT_SECTION_SVG_OPTIONS
	small.width_px = 0
	zero_svg, zero_ok := render_section_svg(loops[:], small, alloc)
	testing.expect(t, !zero_ok, "zero width must be rejected")
	testing.expect_value(t, len(zero_svg), 0)
	small = DEFAULT_SECTION_SVG_OPTIONS
	small.height_px = -10
	neg_svg, neg_ok := render_section_svg(loops[:], small, alloc)
	testing.expect(t, !neg_ok, "negative height must be rejected")
	testing.expect_value(t, len(neg_svg), 0)

	// A valid sheet still round-trips through the tracked allocator: the caller
	// owns the returned string and frees it with the same allocator.
	opts := DEFAULT_SECTION_SVG_OPTIONS
	opts.dark_theme = false
	svg, ok := render_section_svg(loops[:], opts, alloc)
	testing.expect(t, ok, "light sheet must render")
	testing.expect(t, strings.contains(svg, "</svg>"), "light sheet must be closed")
	delete(svg, alloc)
}
