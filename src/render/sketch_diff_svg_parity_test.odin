package render

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// Cross-sheet stress / extreme-scale / XML-safety / threshold-badge parity tests
// for the two Swiss-Grid cards in this package: `sketch_svg.odin`
// (`render_sketch_svg`) and `diff_report_svg.odin` (`render_diff_report_svg`).
//
// The happy paths already live in `sketch_svg_test.odin`, `sketch_svg_ext_test.odin`,
// `diff_report_svg_test.odin` and `section_dfm_svg_parity_test.odin`; everything
// here is prefixed `sdx_` so no local symbol can collide with those files, and
// the fixtures are re-derived locally rather than shared.
//
// Allocator discipline: each `@(test)` installs a `mem.Tracking_Allocator`, then
// hands it to a helper that owns every `defer` (including the `delete` of each
// returned sheet). The ledger is inspected in the outer `@(test)` *after* the
// helper has returned and released every byte it took, so a leak can only be
// reported by the test that caused it.

// Tokens that must never reach a serialized sheet: a viewer or importer that
// parses a NaN/Inf coordinate silently drops the primitive.
SDX_POISON_TOKENS :: [7]string{"NaN", "nan", "NAN", "Inf", "inf", "-inf", "infinity"}

// Exactly forty `<`: it fills the sketch title budget (40) and overruns the diff
// title budget (34). Escaped, it is the widest possible title payload.
SDX_LT40 :: "<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<"

// Non-overlapping substring count.
sdx_count :: proc(hay: string, needle: string) -> int {
	if len(needle) == 0 {
		return 0
	}
	count := 0
	rest := hay
	for {
		i := strings.index(rest, needle)
		if i < 0 {
			return count
		}
		count += 1
		next := i + len(needle)
		if next >= len(rest) {
			return count
		}
		rest = rest[next:]
	}
}

sdx_has_poison :: proc(svg: string) -> (token: string, found: bool) {
	for candidate in SDX_POISON_TOKENS {
		if strings.contains(svg, candidate) {
			return candidate, true
		}
	}
	return "", false
}

// A complete, poison-free document: root opened and closed exactly once, closing
// tag last, and no NaN/Inf token anywhere in the body.
sdx_expect_envelope :: proc(t: ^testing.T, svg: string, what: string) {
	testing.expectf(t, len(svg) > 0, "%s must not be empty", what)
	testing.expect(t, strings.contains(svg, "<svg"), "root element expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "closing root element expected")
	testing.expect(t, strings.has_suffix(svg, "</svg>\n"), "sheet must end on the closing root")
	testing.expect_value(t, sdx_count(svg, "<svg"), 1)
	testing.expect_value(t, sdx_count(svg, "</svg>"), 1)
	if token, found := sdx_has_poison(svg); found {
		testing.expectf(t, false, "%s must never print a poisoned number: %s", what, token)
	}
}

// The viewBox is written with `%.1f` from the sheet constants, so a finite box is
// exactly this string: a poisoned or negative extent would print anything else.
sdx_expect_viewbox :: proc(t: ^testing.T, svg: string, w: f64, h: f64, what: string) {
	expected := fmt.tprintf(`viewBox="0 0 %.1f %.1f"`, w, h)
	testing.expectf(t, strings.contains(svg, expected), "%s: finite %s expected", what, expected)
	testing.expectf(
		t,
		!strings.contains(svg, `viewBox="0 0 -`),
		"%s: viewBox must never carry a negative extent",
		what,
	)
}

// An axis-aligned square of side `size` with four segments: the smallest sketch
// that still exercises bounds, the 1-2-5 grid, the wire ink and the census.
sdx_square :: proc(size: f64) -> [4]Sketch_SVG_Point {
	return [4]Sketch_SVG_Point {
		{x = 0.0, y = 0.0, fixed = true, label = "A"},
		{x = size, y = 0.0, fixed = false, label = "B"},
		{x = size, y = size, fixed = false, label = "C"},
		{x = 0.0, y = size, fixed = false, label = "D"},
	}
}

// Wire markers so primitives can be counted without the grid lines (which share
// the `<line>` tag).
SDX_WIRE_SEGMENT :: `stroke-width="1.8"`

// --- 1. Extreme scales --------------------------------------------------------

// A millimetre-thousandth profile and a kilometre-scale plate must produce the
// same document shape: finite viewBox, finite coordinates, no poison, nothing
// leaked. The bounds code opens a zero span relatively and re-validates the box
// after padding, so both ends of the f64 range have to land inside the frame.
sdx_render_extreme_scales :: proc(t: ^testing.T, alloc: mem.Allocator) {
	sizes := [2]f64{1.0e-3, 1.0e5}
	whats := [2]string{"tiny 1e-3 mm box", "huge 1e5 mm box"}

	for size, i in sizes {
		points := sdx_square(size)
		lines := [4]Sketch_SVG_Line{{p0 = 0, p1 = 1}, {p0 = 1, p1 = 2}, {p0 = 2, p1 = 3}, {p0 = 3, p1 = 0}}
		badges := [2]Sketch_SVG_Badge{{x = size * 0.5, y = 0.0, text = "H"}, {x = size * 0.5, y = size, text = "50.0"}}
		data := Sketch_SVG_Data {
			title         = "Scale Sweep",
			status        = .Solved,
			dof           = 0,
			residual_norm = 1.0e-13,
			iters         = 6,
			points        = points[:],
			lines         = lines[:],
			circles       = nil,
			badges        = badges[:],
		}

		svg, ok := render_sketch_svg(data, alloc)
		testing.expectf(t, ok, "%s must render", whats[i])
		sdx_expect_envelope(t, svg, whats[i])
		sdx_expect_viewbox(t, svg, f64(SKETCH_SVG_WIDTH), f64(SKETCH_SVG_HEIGHT), whats[i])
		testing.expectf(
			t,
			strings.contains(svg, "</svg>\n") && len(svg) > 1024,
			"%s: a truncated sheet is not a valid document",
			whats[i],
		)

		// All four segments and both badges survive the mapping in both decades.
		testing.expectf(
			t,
			sdx_count(svg, SDX_WIRE_SEGMENT) == 4,
			"%s: four wire segments expected, found %d",
			whats[i],
			sdx_count(svg, SDX_WIRE_SEGMENT),
		)
		testing.expectf(t, strings.contains(svg, "H</text>"), "%s: badge pill expected", whats[i])
		// The grid must keep producing readable ticks: the 1-2-5 snapper must not
		// degenerate into a single line that hides the scale.
		testing.expectf(t, sdx_count(svg, "<line ") > 8, "%s: metric grid must draw", whats[i])
		// Verdict, census and footer readings are all still on the sheet.
		testing.expect(t, strings.contains(svg, "SOLVED"), "solved chip expected")
		testing.expect(t, strings.contains(svg, "4 / 4 / 0"), "entity census expected")
		testing.expect(t, strings.contains(svg, "RESIDUAL"), "residual cell expected")

		if len(svg) > 0 {
			delete(svg, alloc)
		}
	}
}

@(test)
test_sdx_sketch_svg_extreme_scales_no_nan :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	// The helper owns every `defer`; the ledger is read only after it returns.
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	sdx_render_extreme_scales(t, alloc)
}

// --- 2. Empty sketch graph + hostile title -----------------------------------

// An empty constraint graph is refused before anything is laid out, and the
// title of the sparsest *renderable* sketch still cannot smuggle markup into the
// document: `<script>&"t"</script>` must only ever appear escaped.
sdx_render_empty_and_escaped :: proc(t: ^testing.T, alloc: mem.Allocator) {
	hostile := `<script>&"t"</script>`

	// Point-less data is the "empty Solver_System" case: nothing to lay out, so
	// the renderer refuses instead of emitting a NaN stencil.
	empty_svg, empty_ok := render_sketch_svg(Sketch_SVG_Data{title = hostile, status = .Solved}, alloc)
	testing.expect(t, !empty_ok, "a point-less sketch must be refused")
	testing.expect_value(t, len(empty_svg), 0)
	testing.expect(t, !sdx_has_poison_token(empty_svg), "a refusal must not synthesise a document")
	if len(empty_svg) > 0 {
		delete(empty_svg, alloc)
	}

	// One free point: the smallest renderable sketch, no lines, no circles, no
	// badges — the sheet an empty graph produces once a vertex exists.
	lonely := [1]Sketch_SVG_Point{{x = 0.5, y = 0.25, fixed = false, label = hostile}}
	data := Sketch_SVG_Data {
		title         = hostile,
		status        = .Underconstrained,
		dof           = 2,
		residual_norm = 0.0,
		iters         = 0,
		points        = lonely[:],
		lines         = nil,
		circles       = nil,
		badges        = nil,
	}
	svg, ok := render_sketch_svg(data, alloc)
	testing.expect(t, ok, "a line-less sketch must still render")
	sdx_expect_envelope(t, svg, "hostile-title sparse sheet")
	sdx_expect_viewbox(t, svg, f64(SKETCH_SVG_WIDTH), f64(SKETCH_SVG_HEIGHT), "hostile-title sparse sheet")

	// Title and point label: two fully escaped occurrences, in order.
	testing.expect(
		t,
		strings.contains(svg, `&lt;script&gt;&amp;&quot;t&quot;&lt;/script&gt;`),
		"hostile title must be escaped verbatim",
	)
	testing.expect_value(t, sdx_count(svg, `&lt;script&gt;`), 2)
	testing.expect_value(t, sdx_count(svg, `&amp;`), 2)
	testing.expect(t, strings.contains(svg, `&quot;`), "quotes must be escaped")

	// The core guarantee: raw markup and raw metacharacters never survive.
	testing.expect(t, !strings.contains(svg, "<script"), "raw <script must never reach the sheet")
	testing.expect(t, !strings.contains(svg, "</script"), "raw </script must never reach the sheet")
	testing.expect(t, !strings.contains(svg, `&"t"`), "raw ampersand-quote pair must not survive")

	// Sparse census, verdict and no geometry primitives beyond grid and frame.
	testing.expect(t, strings.contains(svg, "1 / 0 / 0"), "sparse entity census expected")
	testing.expect(t, strings.contains(svg, "UNDERCONSTRAINED</text>"), "verdict chip expected")
	testing.expect_value(t, sdx_count(svg, SDX_WIRE_SEGMENT), 0)
	testing.expect_value(t, sdx_count(svg, `stroke-width="1.6"`), 0)

	delete(svg, alloc)
}

// Small local wrapper so the refusal path can assert poison-freedom even on the
// empty string it returns.
sdx_has_poison_token :: proc(svg: string) -> bool {
	_, found := sdx_has_poison(svg)
	return found
}

@(test)
test_sdx_sketch_svg_empty_and_xml_escape :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	sdx_render_empty_and_escaped(t, alloc)
}

// --- 3. PASS / FAIL badges, formatted metrics, watertight transitions --------

// Two scorecards that differ only in the numbers: a sub-tolerance PASS in the
// emerald chip and a blown FAIL in rose, each printing the exact formatted
// reading it was judged on plus the watertight transition YES -> NO.
sdx_render_pass_fail_scorecards :: proc(t: ^testing.T, alloc: mem.Allocator) {
	pass_data := Diff_SVG_Data {
		title          = "Bracket Rev B",
		label_a        = "Reference",
		label_b        = "Candidate",
		tri_a          = 2048,
		tri_b          = 2048,
		wt_a           = true,
		wt_b           = true,
		vol_a          = 120.0,
		vol_b          = 120.1,
		vol_delta_pct  = 0.08,
		area_a         = 240.0,
		area_b         = 240.2,
		area_delta_pct = 0.09,
		bbox_delta_mm  = {0.001, 0.002, 0.001},
		hausdorff_mm   = 0.002,
		rms_mm         = 0.001,
		mean_mm        = 0.001,
		max_a_to_b_mm  = 0.001,
		max_b_to_a_mm  = 0.002,
		tol_mm         = 0.1,
		pass_tol       = true,
	}

	pass_svg := render_diff_report_svg(pass_data, alloc)
	sdx_expect_envelope(t, pass_svg, "passing scorecard")
	sdx_expect_viewbox(t, pass_svg, f64(DRS_WIDTH), f64(DRS_HEIGHT), "passing scorecard")

	// Verdict pill: PASS only, in the emerald ink, judged against 0.100 MM.
	testing.expect(t, strings.contains(pass_svg, ">PASS</text>"), "PASS badge expected")
	testing.expect(t, !strings.contains(pass_svg, ">FAIL</text>"), "a passing sheet must not print FAIL")
	testing.expect(t, strings.contains(pass_svg, DRS_PASS), "emerald pass ink expected")
	testing.expect(t, strings.contains(pass_svg, "TOL 0.100 MM"), "tolerance chip readout expected")

	// Three-decimal formatted readings reach the header, the KPI card and the
	// distance panel, so the exact reading is printed more than once.
	testing.expect(t, strings.contains(pass_svg, "HAUSDORFF 0.002 MM"), "hausdorff header readout expected")
	testing.expect(t, strings.contains(pass_svg, "0.001"), "max A->B readout expected")
	testing.expectf(t, sdx_count(pass_svg, "0.002") >= 3, "0.002 readout expected at every site, found %d", sdx_count(pass_svg, "0.002"))

	// Watertight transition: closed on both sides.
	testing.expect(t, strings.contains(pass_svg, "YES &#8594; YES"), "closed pair expected")
	testing.expect(t, strings.contains(pass_svg, "BOTH CLOSED VOLUMES"), "closed-volume note expected")
	testing.expect(t, !strings.contains(pass_svg, "OPEN MESH"), "closed sheet must not warn")
	if len(pass_svg) > 0 {
		delete(pass_svg, alloc)
	}

	// Same sheet, blown: mesh B opened, the reverse distance at 1.243 mm against a
	// 1.000 mm tolerance. `pass_tol` is what the pill reads.
	fail_data := pass_data
	fail_data.title = "Bracket Rev C"
	fail_data.wt_b = false
	fail_data.hausdorff_mm = 1.243
	fail_data.rms_mm = 0.642
	fail_data.mean_mm = 0.311
	fail_data.max_a_to_b_mm = 0.908
	fail_data.max_b_to_a_mm = 1.243
	fail_data.tol_mm = 1.0
	fail_data.pass_tol = false

	fail_svg := render_diff_report_svg(fail_data, alloc)
	sdx_expect_envelope(t, fail_svg, "failing scorecard")
	sdx_expect_viewbox(t, fail_svg, f64(DRS_WIDTH), f64(DRS_HEIGHT), "failing scorecard")

	testing.expect(t, strings.contains(fail_svg, ">FAIL</text>"), "FAIL badge expected")
	testing.expect(t, !strings.contains(fail_svg, ">PASS</text>"), "a failing sheet must not print PASS")
	testing.expect(t, strings.contains(fail_svg, DRS_FAIL), "rose fail ink expected")
	testing.expect(t, strings.contains(fail_svg, "TOL 1.000 MM"), "blown tolerance readout expected")

	// The exact three-decimal formatting of the offending readings.
	testing.expect(t, strings.contains(fail_svg, "HAUSDORFF 1.243 MM"), "blown hausdorff readout expected")
	testing.expectf(t, sdx_count(fail_svg, "1.243") >= 3, "1.243 readout expected at every site, found %d", sdx_count(fail_svg, "1.243"))
	testing.expect(t, strings.contains(fail_svg, "0.908"), "max A->B readout expected")
	testing.expect(t, strings.contains(fail_svg, "0.642"), "rms readout expected")

	// Watertight transition: A closed, B open, so the whole cell goes rose.
	testing.expect(t, strings.contains(fail_svg, "YES &#8594; NO"), "A->B watertight regression expected")
	testing.expect(
		t,
		strings.contains(fail_svg, "OPEN MESH &#8212; VOLUME UNRELIABLE"),
		"open-mesh warning expected",
	)
	testing.expect(t, !strings.contains(fail_svg, "BOTH CLOSED VOLUMES"), "warning must replace the note")

	// Structural parity: both cards keep the same four KPI names and the panel.
	for label in ([4]string{"HAUSDORFF", "RMS ERROR", "VOL DELTA", "AREA DELTA"}) {
		testing.expectf(t, strings.contains(fail_svg, label), "KPI card %s expected", label)
	}
	testing.expect(t, strings.contains(fail_svg, "DISTANCE PROFILE (MM)"), "distance panel expected")
	testing.expect(t, strings.contains(fail_svg, "WATERTIGHT A&#8594;B"), "watertight cell expected")
	testing.expect(t, strings.contains(fail_svg, "BBOX DELTA"), "bbox cell expected")

	delete(fail_svg, alloc)
}

@(test)
test_sdx_diff_svg_pass_vs_fail_badges_and_metrics :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	sdx_render_pass_fail_scorecards(t, alloc)
}

// --- 4. XML escaping and non-finite metric guards ----------------------------

// Caller text carrying `<>&"` is escaped at every site it is printed, and a
// poisoned metric becomes `N/A` with no unit — never a NaN/Inf token. The rune
// budget is applied *after* escaping, so a flood of metacharacters is capped by
// emitted runes rather than by source bytes.
sdx_render_diff_escaping_and_nan :: proc(t: ^testing.T, alloc: mem.Allocator) {
	nan := math.nan_f64()
	inf := math.inf_f64(1)

	hostile := `<A&B>"x"`
	data := Diff_SVG_Data {
		title          = hostile,
		label_a        = hostile,
		label_b        = "Candidate",
		tri_a          = 4,
		tri_b          = 6,
		wt_a           = true,
		wt_b           = true,
		vol_a          = nan,
		vol_b          = inf,
		vol_delta_pct  = nan,
		area_a         = inf,
		area_b         = -inf,
		area_delta_pct = inf,
		bbox_delta_mm  = {nan, inf, -inf},
		hausdorff_mm   = nan,
		rms_mm         = inf,
		mean_mm        = -inf,
		max_a_to_b_mm  = nan,
		max_b_to_a_mm  = inf,
		tol_mm         = 0.1,
		pass_tol       = false,
	}

	svg := render_diff_report_svg(data, alloc)
	sdx_expect_envelope(t, svg, "hostile hostile-metric scorecard")
	sdx_expect_viewbox(t, svg, f64(DRS_WIDTH), f64(DRS_HEIGHT), "hostile hostile-metric scorecard")

	// Escaping: title and label_a carry the same payload, label_b is ASCII.
	escaped := `&lt;A&amp;B&gt;&quot;x&quot;`
	testing.expectf(t, sdx_count(svg, escaped) == 2, "escaped title/label expected, found %d", sdx_count(svg, escaped))
	testing.expect(t, strings.contains(svg, `&lt;A&amp;B&gt;`), "angle brackets and ampersand must be escaped")
	testing.expect(t, !strings.contains(svg, "<A&B>"), "raw markup must not reach the sheet")
	testing.expect(t, !strings.contains(svg, `&B>"x"`), "raw ampersand-quote run must not survive")
	testing.expect(t, !sdx_has_poison_token(svg), "no poisoned token may be printed")

	// Poisoned metrics read `N/A`, without a unit that would imply a measurement.
	testing.expect(t, strings.contains(svg, "N/A"), "poisoned metrics must render as N/A")
	testing.expect(t, !strings.contains(svg, "N/A MM"), "an N/A metric must not carry a unit")
	// Poisoned bbox axes collapse to readable zeros instead of widening a track.
	testing.expect(t, strings.contains(svg, "0.00 / 0.00 / 0.00"), "poisoned bbox must read as zero")
	// A finite tolerance still renders, since only the measurements were poisoned.
	testing.expect(t, strings.contains(svg, "TOL 0.100 MM"), "finite tolerance must survive")
	testing.expect(t, strings.contains(svg, ">FAIL</text>"), "FAIL badge expected")
	delete(svg, alloc)

	// Rune budget after escaping: 40 raw `<` in the title is capped at
	// DRS_TITLE_MAX_RUNES emitted runes, i.e. exactly that many `&lt;` entities —
	// never 160 characters of escaped payload flooding the header.
	budget := Diff_SVG_Data {
		title          = SDX_LT40,
		label_a        = "A",
		label_b        = "B",
		tri_a          = 1,
		tri_b          = 1,
		wt_a           = true,
		wt_b           = true,
		vol_delta_pct  = 0.0,
		area_delta_pct = 0.0,
		bbox_delta_mm  = {0.0, 0.0, 0.0},
		hausdorff_mm   = 0.0,
		rms_mm         = 0.0,
		mean_mm        = 0.0,
		max_a_to_b_mm  = 0.0,
		max_b_to_a_mm  = 0.0,
		tol_mm         = 0.1,
		pass_tol       = true,
	}
	budget_svg := render_diff_report_svg(budget, alloc)
	sdx_expect_envelope(t, budget_svg, "escaped-title budget sheet")
	testing.expect_value(t, sdx_count(budget_svg, "&lt;"), DRS_TITLE_MAX_RUNES)
	testing.expect(t, !strings.contains(budget_svg, "<<<"), "raw angle brackets must not reach the sheet")
	delete(budget_svg, alloc)
}

@(test)
test_sdx_diff_svg_xml_escaping_and_nan_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	sdx_render_diff_escaping_and_nan(t, alloc)
}
