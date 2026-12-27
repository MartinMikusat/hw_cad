package render

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

Sketch_SVG_Test_Verdict :: struct {
	status: Sketch_SVG_Status,
	label:  string,
	ink:    string,
}

// 3-4-5 right triangle: the canonical solved profile. A `H`/`V` pair pins the
// legs, `30.0` is the dimension between the two far vertices.
@(test)
test_sketch_svg_renders_solved_triangle :: proc(t: ^testing.T) {
	points := [?]Sketch_SVG_Point{
		{x = 0, y = 0, fixed = true, label = "A"},
		{x = 40, y = 0, fixed = false, label = "B"},
		{x = 0, y = 30, fixed = false, label = "C"},
	}
	lines := [?]Sketch_SVG_Line{{p0 = 0, p1 = 1}, {p0 = 1, p1 = 2}, {p0 = 2, p1 = 0}}
	circles := [?]Sketch_SVG_Circle{{center = 0, radius = 12}}
	badges := [?]Sketch_SVG_Badge{
		{x = 20, y = -6, text = "H"},
		{x = -8, y = 15, text = "V"},
		{x = 22, y = 17, text = "30.0"},
		{x = 44, y = 6, text = `<R>&"12"`},
		{x = 12, y = 24, text = "⊥"},
	}
	data := Sketch_SVG_Data{
		title         = `Right <A>&"B" 'C' 3-4-5`,
		status        = .Solved,
		dof           = 0,
		residual_norm = 1.24e-9,
		iters         = 7,
		points        = points[:],
		lines         = lines[:],
		circles       = circles[:],
		badges        = badges[:],
	}
	svg, ok := render_sketch_svg(data)
	defer delete(svg)

	testing.expect(t, ok, "solved sketch must render")
	testing.expect(t, strings.contains(svg, "<svg"), "root element expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "closing root element expected")

	// Header verdict and footer readings.
	testing.expect(t, strings.contains(svg, "SOLVED"), "solved badge expected")
	testing.expect(t, strings.contains(svg, "DOF"), "dof label expected")
	testing.expect(t, strings.contains(svg, "RESIDUAL"), "residual label expected")
	testing.expect(t, strings.contains(svg, "ITERS"), "iters label expected")
	testing.expect(t, strings.contains(svg, "ENTITIES"), "entity census label expected")
	testing.expect(t, strings.contains(svg, "1.24e-09"), "residual in scientific notation expected")
	// Points / lines / circles census, one cell of the footer.
	testing.expect(t, strings.contains(svg, "3 / 3 / 1"), "entity census expected")

	// Status inks are pinned to the palette so a theme change is visible here.
	testing.expect(t, strings.contains(svg, SKETCH_SVG_OK), "emerald solved ink expected")
	testing.expect(t, strings.contains(svg, SKETCH_SVG_ACCENT), "amber fixed-point ink expected")
	testing.expect(t, strings.contains(svg, SKETCH_SVG_BG), "background ink expected")

	// Geometry: three lines, one circle with its crosshair, three vertex marks.
	testing.expect(
		t,
		strings.contains(svg, `stroke-width="1.8"`),
		"crisp 1.8px wire ink expected",
	)
	testing.expect(t, strings.contains(svg, `<circle cx`), "vertex and circle marks expected")

	// Every badge reaches the sheet, including the escaped and the unicode one.
	testing.expect(t, strings.contains(svg, "30.0"), "dimension badge expected")
	testing.expect(t, strings.contains(svg, "&#183;"), "middot separator expected")
	testing.expect(t, strings.contains(svg, "⊥"), "unicode constraint glyph expected")

	// XML escaping: title and the hostile badge both leave no raw markup behind.
	testing.expect(
		t,
		strings.contains(svg, `Right &lt;A&gt;&amp;&quot;B&quot; &apos;C&apos; 3-4-5`),
		"title must be XML-escaped",
	)
	testing.expect(t, strings.contains(svg, `&lt;R&gt;&amp;&quot;12&quot;`), "badge must be XML-escaped")
	for raw in ([4]string{"<A>", `<R>`, `&"B"`, `&"12"`}) {
		testing.expectf(t, !strings.contains(svg, raw), "raw metacharacters must not reach the sheet: %s", raw)
	}

	// An empty title falls back to the placeholder instead of failing.
	blank := data
	blank.title = ""
	blank_svg, blank_ok := render_sketch_svg(blank)
	defer delete(blank_svg)
	testing.expect(t, blank_ok, "empty title must still render")
	testing.expect(t, strings.contains(blank_svg, SKETCH_SVG_DEFAULT_TITLE), "empty title must default")

	// Every verdict maps to its own chip ink.
	inks := [4]Sketch_SVG_Test_Verdict{
		{status = .Solved, label = "SOLVED", ink = SKETCH_SVG_OK},
		{status = .Underconstrained, label = "UNDERCONSTRAINED", ink = SKETCH_SVG_ACCENT},
		{status = .Overconstrained, label = "OVERCONSTRAINED", ink = SKETCH_SVG_SKY},
		{status = .Inconsistent, label = "INCONSISTENT", ink = SKETCH_SVG_BAD},
	}
	for v in inks {
		variant := data
		variant.status = v.status
		doc, doc_ok := render_sketch_svg(variant)
		defer delete(doc)
		testing.expect(t, doc_ok, "every verdict must render")
		testing.expectf(t, strings.contains(doc, v.label), "status label %s expected", v.label)
		testing.expectf(t, strings.contains(doc, v.ink), "status ink %s expected", v.ink)
	}
}

@(test)
test_sketch_svg_empty_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// No points means no geometry to lay out: a clean rejection, zero bytes.
	empty_svg, empty_ok := render_sketch_svg(Sketch_SVG_Data{}, alloc)
	testing.expect(t, !empty_ok, "empty point slice must be rejected")
	testing.expect_value(t, len(empty_svg), 0)

	// A path with nowhere to write is refused before anything is rendered.
	testing.expect(t, !write_sketch_svg("", Sketch_SVG_Data{}), "empty path must be refused")

	// Hostile input: a poisoned point, a poisoned radius, out-of-range indices
	// and a poisoned badge must not reject the sheet or leak a NaN/Inf token.
	nan := math.nan_f64()
	inf := math.inf_f64(1)
	data := Sketch_SVG_Data {
		title = "",
		status = .Underconstrained,
		dof = -4,
		residual_norm = nan,
		iters = -2,
		points = []Sketch_SVG_Point {
			{x = nan, y = inf, fixed = false, label = "P0"},
			{x = 10, y = 0, fixed = true, label = "P1"},
			{x = 0, y = 10, fixed = false, label = "P2"},
		},
		lines = []Sketch_SVG_Line {
			{p0 = 0, p1 = 1},
			{p0 = 1, p1 = 99},
			{p0 = -1, p1 = 2},
			{p0 = 1, p1 = 2},
		},
		circles = []Sketch_SVG_Circle{{center = 0, radius = nan}, {center = 77, radius = 5}, {center = 1, radius = inf}},
		badges = []Sketch_SVG_Badge {
			{x = nan, y = 0, text = "H"},
			{x = 0, y = 0, text = ""},
			{x = 5, y = 5, text = `&<"'`},
		},
	}
	svg, ok := render_sketch_svg(data, alloc)
	defer delete(svg, alloc)

	testing.expect(t, ok, "non-finite geometry must not reject the sheet")
	testing.expect(t, strings.contains(svg, "<svg"), "root element expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "closing root element expected")

	// The core guarantee: no NaN/Inf token escapes into the document.
	for token in ([7]string{"NaN", "nan", "NAN", "Inf", "inf", "-inf", "1e+308"}) {
		testing.expectf(t, !strings.contains(svg, token), "poisoned token must never be printed: %s", token)
	}

	// Sanitised values collapse to readable zeros, never to garbage.
	testing.expect(t, strings.contains(svg, "0.00e+00"), "residual must fall back to zero")
	testing.expect(t, strings.contains(svg, "UNDERCONSTRAINED"), "status label expected")
	testing.expect(t, strings.contains(svg, "&amp;&lt;&quot;&apos;"), "hostile badge must be escaped")

	// Negative DOF and iterations clamp at zero rather than print nonsense.
	testing.expect(t, !strings.contains(svg, ">-4<"), "negative dof must clamp")
	testing.expect(t, !strings.contains(svg, ">-2<"), "negative iters must clamp")
}
