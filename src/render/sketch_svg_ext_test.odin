package render

import "core:mem"
import "core:strings"
import "core:testing"

// Edge-case and XML-safety regression tests for `sketch_svg.odin`. The happy
// path (solved 3-4-5 triangle, verdict inks, hostile geometry) already lives in
// `sketch_svg_test.odin`; everything here is prefixed `sse_` so the two files
// cannot collide and it deliberately re-derives its own assertions instead of
// sharing fixtures with it.

// Tokens that must never reach the document: a serialized SVG with a NaN or an
// Inf coordinate is silently unrenderable in every browser and every importer.
SSE_POISON_TOKENS :: [7]string{"NaN", "nan", "NAN", "Inf", "inf", "-inf", "infinity"}

// Ink markers that identify geometry primitives, so primitives can be counted
// without depending on grid line counts (the grid shares the `<line>` tag).
SSE_WIRE_INK :: `stroke-width="1.8"` // straight sketch segments only
SSE_WIRE_CAP :: `stroke-linecap="round"`
SSE_RING_INK :: `stroke-width="1.6"` // stroked circles only (no fixed pins)

// Non-overlapping substring count; used to count emitted primitives.
sse_count :: proc(hay: string, needle: string) -> int {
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

// True when the document leaked a poisoned numeric token anywhere.
sse_has_poison :: proc(svg: string) -> (token: string, found: bool) {
	for candidate in SSE_POISON_TOKENS {
		if strings.contains(svg, candidate) {
			return candidate, true
		}
	}
	return "", false
}

sse_expect_clean_sheet :: proc(t: ^testing.T, svg: string) {
	testing.expect(t, strings.contains(svg, "<svg"), "root element expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "closing root element expected")
	if token, found := sse_has_poison(svg); found {
		testing.expectf(t, false, "sheet must never print a poisoned number: %s", token)
	}
}

// A solved rectangle: four free corners and four segments, the smallest sheet
// that still exercises the grid, the wire ink and the footer census.
sse_plate_points :: proc() -> [4]Sketch_SVG_Point {
	return [4]Sketch_SVG_Point {
		{x = 0.0, y = 0.0, fixed = false, label = "A"},
		{x = 40.0, y = 0.0, fixed = false, label = "B"},
		{x = 40.0, y = 40.0, fixed = false, label = "C"},
		{x = 0.0, y = 40.0, fixed = false, label = "D"},
	}
}

// Every verdict must produce a complete sheet whose chip carries its own exact
// label and its own ink, so a status can never silently borrow a neighbour's
// colour (the failure mode that makes an over-constrained sketch read "solved").
@(test)
test_sse_all_status_badges :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	points := sse_plate_points()
	lines := [4]Sketch_SVG_Line{{p0 = 0, p1 = 1}, {p0 = 1, p1 = 2}, {p0 = 2, p1 = 3}, {p0 = 3, p1 = 0}}
	badges := [1]Sketch_SVG_Badge{{x = 20.0, y = 20.0, text = "H"}}

	statuses := [4]Sketch_SVG_Status{.Solved, .Underconstrained, .Overconstrained, .Inconsistent}
	labels := [4]string{"SOLVED", "UNDERCONSTRAINED", "OVERCONSTRAINED", "INCONSISTENT"}
	inks := [4]string{SKETCH_SVG_OK, SKETCH_SVG_ACCENT, SKETCH_SVG_SKY, SKETCH_SVG_BAD}

	// Distinctness of the four chip inks, checked once over the table.
	for i in 0 ..< len(inks) {
		for j in i + 1 ..< len(inks) {
			testing.expectf(
				t,
				inks[i] != inks[j],
				"status inks must stay distinct: %s vs %s",
				inks[i],
				inks[j],
			)
		}
	}

	for status, i in statuses {
		data := Sketch_SVG_Data {
			title         = "Verdict Sweep",
			status        = status,
			dof           = i,
			residual_norm = 2.5e-7,
			iters         = 5,
			points        = points[:],
			lines         = lines[:],
			circles       = nil,
			badges        = badges[:],
		}
		svg, ok := render_sketch_svg(data)
		defer delete(svg)

		testing.expectf(t, ok, "status %v must render", status)
		sse_expect_clean_sheet(t, svg)

		// Exact chip label, not a prefix of a longer verdict.
		testing.expectf(t, strings.contains(svg, labels[i]), "badge text %s expected", labels[i])
		testing.expectf(t, strings.contains(svg, inks[i]), "status ink %s expected", inks[i])

		// Footer strip: all four cells and the residual reading.
		testing.expect(t, strings.contains(svg, "DOF"), "dof cell expected")
		testing.expect(t, strings.contains(svg, "RESIDUAL"), "residual cell expected")
		testing.expect(t, strings.contains(svg, "ITERS"), "iters cell expected")
		testing.expect(t, strings.contains(svg, "ENTITIES"), "entity census cell expected")
		testing.expect(t, strings.contains(svg, "2.50e-07"), "residual reading expected")
		testing.expect(t, strings.contains(svg, "4 / 4 / 0"), "entity census reading expected")

		// The chip is a solid rect filled with the verdict ink, and its label is
		// knocked out in the sheet background: that pairing is the whole verdict.
		if !strings.contains(svg, inks[i]) {
			testing.expectf(t, false, "verdict chip must carry fill=%s", inks[i])
		}

		// No cross-contamination: no other verdict label leaks into this sheet.
		// None of the four labels is a substring of another, so a plain
		// containment test is exact here.
		for other, j in labels {
			if j == i {
				continue
			}
			testing.expectf(
				t,
				!strings.contains(svg, other),
				"foreign badge %s must not appear on a %s sheet",
				other,
				labels[i],
			)
		}
	}
}

// Hostile strings and the degenerate input. Two separate guarantees: untrusted
// text can never smuggle markup into the sheet, and an empty sketch is refused
// before anything is laid out, so it can neither panic nor print a NaN.
@(test)
test_sse_xml_escaping_and_empty_sketch :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// --- Escaping -------------------------------------------------------------
	hostile := `<script>&"'`
	points := [2]Sketch_SVG_Point {
		{x = 0.0, y = 0.0, fixed = true, label = hostile},
		{x = 10.0, y = 5.0, fixed = false, label = hostile},
	}
	lines := [1]Sketch_SVG_Line{{p0 = 0, p1 = 1}}
	badges := [1]Sketch_SVG_Badge{{x = 5.0, y = 2.5, text = hostile}}
	data := Sketch_SVG_Data {
		title         = hostile,
		status        = .Solved,
		dof           = 0,
		residual_norm = 0.0,
		iters         = 1,
		points        = points[:],
		lines         = lines[:],
		circles       = nil,
		badges        = badges[:],
	}
	svg, ok := render_sketch_svg(data)
	defer delete(svg)

	testing.expect(t, ok, "hostile labels must still render")
	sse_expect_clean_sheet(t, svg)

	escaped := `&lt;script&gt;&amp;&quot;&apos;`
	// Title, both point labels and the badge pill: four escaped occurrences.
	testing.expectf(
		t,
		sse_count(svg, escaped) >= 4,
		"every hostile string must be escaped verbatim (found %d)",
		sse_count(svg, escaped),
	)
	// The core guarantee: raw markup never reaches the document.
	testing.expect(t, !strings.contains(svg, "<script>"), "raw <script> must never reach the sheet")
	testing.expect(t, !strings.contains(svg, "</script>"), "raw </script> must never reach the sheet")
	testing.expect(t, !strings.contains(svg, "<script"), "no unclosed script tag either")
	testing.expect(t, !strings.contains(svg, `&")`), "raw ampersand-quote pair must not survive")
	// The document still opens and closes exactly once.
	testing.expect_value(t, sse_count(svg, "<svg"), 1)
	testing.expect_value(t, sse_count(svg, "</svg>"), 1)

	// --- Empty sketch: rejected before allocation, never a NaN -----------------
	empty_svg, empty_ok := render_sketch_svg(Sketch_SVG_Data{})
	testing.expect(t, !empty_ok, "a point-less sketch must be refused")
	testing.expect_value(t, len(empty_svg), 0)
	testing.expect(t, !strings.contains(empty_svg, "NaN"), "refusal must not synthesise a document")

	// Degenerate but legal: points with zero lines and zero circles. This is the
	// sheet an empty constraint graph produces, and it must be complete and
	// poison-free (the zero-span bounds fold to a unit square).
	lonely := [1]Sketch_SVG_Point{{x = 3.0, y = 4.0, fixed = false, label = ""}}
	sparse := Sketch_SVG_Data {
		title         = "",
		status        = .Underconstrained,
		dof           = 2,
		residual_norm = 0.0,
		iters         = 0,
		points        = lonely[:],
		lines         = nil,
		circles       = nil,
		badges        = nil,
	}
	sparse_svg, sparse_ok := render_sketch_svg(sparse)
	defer delete(sparse_svg)

	testing.expect(t, sparse_ok, "a line-less sketch must still render")
	sse_expect_clean_sheet(t, sparse_svg)
	testing.expect(
		t,
		strings.contains(sparse_svg, SKETCH_SVG_DEFAULT_TITLE),
		"empty title must fall back to the placeholder",
	)
	testing.expect(t, strings.contains(sparse_svg, "1 / 0 / 0"), "census of the sparse sheet expected")
	testing.expect(
		t,
		strings.contains(sparse_svg, "UNDERCONSTRAINED</text>"),
		"verdict chip label must close its text element directly",
	)
	// No geometry primitives beyond the grid, the pins and the frame rules.
	testing.expect_value(t, sse_count(sparse_svg, SSE_WIRE_CAP), 0)
	testing.expect_value(t, sse_count(sparse_svg, SSE_RING_INK), 0)
}

// A perforated plate: 40 x 40 outer square, a r=8 bore in the middle and four
// r=2 corner holes. Rendered on a tracking allocator to prove the sheet
// allocates exactly what it hands back and nothing else.
@(test)
test_sse_perforated_plate_and_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	// Registered first so it runs last: the render below must have freed
	// everything before the ledger is inspected, then destroyed.
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// Outer square corners (0..3), then the bore centre as point 4. Every point
	// is free so the only stroked circles on the sheet are the five holes.
	points := [5]Sketch_SVG_Point {
		{x = 0.0, y = 0.0, fixed = false, label = "A"},
		{x = 40.0, y = 0.0, fixed = false, label = "B"},
		{x = 40.0, y = 40.0, fixed = false, label = "C"},
		{x = 0.0, y = 40.0, fixed = false, label = "D"},
		{x = 20.0, y = 20.0, fixed = false, label = ""},
	}
	lines := [4]Sketch_SVG_Line{{p0 = 0, p1 = 1}, {p0 = 1, p1 = 2}, {p0 = 2, p1 = 3}, {p0 = 3, p1 = 0}}
	circles := [5]Sketch_SVG_Circle {
		{center = 4, radius = 8.0},
		{center = 0, radius = 2.0},
		{center = 1, radius = 2.0},
		{center = 2, radius = 2.0},
		{center = 3, radius = 2.0},
	}
	badges := [1]Sketch_SVG_Badge{{x = 20.0, y = 20.0, text = "Ø16"}}

	data := Sketch_SVG_Data {
		title         = "Perforated Plate",
		status        = .Solved,
		dof           = 0,
		residual_norm = 3.5e-12,
		iters         = 9,
		points        = points[:],
		lines         = lines[:],
		circles       = circles[:],
		badges        = badges[:],
	}

	svg, ok := render_sketch_svg(data, alloc)
	defer delete(svg, alloc)

	testing.expect(t, ok, "perforated plate must render")
	sse_expect_clean_sheet(t, svg)

	// Four wire segments: counted by the round linecap the grid never uses.
	testing.expect_value(t, sse_count(svg, SSE_WIRE_CAP), 4)
	testing.expect_value(t, sse_count(svg, SSE_WIRE_INK), 4)
	// Five stroked circles: the bore plus the four corner holes.
	testing.expect_value(t, sse_count(svg, SSE_RING_INK), 5)
	// 4 corner dots + 1 bore dot + 5 hole rings, plus the pill's corner arcs
	// (a rect, not a circle) — so the circle tag count is exactly 10.
	testing.expect_value(t, sse_count(svg, "<circle "), 10)
	testing.expect(t, strings.contains(svg, "<circle "), "circle elements expected")

	// Census and footer agree with the data, and the verdict is the emerald one.
	testing.expect(t, strings.contains(svg, "5 / 4 / 5"), "entity census expected")
	testing.expect(t, strings.contains(svg, "SOLVED"), "solved badge expected")
	testing.expect(t, strings.contains(svg, SKETCH_SVG_OK), "emerald solved ink expected")
	testing.expect(t, strings.contains(svg, SKETCH_SVG_ACCENT), "amber bore badge ink expected")
	// Hole radii must be laid out, never collapsed to zero.
	testing.expect(t, !strings.contains(svg, `r="0.00"`), "hole radius must not collapse")
}
