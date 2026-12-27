package render

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

dfm_report_test_data :: proc() -> DFM_Scorecard_Data {
	return DFM_Scorecard_Data{
		part_name = `<tag>&"name" 'q'`,
		tri_count = 12480,
		watertight = true,
		volume_mm3 = 8421.5,
		thickness_min_mm = 0.80,
		thickness_med_mm = 2.40,
		thickness_p95_mm = 4.10,
		overhang_ratio = 0.22,
		bed_area_mm2 = 1234.5,
		processes = [4]DFM_Process_Card{
			{name = "PRINTING", status = .Pass, finding_count = 0, detail = "No printability findings"},
			{name = "MOLDING", status = .Warn, finding_count = 2, detail = "Draft < 1 deg on 2 faces"},
			{name = "CNC", status = .Fail, finding_count = 5, detail = `Deep pocket & "thin" wall`},
			{name = "SHEET", status = .Pass, finding_count = 1, detail = "Bend radius ok"},
		},
	}
}

@(test)
test_dfm_scorecard_svg_renders_all_cards :: proc(t: ^testing.T) {
	data := dfm_report_test_data()
	svg, ok := render_dfm_scorecard_svg(data)
	defer delete(svg)

	testing.expect(t, ok, "scorecard must render")
	testing.expect(t, strings.contains(svg, "<svg"), "root element expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "closing root element expected")
	testing.expect(t, strings.contains(svg, "SWISS GRID"), "swiss grid tag expected")

	// All four process cells, in the order the caller supplied them.
	for name in ([4]string{"PRINTING", "MOLDING", "CNC", "SHEET"}) {
		testing.expectf(t, strings.contains(svg, name), "process card %s expected", name)
	}
	// One badge of each verdict.
	for badge in ([3]string{"PASS", "WARN", "FAIL"}) {
		testing.expectf(t, strings.contains(svg, badge), "status badge %s expected", badge)
	}
	// Status inks are pinned to the palette so a theme change is visible here.
	testing.expect(t, strings.contains(svg, DFM_REPORT_PASS), "emerald pass ink expected")
	testing.expect(t, strings.contains(svg, DFM_REPORT_FAIL), "rose fail ink expected")
	testing.expect(t, strings.contains(svg, DFM_REPORT_ACCENT), "amber warn ink expected")

	// Wall-thickness numbers and the overhang / bed-contact readouts.
	testing.expect(t, strings.contains(svg, "MIN 0.80"), "min thickness readout expected")
	testing.expect(t, strings.contains(svg, "MED 2.40"), "median thickness readout expected")
	testing.expect(t, strings.contains(svg, "P95 4.10"), "p95 thickness readout expected")
	testing.expect(t, strings.contains(svg, "22.0% OVER 45"), "overhang percentage expected")
	testing.expect(t, strings.contains(svg, "1234.5 MM&#178;"), "bed contact area expected")
	testing.expect(t, strings.contains(svg, "12480 TRIANGLES"), "triangle count expected")
	testing.expect(t, strings.contains(svg, "WATERTIGHT"), "watertight flag expected")
	testing.expect(t, strings.contains(svg, "VOLUME 8421.5 MM&#179;"), "volume readout expected")
	testing.expect(t, strings.contains(svg, "5 FINDINGS"), "finding count expected")

	// Every metacharacter set must be escaped, in the part name and in details.
	testing.expect(
		t,
		strings.contains(svg, "&lt;tag&gt;&amp;&quot;name&quot; &apos;q&apos;"),
		"part name must be XML-escaped",
	)
	testing.expect(t, strings.contains(svg, "Draft &lt; 1 deg"), "detail must be XML-escaped")
	testing.expect(t, strings.contains(svg, "Deep pocket &amp; &quot;thin&quot; wall"), "detail quotes must be escaped")
	testing.expect(t, !strings.contains(svg, "<tag>"), "raw markup must not reach the sheet")
	testing.expect(t, !strings.contains(svg, "< 1 deg"), "raw angle bracket must not reach the sheet")

	// An empty part name falls back to the placeholder instead of failing.
	blank := dfm_report_test_data()
	blank.part_name = ""
	blank_svg, blank_ok := render_dfm_scorecard_svg(blank)
	defer delete(blank_svg)
	testing.expect(t, blank_ok, "empty part name must still render")
	testing.expect(t, strings.contains(blank_svg, "Unnamed Part"), "empty part name must default")
}

@(test)
test_dfm_scorecard_svg_nan_safe_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	nan := math.nan_f64()
	inf := math.inf_f64(1)
	// Hostile input: every float poisoned, out-of-range counts, empty strings.
	data := DFM_Scorecard_Data{
		part_name = "",
		tri_count = -7,
		watertight = false,
		volume_mm3 = nan,
		thickness_min_mm = nan,
		thickness_med_mm = inf,
		thickness_p95_mm = -inf,
		overhang_ratio = nan,
		bed_area_mm2 = inf,
		processes = [4]DFM_Process_Card{
			{name = "", status = .Pass, finding_count = -3, detail = ""},
			{name = "MOLDING", status = .Warn, finding_count = 0, detail = ""},
			{name = "CNC", status = .Fail, finding_count = 0, detail = ""},
			{name = "SHEET", status = .Pass, finding_count = 0, detail = ""},
		},
	}
	svg, ok := render_dfm_scorecard_svg(data, alloc)
	defer delete(svg, alloc)

	testing.expect(t, ok, "non-finite metrics must not reject the sheet")
	testing.expect(t, strings.contains(svg, "<svg"), "root element expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "closing root element expected")
	// The core guarantee: no NaN/Inf token escapes into the document.
	testing.expect(t, !strings.contains(svg, "NaN"), "NaN must never be printed")
	testing.expect(t, !strings.contains(svg, "nan"), "nan must never be printed")
	testing.expect(t, !strings.contains(svg, "Inf"), "Inf must never be printed")
	testing.expect(t, !strings.contains(svg, "inf"), "inf must never be printed")
	// Sanitised values collapse to zero, never to garbage.
	testing.expect(t, strings.contains(svg, "MIN 0.00"), "thickness must fall back to zero")
	testing.expect(t, strings.contains(svg, "MED 0.00"), "median must fall back to zero")
	testing.expect(t, strings.contains(svg, "P95 0.00"), "p95 must fall back to zero")
	testing.expect(t, strings.contains(svg, "N/A"), "non-finite overhang must report N/A instead of a fake 0.0% PASS")
	testing.expect(t, strings.contains(svg, "0.0 MM&#178;"), "bed area must fall back to zero")
	testing.expect(t, strings.contains(svg, "0 FINDINGS"), "negative findings must clamp to zero")
	testing.expect(t, strings.contains(svg, "0 TRIANGLES"), "negative triangles must clamp to zero")
	testing.expect(t, strings.contains(svg, "Unnamed Part"), "empty part name must default")
	testing.expect(t, strings.contains(svg, "NO FINDINGS RECORDED"), "empty detail must default")
	testing.expect(t, strings.contains(svg, "PROCESS"), "empty process name must default")
}
