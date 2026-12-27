package render

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

// Regression tests for `diff_report_svg.odin`. Everything here is prefixed
// `drst_` so nothing collides with the sibling sheet tests, and the fixtures are
// re-derived locally instead of shared with `dfm_report_svg_test.odin` /
// `sketch_svg_test.odin`.

// Tokens that must never reach a serialized sheet: a browser or importer that
// parses a NaN/Inf coordinate silently drops the shape.
DRST_POISON_TOKENS :: [7]string{"NaN", "nan", "NAN", "Inf", "inf", "-inf", "infinity"}

// A clean, passing comparison: closed volumes on both sides, sub-tolerance
// distances, and a triangle census that drifted by six faces.
drst_base_data :: proc() -> Diff_SVG_Data {
	return Diff_SVG_Data {
		title = "Bracket Rev B",
		label_a = "Reference",
		label_b = "Candidate",
		tri_a = 12480,
		tri_b = 12486,
		wt_a = true,
		wt_b = true,
		vol_a = 8421.5,
		vol_b = 8421.7,
		vol_delta_pct = 0.0024,
		area_a = 3120.5,
		area_b = 3120.6,
		area_delta_pct = 0.0031,
		bbox_delta_mm = {0.02, 0.01, 0.03},
		hausdorff_mm = 0.084,
		rms_mm = 0.021,
		mean_mm = 0.012,
		max_a_to_b_mm = 0.084,
		max_b_to_a_mm = 0.079,
		tol_mm = 0.1,
		pass_tol = true,
	}
}

// Non-overlapping substring count, so a label that must appear once per sheet
// section can be counted instead of merely found.
drst_count :: proc(hay: string, needle: string) -> int {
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

drst_has_poison :: proc(svg: string) -> (token: string, found: bool) {
	for candidate in DRST_POISON_TOKENS {
		if strings.contains(svg, candidate) {
			return candidate, true
		}
	}
	return "", false
}

drst_expect_sheet :: proc(t: ^testing.T, svg: string, what: string) {
	testing.expectf(t, len(svg) > 0, "%s must not be empty", what)
	testing.expect(t, strings.contains(svg, "<svg"), "root element expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "closing root element expected")
	if token, found := drst_has_poison(svg); found {
		testing.expectf(t, false, "poisoned numeric token must never be printed: %s", token)
	}
}

// The verdict pill is the whole point of the sheet: a passing sheet says PASS in
// the emerald ink, a failing one says FAIL in rose, and a regression that turned
// mesh B open (watertight YES -> NO) plus a blown tolerance reads as FAIL.
@(test)
test_drst_pass_and_fail_badges :: proc(t: ^testing.T) {
	pass_data := drst_base_data()
	pass_svg := render_diff_report_svg(pass_data)
	defer delete(pass_svg)
	drst_expect_sheet(t, pass_svg, "passing sheet")

	// Header identity: the sheet tag, the title and both labels.
	testing.expect(t, strings.contains(pass_svg, "MESH DIFF &#183; SWISS GRID"), "sheet tag expected")
	testing.expect(t, strings.contains(pass_svg, "Bracket Rev B"), "title expected")
	testing.expect(t, strings.contains(pass_svg, "Reference &#8594; Candidate"), "label pair expected")

	// Verdict: PASS only, in the emerald chip ink.
	testing.expect(t, strings.contains(pass_svg, ">PASS</text>"), "PASS badge expected")
	testing.expect(t, !strings.contains(pass_svg, ">FAIL</text>"), "a passing sheet must not print FAIL")
	testing.expect(t, strings.contains(pass_svg, DRS_PASS), "emerald pass ink expected")

	// Tolerance readout: the number the pill was judged against.
	testing.expect(t, strings.contains(pass_svg, "TOL 0.100 MM"), "tolerance chip readout expected")

	// Both volumes closed, so the footer says so instead of warning.
	testing.expect(t, strings.contains(pass_svg, "YES &#8594; YES"), "closed volumes expected")
	testing.expect(t, strings.contains(pass_svg, "BOTH CLOSED VOLUMES"), "closed-volume note expected")
	testing.expect(t, !strings.contains(pass_svg, "OPEN MESH"), "closed sheet must not warn")

	// Regression: mesh B lost watertightness *and* the tolerance was blown.
	fail_data := drst_base_data()
	fail_data.wt_a = true
	fail_data.wt_b = false
	fail_data.hausdorff_mm = 0.84
	fail_data.pass_tol = false
	fail_svg := render_diff_report_svg(fail_data)
	defer delete(fail_svg)
	drst_expect_sheet(t, fail_svg, "failing sheet")

	testing.expect(t, strings.contains(fail_svg, ">FAIL</text>"), "FAIL badge expected")
	testing.expect(t, !strings.contains(fail_svg, ">PASS</text>"), "a failing sheet must not print PASS")
	testing.expect(t, strings.contains(fail_svg, DRS_FAIL), "rose fail ink expected")

	// The watertight warning: A closed, B open.
	testing.expect(t, strings.contains(fail_svg, "YES &#8594; NO"), "A->B watertight regression expected")
	testing.expect(
		t,
		strings.contains(fail_svg, "OPEN MESH &#8212; VOLUME UNRELIABLE"),
		"open-mesh warning expected",
	)
	testing.expect(t, !strings.contains(fail_svg, "BOTH CLOSED VOLUMES"), "warning must replace the note")

	// The tolerance readout survives the failure so the reader can see the bar it
	// overshot, and the blown Hausdorff value reaches the card.
	testing.expect(t, strings.contains(fail_svg, "TOL 0.100 MM"), "tolerance chip readout expected")
	testing.expect(t, strings.contains(fail_svg, "0.840"), "blown hausdorff readout expected")
}

// Caller text is escaped and poisoned numbers become `N/A`: neither raw markup
// nor a NaN/Inf token may reach the document.
@(test)
test_drst_xml_escape_and_nan_safety :: proc(t: ^testing.T) {
	nan := math.nan_f64()
	inf := math.inf_f64(1)
	hostile :: `<script>&"'`

	data := Diff_SVG_Data {
		title = hostile,
		label_a = hostile,
		label_b = hostile,
		tri_a = 10,
		tri_b = 12,
		wt_a = false,
		wt_b = false,
		vol_a = nan,
		vol_b = inf,
		vol_delta_pct = nan,
		area_a = inf,
		area_b = nan,
		area_delta_pct = -inf,
		bbox_delta_mm = {nan, inf, -inf},
		hausdorff_mm = nan,
		rms_mm = inf,
		mean_mm = nan,
		max_a_to_b_mm = nan,
		max_b_to_a_mm = inf,
		tol_mm = nan, // poisoned tolerance falls back to the 0.1 mm floor
		pass_tol = false,
	}
	svg := render_diff_report_svg(data)
	defer delete(svg)
	drst_expect_sheet(t, svg, "hostile sheet")

	// Escaping: every metacharacter of the hostile string, at all three sites.
	testing.expect(
		t,
		strings.contains(svg, `&lt;script&gt;&amp;&quot;&apos;`),
		"hostile text must be XML-escaped",
	)
	testing.expect_value(t, drst_count(svg, `&lt;script&gt;&amp;&quot;&apos;`), 3)
	testing.expect(t, !strings.contains(svg, "<script>"), "raw markup must not reach the sheet")
	testing.expect(t, !strings.contains(svg, "&\"'"), "raw metacharacters must not reach the sheet")

	// The core numeric guarantee: no poisoned token anywhere in the document.
	testing.expect(t, !strings.contains(svg, "NaN"), "NaN must never be printed")
	testing.expect(t, !strings.contains(svg, "Inf"), "Inf must never be printed")
	testing.expect(t, strings.contains(svg, "N/A"), "poisoned metrics must render as N/A")
	testing.expect(t, !strings.contains(svg, "N/A MM"), "an N/A metric must not carry a unit")

	// A poisoned tolerance is replaced by the default floor, not divided by.
	testing.expect(t, strings.contains(svg, "TOL 0.100 MM"), "poisoned tolerance must fall back")

	// Poisoned bbox axes collapse to readable zeros rather than widening a bar.
	testing.expect(t, strings.contains(svg, "0.00 / 0.00 / 0.00"), "poisoned bbox must read as zero")

	// Still an open mesh, so the warning is present with both sides NO.
	testing.expect(t, strings.contains(svg, "NO &#8594; NO"), "both-open watertight readout expected")
	testing.expect(t, strings.contains(svg, ">FAIL</text>"), "FAIL badge expected")
}

// Ownership + the file writer: the sheet leaks nothing under a tracking
// allocator, and `write_diff_report_svg` puts a non-empty document on disk.
@(test)
test_drst_write_file_and_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	data := drst_base_data()

	// Caller-owned string: every byte the renderer takes must come back.
	svg := render_diff_report_svg(data, alloc)
	defer delete(svg, alloc)
	drst_expect_sheet(t, svg, "tracked sheet")

	// A path with nowhere to write is refused before anything is rendered.
	testing.expect(t, !write_diff_report_svg("", data), "empty path must be refused")

	// Round trip through the filesystem, under the per-process name so a
	// concurrent run cannot collide with this one.
	path := fmt.tprintf("/tmp/hwcad_drst_diff_report_%d.svg", os.get_pid())
	defer _ = os.remove(path)
	testing.expect(t, write_diff_report_svg(path, data), "write_diff_report_svg must succeed")
	testing.expect(t, os.exists(path), "report file must exist on disk")

	written, read_err := os.read_entire_file_from_path(path, context.temp_allocator)
	testing.expect_value(t, read_err, nil)
	testing.expect(t, len(written) > 0, "report file must not be empty")
	testing.expect(t, strings.contains(string(written), "<svg"), "written file must hold the sheet")
	testing.expect(t, strings.contains(string(written), ">PASS</text>"), "written file must hold the verdict")
}
