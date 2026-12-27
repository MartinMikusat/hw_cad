package render

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

@(private = "file")
dbs_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "dbs: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "dbs: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(test)
test_dfm_brep_svg_nominal_and_zero_findings :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		dbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	svg := render_dfm_brep_report_svg(DFM_BRep_Report_SVG_Input{
		part_name              = "hex-standoff",
		ok                     = true,
		pull_axis              = {0.0, 0.0, 1.0},
		best_pull_axis         = {0.0, 0.0, 1.0},
		best_zero_draft_planes = 6,
		faces_total            = 20,
		faces_plane            = 10,
		faces_cyl              = 6,
		faces_cone             = 2,
		faces_sphere           = 1,
		faces_torus            = 1,
		faces_bspline          = 0,
		faces_swept            = 0,
		bspline_ratio          = 0.0,
		hole_count             = 4,
		min_hole_diam_mm       = 3.2,
		max_hole_diam_mm       = 6.4,
		min_fillet_r_mm        = 0.5,
		zero_draft_planes      = 10,
		low_draft_planes       = 0,
		min_cone_draft_deg     = 2.5,
		elapsed_ms             = 12.4,
	}, alloc)
	defer delete(svg, alloc)

	testing.expect(t, strings.has_prefix(svg, "<svg"), "must start with <svg")
	testing.expect(t, strings.has_suffix(svg, "</svg>\n"), "must end with </svg>")
	testing.expect(t, strings.contains(svg, `width="960"`), "canvas width 960")
	testing.expect(t, strings.contains(svg, `height="540"`), "canvas height 540")
	testing.expect(t, strings.contains(svg, `viewBox="0 0 960 540"`), "viewBox 960 x 540")
	testing.expect(t, strings.contains(svg, ">PASS<"), "PASS badge")
	testing.expect(t, !strings.contains(svg, ">FAIL<"), "no FAIL badge when ok")
	testing.expect(t, strings.contains(svg, "hex-standoff"), "part name")
	testing.expect(t, strings.contains(svg, "EXACT B-REP DFM") && strings.contains(svg, "ZERO TESSELLATION ERROR"), "subtitle")
	testing.expect(t, strings.contains(svg, "ELAPSED 12.4 ms"), "elapsed pill")
	testing.expect(t, strings.contains(svg, "NO EXACT B-REP FINDINGS"), "empty findings placeholder")
	testing.expect(t, strings.contains(svg, "Analytic Surface Census"), "census card title")
	testing.expect(t, strings.contains(svg, "Key Exact Metrics"), "metrics card title")
	testing.expect(t, strings.contains(svg, "Exact Findings"), "findings card title")

	// All seven surface rows are named.
	labels := [7]string{"PLANE", "CYLINDER", "CONE", "SPHERE", "TORUS", "B-SPLINE", "SWEPT"}
	for label in labels {
		want := fmt.tprintf(">%s<", label)
		testing.expectf(t, strings.contains(svg, want), "census row %s", label)
	}
	// Exact integer counts and shares (10/20 = 50.0%, 6/20 = 30.0%, 2/20 = 10.0%).
	testing.expect(t, strings.contains(svg, ">10<"), "PLANE count 10")
	testing.expect(t, strings.contains(svg, ">6<"), "CYLINDER count 6")
	testing.expect(t, strings.contains(svg, ">2<"), "CONE count 2")
	testing.expect(t, strings.count(svg, ">1<") == 2, "SPHERE and TORUS count 1 each")
	testing.expect(t, strings.count(svg, ">0<") == 2, "B-SPLINE and SWEPT count 0 each")
	testing.expect(t, strings.contains(svg, "50.0%"), "PLANE share")
	testing.expect(t, strings.contains(svg, "30.0%"), "CYLINDER share")
	testing.expect(t, strings.contains(svg, "20 FACES"), "total faces")

	// KPI tiles.
	testing.expect(t, strings.contains(svg, ">4<"), "EXACT HOLES count")
	testing.expect(t, strings.contains(svg, "Ø3.20 / Ø6.40 mm"), "min / max hole diameter")
	testing.expect(t, strings.contains(svg, "R0.50 mm"), "min fillet radius")
	testing.expect(t, strings.contains(svg, ">10 / 0<"), "zero / low draft counts")
	testing.expect(t, strings.contains(svg, "2.50°"), "min cone draft")
	testing.expect(t, strings.contains(svg, "(0.00, 0.00, 1.00)"), "pull axis vector")
	testing.expect(t, strings.contains(svg, "ZERO-DRAFT PLANES 6"), "zero-draft plane count")
}

@(test)
test_dfm_brep_svg_findings_escape_and_nan :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		dbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nan := math.nan_f64()
	inf := math.inf_f64(+1)
	ninf := math.inf_f64(-1)
	findings := [1]DFM_BRep_Finding_SVG{
		{
			is_error = true,
			code     = `brep.<zero>&"draft"`,
			measured = nan,
			limit    = inf,
			message  = `<script>&"bad" message`,
		},
	}

	svg := render_dfm_brep_report_svg(DFM_BRep_Report_SVG_Input{
		part_name              = `<script>&"bad"`,
		ok                     = false,
		pull_axis              = {nan, inf, ninf},
		best_pull_axis         = {inf, nan, 1.0},
		best_zero_draft_planes = -3,
		faces_total            = -20,
		faces_plane            = -5,
		faces_cyl              = 3,
		faces_cone             = -1,
		faces_sphere           = 0,
		faces_torus            = 0,
		faces_bspline          = -2,
		faces_swept            = -1,
		bspline_ratio          = nan,
		hole_count             = -1,
		min_hole_diam_mm       = nan,
		max_hole_diam_mm       = inf,
		min_fillet_r_mm        = ninf,
		zero_draft_planes      = -2,
		low_draft_planes       = -4,
		min_cone_draft_deg     = nan,
		elapsed_ms             = inf,
		findings               = findings[:],
	}, alloc)
	defer delete(svg, alloc)

	testing.expect(t, strings.has_prefix(svg, "<svg"), "must start with <svg")
	testing.expect(t, strings.has_suffix(svg, "</svg>\n"), "must end with </svg>")
	testing.expect(t, strings.contains(svg, ">FAIL<"), "FAIL badge when ok = false")
	testing.expect(t, !strings.contains(svg, "<script>"), "no raw <script> tag anywhere")
	testing.expect(t, strings.contains(svg, "&lt;script&gt;"), "escaped <script> in name and message")
	testing.expect(t, strings.contains(svg, "&amp;&quot;bad&quot;"), "escaped amp/quote in name and message")
	testing.expect(t, strings.contains(svg, "brep.&lt;zero&gt;&amp;&quot;draft&quot;"), "escaped finding code")
	testing.expect(t, !strings.contains(svg, "NaN"), "no NaN literal")
	testing.expect(t, !strings.contains(svg, "Inf"), "no Inf literal")
	testing.expect(t, !strings.contains(svg, `width="-`), "no negative width")
	testing.expect(t, !strings.contains(svg, ">-"), "no negative integer count rendered")
	testing.expect(t, strings.contains(svg, "[ERROR]"), "error pill")
	testing.expect(t, !strings.contains(svg, "[WARN]"), "no warn pill for a single error finding")
	testing.expect(t, strings.contains(svg, " / "), "measured / limit separator")
	// Negative counts clamp to zero; only CYLINDER = 3 remains in the census.
	testing.expect(t, strings.contains(svg, "3 FACES"), "census total falls back to clamped sum")
	testing.expect(t, strings.contains(svg, "100.0%"), "clamped CYLINDER share")
}

@(test)
test_dfm_brep_svg_truncates_many_findings :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		dbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	findings: [10]DFM_BRep_Finding_SVG
	for i in 0 ..< len(findings) {
		findings[i] = DFM_BRep_Finding_SVG{
			is_error = i % 2 == 0,
			code     = "brep.draft",
			measured = f64(i) * 0.1,
			limit    = 0.5,
			message  = fmt.tprintf("finding row %d", i),
		}
	}

	svg := render_dfm_brep_report_svg(DFM_BRep_Report_SVG_Input{
		part_name   = "many-findings",
		ok          = false,
		faces_total = 4,
		faces_plane = 4,
		elapsed_ms  = 2.0,
		findings    = findings[:],
	}, alloc)
	defer delete(svg, alloc)

	testing.expect(t, strings.has_prefix(svg, "<svg"), "must start with <svg")
	testing.expect(t, strings.has_suffix(svg, "</svg>\n"), "must end with </svg>")
	rows := strings.count(svg, "[ERROR]") + strings.count(svg, "[WARN]")
	testing.expectf(t, rows <= 6, "at most 6 finding rows, got %d", rows)
	testing.expectf(t, rows == 6, "exactly 6 finding rows rendered, got %d", rows)
	testing.expect(t, strings.contains(svg, "+4 more"), "+4 more indicator")
	testing.expect(t, strings.contains(svg, "10 FINDINGS"), "total finding count")
	testing.expect(t, strings.contains(svg, "finding row 5"), "6th row is rendered")
	testing.expect(t, !strings.contains(svg, "finding row 6"), "7th row is not rendered")
}
