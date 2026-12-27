package render

import "core:mem"
import "core:strings"
import "core:testing"

@(private = "file")
dv2s_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "dv2s: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "dv2s: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(test)
test_dfmv2svg_valid_xml_and_all_four_cards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		dv2s_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	cnc_codes := [2]string{"cnc.undercut", "cnc.tall_feature"}
	mold_codes := [1]string{"molding.clamp_large_press"}
	in_data := DFM_V2_Scorecard_Input{
		part_name  = "nema17_mount",
		resin      = "nylon_gf",
		tech       = "fdm",
		tri_count  = 1240,
		volume_mm3 = 8420.5,
		cnc        = {name = "CNC", ok = false, errors = 1, warnings = 1, metric = "SETUPS 4", codes = cnc_codes[:]},
		sheet      = {name = "SHEET", ok = true, errors = 0, warnings = 0, metric = "THICK 2.0 mm"},
		molding    = {name = "MOLDING", ok = true, errors = 0, warnings = 1, metric = "CLAMP 12.4 t (+Z)", codes = mold_codes[:]},
		printing   = {name = "PRINTING", ok = true, errors = 0, warnings = 0, metric = "WARP 60 mm"},
	}
	svg := render_dfm_v2_scorecard_svg(in_data, alloc)
	defer delete(svg, alloc)

	testing.expect(t, strings.has_prefix(svg, "<svg"), "must start with <svg")
	testing.expect(t, strings.has_suffix(svg, "</svg>\n"), "must end with </svg>")
	testing.expect(t, strings.contains(svg, "CNC") && strings.contains(svg, "SHEET") &&
		strings.contains(svg, "MOLDING") && strings.contains(svg, "PRINTING"), "all 4 process cards")
	testing.expect(t, strings.contains(svg, "nylon_gf") && strings.contains(svg, "CLAMP 12.4 t"), "resin and metric")
	testing.expect(t, strings.contains(svg, "REVIEW"), "overall REVIEW when any process fails")
}

@(test)
test_dfmv2svg_escapes_special_chars_in_name_and_codes :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		dv2s_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	codes := [1]string{"cnc.<bad>&\"code\""}
	svg := render_dfm_v2_scorecard_svg(DFM_V2_Scorecard_Input{
		part_name = "a<b&c>\"d'",
		cnc       = {name = "CNC", ok = false, errors = 1, codes = codes[:]},
		sheet     = {ok = true},
		molding   = {ok = true},
		printing  = {ok = true},
	}, alloc)
	defer delete(svg, alloc)

	testing.expect(t, !strings.contains(svg, "<b&c>"), "raw unescaped chars forbidden")
	testing.expect(t, strings.contains(svg, "a&lt;b&amp;c&gt;&quot;d&#39;"), "escaped part name")
	testing.expect(t, strings.contains(svg, "cnc.&lt;bad&gt;&amp;&quot;code&quot;"), "escaped code")
}

@(test)
test_dfmv2svg_handles_zero_findings_and_empty_names :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		dv2s_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	svg := render_dfm_v2_scorecard_svg(DFM_V2_Scorecard_Input{
		cnc      = {ok = true},
		sheet    = {ok = true},
		molding  = {ok = true},
		printing = {ok = true},
	}, alloc)
	defer delete(svg, alloc)

	testing.expect(t, strings.contains(svg, "PASS"), "overall PASS when all 4 pass")
	testing.expect(t, strings.contains(svg, "No findings"), "empty findings placeholder")
}
