package render

import "core:math"
import "core:strings"
import "core:testing"

@(test)
test_wave58_dfm_v2_report_svg_sanitizes_and_caps :: proc(t: ^testing.T) {
	long_part := strings.repeat("A", 120, context.temp_allocator)
	defer delete(long_part, context.temp_allocator)
	svg := render_dfm_v2_scorecard_svg(DFM_V2_Scorecard_Input{
		part_name  = strings.concatenate({long_part, "\x00\x07"}, context.temp_allocator),
		tri_count  = -5,
		volume_mm3 = -12.3,
		cnc        = {ok = false, errors = -2, warnings = -3},
		sheet      = {ok = true},
		molding    = {ok = true},
		printing   = {ok = true},
	})
	defer delete(svg)
	testing.expect(t, !strings.contains(svg, "\x00"), "control byte NUL stripped")
	testing.expect(t, !strings.contains(svg, "\x07"), "control byte BEL stripped")
	testing.expect(t, !strings.contains(svg, strings.repeat("A", 60, context.temp_allocator)), "part name rune-capped")
	testing.expect(t, strings.contains(svg, "TRIS 0"), "negative tri_count clamped to 0")
	testing.expect(t, strings.contains(svg, "VOL 0.0"), "negative volume clamped to 0")
	testing.expect(t, strings.contains(svg, "ERR 0  |  WARN 0"), "negative error/warn clamped to 0")

	svg2 := render_dfm_v2_scorecard_svg(DFM_V2_Scorecard_Input{
		volume_mm3 = math.nan_f64(),
		cnc        = {ok = true},
		sheet      = {ok = true},
		molding    = {ok = true},
		printing   = {ok = true},
	})
	defer delete(svg2)
	testing.expect(t, !strings.contains(svg2, "NaN") && !strings.contains(svg2, "nan"), "NaN sanitized")
}
