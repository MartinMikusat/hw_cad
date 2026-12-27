package render

import "core:mem"
import "core:strings"
import "core:testing"

@(test)
test_wave53_section_svg_nil_allocator :: proc(t: ^testing.T) {
	loop := [][2]f64{{0, 0}, {10, 0}, {0, 10}}
	loops := [][][2]f64{loop}
	zero_alloc: mem.Allocator
	svg, ok := render_section_svg(loops, DEFAULT_SECTION_SVG_OPTIONS, zero_alloc)
	testing.expect(t, !ok && len(svg) == 0, "nil allocator rejected cleanly")
}

@(test)
test_wave53_section_svg_rejects_overflow_or_keeps_finite :: proc(t: ^testing.T) {
	loop := [][2]f64{{0, 0}, {1e308, 0}, {0, 1e308}}
	loops := [][][2]f64{loop}
	svg, ok := render_section_svg(loops)
	if ok {
		defer delete(svg)
		testing.expect(t, !strings.contains(svg, "Inf"), "no Inf in section SVG")
		testing.expect(t, !strings.contains(svg, "inf"), "no inf in section SVG")
		testing.expect(t, !strings.contains(svg, "NaN"), "no NaN in section SVG")
		testing.expect(t, !strings.contains(svg, "nan"), "no nan in section SVG")
	}
}

@(test)
test_wave53_diff_report_compact_metric_width :: proc(t: ^testing.T) {
	sb := strings.builder_make(context.temp_allocator)
	drs_write_metric(&sb, 1.2345678901234e+12, 2)
	s := strings.to_string(sb)
	testing.expect(t, len(s) <= 10, "compact metric fits card width")
	testing.expect(t, !strings.contains(s, "1.234567"), "compact metric truncates shortest round-trip noise")

	sb2 := strings.builder_make(context.temp_allocator)
	drs_write_metric(&sb2, -0.0, 3)
	testing.expect_value(t, strings.to_string(sb2), "0.000")
}

