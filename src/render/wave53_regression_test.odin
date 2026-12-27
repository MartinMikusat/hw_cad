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
