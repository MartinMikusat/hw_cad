package render

import "core:os"
import "core:strings"
import "core:testing"

@(test)
test_wave30_dfm_report_svg_fixes :: proc(t: ^testing.T) {
	data := DFM_Scorecard_Data{
		part_name = strings.repeat("W", 60, context.temp_allocator),
		tri_count = 100,
		watertight = true,
		volume_mm3 = 500,
		thickness_min_mm = 2.0,
		thickness_med_mm = 2.0,
		thickness_p95_mm = 2.0,
		overhang_ratio = 0.1,
		bed_area_mm2 = 100,
		processes = [4]DFM_Process_Card{
			{name = "PRINTING", status = .Pass, finding_count = 0, detail = ""},
			{name = "MOLDING", status = .Warn, finding_count = 0, detail = ""},
			{name = "CNC", status = .Fail, finding_count = 0, detail = ""},
			{name = "SHEET", status = .Pass, finding_count = 0, detail = "OK"},
		},
	}
	svg, ok := render_dfm_scorecard_svg(data)
	defer delete(svg)
	testing.expect(t, ok)

	// Header clipPath protects right border against 44 wide glyphs.
	testing.expect(t, strings.contains(svg, `id="dfm-title-clip"`))

	// WARN/FAIL cards with zero findings and empty detail print NOT EVALUATED,
	// while PASS still prints NO FINDINGS RECORDED.
	testing.expect_value(t, strings.count(svg, "NOT EVALUATED"), 2)
	testing.expect_value(t, strings.count(svg, "NO FINDINGS RECORDED"), 1)

	// Uniform wall thickness spreads MIN (start), MED (middle), P95 (end) cleanly.
	testing.expect(t, strings.contains(svg, `text-anchor="start" font-size="8" fill="#8b94a3">MIN 2.00`))
	testing.expect(t, strings.contains(svg, `text-anchor="middle" font-size="8" fill="#8b94a3">MED 2.00`))
	testing.expect(t, strings.contains(svg, `text-anchor="end" font-size="8" fill="#8b94a3">P95 2.00`))

	// Atomic write leaves no .tmp file behind.
	path := "/tmp/hwcad_wave30_dfm_report_test.svg"
	tmp_path := "/tmp/hwcad_wave30_dfm_report_test.svg.tmp"
	_ = os.remove(path)
	_ = os.remove(tmp_path)
	defer {
		_ = os.remove(path)
		_ = os.remove(tmp_path)
	}
	testing.expect(t, write_dfm_scorecard_svg(path, data))
	_, tmp_err := os.stat(tmp_path, context.temp_allocator)
	testing.expect(t, tmp_err != nil, "atomic write must not leave .tmp file behind")
	_, out_err := os.stat(path, context.temp_allocator)
	testing.expect(t, out_err == nil, "output SVG must exist")
}
