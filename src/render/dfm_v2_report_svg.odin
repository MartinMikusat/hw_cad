package render

import "core:fmt"
import "core:math"
import "core:strings"

// Role: Swiss-Grid Dark DFM v2 4-process manufacturing scorecard SVG (960 x 540).
// Wiring: Deliberately decoupled from `hwcad:dfm` (plain value structs) so `src/render` keeps
//         zero geometry/DFM dependencies.

DFM_V2_SVG_W :: 960
DFM_V2_SVG_H :: 540

DFM_V2_Process_Summary :: struct {
	name:     string, // "CNC", "SHEET", "MOLDING", "PRINTING"
	ok:       bool,
	errors:   int,
	warnings: int,
	metric:   string, // e.g. "SETUPS 3", "CLAMP 12.4 t (+Z)", "WARP 212 mm"
	codes:    []string, // up to 4 rule codes displayed as pills
}

DFM_V2_Scorecard_Input :: struct {
	part_name:  string,
	resin:      string,
	tech:       string,
	tri_count:  int,
	volume_mm3: f64,
	cnc:        DFM_V2_Process_Summary,
	sheet:      DFM_V2_Process_Summary,
	molding:    DFM_V2_Process_Summary,
	printing:   DFM_V2_Process_Summary,
}

@(private = "file")
dv2s_write_escaped :: proc(sb: ^strings.Builder, s: string, max_runes: int) {
	if max_runes <= 0 {
		return
	}
	written := 0
	for ch in s {
		if written >= max_runes {
			break
		}
		switch ch {
		case '&':  strings.write_string(sb, "&amp;");  written += 1
		case '<':  strings.write_string(sb, "&lt;");   written += 1
		case '>':  strings.write_string(sb, "&gt;");   written += 1
		case '"':  strings.write_string(sb, "&quot;"); written += 1
		case '\'': strings.write_string(sb, "&#39;");  written += 1
		case '\t', '\n', '\r':
			strings.write_byte(sb, ' ')
			written += 1
		case:
			// Filter illegal XML 1.0 Char code points (C0/DEL/C1, surrogates, noncharacters).
			if ch < 0x20 || (ch >= 0x7F && ch <= 0x9F) ||
			   (ch >= 0xD800 && ch <= 0xDFFF) ||
			   (ch >= 0xFDD0 && ch <= 0xFDEF) ||
			   (ch & 0xFFFE) == 0xFFFE {
				continue
			}
			strings.write_rune(sb, ch)
			written += 1
		}
	}
}

@(private = "file")
dv2s_draw_card :: proc(sb: ^strings.Builder, x, y, w, h: int, fallback_name: string, c: DFM_V2_Process_Summary) {
	label := c.name if len(c.name) > 0 else fallback_name
	status_text := "PASS" if c.ok else "FAIL"
	status_color := DFM_REPORT_PASS if c.ok else DFM_REPORT_FAIL
	if c.ok && c.warnings > 0 {
		status_color = DFM_REPORT_ACCENT
	}

	fmt.sbprintf(sb, `<rect x="%d" y="%d" width="%d" height="%d" rx="4" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
		x, y, w, h, DFM_REPORT_PANEL, DFM_REPORT_FRAME)
	fmt.sbprintf(sb, `<rect x="%d" y="%d" width="%d" height="3" fill="%s"/>`+"\n",
		x, y, w, status_color)

	fmt.sbprintf(sb, `<text x="%d" y="%d" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="14" font-weight="700">`,
		x + 18, y + 32, DFM_REPORT_TEXT)
	dv2s_write_escaped(sb, label, 24)
	strings.write_string(sb, "</text>\n")

	fmt.sbprintf(sb, `<rect x="%d" y="%d" width="58" height="22" rx="3" fill="%s"/>`+"\n",
		x + w - 76, y + 16, status_color)
	fmt.sbprintf(sb, `<text x="%d" y="%d" text-anchor="middle" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="11" font-weight="700">%s</text>`+"\n",
		x + w - 47, y + 31, DFM_REPORT_BG, status_text)

	errs := max(c.errors, 0)
	warns := max(c.warnings, 0)
	fmt.sbprintf(sb, `<text x="%d" y="%d" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="12">ERR %d  |  WARN %d</text>`+"\n",
		x + 18, y + 60, DFM_REPORT_MUTED, errs, warns)

	if len(c.metric) > 0 {
		fmt.sbprintf(sb, `<text x="%d" y="%d" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="12">`,
			x + 18, y + 84, DFM_REPORT_TEXT)
		dv2s_write_escaped(sb, c.metric, 48)
		strings.write_string(sb, "</text>\n")
	}

	limit := min(len(c.codes), 4)
	for i in 0 ..< limit {
		by := y + 106 + i * 24
		fmt.sbprintf(sb, `<rect x="%d" y="%d" width="%d" height="18" rx="2" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
			x + 18, by, w - 36, DFM_REPORT_BG, DFM_REPORT_FRAME)
		fmt.sbprintf(sb, `<text x="%d" y="%d" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="11">`,
			x + 26, by + 13, DFM_REPORT_ACCENT)
		dv2s_write_escaped(sb, c.codes[i], 52)
		strings.write_string(sb, "</text>\n")
	}
	if limit == 0 {
		fmt.sbprintf(sb, `<text x="%d" y="%d" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="11">No findings</text>`+"\n",
			x + 18, y + 124, DFM_REPORT_MUTED)
	}
}

render_dfm_v2_scorecard_svg :: proc(input: DFM_V2_Scorecard_Input, allocator := context.allocator) -> string {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	sb := strings.builder_make_len_cap(0, 4096, alloc)
	part := input.part_name if len(input.part_name) > 0 else "part"
	resin := input.resin if len(input.resin) > 0 else "abs"
	tech := input.tech if len(input.tech) > 0 else "fdm"
	vol := input.volume_mm3
	if math.is_nan(vol) || math.is_inf(vol, 0) || vol < 0 {
		vol = 0
	}
	tris := max(input.tri_count, 0)
	all_ok := input.cnc.ok && input.sheet.ok && input.molding.ok && input.printing.ok
	overall_label := "PASS" if all_ok else "REVIEW"
	overall_color := DFM_REPORT_PASS if all_ok else DFM_REPORT_ACCENT

	fmt.sbprintf(&sb, `<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">`+"\n",
		DFM_V2_SVG_W, DFM_V2_SVG_H, DFM_V2_SVG_W, DFM_V2_SVG_H)
	fmt.sbprintf(&sb, `<rect width="%d" height="%d" fill="%s"/>`+"\n", DFM_V2_SVG_W, DFM_V2_SVG_H, DFM_REPORT_BG)

	// Header strip.
	fmt.sbprintf(&sb, `<rect x="24" y="20" width="%d" height="64" rx="4" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
		DFM_V2_SVG_W - 48, DFM_REPORT_PANEL, DFM_REPORT_FRAME)
	fmt.sbprintf(&sb, `<rect x="24" y="20" width="%d" height="3" fill="%s"/>`+"\n",
		DFM_V2_SVG_W - 48, DFM_REPORT_ACCENT)
	fmt.sbprintf(&sb, `<text x="44" y="48" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="18" font-weight="700">`,
		DFM_REPORT_TEXT)
	dv2s_write_escaped(&sb, part, 48)
	strings.write_string(&sb, "</text>\n")
	fmt.sbprintf(&sb, `<text x="44" y="70" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="12">TRIS %d  |  VOL `,
		DFM_REPORT_MUTED, tris)
	dfm_report_write_metric(&sb, vol, 1)
	strings.write_string(&sb, " mm^3  |  RESIN ")
	dv2s_write_escaped(&sb, resin, 24)
	strings.write_string(&sb, "  |  TECH ")
	dv2s_write_escaped(&sb, tech, 24)
	strings.write_string(&sb, "</text>\n")

	fmt.sbprintf(&sb, `<rect x="%d" y="38" width="84" height="28" rx="3" fill="%s"/>`+"\n",
		DFM_V2_SVG_W - 128, overall_color)
	fmt.sbprintf(&sb, `<text x="%d" y="57" text-anchor="middle" fill="%s" font-family="ui-monospace,Menlo,monospace" font-size="12" font-weight="700">%s</text>`+"\n",
		DFM_V2_SVG_W - 86, DFM_REPORT_BG, overall_label)

	// 2x2 process scorecard grid.
	cw := 444
	ch := 206
	dv2s_draw_card(&sb, 24, 102, cw, ch, "CNC", input.cnc)
	dv2s_draw_card(&sb, 492, 102, cw, ch, "SHEET", input.sheet)
	dv2s_draw_card(&sb, 24, 320, cw, ch, "MOLDING", input.molding)
	dv2s_draw_card(&sb, 492, 320, cw, ch, "PRINTING", input.printing)

	strings.write_string(&sb, "</svg>\n")
	return strings.to_string(sb)
}
