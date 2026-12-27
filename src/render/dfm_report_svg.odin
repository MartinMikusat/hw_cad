package render

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Swiss-Grid Dark DFM scorecard sheet — one 800 x 460 card that answers
// "can this part be made?" at a glance: a 2x2 process verdict grid plus a
// footer strip with wall thickness, overhang and bed contact.
// Wiring: deliberately decoupled from `dfm`: the node takes plain input structs
// declared right here, so the render layer keeps zero geometry/diagnostic
// dependencies and any caller can fill the cards from its own findings.

DFM_REPORT_SVG_WIDTH :: 800
DFM_REPORT_SVG_HEIGHT :: 460

// Swiss Grid Dark ink, identical to `SECTION_SVG_DARK` so a sheet set exported
// together reads as one family.
DFM_REPORT_BG :: "#0b0e13"
DFM_REPORT_PANEL :: "#11161f"
DFM_REPORT_FRAME :: "#2a323f"
DFM_REPORT_TEXT :: "#e5e7eb"
DFM_REPORT_MUTED :: "#8b94a3"
DFM_REPORT_ACCENT :: "#f59e0b"

// Verdict chips: emerald / amber / rose, chosen to stay distinguishable in
// greyscale as well (their lightness is monotone with severity).
DFM_REPORT_PASS :: "#10b981"
DFM_REPORT_FAIL :: "#ef4444"

DFM_REPORT_DEFAULT_PART :: "Unnamed Part"

// Share of the surface past the 45 degree support limit (0..1): emerald while
// printable, amber above the warn threshold, rose above the fail threshold.
DFM_REPORT_OVERHANG_WARN :: 0.3
DFM_REPORT_OVERHANG_FAIL :: 0.5

// Rune budgets keep a runaway label from overrunning its box; the truncation is
// applied after escaping, so an entity is never cut in half.
DFM_REPORT_PART_MAX_RUNES :: 44
DFM_REPORT_NAME_MAX_RUNES :: 20
DFM_REPORT_DETAIL_MAX_RUNES :: 64

DFM_Scorecard_Status :: enum u8 {
	Pass,
	Warn,
	Fail,
}

DFM_Process_Card :: struct {
	name:          string, // "PRINTING", "MOLDING", "CNC", "SHEET"
	status:        DFM_Scorecard_Status,
	finding_count: int,
	detail:        string, // concise 1-line summary
}

DFM_Scorecard_Data :: struct {
	part_name:        string,
	tri_count:        int,
	watertight:       bool,
	volume_mm3:       f64,
	thickness_min_mm: f64,
	thickness_med_mm: f64,
	thickness_p95_mm: f64,
	overhang_ratio:   f64, // 0..1
	bed_area_mm2:     f64,
	processes:        [4]DFM_Process_Card,
}

dfm_report_finite :: proc(v: f64, fallback: f64) -> f64 {
	if math.is_nan(v) || math.is_inf(v, 0) {
		return fallback
	}
	return v
}

// A metric that cannot be negative (volume, thickness, area) becomes `0` when it
// is non-finite or merely out of range: a poisoned reading never widens a box.
dfm_report_non_negative :: proc(v: f64) -> f64 {
	value := dfm_report_finite(v, 0)
	if !(value > 0) {
		return 0
	}
	return value
}

// Above this magnitude a metric is printed with `%g` instead of fixed-point:
// a value near 1e9 would otherwise spill a 300-digit string over its box.
// Everything a reader actually meets keeps the exact `%.1f` / `%.2f` digits.
DFM_REPORT_METRIC_COMPACT_AT :: 1.0e9

dfm_report_write_metric :: proc(sb: ^strings.Builder, value: f64, digits: int) {
	v := dfm_report_finite(value, 0)
	if v >= DFM_REPORT_METRIC_COMPACT_AT || v <= -DFM_REPORT_METRIC_COMPACT_AT {
		fmt.sbprintf(sb, "%g", v)
		return
	}
	switch digits {
	case 1:
		fmt.sbprintf(sb, "%.1f", v)
	case:
		fmt.sbprintf(sb, "%.2f", v)
	}
}

// Escape the five XML metacharacters so a part name such as `<tag>&"name"`
// cannot break the sheet. Anything outside the XML 1.0 `Char` production is
// dropped rather than emitted: C0 controls, DEL/C1 (0x7F..0x9F), UTF-16
// surrogates, U+FDD0..U+FDEF and the *FFFE / *FFFF noncharacters of every
// plane. The line-breaking whitespace controls (tab/LF/CR/vertical tab/form
// feed) become a single space instead of vanishing: dropping them would fuse
// the two words they separated into one nonsense token. `max_runes` counts
// rendered Unicode characters (XML entities like `&amp;` render as one glyph
// in SVG); a value longer than the budget is cut and marked with an ASCII
// ellipsis so the reader can tell a shortened label from a complete one.
dfm_report_escape :: proc(sb: ^strings.Builder, value: string, max_runes: int) {
	if max_runes <= 0 {
		return
	}
	written := 0
	truncated := false
	for ch in value {
		if written >= max_runes {
			truncated = true
			break
		}
		emit := true
		switch ch {
		case '&':
			strings.write_string(sb, "&amp;")
		case '<':
			strings.write_string(sb, "&lt;")
		case '>':
			strings.write_string(sb, "&gt;")
		case '"':
			strings.write_string(sb, "&quot;")
		case '\'':
			strings.write_string(sb, "&apos;")
		case '\t', '\n', '\r', '\v', '\f':
			// Keep the word break, keep the one-line contract.
			strings.write_rune(sb, ' ')
		case:
			// `noncharacter` covers U+FDD0..U+FDEF and the last two runes of
			// every plane; surrogates would decode to an invalid XML document.
			noncharacter := (ch & 0xFFFE) == 0xFFFE || (ch >= 0xFDD0 && ch <= 0xFDEF)
			surrogate := ch >= 0xD800 && ch <= 0xDFFF
			if ch >= ' ' && ch <= 0x10FFFF && !noncharacter && !surrogate && !(ch >= 0x7F && ch <= 0x9F) {
				strings.write_rune(sb, ch)
			} else {
				emit = false
			}
		}
		if emit {
			written += 1
		}
	}
	if truncated {
		strings.write_string(sb, "...")
	}
}

dfm_report_status_label :: proc(status: DFM_Scorecard_Status) -> string {
	switch status {
	case .Pass:
		return "PASS"
	case .Warn:
		return "WARN"
	case .Fail:
		return "FAIL"
	}
	return "WARN"
}

dfm_report_status_color :: proc(status: DFM_Scorecard_Status) -> string {
	switch status {
	case .Pass:
		return DFM_REPORT_PASS
	case .Warn:
		return DFM_REPORT_ACCENT
	case .Fail:
		return DFM_REPORT_FAIL
	}
	return DFM_REPORT_ACCENT
}

// One process verdict cell: name, colour-coded badge, finding count and the
// escaped one-line detail.
dfm_report_card :: proc(sb: ^strings.Builder, card: DFM_Process_Card, x: f64, y: f64, w: f64, h: f64) {
	status_color := dfm_report_status_color(card.status)
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" stroke="%s" stroke-width="1"/>`,
		x,
		y,
		w,
		h,
		DFM_REPORT_PANEL,
		DFM_REPORT_FRAME,
	)

	// Process name.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="12" font-weight="700" letter-spacing="1.8" fill="%s">`,
		x + 16.0,
		y + 30.0,
		DFM_REPORT_TEXT,
	)
	if len(card.name) > 0 {
		dfm_report_escape(sb, card.name, DFM_REPORT_NAME_MAX_RUNES)
	} else {
		strings.write_string(sb, "PROCESS")
	}
	strings.write_string(sb, "</text>")

	// Verdict chip: solid fill so the status survives greyscale and thumbnail
	// scaling, with the label knocked out in the sheet background ink.
	badge_w, badge_h := 76.0, 22.0
	badge_x := x + w - badge_w - 16.0
	badge_y := y + 16.0
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" rx="3" fill="%s" stroke="none"/>`,
		badge_x,
		badge_y,
		badge_w,
		badge_h,
		status_color,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="middle" font-size="10" font-weight="700" letter-spacing="1.2" fill="%s">%s</text>`,
		badge_x + badge_w * 0.5,
		badge_y + 15.0,
		DFM_REPORT_BG,
		dfm_report_status_label(card.status),
	)

	findings := card.finding_count
	if findings < 0 {
		findings = 0
	}
	finding_label := "FINDING" if findings == 1 else "FINDINGS"
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="9" letter-spacing="1.4" fill="%s">%d %s</text>`,
		x + 16.0,
		y + 58.0,
		DFM_REPORT_MUTED,
		findings,
		finding_label,
	)

	// Hairline rule separates the verdict block from the free-text detail.
	fmt.sbprintf(
		sb,
		`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
		x + 16.0,
		y + 70.0,
		x + w - 16.0,
		y + 70.0,
		DFM_REPORT_FRAME,
	)

	// The detail line lives inside a clip rect matching the card interior
	// (`w - 32`, i.e. the 16pt gutters on both sides): even a message the rune
	// budget cannot tame stops at the card edge instead of bleeding into the
	// gutter or under the neighbouring card. The id is derived from the card
	// origin, which is unique per cell, so no counter state is needed.
	clip_id := fmt.tprintf("dfm-detail-%d-%d", i32(x), i32(y))
	fmt.sbprintf(
		sb,
		`<defs><clipPath id="%s"><rect x="%.2f" y="%.2f" width="%.2f" height="%.2f"/></clipPath></defs>`,
		clip_id,
		x + 16.0,
		y + 86.0,
		w - 32.0,
		20.0,
	)
	fmt.sbprintf(
		sb,
		`<g clip-path="url(#%s)"><text x="%.2f" y="%.2f" font-size="9" fill="%s">`,
		clip_id,
		x + 16.0,
		y + 100.0,
		DFM_REPORT_TEXT,
	)
	if len(card.detail) > 0 {
		dfm_report_escape(sb, card.detail, DFM_REPORT_DETAIL_MAX_RUNES)
	} else if findings > 0 {
		// A verdict with findings but no prose still points at the count instead
		// of contradicting its own FAIL/WARN badge.
		fmt.sbprintf(sb, "SEE %d %s", findings, finding_label)
	} else if card.status != .Pass {
		strings.write_string(sb, "NOT EVALUATED")
	} else {
		strings.write_string(sb, "NO FINDINGS RECORDED")
	}
	strings.write_string(sb, "</text></g>")
}

// Pick the text anchor that keeps a gauge label's glyph box inside its track: a
// label pinned near an end grows inwards, everything else centres on its tick.
// `half_w` is the half-width of the widest label the caller prints there.
dfm_report_gauge_anchor :: proc(x: f64, x0: f64, x1: f64, half_w: f64) -> string {
	if x <= x0 + half_w {
		return "start"
	}
	if x >= x1 - half_w {
		return "end"
	}
	return "middle"
}

// Footer: wall-thickness range bar (min / med / p95), overhang meter and bed
// contact readout, all on one baseline. A negative `overhang` means the source
// metric was NaN/Inf, i.e. the caller has no reading to show.
dfm_report_footer :: proc(
	sb: ^strings.Builder,
	t_min, t_med, t_p95, overhang, bed_area: f64,
	bar_y: f64,
	w: f64,
	margin: f64,
) {
	bar_h := 52.0
	// Three equal columns derived from `margin` and `w`: a non-default sheet
	// width or margin still divides into clean thirds instead of colliding with
	// the 800pt hard-coded dividers.
	col_w := (w - 2.0 * margin) / 3.0
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" stroke="%s" stroke-width="1"/>`,
		margin,
		bar_y,
		w - 2.0 * margin,
		bar_h,
		DFM_REPORT_PANEL,
		DFM_REPORT_FRAME,
	)
	for col in 1..<3 {
		divider_x := margin + f64(col) * col_w
		fmt.sbprintf(
			sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			divider_x,
			bar_y + 10.0,
			divider_x,
			bar_y + bar_h - 10.0,
			DFM_REPORT_FRAME,
		)
	}

	// Wall thickness: the track spans 0..p95 so the ticks sit where the numbers
	// suggest, and the min..p95 band reads as the bulk of the wall stock.
	th_x0 := margin + 12.0
	th_x1 := margin + col_w - 12.0
	th_w := th_x1 - th_x0
	track_y := bar_y + 20.0
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="8" letter-spacing="1.5" fill="%s">WALL THICKNESS (MM)</text>`,
		th_x0,
		bar_y + 16.0,
		DFM_REPORT_MUTED,
	)
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="8" fill="%s" stroke="none"/>`,
		th_x0,
		track_y,
		th_w,
		DFM_REPORT_BG,
	)

	th_span := max(t_p95, max(t_med, t_min))
	if !(th_span > 0) {
		th_span = 1.0
	}
	frac_min := clamp(t_min / th_span, 0.0, 1.0)
	frac_med := clamp(t_med / th_span, 0.0, 1.0)
	frac_p95 := clamp(t_p95 / th_span, 0.0, 1.0)
	band_x0 := th_x0 + min(frac_min, frac_p95) * th_w
	band_x1 := th_x0 + max(frac_min, frac_p95) * th_w
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="8" fill="%s" fill-opacity="0.30" stroke="none"/>`,
		band_x0,
		track_y,
		max(band_x1 - band_x0, 0.0),
		DFM_REPORT_ACCENT,
	)
	for frac in ([3]f64{frac_min, frac_med, frac_p95}) {
		tick_x := th_x0 + frac * th_w
		fmt.sbprintf(
			sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1.5"/>`,
			tick_x,
			bar_y + 18.0,
			tick_x,
			bar_y + 30.0,
			DFM_REPORT_TEXT,
		)
	}
	// MIN, MED and P95 ride their own ticks so the numbers line up with the marks
	// above them. When the distribution collapses (uniform wall thickness) or
	// the column is narrow, spread the labels across the track so they never
	// draw on top of one another.
	min_label_x := clamp(th_x0 + frac_min * th_w, th_x0, th_x1)
	p95_label_x := clamp(th_x0 + frac_p95 * th_w, th_x0, th_x1)
	med_lo := th_x0 + 52.0
	med_hi := max(med_lo, th_x1 - 56.0)
	med_label_x := clamp(th_x0 + frac_med * th_w, med_lo, med_hi)
	min_anchor := dfm_report_gauge_anchor(min_label_x, th_x0, th_x1, 30.0)
	p95_anchor := dfm_report_gauge_anchor(p95_label_x, th_x0, th_x1, 32.0)
	if p95_label_x - min_label_x < 40.0 || th_w < 108.0 {
		min_label_x = th_x0
		min_anchor = "start"
		med_label_x = th_x0 + th_w * 0.5
		p95_label_x = th_x1
		p95_anchor = "end"
	}
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="%s" font-size="8" fill="%s">MIN `,
		min_label_x,
		bar_y + 42.0,
		min_anchor,
		DFM_REPORT_MUTED,
	)
	dfm_report_write_metric(sb, t_min, 2)
	strings.write_string(sb, "</text>")
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="middle" font-size="8" fill="%s">MED `,
		med_label_x,
		bar_y + 42.0,
		DFM_REPORT_MUTED,
	)
	dfm_report_write_metric(sb, t_med, 2)
	strings.write_string(sb, "</text>")
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="%s" font-size="8" fill="%s">P95 `,
		p95_label_x,
		bar_y + 42.0,
		p95_anchor,
		DFM_REPORT_MUTED,
	)
	dfm_report_write_metric(sb, t_p95, 2)
	strings.write_string(sb, "</text>")

	// Overhang: share of the surface past the 45 degree support limit. A
	// negative input means the caller had no finite reading, which is *not* the
	// same as a perfect 0%: it renders as a neutral, muted "N/A" instead of a
	// green PASS that would vouch for a number nobody measured.
	have_overhang := overhang >= 0.0
	oh_frac := clamp(overhang, 0.0, 1.0)
	oh_x0 := margin + col_w + 12.0
	oh_x1 := margin + 2.0 * col_w - 12.0
	oh_w := oh_x1 - oh_x0
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="8" letter-spacing="1.5" fill="%s">OVERHANG</text>`,
		oh_x0,
		bar_y + 16.0,
		DFM_REPORT_MUTED,
	)
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="8" fill="%s" stroke="none"/>`,
		oh_x0,
		track_y,
		oh_w,
		DFM_REPORT_BG,
	)
	oh_color := DFM_REPORT_PASS
	if !have_overhang {
		oh_color = DFM_REPORT_MUTED
	} else if oh_frac > DFM_REPORT_OVERHANG_FAIL {
		oh_color = DFM_REPORT_FAIL
	} else if oh_frac > DFM_REPORT_OVERHANG_WARN {
		oh_color = DFM_REPORT_ACCENT
	}
	if have_overhang {
		fmt.sbprintf(
			sb,
			`<rect x="%.2f" y="%.2f" width="%.2f" height="8" fill="%s" stroke="none"/>`,
			oh_x0,
			track_y,
			oh_w * oh_frac,
			oh_color,
		)
	} else {
		// Neutral hatch-free muted track: shows the meter exists without
		// implying a measured value.
		fmt.sbprintf(
			sb,
			`<rect x="%.2f" y="%.2f" width="%.2f" height="8" fill="%s" fill-opacity="0.25" stroke="none"/>`,
			oh_x0,
			track_y,
			oh_w,
			DFM_REPORT_MUTED,
		)
	}
	if have_overhang {
		fmt.sbprintf(
			sb,
			`<text x="%.2f" y="%.2f" font-size="8" fill="%s">%.1f%% OVER 45&#176;</text>`,
			oh_x0,
			bar_y + 42.0,
			oh_color,
			oh_frac * 100.0,
		)
	} else {
		fmt.sbprintf(
			sb,
			`<text x="%.2f" y="%.2f" font-size="8" fill="%s">N/A &#183; NO READING</text>`,
			oh_x0,
			bar_y + 42.0,
			oh_color,
		)
	}

	// Bed contact area: the single number that decides if the part needs
	// supports, a raft or a re-orientation before the first layer.
	bed_x := margin + 2.0 * col_w + 12.0
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="8" letter-spacing="1.5" fill="%s">BED CONTACT</text>`,
		bed_x,
		bar_y + 16.0,
		DFM_REPORT_MUTED,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="14" font-weight="700" fill="%s">`,
		bed_x,
		bar_y + 38.0,
		DFM_REPORT_ACCENT,
	)
	dfm_report_write_metric(sb, bed_area, 1)
	strings.write_string(sb, " MM&#178;</text>")
}

// Caller owns the returned SVG string (`delete(svg, allocator)`).
render_dfm_scorecard_svg :: proc(
	data: DFM_Scorecard_Data,
	allocator := context.allocator,
) -> (svg: string, ok: bool) {
	w := f64(DFM_REPORT_SVG_WIDTH)
	h := f64(DFM_REPORT_SVG_HEIGHT)
	margin := 32.0

	part_name := data.part_name
	if len(part_name) == 0 {
		part_name = DFM_REPORT_DEFAULT_PART
	}

	// Every metric is sanitised before it reaches `%.2f`: a NaN or Inf would
	// otherwise be printed verbatim and poison any downstream parser.
	tri := data.tri_count
	if tri < 0 {
		tri = 0
	}
	volume := dfm_report_non_negative(data.volume_mm3)
	t_min := dfm_report_non_negative(data.thickness_min_mm)
	t_med := dfm_report_non_negative(data.thickness_med_mm)
	t_p95 := dfm_report_non_negative(data.thickness_p95_mm)
	// Whether the source actually measured an overhang is decided *before*
	// sanitising: `dfm_report_finite` would happily turn NaN/Inf into 0.0, and a
	// fabricated 0% would read as a green PASS for a number nobody measured. The
	// footer takes a negative value as "no reading" (it is otherwise 0..1).
	have_overhang := !math.is_nan(data.overhang_ratio) && !math.is_inf(data.overhang_ratio, 0)
	overhang := clamp(dfm_report_finite(data.overhang_ratio, 0), 0.0, 1.0)
	overhang_arg := overhang if have_overhang else -1.0
	bed_area := dfm_report_non_negative(data.bed_area_mm2)

	sb := strings.builder_make_len_cap(0, 8192, allocator)
	fmt.sbprintf(
		&sb,
		`<svg xmlns="http://www.w3.org/2000/svg" version="1.1" width="%d" height="%d" viewBox="0 0 %.1f %.1f" font-family="Helvetica,Arial,sans-serif" font-size="10">`,
		DFM_REPORT_SVG_WIDTH,
		DFM_REPORT_SVG_HEIGHT,
		w,
		h,
	)
	fmt.sbprintf(&sb, `<rect width="%.1f" height="%.1f" fill="%s" stroke="none"/>`, w, h, DFM_REPORT_BG)

	// Header: part identity on the left, sheet tag on the right, one metadata
	// line underneath so the verdict grid starts from a known baseline.
	fmt.sbprintf(
		&sb,
		`<text x="%.2f" y="%.2f" text-anchor="end" font-size="9" letter-spacing="2" fill="%s">DFM SCORECARD &#183; SWISS GRID</text>`,
		w - margin,
		28.0,
		DFM_REPORT_ACCENT,
	)
	// Clip the header title to the sheet body width so 44 wide glyphs never
	// spill past the right border.
	fmt.sbprintf(
		&sb,
		`<defs><clipPath id="dfm-title-clip"><rect x="%.2f" y="14.00" width="%.2f" height="36.00"/></clipPath></defs>`,
		margin,
		w - 2.0 * margin,
	)
	fmt.sbprintf(
		&sb,
		`<g clip-path="url(#dfm-title-clip)"><text x="%.2f" y="%.2f" font-size="24" font-weight="700" letter-spacing="0.5" fill="%s">`,
		margin,
		42.0,
		DFM_REPORT_TEXT,
	)
	dfm_report_escape(&sb, part_name, DFM_REPORT_PART_MAX_RUNES)
	strings.write_string(&sb, "</text></g>")
	fmt.sbprintf(
		&sb,
		`<text x="%.2f" y="%.2f" font-size="9" letter-spacing="1.2" fill="%s">%d TRIANGLES &#183; %s &#183; VOLUME `,
		margin,
		62.0,
		DFM_REPORT_MUTED,
		tri,
		data.watertight ? "WATERTIGHT" : "OPEN MESH",
	)
	dfm_report_write_metric(&sb, volume, 1)
	strings.write_string(&sb, " MM&#179;</text>")
	fmt.sbprintf(
		&sb,
		`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
		margin,
		76.0,
		w - margin,
		76.0,
		DFM_REPORT_FRAME,
	)

	// 2x2 process verdict grid.
	card_w, card_h, gap := 360.0, 132.0, 12.0
	for i in 0..<4 {
		col := i % 2
		row := i / 2
		card_x := margin + f64(col) * (card_w + 16.0)
		card_y := 88.0 + f64(row) * (card_h + gap)
		dfm_report_card(&sb, data.processes[i], card_x, card_y, card_w, card_h)
	}

	dfm_report_footer(&sb, t_min, t_med, t_p95, overhang_arg, bed_area, 376.0, w, margin)

	fmt.sbprintf(
		&sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="none" stroke="%s" stroke-width="1"/>`,
		8.0,
		8.0,
		w - 16.0,
		h - 16.0,
		DFM_REPORT_FRAME,
	)
	strings.write_string(&sb, "</svg>\n")
	return strings.to_string(sb), true
}

write_dfm_scorecard_svg :: proc(
	path: string,
	data: DFM_Scorecard_Data,
) -> bool {
	// Reject a missing destination before rendering: no point allocating a
	// multi-kilobyte sheet that can never be written.
	if len(path) == 0 {
		return false
	}
	doc, ok := render_dfm_scorecard_svg(data)
	if !ok || len(doc) == 0 {
		if len(doc) > 0 {
			delete(doc)
		}
		return false
	}
	defer delete(doc)
	tmp_path := strings.concatenate({path, ".tmp"}, context.temp_allocator)
	defer delete(tmp_path, context.temp_allocator)
	if os.write_entire_file_from_string(tmp_path, doc) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	if os.rename(tmp_path, path) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	return true
}
