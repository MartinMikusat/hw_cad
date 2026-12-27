package render

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Swiss-Grid Dark differential scorecard — one 800 x 460 sheet that answers
// "does mesh B match mesh A?" at a glance: a PASS/FAIL pill with the scalar
// tolerance in the header, four KPI cards (Hausdorff, RMS, volume delta, area
// delta), a distance bar profile drawn against a dashed tolerance threshold, and
// a topology footer strip (triangles, watertightness, bbox delta).
// Wiring: deliberately decoupled from `brep` and the mesh differ: the node takes
// a plain `Diff_SVG_Data` declared right here, so the render layer keeps zero
// geometry dependencies and any caller — the `hw_cad diff` CLI, the MCP
// `cad_mesh_diff` tool, a differential fixture — fills the cards from its own
// comparison result. Every symbol carries the `drs_` prefix so nothing collides
// with the sibling sheets in package `render`.
//
// Caller owns the returned string: `delete(svg, allocator)`.

DRS_WIDTH :: 800
DRS_HEIGHT :: 460

// Swiss Grid Dark ink, identical to `DFM_REPORT_*` / `SKETCH_SVG_*` so a sheet
// set exported together reads as one family.
DRS_BG :: "#0b0e13"
DRS_PANEL :: "#11161f"
DRS_FRAME :: "#2a323f"
DRS_TEXT :: "#e5e7eb"
DRS_MUTED :: "#8b94a3"
DRS_ACCENT :: "#f59e0b"

// Verdict chips: emerald / amber / rose. Lightness is monotone with severity so
// the status still reads in greyscale and at thumbnail scale.
DRS_PASS :: "#22c55e"
DRS_FAIL :: "#ef4444"

// One step darker than the frame so the 20 px Swiss grid stays a texture rather
// than a second set of boxes under the cards.
DRS_GRID :: "#161d29"
DRS_GRID_STEP :: 20.0
DRS_GRID_MAX_LINES :: 128

// Tabular monospace for every number, so stacked sheets line up column to
// column and a changing digit count never shifts a unit label.
DRS_MONO :: "ui-monospace,Menlo,Consolas,monospace"

DRS_DEFAULT_TITLE :: "Mesh Diff"
DRS_DEFAULT_LABEL_A :: "Reference"
DRS_DEFAULT_LABEL_B :: "Candidate"
DRS_DEFAULT_TOL_MM :: 0.1

// Rune budgets keep a runaway label from overrunning its box; truncation runs
// *after* escaping, so an entity is never cut in half mid-`&amp;`.
DRS_TITLE_MAX_RUNES :: 34
DRS_LABEL_MAX_RUNES :: 18

// Relative band a volume / area delta may drift before it stops being noise:
// under 0.5 % is a pass, up to 2 % warns, beyond that the mesh geometry moved.
DRS_PCT_PASS :: 0.5
DRS_PCT_FAIL :: 2.0

// Above this magnitude a metric is printed with `%g` instead of fixed-point. The
// threshold is sized to the 175 px KPI card: the widest fixed-point form is `%g`-free
// two-decimal (e.g. `999999.99`, nine glyphs), while a denominator-floored delta such
// as `99999999.99` would spill fourteen glyphs of 24 px monospace straight over the
// card edge and into the neighbouring one.
DRS_METRIC_COMPACT_AT :: 1.0e6

// KPI row geometry: four cards share the sheet width exactly
// (4 * 175 + 3 * 12 == 800 - 2 * 32).
DRS_CARD_W :: 175.0
DRS_CARD_GAP :: 12.0
DRS_CARD_Y :: 88.0
DRS_CARD_H :: 104.0
DRS_PANEL_Y :: 204.0
DRS_PANEL_H :: 132.0
DRS_FOOTER_Y :: 348.0
DRS_FOOTER_H :: 80.0

// Severity of a single reading, shared by the header pill, the KPI cards and the
// distance bars.
DRS_Level :: enum u8 {
	Pass,
	Warn,
	Fail,
}

Diff_SVG_Data :: struct {
	title:         string,
	label_a:       string, // e.g. "Reference"
	label_b:       string, // e.g. "Candidate"
	tri_a:         int,
	tri_b:         int,
	wt_a:          bool,
	wt_b:          bool,
	vol_a:         f64,
	vol_b:         f64,
	vol_delta_pct: f64,
	area_a:        f64,
	area_b:        f64,
	area_delta_pct: f64,
	bbox_delta_mm: [3]f64,
	hausdorff_mm:  f64,
	rms_mm:        f64,
	mean_mm:       f64,
	max_a_to_b_mm: f64,
	max_b_to_a_mm: f64,
	tol_mm:        f64,
	pass_tol:      bool,
}

drs_is_finite :: proc(v: f64) -> bool {
	return !(math.is_nan(v) || math.is_inf(v, 0))
}

drs_finite :: proc(v: f64, fallback: f64) -> f64 {
	if !drs_is_finite(v) {
		return fallback
	}
	return v
}

// A distance or span that cannot be negative becomes `0` when it is non-finite
// or merely out of range, so a poisoned reading never widens a bar track.
drs_non_negative :: proc(v: f64) -> f64 {
	value := drs_finite(v, 0)
	if !(value > 0) {
		return 0
	}
	return value
}

// Escape the five XML metacharacters so a title such as `<A&B>"x"` cannot break
// the sheet. Anything outside the XML 1.0 `Char` production is dropped rather
// than emitted: C0 controls (including tab/LF/CR, which would break the
// one-line label), DEL/C1 (0x7F..0x9F), UTF-16 surrogates, U+FDD0..U+FDEF and
// the *FFFE / *FFFF noncharacters of every plane.
drs_escape :: proc(sb: ^strings.Builder, value: string, max_runes: int) {
	if max_runes <= 0 {
		return
	}
	written := 0
	for ch in value {
		if written >= max_runes {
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
}

// Every number on the sheet goes through here: a non-finite reading prints `N/A`
// rather than `NaN`/`Inf`, which would poison both the render and any downstream
// SVG parser.
drs_write_metric :: proc(sb: ^strings.Builder, value: f64, digits: int) {
	if !drs_is_finite(value) {
		strings.write_string(sb, "N/A")
		return
	}
	v := value
	// Fold values that round to zero (and -0) into +0 so a metric never prints "-0.000".
	half_ulp := 0.5 * math.pow10_f64(f64(-digits))
	if v == 0 {
		v = 0
	} else if v > -half_ulp && v < half_ulp {
		fmt.sbprintf(sb, "%.3g", v)
		return
	}
	if v >= DRS_METRIC_COMPACT_AT || v <= -DRS_METRIC_COMPACT_AT {
		fmt.sbprintf(sb, "%.3g", v)
		return
	}
	switch {
	case digits >= 3:
		fmt.sbprintf(sb, "%.3f", v)
	case digits == 2:
		fmt.sbprintf(sb, "%.2f", v)
	case digits == 1:
		fmt.sbprintf(sb, "%.1f", v)
	case:
		fmt.sbprintf(sb, "%.0f", v)
	}
}

drs_level_color :: proc(level: DRS_Level) -> string {
	switch level {
	case .Pass:
		return DRS_PASS
	case .Warn:
		return DRS_ACCENT
	case .Fail:
		return DRS_FAIL
	}
	return DRS_ACCENT
}

// Distance readings are judged directly against the scalar tolerance: inside it
// is a pass, up to twice it warns, beyond that the surfaces have diverged. An
// unreadable distance warns instead of claiming a pass.
drs_level_distance :: proc(value: f64, tol: f64) -> DRS_Level {
	v := value
	if !drs_is_finite(v) {
		return .Warn
	}
	if v < 0 {
		v = -v
	}
	if v <= tol {
		return .Pass
	}
	if v <= tol * 2.0 {
		return .Warn
	}
	return .Fail
}

drs_level_pct :: proc(delta_pct: f64) -> DRS_Level {
	if !drs_is_finite(delta_pct) {
		return .Warn
	}
	mag := delta_pct
	if mag < 0 {
		mag = -mag
	}
	if mag <= DRS_PCT_PASS {
		return .Pass
	}
	if mag <= DRS_PCT_FAIL {
		return .Warn
	}
	return .Fail
}

// Subtle 20 px Swiss grid: a texture, not a box, so every stroke keeps the same
// dim ink and the frame lines of the cards stay dominant.
drs_grid :: proc(sb: ^strings.Builder, w: f64, h: f64) {
	drawn := 0
	x := DRS_GRID_STEP
	for x < w && drawn < DRS_GRID_MAX_LINES {
		fmt.sbprintf(
			sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			x,
			0.0,
			x,
			h,
			DRS_GRID,
		)
		x += DRS_GRID_STEP
		drawn += 1
	}

	drawn = 0
	y := DRS_GRID_STEP
	for y < h && drawn < DRS_GRID_MAX_LINES {
		fmt.sbprintf(
			sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			0.0,
			y,
			w,
			y,
			DRS_GRID,
		)
		y += DRS_GRID_STEP
		drawn += 1
	}
}

// Header: title, the two mesh labels, the tolerance chip and the verdict pill.
drs_header :: proc(
	sb: ^strings.Builder,
	data: Diff_SVG_Data,
	title: string,
	tol: f64,
	hauss: f64,
	w: f64,
	margin: f64,
) {
	// Sheet tag, top right, in the accent ink shared by every Swiss Grid card.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="end" font-size="9" letter-spacing="2" fill="%s">MESH DIFF &#183; SWISS GRID</text>`,
		w - margin,
		24.0,
		DRS_ACCENT,
	)

	// Title.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="24" font-weight="700" letter-spacing="0.5" fill="%s">`,
		margin,
		42.0,
		DRS_TEXT,
	)
	drs_escape(sb, title, DRS_TITLE_MAX_RUNES)
	strings.write_string(sb, "</text>")

	// Second line: which two meshes are being compared, then the worst distance
	// so the header already carries a number worth quoting.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="9" letter-spacing="1.2" fill="%s">`,
		margin,
		62.0,
		DRS_MUTED,
	)
	label_a := data.label_a
	if len(label_a) == 0 {
		label_a = DRS_DEFAULT_LABEL_A
	}
	drs_escape(sb, label_a, DRS_LABEL_MAX_RUNES)
	strings.write_string(sb, " &#8594; ")
	label_b := data.label_b
	if len(label_b) == 0 {
		label_b = DRS_DEFAULT_LABEL_B
	}
	drs_escape(sb, label_b, DRS_LABEL_MAX_RUNES)
	strings.write_string(sb, " &#183; HAUSDORFF ")
	drs_write_metric(sb, hauss, 3)
	// A poisoned distance already reads `N/A`; a unit after it would imply a
	// measurement that merely happens to be unknown.
	if drs_is_finite(hauss) {
		strings.write_string(sb, " MM")
	}
	strings.write_string(sb, "</text>")

	// Verdict chip: solid fill so the status survives greyscale and thumbnail
	// scaling, label knocked out in the sheet background ink.
	badge_w, badge_h := 92.0, 26.0
	badge_x := w - margin - badge_w
	badge_y := 28.0
	verdict_label, verdict_color := "FAIL", DRS_FAIL
	if data.pass_tol {
		if !drs_is_finite(hauss) || !drs_is_finite(data.tol_mm) || !(data.tol_mm > 0) {
			verdict_label, verdict_color = "WARN", DRS_ACCENT
		} else {
			verdict_label, verdict_color = "PASS", DRS_PASS
		}
	}
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" rx="3" fill="%s" stroke="none"/>`,
		badge_x,
		badge_y,
		badge_w,
		badge_h,
		verdict_color,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="middle" font-size="10" font-weight="700" letter-spacing="1.4" fill="%s">%s</text>`,
		badge_x + badge_w * 0.5,
		badge_y + 17.0,
		DRS_BG,
		verdict_label,
	)

	// Tolerance chip sits just left of the verdict: the reader always sees the
	// number the pill was judged against.
	chip_w := 116.0
	chip_x := badge_x - 10.0 - chip_w
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" rx="3" fill="%s" stroke="%s" stroke-width="1"/>`,
		chip_x,
		badge_y,
		chip_w,
		badge_h,
		DRS_PANEL,
		DRS_FRAME,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="middle" font-family="%s" font-size="9" letter-spacing="0.6" fill="%s">TOL `,
		chip_x + chip_w * 0.5,
		badge_y + 17.0,
		DRS_MONO,
		DRS_MUTED,
	)
	drs_write_metric(sb, tol, 3)
	strings.write_string(sb, " MM</text>")

	// Header rule separates identity from the KPI row.
	fmt.sbprintf(
		sb,
		`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
		margin,
		76.0,
		w - margin,
		76.0,
		DRS_FRAME,
	)
}

// One KPI card: capped label, big tabular value with a knocked-down unit, and a
// small reference sub-line so the delta is never read without its baseline.
drs_kpi_card :: proc(
	sb: ^strings.Builder,
	label: string,
	value: f64,
	digits: int,
	unit: string,
	level: DRS_Level,
	sub_label: string,
	sub_a: f64,
	sub_b: f64,
	sub_digits: int,
	sub_pair: bool,
	x: f64,
	y: f64,
	w: f64,
	h: f64,
) {
	level_color := drs_level_color(level)
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" stroke="%s" stroke-width="1"/>`,
		x,
		y,
		w,
		h,
		DRS_PANEL,
		DRS_FRAME,
	)

	// Card name: author-written and therefore not escaped, unlike caller text.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="8" font-weight="700" letter-spacing="1.6" fill="%s">%s</text>`,
		x + 14.0,
		y + 24.0,
		DRS_MUTED,
		label,
	)

	// Value, coloured by severity. `tabular-nums` keeps the digits aligned when
	// several sheets are compared side by side.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-family="%s" font-size="24" font-weight="700" style="font-variant-numeric:tabular-nums" fill="%s">`,
		x + 14.0,
		y + 62.0,
		DRS_MONO,
		level_color,
	)
	drs_write_metric(sb, value, digits)
	// A poisoned metric already prints `N/A`; appending a unit would read as a
	// measurement that merely happens to be unknown.
	if len(unit) > 0 && drs_is_finite(value) {
		fmt.sbprintf(sb, `<tspan font-size="10" font-weight="400" fill="%s" dx="4">`, DRS_MUTED)
		strings.write_string(sb, unit)
		strings.write_string(sb, "</tspan>")
	}
	strings.write_string(sb, "</text>")

	// Baseline sub-line: the absolute counterpart of the delta above.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-family="%s" font-size="8" letter-spacing="0.6" fill="%s">`,
		x + 14.0,
		y + 86.0,
		DRS_MONO,
		DRS_MUTED,
	)
	strings.write_string(sb, sub_label)
	strings.write_string(sb, " ")
	drs_write_metric(sb, sub_a, sub_digits)
	if sub_pair {
		strings.write_string(sb, " &#183; ")
		drs_write_metric(sb, sub_b, sub_digits)
	}
	strings.write_string(sb, "</text>")
}

// Distance profile: four horizontal bars scaled against the worst distance (or
// the tolerance, whichever is larger) with a dashed threshold line drawn on top.
drs_distance_panel :: proc(
	sb: ^strings.Builder,
	data: Diff_SVG_Data,
	tol: f64,
	hauss: f64,
	x: f64,
	y: f64,
	w: f64,
	h: f64,
) {
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" stroke="%s" stroke-width="1"/>`,
		x,
		y,
		w,
		h,
		DRS_PANEL,
		DRS_FRAME,
	)

	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="8" font-weight="700" letter-spacing="1.6" fill="%s">DISTANCE PROFILE (MM)</text>`,
		x + 14.0,
		y + 20.0,
		DRS_MUTED,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="end" font-family="%s" font-size="8" letter-spacing="0.6" fill="%s">THRESHOLD `,
		x + w - 14.0,
		y + 20.0,
		DRS_MONO,
		DRS_ACCENT,
	)
	drs_write_metric(sb, tol, 3)
	strings.write_string(sb, " MM</text>")

	track_x0 := x + 96.0
	track_x1 := x + w - 96.0
	track_w := max(track_x1 - track_x0, 1.0)

	labels := [4]string{"MAX A&#8594;B", "MAX B&#8594;A", "RMS", "MEAN"}
	values := [4]f64{data.max_a_to_b_mm, data.max_b_to_a_mm, data.rms_mm, data.mean_mm}

	// Scale covers Hausdorff, every plotted row, and tolerance so bars stay informative when Hausdorff is 0/NaN.
	scale := max(drs_non_negative(hauss), tol)
	for v in values {
		scale = max(scale, drs_non_negative(v))
	}
	if !drs_is_finite(scale) || !(scale > 0) {
		scale = 1.0
	}

	for i in 0..<4 {
		row_y := y + 44.0 + f64(i) * 22.0
		raw := values[i]
		color := drs_level_color(drs_level_distance(raw, tol))

		fmt.sbprintf(
			sb,
			`<text x="%.2f" y="%.2f" font-size="8" font-weight="700" letter-spacing="1.4" fill="%s">%s</text>`,
			x + 14.0,
			row_y,
			DRS_MUTED,
			labels[i],
		)

		// Track first, then the bar, so a zero reading still shows its baseline.
		fmt.sbprintf(
			sb,
			`<rect x="%.2f" y="%.2f" width="%.2f" height="7" fill="%s" stroke="none"/>`,
			track_x0,
			row_y - 7.0,
			track_w,
			DRS_BG,
		)
		frac := clamp(drs_non_negative(raw) / scale, 0.0, 1.0)
		bar_w := frac * track_w
		if bar_w > 0 {
			fmt.sbprintf(
				sb,
				`<rect x="%.2f" y="%.2f" width="%.2f" height="7" fill="%s" stroke="none"/>`,
				track_x0,
				row_y - 7.0,
				bar_w,
				color,
			)
		}

		// Right-aligned readout keeps the number off the bar's tip.
		fmt.sbprintf(
			sb,
			`<text x="%.2f" y="%.2f" text-anchor="end" font-family="%s" font-size="9" font-weight="700" fill="%s">`,
			x + w - 14.0,
			row_y,
			DRS_MONO,
			color,
		)
		drs_write_metric(sb, raw, 3)
		strings.write_string(sb, "</text>")
	}

	// Tolerance threshold: dashed, drawn last so it stays visible across a bar
	// that has blown past it.
	tol_frac := clamp(tol / scale, 0.0, 1.0)
	tol_x := track_x0 + tol_frac * track_w
	fmt.sbprintf(
		sb,
		`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1" stroke-dasharray="3 3"/>`,
		tol_x,
		y + 36.0,
		tol_x,
		y + h - 12.0,
		DRS_ACCENT,
	)
	// The tag rides the line but is clamped inside the panel so it never spills.
	tol_label_x := clamp(tol_x, x + 24.0, x + w - 24.0)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="middle" font-size="7" font-weight="700" letter-spacing="1" fill="%s">TOL</text>`,
		tol_label_x,
		y + 34.0,
		DRS_ACCENT,
	)
}

// Footer strip: topology, watertightness and bbox drift, each in its own cell so
// no two numbers ever share a baseline.
drs_footer :: proc(
	sb: ^strings.Builder,
	data: Diff_SVG_Data,
	tol: f64,
	x: f64,
	y: f64,
	w: f64,
	h: f64,
) {
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" stroke="%s" stroke-width="1"/>`,
		x,
		y,
		w,
		h,
		DRS_PANEL,
		DRS_FRAME,
	)

	cell_w := w / 3.0
	for divider in ([2]f64{x + cell_w, x + 2.0 * cell_w}) {
		fmt.sbprintf(
			sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			divider,
			y + 10.0,
			divider,
			y + h - 10.0,
			DRS_FRAME,
		)
	}

	// Cell 1: triangle census, A -> B.
	tri_a := max(data.tri_a, 0)
	tri_b := max(data.tri_b, 0)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="8" font-weight="700" letter-spacing="1.6" fill="%s">TRIS A&#8594;B</text>`,
		x + 14.0,
		y + 22.0,
		DRS_MUTED,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-family="%s" font-size="15" font-weight="700" fill="%s">%d &#8594; %d</text>`,
		x + 14.0,
		y + 48.0,
		DRS_MONO,
		DRS_TEXT,
		tri_a,
		tri_b,
	)
	tri_delta := tri_b - tri_a
	tri_color := DRS_PASS if tri_delta == 0 else DRS_ACCENT
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-family="%s" font-size="8" letter-spacing="0.6" fill="%s">DELTA `,
		x + 14.0,
		y + 66.0,
		DRS_MONO,
		tri_color,
	)
	if tri_delta > 0 {
		strings.write_string(sb, "+")
	}
	fmt.sbprintf(sb, "%d</text>", tri_delta)

	// Cell 2: watertightness on both sides — a single open mesh already makes
	// the volume comparison unreliable, so the whole cell goes rose.
	cell2_x := x + cell_w + 14.0
	wt_both := data.wt_a && data.wt_b
	wt_color := DRS_PASS
	wt_a_label, wt_b_label := "YES", "YES"
	wt_note := "BOTH CLOSED VOLUMES"
	if !wt_both {
		wt_color = DRS_FAIL
		wt_note = "OPEN MESH &#8212; VOLUME UNRELIABLE"
	}
	if !data.wt_a {
		wt_a_label = "NO"
	}
	if !data.wt_b {
		wt_b_label = "NO"
	}
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="8" font-weight="700" letter-spacing="1.6" fill="%s">WATERTIGHT A&#8594;B</text>`,
		cell2_x,
		y + 22.0,
		DRS_MUTED,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-family="%s" font-size="15" font-weight="700" fill="%s">%s &#8594; %s</text>`,
		cell2_x,
		y + 48.0,
		DRS_MONO,
		wt_color,
		wt_a_label,
		wt_b_label,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-family="%s" font-size="8" letter-spacing="0.6" fill="%s">%s</text>`,
		cell2_x,
		y + 66.0,
		DRS_MONO,
		wt_color,
		wt_note,
	)

	// Cell 3: per-axis bounding-box drift, then the worst axis against tolerance.
	cell3_x := x + 2.0 * cell_w + 14.0
	dx := math.abs(drs_finite(data.bbox_delta_mm[0], 0.0))
	dy := math.abs(drs_finite(data.bbox_delta_mm[1], 0.0))
	dz := math.abs(drs_finite(data.bbox_delta_mm[2], 0.0))
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="8" font-weight="700" letter-spacing="1.6" fill="%s">BBOX DELTA [DX DY DZ] MM</text>`,
		cell3_x,
		y + 22.0,
		DRS_MUTED,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-family="%s" font-size="13" font-weight="700" fill="%s">`,
		cell3_x,
		y + 48.0,
		DRS_MONO,
		DRS_TEXT,
	)
	drs_write_metric(sb, dx, 2)
	strings.write_string(sb, " / ")
	drs_write_metric(sb, dy, 2)
	strings.write_string(sb, " / ")
	drs_write_metric(sb, dz, 2)
	strings.write_string(sb, "</text>")

	bbox_max := max(dx, max(dy, dz))
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-family="%s" font-size="8" letter-spacing="0.6" fill="%s">MAX `,
		cell3_x,
		y + 66.0,
		DRS_MONO,
		drs_level_color(drs_level_distance(bbox_max, tol)),
	)
	drs_write_metric(sb, bbox_max, 2)
	strings.write_string(sb, " MM</text>")
}

// Caller owns the returned SVG string (`delete(svg, allocator)`).
render_diff_report_svg :: proc(data: Diff_SVG_Data, allocator := context.allocator) -> string {
	w := f64(DRS_WIDTH)
	h := f64(DRS_HEIGHT)
	margin := 32.0

	title := data.title
	if len(title) == 0 {
		title = DRS_DEFAULT_TITLE
	}

	// A non-positive or poisoned tolerance would make every comparison
	// meaningless, so the default 0.1 mm floor is used instead of dividing by it.
	tol := drs_finite(data.tol_mm, DRS_DEFAULT_TOL_MM)
	if !(tol > 0) {
		tol = DRS_DEFAULT_TOL_MM
	}
	// `haus_raw` keeps a non-finite reading visible as `N/A` on the cards, while
	// `hauss` (clamped) drives the bar scale and the threshold comparison.
	haus_raw := data.hausdorff_mm
	hauss := drs_non_negative(data.hausdorff_mm)

	sb := strings.builder_make_len_cap(0, 16384, allocator)
	fmt.sbprintf(
		&sb,
		`<svg xmlns="http://www.w3.org/2000/svg" version="1.1" width="%d" height="%d" viewBox="0 0 %.1f %.1f" font-family="Helvetica,Arial,sans-serif" font-size="10">`,
		DRS_WIDTH,
		DRS_HEIGHT,
		w,
		h,
	)
	fmt.sbprintf(&sb, `<rect width="%.1f" height="%.1f" fill="%s" stroke="none"/>`, w, h, DRS_BG)

	// Grid underneath everything: the cards then read as plates laid on paper.
	drs_grid(&sb, w, h)

	drs_header(&sb, data, title, tol, haus_raw, w, margin)

	// KPI row: worst distance, RMS, then the two relative deltas.
	drs_kpi_card(
		&sb,
		"HAUSDORFF",
		haus_raw,
		3,
		"MM",
		drs_level_distance(haus_raw, tol),
		"TOL",
		tol,
		0,
		3,
		false,
		margin,
		DRS_CARD_Y,
		DRS_CARD_W,
		DRS_CARD_H,
	)
	drs_kpi_card(
		&sb,
		"RMS ERROR",
		data.rms_mm,
		3,
		"MM",
		drs_level_distance(data.rms_mm, tol),
		"MEAN",
		data.mean_mm,
		0,
		3,
		false,
		margin + DRS_CARD_W + DRS_CARD_GAP,
		DRS_CARD_Y,
		DRS_CARD_W,
		DRS_CARD_H,
	)
	drs_kpi_card(
		&sb,
		"VOL DELTA",
		data.vol_delta_pct,
		2,
		"%",
		drs_level_pct(data.vol_delta_pct),
		// Both volumes are printed in the order the caller passed them (`vol_a` then
		// `vol_b`), so the sub-line names the pair instead of calling one side the
		// reference: `vol_a` is the candidate at every current call site.
		"A &#183; B",
		data.vol_a,
		data.vol_b,
		1,
		true,
		margin + 2.0 * (DRS_CARD_W + DRS_CARD_GAP),
		DRS_CARD_Y,
		DRS_CARD_W,
		DRS_CARD_H,
	)
	drs_kpi_card(
		&sb,
		"AREA DELTA",
		data.area_delta_pct,
		2,
		"%",
		drs_level_pct(data.area_delta_pct),
		// Same order as passed (`area_a` then `area_b`); neither side is assumed to be
		// the reference, so the label stays neutral.
		"A &#183; B",
		data.area_a,
		data.area_b,
		1,
		true,
		margin + 3.0 * (DRS_CARD_W + DRS_CARD_GAP),
		DRS_CARD_Y,
		DRS_CARD_W,
		DRS_CARD_H,
	)

	drs_distance_panel(&sb, data, tol, hauss, margin, DRS_PANEL_Y, w - 2.0 * margin, DRS_PANEL_H)
	drs_footer(&sb, data, tol, margin, DRS_FOOTER_Y, w - 2.0 * margin, DRS_FOOTER_H)

	// Outer frame, inset 8 px, so the sheet keeps its plate edge when cropped.
	fmt.sbprintf(
		&sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="none" stroke="%s" stroke-width="1"/>`,
		8.0,
		8.0,
		w - 16.0,
		h - 16.0,
		DRS_FRAME,
	)
	strings.write_string(&sb, "</svg>\n")
	return strings.to_string(sb)
}

write_diff_report_svg :: proc(path: string, data: Diff_SVG_Data) -> bool {
	// Reject a missing destination before rendering: no point allocating a
	// multi-kilobyte sheet that can never be written.
	if len(path) == 0 {
		return false
	}
	doc := render_diff_report_svg(data)
	defer delete(doc)
	if len(doc) == 0 {
		return false
	}
	// Atomic temp-then-rename write so a failure never leaves a truncated SVG file.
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
