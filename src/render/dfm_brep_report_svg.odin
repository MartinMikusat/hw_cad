package render

import "core:fmt"
import "core:math"
import "core:strings"

// Role: Swiss-Grid Dark exact B-rep DFM report card SVG (960 x 540): analytic
// surface census, exact metric tiles and the exact finding list for a single part.
// Wiring: Deliberately decoupled from `hwcad:brep` and `hwcad:dfm` (plain value
//         structs) so `src/render` keeps zero geometry/DFM dependencies.

DFM_BREP_SVG_W :: 960
DFM_BREP_SVG_H :: 540

// Swiss Grid Dark palette for the exact B-rep card.
DBS_BG     :: "#0b0e12"
DBS_CARD   :: "#12161c"
DBS_BORDER :: "#232a34"
DBS_INK    :: "#e6edf3"
DBS_MUTED  :: "#8b949e"
DBS_PASS   :: "#2ea043"
DBS_WARN   :: "#d29922"
DBS_FAIL   :: "#f85149"
DBS_ACCENT :: "#58a6ff"

@(private = "file")
DBS_FONT :: "ui-monospace,Menlo,monospace"

@(private = "file")
DBS_SUBTITLE :: "EXACT B-REP DFM  •  ZERO TESSELLATION ERROR"

@(private = "file")
DBS_BAR_W :: 164

@(private = "file")
DBS_MAX_FINDING_ROWS :: 6

DFM_BRep_Finding_SVG :: struct {
	is_error: bool,
	code:     string,
	measured: f64,
	limit:    f64,
	message:  string,
}

DFM_BRep_Report_SVG_Input :: struct {
	part_name:              string,
	ok:                     bool,
	pull_axis:              [3]f64,
	best_pull_axis:         [3]f64,
	best_zero_draft_planes: int,
	faces_total:            int,
	faces_plane:            int,
	faces_cyl:              int,
	faces_cone:             int,
	faces_sphere:           int,
	faces_torus:            int,
	faces_bspline:          int,
	faces_swept:            int,
	bspline_ratio:          f64,
	hole_count:             int,
	min_hole_diam_mm:       f64,
	max_hole_diam_mm:       f64,
	min_fillet_r_mm:        f64,
	zero_draft_planes:      int,
	low_draft_planes:       int,
	min_cone_draft_deg:     f64,
	elapsed_ms:             f64,
	findings:               []DFM_BRep_Finding_SVG,
}

@(private = "file")
DBS_Census_Row :: struct {
	label: string,
	count: int,
	color: string,
}

@(private = "file")
dbs_finite :: proc(v: f64) -> f64 {
	if math.is_nan(v) || math.is_inf(v, 0) {
		return 0
	}
	return v
}

// Escape the five XML metacharacters and drop anything outside the XML 1.0
// `Char` production (C0/DEL/C1 controls, surrogates, noncharacters). `max_runes`
// counts rendered glyphs; a value beyond the budget gets an ASCII ellipsis.
@(private = "file")
dbs_write_escaped :: proc(sb: ^strings.Builder, s: string, max_runes: int) {
	if max_runes <= 0 {
		return
	}
	written := 0
	for ch in s {
		if written >= max_runes {
			strings.write_string(sb, "~")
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

// A non-finite measurement is printed as an em dash rather than `NaN`/`Inf`.
@(private = "file")
dbs_write_metric_or_dash :: proc(sb: ^strings.Builder, v: f64) {
	if math.is_nan(v) || math.is_inf(v, 0) {
		strings.write_string(sb, "—")
		return
	}
	dfm_report_write_metric(sb, v, 2)
}

@(private = "file")
dbs_write_axis :: proc(sb: ^strings.Builder, a: [3]f64) {
	strings.write_byte(sb, '(')
	for i in 0 ..< 3 {
		if i > 0 {
			strings.write_string(sb, ", ")
		}
		dfm_report_write_metric(sb, dbs_finite(a[i]), 2)
	}
	strings.write_byte(sb, ')')
}

// `bspline_ratio` may arrive as a 0..1 fraction or as an already-scaled percent;
// both normalize to a clamped 0..100 percentage, non-finite becomes 0.
@(private = "file")
dbs_bspline_ratio_pct :: proc(v: f64) -> f64 {
	ratio := dbs_finite(v)
	if ratio <= 0 {
		return 0
	}
	pct := ratio * 100.0 if ratio <= 1.0 else ratio
	if pct > 100.0 {
		pct = 100.0
	}
	return pct
}

@(private = "file")
dbs_tile_start :: proc(sb: ^strings.Builder, x, y, w, h: int, label: string) {
	fmt.sbprintf(sb, `<rect x="%d" y="%d" width="%d" height="%d" rx="3" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
		x, y, w, h, DBS_BG, DBS_BORDER)
	fmt.sbprintf(sb, `<text x="%d" y="%d" fill="%s" font-family="%s" font-size="9" letter-spacing="0.5">%s</text>`+"\n",
		x + 10, y + 15, DBS_MUTED, DBS_FONT, label)
}

@(private = "file")
dbs_value_start :: proc(sb: ^strings.Builder, x, y, size: int, color: string) {
	fmt.sbprintf(sb, `<text x="%d" y="%d" fill="%s" font-family="%s" font-size="%d" font-weight="700">`,
		x, y, color, DBS_FONT, size)
}

render_dfm_brep_report_svg :: proc(inp: DFM_BRep_Report_SVG_Input, allocator := context.allocator) -> string {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	sb := strings.builder_make_len_cap(0, 4096, alloc)
	part := inp.part_name if len(inp.part_name) > 0 else "part"

	fmt.sbprintf(&sb, `<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">`+"\n",
		DFM_BREP_SVG_W, DFM_BREP_SVG_H, DFM_BREP_SVG_W, DFM_BREP_SVG_H)
	fmt.sbprintf(&sb, `<rect width="%d" height="%d" fill="%s"/>`+"\n", DFM_BREP_SVG_W, DFM_BREP_SVG_H, DBS_BG)

	// ---- Header ------------------------------------------------------------
	fmt.sbprintf(&sb, `<rect x="24" y="18" width="%d" height="58" rx="4" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
		DFM_BREP_SVG_W - 48, DBS_CARD, DBS_BORDER)
	fmt.sbprintf(&sb, `<rect x="24" y="18" width="%d" height="3" fill="%s"/>`+"\n",
		DFM_BREP_SVG_W - 48, DBS_ACCENT)
	fmt.sbprintf(&sb, `<text x="44" y="46" fill="%s" font-family="%s" font-size="18" font-weight="700">`, DBS_INK, DBS_FONT)
	dbs_write_escaped(&sb, part, 44)
	strings.write_string(&sb, "</text>\n")
	fmt.sbprintf(&sb, `<text x="44" y="66" fill="%s" font-family="%s" font-size="11">%s</text>`+"\n",
		DBS_MUTED, DBS_FONT, DBS_SUBTITLE)

	status_text := "PASS" if inp.ok else "FAIL"
	status_color := DBS_PASS if inp.ok else DBS_FAIL
	fmt.sbprintf(&sb, `<rect x="834" y="33" width="84" height="28" rx="3" fill="%s"/>`+"\n", status_color)
	fmt.sbprintf(&sb, `<text x="876" y="52" text-anchor="middle" fill="%s" font-family="%s" font-size="12" font-weight="700">%s</text>`+"\n",
		DBS_BG, DBS_FONT, status_text)

	elapsed := dbs_finite(inp.elapsed_ms)
	if elapsed < 0 {
		elapsed = 0
	}
	fmt.sbprintf(&sb, `<rect x="696" y="35" width="128" height="24" rx="12" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
		DBS_BG, DBS_BORDER)
	fmt.sbprintf(&sb, `<text x="760" y="51" text-anchor="middle" fill="%s" font-family="%s" font-size="11">ELAPSED `,
		DBS_MUTED, DBS_FONT)
	dfm_report_write_metric(&sb, elapsed, 1)
	strings.write_string(&sb, " ms</text>\n")

	// ---- Left card: Analytic Surface Census --------------------------------
	fmt.sbprintf(&sb, `<rect x="24" y="88" width="444" height="240" rx="4" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
		DBS_CARD, DBS_BORDER)
	fmt.sbprintf(&sb, `<text x="42" y="116" fill="%s" font-family="%s" font-size="14" font-weight="700">Analytic Surface Census</text>`+"\n",
		DBS_INK, DBS_FONT)

	rows := [7]DBS_Census_Row{
		{"PLANE", max(inp.faces_plane, 0), DBS_ACCENT},
		{"CYLINDER", max(inp.faces_cyl, 0), DBS_PASS},
		{"CONE", max(inp.faces_cone, 0), DBS_WARN},
		{"SPHERE", max(inp.faces_sphere, 0), DBS_ACCENT},
		{"TORUS", max(inp.faces_torus, 0), DBS_ACCENT},
		{"B-SPLINE", max(inp.faces_bspline, 0), DBS_FAIL},
		{"SWEPT", max(inp.faces_swept, 0), DBS_MUTED},
	}
	sum := 0
	for r in rows {
		sum += r.count
	}
	total := max(inp.faces_total, sum)
	fmt.sbprintf(&sb, `<text x="450" y="116" text-anchor="end" fill="%s" font-family="%s" font-size="10">%d FACES</text>`+"\n",
		DBS_MUTED, DBS_FONT, total)

	for r, i in rows {
		ry := 138 + i * 22
		base := ry + 14
		fmt.sbprintf(&sb, `<text x="42" y="%d" fill="%s" font-family="%s" font-size="11">%s</text>`+"\n",
			base, DBS_MUTED, DBS_FONT, r.label)
		// Bar track first so a zero-count row still reads as an empty slot.
		fmt.sbprintf(&sb, `<rect x="142" y="%d" width="%d" height="10" rx="2" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
			ry + 5, DBS_BAR_W, DBS_BG, DBS_BORDER)
		pct := 0.0
		if total > 0 {
			pct = (f64(r.count) / f64(total)) * 100.0
		}
		if pct < 0 {
			pct = 0
		}
		if pct > 100 {
			pct = 100
		}
		bar_w := int(math.round(f64(DBS_BAR_W) * pct / 100.0))
		bar_w = clamp(bar_w, 0, DBS_BAR_W)
		if bar_w > 0 {
			fmt.sbprintf(&sb, `<rect x="142" y="%d" width="%d" height="10" rx="2" fill="%s"/>`+"\n", ry + 5, bar_w, r.color)
		}
		fmt.sbprintf(&sb, `<text x="318" y="%d" fill="%s" font-family="%s" font-size="11" font-weight="700">%d</text>`+"\n",
			base, DBS_INK, DBS_FONT, r.count)
		fmt.sbprintf(&sb, `<text x="450" y="%d" text-anchor="end" fill="%s" font-family="%s" font-size="11">`, base, DBS_MUTED, DBS_FONT)
		dfm_report_write_metric(&sb, pct, 1)
		strings.write_string(&sb, "%</text>\n")
	}

	ratio_pct := dbs_bspline_ratio_pct(inp.bspline_ratio)
	fmt.sbprintf(&sb, `<text x="42" y="314" fill="%s" font-family="%s" font-size="11" font-weight="700">B-SPLINE RATIO</text>`+"\n",
		DBS_MUTED, DBS_FONT)
	fmt.sbprintf(&sb, `<text x="450" y="314" text-anchor="end" fill="%s" font-family="%s" font-size="11" font-weight="700">`, DBS_INK, DBS_FONT)
	dfm_report_write_metric(&sb, ratio_pct, 2)
	strings.write_string(&sb, "%</text>\n")

	// ---- Right card: Key Exact Metrics (2 x 3 KPI tiles) -------------------
	fmt.sbprintf(&sb, `<rect x="492" y="88" width="444" height="240" rx="4" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
		DBS_CARD, DBS_BORDER)
	fmt.sbprintf(&sb, `<text x="510" y="116" fill="%s" font-family="%s" font-size="14" font-weight="700">Key Exact Metrics</text>`+"\n",
		DBS_INK, DBS_FONT)
	fmt.sbprintf(&sb, `<text x="918" y="116" text-anchor="end" fill="%s" font-family="%s" font-size="10">PULL AXIS `, DBS_MUTED, DBS_FONT)
	dbs_write_axis(&sb, inp.pull_axis)
	strings.write_string(&sb, "</text>\n")

	tw := 198
	th := 54

	// Tile 1: EXACT HOLES.
	dbs_tile_start(&sb, 510, 134, tw, th, "EXACT HOLES")
	dbs_value_start(&sb, 520, 172, 14, DBS_INK)
	fmt.sbprintf(&sb, "%d", max(inp.hole_count, 0))
	strings.write_string(&sb, "</text>\n")

	// Tile 2: MIN / MAX HOLE Ø.
	dbs_tile_start(&sb, 720, 134, tw, th, "MIN / MAX HOLE Ø")
	dbs_value_start(&sb, 730, 172, 12, DBS_INK)
	strings.write_string(&sb, "Ø")
	dfm_report_write_metric(&sb, dbs_finite(inp.min_hole_diam_mm), 2)
	strings.write_string(&sb, " / Ø")
	dfm_report_write_metric(&sb, dbs_finite(inp.max_hole_diam_mm), 2)
	strings.write_string(&sb, " mm</text>\n")

	// Tile 3: MIN FILLET R.
	dbs_tile_start(&sb, 510, 196, tw, th, "MIN FILLET R")
	dbs_value_start(&sb, 520, 234, 14, DBS_INK)
	fillet := dbs_finite(inp.min_fillet_r_mm)
	if fillet < 0 {
		fillet = 0
	}
	strings.write_string(&sb, "R")
	dfm_report_write_metric(&sb, fillet, 2)
	strings.write_string(&sb, " mm</text>\n")

	// Tile 4: ZERO / LOW DRAFT.
	dbs_tile_start(&sb, 720, 196, tw, th, "ZERO / LOW DRAFT")
	dbs_value_start(&sb, 730, 234, 14, DBS_INK)
	fmt.sbprintf(&sb, "%d / %d</text>\n", max(inp.zero_draft_planes, 0), max(inp.low_draft_planes, 0))

	// Tile 5: MIN CONE DRAFT.
	dbs_tile_start(&sb, 510, 258, tw, th, "MIN CONE DRAFT")
	dbs_value_start(&sb, 520, 296, 14, DBS_INK)
	dfm_report_write_metric(&sb, dbs_finite(inp.min_cone_draft_deg), 2)
	strings.write_string(&sb, "°</text>\n")

	// Tile 6: BEST PULL AXIS.
	dbs_tile_start(&sb, 720, 258, tw, th, "BEST PULL AXIS")
	dbs_value_start(&sb, 730, 294, 12, DBS_INK)
	dbs_write_axis(&sb, inp.best_pull_axis)
	strings.write_string(&sb, "</text>\n")
	fmt.sbprintf(&sb, `<text x="730" y="307" fill="%s" font-family="%s" font-size="9">ZERO-DRAFT PLANES %d</text>`+"\n",
		DBS_MUTED, DBS_FONT, max(inp.best_zero_draft_planes, 0))

	// ---- Bottom card: Exact Findings ---------------------------------------
	fmt.sbprintf(&sb, `<rect x="24" y="340" width="912" height="182" rx="4" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
		DBS_CARD, DBS_BORDER)
	fmt.sbprintf(&sb, `<text x="42" y="368" fill="%s" font-family="%s" font-size="14" font-weight="700">Exact Findings</text>`+"\n",
		DBS_INK, DBS_FONT)

	n_findings := len(inp.findings)
	shown := min(n_findings, DBS_MAX_FINDING_ROWS)
	extra := n_findings - shown

	fmt.sbprintf(&sb, `<text x="918" y="368" text-anchor="end" fill="%s" font-family="%s" font-size="11">`, DBS_MUTED, DBS_FONT)
	if n_findings == 0 {
		strings.write_string(&sb, "0 FINDINGS")
	} else if extra > 0 {
		fmt.sbprintf(&sb, "%d FINDINGS  |  +%d more", n_findings, extra)
	} else {
		fmt.sbprintf(&sb, "%d FINDINGS", n_findings)
	}
	strings.write_string(&sb, "</text>\n")

	if n_findings == 0 {
		fmt.sbprintf(&sb, `<text x="480" y="456" text-anchor="middle" fill="%s" font-family="%s" font-size="12">NO EXACT B-REP FINDINGS</text>`+"\n",
			DBS_MUTED, DBS_FONT)
	}

	for i in 0 ..< shown {
		f := inp.findings[i]
		ry := 384 + i * 22
		base := ry + 13
		fmt.sbprintf(&sb, `<rect x="38" y="%d" width="884" height="18" rx="2" fill="%s" stroke="%s" stroke-width="1"/>`+"\n",
			ry, DBS_BG, DBS_BORDER)

		pill_color := DBS_FAIL if f.is_error else DBS_WARN
		pill_text := "[ERROR]" if f.is_error else "[WARN]"
		fmt.sbprintf(&sb, `<rect x="44" y="%d" width="60" height="14" rx="2" fill="%s"/>`+"\n", ry + 2, pill_color)
		fmt.sbprintf(&sb, `<text x="74" y="%d" text-anchor="middle" fill="%s" font-family="%s" font-size="9" font-weight="700">%s</text>`+"\n",
			ry + 12, DBS_BG, DBS_FONT, pill_text)

		fmt.sbprintf(&sb, `<text x="114" y="%d" fill="%s" font-family="%s" font-size="11" font-weight="700">`, base, DBS_ACCENT, DBS_FONT)
		dbs_write_escaped(&sb, f.code, 24)
		strings.write_string(&sb, "</text>\n")

		fmt.sbprintf(&sb, `<text x="292" y="%d" fill="%s" font-family="%s" font-size="11">`, base, DBS_INK, DBS_FONT)
		dbs_write_escaped(&sb, f.message, 68)
		strings.write_string(&sb, "</text>\n")

		fmt.sbprintf(&sb, `<text x="914" y="%d" text-anchor="end" fill="%s" font-family="%s" font-size="11">`, base, DBS_MUTED, DBS_FONT)
		dbs_write_metric_or_dash(&sb, f.measured)
		strings.write_string(&sb, " / ")
		dbs_write_metric_or_dash(&sb, f.limit)
		strings.write_string(&sb, "</text>\n")
	}

	strings.write_string(&sb, "</svg>\n")
	return strings.to_string(sb)
}
