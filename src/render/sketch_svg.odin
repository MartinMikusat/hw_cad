package render

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Swiss-Grid Dark sheet for a 2D parametric constraint sketch — one
// 800 x 600 card that answers "does this profile hold together?" at a glance:
// a title and solver verdict in the header, an edge-to-edge 1-2-5 metric grid
// with the geometry drawn on top, and a footer strip with DOF, residual, LM
// iteration count and entity census.
// Wiring: deliberately decoupled from `sketch2d`: the node takes plain input
// structs declared right here (points / lines / circles / badges), so the render
// layer keeps zero solver dependencies and any caller — the LM constraint
// solver, a solver fixture, an exporter — can fill them from its own results.

SKETCH_SVG_WIDTH :: 800
SKETCH_SVG_HEIGHT :: 600

// Swiss Grid Dark ink, identical to `DFM_REPORT_*` and `SECTION_SVG_DARK` so a
// sheet set exported together reads as one family.
SKETCH_SVG_BG :: "#0b0e13"
SKETCH_SVG_PANEL :: "#11161f"
SKETCH_SVG_FRAME :: "#2a323f"
SKETCH_SVG_TEXT :: "#e5e7eb"
SKETCH_SVG_MUTED :: "#8b94a3"
SKETCH_SVG_ACCENT :: "#f59e0b"

// Verdict chips: emerald / amber / sky / rose. Lightness is monotone with
// severity, so the status still reads in greyscale.
SKETCH_SVG_OK :: "#10b981"
SKETCH_SVG_BAD :: "#ef4444"
SKETCH_SVG_SKY :: "#38bdf8"

SKETCH_SVG_DEFAULT_TITLE :: "Constraint Sketch"

// Rune budgets keep a runaway label from overrunning its box; truncation runs
// *after* escaping, so an entity is never cut in half mid-`&amp;`.
SKETCH_SVG_TITLE_MAX_RUNES :: 40
SKETCH_SVG_LABEL_MAX_RUNES :: 16
SKETCH_SVG_BADGE_MAX_RUNES :: 12

// Above this magnitude a tick is printed with `%g` instead of fixed-point: a
// coordinate near 1e9 would otherwise spill a 300-digit string over the grid.
SKETCH_SVG_TICK_COMPACT_AT :: 1.0e6

// Grid divisions the 1-2-5 snapper aims for across the wider sketch axis.
SKETCH_SVG_GRID_DIVISIONS :: 7
SKETCH_SVG_GRID_MAX_LINES :: 128

Sketch_SVG_Status :: enum u8 {
	Solved,
	Underconstrained,
	Overconstrained,
	Inconsistent,
}

Sketch_SVG_Point :: struct {
	x:     f64,
	y:     f64,
	fixed: bool,
	label: string,
}

Sketch_SVG_Line :: struct {
	p0: int,
	p1: int,
}

Sketch_SVG_Circle :: struct {
	center: int,
	radius: f64,
}

Sketch_SVG_Badge :: struct {
	x:    f64,
	y:    f64,
	text: string, // e.g. "H", "V", "⊥", "∥", "R15.0", "50.0"
}

Sketch_SVG_Data :: struct {
	title:         string,
	status:        Sketch_SVG_Status,
	dof:           int,
	residual_norm: f64,
	iters:         int,
	points:        []Sketch_SVG_Point,
	lines:         []Sketch_SVG_Line,
	circles:       []Sketch_SVG_Circle,
	badges:        []Sketch_SVG_Badge,
}

sketch_svg_finite :: proc(v: f64, fallback: f64) -> f64 {
	if math.is_nan(v) || math.is_inf(v, 1) || math.is_inf(v, -1) {
		return fallback
	}
	return v
}

sketch_svg_is_finite :: proc(v: f64) -> bool {
	return !(math.is_nan(v) || math.is_inf(v, 1) || math.is_inf(v, -1))
}

// Escape the five XML metacharacters so a badge such as `<H>&"x"` cannot break
// the sheet. Anything outside the XML 1.0 `Char` production is dropped rather
// than emitted: C0 controls (including tab/LF/CR, which would break the
// one-line label), DEL/C1 (0x7F..0x9F), UTF-16 surrogates, U+FDD0..U+FDEF and
// the *FFFE / *FFFF noncharacters of every plane.
sketch_svg_escape :: proc(sb: ^strings.Builder, value: string, max_runes: int) {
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

// Rune count of what `sketch_svg_escape` will actually *emit*, capped: a pill is
// sized from this without allocating. The XML 1.0 `Char` filter is applied here
// too, otherwise a badge of dropped control characters would reserve space for
// glyphs that never reach the sheet and the pill would be drawn too wide.
sketch_svg_rune_count :: proc(value: string, limit: int) -> int {
	n := 0
	if limit <= 0 {
		return 0
	}
	for ch in value {
		if n >= limit {
			break
		}
		emit := true
		switch ch {
		case '&', '<', '>', '"', '\'':
			// Escaped to an entity, but still one emitted rune.
		case:
			noncharacter := (ch & 0xFFFE) == 0xFFFE || (ch >= 0xFDD0 && ch <= 0xFDEF)
			surrogate := ch >= 0xD800 && ch <= 0xDFFF
			if !(ch >= ' ' && ch <= 0x10FFFF && !noncharacter && !surrogate && !(ch >= 0x7F && ch <= 0x9F)) {
				emit = false
			}
		}
		if emit {
			n += 1
		}
	}
	return n
}

// A span is usable when it is positive and finite: anything else (a poisoned
// extent, or opposite-signed 1e308 corners overflowing the subtraction) would
// leak a literal `NaN`/`Inf` into every SVG attribute downstream.
sketch_svg_span_ok :: proc(span: f64) -> bool {
	return span > 0 && sketch_svg_is_finite(span)
}

sketch_svg_status_label :: proc(status: Sketch_SVG_Status) -> string {
	switch status {
	case .Solved:
		return "SOLVED"
	case .Underconstrained:
		return "UNDERCONSTRAINED"
	case .Overconstrained:
		return "OVERCONSTRAINED"
	case .Inconsistent:
		return "INCONSISTENT"
	}
	return "UNKNOWN"
}

sketch_svg_status_color :: proc(status: Sketch_SVG_Status) -> string {
	switch status {
	case .Solved:
		return SKETCH_SVG_OK
	case .Underconstrained:
		return SKETCH_SVG_ACCENT
	case .Overconstrained:
		return SKETCH_SVG_SKY
	case .Inconsistent:
		return SKETCH_SVG_BAD
	}
	return SKETCH_SVG_MUTED
}

// Nearest 1-2-5 step covering `span` in roughly `target` divisions, so grid
// spacing is always a number an engineer reads without decoding it.
sketch_svg_nice_step :: proc(span: f64, target: int) -> f64 {
	if !(span > 0) || math.is_nan(span) || math.is_inf(span, 1) {
		return 1
	}
	divisions := target
	if divisions < 1 {
		divisions = 1
	}
	raw := span / f64(divisions)
	// Walk the decade until 1 <= nominal < 10 instead of taking a logarithm: the
	// snapper then stays exact, and a subnormal span cannot produce a NaN step.
	mag := 1.0
	nominal := raw
	steps := 0
	for nominal >= 10.0 && steps < 300 {
		nominal /= 10.0
		mag *= 10.0
		steps += 1
	}
	for nominal > 0 && nominal < 1.0 && steps < 600 {
		next_mag := mag / 10.0
		// Stop *before* `mag` underflows to zero: on a subnormal span the
		// division would reach 0 and a `1.0` step would then be millions of
		// times the whole sketch.
		if !(next_mag > 0) || math.is_nan(next_mag) || math.is_inf(next_mag, 1) {
			break
		}
		nominal *= 10.0
		mag = next_mag
		steps += 1
	}
	if !(mag > 0) || math.is_nan(mag) || math.is_inf(mag, 1) {
		// Degenerate decade walk: the span itself is the only positive, finite
		// and correctly scaled answer left.
		return span
	}
	mult := 10.0
	if nominal <= 1.0 {
		mult = 1
	} else if nominal <= 2.0 {
		mult = 2
	} else if nominal <= 5.0 {
		mult = 5
	}
	return mult * mag
}

// A tick label whose precision follows the grid step: `%.0f` on a 50-unit grid,
// `%.2f` on a 0.25-unit one, `%g` once the magnitude would run away.
sketch_svg_write_tick :: proc(sb: ^strings.Builder, value: f64, step: f64) {
	tick := sketch_svg_finite(value, 0)
	// Fold -0 into +0 so a grid line through the origin never prints "-0".
	if tick == 0 {
		tick = 0
	}
	if tick >= SKETCH_SVG_TICK_COMPACT_AT || tick <= -SKETCH_SVG_TICK_COMPACT_AT {
		fmt.sbprintf(sb, "%g", tick)
		return
	}
	if step >= 10.0 {
		fmt.sbprintf(sb, "%.0f", tick)
	} else if step >= 1.0 {
		fmt.sbprintf(sb, "%.1f", tick)
	} else {
		fmt.sbprintf(sb, "%.2f", tick)
	}
}

sketch_svg_header :: proc(sb: ^strings.Builder, data: Sketch_SVG_Data, title: string, sheet_w: f64, margin: f64) {
	// Sheet tag, top right, in the accent ink shared by every Swiss Grid card.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="end" font-size="9" letter-spacing="2" fill="%s">SKETCH &#183; SWISS GRID</text>`,
		sheet_w - margin,
		20.0,
		SKETCH_SVG_ACCENT,
	)
	// Title.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="22" font-weight="700" letter-spacing="0.4" fill="%s">`,
		margin,
		42.0,
		SKETCH_SVG_TEXT,
	)
	sketch_svg_escape(sb, title, SKETCH_SVG_TITLE_MAX_RUNES)
	strings.write_string(sb, "</text>")
	// Second line: the entity census, so the shape of the sketch is legible
	// before a single line of geometry is read.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="9" letter-spacing="1.2" fill="%s">%d POINTS &#183; %d LINES &#183; %d CIRCLES &#183; %d BADGES</text>`,
		margin,
		60.0,
		SKETCH_SVG_MUTED,
		len(data.points),
		len(data.lines),
		len(data.circles),
		len(data.badges),
	)

	// Verdict chip: solid fill so the status survives greyscale and thumbnail
	// scaling, label knocked out in the sheet background ink.
	badge_w := 172.0
	badge_h := 26.0
	badge_x := sheet_w - margin - badge_w
	badge_y := 28.0
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" rx="3" fill="%s" stroke="none"/>`,
		badge_x,
		badge_y,
		badge_w,
		badge_h,
		sketch_svg_status_color(data.status),
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" text-anchor="middle" font-size="10" font-weight="700" letter-spacing="1.4" fill="%s">%s</text>`,
		badge_x + badge_w * 0.5,
		badge_y + 17.0,
		SKETCH_SVG_BG,
		sketch_svg_status_label(data.status),
	)

	// Header rule separates identity from the drawing field.
	fmt.sbprintf(
		sb,
		`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
		margin,
		74.0,
		sheet_w - margin,
		74.0,
		SKETCH_SVG_FRAME,
	)
}

// Footer strip: DOF, residual norm, LM iterations and the entity census, each
// in its own cell so the numbers never collide.
sketch_svg_footer :: proc(
	sb: ^strings.Builder,
	data: Sketch_SVG_Data,
	sheet_w: f64,
	margin: f64,
	bar_y: f64,
) {
	bar_h := 46.0
	fmt.sbprintf(
		sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" stroke="%s" stroke-width="1"/>`,
		margin,
		bar_y,
		sheet_w - 2.0 * margin,
		bar_h,
		SKETCH_SVG_PANEL,
		SKETCH_SVG_FRAME,
	)

	inner := sheet_w - 2.0 * margin
	cell_w := inner / 4.0
	for i in 0 ..< 3 {
		divider_x := margin + cell_w * f64(i + 1)
		fmt.sbprintf(
			sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			divider_x,
			bar_y + 9.0,
			divider_x,
			bar_y + bar_h - 9.0,
			SKETCH_SVG_FRAME,
		)
	}

	// Cell 1: remaining degrees of freedom. Negative counts are nonsense from a
	// broken DOF analysis and clamp to zero rather than print a fake over-constraint.
	dof := data.dof
	if dof < 0 {
		dof = 0
	}
	iters := data.iters
	if iters < 0 {
		iters = 0
	}
	residual := sketch_svg_finite(data.residual_norm, 0)
	if residual < 0 {
		// A norm is non-negative by definition; a sign flip is a poisoned
		// reading, not information.
		residual = -residual
	}

	labels := [4]string{"DOF", "RESIDUAL", "ITERS", "ENTITIES"}
	for label, i in labels {
		fmt.sbprintf(
			sb,
			`<text x="%.2f" y="%.2f" font-size="8" letter-spacing="1.5" fill="%s">%s</text>`,
			margin + cell_w * f64(i) + 14.0,
			bar_y + 18.0,
			SKETCH_SVG_MUTED,
			label,
		)
	}

	// Cell 1 value: DOF, tinted amber the moment the sketch is not fully solved
	// so an underconstrained profile cannot pass as finished work.
	dof_ink := SKETCH_SVG_OK
	if data.status != .Solved {
		dof_ink = SKETCH_SVG_ACCENT
	}
	if data.status == .Inconsistent {
		dof_ink = SKETCH_SVG_BAD
	}
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="14" font-weight="700" fill="%s">%d</text>`,
		margin + 14.0,
		bar_y + 36.0,
		dof_ink,
		dof,
	)

	// Cell 2: the residual norm in scientific notation, the one number that says
	// how close the last LM step landed to a consistent configuration.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="14" font-weight="700" fill="%s">%.2e</text>`,
		margin + cell_w * 1.0 + 14.0,
		bar_y + 36.0,
		SKETCH_SVG_TEXT,
		residual,
	)

	// Cell 3: iterations spent.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="14" font-weight="700" fill="%s">%d</text>`,
		margin + cell_w * 2.0 + 14.0,
		bar_y + 36.0,
		SKETCH_SVG_TEXT,
		iters,
	)

	// Cell 4: entity census, points / lines / circles.
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="%.2f" font-size="13" font-weight="700" fill="%s">%d / %d / %d</text>`,
		margin + cell_w * 3.0 + 14.0,
		bar_y + 36.0,
		SKETCH_SVG_TEXT,
		len(data.points),
		len(data.lines),
		len(data.circles),
	)
}

// Caller owns the returned SVG string (`delete(svg, allocator)`).
render_sketch_svg :: proc(
	data: Sketch_SVG_Data,
	allocator := context.allocator,
) -> (svg: string, ok: bool) {
	// An empty point slice has nothing to lay out: reject before allocating.
	if len(data.points) == 0 {
		return "", false
	}

	sheet_w := f64(SKETCH_SVG_WIDTH)
	sheet_h := f64(SKETCH_SVG_HEIGHT)
	margin := 32.0

	title := data.title
	if len(title) == 0 {
		title = SKETCH_SVG_DEFAULT_TITLE
	}

	// Geometry ink follows the verdict: emerald when solved, rose when the
	// constraints contradict each other, plain white wire ink otherwise.
	geom_ink := SKETCH_SVG_TEXT
	switch data.status {
	case .Solved:
		geom_ink = SKETCH_SVG_OK
	case .Underconstrained, .Overconstrained:
		geom_ink = SKETCH_SVG_TEXT
	case .Inconsistent:
		geom_ink = SKETCH_SVG_BAD
	}

	// Circles keep the dashed amber "not settled yet" read until the solver
	// actually lands on a consistent configuration.
	circ_ink := SKETCH_SVG_ACCENT
	circ_dashed := true
	switch data.status {
	case .Solved:
		circ_ink = SKETCH_SVG_OK
		circ_dashed = false
	case .Underconstrained, .Overconstrained:
		circ_ink = SKETCH_SVG_ACCENT
		circ_dashed = true
	case .Inconsistent:
		circ_ink = SKETCH_SVG_BAD
		circ_dashed = false
	}

	// --- Sketch bounds over the finite points (and their circles) --------------
	min_x := 0.0
	max_x := 0.0
	min_y := 0.0
	max_y := 0.0
	have_bounds := false
	for p in data.points {
		if !sketch_svg_is_finite(p.x) || !sketch_svg_is_finite(p.y) {
			continue
		}
		if !have_bounds {
			min_x, max_x = p.x, p.x
			min_y, max_y = p.y, p.y
			have_bounds = true
			continue
		}
		min_x = min(min_x, p.x)
		max_x = max(max_x, p.x)
		min_y = min(min_y, p.y)
		max_y = max(max_y, p.y)
	}
	for c in data.circles {
		if c.center < 0 || c.center >= len(data.points) {
			continue
		}
		cp := data.points[c.center]
		if !sketch_svg_is_finite(cp.x) || !sketch_svg_is_finite(cp.y) {
			continue
		}
		r := sketch_svg_finite(c.radius, 0)
		if r < 0 {
			r = -r
		}
		if !have_bounds {
			min_x, max_x = cp.x - r, cp.x + r
			min_y, max_y = cp.y - r, cp.y + r
			have_bounds = true
			continue
		}
		min_x = min(min_x, cp.x - r)
		max_x = max(max_x, cp.x + r)
		min_y = min(min_y, cp.y - r)
		max_y = max(max_y, cp.y + r)
	}
	// Every point poisoned: fall back to a unit square so the grid still draws.
	if !have_bounds {
		min_x, max_x = -1.0, 1.0
		min_y, max_y = -1.0, 1.0
	}

	span_x := max_x - min_x
	span_y := max_y - min_y
	// A single point (or a perfectly straight run) has a zero span. Open it with
	// a *relative* epsilon taken from the coordinate magnitude, so a millimetre
	// profile gets a millimetre grid instead of a fixed ±0.5 that dwarfs it, and
	// a sketch parked near 1e6 keeps float precision in the subtraction.
	tiny_x := 1.0e-9 * max(1.0, math.abs(min_x), math.abs(max_x))
	if !(span_x > tiny_x) || !sketch_svg_is_finite(span_x) {
		center_x := sketch_svg_finite((min_x + max_x) * 0.5, 0)
		half_x := max(math.abs(center_x) * 1.0e-9, 1.0e-12)
		min_x = center_x - half_x
		max_x = center_x + half_x
		span_x = max_x - min_x
	}
	tiny_y := 1.0e-9 * max(1.0, math.abs(min_y), math.abs(max_y))
	if !(span_y > tiny_y) || !sketch_svg_is_finite(span_y) {
		center_y := sketch_svg_finite((min_y + max_y) * 0.5, 0)
		half_y := max(math.abs(center_y) * 1.0e-9, 1.0e-12)
		min_y = center_y - half_y
		max_y = center_y + half_y
		span_y = max_y - min_y
	}
	// Refuse to carry a non-finite box any further: the extents are summed,
	// padded and divided into the sheet below, and one `NaN` would print
	// verbatim into every `x=`/`y=` attribute of the document.
	if !sketch_svg_span_ok(span_x) || !sketch_svg_span_ok(span_y) {
		min_x, max_x = -1.0, 1.0
		min_y, max_y = -1.0, 1.0
		span_x, span_y = 2.0, 2.0
	}

	// Breathing room around the geometry, proportional so a mm-scale profile and
	// a metre-scale one both sit comfortably inside the frame.
	pad_x := span_x * 0.10
	pad_y := span_y * 0.14
	min_x -= pad_x
	max_x += pad_x
	min_y -= pad_y
	max_y += pad_y
	span_x = max_x - min_x
	span_y = max_y - min_y
	// Padding can itself overflow a near-max_f64 box; re-validate after it.
	if !sketch_svg_span_ok(span_x) || !sketch_svg_span_ok(span_y) {
		min_x, max_x = -1.0, 1.0
		min_y, max_y = -1.0, 1.0
		span_x, span_y = 2.0, 2.0
	}

	// --- Sheet mapping: uniform scale, y flipped to screen orientation --------
	plot_x0 := margin
	plot_x1 := sheet_w - margin
	plot_y0 := 92.0
	plot_y1 := 512.0
	plot_w := plot_x1 - plot_x0
	plot_h := plot_y1 - plot_y0

	scale := min(plot_w / span_x, plot_h / span_y)
	if !(scale > 0) || math.is_nan(scale) || math.is_inf(scale, 1) {
		scale = 1
	}
	used_w := span_x * scale
	used_h := span_y * scale
	origin_x := plot_x0 + (plot_w - used_w) * 0.5
	origin_y := plot_y0 + (plot_h - used_h) * 0.5
	// sx = to_x + wx * scale, sy = to_y - wy * scale.
	to_x := origin_x - min_x * scale
	to_y := origin_y + max_y * scale
	if !sketch_svg_is_finite(used_w) || !sketch_svg_is_finite(used_h) || !sketch_svg_is_finite(to_x) || !sketch_svg_is_finite(to_y) {
		// Extents that only overflow *after* the uniform scale is applied: drop
		// back to the unit square so the sheet stays a valid document instead of
		// becoming a `NaN` stencil.
		min_x, max_x = -1.0, 1.0
		min_y, max_y = -1.0, 1.0
		span_x, span_y = 2.0, 2.0
		scale = min(plot_w / span_x, plot_h / span_y)
		used_w = span_x * scale
		used_h = span_y * scale
		origin_x = plot_x0 + (plot_w - used_w) * 0.5
		origin_y = plot_y0 + (plot_h - used_h) * 0.5
		to_x = origin_x - min_x * scale
		to_y = origin_y + max_y * scale
	}

	sb := strings.builder_make_len_cap(0, 8192, allocator)
	fmt.sbprintf(
		&sb,
		`<svg xmlns="http://www.w3.org/2000/svg" version="1.1" width="%d" height="%d" viewBox="0 0 %.1f %.1f" font-family="Helvetica,Arial,sans-serif" font-size="10">`,
		SKETCH_SVG_WIDTH,
		SKETCH_SVG_HEIGHT,
		sheet_w,
		sheet_h,
	)
	fmt.sbprintf(&sb, `<rect width="%.1f" height="%.1f" fill="%s" stroke="none"/>`, sheet_w, sheet_h, SKETCH_SVG_BG)

	// Clip the drawing field to its panel: a long entity label, a badge pinned to
	// a vertex on the border, or a stray grid tick must never bleed into the
	// header, the footer strip or the margin.
	fmt.sbprintf(
		&sb,
		`<defs><clipPath id="plotClip"><rect x="%.2f" y="%.2f" width="%.2f" height="%.2f"/></clipPath></defs>`,
		plot_x0,
		plot_y0,
		plot_w,
		plot_h,
	)

	sketch_svg_header(&sb, data, title, sheet_w, margin)

	// Drawing field: a panel so the grid and the wire ink separate cleanly.
	fmt.sbprintf(
		&sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" stroke="%s" stroke-width="1"/>`,
		plot_x0,
		plot_y0,
		plot_w,
		plot_h,
		SKETCH_SVG_PANEL,
		SKETCH_SVG_FRAME,
	)
	strings.write_string(&sb, `<g clip-path="url(#plotClip)">`)

	// --- Edge-to-edge metric grid, snapped to 1-2-5 intervals -----------------
	grid_step := sketch_svg_nice_step(max(span_x, span_y), SKETCH_SVG_GRID_DIVISIONS)

	// World extent visible across the whole field, so the grid reaches the panel
	// border instead of stopping at the padded geometry box.
	grid_x_lo := (plot_x0 - to_x) / scale
	grid_x_hi := (plot_x1 - to_x) / scale
	grid_y_lo := (to_y - plot_y1) / scale
	grid_y_hi := (to_y - plot_y0) / scale

	lines_drawn := 0
	gx := math.ceil(grid_x_lo / grid_step) * grid_step
	for gx <= grid_x_hi && lines_drawn < SKETCH_SVG_GRID_MAX_LINES {
		sx := to_x + gx * scale
		fmt.sbprintf(
			&sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			sx,
			plot_y0,
			sx,
			plot_y1,
			SKETCH_SVG_FRAME,
		)
		fmt.sbprintf(
			&sb,
			`<text x="%.2f" y="%.2f" font-size="7" fill="%s">`,
			sx + 3.0,
			plot_y0 + 10.0,
			SKETCH_SVG_MUTED,
		)
		sketch_svg_write_tick(&sb, gx, grid_step)
		strings.write_string(&sb, "</text>")
		gx += grid_step
		lines_drawn += 1
	}

	lines_drawn = 0
	gy := math.ceil(grid_y_lo / grid_step) * grid_step
	for gy <= grid_y_hi && lines_drawn < SKETCH_SVG_GRID_MAX_LINES {
		sy := to_y - gy * scale
		fmt.sbprintf(
			&sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			plot_x0,
			sy,
			plot_x1,
			sy,
			SKETCH_SVG_FRAME,
		)
		fmt.sbprintf(
			&sb,
			`<text x="%.2f" y="%.2f" font-size="7" fill="%s">`,
			plot_x0 + 3.0,
			sy - 3.0,
			SKETCH_SVG_MUTED,
		)
		sketch_svg_write_tick(&sb, gy, grid_step)
		strings.write_string(&sb, "</text>")
		gy += grid_step
		lines_drawn += 1
	}

	// --- Circles: dashed amber until solved, centre crosshair always ----------
	for c in data.circles {
		if c.center < 0 || c.center >= len(data.points) {
			continue
		}
		cp := data.points[c.center]
		if !sketch_svg_is_finite(cp.x) || !sketch_svg_is_finite(cp.y) {
			continue
		}
		r := sketch_svg_finite(c.radius, 0)
		if r < 0 {
			r = -r
		}
		cx := to_x + cp.x * scale
		cy := to_y - cp.y * scale
		r_px := r * scale
		if !sketch_svg_is_finite(cx) || !sketch_svg_is_finite(cy) || !sketch_svg_is_finite(r_px) {
			continue
		}
		if circ_dashed {
			fmt.sbprintf(
				&sb,
				`<circle cx="%.2f" cy="%.2f" r="%.2f" fill="none" stroke="%s" stroke-width="1.6" stroke-dasharray="5 4"/>`,
				cx,
				cy,
				r_px,
				circ_ink,
			)
		} else {
			fmt.sbprintf(
				&sb,
				`<circle cx="%.2f" cy="%.2f" r="%.2f" fill="none" stroke="%s" stroke-width="1.6"/>`,
				cx,
				cy,
				r_px,
				circ_ink,
			)
		}
		// Centre crosshair: the radius reads from where it is measured.
		fmt.sbprintf(
			&sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			cx - 5.0,
			cy,
			cx + 5.0,
			cy,
			circ_ink,
		)
		fmt.sbprintf(
			&sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`,
			cx,
			cy - 5.0,
			cx,
			cy + 5.0,
			circ_ink,
		)
	}

	// --- Lines: crisp 1.8px wire ink, verdict-tinted --------------------------
	for l in data.lines {
		if l.p0 < 0 || l.p0 >= len(data.points) || l.p1 < 0 || l.p1 >= len(data.points) {
			continue
		}
		a := data.points[l.p0]
		b := data.points[l.p1]
		if !sketch_svg_is_finite(a.x) || !sketch_svg_is_finite(a.y) {
			continue
		}
		if !sketch_svg_is_finite(b.x) || !sketch_svg_is_finite(b.y) {
			continue
		}
		x1 := to_x + a.x * scale
		y1 := to_y - a.y * scale
		x2 := to_x + b.x * scale
		y2 := to_y - b.y * scale
		if !sketch_svg_is_finite(x1) || !sketch_svg_is_finite(y1) ||
		   !sketch_svg_is_finite(x2) || !sketch_svg_is_finite(y2) {
			continue
		}
		fmt.sbprintf(
			&sb,
			`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1.8" stroke-linecap="round"/>`,
			x1,
			y1,
			x2,
			y2,
			geom_ink,
		)
	}

	// --- Points: filled dot when free, amber hollow square when anchored ------
	for p in data.points {
		if !sketch_svg_is_finite(p.x) || !sketch_svg_is_finite(p.y) {
			continue
		}
		px := to_x + p.x * scale
		py := to_y - p.y * scale
		if !sketch_svg_is_finite(px) || !sketch_svg_is_finite(py) {
			continue
		}
		if p.fixed {
			fmt.sbprintf(
				&sb,
				`<rect x="%.2f" y="%.2f" width="7" height="7" fill="none" stroke="%s" stroke-width="1.6"/>`,
				px - 3.5,
				py - 3.5,
				SKETCH_SVG_ACCENT,
			)
		} else {
			fmt.sbprintf(
				&sb,
				`<circle cx="%.2f" cy="%.2f" r="2.6" fill="%s" stroke="none"/>`,
				px,
				py,
				SKETCH_SVG_TEXT,
			)
		}
		if len(p.label) > 0 {
			fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="7.5" fill="%s">`, px + 6.0, py - 6.0, SKETCH_SVG_MUTED)
			sketch_svg_escape(&sb, p.label, SKETCH_SVG_LABEL_MAX_RUNES)
			strings.write_string(&sb, "</text>")
		}
	}

	// --- Constraint badges: pills whose width follows the escaped text length --
	for b in data.badges {
		if !sketch_svg_is_finite(b.x) || !sketch_svg_is_finite(b.y) {
			continue
		}
		if len(b.text) == 0 {
			continue
		}
		bx := to_x + b.x * scale
		by := to_y - b.y * scale
		if !sketch_svg_is_finite(bx) || !sketch_svg_is_finite(by) {
			continue
		}
		runes := sketch_svg_rune_count(b.text, SKETCH_SVG_BADGE_MAX_RUNES)
		pill_w := 12.0 + 6.4 * f64(runes)
		if pill_w < 22.0 {
			pill_w = 22.0
		}
		fmt.sbprintf(
			&sb,
			`<rect x="%.2f" y="%.2f" width="%.2f" height="17" rx="8.5" fill="%s" stroke="%s" stroke-width="1"/>`,
			bx - pill_w * 0.5,
			by - 8.5,
			pill_w,
			SKETCH_SVG_PANEL,
			SKETCH_SVG_ACCENT,
		)
		fmt.sbprintf(
			&sb,
			`<text x="%.2f" y="%.2f" text-anchor="middle" font-size="9" font-weight="700" fill="%s">`,
			bx,
			by + 3.2,
			SKETCH_SVG_ACCENT,
		)
		sketch_svg_escape(&sb, b.text, SKETCH_SVG_BADGE_MAX_RUNES)
		strings.write_string(&sb, "</text>")
	}

	// Close the clipped drawing field before the footer strip.
	strings.write_string(&sb, "</g>")

	sketch_svg_footer(&sb, data, sheet_w, margin, 524.0)

	// Outer rule: every sheet in the family closes with the same 8px inset frame.
	fmt.sbprintf(
		&sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="none" stroke="%s" stroke-width="1"/>`,
		8.0,
		8.0,
		sheet_w - 16.0,
		sheet_h - 16.0,
		SKETCH_SVG_FRAME,
	)
	strings.write_string(&sb, "</svg>\n")
	return strings.to_string(sb), true
}

write_sketch_svg :: proc(
	path: string,
	data: Sketch_SVG_Data,
) -> bool {
	// Reject a missing destination before rendering: no point allocating a
	// multi-kilobyte sheet that can never be written.
	if len(path) == 0 {
		return false
	}
	doc, ok := render_sketch_svg(data)
	if !ok || len(doc) == 0 {
		if len(doc) > 0 {
			delete(doc)
		}
		return false
	}
	defer delete(doc)
	return os.write_entire_file_from_string(path, doc) == nil
}
