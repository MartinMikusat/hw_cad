package render

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role: Swiss-Grid 2D cross-section technical sheets with ANSI 31 45° hatching.
// Wiring: takes closed 2D slice loops (`[][][2]f64`, exactly the shape of
// `brep.Slice_Result.loops`) and reuses the builder/escaping conventions of
// drawing.odin, so no extra package dependency is introduced.

Section_SVG_Options :: struct {
	title:      string,
	z_mm:       f64,
	width_px:   int,
	height_px:  int,
	padding_px: f64,
	dark_theme: bool,
}

DEFAULT_SECTION_SVG_OPTIONS :: Section_SVG_Options{
	title      = "Cross-Section",
	z_mm       = 0.0,
	width_px   = 800,
	height_px  = 600,
	padding_px = 64.0,
	dark_theme = true,
}

// Swiss Grid Dark is the default sheet; the light variant keeps identical
// proportions and only swaps the ink so both stay print-safe.
Section_SVG_Theme :: struct {
	bg, grid, contour, accent, text, muted, panel, frame: string,
}

SECTION_SVG_DARK :: Section_SVG_Theme{
	bg      = "#0b0e13",
	grid    = "#1c222c",
	contour = "#e5e7eb",
	accent  = "#f59e0b",
	text    = "#e5e7eb",
	muted   = "#8b94a3",
	panel   = "#11161f",
	frame   = "#2a323f",
}

SECTION_SVG_LIGHT :: Section_SVG_Theme{
	bg      = "#ffffff",
	grid    = "#e5e7eb",
	contour = "#111827",
	accent  = "#b45309",
	text    = "#111827",
	muted   = "#6b7280",
	panel   = "#f8fafc",
	frame   = "#cbd5e1",
}

// Single hatch pattern id shared by every sheet so downstream tooling can
// restyle or strip the fill without pattern sniffing.
SECTION_SVG_HATCH_ID :: "ansi31"
SECTION_SVG_HATCH_PITCH :: 8.0

// Model-to-page placement, resolved once per sheet.
Section_SVG_View :: struct {
	cx, cy, mid_x, mid_y, scale: f64,
}

section_svg_finite :: proc(v: f64) -> bool {
	return !(math.is_nan(v) || math.is_inf(v, 0))
}

section_svg_project :: proc(place: Section_SVG_View, p: [2]f64) -> [2]f64 {
	return {place.cx + (p[0] - place.mid_x) * place.scale, place.cy - (p[1] - place.mid_y) * place.scale}
}

// Escape the five XML metacharacters so a part name such as
// `<tag>&"name"` cannot break the sheet. C0 controls, DEL/C1 controls
// (0x7F..0x9F) and XML noncharacters (*FFFE / *FFFF in any plane) are dropped
// instead of emitted. The rune budget keeps a runaway title from bloating both
// the header strip and the title block.
SECTION_SVG_TITLE_MAX_RUNES :: 72
// Per-cell budgets: the 15 px header strip has room for a long part name, but
// the 40%-wide footer cell must stay short enough that it can never overrun
// its neighbour `Z = ... mm` cell.
SECTION_SVG_HEADER_TITLE_MAX_RUNES :: 56
SECTION_SVG_FOOTER_TITLE_MAX_RUNES :: 40

// Shared millimetre readout. A fixed `%.2f` collapses every sub-0.01 mm span to
// `0.00 mm`, which reads as a broken sheet, so tiny magnitudes keep their
// significant digits through `%g` instead.
section_svg_fmt_mm :: proc(mm: f64) -> string {
	if !section_svg_finite(mm) {
		return "-- mm"
	}
	if abs(mm) < 0.01 {
		return fmt.tprintf("%g mm", mm)
	}
	return fmt.tprintf("%.2f mm", mm)
}

section_svg_escape :: proc(sb: ^strings.Builder, value: string, max_runes := SECTION_SVG_TITLE_MAX_RUNES) {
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
			if ch >= ' ' && ch <= 0x10FFFF && (ch & 0xFFFF) < 0xFFFE && !(ch >= 0x7F && ch <= 0x9F) {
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

// Round a metric interval up to the next 1-2-5 decade so grid ticks and the
// scale bar stay readable at any zoom without touching math.log.
section_svg_nice_step :: proc(raw: f64) -> f64 {
	if !(raw > 0) || !section_svg_finite(raw) {
		return 1.0
	}
	mantissas := [3]f64{1, 2, 5}
	decade := f64(1e-9)
	for _ in 0..<24 {
		for m in mantissas {
			step := decade * m
			if step >= raw {
				return step
			}
		}
		decade *= 10.0
	}
	return raw
}

// One overall dimension: extension ticks, a measure line with arrowheads and a
// millimetre readout. Drawn in local units then rotated, as in drawing.odin.
section_svg_dimension :: proc(
	sb: ^strings.Builder,
	at: [2]f64,
	span_px, mm: f64,
	angle: int,
	ink, label_ink: string,
) {
	fmt.sbprintf(sb, `<g transform="translate(%.2f %.2f) rotate(%d)">`, at[0], at[1], angle)
	fmt.sbprintf(
		sb,
		`<path fill="none" stroke="%s" stroke-width="0.8" d="M0 0v5 M%.2f 0v5 M0 3h%.2f M1 3l6 -2.4 M1 3l6 2.4 M%.2f 3l-6 -2.4 M%.2f 3l-6 2.4"/>`,
		ink,
		span_px,
		span_px,
		span_px,
		span_px,
	)
	fmt.sbprintf(
		sb,
		`<text x="%.2f" y="-4" text-anchor="middle" font-size="10" fill="%s">%s</text></g>`,
		span_px * 0.5,
		label_ink,
		section_svg_fmt_mm(mm),
	)
}

// Twice the signed shoelace area of a closed loop. Zero (or a non-finite sum)
// means the loop encloses no region: it can only contribute a degenerate
// subpath, so it is dropped before it reaches the bounds or the hatch fill.
section_svg_loop_area2 :: proc(loop: [][2]f64) -> f64 {
	n := len(loop)
	sum := 0.0
	for i in 0..<n {
		j := (i + 1) % n
		sum += loop[i][0] * loop[j][1] - loop[j][0] * loop[i][1]
	}
	return sum
}

// Absolute threshold for both the signed area and the per-edge cross terms.
// Model units are millimetres, so this only rejects truly collapsed geometry.
SECTION_SVG_LOOP_AREA_TOL :: 1e-12

// Non-cancelling region test. The signed shoelace sum of a self-intersecting
// bowtie cancels to nearly zero even though the loop encloses two real
// triangles, so a shoelace-only check drops valid geometry. The maximum
// |cross| of every edge against the loop's first vertex cannot cancel that way,
// so a loop is kept when either measure clears the tolerance.
section_svg_loop_has_region :: proc(loop: [][2]f64) -> bool {
	n := len(loop)
	if n < 3 {
		return false
	}
	area2 := section_svg_loop_area2(loop)
	if !section_svg_finite(area2) {
		return false
	}
	origin := loop[0]
	max_abs_cross := 0.0
	for i in 1 ..< (n - 1) {
		ax := loop[i][0] - origin[0]
		ay := loop[i][1] - origin[1]
		bx := loop[i + 1][0] - origin[0]
		by := loop[i + 1][1] - origin[1]
		cross := abs(ax * by - ay * bx)
		if !section_svg_finite(cross) {
			return false
		}
		max_abs_cross = max(max_abs_cross, cross)
	}
	return abs(area2) > SECTION_SVG_LOOP_AREA_TOL || max_abs_cross > SECTION_SVG_LOOP_AREA_TOL
}

// Writes a finite f64 formatted to 2 decimal places (`%.2f`) using integer centi-unit
// arithmetic, avoiding fmt.sbprintf overhead in the per-vertex SVG path hot loop.
// Falls back to fmt.sbprintf for huge magnitudes (>= 9e13, keeping v*100 inside
// f64's exact 2^53 integer range) or non-finite values.
section_svg_write_fixed2 :: proc(sb: ^strings.Builder, v: f64) {
	if !section_svg_finite(v) || abs(v) >= 9e13 {
		fmt.sbprintf(sb, "%.2f", v)
		return
	}
	scaled := math.round(v * 100.0)
	if scaled == 0 {
		strings.write_string(sb, "0.00")
		return
	}
	neg := scaled < 0
	if neg {
		strings.write_byte(sb, '-')
		scaled = -scaled
	}
	centis := u64(scaled)
	whole := centis / 100
	frac := centis % 100
	buf: [24]u8
	n := 0
	if whole == 0 {
		buf[0] = '0'
		n = 1
	} else {
		for whole > 0 {
			buf[n] = u8('0' + whole % 10)
			whole /= 10
			n += 1
		}
	}
	for i := n - 1; i >= 0; i -= 1 {
		strings.write_byte(sb, buf[i])
	}
	strings.write_byte(sb, '.')
	strings.write_byte(sb, u8('0' + frac / 10))
	strings.write_byte(sb, u8('0' + frac % 10))
}

// Every closed loop becomes one subpath; with `fill-rule="evenodd"` the inner
// loops stay hollow, so holes are never hatched regardless of winding.
// Returns false if any projected vertex overflows to non-finite.
section_svg_loop_path :: proc(db: ^strings.Builder, loops: [][][2]f64, kept_mask: []bool, place: Section_SVG_View) -> bool {
	for loop, li in loops {
		if !kept_mask[li] {
			continue
		}
		first := section_svg_project(place, loop[0])
		if !section_svg_finite(first[0]) || !section_svg_finite(first[1]) {
			return false
		}
		strings.write_byte(db, 'M')
		section_svg_write_fixed2(db, first[0])
		strings.write_byte(db, ' ')
		section_svg_write_fixed2(db, first[1])
		for k in 1..<len(loop) {
			p := section_svg_project(place, loop[k])
			if !section_svg_finite(p[0]) || !section_svg_finite(p[1]) {
				return false
			}
			strings.write_byte(db, 'L')
			section_svg_write_fixed2(db, p[0])
			strings.write_byte(db, ' ')
			section_svg_write_fixed2(db, p[1])
		}
		strings.write_byte(db, 'Z')
	}
	return true
}

// The caller owns the returned string (`delete(svg)`).
render_section_svg :: proc(
	loops: [][][2]f64,
	opts := DEFAULT_SECTION_SVG_OPTIONS,
	allocator := context.allocator,
) -> (svg: string, ok: bool) {
	if allocator.procedure == nil || len(loops) == 0 || opts.width_px <= 0 || opts.height_px <= 0 {
		return "", false
	}
	// Tight bounds over the loops that can actually contribute. A single
	// non-finite vertex makes the slice unusable, so reject the whole sheet
	// instead of silently dropping an edge.
	kept_mask := make([]bool, len(loops), context.temp_allocator)
	defer delete(kept_mask, context.temp_allocator)
	kept, verts := 0, 0
	bx0, by0 := math.inf_f64(1), math.inf_f64(1)
	bx1, by1 := math.inf_f64(-1), math.inf_f64(-1)
	for loop, li in loops {
		if len(loop) < 3 {
			continue
		}
		for p in loop {
			if !section_svg_finite(p[0]) || !section_svg_finite(p[1]) {
				return "", false
			}
		}
		// Region-free loops (collinear, repeated or doubled-back vertices)
		// would only widen the bounds or emit an empty subpath, so drop them
		// here. A bowtie keeps its triangles because the test is not a bare
		// shoelace sum.
		if !section_svg_loop_has_region(loop) {
			continue
		}
		kept_mask[li] = true
		for p in loop {
			bx0 = min(bx0, p[0])
			by0 = min(by0, p[1])
			bx1 = max(bx1, p[0])
			by1 = max(by1, p[1])
		}
		kept += 1
		verts += len(loop)
	}
	if kept == 0 || verts == 0 {
		return "", false
	}

	w, h := f64(opts.width_px), f64(opts.height_px)
	pad := opts.padding_px
	if !(pad > 0) || !section_svg_finite(pad) {
		pad = DEFAULT_SECTION_SVG_OPTIONS.padding_px
	}
	// Keep the frame responsive on small canvases: never eat more than 30%.
	pad = clamp(pad, 4.0, max(8.0, min(w, h) * 0.30))

	theme := SECTION_SVG_DARK if opts.dark_theme else SECTION_SVG_LIGHT

	span_x := max(bx1 - bx0, 1e-9)
	span_y := max(by1 - by0, 1e-9)
	// Overflow-safe midpoint: halving each term avoids Inf from `bx1 - bx0` on opposite extremes.
	mid_x := bx0 * 0.5 + bx1 * 0.5
	mid_y := by0 * 0.5 + by1 * 0.5
	if !section_svg_finite(mid_x) || !section_svg_finite(mid_y) {
		return "", false
	}

	// Sheet layout: header strip, plot field, scale-bar strip, title block.
	plot_left := pad
	plot_right := w - pad
	plot_top := pad + 24.0
	plot_bottom := h - pad - 46.0
	// A canvas too small (or inverted by oversized padding) cannot host a
	// readable plot field, so reject it instead of emitting a clipped sheet.
	if plot_right - plot_left < 40.0 || plot_bottom - plot_top < 40.0 {
		return "", false
	}
	avail_w := max(plot_right - plot_left, 1.0)
	avail_h := max(plot_bottom - plot_top, 1.0)
	// Gutters reserve room for the Y dimension (left) and X dimension (below).
	geom_w := max(avail_w - 56.0, 1.0)
	geom_h := max(avail_h - 40.0, 1.0)
	scale := min(geom_w / span_x, geom_h / span_y)
	if !(scale > 0) || !section_svg_finite(scale) {
		return "", false
	}
	gw, gh := span_x * scale, span_y * scale
	cx := (plot_left + 48.0 + plot_right) * 0.5
	cy := plot_top + (avail_h - 36.0) * 0.5
	// Never start emitting path data from a poisoned placement: every vertex
	// would inherit the NaN/Inf and produce an unrenderable sheet.
	if !section_svg_finite(cx) || !section_svg_finite(cy) || !section_svg_finite(scale) {
		return "", false
	}
	place := Section_SVG_View{
		cx    = cx,
		cy    = cy,
		mid_x = mid_x,
		mid_y = mid_y,
		scale = scale,
	}

	sb := strings.builder_make_len_cap(0, 8192, allocator)
	fmt.sbprintf(
		&sb,
		`<svg xmlns="http://www.w3.org/2000/svg" version="1.1" width="%d" height="%d" viewBox="0 0 %.1f %.1f" font-family="Helvetica,Arial,sans-serif" font-size="10">`,
		opts.width_px,
		opts.height_px,
		w,
		h,
	)
	fmt.sbprintf(&sb, `<rect width="%.1f" height="%.1f" fill="%s" stroke="none"/>`, w, h, theme.bg)

	// ANSI 31: parallel 45° lines. A vertical hairline tiled and rotated is the
	// cheapest equivalent that stays crisp at any raster density.
	strings.write_string(&sb, "<defs>")
	fmt.sbprintf(
		&sb,
		`<pattern id="%s" width="%.2f" height="%.2f" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">`,
		SECTION_SVG_HATCH_ID,
		SECTION_SVG_HATCH_PITCH,
		SECTION_SVG_HATCH_PITCH,
	)
	// The hairline sits in the middle of its tile so the full `stroke-width`
	// renders; pinning it to x=0 would clip half the ink at every border.
	hatch_mid := SECTION_SVG_HATCH_PITCH * 0.5
	fmt.sbprintf(
		&sb,
		`<line x1="%.2f" y1="0" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1.1" stroke-linecap="square"/></pattern></defs>`,
		hatch_mid,
		hatch_mid,
		SECTION_SVG_HATCH_PITCH,
		theme.accent,
	)

	frame_inset := 8.0
	fmt.sbprintf(
		&sb,
		`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="none" stroke="%s" stroke-width="1"/>`,
		frame_inset,
		frame_inset,
		max(w - 2.0 * frame_inset, 1.0),
		max(h - 2.0 * frame_inset, 1.0),
		theme.frame,
	)

	// Metric grid ticks, snapped to 1-2-5 decades of the model, filling the plot field.
	step := section_svg_nice_step(44.0 / scale)
	gx_lo := mid_x + (plot_left - cx) / scale
	gx_hi := mid_x + (plot_right - cx) / scale
	n := 0
	gx := math.ceil(gx_lo / step) * step
	for gx <= gx_hi && n < 160 {
		px := place.cx + (gx - mid_x) * scale
		if px >= plot_left - 0.5 && px <= plot_right + 0.5 {
			fmt.sbprintf(
				&sb,
				`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="0.6"/>`,
				px,
				plot_top,
				px,
				plot_bottom,
				theme.grid,
			)
		}
		// An extreme coordinate/extent ratio can make `gx + step == gx`, which
		// would spin out 160 identical hairlines; stop instead.
		next_gx := gx + step
		if !(next_gx > gx) {
			break
		}
		gx = next_gx
		n += 1
	}
	gy_lo := mid_y + (cy - plot_bottom) / scale
	gy_hi := mid_y + (cy - plot_top) / scale
	n = 0
	gy := math.ceil(gy_lo / step) * step
	for gy <= gy_hi && n < 160 {
		py := place.cy - (gy - mid_y) * scale
		if py >= plot_top - 0.5 && py <= plot_bottom + 0.5 {
			fmt.sbprintf(
				&sb,
				`<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="0.6"/>`,
				plot_left,
				py,
				plot_right,
				py,
				theme.grid,
			)
		}
		next_gy := gy + step
		if !(next_gy > gy) {
			break
		}
		gy = next_gy
		n += 1
	}

	// One shared subpath set: `fill-rule="evenodd"` keeps holes hollow, and the
	// same geometry carries the crisp contour stroke, so a single element does
	// the work of the previous fill + stroke pair.
	db_cap := verts * 24
	if db_cap < 1024 {
		db_cap = 1024
	}
	db := strings.builder_make_len_cap(0, db_cap, allocator)
	defer strings.builder_destroy(&db)
	if !section_svg_loop_path(&db, loops, kept_mask, place) {
		strings.builder_destroy(&sb)
		return "", false
	}
	path_data := strings.to_string(db)
	fmt.sbprintf(
		&sb,
		`<path d="%s" fill="url(#%s)" fill-rule="evenodd" stroke="%s" stroke-width="1.4" stroke-linejoin="round" stroke-linecap="round" shape-rendering="geometricPrecision"/>`,
		path_data,
		SECTION_SVG_HATCH_ID,
		theme.contour,
	)

	// Overall dimensions: Y up the left gutter, X below the part.
	section_svg_dimension(
		&sb,
		{plot_left + 12.0, place.cy + gh * 0.5},
		gh,
		span_y,
		-90,
		theme.accent,
		theme.text,
	)
	section_svg_dimension(
		&sb,
		{place.cx - gw * 0.5, plot_bottom - 10.0},
		gw,
		span_x,
		0,
		theme.accent,
		theme.text,
	)

	// Scale bar: a 1-2-5 metric interval drawn at the sheet's own scale.
	bar_y := plot_bottom + 6.0
	if bar_y + 10.0 < h - pad - 26.0 {
		bar_mm := section_svg_nice_step(120.0 / scale)
		bar_px := bar_mm * scale
		if bar_px > avail_w * 0.6 {
			bar_mm *= 0.5
			bar_px = bar_mm * scale
		}
		if bar_px > 1.0 {
			fmt.sbprintf(
				&sb,
				`<g stroke="%s" stroke-width="1"><path fill="none" d="M%.2f %.2f v7 M%.2f %.2f v7 M%.2f %.2f h%.2f M%.2f %.2f h%.2f"/></g>`,
				theme.muted,
				plot_left,
				bar_y,
				plot_left + bar_px,
				bar_y,
				plot_left,
				bar_y + 3.5,
				bar_px,
				plot_left,
				bar_y,
				bar_px,
			)
			fmt.sbprintf(
				&sb,
				`<text x="%.2f" y="%.2f" font-size="9" fill="%s">SCALE BAR %s</text>`,
				plot_left + bar_px + 8.0,
				bar_y + 8.0,
				theme.muted,
				section_svg_fmt_mm(bar_mm),
			)
		}
	}

	// Header strip.
	fmt.sbprintf(
		&sb,
		`<text x="%.2f" y="%.2f" font-size="15" font-weight="700" fill="%s">`,
		pad,
		pad + 6.0,
		theme.text,
	)
	section_svg_escape(&sb, opts.title, SECTION_SVG_HEADER_TITLE_MAX_RUNES)
	strings.write_string(&sb, "</text>")
	fmt.sbprintf(
		&sb,
		`<text x="%.2f" y="%.2f" text-anchor="end" font-size="10" letter-spacing="1.5" fill="%s">SWISS GRID &#183; 2D SECTION</text>`,
		w - pad,
		pad + 6.0,
		theme.muted,
	)

	// Footer title block.
	foot_h := 28.0
	foot_y := h - pad - foot_h
	foot_w := w - 2.0 * pad
	if foot_w > 80.0 && foot_h > 0 && foot_y > plot_bottom {
		fmt.sbprintf(
			&sb,
			`<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" stroke="%s" stroke-width="1"/>`,
			pad,
			foot_y,
			foot_w,
			foot_h,
			theme.panel,
			theme.frame,
		)
		cell := [3]f64{0.40, 0.66, 0.84}
		for f in cell {
			div_x := pad + foot_w * f
			fmt.sbprintf(&sb, `<line x1="%.2f" y1="%.2f" x2="%.2f" y2="%.2f" stroke="%s" stroke-width="1"/>`, div_x, foot_y, div_x, foot_y + foot_h, theme.frame)
		}
		ty := foot_y + 12.0
		by := foot_y + 22.0
		fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="11" font-weight="700" fill="%s">`, pad + 8.0, ty, theme.text)
		section_svg_escape(&sb, opts.title, SECTION_SVG_FOOTER_TITLE_MAX_RUNES)
		strings.write_string(&sb, "</text>")
		fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="8" fill="%s">UNITS: MM &#183; SECTION PLANE XY</text>`, pad + 8.0, by, theme.muted)
		x := pad + foot_w * cell[0] + 8.0
		// A non-finite slice plane must read as unset, not as a real `0.00 mm`.
		z_text: string
		if section_svg_finite(opts.z_mm) {
			z_text = fmt.tprintf("Z = %s", section_svg_fmt_mm(opts.z_mm))
		} else {
			z_text = "Z = ---"
		}
		fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="11" font-weight="700" fill="%s">%s</text>`, x, ty, theme.accent, z_text)
		fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="8" fill="%s">HATCH: ANSI31 45&#176;</text>`, x, by, theme.muted)
		x = pad + foot_w * cell[1] + 8.0
		// Beyond a sane px/mm range a fixed `%.2f` readout collapses to 0.00 or
		// overruns the cell, so fall back to a shortest-form magnitude.
		scale_text: string
		if scale >= 1e6 || scale < 1e-3 {
			scale_text = fmt.tprintf("SCALE %v px/mm", scale)
		} else {
			scale_text = fmt.tprintf("SCALE %.2f px/mm", scale)
		}
		fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="11" font-weight="700" fill="%s">%s</text>`, x, ty, theme.text, scale_text)
		fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="8" fill="%s">TOL: 0.01 mm</text>`, x, by, theme.muted)
		x = pad + foot_w * cell[2] + 8.0
		fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="11" font-weight="700" fill="%s">%d LOOPS</text>`, x, ty, theme.text, kept)
		fmt.sbprintf(&sb, `<text x="%.2f" y="%.2f" font-size="8" fill="%s">%d VERTS</text>`, x, by, theme.muted, verts)
	}

	strings.write_string(&sb, "</svg>\n")
	return strings.to_string(sb), true
}

write_section_svg_file :: proc(
	path: string,
	loops: [][][2]f64,
	opts := DEFAULT_SECTION_SVG_OPTIONS,
) -> bool {
	if len(path) == 0 {
		return false
	}
	doc, ok := render_section_svg(loops, opts)
	if !ok {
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
