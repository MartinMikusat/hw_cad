package viewer

// Role: Zero-dependency Swiss-Grid Dark 2D HUD overlay emitter: 5x7 ASCII bitmap font, dark panels,
//       hairline borders, bar sliders, and text quads — all as flat screen-space NDC triangles.
// Wiring: Appends directly into the caller's [dynamic]HUD_Vertex (zero allocations, zero font files,
//       zero CoreText, zero Python). A tiny hud_vs/hud_fs Metal pass draws the result on top of live
//       CAMetalLayer frames and headless --png captures.
//
// Coordinate convention: pixel origin is the TOP-LEFT of the framebuffer (0, 0), +x right, +y down.
// `hud_px_to_ndc` maps (0, 0) -> (-1, +1) and (view_w, view_h) -> (+1, -1), i.e. Metal NDC with Y-up.
// Triangle winding is clockwise in NDC (Metal's default front-facing winding), so a HUD pass may
// leave back-face culling enabled.

HUD_Vertex :: struct {
	pos:   [2]f32, // screen-space NDC, [-1, 1], Metal Y-up
	color: [4]f32, // linear RGBA
}

// Swiss-Grid Dark palette.
HUD_BG     :: [4]f32{0.043137, 0.058824, 0.078431, 0.92} // #0B0F14 translucent panel
HUD_BORDER :: [4]f32{0.149020, 0.188235, 0.239216, 1.0} // #26303D hairline
HUD_TEXT   :: [4]f32{0.901961, 0.929412, 0.952941, 1.0} // #E6EDF3 primary
HUD_DIM    :: [4]f32{0.545098, 0.580392, 0.619608, 1.0} // #8B949E muted
HUD_ACCENT :: [4]f32{0.960784, 0.619608, 0.043137, 1.0} // #F59E0B amber accent

// Bitmap metrics. A glyph is 5 dots wide x 7 dots tall, with one dot of inter-character spacing.
HUD_GLYPH_W  :: 5
HUD_GLYPH_H  :: 7
HUD_TEXT_ADV :: 6.0 // horizontal advance in pixels per unit of `scale`
HUD_LINE_ADV :: 9.0 // vertical advance in pixels per unit of `scale`

@(private = "file")
hud_ndc_x :: proc(x_px: f32, view_w: f32) -> f32 {
	w := view_w
	if !(w > 0) {
		w = 1
	}
	return 2 * (x_px / w) - 1
}

@(private = "file")
hud_ndc_y :: proc(y_px: f32, view_h: f32) -> f32 {
	h := view_h
	if !(h > 0) {
		h = 1
	}
	return 1 - 2 * (y_px / h)
}

// Top-left pixel origin -> Metal NDC (Y-up). Non-positive viewports degrade to an identity-ish map.
hud_px_to_ndc :: proc(x_px, y_px, view_w, view_h: f32) -> [2]f32 {
	return {hud_ndc_x(x_px, view_w), hud_ndc_y(y_px, view_h)}
}

// Push two triangles (6 vertices) covering the pixel-space rect [x, x+w] x [y, y+h].
@(private = "file")
hud_push_quad :: proc(dst: ^[dynamic]HUD_Vertex, x0, y0, x1, y1, view_w, view_h: f32, col: [4]f32) {
	if dst == nil {
		return
	}
	if !(x1 > x0) || !(y1 > y0) {
		return
	}
	tl := hud_px_to_ndc(x0, y0, view_w, view_h)
	tr := hud_px_to_ndc(x1, y0, view_w, view_h)
	br := hud_px_to_ndc(x1, y1, view_w, view_h)
	bl := hud_px_to_ndc(x0, y1, view_w, view_h)
	// Clockwise in NDC (Metal default front-facing winding).
	append(
		dst,
		HUD_Vertex{pos = tl, color = col},
		HUD_Vertex{pos = tr, color = col},
		HUD_Vertex{pos = br, color = col},
		HUD_Vertex{pos = tl, color = col},
		HUD_Vertex{pos = br, color = col},
		HUD_Vertex{pos = bl, color = col},
	)
}

// Solid rect: 2 triangles = 6 vertices. Non-positive area is skipped.
hud_push_rect :: proc(dst: ^[dynamic]HUD_Vertex, x, y, w, h, view_w, view_h: f32, col: [4]f32) {
	hud_push_quad(dst, x, y, x + w, y + h, view_w, view_h, col)
}

// Hairline border: 4 crisp, non-overlapping edge strips (no double-blended corners).
hud_push_border :: proc(dst: ^[dynamic]HUD_Vertex, x, y, w, h, thick, view_w, view_h: f32, col: [4]f32) {
	if dst == nil || !(w > 0) || !(h > 0) {
		return
	}
	t := thick
	if !(t > 0) {
		return
	}
	max_t := min(w, h) * 0.5
	if t > max_t {
		t = max_t
	}
	// Top and bottom strips span the full width; left/right strips fill the remaining height.
	hud_push_quad(dst, x, y, x + w, y + t, view_w, view_h, col)
	hud_push_quad(dst, x, y + h - t, x + w, y + h, view_w, view_h, col)
	hud_push_quad(dst, x, y + t, x + t, y + h - t, view_w, view_h, col)
	hud_push_quad(dst, x + w - t, y + t, x + w, y + h - t, view_w, view_h, col)
}

// Bar slider: inset track + filled portion + centred thumb. `frac` is clamped to [0, 1].
hud_push_slider :: proc(
	dst: ^[dynamic]HUD_Vertex,
	x, y, w, h, frac, view_w, view_h: f32,
	track_col, fill_col, thumb_col: [4]f32,
) {
	if dst == nil || !(w > 0) || !(h > 0) {
		return
	}
	f := frac
	if !(f > 0) {
		f = 0
	}
	if f > 1 {
		f = 1
	}
	hud_push_quad(dst, x, y, x + w, y + h, view_w, view_h, track_col)
	if f > 0 {
		hud_push_quad(dst, x, y, x + w * f, y + h, view_w, view_h, fill_col)
	}
	thumb_w := h * 0.5
	if thumb_w > w {
		thumb_w = w
	}
	thumb_x := x + w * f - thumb_w * 0.5
	if thumb_x < x {
		thumb_x = x
	}
	if thumb_x > x + w - thumb_w {
		thumb_x = x + w - thumb_w
	}
	hud_push_quad(dst, thumb_x, y, thumb_x + thumb_w, y + h, view_w, view_h, thumb_col)
}

// Exact advance width of `text` at `scale`: len(text) * 6 * scale.
hud_text_width :: proc(text: string, scale: f32) -> f32 {
	if !(scale > 0) {
		return 0
	}
	return f32(len(text)) * HUD_TEXT_ADV * scale
}

// 5x7 text emitter. `scale` is the pixel size of one font dot (2.0 -> 10x14 px glyphs, 12 px advance).
// Newlines reset x and advance y; characters outside printable ASCII advance without drawing.
hud_push_text :: proc(
	dst: ^[dynamic]HUD_Vertex,
	text: string,
	x, y, scale, view_w, view_h: f32,
	col: [4]f32,
) {
	if dst == nil || len(text) == 0 || !(scale > 0) {
		return
	}
	cx := x
	cy := y
	adv := HUD_TEXT_ADV * scale
	for i in 0 ..< len(text) {
		c := int(text[i])
		if c == '\n' {
			cx = x
			cy += HUD_LINE_ADV * scale
			continue
		}
		if c >= 32 && c <= 126 {
			rows := hud_glyph(u8(c))
			for r in 0 ..< HUD_GLYPH_H {
				bits := int(rows[r])
				if bits == 0 {
					continue
				}
				py := cy + f32(r) * scale
				// Merge horizontally adjacent dots into one quad to cut vertex count.
				dot := 0
				for dot < HUD_GLYPH_W {
					if (bits & (1 << uint(4 - dot))) == 0 {
						dot += 1
						continue
					}
					run := 0
					for dot + run < HUD_GLYPH_W && (bits & (1 << uint(4 - dot - run))) != 0 {
						run += 1
					}
					px := cx + f32(dot) * scale
					hud_push_quad(dst, px, py, px + f32(run) * scale, py + scale, view_w, view_h, col)
					dot += run
				}
			}
		}
		cx += adv
	}
}

@(private = "file")
hud_glyph :: proc(c: u8) -> [7]u8 {
	idx := int(c) - 32
	if idx < 0 || idx >= len(HUD_GLYPHS) {
		return HUD_GLYPHS[0]
	}
	return HUD_GLYPHS[idx]
}

// 5 bits per row, bit 4 = leftmost dot, rows top -> bottom.
@(private = "file")
HUD_GLYPHS := [95][7]u8{
	{0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000}, // ' '
	{0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00000, 0b00100}, // '!'
	{0b01010, 0b01010, 0b01010, 0b00000, 0b00000, 0b00000, 0b00000}, // '"'
	{0b01010, 0b01010, 0b11111, 0b01010, 0b11111, 0b01010, 0b01010}, // '#'
	{0b00100, 0b01111, 0b10100, 0b01110, 0b00101, 0b11110, 0b00100}, // '$'
	{0b11000, 0b11001, 0b00010, 0b00100, 0b01000, 0b10011, 0b00011}, // '%'
	{0b01100, 0b10010, 0b10100, 0b01000, 0b10101, 0b10010, 0b01101}, // '&'
	{0b00100, 0b00100, 0b01000, 0b00000, 0b00000, 0b00000, 0b00000}, // '\''
	{0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010}, // '('
	{0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000}, // ')'
	{0b00000, 0b01010, 0b00100, 0b11111, 0b00100, 0b01010, 0b00000}, // '*'
	{0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000}, // '+'
	{0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b00100, 0b01000}, // ','
	{0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000}, // '-'
	{0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100}, // '.'
	{0b00001, 0b00010, 0b00010, 0b00100, 0b01000, 0b01000, 0b10000}, // '/'
	{0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110}, // '0'
	{0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110}, // '1'
	{0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b01000, 0b11111}, // '2'
	{0b11111, 0b00010, 0b00100, 0b00010, 0b00001, 0b10001, 0b01110}, // '3'
	{0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010}, // '4'
	{0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110}, // '5'
	{0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110}, // '6'
	{0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000}, // '7'
	{0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110}, // '8'
	{0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100}, // '9'
	{0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000}, // ':'
	{0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b00100, 0b01000}, // ';'
	{0b00010, 0b00100, 0b01000, 0b10000, 0b01000, 0b00100, 0b00010}, // '<'
	{0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000}, // '='
	{0b01000, 0b00100, 0b00010, 0b00001, 0b00010, 0b00100, 0b01000}, // '>'
	{0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b00000, 0b00100}, // '?'
	{0b01110, 0b10001, 0b10111, 0b10101, 0b10111, 0b10000, 0b01110}, // '@'
	{0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001}, // 'A'
	{0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110}, // 'B'
	{0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110}, // 'C'
	{0b11110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b11110}, // 'D'
	{0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111}, // 'E'
	{0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000}, // 'F'
	{0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111}, // 'G'
	{0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001}, // 'H'
	{0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110}, // 'I'
	{0b00111, 0b00010, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100}, // 'J'
	{0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001}, // 'K'
	{0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111}, // 'L'
	{0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001}, // 'M'
	{0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001}, // 'N'
	{0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110}, // 'O'
	{0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000}, // 'P'
	{0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101}, // 'Q'
	{0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001}, // 'R'
	{0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110}, // 'S'
	{0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100}, // 'T'
	{0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110}, // 'U'
	{0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100}, // 'V'
	{0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001}, // 'W'
	{0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001}, // 'X'
	{0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100}, // 'Y'
	{0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111}, // 'Z'
	{0b01110, 0b01000, 0b01000, 0b01000, 0b01000, 0b01000, 0b01110}, // '['
	{0b10000, 0b01000, 0b01000, 0b00100, 0b00010, 0b00010, 0b00001}, // '\\'
	{0b01110, 0b00010, 0b00010, 0b00010, 0b00010, 0b00010, 0b01110}, // ']'
	{0b00100, 0b01010, 0b10001, 0b00000, 0b00000, 0b00000, 0b00000}, // '^'
	{0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111}, // '_'
	{0b01000, 0b00100, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000}, // '`'
	{0b00000, 0b00000, 0b01110, 0b00001, 0b01111, 0b10001, 0b01111}, // 'a'
	{0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b11110}, // 'b'
	{0b00000, 0b00000, 0b01111, 0b10000, 0b10000, 0b10000, 0b01111}, // 'c'
	{0b00001, 0b00001, 0b01111, 0b10001, 0b10001, 0b10001, 0b01111}, // 'd'
	{0b00000, 0b00000, 0b01110, 0b10001, 0b11111, 0b10000, 0b01110}, // 'e'
	{0b00110, 0b01001, 0b01000, 0b11110, 0b01000, 0b01000, 0b01000}, // 'f'
	{0b00000, 0b01111, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110}, // 'g'
	{0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b10001}, // 'h'
	{0b00100, 0b00000, 0b01100, 0b00100, 0b00100, 0b00100, 0b01110}, // 'i'
	{0b00010, 0b00000, 0b00110, 0b00010, 0b00010, 0b10010, 0b01100}, // 'j'
	{0b10000, 0b10000, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010}, // 'k'
	{0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110}, // 'l'
	{0b00000, 0b00000, 0b11010, 0b10101, 0b10101, 0b10101, 0b10101}, // 'm'
	{0b00000, 0b00000, 0b11110, 0b10001, 0b10001, 0b10001, 0b10001}, // 'n'
	{0b00000, 0b00000, 0b01110, 0b10001, 0b10001, 0b10001, 0b01110}, // 'o'
	{0b00000, 0b00000, 0b11110, 0b10001, 0b10001, 0b11110, 0b10000}, // 'p'
	{0b00000, 0b00000, 0b01111, 0b10001, 0b10001, 0b01111, 0b00001}, // 'q'
	{0b00000, 0b00000, 0b10110, 0b11001, 0b10000, 0b10000, 0b10000}, // 'r'
	{0b00000, 0b00000, 0b01111, 0b10000, 0b01110, 0b00001, 0b11110}, // 's'
	{0b01000, 0b01000, 0b11110, 0b01000, 0b01000, 0b01001, 0b00110}, // 't'
	{0b00000, 0b00000, 0b10001, 0b10001, 0b10001, 0b10011, 0b01101}, // 'u'
	{0b00000, 0b00000, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100}, // 'v'
	{0b00000, 0b00000, 0b10001, 0b10001, 0b10101, 0b10101, 0b01010}, // 'w'
	{0b00000, 0b00000, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001}, // 'x'
	{0b00000, 0b10001, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110}, // 'y'
	{0b00000, 0b00000, 0b11111, 0b00010, 0b00100, 0b01000, 0b11111}, // 'z'
	{0b00010, 0b00100, 0b00100, 0b01000, 0b00100, 0b00100, 0b00010}, // '{'
	{0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100}, // '|'
	{0b01000, 0b00100, 0b00100, 0b00010, 0b00100, 0b00100, 0b01000}, // '}'
	{0b00000, 0b00000, 0b01000, 0b10101, 0b00010, 0b00000, 0b00000}, // '~'
}
