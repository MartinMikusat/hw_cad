package render

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "hwcad:mesh"

// Role: Third-angle orthographic SVG sheets with multi-sample hidden-line removal.
// Wiring: Uses the same derived mesh, BVH and vector helpers as snapshot.odin.

Drawing_View :: enum u8 {
	Front,
	Top,
	Right,
	Iso,
}

Drawing_Options :: struct {
	title:       string,
	part_number: string,
	width_mm:    f64,
	height_mm:   f64,
	crease_deg:  f64,
	show_hidden: bool,
	max_edges:   int, // Maximum projected feature segments per view.
}

DEFAULT_DRAWING_OPTIONS :: Drawing_Options{
	title       = "hw_cad Part",
	part_number = "HWC-001",
	width_mm    = 297.0,
	height_mm   = 210.0,
	crease_deg  = 25.0,
	show_hidden = true,
	max_edges   = 8000,
}

Drawing_Edge :: struct {
	a, b:   [3]f32,
	n0, n1: [3]f32,
	faces:  int,
}

Drawing_Segment :: struct {
	a, b:   [2]f64,
	hidden: bool,
}

// Keep the first occurrence of each welded endpoint and traverse edges in input
// order so the safety limit selects the same features on every render.
drawing_edges :: proc(m: ^mesh.Tri_Mesh, span: f64) -> [dynamic]Drawing_Edge {
	temp := context.temp_allocator
	weld := make(map[[3]i32]u32, m.tri_count, temp)
	defer delete(weld)
	lookup := make(map[[2]u32]int, 2 * m.tri_count, temp)
	defer delete(lookup)
	edges := make([dynamic]Drawing_Edge, 0, 2 * m.tri_count, temp)
	// Use a micron grid as in mesh_check_watertight. Rebase large coordinates
	// and widen the grid when necessary to stay within the signed key range.
	// A zero span (micro part) must not divide by zero, and a non-finite span
	// must not poison the grid, so it falls back to the widest legal cell.
	extent := span if !math.is_nan(span) && !math.is_inf(span, 0) else 0.0
	inv := min(1000.0, 2.0e9 / max(math.abs(extent), 1e-9))
	base := [3]f64{f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}
	// Quantize each vertex exactly once; the triangle loop only reuses the keys.
	qkey := make([][3]i32, len(m.vx), temp)
	defer delete(qkey)
	for i in 0..<len(m.vx) {
		p := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
		key: [3]i32
		for axis in 0..<3 {
			// NaN/Inf vertices get the sentinel key so they can never weld onto
			// real geometry nor reach the i32 cast as a garbage value.
			if math.is_nan(p[axis]) || math.is_inf(p[axis], 0) {
				key[axis] = min(i32)
				continue
			}
			key[axis] = i32(clamp(math.round((p[axis] - base[axis]) * inv), -2.0e9, 2.0e9))
		}
		qkey[i] = key
	}
	for t in 0..<m.tri_count {
		if m.tri_area[t] <= 0 {
			continue
		}
		ids: [3]u32
		for k in 0..<3 {
			i := m.idx[3 * t + k]
			key := qkey[i]
			id, found := weld[key]
			if !found {
				id = i
				weld[key] = id
			}
			ids[k] = id
		}
		if ids[0] == ids[1] || ids[1] == ids[2] || ids[2] == ids[0] {
			continue
		}
		n := [3]f32{m.nx[t], m.ny[t], m.nz[t]}
		for k in 0..<3 {
			i, j := ids[k], ids[(k + 1) % 3]
			pair := [2]u32{min(i, j), max(i, j)}
			if index, found := lookup[pair]; found {
				edges[index].n1 = n
				edges[index].faces += 1
				continue
			}
			lookup[pair] = len(edges)
			append(&edges, Drawing_Edge{
				a     = {m.vx[i], m.vy[i], m.vz[i]},
				b     = {m.vx[j], m.vy[j], m.vz[j]},
				n0    = n,
				faces = 1,
			})
		}
	}
	return edges
}

drawing_axes :: proc(view: Drawing_View) -> (label: string, right, up, eye: [3]f32) {
	switch view {
	case .Front:
		return "FRONT", {1, 0, 0}, {0, 0, 1}, {0, -1, 0}
	case .Top:
		return "TOP", {1, 0, 0}, {0, 1, 0}, {0, 0, 1}
	case .Right:
		return "RIGHT", {0, 1, 0}, {0, 0, 1}, {1, 0, 0}
	case .Iso:
		right = v3_norm({1, 1, 0})
		eye = v3_norm({1, -1, 1})
		return "ISO", right, v3_cross(eye, right), eye
	}
	unreachable()
}

// Model-space point relative to the sheet center, in f64: subtracting the two
// f32 endpoints first would round away every feature smaller than the part's
// own offset from the origin.
drawing_rel :: #force_inline proc(p: [3]f32, center: [3]f64) -> [3]f64 {
	return {f64(p[0]) - center[0], f64(p[1]) - center[1], f64(p[2]) - center[2]}
}

drawing_project :: proc(p: [3]f64, right, up: [3]f32) -> [2]f64 {
	return {
		p[0] * f64(right[0]) + p[1] * f64(right[1]) + p[2] * f64(right[2]),
		-(p[0] * f64(up[0]) + p[1] * f64(up[1]) + p[2] * f64(up[2])),
	}
}

// Draw along local X. The height call rotates this same dimension up the page.
drawing_dimension :: proc(sb: ^strings.Builder, x, y, length, mm: f64, angle: int) {
	// A non-finite placement or extent would emit "NaN" coordinates and destroy
	// the whole sheet, so a broken dimension is simply omitted.
	if !drawing_finite1(x) || !drawing_finite1(y) || !drawing_finite1(length) || !drawing_finite1(mm) {
		return
	}
	fmt.sbprintf(sb, `<g transform="translate(%.3f %.3f) rotate(%d)">`, x, y, angle)
	fmt.sbprintf(sb, `<path fill="none" stroke="#64748b" stroke-width="0.16" d="M0 1v6 M%.3f 1v6 M0 5h%.3f M-1 6l2 -2 M%.3f 6l2 -2"/>`, length, length, length - 1)
	fmt.sbprintf(sb, `<text x="%.3f" y="9.5" text-anchor="middle" fill="#475569">%.1f</text></g>`, length * 0.5, mm)
}

// Shortest projected edge worth drawing, in viewBox units. Sub-pixel slivers
// only add noise and SVG bytes.
DRAWING_MIN_EDGE_PX :: 0.05

// Largest viewport units per model unit. A degenerate part (zero extent) makes
// the fit formula divide by its 1e-9 floor; the cap keeps every emitted
// coordinate inside a range SVG consumers can still parse.
DRAWING_MAX_SCALE :: 1.0e6

// Free-form text budget: a runaway title must not grow the sheet without bound.
DRAWING_TEXT_MAX_RUNES :: 256

drawing_finite1 :: proc(v: f64) -> bool {
	return !(math.is_nan(v) || math.is_inf(v, 0))
}

drawing_finite2 :: proc(v: [2]f64) -> bool {
	return !(math.is_nan(v[0]) || math.is_inf(v[0], 0) || math.is_nan(v[1]) || math.is_inf(v[1], 0))
}

// Bounds difference in f64: two f32 extremes can overflow f32, which would turn
// every derived extent (and the whole SVG layout) into Inf/NaN.
drawing_size :: proc(m: ^mesh.Tri_Mesh) -> [3]f64 {
	return {
		f64(m.bounds_max[0]) - f64(m.bounds_min[0]),
		f64(m.bounds_max[1]) - f64(m.bounds_min[1]),
		f64(m.bounds_max[2]) - f64(m.bounds_min[2]),
	}
}

// A mesh with NaN/Inf bounds cannot be projected: the sheet stays valid but
// empty. Inverted bounds (negative extent) are rejected for the same reason.
drawing_bounds_finite :: proc(m: ^mesh.Tri_Mesh) -> bool {
	for k in 0..<3 {
		lo, hi := f64(m.bounds_min[k]), f64(m.bounds_max[k])
		if math.is_nan(lo) || math.is_inf(lo, 0) || math.is_nan(hi) || math.is_inf(hi, 0) {
			return false
		}
		if hi < lo {
			return false
		}
	}
	return true
}

// Sheet dimensions must be usable: NaN and +Inf would leak into the width,
// height and viewBox attributes and leave an unrenderable sheet.
drawing_extent :: proc(value, fallback: f64) -> f64 {
	return value if value > 0 && !math.is_inf(value, 0) else fallback
}

// The top view looks along exactly +Z, so the axis-aligned fast path applies;
// every other view keeps the generic ray test (same default max_t).
drawing_occluded :: proc(b: ^mesh.BVH, m: ^mesh.Tri_Mesh, view: Drawing_View, p, eye: [3]f32) -> bool {
	if view == .Top {
		return mesh.bvh_ray_occluded_z(b, m, p, 1.0)
	}
	return mesh.bvh_ray_occluded(b, m, p, eye)
}

drawing_push_segment :: proc(
	segments: ^[dynamic]Drawing_Segment,
	a, delta: [2]f64,
	t0, t1: f64,
	hidden, show_hidden: bool,
) {
	if !(t1 > t0) {
		return
	}
	if hidden && !show_hidden {
		return
	}
	append(segments, Drawing_Segment{a + delta * t0, a + delta * t1, hidden})
}

drawing_view :: proc(
	sb: ^strings.Builder,
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	edges: []Drawing_Edge,
	segments: ^[dynamic]Drawing_Segment,
	opts: Drawing_Options,
	view: Drawing_View,
	x, y, w, h: f64,
	size, center: [3]f64,
	common_scale, crease_cos: f64,
	eps: f32,
) {
	label, right, up, eye := drawing_axes(view)
	// Project the box extents onto the camera axes, including the oblique axes.
	width, height := f64(0), f64(0)
	for k in 0..<3 {
		width += size[k] * math.abs(f64(right[k]))
		height += size[k] * math.abs(f64(up[k]))
	}
	scale := common_scale
	if view == .Iso {
		// The oblique view gets its own fit; a zero extent divides against the
		// 1e-9 floor, which the cap below then brings back into SVG range.
		scale = min((w - 20) / max(width, 1e-9), (h - 22) / max(height, 1e-9))
	}
	scale = clamp(scale, 0.0, DRAWING_MAX_SCALE)
	origin := [2]f64{x + w * 0.5 - 4, y + h * 0.5 - 2}
	fmt.sbprintf(sb, `<g id="%s"><text x="%.3f" y="%.3f" font-weight="700" letter-spacing="0.5">%s</text>`, label, x + 5, y + 7, label)
	// One budget for the whole sheet: negative limits simply draw nothing.
	max_edges := max(opts.max_edges, 0)
	clear(segments)
	for &edge in edges {
		if len(segments^) >= max_edges {
			break
		}
		if edge.faces == 2 {
			sharp := f64(v3_dot(edge.n0, edge.n1)) < crease_cos
			// Edge-on silhouette: the two faces fall on opposite sides of the eye plane.
			silhouette := v3_dot(edge.n0, eye) * v3_dot(edge.n1, eye) <= 0.0
			if !sharp && !silhouette {
				continue
			}
		}
		a := origin + drawing_project(drawing_rel(edge.a, center), right, up) * scale
		z := origin + drawing_project(drawing_rel(edge.b, center), right, up) * scale
		if !drawing_finite2(a) || !drawing_finite2(z) {
			continue
		}
		delta := z - a
		proj_len := math.sqrt(delta[0] * delta[0] + delta[1] * delta[1])
		if !(proj_len >= DRAWING_MIN_EDGE_PX) {
			continue
		}
		// Sample the edge in k intervals (denser on longer edges) and merge runs
		// of equal visibility, so a partially hidden edge emits one <line> per
		// contiguous visible/hidden stretch instead of a single midpoint verdict.
		k := clamp(int(proj_len / 2.0), 2, 8)
		dir3 := edge.b - edge.a
		run_start := f64(0)
		run_hidden := false
		for i in 0..<k {
			t := (f64(i) + 0.5) / f64(k)
			hidden := drawing_occluded(b, m, view, edge.a + dir3 * f32(t) + eye * eps, eye)
			if i == 0 {
				run_hidden = hidden
				continue
			}
			if hidden == run_hidden {
				continue
			}
			boundary := f64(i) / f64(k)
			drawing_push_segment(segments, a, delta, run_start, boundary, run_hidden, opts.show_hidden)
			run_start = boundary
			run_hidden = hidden
		}
		drawing_push_segment(segments, a, delta, run_start, 1.0, run_hidden, opts.show_hidden)
	}

	// Visible outlines cover coincident hidden lines.
	for pass in 0..<2 {
		for &seg in segments^ {
			if seg.hidden != (pass == 0) {
				continue
			}
			if seg.hidden {
				strings.write_string(sb, `<line stroke="#6b7280" stroke-width="0.18" stroke-dasharray="1.2,0.8"`)
			} else {
				strings.write_string(sb, `<line stroke="#111827" stroke-width="0.35"`)
			}
			// Append straight into the sheet: a fixed bprintf buffer truncates the
			// tag (and corrupts the SVG) once the coordinates get long.
			fmt.sbprintf(sb, ` x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f"/>` + "\n", seg.a[0], seg.a[1], seg.b[0], seg.b[1])
		}
	}
	// Guard each extent separately: a zero-height plate still gets its width.
	if view != .Iso {
		bottom := origin[1] + height * scale * 0.5
		if width > 0 {
			drawing_dimension(sb, origin[0] - width * scale * 0.5, bottom, width * scale, width, 0)
		}
		if height > 0 {
			drawing_dimension(sb, origin[0] + width * scale * 0.5, bottom, height * scale, height, -90)
		}
	}
	strings.write_string(sb, "</g>\n")
}

// XML 1.0 `Char` minus everything that breaks a sheet: C0 controls, DEL, the
// C1 block, UTF-16 surrogates, and the U+FDD0..U+FDEF / *FFFE / *FFFF
// noncharacters of every plane.
drawing_xml_rune_ok :: proc(ch: rune) -> bool {
	if ch < 0x20 || ch == 0x7F {
		return false
	}
	if ch >= 0x80 && ch <= 0x9F {
		return false
	}
	if ch >= 0xD800 && ch <= 0xDFFF {
		return false
	}
	if ch >= 0xFDD0 && ch <= 0xFDEF {
		return false
	}
	if ch > 0x10FFFF || (ch & 0xFFFF) >= 0xFFFE {
		return false
	}
	return true
}

drawing_text :: proc(sb: ^strings.Builder, value: string) {
	written := 0
	for ch in value {
		if written >= DRAWING_TEXT_MAX_RUNES {
			return
		}
		switch ch {
		case '&':
			strings.write_string(sb, "&amp;")
		case '<':
			strings.write_string(sb, "&lt;")
		case '>':
			strings.write_string(sb, "&gt;")
		case:
			if !drawing_xml_rune_ok(ch) {
				continue
			}
			strings.write_rune(sb, ch)
		}
		written += 1
	}
}

// Metric value plus unit, or `n/a` when the mesh reports a non-finite number.
drawing_measure :: proc(sb: ^strings.Builder, value: f64, unit: string) {
	if !drawing_finite1(value) {
		strings.write_string(sb, "n/a")
		return
	}
	fmt.sbprintf(sb, "%.2f%s", value, unit)
}

drawing_title_block :: proc(
	sb: ^strings.Builder,
	m: ^mesh.Tri_Mesh,
	opts: Drawing_Options,
	y, w, ortho_scale: f64,
	size: [3]f64,
) {
	status := "YES" if m.watertight else "NO"
	fmt.sbprintf(sb, `<g transform="translate(6 %.3f)">`, y)
	fmt.sbprintf(sb, `<path stroke="#111827" stroke-width="0.25" fill="none" d="M0 0H%.3f M%.3f 0v26 M%.3f 0v26 M%.3f 0v26 M%.3f 13H%.3f"/>`, w, w * 0.35, w * 0.52, w * 0.73, w * 0.35, w)
	strings.write_string(sb, `<text x="5" y="11" font-size="5.5" font-weight="700">`)
	drawing_text(sb, opts.title)
	strings.write_string(sb, `</text><text x="5" y="20" font-size="3.6" letter-spacing="0.4">`)
	drawing_text(sb, opts.part_number)
	strings.write_string(sb, "</text>")
	x := w * 0.35 + 4
	// A microscopic or enormous fit collapses to "0.00x" / a 20-digit integer
	// with fixed two decimals; switch to the drafting ratio form instead so the
	// sheet always states a usable scale.
	switch {
	case ortho_scale >= 0.01 && ortho_scale < 1000.0:
		fmt.sbprintf(sb, `<text x="%.3f" y="8">UNITS: MM</text><text x="%.3f" y="21">SCALE: %.2fx</text>`, x, x, ortho_scale)
	case ortho_scale >= 1000.0:
		fmt.sbprintf(sb, `<text x="%.3f" y="8">UNITS: MM</text><text x="%.3f" y="21">SCALE: %.0f:1</text>`, x, x, ortho_scale)
	case:
		fmt.sbprintf(sb, `<text x="%.3f" y="8">UNITS: MM</text><text x="%.3f" y="21">SCALE: 1:%.0f</text>`, x, x, 1.0 / max(ortho_scale, 1e-9))
	}
	x = w * 0.52 + 4
	fmt.sbprintf(sb, `<text x="%.3f" y="8">TRIANGLES: %d</text><text x="%.3f" y="21">WATERTIGHT: %s</text>`, x, m.tri_count, x, status)
	x = w * 0.73 + 4
	// A corrupted mesh can leave these as NaN/Inf; such a measurement is stated
	// as n/a instead of being printed into the sheet as a number.
	fmt.sbprintf(sb, `<text x="%.3f" y="8">VOLUME: `, x)
	drawing_measure(sb, math.abs(m.volume_mm3), " mm³")
	fmt.sbprintf(sb, `</text><text x="%.3f" y="21">SURFACE AREA: `, x)
	drawing_measure(sb, m.surface_area_mm2, " mm²")
	strings.write_string(sb, `</text>`)
	fmt.sbprintf(sb, `<text x="0" y="-3" fill="#475569">W × D × H   %.1f × %.1f × %.1f mm</text></g>`, size[0], size[1], size[2])
}

// The caller owns the returned string. Pass a BVH built from the same mesh.
render_engineering_drawing_svg :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	opts := DEFAULT_DRAWING_OPTIONS,
	allocator := context.allocator,
) -> string {
	width := drawing_extent(opts.width_mm, DEFAULT_DRAWING_OPTIONS.width_mm)
	height := drawing_extent(opts.height_mm, DEFAULT_DRAWING_OPTIONS.height_mm)
	// Preserve the drafting margins and type proportions on smaller sheets.
	unit := min(1.0, width / 297.0, height / 210.0)
	w, h := width / unit, height / unit
	cw, ch := (w - 12) * 0.5, (h - 46) * 0.5
	// Extents and the sheet center are f64 so a huge-but-finite bounding box
	// cannot overflow the f32 difference and poison the layout with Inf.
	size := drawing_size(m)
	center := [3]f64{
		f64(m.bounds_min[0]) + size[0] * 0.5,
		f64(m.bounds_min[1]) + size[1] * 0.5,
		f64(m.bounds_min[2]) + size[2] * 0.5,
	}
	span := max(size[0], size[1], size[2])
	scale := min((cw - 30) / max(size[0], size[1], 1e-9), (ch - 28) / max(size[1], size[2], 1e-9))
	scale = clamp(scale, 0.0, DRAWING_MAX_SCALE)
	// A NaN crease angle would make every comparison false and silently drop all
	// crease edges; fall back to the documented default instead.
	crease_deg := opts.crease_deg if drawing_finite1(opts.crease_deg) else DEFAULT_DRAWING_OPTIONS.crease_deg
	crease_cos := math.cos(clamp(crease_deg, 0.0, 180.0) * math.PI / 180.0)
	// Scale the offset from the thinnest positive extent so thin walls are not
	// punched through by the ray start point. The clamp keeps the f32 cast of a
	// huge part finite and non-zero.
	min_pos := max(min(size[0], min(size[1], size[2])), 0.0)
	thinnest := span
	if min_pos > 0 {
		thinnest = min_pos
	}
	eps := f32(clamp(thinnest * 1e-4, 1e-6, 1.0e30))
	// A non-finite bounding box cannot be projected or quantized; emit an empty
	// but structurally valid sheet instead of corrupt geometry.
	bounds_ok := drawing_bounds_finite(m)
	edges: [dynamic]Drawing_Edge
	segments: [dynamic]Drawing_Segment
	if bounds_ok {
		edges = drawing_edges(m, span)
		segments = make([dynamic]Drawing_Segment, 0, min(max(opts.max_edges, 0), len(edges)), context.temp_allocator)
	}
	sb := strings.builder_make_len_cap(0, 8192, allocator)
	fmt.sbprintf(&sb, `<svg xmlns="http://www.w3.org/2000/svg" width="%.3fmm" height="%.3fmm" viewBox="0 0 %.3f %.3f" font-family="Helvetica,Arial,sans-serif" font-size="3" fill="#111827">`, width, height, w, h)
	strings.write_string(&sb, `<rect width="100%" height="100%" fill="white"/>`)
	fmt.sbprintf(&sb, `<rect x="6" y="6" width="%.3f" height="%.3f" stroke="#111827" stroke-width="0.35" fill="none"/>`, w - 12, h - 12)
	fmt.sbprintf(&sb, `<path fill="none" stroke="#cbd5e1" stroke-width="0.15" d="M%.3f 6v%.3f M6 %.3fh%.3f"/>`, w * 0.5, ch * 2, 6 + ch, cw * 2)
	if bounds_ok {
		views := [4]Drawing_View{.Top, .Iso, .Front, .Right}
		for view, i in views {
			x, y := 6 + f64(i % 2) * cw, 6 + f64(i / 2) * ch
			drawing_view(&sb, m, b, edges[:], &segments, opts, view, x, y, cw, ch, size, center, scale, crease_cos, eps)
		}
		drawing_title_block(&sb, m, opts, h - 32, w - 12, scale, size)
	} else {
		fmt.sbprintf(&sb, `<text x="%.3f" y="%.3f" fill="#b91c1c">INVALID GEOMETRY: mesh bounds are not finite</text>`, 10.0, h * 0.5)
	}
	strings.write_string(&sb, "</svg>\n")
	// Drop the temp-scoped scratch before handing the builder's buffer to the
	// caller: no clone, no builder_destroy.
	if bounds_ok {
		delete(edges)
		delete(segments)
	}
	return strings.to_string(sb)
}

write_engineering_drawing_svg :: proc(
	path: string,
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	opts := DEFAULT_DRAWING_OPTIONS,
) -> bool {
	svg := render_engineering_drawing_svg(m, b, opts)
	defer delete(svg)
	return os.write_entire_file_from_string(path, svg) == nil
}
