package render

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"
import "hwcad:mesh"

// Role: Third-angle orthographic SVG sheets with midpoint hidden-line removal.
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
drawing_edges :: proc(m: ^mesh.Tri_Mesh, span: f32) -> [dynamic]Drawing_Edge {
	temp := context.temp_allocator
	weld := make(map[[3]i32]u32, m.tri_count, temp)
	defer delete(weld)
	lookup := make(map[[2]u32]int, 2 * m.tri_count, temp)
	defer delete(lookup)
	edges := make([dynamic]Drawing_Edge, 0, 2 * m.tri_count, temp)
	// Use a micron grid as in mesh_check_watertight. Rebase large coordinates
	// and widen the grid when necessary to stay within the signed key range.
	inv := min(1000.0, 2.0e9 / max(f64(span), 1.0))
	for t in 0..<m.tri_count {
		if m.tri_area[t] <= 0 {
			continue
		}
		ids: [3]u32
		for k in 0..<3 {
			i := m.idx[3 * t + k]
			p := [3]f32{m.vx[i], m.vy[i], m.vz[i]}
			key: [3]i32
			for axis in 0..<3 {
				key[axis] = i32(math.round((f64(p[axis]) - f64(m.bounds_min[axis])) * inv))
			}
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

drawing_project :: proc(p, right, up: [3]f32) -> [2]f64 {
	return {f64(v3_dot(p, right)), -f64(v3_dot(p, up))}
}

// Draw along local X. The height call rotates this same dimension up the page.
drawing_dimension :: proc(sb: ^strings.Builder, x, y, length, mm: f64, angle: int) {
	fmt.sbprintf(sb, `<g transform="translate(%.3f %.3f) rotate(%d)">`, x, y, angle)
	fmt.sbprintf(sb, `<path fill="none" stroke="#64748b" stroke-width="0.16" d="M0 1v6 M%.3f 1v6 M0 5h%.3f M-1 6l2 -2 M%.3f 6l2 -2"/>`, length, length, length - 1)
	fmt.sbprintf(sb, `<text x="%.3f" y="9.5" text-anchor="middle" fill="#475569">%.1f</text></g>`, length * 0.5, mm)
}

drawing_view :: proc(
	sb: ^strings.Builder,
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	edges: []Drawing_Edge,
	segments: ^[dynamic]Drawing_Segment,
	opts: Drawing_Options,
	view: Drawing_View,
	x, y, w, h, common_scale, crease_cos: f64,
	eps: f32,
) {
	label, right, up, eye := drawing_axes(view)
	size := m.bounds_max - m.bounds_min
	center := m.bounds_min + size * 0.5
	// Project the box extents onto the camera axes, including the oblique axes.
	width, height := f64(0), f64(0)
	for k in 0..<3 {
		width += f64(size[k]) * math.abs(f64(right[k]))
		height += f64(size[k]) * math.abs(f64(up[k]))
	}
	scale := common_scale
	if view == .Iso {
		scale = min((w - 20) / max(width, 1e-9), (h - 22) / max(height, 1e-9))
	}
	origin := [2]f64{x + w * 0.5 - 4, y + h * 0.5 - 2}
	fmt.sbprintf(sb, `<g id="%s"><text x="%.3f" y="%.3f" font-weight="700" letter-spacing="0.5">%s</text>`, label, x + 5, y + 7, label)
	clear(segments)
	for edge in edges {
		if len(segments^) >= opts.max_edges {
			break
		}
		if edge.faces == 2 {
			sharp := f64(v3_dot(edge.n0, edge.n1)) < crease_cos
			silhouette := v3_dot(edge.n0, eye) * v3_dot(edge.n1, eye) < 0
			if !sharp && !silhouette {
				continue
			}
		}
		a := origin + drawing_project(edge.a - center, right, up) * scale
		z := origin + drawing_project(edge.b - center, right, up) * scale
		if a == z {
			continue
		}
		mid := edge.a + (edge.b - edge.a) * 0.5
		hidden := mesh.bvh_ray_occluded(b, m, mid + eye * eps, eye)
		if !hidden || opts.show_hidden {
			append(segments, Drawing_Segment{a, z, hidden})
		}
	}

	// Visible outlines cover coincident hidden lines.
	for pass in 0..<2 {
		for seg in segments^ {
			if seg.hidden != (pass == 0) {
				continue
			}
			if seg.hidden {
				strings.write_string(sb, `<line stroke="#6b7280" stroke-width="0.18" stroke-dasharray="1.2,0.8"`)
			} else {
				strings.write_string(sb, `<line stroke="#111827" stroke-width="0.35"`)
			}
			fmt.sbprintf(sb, ` x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f"/>` + "\n", seg.a[0], seg.a[1], seg.b[0], seg.b[1])
		}
	}
	if view != .Iso && width > 0 && height > 0 {
		bottom := origin[1] + height * scale * 0.5
		drawing_dimension(sb, origin[0] - width * scale * 0.5, bottom, width * scale, width, 0)
		drawing_dimension(sb, origin[0] + width * scale * 0.5, bottom, height * scale, height, -90)
	}
	strings.write_string(sb, "</g>\n")
}

drawing_text :: proc(sb: ^strings.Builder, value: string) {
	for ch in value {
		switch ch {
		case '&':
			strings.write_string(sb, "&amp;")
		case '<':
			strings.write_string(sb, "&lt;")
		case '>':
			strings.write_string(sb, "&gt;")
		case:
			if ch >= ' ' && ch != 0xfffe && ch != 0xffff {
				strings.write_rune(sb, ch)
			}
		}
	}
}

drawing_title_block :: proc(sb: ^strings.Builder, m: ^mesh.Tri_Mesh, opts: Drawing_Options, y, w: f64) {
	size := m.bounds_max - m.bounds_min
	status := "YES" if m.watertight else "NO"
	fmt.sbprintf(sb, `<g transform="translate(6 %.3f)">`, y)
	fmt.sbprintf(sb, `<path stroke="#111827" stroke-width="0.25" fill="none" d="M0 0H%.3f M%.3f 0v26 M%.3f 0v26 M%.3f 0v26 M%.3f 13H%.3f"/>`, w, w * 0.35, w * 0.52, w * 0.73, w * 0.35, w)
	strings.write_string(sb, `<text x="5" y="11" font-size="5.5" font-weight="700">`)
	drawing_text(sb, opts.title)
	strings.write_string(sb, `</text><text x="5" y="20" font-size="3.6" letter-spacing="0.4">`)
	drawing_text(sb, opts.part_number)
	strings.write_string(sb, "</text>")
	x := w * 0.35 + 4
	fmt.sbprintf(sb, `<text x="%.3f" y="8">UNITS: MM</text><text x="%.3f" y="21">SCALE: AUTO</text>`, x, x)
	x = w * 0.52 + 4
	fmt.sbprintf(sb, `<text x="%.3f" y="8">TRIANGLES: %d</text><text x="%.3f" y="21">WATERTIGHT: %s</text>`, x, m.tri_count, x, status)
	x = w * 0.73 + 4
	fmt.sbprintf(sb, `<text x="%.3f" y="8">VOLUME: %.2f mm³</text><text x="%.3f" y="21">SURFACE AREA: %.2f mm²</text>`, x, math.abs(m.volume_mm3), x, m.surface_area_mm2)
	fmt.sbprintf(sb, `<text x="0" y="-3" fill="#475569">W × D × H   %.1f × %.1f × %.1f mm</text></g>`, size[0], size[1], size[2])
}

// The caller owns the returned string. Pass a BVH built from the same mesh.
render_engineering_drawing_svg :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	opts := DEFAULT_DRAWING_OPTIONS,
	allocator := context.allocator,
) -> string {
	width := opts.width_mm if opts.width_mm > 0 else DEFAULT_DRAWING_OPTIONS.width_mm
	height := opts.height_mm if opts.height_mm > 0 else DEFAULT_DRAWING_OPTIONS.height_mm
	// Preserve the drafting margins and type proportions on smaller sheets.
	unit := min(1.0, width / 297.0, height / 210.0)
	w, h := width / unit, height / unit
	cw, ch := (w - 12) * 0.5, (h - 46) * 0.5
	size := m.bounds_max - m.bounds_min
	span := max(size[0], size[1], size[2])
	scale := min((cw - 30) / max(f64(size[0]), f64(size[1]), 1e-9), (ch - 28) / max(f64(size[1]), f64(size[2]), 1e-9))
	crease_cos := math.cos(clamp(opts.crease_deg, 0.0, 180.0) * math.PI / 180.0)
	eps := max(span * 1e-5, f32(1e-6))
	edges := drawing_edges(m, span)
	defer delete(edges)
	segments := make([dynamic]Drawing_Segment, 0, clamp(opts.max_edges, 0, len(edges)), context.temp_allocator)
	defer delete(segments)
	sb := strings.builder_make_len_cap(0, 8192, allocator)
	defer strings.builder_destroy(&sb)
	fmt.sbprintf(&sb, `<svg xmlns="http://www.w3.org/2000/svg" width="%.3fmm" height="%.3fmm" viewBox="0 0 %.3f %.3f" font-family="Helvetica,Arial,sans-serif" font-size="3" fill="#111827">`, width, height, w, h)
	strings.write_string(&sb, `<rect width="100%" height="100%" fill="white"/>`)
	fmt.sbprintf(&sb, `<rect x="6" y="6" width="%.3f" height="%.3f" stroke="#111827" stroke-width="0.35" fill="none"/>`, w - 12, h - 12)
	fmt.sbprintf(&sb, `<path stroke="#cbd5e1" stroke-width="0.15" d="M%.3f 6v%.3f M6 %.3fh%.3f"/>`, w * 0.5, ch * 2, 6 + ch, cw * 2)
	views := [4]Drawing_View{.Top, .Iso, .Front, .Right}
	for view, i in views {
		x, y := 6 + f64(i % 2) * cw, 6 + f64(i / 2) * ch
		drawing_view(&sb, m, b, edges[:], &segments, opts, view, x, y, cw, ch, scale, crease_cos, eps)
	}
	drawing_title_block(&sb, m, opts, h - 32, w - 12)
	strings.write_string(&sb, "</svg>\n")
	return strings.clone(strings.to_string(sb), allocator)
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
