package render

import "core:math"
import "core:strconv"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

drawing_test_box :: proc(lo, hi: [3]f32) -> [12][3][3]f32 {
	a := lo
	b := [3]f32{hi[0], lo[1], lo[2]}
	c := [3]f32{hi[0], hi[1], lo[2]}
	d := [3]f32{lo[0], hi[1], lo[2]}
	dz := [3]f32{0, 0, hi[2] - lo[2]}
	e, f, g, h := a + dz, b + dz, c + dz, d + dz
	return {
		{a, d, c}, {a, c, b}, {e, f, g}, {e, g, h},
		{a, b, f}, {a, f, e}, {d, h, g}, {d, g, c},
		{a, e, h}, {a, h, d}, {b, c, g}, {b, g, f},
	}
}

Drawing_Test_Segment :: struct {
	x1, y1, x2, y2: f64,
	hidden:        bool,
}

// Parse the <line> elements of one emitted view group, in drawing order.
drawing_test_parse_lines :: proc(group: string) -> [dynamic]Drawing_Test_Segment {
	segs := make([dynamic]Drawing_Test_Segment, 0, 32)
	rest := group
	names := [4]string{`x1="`, `y1="`, `x2="`, `y2="`}
	for {
		start := strings.index(rest, "<line ")
		if start < 0 {
			break
		}
		rest = rest[start:]
		stop := strings.index(rest, "/>")
		if stop < 0 {
			break
		}
		elem := rest[:stop]
		seg := Drawing_Test_Segment {
			hidden = strings.contains(elem, "stroke-dasharray"),
		}
		for name, k in names {
			at := strings.index(elem, name)
			if at < 0 {
				continue
			}
			tail := elem[at + len(name):]
			quote := strings.index(tail, `"`)
			if quote < 0 {
				continue
			}
			value := strconv.parse_f64(tail[:quote]) or_else 0
			switch k {
			case 0:
				seg.x1 = value
			case 1:
				seg.y1 = value
			case 2:
				seg.x2 = value
			case 3:
				seg.y2 = value
			}
		}
		append(&segs, seg)
		rest = rest[stop + 2:]
	}
	return segs
}

@(test)
test_drawing_box_sheet :: proc(t: ^testing.T) {
	tris := drawing_test_box({0, 0, 0}, {40, 20, 15})
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, m.watertight)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	opts := DEFAULT_DRAWING_OPTIONS
	opts.title = "Plate & base"
	opts.part_number = "P-4015"
	svg := render_engineering_drawing_svg(&m, &b, opts)
	defer delete(svg)
	tokens := [?]string{
		"<svg", "</svg>", ">FRONT<", ">TOP<", ">RIGHT<", ">ISO<",
		"Plate &amp; base", "P-4015", "40.0 × 20.0 × 15.0 mm", "WATERTIGHT: YES",
		`<line stroke="#111827" stroke-width="0.35"`,
	}
	for token in tokens {
		testing.expect(t, strings.contains(svg, token), token)
	}
}

@(test)
test_drawing_partial_edge_occlusion_splits :: proc(t: ^testing.T) {
	// In the top view the plate's y=0 top edge runs from x=0 to x=40, but the
	// block only covers x=0..15: that edge is partially occluded and must be
	// split into one visible and one hidden run of different lengths.
	plate := drawing_test_box({0, 0, 0}, {40, 20, 4})
	block := drawing_test_box({0, -10, 4}, {15, 10, 10})
	tris: [24][3][3]f32
	copy(tris[:12], plate[:])
	copy(tris[12:], block[:])
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	svg := render_engineering_drawing_svg(&m, &b)
	defer delete(svg)
	top_end := strings.index(svg, "</g>")
	testing.expect(t, top_end > 0, "expected a closed first view group")
	if top_end <= 0 {
		return
	}
	segs := drawing_test_parse_lines(svg[:top_end])
	defer delete(segs)
	hidden, visible := 0, 0
	for seg in segs {
		if seg.hidden {
			hidden += 1
		} else {
			visible += 1
		}
	}
	testing.expect(t, visible > 0, "top view must keep visible outline runs")
	testing.expect(t, hidden > 0, "top view must report the occluded base runs")
	// The partially hidden edge yields collinear hidden/visible runs of
	// different lengths; a single midpoint test could never produce both.
	split := false
	for h in segs {
		if !h.hidden {
			continue
		}
		for v in segs {
			if v.hidden {
				continue
			}
			if math.abs(h.y1 - v.y1) > 1e-6 || math.abs(h.y2 - v.y2) > 1e-6 {
				continue
			}
			if math.abs((v.x2 - v.x1) - (h.x2 - h.x1)) > 1e-6 {
				split = true
			}
		}
	}
	testing.expect(t, split, "partially occluded edge should split into visible + hidden runs")
}

@(test)
test_drawing_zero_height_plate_keeps_width_dimension :: proc(t: ^testing.T) {
	// A flat plate has zero extent along Z: the front view may only draw its
	// width dimension, and must not lose it because the height call is skipped.
	tris := drawing_test_box({0, 0, 0}, {30, 20, 0})
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	svg := render_engineering_drawing_svg(&m, &b)
	defer delete(svg)
	testing.expect(t, strings.contains(svg, "</svg>"), "sheet must stay structurally valid")
	start := strings.index(svg, `<g id="FRONT">`)
	testing.expect(t, start >= 0)
	if start < 0 {
		return
	}
	// The front view runs until the next view group opens.
	next := strings.index(svg[start + 1:], "<g id=")
	end := len(svg) if next < 0 else start + 1 + next
	front := svg[start:end]
	testing.expect(t, strings.contains(front, "rotate(0)"), "front width dimension expected")
	testing.expect(t, !strings.contains(front, "rotate(-90)"), "no height dimension on a flat plate")
	testing.expect(t, strings.contains(front, ">30.0<"), "width value must still be printed")
}

@(test)
test_drawing_non_finite_bounds_sheet :: proc(t: ^testing.T) {
	tris := drawing_test_box({0, 0, 0}, {10, 10, 10})
	bv_mesh := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&bv_mesh)
	b := mesh.bvh_build(&bv_mesh)
	defer mesh.bvh_destroy(&b)
	// sqrt(-1) and exp(1000) yield NaN / +Inf without trapping.
	poison := [2]f32{f32(math.sqrt(-1.0)), f32(math.exp(1000.0))}
	for bad in poison {
		geom := mesh.mesh_from_triangles(tris[:], context.allocator, true)
		// The bounds guard short-circuits before any BVH query, so the stand-in
		// BVH above is never consulted for this unusable bounding box.
		geom.bounds_max = [3]f32{bad, 10, 10}
		svg := render_engineering_drawing_svg(&geom, &b)
		testing.expect(t, strings.contains(svg, "<svg"))
		testing.expect(t, strings.contains(svg, "</svg>"))
		testing.expect(t, !strings.contains(svg, "NaN"), "NaN bounds must not reach the SVG")
		testing.expect(t, !strings.contains(svg, "Inf"), "Inf bounds must not reach the SVG")
		delete(svg)
		mesh.mesh_destroy(&geom)
	}
}

@(test)
test_drawing_stacked_boxes_hidden_edges :: proc(t: ^testing.T) {
	base := drawing_test_box({10, 5, 0}, {30, 15, 10})
	cap := drawing_test_box({0, 0, 10}, {40, 20, 15})
	tris: [24][3][3]f32
	copy(tris[:12], base[:])
	copy(tris[12:], cap[:])
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	svg := render_engineering_drawing_svg(&m, &b)
	defer delete(svg)
	// The larger cap hides the footprint of the base in the first (top) view.
	end := strings.index(svg, "</g>")
	testing.expect(t, end > 0)
	if end > 0 {
		testing.expect(t, strings.contains(svg[:end], `stroke-dasharray="1.2,0.8"`))
	}
	opts := DEFAULT_DRAWING_OPTIONS
	opts.show_hidden = false
	visible := render_engineering_drawing_svg(&m, &b, opts)
	defer delete(visible)
	testing.expect(t, !strings.contains(visible, "stroke-dasharray"))
	testing.expect(t, strings.contains(visible, `<line stroke="#111827"`))
}
