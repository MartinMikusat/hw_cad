package render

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
