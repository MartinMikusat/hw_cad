package render

import "core:strings"
import "core:testing"
import mesh "hwcad:mesh"

@(test)
test_wave51_drawing_nil_and_missing_normals :: proc(t: ^testing.T) {
	svg := render_engineering_drawing_svg(nil, nil)
	testing.expect_value(t, svg, "")

	// Mesh with vertices/indices/tri_area populated but no face normal arrays.
	vx := [?]f32{0, 10, 0}
	vy := [?]f32{0, 0, 10}
	vz := [?]f32{0, 0, 0}
	idx := [?]u32{0, 1, 2}
	area := [?]f32{50.0}
	m := mesh.Tri_Mesh{
		vx         = vx[:],
		vy         = vy[:],
		vz         = vz[:],
		idx        = idx[:],
		tri_area   = area[:],
		tri_count  = 1,
		bounds_min = {0, 0, 0},
		bounds_max = {10, 10, 0},
	}

	edges := drawing_edges(&m, 10.0)
	defer delete(edges)
	testing.expect_value(t, len(edges), 0)
}

@(test)
test_wave51_drawing_flat_plate_min_positive_extent :: proc(t: ^testing.T) {
	// Flat plate with size = {100, 100, 0}: thinnest positive extent is 100, not 0.
	vx := [?]f32{0, 100, 0}
	vy := [?]f32{0, 0, 100}
	vz := [?]f32{0, 0, 0}
	idx := [?]u32{0, 1, 2}
	nx := [?]f32{0}
	ny := [?]f32{0}
	nz := [?]f32{1}
	area := [?]f32{5000.0}
	m := mesh.Tri_Mesh{
		vx         = vx[:],
		vy         = vy[:],
		vz         = vz[:],
		idx        = idx[:],
		nx         = nx[:],
		ny         = ny[:],
		nz         = nz[:],
		tri_area   = area[:],
		tri_count  = 1,
		bounds_min = {0, 0, 0},
		bounds_max = {100, 100, 0},
	}
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	svg := render_engineering_drawing_svg(&m, &b)
	defer delete(svg)
	testing.expect(t, strings.contains(svg, "<svg"), "flat plate drawing emits valid SVG")
}

@(test)
test_wave51_sketch_svg_skips_nonfinite_projected_coords :: proc(t: ^testing.T) {
	pts := []Sketch_SVG_Point{
		{x = -1e308, y = 0, label = "L"},
		{x = 1e308, y = 0, label = "R"},
	}
	lines := []Sketch_SVG_Line{{p0 = 0, p1 = 1}}
	badges := []Sketch_SVG_Badge{{x = 1e308, y = 0, text = "H"}}
	data := Sketch_SVG_Data{
		title  = "Huge",
		status = .Solved,
		points = pts,
		lines  = lines,
		badges = badges,
	}
	svg, ok := render_sketch_svg(data)
	defer delete(svg)
	testing.expect(t, ok, "render_sketch_svg succeeds")
	testing.expect(t, !strings.contains(svg, "inf"), "no inf attribute in sketch SVG")
	testing.expect(t, !strings.contains(svg, "NaN"), "no NaN attribute in sketch SVG")
	testing.expect(t, !strings.contains(svg, "nan"), "no nan attribute in sketch SVG")
}
