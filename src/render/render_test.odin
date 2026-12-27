package render

import "core:testing"
import "hwcad:mesh"

@(test)
test_render_rgb_hits_box_and_produces_shading :: proc(t: ^testing.T) {
	p000 := [3]f32{0, 0, 0}; p100 := [3]f32{20, 0, 0}; p110 := [3]f32{20, 20, 0}; p010 := [3]f32{0, 20, 0}
	p001 := [3]f32{0, 0, 12}; p101 := [3]f32{20, 0, 12}; p111 := [3]f32{20, 20, 12}; p011 := [3]f32{0, 20, 12}
	tris := [12][3][3]f32{
		{p000, p010, p110}, {p000, p110, p100},
		{p001, p101, p111}, {p001, p111, p011},
		{p000, p100, p101}, {p000, p101, p001},
		{p010, p011, p111}, {p010, p111, p110},
		{p000, p001, p011}, {p000, p011, p010},
		{p100, p110, p111}, {p100, p111, p101},
	}
	m := mesh.mesh_from_triangles(tris[:], context.allocator, false)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	cfg := DEFAULT_SNAPSHOT
	cfg.width = 64
	cfg.height = 48
	rgb := render_rgb(&m, &b, cfg)
	defer delete(rgb)
	testing.expect_value(t, len(rgb), 64 * 48 * 3)

	// Center pixel must hit the shaded box and be brighter than top-left background corner.
	bg_sum := int(rgb[0]) + int(rgb[1]) + int(rgb[2])
	center_off := ((24 * 64) + 32) * 3
	fg_sum := int(rgb[center_off]) + int(rgb[center_off + 1]) + int(rgb[center_off + 2])
	testing.expect(t, fg_sum > bg_sum, "center pixel should hit lit CAD solid above background")

	// Top-down +/-90 deg elevation must not gimbal-lock into a blank frame.
	cfg.elevation_deg = 90.0
	top_rgb := render_rgb(&m, &b, cfg)
	defer delete(top_rgb)
	top_bg := int(top_rgb[0]) + int(top_rgb[1]) + int(top_rgb[2])
	top_fg := int(top_rgb[center_off]) + int(top_rgb[center_off + 1]) + int(top_rgb[center_off + 2])
	testing.expect(t, top_fg > top_bg, "top-down 90 deg view must render shaded solid")
}
