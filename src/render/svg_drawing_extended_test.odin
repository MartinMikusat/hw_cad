package render

import "core:fmt"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

// Extended checks for the file-backed engineering drawing SVG writer. The first
// test verifies a real 50 x 30 x 12 box produces a complete, finite SVG file;
// the second verifies custom title-block strings reach the sheet; the third
// verifies an empty mesh is handled safely. Every helper is prefixed `sde_` and
// every test tracks allocations so leaks and bad frees fail the test.

// Closed, outward-wound axis-aligned box as 12 triangles.
@(private = "file")
sde_box :: proc(lo, hi: [3]f32) -> [12][3][3]f32 {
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

// Report every bad free and live allocation with its recorded source location,
// then assert both tracking maps are empty.
@(private = "file")
sde_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for entry in track.bad_free_array {
		testing.expectf(t, false, "sde: bad free of %v at %v", entry.memory, entry.location)
	}
	for _, leak in track.allocation_map {
		testing.expectf(t, false, "sde: leaked %v bytes allocated at %v", leak.size, leak.location)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

@(test)
test_sde_drawing_svg_box_well_formed_no_nan :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		sde_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	tracked := mem.tracking_allocator(&track)
	previous := context.allocator
	context.allocator = tracked
	defer context.allocator = previous

	tris := sde_box({0, 0, 0}, {50, 30, 12})
	m := mesh.mesh_from_triangles(tris[:], tracked, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, tracked)
	defer mesh.bvh_destroy(&b)

	path := fmt.tprintf("/tmp/hwcad_sde_box_%d.svg", os.get_pid())
	defer _ = os.remove(path)

	ok := write_engineering_drawing_svg(path, &m, &b, DEFAULT_DRAWING_OPTIONS)
	testing.expectf(t, ok, "write_engineering_drawing_svg failed for %s", path)

	data, read_err := os.read_entire_file_from_path(path, tracked)
	testing.expectf(t, read_err == nil, "reading back %s failed: %v", path, read_err)
	defer delete(data, tracked)

	svg := string(data)
	testing.expectf(t, len(data) > 500, "SVG file is too small to be a complete sheet (%d bytes)", len(data))
	testing.expect(t, strings.contains(svg, "<svg"), "SVG root open tag expected")
	testing.expect(t, strings.contains(svg, "</svg>"), "SVG root close tag expected")
	testing.expect(t, strings.contains(svg, DEFAULT_DRAWING_OPTIONS.title), "default title string expected")
	testing.expect(t, !strings.contains(svg, "NaN"), "NaN must never reach the SVG output")
	testing.expect(t, !strings.contains(svg, "Inf"), "Inf must never reach the SVG output")
}

@(test)
test_sde_drawing_svg_custom_title_and_part :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		sde_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	tracked := mem.tracking_allocator(&track)
	previous := context.allocator
	context.allocator = tracked
	defer context.allocator = previous

	tris := sde_box({0, 0, 0}, {50, 30, 12})
	m := mesh.mesh_from_triangles(tris[:], tracked, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, tracked)
	defer mesh.bvh_destroy(&b)

	opts := DEFAULT_DRAWING_OPTIONS
	opts.title = "SDE Custom Fixture"
	opts.part_number = "SDE-PART-9001"

	svg := render_engineering_drawing_svg(&m, &b, opts, tracked)
	defer delete(svg, tracked)
	testing.expect(t, strings.contains(svg, opts.title), "custom title must appear verbatim in the SVG")
	testing.expect(t, strings.contains(svg, opts.part_number), "custom part number must appear verbatim in the SVG")
}

@(test)
test_sde_drawing_svg_empty_mesh_safe :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		sde_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	tracked := mem.tracking_allocator(&track)
	previous := context.allocator
	context.allocator = tracked
	defer context.allocator = previous

	empty := mesh.mesh_from_triangles(nil, tracked, false)
	defer mesh.mesh_destroy(&empty)
	testing.expect_value(t, empty.tri_count, 0)
	empty_b := mesh.bvh_build(&empty, tracked)
	defer mesh.bvh_destroy(&empty_b)

	path := fmt.tprintf("/tmp/hwcad_sde_empty_%d.svg", os.get_pid())
	defer _ = os.remove(path)

	ok := write_engineering_drawing_svg(path, &empty, &empty_b, DEFAULT_DRAWING_OPTIONS)
	testing.expectf(t, ok, "empty mesh must not crash or fail the SVG writer (%s)", path)

	data, read_err := os.read_entire_file_from_path(path, tracked)
	testing.expectf(t, read_err == nil, "reading back %s failed: %v", path, read_err)
	defer delete(data, tracked)

	svg := string(data)
	testing.expect(t, strings.contains(svg, "<svg"), "empty mesh must still produce an SVG root")
	testing.expect(t, strings.contains(svg, "</svg>"), "empty mesh must still close the SVG root")
	testing.expect(t, !strings.contains(svg, "NaN"), "empty mesh output must not contain NaN")
	testing.expect(t, !strings.contains(svg, "Inf"), "empty mesh output must not contain Inf")
	testing.expect(t, strings.contains(svg, "TRIANGLES: 0"), "empty mesh census expected")
}
