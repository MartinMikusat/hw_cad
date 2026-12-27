package render

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

// Parity / hardening suite for `drawing.odin` (the four-view engineering sheet).
// The sibling `drawing_test.odin` covers single-box layout, partial occlusion
// splitting, the zero-height plate and non-finite bounds; this file adds the
// four-view dimension readouts, an L-stepped occlusion case, title-block XML
// escaping with control characters, and the empty / NaN-vertex mesh guards.
// Every proc here is prefixed `drp_` and every fixture is re-derived locally so
// nothing collides with the existing `drawing_test_*` helpers.

// Tokens a sheet must never contain: a browser or CAM importer that parses a
// NaN/Inf coordinate silently drops the whole shape.
DRP_POISON_TOKENS :: [7]string{"NaN", "nan", "NAN", "Inf", "inf", "-inf", "infinity"}

// Closed, outward-wound axis-aligned box as 12 triangles, identical in winding
// to the sibling fixture so `mesh_check_watertight` reports YES for it.
drp_box :: proc(lo, hi: [3]f32) -> [12][3][3]f32 {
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

// Non-overlapping substring count, so a readout that must appear once per view
// can be counted instead of merely found.
drp_count :: proc(hay: string, needle: string) -> int {
	if len(needle) == 0 {
		return 0
	}
	count := 0
	rest := hay
	for {
		i := strings.index(rest, needle)
		if i < 0 {
			return count
		}
		count += 1
		next := i + len(needle)
		if next >= len(rest) {
			return count
		}
		rest = rest[next:]
	}
}

// One `<g id="LABEL">` view group, up to the next group or the end of the
// sheet. Diminished groups nested by the dimension callers use `<g transform=`,
// so they never truncate the slice.
drp_view_group :: proc(svg: string, open: string) -> string {
	start := strings.index(svg, open)
	if start < 0 {
		return ""
	}
	next := strings.index(svg[start + 1:], "<g id=")
	if next < 0 {
		return svg[start:]
	}
	return svg[start:start + 1 + next]
}

drp_expect_no_poison :: proc(t: ^testing.T, svg: string) {
	for token in DRP_POISON_TOKENS {
		testing.expectf(t, !strings.contains(svg, token), "poison token %q must never reach the sheet", token)
	}
}

// Structural envelope shared by every case: the SVG root opens and closes and
// no non-finite coordinate leaked out.
drp_expect_sheet :: proc(t: ^testing.T, svg: string) {
	testing.expect(t, strings.has_prefix(svg, `<svg xmlns="http://www.w3.org/2000/svg"`), "sheet must open with an SVG root")
	testing.expect(t, strings.has_suffix(svg, "</svg>\n"), "sheet must close the SVG root")
	drp_expect_no_poison(t, svg)
}

// ---------------------------------------------------------------------------
// 1. Four views plus the exact dimension readouts of an asymmetric prism.
// ---------------------------------------------------------------------------

drp_four_views_and_dimensions :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// 60 x 30 x 15 mm: every view projects a distinct pair of extents, so a
	// swapped or duplicated axis shows up as a wrong readout.
	tris := drp_box({0, 0, 0}, {60, 30, 15})
	m := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, m.watertight, "fixture box must be a closed manifold")
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	opts := DEFAULT_DRAWING_OPTIONS
	opts.title = "Parity Prism"
	opts.part_number = "DRP-603015"
	svg := render_engineering_drawing_svg(&m, &b, opts, alloc)
	defer delete(svg, alloc)

	drp_expect_sheet(t, svg)

	// All four third-angle viewports, labelled and present.
	view_labels := [4]string{">FRONT<", ">TOP<", ">RIGHT<", ">ISO<"}
	for label in view_labels {
		testing.expectf(t, strings.contains(svg, label), "view label %s expected", label)
	}
	view_groups := [4]string{`<g id="FRONT">`, `<g id="TOP">`, `<g id="RIGHT">`, `<g id="ISO">`}
	for group_open in view_groups {
		testing.expectf(t, strings.contains(svg, group_open), "view group %s expected", group_open)
	}

	// Dimensions print through `%.1f`, so the mm values are exact readouts.
	// FRONT = 60 x 15, TOP = 60 x 30, RIGHT = 30 x 15, and ISO draws none:
	// each extent therefore appears exactly twice.
	testing.expect_value(t, drp_count(svg, ">60.0<"), 2)
	testing.expect_value(t, drp_count(svg, ">30.0<"), 2)
	testing.expect_value(t, drp_count(svg, ">15.0<"), 2)

	// Title-block sizing row and mesh census.
	testing.expect(t, strings.contains(svg, "60.0 × 30.0 × 15.0 mm"), "W x D x H row expected")
	testing.expect(t, strings.contains(svg, "TRIANGLES: 12"), "triangle census expected")
	testing.expect(t, strings.contains(svg, "WATERTIGHT: YES"), "watertight stamp expected")
	testing.expect(t, strings.contains(svg, "UNITS: MM"), "unit stamp expected")
	testing.expect(t, strings.contains(svg, `stroke-width="0.35"`), "visible outline strokes expected")

	// Every view keeps visible geometry, so no viewport collapsed to nothing.
	dimensioned := [3]string{`<g id="FRONT">`, `<g id="TOP">`, `<g id="RIGHT">`}
	for group_open in dimensioned {
		group := drp_view_group(svg, group_open)
		testing.expectf(t, strings.contains(group, `<line stroke="#111827"`), "view %s must keep visible outlines", group_open)
	}
}

@(test)
test_drawing_four_views_and_dimensions :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	// The helper owns every `defer`, so the leak check above runs on a clean scope.
	drp_four_views_and_dimensions(t, alloc)
}

// ---------------------------------------------------------------------------
// 2. L-stepped block: rear geometry is occluded in the top view.
// ---------------------------------------------------------------------------

drp_hidden_line_occlusion_stepped_block :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// 60 x 30 x 8 base with a 20 x 30 x 12 riser standing on its +Z face. Looking
	// down +Z the riser covers the x=0..20 stretch of the base's top edges, so
	// those runs must come out dashed while the rest stays solid.
	base := drp_box({0, 0, 0}, {60, 30, 8})
	riser := drp_box({0, 0, 8}, {20, 30, 20})
	tris: [24][3][3]f32
	copy(tris[:12], base[:])
	copy(tris[12:], riser[:])
	m := mesh.mesh_from_triangles(tris[:], alloc, false)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	svg := render_engineering_drawing_svg(&m, &b, DEFAULT_DRAWING_OPTIONS, alloc)
	defer delete(svg, alloc)
	drp_expect_sheet(t, svg)

	top := drp_view_group(svg, `<g id="TOP">`)
	testing.expect(t, len(top) > 0, "top view group expected")
	hidden := drp_count(top, `stroke-dasharray="1.2,0.8"`)
	visible := drp_count(top, `<line stroke="#111827"`)
	testing.expectf(t, visible > 0, "top view must keep visible outline runs (got %d)", visible)
	testing.expectf(t, hidden > 0, "top view must dash the occluded base runs (got %d)", hidden)
	// Both line families must be styled differently or the sheet is unreadable.
	testing.expect(t, strings.contains(top, `<line stroke="#6b7280" stroke-width="0.18"`), "hidden runs use the dashed grey style")
	testing.expect(t, strings.contains(top, `<line stroke="#111827" stroke-width="0.35"`), "visible runs use the solid style")

	// Suppressing hidden lines must drop the dashed family and keep the sheet.
	opts := DEFAULT_DRAWING_OPTIONS
	opts.show_hidden = false
	solid_only := render_engineering_drawing_svg(&m, &b, opts, alloc)
	defer delete(solid_only, alloc)
	drp_expect_sheet(t, solid_only)
	testing.expect(t, !strings.contains(solid_only, "stroke-dasharray"), "show_hidden = false must emit no dashed runs")
	testing.expect(t, strings.contains(solid_only, `<line stroke="#111827"`), "show_hidden = false must keep visible runs")
}

@(test)
test_drawing_hidden_line_occlusion_stepped_block :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	drp_hidden_line_occlusion_stepped_block(t, alloc)
}

// ---------------------------------------------------------------------------
// 3. Title-block XML escaping under hostile free-form text.
// ---------------------------------------------------------------------------

drp_xml_escaping_title_block :: proc(t: ^testing.T, alloc: mem.Allocator) {
	tris := drp_box({0, 0, 0}, {40, 20, 10})
	m := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	// Every XML metacharacter plus C0/C1 controls and DEL: the sheet must either
	// escape them or drop them, never emit them raw.
	opts := DEFAULT_DRAWING_OPTIONS
	opts.title = "<script>alert(\"x\") & 'y'</script>\x01\x7f"
	opts.part_number = "A<B>&\"C\"'D"
	svg := render_engineering_drawing_svg(&m, &b, opts, alloc)
	defer delete(svg, alloc)
	drp_expect_sheet(t, svg)

	// Raw markup, raw generic arguments and bare ampersands must be gone.
	testing.expect(t, !strings.contains(svg, "<script"), "raw script open tag must never reach the sheet")
	testing.expect(t, !strings.contains(svg, "</script>"), "raw script close tag must never reach the sheet")
	testing.expect(t, !strings.contains(svg, "A<B>"), "raw angle brackets must never reach the sheet")
	testing.expect(t, !strings.contains(svg, "& "), "bare ampersand must never reach the sheet")

	// The escaped forms must be present instead.
	testing.expect(t, strings.contains(svg, "&lt;script&gt;"), "&lt;script&gt; entity expected")
	testing.expect(t, strings.contains(svg, "&lt;/script&gt;"), "&lt;/script&gt; entity expected")
	testing.expect(t, strings.contains(svg, "&amp; 'y'"), "&amp; entity expected")
	testing.expect(t, strings.contains(svg, "A&lt;B&gt;&amp;\"C\"'D"), "part number must be escaped, quotes kept as text")
	testing.expect(t, strings.contains(svg, "alert(\"x\")"), "text content keeps the (legal) quote characters")

	// Control characters are filtered by the XML 1.0 `Char` guard.
	testing.expect(t, !strings.contains(svg, "\x01"), "C0 control must be filtered")
	testing.expect(t, !strings.contains(svg, "\x7f"), "DEL must be filtered")

	// Both free-form strings land inside the title block, so the sheet still
	// states a title and a part number.
	testing.expect(t, strings.contains(svg, "UNITS: MM"), "title block expected")
}

@(test)
test_drawing_xml_escaping_title_block :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	drp_xml_escaping_title_block(t, alloc)
}

// ---------------------------------------------------------------------------
// 4. Empty mesh and non-finite vertex guards.
// ---------------------------------------------------------------------------

drp_empty_and_nonfinite_mesh_guards :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// No triangles at all: the sheet must stay structurally valid (an empty
	// viewport set plus the title block) instead of dividing by a zero extent.
	empty := mesh.mesh_from_triangles(nil, alloc, false)
	defer mesh.mesh_destroy(&empty)
	testing.expect_value(t, empty.tri_count, 0)
	empty_b := mesh.bvh_build(&empty, alloc)
	defer mesh.bvh_destroy(&empty_b)
	empty_svg := render_engineering_drawing_svg(&empty, &empty_b, DEFAULT_DRAWING_OPTIONS, alloc)
	defer delete(empty_svg, alloc)
	drp_expect_sheet(t, empty_svg)
	testing.expect(t, strings.contains(empty_svg, "TRIANGLES: 0"), "empty mesh census expected")
	testing.expect(t, strings.contains(empty_svg, "WATERTIGHT: NO"), "empty mesh is never watertight")
	testing.expect(t, strings.contains(empty_svg, `<g id="TOP">`), "empty mesh still lays out its viewports")

	// NaN / +Inf vertices: the projected edges must be skipped, the metrics fall
	// back to `n/a`, and nothing non-finite may be printed.
	poison := [2]f32{math.nan_f32(), math.inf_f32(1)}
	for bad in poison {
		tris := drp_box({0, 0, 0}, {10, 10, 10})
		tris[0][0][0] = bad
		geom := mesh.mesh_from_triangles(tris[:], alloc, false)
		geom_b := mesh.bvh_build(&geom, alloc)
		svg := render_engineering_drawing_svg(&geom, &geom_b, DEFAULT_DRAWING_OPTIONS, alloc)
		drp_expect_sheet(t, svg)
		testing.expectf(t, strings.contains(svg, "</svg>"), "poisoned mesh %v must still close the sheet", bad)
		delete(svg, alloc)
		mesh.bvh_destroy(&geom_b)
		mesh.mesh_destroy(&geom)
	}

	// An inverse-signed bounding box (max < min) is rejected the same way.
	inverted_tris := drp_box({0, 0, 0}, {10, 10, 10})
	inverted := mesh.mesh_from_triangles(inverted_tris[:], alloc, false)
	defer mesh.mesh_destroy(&inverted)
	inverted.bounds_max = [3]f32{-1, -1, -1}
	inverted_b := mesh.bvh_build(&inverted, alloc)
	defer mesh.bvh_destroy(&inverted_b)
	inverted_svg := render_engineering_drawing_svg(&inverted, &inverted_b, DEFAULT_DRAWING_OPTIONS, alloc)
	defer delete(inverted_svg, alloc)
	drp_expect_sheet(t, inverted_svg)
	testing.expect(t, strings.contains(inverted_svg, "INVALID GEOMETRY"), "inverted bounds must be reported, not drawn")
}

@(test)
test_drawing_empty_and_nonfinite_mesh_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	drp_empty_and_nonfinite_mesh_guards(t, alloc)
}
