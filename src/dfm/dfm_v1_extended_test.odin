package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Extended unit tests for additive DFM v1 geometry metrics — molding aspect ratio,
//       printing first-layer contact area, CNC depth-to-width, and the empty-mesh guard.
// Wiring: Local `dve_` box builders -> mesh.mesh_from_triangles -> mesh.bvh_build ->
//         check_v1_metrics under mem.Tracking_Allocator; every `@(test)` proc owns a single
//         defer that reports leaks before destroying the tracker.

@(private = "file")
dve_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Reports leaks and bad frees; runs inside the test's first `defer` before the tracking
// allocator is destroyed so the counters and recorded locations are still valid.
@(private = "file")
dve_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(track.allocation_map) == 0, "leaked %d allocations", len(track.allocation_map))
	testing.expectf(t, len(track.bad_free_array) == 0, "saw %d bad frees", len(track.bad_free_array))
	for e in track.bad_free_array {
		testing.expectf(t, false, "bad free at %s:%d (memory %p)",
			e.location.file_path, e.location.line, e.memory)
	}
}

// Appends the 12 outward-CCW triangles of an axis-aligned box spanning lo..hi.
@(private = "file")
dve_append_box :: proc(out: ^[dynamic][3][3]f32, lo, hi: [3]f32) {
	p000 := [3]f32{lo[0], lo[1], lo[2]}
	p100 := [3]f32{hi[0], lo[1], lo[2]}
	p110 := [3]f32{hi[0], hi[1], lo[2]}
	p010 := [3]f32{lo[0], hi[1], lo[2]}
	p001 := [3]f32{lo[0], lo[1], hi[2]}
	p101 := [3]f32{hi[0], lo[1], hi[2]}
	p111 := [3]f32{hi[0], hi[1], hi[2]}
	p011 := [3]f32{lo[0], hi[1], hi[2]}
	append(out,
		[3][3]f32{p000, p010, p110}, [3][3]f32{p000, p110, p100}, // bottom -Z
		[3][3]f32{p001, p101, p111}, [3][3]f32{p001, p111, p011}, // top +Z
		[3][3]f32{p000, p100, p101}, [3][3]f32{p000, p101, p001}, // front -Y
		[3][3]f32{p110, p010, p011}, [3][3]f32{p110, p011, p111}, // back +Y
		[3][3]f32{p010, p000, p001}, [3][3]f32{p010, p001, p011}, // left -X
		[3][3]f32{p100, p110, p111}, [3][3]f32{p100, p111, p101}, // right +X
	)
}

// Runs `check_v1_metrics` on a triangle soup. The mesh and BVH are released before returning;
// the returned Report still owns its finding messages in `alloc` (free with destroy_v1_report).
@(private = "file")
dve_soup_v1 :: proc(tris: [][3][3]f32, process: Process, alloc: mem.Allocator) -> (report: Report, metrics: V1_Metrics) {
	m := mesh.mesh_from_triangles(tris, alloc, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)
	return check_v1_metrics(&m, &b, process, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
}

// Convenience wrapper for a single box spanning lo..hi.
@(private = "file")
dve_box_v1 :: proc(lo, hi: [3]f32, process: Process, alloc: mem.Allocator) -> (report: Report, metrics: V1_Metrics) {
	tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(tris)
	dve_append_box(&tris, lo, hi)
	return dve_soup_v1(tris[:], process, alloc)
}

// 1. Molding aspect ratio: a squat 40 x 40 x 10 box reads 4.0, a skinny 5 x 5 x 60 rod reads
// 12.0 > 8.0 and must warn with `molding.aspect_ratio`.
@(test)
test_dve_molding_aspect_ratio :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dve_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	squat_rep, squat := dve_box_v1({0, 0, 0}, {40, 40, 10}, .Molding, alloc)
	defer destroy_v1_report(&squat_rep)
	testing.expectf(t, math.abs(squat.bbox_aspect_ratio - 4.0) <= 1e-4,
		"squat box aspect ratio got %.6f, want 4.0", squat.bbox_aspect_ratio)
	for f in squat_rep.findings {
		testing.expectf(t, f.code != "molding.aspect_ratio", "squat box must not trip molding aspect warning")
	}

	rod_rep, rod := dve_box_v1({0, 0, 0}, {5, 5, 60}, .Molding, alloc)
	defer destroy_v1_report(&rod_rep)
	testing.expectf(t, math.abs(rod.bbox_aspect_ratio - 12.0) <= 1e-4,
		"skinny rod aspect ratio got %.6f, want 12.0", rod.bbox_aspect_ratio)
	testing.expect(t, rod.bbox_aspect_ratio > DEFAULT_V1_CONFIG.molding_max_aspect_ratio,
		"rod aspect ratio must exceed the 8.0 molding limit")
	found := false
	for f in rod_rep.findings {
		if f.code == "molding.aspect_ratio" {
			found = true
			testing.expectf(t, math.abs(f.measured - 12.0) <= 1e-4,
				"aspect finding measured got %.6f, want 12.0", f.measured)
		}
	}
	testing.expect(t, found, "molding report must flag the 12.0 aspect ratio")
}

// 2. Printing first-layer contact area. The 25 x 10 x 8 box on z = 0 has a 250 mm^2 bed face.
// An elevated 25 x 10 x 8 slab at z = 5 sits above the bed plane (which is bounds_min.z of the
// mesh), so only the 1 x 1 pedestal under it contributes contact; the slab underside must be
// treated as an overhang, not as first-layer contact.
@(test)
test_dve_printing_first_layer_contact_area :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dve_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	landed_rep, landed := dve_box_v1({0, 0, 0}, {25, 10, 8}, .Printing, alloc)
	defer destroy_v1_report(&landed_rep)
	testing.expectf(t, math.abs(landed.bed_contact_area_mm2 - 250.0) <= 1e-2,
		"box on bed contact area got %.4f, want 250.0", landed.bed_contact_area_mm2)
	testing.expect(t, landed.bed_contact_area_mm2 >= DEFAULT_V1_CONFIG.printing_min_bed_area_mm2,
		"250 mm^2 bed contact must pass the printing bed-area minimum")

	tris := make([dynamic][3][3]f32, 0, 24, alloc)
	defer delete(tris)
	dve_append_box(&tris, {0, 0, 0}, {1, 1, 5})       // pedestal anchoring the mesh at z = 0
	dve_append_box(&tris, {0, 0, 5}, {25, 10, 13})    // floating slab, underside at z = 5
	elev_rep, elev := dve_soup_v1(tris[:], .Printing, alloc)
	defer destroy_v1_report(&elev_rep)
	testing.expectf(t, elev.bed_contact_area_mm2 > 0.5 && elev.bed_contact_area_mm2 < 2.0,
		"elevated slab must not add bed contact; got %.4f, want ~1.0 pedestal only", elev.bed_contact_area_mm2)
	testing.expect(t, math.abs(elev.bed_contact_area_mm2 - 250.0) > 100.0,
		"elevated 250 mm^2 underside must not be counted as first-layer contact")
	has_bed_warning := false
	for f in elev_rep.findings {
		if f.code == "printing.bed_contact" {
			has_bed_warning = true
		}
	}
	testing.expect(t, has_bed_warning, "tiny pedestal contact must warn on printing.bed_contact")
}

// 3. CNC depth-to-width: a tall 10 x 10 x 50 prism has z / min XY = 5.0 > 4.0 and must warn
// with `cnc.depth_to_width`; a flat 40 x 30 x 8 plate reads 8 / 30 = 0.267 and must not warn.
@(test)
test_dve_cnc_depth_to_width_ratio :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dve_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	tall_rep, tall := dve_box_v1({0, 0, 0}, {10, 10, 50}, .CNC, alloc)
	defer destroy_v1_report(&tall_rep)
	testing.expect(t, dve_finite(tall.bbox_aspect_ratio) && tall.bbox_aspect_ratio > 0,
		"tall prism aspect ratio must be finite and positive")
	tall_ratio := 50.0 / 10.0
	testing.expect(t, tall_ratio > DEFAULT_V1_CONFIG.cnc_max_depth_to_width,
		"test fixture depth/width 5.0 must exceed the 4.0 CNC limit")
	tall_found := false
	for f in tall_rep.findings {
		if f.code == "cnc.depth_to_width" {
			tall_found = true
			testing.expectf(t, math.abs(f.measured - tall_ratio) <= 1e-4,
				"tall prism depth/width finding got %.6f, want 5.0", f.measured)
			testing.expectf(t, math.abs(f.limit - DEFAULT_V1_CONFIG.cnc_max_depth_to_width) <= 1e-6,
				"depth/width finding limit got %.6f, want 4.0", f.limit)
		}
	}
	testing.expect(t, tall_found, "tall prism must warn on cnc.depth_to_width")

	flat_rep, flat := dve_box_v1({0, 0, 0}, {40, 30, 8}, .CNC, alloc)
	defer destroy_v1_report(&flat_rep)
	testing.expect(t, dve_finite(flat.bbox_aspect_ratio) && flat.bbox_aspect_ratio > 0,
		"flat plate aspect ratio must be finite and positive")
	flat_ratio := 8.0 / 30.0
	testing.expectf(t, math.abs(flat_ratio - 0.2666666667) <= 1e-4,
		"flat plate depth/width fixture expected 0.267, got %.6f", flat_ratio)
	for f in flat_rep.findings {
		testing.expectf(t, f.code != "cnc.depth_to_width",
			"flat plate depth/width %.3f is below the 4.0 CNC limit and must not warn", flat_ratio)
	}
}

// 4. Empty mesh: zero triangles must not crash any process scan and must return only finite,
// non-negative metrics with zero leaked allocations.
@(test)
test_dve_empty_mesh_safe :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dve_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	tris := make([dynamic][3][3]f32, 0, 0, alloc)
	defer delete(tris)
	empty := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&empty)
	testing.expect_value(t, empty.tri_count, 0)
	b := mesh.bvh_build(&empty, alloc)
	defer mesh.bvh_destroy(&b)

	processes := [4]Process{.CNC, .Sheet, .Molding, .Printing}
	for p in processes {
		rep, m := check_v1_metrics(&empty, &b, p, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
		testing.expect_value(t, rep.tri_count, 0)
		testing.expect_value(t, m.sharp_concave_edges, 0)
		testing.expect_value(t, m.bend_edge_count, 0)
		testing.expectf(t, dve_finite(m.sheet_nominal_thickness_mm), "%v: nominal thickness not finite", p)
		testing.expectf(t, dve_finite(m.sheet_planar_area_ratio), "%v: planar area ratio not finite", p)
		testing.expectf(t, dve_finite(m.bed_contact_area_mm2), "%v: bed contact area not finite", p)
		testing.expectf(t, dve_finite(m.overhang_area_ratio), "%v: overhang area ratio not finite", p)
		testing.expectf(t, dve_finite(m.bbox_aspect_ratio), "%v: bbox aspect ratio not finite", p)
		testing.expectf(t, m.sheet_nominal_thickness_mm >= 0, "%v: nominal thickness negative", p)
		testing.expectf(t, m.sheet_planar_area_ratio >= 0, "%v: planar area ratio negative", p)
		testing.expectf(t, m.bed_contact_area_mm2 >= 0, "%v: bed contact area negative", p)
		testing.expectf(t, m.overhang_area_ratio >= 0, "%v: overhang area ratio negative", p)
		testing.expectf(t, m.bbox_aspect_ratio >= 0, "%v: bbox aspect ratio negative", p)
		destroy_v1_report(&rep)
	}
}
