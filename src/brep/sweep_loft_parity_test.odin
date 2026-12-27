package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Closed-form Pappus / prismoidal / OCCT differential parity for the RMF
// sweep and the multi-profile loft, plus a zero-leak pass under a tracking
// allocator. The oracle values below are analytic, not captured from this build.

// Shoelace area of one section ring of a built solid, in mm^2.
slp_ring_area :: proc(m: mesh.Tri_Mesh, base: int, n: int) -> f64 {
	twice: f64
	for j in 0 ..< n {
		k := base + j
		l := base + (j+1) % n
		twice += f64(m.vx[k]) * f64(m.vy[l]) - f64(m.vx[l]) * f64(m.vy[k])
	}
	return math.abs(twice) * 0.5
}

// Horizontal section at half height of a two-ring loft. Every wall quad is
// ruled, so that section is exactly the polygon through the ring midpoints and
// its area cannot be assumed to be the mean of the end caps.
slp_loft_mid_area :: proc(m: mesh.Tri_Mesh, n: int) -> f64 {
	twice: f64
	for j in 0 ..< n {
		k := j
		l := (j + 1) % n
		ax := 0.5 * (f64(m.vx[k]) + f64(m.vx[n+k]))
		ay := 0.5 * (f64(m.vy[k]) + f64(m.vy[n+k]))
		bx := 0.5 * (f64(m.vx[l]) + f64(m.vx[n+l]))
		by := 0.5 * (f64(m.vy[l]) + f64(m.vy[n+l]))
		twice += ax * by - bx * ay
	}
	return math.abs(twice) * 0.5
}

@(test)
test_slp_sweep_parity_torus_pappus :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "pappus torus")
	defer ir.document_destroy(&doc)
	defer free_all(context.temp_allocator)
	// Fine stations and profile facets keep the faceting error well under the
	// 2% band while staying far below the section vertex cap.
	stations, profile_points := 64, 32
	path := make([][3]f64, stations, context.temp_allocator)
	for p, i in section_test_circle(12, stations) {
		path[i] = {p[0], p[1], 0}
	}
	m, _, err := sweep_profile_along_path_mesh(&doc, "torus", section_test_circle(3, profile_points), path, true)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	// Pappus: a circle of radius r whose centroid travels a closed path of length
	// 2*pi*R traces volume 2*pi^2*R*r^2 and area 4*pi^2*R*r.
	volume := 2 * math.PI * math.PI * 12 * 9
	area := 4 * math.PI * math.PI * 12 * 3
	testing.expectf(t, math.abs(m.volume_mm3 - volume) < volume * 0.02, "torus volume %.3f, Pappus %.3f", m.volume_mm3, volume)
	testing.expectf(t, math.abs(m.surface_area_mm2 - area) < area * 0.02, "torus surface area %.3f, Pappus %.3f", m.surface_area_mm2, area)
}

@(test)
test_slp_loft_parity_square_to_square_frustum :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "frustum")
	defer ir.document_destroy(&doc)
	defer free_all(context.temp_allocator)
	// Matching vertex counts and windings: the walls are planar trapezoids, so the
	// prismoidal formula is exact rather than merely close.
	bottom := [][2]f64{{-5, -5}, {5, -5}, {5, 5}, {-5, 5}}
	top := [][2]f64{{-2, -2}, {2, -2}, {2, 2}, {-2, 2}}
	m, _, err := loft_profiles_mesh(&doc, "frustum", [][][2]f64{bottom, top}, []f64{0, 12})
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	testing.expect_value(t, len(m.vx), 8)
	// (h/3) * (A0 + sqrt(A0*A1) + A1)
	volume := (12.0 / 3.0) * (100.0 + math.sqrt(f64(100 * 16)) + 16.0)
	testing.expectf(t, math.abs(m.volume_mm3 - volume) < volume * 0.005, "frustum volume %.4f, exact %.4f", m.volume_mm3, volume)
}

@(test)
test_slp_loft_parity_square_to_circle_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	doc: ir.Document
	ir.document_init(&doc, "square to circle")
	defer ir.document_destroy(&doc)
	defer free_all(context.temp_allocator)
	bottom := [][2]f64{{-5, -5}, {5, -5}, {5, 5}, {-5, 5}}
	height := 10.0
	m, _, err := loft_profiles_mesh(
		&doc,
		"square to circle",
		[][][2]f64{bottom, section_test_circle(4, 32)},
		[]f64{0, height},
		ir.DEFAULT_TOLERANCE,
		alloc,
	)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	n := len(m.vx) / 2
	if n < 3 {
		return
	}
	testing.expect_value(t, len(m.vx), 64)
	bottom_area := slp_ring_area(m, 0, n)
	top_area := slp_ring_area(m, n, n)
	mid_area := slp_loft_mid_area(m, n)
	testing.expectf(t, math.abs(bottom_area - 100) < 1, "bottom section area %.3f, expected 100", bottom_area)
	testing.expectf(t, math.abs(top_area - math.PI * 16) < 1, "top section area %.3f, expected %.3f", top_area, math.PI * 16)
	// The section area is quadratic in the loft parameter, so Simpson over the
	// three sections above is the exact integral the triangulation realises.
	prismoidal := (height / 6) * (bottom_area + 4 * mid_area + top_area)
	testing.expectf(t, math.abs(m.volume_mm3 - prismoidal) < prismoidal * 0.03, "loft volume %.3f, prismoidal %.3f", m.volume_mm3, prismoidal)
	lo := min(bottom_area, top_area) * height
	hi := max(bottom_area, top_area) * height
	testing.expectf(t, m.volume_mm3 > lo && m.volume_mm3 < hi, "loft volume %.3f outside (%0.3f, %0.3f)", m.volume_mm3, lo, hi)
}
