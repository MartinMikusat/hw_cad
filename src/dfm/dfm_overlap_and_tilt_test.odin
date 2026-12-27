package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Focused DFM threshold/boundary regression tests for overhang angle cutoffs, rotated-part
//       thickness invariance, and zero min-wall threshold handling.
// Wiring: Local dot_ fixture builders -> mesh.mesh_from_triangles -> mesh.bvh_build -> check under
//         mem.Tracking_Allocator; every @(test) owns the tracker and checks leaks before destroy.

@(private = "file")
dot_check_leaks :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator) {
	for ptr, info in tr.allocation_map {
		testing.expectf(t, false, "dot: leaked %d bytes at %v (allocated at %s:%d)",
			info.size, ptr, info.location.file_path, info.location.line)
	}
	testing.expectf(t, len(tr.allocation_map) == 0, "dot: leaked %d allocations", len(tr.allocation_map))
	for e in tr.bad_free_array {
		testing.expectf(t, false, "dot: bad free at %s:%d (memory %p)",
			e.location.file_path, e.location.line, e.memory)
	}
	testing.expectf(t, len(tr.bad_free_array) == 0, "dot: saw %d bad frees", len(tr.bad_free_array))
}

@(private = "file")
dot_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

@(private = "file")
dot_append_box :: proc(tris: ^[dynamic][3][3]f32, lo, hi: [3]f32) {
	c := [8][3]f32{
		{lo[0], lo[1], lo[2]},
		{hi[0], lo[1], lo[2]},
		{hi[0], hi[1], lo[2]},
		{lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]},
		{hi[0], lo[1], hi[2]},
		{hi[0], hi[1], hi[2]},
		{lo[0], hi[1], hi[2]},
	}
	f := [36]int{
		0, 3, 2, 0, 2, 1, // -Z
		4, 5, 6, 4, 6, 7, // +Z
		0, 1, 5, 0, 5, 4, // -Y
		3, 7, 6, 3, 6, 2, // +Y
		0, 4, 7, 0, 7, 3, // -X
		1, 2, 6, 1, 6, 5, // +X
	}
	for i in 0 ..< 12 {
		append(tris, [3][3]f32{c[f[i * 3]], c[f[i * 3 + 1]], c[f[i * 3 + 2]]})
	}
}

// Closed wedge prism extruded along Y. Its underside runs from (0, 0) to (width, drop), where
// drop = width / tan(angle_deg) so the underside face normal has nz = -sin(angle_deg).
@(private = "file")
dot_append_wedge :: proc(tris: ^[dynamic][3][3]f32, angle_deg, width, height, y0, y1: f32) {
	angle := f64(angle_deg) * math.PI / 180.0
	drop := width / f32(math.tan(angle))
	prof := [4][2]f32{
		{0, 0},
		{width, drop},
		{width, height},
		{0, height},
	}
	for i in 0 ..< len(prof) {
		p := prof[i]
		q := prof[(i + 1) % len(prof)]
		p0 := [3]f32{p[0], y0, p[1]}
		p1 := [3]f32{p[0], y1, p[1]}
		q1 := [3]f32{q[0], y1, q[1]}
		q0 := [3]f32{q[0], y0, q[1]}
		append(tris, [3][3]f32{p0, p1, q1}, [3][3]f32{p0, q1, q0})
	}
	a0 := [3]f32{prof[0][0], y0, prof[0][1]}
	b0 := [3]f32{prof[1][0], y0, prof[1][1]}
	c0 := [3]f32{prof[2][0], y0, prof[2][1]}
	d0 := [3]f32{prof[3][0], y0, prof[3][1]}
	append(tris, [3][3]f32{a0, b0, c0}, [3][3]f32{a0, c0, d0})
	a1 := [3]f32{prof[0][0], y1, prof[0][1]}
	b1 := [3]f32{prof[1][0], y1, prof[1][1]}
	c1 := [3]f32{prof[2][0], y1, prof[2][1]}
	d1 := [3]f32{prof[3][0], y1, prof[3][1]}
	append(tris, [3][3]f32{a1, c1, b1}, [3][3]f32{a1, d1, c1})
}

@(private = "file")
dot_rotate_z :: proc(tris: [][3][3]f32, angle_deg: f64) {
	angle := angle_deg * math.PI / 180.0
	ca := f32(math.cos(angle))
	sa := f32(math.sin(angle))
	for ti in 0 ..< len(tris) {
		for k in 0 ..< 3 {
			p := tris[ti][k]
			x, y := p[0], p[1]
			tris[ti][k] = [3]f32{
				x * ca - y * sa,
				x * sa + y * ca,
				p[2],
			}
		}
	}
}

@(private = "file")
dot_run_overhang :: proc(t: ^testing.T, alloc: mem.Allocator, angle_deg: f32, want_overhang: bool) {
	tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(tris)
	dot_append_wedge(&tris, angle_deg, 20.0, 60.0, 0.0, 20.0)

	m := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	cfg := DEFAULT_CONFIG
	cfg.overhang_max_deg = 45.0
	r := check(&m, &b, .Printing, cfg, alloc)
	defer report_destroy(&r)

	if want_overhang {
		testing.expectf(t, r.overhang_tris > 0,
			"dot: %.0f deg wedge must report overhang triangles above 45 deg limit (got %d)",
			angle_deg, r.overhang_tris)
		testing.expectf(t, r.overhang_area_mm2 > 0,
			"dot: %.0f deg wedge overhang area must be positive (got %v)",
			angle_deg, r.overhang_area_mm2)
	} else {
		testing.expectf(t, r.overhang_tris == 0,
			"dot: %.0f deg wedge must report zero overhang triangles at 45 deg limit (got %d)",
			angle_deg, r.overhang_tris)
		testing.expectf(t, r.overhang_area_mm2 == 0,
			"dot: %.0f deg wedge overhang area must be zero (got %v)",
			angle_deg, r.overhang_area_mm2)
	}
}

@(test)
test_dot_overhang_angle_threshold_boundary :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dot_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	dot_run_overhang(t, alloc, 35.0, false)
	dot_run_overhang(t, alloc, 55.0, true)
}

@(private = "file")
dot_run_rotated_cube :: proc(t: ^testing.T, alloc: mem.Allocator) {
	tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(tris)
	dot_append_box(&tris, [3]f32{0, 0, 0}, [3]f32{20, 20, 20})
	dot_rotate_z(tris[:], 37.0)

	m := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	r := check(&m, &b, .Printing, DEFAULT_CONFIG, alloc)
	defer report_destroy(&r)

	testing.expectf(t, math.abs(f64(r.thickness_min_mm) - 20.0) <= 0.5,
		"dot: rotated 20 mm cube min thickness must stay ~20.0 mm (got %v)", r.thickness_min_mm)
	testing.expectf(t, r.overhang_tris == 0,
		"dot: rotated cube above Z=0 must report zero overhang triangles (got %d)", r.overhang_tris)
	testing.expectf(t, r.thickness_samples > 0,
		"dot: rotated cube must produce thickness samples")
}

@(test)
test_dot_rotated_cube_thickness_invariance :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dot_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	dot_run_rotated_cube(t, alloc)
}

@(private = "file")
dot_run_zero_min_wall :: proc(t: ^testing.T, alloc: mem.Allocator) {
	tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(tris)
	dot_append_box(&tris, [3]f32{0, 0, 0}, [3]f32{0.5, 20, 15})

	m := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	cfg := DEFAULT_CONFIG
	cfg.min_wall_mm = 0.0
	r := check(&m, &b, .Printing, cfg, alloc)
	defer report_destroy(&r)

	// dfm_cfg_positive treats 0.0 as unset and falls back to DEFAULT_CONFIG.min_wall_mm (0.8 mm).
	testing.expectf(t, r.thin_wall_hits > 0,
		"dot: zero min_wall_mm falls back to default 0.8 mm and flags the 0.5 mm rib (got %d)", r.thin_wall_hits)
	cfg_low := DEFAULT_CONFIG
	cfg_low.min_wall_mm = 0.1
	r_low := check(&m, &b, .Printing, cfg_low, alloc)
	defer report_destroy(&r_low)
	testing.expectf(t, r_low.thin_wall_hits == 0,
		"dot: min_wall_mm=0.1 must report zero thin-wall hits on a 0.5 mm rib (got %d)", r_low.thin_wall_hits)
	testing.expectf(t, r.thickness_samples > 0,
		"dot: 0.5 mm rib must produce thickness samples")
	testing.expectf(t, dot_finite(f64(r.thickness_min_mm)) && r.thickness_min_mm >= 0,
		"dot: thickness_min_mm must stay finite non-negative (got %v)", r.thickness_min_mm)
	testing.expectf(t, dot_finite(f64(r.thickness_med_mm)),
		"dot: thickness_med_mm must stay finite (got %v)", r.thickness_med_mm)
	testing.expectf(t, dot_finite(f64(r.thickness_p95_mm)),
		"dot: thickness_p95_mm must stay finite (got %v)", r.thickness_p95_mm)
	testing.expectf(t, dot_finite(f64(r.thickness_max_mm)),
		"dot: thickness_max_mm must stay finite (got %v)", r.thickness_max_mm)
	for f in r.findings {
		testing.expectf(t, dot_finite(f.measured) && dot_finite(f.limit),
			"dot: finding %s carries non-finite measured/limit (%v/%v)", f.code, f.measured, f.limit)
	}
}

@(test)
test_dot_zero_min_wall_threshold :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dot_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	dot_run_zero_min_wall(t, alloc)
}
