package mesh

import "core:math"
import "core:mem"
import "core:testing"

@(private = "file")
mt_test_sphere :: proc(p: [3]f64, user: rawptr) -> f64 {
	if user != nil {
		calls := (^int)(user)
		calls^ += 1
	}
	return sdf_sphere(p, {}, 10)
}

@(test)
test_mt_sphere_watertight_and_volume :: proc(t: ^testing.T) {
	calls := 0
	m, ok := marching_tet_isosurface(mt_test_sphere, &calls, {-12, -12, -12}, {12, 12, 12}, 24, 24, 24)
	defer mesh_destroy(&m)
	testing.expect(t, ok && m.watertight)
	testing.expect_value(t, calls, 25 * 25 * 25)
	expected := 4.0 * math.PI * 1000.0 / 3.0
	testing.expect(t, m.volume_mm3 > 0 && abs(m.volume_mm3 - expected) < 0.04 * expected)
	for i in 0 ..< m.tri_count {
		testing.expect(t, m.nx[i] * m.cx[i] + m.ny[i] * m.cy[i] + m.nz[i] * m.cz[i] > 0)
	}
}

@(test)
test_mt_smooth_union_blends :: proc(t: ^testing.T) {
	blend :: proc(p: [3]f64, user: rawptr) -> f64 {
		a := sdf_sphere(p, {-3, 0, 0}, 5.25)
		b := sdf_sphere(p, {3, 0, 0}, 5.25)
		return sdf_smooth_union(a, b, 2)
	}
	m, ok := marching_tet_isosurface(blend, nil, {-10, -7, -7}, {10, 7, 7}, 20, 14, 14)
	defer mesh_destroy(&m)
	testing.expect(t, ok && m.watertight)
	testing.expect(t, m.volume_mm3 > 4.0 * math.PI * 5.25 * 5.25 * 5.25 / 3.0)
	testing.expect_value(t, sdf_smooth_union(1, 1, 2), 0.5)
}

@(test)
test_mt_gyroid_lattice_clip :: proc(t: ^testing.T) {
	lattice :: proc(p: [3]f64, user: rawptr) -> f64 {
		return max(sdf_gyroid_shell(p, 6, 0.45), sdf_box(p, {}, {5.25, 5.25, 5.25}))
	}
	m, ok := marching_tet_isosurface(lattice, nil, {-6, -6, -6}, {6, 6, 6}, 24, 24, 24)
	defer mesh_destroy(&m)
	testing.expect(t, ok && m.tri_count > 0)
	testing.expect(t, m.surface_area_mm2 > 0 && !math.is_inf(m.surface_area_mm2))
	for i in 0 ..< len(m.vx) {
		testing.expect(t, abs(m.vx[i]) <= 5.25 && abs(m.vy[i]) <= 5.25 && abs(m.vz[i]) <= 5.25)
	}
}

@(test)
test_mt_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	lo, hi := [3]f64{-12, -12, -12}, [3]f64{12, 12, 12}
	_, nil_ok := marching_tet_isosurface(nil, nil, lo, hi, 4, 4, 4, allocator = alloc)
	_, zero_ok := marching_tet_isosurface(mt_test_sphere, nil, lo, hi, 4, 0, 4, allocator = alloc)
	_, inverted_ok := marching_tet_isosurface(mt_test_sphere, nil, hi, lo, 4, 4, 4, allocator = alloc)
	_, large_ok := marching_tet_isosurface(mt_test_sphere, nil, lo, hi, 125, 125, 125, allocator = alloc)
	testing.expect(t, !nil_ok && !zero_ok && !inverted_ok && !large_ok)
	{
		m, ok := marching_tet_isosurface(mt_test_sphere, nil, lo, hi, 8, 8, 8, -1.5, alloc)
		defer mesh_destroy(&m)
		testing.expect(t, ok && m.watertight)
		testing.expect_value(t, m.bounds_max[0], 8.5)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
