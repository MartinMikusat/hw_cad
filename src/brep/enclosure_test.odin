package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

@(private = "file")
enc_round_rect_area :: proc(w, d, r: f64) -> f64 {
	return w * d - 4.0 * r * r * (1.0 - math.PI * 0.25)
}

@(test)
test_enclosure_plain_box_shell :: proc(t: ^testing.T) {
	spec := Enclosure_Spec{
		outer_w_mm = 80,
		outer_d_mm = 60,
		outer_h_mm = 25,
		wall_mm    = 2.5,
		floor_mm   = 3.0,
	}
	m, msg, ok := make_enclosure_base_mesh(spec)
	testing.expect(t, ok, msg)
	if !ok { return }
	defer mesh.mesh_destroy(&m)
	testing.expect(t, m.watertight, "plain enclosure must be watertight")
	want := 80.0 * 60.0 * 3.0 + (80.0 * 60.0 - 75.0 * 55.0) * 22.0
	testing.expectf(t, math.abs(m.volume_mm3 / want - 1.0) < 0.005, "vol %.2f vs %.2f", m.volume_mm3, want)
	testing.expectf(t, math.abs(f64(m.bounds_min[0]) + 40.0) < 1e-3, "min x %.3f", m.bounds_min[0])
	testing.expectf(t, math.abs(f64(m.bounds_max[0]) - 40.0) < 1e-3, "max x %.3f", m.bounds_max[0])
	testing.expectf(t, math.abs(f64(m.bounds_min[2])) < 1e-3, "min z %.3f", m.bounds_min[2])
	testing.expectf(t, math.abs(f64(m.bounds_max[2]) - 25.0) < 1e-3, "max z %.3f", m.bounds_max[2])
}

@(test)
test_enclosure_rounded_with_standoffs :: proc(t: ^testing.T) {
	spec := Enclosure_Spec{
		outer_w_mm         = 90,
		outer_d_mm         = 65,
		outer_h_mm         = 30,
		wall_mm            = 2.5,
		floor_mm           = 3.0,
		corner_r_mm        = 4.0,
		standoff_r_mm      = 3.5,
		standoff_h_mm      = 12.0,
		standoff_bore_r_mm = 1.35,
		standoff_inset_mm  = 5.0,
		segs               = 32,
	}
	m, msg, ok := make_enclosure_base_mesh(spec)
	testing.expect(t, ok, msg)
	if !ok { return }
	defer mesh.mesh_destroy(&m)
	testing.expect(t, m.watertight, "rounded enclosure with standoffs must be watertight")
	floor_area := enc_round_rect_area(90, 65, 4.0)
	inner_area := enc_round_rect_area(85, 60, 1.5)
	so_vol := 4.0 * math.PI * (3.5 * 3.5 - 1.35 * 1.35) * 12.0
	want := floor_area * 3.0 + (floor_area - inner_area) * 27.0 + so_vol
	testing.expectf(t, math.abs(m.volume_mm3 / want - 1.0) < 0.015, "vol %.2f vs %.2f", m.volume_mm3, want)
}

@(test)
test_enclosure_validation_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	bad_wall := Enclosure_Spec{outer_w_mm = 10, outer_d_mm = 10, outer_h_mm = 10, wall_mm = 5, floor_mm = 2}
	_, _, ok1 := make_enclosure_base_mesh(bad_wall, alloc)
	testing.expect(t, !ok1)

	bad_floor := Enclosure_Spec{outer_w_mm = 20, outer_d_mm = 20, outer_h_mm = 5, wall_mm = 2, floor_mm = 5}
	_, _, ok2 := make_enclosure_base_mesh(bad_floor, alloc)
	testing.expect(t, !ok2)

	bad_bore := Enclosure_Spec{outer_w_mm = 40, outer_d_mm = 40, outer_h_mm = 20, wall_mm = 2, floor_mm = 2, standoff_r_mm = 3, standoff_h_mm = 8, standoff_bore_r_mm = 3, standoff_inset_mm = 5}
	_, _, ok3 := make_enclosure_base_mesh(bad_bore, alloc)
	testing.expect(t, !ok3)

	bad_nan := Enclosure_Spec{outer_w_mm = math.nan_f64(), outer_d_mm = 40, outer_h_mm = 20, wall_mm = 2, floor_mm = 2}
	_, _, ok4 := make_enclosure_base_mesh(bad_nan, alloc)
	testing.expect(t, !ok4)

	good := Enclosure_Spec{outer_w_mm = 50, outer_d_mm = 40, outer_h_mm = 18, wall_mm = 2, floor_mm = 2, corner_r_mm = 3, standoff_r_mm = 3, standoff_h_mm = 6, standoff_bore_r_mm = 1.2, standoff_inset_mm = 5}
	m, msg, ok5 := make_enclosure_base_mesh(good, alloc)
	testing.expect(t, ok5, msg)
	if ok5 { mesh.mesh_destroy(&m) }

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
