package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Verify the parametric mounting-plate generators: real-world NEMA 17
//       geometry, grid-pattern volume/watertightness, and rejection plus
//       allocator ownership for the invalid inputs.
// Wiring: Exercises pattern_holes.odin against bare mesh.Tri_Mesh plumbing.

// The real-world target: a NEMA 17 stepper face plate. Four M3 clearance holes
// on the 31 mm square bolt circle (radius 15.5 * sqrt(2), first hole at 45 deg)
// plus the 22.2 mm pilot boss bore, filleted at 2 mm.
pattern_holes_nema17_spec :: proc() -> Bolt_Circle_Plate_Spec {
	return Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 2.0,
		bolt_circle_r_mm = 15.5 * math.sqrt(2.0),
		hole_count       = 4,
		hole_r_mm        = 1.65,
		center_bore_r_mm = 11.1,
		start_angle_rad  = math.PI * 0.25,
		segs             = 48,
	}
}

pattern_holes_grid32_spec :: proc() -> Grid_Plate_Spec {
	return Grid_Plate_Spec{
		outer_w_mm   = 100.0,
		outer_h_mm   = 60.0,
		thickness_mm = 6.0,
		corner_r_mm  = 0.0,
		cols         = 3,
		rows         = 2,
		pitch_x_mm   = 25.0,
		pitch_y_mm   = 20.0,
		hole_r_mm    = 4.0,
		segs         = 24,
	}
}

pattern_holes_expect_volume :: proc(t: ^testing.T, got, want: f64, label: string) {
	testing.expectf(t, want > 0, "%s analytic volume must be positive", label)
	rel := math.abs(got - want) / want
	testing.expectf(
		t,
		rel < 0.015,
		"%s volume %.4f mm^3 must match the analytic %.4f mm^3 within 1.5%% (off %.4f%%)",
		label,
		got,
		want,
		rel * 100.0,
	)
}

pattern_holes_expect_bounds :: proc(t: ^testing.T, got, want: [3]f32, label: string) {
	for v, i in got {
		testing.expectf(
			t,
			math.abs(f64(v) - f64(want[i])) < 1e-3,
			"%s[%d] must be %.4f mm, got %.6f mm",
			label,
			i,
			want[i],
			v,
		)
	}
}

pattern_holes_expect_rejected_bolt :: proc(
	t: ^testing.T,
	spec: Bolt_Circle_Plate_Spec,
	alloc: mem.Allocator,
	label: string,
) {
	m, err, ok := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expectf(t, !ok, "%s must be rejected", label)
	testing.expectf(t, err != "", "%s rejection must name the bad field and the concrete fix", label)
	testing.expect_value(t, len(m.vx), 0)
	testing.expect_value(t, len(m.idx), 0)
	mesh.mesh_destroy(&m)
}

pattern_holes_expect_rejected_grid :: proc(
	t: ^testing.T,
	spec: Grid_Plate_Spec,
	alloc: mem.Allocator,
	label: string,
) {
	m, err, ok := make_grid_plate_mesh(spec, alloc)
	testing.expectf(t, !ok, "%s must be rejected", label)
	testing.expectf(t, err != "", "%s rejection must name the bad field and the concrete fix", label)
	testing.expect_value(t, len(m.vx), 0)
	testing.expect_value(t, len(m.idx), 0)
	mesh.mesh_destroy(&m)
}

@(test)
test_bolt_circle_nema17_plate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	spec := pattern_holes_nema17_spec()
	m, err, ok := make_bolt_circle_plate_mesh(spec)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, ok, "the NEMA 17 plate must build, got %q", err)
	if !ok {
		return
	}

	testing.expect(t, m.watertight, "the NEMA 17 plate must be watertight")
	testing.expect(t, m.volume_mm3 > 0, "the NEMA 17 plate must have positive outward volume")

	// Rounded rectangle minus four M3 clearance holes minus the pilot bore:
	// w*h - (4 - pi)*r_corner^2 - 4*pi*r_hole^2 - pi*r_bore^2, swept 5 mm.
	corner := 2.0
	area := 42.3 * 42.3 -
		(4.0 - math.PI) * corner * corner -
		4.0 * math.PI * 1.65 * 1.65 -
		math.PI * 11.1 * 11.1
	pattern_holes_expect_volume(t, m.volume_mm3, area * 5.0, "NEMA 17 plate")

	pattern_holes_expect_bounds(t, m.bounds_min, [3]f32{-21.15, -21.15, 0}, "NEMA 17 plate min")
	pattern_holes_expect_bounds(t, m.bounds_max, [3]f32{21.15, 21.15, 5}, "NEMA 17 plate max")
}

@(test)
test_grid_plate_volume_and_watertight :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	spec := pattern_holes_grid32_spec()
	m, err, ok := make_grid_plate_mesh(spec)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, ok, "the 3x2 grid plate must build, got %q", err)
	if !ok {
		return
	}

	testing.expect(t, m.watertight, "the grid plate must be watertight")
	testing.expect(t, m.volume_mm3 > 0, "the grid plate must have positive outward volume")

	// Sharp rectangle minus six r = 4 mm holes, swept 6 mm.
	area := 100.0 * 60.0 - 6.0 * math.PI * 4.0 * 4.0
	pattern_holes_expect_volume(t, m.volume_mm3, area * 6.0, "3x2 grid plate")

	pattern_holes_expect_bounds(t, m.bounds_min, [3]f32{-50, -30, 0}, "3x2 grid plate min")
	pattern_holes_expect_bounds(t, m.bounds_max, [3]f32{50, 30, 6}, "3x2 grid plate max")
}

@(test)
test_plate_validation_and_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	nema := pattern_holes_nema17_spec()
	grid := pattern_holes_grid32_spec()

	// Overlapping bolt holes: four r = 15 mm holes on a 20 mm radius sit
	// 28.28 mm apart, inside their 30 mm combined radius.
	overlap_bolt := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 100.0,
		outer_h_mm       = 100.0,
		thickness_mm     = 5.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 20.0,
		hole_count       = 4,
		hole_r_mm        = 15.0,
		center_bore_r_mm = 0.0,
		start_angle_rad  = 0.0,
		segs             = 24,
	}
	pattern_holes_expect_rejected_bolt(t, overlap_bolt, alloc, "overlapping bolt-circle holes")

	// Center bore touching the bolt circle: 15 mm < 11.1 + 5 mm.
	bore_clash := nema
	bore_clash.bolt_circle_r_mm = 15.0
	bore_clash.hole_r_mm = 5.0
	bore_clash.start_angle_rad = 0.0
	pattern_holes_expect_rejected_bolt(t, bore_clash, alloc, "center bore overlapping a bolt hole")

	// Hole straddling the plate edge: 21 + 1.65 mm > 21.15 mm half width.
	outside := nema
	outside.start_angle_rad = 0.0
	outside.bolt_circle_r_mm = 21.0
	pattern_holes_expect_rejected_bolt(t, outside, alloc, "bolt hole outside the boundary")

	negative_thickness := nema
	negative_thickness.thickness_mm = -5.0
	pattern_holes_expect_rejected_bolt(t, negative_thickness, alloc, "negative thickness")

	nan_width := nema
	nan_width.outer_w_mm = math.nan_f64()
	pattern_holes_expect_rejected_bolt(t, nan_width, alloc, "NaN outer width")

	zero_height := nema
	zero_height.outer_h_mm = 0.0
	pattern_holes_expect_rejected_bolt(t, zero_height, alloc, "zero outer height")

	too_many_bolts := nema
	too_many_bolts.hole_count = PLATE_MAX_BOLTS + 1
	pattern_holes_expect_rejected_bolt(t, too_many_bolts, alloc, "hole_count above the 64 cap")

	// 3 x 1 holes on a 50 mm pitch escape the 100 x 60 plate.
	grid_outside := grid
	grid_outside.cols = 3
	grid_outside.rows = 1
	grid_outside.pitch_x_mm = 50.0
	pattern_holes_expect_rejected_grid(t, grid_outside, alloc, "grid hole outside the boundary")

	grid_overlap_x := grid
	grid_overlap_x.pitch_x_mm = 6.0
	pattern_holes_expect_rejected_grid(t, grid_overlap_x, alloc, "grid holes overlapping along X")

	grid_overlap_y := grid
	grid_overlap_y.hole_r_mm = 11.0
	pattern_holes_expect_rejected_grid(t, grid_overlap_y, alloc, "grid holes overlapping along Y")

	grid_zero_rows := grid
	grid_zero_rows.rows = 0
	pattern_holes_expect_rejected_grid(t, grid_zero_rows, alloc, "zero grid rows")

	grid_nan_pitch := grid
	grid_nan_pitch.pitch_y_mm = math.nan_f64()
	pattern_holes_expect_rejected_grid(t, grid_nan_pitch, alloc, "NaN grid pitch")

	grid_negative_r := grid
	grid_negative_r.hole_r_mm = -4.0
	pattern_holes_expect_rejected_grid(t, grid_negative_r, alloc, "negative grid hole radius")

	// Accepted specs must release everything they allocate. A segs hint inside
	// the 8..128 band is clamped, not rejected.
	clamped := nema
	clamped.segs = 2
	m_bolt, bolt_err, bolt_ok := make_bolt_circle_plate_mesh(clamped, alloc)
	testing.expectf(t, bolt_ok, "a clamped segs hint must still build the NEMA 17 plate, got %q", bolt_err)
	if bolt_ok {
		testing.expect(t, m_bolt.watertight, "the clamped-segs plate must stay watertight")
	}
	mesh.mesh_destroy(&m_bolt)

	m_grid, grid_err, grid_ok := make_grid_plate_mesh(grid, alloc)
	testing.expectf(t, grid_ok, "the 3x2 grid plate must build under the tracking allocator, got %q", grid_err)
	if grid_ok {
		testing.expect(t, m_grid.watertight, "the grid plate must stay watertight under the tracking allocator")
	}
	mesh.mesh_destroy(&m_grid)
}
