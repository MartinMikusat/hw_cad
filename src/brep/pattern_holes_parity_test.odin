package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Analytical (closed-form prism) parity, mid-Z slice-footprint parity,
//       invalid-input guards and allocator-ownership coverage for
//       pattern_holes.odin — the bolt-circle plate and the rectangular
//       grid-hole plate.
// Wiring: make_bolt_circle_plate_mesh / make_grid_plate_mesh -> mesh.Tri_Mesh,
//         then mesh.mesh_check_watertight and slice_mesh_z, with a core:mem
//         Tracking_Allocator guarding every byte handed to the caller.

// php_Shape is the analytic description of one plate. The oracle reads only
// these numbers and never touches the mesh, so the two cannot drift apart
// through a shared code path. Circular rings are tessellated as *inscribed*
// polygons, so every mesh-derived value sits marginally inside the exact
// oracle: with 32..64 segments the chord deficit is a few hundredths of a
// percent of the plate total, far below the tolerances asserted below.
php_Shape :: struct {
	outer_w_mm:   f64,
	outer_h_mm:   f64,
	thickness_mm: f64,
	corner_r_mm:  f64, // 0 = sharp rectangle
	hole_count:   int,
	hole_r_mm:    f64,
	bore_r_mm:    f64, // 0 = no center bore
}

// Exact material area of the plate cross-section: a (rounded) rectangle minus
// every circular hole and the optional center bore.
php_outer_area :: proc(s: php_Shape) -> f64 {
	if s.corner_r_mm > 0 {
		// Four quarter-circle corners remove (4 - pi) * r^2 from the box.
		return s.outer_w_mm * s.outer_h_mm - (4.0 - math.PI) * s.corner_r_mm * s.corner_r_mm
	}
	return s.outer_w_mm * s.outer_h_mm
}

php_holes_area :: proc(s: php_Shape) -> f64 {
	area := f64(s.hole_count) * math.PI * s.hole_r_mm * s.hole_r_mm
	if s.bore_r_mm > 0 {
		area += math.PI * s.bore_r_mm * s.bore_r_mm
	}
	return area
}

php_outer_perim :: proc(s: php_Shape) -> f64 {
	if s.corner_r_mm > 0 {
		// Straight flats lose 2r per corner, the four quarter arcs add 2*pi*r.
		return 2.0 * (s.outer_w_mm + s.outer_h_mm) -
			8.0 * s.corner_r_mm +
			2.0 * math.PI * s.corner_r_mm
	}
	return 2.0 * (s.outer_w_mm + s.outer_h_mm)
}

php_holes_perim :: proc(s: php_Shape) -> f64 {
	perim := f64(s.hole_count) * 2.0 * math.PI * s.hole_r_mm
	if s.bore_r_mm > 0 {
		perim += 2.0 * math.PI * s.bore_r_mm
	}
	return perim
}

php_shape_from_bolt :: proc(spec: Bolt_Circle_Plate_Spec) -> php_Shape {
	return php_Shape{
		outer_w_mm   = spec.outer_w_mm,
		outer_h_mm   = spec.outer_h_mm,
		thickness_mm = spec.thickness_mm,
		corner_r_mm  = spec.corner_r_mm,
		hole_count   = spec.hole_count,
		hole_r_mm    = spec.hole_r_mm,
		bore_r_mm    = spec.center_bore_r_mm,
	}
}

php_shape_from_grid :: proc(spec: Grid_Plate_Spec) -> php_Shape {
	return php_Shape{
		outer_w_mm   = spec.outer_w_mm,
		outer_h_mm   = spec.outer_h_mm,
		thickness_mm = spec.thickness_mm,
		corner_r_mm  = spec.corner_r_mm,
		hole_count   = spec.cols * spec.rows,
		hole_r_mm    = spec.hole_r_mm,
		bore_r_mm    = 0,
	}
}

php_rel_ok :: proc(got, want, tol: f64) -> bool {
	if !(want > 0) || math.is_nan(got) {
		return false
	}
	return math.abs(got - want) <= want * tol
}

php_abs_ok :: proc(got, want, tol: f64) -> bool {
	if math.is_nan(got) {
		return false
	}
	return math.abs(got - want) <= tol
}

// php_check_mesh verifies closure, extents, volume and surface area of a plate
// prism against the closed-form oracle. It never frees the mesh: the caller's
// helper owns that defer.
@(private = "file")
php_check_mesh :: proc(t: ^testing.T, tag: string, s: php_Shape, m: ^mesh.Tri_Mesh) {
	testing.expectf(t, m.watertight, "%s: mesh must report watertight", tag)
	testing.expectf(
		t,
		mesh.mesh_check_watertight(m),
		"%s: mesh_check_watertight must find every undirected edge shared exactly twice",
		tag,
	)
	testing.expectf(t, m.tri_count > 0, "%s: mesh must carry triangles, got %d", tag, m.tri_count)
	testing.expectf(
		t,
		m.volume_mm3 > 0 && !math.is_nan(m.volume_mm3),
		"%s: volume %.6f mm^3 must be finite and positive",
		tag,
		m.volume_mm3,
	)

	// Extents: X = outer_w_mm, Y = outer_h_mm, Z = thickness_mm.
	ex := f64(m.bounds_max[0]) - f64(m.bounds_min[0])
	ey := f64(m.bounds_max[1]) - f64(m.bounds_min[1])
	ez := f64(m.bounds_max[2]) - f64(m.bounds_min[2])
	testing.expectf(
		t,
		php_abs_ok(ex, s.outer_w_mm, 1e-3),
		"%s: X extent %.6f mm vs outer_w_mm %.6f mm",
		tag,
		ex,
		s.outer_w_mm,
	)
	testing.expectf(
		t,
		php_abs_ok(ey, s.outer_h_mm, 1e-3),
		"%s: Y extent %.6f mm vs outer_h_mm %.6f mm",
		tag,
		ey,
		s.outer_h_mm,
	)
	testing.expectf(
		t,
		php_abs_ok(ez, s.thickness_mm, 1e-3),
		"%s: Z extent %.6f mm vs thickness_mm %.6f mm",
		tag,
		ez,
		s.thickness_mm,
	)
	// Plate centred on XY with its base plane on z = 0.
	testing.expectf(
		t,
		php_abs_ok(f64(m.bounds_min[0]) + f64(m.bounds_max[0]), 0, 1e-3),
		"%s: X span is off-centre (%g .. %g)",
		tag,
		f64(m.bounds_min[0]),
		f64(m.bounds_max[0]),
	)
	testing.expectf(
		t,
		php_abs_ok(f64(m.bounds_min[1]) + f64(m.bounds_max[1]), 0, 1e-3),
		"%s: Y span is off-centre (%g .. %g)",
		tag,
		f64(m.bounds_min[1]),
		f64(m.bounds_max[1]),
	)
	testing.expectf(
		t,
		php_abs_ok(f64(m.bounds_min[2]), 0, 1e-3),
		"%s: base plane must sit on z = 0, got %.6f mm",
		tag,
		f64(m.bounds_min[2]),
	)
	testing.expectf(
		t,
		php_abs_ok(f64(m.bounds_max[2]), s.thickness_mm, 1e-3),
		"%s: top plane must sit on z = %.6f mm, got %.6f mm",
		tag,
		s.thickness_mm,
		f64(m.bounds_max[2]),
	)

	// Volume = (outer area - every hole) * thickness.
	face_area := php_outer_area(s) - php_holes_area(s)
	want_volume := face_area * s.thickness_mm
	vol_rel := math.abs(m.volume_mm3 - want_volume) / want_volume
	testing.expectf(
		t,
		php_rel_ok(m.volume_mm3, want_volume, 0.005),
		"%s: volume %.4f mm^3 vs analytic %.4f mm^3 (off %.6f of the oracle, limit 0.005)",
		tag,
		m.volume_mm3,
		want_volume,
		vol_rel,
	)

	// Surface area = two caps plus one wall band per boundary and per hole ring.
	want_surface :=
		2.0 * face_area + (php_outer_perim(s) + php_holes_perim(s)) * s.thickness_mm
	surf_rel := math.abs(m.surface_area_mm2 - want_surface) / want_surface
	testing.expectf(
		t,
		php_rel_ok(m.surface_area_mm2, want_surface, 0.008),
		"%s: surface area %.4f mm^2 vs analytic %.4f mm^2 (off %.6f of the oracle, limit 0.008)",
		tag,
		m.surface_area_mm2,
		want_surface,
		surf_rel,
	)
}

// php_check_slice cuts at mid-Z and pins the loop count, the cross-section area
// and every contour's closure. One outer loop plus one loop per hole and,
// when present, one for the center bore.
@(private = "file")
php_check_slice :: proc(t: ^testing.T, tag: string, s: php_Shape, m: ^mesh.Tri_Mesh, alloc: mem.Allocator) {
	z_mm := s.thickness_mm * 0.5
	sr, ok := slice_mesh_z(m, z_mm, allocator = alloc)
	testing.expectf(t, ok, "%s: slice at mid-Z (%.6f mm) must succeed", tag, z_mm)
	if !ok {
		return
	}
	defer slice_result_destroy(&sr)

	want_loops := 1 + s.hole_count + (1 if s.bore_r_mm > 0 else 0)
	testing.expectf(
		t,
		len(sr.loops) == want_loops,
		"%s: slice at z = %.6f mm produced %d loop(s), want %d",
		tag,
		z_mm,
		len(sr.loops),
		want_loops,
	)

	want_area := php_outer_area(s) - php_holes_area(s)
	testing.expectf(
		t,
		php_rel_ok(sr.area_mm2, want_area, 0.005),
		"%s: slice at z = %.6f mm area %.4f mm^2 vs analytic %.4f mm^2",
		tag,
		z_mm,
		sr.area_mm2,
		want_area,
	)
	testing.expectf(
		t,
		php_abs_ok(sr.z_mm, z_mm, 1e-9),
		"%s: slice recorded z %.6f mm for a cut at %.6f mm",
		tag,
		sr.z_mm,
		z_mm,
	)
	for loop, i in sr.loops {
		testing.expectf(
			t,
			len(loop) >= 4,
			"%s: loop %d carries %d point(s); a closed contour needs a repeated first point",
			tag,
			i,
			len(loop),
		)
		if len(loop) >= 2 {
			closed := php_abs_ok(loop[0][0], loop[len(loop) - 1][0], 1e-9) &&
				php_abs_ok(loop[0][1], loop[len(loop) - 1][1], 1e-9)
			testing.expectf(t, closed, "%s: loop %d is not closed", tag, i)
		}
	}
}

// php_build_bolt builds the plate, checks the full analytical parity and
// releases the mesh before returning, so the caller's tracking allocator is
// empty again when the assertions run.
@(private = "file")
php_build_bolt :: proc(
	t: ^testing.T,
	tag: string,
	spec: Bolt_Circle_Plate_Spec,
	s: php_Shape,
	alloc: mem.Allocator,
) {
	m, err_msg, ok := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expectf(t, ok, "%s: bolt-circle plate must build, got %q", tag, err_msg)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	php_check_mesh(t, tag, s, &m)
}

@(private = "file")
php_build_grid :: proc(
	t: ^testing.T,
	tag: string,
	spec: Grid_Plate_Spec,
	s: php_Shape,
	alloc: mem.Allocator,
) {
	m, err_msg, ok := make_grid_plate_mesh(spec, alloc)
	testing.expectf(t, ok, "%s: grid plate must build, got %q", tag, err_msg)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	php_check_mesh(t, tag, s, &m)
}

@(private = "file")
php_slice_bolt :: proc(
	t: ^testing.T,
	tag: string,
	spec: Bolt_Circle_Plate_Spec,
	s: php_Shape,
	alloc: mem.Allocator,
) {
	m, err_msg, ok := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expectf(t, ok, "%s: bolt-circle plate must build, got %q", tag, err_msg)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, m.watertight, "%s: plate must be watertight before slicing", tag)
	php_check_slice(t, tag, s, &m, alloc)
}

@(private = "file")
php_slice_grid :: proc(
	t: ^testing.T,
	tag: string,
	spec: Grid_Plate_Spec,
	s: php_Shape,
	alloc: mem.Allocator,
) {
	m, err_msg, ok := make_grid_plate_mesh(spec, alloc)
	testing.expectf(t, ok, "%s: grid plate must build, got %q", tag, err_msg)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, m.watertight, "%s: plate must be watertight before slicing", tag)
	php_check_slice(t, tag, s, &m, alloc)
}

@(private = "file")
php_reject_bolt :: proc(
	t: ^testing.T,
	tag: string,
	spec: Bolt_Circle_Plate_Spec,
	alloc: mem.Allocator,
) {
	m, err_msg, ok := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expectf(t, !ok, "%s: the bolt-circle plate spec must be rejected", tag)
	testing.expectf(
		t,
		err_msg != "",
		"%s: rejection must name the failing field and the concrete fix, got an empty message",
		tag,
	)
	testing.expectf(
		t,
		len(m.vx) == 0 && len(m.idx) == 0 && m.tri_count == 0,
		"%s: a rejected build must not hand back geometry",
		tag,
	)
	mesh.mesh_destroy(&m)
}

@(private = "file")
php_reject_grid :: proc(t: ^testing.T, tag: string, spec: Grid_Plate_Spec, alloc: mem.Allocator) {
	m, err_msg, ok := make_grid_plate_mesh(spec, alloc)
	testing.expectf(t, !ok, "%s: the grid plate spec must be rejected", tag)
	testing.expectf(
		t,
		err_msg != "",
		"%s: rejection must name the failing field and the concrete fix, got an empty message",
		tag,
	)
	testing.expectf(
		t,
		len(m.vx) == 0 && len(m.idx) == 0 && m.tri_count == 0,
		"%s: a rejected build must not hand back geometry",
		tag,
	)
	mesh.mesh_destroy(&m)
}

// --- 1. Bolt-circle plate analytical parity -------------------------------

@(test)
test_bolt_circle_plate_analytical_parity :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// 1a. Sharp rectangle, four r = 2 mm holes on a 25 mm bolt circle: no arcs
	// anywhere, so the only remaining error is the f32 vertex grid.
	sharp := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 80.0,
		outer_h_mm       = 60.0,
		thickness_mm     = 4.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 25.0,
		hole_count       = 4,
		hole_r_mm        = 2.0,
		center_bore_r_mm = 0.0,
		start_angle_rad  = 0.0,
		segs             = 32,
	}
	php_build_bolt(t, "sharp 4-hole rectangle", sharp, php_shape_from_bolt(sharp), alloc)

	// 1b. Real NEMA 17 face: 42.3 mm square with 2 mm fillets, four M3 clearance
	// holes on a 15.5 mm bolt circle (first at 45 deg) and an 11 mm pilot bore.
	nema := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 2.0,
		bolt_circle_r_mm = 15.5,
		hole_count       = 4,
		hole_r_mm        = 1.65,
		center_bore_r_mm = 11.0,
		start_angle_rad  = math.PI * 0.25,
		segs             = 64,
	}
	php_build_bolt(t, "rounded NEMA 17 plate", nema, php_shape_from_bolt(nema), alloc)

	// 1c. Six-hole flange, no center bore, 4 mm corners: the bore term must
	// vanish from both oracles instead of silently staying in the formula.
	flange := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 90.0,
		outer_h_mm       = 90.0,
		thickness_mm     = 6.0,
		corner_r_mm      = 4.0,
		bolt_circle_r_mm = 34.0,
		hole_count       = 6,
		hole_r_mm        = 3.0,
		center_bore_r_mm = 0.0,
		start_angle_rad  = 0.0,
		segs             = 48,
	}
	php_build_bolt(t, "6-hole flange", flange, php_shape_from_bolt(flange), alloc)
}

// --- 2. Grid plate analytical parity --------------------------------------

@(test)
test_grid_plate_analytical_parity :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// 2a. Sharp 3 x 4 grid: 120 x 90 x 6 mm with twelve r = 4 mm holes on a
	// 30 x 18 mm pitch — the four corner holes are the closest to the edge.
	sharp := Grid_Plate_Spec{
		outer_w_mm   = 120.0,
		outer_h_mm   = 90.0,
		thickness_mm = 6.0,
		corner_r_mm  = 0.0,
		cols         = 3,
		rows         = 4,
		pitch_x_mm   = 30.0,
		pitch_y_mm   = 18.0,
		hole_r_mm    = 4.0,
		segs         = 48,
	}
	php_build_grid(t, "sharp 3x4 grid plate", sharp, php_shape_from_grid(sharp), alloc)

	// 2b. The same pattern with 4 mm fillets: the corner arcs must not eat the
	// hole clearance, and the outer perimeter oracle loses the four flats.
	rounded := sharp
	rounded.corner_r_mm = 4.0
	php_build_grid(t, "rounded 3x4 grid plate", rounded, php_shape_from_grid(rounded), alloc)

	// 2c. Single-row sanity: one ring of holes keeps the row/column indexing
	// honest (cols * rows centers, no phantom row at the origin).
	single_row := Grid_Plate_Spec{
		outer_w_mm   = 90.0,
		outer_h_mm   = 40.0,
		thickness_mm = 3.0,
		corner_r_mm  = 0.0,
		cols         = 5,
		rows         = 1,
		pitch_x_mm   = 15.0,
		pitch_y_mm   = 10.0,
		hole_r_mm    = 3.0,
		segs         = 32,
	}
	php_build_grid(t, "1x5 single-row grid plate", single_row, php_shape_from_grid(single_row), alloc)
}

// --- 3. Slice footprint parity --------------------------------------------

@(test)
test_pattern_plate_slice_loops_parity :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// 3a. Bolt-circle plate with bore: 1 boundary + 4 bolt holes + 1 bore = 6.
	nema := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 2.0,
		bolt_circle_r_mm = 15.5,
		hole_count       = 4,
		hole_r_mm        = 1.65,
		center_bore_r_mm = 11.0,
		start_angle_rad  = math.PI * 0.25,
		segs             = 64,
	}
	php_slice_bolt(t, "NEMA 17 slice", nema, php_shape_from_bolt(nema), alloc)

	// 3b. Bolt-circle plate without a bore: 1 boundary + 6 holes = 7 loops.
	flange := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 90.0,
		outer_h_mm       = 90.0,
		thickness_mm     = 6.0,
		corner_r_mm      = 4.0,
		bolt_circle_r_mm = 34.0,
		hole_count       = 6,
		hole_r_mm        = 3.0,
		center_bore_r_mm = 0.0,
		start_angle_rad  = 0.0,
		segs             = 48,
	}
	php_slice_bolt(t, "6-hole flange slice", flange, php_shape_from_bolt(flange), alloc)

	// 3c. Grid plate: 1 boundary + rows * cols = 13 loops at mid-Z.
	grid := Grid_Plate_Spec{
		outer_w_mm   = 120.0,
		outer_h_mm   = 90.0,
		thickness_mm = 6.0,
		corner_r_mm  = 4.0,
		cols         = 3,
		rows         = 4,
		pitch_x_mm   = 30.0,
		pitch_y_mm   = 18.0,
		hole_r_mm    = 4.0,
		segs         = 48,
	}
	php_slice_grid(t, "3x4 grid slice", grid, php_shape_from_grid(grid), alloc)
}

// --- 4. Invalid-input guards ----------------------------------------------

@(test)
test_pattern_plate_invalid_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	base_bolt := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 60.0,
		outer_h_mm       = 60.0,
		thickness_mm     = 4.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 24.0,
		hole_count       = 4,
		hole_r_mm        = 2.0,
		center_bore_r_mm = 0.0,
		start_angle_rad  = 0.0,
		segs             = 24,
	}

	// Overlapping bolt holes: eight r = 4.5 mm holes on an 8 mm radius sit
	// 6.12 mm apart, well inside their 9 mm combined radius.
	overlap := base_bolt
	overlap.bolt_circle_r_mm = 8.0
	overlap.hole_count = 8
	overlap.hole_r_mm = 4.5
	php_reject_bolt(t, "overlapping bolt-circle holes", overlap, alloc)

	// A hole piercing the outer edge: 18 + 3 mm > the 20 mm half width.
	piercing := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 40.0,
		outer_h_mm       = 40.0,
		thickness_mm     = 4.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 18.0,
		hole_count       = 4,
		hole_r_mm        = 3.0,
		center_bore_r_mm = 0.0,
		start_angle_rad  = 0.0,
		segs             = 24,
	}
	php_reject_bolt(t, "bolt hole piercing the outer edge", piercing, alloc)

	// Excessive corner radius: the request clamps to 21.149 mm (a circle of radius
	// 21.149 mm), so a 45 deg hole at r=20.0 with radius 1.65 (outer reach 21.65 mm)
	// genuinely escapes the rounded corner boundary.
	huge_corner := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 1.0e3,
		bolt_circle_r_mm = 20.0,
		hole_count       = 4,
		hole_r_mm        = 1.65,
		center_bore_r_mm = 0.0,
		start_angle_rad  = math.PI * 0.25,
		segs             = 48,
	}
	php_reject_bolt(t, "excessive corner radius", huge_corner, alloc)

	negative_corner := base_bolt
	negative_corner.corner_r_mm = -1.0
	php_reject_bolt(t, "negative corner radius", negative_corner, alloc)

	nan_corner := base_bolt
	nan_corner.corner_r_mm = math.nan_f64()
	php_reject_bolt(t, "NaN corner radius", nan_corner, alloc)

	// Center bore colliding with the bolt circle: 23 mm + 2 mm > 24 mm.
	bore_clash := base_bolt
	bore_clash.center_bore_r_mm = 23.0
	php_reject_bolt(t, "center bore colliding with the bolt circle", bore_clash, alloc)

	// Center bore larger than the plate half-width.
	bore_oversize := base_bolt
	bore_oversize.center_bore_r_mm = 40.0
	php_reject_bolt(t, "center bore exceeding the plate", bore_oversize, alloc)

	zero_thickness := base_bolt
	zero_thickness.thickness_mm = 0.0
	php_reject_bolt(t, "zero thickness", zero_thickness, alloc)

	negative_thickness := base_bolt
	negative_thickness.thickness_mm = -4.0
	php_reject_bolt(t, "negative thickness", negative_thickness, alloc)

	// Below the 1 um watertightness quantum the two caps would share a key row.
	thin_thickness := base_bolt
	thin_thickness.thickness_mm = PLATE_MIN_THICK_MM * 0.5
	php_reject_bolt(t, "thickness under the watertightness quantum", thin_thickness, alloc)

	inf_width := base_bolt
	inf_width.outer_w_mm = math.INF_F64
	php_reject_bolt(t, "infinite outer width", inf_width, alloc)

	nan_thickness := base_bolt
	nan_thickness.thickness_mm = math.nan_f64()
	php_reject_bolt(t, "NaN thickness", nan_thickness, alloc)

	negative_hole_count := base_bolt
	negative_hole_count.hole_count = -1
	php_reject_bolt(t, "negative hole_count", negative_hole_count, alloc)

	nan_start_angle := base_bolt
	nan_start_angle.start_angle_rad = math.nan_f64()
	php_reject_bolt(t, "NaN start angle", nan_start_angle, alloc)

	oversized_plate := base_bolt
	oversized_plate.outer_w_mm = PLATE_MAX_DIM_MM * 2.0
	php_reject_bolt(t, "outer width above the polygon grid budget", oversized_plate, alloc)

	base_grid := Grid_Plate_Spec{
		outer_w_mm   = 120.0,
		outer_h_mm   = 90.0,
		thickness_mm = 6.0,
		corner_r_mm  = 0.0,
		cols         = 3,
		rows         = 4,
		pitch_x_mm   = 30.0,
		pitch_y_mm   = 18.0,
		hole_r_mm    = 4.0,
		segs         = 24,
	}

	// Holes driven past the plate edge: a 60 mm span on a 60 mm wide plate.
	grid_piercing := base_grid
	grid_piercing.outer_w_mm = 60.0
	php_reject_grid(t, "grid holes piercing the outer edge", grid_piercing, alloc)

	// Excessive corner radius: clamps to 44.999 mm (stadium centers at (+-15, 0)),
	// so moving the corner hole to (45, 36) gives distance sqrt(30^2+36^2)=46.9 > 44.999.
	grid_huge_corner := base_grid
	grid_huge_corner.corner_r_mm = 1.0e3
	grid_huge_corner.pitch_x_mm = 45.0
	grid_huge_corner.pitch_y_mm = 24.0
	php_reject_grid(t, "grid excessive corner radius", grid_huge_corner, alloc)

	grid_overlap := base_grid
	grid_overlap.pitch_y_mm = 6.0
	php_reject_grid(t, "grid holes overlapping along Y", grid_overlap, alloc)

	grid_nan_hole := base_grid
	grid_nan_hole.hole_r_mm = math.nan_f64()
	php_reject_grid(t, "NaN grid hole radius", grid_nan_hole, alloc)

	grid_inf_pitch := base_grid
	grid_inf_pitch.pitch_x_mm = math.INF_F64
	php_reject_grid(t, "infinite grid pitch", grid_inf_pitch, alloc)

	grid_zero_rows := base_grid
	grid_zero_rows.rows = 0
	php_reject_grid(t, "zero grid rows", grid_zero_rows, alloc)

	grid_zero_cols := base_grid
	grid_zero_cols.cols = 0
	php_reject_grid(t, "zero grid columns", grid_zero_cols, alloc)

	grid_zero_thickness := base_grid
	grid_zero_thickness.thickness_mm = 0.0
	php_reject_grid(t, "zero grid thickness", grid_zero_thickness, alloc)

	grid_negative_thickness := base_grid
	grid_negative_thickness.thickness_mm = -6.0
	php_reject_grid(t, "negative grid thickness", grid_negative_thickness, alloc)

	grid_inf_height := base_grid
	grid_inf_height.outer_h_mm = math.INF_F64
	php_reject_grid(t, "infinite grid height", grid_inf_height, alloc)

	// Every rejection above must release its scratch state: a valid spec still
	// builds and frees cleanly through the same tracking allocator afterwards.
	m_bolt, bolt_err, bolt_ok := make_bolt_circle_plate_mesh(base_bolt, alloc)
	testing.expectf(t, bolt_ok, "a valid bolt-circle plate must still build after the rejects, got %q", bolt_err)
	if bolt_ok {
		testing.expect(t, m_bolt.watertight, "the post-reject bolt-circle plate must stay watertight")
		testing.expect(t, mesh.mesh_check_watertight(&m_bolt), "the post-reject bolt-circle plate must close every edge pair")
	}
	mesh.mesh_destroy(&m_bolt)

	m_grid, grid_err, grid_ok := make_grid_plate_mesh(base_grid, alloc)
	testing.expectf(t, grid_ok, "a valid grid plate must still build after the rejects, got %q", grid_err)
	if grid_ok {
		testing.expect(t, m_grid.watertight, "the post-reject grid plate must stay watertight")
		testing.expect(t, mesh.mesh_check_watertight(&m_grid), "the post-reject grid plate must close every edge pair")
	}
	mesh.mesh_destroy(&m_grid)
}
