package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Pin the analytic (not fitted) accuracy of the vertical corner-fillet radius
//       detector: a real NEMA-17 mounting plate and an asymmetric 80 x 40 plate must both
//       report the corner radius they were built with, while a sharp box, a full circular
//       prism, a flat sheet and any non-finite mesh must all be refused. The refusal side
//       matters as much as the accuracy: a false positive here turns a square plate into a
//       bogus fillet in the reverse-engineered document.
// Wiring: reverse_corners.odin (detect_vertical_corner_radius, reverse_build_rounded_plate_profile),
//         pattern_holes.odin (make_bolt_circle_plate_mesh, plate_mesh_from_loops,
//         Bolt_Circle_Plate_Spec), mesh.mesh_from_triangles / mesh.mesh_destroy.
//
// The expected radius is derived, never measured: on a corner rounded with radius R the
// vertex closest to the corner sits at the arc apex, whose inward diagonal projection is
// R * (sqrt(2) - 1), so R_est = d_min / (sqrt(2) - 1). Arc chords move that apex inwards
// (a coarser arc reports a slightly larger radius), which is why the plate tolerance below
// is 0.1 mm rather than the detector's own vertex tolerance.

// The real-world target: a NEMA-17 stepper face plate, 4x M3 clearance holes on the 31 mm
// bolt square (radius 15.5 * sqrt(2), first hole at 45 deg), the 22.2 mm pilot bore and
// R = 3 mm plan-view corner fillets.
rct_nema17_plate_spec :: proc() -> Bolt_Circle_Plate_Spec {
	return Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 3.0,
		bolt_circle_r_mm = 15.5 * math.sqrt(2.0),
		hole_count       = 4,
		hole_r_mm        = 1.65,
		center_bore_r_mm = 11.1,
		start_angle_rad  = math.PI * 0.25,
		segs             = 48,
	}
}

// An asymmetric plate: only the short side (40 mm) bounds the corner region, so a detector
// that mixed up width and height would report a corner radius off by the aspect ratio.
rct_asymmetric_plate_spec :: proc() -> Bolt_Circle_Plate_Spec {
	return Bolt_Circle_Plate_Spec{
		outer_w_mm       = 80.0,
		outer_h_mm       = 40.0,
		thickness_mm     = 8.0,
		corner_r_mm      = 5.0,
		bolt_circle_r_mm = 0,
		hole_count       = 0,
		hole_r_mm        = 0,
		center_bore_r_mm = 0,
		start_angle_rad  = 0,
		segs             = 48,
	}
}

// Negative control: the same footprint with sharp corners. The corner vertex itself sits at
// projection 0, so R_est = 0 and the detector must refuse rather than report a tiny fillet.
rct_sharp_box_spec :: proc() -> Bolt_Circle_Plate_Spec {
	spec := rct_nema17_plate_spec()
	spec.corner_r_mm = 0
	spec.hole_count = 0
	spec.hole_r_mm = 0
	spec.bolt_circle_r_mm = 0
	spec.center_bore_r_mm = 0
	return spec
}

// rct_nan_f32 / rct_nan_f64 produce a runtime NaN: a literal 0/0 would be folded at compile
// time, and the guards under test must see the real IEEE value.
rct_nan_f32 :: proc() -> f32 {
	z: f32 = 0
	return z / z
}

rct_nan_f64 :: proc() -> f64 {
	z: f64 = 0
	return z / z
}

// rct_shoelace_area is the absolute area of an implicitly closed polyline loop.
rct_shoelace_area :: proc(loop: [][2]f64) -> f64 {
	n := len(loop)
	sum := 0.0
	for i in 0 ..< n {
		j := (i + 1) % n
		sum += loop[i][0] * loop[j][1] - loop[j][0] * loop[i][1]
	}
	return math.abs(sum) * 0.5
}

// rct_detect_from_spec builds a plate from a bolt-circle spec and detects its corner radius.
// Every allocation it makes is freed before it returns, so the caller can assert on a
// tracking allocator right after the call.
rct_detect_from_spec :: proc(t: ^testing.T, spec: Bolt_Circle_Plate_Spec, alloc: mem.Allocator) -> Corner_Fillet_Result {
	plate, msg, built := make_bolt_circle_plate_mesh(spec, alloc)
	defer mesh.mesh_destroy(&plate)
	if !built {
		testing.expectf(
			t,
			built,
			"make_bolt_circle_plate_mesh(%v x %v x %v, corner %v) must build a watertight plate: %s",
			spec.outer_w_mm,
			spec.outer_h_mm,
			spec.thickness_mm,
			spec.corner_r_mm,
			msg,
		)
		return {}
	}
	return detect_vertical_corner_radius(&plate)
}

// rct_detect_from_profile builds the same kind of plate through the reverse path
// (reverse_build_rounded_plate_profile -> plate_mesh_from_loops) instead of the parametric
// generator, proving the detector reads vertices only.
rct_detect_from_profile :: proc(
	t: ^testing.T,
	w, h, corner_r, height: f64,
	alloc: mem.Allocator,
) -> Corner_Fillet_Result {
	loop := reverse_build_rounded_plate_profile(w, h, corner_r, RVX_PROFILE_DEFAULT_SEGS, alloc)
	if loop == nil {
		testing.expectf(t, false, "reverse_build_rounded_plate_profile(%v, %v, %v) must return a loop", w, h, corner_r)
		return {}
	}
	defer delete(loop, alloc)
	loops := make([][][2]f64, 1, context.temp_allocator)
	loops[0] = loop
	plate, msg, built := plate_mesh_from_loops(loops, height, alloc)
	defer mesh.mesh_destroy(&plate)
	if !built {
		testing.expectf(t, built, "plate_mesh_from_loops must extrude a rounded %v x %v R%v profile: %s", w, h, corner_r, msg)
		return {}
	}
	return detect_vertical_corner_radius(&plate)
}

// rct_cylinder_mesh is a closed prism over a regular n-gon: the degenerate plan view whose
// corner arcs are the whole boundary. On it R_est collapses towards the short side / 2,
// which the max-radius fraction rejects, so a bore or a round boss never reads as a fillet.
rct_cylinder_mesh :: proc(radius, height: f64, segs: int, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	n := max(segs, 8)
	tris := make([dynamic][3][3]f32, 0, 4 * n, context.temp_allocator)
	defer delete(tris)
	r := f32(radius)
	hh := f32(height)
	for i in 0 ..< n {
		t0 := 2.0 * math.PI * f64(i) / f64(n)
		t1 := 2.0 * math.PI * f64(i + 1) / f64(n)
		p0 := [3]f32{r * f32(math.cos(t0)), r * f32(math.sin(t0)), 0}
		p1 := [3]f32{r * f32(math.cos(t1)), r * f32(math.sin(t1)), 0}
		q0 := [3]f32{p0[0], p0[1], hh}
		q1 := [3]f32{p1[0], p1[1], hh}
		append(&tris, [3][3]f32{[3]f32{0, 0, 0}, p1, p0})
		append(&tris, [3][3]f32{[3]f32{0, 0, hh}, q0, q1})
		append(&tris, [3][3]f32{p0, p1, q1})
		append(&tris, [3][3]f32{p0, q1, q0})
	}
	return mesh.mesh_from_triangles(tris[:], alloc, false)
}

// rct_flat_sheet_mesh is a plan-view square with no height at all: it has corner vertices and
// verticality-free caps, so only the extents check can refuse it.
rct_flat_sheet_mesh :: proc(alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := [2][3][3]f32{
		{{-21.15, -21.15, 0}, {21.15, -21.15, 0}, {21.15, 21.15, 0}},
		{{-21.15, -21.15, 0}, {21.15, 21.15, 0}, {-21.15, 21.15, 0}},
	}
	return mesh.mesh_from_triangles(tris[:], alloc, false)
}

// rct_nan_mesh is a tall wedge with one poisoned vertex: the bounds pass must bail out
// instead of letting a NaN silently win every min/max comparison.
rct_nan_mesh :: proc(alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := [4][3][3]f32{
		{{-10, -10, 0}, {10, -10, 0}, {10, 10, 0}},
		{{-10, -10, 0}, {10, 10, 0}, {-10, 10, 0}},
		{{-10, -10, 8}, {10, 10, 8}, {10, -10, 8}},
		{{-10, -10, 8}, {-10, 10, 8}, {10, 10, 8}},
	}
	m := mesh.mesh_from_triangles(tris[:], alloc, false)
	if len(m.vx) > 0 {
		m.vx[0] = rct_nan_f32()
	}
	return m
}

// rct_guard_results runs the degenerate-mesh guards. Case order: nil, zero-value, flat sheet,
// non-finite vertex.
rct_guard_results :: proc(t: ^testing.T, alloc: mem.Allocator) -> [4]bool {
	detected := [4]bool{false, false, false, false}
	detected[0] = detect_vertical_corner_radius(nil).detected
	empty: mesh.Tri_Mesh
	detected[1] = detect_vertical_corner_radius(&empty).detected
	flat := rct_flat_sheet_mesh(alloc)
	defer mesh.mesh_destroy(&flat)
	detected[2] = detect_vertical_corner_radius(&flat).detected
	poisoned := rct_nan_mesh(alloc)
	defer mesh.mesh_destroy(&poisoned)
	detected[3] = detect_vertical_corner_radius(&poisoned).detected
	return detected
}

// rct_profile_report runs reverse_build_rounded_plate_profile and returns the shoelace area
// and vertex count of the loop, freeing it before returning.
rct_profile_report :: proc(t: ^testing.T, w, h, corner_r: f64, alloc: mem.Allocator) -> (area: f64, verts: int, ok: bool) {
	loop := reverse_build_rounded_plate_profile(w, h, corner_r, RVX_PROFILE_DEFAULT_SEGS, alloc)
	if loop == nil {
		testing.expectf(t, false, "reverse_build_rounded_plate_profile(%v, %v, %v) must return a loop", w, h, corner_r)
		return 0, 0, false
	}
	defer delete(loop, alloc)
	return rct_shoelace_area(loop), len(loop), true
}

// rct_profile_refusals feeds the profile builder degenerate dimensions and reports, per case,
// whether it returned nil instead of a loop it would have to own.
rct_profile_refusals :: proc(alloc: mem.Allocator) -> [4]bool {
	cases := [4][3]f64{
		{0.0, 40.0, 4.0},
		{60.0, -1.0, 4.0},
		{60.0, 40.0, rct_nan_f64()},
		{rct_nan_f64(), 40.0, 4.0},
	}
	refused := [4]bool{false, false, false, false}
	for c, i in cases {
		loop := reverse_build_rounded_plate_profile(c[0], c[1], c[2], RVX_PROFILE_DEFAULT_SEGS, alloc)
		refused[i] = loop == nil
		if loop != nil {
			delete(loop, alloc)
		}
	}
	return refused
}

// rct_expect_clean must be called only after every helper that owns allocations has returned.
rct_expect_clean :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_rct_nema17_rounded_plate_detection :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	res := rct_detect_from_spec(t, rct_nema17_plate_spec(), alloc)
	rct_expect_clean(t, &tracker)

	testing.expect(
		t,
		res.detected,
		"a 42.3 x 42.3 x 5 NEMA-17 plate with R3 corner fillets must report a corner radius",
	)
	testing.expect_value(t, res.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(res.radius_mm - 3.0) < 0.1,
		"corner radius must be 3.0 +/- 0.1 mm (apex projection R*(sqrt(2)-1) divided out), got %v mm",
		res.radius_mm,
	)
	testing.expectf(
		t,
		res.max_residual_mm < 0.1,
		"worst vertex-to-arc residual must stay under 0.1 mm on a 3 mm fillet, got %v mm",
		res.max_residual_mm,
	)
}

@(test)
test_rct_asymmetric_rounded_plate_detection :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	// Same plate through the parametric generator and through the reverse profile path: the
	// detector reads vertices only, so both must agree.
	generated := rct_detect_from_spec(t, rct_asymmetric_plate_spec(), alloc)
	reversed := rct_detect_from_profile(t, 80.0, 40.0, 5.0, 8.0, alloc)
	rct_expect_clean(t, &tracker)

	testing.expect(t, generated.detected, "an 80 x 40 x 8 plate with R5 corner fillets must report a corner radius")
	testing.expect_value(t, generated.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(generated.radius_mm - 5.0) < 0.1,
		"generated 80 x 40 plate must report 5.0 +/- 0.1 mm (short side 40 mm bounds the corner region), got %v mm",
		generated.radius_mm,
	)

	testing.expect(t, reversed.detected, "the reversed profile plate must report the same corner radius")
	testing.expect_value(t, reversed.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(reversed.radius_mm - 5.0) < 0.1,
		"reversed 80 x 40 plate must report 5.0 +/- 0.1 mm, got %v mm",
		reversed.radius_mm,
	)
}

@(test)
test_rct_sharp_box_and_cylinder_negative_controls :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	sharp := rct_detect_from_spec(t, rct_sharp_box_spec(), alloc)
	cylinder, msg, built := rct_cylinder_case(t, alloc)
	rct_expect_clean(t, &tracker)

	testing.expect(t, built, msg)
	testing.expect(
		t,
		!sharp.detected,
		"a sharp-cornered 42.3 x 42.3 x 5 box must not report a corner fillet (the corner vertex sits at projection 0)",
	)
	testing.expect_value(t, sharp.corners_matched, 0)
	testing.expect_value(t, sharp.radius_mm, 0)
	testing.expect(
		t,
		!cylinder.detected,
		"a full circular prism must not report a corner fillet (R_est reaches short side / 2, above the max-radius fraction)",
	)
	testing.expect_value(t, cylinder.corners_matched, 0)
	testing.expect_value(t, cylinder.radius_mm, 0)
}

// rct_cylinder_case builds the round-prism negative control and detects on it.
rct_cylinder_case :: proc(t: ^testing.T, alloc: mem.Allocator) -> (Corner_Fillet_Result, string, bool) {
	m := rct_cylinder_mesh(6.0, 12.0, 48, alloc)
	defer mesh.mesh_destroy(&m)
	if !(m.tri_count > 0) || !(len(m.vx) > 0) {
		testing.expect(t, false, "the 48-segment cylinder mesh must be built")
		return {}, "cylinder mesh build failed", false
	}
	return detect_vertical_corner_radius(&m), "", true
}

@(test)
test_rct_profile_area_and_invalid_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rounded_area, rounded_verts, rounded_ok := rct_profile_report(t, 60.0, 40.0, 4.0, alloc)
	sharp_area, sharp_verts, sharp_ok := rct_profile_report(t, 60.0, 40.0, 0.0, alloc)
	guards := rct_guard_results(t, alloc)
	refused := rct_profile_refusals(alloc)
	rct_expect_clean(t, &tracker)

	// A 60 x 40 plate filleted at R4 loses 4 * (16 - 4*pi) mm^2 of corner area.
	exact_area := 2400.0 - 4.0 * 16.0 * (1.0 - math.PI * 0.25)
	testing.expect(t, rounded_ok, "the R4 profile must be built")
	testing.expect_value(t, rounded_verts, 4 * (RVX_PROFILE_DEFAULT_SEGS + 1))
	testing.expectf(
		t,
		math.abs(rounded_area - exact_area) < exact_area * 0.01,
		"rounded 60 x 40 R4 profile area must match 2400 - 4*16*(1 - pi/4) = %v mm^2 within 1%%, got %v mm^2",
		exact_area,
		rounded_area,
	)

	testing.expect(t, sharp_ok, "the sharp profile must be built")
	testing.expect_value(t, sharp_verts, 4)
	testing.expectf(
		t,
		math.abs(sharp_area - 2400.0) < 1.0e-9,
		"sharp 60 x 40 profile must enclose exactly 2400 mm^2, got %v mm^2",
		sharp_area,
	)

	for detected, i in guards {
		testing.expectf(
			t,
			!detected,
			"degenerate mesh case %d (0 = nil, 1 = empty, 2 = flat sheet, 3 = non-finite vertex) must never report a fillet",
			i,
		)
	}
	for is_nil, i in refused {
		testing.expectf(
			t,
			is_nil,
			"profile case %d (0 = zero width, 1 = negative height, 2 = NaN corner radius, 3 = NaN width) must be refused",
			i,
		)
	}
}
