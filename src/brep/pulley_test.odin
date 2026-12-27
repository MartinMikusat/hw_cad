package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Verify the parametric GT2 pulley builder: an unflanged 20T CoreXY
//       pulley against its analytic tooth/root volume band, a flanged 20T
//       pulley against its flange stack bounds and volume, and rejection plus
//       allocator ownership for the invalid inputs.
// Wiring: Exercises pulley.odin against bare mesh.Tri_Mesh plumbing.

// The reference CoreXY pulley: 20 teeth on the 2 mm GT2 pitch, a 6 mm toothed
// face, and a 5 mm shaft bore (r = 2.5 mm).
GT2_TEST_TEETH :: 20
GT2_TEST_PITCH_MM :: 2.0
GT2_TEST_WIDTH_MM :: 6.0
GT2_TEST_BORE_R_MM :: 2.5
GT2_TEST_TOOTH_DEPTH_MM :: 0.75
GT2_TEST_PTS_PER_TOOTH :: 24

pulley_test_spec :: proc() -> GT2_Pulley_Spec {
	return GT2_Pulley_Spec {
		teeth = GT2_TEST_TEETH,
		pitch_mm = GT2_TEST_PITCH_MM,
		belt_width_mm = GT2_TEST_WIDTH_MM,
		bore_r_mm = GT2_TEST_BORE_R_MM,
		flange_t_mm = 0,
		flange_add_mm = 0,
		tooth_depth_mm = GT2_TEST_TOOTH_DEPTH_MM,
		pts_per_tooth = GT2_TEST_PTS_PER_TOOTH,
	}
}

// pulley_test_outer_r repeats the tip-radius formula the way a belt vendor
// quotes it: pitch radius less half the 0.254 * pitch addendum slack.
pulley_test_outer_r :: proc() -> f64 {
	pitch_r := f64(GT2_TEST_TEETH) * GT2_TEST_PITCH_MM / (2.0 * math.PI)
	return pitch_r - 0.254 * GT2_TEST_PITCH_MM * 0.5
}

pulley_test_root_r :: proc() -> f64 {
	return pulley_test_outer_r() - GT2_TEST_TOOTH_DEPTH_MM
}

pulley_expect_rejected :: proc(
	t: ^testing.T,
	spec: GT2_Pulley_Spec,
	alloc: mem.Allocator,
	label: string,
) {
	m, err, ok := make_gt2_pulley_mesh(spec, alloc)
	testing.expectf(t, !ok, "%s must be rejected", label)
	testing.expectf(t, err != "", "%s rejection must name the bad field and the concrete fix", label)
	testing.expect_value(t, len(m.vx), 0)
	testing.expect_value(t, len(m.idx), 0)
	mesh.mesh_destroy(&m)
}

@(test)
test_gt2_pulley_20t_unflanged :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	spec := pulley_test_spec()
	m, err, ok := make_gt2_pulley_mesh(spec)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, ok, "the 20T GT2 pulley must build, got %q", err)
	if !ok {
		return
	}

	testing.expect(t, m.watertight, "the 20T GT2 pulley must be watertight")
	testing.expect(t, m.volume_mm3 > 0, "the 20T GT2 pulley must have positive outward volume")

	// The tooth silhouette sits between the root and tip cylinders, so the
	// volume is bracketed by two plain bored cylinders at those radii.
	outer_r := pulley_test_outer_r()
	root_r := pulley_test_root_r()
	bore_area := math.PI * GT2_TEST_BORE_R_MM * GT2_TEST_BORE_R_MM
	low := (math.PI * root_r * root_r - bore_area) * GT2_TEST_WIDTH_MM
	high := (math.PI * outer_r * outer_r - bore_area) * GT2_TEST_WIDTH_MM
	testing.expectf(
		t,
		m.volume_mm3 > low,
		"the 20T GT2 pulley volume %.4f mm^3 must exceed the root cylinder minus bore %.4f mm^3",
		m.volume_mm3,
		low,
	)
	testing.expectf(
		t,
		m.volume_mm3 < high,
		"the 20T GT2 pulley volume %.4f mm^3 must stay under the tip cylinder minus bore %.4f mm^3",
		m.volume_mm3,
		high,
	)

	testing.expectf(
		t,
		math.abs(f64(m.bounds_min[2])) < 1e-3,
		"the unflanged pulley must start at z = 0, got %.6f mm",
		m.bounds_min[2],
	)
	testing.expectf(
		t,
		math.abs(f64(m.bounds_max[2]) - GT2_TEST_WIDTH_MM) < 1e-3,
		"the unflanged pulley must end at z = %.4f mm, got %.6f mm",
		GT2_TEST_WIDTH_MM,
		m.bounds_max[2],
	)
	// A tip land starts on +X and a valley finishes on -X, so the outline
	// reaches exactly +/-outer_r on the X axis.
	testing.expectf(
		t,
		math.abs(f64(m.bounds_max[0]) - outer_r) < 1e-3,
		"the unflanged pulley must reach the tip radius %.4f mm on +X, got %.6f mm",
		outer_r,
		m.bounds_max[0],
	)
	testing.expectf(
		t,
		math.abs(f64(m.bounds_min[1]) + outer_r) < 1e-3,
		"the unflanged pulley must reach the tip radius %.4f mm on -Y, got %.6f mm",
		outer_r,
		m.bounds_min[1],
	)
}

@(test)
test_gt2_pulley_20t_flanged :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	plain := pulley_test_spec()
	m_plain, plain_err, plain_ok := make_gt2_pulley_mesh(plain)
	defer mesh.mesh_destroy(&m_plain)
	testing.expectf(t, plain_ok, "the unflanged 20T GT2 pulley must build, got %q", plain_err)

	flanged := plain
	flanged.flange_t_mm = 1.2
	flanged.flange_add_mm = 1.5
	m, err, ok := make_gt2_pulley_mesh(flanged)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, ok, "the flanged 20T GT2 pulley must build, got %q", err)
	if !ok {
		return
	}

	testing.expect(t, m.watertight, "the flanged 20T GT2 pulley must be watertight")
	testing.expect(t, m.volume_mm3 > 0, "the flanged 20T GT2 pulley must have positive outward volume")

	total_h := GT2_TEST_WIDTH_MM + 2.0 * 1.2
	testing.expectf(
		t,
		math.abs(f64(m.bounds_min[2])) < 1e-3,
		"the flanged pulley must start at z = 0, got %.6f mm",
		m.bounds_min[2],
	)
	testing.expectf(
		t,
		math.abs(f64(m.bounds_max[2]) - total_h) < 1e-3,
		"the flanged pulley must end at z = %.4f mm, got %.6f mm",
		total_h,
		m.bounds_max[2],
	)

	flange_r := pulley_test_outer_r() + 1.5
	testing.expectf(
		t,
		math.abs(f64(m.bounds_max[0]) - flange_r) < 1e-3,
		"the flanged pulley flange must reach %.4f mm on +X, got %.6f mm",
		flange_r,
		m.bounds_max[0],
	)
	testing.expectf(
		t,
		math.abs(f64(m.bounds_min[0]) + flange_r) < 1e-3,
		"the flanged pulley flange must reach %.4f mm on -X, got %.6f mm",
		flange_r,
		m.bounds_min[0],
	)

	if plain_ok {
		testing.expectf(
			t,
			m.volume_mm3 > m_plain.volume_mm3,
			"the flanged pulley volume %.4f mm^3 must exceed the unflanged %.4f mm^3",
			m.volume_mm3,
			m_plain.volume_mm3,
		)
	}

	// A flanged spec that leaves flange_add_mm at 0 must pick the 1.5 mm GT2
	// retention default rather than collapsing the flange onto the tooth tips.
	default_add := flanged
	default_add.flange_add_mm = 0
	m_default, default_err, default_ok := make_gt2_pulley_mesh(default_add)
	defer mesh.mesh_destroy(&m_default)
	testing.expectf(t, default_ok, "the default flange overhang must build, got %q", default_err)
	if default_ok {
		testing.expect(t, m_default.watertight, "the default-overhang pulley must stay watertight")
		testing.expectf(
			t,
			math.abs(f64(m_default.bounds_max[0]) - flange_r) < 1e-3,
			"a zero flange_add_mm must fall back to the 1.5 mm overhang (%.4f mm), got %.6f mm",
			flange_r,
			m_default.bounds_max[0],
		)
	}
}

@(test)
test_gt2_pulley_validation_and_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	pulley := pulley_test_spec()

	too_few_teeth := pulley
	too_few_teeth.teeth = GT2_PULLEY_MIN_TEETH - 1
	pulley_expect_rejected(t, too_few_teeth, alloc, "teeth below the 12 tooth floor")

	too_many_teeth := pulley
	too_many_teeth.teeth = GT2_PULLEY_MAX_TEETH + 1
	pulley_expect_rejected(t, too_many_teeth, alloc, "teeth above the 120 tooth ceiling")

	// The bore must stay strictly inside the root radius: at 20T/2 mm the root
	// radius is 5.36 mm, so a bore that reaches it leaves no tooth material.
	bore_at_root := pulley
	bore_at_root.bore_r_mm = pulley_test_root_r()
	pulley_expect_rejected(t, bore_at_root, alloc, "bore touching the root radius")

	negative_bore := pulley
	negative_bore.bore_r_mm = -2.5
	pulley_expect_rejected(t, negative_bore, alloc, "negative bore radius")

	negative_width := pulley
	negative_width.belt_width_mm = -6.0
	pulley_expect_rejected(t, negative_width, alloc, "negative belt width")

	zero_width := pulley
	zero_width.belt_width_mm = 0
	pulley_expect_rejected(t, zero_width, alloc, "zero belt width")

	negative_flange := pulley
	negative_flange.flange_t_mm = -1.2
	pulley_expect_rejected(t, negative_flange, alloc, "negative flange thickness")

	negative_flange_add := pulley
	negative_flange_add.flange_t_mm = 1.2
	negative_flange_add.flange_add_mm = -1.5
	pulley_expect_rejected(t, negative_flange_add, alloc, "negative flange overhang")

	nan_pitch := pulley
	nan_pitch.pitch_mm = math.nan_f64()
	pulley_expect_rejected(t, nan_pitch, alloc, "NaN pitch")

	// A tooth depth deeper than the tip radius cuts the whole tooth away.
	deep_tooth := pulley
	deep_tooth.teeth = GT2_PULLEY_MIN_TEETH
	deep_tooth.tooth_depth_mm = 100.0
	pulley_expect_rejected(t, deep_tooth, alloc, "tooth depth past the tip radius")

	// Accepted specs must release everything they allocate. A pts_per_tooth
	// hint outside 4..24 is clamped, not rejected, and a solid (bore-free)
	// pulley must stay closed through the bore-free cap fan.
	clamped := pulley
	clamped.pts_per_tooth = 100
	m_clamped, clamped_err, clamped_ok := make_gt2_pulley_mesh(clamped, alloc)
	testing.expectf(t, clamped_ok, "a clamped pts_per_tooth hint must still build, got %q", clamped_err)
	if clamped_ok {
		testing.expect(t, m_clamped.watertight, "the clamped tooth sampling must stay watertight")
	}
	mesh.mesh_destroy(&m_clamped)

	solid := pulley
	solid.bore_r_mm = 0
	solid.flange_t_mm = 1.2
	solid.pts_per_tooth = 0
	m_solid, solid_err, solid_ok := make_gt2_pulley_mesh(solid, alloc)
	testing.expectf(t, solid_ok, "the flanged solid pulley must build, got %q", solid_err)
	if solid_ok {
		testing.expect(t, m_solid.watertight, "the flanged solid pulley must be watertight")
		testing.expect(t, m_solid.volume_mm3 > 0, "the flanged solid pulley must have positive volume")
	}
	mesh.mesh_destroy(&m_solid)

	m_plain, plain_err, plain_ok := make_gt2_pulley_mesh(pulley, alloc)
	testing.expectf(t, plain_ok, "the 20T GT2 pulley must build under the tracking allocator, got %q", plain_err)
	if plain_ok {
		testing.expect(t, m_plain.watertight, "the 20T GT2 pulley must stay watertight under the tracking allocator")
	}
	mesh.mesh_destroy(&m_plain)
}
