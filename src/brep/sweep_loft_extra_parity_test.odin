package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Analytical parity beyond sweep_loft_test and sweep_loft_parity_test: an
// ellipse-to-square loft, a closed torus with its genus-1 Euler characteristic,
// a transported-frame helix, and the degenerate/invalid input guards. Every case
// runs its work inside one helper on a Tracking_Allocator, so the outer test can
// assert zero leaks only after the helper has run all of its own `defer`s.

// Closed loop of `count` points on the ellipse with semi-axes `a` and `b`.
slp_ellipse_loop :: proc(slp_a, slp_b: f64, slp_count: int) -> [][2]f64 {
	slp_loop := make([][2]f64, slp_count, context.temp_allocator)
	for slp_i in 0 ..< slp_count {
		slp_angle := 2 * math.PI * f64(slp_i) / f64(slp_count)
		slp_loop[slp_i] = {slp_a * math.cos(slp_angle), slp_b * math.sin(slp_angle)}
	}
	return slp_loop
}

// Closed planar circle of `slp_count` points, used as a sweep profile or a path.
slp_circle_loop :: proc(slp_radius: f64, slp_count: int) -> [][2]f64 {
	slp_loop := make([][2]f64, slp_count, context.temp_allocator)
	for slp_i in 0 ..< slp_count {
		slp_angle := 2 * math.PI * f64(slp_i) / f64(slp_count)
		slp_loop[slp_i] = {slp_radius * math.cos(slp_angle), slp_radius * math.sin(slp_angle)}
	}
	return slp_loop
}

// Open helical path: `slp_turns` revolutions of `slp_radius`, rising `slp_rise`.
slp_helix_path :: proc(slp_radius, slp_rise, slp_turns: f64, slp_count: int) -> [][3]f64 {
	slp_path := make([][3]f64, slp_count, context.temp_allocator)
	for slp_i in 0 ..< slp_count {
		slp_t := f64(slp_i) / f64(slp_count - 1)
		slp_angle := 2 * math.PI * slp_turns * slp_t
		slp_path[slp_i] = {
			slp_radius * math.cos(slp_angle),
			slp_radius * math.sin(slp_angle),
			slp_rise * slp_turns * slp_t,
		}
	}
	return slp_path
}

// Polyline length in mm: the arc length the swept volume must be proportional to.
slp_path_length :: proc(slp_polyline: [][3]f64) -> f64 {
	slp_total: f64
	for slp_i in 1 ..< len(slp_polyline) {
		slp_chord := slp_polyline[slp_i] - slp_polyline[slp_i-1]
		slp_total += math.sqrt(csg_dot(slp_chord, slp_chord))
	}
	return slp_total
}

// Ellipse (a=12, b=6) at z=0 lofted to a 16 x 16 square at z=20. The greedy
// vertex correspondence keeps the walls untwisted, so the solid must close, span
// exactly [0, 20] in Z, and land strictly between the two prism volumes: the
// cross-section area is a convex blend of 72*pi and 256 mm^2 and never constant.
slp_loft_ellipse_square_case :: proc(t: ^testing.T, slp_alloc: mem.Allocator) -> bool {
	slp_doc: ir.Document
	ir.document_init(&slp_doc, "slp ellipse to square", allocator = slp_alloc)
	defer ir.document_destroy(&slp_doc)
	defer free_all(context.temp_allocator)

	slp_ellipse := slp_ellipse_loop(12, 6, 32)
	slp_square := [][2]f64{{-8, -8}, {8, -8}, {8, 8}, {-8, 8}}
	slp_loops := [][][2]f64{slp_ellipse, slp_square}
	slp_heights := []f64{0, 20}
	m, slp_fid, slp_err := loft_profiles_mesh(
		&slp_doc,
		"slp ellipse to square",
		slp_loops,
		slp_heights,
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, slp_err.kind == .None, "ellipse to square loft failed: %s", slp_err.message)
	if slp_err.kind != .None {
		return false
	}
	testing.expect(t, m.watertight)
	testing.expect(t, slp_fid != 0)
	testing.expect_value(t, len(m.vx), 64)

	slp_z_lo, slp_z_hi := f64(m.bounds_min[2]), f64(m.bounds_max[2])
	testing.expectf(t, math.abs(slp_z_lo) < 1e-3, "loft bottom sits at z=%.6f, expected 0", slp_z_lo)
	testing.expectf(t, math.abs(slp_z_hi - 20) < 1e-3, "loft top sits at z=%.6f, expected 20", slp_z_hi)
	testing.expectf(t, math.abs((slp_z_hi - slp_z_lo) - 20) < 1e-3, "loft Z span is %.6f, expected 20", slp_z_hi - slp_z_lo)

	// Exact analytic sections: the ellipse encloses 72*pi mm^2, the square 256 mm^2.
	slp_ellipse_area := math.PI * 12 * 6
	slp_square_area := 16.0 * 16.0
	slp_prism_lo := min(slp_ellipse_area, slp_square_area) * 20
	slp_prism_hi := max(slp_ellipse_area, slp_square_area) * 20
	testing.expectf(t, m.volume_mm3 > 0, "loft volume is not positive: %.3f", m.volume_mm3)
	testing.expectf(
		t,
		m.volume_mm3 > slp_prism_lo + 1 && m.volume_mm3 < slp_prism_hi - 1,
		"loft volume %.3f outside the strictly-between prism band (%.3f, %.3f)",
		m.volume_mm3,
		slp_prism_lo,
		slp_prism_hi,
	)
	return true
}

// Torus swept from a circular r=3 section along a closed R=15 circle. Pappus gives
// the exact volume 2*pi^2*R*r^2, and a genus-1 closed surface has Euler V-E+F = 0.
slp_sweep_torus_case :: proc(t: ^testing.T, slp_alloc: mem.Allocator) -> bool {
	slp_doc: ir.Document
	ir.document_init(&slp_doc, "slp torus", allocator = slp_alloc)
	defer ir.document_destroy(&slp_doc)
	defer free_all(context.temp_allocator)

	slp_stations, slp_section_points := 48, 32
	slp_path := make([][3]f64, slp_stations, context.temp_allocator)
	for slp_ring, i in slp_circle_loop(15, slp_stations) {
		slp_path[i] = {slp_ring[0], slp_ring[1], 0}
	}
	slp_profile := slp_circle_loop(3, slp_section_points)
	m, slp_fid, slp_err := sweep_profile_along_path_mesh(
		&slp_doc,
		"slp torus",
		slp_profile,
		slp_path,
		true,
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, slp_err.kind == .None, "closed torus sweep failed: %s", slp_err.message)
	if slp_err.kind != .None {
		return false
	}
	testing.expect(t, m.watertight)
	testing.expect(t, slp_fid != 0)
	testing.expect_value(t, len(m.vx), slp_stations * slp_section_points)

	// Pappus: a closed profile whose centroid travels 2*pi*R sweeps 2*pi^2*R*r^2.
	slp_expected := 2 * math.PI * math.PI * 15 * 3 * 3
	testing.expectf(
		t,
		math.abs(m.volume_mm3 - slp_expected) < slp_expected * 0.02,
		"torus volume %.3f, Pappus %.3f",
		m.volume_mm3,
		slp_expected,
	)

	// Import the same triangles into the half-edge structure: a closed genus-1
	// surface must weld with no boundary and no non-manifold edge, and its Euler
	// characteristic is 0 = V - E + F (equivalently genus (2 - 0) / 2 = 1).
	slp_brep: HE_BRep
	he_init(&slp_brep, slp_alloc)
	defer he_destroy(&slp_brep)
	slp_ok, slp_open, slp_non_manifold := he_from_mesh(&slp_brep, &m)
	testing.expect(t, slp_ok)
	testing.expect_value(t, slp_open, 0)
	testing.expect_value(t, slp_non_manifold, 0)
	slp_v, slp_e, slp_f := len(slp_brep.verts), len(slp_brep.edges), len(slp_brep.faces)
	slp_euler := slp_v - slp_e + slp_f
	testing.expectf(t, slp_euler == 0, "Euler V-E+F = %d - %d + %d = %d, expected 0 for genus 1", slp_v, slp_e, slp_f, slp_euler)
	testing.expect_value(t, he_validate(&slp_brep).euler_chi, 0)
	return true
}

// Open helix: a circular r=2 section transported along a curved path of chord
// length L. The rotated-minimizing frame keeps every ring perpendicular and at
// radius r, so the volume tracks pi*r^2*L and the surface closes only at the ends.
slp_sweep_helix_case :: proc(t: ^testing.T, slp_alloc: mem.Allocator) -> bool {
	slp_doc: ir.Document
	ir.document_init(&slp_doc, "slp helix", allocator = slp_alloc)
	defer ir.document_destroy(&slp_doc)
	defer free_all(context.temp_allocator)

	slp_radius, slp_section_points := 2.0, 32
	slp_path := slp_helix_path(20, 30, 2, 120)
	slp_profile := slp_circle_loop(slp_radius, slp_section_points)
	m, slp_fid, slp_err := sweep_profile_along_path_mesh(
		&slp_doc,
		"slp helix",
		slp_profile,
		slp_path,
		false,
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, slp_err.kind == .None, "helical sweep failed: %s", slp_err.message)
	if slp_err.kind != .None {
		return false
	}
	testing.expect(t, m.watertight)
	testing.expect(t, slp_fid != 0)
	testing.expect_value(t, len(m.vx), len(slp_path) * slp_section_points)
	testing.expectf(t, m.volume_mm3 > 0, "helical sweep volume is not positive: %.3f", m.volume_mm3)

	slp_length := slp_path_length(slp_path)
	slp_expected := math.PI * slp_radius * slp_radius * slp_length
	testing.expectf(
		t,
		math.abs(m.volume_mm3 - slp_expected) < slp_expected * 0.025,
		"helical volume %.3f, pi*r^2*L %.3f (L = %.3f mm)",
		m.volume_mm3,
		slp_expected,
		slp_length,
	)

	// A flipped or drifting frame would move ring vertices off the section radius.
	slp_worst_radius_err: f64
	for slp_origin, i in slp_path {
		for j in 0 ..< slp_section_points {
			slp_k := i * slp_section_points + j
			slp_offset := [3]f64{f64(m.vx[slp_k]), f64(m.vy[slp_k]), f64(m.vz[slp_k])} - slp_origin
			slp_worst_radius_err = max(
				slp_worst_radius_err,
				math.abs(math.sqrt(csg_dot(slp_offset, slp_offset)) - slp_radius),
			)
		}
	}
	testing.expectf(
		t,
		slp_worst_radius_err < 1e-3,
		"transported frame drifted by %.6f mm off the section radius",
		slp_worst_radius_err,
	)
	return true
}

// Every rejected input must report a non-empty, feature-naming error, publish no
// feature or provenance, and leave no allocation behind.
slp_sweep_loft_guard_case :: proc(t: ^testing.T, slp_alloc: mem.Allocator) -> bool {
	slp_doc: ir.Document
	ir.document_init(&slp_doc, "slp guards", allocator = slp_alloc)
	defer ir.document_destroy(&slp_doc)
	defer free_all(context.temp_allocator)

	slp_tri := [][2]f64{{0, 0}, {4, 0}, {0, 4}}
	// Two vertices cannot bound an area, and three collinear ones collapse to zero.
	slp_short := [][2]f64{{0, 0}, {4, 0}}
	slp_flat := [][2]f64{{0, 0}, {2, 0}, {4, 0}}
	slp_nan_profile := [][2]f64{{0, 0}, {4, 0}, {math.nan_f64(), 4}}
	slp_path := [][3]f64{{0, 0, 0}, {0, 0, 10}}
	slp_finite_profile := slp_tri

	// Fewer than two loft stations.
	slp_one, slp_one_f, slp_one_err := loft_profiles_mesh(
		&slp_doc,
		"one station",
		[][][2]f64{slp_tri},
		[]f64{0},
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&slp_one)
	testing.expectf(
		t,
		slp_one_err.kind != .None && slp_one_f == 0 && len(slp_one_err.message) > 0,
		"a single loft station must be rejected with an actionable error",
	)

	// Fewer than three section vertices.
	slp_two, slp_two_f, slp_two_err := loft_profiles_mesh(
		&slp_doc,
		"two point section",
		[][][2]f64{slp_short, slp_short},
		[]f64{0, 10},
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&slp_two)
	testing.expectf(
		t,
		slp_two_err.kind != .None && slp_two_f == 0 && len(slp_two_err.message) > 0,
		"a two-vertex loft section must be rejected with an actionable error",
	)

	// Zero-area (collinear) loft section.
	slp_collinear, slp_collinear_f, slp_collinear_err := loft_profiles_mesh(
		&slp_doc,
		"collinear section",
		[][][2]f64{slp_tri, slp_flat},
		[]f64{0, 10},
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&slp_collinear)
	testing.expectf(
		t,
		slp_collinear_err.kind != .None && slp_collinear_f == 0 && len(slp_collinear_err.message) > 0,
		"a zero-area loft section must be rejected with an actionable error",
	)

	// Zero-length sweep path (both stations coincide).
	slp_double := [][3]f64{{2, 3, 4}, {2, 3, 4}}
	slp_zero_path, slp_zero_f, slp_zero_err := sweep_profile_along_path_mesh(
		&slp_doc,
		"zero length path",
		slp_finite_profile,
		slp_double,
		false,
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&slp_zero_path)
	testing.expectf(
		t,
		slp_zero_err.kind != .None && slp_zero_f == 0 && len(slp_zero_err.message) > 0,
		"a repeated sweep station must be rejected with an actionable error",
	)

	// NaN station on the path.
	slp_nan_path := [][3]f64{{0, 0, 0}, {math.nan_f64(), 0, 10}}
	slp_nan_station, slp_nan_f, slp_nan_err := sweep_profile_along_path_mesh(
		&slp_doc,
		"nan station",
		slp_finite_profile,
		slp_nan_path,
		false,
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&slp_nan_station)
	testing.expectf(
		t,
		slp_nan_err.kind != .None && slp_nan_f == 0 && len(slp_nan_err.message) > 0,
		"a NaN sweep station must be rejected with an actionable error",
	)

	// Non-finite station built at runtime so the check is not folded away.
	slp_one_f64, slp_zero_f64 := f64(1), f64(0)
	slp_inf := slp_one_f64 / slp_zero_f64
	slp_inf_path := [][3]f64{{0, 0, 0}, {slp_inf, 0, 10}}
	slp_inf_station, slp_inf_f, slp_inf_err := sweep_profile_along_path_mesh(
		&slp_doc,
		"infinite station",
		slp_finite_profile,
		slp_inf_path,
		false,
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&slp_inf_station)
	testing.expectf(
		t,
		slp_inf_err.kind != .None && slp_inf_f == 0 && len(slp_inf_err.message) > 0,
		"an infinite sweep station must be rejected with an actionable error",
	)

	// NaN point inside the sweep profile itself.
	slp_nan_section, slp_nan_section_f, slp_nan_section_err := sweep_profile_along_path_mesh(
		&slp_doc,
		"nan profile",
		slp_nan_profile,
		slp_path,
		false,
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&slp_nan_section)
	testing.expectf(
		t,
		slp_nan_section_err.kind != .None && slp_nan_section_f == 0 && len(slp_nan_section_err.message) > 0,
		"a NaN sweep profile point must be rejected with an actionable error",
	)

	// Fewer than three profile vertices on the sweep side as well.
	slp_two_section, slp_two_section_f, slp_two_section_err := sweep_profile_along_path_mesh(
		&slp_doc,
		"two point profile",
		slp_short,
		slp_path,
		false,
		ir.DEFAULT_TOLERANCE,
		slp_alloc,
	)
	defer mesh.mesh_destroy(&slp_two_section)
	testing.expectf(
		t,
		slp_two_section_err.kind != .None && slp_two_section_f == 0 && len(slp_two_section_err.message) > 0,
		"a two-vertex sweep profile must be rejected with an actionable error",
	)

	// Rejected calls must publish nothing: no feature, no provenance, no inputs.
	testing.expect_value(t, len(slp_doc.features), 0)
	testing.expect_value(t, len(slp_doc.provenance), 0)
	testing.expect_value(t, len(slp_doc.prov_in_ids), 0)
	return true
}

@(test)
test_slp_loft_ellipse_to_square_watertight_and_bounds :: proc(t: ^testing.T) {
	slp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&slp_tracker, context.allocator)
	slp_alloc := mem.tracking_allocator(&slp_tracker)
	slp_ok := slp_loft_ellipse_square_case(t, slp_alloc)
	testing.expect(t, slp_ok)
	testing.expect_value(t, len(slp_tracker.allocation_map), 0)
	testing.expect_value(t, len(slp_tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&slp_tracker)
}

@(test)
test_slp_sweep_closed_torus_pappus_and_euler :: proc(t: ^testing.T) {
	slp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&slp_tracker, context.allocator)
	slp_alloc := mem.tracking_allocator(&slp_tracker)
	slp_ok := slp_sweep_torus_case(t, slp_alloc)
	testing.expect(t, slp_ok)
	testing.expect_value(t, len(slp_tracker.allocation_map), 0)
	testing.expect_value(t, len(slp_tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&slp_tracker)
}

@(test)
test_slp_sweep_open_helical_rmf_volume :: proc(t: ^testing.T) {
	slp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&slp_tracker, context.allocator)
	slp_alloc := mem.tracking_allocator(&slp_tracker)
	slp_ok := slp_sweep_helix_case(t, slp_alloc)
	testing.expect(t, slp_ok)
	testing.expect_value(t, len(slp_tracker.allocation_map), 0)
	testing.expect_value(t, len(slp_tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&slp_tracker)
}

@(test)
test_slp_sweep_loft_degenerate_and_invalid_guards :: proc(t: ^testing.T) {
	slp_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&slp_tracker, context.allocator)
	slp_alloc := mem.tracking_allocator(&slp_tracker)
	slp_ok := slp_sweep_loft_guard_case(t, slp_alloc)
	testing.expect(t, slp_ok)
	testing.expect_value(t, len(slp_tracker.allocation_map), 0)
	testing.expect_value(t, len(slp_tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&slp_tracker)
}
