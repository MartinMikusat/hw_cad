package brep

import "core:math"
import "core:mem"
import "core:testing"

// Role:   Regression tests for tbrep_validate_solid (TBRep_Validation_Report):
//         every analytic primitive validates, the NEMA-17 rounded five-hole plate
//         reports 10 hole loops, nil/empty solids are rejected with a message,
//         and each frame / UV domain / loop / finiteness / radius / NURBS defect
//         trips its dedicated counter.
// Wiring: Builders -> tbrep_validate_solid -> TBRep_Validation_Report.
// Note:   Every @(test) owns one mem.Tracking_Allocator; the deferred check runs
//         after all solids have been destroyed and asserts 0 leaks / bad frees.

@(private = "file")
tbv_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbv: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbv: bad free of %v allocated at %v", entry.memory, entry.location)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

@(private = "file")
tbv_expect_valid :: proc(t: ^testing.T, s: ^TBRep_Solid, want_faces: int, tag: string) {
	rep := tbrep_validate_solid(s)
	testing.expectf(t, rep.valid, "%s: expected valid solid, got message: %v", tag, rep.message)
	testing.expectf(t, rep.face_count == want_faces, "%s: face_count = %d, want %d", tag, rep.face_count, want_faces)
}

@(private = "file")
tbv_expect_invalid :: proc(t: ^testing.T, s: ^TBRep_Solid, tag: string) -> TBRep_Validation_Report {
	rep := tbrep_validate_solid(s)
	testing.expectf(t, !rep.valid, "%s: expected invalid solid, but it validated", tag)
	testing.expectf(t, len(rep.message) > 0, "%s: expected a non-empty diagnostic message", tag)
	return rep
}

@(test)
test_tbv_all_analytic_primitives_valid :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbv_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	{
		s, ok := tbrep_make_box("tbv_box", {0, 0, 0}, {10, 20, 30}, alloc)
		testing.expectf(t, ok, "tbv_box: builder rejected valid box")
		if ok {
			defer tbrep_destroy(&s)
			tbv_expect_valid(t, &s, 6, "tbv_box")
		}
	}
	{
		s, ok := tbrep_make_cylinder("tbv_cylinder", {0, 0, 0}, 5, 10, 32, alloc)
		testing.expectf(t, ok, "tbv_cylinder: builder rejected valid cylinder")
		if ok {
			defer tbrep_destroy(&s)
			tbv_expect_valid(t, &s, 3, "tbv_cylinder")
		}
	}
	{
		s, ok := tbrep_make_sphere("tbv_sphere", {0, 0, 0}, 5, alloc)
		testing.expectf(t, ok, "tbv_sphere: builder rejected valid sphere")
		if ok {
			defer tbrep_destroy(&s)
			tbv_expect_valid(t, &s, 1, "tbv_sphere")
		}
	}
	{
		s, ok := tbrep_make_cone("tbv_cone", {0, 0, 0}, 5, 10, 32, alloc)
		testing.expectf(t, ok, "tbv_cone: builder rejected valid cone")
		if ok {
			defer tbrep_destroy(&s)
			tbv_expect_valid(t, &s, 2, "tbv_cone")
		}
	}
	{
		s, ok := tbrep_make_frustum("tbv_frustum", {0, 0, 0}, 5, 2, 10, 32, alloc)
		testing.expectf(t, ok, "tbv_frustum: builder rejected valid frustum")
		if ok {
			defer tbrep_destroy(&s)
			tbv_expect_valid(t, &s, 3, "tbv_frustum")
		}
	}
	{
		s, ok := tbrep_make_torus("tbv_torus", {0, 0, 0}, 10, 2, alloc)
		testing.expectf(t, ok, "tbv_torus: builder rejected valid torus")
		if ok {
			defer tbrep_destroy(&s)
			tbv_expect_valid(t, &s, 1, "tbv_torus")
		}
	}
}

@(test)
test_tbv_nema17_rounded_five_hole_plate_valid :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbv_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	PLATE :: 42.3
	THICK :: 5.0
	HALF :: PLATE * 0.5
	OFFSET :: 15.5
	M3_R :: 1.6
	BORE_R :: 11.1

	holes := [5]TBRep_Hole{
		{center = {HALF + OFFSET, HALF + OFFSET}, radius = M3_R},
		{center = {HALF - OFFSET, HALF + OFFSET}, radius = M3_R},
		{center = {HALF - OFFSET, HALF - OFFSET}, radius = M3_R},
		{center = {HALF + OFFSET, HALF - OFFSET}, radius = M3_R},
		{center = {HALF, HALF}, radius = BORE_R},
	}

	s, err, made := tbrep_make_rounded_plate_with_holes(
		"tbv_nema17",
		{0, 0, 0},
		PLATE,
		PLATE,
		THICK,
		3.0,
		holes[:],
		12,
		32,
		alloc,
	)
	testing.expectf(t, made, "tbv_nema17: builder rejected the plate: %v", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	rep := tbrep_validate_solid(&s)
	testing.expectf(t, rep.valid, "tbv_nema17: expected valid plate, got message: %v", rep.message)
	testing.expect_value(t, rep.hole_count, 10)
	testing.expect_value(t, rep.degenerate_loops, 0)
	testing.expect_value(t, rep.non_unit_frames, 0)
	testing.expect_value(t, rep.non_finite_values, 0)
	testing.expect_value(t, rep.invalid_radii, 0)
}

@(test)
test_tbv_nil_and_empty_solid :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbv_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	rep_nil := tbrep_validate_solid(nil)
	testing.expectf(t, !rep_nil.valid, "nil solid must report valid == false")
	testing.expectf(t, len(rep_nil.message) > 0, "nil solid must report a non-empty message")

	empty: TBRep_Solid
	tbrep_init(&empty, "tbv_empty", alloc)
	defer tbrep_destroy(&empty)

	rep_empty := tbrep_validate_solid(&empty)
	testing.expectf(t, !rep_empty.valid, "empty solid must report valid == false")
	testing.expectf(t, len(rep_empty.message) > 0, "empty solid must report a non-empty message")
	testing.expect_value(t, rep_empty.face_count, 0)
}

@(test)
test_tbv_frame_and_domain_defects :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbv_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// Non-unit z_dir.
	{
		s, ok := tbrep_make_box("tbv_bad_zdir", {0, 0, 0}, {10, 10, 10}, alloc)
		testing.expectf(t, ok, "tbv_bad_zdir: box builder failed")
		if ok {
			defer tbrep_destroy(&s)
			s.faces[0].analytic.frame.z_dir = {2, 0, 0}
			rep := tbv_expect_invalid(t, &s, "tbv_bad_zdir")
			testing.expectf(t, rep.non_unit_frames > 0, "tbv_bad_zdir: non_unit_frames = %d, want > 0", rep.non_unit_frames)
		}
	}

	// Non-orthogonal x_dir relative to z_dir.
	{
		s, ok := tbrep_make_box("tbv_bad_xdir", {0, 0, 0}, {10, 10, 10}, alloc)
		testing.expectf(t, ok, "tbv_bad_xdir: box builder failed")
		if ok {
			defer tbrep_destroy(&s)
			s.faces[0].analytic.frame.x_dir = {0, 0, 1}
			rep := tbv_expect_invalid(t, &s, "tbv_bad_xdir")
			testing.expectf(t, rep.non_unit_frames > 0, "tbv_bad_xdir: non_unit_frames = %d, want > 0", rep.non_unit_frames)
		}
	}

	// Degenerate UV domain (u_max == u_min).
	{
		s, ok := tbrep_make_box("tbv_bad_uv", {0, 0, 0}, {10, 10, 10}, alloc)
		testing.expectf(t, ok, "tbv_bad_uv: box builder failed")
		if ok {
			defer tbrep_destroy(&s)
			s.faces[0].u_max = s.faces[0].u_min
			rep := tbv_expect_invalid(t, &s, "tbv_bad_uv")
			testing.expectf(t, rep.non_unit_frames > 0, "tbv_bad_uv: non_unit_frames = %d, want > 0", rep.non_unit_frames)
		}
	}

	// Trim loop with fewer than 3 UV points.
	{
		s, ok := tbrep_make_box("tbv_bad_loop", {0, 0, 0}, {10, 10, 10}, alloc)
		testing.expectf(t, ok, "tbv_bad_loop: box builder failed")
		if ok {
			defer tbrep_destroy(&s)
			old_pts := s.faces[0].loops[0].uv_pts
			p0 := old_pts[0]
			p1 := old_pts[1]
			delete(old_pts, s.allocator)
			pts := make([][2]f64, 2, s.allocator)
			pts[0] = p0
			pts[1] = p1
			s.faces[0].loops[0].uv_pts = pts
			rep := tbv_expect_invalid(t, &s, "tbv_bad_loop")
			testing.expectf(t, rep.degenerate_loops > 0, "tbv_bad_loop: degenerate_loops = %d, want > 0", rep.degenerate_loops)
		}
	}

	// NaN origin.
	{
		s, ok := tbrep_make_box("tbv_bad_origin", {0, 0, 0}, {10, 10, 10}, alloc)
		testing.expectf(t, ok, "tbv_bad_origin: box builder failed")
		if ok {
			defer tbrep_destroy(&s)
			s.faces[0].analytic.frame.origin = {math.nan_f64(), 0, 0}
			rep := tbv_expect_invalid(t, &s, "tbv_bad_origin")
			testing.expectf(t, rep.non_finite_values > 0, "tbv_bad_origin: non_finite_values = %d, want > 0", rep.non_finite_values)
		}
	}
}

@(test)
test_tbv_invalid_radii_and_bad_nurbs_index :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbv_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// Cylinder radius 0.
	{
		s, ok := tbrep_make_cylinder("tbv_bad_cylinder_r", {0, 0, 0}, 5, 10, 32, alloc)
		testing.expectf(t, ok, "tbv_bad_cylinder_r: cylinder builder failed")
		if ok {
			defer tbrep_destroy(&s)
			for &f in s.faces {
				if f.analytic.kind == .Cylinder {
					f.analytic.radius = 0
					break
				}
			}
			rep := tbv_expect_invalid(t, &s, "tbv_bad_cylinder_r")
			testing.expectf(t, rep.invalid_radii > 0, "tbv_bad_cylinder_r: invalid_radii = %d, want > 0", rep.invalid_radii)
		}
	}

	// Torus minor_r >= major_r.
	{
		s, ok := tbrep_make_torus("tbv_bad_torus_r", {0, 0, 0}, 10, 2, alloc)
		testing.expectf(t, ok, "tbv_bad_torus_r: torus builder failed")
		if ok {
			defer tbrep_destroy(&s)
			for &f in s.faces {
				if f.analytic.kind == .Torus {
					f.analytic.radius_minor = f.analytic.radius
					break
				}
			}
			rep := tbv_expect_invalid(t, &s, "tbv_bad_torus_r")
			testing.expectf(t, rep.invalid_radii > 0, "tbv_bad_torus_r: invalid_radii = %d, want > 0", rep.invalid_radii)
		}
	}

	// Cone semi_angle at pi/2.
	{
		s, ok := tbrep_make_frustum("tbv_bad_cone_angle", {0, 0, 0}, 5, 2, 10, 32, alloc)
		testing.expectf(t, ok, "tbv_bad_cone_angle: frustum builder failed")
		if ok {
			defer tbrep_destroy(&s)
			for &f in s.faces {
				if f.analytic.kind == .Cone {
					f.analytic.semi_angle = math.PI * 0.5
					break
				}
			}
			rep := tbv_expect_invalid(t, &s, "tbv_bad_cone_angle")
			testing.expectf(t, rep.invalid_radii > 0, "tbv_bad_cone_angle: invalid_radii = %d, want > 0", rep.invalid_radii)
		}
	}

	// NURBS face with out-of-range nurbs_index.
	{
		s, ok := tbrep_make_box("tbv_bad_nurbs", {0, 0, 0}, {10, 10, 10}, alloc)
		testing.expectf(t, ok, "tbv_bad_nurbs: box builder failed")
		if ok {
			defer tbrep_destroy(&s)
			s.faces[0].surf_kind = .NURBS
			s.faces[0].nurbs_index = 99
			tbv_expect_invalid(t, &s, "tbv_bad_nurbs")
		}
	}
}
