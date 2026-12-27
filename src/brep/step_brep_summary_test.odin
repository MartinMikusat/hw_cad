package brep

import "core:mem"
import "core:strings"
import "core:testing"

import "hwcad:step_brep"
import p21 "hwcad:step_p21"

@(private = "file")
sbs_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "sbs: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "sbs: bad free of %v from %v", entry.memory, entry.location)
	}
	testing.expectf(t, len(track.allocation_map) == 0, "sbs: %v outstanding allocations", len(track.allocation_map))
	testing.expectf(t, len(track.bad_free_array) == 0, "sbs: %v bad frees", len(track.bad_free_array))
}

@(private = "file")
sbs_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
sbs_expect_summary_matches :: proc(
	t: ^testing.T,
	tag: string,
	got: STEP_Analytic_Summary,
	want: step_brep.Summary,
) -> bool {
	ok := true
	if got.advanced_faces != want.advanced_faces {
		testing.expectf(
			t,
			false,
			"%s: advanced_faces: summarize_step_brep=%v step_brep.summarize=%v",
			tag,
			got.advanced_faces,
			want.advanced_faces,
		)
		ok = false
	}
	if got.closed_shells != want.closed_shells {
		testing.expectf(
			t,
			false,
			"%s: closed_shells: summarize_step_brep=%v step_brep.summarize=%v",
			tag,
			got.closed_shells,
			want.closed_shells,
		)
		ok = false
	}
	if got.manifold_solids != want.manifold_solids {
		testing.expectf(
			t,
			false,
			"%s: manifold_solids: summarize_step_brep=%v step_brep.summarize=%v",
			tag,
			got.manifold_solids,
			want.manifold_solids,
		)
		ok = false
	}
	if got.planes != want.planes {
		testing.expectf(
			t,
			false,
			"%s: planes: summarize_step_brep=%v step_brep.summarize=%v",
			tag,
			got.planes,
			want.planes,
		)
		ok = false
	}
	if got.cylinders != want.cylinders {
		testing.expectf(
			t,
			false,
			"%s: cylinders: summarize_step_brep=%v step_brep.summarize=%v",
			tag,
			got.cylinders,
			want.cylinders,
		)
		ok = false
	}
	if got.cones != want.cones {
		testing.expectf(
			t,
			false,
			"%s: cones: summarize_step_brep=%v step_brep.summarize=%v",
			tag,
			got.cones,
			want.cones,
		)
		ok = false
	}
	if got.spheres != want.spheres {
		testing.expectf(
			t,
			false,
			"%s: spheres: summarize_step_brep=%v step_brep.summarize=%v",
			tag,
			got.spheres,
			want.spheres,
		)
		ok = false
	}
	if got.tori != want.tori {
		testing.expectf(
			t,
			false,
			"%s: tori: summarize_step_brep=%v step_brep.summarize=%v",
			tag,
			got.tori,
			want.tori,
		)
		ok = false
	}
	return ok
}

@(private = "file")
sbs_parse_and_compare :: proc(
	t: ^testing.T,
	tag: string,
	step: string,
	alloc: mem.Allocator,
) -> (summary: STEP_Analytic_Summary, parsed: bool) {
	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, false
	}

	summary = summarize_step_brep(&f)
	want := step_brep.summarize(&f)
	_ = sbs_expect_summary_matches(t, tag, summary, want)
	testing.expectf(
		t,
		step_brep_summary_is_pure_analytic(summary),
		"%s: summary must be pure analytic (advanced_faces=%v bspline_surfaces=%v)",
		tag,
		summary.advanced_faces,
		summary.bspline_surfaces,
	)
	return summary, true
}

@(private = "file")
sbs_expect_step_export :: proc(
	t: ^testing.T,
	tag: string,
	step: string,
	made: bool,
	alloc: mem.Allocator,
) {
	defer sbs_free_step(step, alloc)
	testing.expectf(t, made, "%s: exporter rejected valid input", tag)
	if !made {
		return
	}
	sbs_parse_and_compare(t, tag, step, alloc)
}

@(private = "file")
sbs_expect_zero_summary :: proc(t: ^testing.T, tag: string, s: STEP_Analytic_Summary) {
	testing.expectf(t, s.advanced_faces == 0, "%s: advanced_faces=%v, want 0", tag, s.advanced_faces)
	testing.expectf(t, s.closed_shells == 0, "%s: closed_shells=%v, want 0", tag, s.closed_shells)
	testing.expectf(t, s.manifold_solids == 0, "%s: manifold_solids=%v, want 0", tag, s.manifold_solids)
	testing.expectf(t, s.planes == 0, "%s: planes=%v, want 0", tag, s.planes)
	testing.expectf(t, s.cylinders == 0, "%s: cylinders=%v, want 0", tag, s.cylinders)
	testing.expectf(t, s.cones == 0, "%s: cones=%v, want 0", tag, s.cones)
	testing.expectf(t, s.spheres == 0, "%s: spheres=%v, want 0", tag, s.spheres)
	testing.expectf(t, s.tori == 0, "%s: tori=%v, want 0", tag, s.tori)
	testing.expectf(t, s.bspline_surfaces == 0, "%s: bspline_surfaces=%v, want 0", tag, s.bspline_surfaces)
}

@(test)
test_sbs_all_six_ap242_primitives_match_step_brep :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		sbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	box_step, box_ok := export_analytic_box_step("sbs_box", {0, 0, 0}, {40, 20, 10}, alloc)
	sbs_expect_step_export(t, "box", box_step, box_ok, alloc)

	cylinder_step, cylinder_ok := export_analytic_cylinder_step("sbs_cylinder", {0, 0, 0}, 8, 20, alloc)
	sbs_expect_step_export(t, "cylinder", cylinder_step, cylinder_ok, alloc)

	sphere_step, sphere_ok := export_analytic_sphere_step("sbs_sphere", {5, -3, 2}, 10, alloc)
	sbs_expect_step_export(t, "sphere", sphere_step, sphere_ok, alloc)

	cone_step, cone_ok := export_analytic_cone_step("sbs_cone", {0, 0, 0}, 10, 20, alloc)
	sbs_expect_step_export(t, "cone", cone_step, cone_ok, alloc)

	frustum_step, frustum_ok := export_analytic_frustum_step("sbs_frustum", {0, 0, 0}, 12, 5, 15, alloc)
	sbs_expect_step_export(t, "frustum", frustum_step, frustum_ok, alloc)

	torus_step, torus_ok := export_analytic_torus_step("sbs_torus", {0, 0, 0}, 12, 4, alloc)
	sbs_expect_step_export(t, "torus", torus_step, torus_ok, alloc)

	box_hole_step, box_hole_ok := export_analytic_box_with_hole_step(
		"sbs_box_hole",
		{0, 0, 0},
		{40, 30, 10},
		{20, 15},
		5,
		alloc,
	)
	sbs_expect_step_export(t, "box-hole", box_hole_step, box_hole_ok, alloc)
}

@(test)
test_sbs_nema17_five_hole_plate :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		sbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	PLATE :: 42.3
	THICK :: 5.0
	CENTER :: 21.15
	OFFSET :: 15.5
	M3_R :: 1.6
	BORE_R :: 11.1

	holes := [5]TBRep_Hole{
		{{CENTER - OFFSET, CENTER - OFFSET}, M3_R},
		{{CENTER + OFFSET, CENTER - OFFSET}, M3_R},
		{{CENTER + OFFSET, CENTER + OFFSET}, M3_R},
		{{CENTER - OFFSET, CENTER + OFFSET}, M3_R},
		{{CENTER, CENTER}, BORE_R},
	}

	s, err, made := tbrep_make_plate_with_holes(
		"sbs_nema17",
		{0, 0, 0},
		{PLATE, PLATE, THICK},
		holes[:],
		32,
		alloc,
	)
	testing.expectf(t, made, "nema17: tbrep_make_plate_with_holes failed: %s", err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	step, exported := export_tbrep_solid_step(&s, alloc)
	defer sbs_free_step(step, alloc)
	testing.expectf(t, exported, "nema17: export_tbrep_solid_step failed")
	if !exported {
		return
	}

	got, parsed := sbs_parse_and_compare(t, "nema17", step, alloc)
	if !parsed {
		return
	}
	testing.expectf(t, got.advanced_faces == 11, "nema17: advanced_faces=%v, want 11", got.advanced_faces)
	testing.expectf(t, got.planes == 6, "nema17: planes=%v, want 6", got.planes)
	testing.expectf(t, got.cylinders == 5, "nema17: cylinders=%v, want 5", got.cylinders)
	testing.expectf(t, got.closed_shells == 1, "nema17: closed_shells=%v, want 1", got.closed_shells)
	testing.expectf(t, got.manifold_solids == 1, "nema17: manifold_solids=%v, want 1", got.manifold_solids)
	testing.expectf(
		t,
		step_brep_summary_is_pure_analytic(got),
		"nema17: summary must be pure analytic (advanced_faces=%v bspline_surfaces=%v)",
		got.advanced_faces,
		got.bspline_surfaces,
	)
}

@(test)
test_sbs_format_nonempty_and_clean :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		sbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	summary := STEP_Analytic_Summary{
		advanced_faces = 11,
		closed_shells = 1,
		manifold_solids = 1,
		planes = 6,
		cylinders = 5,
		cones = 1,
		spheres = 2,
		tori = 3,
		bspline_surfaces = 4,
	}
	formatted := format_step_brep_summary(summary, alloc)
	defer delete(formatted, alloc)

	testing.expectf(t, len(formatted) > 0, "format_step_brep_summary returned an empty summary")
	testing.expectf(t, strings.contains(formatted, "advanced_faces=11"), "summary missing advanced_faces count: %s", formatted)
	testing.expectf(t, strings.contains(formatted, "closed_shells=1"), "summary missing closed_shells count: %s", formatted)
	testing.expectf(t, strings.contains(formatted, "manifold_solids=1"), "summary missing manifold_solids count: %s", formatted)
	testing.expectf(t, strings.contains(formatted, "planes=6"), "summary missing planes count: %s", formatted)
	testing.expectf(t, strings.contains(formatted, "cylinders=5"), "summary missing cylinders count: %s", formatted)
	testing.expectf(t, strings.contains(formatted, "cones=1"), "summary missing cones count: %s", formatted)
	testing.expectf(t, strings.contains(formatted, "spheres=2"), "summary missing spheres count: %s", formatted)
	testing.expectf(t, strings.contains(formatted, "tori=3"), "summary missing tori count: %s", formatted)
	testing.expectf(t, strings.contains(formatted, "bspline_surfaces=4"), "summary missing bspline_surfaces count: %s", formatted)
}

@(test)
test_sbs_nil_and_empty_file_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		sbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nil_summary := summarize_step_brep(nil)
	sbs_expect_zero_summary(t, "nil", nil_summary)
	testing.expectf(
		t,
		!step_brep_summary_is_pure_analytic(nil_summary),
		"nil: is_pure_analytic must be false for an empty summary",
	)

	empty: p21.File
	empty_summary := summarize_step_brep(&empty)
	sbs_expect_zero_summary(t, "empty", empty_summary)
	testing.expectf(
		t,
		!step_brep_summary_is_pure_analytic(empty_summary),
		"empty: is_pure_analytic must be false for an empty file",
	)
	empty_reference := step_brep.summarize(&empty)
	_ = sbs_expect_summary_matches(t, "empty", empty_summary, empty_reference)
}
