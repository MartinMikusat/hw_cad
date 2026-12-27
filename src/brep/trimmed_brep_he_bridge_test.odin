package brep

import "core:mem"
import "core:testing"

// Role:   Leak-tracked regression tests for the trimmed B-Rep -> half-edge bridge
//         (tbrep_to_halfedge / tbrep_euler_check): genus 0, genus 1, genus 2, and guards.
// Wiring: Package-local tests; every test runs under mem.Tracking_Allocator and asserts
//         zero outstanding allocations and zero bad frees after every solid/HE_BRep is freed.

@(private = "file")
tbhe_begin_tracking :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

@(private = "file")
tbhe_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	for _, leak in tracker.allocation_map {
		testing.expectf(t, false, "leaked %v bytes at %v", leak.size, leak.location)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(private = "file")
tbhe_expect_euler :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	want_chi: int,
	want_genus: int,
	label: string,
	alloc: mem.Allocator,
) {
	summary := tbrep_euler_check(s, 16, 1e-4, alloc)
	testing.expectf(t, summary.valid, "%s: expected a valid half-edge mesh: %s", label, summary.message)
	testing.expectf(
		t,
		summary.euler_chi == want_chi,
		"%s: Euler characteristic %d, want %d (V=%d E=%d F=%d; %s)",
		label,
		summary.euler_chi,
		want_chi,
		summary.vertices,
		summary.edges,
		summary.faces,
		summary.message,
	)
	testing.expectf(
		t,
		summary.genus == want_genus,
		"%s: genus %d, want %d (chi=%d; %s)",
		label,
		summary.genus,
		want_genus,
		summary.euler_chi,
		summary.message,
	)
}

@(test)
test_tbhe_genus_zero_solids :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbhe_begin_tracking(&tracker)
	defer {
		tbhe_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	box, box_ok := tbrep_make_box("tbhe_box", {0, 0, 0}, {20, 12, 6}, alloc)
	testing.expect(t, box_ok, "tbhe_box: tbrep_make_box must build a solid")
	if box_ok {
		defer tbrep_destroy(&box)
		tbhe_expect_euler(t, &box, 2, 0, "tbhe_box", alloc)
	}

	chamfered, chamfered_ok := tbrep_make_chamfered_plate("tbhe_chamfered", {0, 0, 0}, 40, 30, 6, 2, alloc)
	testing.expect(t, chamfered_ok, "tbhe_chamfered: tbrep_make_chamfered_plate must build a solid")
	if chamfered_ok {
		defer tbrep_destroy(&chamfered)
		tbhe_expect_euler(t, &chamfered, 2, 0, "tbhe_chamfered", alloc)
	}

	bracket, bracket_ok := tbrep_make_l_bracket("tbhe_l_bracket", {0, 0, 0}, 20, 30, 25, 4, alloc)
	testing.expect(t, bracket_ok, "tbhe_l_bracket: tbrep_make_l_bracket must build a solid")
	if bracket_ok {
		defer tbrep_destroy(&bracket)
		tbhe_expect_euler(t, &bracket, 2, 0, "tbhe_l_bracket", alloc)
	}

	pocket, pocket_err, pocket_ok := tbrep_make_pocket_plate(
		"tbhe_pocket",
		{0, 0, 0},
		{40, 30, 10},
		{10, 10},
		{20, 10},
		4,
		alloc,
	)
	testing.expectf(t, pocket_ok, "tbhe_pocket: tbrep_make_pocket_plate must build a solid: %s", pocket_err)
	if pocket_ok {
		defer tbrep_destroy(&pocket)
		tbhe_expect_euler(t, &pocket, 2, 0, "tbhe_pocket", alloc)
	}
}

@(test)
test_tbhe_genus_one_solids :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbhe_begin_tracking(&tracker)
	defer {
		tbhe_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// Segment counts match the default grid_res=16 so the cap rims and cylinder rims
	// sample the same angles and weld into one closed manifold.
	tube, tube_ok := tbrep_make_tube("tbhe_tube", {0, 0, 0}, 12, 6, 20, 16, alloc)
	testing.expect(t, tube_ok, "tbhe_tube: tbrep_make_tube must build a solid")
	if tube_ok {
		defer tbrep_destroy(&tube)
		tbhe_expect_euler(t, &tube, 0, 1, "tbhe_tube", alloc)
	}

	flange, flange_ok := tbrep_make_flange_bushing("tbhe_flange", {0, 0, 0}, 20, 12, 6, 5, 10, 16, alloc)
	testing.expect(t, flange_ok, "tbhe_flange: tbrep_make_flange_bushing must build a solid")
	if flange_ok {
		defer tbrep_destroy(&flange)
		tbhe_expect_euler(t, &flange, 0, 1, "tbhe_flange", alloc)
	}
}

@(test)
test_tbhe_multi_hole_plate_genus :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbhe_begin_tracking(&tracker)
	defer {
		tbhe_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	holes := [2]TBRep_Hole{
		{center = {14, 15}, radius = 5},
		{center = {34, 15}, radius = 5},
	}
	plate, plate_err, plate_ok := tbrep_make_plate_with_holes(
		"tbhe_holes",
		{0, 0, 0},
		{48, 30, 8},
		holes[:],
		16,
		alloc,
	)
	testing.expectf(t, plate_ok, "tbhe_holes: tbrep_make_plate_with_holes must build a solid: %s", plate_err)
	if !plate_ok {
		return
	}
	defer tbrep_destroy(&plate)
	tbhe_expect_euler(t, &plate, -2, 2, "tbhe_holes", alloc)
}

@(test)
test_tbhe_invalid_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	tbhe_begin_tracking(&tracker)
	defer {
		tbhe_expect_no_leaks(t, &tracker)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// Nil solid through both entry points.
	nil_he, nil_ok := tbrep_to_halfedge(nil, 16, 1e-4, alloc)
	testing.expect(t, !nil_ok, "nil solid must be rejected by tbrep_to_halfedge")
	testing.expect_value(t, len(nil_he.verts), 0)
	testing.expect_value(t, len(nil_he.edges), 0)
	testing.expect_value(t, len(nil_he.faces), 0)
	he_destroy(&nil_he)

	nil_sum := tbrep_euler_check(nil, 16, 1e-4, alloc)
	testing.expect(t, !nil_sum.valid, "nil solid must not produce a valid Euler summary")
	testing.expect_value(t, nil_sum.vertices, 0)
	testing.expect_value(t, nil_sum.edges, 0)
	testing.expect_value(t, nil_sum.faces, 0)
	testing.expect_value(t, nil_sum.euler_chi, 0)
	testing.expect_value(t, nil_sum.genus, 0)

	// Empty solid (no faces).
	empty: TBRep_Solid
	tbrep_init(&empty, "tbhe_empty", alloc)
	defer tbrep_destroy(&empty)

	empty_he, empty_ok := tbrep_to_halfedge(&empty, 16, 1e-4, alloc)
	testing.expect(t, !empty_ok, "a solid with zero faces must be rejected by tbrep_to_halfedge")
	testing.expect_value(t, len(empty_he.verts), 0)
	testing.expect_value(t, len(empty_he.faces), 0)
	he_destroy(&empty_he)

	empty_sum := tbrep_euler_check(&empty, 16, 1e-4, alloc)
	testing.expect(t, !empty_sum.valid, "a solid with zero faces must not produce a valid Euler summary")
	testing.expect_value(t, empty_sum.euler_chi, 0)
	testing.expect_value(t, empty_sum.genus, 0)

	// Invalid grid_res (<= 0) and non-positive weld tolerance on a real solid.
	box, box_ok := tbrep_make_box("tbhe_guard_box", {0, 0, 0}, {10, 10, 10}, alloc)
	testing.expect(t, box_ok, "tbhe_guard_box: tbrep_make_box must build a solid")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&box)

	bad_res_values := [2]int{0, -4}
	for bad_res in bad_res_values {
		bad_he, bad_ok := tbrep_to_halfedge(&box, bad_res, 1e-4, alloc)
		testing.expectf(t, !bad_ok, "grid_res=%d must be rejected by tbrep_to_halfedge", bad_res)
		testing.expect_value(t, len(bad_he.verts), 0)
		testing.expect_value(t, len(bad_he.faces), 0)
		he_destroy(&bad_he)

		bad_sum := tbrep_euler_check(&box, bad_res, 1e-4, alloc)
		testing.expectf(t, !bad_sum.valid, "grid_res=%d must not produce a valid Euler summary", bad_res)
		testing.expect_value(t, bad_sum.euler_chi, 0)
		testing.expect_value(t, bad_sum.genus, 0)
	}

	bad_tol_values := [2]f64{0, -1e-4}
	for bad_tol in bad_tol_values {
		tol_he, tol_ok := tbrep_to_halfedge(&box, 16, bad_tol, alloc)
		testing.expectf(t, !tol_ok, "weld_tol=%v must be rejected by tbrep_to_halfedge", bad_tol)
		testing.expect_value(t, len(tol_he.verts), 0)
		he_destroy(&tol_he)
	}
}
