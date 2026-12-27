package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Pin the exact (not fitted) accuracy of the vertical 45-degree corner-chamfer
//       detector: chamfered plates with and without corner holes must report the setback
//       they were built with, while a rounded plate (quarter-arc corner fillets), a sharp
//       box, a nil mesh and an empty mesh must all be refused. The refusal side matters as
//       much as the accuracy: a false positive here invents a corner bevel in the
//       reverse-engineered document.
// Wiring: reverse_chamfer.odin (detect_vertical_corner_chamfer, Corner_Chamfer_Result),
//         trimmed_brep_chamfer.odin (tbrep_make_chamfered_plate),
//         trimmed_brep_chamfer_holes.odin (tbrep_make_chamfered_plate_with_holes, TBRep_Hole),
//         trimmed_brep_primitives.odin (tbrep_make_rounded_plate),
//         trimmed_brep.odin (tbrep_make_box, tbrep_tessellate, tbrep_destroy),
//         mesh.mesh_destroy.
//
// The expected setback is derived, never measured: on a 45-degree bevel every bevel vertex
// satisfies dx + dy = c with endpoints (0, c) and (c, 0), so c_est = min(dx + dy) over the
// corner quadrant reproduces c exactly (up to the f32 vertex store and the tessellator's
// grid snap, both far below 1e-3 mm).

// rvc_check_leaks diffs the live allocation map after every helper that owns allocations has
// returned, so all `defer`s have already run. Reports each surviving allocation and bad free
// with its source location.
rvc_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "rvc: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "rvc: bad free of %v allocated at %v", entry.memory, entry.location)
	}
}

// rvc_detect_on_solid tessellates a built solid and runs the chamfer detector on the mesh.
// The mesh it allocates is destroyed before it returns.
rvc_detect_on_solid :: proc(t: ^testing.T, s: ^TBRep_Solid, tag: string, alloc: mem.Allocator) -> Corner_Chamfer_Result {
	m, tess_ok := tbrep_tessellate(s, 32, alloc)
	testing.expectf(t, tess_ok, "%s: tbrep_tessellate must mesh the solid", tag)
	if !tess_ok {
		return {}
	}
	defer mesh.mesh_destroy(&m)
	return detect_vertical_corner_chamfer(&m)
}

// rvc_detect_chamfered_plate builds a plain chamfered plate, tessellates it and detects its
// corner chamfer. Every allocation it makes is freed before it returns.
rvc_detect_chamfered_plate :: proc(
	t: ^testing.T,
	w, d, h, chamfer: f64,
	alloc: mem.Allocator,
) -> Corner_Chamfer_Result {
	s, made := tbrep_make_chamfered_plate("rvc_plate", {0, 0, 0}, w, d, h, chamfer, alloc)
	testing.expectf(t, made, "tbrep_make_chamfered_plate(%v x %v x %v, chamfer %v) must build a solid", w, d, h, chamfer)
	if !made {
		return {}
	}
	defer tbrep_destroy(&s)
	return rvc_detect_on_solid(t, &s, "rvc_plate", alloc)
}

// rvc_detect_chamfered_plate_with_holes builds a chamfered plate with the given through-holes,
// tessellates it and detects its corner chamfer. Every allocation it makes is freed before it
// returns.
rvc_detect_chamfered_plate_with_holes :: proc(
	t: ^testing.T,
	w, d, h, chamfer: f64,
	holes: []TBRep_Hole,
	alloc: mem.Allocator,
) -> Corner_Chamfer_Result {
	s, err, made := tbrep_make_chamfered_plate_with_holes("rvc_plate_holes", {0, 0, 0}, w, d, h, chamfer, holes, 32, alloc)
	testing.expectf(
		t,
		made,
		"tbrep_make_chamfered_plate_with_holes(%v x %v x %v, chamfer %v, %d holes) must build a solid: %v",
		w,
		d,
		h,
		chamfer,
		len(holes),
		err,
	)
	if !made {
		return {}
	}
	defer tbrep_destroy(&s)
	return rvc_detect_on_solid(t, &s, "rvc_plate_holes", alloc)
}

// rvc_detect_rounded_plate builds a plate with quarter-arc plan-view corner fillets,
// tessellates it and detects its corner chamfer. Every allocation it makes is freed before it
// returns.
rvc_detect_rounded_plate :: proc(
	t: ^testing.T,
	w, d, h, corner_r: f64,
	alloc: mem.Allocator,
) -> Corner_Chamfer_Result {
	s, made := tbrep_make_rounded_plate("rvc_rounded", {0, 0, 0}, w, d, h, corner_r, 48, alloc)
	testing.expectf(t, made, "tbrep_make_rounded_plate(%v x %v x %v, R%v) must build a solid", w, d, h, corner_r)
	if !made {
		return {}
	}
	defer tbrep_destroy(&s)
	return rvc_detect_on_solid(t, &s, "rvc_rounded", alloc)
}

// rvc_detect_box builds a sharp-cornered box, tessellates it and detects its corner chamfer.
// Every allocation it makes is freed before it returns.
rvc_detect_box :: proc(t: ^testing.T, w, d, h: f64, alloc: mem.Allocator) -> Corner_Chamfer_Result {
	s, made := tbrep_make_box("rvc_box", {0, 0, 0}, [3]f64{w, d, h}, alloc)
	testing.expectf(t, made, "tbrep_make_box(%v x %v x %v) must build a solid", w, d, h)
	if !made {
		return {}
	}
	defer tbrep_destroy(&s)
	return rvc_detect_on_solid(t, &s, "rvc_box", alloc)
}

// rvc_guard_results runs the degenerate-mesh guards. Case order: nil, zero-value mesh.
rvc_guard_results :: proc() -> [2]bool {
	detected := [2]bool{false, false}
	detected[0] = detect_vertical_corner_chamfer(nil).detected
	empty: mesh.Tri_Mesh
	detected[1] = detect_vertical_corner_chamfer(&empty).detected
	return detected
}

@(test)
test_rvc_detects_chamfered_plate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	res := rvc_detect_chamfered_plate(t, 40.0, 30.0, 6.0, 4.0, alloc)
	rvc_check_leaks(t, &tracker)

	testing.expect(
		t,
		res.detected,
		"a 40 x 30 x 6 plate with 4 mm 45-degree corner bevels must report a corner chamfer",
	)
	testing.expect_value(t, res.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(res.chamfer_mm - 4.0) <= 1e-3,
		"corner chamfer must be 4.0 +/- 0.001 mm (bevel line dx + dy = c), got %v mm",
		res.chamfer_mm,
	)
	testing.expectf(
		t,
		res.max_residual_mm <= 1e-2,
		"worst bevel vertex residual must stay under 0.01 mm on a 4 mm 45-degree bevel, got %v mm",
		res.max_residual_mm,
	)
}

@(test)
test_rvc_detects_chamfered_plate_with_holes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	holes := [4]TBRep_Hole{
		{center = {10, 10}, radius = 3.0},
		{center = {50, 10}, radius = 3.0},
		{center = {50, 30}, radius = 3.0},
		{center = {10, 30}, radius = 3.0},
	}
	res := rvc_detect_chamfered_plate_with_holes(t, 60.0, 40.0, 8.0, 5.0, holes[:], alloc)
	rvc_check_leaks(t, &tracker)

	testing.expect(
		t,
		res.detected,
		"a 60 x 40 x 8 plate with 5 mm 45-degree corner bevels and 4 corner holes must report a corner chamfer",
	)
	testing.expect_value(t, res.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(res.chamfer_mm - 5.0) <= 1e-3,
		"corner chamfer must be 5.0 +/- 0.001 mm (bevel line dx + dy = c), got %v mm",
		res.chamfer_mm,
	)
	testing.expectf(
		t,
		res.max_residual_mm <= 1e-2,
		"worst bevel vertex residual must stay under 0.01 mm on a 5 mm 45-degree bevel, got %v mm",
		res.max_residual_mm,
	)
}

@(test)
test_rvc_rejects_rounded_plate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	res := rvc_detect_rounded_plate(t, 42.3, 42.3, 5.0, 3.0, alloc)
	rvc_check_leaks(t, &tracker)

	testing.expect(
		t,
		!res.detected,
		"a 42.3 x 42.3 x 5 plate with R3 quarter-arc corner fillets must not report a 45-degree chamfer",
	)
	testing.expect_value(t, res.corners_matched, 0)
	testing.expect_value(t, res.chamfer_mm, 0)
}

@(test)
test_rvc_rejects_sharp_box_and_invalid :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	sharp := rvc_detect_box(t, 40.0, 30.0, 6.0, alloc)
	guards := rvc_guard_results()
	rvc_check_leaks(t, &tracker)

	testing.expect(
		t,
		!sharp.detected,
		"a sharp-cornered 40 x 30 x 6 box must not report a corner chamfer (the corner vertex sits at c_est = 0)",
	)
	testing.expect_value(t, sharp.corners_matched, 0)
	testing.expect_value(t, sharp.chamfer_mm, 0)
	for detected, i in guards {
		testing.expectf(
			t,
			!detected,
			"degenerate mesh case %d (0 = nil, 1 = empty) must never report a corner chamfer",
			i,
		)
	}
}
