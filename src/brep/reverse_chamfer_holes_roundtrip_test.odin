package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Close the loop on the vertical corner-chamfer reverse path with holes. The detector
//       tests pin chamfer accuracy on a mesh, but this suite proves the recovered chamfer and
//       recovered +Z holes rebuild a valid analytic B-Rep that exports to AP242 and tessellates
//       back with the same face counts. It also pins chamfer size extremes, rejects asymmetric
//       or mismatched corner bevels, and keeps the corner-fillet and corner-chamfer detectors
//       mutually exclusive.
// Wiring: trimmed_brep_chamfer_holes.odin (tbrep_make_chamfered_plate_with_holes, TBRep_Hole),
//         trimmed_brep_chamfer.odin (tbrep_make_chamfered_plate),
//         trimmed_brep_primitives.odin (tbrep_make_rounded_plate),
//         trimmed_brep.odin (tbrep_tessellate, tbrep_destroy),
//         trimmed_brep_validate.odin (tbrep_validate_solid),
//         trimmed_brep_export.odin (export_tbrep_solid_step),
//         step_mesh.odin (tessellate_step_file, STEP_Tess_Stats),
//         feature_rec.odin (recognize_mesh_features),
//         reverse_chamfer.odin (detect_vertical_corner_chamfer),
//         reverse_corners.odin (detect_vertical_corner_radius),
//         pattern_holes.odin (plate_mesh_from_loops), mesh.mesh_destroy.

// rchr_holes_roundtrip is everything the full four-hole round trip measured. Every allocation
// the helper makes is freed before it returns, so the test can assert on a tracking allocator
// once the call has returned and all its `defer`s have run.
Rchr_Holes_Roundtrip :: struct {
	build_ok:        bool,
	tess_ok:         bool,
	chamfer:         Corner_Chamfer_Result,
	recovered_holes: int,
	bad_axis:        int,
	bad_radius:      int,
	rebuilt_ok:      bool,
	rebuilt_faces:   int,
	rebuilt_valid:   bool,
	export_ok:       bool,
	parse_ok:        bool,
	tess_step_ok:    bool,
	step_stats:      STEP_Tess_Stats,
}

// rchr_check_leaks diffs the live allocation map after every helper that owns allocations has
// returned, so all `defer`s have already run. Reports each surviving allocation and bad free
// with its source location.
rchr_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "rchr: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "rchr: bad free of %v allocated at %v", entry.memory, entry.location)
	}
}

// rchr_detect_solid tessellates a built solid and runs the chamfer detector on the mesh. The
// mesh it allocates is destroyed before it returns.
rchr_detect_solid :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	tag: string,
	alloc: mem.Allocator,
) -> Corner_Chamfer_Result {
	m, tess_ok := tbrep_tessellate(s, 32, alloc)
	testing.expectf(t, tess_ok, "%s: tbrep_tessellate must mesh the solid", tag)
	if !tess_ok {
		return {}
	}
	defer mesh.mesh_destroy(&m)
	return detect_vertical_corner_chamfer(&m)
}

// rchr_detect_both tessellates a built solid once and runs both vertical corner detectors on
// that mesh, so mutual exclusion is checked on identical geometry.
rchr_detect_both :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	tag: string,
	alloc: mem.Allocator,
) -> (radius: Corner_Fillet_Result, chamfer: Corner_Chamfer_Result) {
	m, tess_ok := tbrep_tessellate(s, 32, alloc)
	testing.expectf(t, tess_ok, "%s: tbrep_tessellate must mesh the solid", tag)
	if !tess_ok {
		return {}, {}
	}
	defer mesh.mesh_destroy(&m)
	return detect_vertical_corner_radius(&m), detect_vertical_corner_chamfer(&m)
}

// rchr_detect_plain_plate builds a plain chamfered plate at the given origin, tessellates it
// and detects its corner chamfer. Every allocation it makes is freed before it returns.
rchr_detect_plain_plate :: proc(
	t: ^testing.T,
	tag: string,
	origin: [3]f64,
	w, d, h, chamfer: f64,
	alloc: mem.Allocator,
) -> Corner_Chamfer_Result {
	s, made := tbrep_make_chamfered_plate(tag, origin, w, d, h, chamfer, alloc)
	testing.expectf(
		t,
		made,
		"%s: tbrep_make_chamfered_plate(%v x %v x %v, chamfer %v) must build a solid",
		tag,
		w,
		d,
		h,
		chamfer,
	)
	if !made {
		return {}
	}
	defer tbrep_destroy(&s)
	return rchr_detect_solid(t, &s, tag, alloc)
}

// rchr_detect_rounded_plate builds the 42.3 x 42.3 x 5 rounded plate and runs both corner
// detectors. Every allocation it makes is freed before it returns.
rchr_detect_rounded_plate :: proc(
	t: ^testing.T,
	corner_r: f64,
	alloc: mem.Allocator,
) -> (Corner_Fillet_Result, Corner_Chamfer_Result) {
	s, made := tbrep_make_rounded_plate("rchr_rounded", {0, 0, 0}, 42.3, 42.3, 5.0, corner_r, 48, alloc)
	testing.expectf(
		t,
		made,
		"rchr_rounded: tbrep_make_rounded_plate(42.3 x 42.3 x 5, R%v) must build a solid",
		corner_r,
	)
	if !made {
		return {}, {}
	}
	defer tbrep_destroy(&s)
	return rchr_detect_both(t, &s, "rchr_rounded", alloc)
}

// rchr_detect_chamfered_plate builds the 42.3 x 42.3 x 5 chamfered plate and runs both corner
// detectors. Every allocation it makes is freed before it returns.
rchr_detect_chamfered_plate :: proc(
	t: ^testing.T,
	chamfer: f64,
	alloc: mem.Allocator,
) -> (Corner_Fillet_Result, Corner_Chamfer_Result) {
	s, made := tbrep_make_chamfered_plate("rchr_chamfered", {0, 0, 0}, 42.3, 42.3, 5.0, chamfer, alloc)
	testing.expectf(
		t,
		made,
		"rchr_chamfered: tbrep_make_chamfered_plate(42.3 x 42.3 x 5, chamfer %v) must build a solid",
		chamfer,
	)
	if !made {
		return {}, {}
	}
	defer tbrep_destroy(&s)
	return rchr_detect_both(t, &s, "rchr_chamfered", alloc)
}

// rchr_detect_prism extrudes a CCW plan-view profile into a closed prism mesh and runs the
// chamfer detector on it. Every allocation it makes is freed before it returns.
rchr_detect_prism :: proc(
	t: ^testing.T,
	profile: [][2]f64,
	height: f64,
	tag: string,
	alloc: mem.Allocator,
) -> Corner_Chamfer_Result {
	loops := [1][][2]f64{profile}
	m, msg, built := plate_mesh_from_loops(loops[:], height, alloc)
	testing.expectf(t, built, "%s: plate_mesh_from_loops must extrude the prism profile: %s", tag, msg)
	if !built {
		return {}
	}
	defer mesh.mesh_destroy(&m)
	return detect_vertical_corner_chamfer(&m)
}

// rchr_holes_roundtrip builds the 60 x 40 x 8 chamfered plate with four corner holes, detects
// its corner chamfer, recovers the four +Z cylinder holes, rebuilds the solid from those
// recovered values, validates it and round-trips it through AP242 STEP tessellation. Every
// allocation it makes is freed before it returns.
rchr_holes_roundtrip :: proc(t: ^testing.T, alloc: mem.Allocator) -> Rchr_Holes_Roundtrip {
	rt := Rchr_Holes_Roundtrip{}
	holes := [4]TBRep_Hole{
		{center = {10, 10}, radius = 3.0},
		{center = {50, 10}, radius = 3.0},
		{center = {50, 30}, radius = 3.0},
		{center = {10, 30}, radius = 3.0},
	}
	s1, err1, made1 := tbrep_make_chamfered_plate_with_holes("rchr_p", {0, 0, 0}, 60, 40, 8, 5, holes[:], 32, alloc)
	rt.build_ok = made1
	testing.expectf(t, made1, "rchr_p: tbrep_make_chamfered_plate_with_holes failed: %s", err1)
	if !made1 {
		return rt
	}
	defer tbrep_destroy(&s1)

	m1, tess_ok := tbrep_tessellate(&s1, 32, alloc)
	rt.tess_ok = tess_ok
	testing.expectf(t, tess_ok, "rchr_p: tbrep_tessellate must mesh the chamfered plate with holes")
	if !tess_ok {
		return rt
	}
	defer mesh.mesh_destroy(&m1)

	rt.chamfer = detect_vertical_corner_chamfer(&m1)

	fr := recognize_mesh_features(&m1, allocator = alloc)
	defer feature_recognition_destroy(&fr)

	recovered: [4]TBRep_Hole
	recovered_n := 0
	for f in fr.features {
		if (f.kind != .Cylinder_Hole) {
			continue
		}
		if !(math.abs(f.normal[2]) > 0.999) {
			rt.bad_axis += 1
			continue
		}
		if !(math.abs(f.radius - 3.0) < 0.05) {
			rt.bad_radius += 1
		}
		if recovered_n < len(recovered) {
			recovered[recovered_n] = TBRep_Hole{center = {f.centroid[0], f.centroid[1]}, radius = f.radius}
		}
		recovered_n += 1
	}
	rt.recovered_holes = recovered_n
	if !rt.chamfer.detected || recovered_n != 4 || rt.bad_axis != 0 {
		return rt
	}

	s2, err2, made2 := tbrep_make_chamfered_plate_with_holes(
		"rchr_p_rebuilt",
		{0, 0, 0},
		60,
		40,
		8,
		rt.chamfer.chamfer_mm,
		recovered[:],
		32,
		alloc,
	)
	rt.rebuilt_ok = made2
	testing.expectf(t, made2, "rchr_p_rebuilt: rebuild from recovered chamfer and holes failed: %s", err2)
	if !made2 {
		return rt
	}
	defer tbrep_destroy(&s2)

	rt.rebuilt_faces = len(s2.faces)
	rt.rebuilt_valid = tbrep_validate_solid(&s2).valid

	step, export_ok := export_tbrep_solid_step(&s2, alloc)
	rt.export_ok = export_ok
	testing.expectf(t, export_ok, "rchr_p_rebuilt: export_tbrep_solid_step rejected the rebuilt solid")
	if !export_ok {
		return rt
	}
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	if perr.message != "" {
		testing.expectf(t, false, "rchr_p_rebuilt: STEP parse failed at line %v: %v", perr.line, perr.message)
		return rt
	}
	rt.parse_ok = true

	m2, stats, tess_step_ok := tessellate_step_file(&f, 16, alloc)
	defer mesh.mesh_destroy(&m2)
	rt.tess_step_ok = tess_step_ok
	rt.step_stats = stats
	testing.expectf(t, tess_step_ok, "rchr_p_rebuilt: tessellate_step_file rejected the exported STEP")
	return rt
}

@(test)
test_rchr_chamfer_four_holes_full_roundtrip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rt := rchr_holes_roundtrip(t, alloc)
	rchr_check_leaks(t, &tracker)

	testing.expect(t, rt.build_ok, "rchr_p: chamfered plate with four holes must build")
	testing.expect(t, rt.tess_ok, "rchr_p: chamfered plate with four holes must tessellate")
	testing.expect(
		t,
		rt.chamfer.detected,
		"rchr_p: a 60 x 40 x 8 plate with 5 mm 45-degree corner bevels and four holes must report a corner chamfer",
	)
	testing.expectf(
		t,
		math.abs(rt.chamfer.chamfer_mm - 5.0) < 0.02,
		"rchr_p: corner chamfer must be 5.0 +/- 0.02 mm, got %v mm",
		rt.chamfer.chamfer_mm,
	)
	testing.expect_value(t, rt.chamfer.corners_matched, 4)
	testing.expectf(
		t,
		rt.recovered_holes == 4,
		"rchr_p: recognition must recover 4 +Z cylinder holes, got %d (bad axis %d)",
		rt.recovered_holes,
		rt.bad_axis,
	)
	testing.expect_value(t, rt.bad_axis, 0)
	testing.expect_value(t, rt.bad_radius, 0)
	testing.expect(t, rt.rebuilt_ok, "rchr_p_rebuilt: rebuilding from the recovered chamfer and holes must succeed")
	testing.expect_value(t, rt.rebuilt_faces, 14)
	testing.expect(t, rt.rebuilt_valid, "rchr_p_rebuilt: tbrep_validate_solid must accept the rebuilt solid")
	testing.expect(t, rt.export_ok, "rchr_p_rebuilt: export_tbrep_solid_step must export the rebuilt solid")
	testing.expect(t, rt.parse_ok, "rchr_p_rebuilt: exported STEP must parse")
	testing.expect(t, rt.tess_step_ok, "rchr_p_rebuilt: exported STEP must tessellate")
	testing.expect_value(t, rt.step_stats.faces_skipped, 0)
	testing.expect_value(t, rt.step_stats.faces_cyl, 4)
	testing.expect_value(t, rt.step_stats.faces_plane, 10)
}

@(test)
test_rchr_chamfer_size_extremes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	tiny := rchr_detect_plain_plate(t, "rchr_tiny", {0, 0, 0}, 40, 30, 6, 0.5, alloc)
	large := rchr_detect_plain_plate(t, "rchr_large", {0, 0, 0}, 30, 30, 8, 14.0, alloc)
	slender := rchr_detect_plain_plate(t, "rchr_slender", {0, 0, 0}, 100, 20, 5, 3.0, alloc)
	offset := rchr_detect_plain_plate(t, "rchr_offset", {-15, -10, -4}, 40, 30, 6, 4.0, alloc)
	rchr_check_leaks(t, &tracker)

	testing.expect(t, tiny.detected, "rchr_tiny: a 0.5 mm chamfer on 40 x 30 x 6 must be detected")
	testing.expect_value(t, tiny.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(tiny.chamfer_mm - 0.5) < 0.01,
		"rchr_tiny: corner chamfer must be 0.5 +/- 0.01 mm, got %v mm",
		tiny.chamfer_mm,
	)

	testing.expect(t, large.detected, "rchr_large: a 14.0 mm chamfer on 30 x 30 x 8 must be detected")
	testing.expect_value(t, large.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(large.chamfer_mm - 14.0) < 0.02,
		"rchr_large: corner chamfer must be 14.0 +/- 0.02 mm (near min/2 = 15 mm), got %v mm",
		large.chamfer_mm,
	)

	testing.expect(t, slender.detected, "rchr_slender: a 3.0 mm chamfer on 100 x 20 x 5 must be detected")
	testing.expect_value(t, slender.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(slender.chamfer_mm - 3.0) < 0.01,
		"rchr_slender: corner chamfer must be 3.0 +/- 0.01 mm, got %v mm",
		slender.chamfer_mm,
	)

	testing.expect(t, offset.detected, "rchr_offset: a 4.0 mm chamfer on an offset 40 x 30 x 6 plate must be detected")
	testing.expect_value(t, offset.corners_matched, 4)
	testing.expectf(
		t,
		math.abs(offset.chamfer_mm - 4.0) < 0.01,
		"rchr_offset: corner chamfer must be 4.0 +/- 0.01 mm, got %v mm",
		offset.chamfer_mm,
	)
}

@(test)
test_rchr_rejects_asymmetric_and_three_corner_chamfer :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	// 7-vertex CCW 40 x 30 prism: the bottom-left corner (0, 0) is left sharp while the other
	// three corners carry 45-degree bevels with c = 4.
	sharp_profile := [7][2]f64{
		{0, 0},
		{36, 0},
		{40, 4},
		{40, 26},
		{36, 30},
		{4, 30},
		{0, 26},
	}
	// 8-vertex CCW 40 x 30 prism: all four corners are chamfered, but the top-left corner has a
	// mismatched setback c = 8 while the other three use c = 4.
	mismatch_profile := [8][2]f64{
		{0, 4},
		{4, 0},
		{36, 0},
		{40, 4},
		{40, 26},
		{36, 30},
		{8, 30},
		{0, 22},
	}

	sharp_res := rchr_detect_prism(t, sharp_profile[:], 6.0, "rchr_three_corner", alloc)
	mismatch_res := rchr_detect_prism(t, mismatch_profile[:], 6.0, "rchr_mismatched", alloc)
	rchr_check_leaks(t, &tracker)

	testing.expect_value(t, len(sharp_profile), 7)
	testing.expect_value(t, len(mismatch_profile), 8)
	testing.expect(
		t,
		!sharp_res.detected,
		"rchr_three_corner: a prism with only three chamfered corners and one sharp corner must not report a uniform corner chamfer",
	)
	testing.expect_value(t, sharp_res.corners_matched, 0)
	testing.expect(
		t,
		!mismatch_res.detected,
		"rchr_mismatched: a prism with three c = 4 corners and one c = 8 corner must not report a uniform corner chamfer",
	)
	testing.expect_value(t, mismatch_res.corners_matched, 0)
}

@(test)
test_rchr_chamfer_vs_fillet_mutually_exclusive :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	round_radii := [2]f64{3.0, 6.0}
	for corner_r, i in round_radii {
		radius_res, chamfer_res := rchr_detect_rounded_plate(t, corner_r, alloc)
		testing.expectf(
			t,
			radius_res.detected,
			"rchr_round[%d]: a 42.3 x 42.3 x 5 plate with R%v corner fillets must report a corner radius",
			i,
			corner_r,
		)
		testing.expectf(
			t,
			!chamfer_res.detected,
			"rchr_round[%d]: a 42.3 x 42.3 x 5 plate with R%v corner fillets must not report a 45-degree chamfer",
			i,
			corner_r,
		)
	}

	chamfer_sizes := [2]f64{3.0, 6.0}
	for chamfer, i in chamfer_sizes {
		radius_res, chamfer_res := rchr_detect_chamfered_plate(t, chamfer, alloc)
		testing.expectf(
			t,
			chamfer_res.detected,
			"rchr_chamfer[%d]: a 42.3 x 42.3 x 5 plate with c=%v corner bevels must report a corner chamfer",
			i,
			chamfer,
		)
		testing.expectf(
			t,
			!radius_res.detected,
			"rchr_chamfer[%d]: a 42.3 x 42.3 x 5 plate with c=%v corner bevels must not report a corner fillet radius",
			i,
			chamfer,
		)
	}

	rchr_check_leaks(t, &tracker)
}
