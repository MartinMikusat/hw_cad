package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"

@(private = "file")
bdfm_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "bdfm: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bdfm: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(private = "file")
bdfm_has_code :: proc(rep: ^BRep_DFM_Report, code: string) -> (found: bool, is_err: bool) {
	for fn in rep.findings {
		if fn.code == code {
			return true, fn.is_error
		}
	}
	return false, false
}

@(private = "file")
bdfm_analyze_solid :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	pull: [3]f64,
	alloc: mem.Allocator,
) -> BRep_DFM_Report {
	step, eok := export_tbrep_solid_step(s, alloc)
	testing.expect(t, eok, "bdfm: export_tbrep_solid_step failed")
	if !eok { return {} }
	defer delete(step, alloc)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "bdfm: STEP parse failed: %s", perr.message)
	if perr.message != "" { return {} }

	return analyze_step_brep_dfm(&f, pull, alloc)
}

@(test)
test_bdfm_box_and_hex_standoff :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	box, bok := tbrep_make_box("bdfm_box", {0, 0, 0}, {40, 30, 10}, alloc)
	testing.expect(t, bok, "box")
	if bok {
		defer tbrep_destroy(&box)
		rep := bdfm_analyze_solid(t, &box, {0, 0, 1}, alloc)
		defer brep_dfm_report_destroy(&rep)
		testing.expect(t, rep.ok, "box ok")
		testing.expect_value(t, rep.faces_plane, 6)
		testing.expect_value(t, rep.zero_draft_planes, 4)
		testing.expect_value(t, rep.hole_count, 0)
		has_zd, _ := bdfm_has_code(&rep, "molding.draft_zero")
		testing.expect(t, has_zd, "box flags zero draft walls")
	}

	hx, hok := tbrep_make_hex_standoff("bdfm_hx", {0, 0}, 0, 10, 2.5, 15, 32, alloc)
	testing.expect(t, hok, "hex standoff")
	if hok {
		defer tbrep_destroy(&hx)
		rep := bdfm_analyze_solid(t, &hx, {0, 0, 1}, alloc)
		defer brep_dfm_report_destroy(&rep)
		testing.expect(t, rep.ok, "hex standoff ok")
		testing.expect_value(t, rep.hole_count, 1)
		testing.expect(t, math.abs(rep.min_hole_diam_mm - 5.0) < 1e-6, "exact 5.0 mm bore")
		testing.expect_value(t, rep.zero_draft_planes, 6)
	}
}

@(test)
test_bdfm_micro_hole_triggers_warning :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	holes := [1]TBRep_Hole{{center = {20, 15}, radius = 0.3}}
	s, _, ok := tbrep_make_plate_with_holes("bdfm_micro", {0, 0, 0}, {40, 30, 6}, holes[:], 32, alloc)
	testing.expect(t, ok, "micro hole plate")
	if !ok { return }
	defer tbrep_destroy(&s)

	rep := bdfm_analyze_solid(t, &s, {0, 0, 1}, alloc)
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, rep.ok, "micro hole is warning, not error")
	found, is_err := bdfm_has_code(&rep, "cnc.hole_diameter_small")
	testing.expect(t, found && !is_err, "cnc.hole_diameter_small warning")
}

@(test)
test_bdfm_infeasible_hole_triggers_error :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	holes := [1]TBRep_Hole{{center = {20, 15}, radius = 0.02}}
	s, _, ok := tbrep_make_plate_with_holes("bdfm_tiny", {0, 0, 0}, {40, 30, 6}, holes[:], 32, alloc)
	testing.expect(t, ok, "tiny hole plate")
	if !ok { return }
	defer tbrep_destroy(&s)

	rep := bdfm_analyze_solid(t, &s, {0, 0, 1}, alloc)
	defer brep_dfm_report_destroy(&rep)
	testing.expect(t, !rep.ok, "infeasible 0.04 mm hole must fail")
	found, is_err := bdfm_has_code(&rep, "cnc.hole_diameter")
	testing.expect(t, found && is_err, "cnc.hole_diameter error")
}

@(private = "file")
bdfm_same_axis :: proc(a, b: [3]f64) -> bool {
	return a[0] == b[0] && a[1] == b[1] && a[2] == b[2]
}

@(private = "file")
bdfm_is_cardinal_unit :: proc(v: [3]f64) -> bool {
	length := math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
	if math.abs(length - 1.0) > 1e-12 {
		return false
	}
	nonzero := 0
	for c in v {
		if math.abs(c) > 1e-12 {
			nonzero += 1
			if math.abs(math.abs(c) - 1.0) > 1e-12 {
				return false
			}
		}
	}
	return nonzero == 1
}

@(test)
test_bdfm_best_pull_axis_and_swept_guard :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// A box has 4 zero-draft walls along every cardinal axis, so the caller's
	// pull axis wins the tie-break and the optimal count matches the report.
	box, bok := tbrep_make_box("bdfm_axis_box", {0, 0, 0}, {40, 30, 10}, alloc)
	testing.expect(t, bok, "axis box")
	if bok {
		defer tbrep_destroy(&box)
		rep := bdfm_analyze_solid(t, &box, {0, 0, 1}, alloc)
		testing.expect_value(t, rep.zero_draft_planes, 4)
		testing.expect_value(t, rep.best_zero_draft_planes, 4)
		testing.expect(t, bdfm_is_cardinal_unit(rep.best_pull_axis), "box best pull axis is a unit cardinal")
		testing.expect(t, bdfm_same_axis(rep.best_pull_axis, {0, 0, 1}), "box tie-break keeps caller pull axis +Z")
		testing.expect(t, rep.faces_swept >= 0, "box swept-face counter is non-negative")
		brep_dfm_report_destroy(&rep)

		// Same solid, caller pull along +X: the tie-break must follow the caller.
		rep_x := bdfm_analyze_solid(t, &box, {1, 0, 0}, alloc)
		testing.expect_value(t, rep_x.zero_draft_planes, 4)
		testing.expect_value(t, rep_x.best_zero_draft_planes, 4)
		testing.expect(t, bdfm_same_axis(rep_x.best_pull_axis, {1, 0, 0}), "box tie-break keeps caller pull axis +X")
		brep_dfm_report_destroy(&rep_x)
	}

	// A hex prism has 6 zero-draft walls along Z (plus 2 ignored caps) but fewer
	// along an in-plane cardinal axis, so the optimal axis must beat the default.
	hx, hok := tbrep_make_hex_standoff("bdfm_axis_hx", {0, 0}, 0, 10, 2.5, 15, 32, alloc)
	testing.expect(t, hok, "axis hex standoff")
	if hok {
		defer tbrep_destroy(&hx)
		rep := bdfm_analyze_solid(t, &hx, {0, 0, 1}, alloc)
		defer brep_dfm_report_destroy(&rep)
		testing.expect_value(t, rep.faces_plane, 8)
		testing.expect_value(t, rep.zero_draft_planes, 6)
		testing.expect(t, bdfm_is_cardinal_unit(rep.best_pull_axis), "hex best pull axis is a unit cardinal")
		testing.expectf(t, rep.best_zero_draft_planes <= rep.zero_draft_planes,
			"best %d must not exceed caller-axis %d", rep.best_zero_draft_planes, rep.zero_draft_planes)
		testing.expectf(t, rep.best_zero_draft_planes <= 4,
			"hex standoff optimal pull leaves <= 4 zero-draft walls, got %d", rep.best_zero_draft_planes)
		axis := rep.best_pull_axis
		testing.expect(t, bdfm_same_axis(axis, {1, 0, 0}) || bdfm_same_axis(axis, {0, 1, 0}),
			"hex optimal pull axis is an in-plane cardinal")
		testing.expect(t, rep.faces_swept >= 0, "hex swept-face counter is non-negative")
	}
}

@(test)
test_bdfm_hole_depth_ld_ratio :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Shallow bushing: bore diameter 10 mm over a 10 mm wall -> exactly 1.0:1 L/D.
	shallow, sok := tbrep_make_tube("bdfm_tube_shallow", {0, 0, 0}, 10, 5, 10, 32, alloc)
	testing.expect(t, sok, "shallow tube")
	if sok {
		defer tbrep_destroy(&shallow)
		rep := bdfm_analyze_solid(t, &shallow, {0, 0, 1}, alloc)
		defer brep_dfm_report_destroy(&rep)
		testing.expect_value(t, rep.deep_hole_count, 0)
		testing.expectf(t, math.abs(rep.max_hole_ld_ratio - 1.0) < 1e-4,
			"shallow tube exact L/D 1.0, got %v", rep.max_hole_ld_ratio)
		has_ld, _ := bdfm_has_code(&rep, "cnc.hole_depth_ratio")
		testing.expect(t, !has_ld, "shallow tube must not warn about L/D")
	}

	// Deep bushing: bore diameter 8 mm over a 48 mm wall -> exactly 6.0:1 L/D.
	deep, dok := tbrep_make_tube("bdfm_tube_deep", {0, 0, 0}, 10, 4, 48, 32, alloc)
	testing.expect(t, dok, "deep tube")
	if dok {
		defer tbrep_destroy(&deep)
		rep := bdfm_analyze_solid(t, &deep, {0, 0, 1}, alloc)
		defer brep_dfm_report_destroy(&rep)
		testing.expect_value(t, rep.deep_hole_count, 1)
		testing.expectf(t, math.abs(rep.max_hole_ld_ratio - 6.0) < 1e-4,
			"deep tube exact L/D 6.0, got %v", rep.max_hole_ld_ratio)
		testing.expect(t, rep.ok, "deep hole is a warning, not an error")
		has_ld, is_err := bdfm_has_code(&rep, "cnc.hole_depth_ratio")
		testing.expect(t, has_ld && !is_err, "cnc.hole_depth_ratio warning")
	}
}

// A *split* half-cylinder bore: SolidWorks/OCCT export one drilled hole as two 180 degree
// semicircular CYLINDRICAL_SURFACE faces whose EDGE_CURVE keeps `v_start != v_end`. Here the
// single inward bore face (r = 4 mm, h = 48 mm) is bounded by two antipodal-vertex CIRCLE arcs,
// so `cos_a == -1.0` must still classify it as an exact full cylindrical hole (6.0:1 L/D).
@(private = "file")
BDFM_SPLIT_HALF_CYL_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('bdfm_split_half_cyl.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP242_DIS'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=DIRECTION('',(0.,0.,1.));
#3=DIRECTION('',(1.,0.,0.));
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);
#5=CYLINDRICAL_SURFACE('',#4,4.);
#10=CARTESIAN_POINT('',(4.,0.,0.));
#11=VERTEX_POINT('',#10);
#12=CARTESIAN_POINT('',(-4.,0.,0.));
#13=VERTEX_POINT('',#12);
#14=CARTESIAN_POINT('',(4.,0.,48.));
#15=VERTEX_POINT('',#14);
#16=CARTESIAN_POINT('',(-4.,0.,48.));
#17=VERTEX_POINT('',#16);
#20=CARTESIAN_POINT('',(0.,0.,0.));
#21=DIRECTION('',(0.,0.,1.));
#22=DIRECTION('',(1.,0.,0.));
#23=AXIS2_PLACEMENT_3D('',#20,#21,#22);
#24=CIRCLE('',#23,4.);
#25=CARTESIAN_POINT('',(0.,0.,48.));
#26=DIRECTION('',(0.,0.,1.));
#27=DIRECTION('',(1.,0.,0.));
#28=AXIS2_PLACEMENT_3D('',#25,#26,#27);
#29=CIRCLE('',#28,4.);
#30=CARTESIAN_POINT('',(4.,0.,0.));
#31=DIRECTION('',(0.,0.,1.));
#32=VECTOR('',#31,48.);
#33=LINE('',#30,#32);
#34=CARTESIAN_POINT('',(-4.,0.,0.));
#35=DIRECTION('',(0.,0.,1.));
#36=VECTOR('',#35,48.);
#37=LINE('',#34,#36);
#40=EDGE_CURVE('',#11,#13,#24,.T.);
#41=EDGE_CURVE('',#17,#15,#29,.T.);
#42=EDGE_CURVE('',#13,#17,#37,.T.);
#43=EDGE_CURVE('',#15,#11,#33,.F.);
#50=ORIENTED_EDGE('',*,*,#40,.T.);
#51=ORIENTED_EDGE('',*,*,#42,.T.);
#52=ORIENTED_EDGE('',*,*,#41,.T.);
#53=ORIENTED_EDGE('',*,*,#43,.T.);
#54=EDGE_LOOP('',(#50,#51,#52,#53));
#55=FACE_OUTER_BOUND('',#54,.T.);
#56=ADVANCED_FACE('',(#55),#5,.F.);
#60=CLOSED_SHELL('',(#56));
#61=MANIFOLD_SOLID_BREP('bdfm_split_half_cyl',#60);
ENDSEC;
END-ISO-10303-21;
`

@(test)
test_bdfm_split_half_cylinder_bore_ld_ratio :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	src := BDFM_SPLIT_HALF_CYL_STEP
	f: p21.File
	perr := p21.parse(transmute([]byte)src, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "split half-cylinder STEP parse: %s", perr.message)
	if perr.message != "" {
		return
	}

	rep := analyze_step_brep_dfm(&f, {0, 0, 1}, alloc)
	defer brep_dfm_report_destroy(&rep)
	// The 180 degree arcs keep `v_start != v_end`, yet the exact L/D pass must still see one
	// full cylindrical hole of depth 48 mm over diameter 8 mm.
	testing.expect_value(t, rep.hole_count, 1)
	testing.expect_value(t, rep.deep_hole_count, 1)
	testing.expectf(t, math.abs(rep.max_hole_ld_ratio - 6.0) < 1e-4,
		"split half-cylinder bore exact L/D 6.0, got %v", rep.max_hole_ld_ratio)
	testing.expect(t, rep.ok, "split half-cylinder bore is a warning, not an error")
	has_ld, is_err := bdfm_has_code(&rep, "cnc.hole_depth_ratio")
	testing.expect(t, has_ld && !is_err, "split half-cylinder cnc.hole_depth_ratio warning")
}

@(test)
test_bdfm_cone_draft_and_nil_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfm_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	step, ok := export_analytic_cone_step("bdfm_cone", {0, 0, 0}, 10.0, 20.0, alloc)
	testing.expect(t, ok, "cone export")
	if ok {
		defer delete(step, alloc)
		f: p21.File
		perr := p21.parse(transmute([]byte)step, &f, alloc)
		defer p21.file_destroy(&f)
		testing.expect(t, perr.message == "", "cone parse")
		rep := analyze_step_brep_dfm(&f, {0, 0, 1}, alloc)
		defer brep_dfm_report_destroy(&rep)
		testing.expect_value(t, rep.faces_cone, 1)
		want_deg := math.atan2(10.0, 20.0) * (180.0 / math.PI)
		testing.expect(t, math.abs(rep.min_cone_draft_deg - want_deg) < 1e-4, "exact cone draft angle")
	}

	nil_rep := analyze_step_brep_dfm(nil, {0, 0, 0}, alloc)
	defer brep_dfm_report_destroy(&nil_rep)
	testing.expect(t, nil_rep.ok && nil_rep.faces_total == 0, "nil file safe")

	// Shallow 1.0 deg cone (~tan 1 deg * 50 mm = 0.873 mm) must trigger molding.cone_draft_low.
	shallow_r := 50.0 * math.tan(1.0 * math.PI / 180.0)
	sstep, sok := export_analytic_cone_step("bdfm_cone_low", {0, 0, 0}, shallow_r, 50.0, alloc)
	testing.expect(t, sok, "shallow cone export")
	if sok {
		defer delete(sstep, alloc)
		sf: p21.File
		sperr := p21.parse(transmute([]byte)sstep, &sf, alloc)
		defer p21.file_destroy(&sf)
		testing.expect(t, sperr.message == "", "shallow cone parse")
		srep := analyze_step_brep_dfm(&sf, {0, 0, 1}, alloc)
		defer brep_dfm_report_destroy(&srep)
		testing.expect(t, srep.ok, "low cone draft is warning, not error")
		found, is_err := bdfm_has_code(&srep, "molding.cone_draft_low")
		testing.expect(t, found && !is_err, "molding.cone_draft_low warning")
	}
}
