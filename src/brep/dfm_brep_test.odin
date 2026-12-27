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
}
