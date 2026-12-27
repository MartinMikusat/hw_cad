package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

@(private = "file")
tbs_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbs: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbs: bad free of %v from %v", entry.memory, entry.location)
	}
	testing.expectf(t, len(track.allocation_map) == 0, "tbs: %v outstanding allocations", len(track.allocation_map))
	testing.expectf(t, len(track.bad_free_array) == 0, "tbs: %v bad frees", len(track.bad_free_array))
}

@(private = "file")
tbs_near :: proc(got, want, tol: f64) -> bool {
	return math.abs(got - want) <= tol
}

@(private = "file")
tbs_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

@(private = "file")
tbs_step_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (
	m: mesh.Tri_Mesh,
	stats: STEP_Tess_Stats,
	ok: bool,
) {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}
	testing.expectf(t, exported, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !exported {
		return {}, {}, false
	}
	testing.expectf(t, strings.contains(step, "AP242"), "%s: exported document must carry the AP242 marker", tag)
	testing.expectf(t, strings.contains(step, "ADVANCED_FACE"), "%s: exported document has no ADVANCED_FACE entity", tag)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, {}, false
	}

	tess_ok: bool
	m, stats, tess_ok = tessellate_step_file(&f, grid, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		return {}, stats, false
	}
	return m, stats, true
}

@(test)
test_tbs_twelve_hole_plate_export_and_validate :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	PLATE_W :: 120.0
	PLATE_D :: 60.0
	PLATE_H :: 8.0

	holes: [12]TBRep_Hole
	for row in 0 ..< 4 {
		for col in 0 ..< 3 {
			holes[row * 3 + col] = TBRep_Hole{
				center = {20.0 + f64(col) * 40.0, 9.0 + f64(row) * 14.0},
				radius = 3.0,
			}
		}
	}

	s, make_err, made := tbrep_make_plate_with_holes(
		"tbs_twelve_hole_plate",
		{0, 0, 0},
		{PLATE_W, PLATE_D, PLATE_H},
		holes[:],
		32,
		alloc,
	)
	testing.expectf(t, made, "tbs_twelve_hole_plate: tbrep_make_plate_with_holes failed: %s", make_err)
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expect_value(t, len(s.faces), 18)
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbs_twelve_hole_plate: validator rejected the solid: %s", report.message)
	testing.expect_value(t, report.hole_count, 24)

	m, stats, roundtrip_ok := tbs_step_roundtrip(t, &s, 12, "tbs_twelve_hole_plate", alloc)
	if !roundtrip_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 6)
	testing.expect_value(t, stats.faces_cyl, 12)

	want_vol := (PLATE_W * PLATE_D - 12.0 * math.PI * 3.0 * 3.0) * PLATE_H
	got_vol := math.abs(m.volume_mm3)
	rel := tbs_rel_err(got_vol, want_vol)
	testing.expectf(
		t,
		rel <= 0.04,
		"tbs_twelve_hole_plate: volume %.6f, want %.6f (%.4f%% error, limit 4%%)",
		got_vol,
		want_vol,
		rel * 100.0,
	)
}

@(test)
test_tbs_eight_sequential_hole_subtractions :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	BOX_X :: 100.0
	BOX_Y :: 40.0
	BOX_Z :: 6.0
	HOLE_R :: 3.0
	HOLE_Y :: 20.0
	HOLE_COUNT :: 8

	s, box_ok := tbrep_make_box("tbs_eight_sequential_holes", {0, 0, 0}, {BOX_X, BOX_Y, BOX_Z}, alloc)
	testing.expectf(t, box_ok, "tbs_eight_sequential_holes: tbrep_make_box must accept a 100x40x6 box")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&s)
	testing.expect_value(t, len(s.faces), 6)

	for i in 0 ..< HOLE_COUNT {
		cx := 8.0 + f64(i) * 12.0
		err, hole_ok := tbrep_subtract_through_hole(&s, cx, HOLE_Y, HOLE_R, 32)
		testing.expectf(t, hole_ok, "tbs_eight_sequential_holes: subtraction %d at x=%.3f failed: %s", i, cx, err)
		if !hole_ok {
			return
		}
		testing.expectf(
			t,
			len(s.faces) == 6 + i + 1,
			"tbs_eight_sequential_holes: expected %d faces after subtraction %d, got %d",
			6 + i + 1,
			i,
			len(s.faces),
		)
	}
	testing.expect_value(t, len(s.faces), 14)

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbs_eight_sequential_holes: validator rejected the solid: %s", report.message)

	want_vol := BOX_X * BOX_Y * BOX_Z - f64(HOLE_COUNT) * math.PI * HOLE_R * HOLE_R * BOX_Z
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbs_eight_sequential_holes: tbrep_analytic_volume must succeed")
	if vol_ok {
		rel := tbs_rel_err(math.abs(got_vol), want_vol)
		testing.expectf(
			t,
			rel <= 0.01,
			"tbs_eight_sequential_holes: analytic volume %.6f, want %.6f (%.4f%% error, limit 1%%)",
			got_vol,
			want_vol,
			rel * 100.0,
		)
	}
}

@(test)
test_tbs_sequential_plane_cuts_octant :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbs_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	box, box_ok := tbrep_make_box("tbs_sequential_plane_cuts_octant", {0, 0, 0}, {20, 20, 20}, alloc)
	testing.expectf(t, box_ok, "tbs_octant: tbrep_make_box must accept a 20x20x20 box")
	if !box_ok {
		return
	}
	defer tbrep_destroy(&box)

	xcut, xok := tbrep_cut_plane(&box, {10, 0, 0}, {1, 0, 0}, true, alloc)
	testing.expectf(t, xok, "tbs_octant: x=10 plane cut must succeed")
	if !xok {
		return
	}
	defer tbrep_destroy(&xcut)

	ycut, yok := tbrep_cut_plane(&xcut, {0, 10, 0}, {0, 1, 0}, true, alloc)
	testing.expectf(t, yok, "tbs_octant: y=10 plane cut must succeed")
	if !yok {
		return
	}
	defer tbrep_destroy(&ycut)

	octant, zok := tbrep_cut_plane(&ycut, {0, 0, 10}, {0, 0, 1}, true, alloc)
	testing.expectf(t, zok, "tbs_octant: z=10 plane cut must succeed")
	if !zok {
		return
	}
	defer tbrep_destroy(&octant)

	report := tbrep_validate_solid(&octant)
	testing.expectf(t, report.valid, "tbs_octant: validator rejected the solid: %s", report.message)

	vol, vol_ok := tbrep_analytic_volume(&octant)
	testing.expect(t, vol_ok, "tbs_octant: tbrep_analytic_volume must succeed")
	if vol_ok {
		testing.expectf(t, tbs_near(vol, 1000.0, 1e-8), "tbs_octant: volume %.12f, want 1000.0 (+-1e-8)", vol)
	}

	area, area_ok := tbrep_analytic_surface_area(&octant)
	testing.expect(t, area_ok, "tbs_octant: tbrep_analytic_surface_area must succeed")
	if area_ok {
		testing.expectf(t, tbs_near(area, 600.0, 1e-8), "tbs_octant: area %.12f, want 600.0 (+-1e-8)", area)
	}

	m, stats, roundtrip_ok := tbs_step_roundtrip(t, &octant, 12, "tbs_octant", alloc)
	if !roundtrip_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expect_value(t, stats.faces_skipped, 0)
}
