package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

@(private = "file")
tbtt_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbt: leaked %v bytes from %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbt: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(private = "file")
tbtt_count_faces :: proc(s: ^TBRep_Solid) -> (total, torus: int) {
	total = len(s.faces)
	for f in s.faces {
		if f.surf_kind == .Analytic && f.analytic.kind == .Torus {
			torus += 1
		}
	}
	return
}

@(private = "file")
tbtt_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

@(private = "file")
tbtt_free_step :: proc(step: string, alloc: mem.Allocator) {
	if len(step) > 0 {
		delete(step, alloc)
	}
}

@(private = "file")
tbtt_expect_bounds :: proc(t: ^testing.T, tag: string, got_lo, got_hi, want_lo, want_hi: [3]f64, tol: f64) -> bool {
	ok := true
	for i in 0 ..< 3 {
		if math.abs(got_lo[i] - want_lo[i]) > tol {
			testing.expectf(t, false, "%s: bounds_min[%d] = %.9f, want %.9f (tol %v)", tag, i, got_lo[i], want_lo[i], tol)
			ok = false
		}
		if math.abs(got_hi[i] - want_hi[i]) > tol {
			testing.expectf(t, false, "%s: bounds_max[%d] = %.9f, want %.9f (tol %v)", tag, i, got_hi[i], want_hi[i], tol)
			ok = false
		}
	}
	return ok
}

@(private = "file")
tbtt_roundtrip_torus :: proc(
	t: ^testing.T,
	tag: string,
	center: [3]f64,
	major_r: f64,
	minor_r: f64,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, stats: STEP_Tess_Stats, ok: bool) {
	step, export_ok := export_analytic_torus_step(tag, center, major_r, minor_r, alloc)
	defer tbtt_free_step(step, alloc)
	testing.expectf(t, export_ok, "%s: export_analytic_torus_step rejected the torus", tag)
	if !export_ok {
		return {}, {}, false
	}
	testing.expectf(t, strings.contains(step, "TOROIDAL_SURFACE"), "%s: STEP document has no TOROIDAL_SURFACE entity", tag)
	face_count := strings.count(step, "ADVANCED_FACE")
	testing.expectf(t, face_count == 1, "%s: expected 1 ADVANCED_FACE entity, got %v", tag, face_count)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, {}, false
	}

	m, stats, ok = tessellate_step_file(&f, 16, alloc)
	testing.expectf(t, ok, "%s: tessellate_step_file rejected the exported torus", tag)
	testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v", tag, stats.faces_skipped)
	testing.expectf(t, stats.faces_torus == 1, "%s: expected 1 torus face, got %v", tag, stats.faces_torus)
	if !ok {
		return {}, {}, false
	}
	return m, stats, true
}

@(private = "file")
tbtt_expect_reject_case :: proc(
	t: ^testing.T,
	tag: string,
	s: ^TBRep_Solid,
	center: [3]f64,
	major_r: f64,
	minor_r: f64,
	alloc: mem.Allocator,
) {
	before := len(s.faces)
	added := tbrep_add_torus_face(s, center, {1, 0, 0}, {0, 0, 1}, major_r, minor_r)
	testing.expectf(t, !added, "%s: tbrep_add_torus_face must reject the invalid torus", tag)
	testing.expectf(t, len(s.faces) == before, "%s: rejected tbrep_add_torus_face modified the solid", tag)

	built_solid, built := tbrep_make_torus(tag, center, major_r, minor_r, alloc)
	testing.expectf(t, !built, "%s: tbrep_make_torus must reject the invalid torus", tag)
	if built {
		tbrep_destroy(&built_solid)
	}

	step, exported := export_analytic_torus_step(tag, center, major_r, minor_r, alloc)
	testing.expectf(t, !exported, "%s: export_analytic_torus_step must reject the invalid torus", tag)
	testing.expectf(t, len(step) == 0, "%s: rejecting exporter must return an empty string, got %v bytes", tag, len(step))
	tbtt_free_step(step, alloc)
}

@(test)
test_tbt_torus_counts_bounds_and_formulas :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbtt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, made := tbrep_make_torus("tbt_ring", {2, -3, 5}, 20, 5, alloc)
	testing.expect(t, made, "tbrep_make_torus must build the ring torus")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	total, torus := tbtt_count_faces(&s)
	testing.expect_value(t, total, 1)
	testing.expect_value(t, torus, 1)

	want_volume := 2.0 * math.PI * math.PI * 20.0 * 25.0
	want_area := 4.0 * math.PI * math.PI * 20.0 * 5.0
	got_volume := tbrep_torus_volume(20, 5)
	got_area := tbrep_torus_area(20, 5)
	testing.expectf(t, math.abs(got_volume - want_volume) <= 1e-9, "tbrep_torus_volume(20, 5) = %.12f, want %.12f", got_volume, want_volume)
	testing.expectf(t, math.abs(got_area - want_area) <= 1e-9, "tbrep_torus_area(20, 5) = %.12f, want %.12f", got_area, want_area)

	lo, hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, bounds_ok, "tbrep_analytic_bounds must accept the analytic torus")
	if bounds_ok {
		tbtt_expect_bounds(t, "tbt_ring", lo, hi, [3]f64{-23, -28, -20}, [3]f64{27, 22, 30}, 1e-9)
	}
}

@(test)
test_tbt_export_torus_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbtt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	m, stats, ok := tbtt_roundtrip_torus(t, "tbt_exp", {0, 0, 0}, 20, 5, alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_torus, 1)
	want_volume := 2.0 * math.PI * math.PI * 20.0 * 25.0
	rel := tbtt_rel_err(m.volume_mm3, want_volume)
	testing.expectf(t, rel <= 0.10, "tbt_exp: tessellated volume %.6f deviates %.4f from analytic %.6f (limit 0.10)", m.volume_mm3, rel, want_volume)
}

@(test)
test_tbt_offset_torus_roundtrip :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbtt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	m, stats, ok := tbtt_roundtrip_torus(t, "tbt_offset", {10, -5, 8}, 15, 3, alloc)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expect_value(t, stats.faces_skipped, 0)
	lo := [3]f64{f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}
	hi := [3]f64{f64(m.bounds_max[0]), f64(m.bounds_max[1]), f64(m.bounds_max[2])}
	tbtt_expect_bounds(t, "tbt_offset", lo, hi, [3]f64{-8, -23, 5}, [3]f64{28, 13, 11}, 0.5)
}

@(test)
test_tbt_direct_add_tilted_torus :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbtt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s: TBRep_Solid
	tbrep_init(&s, "tbt_tilted", alloc)
	defer tbrep_destroy(&s)

	added := tbrep_add_torus_face(&s, {1, 2, 3}, {1, 0, 0}, {0, 1, 0}, 10, 2)
	testing.expect(t, added, "tbrep_add_torus_face must accept a Y-axis torus frame")
	total, torus := tbtt_count_faces(&s)
	testing.expect_value(t, total, 1)
	testing.expect_value(t, torus, 1)
	if total == 1 {
		testing.expect(t, s.faces[0].surf_kind == .Analytic, "tbt_tilted: face must be analytic")
		testing.expect(t, s.faces[0].analytic.kind == .Torus, "tbt_tilted: face must be a torus")
	}
}

@(test)
test_tbt_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbtt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s: TBRep_Solid
	tbrep_init(&s, "tbt_guards", alloc)
	defer tbrep_destroy(&s)

	nan := math.nan_f64()
	tbtt_expect_reject_case(t, "tbt_horn_equal", &s, {0, 0, 0}, 5, 5, alloc)
	tbtt_expect_reject_case(t, "tbt_self_intersecting", &s, {0, 0, 0}, 5, 6, alloc)
	tbtt_expect_reject_case(t, "tbt_zero_minor", &s, {0, 0, 0}, 10, 0, alloc)
	tbtt_expect_reject_case(t, "tbt_negative_minor", &s, {0, 0, 0}, 10, -2, alloc)
	tbtt_expect_reject_case(t, "tbt_zero_major", &s, {0, 0, 0}, 0, 2, alloc)
	tbtt_expect_reject_case(t, "tbt_negative_major", &s, {0, 0, 0}, -10, 2, alloc)
	tbtt_expect_reject_case(t, "tbt_nan_center_x", &s, {nan, 0, 0}, 20, 5, alloc)
	tbtt_expect_reject_case(t, "tbt_nan_center_y", &s, {0, nan, 0}, 20, 5, alloc)
	tbtt_expect_reject_case(t, "tbt_nan_center_z", &s, {0, 0, nan}, 20, 5, alloc)
	tbtt_expect_reject_case(t, "tbt_nan_major", &s, {0, 0, 0}, nan, 5, alloc)
	tbtt_expect_reject_case(t, "tbt_nan_minor", &s, {0, 0, 0}, 20, nan, alloc)

	nil_ok := tbrep_add_torus_face(nil, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 20, 5)
	testing.expect(t, !nil_ok, "tbrep_add_torus_face must reject a nil solid")
	testing.expect_value(t, len(s.faces), 0)
}
