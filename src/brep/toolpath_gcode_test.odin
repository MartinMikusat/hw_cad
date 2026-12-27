package brep

import "core:math"
import "core:mem"
import "core:strconv"
import "core:strings"
import "core:testing"

import "hwcad:ir"
import "hwcad:mesh"

// Role:   End-to-end integration coverage for the CAM chain that nothing else joins in one test:
//         mesh -> slice_mesh_z (slice.odin) -> toolpath_run / toolpath_emit_gcode (toolpath.odin),
//         and slice contours -> emit_contour_gcode (cnc_gcode.odin). The 2.5D contour tests feed the
//         loops the slicer actually produced (a real tessellated solid) instead of a hand-built
//         rectangle, so loop closure, winding, and coordinate quantisation are exercised for real.
// Wiring: brep primitives (make_box / extrude_profile_mesh) -> solid_tessellate -> slice_mesh_z ->
//         emit_contour_gcode, plus the FDM estimator/emitter on the same meshes. Every allocation is
//         made through a mem.Tracking_Allocator and checked in the caller after the worker proc has
//         returned, so its own `defer` cleanups have already run.

G2W23_BOX_XY :: [2]f64{40, 25}
G2W23_BOX_Z :: f64(10)
G2W23_PLATE_XY :: [2]f64{40, 30}
G2W23_PLATE_Z :: f64(8)

@(private = "file")
g2w23_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

// Character of a G-code numeric word body ("-12.345", "0.2", "+5").
@(private = "file")
g2w23_number_char :: proc(c: u8) -> bool {
	return (c >= '0' && c <= '9') || c == '.' || c == '-' || c == '+'
}

// Value of the first `<letter><number>` word on a line ("G1 X12.345 Y0.000" with 'Y' -> 0.0).
// A bare letter with no numeric body ("G28 X Y Z") is skipped rather than mis-parsed.
@(private = "file")
g2w23_axis_word :: proc(line: string, letter: u8) -> (value: f64, has: bool) {
	for i := 0; i < len(line); i += 1 {
		if line[i] != letter {
			continue
		}
		j := i + 1
		for j < len(line) && g2w23_number_char(line[j]) {
			j += 1
		}
		if j == i + 1 {
			continue
		}
		parsed, ok := strconv.parse_f64(line[i + 1:j])
		if ok {
			return parsed, true
		}
	}
	return 0, false
}

@(private = "file")
g2w23_line_count :: proc(text: string, prefix: string) -> int {
	count := 0
	for line in strings.split_lines(text, context.temp_allocator) {
		if strings.has_prefix(line, prefix) {
			count += 1
		}
	}
	return count
}

// Every `<letter><number>` word in the program must parse to a finite value: a post-processor that
// emitted "Xnan"/"Zinf" would hand the machine a program it cannot execute. Comment text such as
// "; infill=0.200" is ignored because its number is not attached to a letter.
@(private = "file")
g2w23_numbers_finite :: proc(program: string) -> bool {
	for line in strings.split_lines(program, context.temp_allocator) {
		for i := 0; i < len(line); i += 1 {
			c := line[i]
			is_letter := (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z')
			if !is_letter {
				continue
			}
			j := i + 1
			for j < len(line) && g2w23_number_char(line[j]) {
				j += 1
			}
			if j == i + 1 {
				continue
			}
			value, ok := strconv.parse_f64(line[i + 1:j])
			if ok && !g2w23_finite(value) {
				return false
			}
			i = j - 1
		}
	}
	return true
}

// What a post-processed contour program says, read back from the emitted text only: XY extents of
// every positioned block, the plunge/move counts, and the Z envelope.
G2W23_Program_Scan :: struct {
	lo:            [2]f64,
	hi:            [2]f64,
	has_xy:        bool,
	plunge_count:  int, // "G1 Z-..." blocks: one per pass per loop.
	contour_moves: int, // "G1 X..." blocks: the contour edges themselves.
	min_z:         f64,
	max_z:         f64,
	has_z:         bool,
}

@(private = "file")
g2w23_scan_program :: proc(program: string) -> (scan: G2W23_Program_Scan) {
	for line in strings.split_lines(program, context.temp_allocator) {
		if strings.has_prefix(line, "G1 Z") {
			scan.plunge_count += 1
		}
		if strings.has_prefix(line, "G1 X") {
			scan.contour_moves += 1
		}
		x, has_x := g2w23_axis_word(line, 'X')
		y, has_y := g2w23_axis_word(line, 'Y')
		if has_x && has_y {
			if !scan.has_xy {
				scan.lo = {x, y}
				scan.hi = {x, y}
				scan.has_xy = true
			} else {
				scan.lo[0] = min(scan.lo[0], x)
				scan.lo[1] = min(scan.lo[1], y)
				scan.hi[0] = max(scan.hi[0], x)
				scan.hi[1] = max(scan.hi[1], y)
			}
		}
		if z, has := g2w23_axis_word(line, 'Z'); has {
			if !scan.has_z {
				scan.min_z = z
				scan.max_z = z
				scan.has_z = true
			} else {
				scan.min_z = min(scan.min_z, z)
				scan.max_z = max(scan.max_z, z)
			}
		}
	}
	return scan
}

// Slice, then post-process the loops the slicer produced. Returns the owned program, the loop/point
// counts and the pass count so the caller can reason about the emitted block counts.
@(private = "file")
g2w23_slice_emit :: proc(
	m: ^mesh.Tri_Mesh,
	z_mm: f64,
	opts: GCode_Options,
	a: mem.Allocator,
) -> (program: string, loops: int, points: int, ok: bool) {
	sr, slice_ok := slice_mesh_z(m, z_mm, allocator = a)
	defer slice_result_destroy(&sr)
	if !slice_ok || len(sr.loops) == 0 {
		return "", 0, 0, false
	}
	for loop in sr.loops {
		points += len(loop)
	}
	emitted, _, emit_ok := emit_contour_gcode(sr.loops, opts, a)
	if !emit_ok {
		return "", 0, 0, false
	}
	return emitted, len(sr.loops), points, true
}

// Assert a tracker saw every byte come back, then release the tracker itself.
@(private = "file")
g2w23_expect_clean :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(tracker.allocation_map) == 0, "pipeline leaked %d allocations", len(tracker.allocation_map))
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// Box contour: one loop, three step-down passes to -cut_depth, XY extents equal to the box.
@(private = "file")
g2w23_check_box_contour :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, opts: GCode_Options, a: mem.Allocator) {
	sr, slice_ok := slice_mesh_z(m, G2W23_BOX_Z * 0.5, allocator = a)
	defer slice_result_destroy(&sr)
	if !testing.expectf(t, slice_ok, "a %.0fx%.0fx%.0f box must slice at z=%.1f", G2W23_BOX_XY[0], G2W23_BOX_XY[1], G2W23_BOX_Z, G2W23_BOX_Z * 0.5) {
		return
	}
	if !testing.expectf(t, len(sr.loops) == 1, "a solid box has exactly one contour, got %d", len(sr.loops)) {
		return
	}
	loop := sr.loops[0]
	testing.expectf(t, len(loop) >= 4, "the sliced contour needs at least three vertices plus the repeated start, got %d", len(loop))
	testing.expectf(t, loop[0] == loop[len(loop) - 1], "slice loops must repeat their first point")

	program, _, _, emit_ok := g2w23_slice_emit(m, G2W23_BOX_Z * 0.5, opts, a)
	defer delete(program, a)
	if !testing.expectf(t, emit_ok, "emit_contour_gcode must post-process the sliced contour") {
		return
	}

	// Header: sanitized name, then the modal state the rest of the program depends on.
	testing.expectf(
		t,
		strings.has_prefix(program, "(g2w23_box)\nG21 G90 G17 G94\n"),
		"program must open with the sanitized name and the mm/absolute/XY/feed-per-minute header",
	)
	testing.expect(t, strings.contains(program, "M3 S9000"))
	testing.expect(t, strings.contains(program, "M5"))
	testing.expect(t, strings.contains(program, "M30"))
	testing.expect(
		t,
		strings.has_suffix(program, "M5\nG0 Z5.000\nM30\n"),
		"program must close with M5, the safe-Z park, and M30",
	)

	scan := g2w23_scan_program(program)
	if !testing.expectf(t, scan.has_xy, "the program must contain at least one positioned block") {
		return
	}
	// 3 mm of depth in 1 mm steps: exactly three plunge passes, descending to -cut_depth.
	testing.expectf(t, scan.plunge_count == 3, "expected 3 plunge passes, got %d", scan.plunge_count)
	testing.expectf(t, scan.contour_moves >= 3, "the contour needs real XY moves, got %d", scan.contour_moves)
	testing.expectf(t, scan.has_z, "the program must contain Z words")
	testing.expectf(t, abs(scan.min_z + 3.0) < 5e-4, "the final pass must land on -cut_depth=-3.000, got %v", scan.min_z)
	testing.expectf(t, abs(scan.max_z - 5.0) < 5e-4, "the clearance plane must be safe_z=5.000, got %v", scan.max_z)

	// The sliced contour spans the whole box, not a shrunken chord approximation of it.
	testing.expectf(t, abs(scan.lo[0]) < 0.01, "X min must be 0, got %v", scan.lo[0])
	testing.expectf(t, abs(scan.lo[1]) < 0.01, "Y min must be 0, got %v", scan.lo[1])
	testing.expectf(t, abs(scan.hi[0] - G2W23_BOX_XY[0]) < 0.01, "X max must be %.1f, got %v", G2W23_BOX_XY[0], scan.hi[0])
	testing.expectf(t, abs(scan.hi[1] - G2W23_BOX_XY[1]) < 0.01, "Y max must be %.1f, got %v", G2W23_BOX_XY[1], scan.hi[1])

	testing.expect(t, !strings.contains(program, "-0.000"), "no block may print a negative zero coordinate")
	testing.expectf(t, g2w23_numbers_finite(program), "every numeric word in the program must be finite")
}

// Holed plate contour: >= 2 loops, and every loop gets its own full plunge/retract pass count.
@(private = "file")
g2w23_check_multi_loop_contour :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, opts: GCode_Options, a: mem.Allocator) {
	sr, slice_ok := slice_mesh_z(m, G2W23_PLATE_Z * 0.5, allocator = a)
	defer slice_result_destroy(&sr)
	if !testing.expectf(t, slice_ok, "the holed plate must slice at z=%.1f", G2W23_PLATE_Z * 0.5) {
		return
	}
	if !testing.expectf(t, len(sr.loops) >= 2, "a plate with a bore must yield >= 2 closed loops, got %d", len(sr.loops)) {
		return
	}
	for loop, i in sr.loops {
		testing.expectf(t, len(loop) >= 4, "loop %d needs >= 3 vertices plus the repeated start, got %d", i, len(loop))
		testing.expectf(t, loop[0] == loop[len(loop) - 1], "loop %d must repeat its first point", i)
	}
	// Outer 40 x 30 mm minus a 10 x 10 mm bore: the bounds must stay the outer rectangle.
	testing.expectf(
		t,
		abs(sr.area_mm2 - (G2W23_PLATE_XY[0] * G2W23_PLATE_XY[1] - 100.0)) < 0.5,
		"plate net area must be %.1f mm2, got %v",
		G2W23_PLATE_XY[0] * G2W23_PLATE_XY[1] - 100.0,
		sr.area_mm2,
	)

	program, loop_count, point_count, emit_ok := g2w23_slice_emit(m, G2W23_PLATE_Z * 0.5, opts, a)
	defer delete(program, a)
	if !testing.expectf(t, emit_ok, "emit_contour_gcode must post-process a multi-loop layer") {
		return
	}
	testing.expectf(t, loop_count >= 2, "the emitter must receive >= 2 loops, got %d", loop_count)
	testing.expectf(t, point_count >= loop_count * 4, "the loops must carry real vertices, got %d points", point_count)

	// 2.4 mm of depth in 0.8 mm steps is 3 passes per loop, plus the single header move.
	passes := 3
	scan := g2w23_scan_program(program)
	expected_plunges := loop_count * passes
	testing.expectf(
		t,
		scan.plunge_count == expected_plunges,
		"every loop must plunge once per pass: expected %d plunge blocks for %d loops, got %d",
		expected_plunges,
		loop_count,
		scan.plunge_count,
	)
	// One clearance move in the header, one retract per pass, one park in the footer.
	retracts := strings.count(program, "G0 Z5.000")
	testing.expectf(
		t,
		retracts == expected_plunges + 2,
		"every pass must retract to the clearance plane: expected %d retracts (+header, +footer), got %d",
		expected_plunges,
		retracts,
	)
	testing.expectf(t, scan.contour_moves >= loop_count * 3, "each loop needs contour moves, got %d", scan.contour_moves)
	if !testing.expectf(t, scan.has_z && scan.has_xy, "the program must carry both XY and Z words") {
		return
	}
	testing.expectf(t, abs(scan.min_z + 2.4) < 5e-4, "the final pass must land on -2.400, got %v", scan.min_z)
	testing.expectf(t, abs(scan.max_z - 5.0) < 5e-4, "the clearance plane must be safe_z=5.000, got %v", scan.max_z)
	testing.expectf(t, abs(scan.lo[0]) < 0.01 && abs(scan.lo[1]) < 0.01, "the outer contour must start at 0,0, got %v", scan.lo)
	testing.expectf(
		t,
		abs(scan.hi[0] - G2W23_PLATE_XY[0]) < 0.01 && abs(scan.hi[1] - G2W23_PLATE_XY[1]) < 0.01,
		"the outer contour must reach %.0fx%.0f, got %v",
		G2W23_PLATE_XY[0],
		G2W23_PLATE_XY[1],
		scan.hi,
	)
	testing.expect(t, !strings.contains(program, "-0.000"), "no block may print a negative zero coordinate")
	testing.expectf(t, g2w23_numbers_finite(program), "every numeric word in the program must be finite")
}

// FDM pipeline: the shared engine (measure), the estimator, the emit mode of the same engine, and the
// public emitter must agree on a finite, positive, G1-bearing program.
@(private = "file")
g2w23_check_toolpath_pipeline :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, a: mem.Allocator) {
	cfg := DEFAULT_TOOLPATH_CONFIG
	cfg.layer_height_mm = 0.25
	cfg.infill_ratio = 0.5
	cfg.perimeters = 2
	normalized := toolpath_config_normalize(cfg)

	// Measure-only mode through the shared engine.
	measured, run_ok := toolpath_run(m, normalized, a, nil)
	if !testing.expectf(t, run_ok, "toolpath_run must measure a 30x20x10 box") {
		return
	}
	testing.expectf(t, toolpath_stats_finite(measured), "measured stats must be finite and non-negative: %v", measured)
	testing.expectf(t, measured.layer_count > 0, "layer_count must be positive, got %d", measured.layer_count)
	testing.expect_value(t, measured.layer_count, 40)
	testing.expectf(t, measured.perimeter_len_mm > 0, "perimeter length must be positive, got %v", measured.perimeter_len_mm)
	testing.expectf(t, measured.infill_len_mm > 0, "50%% infill must produce strokes, got %v", measured.infill_len_mm)
	testing.expectf(t, measured.extruded_vol_mm3 > 0, "extruded volume must be positive, got %v", measured.extruded_vol_mm3)
	testing.expectf(t, measured.filament_len_mm > 0, "filament length must be positive, got %v", measured.filament_len_mm)
	testing.expectf(t, measured.filament_mass_g > 0, "filament mass must be positive, got %v", measured.filament_mass_g)
	testing.expectf(t, measured.estimated_time_s > 0, "estimated time must be positive, got %v", measured.estimated_time_s)
	testing.expectf(
		t,
		measured.perimeter_len_mm + measured.infill_len_mm > measured.travel_len_mm * 0.01,
		"extrusion length must be comparable to travel, got %v vs %v",
		measured.perimeter_len_mm + measured.infill_len_mm,
		measured.travel_len_mm,
	)

	// The public estimator must reproduce the shared engine byte for byte.
	estimate, estimate_ok := toolpath_estimate(m, cfg, a)
	if !testing.expectf(t, estimate_ok, "toolpath_estimate must accept the same mesh") {
		return
	}
	testing.expect_value(t, estimate.layer_count, measured.layer_count)
	testing.expectf(t, abs(estimate.perimeter_len_mm - measured.perimeter_len_mm) < 1e-9, "estimator must match the engine")
	testing.expectf(t, abs(estimate.infill_len_mm - measured.infill_len_mm) < 1e-9, "estimator infill must match the engine")
	testing.expectf(t, abs(estimate.filament_len_mm - measured.filament_len_mm) < 1e-9, "estimator filament must match the engine")

	// Emit mode of the same engine: ownership of the builder buffer moves to the caller.
	sb := strings.builder_make_len_cap(0, 8192, a)
	emitted, emitted_ok := toolpath_run(m, normalized, a, &sb)
	program := strings.to_string(sb)
	defer delete(program, a)
	if !testing.expectf(t, emitted_ok, "toolpath_run must emit G-code for the same mesh") {
		return
	}
	testing.expectf(t, len(program) > 0, "the emitted program must not be empty")
	testing.expect_value(t, emitted.layer_count, measured.layer_count)
	testing.expectf(t, abs(emitted.filament_len_mm - measured.filament_len_mm) < 1e-9, "emit and measure must agree")
	testing.expect(t, strings.contains(program, ";LAYER_CHANGE"))
	testing.expect(t, strings.contains(program, "G1 X"))
	testing.expect(t, strings.contains(program, "G0 Z"))
	testing.expectf(t, g2w23_numbers_finite(program), "every numeric word in the toolpath must be finite")
	moves := g2w23_line_count(program, "G1 ")
	testing.expectf(t, moves > 10, "expected many extruding moves, got %d", moves)

	// The public emitter wraps the same engine with homing/heating and a final lift.
	fdm, stats, gcode_ok := toolpath_emit_gcode(m, cfg, a)
	defer delete(fdm, a)
	if !testing.expectf(t, gcode_ok, "toolpath_emit_gcode must accept the same mesh") {
		return
	}
	testing.expectf(t, toolpath_stats_finite(stats), "emitted stats must be finite and non-negative: %v", stats)
	testing.expect_value(t, stats.layer_count, measured.layer_count)
	testing.expect(t, strings.has_prefix(fdm, "; hw_cad FDM toolpath\n"))
	testing.expect(t, strings.contains(fdm, "M82"))
	testing.expect(t, strings.contains(fdm, "G28 X Y Z"))
	testing.expect(t, strings.contains(fdm, "G92 E0"))
	testing.expect(t, strings.contains(fdm, "M104 S0"))
	testing.expect(t, strings.has_suffix(fdm, "\n"))
	testing.expectf(t, g2w23_line_count(fdm, "G1 X") > 10, "the FDM program needs real extruding moves")
	testing.expectf(t, g2w23_numbers_finite(fdm), "every numeric word in the FDM program must be finite")
	testing.expectf(t, stats.filament_len_mm > 0, "the FDM program must consume filament, got %v", stats.filament_len_mm)
}

@(test)
test_slice_to_cnc_contour_gcode_box :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	doc: ir.Document
	ir.document_init(&doc, "slice to cnc box")
	defer ir.document_destroy(&doc)

	box, err := make_box(&doc, "box", G2W23_BOX_XY[0], G2W23_BOX_XY[1], G2W23_BOX_Z)
	defer solid_destroy(&box)
	if !testing.expectf(t, err.kind == .None, "box build failed: %s", err.message) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	opts := DEFAULT_GCODE_OPTIONS
	opts.program_name = "g2w23_box"
	opts.spindle_rpm = 9000
	opts.safe_z_mm = 5.0
	opts.cut_depth_mm = 3.0
	opts.step_down_mm = 1.0

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	a := mem.tracking_allocator(&tracker)

	g2w23_check_box_contour(t, &m, opts, a)
	// The helper has returned, so every `defer` inside it (slice result, program) has already run.
	g2w23_expect_clean(t, &tracker)
}

@(test)
test_slice_to_cnc_contour_gcode_multi_loop :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	doc: ir.Document
	ir.document_init(&doc, "slice to cnc multi loop")
	defer ir.document_destroy(&doc)

	// 40 x 30 mm plate with a 10 x 10 mm bore, extruded 8 mm: every slice is two closed loops.
	profile := [][][2]f64{
		{{0, 0}, {G2W23_PLATE_XY[0], 0}, {G2W23_PLATE_XY[0], G2W23_PLATE_XY[1]}, {0, G2W23_PLATE_XY[1]}},
		{{15, 10}, {25, 10}, {25, 20}, {15, 20}},
	}
	m, _, err := extrude_profile_mesh(&doc, "plate", profile, G2W23_PLATE_Z)
	defer mesh.mesh_destroy(&m)
	if !testing.expectf(t, err.kind == .None, "holed plate build failed: %s", err.message) {
		return
	}

	opts := DEFAULT_GCODE_OPTIONS
	opts.program_name = "g2w23_plate"
	opts.spindle_rpm = 12000
	opts.safe_z_mm = 5.0
	opts.cut_depth_mm = 2.4
	opts.step_down_mm = 0.8

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	a := mem.tracking_allocator(&tracker)

	g2w23_check_multi_loop_contour(t, &m, opts, a)
	g2w23_expect_clean(t, &tracker)
}

@(test)
test_toolpath_pipeline_end_to_end_stats :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	doc: ir.Document
	ir.document_init(&doc, "toolpath pipeline")
	defer ir.document_destroy(&doc)

	box, err := make_box(&doc, "box", 30, 20, 10)
	defer solid_destroy(&box)
	if !testing.expectf(t, err.kind == .None, "box build failed: %s", err.message) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	a := mem.tracking_allocator(&tracker)

	g2w23_check_toolpath_pipeline(t, &m, a)
	g2w23_expect_clean(t, &tracker)
}
