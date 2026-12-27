package brep

import "core:fmt"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

// Role:   Pins the behaviour of the 2.5D contour post-processor (cnc_gcode.odin): one plunge/cut/
//         retract cycle per Z slice with a well-formed modal header and footer, the program-name
//         sanitizer (no comment break-out), every option/loop rejection path, and zero-leak caller
//         ownership of the emitted string plus the `.nc` file writer.
// Wiring: Calls emit_contour_gcode / write_contour_gcode with hand-built 2D rectangles only -- no
//         mesh, toolpath, slicer, or machine state is involved.

@(private = "file")
cgt_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// Every rejected option or loop set must fail loudly: a falsy ok, a message naming the reason, and
// no partial program the caller might ship to a machine.
@(private = "file")
cgt_expect_rejected :: proc(t: ^testing.T, label: string, loops: [][][2]f64, opts: GCode_Options) {
	gcode, err_msg, ok := emit_contour_gcode(loops, opts)
	defer delete(gcode)
	testing.expectf(t, !ok, "%s: emit must be rejected", label)
	testing.expectf(t, len(err_msg) > 0, "%s: rejection must name a reason, got an empty err_msg", label)
	testing.expectf(t, len(gcode) == 0, "%s: rejected emit must not return a partial program", label)
}

@(private = "file")
cgt_expect_contains :: proc(t: ^testing.T, program: string, needle: string) {
	testing.expectf(t, strings.contains(program, needle), "program must contain %q", needle)
}

@(test)
test_cgt_multi_pass_square_gcode :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// A 40 x 20 mm closed rectangle: four distinct vertices, closed by the emitter's return move.
	rect := [][2]f64{{0, 0}, {40, 0}, {40, 20}, {0, 20}}
	loops := [][][2]f64{rect}

	opts := DEFAULT_GCODE_OPTIONS
	opts.program_name = "cgt_square"
	opts.spindle_rpm = 14000
	opts.safe_z_mm = 6.0
	opts.cut_depth_mm = 3.0
	opts.step_down_mm = 1.0

	gcode, err_msg, ok := emit_contour_gcode(loops, opts)
	defer delete(gcode)

	testing.expectf(t, ok, "emit_contour_gcode must succeed, got: %s", err_msg)
	if !ok {
		return
	}

	// Header: comment block, then the modal state every following block relies on.
	testing.expect(
		t,
		strings.has_prefix(gcode, "(cgt_square)\nG21 G90 G17 G94\n"),
		"program must open with the sanitized name and the mm/absolute/XY/feed-per-minute header",
	)
	cgt_expect_contains(t, gcode, "G21 G90 G17 G94")
	cgt_expect_contains(t, gcode, "M3 S14000")

	// Footer: spindle stop, park on the clearance plane, program end.
	cgt_expect_contains(t, gcode, "M5")
	cgt_expect_contains(t, gcode, "M30")
	testing.expect(
		t,
		strings.has_suffix(gcode, "M5\nG0 Z6.000\nM30\n"),
		"program must close with M5, the safe-Z park, and M30",
	)

	// 3 mm of depth in 1 mm steps means exactly three Z passes, in descending order.
	z1 := strings.index(gcode, "Z-1.000")
	z2 := strings.index(gcode, "Z-2.000")
	z3 := strings.index(gcode, "Z-3.000")
	testing.expectf(t, z1 >= 0 && z2 > z1 && z3 > z2, "Z passes must descend: -1.000@%d, -2.000@%d, -3.000@%d", z1, z2, z3)
	cgt_expect_contains(t, gcode, "Z-1.000")
	cgt_expect_contains(t, gcode, "Z-2.000")
	cgt_expect_contains(t, gcode, "Z-3.000")

	// The contour itself: one plunge feed per pass and the three far corners of the rectangle.
	cgt_expect_contains(t, gcode, "G1 Z-3.000 F250.0")

	// A retract to the clearance plane after every pass, plus the header move and the footer park.
	retracts := strings.count(gcode, "G0 Z6.000")
	testing.expect_value(t, retracts, 5)

	testing.expect(t, !strings.contains(gcode, "-0.000"), "no block may print a negative zero coordinate")
}

@(test)
test_cgt_sanitization_and_rejections :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	rect := [][2]f64{{0, 0}, {40, 0}, {40, 20}, {0, 20}}
	loops := [][][2]f64{rect}

	// A hostile name would otherwise close the comment early and inject a real motion block.
	hostile := DEFAULT_GCODE_OPTIONS
	hostile.program_name = "(bad)\nG0 X999"

	gcode, err_msg, ok := emit_contour_gcode(loops, hostile)
	defer delete(gcode)

	testing.expectf(t, ok, "a sanitized program name must still emit, got: %s", err_msg)
	if ok {
		testing.expect(
			t,
			strings.has_prefix(gcode, "(badG0 X999)\n"),
			"parentheses and newlines must be stripped from the program name",
		)
		testing.expect(
			t,
			!strings.contains(gcode, "\n(bad)\n") && !strings.contains(gcode, "\nG0 X999"),
			"sanitized name must never break out of its comment to inject a G0 block",
		)
		// Exactly one comment pair: no leftover close paren can turn the rest into raw G-code.
		testing.expect_value(t, strings.count(gcode, "("), 1)
		testing.expect_value(t, strings.count(gcode, ")"), 1)
	}

	// Rejections: nothing to cut, a loop that cannot enclose area, then each bad option field.
	empty_loops: [][][2]f64
	cgt_expect_rejected(t, "empty loop list", empty_loops, DEFAULT_GCODE_OPTIONS)

	short_loop := [][2]f64{{0, 0}, {10, 10}}
	short_loops := [][][2]f64{short_loop}
	cgt_expect_rejected(t, "two-point loop", short_loops, DEFAULT_GCODE_OPTIONS)

	neg_depth := DEFAULT_GCODE_OPTIONS
	neg_depth.cut_depth_mm = -2.0
	cgt_expect_rejected(t, "negative cut_depth_mm", loops, neg_depth)

	zero_spindle := DEFAULT_GCODE_OPTIONS
	zero_spindle.spindle_rpm = 0
	cgt_expect_rejected(t, "zero spindle_rpm", loops, zero_spindle)

	bad_safe_z := DEFAULT_GCODE_OPTIONS
	bad_safe_z.safe_z_mm = 0.0
	cgt_expect_rejected(t, "zero safe_z_mm", loops, bad_safe_z)

	neg_safe_z := DEFAULT_GCODE_OPTIONS
	neg_safe_z.safe_z_mm = -3.0
	cgt_expect_rejected(t, "negative safe_z_mm", loops, neg_safe_z)
}

@(test)
test_cgt_write_file_and_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	rect := [][2]f64{{0, 0}, {40, 0}, {40, 20}, {0, 20}}
	loops := [][][2]f64{rect}

	opts := DEFAULT_GCODE_OPTIONS
	opts.program_name = "cgt_leak"
	opts.spindle_rpm = 14000
	opts.safe_z_mm = 6.0
	opts.cut_depth_mm = 3.0
	opts.step_down_mm = 1.0

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer cgt_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	// Success path: the buffer transfers to the caller and is released exactly once.
	gcode, err_msg, ok := emit_contour_gcode(loops, opts, alloc)
	testing.expectf(t, ok, "tracked emit must succeed, got: %s", err_msg)
	testing.expect(t, len(gcode) > 0, "tracked emit must return a program")
	delete(gcode, alloc)

	// Failure path: validation rejects before any builder exists, so nothing is owned.
	bad := opts
	bad.spindle_rpm = 0
	bad_code, bad_err, bad_ok := emit_contour_gcode(loops, bad, alloc)
	testing.expect(t, !bad_ok, "zero spindle_rpm must be rejected")
	testing.expect(t, len(bad_err) > 0, "rejection must carry an actionable message")
	delete(bad_code, alloc)

	// The file writer allocates and frees its own program; the tracker must stay empty.
	path := fmt.tprintf("/tmp/hwcad_cgt_%d.nc", os.get_pid())
	defer _ = os.remove(path)

	write_err, write_ok := write_contour_gcode(path, loops, opts)
	testing.expectf(t, write_ok, "write_contour_gcode failed: %s", write_err)
	testing.expect(t, os.exists(path), "the requested .nc file must exist on disk")

	data, read_err := os.read_entire_file_from_path(path, context.allocator)
	testing.expectf(t, read_err == nil, "reading back %s failed: %v", path, read_err)
	if read_err == nil {
		defer delete(data)
		body := string(data)
		testing.expect(t, strings.contains(body, "M30"), "the written program must terminate with M30")
		testing.expect(t, strings.contains(body, "G21 G90 G17 G94"), "the written program must carry the modal header")
		testing.expect(t, strings.contains(body, "Z-3.000"), "the written program must reach the full cut depth")
	}
}
