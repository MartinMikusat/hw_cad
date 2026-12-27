package brep

import "core:fmt"
import "core:math"
import "core:os"
import "core:strings"

// Role:   Pure-Odin 2.5D CNC contour post-processor. Closed 2D polyline toolpaths ([][][2]f64) become
//         a clean, readable ISO RS-274 program (GRBL / LinuxCNC / Haas compatible): mm + absolute +
//         XY-plane header, spindle on, one step-down pass per Z slice (rapid, plunge, contour, rapid
//         retract), then a footer that stops the spindle and repositions Z.
// Wiring: sketch/contour loops -> emit_contour_gcode (string) or write_contour_gcode (.nc file).
//         Deliberately decoupled from toolpath.odin: no mesh, no slicer, no shared mutable state, so
//         a contour program can be produced straight from 2D geometry in a unit test.
// Note:   Options are validated, never clamped silently: an unprintable feed, a non-positive depth,
//         or a NaN/Inf vertex is reported as a typed message instead of being formatted into a
//         program the machine would reject. Every transient buffer is freed before return.

// Upper bound on emitted Z passes. A 1 mm step-down over a 10 m nominal depth would otherwise ask
// for 10_000 000 plunge/cut/retract cycles and turn one call into a multi-gigabyte string.
CNC_GCODE_MAX_PASSES :: 10_000

// A contour needs a start point plus two more vertices; anything shorter cannot enclose area.
CNC_GCODE_MIN_LOOP_POINTS :: 3

// Coordinates closer than this to zero print as 0.000 instead of the confusing "-0.000".
CNC_GCODE_ZERO_SNAP :: f64(0.0005)

// Two consecutive vertices within this distance are the same machine position; repeating the move
// would only add a zero-length G1 block (some controllers warn on it).
CNC_GCODE_DUPLICATE_MM :: f64(1e-6)

// Program-string pre-size window: enough for a typical plate contour without regrowing the builder,
// small enough that a hostile loop count cannot pre-allocate gigabytes.
CNC_GCODE_MIN_CAPACITY :: 1024
CNC_GCODE_MAX_CAPACITY :: 1 << 22

// Bytes charged per emitted block: "G1 X-123.456 Y-123.456 F12000.0\n" is well under this.
CNC_GCODE_BYTES_PER_MOVE :: 64
CNC_GCODE_BYTES_PER_PASS :: 128

GCode_Options :: struct {
	program_name: string, // Header comment, default "hw_cad_contour"; ( ) and newlines are stripped.
	spindle_rpm:  int,    // Spindle speed for M3 S<rpm>, must be > 0.
	feed_xy_mmpm: f64,    // Contour cutting feed rate (mm/min), must be finite and > 0.
	feed_z_mmpm:  f64,    // Plunge feed rate (mm/min), must be finite and > 0.
	safe_z_mm:    f64,    // Clearance rapid plane above the part (mm), must be finite and > 0.
	cut_depth_mm: f64,    // Total positive depth below Z=0 (mm), must be finite and > 0.
	step_down_mm: f64,    // Maximum depth removed per pass (mm), must be finite and > 0.
}

DEFAULT_GCODE_OPTIONS :: GCode_Options{
	program_name = "hw_cad_contour",
	spindle_rpm  = 12000,
	feed_xy_mmpm = 800.0,
	feed_z_mmpm  = 250.0,
	safe_z_mm    = 5.0,
	cut_depth_mm = 3.0,
	step_down_mm = 1.0,
}

// Post-process closed 2D contour loops into a complete RS-274 program.
// Every loop is cut in `passes = ceil(cut_depth / step_down)` Z slices; the returned string is owned
// by the caller (allocated with `allocator`) and freeable with `delete`.
emit_contour_gcode :: proc(
	loops: [][][2]f64,
	opts := DEFAULT_GCODE_OPTIONS,
	allocator := context.allocator,
) -> (gcode: string, err_msg: string, ok: bool) {
	if len(loops) == 0 {
		return "", "cnc_gcode: no toolpath loops to post-process", false
	}
	if err, sane := cnc_gcode_options_validate(opts); !sane {
		return "", err, false
	}
	point_count, loops_ok := cnc_gcode_loops_validate(loops)
	if !loops_ok {
		return "", "cnc_gcode: toolpath loops must hold >= 3 finite points each", false
	}

	// The depth is validated positive, so the pass count is well defined; keep it finite and bounded
	// before it drives the emit loop and the capacity estimate.
	ratio := opts.cut_depth_mm / opts.step_down_mm
	if !cnc_gcode_finite(ratio) || !(ratio > 0) {
		return "", "cnc_gcode: cut_depth_mm / step_down_mm must be finite and > 0", false
	}
	if ratio > f64(CNC_GCODE_MAX_PASSES) {
		return "", "cnc_gcode: cut_depth_mm / step_down_mm exceeds the 10000-pass limit", false
	}
	passes := max(1, int(math.ceil(ratio)))

	sb := strings.builder_make_len_cap(0, cnc_gcode_capacity(len(loops), passes, point_count), allocator)

	// Header: a single (comment) block, then the modal state the rest of the program relies on.
	strings.write_string(&sb, "(")
	cnc_gcode_write_program_name(&sb, opts.program_name)
	strings.write_string(&sb, ")\n")
	// mm units, absolute positioning, XY plane arcs, feed rate in units per minute.
	strings.write_string(&sb, "G21 G90 G17 G94\n")
	fmt.sbprintf(&sb, "M3 S%d\n", opts.spindle_rpm)
	safe_z := cnc_gcode_coord(opts.safe_z_mm)
	fmt.sbprintf(&sb, "G0 Z%.3f\n", safe_z)

	for loop in loops {
		start := loop[0]
		// Skip degenerate loops whose vertices all collapse within duplicate tolerance:
		// never emit a blind vertical plunge into stock with zero lateral feed.
		has_move := false
		prev_check := start
		for i in 1 ..< len(loop) {
			if !cnc_gcode_same_point(prev_check, loop[i]) {
				has_move = true
				break
			}
		}
		if !has_move {
			continue
		}
		for pass in 1 ..= passes {
			// Clamping the final pass lands exactly on -cut_depth instead of an overshoot caused by
			// rounding up the pass count.
			depth := min(f64(pass) * opts.step_down_mm, opts.cut_depth_mm)
			z := -depth

			fmt.sbprintf(&sb, "G0 X%.3f Y%.3f\n", cnc_gcode_coord(start[0]), cnc_gcode_coord(start[1]))
			fmt.sbprintf(&sb, "G1 Z%.3f F%.1f\n", cnc_gcode_coord(z), opts.feed_z_mmpm)

			prev := start
			for i in 1 ..< len(loop) {
				point := loop[i]
				if cnc_gcode_same_point(prev, point) {
					continue // Zero-length cut block: the head is already there.
				}
				fmt.sbprintf(
					&sb,
					"G1 X%.3f Y%.3f F%.1f\n",
					cnc_gcode_coord(point[0]),
					cnc_gcode_coord(point[1]),
					opts.feed_xy_mmpm,
				)
				prev = point
			}
			// Close the contour only when the last distinct vertex is not already the start point,
			// so a loop that repeats its first point does not emit a duplicate block.
			if !cnc_gcode_same_point(prev, start) {
				fmt.sbprintf(
					&sb,
					"G1 X%.3f Y%.3f F%.1f\n",
					cnc_gcode_coord(start[0]),
					cnc_gcode_coord(start[1]),
					opts.feed_xy_mmpm,
				)
			}
			fmt.sbprintf(&sb, "G0 Z%.3f\n", safe_z)
		}
	}

	// Footer: stop the spindle, park Z on the clearance plane, end the program.
	strings.write_string(&sb, "M5\n")
	fmt.sbprintf(&sb, "G0 Z%.3f\n", safe_z)
	strings.write_string(&sb, "M30\n")

	// Ownership of the buffer transfers to the caller: no clone, no double free.
	program := strings.to_string(sb)
	if len(program) == 0 {
		strings.builder_destroy(&sb)
		return "", "cnc_gcode: emitted program is empty", false
	}
	gcode = program
	ok = true
	return
}

// Post-process the same program straight to disk. Nothing is written when validation or emission
// fails, so a bad option set can never truncate an existing `.nc` file.
write_contour_gcode :: proc(
	path: string,
	loops: [][][2]f64,
	opts := DEFAULT_GCODE_OPTIONS,
) -> (err_msg: string, ok: bool) {
	if len(path) == 0 {
		return "cnc_gcode: output path is empty", false
	}
	gcode, emit_err, emit_ok := emit_contour_gcode(loops, opts, context.allocator)
	if !emit_ok {
		return emit_err, false
	}
	defer delete(gcode)
	if len(gcode) == 0 {
		return "cnc_gcode: emitted program is empty", false
	}
	tmp_path := strings.concatenate({path, ".tmp"}, context.temp_allocator)
	defer delete(tmp_path, context.temp_allocator)
	if werr := os.write_entire_file_from_string(tmp_path, gcode); werr != nil {
		_ = os.remove(tmp_path)
		return fmt.tprintf("cnc_gcode: write failed for '%s': %v", tmp_path, werr), false
	}
	if rerr := os.rename(tmp_path, path); rerr != nil {
		_ = os.remove(tmp_path)
		return fmt.tprintf("cnc_gcode: rename failed for '%s': %v", path, rerr), false
	}
	return "", true
}

// Reject every option the machine or the emitter could not honour, naming the offending field.
cnc_gcode_options_validate :: proc(opts: GCode_Options) -> (err_msg: string, ok: bool) {
	if opts.spindle_rpm <= 0 {
		return "cnc_gcode: spindle_rpm must be > 0", false
	}
	if !cnc_gcode_finite(opts.feed_xy_mmpm) || !(opts.feed_xy_mmpm > 0) {
		return "cnc_gcode: feed_xy_mmpm must be finite and > 0", false
	}
	if !cnc_gcode_finite(opts.feed_z_mmpm) || !(opts.feed_z_mmpm > 0) {
		return "cnc_gcode: feed_z_mmpm must be finite and > 0", false
	}
	if !cnc_gcode_finite(opts.safe_z_mm) || opts.safe_z_mm <= CNC_GCODE_ZERO_SNAP {
		return "cnc_gcode: safe_z_mm must be finite and > 0.0005 mm (non-zero clearance)", false
	}
	if !cnc_gcode_finite(opts.cut_depth_mm) || !(opts.cut_depth_mm > 0) {
		return "cnc_gcode: cut_depth_mm must be finite and > 0", false
	}
	if !cnc_gcode_finite(opts.step_down_mm) || !(opts.step_down_mm > 0) {
		return "cnc_gcode: step_down_mm must be finite and > 0", false
	}
	return "", true
}

// Walk every loop once: enforce the minimum vertex count and finite coordinates, and total the point
// count so the program capacity can be sized without a second pass.
cnc_gcode_loops_validate :: proc(loops: [][][2]f64) -> (point_count: int, ok: bool) {
	for loop in loops {
		if len(loop) < CNC_GCODE_MIN_LOOP_POINTS {
			return 0, false
		}
		for point in loop {
			if !cnc_gcode_finite(point[0]) || !cnc_gcode_finite(point[1]) {
				return 0, false
			}
		}
		point_count += len(loop)
	}
	return point_count, true
}

// Straight-line byte estimate, saturated in f64 space so an extreme loop/pass product cannot wrap
// an int before the clamp. `point_count` is already summed across all loops.
cnc_gcode_capacity :: proc(loop_count, passes, point_count: int) -> int {
	total := f64(passes) * (f64(loop_count) * CNC_GCODE_BYTES_PER_PASS + f64(point_count) * CNC_GCODE_BYTES_PER_MOVE) + 256.0
	if !cnc_gcode_finite(total) || !(total > 0) {
		return CNC_GCODE_MIN_CAPACITY
	}
	return int(clamp(total, f64(CNC_GCODE_MIN_CAPACITY), f64(CNC_GCODE_MAX_CAPACITY)))
}

// Emit the sanitized program name: parentheses would close the comment block early, and a raw
// newline would split one header comment into two blocks that some controllers refuse.
cnc_gcode_write_program_name :: proc(sb: ^strings.Builder, name: string) {
	written := 0
	for r in name {
		keep := r >= ' ' && r != 0x7f && r != '(' && r != ')'
		if keep {
			strings.write_rune(sb, r)
			written += 1
		}
	}
	if written == 0 {
		strings.write_string(sb, DEFAULT_GCODE_OPTIONS.program_name)
	}
}

// Snap sub-micron negatives to +0 so no block reads "-0.000".
cnc_gcode_coord :: proc(v: f64) -> f64 {
	if math.abs(v) <= CNC_GCODE_ZERO_SNAP + 1e-12 {
		return 0.0
	}
	return v
}

cnc_gcode_same_point :: proc(a: [2]f64, b: [2]f64) -> bool {
	same_x := math.abs(a[0] - b[0]) <= CNC_GCODE_DUPLICATE_MM
	same_y := math.abs(a[1] - b[1]) <= CNC_GCODE_DUPLICATE_MM
	return same_x && same_y
}

cnc_gcode_finite :: proc(v: f64) -> bool {
	// Sign-agnostic: both +Inf and -Inf are rejected (is_inf's second argument is the sign mask).
	return !math.is_nan(v) && !math.is_inf(v, 0)
}
