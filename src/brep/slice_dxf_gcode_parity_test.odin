package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"
import "hwcad:sketch2d"

// Role:   End-to-end 3D -> 2D -> CAM round-trip coverage. A parametric mesh is sliced on a
//         mid-plane (slice_mesh_z), the resulting contours are written as AutoCAD ASCII DXF
//         (sketch2d.export_dxf_ascii), read straight back (sketch2d.dxf_parse_bytes) and finally
//         posted to an ISO RS-274 program (emit_contour_gcode).
// Wiring: pattern_holes.make_bolt_circle_plate_mesh / plate_mesh_from_loops -> slice_mesh_z ->
//         sketch2d.export_dxf_ascii -> sketch2d.dxf_parse_bytes -> emit_contour_gcode.
// Note:   Every hop runs on one core:mem Tracking_Allocator. The @(test) proc only owns the
//         tracker; each helper owns all of its defers and returns before the leak count is read.

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// A NaN built from runtime values so the compiler cannot fold the division into a constant.
cam_nan_f64 :: proc() -> f64 {
	z := f64(0)
	return z / z
}

// Same for +Inf, which the G-code emitter must reject just like NaN.
cam_inf_f64 :: proc() -> f64 {
	one := f64(1)
	z := f64(0)
	return one / z
}

// Copies an exported DXF string into the byte slice dxf_parse_bytes reads. Caller owns the result.
cam_dxf_bytes :: proc(doc: string, allocator: mem.Allocator) -> []byte {
	out := make([]byte, len(doc), allocator)
	copy(out, doc)
	return out
}

// One closed (or explicitly open) circular ring sampled CCW when clockwise is false.
cam_circle_loop :: proc(cx, cy, r: f64, segs: int, clockwise: bool, allocator: mem.Allocator) -> [][2]f64 {
	pts := make([][2]f64, segs, allocator)
	for i in 0 ..< segs {
		angle := 2.0 * math.PI * f64(i) / f64(segs)
		if clockwise {
			angle = -angle
		}
		pts[i] = {cx + r * math.cos(angle), cy + r * math.sin(angle)}
	}
	return pts
}

// Merged bounding box of every loop, so a round trip can be compared without assuming loop order.
cam_loops_bbox :: proc(loops: [][][2]f64) -> (lo: [2]f64, hi: [2]f64, ok: bool) {
	first := true
	for loop in loops {
		for p in loop {
			if first {
				lo = p
				hi = p
				first = false
				continue
			}
			lo[0] = min(lo[0], p[0])
			lo[1] = min(lo[1], p[1])
			hi[0] = max(hi[0], p[0])
			hi[1] = max(hi[1], p[1])
		}
	}
	// An empty side reports "no geometry" instead of a bounding box that would compare equal.
	return lo, hi, !first
}

// Worst-case absolute corner deviation between two loop sets' bounding boxes, in millimeters.
cam_bbox_delta :: proc(a, b: [][][2]f64) -> f64 {
	a_lo, a_hi, a_ok := cam_loops_bbox(a)
	b_lo, b_hi, b_ok := cam_loops_bbox(b)
	if !a_ok || !b_ok {
		return 1e300
	}
	dx := max(math.abs(a_lo[0] - b_lo[0]), math.abs(a_hi[0] - b_hi[0]))
	dy := max(math.abs(a_lo[1] - b_lo[1]), math.abs(a_hi[1] - b_hi[1]))
	return max(dx, dy)
}

// Signed net area (shoelace, wrapping the closing edge). Outer loops are CCW and holes CW, so the
// holes subtract exactly as they do in Slice_Result.area_mm2.
cam_loops_net_area :: proc(loops: [][][2]f64) -> f64 {
	total := 0.0
	for loop in loops {
		n := len(loop)
		if n < 3 {
			continue
		}
		for i in 0 ..< n {
			j := (i + 1) % n
			total += loop[i][0] * loop[j][1] - loop[j][0] * loop[i][1]
		}
	}
	return total * 0.5
}

// Literal substring search: the program is a plain string, so no allocation is needed to look in it.
cam_contains :: proc(haystack, needle: string) -> bool {
	if len(needle) == 0 {
		return true
	}
	if len(haystack) < len(needle) {
		return false
	}
	for i in 0 ..= len(haystack) - len(needle) {
		if haystack[i:i + len(needle)] == needle {
			return true
		}
	}
	return false
}

// Non-overlapping occurrence count, used to prove one plunge block per loop per Z pass.
cam_count :: proc(haystack, needle: string) -> int {
	count := 0
	if len(needle) == 0 || len(haystack) < len(needle) {
		return 0
	}
	i := 0
	for i + len(needle) <= len(haystack) {
		if haystack[i:i + len(needle)] == needle {
			count += 1
			i += len(needle)
		} else {
			i += 1
		}
	}
	return count
}

cam_lower_byte :: proc(c: byte) -> byte {
	if c >= 'A' && c <= 'Z' {
		return c + 32
	}
	return c
}

// Case-insensitive form of cam_contains, used for the NaN/Inf program scan.
cam_contains_ci :: proc(haystack, needle: string) -> bool {
	if len(needle) == 0 {
		return true
	}
	if len(haystack) < len(needle) {
		return false
	}
	for i in 0 ..= len(haystack) - len(needle) {
		hit := true
		for k in 0 ..< len(needle) {
			if cam_lower_byte(haystack[i + k]) != cam_lower_byte(needle[k]) {
				hit = false
				break
			}
		}
		if hit {
			return true
		}
	}
	return false
}

// Shared post-conditions for a posted program: no non-finite coordinate ever reaches the machine
// and no block reads the confusing "-0.000".
cam_expect_gcode_clean :: proc(t: ^testing.T, label: string, gcode: string) {
	testing.expectf(t, !cam_contains_ci(gcode, "nan"), "%s: program contains a NaN coordinate", label)
	testing.expectf(t, !cam_contains_ci(gcode, "inf"), "%s: program contains an Inf coordinate", label)
	testing.expectf(t, !cam_contains(gcode, "-0.000"), "%s: program contains a negative-zero coordinate", label)
}

// Every loop of a slice must be closed, at least a triangle, and finite.
cam_expect_slice_loops_sane :: proc(t: ^testing.T, label: string, loops: [][][2]f64) {
	for loop, i in loops {
		if !testing.expectf(t, len(loop) >= 4, "%s: loop %d has %d points", label, i, len(loop)) {
			continue
		}
		testing.expectf(t, loop[0] == loop[len(loop) - 1], "%s: loop %d is not closed", label, i)
		for p in loop {
			if !testing.expectf(t, !math.is_nan(p[0]) && !math.is_nan(p[1]), "%s: loop %d has a NaN vertex", label, i) {
				break
			}
			if !testing.expectf(t, !math.is_inf(p[0], 0) && !math.is_inf(p[1], 0), "%s: loop %d has an Inf vertex", label, i) {
				break
			}
		}
	}
}

// A rejected option set must come back with a non-empty message and no program, and must not have
// allocated anything on the tracked allocator.
cam_expect_reject :: proc(
	t: ^testing.T,
	label: string,
	loops: [][][2]f64,
	opts: GCode_Options,
	a: mem.Allocator,
) {
	gcode, err, ok := emit_contour_gcode(loops, opts, a)
	defer delete(gcode, a)
	testing.expectf(t, !ok, "%s: emit_contour_gcode accepted an invalid request", label)
	testing.expectf(t, len(err) > 0, "%s: rejection carried an empty error message", label)
	testing.expectf(t, len(gcode) == 0, "%s: rejection still returned a program of %d bytes", label, len(gcode))
}

// Positive control, so a guard test cannot pass by rejecting everything.
cam_expect_accept :: proc(
	t: ^testing.T,
	label: string,
	loops: [][][2]f64,
	opts: GCode_Options,
	a: mem.Allocator,
) {
	gcode, err, ok := emit_contour_gcode(loops, opts, a)
	defer delete(gcode, a)
	testing.expectf(t, ok, "%s: emit_contour_gcode rejected a valid request: %s", label, err)
	if ok {
		testing.expectf(t, len(gcode) > 0, "%s: accepted request produced an empty program", label)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. NEMA-17 bolt-circle plate: mesh -> mid-Z slice -> DXF -> DXF -> 2-pass G-code
// ---------------------------------------------------------------------------------------------

cam_nema17_plate_roundtrip :: proc(t: ^testing.T, a: mem.Allocator) {
	spec := Bolt_Circle_Plate_Spec{
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 15.5,
		hole_count       = 4,
		hole_r_mm        = 1.65,
		center_bore_r_mm = 11.0,
		start_angle_rad  = 0.0,
		segs             = 32,
	}
	m, build_err, built := make_bolt_circle_plate_mesh(spec, a)
	defer mesh.mesh_destroy(&m)
	if !testing.expectf(t, built, "NEMA-17 plate build failed: %s", build_err) {
		return
	}

	// Mid-plane of a 5 mm plate: every ring has material on both sides of the cut.
	sr, sliced := slice_mesh_z(&m, 2.5, allocator = a)
	defer slice_result_destroy(&sr)
	if !testing.expect(t, sliced) {
		return
	}
	testing.expect_value(t, len(sr.loops), 6) // outer square + 4 bolt holes + center bore
	testing.expect(t, math.abs(sr.z_mm - 2.5) < 1e-12)
	cam_expect_slice_loops_sane(t, "nema17 slice", sr.loops)

	// Analytic material area of the cross-section: square minus four M3 clearance holes and the
	// 22 mm center bore. The inscribed 32-gons shave a few tenths of a percent off the holes, so
	// the sliced area sits marginally above the exact value.
	exact_area := 42.3 * 42.3 - 4.0 * math.PI * 1.65 * 1.65 - math.PI * 11.0 * 11.0
	testing.expectf(
		t,
		math.abs(sr.area_mm2 - exact_area) < 5.0,
		"sliced area %.4f mm^2 is not within 5 mm^2 of the analytic %.4f mm^2",
		sr.area_mm2,
		exact_area,
	)

	// --- 2D hop: export, then re-import the same document. ---------------------------------
	doc := sketch2d.export_dxf_ascii(sr.loops, "PROFILE", true, a)
	defer delete(doc, a)
	if !testing.expect(t, len(doc) > 0, "export_dxf_ascii returned an empty document") {
		return
	}

	data := cam_dxf_bytes(doc, a)
	defer delete(data, a)

	res, parse_err, parsed := sketch2d.dxf_parse_bytes(data, 32, a)
	defer sketch2d.dxf_import_destroy(&res)
	if !testing.expectf(t, parsed, "dxf_parse_bytes rejected its own exporter's plate: %s", parse_err) {
		return
	}
	testing.expect_value(t, len(res.loops), 6)
	testing.expect_value(t, len(res.is_closed), 6)
	closed := 0
	for flag in res.is_closed {
		if flag {
			closed += 1
		}
	}
	testing.expect_value(t, closed, 6)

	bbox_delta := cam_bbox_delta(res.loops, sr.loops)
	testing.expectf(
		t,
		bbox_delta < 1e-4,
		"DXF round trip moved a bounding-box corner by %.6g mm (limit 1e-4 mm)",
		bbox_delta,
	)
	area_delta := math.abs(cam_loops_net_area(res.loops) - sr.area_mm2)
	testing.expectf(
		t,
		area_delta < 1e-2,
		"DXF round trip changed the enclosed area by %.6g mm^2 (limit 1e-2 mm^2)",
		area_delta,
	)

	// --- CAM hop: 5 mm deep, 2.5 mm step-down => exactly two passes per loop. ---------------
	opts := GCode_Options{
		program_name = "nema17_plate",
		spindle_rpm  = 16000,
		feed_xy_mmpm = 900.0,
		feed_z_mmpm  = 200.0,
		safe_z_mm    = 5.0,
		cut_depth_mm = 5.0,
		step_down_mm = 2.5,
	}
	gcode, gcode_err, posted := emit_contour_gcode(res.loops, opts, a)
	defer delete(gcode, a)
	if !testing.expectf(t, posted, "emit_contour_gcode rejected the imported plate: %s", gcode_err) {
		return
	}

	testing.expect(t, cam_contains(gcode, "G21 G90 G17 G94\n"), "program is missing the mm/absolute/XY/G94 header")
	testing.expect(t, cam_contains(gcode, "M3 S16000"), "program is missing the M3 spindle start at 16000 rpm")
	testing.expect(t, cam_contains(gcode, "M5\n"), "program is missing the M5 spindle stop")
	testing.expect(t, cam_contains(gcode, "M30\n"), "program is missing the M30 program end")
	testing.expect(t, cam_contains(gcode, "Z-2.500"), "first pass does not reach Z-2.500")
	testing.expect(t, cam_contains(gcode, "Z-5.000"), "final pass does not reach Z-5.000")

	// One plunge block per loop per pass: 6 loops * 2 passes.
	plunges := cam_count(gcode, "\nG1 Z")
	testing.expectf(t, plunges == 12, "expected 12 plunge moves (6 loops * 2 passes), found %d", plunges)
	cam_expect_gcode_clean(t, "nema17 gcode", gcode)
}

@(test)
test_cam_roundtrip_nema17_plate_slice_dxf_gcode :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	a := mem.tracking_allocator(&tracker)
	{
		// The helper owns every defer (mesh, slice, DXF, import result, program), so all of them
		// have run by the time the leak count is read below.
		cam_nema17_plate_roundtrip(t, a)
	}
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"3D -> 2D -> CAM round trip leaked %d allocations",
		len(tracker.allocation_map),
	)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 2. Annular bushing: extrude a ring, slice it, round trip the DXF, 3-pass clamped G-code
// ---------------------------------------------------------------------------------------------

cam_annular_bushing_roundtrip :: proc(t: ^testing.T, a: mem.Allocator) {
	outer := cam_circle_loop(0, 0, 15.0, 64, false, a)
	defer delete(outer, a)
	inner := cam_circle_loop(0, 0, 8.0, 64, true, a)
	defer delete(inner, a)

	profile := [2][][2]f64{outer, inner}
	m, build_err, built := plate_mesh_from_loops(profile[:], 10.0, a)
	defer mesh.mesh_destroy(&m)
	if !testing.expectf(t, built, "annular bushing extrusion failed: %s", build_err) {
		return
	}

	sr, sliced := slice_mesh_z(&m, 5.0, allocator = a)
	defer slice_result_destroy(&sr)
	if !testing.expect(t, sliced) {
		return
	}
	testing.expect_value(t, len(sr.loops), 2) // outer ring + inner bore
	cam_expect_slice_loops_sane(t, "bushing slice", sr.loops)

	// Exact section area of the annulus; the 64-gon rings are inscribed, so the sliced area is a
	// few hundredths of a percent smaller.
	exact_area := math.PI * (225.0 - 64.0)
	testing.expectf(
		t,
		math.abs(sr.area_mm2 - exact_area) < exact_area * 0.01,
		"sliced annulus area %.4f mm^2 deviates from the analytic %.4f mm^2",
		sr.area_mm2,
		exact_area,
	)

	doc := sketch2d.export_dxf_ascii(sr.loops, "BUSHING", true, a)
	defer delete(doc, a)
	if !testing.expect(t, len(doc) > 0, "export_dxf_ascii returned an empty document") {
		return
	}

	data := cam_dxf_bytes(doc, a)
	defer delete(data, a)

	res, parse_err, parsed := sketch2d.dxf_parse_bytes(data, 32, a)
	defer sketch2d.dxf_import_destroy(&res)
	if !testing.expectf(t, parsed, "dxf_parse_bytes rejected its own exporter's bushing: %s", parse_err) {
		return
	}
	testing.expect_value(t, len(res.loops), 2)
	closed := 0
	for flag in res.is_closed {
		if flag {
			closed += 1
		}
	}
	testing.expect_value(t, closed, 2)

	roundtrip_area := math.abs(cam_loops_net_area(res.loops))
	testing.expectf(
		t,
		math.abs(roundtrip_area - exact_area) < exact_area * 0.02,
		"DXF round trip area %.4f mm^2 is more than 2%% away from the analytic %.4f mm^2",
		roundtrip_area,
		exact_area,
	)
	bbox_delta := cam_bbox_delta(res.loops, sr.loops)
	testing.expectf(
		t,
		bbox_delta < 1e-4,
		"DXF round trip moved a bushing bounding-box corner by %.6g mm",
		bbox_delta,
	)

	// 10 mm deep with a 4 mm step-down rounds up to three passes; the last one must be clamped to
	// exactly -10.000 rather than overshooting to -12.000.
	opts := GCode_Options{
		program_name = "bushing_annulus",
		spindle_rpm  = 12000,
		feed_xy_mmpm = 600.0,
		feed_z_mmpm  = 150.0,
		safe_z_mm    = 8.0,
		cut_depth_mm = 10.0,
		step_down_mm = 4.0,
	}
	gcode, gcode_err, posted := emit_contour_gcode(res.loops, opts, a)
	defer delete(gcode, a)
	if !testing.expectf(t, posted, "emit_contour_gcode rejected the imported bushing: %s", gcode_err) {
		return
	}

	testing.expect(t, cam_contains(gcode, "M3 S12000"), "program is missing the M3 spindle start")
	testing.expect(t, cam_contains(gcode, "Z-4.000"), "pass 1 does not reach Z-4.000")
	testing.expect(t, cam_contains(gcode, "Z-8.000"), "pass 2 does not reach Z-8.000")
	testing.expect(t, cam_contains(gcode, "G1 Z-10.000"), "final pass is not clamped to exactly Z-10.000")
	testing.expect(t, !cam_contains(gcode, "Z-12.000"), "final pass overshot the 10 mm cut depth")

	plunges := cam_count(gcode, "\nG1 Z")
	testing.expectf(t, plunges == 6, "expected 6 plunge moves (2 loops * 3 passes), found %d", plunges)
	cam_expect_gcode_clean(t, "bushing gcode", gcode)
}

@(test)
test_cam_roundtrip_annular_bushing_slice_dxf_gcode :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	a := mem.tracking_allocator(&tracker)
	{
		cam_annular_bushing_roundtrip(t, a)
	}
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"annular bushing round trip leaked %d allocations",
		len(tracker.allocation_map),
	)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// ---------------------------------------------------------------------------------------------
// 3. Invalid request guards: every rejected program allocates nothing and explains itself
// ---------------------------------------------------------------------------------------------

cam_gcode_invalid_guards :: proc(t: ^testing.T, a: mem.Allocator) {
	good_opts := DEFAULT_GCODE_OPTIONS

	// A valid triangle-and-square pair is the control: the guards below must not reject it.
	tri := [4][2]f64{{0, 0}, {10, 0}, {0, 10}, {0, 0}}
	tri_loops := [1][][2]f64{tri[:]}
	square := tri_loops[:]
	cam_expect_accept(t, "valid triangle", square, good_opts, a)

	// --- geometry guards -------------------------------------------------------------------
	no_loops: [][][2]f64
	cam_expect_reject(t, "no loops", no_loops, good_opts, a)

	short := [2][2]f64{{0, 0}, {10, 0}}
	short_loops := [1][][2]f64{short[:]}
	cam_expect_reject(t, "two-point loop", short_loops[:], good_opts, a)

	nan := cam_nan_f64()
	nan_tri := [3][2]f64{{0, 0}, {nan, 0}, {0, 10}}
	nan_loops := [1][][2]f64{nan_tri[:]}
	cam_expect_reject(t, "NaN vertex", nan_loops[:], good_opts, a)

	inf := cam_inf_f64()
	inf_tri := [3][2]f64{{0, 0}, {10, inf}, {0, 10}}
	inf_loops := [1][][2]f64{inf_tri[:]}
	cam_expect_reject(t, "Inf vertex", inf_loops[:], good_opts, a)

	// --- option guards: one field broken at a time ------------------------------------------
	bad := good_opts
	bad.spindle_rpm = 0
	cam_expect_reject(t, "spindle_rpm = 0", square, bad, a)

	bad = good_opts
	bad.spindle_rpm = -16000
	cam_expect_reject(t, "spindle_rpm < 0", square, bad, a)

	bad = good_opts
	bad.feed_xy_mmpm = 0
	cam_expect_reject(t, "feed_xy_mmpm = 0", square, bad, a)

	bad = good_opts
	bad.feed_xy_mmpm = -800.0
	cam_expect_reject(t, "feed_xy_mmpm < 0", square, bad, a)

	bad = good_opts
	bad.feed_z_mmpm = 0
	cam_expect_reject(t, "feed_z_mmpm = 0", square, bad, a)

	bad = good_opts
	bad.feed_z_mmpm = nan
	cam_expect_reject(t, "feed_z_mmpm = NaN", square, bad, a)

	bad = good_opts
	bad.safe_z_mm = 0
	cam_expect_reject(t, "safe_z_mm = 0", square, bad, a)

	bad = good_opts
	bad.safe_z_mm = -5.0
	cam_expect_reject(t, "safe_z_mm < 0", square, bad, a)

	bad = good_opts
	bad.cut_depth_mm = 0
	cam_expect_reject(t, "cut_depth_mm = 0", square, bad, a)

	bad = good_opts
	bad.cut_depth_mm = -3.0
	cam_expect_reject(t, "cut_depth_mm < 0", square, bad, a)

	bad = good_opts
	bad.step_down_mm = 0
	cam_expect_reject(t, "step_down_mm = 0", square, bad, a)

	bad = good_opts
	bad.step_down_mm = -1.0
	cam_expect_reject(t, "step_down_mm < 0", square, bad, a)

	bad = good_opts
	bad.step_down_mm = inf
	cam_expect_reject(t, "step_down_mm = Inf", square, bad, a)

	// --- pass-count guard: a 1 mm step over 20 m would be 20000 passes ----------------------
	bad = good_opts
	bad.cut_depth_mm = 20_000.0
	bad.step_down_mm = 1.0
	cam_expect_reject(t, "more than 10000 passes", square, bad, a)
}

@(test)
test_cam_gcode_invalid_options_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	a := mem.tracking_allocator(&tracker)
	{
		cam_gcode_invalid_guards(t, a)
	}
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"rejected G-code requests leaked %d allocations",
		len(tracker.allocation_map),
	)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
