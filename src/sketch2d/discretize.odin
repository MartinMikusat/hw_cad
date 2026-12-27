package sketch2d

import "core:fmt"
import "core:math"
import "core:strings"
import ir "hwcad:ir"
import poly "polygon:"

// Role: ir.Sketch discretization (lines, arcs, quadratic/cubic Bezier spans), exact
// hw_polygon loop triangulation, and pure-Odin ASCII DXF export.
// Wiring: Reads Document.pts_2d / Document.sketch_segs spans, returns mm-space [2]f64 loops for
// src/brep extrude/revolve and mesh tessellation. Every allocation is explicit; no global state.

// Samples per Bezier span (degree-many spans per spline segment).
SPLINE_SEGS_PER_SPAN :: 16

// Upper bound on caller-supplied samples per span: keeps `segs_per_span * degree` bounded so a
// pathological value cannot turn into runaway allocation or an int overflow.
SPLINE_MAX_SEGS_PER_SPAN :: 1024

// Arc segment-count clamp: enough curvature resolution, bounded tessellation cost.
ARC_MIN_SEGMENTS :: 4
// Clamp is deliberately high: a large-radius arc (e.g. r = 1e6 mm) needs thousands of chords to
// honor a fine `chordal_mm`, and clamping early would silently break the deflection contract.
ARC_MAX_SEGMENTS :: 2048

// False for NaN, +Inf and -Inf so geometry rejection is a single explicit test.
@(private = "file")
finite_f64 :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

@(private = "file")
finite_pt :: proc(p: [2]f64) -> bool {
	return finite_f64(p[0]) && finite_f64(p[1])
}

// Chordal-deflection segment count for a circular arc.
// Inscribed-polygon sagitta is `r * (1 - cos(dtheta / 2))`, so requiring it to stay within
// `chordal_mm` bounds each angular step: `dtheta <= 2 * acos(1 - chordal_mm / r)`.
// Non-finite inputs cannot bound a deflection, so they degenerate to a single chord.
arc_segment_count :: proc(radius: f64, sweep_rad: f64, chordal_mm: f64) -> int {
	if !finite_f64(radius) || !finite_f64(sweep_rad) || !finite_f64(chordal_mm) {
		return 1
	}
	r := math.abs(radius)
	sweep := math.abs(sweep_rad)
	if r <= 0 || sweep <= 1e-12 {
		return 1
	}
	// A non-positive deflection budget cannot bound a sagitta, so saturate instead of dividing.
	if chordal_mm <= 0 {
		return ARC_MAX_SEGMENTS
	}
	// `1 - chordal / r` leaves [-1, 1] once the budget is coarse (chordal >= r) or the radius is
	// tiny; clamping first keeps `acos` finite instead of producing NaN.
	ratio := chordal_mm / r
	cos_step := clamp(1.0 - ratio, -1.0, 1.0)
	dtheta := 2.0 * math.acos(cos_step)
	if !(dtheta > 1e-12) || !finite_f64(dtheta) {
		return ARC_MAX_SEGMENTS
	}
	// Compare in f64 before the int cast: an out-of-range `int(...)` is undefined behaviour.
	est := sweep / dtheta
	if !(est < f64(ARC_MAX_SEGMENTS)) {
		return ARC_MAX_SEGMENTS
	}
	n := int(math.ceil(est))
	return clamp(n, ARC_MIN_SEGMENTS, ARC_MAX_SEGMENTS)
}

// Samples a circular arc from `start_rad` through `sweep_rad` (radians, CCW positive) into `out`.
// The first sample is exactly the arc start point and the last exactly the arc end point; an
// exactly-full revolution instead emits `n` samples so the seam vertex is not duplicated.
// Appends to `out`, whose own allocator is used by the caller for cleanup.
discretize_arc :: proc(
	center: [2]f64,
	radius: f64,
	start_rad: f64,
	sweep_rad: f64,
	chordal_mm: f64,
	out: ^[dynamic][2]f64,
) {
	if out == nil {
		return
	}
	// Reject non-finite geometry and non-positive radius instead of silently mirroring the arc
	// through the center: `radius < 0` would flip the sweep by 180 degrees.
	if !finite_pt(center) ||
	   !finite_f64(radius) ||
	   !finite_f64(start_rad) ||
	   !finite_f64(sweep_rad) ||
	   !finite_f64(chordal_mm) {
		return
	}
	if !(radius > 0) {
		return
	}
	n := arc_segment_count(radius, sweep_rad, chordal_mm)
	if n <= 1 {
		append(out, [2]f64{
			center[0] + radius * math.cos(start_rad),
			center[1] + radius * math.sin(start_rad),
		})
		return
	}
	step := sweep_rad / f64(n)
	// A full revolution closes on itself: emitting both `start` and `start + 2*pi` would duplicate
	// the seam vertex and produce a zero-length edge downstream. Emit `n` distinct samples for an
	// exactly-closed revolution and let the caller close the loop.
	closed := math.abs(math.abs(sweep_rad) - 2.0 * math.PI) <= 1e-9
	count: int = n if closed else n + 1
	reserve(out, len(out) + count)
	for i in 0 ..< count {
		a := start_rad
		if !closed && i == n {
			// Pin the end angle instead of accumulating `step * f64(n)` rounding error.
			a = start_rad + sweep_rad
		} else if i > 0 {
			a = start_rad + step * f64(i)
		}
		append(out, [2]f64{center[0] + radius * math.cos(a), center[1] + radius * math.sin(a)})
	}
}

// Samples a Bezier spline given as control points.
// Deliberate choice: control polygons are interpreted as a single de Casteljau Bezier of degree
// `len(ctrl) - 1` (so quadratic and cubic control nets behave exactly like CAD bezier spans) rather
// than an interpolating Catmull-Rom spline. de Casteljau is numerically stable, reproduces the
// endpoints exactly, and never needs knot vectors. `segs_per_span` samples are emitted per degree
// span, i.e. `segs_per_span * (len(ctrl) - 1) + 1` points including both endpoints.
discretize_spline :: proc(ctrl: [][2]f64, segs_per_span: int, out: ^[dynamic][2]f64) {
	if out == nil || len(ctrl) == 0 {
		return
	}
	// A single non-finite control point poisons the whole span; reject the segment instead of
	// emitting NaN vertices downstream.
	for p in ctrl {
		if !finite_pt(p) {
			return
		}
	}
	if len(ctrl) == 1 {
		append(out, ctrl[0])
		return
	}
	if len(ctrl) == 2 {
		append(out, ctrl[0], ctrl[1])
		return
	}
	per_span := clamp(segs_per_span, 1, SPLINE_MAX_SEGS_PER_SPAN)
	degree := len(ctrl) - 1
	// `per_span` is clamped first, so the product cannot overflow; `max` only keeps a degenerate
	// product out of the reciprocal below.
	samples := max(per_span * degree, 1)
	inv_samples := 1.0 / f64(samples)
	// Every quadratic/cubic/quartic Bezier span fits the stack buffer, so the common case costs
	// zero heap allocations; only pathological high-degree nets fall back to temporaries.
	stack_buf: [16][2]f64
	use_stack := degree + 1 <= len(stack_buf)
	heap_scratch: [][2]f64
	if !use_stack {
		heap_scratch = make([][2]f64, degree + 1, context.temp_allocator)
	}
	scratch: [][2]f64 = stack_buf[:degree + 1] if use_stack else heap_scratch
	reserve(out, len(out) + samples + 1)
	for i in 0 ..= samples {
		// Both endpoints are pinned to exactly 0 and 1, so the first and last samples reproduce
		// `ctrl[0]` and the final control point bit-exactly despite the reciprocal multiply.
		t: f64 = 1.0 if i == samples else f64(i) * inv_samples
		u := 1.0 - t
		copy(scratch, ctrl[:degree + 1])
		for level in 0 ..< degree {
			span := degree - level
			for k in 0 ..< span {
				scratch[k] = [2]f64{
					u * scratch[k][0] + t * scratch[k + 1][0],
					u * scratch[k][1] + t * scratch[k + 1][1],
				}
			}
		}
		append(out, scratch[0])
	}
	if !use_stack {
		delete(heap_scratch, context.temp_allocator)
	}
}

@(private = "file")
dist_sq :: proc(a, b: [2]f64) -> f64 {
	dx := a[0] - b[0]
	dy := a[1] - b[1]
	return dx * dx + dy * dy
}

// Appends `p` unless it coincides with the last accepted vertex within `eps` millimeters.
@(private = "file")
append_unique :: proc(loop: ^[dynamic][2]f64, p: [2]f64, eps: f64) {
	append_unique_eps2(loop, p, tolerance_sq(eps))
}

// Same as `append_unique` with the tolerance already squared, so per-vertex hot loops can hoist
// `eps * eps` out of the call.
@(private = "file")
append_unique_eps2 :: proc(loop: ^[dynamic][2]f64, p: [2]f64, eps2: f64) {
	if len(loop) > 0 && dist_sq(loop[len(loop) - 1], p) <= eps2 {
		return
	}
	append(loop, p)
}

// Squared merge tolerance: non-positive, NaN or absurd values collapse to exact-duplicate
// detection instead of swallowing the whole loop or overflowing to +Inf.
@(private = "file")
tolerance_sq :: proc(eps: f64) -> f64 {
	if !(eps > 0) {
		return 0
	}
	sq := eps * eps
	if !finite_f64(sq) {
		return 0
	}
	return sq
}

@(private = "file")
sketch_seg_points :: proc(doc: ^ir.Document, seg: ir.Sketch_Seg) -> [][2]f64 {
	beg := int(seg.pts.offset)
	end := min(len(doc.pts_2d), beg + int(seg.pts.count))
	// A negative offset would slip past `beg >= end` (e.g. offset -5, count 10) and panic on the
	// slice bounds below; treat it as an empty span.
	if beg < 0 || beg >= end {
		return nil
	}
	return doc.pts_2d[beg:end]
}

// Walks `doc.sketches[sk_id]` segments (Line, Arc, Spline) and returns one mm-space polyline.
// Consecutive vertices closer than `tol.linear_mm` are collapsed, and for `sk.closed` sketches the
// duplicated closing vertex is dropped. The returned slice is caller-owned: `delete(loop, allocator)`.
discretize_sketch :: proc(
	doc: ^ir.Document,
	sk_id: ir.Sketch_Id,
	tol := ir.DEFAULT_TOLERANCE,
	allocator := context.allocator,
) -> (loop: [][2]f64, ok: bool) {
	if doc == nil {
		return nil, false
	}
	sk_index := int(sk_id)
	if sk_index < 0 || sk_index >= len(doc.sketches) {
		return nil, false
	}
	sk := doc.sketches[sk_index]
	segs_beg := int(sk.segs.offset)
	segs_end := min(len(doc.sketch_segs), segs_beg + int(sk.segs.count))
	if segs_beg >= segs_end {
		return nil, false
	}

	pts := make([dynamic][2]f64, 0, 256, allocator)
	curve := make([dynamic][2]f64, 0, 256, allocator)
	defer delete(curve)

	// Merge tolerance squared once: `append_unique_eps2` runs per sampled vertex.
	eps2 := tolerance_sq(tol.linear_mm)

	for seg_index in segs_beg ..< segs_end {
		seg := doc.sketch_segs[seg_index]
		ctrl := sketch_seg_points(doc, seg)
		if len(ctrl) == 0 {
			continue
		}
		// One non-finite control point poisons the whole segment; drop it here so no NaN vertex
		// can reach the loop (arc/spline samplers re-check their own scalar params).
		ctrl_finite := true
		for p in ctrl {
			if !finite_pt(p) {
				ctrl_finite = false
				break
			}
		}
		if !ctrl_finite {
			continue
		}
		clear(&curve)
		switch seg.kind {
		case .Line:
			reserve(&pts, len(pts) + len(ctrl))
			for p in ctrl {
				append_unique_eps2(&pts, p, eps2)
			}
		case .Arc:
			// params: [0] = radius, [1] = start_rad, [2] = sweep_rad; pts[0] = center.
			discretize_arc(ctrl[0], seg.params[0], seg.params[1], seg.params[2], tol.chordal_mm, &curve)
			reserve(&pts, len(pts) + len(curve))
			for p in curve {
				append_unique_eps2(&pts, p, eps2)
			}
		case .Spline:
			discretize_spline(ctrl, SPLINE_SEGS_PER_SPAN, &curve)
			reserve(&pts, len(pts) + len(curve))
			for p in curve {
				append_unique_eps2(&pts, p, eps2)
			}
		}
	}

	if sk.closed && len(pts) > 1 {
		// Drop the duplicated closing vertex so the loop is a simple cycle (no zero-length seam edge).
		if dist_sq(pts[0], pts[len(pts) - 1]) <= eps2 {
			pop(&pts)
		}
	}
	if len(pts) < 2 {
		delete(pts)
		return nil, false
	}
	// A closed loop must bound area: after dropping the duplicated closing vertex a 2-point result
	// is a degenerate sliver, never a valid profile.
	min_pts := 3 if sk.closed else 2
	if len(pts) < min_pts {
		delete(pts)
		return nil, false
	}
	return pts[:], true
}

// Triangulates mm-space loops (outer loops and holes, Even_Odd fill rule) through hw_polygon.
// Loops are snapped to the integer grid at `tol.polygon_scale_inv`, unioned, CDT'd, and converted
// back to millimeters. The returned triangle slice is caller-owned.
triangulate_loops_mm :: proc(
	loops_mm: [][][2]f64,
	tol := ir.DEFAULT_TOLERANCE,
	allocator := context.allocator,
) -> (tris: [][3][2]f64, ok: bool) {
	if len(loops_mm) == 0 {
		return nil, false
	}
	// A non-positive or non-finite grid scale cannot map mm to exact integer units; snapping
	// through it would divide by zero (or by NaN, which passes a plain `<= 0` test) and produce
	// garbage topology.
	if tol.polygon_scale_inv <= 0 {
		return nil, false
	}
	paths := make(poly.Paths64, len(loops_mm), context.temp_allocator)
	for loop, i in loops_mm {
		if len(loop) < 3 {
			return nil, false
		}
		// NaN/Inf would go through a float -> integer cast in `loop_to_path64`, which is undefined
		// behaviour for out-of-range values; reject the whole input instead.
		loop_finite := true
		for p in loop {
			if !finite_pt(p) {
				loop_finite = false
				break
			}
		}
		if !loop_finite {
			return nil, false
		}
		paths[i] = loop_to_path64(loop, tol.polygon_scale_inv, context.temp_allocator)
	}
	unioned, union_ok := poly.boolean(.Union, .Even_Odd, paths, nil, context.temp_allocator)
	if !union_ok || len(unioned) == 0 {
		return nil, false
	}
	raw, tri_ok := poly.triangulate(unioned, context.temp_allocator, true)
	if !tri_ok || len(raw) == 0 {
		return nil, false
	}
	out := make([dynamic][3][2]f64, 0, len(raw), allocator)
	for tri in raw {
		append(&out, [3][2]f64{
			{grid_to_mm(tri[0].x, tol.polygon_scale_inv), grid_to_mm(tri[0].y, tol.polygon_scale_inv)},
			{grid_to_mm(tri[1].x, tol.polygon_scale_inv), grid_to_mm(tri[1].y, tol.polygon_scale_inv)},
			{grid_to_mm(tri[2].x, tol.polygon_scale_inv), grid_to_mm(tri[2].y, tol.polygon_scale_inv)},
		})
	}
	if len(out) == 0 {
		delete(out)
		return nil, false
	}
	return out[:], true
}

// Minimal AutoCAD R12/2000 ASCII DXF (millimeters via `$INSUNITS = 4`) with one `LWPOLYLINE`
// entity per loop. Pure Odin string building; the returned string is caller-owned:
// `delete(s, allocator)`. The builder's buffer is handed over directly (no copy); `layer` is
// sanitized so a newline cannot inject a DXF group code, and non-finite loops are skipped.
export_dxf_ascii :: proc(
	loops_mm: [][][2]f64,
	layer := "0",
	closed := true,
	allocator := context.allocator,
) -> string {
	b := strings.builder_make(allocator)

	strings.write_string(&b, "0\nSECTION\n2\nHEADER\n")
	strings.write_string(&b, "9\n$ACADVER\n1\nAC1015\n")
	strings.write_string(&b, "9\n$INSUNITS\n70\n4\n")
	strings.write_string(&b, "0\nENDSEC\n")
	strings.write_string(&b, "0\nSECTION\n2\nENTITIES\n")

	flag := 1 if closed else 0
	for loop in loops_mm {
		if len(loop) < 2 {
			continue
		}
		finite := true
		for p in loop {
			if !finite_pt(p) {
				finite = false
				break
			}
		}
		if !finite {
			continue
		}
		strings.write_string(&b, "0\nLWPOLYLINE\n8\n")
		// Write the layer byte-by-byte with line breaks folded to `_`: group codes are
		// newline-delimited, so an unsanitized layer name would corrupt the entity stream.
		for i in 0 ..< len(layer) {
			c := layer[i]
			if c == '\r' || c == '\n' {
				strings.write_byte(&b, '_')
			} else {
				strings.write_byte(&b, c)
			}
		}
		fmt.sbprintf(&b, "\n90\n%d\n70\n%d\n", len(loop), flag)
		for p in loop {
			fmt.sbprintf(&b, "10\n%.6f\n20\n%.6f\n", p[0], p[1])
		}
	}

	strings.write_string(&b, "0\nENDSEC\n0\nEOF\n")
	// Ownership of the builder buffer transfers to the caller: no clone, no destroy.
	return strings.to_string(b)
}
