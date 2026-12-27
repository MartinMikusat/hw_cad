package sketch2d

import "core:math"
import ir "hwcad:ir"
import poly "polygon:"

// Role: Exact integer 2D profile booleans and offsetting backed by ../hw_polygon.
// Wiring: Converts mm-space [2]f64 loops and ir.Sketch segments into scaled polygon.Paths64.

// Shared finiteness gate: NaN/Inf never enters the integer polygon domain, where a float to
// integer cast outside the i64 range is undefined behaviour in LLVM (fptosi).
mm_finite :: proc(v: f64) -> bool {
	return !(math.is_nan(v) || math.is_inf(v, 0))
}

mm_to_grid :: proc(v: f64, scale_inv: i64) -> i64 {
	if scale_inv <= 0 || !mm_finite(v) { return 0 }
	grid := v * f64(scale_inv)
	if !mm_finite(grid) { return 0 }
	limit := f64(poly.COORDINATE_MAX)
	if grid > limit { grid = limit }
	if grid < -limit { grid = -limit }
	return i64(math.round(grid))
}

grid_to_mm :: proc(v: i64, scale_inv: i64) -> f64 {
	if scale_inv <= 0 { return 0 }
	return f64(v) / f64(scale_inv)
}

loop_to_path64 :: proc(loop: [][2]f64, scale_inv: i64, allocator := context.allocator) -> poly.Path64 {
	if len(loop) == 0 || scale_inv <= 0 { return nil }
	// Count usable points first so the returned path keeps an exact-length header: freeing a
	// resliced allocation with a smaller length is not portable across allocators.
	n := 0
	for p in loop {
		if mm_finite(p[0]) && mm_finite(p[1]) { n += 1 }
	}
	if n == 0 { return nil }
	path := make(poly.Path64, n, allocator)
	k := 0
	for p in loop {
		if !mm_finite(p[0]) || !mm_finite(p[1]) { continue }
		pt := poly.Point64{x = mm_to_grid(p[0], scale_inv), y = mm_to_grid(p[1], scale_inv)}
		// Consecutive duplicates add no topology and only inflate the boolean sweep.
		if k >= 1 && path[k - 1] == pt { continue }
		path[k] = pt
		k += 1
	}
	if k == n { return path }
	if k == 0 {
		delete(path, allocator)
		return nil
	}
	out := make(poly.Path64, k, allocator)
	copy(out, path[:k])
	delete(path, allocator)
	return out
}

// Compute signed area in mm^2 using exact i128 cross-product accumulation.
paths_area_mm2 :: proc(paths: poly.Paths64, scale_inv: i64) -> f64 {
	if scale_inv <= 0 { return 0 }
	accum: i128 = 0
	for path in paths {
		n := len(path)
		if n < 3 { continue }
		j := n - 1
		for i := 0; i < n; i += 1 {
			accum += i128(path[j].x) * i128(path[i].y) - i128(path[i].x) * i128(path[j].y)
			j = i
		}
	}
	s := f64(scale_inv)
	// The trapezoid sum is twice the signed area; fold that factor into one division.
	return f64(accum) / (2.0 * s * s)
}

// Exact integer polygon boolean in millimeter coordinates via hw_polygon.
boolean_mm :: proc(
	op: poly.Clip_Type,
	subject_mm, clip_mm: [][][2]f64,
	tol := ir.DEFAULT_TOLERANCE,
	allocator := context.allocator,
) -> (poly.Paths64, bool) {
	if tol.polygon_scale_inv <= 0 || !(tol.chordal_mm > 0) || !mm_finite(tol.chordal_mm) {
		return nil, false
	}
	if len(subject_mm) == 0 && len(clip_mm) == 0 { return nil, false }
	scale_inv := tol.polygon_scale_inv
	subj := make(poly.Paths64, len(subject_mm), context.temp_allocator)
	for loop, i in subject_mm {
		subj[i] = loop_to_path64(loop, scale_inv, context.temp_allocator)
	}
	clip := make(poly.Paths64, len(clip_mm), context.temp_allocator)
	for loop, i in clip_mm {
		clip[i] = loop_to_path64(loop, scale_inv, context.temp_allocator)
	}
	result, ok := poly.boolean(op, .Non_Zero, subj, clip, allocator)
	// Release the temporary inputs immediately: callers run this per face/slice inside loops
	// and would otherwise grow their temp arena for the whole pass.
	poly.destroy_paths(subj, context.temp_allocator)
	poly.destroy_paths(clip, context.temp_allocator)
	return result, ok
}

// Exact integer polygon offset in millimeter coordinates via hw_polygon.
offset_mm :: proc(
	loops_mm: [][][2]f64,
	delta_mm: f64,
	join := poly.Join_Type.Round,
	tol := ir.DEFAULT_TOLERANCE,
	allocator := context.allocator,
) -> (poly.Paths64, bool) {
	if tol.polygon_scale_inv <= 0 || !(tol.chordal_mm > 0) || !mm_finite(tol.chordal_mm) || !mm_finite(delta_mm) {
		return nil, false
	}
	if len(loops_mm) == 0 { return nil, false }
	scale_inv := tol.polygon_scale_inv
	s := f64(scale_inv)
	paths := make(poly.Paths64, len(loops_mm), context.temp_allocator)
	for loop, i in loops_mm {
		paths[i] = loop_to_path64(loop, scale_inv, context.temp_allocator)
	}
	delta_grid := delta_mm * s
	// Keep the arc tolerance proportional to the offset: a fixed grid tolerance collapses round
	// joins of sub-0.05 mm offsets into two-step degenerate arcs.
	arc_tol_grid := min(max(1.0, tol.chordal_mm * s), math.abs(delta_grid) * 0.25)
	if !(arc_tol_grid > 0) { arc_tol_grid = 1.0 }
	result, ok := poly.offset(paths, delta_grid, join, 2.0, arc_tol_grid, allocator)
	poly.destroy_paths(paths, context.temp_allocator)
	return result, ok
}
