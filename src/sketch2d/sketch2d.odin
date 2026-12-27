package sketch2d

import "core:math"
import ir "hwcad:ir"
import poly "polygon:"

// Role: Exact integer 2D profile booleans and offsetting backed by ../hw_polygon.
// Wiring: Converts mm-space [2]f64 loops and ir.Sketch segments into scaled polygon.Paths64.

mm_to_grid :: proc(v: f64, scale_inv: i64) -> i64 {
	return i64(math.round(v * f64(scale_inv)))
}

grid_to_mm :: proc(v: i64, scale_inv: i64) -> f64 {
	return f64(v) / f64(scale_inv)
}

loop_to_path64 :: proc(loop: [][2]f64, scale_inv: i64, allocator := context.allocator) -> poly.Path64 {
	path := make(poly.Path64, len(loop), allocator)
	for p, i in loop {
		path[i] = poly.Point64{
			x = mm_to_grid(p[0], scale_inv),
			y = mm_to_grid(p[1], scale_inv),
		}
	}
	return path
}

// Compute signed area in mm^2 using exact i128 cross-product accumulation.
paths_area_mm2 :: proc(paths: poly.Paths64, scale_inv: i64) -> f64 {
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
	return (f64(accum) * 0.5) / (s * s)
}

// Exact integer polygon boolean in millimeter coordinates via hw_polygon.
boolean_mm :: proc(
	op: poly.Clip_Type,
	subject_mm, clip_mm: [][][2]f64,
	tol := ir.DEFAULT_TOLERANCE,
	allocator := context.allocator,
) -> (poly.Paths64, bool) {
	subj := make(poly.Paths64, len(subject_mm), context.temp_allocator)
	for loop, i in subject_mm {
		subj[i] = loop_to_path64(loop, tol.polygon_scale_inv, context.temp_allocator)
	}
	clip := make(poly.Paths64, len(clip_mm), context.temp_allocator)
	for loop, i in clip_mm {
		clip[i] = loop_to_path64(loop, tol.polygon_scale_inv, context.temp_allocator)
	}
	return poly.boolean(op, .Non_Zero, subj, clip, allocator)
}

// Exact integer polygon offset in millimeter coordinates via hw_polygon.
offset_mm :: proc(
	loops_mm: [][][2]f64,
	delta_mm: f64,
	join := poly.Join_Type.Round,
	tol := ir.DEFAULT_TOLERANCE,
	allocator := context.allocator,
) -> (poly.Paths64, bool) {
	paths := make(poly.Paths64, len(loops_mm), context.temp_allocator)
	for loop, i in loops_mm {
		paths[i] = loop_to_path64(loop, tol.polygon_scale_inv, context.temp_allocator)
	}
	delta_grid := delta_mm * f64(tol.polygon_scale_inv)
	arc_tol_grid := max(1.0, tol.chordal_mm * f64(tol.polygon_scale_inv))
	return poly.offset(paths, delta_grid, join, 2.0, arc_tol_grid, allocator)
}
