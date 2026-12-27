package brep

import "core:math"
import "hwcad:nurbs"
import "hwcad:step_brep"
import poly "polygon:"

conformal_trim_stats :: struct {
	full_cells:    int,
	clipped_cells: int,
	skipped_cells: int,
	tris:          int,
}

// Translate each axis to zero before scaling. Independent positive scales
// preserve containment and give even the shorter span a full grid of precision.
CONFORMAL_TRIM_SPAN :: 1 << 20

conformal_trim_grid :: struct {
	surf:       ^nurbs.Surface,
	origin:     [2]f64,
	step:       [2]f64,
	same_sense: bool,
	output:     [dynamic][3][3]f32,
}

// The box axes and the segment normal are the three separating axes.
// If no edge touches the closed cell, all four corners share one location.
conformal_trim_cell :: proc(quad: [4]poly.Point64, region: poly.Paths64) -> poly.Location {
	lo, hi := quad[0], quad[2]
	inside := false
	for path in region {
		for a, i in path {
			b := path[(i + 1) % len(path)]
			if max(a.x, b.x) < lo.x || min(a.x, b.x) > hi.x ||
			   max(a.y, b.y) < lo.y || min(a.y, b.y) > hi.y {
				continue
			}
			low, high := poly.cross(a, b, lo), poly.cross(a, b, lo)
			for k in 1 ..< 4 {
				side := poly.cross(a, b, quad[k])
				low, high = min(low, side), max(high, side)
			}
			if low <= 0 && high >= 0 {
				return .On_Boundary
			}
		}
		if poly.point_location(lo, path) == .Inside {
			inside = !inside
		}
	}
	return .Inside if inside else .Outside
}

conformal_trim_emit :: proc(grid: ^conformal_trim_grid, points: [3]poly.Point64) -> bool {
	if poly.cross(points[0], points[1], points[2]) == 0 {
		return true
	}
	tri: [3][3]f32
	rounded: [3][3]f64
	center: [2]f64
	for p, i in points {
		uv := grid.origin + [2]f64{f64(p.x), f64(p.y)} * grid.step
		center += uv / 3.0
		sample, err := nurbs.surface_eval_sample(grid.surf, uv[0], uv[1])
		if err != .None {
			return false
		}
		tri[i] = f32_pt(sample.pos)
		for x, axis in tri[i] {
			if math.is_nan(x) || math.is_inf(x, 0) {
				return false
			}
			rounded[i][axis] = f64(x)
		}
	}
	// Check the actual output precision, including collapse during f32 conversion.
	n := step_brep.vec3_cross(rounded[1] - rounded[0], rounded[2] - rounded[0])
	if n[0] == 0 && n[1] == 0 && n[2] == 0 {
		return true
	}
	ref, err := nurbs.surface_eval_sample(grid.surf, center[0], center[1])
	if err != .None {
		return false
	}
	// Both CDT and the regular grid use positive UV winding at singularities.
	reversed := ref.has_norm && step_brep.vec3_dot(n, ref.normal) < 0
	if reversed == grid.same_sense {
		tri[1], tri[2] = tri[2], tri[1]
	}
	append(&grid.output, tri)
	return true
}

// The caller owns the returned slice. The normalized rings and per-cell
// polygons live only for this call, including when a later cell fails.
conformal_trim_tessellate_nurbs :: proc(
	surf: ^nurbs.Surface,
	loops: [][][2]f64,
	nu, nv: int,
	same_sense := true,
	allocator := context.allocator,
) -> (tris: [][3][3]f32, stats: conformal_trim_stats, ok: bool) {
	if surf == nil || len(loops) == 0 || nu < 1 || nv < 1 ||
	   nu > CONFORMAL_TRIM_SPAN || nv > CONFORMAL_TRIM_SPAN {
		return nil, {}, false
	}
	lo, hi: [2]f64
	for loop, li in loops {
		if len(loop) < 3 {
			return nil, {}, false
		}
		if li == 0 {
			lo, hi = loop[0], loop[0]
		}
		for p in loop {
			for x, axis in p {
				if math.is_nan(x) || math.is_inf(x, 0) {
					return nil, {}, false
				}
				lo[axis], hi[axis] = min(lo[axis], x), max(hi[axis], x)
			}
		}
	}
	span := hi - lo
	step := span / f64(CONFORMAL_TRIM_SPAN)
	for x in step {
		if x <= 0 || math.is_inf(x, 0) {
			return nil, {}, false
		}
	}
	temp := context.temp_allocator
	paths := make(poly.Paths64, len(loops), temp)
	defer poly.destroy_paths(paths, temp)
	for loop, li in loops {
		paths[li] = make(poly.Path64, len(loop), temp)
		for uv, i in loop {
			p := (uv - lo) / span * f64(CONFORMAL_TRIM_SPAN)
			paths[li][i] = {i64(math.round(p[0])), i64(math.round(p[1]))}
		}
	}
	region, normalized := poly.boolean(.Union, .Even_Odd, paths, nil, temp)
	defer poly.destroy_paths(region, temp)
	if !normalized || len(region) == 0 {
		return nil, {}, false
	}
	grid := conformal_trim_grid{
		surf = surf, origin = lo, step = step, same_sense = same_sense,
		output = make([dynamic][3][3]f32, 0, temp),
	}
	defer delete(grid.output)
	for j in 0..<nv {
		y0 := i64(j * CONFORMAL_TRIM_SPAN / nv)
		y1 := i64((j + 1) * CONFORMAL_TRIM_SPAN / nv)
		for i in 0..<nu {
			x0 := i64(i * CONFORMAL_TRIM_SPAN / nu)
			x1 := i64((i + 1) * CONFORMAL_TRIM_SPAN / nu)
			quad := [4]poly.Point64{{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}
			switch conformal_trim_cell(quad, region) {
			case .Outside:
				stats.skipped_cells += 1
			case .Inside:
				if !conformal_trim_emit(&grid, {quad[0], quad[1], quad[2]}) ||
				   !conformal_trim_emit(&grid, {quad[0], quad[2], quad[3]}) {
					return nil, {}, false
				}
				stats.full_cells += 1
			case .On_Boundary:
				cell := [1]poly.Path64{quad[:]}
				cut, clipped := poly.boolean(.Intersection, .Even_Odd, cell[:], region, temp)
				defer poly.destroy_paths(cut, temp)
				if !clipped {
					return nil, {}, false
				}
				if len(cut) == 0 {
					stats.skipped_cells += 1
					continue
				}
				faces, triangulated := poly.triangulate(cut, temp, true)
				defer poly.destroy_paths(faces, temp)
				if !triangulated || len(faces) == 0 {
					return nil, {}, false
				}
				for face in faces {
					if len(face) != 3 || !conformal_trim_emit(&grid, {face[0], face[1], face[2]}) {
						return nil, {}, false
					}
				}
				stats.clipped_cells += 1
			}
		}
	}
	stats.tris = len(grid.output)
	if stats.tris == 0 {
		return nil, {}, false
	}
	tris = make([][3][3]f32, stats.tris, allocator)
	copy(tris, grid.output[:])
	return tris, stats, true
}
