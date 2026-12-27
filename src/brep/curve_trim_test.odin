package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:nurbs"
import "hwcad:step_brep"

@(test)
test_conformal_trim_plane_with_hole :: proc(t: ^testing.T) {
	s := nurbs.Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 10, 10}, knots_v = {0, 0, 10, 10},
		ctrl = {{0, 0, 0}, {0, 10, 0}, {10, 0, 0}, {10, 10, 0}},
	}
	circle: [32][2]f64
	for &p, i in circle {
		angle := 2 * math.PI * f64(i) / f64(len(circle))
		p = {5 + 2.5 * math.cos(angle), 5 + 2.5 * math.sin(angle)}
	}
	// Both loops wind the same way. The one-cell case encloses the entire hole.
	loops := [2][][2]f64{{{0, 0}, {10, 0}, {10, 10}, {0, 10}}, circle[:]}
	for count in ([2]int{10, 1}) {
		tris, stats, ok := conformal_trim_tessellate_nurbs(&s, loops[:], count, count)
		defer delete(tris)
		testing.expect(t, ok && stats.tris == len(tris) && stats.clipped_cells > 0)
		testing.expect(t, stats.full_cells + stats.clipped_cells + stats.skipped_cells == count * count)
		if count > 1 {
			testing.expect(t, stats.full_cells > 0)
		}
		area: f64
		for tri in tris {
			a, b := tri[1] - tri[0], tri[2] - tri[0]
			twice := f64(a[0]) * f64(b[1]) - f64(a[1]) * f64(b[0])
			testing.expect(t, twice > 0)
			area += twice * 0.5
			c := (tri[0] + tri[1] + tri[2]) / 3.0
			x, y := c[0] - 5, c[1] - 5
			testing.expect(t, x * x + y * y >= 2.5 * 2.5)
		}
		expected: f64 = 100 - math.PI * 2.5 * 2.5
		testing.expect(t, abs(area - expected) < expected * 0.01)
	}
}

@(test)
test_conformal_trim_curved_surface :: proc(t: ^testing.T) {
	// Quadratic Bezier saddle z = u^2 - v^2. The XY projection recovers UV.
	s := nurbs.Surface{
		deg_u = 2, deg_v = 2, nu = 3, nv = 3,
		knots_u = {0, 0, 0, 1, 1, 1}, knots_v = {0, 0, 0, 1, 1, 1},
		ctrl = {
			{0, 0, 0}, {0, 0.5, 0}, {0, 1, -1},
			{0.5, 0, 0}, {0.5, 0.5, 0}, {0.5, 1, -1},
			{1, 0, 1}, {1, 0.5, 1}, {1, 1, 0},
		},
	}
	loops := [1][][2]f64{{{0.5, 0}, {1, 0.5}, {0.5, 1}, {0, 0.5}}}
	for sense in ([2]bool{true, false}) {
		tris, stats, ok := conformal_trim_tessellate_nurbs(&s, loops[:], 8, 6, sense)
		defer delete(tris)
		testing.expect(t, ok && stats.clipped_cells > 0)
		boundary := 0
		area: f64
		for tri in tris {
			p: [3][3]f64
			for a, i in tri {
				p[i] = {f64(a[0]), f64(a[1]), f64(a[2])}
				u, v := p[i][0], p[i][1]
				testing.expect(t, abs(u - 0.5) + abs(v - 0.5) <= 0.500001)
				testing.expect(t, abs(p[i][2] - (u * u - v * v)) < 1e-6)
				// Every unpaired edge must follow a single diagonal, including
				// its midpoint. This also catches cracks along interior grid lines.
				b := tri[(i + 1) % 3]
				twins := 0
				for other in tris {
					for q, k in other {
						if q == b && other[(k + 1) % 3] == a {
							twins += 1
						}
					}
				}
				testing.expect(t, twins <= 1)
				if twins == 0 {
					boundary += 1
					for q in ([3][3]f32{a, b, (a + b) * 0.5}) {
						testing.expect(t, abs(abs(q[0] - 0.5) + abs(q[1] - 0.5) - 0.5) < 1e-3)
					}
				}
			}
			c := (p[0] + p[1] + p[2]) / 3.0
			n := step_brep.vec3_cross(p[1] - p[0], p[2] - p[0])
			dot := step_brep.vec3_dot(n, {-2 * c[0], 2 * c[1], 1})
			testing.expect(t, (sense && dot > 0) || (!sense && dot < 0))
			area += abs(n[2]) * 0.5
		}
		testing.expect(t, boundary > 4 && abs(area - 0.5) < 1e-6)
	}
}

@(test)
test_conformal_trim_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	s := nurbs.Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 1, 1}, knots_v = {0, 0, 1, 1},
		ctrl = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {1, 1, 0}},
	}
	loops := [1][][2]f64{{{0, 0}, {1, 0}, {0, 1}}}
	flat := [1][][2]f64{{{0, 0}, {1, 0}, {0.5, 0}}}
	{
		context.temp_allocator = alloc
		_, _, nil_ok := conformal_trim_tessellate_nurbs(nil, loops[:], 2, 2, true, alloc)
		_, _, empty_ok := conformal_trim_tessellate_nurbs(&s, nil, 2, 2, true, alloc)
		_, _, u_ok := conformal_trim_tessellate_nurbs(&s, loops[:], 0, 2, true, alloc)
		_, _, v_ok := conformal_trim_tessellate_nurbs(&s, loops[:], 2, 0, true, alloc)
		_, _, flat_ok := conformal_trim_tessellate_nurbs(&s, flat[:], 2, 2, true, alloc)
		testing.expect(t, !nil_ok && !empty_ok && !u_ok && !v_ok && !flat_ok)
		tris, _, ok := conformal_trim_tessellate_nurbs(&s, loops[:], 4, 4, true, alloc)
		testing.expect(t, ok && len(tris) > 0)
		delete(tris, alloc)
	}
	testing.expect(t, len(tracker.allocation_map) == 0)
}
