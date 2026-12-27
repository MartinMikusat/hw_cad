// Ported concepts from NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d)
// Source: source/SMLib/src/SmSurfaceIntersector.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:mem"
import "core:testing"

ssi_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect(t, len(tracker.allocation_map) == 0)
	testing.expect(t, len(tracker.bad_free_array) == 0)
	mem.tracking_allocator_destroy(tracker)
}

@(test)
test_ssi_plane_sections :: proc(t: ^testing.T) {
	plane := SSI_Plane{{0, 0, 2}, {0, 0, 3}}
	p, param, hit := intersect_line_plane({{1, 2, -2}, {0, 0, 2}}, plane)
	testing.expect(t, hit && abs(param - 2) < 1e-9 && ssi_length(p - [3]f64{1, 2, 2}) < 1e-9)
	_, _, parallel := intersect_line_plane({{}, {1, 0, 0}}, plane)
	testing.expect(t, !parallel)
	line, crosses := intersect_plane_plane(plane, {{3, 0, 0}, {2, 0, 0}})
	testing.expect(t, crosses && abs(line.origin[0] - 3) < 1e-9 && abs(line.origin[2] - 2) < 1e-9)
	testing.expect(t, abs(abs(line.dir[1]) - 1) < 1e-9)
	_, same := intersect_plane_plane(plane, plane)
	_, invalid := intersect_plane_plane(plane, {})
	testing.expect(t, !same && !invalid)
	circle, tangent, ok := intersect_plane_sphere(plane, {{1, 0, -1}, 5})
	testing.expect(t, ok && !tangent && abs(circle.radius - 4) < 1e-9)
	rim := circle.center + circle.x_dir*circle.radius
	testing.expect(t, abs(rim[2] - 2) < 1e-9 && abs(ssi_length(rim - [3]f64{1, 0, -1}) - 5) < 1e-9)
	point, single, touches := intersect_plane_sphere(plane, {{}, 2})
	testing.expect(t, single && touches && point.radius == 0 && point.center[2] == 2)
	_, _, miss := intersect_plane_sphere(plane, {{}, 1})
	testing.expect(t, !miss)
}

@(test)
test_ssi_cylinder_sections :: proc(t: ^testing.T) {
	cyl := SSI_Cylinder{{}, {0, 0, 2}, 2}
	kind, center, x, y, major, minor, _, _ := intersect_plane_cylinder({{0, 0, 1}, {1, 0, 1}}, cyl)
	testing.expect(t, kind == .Ellipse && abs(major - 2*math.SQRT_TWO) < 1e-9 && minor == 2)
	for i in 0..<12 {
		a := math.PI*f64(i)/6
		p := center + x*(major*math.cos(a)) + y*(minor*math.sin(a))
		testing.expect(t, abs(p[0] + p[2] - 1) < 1e-9 && abs(p[0]*p[0] + p[1]*p[1] - 4) < 1e-9)
	}
	round_kind, _, _, _, ra, rb, _, _ := intersect_plane_cylinder({{}, {0, 0, -1}}, cyl)
	testing.expect(t, round_kind == .Circle && ra == 2 && rb == 2)
	pair, _, _, _, _, _, a, b := intersect_plane_cylinder({{1, 0, 0}, {1, 0, 0}}, cyl)
	testing.expect(t, pair == .Two_Lines && a.origin != b.origin)
	for line in ([2]SSI_Line{a, b}) {
		p := line.origin + line.dir*3
		testing.expect(t, abs(p[0] - 1) < 1e-9 && abs(p[1]*p[1] - 3) < 1e-9)
	}
	one, _, _, _, _, _, line, _ := intersect_plane_cylinder({{2, 0, 0}, {1, 0, 0}}, cyl)
	testing.expect(t, one == .One_Line && line.origin[0] == 2)
	none, _, _, _, _, _, _, _ := intersect_plane_cylinder({{3, 0, 0}, {1, 0, 0}}, cyl)
	testing.expect(t, none == .None)
}

@(test)
test_ssi_rays :: proc(t: ^testing.T) {
	sphere := SSI_Sphere{{}, 2}
	cyl := SSI_Cylinder{{}, {0, 0, 3}, 2}
	cone := SSI_Cone{{}, {0, 0, 2}, math.PI/4}
	d := [3]f64{2, 0, 0}
	a, b, hits := intersect_ray_sphere({-4, 0, 0}, d, sphere)
	testing.expect(t, hits == 2 && abs(a - 1) < 1e-9 && abs(b - 3) < 1e-9)
	a, b, hits = intersect_ray_sphere({-4, 2, 0}, d, sphere)
	testing.expect(t, hits == 1 && abs(a - 2) < 1e-9 && a == b)
	a, _, hits = intersect_ray_sphere({}, d, sphere)
	testing.expect(t, hits == 1 && abs(a - 1) < 1e-9)
	_, _, hits = intersect_ray_sphere({4, 0, 0}, d, sphere)
	testing.expect(t, hits == 0)
	_, _, hits = intersect_ray_sphere({}, {}, sphere)
	testing.expect(t, hits == 0)
	a, b, hits = intersect_ray_cylinder({-4, 0, 7}, {2, 0, 1}, cyl)
	testing.expect(t, hits == 2 && abs(a - 1) < 1e-9 && abs(b - 3) < 1e-9)
	_, _, hits = intersect_ray_cylinder({}, {0, 0, 1}, cyl)
	testing.expect(t, hits == 0)
	_, _, hits = intersect_ray_cylinder({-4, 3, 0}, d, cyl)
	testing.expect(t, hits == 0)
	a, b, hits = intersect_ray_cone({-4, 0, 2}, d, cone)
	testing.expect(t, hits == 2 && abs(a - 1) < 1e-9 && abs(b - 3) < 1e-9)
	a, _, hits = intersect_ray_cone({-2, 0, 0}, {1, 0, 1}, cone)
	testing.expect(t, hits == 1 && abs(a - 1) < 1e-9)
	_, _, hits = intersect_ray_cone({-4, 0, -2}, d, cone)
	testing.expect(t, hits == 0)
	_, _, hits = intersect_ray_cone({}, d, {})
	testing.expect(t, hits == 0)
}

@(test)
test_ssi_perpendicular_cylinders :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ssi_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	a := SSI_Cylinder{{1, 2, 3}, {0, 0, 2}, 2}
	for radius in ([3]f64{1, 2, 3}) {
		b := SSI_Cylinder{{1, 2, 3}, {1, 0, 0}, radius}
		pts, ok := intersect_cylinder_cylinder_perp(a, b, 48, alloc)
		defer delete(pts, alloc)
		testing.expect(t, ok && len(pts) == 96)
		for p in pts {
			q := p - a.origin
			testing.expect(t, abs(q[0]*q[0] + q[1]*q[1] - 4) < 1e-9)
			testing.expect(t, abs(q[1]*q[1] + q[2]*q[2] - radius*radius) < 1e-9)
		}
	}
	touch, ok := intersect_cylinder_cylinder_perp(a, {{1, 5, 3}, {1, 0, 0}, 1}, 16, alloc)
	defer delete(touch, alloc)
	testing.expect(t, ok && len(touch) == 1 && abs(touch[0][1] - 4) < 1e-9)
	_, miss := intersect_cylinder_cylinder_perp(a, {{1, 6, 3}, {1, 0, 0}, 1}, 16, alloc)
	_, parallel := intersect_cylinder_cylinder_perp(a, a, 16, alloc)
	testing.expect(t, !miss && !parallel)
}

@(test)
test_ssi_curve_plane :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ssi_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	c := Curve{
		degree = 2,
		knots = {2, 2, 2, 5, 5, 5},
		ctrl = {{-1, 0, 1}, {0, 0, -1}, {1, 0, 1}},
		weights = {1, 0.8, 1},
	}
	us, pts := intersect_curve_plane(&c, {{0, 0, 0.4}, {0, 0, 2}}, 15, 1e-10, alloc)
	defer delete(us, alloc)
	defer delete(pts, alloc)
	testing.expect(t, len(us) == 2 && len(pts) == 2 && us[0] < us[1])
	for u, i in us {
		p, err := curve_eval(&c, u)
		testing.expect(t, err == .None && abs(p[2] - 0.4) < 1e-9 && ssi_length(p - pts[i]) < 1e-9)
	}
	ends, ep := intersect_curve_plane(&c, {{0, 0, 1}, {0, 0, 1}}, 16, 1e-10, alloc)
	defer delete(ends, alloc)
	defer delete(ep, alloc)
	testing.expect(t, len(ends) == 2 && ends[0] == 2 && ends[1] == 5)
	miss, empty := intersect_curve_plane(&c, {{0, 0, 2}, {0, 0, 1}}, 16, 1e-10, alloc)
	testing.expect(t, len(miss) == 0 && len(empty) == 0)
}

@(test)
test_ssi_paraboloid_section_and_closed_trace :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ssi_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	// Quadratic Bezier patch z = x*x + y*y on [-1, 1]^2.
	bowl := Surface{
		deg_u = 2, deg_v = 2, nu = 3, nv = 3,
		knots_u = {0, 0, 0, 1, 1, 1}, knots_v = {0, 0, 0, 1, 1, 1},
		ctrl = {
			{-1, -1, 2}, {-1, 0, 0}, {-1, 1, 2},
			{0, -1, 0}, {0, 0, -2}, {0, 1, 0},
			{1, -1, 2}, {1, 0, 0}, {1, 1, 2},
		},
	}
	flat := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 1, 1}, knots_v = {0, 0, 1, 1},
		ctrl = {{-1, -1, 0.25}, {-1, 1, 0.25}, {1, -1, 0.25}, {1, 1, 0.25}},
	}
	segments, cut := intersect_surface_plane(&bowl, {{0, 0, 0.25}, {0, 0, 1}}, 17, 17, alloc)
	defer delete(segments, alloc)
	testing.expect(t, cut && len(segments) > 16)
	for segment in segments {
		for p in segment {
			testing.expect(t, abs(p[2] - 0.25) < 1e-6 && abs(p[0]*p[0] + p[1]*p[1] - p[2]) < 1e-6)
		}
	}
	aligned, crosses := intersect_surface_plane(&flat, {{}, {1, 0, 0}}, 8, 8, alloc)
	defer delete(aligned, alloc)
	testing.expect(t, crosses && len(aligned) == 8)
	_, miss := intersect_surface_plane(&flat, {{}, {0, 0, 1}}, 8, 8, alloc)
	testing.expect(t, !miss)
	pts, us, vs, traced := ssi_march_surfaces(&bowl, &flat, {0.76, 0.5}, {0.74, 0.5}, 0.05, 96, 1e-9, alloc)
	defer delete(pts, alloc)
	defer delete(us, alloc)
	defer delete(vs, alloc)
	testing.expect(t, traced && len(pts) > 50 && len(pts) < 96 && pts[0] == pts[len(pts) - 1])
	for p, i in pts {
		a, e1 := surface_eval_sample(&bowl, us[i][0], us[i][1])
		b, e2 := surface_eval_sample(&flat, vs[i][0], vs[i][1])
		testing.expect(t, e1 == .None && e2 == .None)
		testing.expect(t, ssi_length(p - a.pos) < 1e-6 && ssi_length(p - b.pos) < 1e-6)
	}
	_, _, _, parallel := ssi_march_surfaces(&flat, &flat, {0.5, 0.5}, {0.5, 0.5}, 0.1, 12, 1e-7, alloc)
	testing.expect(t, !parallel)
}
