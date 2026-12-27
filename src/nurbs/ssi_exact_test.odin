// Ported concepts from NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d)
// Source: source/SMLib/src/SmSurfaceIntersector.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Signed cone equation: zero exactly on the double nappe of the cone.
ssi_test_cone_residual :: proc(cone: SSI_Cone, p: [3]f64) -> f64 {
	q := p - cone.apex
	height := ssi_dot(q, ssi_unit(cone.axis))
	k := math.cos(cone.half_angle_rad)
	return height*height - k*k*ssi_dot(q, q)
}

ssi_test_circle_point :: proc(circle: SSI_Circle, angle: f64) -> [3]f64 {
	side := ssi_cross(circle.normal, circle.x_dir)
	return circle.center +
		circle.x_dir*(circle.radius*math.cos(angle)) +
		side*(circle.radius*math.sin(angle))
}

ssi_test_ellipse_point :: proc(ellipse: SSI_Ellipse, angle: f64) -> [3]f64 {
	return ellipse.center +
		ellipse.x_dir*(ellipse.semi_a*math.cos(angle)) +
		ellipse.y_dir*(ellipse.semi_b*math.sin(angle))
}

@(test)
test_ssi_sphere_sphere_cases :: proc(t: ^testing.T) {
	// Disjoint, nested without contact, and a degenerate input.
	kind, _, _ := intersect_sphere_sphere({{0, 0, 0}, 1}, {{10, 0, 0}, 1})
	testing.expect(t, kind == .None)
	kind, _, _ = intersect_sphere_sphere({{0, 0, 0}, 5}, {{1, 0, 0}, 1})
	testing.expect(t, kind == .None)
	kind, _, _ = intersect_sphere_sphere({{0, 0, 0}, 0}, {{1, 0, 0}, 1})
	testing.expect(t, kind == .None)
	// External tangency.
	touch: [3]f64
	kind, _, touch = intersect_sphere_sphere({{0, 0, 0}, 2}, {{4, 0, 0}, 2})
	testing.expect(t, kind == .Point && ssi_length(touch - [3]f64{2, 0, 0}) < 1e-9)
	// Internal tangency, either order, lands on the larger radius.
	kind, _, touch = intersect_sphere_sphere({{0, 0, 0}, 5}, {{2, 0, 0}, 3})
	testing.expect(t, kind == .Point && ssi_length(touch - [3]f64{5, 0, 0}) < 1e-9)
	kind, _, touch = intersect_sphere_sphere({{0, 0, 0}, 3}, {{2, 0, 0}, 5})
	testing.expect(t, kind == .Point && ssi_length(touch - [3]f64{-3, 0, 0}) < 1e-9)
	// Identical spheres coincide; concentric unequal ones never meet.
	kind, _, _ = intersect_sphere_sphere({{1, 2, 3}, 4}, {{1, 2, 3}, 4})
	testing.expect(t, kind == .Coincident)
	kind, _, _ = intersect_sphere_sphere({{1, 2, 3}, 4}, {{1, 2, 3}, 2})
	testing.expect(t, kind == .None)
	// Genuine intersection circle: centres 6 apart, radii 5 -> radius 4 at x = 3.
	other := [3]f64{6, 0, 0}
	circle: SSI_Circle
	kind, circle, _ = intersect_sphere_sphere({{0, 0, 0}, 5}, {other, 5})
	testing.expect(t, kind == .Circle && abs(circle.radius - 4) < 1e-9)
	testing.expect(t, ssi_length(circle.center - [3]f64{3, 0, 0}) < 1e-9)
	testing.expect(t, abs(ssi_length(circle.x_dir) - 1) < 1e-12)
	for i in 0..<32 {
		p := ssi_test_circle_point(circle, 2*math.PI*f64(i)/32)
		testing.expect(t, abs(ssi_length(p) - 5) < 1e-9)
		testing.expect(t, abs(ssi_length(p - other) - 5) < 1e-9)
	}
}

@(test)
test_ssi_plane_cone_all_conics :: proc(t: ^testing.T) {
	cone := SSI_Cone{{0, 0, 0}, {0, 0, 1}, math.PI/6}
	// Circle: plane perpendicular to the axis, radius |d| * tan(alpha).
	level := SSI_Plane{{0, 0, 4}, {0, 0, 1}}
	disk := intersect_plane_cone(level, cone)
	testing.expect(t, disk.kind == .Circle)
	testing.expect(t, abs(disk.circle.radius - 4*math.tan(math.PI/6)) < 1e-12)
	testing.expect(t, ssi_length(disk.circle.center - [3]f64{0, 0, 4}) < 1e-12)
	testing.expect(t, abs(disk.ellipse.semi_a - disk.circle.radius) == 0)
	for i in 0..<16 {
		p := ssi_test_circle_point(disk.circle, 2*math.PI*f64(i)/16)
		testing.expect(t, abs(ssi_test_cone_residual(cone, p)) < 1e-9)
	}
	// Ellipse: oblique plane z = 4 + x/2 cutting one nappe. The section reduces to
	// (x - 8/11)^2 + (12/11) y^2 = 768/121, so the in-plane major axis is
	// sqrt(960/121) (the x direction is stretched by sqrt(5)/2) and the minor
	// axis is sqrt(64/11).
	oblique := SSI_Plane{{0, 0, 4}, {-0.5, 0, 1}}
	ell := intersect_plane_cone(oblique, cone)
	testing.expect(t, ell.kind == .Ellipse)
	testing.expect(t, ell.ellipse.semi_a > ell.ellipse.semi_b && ell.ellipse.semi_b > 0)
	testing.expect(t, abs(ell.ellipse.semi_a - math.sqrt(960.0/121.0)) < 1e-9)
	testing.expect(t, abs(ell.ellipse.semi_b - math.sqrt(64.0/11.0)) < 1e-9)
	testing.expect(t, ssi_length(ell.ellipse.center - [3]f64{8.0/11.0, 0, 4 + 4.0/11.0}) < 1e-9)
	for i in 0..<16 {
		p := ssi_test_ellipse_point(ell.ellipse, 2*math.PI*f64(i)/16)
		testing.expect(t, abs(ssi_test_cone_residual(cone, p)) < 1e-9)
		testing.expect(t, abs(ssi_dot(p - oblique.origin, oblique.normal)) < 1e-9)
	}
	// Parabola: the normal is inclined so that |cos(n, axis)| = sin(alpha).
	para := SSI_Plane{{0, 0, 3}, {0.8660254037844386, 0, 0.5}}
	flat := intersect_plane_cone(para, cone)
	testing.expect(t, flat.kind == .Parabola)
	// Hyperbola: the normal is nearly perpendicular to the axis.
	hyper := SSI_Plane{{0, 0, 3}, {1, 0, 0.2}}
	split := intersect_plane_cone(hyper, cone)
	testing.expect(t, split.kind == .Hyperbola)
	// Apex sections: apex only, one tangent generator, two generators.
	apex := SSI_Plane{{0, 0, 0}, {0, 0, 1}}
	spot := intersect_plane_cone(apex, cone)
	testing.expect(t, spot.kind == .Point && ssi_length(spot.point) == 0)
	tangent_plane := SSI_Plane{{0, 0, 0}, {0.8660254037844386, 0, 0.5}}
	one := intersect_plane_cone(tangent_plane, cone)
	testing.expect(t, one.kind == .One_Line)
	testing.expect(t, abs(ssi_length(one.line0.dir) - 1) < 1e-12)
	testing.expect(t, abs(ssi_dot(one.line0.dir, cone.axis) - math.cos(math.PI/6)) < 1e-12)
	testing.expect(t, abs(ssi_dot(one.line0.dir, tangent_plane.normal)) < 1e-12)
	through := SSI_Plane{{0, 0, 0}, {1, 0, 0}}
	two := intersect_plane_cone(through, cone)
	testing.expect(t, two.kind == .Two_Lines && two.line0.dir != two.line1.dir)
	for line in ([2]SSI_Line{two.line0, two.line1}) {
		testing.expect(t, ssi_length(line.origin) == 0)
		testing.expect(t, abs(ssi_length(line.dir) - 1) < 1e-12)
		testing.expect(t, abs(ssi_dot(line.dir, cone.axis) - math.cos(math.PI/6)) < 1e-12)
		testing.expect(t, abs(ssi_dot(line.dir, through.normal)) < 1e-12)
		testing.expect(t, abs(ssi_test_cone_residual(cone, line.origin + line.dir*2)) < 1e-9)
	}
}

@(test)
test_ssi_steinmetz_bicylinder_trace :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ssi_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	// x^2 + y^2 = 100 and x^2 + z^2 = 100 meet in two ellipses (y = +-z). Start
	// on the y = z branch from (0, 10, 10), where the gradients are not collinear.
	a := SSI_Cylinder{{0, 0, 0}, {0, 0, 1}, 10}
	b := SSI_Cylinder{{0, 0, 0}, {0, 1, 0}, 10}
	pts, closed, ok := trace_cylinder_cylinder_curve(a, b, {0, 10, 10}, 0.5, 1024, 1e-9, alloc)
	defer delete(pts, alloc)
	testing.expect(t, ok && closed && len(pts) > 100)
	testing.expect(t, pts[0] == pts[len(pts) - 1])
	for p in pts {
		testing.expect(t, abs(math.sqrt(p[0]*p[0] + p[1]*p[1]) - 10) < 1e-7)
		testing.expect(t, abs(math.sqrt(p[0]*p[0] + p[2]*p[2]) - 10) < 1e-7)
	}
	// Degenerate inputs are rejected without allocating.
	_, _, bad := trace_cylinder_cylinder_curve({{}, {0, 0, 1}, 0}, b, {0, 10, 10}, 0.5, 32, 1e-9, alloc)
	testing.expect(t, !bad)
	_, _, zero_step := trace_cylinder_cylinder_curve(a, b, {0, 10, 10}, 0, 32, 1e-9, alloc)
	testing.expect(t, !zero_step)
}

@(test)
test_ssi_sphere_cylinder_trace_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ssi_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	sphere := SSI_Sphere{{0, 0, 0}, 10}
	cyl := SSI_Cylinder{{3, 0, 0}, {0, 0, 1}, 4}
	// Seed: (3 + 4, 0, sqrt(100 - 49)) lies on both surfaces.
	seed := [3]f64{7, 0, math.sqrt(f64(51))}
	pts, closed, ok := trace_sphere_cylinder_curve(sphere, cyl, seed, 0.5, 1024, 1e-9, alloc)
	defer delete(pts, alloc)
	testing.expect(t, ok && closed && len(pts) > 20)
	for p in pts {
		testing.expect(t, abs(ssi_length(p) - 10) < 1e-7)
		offset := [2]f64{p[0] - cyl.origin[0], p[1] - cyl.origin[1]}
		testing.expect(t, abs(math.sqrt(offset[0]*offset[0] + offset[1]*offset[1]) - 4) < 1e-7)
	}
	// Residual contract: zero on the surface with a unit outward gradient.
	f, grad := ssi_sphere_residual(sphere, {0, 0, 10})
	testing.expect(t, abs(f) < 1e-12 && ssi_length(grad - [3]f64{0, 0, 1}) < 1e-12)
	f, grad = ssi_cylinder_residual(cyl, {7, 0, 5})
	testing.expect(t, abs(f) < 1e-12 && ssi_length(grad - [3]f64{1, 0, 0}) < 1e-12)
	f, _ = ssi_cylinder_residual(cyl, {3, 2, 0})
	testing.expect(t, abs(f + 2) < 1e-12)
}
