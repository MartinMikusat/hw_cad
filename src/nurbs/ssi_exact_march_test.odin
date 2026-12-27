// Ported concepts from NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d)
// Source: source/SMLib/src/SmSurfaceIntersector.cpp
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Role: Closure, accuracy and allocator hygiene checks for ssi_exact.odin: the
// tangent-predictor/Newton-corrector traces are replayed on scaled Steinmetz
// bicylinders and on several sphere/cylinder offsets, and every point they emit
// is measured against the analytic implicit form of BOTH input surfaces.
// Wiring: ssi_exact.odin supplies the traces and the signed distance residuals,
// ssi_exact_test.odin supplies ssi_test_cone_residual/ssi_test_circle_point/
// ssi_test_ellipse_point, ssi_test.odin supplies ssi_check_tracker.

// Worst |signed distance| over a sampled trace, so a failure reports one number
// instead of a flood of per-point expectations.
ssiem_sphere_gap :: proc(s: SSI_Sphere, pts: [][3]f64) -> f64 {
	worst := 0.0
	for p in pts {
		f, _ := ssi_sphere_residual(s, p)
		worst = max(worst, abs(f))
	}
	return worst
}

ssiem_cylinder_gap :: proc(c: SSI_Cylinder, pts: [][3]f64) -> f64 {
	worst := 0.0
	for p in pts {
		f, _ := ssi_cylinder_residual(c, p)
		worst = max(worst, abs(f))
	}
	return worst
}

// (lo, hi) of one coordinate over the trace, used to prove coverage and to
// prove the trace never leaves the analytic bounding box of the curve.
ssiem_span :: proc(pts: [][3]f64, axis: int) -> (lo, hi: f64) {
	if len(pts) == 0 {return 0, 0}
	lo, hi = pts[0][axis], pts[0][axis]
	for i in 1..<len(pts) {
		v := pts[i][axis]
		lo = min(lo, v)
		hi = max(hi, v)
	}
	return
}

@(test)
test_ssi_march_steinmetz_multi_radii :: proc(t: ^testing.T) {
	// Route scratch through the test runner's tracking allocator as well.
	context.temp_allocator = context.allocator
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ssi_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	// Axis convention of ssi_exact.odin: cylinder a = {{0,0,0},{0,0,1},R} is
	// x^2 + y^2 = R^2 and cylinder b = {{0,0,0},{0,1,0},R} is x^2 + z^2 = R^2.
	// Subtracting gives y^2 = z^2, so both branches of the bicylinder lie in the
	// planes y = +z and y = -z and run from (-R,0,0) to (R,0,0). The step is
	// scaled with the radius, which makes every case an affine rescaling of the
	// R = 10 case and keeps the sample density identical.
	for radius in ([3]f64{1, 2.5, 10}) {
		a := SSI_Cylinder{{0, 0, 0}, {0, 0, 1}, radius}
		b := SSI_Cylinder{{0, 0, 0}, {0, 1, 0}, radius}
		seed := [3]f64{0, radius, radius} // on both: 0^2 + R^2 = R^2
		step := radius/25
		pts, closed, ok := trace_cylinder_cylinder_curve(a, b, seed, step, 4096, 1e-9, alloc)
		testing.expectf(t, ok, "R=%v: trace failed", radius)
		testing.expectf(t, closed, "R=%v: trace did not close", radius)
		testing.expectf(t, len(pts) >= 64, "R=%v: only %v samples", radius, len(pts))
		if len(pts) > 0 {
			testing.expectf(t, pts[0] == pts[len(pts) - 1], "R=%v: closure point differs", radius)
			worst_squared := 0.0
			worst_plane := 0.0
			for p in pts {
				// Exact implicit form squared, as required by both cylinders.
				worst_squared = max(
					worst_squared,
					max(
						abs(p[0]*p[0] + p[1]*p[1] - radius*radius),
						abs(p[0]*p[0] + p[2]*p[2] - radius*radius),
					),
				)
				// Branch membership: y^2 = z^2, i.e. y = +z or y = -z.
				worst_plane = max(worst_plane, min(abs(p[1] - p[2]), abs(p[1] + p[2])))
			}
			testing.expectf(t, worst_squared <= 1e-6*radius*radius,
				"R=%v: squared residual %v exceeds %v", radius, worst_squared, 1e-6*radius*radius)
			// Loose bound: near the tips y and z both vanish, so |y -+ z| is the
			// ill-conditioned quantity while y^2 - z^2 stays at rounding level.
			testing.expectf(t, worst_plane <= 1e-4*radius,
				"R=%v: off the y=+-z branch by %v", radius, worst_plane)
			testing.expectf(t, ssiem_cylinder_gap(a, pts) <= 1e-6*radius,
				"R=%v: cylinder x^2+y^2 gap %v", radius, ssiem_cylinder_gap(a, pts))
			testing.expectf(t, ssiem_cylinder_gap(b, pts) <= 1e-6*radius,
				"R=%v: cylinder x^2+z^2 gap %v", radius, ssiem_cylinder_gap(b, pts))
			// Symmetric coverage: the loop must reach both tips at (+-R, 0, 0).
			lo, hi := ssiem_span(pts, 0)
			testing.expectf(t, lo <= -0.99*radius && hi >= 0.99*radius,
				"R=%v: x span [%v, %v] misses the tips", radius, lo, hi)
		}
		delete(pts, alloc)
	}
	// Every trace slice was returned to the caller's allocator.
	testing.expect(t, len(tracker.allocation_map) == 0)
	testing.expect(t, len(tracker.bad_free_array) == 0)
}

@(test)
test_ssi_march_sphere_cylinder_offsets :: proc(t: ^testing.T) {
	// Route scratch through the test runner's tracking allocator as well.
	context.temp_allocator = context.allocator
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ssi_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	sphere := SSI_Sphere{{0, 0, 0}, 10}
	// Piercing offsets: d^2 + r^2 < R^2 and d + r < R, so the z-axis cylinder cuts
	// clean through the sphere in two disjoint closed loops (z > 0 and z < 0).
	// Each loop is closed and confined to x in [d - r, d + r] and |y| <= r, which
	// follows from (x - d)^2 + y^2 = r^2 and is an independent geometric check.
	for spec in ([4][2]f64{{0, 3}, {2, 5}, {4, 3}, {6, 3}}) {
		offset, radius := spec[0], spec[1]
		cyl := SSI_Cylinder{{offset, 0, 0}, {0, 0, 1}, radius}
		// Seed on the cylinder at x = d, y = r; z follows from the sphere.
		seed := [3]f64{offset, radius, math.sqrt(f64(100) - offset*offset - radius*radius)}
		pts, closed, ok := trace_sphere_cylinder_curve(sphere, cyl, seed, 0.2, 2048, 1e-9, alloc)
		testing.expectf(t, ok, "offset=%v r=%v: trace failed", offset, radius)
		testing.expectf(t, closed, "offset=%v r=%v: trace did not close", offset, radius)
		testing.expectf(t, len(pts) >= 32, "offset=%v r=%v: only %v samples", offset, radius, len(pts))
		if len(pts) > 0 {
			testing.expectf(t, ssiem_sphere_gap(sphere, pts) <= 1e-6*sphere.radius,
				"offset=%v r=%v: sphere residual %v", offset, radius, ssiem_sphere_gap(sphere, pts))
			testing.expectf(t, ssiem_cylinder_gap(cyl, pts) <= 1e-6*radius,
				"offset=%v r=%v: cylinder residual %v", offset, radius, ssiem_cylinder_gap(cyl, pts))
			lo, hi := ssiem_span(pts, 0)
			testing.expectf(t,
				lo >= offset - radius - 1e-6*sphere.radius && hi <= offset + radius + 1e-6*sphere.radius,
				"offset=%v r=%v: x span [%v, %v] outside the cylinder slab", offset, radius, lo, hi)
			ylo, yhi := ssiem_span(pts, 1)
			testing.expectf(t,
				ylo >= -radius - 1e-6*sphere.radius && yhi <= radius + 1e-6*sphere.radius,
				"offset=%v r=%v: y span [%v, %v] outside the cylinder", offset, radius, ylo, yhi)
			// The seed loop is the upper one, so rounding must keep it there.
			zlo, _ := ssiem_span(pts, 2)
			testing.expectf(t, zlo > 0, "offset=%v r=%v: loop crossed the z=0 plane", offset, radius)
		}
		delete(pts, alloc)
	}
	// Viviani: r = R/2 with the axis at distance d = R/2 makes the cylinder
	// internally tangent to the sphere at (R, 0, 0). There the two surface
	// gradients coincide, the intersection direction degenerates and the corrector
	// must stop rather than step sideways, so closure is deliberately NOT asserted;
	// the curve is pinned to both surfaces and to its analytic envelope
	// 0 <= x <= R (from x^2 + y^2 = 2*(R/2)*x = R*x with R = 10).
	viviani := SSI_Cylinder{{5, 0, 0}, {0, 0, 1}, 5}
	vseed := [3]f64{5, 5, math.sqrt(f64(50))} // x^2+y^2 = 10x, z^2 = 100-10x
	vpts, _, vok := trace_sphere_cylinder_curve(sphere, viviani, vseed, 0.1, 4096, 1e-9, alloc)
	testing.expect(t, vok)
	testing.expectf(t, len(vpts) >= 32, "viviani: only %v samples", len(vpts))
	testing.expectf(t, ssiem_sphere_gap(sphere, vpts) <= 1e-6*sphere.radius,
		"viviani: sphere residual %v", ssiem_sphere_gap(sphere, vpts))
	testing.expectf(t, ssiem_cylinder_gap(viviani, vpts) <= 1e-6*5,
		"viviani: cylinder residual %v", ssiem_cylinder_gap(viviani, vpts))
	vlo, vhi := ssiem_span(vpts, 0)
	testing.expectf(t, vlo >= -1e-6*sphere.radius && vhi <= 10 + 1e-6*sphere.radius,
		"viviani: x span [%v, %v] outside [0, 10]", vlo, vhi)
	testing.expectf(t, vhi - vlo >= 4, "viviani: covered only %v of the x envelope", vhi - vlo)
	delete(vpts, alloc)
	testing.expect(t, len(tracker.allocation_map) == 0)
	testing.expect(t, len(tracker.bad_free_array) == 0)
}

@(test)
test_ssi_exact_no_leaks :: proc(t: ^testing.T) {
	// Route scratch through the test runner's tracking allocator as well.
	context.temp_allocator = context.allocator
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer ssi_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	// Sphere vs sphere: every classifier outcome, none of which may touch the heap.
	kind, circle, _ := intersect_sphere_sphere({{0, 0, 0}, 5}, {{6, 0, 0}, 5})
	testing.expect(t, kind == .Circle && abs(circle.radius - 4) < 1e-12)
	touch: [3]f64
	kind, _, touch = intersect_sphere_sphere({{0, 0, 0}, 2}, {{4, 0, 0}, 2})
	testing.expect(t, kind == .Point && ssi_length(touch - [3]f64{2, 0, 0}) < 1e-12)
	kind, _, _ = intersect_sphere_sphere({{0, 0, 0}, 5}, {{1, 0, 0}, 1})
	testing.expect(t, kind == .None)
	kind, _, _ = intersect_sphere_sphere({{1, 2, 3}, 4}, {{1, 2, 3}, 4})
	testing.expect(t, kind == .Coincident)
	// Plane vs cone: circle, ellipse, parabola, hyperbola and the apex pair.
	cone := SSI_Cone{{0, 0, 0}, {0, 0, 1}, math.PI/6}
	disk := intersect_plane_cone({{0, 0, 4}, {0, 0, 1}}, cone)
	ell := intersect_plane_cone({{0, 0, 4}, {-0.5, 0, 1}}, cone)
	par := intersect_plane_cone({{0, 0, 3}, {0.8660254037844386, 0, 0.5}}, cone)
	hyp := intersect_plane_cone({{0, 0, 3}, {1, 0, 0.2}}, cone)
	two := intersect_plane_cone({{0, 0, 0}, {1, 0, 0}}, cone)
	testing.expect(t, disk.kind == .Circle && ell.kind == .Ellipse)
	testing.expect(t, par.kind == .Parabola && hyp.kind == .Hyperbola)
	testing.expect(t, two.kind == .Two_Lines)
	// The closed-form conics are exactly on the cone and on their section planes.
	for i in 0..<12 {
		angle := 2*math.PI*f64(i)/12
		cp := ssi_test_circle_point(disk.circle, angle)
		ep := ssi_test_ellipse_point(ell.ellipse, angle)
		testing.expect(t, abs(ssi_test_cone_residual(cone, cp)) < 1e-9)
		testing.expect(t, abs(ssi_test_cone_residual(cone, ep)) < 1e-9)
		testing.expect(t, abs(ssi_dot(ep - [3]f64{0, 0, 4}, [3]f64{-0.5, 0, 1})) < 1e-9)
	}
	testing.expect(t, len(tracker.allocation_map) == 0)
	// Marching: the returned trace slice is the caller's only allocation, and it
	// must disappear with the tracking allocator (no leak, no bad free).
	live := len(tracker.allocation_map)
	a := SSI_Cylinder{{0, 0, 0}, {0, 0, 1}, 10}
	b := SSI_Cylinder{{0, 0, 0}, {0, 1, 0}, 10}
	pts, closed, ok := trace_cylinder_cylinder_curve(a, b, {0, 10, 10}, 0.5, 1024, 1e-9, alloc)
	testing.expect(t, ok && closed && len(pts) > 100)
	testing.expect(t, len(tracker.allocation_map) > live)
	delete(pts, alloc)
	testing.expect(t, len(tracker.allocation_map) == live)
	sphere := SSI_Sphere{{0, 0, 0}, 5}
	ring := SSI_Cylinder{{0, 0, 0}, {0, 0, 1}, 3}
	pts2, closed2, ok2 := trace_sphere_cylinder_curve(sphere, ring, {0, 3, 4}, 0.5, 1024, 1e-9, alloc)
	testing.expect(t, ok2 && closed2 && len(pts2) > 16)
	testing.expect(t, len(tracker.allocation_map) > live)
	delete(pts2, alloc)
	testing.expect(t, len(tracker.allocation_map) == live)
	// Rejections happen before the first allocation, including a NaN seed.
	negative := -1.0
	nan := math.sqrt(negative) // runtime NaN seed: rejected before any allocation
	_, _, bad_seed := trace_cylinder_cylinder_curve(a, b, {nan, 10, 10}, 0.5, 64, 1e-9, alloc)
	_, _, bad_step := trace_cylinder_cylinder_curve(a, b, {0, 10, 10}, 0, 64, 1e-9, alloc)
	_, _, bad_radius := trace_sphere_cylinder_curve(
		sphere,
		SSI_Cylinder{{0, 0, 0}, {0, 0, 1}, 0},
		{0, 0, 4},
		0.5,
		64,
		1e-9,
		alloc,
	)
	_, _, bad_steps := trace_sphere_cylinder_curve(sphere, ring, {0, 3, 4}, 0.5, 2, 1e-9, alloc)
	testing.expect(t, !bad_seed && !bad_step && !bad_radius && !bad_steps)
	testing.expect(t, len(tracker.allocation_map) == live)
	testing.expect(t, len(tracker.bad_free_array) == 0)
}
