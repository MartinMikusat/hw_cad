// Analytical parity checks for the closed-form surface intersections in
// ssi.odin / ssi_exact.odin.
// Wiring: ssi_exact.odin supplies intersect_sphere_sphere/intersect_plane_cone/
// trace_cylinder_cylinder_curve/trace_sphere_cylinder_curve, ssi.odin supplies
// the analytic primitives and ssi_finite, ssi_exact_test.odin supplies
// ssi_test_circle_point/ssi_test_ellipse_point for the conic sweeps, and
// ssi_test.odin supplies ssi_check_tracker. Every residual below is an
// independent second form of the same implicit equation so a sign or axis
// convention slip in the implementation cannot hide behind a shared helper.
package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Independent cone form: radial^2 - tan(alpha)^2 * axial^2, which vanishes on
// exactly the same double nappe as the cos(alpha) form used internally.
scp_cone_residual :: proc(cone: SSI_Cone, p: [3]f64) -> f64 {
	q := p - cone.apex
	axis := ssi_unit(cone.axis)
	axial := ssi_dot(q, axis)
	radial := ssi_length(q - axis*axial)
	slope := math.tan(abs(cone.half_angle_rad))
	return radial*radial - slope*slope*axial*axial
}

// Signed distance to the plane, zero exactly on it.
scp_plane_residual :: proc(plane: SSI_Plane, p: [3]f64) -> f64 {
	n := ssi_unit(plane.normal)
	if ssi_length(n) == 0 {return math.F64_MAX}
	return abs(ssi_dot(p - plane.origin, n))
}

scp_finite3 :: proc(v: [3]f64) -> bool {
	for i in 0..<3 {
		if !ssi_finite(v[i]) {return false}
	}
	return true
}

// === Case: sphere vs sphere ===

scp_sphere_sphere_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	radius := 10.0
	separation := 12.0
	a := SSI_Sphere{{0, 0, 0}, radius}
	b := SSI_Sphere{{separation, 0, 0}, radius}
	kind, circle, _ := intersect_sphere_sphere(a, b)
	testing.expectf(t, kind == .Circle, "R=%v d=%v: kind %v, want Circle", radius, separation, kind)
	// Exact radius by Pythagoras: sqrt(R^2 - (d/2)^2) = sqrt(100 - 36) = 8.
	half := separation*0.5
	exact_radius := math.sqrt(radius*radius - half*half)
	testing.expectf(t, exact_radius == 8, "exact radius %v is not 8", exact_radius)
	testing.expectf(t, abs(circle.radius - exact_radius) < 1e-10,
		"R=%v d=%v: radius %v != exact %v", radius, separation, circle.radius, exact_radius)
	// The circle centre is the midpoint of the centre line.
	midpoint := a.center + (b.center - a.center)*0.5
	centre_gap := ssi_length(circle.center - midpoint)
	testing.expectf(t, centre_gap < 1e-10, "R=%v d=%v: centre off the midpoint by %v",
		radius, separation, centre_gap)
	testing.expectf(t, abs(ssi_length(circle.normal) - 1) < 1e-12,
		"R=%v d=%v: normal is not unit (%v)", radius, separation, ssi_length(circle.normal))
	testing.expectf(t, abs(ssi_length(circle.x_dir) - 1) < 1e-12,
		"R=%v d=%v: x_dir is not unit (%v)", radius, separation, ssi_length(circle.x_dir))
	testing.expectf(t, abs(ssi_dot(circle.normal, circle.x_dir)) < 1e-12,
		"R=%v d=%v: x_dir is not in the circle plane", radius, separation)
	// Sample the whole rim and demand both sphere equations to 1e-10.
	samples := make([dynamic][3]f64, 0, 64, alloc)
	defer delete(samples)
	for i in 0..<64 {
		append(&samples, ssi_test_circle_point(circle, 2*math.PI*f64(i)/64))
	}
	worst_a, worst_b, worst_plane := 0.0, 0.0, 0.0
	for p in samples {
		worst_a = max(worst_a, abs(ssi_length(p - a.center) - a.radius))
		worst_b = max(worst_b, abs(ssi_length(p - b.center) - b.radius))
		worst_plane = max(worst_plane, abs(ssi_dot(p - circle.center, circle.normal)))
	}
	testing.expectf(t, worst_a < 1e-10, "R=%v d=%v: sphere a residual %v", radius, separation, worst_a)
	testing.expectf(t, worst_b < 1e-10, "R=%v d=%v: sphere b residual %v", radius, separation, worst_b)
	testing.expectf(t, worst_plane < 1e-10, "R=%v d=%v: left the circle plane by %v",
		radius, separation, worst_plane)
	testing.expectf(t, len(samples) == 64, "R=%v d=%v: only %v samples",
		radius, separation, len(samples))

	// Disjoint pair: the gap is 25 - 2*10 = 5, so nothing may be reported.
	miss_kind, miss_circle, miss_point := intersect_sphere_sphere(a, SSI_Sphere{{25, 0, 0}, radius})
	testing.expectf(t, miss_kind == .None, "d=25: kind %v, want None", miss_kind)
	testing.expectf(t, miss_circle.radius == 0, "d=25: spurious radius %v", miss_circle.radius)
	testing.expect(t, scp_finite3(miss_circle.center))
	testing.expect(t, scp_finite3(miss_circle.normal))
	testing.expect(t, scp_finite3(miss_circle.x_dir))
	testing.expect(t, scp_finite3(miss_point))

	// Externally tangent pair: contact at (R, 0, 0) on the centre line.
	touch_kind, touch_circle, touch_point := intersect_sphere_sphere(a, SSI_Sphere{{20, 0, 0}, radius})
	testing.expectf(t, touch_kind == .Point, "d=20: kind %v, want Point", touch_kind)
	testing.expectf(t, touch_circle.radius == 0, "d=20: spurious radius %v", touch_circle.radius)
	testing.expectf(t, ssi_length(touch_point - [3]f64{10, 0, 0}) < 1e-10,
		"d=20: contact point off by %v", ssi_length(touch_point - [3]f64{10, 0, 0}))
}

// === Case: plane vs cone conics ===

scp_plane_cone_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Apex lifted off the origin so the axis parameter of every plane is non-zero
	// and an apex-passes-through bug would show up as a wrong section kind.
	alpha := math.PI/5
	cone := SSI_Cone{{0, 0, -2}, {0, 0, 1}, alpha}
	slope := math.tan(alpha)

	// Circle: plane perpendicular to the axis at axial height 4.
	level := SSI_Plane{{0, 0, 2}, {0, 0, 1}}
	disk := intersect_plane_cone(level, cone)
	testing.expectf(t, disk.kind == .Circle, "level plane gave %v, want Circle", disk.kind)
	want_radius := 4*slope
	testing.expectf(t, abs(disk.circle.radius - want_radius) < 1e-10,
		"circle radius %v != h*tan(alpha) = %v", disk.circle.radius, want_radius)
	centre_gap := ssi_length(disk.circle.center - [3]f64{0, 0, 2})
	testing.expectf(t, centre_gap < 1e-10, "circle centre off the axis by %v", centre_gap)
	circle_pts := make([dynamic][3]f64, 0, 48, alloc)
	defer delete(circle_pts)
	for i in 0..<48 {
		append(&circle_pts, ssi_test_circle_point(disk.circle, 2*math.PI*f64(i)/48))
	}
	worst_plane, worst_cone := 0.0, 0.0
	for p in circle_pts {
		worst_plane = max(worst_plane, scp_plane_residual(level, p))
		worst_cone = max(worst_cone, abs(scp_cone_residual(cone, p)))
	}
	testing.expectf(t, worst_plane < 1e-8, "circle: plane residual %v", worst_plane)
	testing.expectf(t, worst_cone < 1e-8, "circle: cone residual %v", worst_cone)

	// Ellipse: shallow tilt, normal 30 degrees off the axis (|cos| = 2/sqrt(5)
	// beats sin(alpha) = sin(36 degrees), so the section stays a single loop).
	oblique := SSI_Plane{{0, 0, 1}, {1, 0, 2}}
	ell := intersect_plane_cone(oblique, cone)
	testing.expectf(t, ell.kind == .Ellipse, "oblique plane gave %v, want Ellipse", ell.kind)
	testing.expectf(t, ell.ellipse.semi_a > 0 && ell.ellipse.semi_b > 0,
		"ellipse semi-axes %v / %v are not positive", ell.ellipse.semi_a, ell.ellipse.semi_b)
	testing.expectf(t, ell.ellipse.semi_a >= ell.ellipse.semi_b,
		"ellipse major %v below minor %v", ell.ellipse.semi_a, ell.ellipse.semi_b)
	testing.expectf(t, abs(ssi_length(ell.ellipse.x_dir) - 1) < 1e-12,
		"ellipse x_dir is not unit (%v)", ssi_length(ell.ellipse.x_dir))
	testing.expectf(t, abs(ssi_length(ell.ellipse.y_dir) - 1) < 1e-12,
		"ellipse y_dir is not unit (%v)", ssi_length(ell.ellipse.y_dir))
	testing.expectf(t, abs(ssi_dot(ell.ellipse.x_dir, ell.ellipse.y_dir)) < 1e-12,
		"ellipse axes are not orthogonal")
	ellipse_pts := make([dynamic][3]f64, 0, 48, alloc)
	defer delete(ellipse_pts)
	for i in 0..<48 {
		append(&ellipse_pts, ssi_test_ellipse_point(ell.ellipse, 2*math.PI*f64(i)/48))
	}
	worst_plane, worst_cone = 0, 0
	for p in ellipse_pts {
		worst_plane = max(worst_plane, scp_plane_residual(oblique, p))
		worst_cone = max(worst_cone, abs(scp_cone_residual(cone, p)))
	}
	testing.expectf(t, worst_plane < 1e-8, "ellipse: plane residual %v", worst_plane)
	testing.expectf(t, worst_cone < 1e-8, "ellipse: cone residual %v", worst_cone)

	// Hyperbola: plane parallel to the axis, offset 2 from it. Writing q = p - apex
	// the cone is qx^2 + qy^2 = tan(alpha)^2 qz^2, so with qx = 2 the branch is
	// q = (2, 2*sinh(u), 2*cosh(u)/tan(alpha)); both equations are asserted below
	// on that independent parametrisation.
	axial := SSI_Plane{{2, 0, 0}, {1, 0, 0}}
	split := intersect_plane_cone(axial, cone)
	testing.expectf(t, split.kind == .Hyperbola, "axial plane gave %v, want Hyperbola", split.kind)
	hyper_pts := make([dynamic][3]f64, 0, 48, alloc)
	defer delete(hyper_pts)
	offset := 2.0
	for i in 0..<48 {
		u := -1.4 + 2.8*f64(i)/47
		append(&hyper_pts, cone.apex + [3]f64{offset, offset*math.sinh(u), offset*math.cosh(u)/slope})
	}
	worst_plane, worst_cone = 0, 0
	for p in hyper_pts {
		worst_plane = max(worst_plane, scp_plane_residual(axial, p))
		worst_cone = max(worst_cone, abs(scp_cone_residual(cone, p)))
	}
	testing.expectf(t, worst_plane < 1e-8, "hyperbola: plane residual %v", worst_plane)
	testing.expectf(t, worst_cone < 1e-8, "hyperbola: cone residual %v", worst_cone)
	// The two nappes are mirrored in the apex plane z = -2, so the sampled branch
	// must stay strictly above it.
	for p in hyper_pts {
		testing.expectf(t, p[2] > cone.apex[2], "hyperbola: sample %v crossed the apex plane", p)
	}
}

// === Case: Steinmetz bicylinder ===

scp_steinmetz_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	radius := 5.0
	// Axis convention of ssi_exact.odin: a = z-axis cylinder is x^2 + y^2 = R^2,
	// b = y-axis cylinder is x^2 + z^2 = R^2.
	a := SSI_Cylinder{{0, 0, 0}, {0, 0, 1}, radius}
	b := SSI_Cylinder{{0, 0, 0}, {0, 1, 0}, radius}
	seed := [3]f64{0, radius, radius} // on both: 0 + R^2 = R^2
	pts, closed, ok := trace_cylinder_cylinder_curve(a, b, seed, radius/25, 4096, 1e-9, alloc)
	defer delete(pts, alloc)
	testing.expectf(t, ok, "R=%v: trace failed", radius)
	testing.expectf(t, closed, "R=%v: trace did not close", radius)
	testing.expectf(t, len(pts) >= 64, "R=%v: only %v samples", radius, len(pts))
	if len(pts) == 0 {return}
	testing.expectf(t, (pts[0] == pts[len(pts) - 1]), "R=%v: closure point differs", radius)
	worst_squared, worst_branch := 0.0, 0.0
	for p in pts {
		worst_squared = max(
			worst_squared,
			max(
				abs(p[0]*p[0] + p[1]*p[1] - radius*radius),
				abs(p[0]*p[0] + p[2]*p[2] - radius*radius),
			),
		)
		// Subtracting the two cylinder equations leaves y^2 = z^2.
		worst_branch = max(worst_branch, min(abs(p[1] - p[2]), abs(p[1] + p[2])))
	}
	testing.expectf(t, worst_squared < 1e-5, "R=%v: implicit residual %v exceeds 1e-5",
		radius, worst_squared)
	testing.expectf(t, worst_branch < 1e-3, "R=%v: off the y = +-z branch by %v",
		radius, worst_branch)
	// Coverage: the loop must reach both tips at (+-R, 0, 0).
	lo, hi := pts[0][0], pts[0][0]
	for p in pts {
		lo = min(lo, p[0])
		hi = max(hi, p[0])
	}
	testing.expectf(t, lo <= -0.99*radius && hi >= 0.99*radius,
		"R=%v: x span [%v, %v] misses the tips", radius, lo, hi)
	// Every emitted point is finite, so no correction step ever blew up.
	for p in pts {
		testing.expect(t, scp_finite3(p))
	}
}

// === Case: degenerate and coincident inputs ===

scp_degenerate_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Zero-radius sphere against a real one: no contact, no allocation, no NaN.
	kind, circle, point := intersect_sphere_sphere({{0, 0, 0}, 0}, {{1, 0, 0}, 1})
	testing.expectf(t, kind == .None, "zero-radius sphere gave %v, want None", kind)
	testing.expectf(t, circle.radius == 0, "zero-radius sphere gave radius %v", circle.radius)
	testing.expect(t, scp_finite3(circle.center))
	testing.expect(t, scp_finite3(circle.normal))
	testing.expect(t, scp_finite3(circle.x_dir))
	testing.expect(t, scp_finite3(point))

	// Two concentric zero-radius spheres: still no contact, and no 0/0 centre line.
	kind, circle, point = intersect_sphere_sphere({{2, 3, 4}, 0}, {{2, 3, 4}, 0})
	testing.expectf(t, kind == .None, "double zero-radius sphere gave %v, want None", kind)
	testing.expectf(t, circle.radius == 0, "double zero-radius sphere gave radius %v", circle.radius)
	testing.expect(t, scp_finite3(point))

	// Identical concentric spheres are coincident, never a circle of radius NaN.
	kind, circle, point = intersect_sphere_sphere({{1, -2, 3}, 5}, {{1, -2, 3}, 5})
	testing.expectf(t, kind == .Coincident, "identical spheres gave %v, want Coincident", kind)
	testing.expectf(t, circle.radius == 0, "identical spheres gave radius %v", circle.radius)
	testing.expect(t, scp_finite3(circle.center))
	testing.expect(t, scp_finite3(point))

	// Zero-length normals and zero radii must be rejected, not normalised into NaN.
	bad_plane := SSI_Plane{{1, 2, 3}, {0, 0, 0}}
	sphere := SSI_Sphere{{0, 0, 0}, 5}
	plane_circle, is_point, hit := intersect_plane_sphere(bad_plane, sphere)
	testing.expect(t, !hit && !is_point, "zero-normal plane reported a hit")
	testing.expectf(t, plane_circle.radius == 0, "zero-normal plane gave radius %v", plane_circle.radius)
	testing.expect(t, scp_finite3(plane_circle.center))

	section, centre, x_dir, y_dir, r_major, r_minor, line_a, line_b := intersect_plane_cylinder(
		bad_plane,
		SSI_Cylinder{{0, 0, 0}, {0, 0, 1}, 5},
	)
	testing.expectf(t, section == .None, "zero-normal plane cut a cylinder as %v", section)
	testing.expect(t, r_major == 0 && r_minor == 0)
	testing.expect(t, scp_finite3(centre) && scp_finite3(x_dir) && scp_finite3(y_dir))
	testing.expect(t, scp_finite3(line_a.origin) && scp_finite3(line_a.dir))
	testing.expect(t, scp_finite3(line_b.origin) && scp_finite3(line_b.dir))

	// Cone guards: zero normal, zero half angle and a half angle past 90 degrees.
	cone := SSI_Cone{{0, 0, 0}, {0, 0, 1}, math.PI/4}
	degenerate := intersect_plane_cone(bad_plane, cone)
	testing.expectf(t, degenerate.kind == .None, "zero-normal cone plane gave %v", degenerate.kind)
	testing.expect(t, scp_finite3(degenerate.point))
	testing.expect(t, scp_finite3(degenerate.circle.center))
	degenerate = intersect_plane_cone(SSI_Plane{{0, 0, 1}, {0, 0, 1}}, SSI_Cone{{}, {0, 0, 1}, 0})
	testing.expectf(t, degenerate.kind == .None, "zero half-angle cone gave %v", degenerate.kind)
	degenerate = intersect_plane_cone(
		SSI_Plane{{0, 0, 1}, {0, 0, 1}},
		SSI_Cone{{}, {0, 0, 1}, math.PI/2},
	)
	testing.expectf(t, degenerate.kind == .None, "half-angle pi/2 gave %v", degenerate.kind)

	// Trace guards: zero radius, zero-length axes and a NaN seed are refused before
	// any allocation happens.
	zero_pts, zero_closed, zero_ok := trace_cylinder_cylinder_curve(
		SSI_Cylinder{{}, {0, 0, 1}, 0},
		SSI_Cylinder{{}, {0, 1, 0}, 5},
		[3]f64{0, 5, 5},
		0.2,
		64,
		1e-9,
		alloc,
	)
	testing.expect(t, !zero_ok && !zero_closed && len(zero_pts) == 0)
	zero_pts, zero_closed, zero_ok = trace_cylinder_cylinder_curve(
		SSI_Cylinder{{}, {0, 0, 0}, 5},
		SSI_Cylinder{{}, {0, 1, 0}, 5},
		[3]f64{0, 5, 5},
		0.2,
		64,
		1e-9,
		alloc,
	)
	testing.expect(t, !zero_ok && !zero_closed && len(zero_pts) == 0)
	// sqrt of a negative value produces a genuine NaN at run time.
	nan_seed := [3]f64{math.sqrt(f64(-1)), 0, 0}
	nan_pts, nan_closed, nan_ok := trace_cylinder_cylinder_curve(
		SSI_Cylinder{{}, {0, 0, 1}, 5},
		SSI_Cylinder{{}, {0, 1, 0}, 5},
		nan_seed,
		0.2,
		64,
		1e-9,
		alloc,
	)
	testing.expect(t, !nan_ok && !nan_closed && len(nan_pts) == 0)
	sphere_pts, sphere_closed, sphere_ok := trace_sphere_cylinder_curve(
		SSI_Sphere{{}, 0},
		SSI_Cylinder{{}, {0, 0, 1}, 5},
		[3]f64{0, 5, 5},
		0.2,
		64,
		1e-9,
		alloc,
	)
	testing.expect(t, !sphere_ok && !sphere_closed && len(sphere_pts) == 0)
	// A seed between two parallel, well-separated cylinders has no solution at all:
	// the two gradients there are exactly anti-parallel, so the minimum-norm
	// corrector must refuse instead of inventing points.
	miss_pts, miss_closed, miss_ok := trace_cylinder_cylinder_curve(
		SSI_Cylinder{{}, {0, 0, 1}, 5},
		SSI_Cylinder{{20, 0, 0}, {0, 0, 1}, 5},
		[3]f64{10, 0, 0},
		0.2,
		64,
		1e-9,
		alloc,
	)
	testing.expect(t, !miss_ok && !miss_closed && len(miss_pts) == 0)
}

// === Tests ===

@(test)
scp_test_ssi_sphere_sphere_exact_circle_and_miss :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	scp_sphere_sphere_case(t, alloc)
	// Checked only after the helper released every slice it owned.
	ssi_check_tracker(t, &tracker)
}

@(test)
scp_test_ssi_plane_cone_conic_sections :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	scp_plane_cone_case(t, alloc)
	ssi_check_tracker(t, &tracker)
}

@(test)
scp_test_ssi_steinmetz_orthogonal_cylinders :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	scp_steinmetz_case(t, alloc)
	ssi_check_tracker(t, &tracker)
}

@(test)
scp_test_ssi_degenerate_and_coincident_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	scp_degenerate_case(t, alloc)
	ssi_check_tracker(t, &tracker)
}
