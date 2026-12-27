package step_brep

import "core:math"
import "core:mem"
import "core:testing"
import p21 "hwcad:step_p21"

// Role: Analytic STEP surface/curve extraction parity + exactness tests
// (src/step_brep/analytic.odin, curves.odin, extract.odin unit scales).
// Wiring: Every test parses a synthetic ISO 10303-21 fixture under a
// `mem.Tracking_Allocator`, asserts exact implicit equations to < 1e-10, and checks the
// tracking allocator in the OUTER `@(test)` after the helper that owns all `defer`s has
// returned, so the leak assertion observes the final allocation state.

// ---------------------------------------------------------------------------
// Shared small vector helpers (prefixed to stay collision-free in package step_brep)
// ---------------------------------------------------------------------------

aep_len3 :: proc(v: [3]f64) -> f64 {
	return math.sqrt(vec3_dot(v, v))
}

// Local (x_dir, y_dir, z_dir) coordinates of a world point relative to an analytic frame.
aep_local :: proc(fr: Axis2_Placement_3D, p: [3]f64) -> [3]f64 {
	aep_d := [3]f64{p[0] - fr.origin[0], p[1] - fr.origin[1], p[2] - fr.origin[2]}
	return {vec3_dot(aep_d, fr.x_dir), vec3_dot(aep_d, fr.y_dir), vec3_dot(aep_d, fr.z_dir)}
}

// Linear (origin-free) frame -> world transform for a local direction/vector.
aep_lin :: proc(fr: Axis2_Placement_3D, v: [3]f64) -> [3]f64 {
	return {
		v[0] * fr.x_dir[0] + v[1] * fr.y_dir[0] + v[2] * fr.z_dir[0],
		v[0] * fr.x_dir[1] + v[1] * fr.y_dir[1] + v[2] * fr.z_dir[1],
		v[0] * fr.x_dir[2] + v[1] * fr.y_dir[2] + v[2] * fr.z_dir[2],
	}
}

aep_check_orthonormal :: proc(t: ^testing.T, fr: Axis2_Placement_3D, label: string) {
	testing.expectf(t, math.abs(aep_len3(fr.x_dir) - 1.0) < 1e-12, "%s: x_dir must be unit length", label)
	testing.expectf(t, math.abs(aep_len3(fr.y_dir) - 1.0) < 1e-12, "%s: y_dir must be unit length", label)
	testing.expectf(t, math.abs(aep_len3(fr.z_dir) - 1.0) < 1e-12, "%s: z_dir must be unit length", label)
	testing.expectf(t, math.abs(vec3_dot(fr.x_dir, fr.y_dir)) < 1e-12, "%s: x_dir must be orthogonal to y_dir", label)
	testing.expectf(t, math.abs(vec3_dot(fr.x_dir, fr.z_dir)) < 1e-12, "%s: x_dir must be orthogonal to z_dir", label)
	testing.expectf(t, math.abs(vec3_dot(fr.y_dir, fr.z_dir)) < 1e-12, "%s: y_dir must be orthogonal to z_dir", label)
}

// ---------------------------------------------------------------------------
// Tracking-allocator plumbing (init/assign in the @(test), verify after helpers return)
// ---------------------------------------------------------------------------

aep_check_tracking :: proc(t: ^testing.T, ta: ^mem.Tracking_Allocator, label: string) {
	if len(ta.allocation_map) > 0 {
		aep_total: int
		for _, aep_entry in ta.allocation_map {
			aep_total += aep_entry.size
		}
		testing.expectf(
			t,
			false,
			"%s: %v live allocation(s), %v byte(s) leaked after the fixture scope closed",
			label,
			len(ta.allocation_map),
			aep_total,
		)
	}
	testing.expectf(t, len(ta.bad_free_array) == 0, "%s: %v mismatched free(s)", label, len(ta.bad_free_array))
}

// ---------------------------------------------------------------------------
// Surface exactness checks: one proc per analytic kind
// ---------------------------------------------------------------------------

aep_expect_plane :: proc(t: ^testing.T, s: ^Analytic_Surface, u, v: f64) {
	aep_pos, aep_nrm := analytic_surface_eval(s, u, v)
	aep_loc := aep_local(s.frame, aep_pos)
	testing.expect(t, math.abs(aep_loc[2]) < 1e-10, "plane must satisfy dot(p-origin, z_dir) == 0")
	testing.expect(t, math.abs(aep_loc[0] - u) < 1e-10, "plane must satisfy dot(p-origin, x_dir) == u")
	testing.expect(t, math.abs(aep_loc[1] - v) < 1e-10, "plane must satisfy dot(p-origin, y_dir) == v")
	testing.expect(t, math.abs(vec3_dot(aep_nrm, s.frame.z_dir) - 1.0) < 1e-12, "plane normal must be +z_dir")
	testing.expect(t, math.abs(analytic_surface_signed_distance(s, aep_pos)) < 1e-10, "plane signed distance must vanish on the plane")
}

aep_expect_cylinder :: proc(t: ^testing.T, s: ^Analytic_Surface, u, v: f64) {
	aep_pos, aep_nrm := analytic_surface_eval(s, u, v)
	aep_loc := aep_local(s.frame, aep_pos)
	aep_rho := math.sqrt(aep_loc[0] * aep_loc[0] + aep_loc[1] * aep_loc[1])
	testing.expect(t, math.abs(aep_rho - s.radius) < 1e-10, "cylinder must satisfy sqrt(lx^2+ly^2) == radius")
	testing.expect(t, math.abs(aep_loc[2] - v) < 1e-10, "cylinder axial coordinate must equal v")
	testing.expect(t, math.abs(aep_loc[0] - s.radius * math.cos(u)) < 1e-10, "cylinder must satisfy lx == radius*cos(u)")
	testing.expect(t, math.abs(aep_loc[1] - s.radius * math.sin(u)) < 1e-10, "cylinder must satisfy ly == radius*sin(u)")
	aep_radial := aep_lin(s.frame, {aep_loc[0] / aep_rho, aep_loc[1] / aep_rho, 0})
	testing.expect(t, math.abs(vec3_dot(aep_nrm, aep_radial) - 1.0) < 1e-10, "cylinder normal must be the outward radial direction")
	testing.expect(t, math.abs(analytic_surface_signed_distance(s, aep_pos)) < 1e-10, "cylinder signed distance must vanish on the surface")
}

aep_expect_cone :: proc(t: ^testing.T, s: ^Analytic_Surface, u, v: f64) {
	aep_pos, aep_nrm := analytic_surface_eval(s, u, v)
	aep_loc := aep_local(s.frame, aep_pos)
	aep_sa := math.sin(s.semi_angle)
	aep_ca := math.cos(s.semi_angle)
	aep_r := s.radius + v * aep_sa
	aep_rho := math.sqrt(aep_loc[0] * aep_loc[0] + aep_loc[1] * aep_loc[1])
	testing.expect(t, math.abs(aep_rho - aep_r) < 1e-10, "cone must satisfy rho == base_radius + v*sin(semi_angle)")
	testing.expect(t, math.abs(aep_loc[2] - v * aep_ca) < 1e-10, "cone must satisfy lz == v*cos(semi_angle)")
	testing.expect(t, math.abs(aep_loc[0] - aep_r * math.cos(u)) < 1e-10, "cone must satisfy lx == r*cos(u)")
	testing.expect(t, math.abs(aep_loc[1] - aep_r * math.sin(u)) < 1e-10, "cone must satisfy ly == r*sin(u)")
	aep_want := aep_lin(s.frame, {aep_ca * math.cos(u), aep_ca * math.sin(u), -aep_sa})
	testing.expect(t, math.abs(vec3_dot(aep_nrm, aep_want) - 1.0) < 1e-10, "cone normal must be (ca*cu, ca*su, -sa) in frame space")
	testing.expect(t, math.abs(analytic_surface_signed_distance(s, aep_pos)) < 1e-10, "cone signed distance must vanish on the nappe")
}

aep_expect_sphere :: proc(t: ^testing.T, s: ^Analytic_Surface, u, v: f64) {
	aep_pos, aep_nrm := analytic_surface_eval(s, u, v)
	aep_loc := aep_local(s.frame, aep_pos)
	aep_d := aep_len3(aep_loc)
	testing.expect(t, math.abs(aep_d - s.radius) < 1e-10, "sphere must satisfy |p-origin| == radius")
	aep_rho := math.sqrt(aep_loc[0] * aep_loc[0] + aep_loc[1] * aep_loc[1])
	testing.expect(t, math.abs(aep_rho - s.radius * math.abs(math.cos(v))) < 1e-10, "sphere must satisfy rho == radius*|cos(v)|")
	testing.expect(t, math.abs(aep_loc[2] - s.radius * math.sin(v)) < 1e-10, "sphere must satisfy lz == radius*sin(v)")
	testing.expect(t, math.abs(vec3_dot(aep_nrm, aep_lin(s.frame, {aep_loc[0] / aep_d, aep_loc[1] / aep_d, aep_loc[2] / aep_d})) - 1.0) < 1e-10, "sphere normal must be the outward radial direction")
	testing.expect(t, math.abs(analytic_surface_signed_distance(s, aep_pos)) < 1e-10, "sphere signed distance must vanish on the sphere")
}

aep_expect_torus :: proc(t: ^testing.T, s: ^Analytic_Surface, u, v: f64) {
	aep_pos, aep_nrm := analytic_surface_eval(s, u, v)
	aep_loc := aep_local(s.frame, aep_pos)
	aep_rho := math.sqrt(aep_loc[0] * aep_loc[0] + aep_loc[1] * aep_loc[1])
	aep_cv := math.cos(v)
	aep_sv := math.sin(v)
	testing.expect(t, math.abs(aep_rho - (s.radius + s.radius_minor * aep_cv)) < 1e-10, "torus must satisfy rho == R + r*cos(v)")
	testing.expect(t, math.abs(aep_loc[2] - s.radius_minor * aep_sv) < 1e-10, "torus must satisfy lz == r*sin(v)")
	aep_q := aep_rho - s.radius
	testing.expect(t, math.abs(aep_q * aep_q + aep_loc[2] * aep_loc[2] - s.radius_minor * s.radius_minor) < 1e-10, "torus must satisfy the implicit (rho-R)^2 + z^2 == r^2 equation")
	aep_want := aep_lin(s.frame, {aep_cv * math.cos(u), aep_cv * math.sin(u), aep_sv})
	testing.expect(t, math.abs(vec3_dot(aep_nrm, aep_want) - 1.0) < 1e-10, "torus normal must point along the tube gradient")
	testing.expect(t, math.abs(analytic_surface_signed_distance(s, aep_pos)) < 1e-10, "torus signed distance must vanish on the surface")
}

aep_check_surface_samples :: proc(t: ^testing.T, s: ^Analytic_Surface) {
	aep_samples := [5][2]f64{{0.0, 0.0}, {0.35, -1.25}, {1.0, 0.5}, {2.5, 2.75}, {3.75, -2.0}}
	aep_check_orthonormal(t, s.frame, "analytic surface")
	for aep_uv in aep_samples {
		#partial switch s.kind {
		case .Plane:
			aep_expect_plane(t, s, aep_uv[0], aep_uv[1])
		case .Cylinder:
			aep_expect_cylinder(t, s, aep_uv[0], aep_uv[1])
		case .Cone:
			aep_expect_cone(t, s, aep_uv[0], aep_uv[1])
		case .Sphere:
			aep_expect_sphere(t, s, aep_uv[0], aep_uv[1])
		case .Torus:
			aep_expect_torus(t, s, aep_uv[0], aep_uv[1])
		}
	}
}

// Look up `id`, assert the resolved kind, and run the exactness sweep for that surface.
aep_expect_surface_by_id :: proc(t: ^testing.T, f: ^p21.File, id: u32, kind: Analytic_Surface_Kind) {
	aep_ent, aep_found := p21.file_find_entity(f, id)
	testing.expectf(t, aep_found, "analytic surface entity #%v must exist", id)
	if !aep_found {
		return
	}
	aep_s, aep_ok := extract_analytic_surface(f, aep_ent, 1.0)
	testing.expectf(t, aep_ok, "analytic surface #%v must extract", id)
	if !aep_ok {
		return
	}
	testing.expectf(t, aep_s.kind == kind, "analytic surface #%v resolved the wrong kind", id)
	aep_check_surface_samples(t, &aep_s)
}

// ---------------------------------------------------------------------------
// Curve exactness checks
// ---------------------------------------------------------------------------

aep_check_line_samples :: proc(t: ^testing.T, c: ^Analytic_Curve) {
	aep_ts := [5]f64{-3.0, -1.0, 0.0, 0.7, 2.5}
	for aep_t in aep_ts {
		aep_p := [3]f64{
			c.frame.origin[0] + aep_t * c.frame.z_dir[0],
			c.frame.origin[1] + aep_t * c.frame.z_dir[1],
			c.frame.origin[2] + aep_t * c.frame.z_dir[2],
		}
		aep_d := [3]f64{aep_p[0] - c.frame.origin[0], aep_p[1] - c.frame.origin[1], aep_p[2] - c.frame.origin[2]}
		// Collinearity: the perpendicular component of (p - origin) about the line direction is zero.
		aep_perp := vec3_cross(aep_d, c.frame.z_dir)
		testing.expectf(t, aep_len3(aep_perp) < 1e-10, "line sample t=%v must be collinear with the line direction", aep_t)
		testing.expectf(t, math.abs(vec3_dot(aep_d, c.frame.z_dir) - aep_t) < 1e-10, "line sample t=%v must satisfy dot(p-origin, dir) == t", aep_t)
		// Guard against a vacuous test: a point pushed off the line must NOT look collinear.
		aep_off := [3]f64{
			aep_p[0] + 1e-3 * c.frame.x_dir[0],
			aep_p[1] + 1e-3 * c.frame.x_dir[1],
			aep_p[2] + 1e-3 * c.frame.x_dir[2],
		}
		aep_off_d := [3]f64{aep_off[0] - c.frame.origin[0], aep_off[1] - c.frame.origin[1], aep_off[2] - c.frame.origin[2]}
		testing.expect(t, aep_len3(vec3_cross(aep_off_d, c.frame.z_dir)) > 1e-4, "an off-line point must not satisfy the collinearity test")
	}
}

aep_check_circle_samples :: proc(t: ^testing.T, c: ^Analytic_Curve) {
	aep_us := [5]f64{0.0, 0.5, 1.0, 2.0, 4.5}
	for aep_u in aep_us {
		aep_p := [3]f64{
			c.frame.origin[0] + c.r1 * math.cos(aep_u) * c.frame.x_dir[0] + c.r1 * math.sin(aep_u) * c.frame.y_dir[0],
			c.frame.origin[1] + c.r1 * math.cos(aep_u) * c.frame.x_dir[1] + c.r1 * math.sin(aep_u) * c.frame.y_dir[1],
			c.frame.origin[2] + c.r1 * math.cos(aep_u) * c.frame.x_dir[2] + c.r1 * math.sin(aep_u) * c.frame.y_dir[2],
		}
		aep_loc := aep_local(c.frame, aep_p)
		aep_rho := math.sqrt(aep_loc[0] * aep_loc[0] + aep_loc[1] * aep_loc[1])
		testing.expectf(t, math.abs(aep_rho - c.r1) < 1e-10, "circle sample u=%v must satisfy |p-origin| == r1", aep_u)
		testing.expectf(t, math.abs(aep_loc[2]) < 1e-10, "circle sample u=%v must lie in the placement plane", aep_u)
		testing.expectf(t, math.abs(aep_loc[0] - c.r1 * math.cos(aep_u)) < 1e-10, "circle sample u=%v must satisfy lx == r1*cos(u)", aep_u)
		testing.expectf(t, math.abs(aep_loc[1] - c.r1 * math.sin(aep_u)) < 1e-10, "circle sample u=%v must satisfy ly == r1*sin(u)", aep_u)
	}
}

aep_check_ellipse_samples :: proc(t: ^testing.T, c: ^Analytic_Curve) {
	aep_us := [5]f64{0.0, 0.5, 1.0, 2.0, 4.5}
	for aep_u in aep_us {
		aep_p := [3]f64{
			c.frame.origin[0] + c.r1 * math.cos(aep_u) * c.frame.x_dir[0] + c.r2 * math.sin(aep_u) * c.frame.y_dir[0],
			c.frame.origin[1] + c.r1 * math.cos(aep_u) * c.frame.x_dir[1] + c.r2 * math.sin(aep_u) * c.frame.y_dir[1],
			c.frame.origin[2] + c.r1 * math.cos(aep_u) * c.frame.x_dir[2] + c.r2 * math.sin(aep_u) * c.frame.y_dir[2],
		}
		aep_loc := aep_local(c.frame, aep_p)
		aep_implicit := (aep_loc[0] / c.r1) * (aep_loc[0] / c.r1) + (aep_loc[1] / c.r2) * (aep_loc[1] / c.r2) - 1.0
		testing.expectf(t, math.abs(aep_implicit) < 1e-10, "ellipse sample u=%v must satisfy (lx/r1)^2 + (ly/r2)^2 == 1", aep_u)
		testing.expectf(t, math.abs(aep_loc[2]) < 1e-10, "ellipse sample u=%v must lie in the placement plane", aep_u)
		testing.expectf(t, math.abs(aep_loc[0] - c.r1 * math.cos(aep_u)) < 1e-10, "ellipse sample u=%v must satisfy lx == r1*cos(u)", aep_u)
		testing.expectf(t, math.abs(aep_loc[1] - c.r2 * math.sin(aep_u)) < 1e-10, "ellipse sample u=%v must satisfy ly == r2*sin(u)", aep_u)
	}
}

// ---------------------------------------------------------------------------
// Bodies (all `defer`s live here, so the outer @(test) can check for leaks after return)
// ---------------------------------------------------------------------------

aep_run_surfaces :: proc(t: ^testing.T) {
	aep_src := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(2.,-3.,4.));
#2=DIRECTION('',(0.,0.,1.));
#3=DIRECTION('',(1.,0.,0.));
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);
#10=PLANE('',#4);
#20=CARTESIAN_POINT('',(1.,2.,3.));
#21=DIRECTION('',(0.,1.,0.));
#22=DIRECTION('',(0.,0.,1.));
#23=AXIS2_PLACEMENT_3D('',#20,#21,#22);
#11=CYLINDRICAL_SURFACE('',#23,5.0);
#30=CARTESIAN_POINT('',(-5.,2.5,0.));
#31=DIRECTION('',(1.,0.,0.));
#32=DIRECTION('',(0.,1.,0.));
#33=AXIS2_PLACEMENT_3D('',#30,#31,#32);
#14=CONICAL_SURFACE('',#33,4.0,0.25);
#40=CARTESIAN_POINT('',(7.,-8.,9.));
#41=DIRECTION('',(0.,0.,-1.));
#42=DIRECTION('',(0.,1.,0.));
#43=AXIS2_PLACEMENT_3D('',#40,#41,#42);
#12=SPHERICAL_SURFACE('',#43,8.0);
#50=CARTESIAN_POINT('',(0.,0.,0.));
#51=DIRECTION('',(0.,0.,1.));
#52=DIRECTION('',(1.,0.,0.));
#53=AXIS2_PLACEMENT_3D('',#50,#51,#52);
#13=TOROIDAL_SURFACE('',#53,12.0,3.0);
ENDSEC;
END-ISO-10303-21;
`
	aep_file: p21.File
	aep_err := p21.parse(transmute([]byte)aep_src, &aep_file)
	testing.expect_value(t, aep_err.message, "")
	if aep_err.message != "" {
		return
	}
	defer p21.file_destroy(&aep_file)

	aep_expect_surface_by_id(t, &aep_file, 10, .Plane)
	aep_expect_surface_by_id(t, &aep_file, 11, .Cylinder)
	aep_expect_surface_by_id(t, &aep_file, 14, .Cone)
	aep_expect_surface_by_id(t, &aep_file, 12, .Sphere)
	aep_expect_surface_by_id(t, &aep_file, 13, .Torus)

	// Length-scale conversion must apply to both the radii and the placement origin.
	if aep_cyl_ent, aep_cyl_found := p21.file_find_entity(&aep_file, 11); aep_cyl_found {
		aep_cyl, aep_cyl_ok := extract_analytic_surface(&aep_file, aep_cyl_ent, 2.0)
		testing.expect(t, aep_cyl_ok, "cylinder must extract under a 2.0 mm/unit length scale")
		if aep_cyl_ok {
			testing.expect(t, math.abs(aep_cyl.radius - 10.0) < 1e-10, "cylinder radius must scale linearly with the length scale")
			testing.expect(t, math.abs(aep_cyl.frame.origin[0] - 2.0) < 1e-10, "scaled cylinder origin.x must be 2.0 mm")
			testing.expect(t, math.abs(aep_cyl.frame.origin[1] - 4.0) < 1e-10, "scaled cylinder origin.y must be 4.0 mm")
			testing.expect(t, math.abs(aep_cyl.frame.origin[2] - 6.0) < 1e-10, "scaled cylinder origin.z must be 6.0 mm")
			aep_expect_cylinder(t, &aep_cyl, 0.9, 1.75)
		}
	}

	// Angle-scale conversion must convert the cone half-angle (degrees -> radians) only.
	if aep_cone_ent, aep_cone_found := p21.file_find_entity(&aep_file, 14); aep_cone_found {
		aep_cone, aep_cone_ok := extract_analytic_surface(&aep_file, aep_cone_ent, 1.0, math.PI / 180.0)
		testing.expect(t, aep_cone_ok, "cone must extract under a degree angle scale")
		if aep_cone_ok {
			testing.expect(t, math.abs(aep_cone.semi_angle - 0.25 * math.PI / 180.0) < 1e-15, "cone semi-angle must convert from degrees to radians")
			testing.expect(t, math.abs(aep_cone.radius - 4.0) < 1e-12, "the angle scale must not touch the cone base radius")
		}
	}
}

aep_run_curves :: proc(t: ^testing.T) {
	aep_src := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(1.,2.,3.));
#2=DIRECTION('',(1.,2.,-2.));
#3=VECTOR('',#2,5.0);
#4=LINE('',#1,#3);
#10=CARTESIAN_POINT('',(-2.,0.5,4.));
#11=DIRECTION('',(0.,0.,1.));
#12=DIRECTION('',(1.,0.,0.));
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);
#20=CIRCLE('',#13,7.5);
#21=ELLIPSE('',#13,9.5,4.5);
#30=CARTESIAN_POINT('',(0.5,0.25));
#31=DIRECTION('',(1.,0.));
#32=AXIS2_PLACEMENT_2D('',#30,#31);
#33=CIRCLE('',#32,0.125);
ENDSEC;
END-ISO-10303-21;
`
	aep_file: p21.File
	aep_err := p21.parse(transmute([]byte)aep_src, &aep_file)
	testing.expect_value(t, aep_err.message, "")
	if aep_err.message != "" {
		return
	}
	defer p21.file_destroy(&aep_file)

	// LINE: origin scaled by the length scale, direction normalized, r1 == VECTOR magnitude.
	if aep_ent, aep_found := p21.file_find_entity(&aep_file, 4); aep_found {
		aep_line, aep_ok := extract_analytic_curve(&aep_file, aep_ent, 1.0)
		testing.expect(t, aep_ok, "LINE must extract")
		if aep_ok {
			testing.expect_value(t, aep_line.kind, Analytic_Curve_Kind.Line)
			testing.expect_value(t, aep_line.is_2d, false)
			testing.expect(t, math.abs(aep_line.r1 - 5.0) < 1e-12, "line r1 must equal the VECTOR magnitude")
			testing.expect(t, math.abs(aep_line.frame.origin[0] - 1.0) < 1e-12, "line origin.x must be 1.0")
			testing.expect(t, math.abs(aep_line.frame.origin[1] - 2.0) < 1e-12, "line origin.y must be 2.0")
			testing.expect(t, math.abs(aep_line.frame.origin[2] - 3.0) < 1e-12, "line origin.z must be 3.0")
			testing.expect(t, math.abs(aep_line.frame.z_dir[0] - 1.0 / 3.0) < 1e-12, "line direction.x must normalize to 1/3")
			testing.expect(t, math.abs(aep_line.frame.z_dir[1] - 2.0 / 3.0) < 1e-12, "line direction.y must normalize to 2/3")
			testing.expect(t, math.abs(aep_line.frame.z_dir[2] + 2.0 / 3.0) < 1e-12, "line direction.z must normalize to -2/3")
			aep_check_orthonormal(t, aep_line.frame, "line")
			aep_check_line_samples(t, &aep_line)
		}
	} else {
		testing.expect(t, false, "line entity #4 must exist")
	}

	// CIRCLE: exact radius + plane membership + param law, and linear length scaling.
	if aep_ent, aep_found := p21.file_find_entity(&aep_file, 20); aep_found {
		aep_circle, aep_ok := extract_analytic_curve(&aep_file, aep_ent, 1.0)
		testing.expect(t, aep_ok, "CIRCLE must extract")
		if aep_ok {
			testing.expect_value(t, aep_circle.kind, Analytic_Curve_Kind.Circle)
			testing.expect_value(t, aep_circle.is_2d, false)
			testing.expect(t, math.abs(aep_circle.r1 - 7.5) < 1e-12, "circle r1 must equal the STEP radius")
			aep_check_orthonormal(t, aep_circle.frame, "circle")
			aep_check_circle_samples(t, &aep_circle)
		}

		aep_inch, aep_inch_ok := extract_analytic_curve(&aep_file, aep_ent, 25.4)
		testing.expect(t, aep_inch_ok, "circle must extract under an inch length scale")
		if aep_inch_ok {
			testing.expect(t, math.abs(aep_inch.r1 - 190.5) < 1e-9, "circle radius must scale to 190.5 mm for a 25.4 mm/unit file")
			testing.expect(t, math.abs(aep_inch.frame.origin[0] + 50.8) < 1e-9, "circle origin.x must scale to -50.8 mm")
			testing.expect(t, math.abs(aep_inch.frame.origin[1] - 12.7) < 1e-9, "circle origin.y must scale to 12.7 mm")
			testing.expect(t, math.abs(aep_inch.frame.origin[2] - 101.6) < 1e-9, "circle origin.z must scale to 101.6 mm")
			aep_check_circle_samples(t, &aep_inch)
		}
	} else {
		testing.expect(t, false, "circle entity #20 must exist")
	}

	// ELLIPSE: exact implicit equation and per-axis semi-axes.
	if aep_ent, aep_found := p21.file_find_entity(&aep_file, 21); aep_found {
		aep_ellipse, aep_ok := extract_analytic_curve(&aep_file, aep_ent, 1.0)
		testing.expect(t, aep_ok, "ELLIPSE must extract")
		if aep_ok {
			testing.expect_value(t, aep_ellipse.kind, Analytic_Curve_Kind.Ellipse)
			testing.expect_value(t, aep_ellipse.is_2d, false)
			testing.expect(t, math.abs(aep_ellipse.r1 - 9.5) < 1e-12, "ellipse semi_axis_1 must be 9.5")
			testing.expect(t, math.abs(aep_ellipse.r2 - 4.5) < 1e-12, "ellipse semi_axis_2 must be 4.5")
			aep_check_orthonormal(t, aep_ellipse.frame, "ellipse")
			aep_check_ellipse_samples(t, &aep_ellipse)
		}
	} else {
		testing.expect(t, false, "ellipse entity #21 must exist")
	}

	// 2D UV pcurve circle: never rescaled, even for an inch file (UV space is unitless).
	if aep_ent, aep_found := p21.file_find_entity(&aep_file, 33); aep_found {
		aep_uv_circle, aep_ok := extract_analytic_curve(&aep_file, aep_ent, 25.4)
		testing.expect(t, aep_ok, "2D pcurve CIRCLE must extract")
		if aep_ok {
			testing.expect_value(t, aep_uv_circle.kind, Analytic_Curve_Kind.Circle)
			testing.expect_value(t, aep_uv_circle.is_2d, true)
			testing.expect(t, math.abs(aep_uv_circle.r1 - 0.125) < 1e-12, "2D pcurve radius must not be length-scaled")
			testing.expect(t, math.abs(aep_uv_circle.frame.origin[0] - 0.5) < 1e-12, "2D pcurve origin.u must stay in UV space")
			testing.expect(t, math.abs(aep_uv_circle.frame.origin[1] - 0.25) < 1e-12, "2D pcurve origin.v must stay in UV space")
		}
	} else {
		testing.expect(t, false, "2D pcurve circle entity #33 must exist")
	}
}

aep_expect_unit_scale :: proc(t: ^testing.T, label, src: string, want_len, want_ang: f64) {
	aep_file: p21.File
	aep_err := p21.parse(transmute([]byte)src, &aep_file)
	testing.expect_value(t, aep_err.message, "")
	if aep_err.message != "" {
		return
	}
	defer p21.file_destroy(&aep_file)
	aep_len, aep_ang := detect_unit_scales(&aep_file)
	testing.expectf(t, math.abs(aep_len - want_len) < 1e-9, "%s: length_scale_mm = %v, want %v", label, aep_len, want_len)
	testing.expectf(t, math.abs(aep_ang - want_ang) < 1e-12, "%s: angle_scale_rad = %v, want %v", label, aep_ang, want_ang)
}

aep_run_unit_scales :: proc(t: ^testing.T) {
	aep_milli := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2))REPRESENTATION_CONTEXT('',''));
ENDSEC;
END-ISO-10303-21;
`
	aep_metre := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2))REPRESENTATION_CONTEXT('',''));
ENDSEC;
END-ISO-10303-21;
`
	aep_centi := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.CENTI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2))REPRESENTATION_CONTEXT('',''));
ENDSEC;
END-ISO-10303-21;
`
	aep_inch := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.DEGREE.));
#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);
#4=(CONVERSION_BASED_UNIT('INCH',#3)LENGTH_UNIT()NAMED_UNIT(#5));
#5=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#2))REPRESENTATION_CONTEXT('',''));
ENDSEC;
END-ISO-10303-21;
`
	aep_expect_unit_scale(t, "MILLI+METRE", aep_milli, 1.0, 1.0)
	aep_expect_unit_scale(t, "METRE", aep_metre, 1000.0, 1.0)
	aep_expect_unit_scale(t, "CENTI+METRE", aep_centi, 10.0, 1.0)
	aep_expect_unit_scale(t, "INCH", aep_inch, 25.4, math.PI / 180.0)

	// A nil file must fall back to identity scales instead of dereferencing.
	aep_nil_len, aep_nil_ang := detect_unit_scales(nil)
	testing.expect_value(t, aep_nil_len, 1.0)
	testing.expect_value(t, aep_nil_ang, 1.0)
}

aep_run_guards :: proc(t: ^testing.T) {
	aep_src := `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=DIRECTION('',(0.,0.,0.));
#3=AXIS2_PLACEMENT_3D('',#1,#2,$);
#10=PLANE('',#3);
#11=CYLINDRICAL_SURFACE('',#3,5.0);
#20=CARTESIAN_POINT('',(1.,1.,1.));
#21=DIRECTION('',(0.,0.,1.));
#22=DIRECTION('',(1.,0.,0.));
#23=AXIS2_PLACEMENT_3D('',#20,#21,#22);
#12=CYLINDRICAL_SURFACE('',#23,-5.0);
#13=SPHERICAL_SURFACE('',#23,0.0);
#14=TOROIDAL_SURFACE('',#23,12.0,0.0);
#15=CONICAL_SURFACE('',#23,4.0,1.6);
#16=CONICAL_SURFACE('',#23,-1.0,0.25);
#17=PLANE('',#99);
#24=CYLINDRICAL_SURFACE('',#23,5.0);
#40=CARTESIAN_POINT('',(1.,2.,3.));
#41=DIRECTION('',(0.,0.,0.));
#42=VECTOR('',#41,5.0);
#43=LINE('',#40,#42);
#44=CIRCLE('',#99,7.5);
#45=ELLIPSE('',#23,9.5,-4.5);
#46=B_SPLINE_CURVE_WITH_KNOTS('',1,(#40,#40),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#50=CIRCLE('',#23,7.5);
ENDSEC;
END-ISO-10303-21;
`
	aep_file: p21.File
	aep_err := p21.parse(transmute([]byte)aep_src, &aep_file)
	testing.expect_value(t, aep_err.message, "")
	if aep_err.message != "" {
		return
	}
	defer p21.file_destroy(&aep_file)

	// Degenerate surfaces: zero axis direction, non-positive radius, out-of-range cone angle, dangling refs.
	aep_bad_surfaces := [?]u32{10, 11, 12, 13, 14, 15, 16, 17}
	for aep_id in aep_bad_surfaces {
		aep_ent, aep_found := p21.file_find_entity(&aep_file, aep_id)
		testing.expectf(t, aep_found, "degenerate surface entity #%v must parse", aep_id)
		if !aep_found {
			continue
		}
		_, aep_ok_surface := extract_analytic_surface(&aep_file, aep_ent, 1.0)
		testing.expectf(t, !aep_ok_surface, "degenerate surface #%v must be rejected", aep_id)
		_, aep_ok_as_curve := extract_analytic_curve(&aep_file, aep_ent, 1.0)
		testing.expectf(t, !aep_ok_as_curve, "surface entity #%v must never extract as an analytic curve", aep_id)
	}

	// Degenerate curves: zero-length VECTOR direction, dangling placement, negative semi-axis, non-analytic entity.
	aep_bad_curves := [?]u32{43, 44, 45, 46}
	for aep_id in aep_bad_curves {
		aep_ent, aep_found := p21.file_find_entity(&aep_file, aep_id)
		testing.expectf(t, aep_found, "degenerate curve entity #%v must parse", aep_id)
		if !aep_found {
			continue
		}
		_, aep_ok_curve := extract_analytic_curve(&aep_file, aep_ent, 1.0)
		testing.expectf(t, !aep_ok_curve, "degenerate curve #%v must be rejected", aep_id)
		_, aep_ok_as_surface := extract_analytic_surface(&aep_file, aep_ent, 1.0)
		testing.expectf(t, !aep_ok_as_surface, "curve entity #%v must never extract as an analytic surface", aep_id)
	}

	// Non-finite / non-positive unit conversions must be refused before any geometry is built.
	if aep_ctrl, aep_ctrl_found := p21.file_find_entity(&aep_file, 24); aep_ctrl_found {
		_, aep_ok_good := extract_analytic_surface(&aep_file, aep_ctrl, 1.0)
		testing.expect(t, aep_ok_good, "the control cylinder must still extract cleanly")
		_, aep_ok_zero := extract_analytic_surface(&aep_file, aep_ctrl, 0.0)
		testing.expect(t, !aep_ok_zero, "a zero length scale must be rejected")
		_, aep_ok_neg := extract_analytic_surface(&aep_file, aep_ctrl, -1.0)
		testing.expect(t, !aep_ok_neg, "a negative length scale must be rejected")
		_, aep_ok_huge := extract_analytic_surface(&aep_file, aep_ctrl, 1e308)
		testing.expect(t, !aep_ok_huge, "a length scale that overflows every length must be rejected")
		_, aep_ok_ang := extract_analytic_surface(&aep_file, aep_ctrl, 1.0, 0.0)
		testing.expect(t, !aep_ok_ang, "a zero angle scale must be rejected")
	} else {
		testing.expect(t, false, "control cylinder entity #24 must exist")
	}
	if aep_ctrl, aep_ctrl_found := p21.file_find_entity(&aep_file, 50); aep_ctrl_found {
		_, aep_ok_good := extract_analytic_curve(&aep_file, aep_ctrl, 1.0)
		testing.expect(t, aep_ok_good, "the control circle must still extract cleanly")
		_, aep_ok_zero := extract_analytic_curve(&aep_file, aep_ctrl, 0.0)
		testing.expect(t, !aep_ok_zero, "a zero length scale must be rejected for curves")
		_, aep_ok_neg := extract_analytic_curve(&aep_file, aep_ctrl, -1.0)
		testing.expect(t, !aep_ok_neg, "a negative length scale must be rejected for curves")
	} else {
		testing.expect(t, false, "control circle entity #50 must exist")
	}

	// An absent entity id must resolve to "not found" instead of a bogus pointer.
	_, aep_missing := p21.file_find_entity(&aep_file, 9999)
	testing.expect(t, !aep_missing, "an absent entity id must not resolve")
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

@(test)
test_step_analytic_all_surface_kinds :: proc(t: ^testing.T) {
	aep_ta: mem.Tracking_Allocator
	mem.tracking_allocator_init(&aep_ta, context.allocator)
	context.allocator = mem.tracking_allocator(&aep_ta)
	aep_run_surfaces(t)
	aep_check_tracking(t, &aep_ta, "analytic surfaces")
	mem.tracking_allocator_destroy(&aep_ta)
}

@(test)
test_step_analytic_all_curve_kinds :: proc(t: ^testing.T) {
	aep_ta: mem.Tracking_Allocator
	mem.tracking_allocator_init(&aep_ta, context.allocator)
	context.allocator = mem.tracking_allocator(&aep_ta)
	aep_run_curves(t)
	aep_check_tracking(t, &aep_ta, "analytic curves")
	mem.tracking_allocator_destroy(&aep_ta)
}

@(test)
test_step_unit_scale_detection :: proc(t: ^testing.T) {
	aep_ta: mem.Tracking_Allocator
	mem.tracking_allocator_init(&aep_ta, context.allocator)
	context.allocator = mem.tracking_allocator(&aep_ta)
	aep_run_unit_scales(t)
	aep_check_tracking(t, &aep_ta, "unit scales")
	mem.tracking_allocator_destroy(&aep_ta)
}

@(test)
test_step_analytic_malformed_and_degenerate_guards :: proc(t: ^testing.T) {
	aep_ta: mem.Tracking_Allocator
	mem.tracking_allocator_init(&aep_ta, context.allocator)
	context.allocator = mem.tracking_allocator(&aep_ta)
	aep_run_guards(t)
	aep_check_tracking(t, &aep_ta, "degenerate guards")
	mem.tracking_allocator_destroy(&aep_ta)
}
