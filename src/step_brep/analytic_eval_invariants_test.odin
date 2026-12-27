package step_brep

import "core:math"
import "core:mem"
import "core:testing"

// Role: Analytic surface evaluation invariants (radius, generator arc length,
// normal orientation/length, torus tube distance) under mem.Tracking_Allocator.
// Wiring: Each @(test) owns its tracking allocator, evaluates analytic_surface_eval
// on sampled (u, v) grids, and asserts zero leaks in the first defer before the
// allocator is destroyed.

aei_len3 :: proc(v: [3]f64) -> f64 {
	return math.sqrt(vec3_dot(v, v))
}

aei_local :: proc(fr: Axis2_Placement_3D, p: [3]f64) -> [3]f64 {
	aei_d := [3]f64{p[0] - fr.origin[0], p[1] - fr.origin[1], p[2] - fr.origin[2]}
	return {vec3_dot(aei_d, fr.x_dir), vec3_dot(aei_d, fr.y_dir), vec3_dot(aei_d, fr.z_dir)}
}

aei_lin :: proc(fr: Axis2_Placement_3D, v: [3]f64) -> [3]f64 {
	return {
		v[0] * fr.x_dir[0] + v[1] * fr.y_dir[0] + v[2] * fr.z_dir[0],
		v[0] * fr.x_dir[1] + v[1] * fr.y_dir[1] + v[2] * fr.z_dir[1],
		v[0] * fr.x_dir[2] + v[1] * fr.y_dir[2] + v[2] * fr.z_dir[2],
	}
}

aei_frame_at :: proc(origin: [3]f64) -> Axis2_Placement_3D {
	return Axis2_Placement_3D{
		origin = origin,
		z_dir = {0, 0, 1},
		x_dir = {1, 0, 0},
		y_dir = {0, 1, 0},
	}
}

aei_check_leaks :: proc(t: ^testing.T, ta: ^mem.Tracking_Allocator) {
	if len(ta.allocation_map) > 0 {
		aei_total: int
		for _, aei_entry in ta.allocation_map {
			aei_total += aei_entry.size
		}
		testing.expectf(
			t,
			false,
			"tracking allocator leaked %v allocation(s), %v byte(s)",
			len(ta.allocation_map),
			aei_total,
		)
	}
	if len(ta.bad_free_array) > 0 {
		for aei_entry in ta.bad_free_array {
			testing.expectf(t, false, "tracking allocator bad free: location=%v memory=%v", aei_entry.location, aei_entry.memory)
		}
	}
}

@(test)
test_aei_cylinder_radius_and_normal_unit :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	prev_alloc := context.allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	context.allocator = mem.tracking_allocator(&track)
	defer {
		context.allocator = prev_alloc
		aei_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s := Analytic_Surface{
		kind = .Cylinder,
		frame = aei_frame_at([3]f64{1.25, -2.5, 0.75}),
		radius = 12.5,
	}
	aei_us := [6]f64{0.0, 0.5, 1.3, 2.4, 4.0, 5.7}
	aei_vs := [6]f64{-3.0, -1.0, 0.0, 0.75, 2.2, 5.5}
	for u in aei_us {
		for v in aei_vs {
			pos, nrm := analytic_surface_eval(&s, u, v)
			loc := aei_local(s.frame, pos)
			rho := math.sqrt(loc[0] * loc[0] + loc[1] * loc[1])
			testing.expectf(t, math.abs(rho - 12.5) < 1e-12, "cylinder radius mismatch at u=%v v=%v: rho=%v", u, v, rho)
			n_len := aei_len3(nrm)
			testing.expectf(t, math.abs(n_len - 1.0) < 1e-12, "cylinder normal not unit length at u=%v v=%v: |n|=%v", u, v, n_len)
			n_dot_z := vec3_dot(nrm, s.frame.z_dir)
			testing.expectf(t, math.abs(n_dot_z) < 1e-12, "cylinder normal not radial (dot(n,z_dir)=%v) at u=%v v=%v", n_dot_z, u, v)
			radial := aei_lin(s.frame, [3]f64{loc[0] / rho, loc[1] / rho, 0})
			n_dot_r := vec3_dot(nrm, radial)
			testing.expectf(t, math.abs(n_dot_r - 1.0) < 1e-12, "cylinder normal not outward radial (dot=%v) at u=%v v=%v", n_dot_r, u, v)
		}
	}
}

@(test)
test_aei_cone_generator_arc_length :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	prev_alloc := context.allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	context.allocator = mem.tracking_allocator(&track)
	defer {
		context.allocator = prev_alloc
		aei_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s := Analytic_Surface{
		kind = .Cone,
		frame = aei_frame_at([3]f64{-0.5, 1.0, 2.0}),
		radius = 8.0,
		semi_angle = 0.35,
	}
	aei_sa := math.sin(s.semi_angle)
	aei_ca := math.cos(s.semi_angle)
	aei_us := [6]f64{0.0, 0.4, 1.1, 2.2, 3.6, 5.2}
	aei_vs := [6]f64{-4.0, -2.0, 0.0, 1.5, 3.5, 6.0}
	for u in aei_us {
		for v in aei_vs {
			pos, nrm := analytic_surface_eval(&s, u, v)
			loc := aei_local(s.frame, pos)
			rho := math.sqrt(loc[0] * loc[0] + loc[1] * loc[1])
			want_r := 8.0 + v * aei_sa
			want_z := v * aei_ca
			testing.expectf(t, math.abs(rho - want_r) < 1e-12, "cone r(v) mismatch at u=%v v=%v: rho=%v want=%v", u, v, rho, want_r)
			testing.expectf(t, math.abs(loc[2] - want_z) < 1e-12, "cone z(v) mismatch at u=%v v=%v: z=%v want=%v", u, v, loc[2], want_z)
			n_len := aei_len3(nrm)
			testing.expectf(t, math.abs(n_len - 1.0) < 1e-12, "cone normal not unit length at u=%v v=%v: |n|=%v", u, v, n_len)
			aei_cu := math.cos(u)
			aei_su := math.sin(u)
			generator_tangent := aei_lin(s.frame, [3]f64{aei_sa * aei_cu, aei_sa * aei_su, aei_ca})
			n_dot_gen := vec3_dot(nrm, generator_tangent)
			testing.expectf(t, math.abs(n_dot_gen) < 1e-12, "cone normal not perpendicular to generator tangent (dot=%v) at u=%v v=%v", n_dot_gen, u, v)
		}
	}
}

@(test)
test_aei_sphere_constant_radius_and_normal :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	prev_alloc := context.allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	context.allocator = mem.tracking_allocator(&track)
	defer {
		context.allocator = prev_alloc
		aei_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s := Analytic_Surface{
		kind = .Sphere,
		frame = aei_frame_at([3]f64{3.0, -1.5, 2.25}),
		radius = 15.0,
	}
	aei_lons := [6]f64{0.0, 0.7, 1.5, 2.5, 3.8, 5.1}
	aei_lats := [6]f64{-1.2, -0.6, 0.0, 0.35, 0.95, 1.3}
	for u in aei_lons {
		for v in aei_lats {
			pos, nrm := analytic_surface_eval(&s, u, v)
			aei_d := [3]f64{
				pos[0] - s.frame.origin[0],
				pos[1] - s.frame.origin[1],
				pos[2] - s.frame.origin[2],
			}
			dist := aei_len3(aei_d)
			testing.expectf(t, math.abs(dist - 15.0) < 1e-12, "sphere radius mismatch at u=%v v=%v: dist=%v", u, v, dist)
			n_len := aei_len3(nrm)
			testing.expectf(t, math.abs(n_len - 1.0) < 1e-12, "sphere normal not unit length at u=%v v=%v: |n|=%v", u, v, n_len)
			radial := [3]f64{aei_d[0] / dist, aei_d[1] / dist, aei_d[2] / dist}
			for i in 0 ..< 3 {
				testing.expectf(t, math.abs(nrm[i] - radial[i]) < 1e-12, "sphere normal not parallel to p-center at u=%v v=%v axis=%v: n=%v r=%v", u, v, i, nrm[i], radial[i])
			}
		}
	}
}

@(test)
test_aei_torus_major_minor_distance :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	prev_alloc := context.allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	context.allocator = mem.tracking_allocator(&track)
	defer {
		context.allocator = prev_alloc
		aei_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s := Analytic_Surface{
		kind = .Torus,
		frame = aei_frame_at([3]f64{0.5, 0.75, -1.25}),
		radius = 20.0,
		radius_minor = 4.0,
	}
	aei_us := [6]f64{0.0, 0.6, 1.4, 2.7, 4.1, 5.4}
	aei_vs := [6]f64{-1.5, -0.7, 0.0, 0.5, 1.2, 2.0}
	for u in aei_us {
		for v in aei_vs {
			pos, nrm := analytic_surface_eval(&s, u, v)
			loc := aei_local(s.frame, pos)
			ring_x := 20.0 * math.cos(u)
			ring_y := 20.0 * math.sin(u)
			aei_dx := loc[0] - ring_x
			aei_dy := loc[1] - ring_y
			aei_dz := loc[2]
			dist := math.sqrt(aei_dx * aei_dx + aei_dy * aei_dy + aei_dz * aei_dz)
			testing.expectf(t, math.abs(dist - 4.0) < 1e-12, "torus tube distance mismatch at u=%v v=%v: dist=%v", u, v, dist)
			n_len := aei_len3(nrm)
			testing.expectf(t, math.abs(n_len - 1.0) < 1e-12, "torus normal not unit length at u=%v v=%v: |n|=%v", u, v, n_len)
		}
	}
}
