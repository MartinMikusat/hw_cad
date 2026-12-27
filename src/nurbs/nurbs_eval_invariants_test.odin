package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Role: Invariant audit of nurbs/eval.odin surface evaluation: unit-normal orthogonality to
//       both first partials, convex-hull containment in the control-net AABB, clamped corner
//       interpolation, and rational weight symmetry / apex lifting.
// Wiring: Builds patches directly from Surface structs on a mem.Tracking_Allocator and reads
//         them only through surface_eval_sample; every test defers nei_check_leaks.

// Leak / bad-free gate. Must run inside the test's defer, before tracking_allocator_destroy,
// so every surface_destroy defer in the test body has already executed.
@(private = "file")
nei_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	testing.expectf(
		t,
		len(track.allocation_map) == 0,
		"nurbs eval invariants leaked %v allocation(s)",
		len(track.allocation_map),
	)
	for entry in track.bad_free_array {
		testing.expectf(
			t,
			false,
			"nurbs eval invariants saw a mismatched free of %v at %v",
			entry.memory,
			entry.location,
		)
	}
	testing.expectf(
		t,
		len(track.bad_free_array) == 0,
		"nurbs eval invariants saw %v mismatched free(s)",
		len(track.bad_free_array),
	)
}

// Clamped uniform knot vector: p+1 zeros, uniformly spaced interior knots, p+1 ones.
@(private = "file")
nei_clamped_knots :: proc(alloc: mem.Allocator, count: int, degree: int) -> []f64 {
	knots := make([]f64, count + degree + 1, alloc)
	interior := count - degree - 1
	for i in 0 ..< len(knots) {
		switch {
		case i <= degree:
			knots[i] = 0.0
		case i >= len(knots) - degree - 1:
			knots[i] = 1.0
		case:
			knots[i] = f64(i - degree) / f64(interior + 1)
		}
	}
	return knots
}

// Owns copies of every slice, so the caller can destroy with surface_destroy alone.
@(private = "file")
nei_make_surface :: proc(
	alloc: mem.Allocator,
	degree_u: int,
	degree_v: int,
	nu: int,
	nv: int,
	ctrl: [][3]f64,
	weights: []f64 = nil,
) -> Surface {
	s := Surface {
		deg_u     = degree_u,
		deg_v     = degree_v,
		nu        = nu,
		nv        = nv,
		knots_u   = nei_clamped_knots(alloc, nu, degree_u),
		knots_v   = nei_clamped_knots(alloc, nv, degree_v),
		ctrl      = make([][3]f64, len(ctrl), alloc),
		allocator = alloc,
	}
	copy(s.ctrl, ctrl)
	if len(weights) > 0 {
		s.weights = make([]f64, len(weights), alloc)
		copy(s.weights, weights)
	}
	return s
}

@(private = "file")
nei_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}

@(private = "file")
nei_max_abs_diff :: proc(a, b: [3]f64) -> f64 {
	d := 0.0
	for k in 0 ..< 3 {
		d = math.max(d, math.abs(a[k] - b[k]))
	}
	return d
}

// 1) Degree-(2,2) curved patch, 5x5 interior grid: the normal is unit length and orthogonal
//    to both first partials at every sample.
@(test)
test_nei_surface_normal_orthogonality :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nei_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// x = 2u and y = 2v exactly (rows/cols are evenly spaced in x/y), so du x dv has a
	// constant z-component of 4 and the normal is well defined everywhere on the patch.
	ctrl := [9][3]f64{
		{0.0, 0.0, 0.0}, {0.0, 1.0, 0.25}, {0.0, 2.0, 0.0},
		{1.0, 0.0, 0.4}, {1.0, 1.0, 1.7}, {1.0, 2.0, 0.6},
		{2.0, 0.0, 0.0}, {2.0, 1.0, 0.3}, {2.0, 2.0, 0.1},
	}
	s := nei_make_surface(alloc, 2, 2, 3, 3, ctrl[:])
	defer surface_destroy(&s)

	for iu in 0 ..< 5 {
		u := f64(iu + 1) / 6.0
		for iv in 0 ..< 5 {
			v := f64(iv + 1) / 6.0
			sample, err := surface_eval_sample(&s, u, v)
			testing.expect_value(t, err, Basis_Error.None)
			if err != .None {
				continue
			}
			testing.expect(t, sample.has_norm, "curved patch must produce a valid normal")
			n_len := math.sqrt(nei_dot(sample.normal, sample.normal))
			testing.expectf(
				t,
				math.abs(n_len - 1.0) < 1e-9,
				"normal length %v at (%v,%v) is not unit",
				n_len,
				u,
				v,
			)
			ndu := nei_dot(sample.normal, sample.du)
			ndv := nei_dot(sample.normal, sample.dv)
			testing.expectf(t, math.abs(ndu) < 1e-9, "normal.du = %v at (%v,%v)", ndu, u, v)
			testing.expectf(t, math.abs(ndv) < 1e-9, "normal.dv = %v at (%v,%v)", ndv, u, v)
		}
	}
}

// 2) Every sampled point of a polynomial B-spline surface stays inside the axis-aligned
//    bounding box of its control net (with a 1e-9 numerical allowance per axis).
@(test)
test_nei_surface_convex_hull_property :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nei_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	ctrl := [9][3]f64{
		{0.0, 0.0, 0.0}, {0.0, 1.5, 0.7}, {0.0, 3.0, 0.2},
		{1.0, 0.0, 1.1}, {1.0, 1.5, 2.6}, {1.0, 3.0, 0.4},
		{2.5, 0.0, 0.3}, {2.5, 1.5, 0.9}, {2.5, 3.0, 0.5},
	}
	s := nei_make_surface(alloc, 2, 2, 3, 3, ctrl[:])
	defer surface_destroy(&s)

	lo := ctrl[0]
	hi := ctrl[0]
	for p in ctrl {
		for k in 0 ..< 3 {
			lo[k] = math.min(lo[k], p[k])
			hi[k] = math.max(hi[k], p[k])
		}
	}

	eps := 1e-9
	for iu in 0 ..< 7 {
		u := f64(iu + 1) / 8.0
		for iv in 0 ..< 7 {
			v := f64(iv + 1) / 8.0
			sample, err := surface_eval_sample(&s, u, v)
			testing.expect_value(t, err, Basis_Error.None)
			if err != .None {
				continue
			}
			for k in 0 ..< 3 {
				in_box := (sample.pos[k] >= lo[k] - eps) && (sample.pos[k] <= hi[k] + eps)
				testing.expectf(
					t,
					in_box,
					"pos[%v]=%v outside control-net bbox [%v, %v] at (%v,%v)",
					k,
					sample.pos[k],
					lo[k],
					hi[k],
					u,
					v,
				)
			}
		}
	}
}

// 3) Clamped knot vectors (non-square degree (2,3), 4x5 net) interpolate all four corner
//    control points at the domain corners (u0,v0), (u1,v0), (u0,v1), (u1,v1).
@(test)
test_nei_surface_corner_interpolation :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nei_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	nu :: 4
	nv :: 5
	ctrl: [nu * nv][3]f64
	for i in 0 ..< nu {
		for j in 0 ..< nv {
			ctrl[i * nv + j] = [3]f64{
				f64(i) * 1.25 - 0.5,
				f64(j) * 0.75 + 0.25,
				0.1 * f64(i) * f64(j) - 0.3 * f64(i) + 0.2 * f64(j),
			}
		}
	}
	s := nei_make_surface(alloc, 2, 3, nu, nv, ctrl[:])
	defer surface_destroy(&s)

	// Clamped domain: [knots[degree], knots[controller_count]].
	u0 := s.knots_u[s.deg_u]
	u1 := s.knots_u[s.nu]
	v0 := s.knots_v[s.deg_v]
	v1 := s.knots_v[s.nv]

	corner_tol :: 1e-12
	cases := [?]struct {
		u:  f64,
		v:  f64,
		ci: int,
		cj: int,
	}{
		{u0, v0, 0, 0},
		{u1, v0, nu - 1, 0},
		{u0, v1, 0, nv - 1},
		{u1, v1, nu - 1, nv - 1},
	}
	for c in cases {
		sample, err := surface_eval_sample(&s, c.u, c.v)
		testing.expect_value(t, err, Basis_Error.None)
		if err != .None {
			continue
		}
		want := ctrl[c.ci * nv + c.cj]
		diff := nei_max_abs_diff(sample.pos, want)
		testing.expectf(
			t,
			diff < corner_tol,
			"corner (%v,%v) -> ctrl[%v,%v] mismatch: got %v want %v (max diff %v)",
			c.u,
			c.v,
			c.ci,
			c.cj,
			sample.pos,
			want,
			diff,
		)
	}
}

// 4) Symmetric 3x3 quadratic patch: positive center weight 4.0 keeps exact X/Y reflection
//    symmetry and lifts the apex strictly above the all-ones polynomial patch.
@(test)
test_nei_rational_symmetry_and_positive_weights :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nei_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// z = 1 - 0.5*(x^2 + y^2) on x,y in {-1,0,1}: symmetric under x -> -x and y -> -y.
	ctrl := [9][3]f64{
		{-1.0, -1.0, 0.0}, {-1.0, 0.0, 0.5}, {-1.0, 1.0, 0.0},
		{0.0, -1.0, 0.5}, {0.0, 0.0, 1.0}, {0.0, 1.0, 0.5},
		{1.0, -1.0, 0.0}, {1.0, 0.0, 0.5}, {1.0, 1.0, 0.0},
	}
	weights := [9]f64{
		1.0, 1.0, 1.0,
		1.0, 4.0, 1.0,
		1.0, 1.0, 1.0,
	}
	for w in weights {
		testing.expect(t, w > 0.0, "rational weights must stay positive")
	}

	poly := nei_make_surface(alloc, 2, 2, 3, 3, ctrl[:])
	defer surface_destroy(&poly)
	rat := nei_make_surface(alloc, 2, 2, 3, 3, ctrl[:], weights[:])
	defer surface_destroy(&rat)

	r_left, e1 := surface_eval_sample(&rat, 0.2, 0.5)
	testing.expect_value(t, e1, Basis_Error.None)
	r_right, e2 := surface_eval_sample(&rat, 0.8, 0.5)
	testing.expect_value(t, e2, Basis_Error.None)
	r_bottom, e3 := surface_eval_sample(&rat, 0.5, 0.2)
	testing.expect_value(t, e3, Basis_Error.None)
	r_top, e4 := surface_eval_sample(&rat, 0.5, 0.8)
	testing.expect_value(t, e4, Basis_Error.None)

	if (e1 == .None) && (e2 == .None) && (e3 == .None) && (e4 == .None) {
		testing.expectf(
			t,
			math.abs(r_left.pos[2] - r_right.pos[2]) < 1e-12,
			"X reflection z symmetry broke: z(0.2,0.5)=%v vs z(0.8,0.5)=%v",
			r_left.pos[2],
			r_right.pos[2],
		)
		testing.expectf(
			t,
			math.abs(r_bottom.pos[2] - r_top.pos[2]) < 1e-12,
			"Y reflection z symmetry broke: z(0.5,0.2)=%v vs z(0.5,0.8)=%v",
			r_bottom.pos[2],
			r_top.pos[2],
		)
		testing.expectf(
			t,
			math.abs(r_left.pos[0] + r_right.pos[0]) < 1e-12,
			"X reflection x-antisymmetry broke: x(0.2,0.5)=%v vs x(0.8,0.5)=%v",
			r_left.pos[0],
			r_right.pos[0],
		)
		testing.expectf(
			t,
			math.abs(r_bottom.pos[1] + r_top.pos[1]) < 1e-12,
			"Y reflection y-antisymmetry broke: y(0.5,0.2)=%v vs y(0.5,0.8)=%v",
			r_bottom.pos[1],
			r_top.pos[1],
		)
	}

	poly_apex, pe := surface_eval_sample(&poly, 0.5, 0.5)
	testing.expect_value(t, pe, Basis_Error.None)
	rat_apex, re := surface_eval_sample(&rat, 0.5, 0.5)
	testing.expect_value(t, re, Basis_Error.None)
	if (pe == .None) && (re == .None) {
		testing.expectf(
			t,
			rat_apex.pos[2] > poly_apex.pos[2],
			"center weight 4.0 must lift the apex: rational z=%v vs poly z=%v",
			rat_apex.pos[2],
			poly_apex.pos[2],
		)
		// Closed form: poly apex = 0.5, rational apex = (5/4)/(7/4) = 5/7.
		testing.expectf(
			t,
			math.abs(poly_apex.pos[2] - 0.5) < 1e-12,
			"polynomial apex z=%v, want 0.5",
			poly_apex.pos[2],
		)
		testing.expectf(
			t,
			math.abs(rat_apex.pos[2] - 5.0 / 7.0) < 1e-12,
			"rational apex z=%v, want 5/7",
			rat_apex.pos[2],
		)
	}
}
