package brep

// Role:   Behavioural tests for the conical / frustum trimmed B-Rep builders
//         (tbrep_make_cone / tbrep_make_frustum / tbrep_add_cone_face /
//         tbrep_frustum_volume): face census, exact analytic volume law, analytic AABB,
//         the cylinder limit (semi_angle == 0) and the actionable rejection guards.
// Wiring: Every @(test) owns one mem.Tracking_Allocator and registers the leak check as its
//         FIRST defer, so it runs after the solid defers below it that free the geometry.

import "core:math"
import "core:mem"
import "core:testing"

// ---------------------------------------------------------------------------------------------
// Local helpers (prefix `tbc_`, distinct from the file-private `tbco_` helpers in
// trimmed_brep_cone.odin).
// ---------------------------------------------------------------------------------------------

@(private = "file")
tbc_track_begin :: proc(tracker: ^mem.Tracking_Allocator) {
	mem.tracking_allocator_init(tracker, context.allocator)
}

// Must stay the first registered defer of a @(test): all solids are destroyed by the defers
// registered after it, so the live allocation map is inspected only once nothing is outstanding.
@(private = "file")
tbc_check_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) {
	for _, entry in tracker.allocation_map {
		testing.expectf(t, false, "%s: leaked %v bytes allocated at %v", tag, entry.size, entry.location)
	}
	for entry in tracker.bad_free_array {
		testing.expectf(t, false, "%s: bad free of %v allocated at %v", tag, entry.memory, entry.location)
	}
	testing.expectf(t, len(tracker.allocation_map) == 0, "%s: %v outstanding allocations", tag, len(tracker.allocation_map))
	testing.expectf(t, len(tracker.bad_free_array) == 0, "%s: %v bad frees", tag, len(tracker.bad_free_array))
}

@(private = "file")
tbc_near :: proc(got, want, tol: f64) -> bool {
	return math.abs(got - want) <= tol
}

// Runtime NaN: inf - inf is evaluated at run time, so the guards under test really see a
// non-finite value instead of a folded compile-time constant.
@(private = "file")
tbc_nan :: proc() -> f64 {
	return math.inf_f64(1) - math.inf_f64(1)
}

// First lateral CONICAL_SURFACE face, used to inspect the emitted semi-angle sign.
@(private = "file")
tbc_first_cone_face :: proc(s: ^TBRep_Solid) -> (face: ^TBRep_Face, ok: bool) {
	if s == nil {
		return nil, false
	}
	for &f in s.faces {
		if f.surf_kind == .Analytic && f.analytic.kind == .Cone {
			return &f, true
		}
	}
	return nil, false
}

// Asserts the exact per-surface-kind census of `s`.
@(private = "file")
tbc_counts_check :: proc(t: ^testing.T, got: TBRep_Face_Counts, want: TBRep_Face_Counts, tag: string) {
	testing.expectf(
		t,
		got == want,
		"%s: face census total=%v plane=%v cylinder=%v cone=%v sphere=%v torus=%v nurbs=%v, want total=%v plane=%v cylinder=%v cone=%v sphere=%v torus=%v nurbs=%v",
		tag,
		got.total,
		got.plane,
		got.cylinder,
		got.cone,
		got.sphere,
		got.torus,
		got.nurbs,
		want.total,
		want.plane,
		want.cylinder,
		want.cone,
		want.sphere,
		want.torus,
		want.nurbs,
	)
}

// Asserts the analytic AABB matches `want_lo..want_hi` on every axis.
@(private = "file")
tbc_bounds_check :: proc(
	t: ^testing.T,
	lo: [3]f64,
	hi: [3]f64,
	want_lo: [3]f64,
	want_hi: [3]f64,
	tol: f64,
	tag: string,
) {
	for i in 0 ..< 3 {
		testing.expectf(
			t,
			tbc_near(lo[i], want_lo[i], tol),
			"%s: bounds lo[%d] = %.6f, want %.6f (+-%v)",
			tag,
			i,
			lo[i],
			want_lo[i],
			tol,
		)
		testing.expectf(
			t,
			tbc_near(hi[i], want_hi[i], tol),
			"%s: bounds hi[%d] = %.6f, want %.6f (+-%v)",
			tag,
			i,
			hi[i],
			want_hi[i],
			tol,
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. Pointed cone: lateral CONE face + bottom disk cap only (the zero-radius apex cap is
//    skipped), so the census is 2 faces, and pi*r^2*h/3 is the exact volume law.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbc_pointed_cone_faces_and_volume :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbc_track_begin(&track)
	defer {
		tbc_check_leaks(t, &track, "tbc_cone")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s, made := tbrep_make_cone("tbc_cone", {0, 0, 0}, 10, 20, 32, alloc)
	testing.expect(t, made, "tbrep_make_cone must accept r=10, h=20 at the origin")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	got := tbrep_face_counts(&s)
	tbc_counts_check(t, got, {total = 2, plane = 1, cone = 1}, "tbc_cone")

	vol := tbrep_frustum_volume(10, 0, 20)
	want_vol := math.PI * 100.0 * 20.0 / 3.0
	testing.expectf(
		t,
		tbc_near(vol, want_vol, 1e-9),
		"tbc_cone: tbrep_frustum_volume(10, 0, 20) = %.12f, want %.12f",
		vol,
		want_vol,
	)

	lo, hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, bounds_ok, "tbrep_analytic_bounds must accept the all-analytic cone")
	if bounds_ok {
		tbc_bounds_check(t, lo, hi, {-10, -10, 0}, {10, 10, 20}, 1e-4, "tbc_cone")
	}

	cone, cone_ok := tbc_first_cone_face(&s)
	testing.expect(t, cone_ok, "tbc_cone: the lateral face must be a CONICAL_SURFACE")
	if cone_ok {
		testing.expectf(
			t,
			cone.analytic.semi_angle < 0,
			"tbc_cone: a cone narrowing to an apex needs a negative semi_angle, got %v",
			cone.analytic.semi_angle,
		)
		testing.expectf(
			t,
			tbc_near(cone.analytic.radius, 10, 1e-9),
			"tbc_cone: cone base radius = %v, want 10",
			cone.analytic.radius,
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Standard frustum (r_bottom > r_top) and its inverted sibling (r_bottom < r_top): both are
//    3-face shells and the exact frustum volume pi*h/3*(rb^2 + rb*rt + rt^2) applies to both.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbc_frustum_standard_and_inverted :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbc_track_begin(&track)
	defer {
		tbc_check_leaks(t, &track, "tbc_frustum")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// Standard frustum: r_bottom = 12, r_top = 5, h = 15.
	std, std_ok := tbrep_make_frustum("tbc_frustum_std", {0, 0, 0}, 12, 5, 15, 32, alloc)
	testing.expect(t, std_ok, "tbrep_make_frustum must accept r_bottom=12, r_top=5, h=15")
	if !std_ok {
		return
	}
	defer tbrep_destroy(&std)

	tbc_counts_check(t, tbrep_face_counts(&std), {total = 3, plane = 2, cone = 1}, "tbc_frustum_std")

	std_vol := tbrep_frustum_volume(12, 5, 15)
	want_std := math.PI * 15.0 / 3.0 * (12.0 * 12.0 + 12.0 * 5.0 + 5.0 * 5.0)
	testing.expectf(
		t,
		tbc_near(std_vol, want_std, 1e-9),
		"tbc_frustum_std: volume = %.12f, want %.12f",
		std_vol,
		want_std,
	)

	// Inverted frustum: r_bottom = 4 < r_top = 9, h = 10.
	inv, inv_ok := tbrep_make_frustum("tbc_frustum_inv", {0, 0, 0}, 4, 9, 10, 32, alloc)
	testing.expect(t, inv_ok, "tbrep_make_frustum must accept r_bottom=4, r_top=9, h=10")
	if !inv_ok {
		return
	}
	defer tbrep_destroy(&inv)

	tbc_counts_check(t, tbrep_face_counts(&inv), {total = 3, plane = 2, cone = 1}, "tbc_frustum_inv")

	cone, cone_ok := tbc_first_cone_face(&inv)
	testing.expect(t, cone_ok, "tbc_frustum_inv: the lateral face must be a CONICAL_SURFACE")
	if cone_ok {
		testing.expectf(
			t,
			cone.analytic.semi_angle > 0,
			"tbc_frustum_inv: an opening frustum needs a positive semi_angle, got %v",
			cone.analytic.semi_angle,
		)
	}

	inv_lo, inv_hi, inv_bounds_ok := tbrep_analytic_bounds(&inv)
	testing.expect(t, inv_bounds_ok, "tbrep_analytic_bounds must accept the all-analytic inverted frustum")
	if inv_bounds_ok {
		tbc_bounds_check(t, inv_lo, inv_hi, {-9, -9, 0}, {9, 9, 10}, 1e-4, "tbc_frustum_inv")
	}
}

// ---------------------------------------------------------------------------------------------
// 3. Cylinder limit: r_bottom == r_top collapses tan(semi_angle) to 0, so the emitted CONE face
//    keeps semi_angle == 0 and the frustum volume law degenerates to pi*r^2*h exactly.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbc_cylinder_limit_matches_volume :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbc_track_begin(&track)
	defer {
		tbc_check_leaks(t, &track, "tbc_cyl_limit")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s, made := tbrep_make_frustum("tbc_cyl_limit", {0, 0, 0}, 8, 8, 25, 32, alloc)
	testing.expect(t, made, "tbrep_make_frustum must accept the cylinder limit r_bottom=r_top=8, h=25")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	tbc_counts_check(t, tbrep_face_counts(&s), {total = 3, plane = 2, cone = 1}, "tbc_cyl_limit")

	cone, cone_ok := tbc_first_cone_face(&s)
	testing.expect(t, cone_ok, "tbc_cyl_limit: the lateral face must be a CONICAL_SURFACE")
	if cone_ok {
		testing.expectf(
			t,
			cone.analytic.semi_angle == 0,
			"tbc_cyl_limit: equal radii must give semi_angle == 0, got %v",
			cone.analytic.semi_angle,
		)
	}

	vol := tbrep_frustum_volume(8, 8, 25)
	want_vol := math.PI * 64.0 * 25.0
	testing.expectf(
		t,
		tbc_near(vol, want_vol, 1e-9),
		"tbc_cyl_limit: tbrep_frustum_volume(8, 8, 25) = %.12f, want %.12f",
		vol,
		want_vol,
	)
}

// ---------------------------------------------------------------------------------------------
// 4. Direct CONICAL_SURFACE append on a tilted axis with a half-turn UV span: the builder must
//    accept the frame and emit exactly one Cone face whose parameterization is analytic.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbc_cone_face_direct_add :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbc_track_begin(&track)
	defer {
		tbc_check_leaks(t, &track, "tbc_direct_cone")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	s: TBRep_Solid
	tbrep_init(&s, "tbc_direct_cone", alloc)
	defer tbrep_destroy(&s)

	added := tbrep_add_cone_face(
		&s,
		{0, 0, 0},
		{1, 0, 0},
		{0, 1, 0},
		5.0,
		0.2,
		12.0,
		math.PI,
		true,
		0,
	)
	testing.expect(t, added, "tbrep_add_cone_face must accept a tilted axis and a half-turn u_span")
	if !added {
		return
	}

	testing.expectf(t, len(s.faces) == 1, "tbc_direct_cone: expected 1 face, got %v", len(s.faces))
	if len(s.faces) == 0 {
		return
	}
	face := s.faces[0]
	testing.expectf(
		t,
		face.surf_kind == .Analytic,
		"tbc_direct_cone: expected an Analytic face, got %v",
		face.surf_kind,
	)
	testing.expectf(
		t,
		face.analytic.kind == .Cone,
		"tbc_direct_cone: expected a Cone surface, got %v",
		face.analytic.kind,
	)
	testing.expectf(
		t,
		tbc_near(face.u_max - face.u_min, math.PI, 1e-12),
		"tbc_direct_cone: u span = %v, want pi",
		face.u_max - face.u_min,
	)
}

// ---------------------------------------------------------------------------------------------
// 5. Guards: every malformed request is rejected (false) instead of silently corrupting the
//    solid, and the rejections allocate nothing.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbc_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	tbc_track_begin(&track)
	defer {
		tbc_check_leaks(t, &track, "tbc_guard")
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)
	nan := tbc_nan()

	// nil target solid.
	nil_ok := tbrep_add_cone_face(nil, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5.0, 0.1, 10.0)
	testing.expect(t, !nil_ok, "tbc_guard: a nil solid must be rejected")

	// Non-positive height.
	_, zero_h := tbrep_make_frustum("tbc_guard_h0", {0, 0, 0}, 5, 2, 0.0, 32, alloc)
	testing.expect(t, !zero_h, "tbc_guard: height = 0 must be rejected")
	_, neg_h := tbrep_make_frustum("tbc_guard_hneg", {0, 0, 0}, 5, 2, -12.0, 32, alloc)
	testing.expect(t, !neg_h, "tbc_guard: negative height must be rejected")

	// Both radii zero: no representable shell.
	_, no_radii := tbrep_make_frustum("tbc_guard_r00", {0, 0, 0}, 0, 0, 10.0, 32, alloc)
	testing.expect(t, !no_radii, "tbc_guard: r_bottom = r_top = 0 must be rejected")

	// Negative radii, on either end.
	_, neg_rb := tbrep_make_frustum("tbc_guard_rb", {0, 0, 0}, -5, 3, 10.0, 32, alloc)
	testing.expect(t, !neg_rb, "tbc_guard: negative r_bottom must be rejected")
	_, neg_rt := tbrep_make_frustum("tbc_guard_rt", {0, 0, 0}, 5, -3, 10.0, 32, alloc)
	testing.expect(t, !neg_rt, "tbc_guard: negative r_top must be rejected")

	// Non-finite center / height / radius.
	_, nan_center := tbrep_make_frustum("tbc_guard_nanc", {nan, 0, 0}, 5, 2, 10.0, 32, alloc)
	testing.expect(t, !nan_center, "tbc_guard: NaN base_center must be rejected")
	_, nan_h := tbrep_make_frustum("tbc_guard_nanh", {0, 0, 0}, 5, 2, nan, 32, alloc)
	testing.expect(t, !nan_h, "tbc_guard: NaN height must be rejected")
	_, nan_r := tbrep_make_frustum("tbc_guard_nanr", {0, 0, 0}, nan, 2, 10.0, 32, alloc)
	testing.expect(t, !nan_r, "tbc_guard: NaN r_bottom must be rejected")

	// Direct face append guards on an otherwise valid solid.
	s: TBRep_Solid
	tbrep_init(&s, "tbc_guard_solid", alloc)
	defer tbrep_destroy(&s)

	half_ok := tbrep_add_cone_face(&s, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5.0, 0.5 * math.PI, 10.0)
	testing.expect(t, !half_ok, "tbc_guard: |semi_angle| = pi/2 must be rejected")
	neg_half_ok := tbrep_add_cone_face(&s, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5.0, -0.5 * math.PI, 10.0)
	testing.expect(t, !neg_half_ok, "tbc_guard: |semi_angle| = pi/2 must be rejected on either sign")

	zero_span := tbrep_add_cone_face(&s, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5.0, 0.1, 10.0, 0.0)
	testing.expect(t, !zero_span, "tbc_guard: u_span = 0 must be rejected")
	neg_span := tbrep_add_cone_face(&s, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5.0, 0.1, 10.0, -1.0)
	testing.expect(t, !neg_span, "tbc_guard: negative u_span must be rejected")
	over_span := tbrep_add_cone_face(&s, {0, 0, 0}, {1, 0, 0}, {0, 0, 1}, 5.0, 0.1, 10.0, 2.0 * math.PI + 0.5)
	testing.expect(t, !over_span, "tbc_guard: a u_span beyond a full turn must be rejected")

	// None of the rejected requests may have appended a face.
	testing.expectf(
		t,
		len(s.faces) == 0,
		"tbc_guard: rejected requests must not append faces, got %v",
		len(s.faces),
	)
}
