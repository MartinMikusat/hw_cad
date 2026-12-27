// Piegl & Tiller A2.1-A2.5 parity suite for src/nurbs/basis.odin and src/nurbs/knot_ops.odin.
// Reference: NVIDIA-Omniverse/usd-brep (SMLib, tag v2.0.0, commit f5aa90d, Apache-2.0).
// SPDX-License-Identifier: Apache-2.0
package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Role: differential/analytic cross-checks for the B-spline knot-span search, basis values,
// analytic derivatives, Boehm knot insertion and curve splitting.
// Wiring: Consumes basis.odin (find_span/basis_eval/basis_derivs), knot_ops.odin
// (validate_knot_axis/curve_insert_knot/curve_split) and eval.odin (Curve/curve_eval_derivs).
// Every local symbol is `bkp_`-prefixed so nothing can collide inside package nurbs.

// Sample count per knot vector. 50 parameters per degree is dense enough that a broken span
// search, an off-by-one index base or a missing knot multiplicity shows up immediately.
BKP_SAMPLES :: 50

// f64-optimal central-difference steps. The first difference bottoms out at ~eps^(1/3) ~ 6e-6,
// the second at ~eps^(1/4) ~ 1.2e-4: at h = 1e-6 a second difference is dominated by roundoff
// (eps/h^2 ~ 2.2e-4), which would swamp the 1e-4 accuracy budget the analytic path must meet.
BKP_FD_H1 :: 1e-6
BKP_FD_H2 :: 1e-4

// Refinement/split invariance: knot insertion only re-expresses the same polynomial pieces, so
// every sampled position must agree to roundoff and every sampled tangent to the same order.
BKP_POINT_EPS :: 1e-11
BKP_DERIV_EPS :: 1e-11
// C0/C1 continuity of the two halves at the split point (identical parameterization).
BKP_JOIN_EPS :: 1e-12

// Basis values must never dip below zero (bar the last bit of the recurrence).
BKP_NONNEG_EPS :: 1e-14
// Partition of unity: sum_i N_i(u) == 1 and sum_i N_i'(u) == 0 exactly in exact arithmetic.
BKP_UNITY_EPS :: 1e-13
BKP_UNITY_D1_EPS :: 1e-12

bkp_max_abs_diff :: proc(a, b: [3]f64) -> f64 {
	return max(math.abs(a[0] - b[0]), math.abs(a[1] - b[1]), math.abs(a[2] - b[2]))
}

// Leak gate. Must be called from the outer @(test) *after* the helper that owns every `defer`
// has returned, otherwise the helper's still-live allocations would be reported as leaks.
bkp_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expectf(
		t,
		(len(tracker.allocation_map) == 0),
		"%v allocation(s) leaked from the basis/knot suite",
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		(len(tracker.bad_free_array) == 0),
		"%v mismatched free(s) in the basis/knot suite",
		len(tracker.bad_free_array),
	)
}

// 1) Partition of unity, non-negativity and zero-sum derivatives over the full parameter range.
// `knots` must be a valid clamped vector: len(knots) == n + degree + 1 with knots[0..=p] and
// knots[n..] of multiplicity p+1, and may carry interior repeated knots.
bkp_check_partition :: proc(t: ^testing.T, knots: []f64, degree: int) {
	p := degree
	n := len(knots) - p - 1
	lo := knots[p]
	hi := knots[n]
	if !(hi > lo) {
		testing.expectf(t, false, "p=%v: knot vector has an empty parameter domain", p)
		return
	}
	ders: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	n_buf: [MAX_DEGREE + 1]f64 = ---
	for i in 0 ..< BKP_SAMPLES {
		// Half-sample offset: sweeps interior spans, endpoint spans and repeated knots.
		u := lo + (hi - lo) * ((f64(i) + 0.5) / f64(BKP_SAMPLES))
		spn, err := basis_derivs(knots, p, u, 1, &ders)
		testing.expectf(t, (err == .None), "p=%v u=%v: basis_derivs error %v", p, u, err)
		if err != .None {
			continue
		}
		testing.expectf(
			t,
			(spn >= p && spn <= n - 1),
			"p=%v u=%v: span %v outside [%v, %v]",
			p,
			u,
			spn,
			p,
			n - 1,
		)
		// A2.2 and A2.3 must agree on the degree-0 row.
		_, ev_err := basis_eval(knots, p, u, n_buf[:p + 1])
		testing.expectf(t, (ev_err == .None), "p=%v u=%v: basis_eval error %v", p, u, ev_err)
		if ev_err != .None {
			continue
		}
		sum_n := 0.0
		sum_dn := 0.0
		for j in 0 ..= p {
			val := ders[0][j]
			testing.expectf(
				t,
				(val >= -BKP_NONNEG_EPS),
				"p=%v u=%v: basis N_%v is negative (%v)",
				p,
				u,
				j,
				val,
			)
			testing.expectf(
				t,
				(math.abs(val - n_buf[j]) < BKP_UNITY_EPS),
				"p=%v u=%v j=%v: basis_eval (%v) and basis_derivs (%v) disagree",
				p,
				u,
				j,
				n_buf[j],
				val,
			)
			sum_n += val
			sum_dn += ders[1][j]
		}
		testing.expectf(
			t,
			(math.abs(sum_n - 1.0) < BKP_UNITY_EPS),
			"p=%v u=%v: partition of unity broken (%v)",
			p,
			u,
			sum_n,
		)
		testing.expectf(
			t,
			(math.abs(sum_dn) < BKP_UNITY_D1_EPS),
			"p=%v u=%v: basis derivative sum must vanish (%v)",
			p,
			u,
			sum_dn,
		)
	}
}

// 2) Analytical A2.3 derivatives vs central finite differences of the A2.2 basis values.
// Only span midpoints of non-degenerate, comfortably wide spans are used so `u +- h` stays in
// the very same polynomial piece (otherwise the basis index base and the polynomial change and
// the comparison is meaningless). That is also why the difference of a degree-p basis piece is
// truncation-exact up to p == 3: within one span it is a single polynomial.
bkp_check_derivs_fd :: proc(t: ^testing.T, knots: []f64, degree: int) {
	p := degree
	n := len(knots) - p - 1
	ders: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	n0: [MAX_DEGREE + 1]f64 = ---
	n_p1: [MAX_DEGREE + 1]f64 = ---
	n_m1: [MAX_DEGREE + 1]f64 = ---
	n_p2: [MAX_DEGREE + 1]f64 = ---
	n_m2: [MAX_DEGREE + 1]f64 = ---
	checked := 0
	for spn in p ..< n {
		width := knots[spn + 1] - knots[spn]
		// Repeated knots create zero-width spans, and narrow spans cannot host +-h samples.
		if width <= 1e-2 {
			continue
		}
		u := 0.5 * (knots[spn] + knots[spn + 1])
		_, e0 := basis_eval(knots, p, u, n0[:p + 1])
		_, e1p := basis_eval(knots, p, u + BKP_FD_H1, n_p1[:p + 1])
		_, e1m := basis_eval(knots, p, u - BKP_FD_H1, n_m1[:p + 1])
		_, e2p := basis_eval(knots, p, u + BKP_FD_H2, n_p2[:p + 1])
		_, e2m := basis_eval(knots, p, u - BKP_FD_H2, n_m2[:p + 1])
		testing.expectf(
			t,
			(e0 == .None && e1p == .None && e1m == .None && e2p == .None && e2m == .None),
			"p=%v span=%v u=%v: basis_eval failed (%v/%v/%v/%v/%v)",
			p,
			spn,
			u,
			e0,
			e1p,
			e1m,
			e2p,
			e2m,
		)
		if e0 != .None || e1p != .None || e1m != .None || e2p != .None || e2m != .None {
			continue
		}
		_, derr := basis_derivs(knots, p, u, 2, &ders)
		testing.expectf(t, (derr == .None), "p=%v u=%v: basis_derivs error %v", p, u, derr)
		if derr != .None {
			continue
		}
		checked += 1
		for j in 0 ..= p {
			fd1 := (n_p1[j] - n_m1[j]) / (2.0 * BKP_FD_H1)
			fd2 := (n_p2[j] - 2.0 * n0[j] + n_m2[j]) / (BKP_FD_H2 * BKP_FD_H2)
			testing.expectf(
				t,
				(math.abs(ders[1][j] - fd1) < 1e-6),
				"p=%v u=%v j=%v: 1st derivative %v != finite difference %v",
				p,
				u,
				j,
				ders[1][j],
				fd1,
			)
			testing.expectf(
				t,
				(math.abs(ders[2][j] - fd2) < 1e-4),
				"p=%v u=%v j=%v: 2nd derivative %v != finite difference %v",
				p,
				u,
				j,
				ders[2][j],
				fd2,
			)
		}
	}
	testing.expectf(t, (checked > 0), "p=%v: no interior span wide enough to sample", p)
}

// Rational cubic fixture: non-uniform knots, non-monotone weights, clearly non-planar.
bkp_fixture_curve :: proc(alloc: mem.Allocator) -> Curve {
	knots := make([]f64, 11, alloc)
	ctrl := make([][3]f64, 7, alloc)
	weights := make([]f64, 7, alloc)
	copy(knots, []f64{0, 0, 0, 0, 0.25, 0.5, 0.75, 1, 1, 1, 1})
	copy(
		ctrl,
		[][3]f64{
			{0, 0, 0},
			{1, 2.5, 0.5},
			{2.5, 1.5, 1.2},
			{4, 3, 0.4},
			{5.5, 0.5, -0.6},
			{7, 2, 0.9},
			{8, 0, 0},
		},
	)
	copy(weights, []f64{1, 0.7, 1.9, 0.55, 1.3, 2.4, 1})
	return Curve{
		degree = 3,
		knots = knots,
		ctrl = ctrl,
		weights = weights,
		allocator = alloc,
	}
}

// Samples [lo, hi] of `other` against `ref`: positions and first derivatives must be identical
// because knot insertion/splitting re-expresses the same rational map on the same parameterization.
bkp_expect_curve_matches :: proc(
	t: ^testing.T,
	ref, other: ^Curve,
	lo, hi: f64,
	label: string,
) {
	if !(hi > lo) {
		testing.expectf(t, false, "%s: empty comparison domain [%v, %v]", label, lo, hi)
		return
	}
	for i in 0 ..= BKP_SAMPLES {
		u := lo + (hi - lo) * (f64(i) / f64(BKP_SAMPLES))
		ref_p, ref_d1, _, ref_err := curve_eval_derivs(ref, u)
		oth_p, oth_d1, _, oth_err := curve_eval_derivs(other, u)
		testing.expectf(
			t,
			(ref_err == .None && oth_err == .None),
			"%s: evaluation error at u=%v (%v / %v)",
			label,
			u,
			ref_err,
			oth_err,
		)
		if ref_err != .None || oth_err != .None {
			continue
		}
		dp := bkp_max_abs_diff(ref_p, oth_p)
		dd := bkp_max_abs_diff(ref_d1, oth_d1)
		testing.expectf(
			t,
			(dp < BKP_POINT_EPS),
			"%s: point mismatch %v at u=%v",
			label,
			dp,
			u,
		)
		testing.expectf(
			t,
			(dd < BKP_DERIV_EPS),
			"%s: 1st derivative mismatch %v at u=%v",
			label,
			dd,
			u,
		)
	}
}

// 3) Boehm A5.1 knot insertion (multiplicity 1 and 2) and `curve_split` must be exact no-ops on
// the geometry: same curve, same parameterization, and the two halves must meet C0 (and, since
// splitting is only knot insertion plus a trim, C1) at the split parameter.
bkp_check_boehm_and_split :: proc(t: ^testing.T, alloc: mem.Allocator) {
	c := bkp_fixture_curve(alloc)
	defer curve_destroy(&c)
	testing.expect_value(t, validate_curve_data(&c), Basis_Error.None)
	testing.expect_value(t, c.degree, 3)
	testing.expect_value(t, len(c.ctrl), 7)
	testing.expect_value(t, len(c.knots), len(c.ctrl) + c.degree + 1)
	testing.expect_value(t, len(c.weights), len(c.ctrl))

	lo := c.knots[c.degree]
	hi := c.knots[len(c.ctrl)]
	// Interior, non-knot parameter (0.25 < u < 0.5), so multiplicity starts at 0.
	u_split := 0.375

	for times in 1 ..= 2 {
		ins, ins_err := curve_insert_knot(&c, u_split, times, alloc)
		testing.expectf(
			t,
			(ins_err == .None),
			"inserting %v copy/copies of knot %v failed: %v",
			times,
			u_split,
			ins_err,
		)
		if ins_err != .None {
			continue
		}
		testing.expect_value(t, ins.degree, c.degree)
		testing.expect_value(t, len(ins.ctrl), len(c.ctrl) + times)
		testing.expect_value(t, len(ins.knots), len(ins.ctrl) + ins.degree + 1)
		testing.expect_value(t, len(ins.weights), len(ins.ctrl))
		bkp_expect_curve_matches(t, &c, &ins, lo, hi, "insert")
		curve_destroy(&ins)
	}

	left, right, split_err := curve_split(&c, u_split, alloc)
	testing.expectf(t, (split_err == .None), "curve_split at %v failed: %v", u_split, split_err)
	if split_err != .None {
		return
	}
	defer curve_destroy(&left)
	defer curve_destroy(&right)
	testing.expect_value(t, len(left.knots), len(left.ctrl) + left.degree + 1)
	testing.expect_value(t, len(right.knots), len(right.ctrl) + right.degree + 1)

	// Both halves keep the original parameterization, so compare them on their own sub-domains.
	bkp_expect_curve_matches(t, &c, &left, lo, u_split, "left")
	bkp_expect_curve_matches(t, &c, &right, u_split, hi, "right")

	lp, ld1, _, lerr := curve_eval_derivs(&left, u_split)
	rp, rd1, _, rerr := curve_eval_derivs(&right, u_split)
	testing.expectf(
		t,
		(lerr == .None && rerr == .None),
		"halves must evaluate at the split point (%v / %v)",
		lerr,
		rerr,
	)
	if lerr == .None && rerr == .None {
		d_join := bkp_max_abs_diff(lp, rp)
		d_tan := bkp_max_abs_diff(ld1, rd1)
		testing.expectf(t, (d_join < BKP_JOIN_EPS), "halves must meet C0 at %v (%v)", u_split, d_join)
		testing.expectf(t, (d_tan < BKP_JOIN_EPS), "halves must meet C1 at %v (%v)", u_split, d_tan)

		orig_p, _, _, orig_err := curve_eval_derivs(&c, u_split)
		testing.expect_value(t, orig_err, Basis_Error.None)
		if orig_err == .None {
			testing.expectf(
				t,
				(bkp_max_abs_diff(lp, orig_p) < BKP_JOIN_EPS),
				"split point must sit on the original curve (%v)",
				bkp_max_abs_diff(lp, orig_p),
			)
		}
	}
}

// 4) Degenerate/mismatched inputs must produce typed errors, never silent corruption, and must
// not allocate anything on the way out.
bkp_check_guards :: proc(t: ^testing.T, alloc: mem.Allocator) {
	ders: [MAX_DERIV + 1][MAX_DEGREE + 1]f64 = ---
	n_buf: [MAX_DEGREE + 1]f64 = ---

	// [B405]-style zero-span vector: one knot value repeated everywhere, so every span has zero
	// width and the parameter domain collapses.
	zero_knots := [?]f64{0.5, 0.5, 0.5, 0.5, 0.5, 0.5}
	testing.expect_value(
		t,
		validate_knot_axis(zero_knots[:], 2, 3),
		Basis_Error.Degenerate_Span,
	)

	// Over-clamped ends (extra repeated knots) are still a legal partition of unity, and the span
	// search must never hand back a zero-width span.
	over_knots := [?]f64{0, 0, 0, 0, 0, 0.5, 1, 1, 1, 1, 1}
	spn, over_err := basis_eval(over_knots[:], 3, 1.0, n_buf[:4])
	testing.expectf(t, (over_err == .None), "over-clamped basis must evaluate: %v", over_err)
	if over_err == .None {
		testing.expectf(
			t,
			(over_knots[spn + 1] > over_knots[spn]),
			"over-clamped span %v must have positive width",
			spn,
		)
		sum := 0.0
		for j in 0 ..= 3 {
			sum += n_buf[j]
		}
		testing.expectf(
			t,
			(math.abs(sum - 1.0) < BKP_UNITY_EPS),
			"over-clamped basis must partition unity (%v)",
			sum,
		)
	}

	// Out-of-range degrees are rejected by every entry point that takes one.
	ok_knots := [?]f64{0, 0, 0.5, 1, 1}
	testing.expect_value(t, validate_knot_axis(ok_knots[:], -1, 2), Basis_Error.Invalid_Degree)
	testing.expect_value(
		t,
		validate_knot_axis(ok_knots[:], MAX_DEGREE + 1, 2),
		Basis_Error.Invalid_Degree,
	)
	_, span_deg_err := find_span(ok_knots[:], MAX_DEGREE + 1, 0.5)
	testing.expect_value(t, span_deg_err, Basis_Error.Invalid_Degree)
	too_small: [1]f64
	_, out_err := basis_eval(ok_knots[:], 1, 0.5, too_small[:])
	testing.expect_value(t, out_err, Basis_Error.Invalid_Degree)
	_, nil_err := basis_derivs(ok_knots[:], 1, 0.5, 1, nil)
	testing.expect_value(t, nil_err, Basis_Error.Invalid_Degree)

	// Structurally impossible knot vectors are reported as Invalid_Knots.
	short_knots := [?]f64{0, 0, 1, 1}
	_, short_err := basis_derivs(short_knots[:], 3, 0.5, 1, &ders)
	testing.expect_value(t, short_err, Basis_Error.Invalid_Knots)
	_, find_short_err := find_span(short_knots[:], 3, 0.5)
	testing.expect_value(t, find_short_err, Basis_Error.Invalid_Knots)

	// Mismatched control-point count: 9 knots with degree 3 imply 5 basis functions, not 4.
	bad := Curve{
		degree = 3,
		knots = make([]f64, 9, alloc),
		ctrl = make([][3]f64, 4, alloc),
		allocator = alloc,
	}
	defer curve_destroy(&bad)
	copy(bad.knots, []f64{0, 0, 0, 0, 0.5, 1, 1, 1, 1})
	testing.expect_value(t, validate_curve_data(&bad), Basis_Error.Invalid_Knots)
	_, bad_ins := curve_insert_knot(&bad, 0.5, 1, alloc)
	testing.expect_value(t, bad_ins, Basis_Error.Invalid_Knots)
	_, _, bad_split := curve_split(&bad, 0.5, alloc)
	testing.expect_value(t, bad_split, Basis_Error.Invalid_Knots)
	_, bad_eval := curve_eval(&bad, 0.5)
	testing.expect_value(t, bad_eval, Basis_Error.Invalid_Knots)

	// A weights row that is neither empty (polynomial) nor one-per-control is rejected too.
	bad.weights = make([]f64, 3, alloc)
	testing.expect_value(t, validate_curve_data(&bad), Basis_Error.Invalid_Knots)
	_, bad_w_eval := curve_eval(&bad, 0.5)
	testing.expect_value(t, bad_w_eval, Basis_Error.Invalid_Knots)

	// A curve whose whole support collapses is refused before any allocation happens.
	flat := Curve{
		degree = 1,
		knots = make([]f64, 5, alloc),
		ctrl = make([][3]f64, 3, alloc),
		allocator = alloc,
	}
	defer curve_destroy(&flat)
	copy(flat.knots, []f64{0.25, 0.25, 0.25, 0.25, 0.25})
	testing.expect_value(t, validate_curve_data(&flat), Basis_Error.Degenerate_Span)
	_, flat_ins := curve_insert_knot(&flat, 0.25, 1, alloc)
	testing.expect_value(t, flat_ins, Basis_Error.Degenerate_Span)
}

@(test)
test_bkp_basis_partition_of_unity_and_nonnegativity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	// The A2.2/A2.3 kernels are documented as zero-heap: install the tracker as the ambient
	// allocator so any future allocation on the hot path surfaces as a leak below.
	previous := context.allocator
	context.allocator = alloc
	{
		// Clamped non-uniform vectors; degrees 2 and 3 carry interior repeated knots.
		kn1 := [?]f64{0, 0, 0.25, 0.6, 1, 1}
		kn2 := [?]f64{0, 0, 0, 0.3, 0.3, 0.7, 1, 1, 1}
		kn3 := [?]f64{0, 0, 0, 0, 0.2, 0.4, 0.4, 0.4, 0.8, 1, 1, 1, 1}
		kn4 := [?]f64{0, 0, 0, 0, 0, 0.15, 0.35, 0.35, 0.6, 0.85, 0.85, 1, 1, 1, 1, 1}
		bkp_check_partition(t, kn1[:], 1)
		bkp_check_partition(t, kn2[:], 2)
		bkp_check_partition(t, kn3[:], 3)
		bkp_check_partition(t, kn4[:], 4)
	}
	context.allocator = previous
	bkp_expect_no_leaks(t, &tracker)
}

@(test)
test_bkp_basis_derivs_finite_difference_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	previous := context.allocator
	context.allocator = alloc
	{
		kn1 := [?]f64{0, 0, 0.25, 0.6, 1, 1}
		kn2 := [?]f64{0, 0, 0, 0.3, 0.3, 0.7, 1, 1, 1}
		kn3 := [?]f64{0, 0, 0, 0, 0.2, 0.4, 0.4, 0.4, 0.8, 1, 1, 1, 1}
		bkp_check_derivs_fd(t, kn1[:], 1)
		bkp_check_derivs_fd(t, kn2[:], 2)
		bkp_check_derivs_fd(t, kn3[:], 3)
	}
	context.allocator = previous
	bkp_expect_no_leaks(t, &tracker)
}

@(test)
test_bkp_boehm_knot_insert_and_split_exact_invariance :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	bkp_check_boehm_and_split(t, alloc)
	// The helper owns and frees the fixture, both insert results and both halves via `defer`.
	bkp_expect_no_leaks(t, &tracker)
}

@(test)
test_bkp_basis_and_knot_degenerate_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	bkp_check_guards(t, alloc)
	// Rejected inputs must not allocate at all, and the accepted fixtures are freed by the helper.
	bkp_expect_no_leaks(t, &tracker)
}
