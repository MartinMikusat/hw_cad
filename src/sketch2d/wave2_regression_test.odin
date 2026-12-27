package sketch2d

import "core:math"
import "core:testing"

// Role: Regression tests for Wave 2 accuracy & safety fixes across solver.odin, spec.odin,
//       and multi_loop.odin.

@(test)
test_w2_solver_rejects_negative_distance_and_radius :: proc(t: ^testing.T) {
	s: Solver_System
	solver_init(&s)
	defer solver_destroy(&s)
	p0 := solver_add_point(&s, 0, 0, true)
	p1 := solver_add_point(&s, 10, 0)
	solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = p0, p1 = p1, value = -5.0})
	r1 := solver_solve(&s)
	testing.expect_value(t, r1.status, Solver_Status.Invalid_Input)

	s2: Solver_System
	solver_init(&s2)
	defer solver_destroy(&s2)
	c0 := solver_add_circle(&s2, solver_add_point(&s2, 0, 0, true), 5.0)
	solver_add_constraint(&s2, Solver_Constraint{kind = .Radius, circle0 = c0, value = -2.0})
	r2 := solver_solve(&s2)
	testing.expect_value(t, r2.status, Solver_Status.Invalid_Input)
}

@(test)
test_w2_solver_angle_wraps_across_pi :: proc(t: ^testing.T) {
	s: Solver_System
	solver_init(&s)
	defer solver_destroy(&s)
	o := solver_add_point(&s, 0, 0, true)
	a := solver_add_point(&s, 10, 0, true)
	// Start slightly below -PI (-3.0 rad ≈ -172 deg) with target +PI (+180 deg).
	b := solver_add_point(&s, -10, -0.5)
	l0 := solver_add_line(&s, o, a)
	l1 := solver_add_line(&s, o, b)
	solver_add_constraint(&s, Solver_Constraint{kind = .Angle, line0 = l0, line1 = l1, value = math.PI})
	solver_add_constraint(&s, Solver_Constraint{kind = .Distance_PP, p0 = o, p1 = b, value = 10.0})
	res := solver_solve(&s)
	testing.expect(t, res.converged, "angle near ±PI branch cut must converge cleanly")
	testing.expect(t, res.iters <= 15, "wrapped angle must converge quickly without wild rotation")
}

@(test)
test_w2_spec_rejects_dup_fixed_self_constraint_and_neg_dist :: proc(t: ^testing.T) {
	// Duplicate agreeing fixed on an initially free point must not emit a duplicate row (DOF stays 0).
	dup_spec := "point p 1 2\nfixed p 1 2\nfixed p 1 2\n"
	s1: Solver_System
	err1, ok1 := parse_sketch_spec(dup_spec, &s1)
	defer solver_destroy(&s1)
	defer if !ok1 { delete(err1.message) }
	testing.expect(t, ok1, "agreeing duplicate fixed directive must parse without error")
	testing.expect_value(t, len(s1.constraints), 1)

	// Conflicting duplicate fixed on an initially free point must fail parse.
	dup_conflict := "point p 1 2\nfixed p 1 2\nfixed p 3 4\n"
	s1b: Solver_System
	err1b, ok1b := parse_sketch_spec(dup_conflict, &s1b)
	defer solver_destroy(&s1b)
	defer if !ok1b { delete(err1b.message) }
	testing.expect(t, !ok1b, "conflicting duplicate fixed directive must fail parse")

	// Self-parallel line must fail parse.
	self_par := "point a 0 0 fixed\npoint b 1 0\nline l a b\nparallel l l\n"
	s2: Solver_System
	err2, ok2 := parse_sketch_spec(self_par, &s2)
	defer solver_destroy(&s2)
	defer if !ok2 { delete(err2.message) }
	testing.expect(t, !ok2, "parallel l l must fail parse")

	// Negative distance must fail parse.
	neg_d := "point a 0 0 fixed\npoint b 5 0\ndistance a b -3\n"
	s3: Solver_System
	err3, ok3 := parse_sketch_spec(neg_d, &s3)
	defer solver_destroy(&s3)
	defer if !ok3 { delete(err3.message) }
	testing.expect(t, !ok3, "negative distance must fail parse")
}

@(test)
test_w2_multi_loop_rejects_escaping_overlapping_and_nested_holes :: proc(t: ^testing.T) {
	// Outer 20x20 box + circle centered inside at (10,10) with radius 15 (escapes outer!).
	esc_spec := `
point p0 0 0 fixed
point p1 20 0 fixed
point p2 20 20 fixed
point p3 0 20 fixed
line l0 p0 p1
line l1 p1 p2
line l2 p2 p3
line l3 p3 p0
point c0 10 10 fixed
circle h0 c0 15 fixed_r
`
	s1: Solver_System
	err1, ok1 := parse_sketch_spec(esc_spec, &s1)
	defer solver_destroy(&s1)
	defer if !ok1 { delete(err1.message) }
	testing.expect(t, ok1, "escaping circle spec must parse")
	r1, m1, tok1 := extract_multi_loop(&s1)
	defer multi_loop_destroy(&r1)
	defer if !tok1 { delete(m1) }
	testing.expect(t, !tok1, "circle hole escaping outer contour must be rejected")

	// Two overlapping circles inside a 100x100 box.
	ov_spec := `
point p0 0 0 fixed
point p1 100 0 fixed
point p2 100 100 fixed
point p3 0 100 fixed
line l0 p0 p1
line l1 p1 p2
line l2 p2 p3
line l3 p3 p0
point c0 40 50 fixed
point c1 50 50 fixed
circle h0 c0 10 fixed_r
circle h1 c1 10 fixed_r
`
	s2: Solver_System
	err2, ok2 := parse_sketch_spec(ov_spec, &s2)
	defer solver_destroy(&s2)
	defer if !ok2 { delete(err2.message) }
	testing.expect(t, ok2, "overlapping circles spec must parse")
	r2, m2, tok2 := extract_multi_loop(&s2)
	defer multi_loop_destroy(&r2)
	defer if !tok2 { delete(m2) }
	testing.expect(t, !tok2, "overlapping hole circles must be rejected")

	// Depth-2 island: 100x100 outer, 60x60 hole loop, 20x20 island inside the hole.
	nest_spec := `
point a0 0 0 fixed
point a1 100 0 fixed
point a2 100 100 fixed
point a3 0 100 fixed
line la0 a0 a1
line la1 a1 a2
line la2 a2 a3
line la3 a3 a0
point b0 20 20 fixed
point b1 80 20 fixed
point b2 80 80 fixed
point b3 20 80 fixed
line lb0 b0 b1
line lb1 b1 b2
line lb2 b2 b3
line lb3 b3 b0
point c0 40 40 fixed
point c1 60 40 fixed
point c2 60 60 fixed
point c3 40 60 fixed
line lc0 c0 c1
line lc1 c1 c2
line lc2 c2 c3
line lc3 c3 c0
`
	s3: Solver_System
	err3, ok3 := parse_sketch_spec(nest_spec, &s3)
	defer solver_destroy(&s3)
	defer if !ok3 { delete(err3.message) }
	testing.expect(t, ok3, "nested island spec must parse")
	r3, m3, tok3 := extract_multi_loop(&s3)
	defer multi_loop_destroy(&r3)
	defer if !tok3 { delete(m3) }
	testing.expect(t, !tok3, "depth-2 island inside a hole must be rejected instead of double-subtracted")
}
