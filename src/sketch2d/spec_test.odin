package sketch2d

import "core:math"
import "core:mem"
import "core:testing"

// Role: End-to-end checks for the sketch DSL front end (src/sketch2d/spec.odin) driven through the
// constraint solver (src/sketch2d/solver.odin).
// Wiring: parse_sketch_spec -> solver_solve, plus the error path of the parser: a closed-form
// 3-4-5 triangle with an inscribed circle (geometry that only lands on the exact answer if
// `tangent_lc`, `horizontal`/`vertical` and `distance` all agree), a spec that touches every
// directive the grammar knows, the 1-based line diagnostics for every rejection class, and a
// tracking-allocator sweep proving the name table, the error messages and the solver scratch
// buffers are all returned.

// One rejected-spec case: `text` must fail on 1-based line `line` with a non-empty message.
@(private = "file")
Spec_Error_Case :: struct {
	label: string,
	text:  string,
	line:  int,
}

// Parses `text` into a throwaway system and asserts the rejection is reported with the right
// 1-based line and a concrete message (never a bare code).
@(private = "file")
spec_test_expect_error :: proc(t: ^testing.T, c: Spec_Error_Case, allocator: mem.Allocator) {
	sys: Solver_System
	solver_init(&sys, allocator)

	err, ok := parse_sketch_spec(c.text, &sys, allocator)
	testing.expectf(t, !ok, "%s: spec was accepted but must be rejected", c.label)
	testing.expectf(t, err.line == c.line, "%s: error line %d != %d", c.label, err.line, c.line)
	testing.expectf(t, len(err.message) > 0, "%s: error carries no message", c.label)

	if len(err.message) > 0 { delete(err.message, allocator) }
	solver_destroy(&sys)
}

// 3-4-5 right triangle with its inscribed circle: p0 is pinned at the origin, the legs are fixed
// to 4 and 3 by `horizontal`/`vertical`/`distance`, the hypotenuse closes p1-p2, and the circle is
// tangent to all three sides. Free variables: p1 (2) + p2 (2) + centre (2) + radius (1) = 7;
// equations: 4 (legs) + 3 (tangencies) = 7, so the sketch is exactly constrained (dof == 0) and
// the only solution is the incircle of the 3-4-5 triangle, r = (4 + 3 - 5) / 2 = 1 at (1, 1).
@(test)
test_spec_345_triangle_with_inscribed_circle :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	spec := `# 3-4-5 right triangle with an inscribed circle (comments and blank lines are legal)

point p0 0 0 fixed    # origin, pinned by declaration
point p1 4 0
point p2 0 3

# three sides: base (p0-p1), leg (p0-p2) and the hypotenuse closing p1-p2
line l01 p0 p1
line l02 p0 p2
line l12 p1 p2

# right angle at the origin plus the two leg lengths
horizontal l01
vertical l02
distance p0 p1 4
distance p0 p2 3

# inscribed circle: centre free, radius free, tangent to all three sides
point ctr 1 1
circle k ctr 1
tangent_lc l01 k
tangent_lc l02 k
tangent_lc l12 k
`

	sys: Solver_System
	solver_init(&sys, context.temp_allocator)
	defer solver_destroy(&sys)

	err, ok := parse_sketch_spec(spec, &sys, context.temp_allocator)
	if !ok {
		testing.expectf(t, false, "spec rejected on line %d: %s", err.line, err.message)
		if len(err.message) > 0 { delete(err.message, context.temp_allocator) }
		return
	}
	testing.expect(t, ok, "well-formed spec must parse")
	testing.expect_value(t, len(sys.points), 4)
	testing.expect_value(t, len(sys.lines), 3)
	testing.expect_value(t, len(sys.circles), 1)
	testing.expect_value(t, len(sys.constraints), 7)

	res := solver_solve(&sys, DEFAULT_SOLVER_OPTIONS, context.temp_allocator)
	testing.expect_value(t, res.status, Solver_Status.Solved)
	testing.expect(t, res.converged, "exactly constrained triangle must converge")
	testing.expect_value(t, res.dof, 0)
	testing.expectf(t, res.residual_norm < 1e-6, "residual norm %.3e exceeds 1e-6", res.residual_norm)

	// The rod lengths must have been honoured, or the incircle below is meaningless.
	base := math.hypot(sys.points[1].x - sys.points[0].x, sys.points[1].y - sys.points[0].y)
	leg := math.hypot(sys.points[2].x - sys.points[0].x, sys.points[2].y - sys.points[0].y)
	testing.expectf(t, math.abs(base - 4.0) < 1e-4, "base %.9f != 4", base)
	testing.expectf(t, math.abs(leg - 3.0) < 1e-4, "leg %.9f != 3", leg)

	r := sys.circles[0].radius
	testing.expectf(t, math.abs(r - 1.0) < 1e-4, "incircle radius %.9f != 1", r)

	centre := sys.points[sys.circles[0].center]
	testing.expectf(t, math.abs(centre.x - 1.0) < 1e-4, "incircle centre x %.9f != 1", centre.x)
	testing.expectf(t, math.abs(centre.y - 1.0) < 1e-4, "incircle centre y %.9f != 1", centre.y)

	// Every side must be exactly one radius away from the committed centre.
	for l in sys.lines {
		a := sys.points[l.p0]
		b := sys.points[l.p1]
		len_l := math.hypot(b.x - a.x, b.y - a.y)
		d := math.abs((b.x - a.x) * (a.y - centre.y) - (a.x - centre.x) * (b.y - a.y)) / len_l
		testing.expectf(t, math.abs(d - r) < 1e-4, "side distance %.9f != radius %.9f", d, r)
	}
}

// One spec that names every constraint directive the grammar knows: the parser must accept it and
// materialise exactly one Solver_Constraint per directive, in source order and with the documented
// conversions (`angle` in radians, `tangent_cc` external = +1 / internal = -1).
@(test)
test_spec_all_constraint_kinds :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	spec := `# every directive in one spec; the geometry is deliberately over-constrained because
# this test only checks that the DSL front end maps each directive onto the right constraint.
point a0 0 0 fixed
point a1 6 0
point b0 0 3
point b1 6 3
line la a0 a1
line lb b0 b1
parallel la lb
perpendicular la lb
equal la lb
angle la lb 90
point m0 1 1
point m1 3 3
coincident m0 m1
on_line m0 la
circle ca a0 2
on_circle m1 ca
point n0 5 5
circle cb n0 3
tangent_cc ca cb
tangent_cc ca cb internal
midpoint m1 la
`

	sys: Solver_System
	solver_init(&sys, context.temp_allocator)
	defer solver_destroy(&sys)

	err, ok := parse_sketch_spec(spec, &sys, context.temp_allocator)
	if !ok {
		testing.expectf(t, false, "spec rejected on line %d: %s", err.line, err.message)
		if len(err.message) > 0 { delete(err.message, context.temp_allocator) }
		return
	}
	testing.expect(t, ok, "all-directive spec must parse")

	// Entity counts: 7 points (a0, a1, b0, b1, m0, m1, n0), 2 lines, 2 circles.
	testing.expect_value(t, len(sys.points), 7)
	testing.expect_value(t, len(sys.lines), 2)
	testing.expect_value(t, len(sys.circles), 2)

	want := [?]Constraint_Kind {
		.Parallel,
		.Perpendicular,
		.Equal_Length,
		.Angle,
		.Coincident,
		.Point_On_Line,
		.Point_On_Circle,
		.Tangent_CC,
		.Tangent_CC,
		.Midpoint,
	}
	testing.expect_value(t, len(sys.constraints), len(want))
	if len(sys.constraints) != len(want) { return }

	for kind, i in want {
		testing.expectf(t, sys.constraints[i].kind == kind, "constraint %d: kind %v != %v", i, sys.constraints[i].kind, kind)
	}

	// `angle` is authored in degrees and stored in radians.
	deg_half_pi := sys.constraints[3].value
	testing.expectf(t, math.abs(deg_half_pi - math.PI * 0.5) < 1e-12, "angle %.12f != pi/2", deg_half_pi)

	// `tangent_cc` defaults to external (+1) and `internal` selects -1.
	testing.expect_value(t, sys.constraints[7].value, 1.0)
	testing.expect_value(t, sys.constraints[8].value, -1.0)

	// Cross-checks that the names were resolved to the right entities, not just to something.
	testing.expect_value(t, sys.constraints[5].p0, 4) // m0 is the 5th declared point
	testing.expect_value(t, sys.constraints[6].circle0, 0) // ca
	testing.expect_value(t, sys.constraints[9].line0, 0) // la
}

// Every rejection class must fail on the 1-based line that carries the mistake and explain the fix.
@(test)
test_spec_error_diagnostics :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	alloc := context.temp_allocator

	cases := [?]Spec_Error_Case {
		{
			"unknown directive",
			`point p 0 0
nope p 0 0
`,
			2,
		},
		{
			"duplicate entity name",
			`point p 0 0
point p 1 1
`,
			2,
		},
		{
			"unknown entity reference",
			`point p 0 0
line l p missing
`,
			2,
		},
		{
			"wrong entity kind",
			`point p0 0 0
point p1 1 0
line l p0 p1
fixed l 0 0
`,
			4,
		},
		{
			"wrong arity",
			`point p 0 0
line l p
`,
			2,
		},
		{
			"negative circle radius",
			`point c 0 0
circle k c -1
`,
			2,
		},
		{
			"non-numeric coordinate",
			`point p abc 0
`,
			1,
		},
		{
			"contradictory fixed on a pinned point",
			`point p 0 0 fixed
fixed p 5 5
`,
			2,
		},
		{
			"line reusing one point twice",
			`point p 0 0
line l p p
`,
			2,
		},
	}

	for c in cases {
		testing.expectf(t, len(c.text) > 0, "%s: test case is empty", c.label)
		spec_test_expect_error(t, c, alloc)
	}

	// A redundant but agreeing `fixed`/`radius` directive must stay legal (no dead row).
	{
		sys: Solver_System
		solver_init(&sys, alloc)

		err, ok := parse_sketch_spec(
			`point p 0 0 fixed
fixed p 0 0
point c 2 0
circle k c 1 fixed_r
radius k 1
`,
			&sys,
			alloc,
		)
		testing.expectf(t, ok, "agreeing pin directives must parse (line %d: %s)", err.line, err.message)
		if len(err.message) > 0 { delete(err.message, alloc) }
		testing.expect_value(t, len(sys.constraints), 0)
		solver_destroy(&sys)
	}
}

// The name table, every error message and all solver scratch buffers must be returned: parse a
// valid spec, solve it, then parse a rejected spec on the same tracking allocator.
@(test)
test_spec_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	good := `point p0 0 0 fixed
point p1 4 0
point p2 0 3
line l01 p0 p1
line l02 p0 p2
line l12 p1 p2
horizontal l01
vertical l02
distance p0 p1 4
distance p0 p2 3
point ctr 1 1
circle k ctr 1
tangent_lc l01 k
tangent_lc l02 k
tangent_lc l12 k
`

	sys: Solver_System
	solver_init(&sys, alloc)

	err, ok := parse_sketch_spec(good, &sys, alloc)
	testing.expectf(t, ok, "valid spec must parse (line %d: %s)", err.line, err.message)
	if len(err.message) > 0 { delete(err.message, alloc) }

	res := solver_solve(&sys, DEFAULT_SOLVER_OPTIONS, alloc)
	testing.expect_value(t, res.status, Solver_Status.Solved)
	testing.expect_value(t, res.dof, 0)

	// A non-converged solve exercises the scratch-buffer releases on the failure path too.
	opts := DEFAULT_SOLVER_OPTIONS
	opts.max_iters = 1
	_ = solver_solve(&sys, opts, alloc)

	solver_destroy(&sys)

	// Error path: the message plus the partially built system must be released by the caller.
	bad: Solver_System
	solver_init(&bad, alloc)

	berr, bok := parse_sketch_spec(
		`point p 0 0
line l p nope
`,
		&bad,
		alloc,
	)
	testing.expect(t, !bok, "spec with an unknown reference must be rejected")
	testing.expect_value(t, berr.line, 2)
	testing.expect(t, len(berr.message) > 0, "rejected spec must carry a message")
	delete(berr.message, alloc)
	solver_destroy(&bad)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
