package sketch2d

import "core:math"
import "core:mem"

// Role: 2D geometric constraint solver for parametric sketches.
// Wiring: Damped Gauss-Newton / Levenberg-Marquardt over a dense normal-equation system with
// exact analytical Jacobians (no finite differences). Points contribute (x, y) free variables
// unless `fixed`, circles contribute `radius` unless `fixed_r`; every constraint emits a fixed
// number of residual rows, so `dof = free_vars - constraint_eqs` is exact and cheap.
//
// A `Fixed_Point` row on an already-`fixed` point keeps its two equations (it can only be
// satisfied if the coordinates agree), which is what makes redundant-but-compatible constraint
// sets report `dof < 0` instead of silently shrinking the system.

Solver_Point :: struct {
	x:     f64,
	y:     f64,
	fixed: bool,
}

Solver_Line :: struct {
	p0: int, // index into points
	p1: int, // index into points
}

Solver_Circle :: struct {
	center:  int, // index into points
	radius:  f64,
	fixed_r: bool,
}

Constraint_Kind :: enum u8 {
	Fixed_Point,     // p0 = (value, value2)
	Coincident,      // p0 == p1 (2 eqs)
	Horizontal,      // line0.p0.y == line0.p1.y (1 eq)
	Vertical,        // line0.p0.x == line0.p1.x (1 eq)
	Distance_PP,     // |p1 - p0| == value (1 eq)
	Parallel,        // cross(l0, l1) == 0 (1 eq)
	Perpendicular,   // dot(l0, l1) == 0 (1 eq)
	Equal_Length,    // |l0| == |l1| (1 eq)
	Angle,           // angle between l0 and l1 == value (radians, 1 eq)
	Radius,          // circle0.radius == value (1 eq)
	Point_On_Line,   // p0 lies on line0 (1 eq)
	Point_On_Circle, // |p0 - c0.center| == c0.radius (1 eq)
	Tangent_LC,      // dist(c0.center, line0) == c0.radius (1 eq)
	Tangent_CC,      // |c1.center - c0.center| == c0.r + c1.r (value >= 0 external; value < 0 internal |r0-r1|) (1 eq)
	Midpoint,        // p0 == (line0.p0 + line0.p1)/2 (2 eqs)
}

Solver_Constraint :: struct {
	kind:    Constraint_Kind,
	p0:      int,
	p1:      int,
	line0:   int,
	line1:   int,
	circle0: int,
	circle1: int,
	value:   f64,
	value2:  f64,
}

Solver_System :: struct {
	points:      [dynamic]Solver_Point,
	lines:       [dynamic]Solver_Line,
	circles:     [dynamic]Solver_Circle,
	constraints: [dynamic]Solver_Constraint,
	allocator:   mem.Allocator,
}

Solver_Status :: enum u8 {
	Solved,
	Underconstrained,
	Overconstrained,
	Inconsistent,
	Invalid_Input,
}

Solver_Options :: struct {
	max_iters: int, // default 80
	tol:       f64, // residual norm tolerance, default 1e-8
	damping:   f64, // initial LM damping, default 1e-3
}

DEFAULT_SOLVER_OPTIONS :: Solver_Options {
	max_iters = 80,
	tol       = 1e-8,
	damping   = 1e-3,
}

Solver_Result :: struct {
	status:        Solver_Status,
	converged:     bool,
	iters:         int,
	residual_norm: f64,
	dof:           int, // free_vars - constraint_eqs
	err_msg:       string,
}

// Minimum radius kept during trial steps: a zero radius makes every tangency/on-circle
// residual collapse to a 0/0 direction and poisons the whole normal matrix with NaN.
RADIUS_MIN :: 1e-6
DIR_EPS :: 1e-12
LAMBDA_MIN :: 1e-12
LAMBDA_MAX :: 1e12
STEP_EPS :: 1e-13

// ---------------------------------------------------------------------------------------------
// Public construction API
// ---------------------------------------------------------------------------------------------

solver_init :: proc(s: ^Solver_System, allocator := context.allocator) {
	if s == nil { return }
	s^ = Solver_System {
		allocator = allocator,
	}
	s.points = make([dynamic]Solver_Point, 0, 8, allocator)
	s.lines = make([dynamic]Solver_Line, 0, 8, allocator)
	s.circles = make([dynamic]Solver_Circle, 0, 4, allocator)
	s.constraints = make([dynamic]Solver_Constraint, 0, 8, allocator)
}

solver_destroy :: proc(s: ^Solver_System) {
	if s == nil { return }
	delete(s.points)
	delete(s.lines)
	delete(s.circles)
	delete(s.constraints)
	s^ = Solver_System{}
}

solver_add_point :: proc(s: ^Solver_System, x, y: f64, fixed := false) -> int {
	if s == nil { return -1 }
	append(&s.points, Solver_Point{x = x, y = y, fixed = fixed})
	return len(s.points) - 1
}

solver_add_line :: proc(s: ^Solver_System, p0, p1: int) -> int {
	if s == nil { return -1 }
	append(&s.lines, Solver_Line{p0 = p0, p1 = p1})
	return len(s.lines) - 1
}

solver_add_circle :: proc(s: ^Solver_System, center: int, radius: f64, fixed_r := false) -> int {
	if s == nil { return -1 }
	append(&s.circles, Solver_Circle{center = center, radius = radius, fixed_r = fixed_r})
	return len(s.circles) - 1
}

solver_add_constraint :: proc(s: ^Solver_System, c: Solver_Constraint) -> int {
	if s == nil { return -1 }
	append(&s.constraints, c)
	return len(s.constraints) - 1
}

// ---------------------------------------------------------------------------------------------
// Validation
// ---------------------------------------------------------------------------------------------

@(private = "file")
in_range :: proc(i, n: int) -> bool {
	return i >= 0 && i < n
}

@(private = "file")
all_finite :: proc(values: ..f64) -> bool {
	for v in values {
		if !mm_finite(v) { return false }
	}
	return true
}

@(private = "file")
validate_constraint :: proc(c: Solver_Constraint, np, nl, nc: int) -> string {
	switch c.kind {
	case .Fixed_Point:
		if !in_range(c.p0, np) { return "solver: Fixed_Point point index out of range" }
		if !all_finite(c.value, c.value2) { return "solver: Fixed_Point target is not finite" }
	case .Coincident:
		if !in_range(c.p0, np) || !in_range(c.p1, np) { return "solver: Coincident point index out of range" }
		if c.p0 == c.p1 { return "solver: Coincident of a point with itself" }
	case .Horizontal, .Vertical:
		if !in_range(c.line0, nl) { return "solver: Horizontal/Vertical line index out of range" }
	case .Distance_PP:
		if !in_range(c.p0, np) || !in_range(c.p1, np) { return "solver: Distance_PP point index out of range" }
		if !all_finite(c.value) { return "solver: Distance_PP distance is not finite" }
		if c.value < 0 { return "solver: Distance_PP distance must be non-negative" }
		if c.p0 == c.p1 { return "solver: Distance_PP of a point with itself" }
	case .Parallel, .Perpendicular, .Equal_Length, .Angle:
		if !in_range(c.line0, nl) || !in_range(c.line1, nl) {
			return "solver: two-line constraint line index out of range"
		}
		if !all_finite(c.value) { return "solver: two-line constraint value is not finite" }
		if c.line0 == c.line1 { return "solver: two-line constraint references the same line twice" }
	case .Radius:
		if !in_range(c.circle0, nc) { return "solver: Radius circle index out of range" }
		if !all_finite(c.value) { return "solver: Radius value is not finite" }
		if c.value < 0 { return "solver: Radius value must be non-negative" }
	case .Point_On_Line:
		if !in_range(c.p0, np) { return "solver: Point_On_Line point index out of range" }
		if !in_range(c.line0, nl) { return "solver: Point_On_Line line index out of range" }
	case .Point_On_Circle:
		if !in_range(c.p0, np) { return "solver: Point_On_Circle point index out of range" }
		if !in_range(c.circle0, nc) { return "solver: Point_On_Circle circle index out of range" }
	case .Tangent_LC:
		if !in_range(c.line0, nl) { return "solver: Tangent_LC line index out of range" }
		if !in_range(c.circle0, nc) { return "solver: Tangent_LC circle index out of range" }
	case .Tangent_CC:
		if !in_range(c.circle0, nc) || !in_range(c.circle1, nc) {
			return "solver: Tangent_CC circle index out of range"
		}
		if !all_finite(c.value) { return "solver: Tangent_CC value is not finite" }
		if c.circle0 == c.circle1 { return "solver: Tangent_CC references the same circle twice" }
	case .Midpoint:
		if !in_range(c.p0, np) { return "solver: Midpoint point index out of range" }
		if !in_range(c.line0, nl) { return "solver: Midpoint line index out of range" }
	case:
		return "solver: unknown constraint kind"
	}
	return ""
}

@(private = "file")
validate_system :: proc(s: ^Solver_System) -> (bool, string) {
	np := len(s.points)
	nl := len(s.lines)
	nc := len(s.circles)
	for p in s.points {
		if !all_finite(p.x, p.y) { return false, "solver: point coordinate is not finite" }
	}
	for c in s.circles {
		if !in_range(c.center, np) { return false, "solver: circle center point index out of range" }
		if !all_finite(c.radius) { return false, "solver: circle radius is not finite" }
	}
	for l in s.lines {
		if !in_range(l.p0, np) || !in_range(l.p1, np) {
			return false, "solver: line point index out of range"
		}
		if l.p0 == l.p1 { return false, "solver: line endpoints are the same point" }
	}
	for c in s.constraints {
		if msg := validate_constraint(c, np, nl, nc); msg != "" { return false, msg }
	}
	return true, ""
}

@(private = "file")
eq_count :: proc(kind: Constraint_Kind) -> int {
	switch kind {
	case .Fixed_Point:
		return 2
	case .Coincident:
		return 2
	case .Midpoint:
		return 2
	case .Horizontal, .Vertical, .Distance_PP, .Parallel, .Perpendicular, .Equal_Length, .Angle, .Radius, .Point_On_Line, .Point_On_Circle, .Tangent_LC, .Tangent_CC:
		return 1
	}
	return 0
}

// ---------------------------------------------------------------------------------------------
// Residual / analytical Jacobian evaluation
// ---------------------------------------------------------------------------------------------

@(private = "file")
Eval_Ctx :: struct {
	xs, ys, rs: []f64,
	lines:      []Solver_Line,
	circles:    []Solver_Circle,
	pvar, cvar: []int, // variable column per point coordinate / circle radius, -1 when frozen
	res:        []f64,
	jac:        []f64, // row-major m x n, or empty to skip Jacobian assembly
	n:          int,
}

@(private = "file")
col_x :: proc(e: ^Eval_Ctx, i: int) -> int {
	return e.pvar[2 * i]
}

@(private = "file")
col_y :: proc(e: ^Eval_Ctx, i: int) -> int {
	return e.pvar[2 * i + 1]
}

@(private = "file")
j_add :: proc(e: ^Eval_Ctx, row, col: int, v: f64) {
	if col < 0 || v == 0 || e.n <= 0 || len(e.jac) == 0 { return }
	e.jac[row * e.n + col] += v
}

@(private = "file")
add_pt :: proc(e: ^Eval_Ctx, row, i: int, gx, gy: f64) {
	j_add(e, row, col_x(e, i), gx)
	j_add(e, row, col_y(e, i), gy)
}

@(private = "file")
line_dir :: proc(e: ^Eval_Ctx, li: int) -> (ax, ay, dist: f64) {
	l := e.lines[li]
	ax = e.xs[l.p1] - e.xs[l.p0]
	ay = e.ys[l.p1] - e.ys[l.p0]
	dist = math.sqrt(ax * ax + ay * ay)
	return
}

// Fills `e.res` and (when `e.jac` is non-empty) the analytical Jacobian. Returns the row count.
@(private = "file")
eval_system :: proc(e: ^Eval_Ctx, cons: []Solver_Constraint) -> int {
	row := 0
	for c in cons {
		switch c.kind {
		case .Fixed_Point:
			e.res[row] = e.xs[c.p0] - c.value
			add_pt(e, row, c.p0, 1, 0)
			e.res[row + 1] = e.ys[c.p0] - c.value2
			add_pt(e, row + 1, c.p0, 0, 1)
			row += 2

		case .Coincident:
			e.res[row] = e.xs[c.p0] - e.xs[c.p1]
			add_pt(e, row, c.p0, 1, 0)
			add_pt(e, row, c.p1, -1, 0)
			e.res[row + 1] = e.ys[c.p0] - e.ys[c.p1]
			add_pt(e, row + 1, c.p0, 0, 1)
			add_pt(e, row + 1, c.p1, 0, -1)
			row += 2

		case .Horizontal:
			l := e.lines[c.line0]
			e.res[row] = e.ys[l.p1] - e.ys[l.p0]
			add_pt(e, row, l.p1, 0, 1)
			add_pt(e, row, l.p0, 0, -1)
			row += 1

		case .Vertical:
			l := e.lines[c.line0]
			e.res[row] = e.xs[l.p1] - e.xs[l.p0]
			add_pt(e, row, l.p1, 1, 0)
			add_pt(e, row, l.p0, -1, 0)
			row += 1

		case .Distance_PP:
			dx := e.xs[c.p1] - e.xs[c.p0]
			dy := e.ys[c.p1] - e.ys[c.p0]
			ln := math.sqrt(dx * dx + dy * dy)
			if ln > DIR_EPS {
				e.res[row] = ln - c.value
				ux := dx / ln
				uy := dy / ln
				add_pt(e, row, c.p1, ux, uy)
				add_pt(e, row, c.p0, -ux, -uy)
			} else {
				// hypot is not differentiable at zero separation: fall back to a fixed +x push.
				e.res[row] = -c.value
				add_pt(e, row, c.p1, 1, 0)
				add_pt(e, row, c.p0, -1, 0)
			}
			row += 1

		case .Parallel:
			l0 := e.lines[c.line0]
			l1 := e.lines[c.line1]
			ax, ay, _ := line_dir(e, c.line0)
			bx, by, _ := line_dir(e, c.line1)
			e.res[row] = ax * by - ay * bx
			add_pt(e, row, l0.p1, by, -bx)
			add_pt(e, row, l0.p0, -by, bx)
			add_pt(e, row, l1.p1, -ay, ax)
			add_pt(e, row, l1.p0, ay, -ax)
			row += 1

		case .Perpendicular:
			l0 := e.lines[c.line0]
			l1 := e.lines[c.line1]
			ax, ay, _ := line_dir(e, c.line0)
			bx, by, _ := line_dir(e, c.line1)
			e.res[row] = ax * bx + ay * by
			add_pt(e, row, l0.p1, bx, by)
			add_pt(e, row, l0.p0, -bx, -by)
			add_pt(e, row, l1.p1, ax, ay)
			add_pt(e, row, l1.p0, -ax, -ay)
			row += 1

		case .Equal_Length:
			l0 := e.lines[c.line0]
			l1 := e.lines[c.line1]
			ax, ay, la := line_dir(e, c.line0)
			bx, by, lb := line_dir(e, c.line1)
			e.res[row] = la - lb
			if la > DIR_EPS {
				add_pt(e, row, l0.p1, ax / la, ay / la)
				add_pt(e, row, l0.p0, -ax / la, -ay / la)
			} else {
				add_pt(e, row, l0.p1, 1, 0)
				add_pt(e, row, l0.p0, -1, 0)
			}
			if lb > DIR_EPS {
				add_pt(e, row, l1.p1, -bx / lb, -by / lb)
				add_pt(e, row, l1.p0, bx / lb, by / lb)
			} else {
				add_pt(e, row, l1.p1, -1, 0)
				add_pt(e, row, l1.p0, 1, 0)
			}
			row += 1

		case .Angle:
			l0 := e.lines[c.line0]
			l1 := e.lines[c.line1]
			ax, ay, _ := line_dir(e, c.line0)
			bx, by, _ := line_dir(e, c.line1)
			crs := ax * by - ay * bx
			dt := ax * bx + ay * by
			// Wrap in O(1) so huge angle targets can never spin the solver or lose precision.
			two_pi := 2.0 * math.PI
			target := c.value - two_pi * math.round(c.value / two_pi)
			diff := math.atan2(crs, dt) - target
			if diff > math.PI {
				diff -= two_pi
			} else if diff < -math.PI {
				diff += two_pi
			}
			e.res[row] = diff
			// theta = atan2(crs, dot): dtheta/dcrs = dot/|..|^2, dtheta/ddot = -crs/|..|^2.
			sq := crs * crs + dt * dt
			dc := 0.0
			dd := 0.0
			if sq > DIR_EPS * DIR_EPS {
				dc = dt / sq
				dd = -crs / sq
			}
			gax := dc * by + dd * bx
			gay := -dc * bx + dd * by
			add_pt(e, row, l0.p1, gax, gay)
			add_pt(e, row, l0.p0, -gax, -gay)
			gbx := -dc * ay + dd * ax
			gby := dc * ax + dd * ay
			add_pt(e, row, l1.p1, gbx, gby)
			add_pt(e, row, l1.p0, -gbx, -gby)
			row += 1

		case .Radius:
			e.res[row] = e.rs[c.circle0] - c.value
			j_add(e, row, e.cvar[c.circle0], 1)
			row += 1

		case .Point_On_Line:
			l := e.lines[c.line0]
			ax := e.xs[l.p1] - e.xs[l.p0]
			ay := e.ys[l.p1] - e.ys[l.p0]
			nx := e.xs[c.p0] - e.xs[l.p0]
			ny := e.ys[c.p0] - e.ys[l.p0]
			// Unscaled cross product: zero exactly on the infinite line, with polynomial derivatives.
			e.res[row] = ax * ny - ay * nx
			add_pt(e, row, c.p0, -ay, ax)
			add_pt(e, row, l.p1, ny, -nx)
			add_pt(e, row, l.p0, -ny + ay, nx - ax)
			row += 1

		case .Point_On_Circle:
			circ := e.circles[c.circle0]
			dx := e.xs[c.p0] - e.xs[circ.center]
			dy := e.ys[c.p0] - e.ys[circ.center]
			ln := math.sqrt(dx * dx + dy * dy)
			rad := e.rs[c.circle0]
			e.res[row] = ln - rad
			if ln > DIR_EPS {
				ux := dx / ln
				uy := dy / ln
				add_pt(e, row, c.p0, ux, uy)
				add_pt(e, row, circ.center, -ux, -uy)
			} else {
				add_pt(e, row, c.p0, 1, 0)
				add_pt(e, row, circ.center, -1, 0)
			}
			j_add(e, row, e.cvar[c.circle0], -1)
			row += 1

		case .Tangent_LC:
			l := e.lines[c.line0]
			circ := e.circles[c.circle0]
			ax := e.xs[l.p1] - e.xs[l.p0]
			ay := e.ys[l.p1] - e.ys[l.p0]
			ll := math.sqrt(ax * ax + ay * ay)
			cx := e.xs[circ.center]
			cy := e.ys[circ.center]
			nx := cx - e.xs[l.p0]
			ny := cy - e.ys[l.p0]
			if ll <= DIR_EPS {
				// Degenerate line: fall back to distance from p0 to center so 1/ll never blows up JtJ.
				dl := math.sqrt(nx * nx + ny * ny)
				e.res[row] = dl - e.rs[c.circle0]
				if dl > DIR_EPS {
					ux, uy := nx / dl, ny / dl
					add_pt(e, row, circ.center, ux, uy)
					add_pt(e, row, l.p0, -ux, -uy)
				} else {
					add_pt(e, row, circ.center, 1, 0)
					add_pt(e, row, l.p0, -1, 0)
				}
				j_add(e, row, e.cvar[c.circle0], -1)
				row += 1
				continue
			}
			inv := 1.0 / ll
			num := ax * ny - ay * nx
			sgn := num * inv // signed distance, positive on the initial side
			e.res[row] = math.abs(sgn) - e.rs[c.circle0]
			f := 1.0
			if sgn < 0 { f = -1.0 }
			// d/dv of num/|a| = (dnum/dv)/|a| - (num/|a|^2) * (d|a|/dv).
			q := num * inv * inv
			gx1 := f * (ny * inv - q * (ax * inv))
			gy1 := f * (-nx * inv - q * (ay * inv))
			gx0 := f * ((ay - ny) * inv + q * (ax * inv))
			gy0 := f * ((nx - ax) * inv + q * (ay * inv))
			add_pt(e, row, l.p1, gx1, gy1)
			add_pt(e, row, l.p0, gx0, gy0)
			add_pt(e, row, circ.center, f * (-ay * inv), f * (ax * inv))
			j_add(e, row, e.cvar[c.circle0], -1)
			row += 1

		case .Tangent_CC:
			c0 := e.circles[c.circle0]
			c1 := e.circles[c.circle1]
			r0 := e.rs[c.circle0]
			r1 := e.rs[c.circle1]
			dx := e.xs[c1.center] - e.xs[c0.center]
			dy := e.ys[c1.center] - e.ys[c0.center]
			ln := math.sqrt(dx * dx + dy * dy)
			sr0 := -1.0
			sr1 := -1.0
			target := r0 + r1
			if c.value < 0 {
				// Internal tangency: centre distance is |r0 - r1|.
				d := r0 - r1
				sg := 1.0
				if d < 0 { sg = -1.0 }
				target = math.abs(d)
				sr0 = -sg
				sr1 = sg
			}
			e.res[row] = ln - target
			if ln > DIR_EPS {
				ux := dx / ln
				uy := dy / ln
				add_pt(e, row, c1.center, ux, uy)
				add_pt(e, row, c0.center, -ux, -uy)
			} else {
				add_pt(e, row, c1.center, 1, 0)
				add_pt(e, row, c0.center, -1, 0)
			}
			j_add(e, row, e.cvar[c.circle0], sr0)
			j_add(e, row, e.cvar[c.circle1], sr1)
			row += 1

		case .Midpoint:
			l := e.lines[c.line0]
			e.res[row] = e.xs[c.p0] - 0.5 * (e.xs[l.p0] + e.xs[l.p1])
			add_pt(e, row, c.p0, 1, 0)
			add_pt(e, row, l.p0, -0.5, 0)
			add_pt(e, row, l.p1, -0.5, 0)
			e.res[row + 1] = e.ys[c.p0] - 0.5 * (e.ys[l.p0] + e.ys[l.p1])
			add_pt(e, row + 1, c.p0, 0, 1)
			add_pt(e, row + 1, l.p0, 0, -0.5)
			add_pt(e, row + 1, l.p1, 0, -0.5)
			row += 2
		}
	}
	return row
}

@(private = "file")
residual_norm :: proc(res: []f64) -> f64 {
	sum := 0.0
	for v in res {
		sum += v * v
	}
	return math.sqrt(sum)
}

// ---------------------------------------------------------------------------------------------
// Dense linear algebra
// ---------------------------------------------------------------------------------------------

// Solves `a * x = b` in place (row-major `n x n`, partial pivoting); the solution lands in `b`.
@(private = "file")
gauss_solve :: proc(a: []f64, b: []f64, n: int) -> bool {
	if n <= 0 || len(a) < n * n || len(b) < n { return false }
	max_diag := 0.0
	for i := 0; i < n; i += 1 {
		d := math.abs(a[i * n + i])
		if !mm_finite(d) { return false }
		if d > max_diag { max_diag = d }
	}
	piv_floor := max_diag * 1e-15
	for k := 0; k < n; k += 1 {
		piv := k
		best := math.abs(a[k * n + k])
		for i := k + 1; i < n; i += 1 {
			cand := math.abs(a[i * n + k])
			if cand > best {
				best = cand
				piv = i
			}
		}
		if !(best > piv_floor) || !mm_finite(best) { return false }
		if piv != k {
			for j := k; j < n; j += 1 {
				tmp := a[k * n + j]
				a[k * n + j] = a[piv * n + j]
				a[piv * n + j] = tmp
			}
			tmp_b := b[k]
			b[k] = b[piv]
			b[piv] = tmp_b
		}
		inv := 1.0 / a[k * n + k]
		for i := k + 1; i < n; i += 1 {
			f := a[i * n + k] * inv
			if f == 0 { continue }
			a[i * n + k] = 0
			for j := k + 1; j < n; j += 1 {
				a[i * n + j] -= f * a[k * n + j]
			}
			b[i] -= f * b[k]
		}
	}
	for i := n - 1; i >= 0; i -= 1 {
		acc := b[i]
		for j := i + 1; j < n; j += 1 {
			acc -= a[i * n + j] * b[j]
		}
		acc /= a[i * n + i]
		if !mm_finite(acc) { return false }
		b[i] = acc
	}
	return true
}

// ---------------------------------------------------------------------------------------------
// Scratch lifetime helpers (every buffer is returned to `allocator` before solver_solve exits)
// ---------------------------------------------------------------------------------------------

@(private = "file")
release_f64 :: proc(v: []f64, allocator: mem.Allocator) {
	if len(v) > 0 { delete(v, allocator) }
}

@(private = "file")
release_int :: proc(v: []int, allocator: mem.Allocator) {
	if len(v) > 0 { delete(v, allocator) }
}

@(private = "file")
zero_f64 :: proc(v: []f64) {
	for i := 0; i < len(v); i += 1 {
		v[i] = 0
	}
}

// ---------------------------------------------------------------------------------------------
// Solve driver
// ---------------------------------------------------------------------------------------------

solver_solve :: proc(
	s: ^Solver_System,
	opts := DEFAULT_SOLVER_OPTIONS,
	allocator := context.allocator,
) -> Solver_Result {
	res := Solver_Result {
		status  = .Invalid_Input,
		err_msg = "solver: nil system",
	}
	if s == nil { return res }

	if ok, msg := validate_system(s); !ok {
		res.err_msg = msg
		return res
	}
	res.err_msg = ""

	np := len(s.points)
	nc := len(s.circles)

	// Free-variable map: two columns per free point coordinate, one per free circle radius.
	pvar := make([]int, 2 * np, allocator)
	cvar := make([]int, nc, allocator)
	n := 0
	for p, i in s.points {
		if p.fixed {
			pvar[2 * i] = -1
			pvar[2 * i + 1] = -1
			continue
		}
		pvar[2 * i] = n
		pvar[2 * i + 1] = n + 1
		n += 2
	}
	for c, j in s.circles {
		if c.fixed_r {
			cvar[j] = -1
			continue
		}
		cvar[j] = n
		n += 1
	}

	m := 0
	for c in s.constraints {
		m += eq_count(c.kind)
	}
	res.dof = n - m

	residual := make([]f64, m, allocator)
	trial_res := make([]f64, m, allocator)
	jac := make([]f64, m * n, allocator)
	jtj := make([]f64, n * n, allocator)
	mat := make([]f64, n * n, allocator)
	rhs := make([]f64, n, allocator)
	step := make([]f64, n, allocator)
	xs := make([]f64, np, allocator)
	ys := make([]f64, np, allocator)
	rs := make([]f64, nc, allocator)
	tx := make([]f64, np, allocator)
	ty := make([]f64, np, allocator)
	tr := make([]f64, nc, allocator)

	defer release_f64(residual, allocator)
	defer release_f64(trial_res, allocator)
	defer release_f64(jac, allocator)
	defer release_f64(jtj, allocator)
	defer release_f64(mat, allocator)
	defer release_f64(rhs, allocator)
	defer release_f64(step, allocator)
	defer release_f64(xs, allocator)
	defer release_f64(ys, allocator)
	defer release_f64(rs, allocator)
	defer release_f64(tx, allocator)
	defer release_f64(ty, allocator)
	defer release_f64(tr, allocator)
	defer release_int(pvar, allocator)
	defer release_int(cvar, allocator)

	for p, i in s.points {
		xs[i] = p.x
		ys[i] = p.y
	}
	for c, j in s.circles {
		rs[j] = c.radius
	}

	tol := opts.tol
	if !mm_finite(tol) || tol <= 0 { tol = 1e-8 }
	max_iters := opts.max_iters
	if max_iters < 0 { max_iters = 0 }
	if max_iters > 10000 { max_iters = 10000 }
	lambda := opts.damping
	if !mm_finite(lambda) || lambda <= 0 { lambda = 1e-3 }

	cur := Eval_Ctx {
		xs      = xs,
		ys      = ys,
		rs      = rs,
		lines   = s.lines[:],
		circles = s.circles[:],
		pvar    = pvar,
		cvar    = cvar,
		res     = residual,
		jac     = jac,
		n       = n,
	}
	trial := Eval_Ctx {
		xs      = tx,
		ys      = ty,
		rs      = tr,
		lines   = s.lines[:],
		circles = s.circles[:],
		pvar    = pvar,
		cvar    = cvar,
		res     = trial_res,
		jac     = nil,
		n       = n,
	}

	norm_r := 0.0
	iters := 0
	converged := false

	if n > 0 && m > 0 {
		for iters < max_iters {
			zero_f64(jac)
			_ = eval_system(&cur, s.constraints[:])
			norm_r = residual_norm(residual)
			if norm_r <= tol {
				converged = true
				break
			}

			// Normal-equation matrix JtJ plus the gradient Jt r of the current linearization.
			for i := 0; i < n * n; i += 1 {
				jtj[i] = 0
			}
			for i := 0; i < n; i += 1 {
				rhs[i] = 0
			}
			for row := 0; row < m; row += 1 {
				base := row * n
				ri := residual[row]
				for i := 0; i < n; i += 1 {
					ji := jac[base + i]
					if ji == 0 { continue }
					rhs[i] -= ji * ri
					for j := i; j < n; j += 1 {
						jj := jac[base + j]
						if jj == 0 { continue }
						v := ji * jj
						jtj[i * n + j] += v
						if i != j { jtj[j * n + i] += v }
					}
				}
			}

			accepted := false
			step_norm := 0.0
			for attempt := 0; attempt < 16; attempt += 1 {
				// Damped system: (JtJ + lambda * diag(JtJ)) * dx = -Jt r, solved for dx in `step`.
				copy(mat, jtj)
				for i := 0; i < n; i += 1 {
					dg := jtj[i * n + i]
					if !(dg > 0) { dg = 1 }
					mat[i * n + i] += lambda * dg
				}
				copy(step, rhs)
				if !gauss_solve(mat, step, n) {
					lambda = min(lambda * 10.0, LAMBDA_MAX)
					continue
				}
				step_norm = 0.0
				for i := 0; i < n; i += 1 {
					step_norm += step[i] * step[i]
				}
				step_norm = math.sqrt(step_norm)

				copy(tx, xs)
				copy(ty, ys)
				copy(tr, rs)
				for _, i in s.points {
					if cx := pvar[2 * i]; cx >= 0 {
						tx[i] = xs[i] + step[cx]
					}
					if cy := pvar[2 * i + 1]; cy >= 0 {
						ty[i] = ys[i] + step[cy]
					}
				}
				finite := true
				for i := 0; i < np; i += 1 {
					if !mm_finite(tx[i]) || !mm_finite(ty[i]) {
						finite = false
						break
					}
				}
				for j := 0; j < nc; j += 1 {
					if cr := cvar[j]; cr >= 0 {
						tr[j] = rs[j] + step[cr]
					}
					if !mm_finite(tr[j]) {
						finite = false
						continue
					}
					if cr := cvar[j]; cr >= 0 && tr[j] < RADIUS_MIN {
						tr[j] = RADIUS_MIN
					}
				}
				if !finite {
					lambda = min(lambda * 10.0, LAMBDA_MAX)
					continue
				}
				_ = eval_system(&trial, s.constraints[:])
				if residual_norm(trial_res) < norm_r {
					copy(xs, tx)
					copy(ys, ty)
					copy(rs, tr)
					lambda = max(lambda * 0.25, LAMBDA_MIN)
					accepted = true
					break
				}
				lambda = min(lambda * 10.0, LAMBDA_MAX)
			}

			iters += 1
			if !accepted { break }
			if step_norm < STEP_EPS { break }
		}
	}

	// Final residual at the committed configuration (Jacobian no longer needed).
	cur.jac = nil
	_ = eval_system(&cur, s.constraints[:])
	norm_r = residual_norm(residual)
	converged = norm_r <= tol

	// Write the solved configuration back into the public system.
	for &p, i in s.points {
		p.x = xs[i]
		p.y = ys[i]
	}
	for &c, j in s.circles {
		c.radius = rs[j]
	}

	res.converged = converged
	res.iters = iters
	res.residual_norm = norm_r

	if converged {
		if res.dof == 0 {
			res.status = .Solved
		} else if res.dof > 0 {
			res.status = .Underconstrained
		} else {
			res.status = .Overconstrained
		}
		return res
	}

	if !mm_finite(norm_r) || norm_r > max(tol * 100.0, 1e-4) {
		res.status = .Inconsistent
		res.err_msg = "solver: constraints conflict; a group is unreachable at the requested values"
		return res
	}
	// Stalled just above tolerance: still a usable configuration, report solvability and stall reason.
	if res.dof > 0 {
		res.status = .Underconstrained
		res.err_msg = "solver: underconstrained system stalled above tolerance"
	} else if res.dof < 0 {
		res.status = .Overconstrained
		res.err_msg = "solver: overconstrained system stalled above tolerance"
	} else {
		// A well-constrained system (dof == 0) that fails to reach tolerance is conflicting,
		// not overconstrained; labeling it Overconstrained would misreport a solvable DOF count.
		res.status = .Inconsistent
		res.err_msg = "solver: well-constrained system stalled above tolerance; constraints may be near-singular or conflicting"
	}
	return res
}
