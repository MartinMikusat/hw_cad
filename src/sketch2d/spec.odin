package sketch2d

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strconv"

// Role: Line-oriented, human-readable parser for 2D parametric constraint-sketch spec files. A
// spec is a flat list of whitespace-separated directives (one per line) that first declare named
// points/lines/circles and then constrain them by name; parsing populates a caller-initialized
// Solver_System so `hw_cad solve-sketch <spec.txt> [--svg out.svg]` and the MCP
// `cad_solve_sketch_file` tool share one deterministic front end.
// Wiring: parse_sketch_spec -> solver_add_point/solver_add_line/solver_add_circle/
// solver_add_constraint -> solver_solve. Every failure is a Sketch_Spec_Error carrying the
// 1-based line number, the offending directive and a concrete fix. Nothing outlives the call:
// name maps are released before returning, and no allocation bypasses the caller's allocator.
//
// Grammar (blank lines are skipped; `#` starts a comment only at the start of a line or right
// after whitespace, so a stray mid-token `#` is a loud parse error instead of silent truncation):
//   point  <name> <x> <y> [fixed]
//   line   <name> <p0> <p1>
//   circle <name> <center> <radius> [fixed_r]
//   fixed <p> <x> <y>           coincident <p0> <p1>          distance <p0> <p1> <val>
//   horizontal <line>           vertical <line>               parallel <l0> <l1>
//   perpendicular <l0> <l1>     equal <l0> <l1>                angle <l0> <l1> <deg>
//   radius <circle> <val>       on_line <p> <line>             on_circle <p> <circle>
//   tangent_lc <line> <circle>  tangent_cc <c0> <c1> [internal]
//   midpoint <p> <line>
//   concentric <c0> <c1>        collinear <l0> <l1>
//   tangent_cc_internal <c0> <c1>                           tangent_cc_external <c0> <c1>
//
// `angle` is authored in degrees and stored in radians (Solver_Constraint.value is radians).
// `tangent_cc` defaults to external tangency (value = 1.0) and the `internal` flag selects
// internal tangency (value = -1.0). `fixed <p> <x> <y>` pins a still-free point with two
// equations instead of flipping the point's `fixed` flag, so `dof = free_vars - constraint_eqs`
// stays exact; a point that is already pinned — by `point ... fixed` or by an earlier `fixed`
// directive — must instead *agree* with the new coordinates (within SKETCH_SPEC_PIN_EPS relative
// slack) rather than silently adding a dead row that deflates DOF. `radius` follows the same rule
// against a `fixed_r` declaration or an earlier `radius`. `coincident`/`concentric` likewise skip
// their row when both sides are already pinned and agree, since it would be all zeros. `distance`
// must be non-negative, and `parallel`/`perpendicular`/`equal`/`collinear`/`concentric`/`tangent_cc*`
// reject naming the same entity twice.
//
// The high-level directives are pure sugar over the exact primitives and add no new solver
// term: `concentric <c0> <c1>` is `.Coincident` on the two centre points, `collinear <l0> <l1>`
// is `.Parallel` plus `.Point_On_Line` of `l1.p0` on `l0`, and `tangent_cc_internal` /
// `tangent_cc_external` are the option-free spellings of `tangent_cc ... internal|external`.

// Degrees -> radians for the `angle` directive; the solver works in radians.
SKETCH_SPEC_DEG_TO_RAD :: math.PI / 180.0
// Largest whitespace-separated field count any directive may carry (`circle n c r fixed_r`).
SKETCH_SPEC_MAX_FIELDS :: 5
// Coordinate/radius agreement slack for a redundant `fixed`/`radius` directive on an
// already-pinned entity: hand-written specs round, so exact equality is too strict. The check is
// relative — SKETCH_SPEC_PIN_EPS * max(1.0, abs(coord)) — so large coordinates keep the same
// number of significant digits of slack while small ones stay at the absolute 1e-9 floor.
SKETCH_SPEC_PIN_EPS :: 1e-9
// Every accepted directive head, in documentation order (used by the unknown-directive error).
SKETCH_SPEC_DIRECTIVE_LIST :: "point|line|circle|fixed|coincident|horizontal|vertical|distance|parallel|perpendicular|equal|angle|radius|on_line|on_circle|tangent_lc|tangent_cc|tangent_cc_internal|tangent_cc_external|concentric|collinear|midpoint"

// Typed, actionable parse failure: `line` is 1-based (0 for a whole-file problem) and `message`
// names the directive plus the concrete fix. Owned by the allocator passed to parse_sketch_spec.
Sketch_Spec_Error :: struct {
	line:    int,
	message: string,
}

// Entity namespace of a declared name, so a constraint can reject e.g. a line where a point is
// required with a precise message instead of an index-out-of-range solver failure.
Spec_Kind :: enum u8 {
	Point,
	Line,
	Circle,
}

// One entry of the single name table shared by all three entity kinds.
Spec_Name :: struct {
	kind:  Spec_Kind,
	index: int,
	line:  int,
}

// ---------------------------------------------------------------------------------------------
// Directives/tokenizing helpers
// ---------------------------------------------------------------------------------------------

@(private = "file")
spec_kind_name :: proc(kind: Spec_Kind) -> string {
	switch kind {
	case .Point:
		return "point"
	case .Line:
		return "line"
	case .Circle:
		return "circle"
	}
	return "entity"
}

@(private = "file")
spec_error :: proc(line: int, allocator: mem.Allocator, format: string, args: ..any) -> (Sketch_Spec_Error, bool) {
	return Sketch_Spec_Error{line = line, message = fmt.aprintf(format, ..args, allocator = allocator)}, false
}

// Splits one raw line into at most len(toks) fields; `overflow` reports a directive with more
// fields than any legal form, which is always a typo rather than a new grammar extension.
@(private = "file")
spec_tokenize :: proc(line: string, toks: []string) -> (n: int, overflow: bool) {
	i := 0
	for i < len(line) {
		c := line[i]
		if c == ' ' || c == '\t' || c == '\r' { i += 1; continue }
		// `#` only opens a comment at a token boundary (line start or after whitespace); inside a
		// field it stays part of the field, so `fixed p 0 0#` fails as a malformed number instead
		// of being silently truncated to a valid one.
		if c == '#' { break }
		start := i
		for i < len(line) {
			c2 := line[i]
			if c2 == ' ' || c2 == '\t' || c2 == '\r' { break }
			i += 1
		}
		if n >= len(toks) { return n, true }
		toks[n] = line[start:i]
		n += 1
	}
	return n, false
}

// Field-count problems are only meaningful for a real directive, so the head is validated first:
// a typo such as `circel c 0 0 5 fixed_r` must report "unknown directive", not "too many fields".
@(private = "file")
spec_directive_known :: proc(head: string) -> bool {
	known := [?]string {
		"point",               "line",                "circle",
		"fixed",               "coincident",          "horizontal",
		"vertical",            "distance",            "parallel",
		"perpendicular",       "equal",               "angle",
		"radius",              "on_line",             "on_circle",
		"tangent_lc",          "tangent_cc",          "midpoint",
		"concentric",          "collinear",           "tangent_cc_internal",
		"tangent_cc_external",
	}
	for k in known {
		if k == head { return true }
	}
	return false
}

// Two coordinates agree for pinning purposes when they match to SKETCH_SPEC_PIN_EPS relative to
// the larger magnitude (with a 1.0 floor, so near-zero coordinates get the absolute slack).
@(private = "file")
spec_pin_close :: proc(a, b: f64) -> bool {
	scale := abs(a)
	if bb := abs(b); bb > scale { scale = bb }
	if scale < 1.0 { scale = 1.0 }
	return abs(a - b) <= SKETCH_SPEC_PIN_EPS * scale
}

// Bounds-safe read of the per-entity "already pinned" bookkeeping kept by parse_sketch_spec.
@(private = "file")
spec_pinned_at :: proc(pinned: []bool, idx: int) -> bool {
	if idx < 0 || idx >= len(pinned) { return false }
	return pinned[idx]
}

@(private = "file")
spec_value :: proc(tok, directive, field: string, line: int, allocator: mem.Allocator) -> (f64, Sketch_Spec_Error) {
	v, parsed := strconv.parse_f64(tok)
	if !parsed || !mm_finite(v) {
		return 0, Sketch_Spec_Error {
			line = line,
			message = fmt.aprintf(
				"`%s` %s: '%s' is not a finite number (write a plain decimal such as 12.5 or 0.125, or scientific notation such as 1.5e-3 — no units, hex, fractions or inf/nan)",
				directive, field, tok, allocator = allocator),
		}
	}
	return v, Sketch_Spec_Error{}
}

@(private = "file")
spec_check_duplicate :: proc(names: ^map[string]Spec_Name, name: string, line: int, allocator: mem.Allocator) -> Sketch_Spec_Error {
	prev, exists := names^[name]
	if !exists { return Sketch_Spec_Error{} }
	return Sketch_Spec_Error {
		line = line,
		message = fmt.aprintf(
			"duplicate name '%s': already declared as a %s on line %d — rename one of the two",
			name, spec_kind_name(prev.kind), prev.line, allocator = allocator),
	}
}

// Resolves `tok` to an index of the expected entity kind, or explains exactly what is wrong.
@(private = "file")
spec_entity :: proc(
	names: ^map[string]Spec_Name,
	tok, directive: string,
	want: Spec_Kind,
	line: int,
	allocator: mem.Allocator,
) -> (int, Sketch_Spec_Error) {
	ent, found := names^[tok]
	if !found {
		return -1, Sketch_Spec_Error {
			line = line,
			message = fmt.aprintf(
				"unknown name '%s' in `%s`: declare it on an earlier line with `%s %s ...`",
				tok, directive, spec_kind_name(want), tok, allocator = allocator),
		}
	}
	if ent.kind != want {
		return -1, Sketch_Spec_Error {
			line = line,
			message = fmt.aprintf(
				"`%s` expects %s names, but '%s' is a %s (declared on line %d)",
				directive, spec_kind_name(want), tok, spec_kind_name(ent.kind), ent.line,
				allocator = allocator),
		}
	}
	return ent.index, Sketch_Spec_Error{}
}

@(private = "file")
spec_add_constraint :: proc(sys: ^Solver_System, c: Solver_Constraint) {
	_ = solver_add_constraint(sys, c)
}

// `fixed <p> <x> <y>`: two equations on a still-free point, or an agreement check when the point is
// already pinned — either by its `point ... fixed` declaration or by an earlier `fixed` directive
// (its two variables are removed, so a second row would only inflate the equation count and hide
// real under-constraint). `pinned` is the parser's per-point pin bookkeeping.
@(private = "file")
spec_add_fixed :: proc(
	sys: ^Solver_System,
	pinned: []bool,
	idx: int,
	x, y: f64,
	name: string,
	line: int,
	allocator: mem.Allocator,
) -> Sketch_Spec_Error {
	p := &sys.points[idx]
	if p.fixed || spec_pinned_at(pinned, idx) {
		if !spec_pin_close(p.x, x) || !spec_pin_close(p.y, y) {
			return Sketch_Spec_Error {
				line = line,
				message = fmt.aprintf(
					"point '%s' is already pinned at (%v, %v) but `fixed` asks for (%v, %v) — drop one of the two directives or set both to the same coordinates",
					name, p.x, p.y, x, y, allocator = allocator),
			}
		}
		return Sketch_Spec_Error{}
	}
	spec_add_constraint(sys, Solver_Constraint{kind = .Fixed_Point, p0 = idx, value = x, value2 = y})
	return Sketch_Spec_Error{}
}

// `radius <circle> <val>`, mirroring spec_add_fixed for a radius already pinned by a `fixed_r`
// declaration or an earlier `radius` directive.
@(private = "file")
spec_add_radius :: proc(
	sys: ^Solver_System,
	radius_set: []bool,
	idx: int,
	r: f64,
	name: string,
	line: int,
	allocator: mem.Allocator,
) -> Sketch_Spec_Error {
	c := &sys.circles[idx]
	if c.fixed_r || spec_pinned_at(radius_set, idx) {
		if !spec_pin_close(c.radius, r) {
			return Sketch_Spec_Error {
				line = line,
				message = fmt.aprintf(
					"circle '%s' already has its radius pinned to %v but `radius` asks for %v — drop one of the two directives or set both to the same value",
					name, c.radius, r, allocator = allocator),
			}
		}
		return Sketch_Spec_Error{}
	}
	spec_add_constraint(sys, Solver_Constraint{kind = .Radius, circle0 = idx, value = r})
	return Sketch_Spec_Error{}
}

// ---------------------------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------------------------

// Parses `text` into an already-initialized `sys` (caller owns it and releases it with
// solver_destroy). Returns a zero Sketch_Spec_Error on success; on failure `sys` may hold the
// entities and constraints built before the failing line, and the caller should discard it.
parse_sketch_spec :: proc(
	text: string,
	sys: ^Solver_System,
	allocator := context.allocator,
) -> (err: Sketch_Spec_Error, ok: bool) {
	if sys == nil {
		return spec_error(0, allocator, "sketch spec: nil Solver_System — call solver_init(&sys) before parse_sketch_spec")
	}
	spec_src := text
	if len(spec_src) >= 3 && spec_src[0] == 0xEF && spec_src[1] == 0xBB && spec_src[2] == 0xBF {
		spec_src = spec_src[3:]
	}

	names := make(map[string]Spec_Name, allocator)
	defer delete(names)

	// Per-entity pin bookkeeping, indexed exactly like sys.points / sys.circles: true once the
	// entity's coordinates/radius are pinned, whether by its declaration (`point ... fixed`,
	// `circle ... fixed_r`) or by a `fixed`/`radius` directive already emitted for it. A second
	// pin request then only has to agree, instead of adding a dead all-zero Jacobian row.
	pinned := make([dynamic]bool, allocator)
	defer delete(pinned)
	radius_set := make([dynamic]bool, allocator)
	defer delete(radius_set)

	line := 0
	pos := 0
	for pos < len(spec_src) {
		start := pos
		for pos < len(spec_src) && spec_src[pos] != '\n' { pos += 1 }
		raw := spec_src[start:pos]
		if pos < len(spec_src) { pos += 1 } // consume the newline
		line += 1

		toks: [SKETCH_SPEC_MAX_FIELDS]string
		n_tok, too_many := spec_tokenize(raw, toks[:])
		if n_tok == 0 && !too_many { continue }

		// Validate the directive head before the field count, so a typo that also happens to
		// carry too many fields is reported as the typo it is.
		head := toks[0]
		if !spec_directive_known(head) {
			return spec_error(
				line, allocator,
				"unknown directive '%s': expected one of %s",
				head, SKETCH_SPEC_DIRECTIVE_LIST)
		}
		if too_many {
			return spec_error(
				line, allocator,
				"more than %d fields: put one directive per line, e.g. `point p 0 0` then `fixed p 0 0`",
				int(SKETCH_SPEC_MAX_FIELDS))
		}

		switch head {
		case "point":
			if n_tok != 4 && n_tok != 5 {
				return spec_error(line, allocator, "`point` takes `point <name> <x> <y> [fixed]`, got %d field(s)", n_tok)
			}
			name := toks[1]
			if derr := spec_check_duplicate(&names, name, line, allocator); derr.message != "" { return derr, false }
			x, xerr := spec_value(toks[2], head, "x", line, allocator)
			if xerr.message != "" { return xerr, false }
			y, yerr := spec_value(toks[3], head, "y", line, allocator)
			if yerr.message != "" { return yerr, false }
			fixed := false
			if n_tok == 5 {
				if toks[4] != "fixed" {
					return spec_error(
						line, allocator,
						"unknown `point` option '%s': only `fixed` is accepted (`point <name> <x> <y> [fixed]`)",
						toks[4])
				}
				fixed = true
			}
			names[name] = Spec_Name{kind = .Point, index = solver_add_point(sys, x, y, fixed), line = line}
			append(&pinned, fixed)

		case "line":
			if n_tok != 4 {
				return spec_error(line, allocator, "`line` takes `line <name> <p0> <p1>`, got %d field(s)", n_tok)
			}
			name := toks[1]
			if derr := spec_check_duplicate(&names, name, line, allocator); derr.message != "" { return derr, false }
			p0, e0 := spec_entity(&names, toks[2], head, .Point, line, allocator)
			if e0.message != "" { return e0, false }
			p1, e1 := spec_entity(&names, toks[3], head, .Point, line, allocator)
			if e1.message != "" { return e1, false }
			if p0 == p1 {
				return spec_error(
					line, allocator,
					"line '%s' reuses point '%s' for both ends — give it two distinct points",
					name, toks[2])
			}
			names[name] = Spec_Name{kind = .Line, index = solver_add_line(sys, p0, p1), line = line}

		case "circle":
			if n_tok != 4 && n_tok != 5 {
				return spec_error(line, allocator, "`circle` takes `circle <name> <center> <radius> [fixed_r]`, got %d field(s)", n_tok)
			}
			name := toks[1]
			if derr := spec_check_duplicate(&names, name, line, allocator); derr.message != "" { return derr, false }
			center, cerr := spec_entity(&names, toks[2], head, .Point, line, allocator)
			if cerr.message != "" { return cerr, false }
			radius, rerr := spec_value(toks[3], head, "radius", line, allocator)
			if rerr.message != "" { return rerr, false }
			if radius <= 0 {
				return spec_error(line, allocator, "circle '%s' radius must be positive, got %v", name, radius)
			}
			fixed_r := false
			if n_tok == 5 {
				if toks[4] != "fixed_r" {
					return spec_error(
						line, allocator,
						"unknown `circle` option '%s': only `fixed_r` is accepted (`circle <name> <center> <radius> [fixed_r]`)",
						toks[4])
				}
				fixed_r = true
			}
			names[name] = Spec_Name{kind = .Circle, index = solver_add_circle(sys, center, radius, fixed_r), line = line}
			append(&radius_set, fixed_r)

		case "fixed":
			if n_tok != 4 {
				return spec_error(line, allocator, "`fixed` takes `fixed <p> <x> <y>`, got %d field(s)", n_tok)
			}
			p, perr := spec_entity(&names, toks[1], head, .Point, line, allocator)
			if perr.message != "" { return perr, false }
			x, xerr := spec_value(toks[2], head, "x", line, allocator)
			if xerr.message != "" { return xerr, false }
			y, yerr := spec_value(toks[3], head, "y", line, allocator)
			if yerr.message != "" { return yerr, false }
			if ferr := spec_add_fixed(sys, pinned[:], p, x, y, toks[1], line, allocator); ferr.message != "" { return ferr, false }
			if p >= 0 && p < len(pinned) { pinned[p] = true }

		case "coincident":
			if n_tok != 3 {
				return spec_error(line, allocator, "`coincident` takes `coincident <p0> <p1>`, got %d field(s)", n_tok)
			}
			p0, e0 := spec_entity(&names, toks[1], head, .Point, line, allocator)
			if e0.message != "" { return e0, false }
			p1, e1 := spec_entity(&names, toks[2], head, .Point, line, allocator)
			if e1.message != "" { return e1, false }
			if p0 == p1 {
				return spec_error(line, allocator, "`coincident` needs two distinct points, got '%s' twice", toks[1])
			}
			// Both endpoints already pinned by their own variables: the row would be all zeros, so
			// it only inflates the equation count (turning honest Overconstrained into noise).
			// Require the pins to agree instead, and emit nothing when they do.
			if spec_pinned_at(pinned[:], p0) && spec_pinned_at(pinned[:], p1) {
				a := sys.points[p0]
				b := sys.points[p1]
				if !spec_pin_close(a.x, b.x) || !spec_pin_close(a.y, b.y) {
					return spec_error(
						line, allocator,
						"`coincident` needs '%s' and '%s' at the same coordinates, but both are pinned at (%v, %v) and (%v, %v) — unpin one of them or move the pins together",
						toks[1], toks[2], a.x, a.y, b.x, b.y)
				}
			} else {
				spec_add_constraint(sys, Solver_Constraint{kind = .Coincident, p0 = p0, p1 = p1})
			}

		case "horizontal", "vertical":
			if n_tok != 2 {
				return spec_error(line, allocator, "`%s` takes `%s <line>`, got %d field(s)", head, head, n_tok)
			}
			l, lerr := spec_entity(&names, toks[1], head, .Line, line, allocator)
			if lerr.message != "" { return lerr, false }
			kind: Constraint_Kind = .Horizontal
			if head == "vertical" { kind = .Vertical }
			spec_add_constraint(sys, Solver_Constraint{kind = kind, line0 = l})

		case "distance":
			if n_tok != 4 {
				return spec_error(line, allocator, "`distance` takes `distance <p0> <p1> <val>`, got %d field(s)", n_tok)
			}
			p0, e0 := spec_entity(&names, toks[1], head, .Point, line, allocator)
			if e0.message != "" { return e0, false }
			p1, e1 := spec_entity(&names, toks[2], head, .Point, line, allocator)
			if e1.message != "" { return e1, false }
			if p0 == p1 {
				return spec_error(line, allocator, "`distance` needs two distinct points, got '%s' twice", toks[1])
			}
			v, verr := spec_value(toks[3], head, "distance", line, allocator)
			if verr.message != "" { return verr, false }
			// A negative separation is not a direction: the solver compares squared distances, so a
			// negative value can never be satisfied and would only stall the solve.
			if v < 0 {
				return spec_error(
					line, allocator,
					"`distance` between '%s' and '%s' must not be negative, got %v — write the separation as a positive value",
					toks[1], toks[2], v)
			}
			spec_add_constraint(sys, Solver_Constraint{kind = .Distance_PP, p0 = p0, p1 = p1, value = v})

		case "parallel", "perpendicular", "equal":
			if n_tok != 3 {
				return spec_error(line, allocator, "`%s` takes `%s <l0> <l1>`, got %d field(s)", head, head, n_tok)
			}
			l0, e0 := spec_entity(&names, toks[1], head, .Line, line, allocator)
			if e0.message != "" { return e0, false }
			l1, e1 := spec_entity(&names, toks[2], head, .Line, line, allocator)
			if e1.message != "" { return e1, false }
			if l0 == l1 {
				return spec_error(
					line, allocator,
					"`%s` needs two distinct lines, but both names are the same line '%s' — pass the two line names to relate",
					head, toks[1])
			}
			kind: Constraint_Kind = .Parallel
			if head == "perpendicular" {
				kind = .Perpendicular
			} else if head == "equal" {
				kind = .Equal_Length
			}
			spec_add_constraint(sys, Solver_Constraint{kind = kind, line0 = l0, line1 = l1})

		case "angle":
			if n_tok != 4 {
				return spec_error(line, allocator, "`angle` takes `angle <l0> <l1> <deg>`, got %d field(s)", n_tok)
			}
			l0, e0 := spec_entity(&names, toks[1], head, .Line, line, allocator)
			if e0.message != "" { return e0, false }
			l1, e1 := spec_entity(&names, toks[2], head, .Line, line, allocator)
			if e1.message != "" { return e1, false }
			if l0 == l1 {
				return spec_error(line, allocator, "`angle` needs two distinct lines, got '%s' twice", toks[1])
			}
			deg, derr := spec_value(toks[3], head, "angle in degrees", line, allocator)
			if derr.message != "" { return derr, false }
			deg_w := deg - 360.0 * math.round(deg / 360.0)
			spec_add_constraint(
				sys,
				Solver_Constraint{kind = .Angle, line0 = l0, line1 = l1, value = deg_w * SKETCH_SPEC_DEG_TO_RAD})

		case "radius":
			if n_tok != 3 {
				return spec_error(line, allocator, "`radius` takes `radius <circle> <val>`, got %d field(s)", n_tok)
			}
			c, cerr := spec_entity(&names, toks[1], head, .Circle, line, allocator)
			if cerr.message != "" { return cerr, false }
			r, rerr := spec_value(toks[2], head, "radius", line, allocator)
			if rerr.message != "" { return rerr, false }
			if r <= 0 {
				return spec_error(line, allocator, "`radius` for circle '%s' must be positive, got %v", toks[1], r)
			}
			if ferr := spec_add_radius(sys, radius_set[:], c, r, toks[1], line, allocator); ferr.message != "" { return ferr, false }
			if c >= 0 && c < len(radius_set) { radius_set[c] = true }

		case "on_line":
			if n_tok != 3 {
				return spec_error(line, allocator, "`on_line` takes `on_line <p> <line>`, got %d field(s)", n_tok)
			}
			p, perr := spec_entity(&names, toks[1], head, .Point, line, allocator)
			if perr.message != "" { return perr, false }
			l, lerr := spec_entity(&names, toks[2], head, .Line, line, allocator)
			if lerr.message != "" { return lerr, false }
			if p == sys.lines[l].p0 || p == sys.lines[l].p1 {
				return spec_error(line, allocator, "`on_line`: point '%s' is already an endpoint of line '%s'", toks[1], toks[2])
			}
			spec_add_constraint(sys, Solver_Constraint{kind = .Point_On_Line, p0 = p, line0 = l})

		case "on_circle":
			if n_tok != 3 {
				return spec_error(line, allocator, "`on_circle` takes `on_circle <p> <circle>`, got %d field(s)", n_tok)
			}
			p, perr := spec_entity(&names, toks[1], head, .Point, line, allocator)
			if perr.message != "" { return perr, false }
			c, cerr := spec_entity(&names, toks[2], head, .Circle, line, allocator)
			if cerr.message != "" { return cerr, false }
			if p == sys.circles[c].center {
				return spec_error(line, allocator, "`on_circle`: point '%s' is the center of circle '%s' — pick a point on the circumference", toks[1], toks[2])
			}
			spec_add_constraint(sys, Solver_Constraint{kind = .Point_On_Circle, p0 = p, circle0 = c})

		case "tangent_lc":
			if n_tok != 3 {
				return spec_error(line, allocator, "`tangent_lc` takes `tangent_lc <line> <circle>`, got %d field(s)", n_tok)
			}
			l, lerr := spec_entity(&names, toks[1], head, .Line, line, allocator)
			if lerr.message != "" { return lerr, false }
			c, cerr := spec_entity(&names, toks[2], head, .Circle, line, allocator)
			if cerr.message != "" { return cerr, false }
			spec_add_constraint(sys, Solver_Constraint{kind = .Tangent_LC, line0 = l, circle0 = c})

		case "tangent_cc":
			if n_tok != 3 && n_tok != 4 {
				return spec_error(
					line, allocator,
					"`tangent_cc` takes `tangent_cc <c0> <c1> [internal]`, got %d field(s)", n_tok)
			}
			c0, e0 := spec_entity(&names, toks[1], head, .Circle, line, allocator)
			if e0.message != "" { return e0, false }
			c1, e1 := spec_entity(&names, toks[2], head, .Circle, line, allocator)
			if e1.message != "" { return e1, false }
			if c0 == c1 {
				return spec_error(
					line, allocator,
					"`tangent_cc` needs two distinct circles, but both names are the same circle '%s' — pass the two circle names that must touch",
					toks[1])
			}
			// Solver_Constraint.value >= 0 selects external tangency (centre distance r0 + r1),
			// value < 0 selects internal tangency (centre distance |r0 - r1|).
			value := 1.0
			if n_tok == 4 {
				if toks[3] == "internal" {
					value = -1.0
				} else if toks[3] != "external" {
					return spec_error(
						line, allocator,
						"unknown `tangent_cc` option '%s': use `internal` or `external` (external is the default)",
						toks[3])
				}
			}
			spec_add_constraint(sys, Solver_Constraint{kind = .Tangent_CC, circle0 = c0, circle1 = c1, value = value})

		case "midpoint":
			if n_tok != 3 {
				return spec_error(line, allocator, "`midpoint` takes `midpoint <p> <line>`, got %d field(s)", n_tok)
			}
			p, perr := spec_entity(&names, toks[1], head, .Point, line, allocator)
			if perr.message != "" { return perr, false }
			l, lerr := spec_entity(&names, toks[2], head, .Line, line, allocator)
			if lerr.message != "" { return lerr, false }
			spec_add_constraint(sys, Solver_Constraint{kind = .Midpoint, p0 = p, line0 = l})

		// `concentric <c0> <c1>`: the shared centre is `.Coincident` on the two centre points, so
		// the solver sees an existing primitive instead of a circle-only duplicate. Circles that
		// already share one centre point are the same constraint trivially, so nothing is emitted
		// (a second row would only inflate the equation count).
		case "concentric":
			if n_tok != 3 {
				return spec_error(line, allocator, "`concentric` takes `concentric <c0> <c1>`, got %d field(s)", n_tok)
			}
			c0, e0 := spec_entity(&names, toks[1], head, .Circle, line, allocator)
			if e0.message != "" { return e0, false }
			c1, e1 := spec_entity(&names, toks[2], head, .Circle, line, allocator)
			if e1.message != "" { return e1, false }
			if c0 == c1 {
				return spec_error(
					line, allocator,
					"`concentric` needs two distinct circles, but both names are the same circle '%s' — pass the two circle names that must share a centre",
					toks[1])
			}
			centre0 := sys.circles[c0].center
			centre1 := sys.circles[c1].center
			if centre0 != centre1 {
				// Two already-pinned centres would give an all-zero Jacobian row: require the pins
				// to agree and emit nothing, instead of inflating the equation count.
				if spec_pinned_at(pinned[:], centre0) && spec_pinned_at(pinned[:], centre1) {
					a := sys.points[centre0]
					b := sys.points[centre1]
					if !spec_pin_close(a.x, b.x) || !spec_pin_close(a.y, b.y) {
						return spec_error(
							line, allocator,
							"`concentric` needs '%s' and '%s' to share a centre, but their centre points are pinned at (%v, %v) and (%v, %v) — unpin one of them or move the pins together",
							toks[1], toks[2], a.x, a.y, b.x, b.y)
					}
				} else {
					spec_add_constraint(sys, Solver_Constraint{kind = .Coincident, p0 = centre0, p1 = centre1})
				}
			}

		// `collinear <l0> <l1>`: parallel directions (`.Parallel`) plus `l1.p0` sitting on `l0`
		// (`.Point_On_Line`), which together say "same infinite supporting line" using only
		// existing primitives. `.Parallel` alone would also accept two offset parallel lines.
		case "collinear":
			if n_tok != 3 {
				return spec_error(line, allocator, "`collinear` takes `collinear <l0> <l1>`, got %d field(s)", n_tok)
			}
			l0, e0 := spec_entity(&names, toks[1], head, .Line, line, allocator)
			if e0.message != "" { return e0, false }
			l1, e1 := spec_entity(&names, toks[2], head, .Line, line, allocator)
			if e1.message != "" { return e1, false }
			if l0 == l1 {
				return spec_error(
					line, allocator,
					"`collinear` needs two distinct lines, but both names are the same line '%s' — pass the two line names that must lie on one supporting line",
					toks[1])
			}
			// Pick an endpoint of l1 not shared with l0 so shared-vertex polylines never emit a dead row.
			l1p := sys.lines[l1].p0
			if l1p == sys.lines[l0].p0 || l1p == sys.lines[l0].p1 {
				l1p = sys.lines[l1].p1
			}
			if l1p == sys.lines[l0].p0 || l1p == sys.lines[l0].p1 {
				return spec_error(line, allocator, "`collinear`: lines '%s' and '%s' share both endpoints", toks[1], toks[2])
			}
			spec_add_constraint(sys, Solver_Constraint{kind = .Parallel, line0 = l0, line1 = l1})
			spec_add_constraint(sys, Solver_Constraint{kind = .Point_On_Line, p0 = l1p, line0 = l0})

		// Option-free spellings of `tangent_cc <c0> <c1> internal|external`, so a spec can read
		// `tangent_cc_internal bore shaft` without the trailing flag; same `.Tangent_CC` value.
		case "tangent_cc_internal", "tangent_cc_external":
			if n_tok != 3 {
				return spec_error(line, allocator, "`%s` takes `%s <c0> <c1>`, got %d field(s)", head, head, n_tok)
			}
			c0, e0 := spec_entity(&names, toks[1], head, .Circle, line, allocator)
			if e0.message != "" { return e0, false }
			c1, e1 := spec_entity(&names, toks[2], head, .Circle, line, allocator)
			if e1.message != "" { return e1, false }
			if c0 == c1 {
				return spec_error(
					line, allocator,
					"`%s` needs two distinct circles, but both names are the same circle '%s' — pass the two circle names that must touch",
					head, toks[1])
			}
			value := 1.0
			if head == "tangent_cc_internal" { value = -1.0 }
			spec_add_constraint(sys, Solver_Constraint{kind = .Tangent_CC, circle0 = c0, circle1 = c1, value = value})

		case:
			// Unreachable: the head is validated against SKETCH_SPEC_DIRECTIVE_LIST above. Kept so
			// a future directive added to one place but not the other still fails loudly.
			return spec_error(
				line, allocator,
				"unknown directive '%s': expected one of %s",
				head, SKETCH_SPEC_DIRECTIVE_LIST)
		}
	}

	return Sketch_Spec_Error{}, true
}
