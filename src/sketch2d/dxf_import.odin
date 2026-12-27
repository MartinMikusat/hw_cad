package sketch2d

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"

// Role: Pure-Odin AutoCAD ASCII DXF 2D importer, the inverse of `export_dxf_ascii` in
// discretize.odin. Reads `LINE`, `CIRCLE`, `ARC`, `LWPOLYLINE` and legacy `POLYLINE`/`VERTEX`/
// `SEQEND` (including bulge arcs and the closed flag) out of the ENTITIES section, honors the
// HEADER `$INSUNITS` variable to scale every coordinate to millimeters, and returns mm-space
// [2]f64 loops (closed or open) that feed triangulate_loops_mm, hw_polygon booleans, and brep
// extrusion directly.
// Wiring: dxf_load_file -> dxf_parse_bytes -> DXF_Import_Result. The result owns every loop and
// is released with dxf_import_destroy; every allocation goes through the caller's allocator and
// there is no global state. Untrusted input is bounded: file size, entity/vertex/segment counts
// and segments-per-turn are all capped, and non-finite numbers are rejected at parse time.

// Endpoint weld tolerance for chaining loose `LINE` entities into polylines, in millimeters.
DXF_WELD_MM :: 1e-4
// Squared weld tolerance: compared directly against squared distances (no sqrt per test).
DXF_WELD_SQ_MM2 :: DXF_WELD_MM * DXF_WELD_MM
// A circle is emitted as a closed polygon with at least this many segments.
DXF_CIRCLE_MIN_SEGMENTS :: 16
// Minimum angular resolution for arc/bulge sweeps, in segments per full turn.
DXF_ARC_MIN_SEGMENTS :: 4
// Hard cap on segments per full turn (matches discretize.odin): a hostile or typo'd `arc_segs`
// can never explode a circle or an arc into millions of vertices.
DXF_MAX_ARC_SEGMENTS :: 2048
// A sweep this close to a full turn is emitted as a closed loop, not as an open arc.
DXF_FULL_TURN_EPS_DEG :: 1e-9
// Below this bulge magnitude the "arc" is a straight chord (tan(theta/4) ~ 0).
DXF_BULGE_EPS :: 1e-12
// DXF angles are degrees; geometry is radians.
DXF_DEG_TO_RAD :: math.PI / 180.0
// Largest ASCII DXF accepted by dxf_load_file, in bytes (256 MiB). Stat'ed before the read so a
// hostile or accidental huge path cannot exhaust memory.
DXF_MAX_FILE_BYTES :: 256 * 1024 * 1024
// Import budgets, so a corrupt or hostile drawing cannot drive an OOM DoS: total emitted
// vertices, loose LINE segments awaiting chaining, entities, and vertices per POLYLINE.
DXF_MAX_TOTAL_VERTICES :: 4_000_000
DXF_MAX_LINE_SEGMENTS :: 1_000_000
DXF_MAX_ENTITIES :: 500_000
DXF_MAX_POLYLINE_VERTS :: 65_536
// Endpoint-hash cell edge for segment chaining, in mm: one weld tolerance, so every endpoint
// within DXF_WELD_MM of a probe lies in the probe cell or one of its 8 neighbours.
DXF_CHAIN_CELL_MM :: DXF_WELD_MM
// Clamp for the chaining grid's i64 cell key, so an absurd coordinate cannot overflow it.
DXF_GRID_CELL_LIMIT :: 4.0e18
// Longest decimal integer accepted by dxf_parse_int; DXF group codes and flags are far shorter,
// so a longer run of digits is corruption (and would overflow `int`).
DXF_MAX_INT_DIGITS :: 18
// Largest decimal exponent dxf_parse_f64 will scale by; beyond this an f64 is already Inf.
DXF_MAX_EXPONENT :: 308
// Significant decimal digits dxf_parse_f64 accumulates before it drops precision (f64 has 17).
DXF_MAX_SIG_DIGITS :: 17

// Summary of what a DXF import saw and produced.
DXF_Import_Stats :: struct {
	insunits:     int,
	scale_to_mm:  f64,
	lines:        int,
	circles:      int,
	arcs:         int,
	lwpolylines:  int,
	polylines:    int,
	loops_closed: int,
	loops_open:   int,
}

// Imported 2D geometry: one entry per loop, all coordinates in millimeters.
// `loops[i]` and `is_closed[i]` belong together; closed loops do not repeat their first vertex.
DXF_Import_Result :: struct {
	loops:     [][][2]f64,
	is_closed: []bool,
	stats:     DXF_Import_Stats,
	allocator: mem.Allocator,
}

// Frees every loop, the loop table and the closed-flag table, then zeroes `res`.
// Safe on a zero value and safe to call twice.
dxf_import_destroy :: proc(res: ^DXF_Import_Result) {
	if res == nil {
		return
	}
	alloc := res.allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	for loop in res.loops {
		delete(loop, alloc)
	}
	delete(res.loops, alloc)
	delete(res.is_closed, alloc)
	res^ = {}
}

// AutoCAD `$INSUNITS` (DXF HEADER, group code 70) -> millimeters per drawing unit.
// Covers every documented code 0..24 (0 = unitless, 1 = inches ... 24 = US survey mile).
// Unitless and unknown codes keep raw units (factor 1.0) rather than guessing.
dxf_insunits_to_mm :: proc(code: int) -> f64 {
	switch code {
	case 1: // inches
		return 25.4
	case 2: // feet
		return 304.8
	case 3: // miles
		return 1_609_344.0
	case 4: // millimeters
		return 1.0
	case 5: // centimeters
		return 10.0
	case 6: // meters
		return 1000.0
	case 7: // kilometers
		return 1_000_000.0
	case 8: // microinches
		return 0.0000254
	case 9: // mils
		return 0.0254
	case 10: // yards
		return 914.4
	case 11: // angstroms
		return 1e-7
	case 12: // nanometers
		return 1e-6
	case 13: // microns
		return 0.001
	case 14: // decimeters
		return 100.0
	case 15: // decameters
		return 1e4
	case 16: // hectometers
		return 1e5
	case 17: // gigameters
		return 1e12
	case 18: // astronomical units
		return 1.495978707e14
	case 19: // light years
		return 9.4607304725808e18
	case 20: // parsecs
		return 3.0856775814913673e19
	case 21: // US survey feet
		return 304.80060960121924
	case 22: // US survey inch
		return 25.400050800101603
	case 23: // US survey yard
		return 914.40182880365772
	case 24: // US survey mile
		return 1_609_347.2186944374
	}
	return 1.0
}

// ---------------------------------------------------------------------------------------------
// Byte-level DXF lexer: (group_code, value) line pairs, CRLF or LF, zero allocations.
// ---------------------------------------------------------------------------------------------

@(private = "file")
DXF_Lexer :: struct {
	data: []byte,
	pos:  int,
}

@(private = "file")
dxf_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

@(private = "file")
dxf_pt_ok :: proc(p: [2]f64) -> bool {
	return dxf_finite(p[0]) && dxf_finite(p[1])
}

@(private = "file")
dxf_dist2 :: proc(a, b: [2]f64) -> f64 {
	dx := a[0] - b[0]
	dy := a[1] - b[1]
	return dx * dx + dy * dy
}

@(private = "file")
dxf_near :: proc(a, b: [2]f64, tol_sq: f64) -> bool {
	return dxf_dist2(a, b) <= tol_sq
}

// Weld tolerance squared, expressed in *drawing units*: one drawing unit is `scale` millimeters,
// so a millimeter tolerance shrinks by `scale^2` (a meter drawing must not weld 1000x too loosely,
// an inch drawing not 25.4x too tightly). A non-positive or non-finite scale falls back to the
// millimeter tolerance.
@(private = "file")
dxf_weld_tol_sq :: proc(scale: f64) -> f64 {
	if !dxf_finite(scale) || !(scale > 0) {
		return DXF_WELD_SQ_MM2
	}
	return DXF_WELD_SQ_MM2 / (scale * scale)
}

// The build's squared weld tolerance in drawing units; a zero (or hostile) field falls back to the
// millimeter tolerance so a zero-valued build still welds like the default drawing unit.
@(private = "file")
dxf_build_weld_sq :: proc(b: ^DXF_Build) -> f64 {
	if !dxf_finite(b.weld_tol_sq) || !(b.weld_tol_sq > 0) {
		return DXF_WELD_SQ_MM2
	}
	return b.weld_tol_sq
}

@(private = "file")
dxf_is_space :: proc(c: byte) -> bool {
	return c == ' ' || c == '\t' || c == '\r' || c == '\v' || c == '\f'
}

// Trims ASCII whitespace (including the CR of CRLF) from both ends of `line`.
// The returned slice aliases `line`; nothing is copied.
@(private = "file")
dxf_trim :: proc(line: []byte) -> []byte {
	beg := 0
	end := len(line)
	for beg < end && dxf_is_space(line[beg]) {
		beg += 1
	}
	for end > beg && dxf_is_space(line[end - 1]) {
		end -= 1
	}
	return line[beg:end]
}

// Consumes the next physical line, stripping CR/LF and surrounding whitespace.
@(private = "file")
dxf_lex_next :: proc(lexer: ^DXF_Lexer) -> (line: []byte, ok: bool) {
	if lexer.pos >= len(lexer.data) {
		return nil, false
	}
	beg := lexer.pos
	end := beg
	for end < len(lexer.data) && lexer.data[end] != '\n' {
		end += 1
	}
	// Skip the newline itself; a final line without a newline advances past the end.
	lexer.pos = end + 1
	return dxf_trim(lexer.data[beg:end]), true
}

@(private = "file")
dxf_line_eq :: proc(line: []byte, want: string) -> bool {
	if len(line) != len(want) {
		return false
	}
	for i in 0 ..< len(line) {
		if line[i] != want[i] {
			return false
		}
	}
	return true
}

// Decimal integer group code / flag. Rejects empty input, stray signs, trailing junk and
// anything that would overflow `int` (DXF group codes and flags are tiny; a 19-digit field is
// corruption, not data).
@(private = "file")
dxf_parse_int :: proc(text: []byte) -> (value: int, ok: bool) {
	n := len(text)
	if n == 0 {
		return 0, false
	}
	i := 0
	negative := false
	if text[i] == '+' || text[i] == '-' {
		negative = text[i] == '-'
		i += 1
	}
	digits := 0
	acc := 0
	for i < n {
		c := text[i]
		if c < '0' || c > '9' {
			return 0, false
		}
		digit := int(c - '0')
		// Overflow check before the multiply/add: 18 decimal digits always fit an int.
		if digits >= DXF_MAX_INT_DIGITS || acc > (max(int) - digit) / 10 {
			return 0, false
		}
		acc = acc * 10 + digit
		digits += 1
		i += 1
	}
	if digits == 0 {
		return 0, false
	}
	result := acc
	if negative {
		result = -acc
	}
	return result, true
}

// 10^n by exponentiation by squaring: O(log n) multiplies instead of a linear 400-step loop.
// `n` must be non-negative and clamped to DXF_MAX_EXPONENT so no intermediate square overflows.
@(private = "file")
dxf_pow10 :: proc(n: int) -> f64 {
	result := 1.0
	base := 10.0
	power := n
	for power > 0 {
		if (power & 1) == 1 {
			result *= base
		}
		power >>= 1
		if power > 0 {
			base *= base
		}
	}
	return result
}

// Decimal floating point group value, parsed in place so no temporary string is allocated.
// Accepts `[+-]digits[.digits][(e|E)[+-]digits]`; anything else is a parse failure, and a value
// that overflows to Inf (or is NaN) is rejected rather than poisoning downstream geometry.
@(private = "file")
dxf_parse_f64 :: proc(text: []byte) -> (value: f64, ok: bool) {
	n := len(text)
	if n == 0 {
		return 0, false
	}
	i := 0
	negative := false
	if text[i] == '+' || text[i] == '-' {
		negative = text[i] == '-'
		i += 1
	}
	mantissa := 0.0
	sig := 0
	has_digit := false
	for i < n && text[i] >= '0' && text[i] <= '9' {
		d := f64(text[i] - '0')
		if d == 0 && sig == 0 {
			// Leading zero: consumes neither precision nor magnitude.
		} else if sig < DXF_MAX_SIG_DIGITS {
			mantissa = mantissa * 10.0 + d
			sig += 1
		} else {
			// Past f64 precision: keep the magnitude, drop the (unrepresentable) digit.
			mantissa *= 10.0
		}
		has_digit = true
		i += 1
	}
	fraction := 0.0
	fraction_div := 1.0
	if i < n && text[i] == '.' {
		i += 1
		for i < n && text[i] >= '0' && text[i] <= '9' {
			d := f64(text[i] - '0')
			if sig < DXF_MAX_SIG_DIGITS {
				fraction = fraction * 10.0 + d
				fraction_div *= 10.0
				if d != 0 || sig > 0 {
					sig += 1
				}
			}
			has_digit = true
			i += 1
		}
	}
	if !has_digit {
		return 0, false
	}
	exponent := 0
	if i < n && (text[i] == 'e' || text[i] == 'E') {
		i += 1
		exponent_negative := false
		if i < n && (text[i] == '+' || text[i] == '-') {
			exponent_negative = text[i] == '-'
			i += 1
		}
		exponent_digits := 0
		for i < n && text[i] >= '0' && text[i] <= '9' {
			// Only the low four digits matter: anything larger clamps to DXF_MAX_EXPONENT.
			if exponent_digits < 4 {
				exponent = exponent * 10 + int(text[i] - '0')
			}
			exponent_digits += 1
			i += 1
		}
		if exponent_digits == 0 {
			return 0, false
		}
		if exponent_negative {
			exponent = -exponent
		}
	}
	if i != n {
		return 0, false
	}
	value = mantissa + fraction / fraction_div
	if exponent < 0 {
		scale := dxf_pow10(min(-exponent, DXF_MAX_EXPONENT))
		value /= scale
	} else if exponent > 0 {
		scale := dxf_pow10(min(exponent, DXF_MAX_EXPONENT))
		value *= scale
	}
	if negative {
		value = -value
	}
	// Overflowed exponents and absurd digit runs must not reach the geometry as Inf/NaN.
	if !dxf_finite(value) {
		return 0, false
	}
	return value, true
}

// ---------------------------------------------------------------------------------------------
// Loop assembly
// ---------------------------------------------------------------------------------------------

@(private = "file")
DXF_Build :: struct {
	loops:           [dynamic][][2]f64,
	closed:          [dynamic]bool,
	scratch:         [dynamic][2]f64,
	allocator:       mem.Allocator,
	total_points:    int,
	budget_exceeded: bool,
	// Squared weld tolerance in drawing units (see dxf_weld_tol_sq), refreshed from `$INSUNITS` as
	// soon as the HEADER is read so parse-time welding uses the same units as the coordinates.
	weld_tol_sq:     f64,
}

// The allocator every buffer in this build was created with; a zero-valued build still frees
// correctly because the fallback matches `make`'s default.
@(private = "file")
dxf_build_allocator :: proc(b: ^DXF_Build) -> mem.Allocator {
	alloc := b.allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	return alloc
}

@(private = "file")
dxf_build_destroy :: proc(b: ^DXF_Build) {
	alloc := dxf_build_allocator(b)
	for loop in b.loops {
		delete(loop, alloc)
	}
	// Dynamic arrays carry their own allocator, so they are freed without one.
	delete(b.loops)
	delete(b.closed)
	delete(b.scratch)
}

// Counts `count` more vertices against the import budget, flagging the build when it is blown.
@(private = "file")
dxf_build_budget_ok :: proc(b: ^DXF_Build, count: int) -> bool {
	if count <= 0 {
		return false
	}
	if b.total_points + count <= DXF_MAX_TOTAL_VERTICES {
		return true
	}
	b.budget_exceeded = true
	return false
}

// Copies the scratch polyline into an exactly sized, caller-owned slice.
// Degenerate loops (fewer than 2 points, or fewer than 3 for a closed loop) are dropped.
@(private = "file")
dxf_build_push :: proc(b: ^DXF_Build, points: [][2]f64, closed: bool) -> bool {
	if len(points) < 2 {
		return false
	}
	if closed && len(points) < 3 {
		return false
	}
	if !dxf_build_budget_ok(b, len(points)) {
		return false
	}
	// One allocator expression for both the `make` here and the `delete` in dxf_build_destroy.
	alloc := dxf_build_allocator(b)
	final := make([][2]f64, len(points), alloc)
	copy(final, points)
	b.total_points += len(points)
	append(&b.loops, final)
	append(&b.closed, closed)
	return true
}

// Takes ownership of an exactly sized `points` slice instead of copying it, removing one full
// coordinate copy from the direct circle/arc/polyline emit paths. The slice is released on drop.
@(private = "file")
dxf_build_adopt :: proc(b: ^DXF_Build, points: [][2]f64, closed: bool) -> bool {
	if len(points) < 2 || (closed && len(points) < 3) || !dxf_build_budget_ok(b, len(points)) {
		alloc := dxf_build_allocator(b)
		delete(points, alloc)
		return false
	}
	b.total_points += len(points)
	append(&b.loops, points)
	append(&b.closed, closed)
	return true
}

// Hands the accumulated loops to the caller: the per-loop slices transfer ownership, only the
// bookkeeping arrays are freed here. `dxf_build_destroy` must not be called afterwards.
@(private = "file")
dxf_build_release :: proc(b: ^DXF_Build) -> (loops: [][][2]f64, is_closed: []bool) {
	n := len(b.loops)
	if n == 0 {
		return nil, nil
	}
	alloc := dxf_build_allocator(b)
	loops = make([][][2]f64, n, alloc)
	copy(loops, b.loops[:])
	is_closed = make([]bool, n, alloc)
	copy(is_closed, b.closed[:])
	delete(b.loops)
	delete(b.closed)
	delete(b.scratch)
	return loops, is_closed
}

@(private = "file")
dxf_append_unique :: proc(points: ^[dynamic][2]f64, p: [2]f64, tol_sq: f64) {
	if len(points) > 0 && dxf_dist2(points[len(points) - 1], p) <= tol_sq {
		return
	}
	append(points, p)
}

@(private = "file")
dxf_reverse :: proc(points: ^[dynamic][2]f64) {
	n := len(points)
	if n < 2 {
		return
	}
	i := 0
	j := n - 1
	for i < j {
		tmp := points[i]
		points[i] = points[j]
		points[j] = tmp
		i += 1
		j -= 1
	}
}

// Proportional segment count for a sweep of `sweep_rad` radians: a full turn gets `arc_segs`
// segments, a quarter turn a quarter of them, with a floor of 2 so an arc is never one chord.
// `arc_segs` is clamped to [DXF_ARC_MIN_SEGMENTS, DXF_MAX_ARC_SEGMENTS] so no single sweep can
// produce an unbounded vertex count.
@(private = "file")
dxf_arc_steps :: proc(sweep_rad: f64, arc_segs: int) -> int {
	base := clamp(arc_segs, DXF_ARC_MIN_SEGMENTS, DXF_MAX_ARC_SEGMENTS)
	if !dxf_finite(sweep_rad) {
		return base
	}
	turns := math.abs(sweep_rad) / (2.0 * math.PI)
	steps := int(math.ceil(turns * f64(base)))
	return clamp(steps, 2, base)
}

// Samples a DXF bulge arc from `p1` to `p2` (p1 already appended by the caller) into `out`.
// bulge = tan(theta/4) with theta the included angle, positive for a counterclockwise arc, so
// the center sits at  mid + left_normal(p1->p2) * (chord/4) * (1 - bulge^2) / bulge.
// The arc end point is emitted exactly, never through trigonometry.
@(private = "file")
dxf_bulge_arc :: proc(
	p1: [2]f64,
	p2: [2]f64,
	bulge: f64,
	arc_segs: int,
	tol_sq: f64,
	out: ^[dynamic][2]f64,
) {
	if !dxf_pt_ok(p1) || !dxf_pt_ok(p2) || !dxf_finite(bulge) {
		return
	}
	theta := 4.0 * math.atan(bulge)
	dx := p2[0] - p1[0]
	dy := p2[1] - p1[1]
	chord := math.sqrt(dx * dx + dy * dy)
	if math.abs(theta) < DXF_BULGE_EPS || !(chord > 0) {
		dxf_append_unique(out, p2, tol_sq)
		return
	}
	// Unit left normal of the chord direction.
	nx := -dy / chord
	ny := dx / chord
	offset := (chord * 0.25) * (1.0 - bulge * bulge) / bulge
	cx := (p1[0] + p2[0]) * 0.5 + nx * offset
	cy := (p1[1] + p2[1]) * 0.5 + ny * offset
	radius := chord * (1.0 + bulge * bulge) / (4.0 * math.abs(bulge))
	if !dxf_finite(cx) || !dxf_finite(cy) || !(radius > 0) || !dxf_finite(radius) {
		dxf_append_unique(out, p2, tol_sq)
		return
	}
	start := math.atan2(p1[1] - cy, p1[0] - cx)
	steps := dxf_arc_steps(theta, arc_segs)
	for i in 1 ..< steps {
		angle := start + theta * f64(i) / f64(steps)
		dxf_append_unique(
			out,
			[2]f64{cx + radius * math.cos(angle), cy + radius * math.sin(angle)},
			tol_sq,
		)
	}
	dxf_append_unique(out, p2, tol_sq)
}

// ---------------------------------------------------------------------------------------------
// Entity state machine
// ---------------------------------------------------------------------------------------------

@(private = "file")
DXF_Section :: enum {
	None,
	Header,
	Entities,
	Other,
}

@(private = "file")
DXF_Ent :: enum {
	None,
	Line,
	Circle,
	Arc,
	LWPolyline,
	// Legacy `POLYLINE` + `VERTEX`... + `SEQEND` polyline: shares the vertex/bulge path with
	// LWPOLYLINE but spans several records.
	Polyline,
}

@(private = "file")
DXF_Seg :: struct {
	a: [2]f64,
	b: [2]f64,
}

@(private = "file")
DXF_Vert :: struct {
	p:     [2]f64,
	bulge: f64,
}

@(private = "file")
DXF_Counts :: struct {
	lines:       int,
	circles:     int,
	arcs:        int,
	lwpolylines: int,
	polylines:   int,
	entities:    int,
}

@(private = "file")
DXF_Ent_State :: struct {
	kind:      DXF_Ent,
	closed:    bool,
	bad:       bool,
	// True while group values belong to a `VERTEX` record of the open POLYLINE, whose code 70 is
	// a vertex flag set (bit 1 = curve-fit vertex), not the polyline's closed/mesh flags.
	in_vertex: bool,
	center:    [2]f64,
	radius:    f64,
	start_deg: f64,
	end_deg:   f64,
	a:         [2]f64,
	b:         [2]f64,
	has_a:     bool,
	has_b:     bool,
	verts:     [dynamic]DXF_Vert,
	arc_segs:  int,
}

// Reads one group value into the pending entity, flagging the entity as unparsable on failure so
// a corrupt number can never silently become a zero coordinate.
@(private = "file")
dxf_field :: proc(st: ^DXF_Ent_State, text: []byte) -> f64 {
	value, ok := dxf_parse_f64(text)
	if !ok {
		st.bad = true
	}
	return value
}

// Appends a polyline vertex from group code 10, flagging the entity as unparsable once the
// per-polyline vertex cap is reached (one record with a million vertices is corruption).
@(private = "file")
dxf_state_push_vert :: proc(st: ^DXF_Ent_State, text: []byte) {
	if len(st.verts) >= DXF_MAX_POLYLINE_VERTS {
		st.bad = true
		return
	}
	append(&st.verts, DXF_Vert{p = {dxf_field(st, text), 0}})
}

// Fills the pending vertex's Y coordinate (group code 20); ignored when none is pending.
@(private = "file")
dxf_state_set_vert_y :: proc(st: ^DXF_Ent_State, text: []byte) {
	if len(st.verts) > 0 {
		st.verts[len(st.verts) - 1].p[1] = dxf_field(st, text)
	}
}

// Fills the pending vertex's bulge (group code 42): the arc leaving that vertex.
@(private = "file")
dxf_state_set_vert_bulge :: proc(st: ^DXF_Ent_State, text: []byte) {
	if len(st.verts) > 0 {
		st.verts[len(st.verts) - 1].bulge = dxf_field(st, text)
	}
}

// Reads the `(2, name)` pair that follows `0 SECTION`.
@(private = "file")
dxf_read_section_name :: proc(lexer: ^DXF_Lexer) -> DXF_Section {
	code_line, code_ok := dxf_lex_next(lexer)
	if !code_ok {
		return .None
	}
	name, name_ok := dxf_lex_next(lexer)
	if !name_ok {
		return .None
	}
	if !dxf_line_eq(code_line, "2") {
		return .Other
	}
	if dxf_line_eq(name, "HEADER") {
		return .Header
	}
	if dxf_line_eq(name, "ENTITIES") {
		return .Entities
	}
	return .Other
}

@(private = "file")
dxf_emit_circle :: proc(st: ^DXF_Ent_State, b: ^DXF_Build) -> bool {
	if !dxf_pt_ok(st.center) || !(st.radius > 0) || !dxf_finite(st.radius) {
		return false
	}
	steps := min(max(st.arc_segs, DXF_CIRCLE_MIN_SEGMENTS), DXF_MAX_ARC_SEGMENTS)
	// Built straight into its final, exactly sized slice: no scratch pass, no second copy.
	alloc := dxf_build_allocator(b)
	ring := make([][2]f64, steps, alloc)
	for i in 0 ..< steps {
		angle := 2.0 * math.PI * f64(i) / f64(steps)
		ring[i] = {st.center[0] + st.radius * math.cos(angle), st.center[1] + st.radius * math.sin(angle)}
	}
	return dxf_build_adopt(b, ring, true)
}

// Normalizes a raw DXF end-start difference, in degrees, into [0, 360).
// Angles this large carry no usable fraction of a degree left in an f64 (the ulp is already above
// 360 degrees), so they are rejected instead of cancelling away every significant bit.
@(private = "file")
dxf_norm_sweep_deg :: proc(raw: f64) -> f64 {
	if !dxf_finite(raw) || math.abs(raw) > 360.0 * f64(1 << 30) {
		return 0
	}
	sweep := raw - math.floor(raw / 360.0) * 360.0
	if sweep < 0 {
		sweep += 360.0
	}
	if sweep >= 360.0 {
		sweep -= 360.0
	}
	return sweep
}

@(private = "file")
dxf_emit_arc :: proc(st: ^DXF_Ent_State, b: ^DXF_Build) -> bool {
	if !dxf_pt_ok(st.center) || !(st.radius > 0) || !dxf_finite(st.radius) {
		return false
	}
	// DXF arcs are always counterclockwise: an end at or below the start wraps by a full turn.
	// A wrap of a whole turn (start == end, or 360 degrees of sweep) is a closed circle, not an
	// open arc that a later triangulation would leave unclosed.
	sweep_deg := dxf_norm_sweep_deg(st.end_deg - st.start_deg)
	start := st.start_deg * DXF_DEG_TO_RAD
	if !dxf_finite(start) {
		return false
	}
	alloc := dxf_build_allocator(b)
	full := sweep_deg <= DXF_FULL_TURN_EPS_DEG || 360.0 - sweep_deg <= DXF_FULL_TURN_EPS_DEG
	if full {
		steps := dxf_arc_steps(2.0 * math.PI, st.arc_segs)
		ring := make([][2]f64, steps, alloc)
		for i in 0 ..< steps {
			angle := start + 2.0 * math.PI * f64(i) / f64(steps)
			ring[i] = {st.center[0] + st.radius * math.cos(angle), st.center[1] + st.radius * math.sin(angle)}
		}
		return dxf_build_adopt(b, ring, true)
	}
	sweep := sweep_deg * DXF_DEG_TO_RAD
	steps := dxf_arc_steps(sweep, st.arc_segs)
	pts := make([][2]f64, steps + 1, alloc)
	for i in 0 ..= steps {
		angle := start + sweep * f64(i) / f64(steps)
		pts[i] = {st.center[0] + st.radius * math.cos(angle), st.center[1] + st.radius * math.sin(angle)}
	}
	return dxf_build_adopt(b, pts, false)
}

@(private = "file")
dxf_emit_lwpolyline :: proc(st: ^DXF_Ent_State, b: ^DXF_Build) -> bool {
	count := len(st.verts)
	if count < 2 {
		return false
	}
	for vert in st.verts {
		if !dxf_pt_ok(vert.p) || !dxf_finite(vert.bulge) {
			return false
		}
	}
	curved := false
	for vert in st.verts {
		if math.abs(vert.bulge) > DXF_BULGE_EPS {
			curved = true
			break
		}
	}
	// Weld tolerance in drawing units, so an inch or meter drawing welds at the same 0.1 um.
	tol_sq := dxf_build_weld_sq(b)
	if !curved {
		// Straight polyline: copy the vertices once, straight into the final slice.
		// A closed loop must not repeat its first vertex.
		if st.closed && count > 2 && dxf_near(st.verts[count - 1].p, st.verts[0].p, tol_sq) {
			count -= 1
		}
		alloc := dxf_build_allocator(b)
		pts := make([][2]f64, count, alloc)
		for i in 0 ..< count {
			pts[i] = st.verts[i].p
		}
		return dxf_build_adopt(b, pts, st.closed)
	}
	segments := count - 1
	if st.closed {
		segments = count
	}
	resize(&b.scratch, 0)
	append(&b.scratch, st.verts[0].p)
	for i in 0 ..< segments {
		if b.total_points + len(b.scratch) > DXF_MAX_TOTAL_VERTICES {
			b.budget_exceeded = true
			resize(&b.scratch, 0)
			return false
		}
		from := st.verts[i]
		to := st.verts[(i + 1) % count]
		if math.abs(from.bulge) > DXF_BULGE_EPS {
			dxf_bulge_arc(from.p, to.p, from.bulge, st.arc_segs, tol_sq, &b.scratch)
		} else {
			dxf_append_unique(&b.scratch, to.p, tol_sq)
		}
	}
	// A closed loop must not repeat its first vertex: the wrap segment already ends there.
	if st.closed && len(b.scratch) >= 3 && dxf_near(b.scratch[len(b.scratch) - 1], b.scratch[0], tol_sq) {
		pop(&b.scratch)
	}
	return dxf_build_push(b, b.scratch[:], st.closed)
}

// Converts the entity accumulated in `st` into output geometry and resets it.
// Returns the entity kind that actually produced geometry (`.None` when it was dropped).
@(private = "file")
dxf_emit_entity :: proc(st: ^DXF_Ent_State, b: ^DXF_Build, segs: ^[dynamic]DXF_Seg) -> DXF_Ent {
	emitted := DXF_Ent.None
	if !st.bad {
		switch st.kind {
		case .None:
			break
		case .Line:
			if st.has_a && st.has_b && dxf_pt_ok(st.a) && dxf_pt_ok(st.b) && dxf_dist2(st.a, st.b) > 0 {
				if len(segs) >= DXF_MAX_LINE_SEGMENTS {
					b.budget_exceeded = true
				} else {
					append(segs, DXF_Seg{a = st.a, b = st.b})
					emitted = .Line
				}
			}
		case .Circle:
			if dxf_emit_circle(st, b) {
				emitted = .Circle
			}
		case .Arc:
			if dxf_emit_arc(st, b) {
				emitted = .Arc
			}
		case .LWPolyline:
			if dxf_emit_lwpolyline(st, b) {
				emitted = .LWPolyline
			}
		case .Polyline:
			// VERTEX/VERTEX/SEQEND is accumulated into the same vertex list as LWPOLYLINE.
			if dxf_emit_lwpolyline(st, b) {
				emitted = .Polyline
			}
		}
	}
	st.kind = .None
	st.closed = false
	st.bad = false
	st.in_vertex = false
	st.center = {}
	st.radius = 0
	st.start_deg = 0
	st.end_deg = 0
	st.a = {}
	st.b = {}
	st.has_a = false
	st.has_b = false
	resize(&st.verts, 0)
	return emitted
}

@(private = "file")
dxf_tally :: proc(counts: ^DXF_Counts, kind: DXF_Ent) {
	switch kind {
	case .None:
		break
	case .Line:
		counts.lines += 1
		counts.entities += 1
	case .Circle:
		counts.circles += 1
		counts.entities += 1
	case .Arc:
		counts.arcs += 1
		counts.entities += 1
	case .LWPolyline:
		counts.lwpolylines += 1
		counts.entities += 1
	case .Polyline:
		counts.polylines += 1
		counts.entities += 1
	}
}

// Uniform-grid endpoint hash: quantizes segment endpoints into square cells of one weld
// tolerance and keeps `head`/`next` chain lists per slot. Every endpoint within DXF_WELD_MM of a
// probe therefore sits in the probe cell or one of its 8 neighbours, which turns the old O(N^2)
// scan into an expected O(N) walk that still picks the nearest match, not the first one.
@(private = "file")
DXF_Weld_Grid :: struct {
	cell: f64,
	mask: int,
	head: []int, // per slot: first endpoint index, -1 when the slot is empty
	next: []int, // per endpoint: next endpoint index in the same slot, -1 at the end
}

// Cell coordinate of `x`, clamped to DXF_GRID_CELL_LIMIT so a wild coordinate cannot overflow
// the i64 key.
@(private = "file")
dxf_grid_cell :: proc(x: f64, cell: f64) -> i64 {
	q := math.floor(x / cell)
	if q > DXF_GRID_CELL_LIMIT {
		return 4_000_000_000_000_000_000
	}
	if q < -DXF_GRID_CELL_LIMIT {
		return -4_000_000_000_000_000_000
	}
	return i64(q)
}

@(private = "file")
dxf_grid_hash :: proc(qx, qy: i64) -> int {
	h := u64(qx) * 0x9E37_79B9_7F4A_7C15 + u64(qy) * 0xC2B2_AE3D_27D4_EB4F
	h ~= h >> 29
	h *= 0xBF58_476D_1CE4_E5B9
	h ~= h >> 32
	return int(h)
}

// Indexes both endpoints of every segment once. The grid is never mutated afterwards: consumed
// segments are skipped through `used`, so chaining allocates nothing per step.
@(private = "file")
dxf_grid_build :: proc(segs: []DXF_Seg, allocator: mem.Allocator) -> DXF_Weld_Grid {
	grid := DXF_Weld_Grid{cell = DXF_CHAIN_CELL_MM}
	n := len(segs)
	if n == 0 {
		return grid
	}
	capacity := 16
	for capacity < 4 * n {
		capacity *= 2
	}
	grid.mask = capacity - 1
	grid.head = make([]int, capacity, allocator)
	grid.next = make([]int, 2 * n, allocator)
	for i in 0 ..< capacity {
		grid.head[i] = -1
	}
	for i in 0 ..< 2 * n {
		grid.next[i] = -1
	}
	for seg, s in segs {
		for k in 0 ..< 2 {
			p := seg.a
			if k == 1 {
				p = seg.b
			}
			if !dxf_pt_ok(p) {
				continue
			}
			slot := dxf_grid_hash(
				dxf_grid_cell(p[0], grid.cell),
				dxf_grid_cell(p[1], grid.cell),
			) & grid.mask
			e := 2 * s + k
			grid.next[e] = grid.head[slot]
			grid.head[slot] = e
		}
	}
	return grid
}

@(private = "file")
dxf_grid_destroy :: proc(grid: ^DXF_Weld_Grid, allocator: mem.Allocator) {
	delete(grid.head, allocator)
	delete(grid.next, allocator)
	grid^ = {}
}

// Nearest still-unused segment endpoint within the weld tolerance of `p`, together with that
// segment and its far end. Nearest-match (not first-match) keeps chaining stable where several
// segments meet one vertex.
@(private = "file")
dxf_grid_find :: proc(
	grid: ^DXF_Weld_Grid,
	segs: []DXF_Seg,
	used: []bool,
	p: [2]f64,
) -> (segment: int, far: [2]f64, found: bool) {
	if len(grid.head) == 0 || !dxf_pt_ok(p) {
		return
	}
	qx := dxf_grid_cell(p[0], grid.cell)
	qy := dxf_grid_cell(p[1], grid.cell)
	best := 0.0
	for oy in -1 ..= 1 {
		for ox in -1 ..= 1 {
			slot := dxf_grid_hash(qx + i64(ox), qy + i64(oy)) & grid.mask
			for e := grid.head[slot]; e >= 0; e = grid.next[e] {
				s := e / 2
				if used[s] {
					continue
				}
				near_end := segs[s].a
				far_end := segs[s].b
				if (e & 1) == 1 {
					near_end = segs[s].b
					far_end = segs[s].a
				}
				d2 := dxf_dist2(p, near_end)
				if !(d2 <= DXF_WELD_SQ_MM2) {
					continue
				}
				if !found || d2 < best {
					found = true
					best = d2
					segment = s
					far = far_end
				}
			}
		}
	}
	return
}

// Chains loose `LINE` segments end to end (welding within DXF_WELD_MM) into polylines.
// The chain grows from its tail, and flips to grow from its head when the tail stalls, so a
// reversed or unordered segment list still closes into a single loop. Endpoint lookups go
// through the quantized grid above, so N segments chain in expected O(N).
@(private = "file")
dxf_chain_segments :: proc(b: ^DXF_Build, segs: []DXF_Seg) {
	n := len(segs)
	if n == 0 {
		return
	}
	alloc := dxf_build_allocator(b)
	used := make([]bool, n, alloc)
	defer delete(used, alloc)
	grid := dxf_grid_build(segs, alloc)
	defer dxf_grid_destroy(&grid, alloc)

	for i in 0 ..< n {
		if used[i] {
			continue
		}
		used[i] = true
		resize(&b.scratch, 0)
		append(&b.scratch, segs[i].a)
		dxf_append_unique(&b.scratch, segs[i].b, DXF_WELD_SQ_MM2)
		for {
			tail := b.scratch[len(b.scratch) - 1]
			if next_seg, far, tail_found := dxf_grid_find(&grid, segs, used, tail); tail_found {
				used[next_seg] = true
				dxf_append_unique(&b.scratch, far, DXF_WELD_SQ_MM2)
				continue
			}
			head := b.scratch[0]
			if prev_seg, far, head_found := dxf_grid_find(&grid, segs, used, head); head_found {
				used[prev_seg] = true
				dxf_reverse(&b.scratch)
				dxf_append_unique(&b.scratch, far, DXF_WELD_SQ_MM2)
				continue
			}
			break
		}

		closed := false
		if len(b.scratch) > 2 && dxf_near(b.scratch[0], b.scratch[len(b.scratch) - 1], DXF_WELD_SQ_MM2) {
			closed = true
			pop(&b.scratch)
		}
		dxf_build_push(b, b.scratch[:], closed)
	}
}

// Scales every accumulated coordinate from drawing units to millimeters.
@(private = "file")
dxf_scale_geometry :: proc(b: ^DXF_Build, segs: []DXF_Seg, scale: f64) {
	if scale == 1.0 {
		return
	}
	for &loop in b.loops {
		for &p in loop {
			p[0] *= scale
			p[1] *= scale
		}
	}
	for &seg in segs {
		seg.a[0] *= scale
		seg.a[1] *= scale
		seg.b[0] *= scale
		seg.b[1] *= scale
	}
}

// ---------------------------------------------------------------------------------------------
// Entry points
// ---------------------------------------------------------------------------------------------

// Parses an AutoCAD ASCII DXF document held in memory. `arc_segs` is the segment count for one
// full turn of a circle/arc/bulge sweep; circles never get fewer than 16 segments.
// `err_msg` points at a caller-owned-free formatted message (temporary allocator) and is only
// meaningful when `ok` is false. On success the caller owns `res` and must call
// dxf_import_destroy; on failure `res` is the zero value and nothing leaks.
dxf_parse_bytes :: proc(
	data: []byte,
	arc_segs := 32,
	allocator := context.allocator,
) -> (res: DXF_Import_Result, err_msg: string, ok: bool) {
	if len(data) == 0 {
		return {}, "dxf_parse_bytes: input is empty; expected an AutoCAD ASCII DXF document", false
	}

	build := DXF_Build{
		loops     = make([dynamic][][2]f64, 0, 8, allocator),
		closed    = make([dynamic]bool, 0, 8, allocator),
		scratch   = make([dynamic][2]f64, 0, 64, allocator),
		allocator = allocator,
	}
	released := false
	defer {
		if !released {
			dxf_build_destroy(&build)
		}
	}

	segs := make([dynamic]DXF_Seg, 0, 64, allocator)
	defer delete(segs)

	state := DXF_Ent_State{
		verts    = make([dynamic]DXF_Vert, 0, 16, allocator),
		arc_segs = clamp(arc_segs, DXF_ARC_MIN_SEGMENTS, DXF_MAX_ARC_SEGMENTS),
	}
	defer delete(state.verts)

	lexer := DXF_Lexer{data = data}
	section := DXF_Section.None
	header_var: []byte
	insunits := 0
	counts := DXF_Counts{}
	// Every `code == 0` record, supported or not, counts against DXF_MAX_ENTITIES: a file stuffed
	// with a million skipped `TEXT`/`DIMENSION` records is still a hostile file.
	entity_records := 0
	over_budget := false

	for {
		line_start := lexer.pos
		code_line, code_ok := dxf_lex_next(&lexer)
		if !code_ok {
			break
		}
		if len(code_line) == 0 {
			continue
		}
		code, code_parsed := dxf_parse_int(code_line)
		if !code_parsed {
			// Silently skipping would desynchronize every later (code, value) pair in the file.
			return {}, fmt.tprintf(
				"dxf_parse_bytes: non-numeric group code at byte offset %d (found %q); expected a small integer such as 0, 10 or 70, so the file is likely a binary DXB or a truncated ASCII DXF",
				line_start,
				string(code_line),
			), false
		}
		value, value_ok := dxf_lex_next(&lexer)
		if !value_ok {
			break
		}

		if code == 0 {
			entity_records += 1
			// A `VERTEX` record extends the currently open POLYLINE: it must not emit and reset,
			// its 10/20/42 groups are just another vertex of the same polyline.
			if state.kind == .Polyline && dxf_line_eq(value, "VERTEX") {
				state.in_vertex = true
				continue
			}
			// Every other entity ends at the next group code 0, so emit before opening a record.
			dxf_tally(&counts, dxf_emit_entity(&state, &build, &segs))
			if build.budget_exceeded || entity_records > DXF_MAX_ENTITIES {
				over_budget = true
				break
			}
			if dxf_line_eq(value, "SECTION") {
				section = dxf_read_section_name(&lexer)
			} else if dxf_line_eq(value, "ENDSEC") {
				section = .None
			} else if dxf_line_eq(value, "EOF") {
				break
			} else if section == .Entities {
				if dxf_line_eq(value, "LINE") {
					state.kind = .Line
				} else if dxf_line_eq(value, "CIRCLE") {
					state.kind = .Circle
				} else if dxf_line_eq(value, "ARC") {
					state.kind = .Arc
				} else if dxf_line_eq(value, "LWPOLYLINE") {
					state.kind = .LWPolyline
				} else if dxf_line_eq(value, "POLYLINE") {
					// Legacy polyline: header record now, VERTEX records next, SEQEND closes it.
					state.kind = .Polyline
				}
			}
			continue
		}

		if section == .Header {
			if code == 9 {
				header_var = value
			} else if code == 70 && dxf_line_eq(header_var, "$INSUNITS") {
				if units, units_ok := dxf_parse_int(value); units_ok {
					insunits = units
					// Parse-time welding (bulge arcs, polyline seams) works in drawing units.
					build.weld_tol_sq = dxf_weld_tol_sq(dxf_insunits_to_mm(units))
				}
			}
			continue
		}
		if section != .Entities {
			continue
		}

		switch state.kind {
		case .None:
			break
		case .Line:
			if code == 10 {
				state.a[0] = dxf_field(&state, value)
				state.has_a = true
			} else if code == 20 {
				state.a[1] = dxf_field(&state, value)
			} else if code == 11 {
				state.b[0] = dxf_field(&state, value)
				state.has_b = true
			} else if code == 21 {
				state.b[1] = dxf_field(&state, value)
			}
		case .Circle, .Arc:
			if code == 10 {
				state.center[0] = dxf_field(&state, value)
			} else if code == 20 {
				state.center[1] = dxf_field(&state, value)
			} else if code == 40 {
				state.radius = dxf_field(&state, value)
			} else if code == 50 {
				state.start_deg = dxf_field(&state, value)
			} else if code == 51 {
				state.end_deg = dxf_field(&state, value)
			}
		case .LWPolyline:
			if code == 10 {
				dxf_state_push_vert(&state, value)
			} else if code == 20 {
				dxf_state_set_vert_y(&state, value)
			} else if code == 42 {
				dxf_state_set_vert_bulge(&state, value)
			} else if code == 70 {
				if flags, flags_ok := dxf_parse_int(value); flags_ok {
					state.closed = (flags & 1) != 0
				}
			}
		case .Polyline:
			if !state.in_vertex {
				// POLYLINE header record. Code 70 is the polyline flag set: bit 1 = closed, and
				// bits 16/64 = polygon mesh / polyface mesh, which are 3D surfaces, not a 2D
				// profile. The header's 10/20/30 groups are a dummy elevation point, never a
				// vertex, so they are deliberately ignored here.
				if code == 70 {
					if flags, flags_ok := dxf_parse_int(value); flags_ok {
						state.closed = (flags & 1) != 0
						if (flags & (16 | 64)) != 0 {
							state.bad = true
						}
					}
				}
			} else if code == 10 {
				// VERTEX record: code 70 here is a vertex flag set (bit 1 is "curve-fit vertex"),
				// which must never be mistaken for the polyline's closed flag.
				dxf_state_push_vert(&state, value)
			} else if code == 20 {
				dxf_state_set_vert_y(&state, value)
			} else if code == 42 {
				dxf_state_set_vert_bulge(&state, value)
			}
		}
	}
	// Flush a trailing entity when the file ends without a 0/EOF record.
	dxf_tally(&counts, dxf_emit_entity(&state, &build, &segs))

	if build.budget_exceeded || over_budget {
		return {}, fmt.tprintf(
			"dxf_parse_bytes: drawing exceeds the 2D import budget (at most %d vertices, %d loose LINE segments and %d entities); split the DXF into smaller files",
			DXF_MAX_TOTAL_VERTICES,
			DXF_MAX_LINE_SEGMENTS,
			DXF_MAX_ENTITIES,
		), false
	}

	if len(build.loops) == 0 && len(segs) == 0 {
		return {}, "dxf_parse_bytes: no LINE/CIRCLE/ARC/LWPOLYLINE/POLYLINE geometry found in ENTITIES; the file may be binary (DXB), 3D-only, or truncated", false
	}

	scale := dxf_insunits_to_mm(insunits)
	if !dxf_finite(scale) || !(scale > 0) {
		return {}, fmt.tprintf(
			"dxf_parse_bytes: $INSUNITS %d produced an invalid millimeter scale; set $INSUNITS to 4 (millimeters)",
			insunits,
		), false
	}
	dxf_scale_geometry(&build, segs[:], scale)
	dxf_chain_segments(&build, segs[:])

	closed_count := 0
	for flag in build.closed {
		if flag {
			closed_count += 1
		}
	}
	if len(build.loops) == 0 {
		return {}, "dxf_parse_bytes: geometry produced no usable loops (degenerate or zero-length entities only)", false
	}

	res.loops, res.is_closed = dxf_build_release(&build)
	released = true
	res.allocator = allocator
	res.stats = DXF_Import_Stats{
		insunits     = insunits,
		scale_to_mm  = scale,
		lines        = counts.lines,
		circles      = counts.circles,
		arcs         = counts.arcs,
		lwpolylines  = counts.lwpolylines,
		polylines    = counts.polylines,
		loops_closed = closed_count,
		loops_open   = len(res.is_closed) - closed_count,
	}
	ok = true
	return
}

// Reads and parses an ASCII DXF file. The file bytes live in the temporary allocator; the parsed
// loops live in `allocator` and are released with dxf_import_destroy.
// The path is stat-guarded before the read: a non-regular file (FIFO, /dev/zero) or a file above
// DXF_MAX_FILE_BYTES is rejected instead of slurped.
dxf_load_file :: proc(
	path: string,
	arc_segs := 32,
	allocator := context.allocator,
) -> (res: DXF_Import_Result, err_msg: string, ok: bool) {
	fi, stat_err := os.stat(path, context.temp_allocator)
	if stat_err != nil {
		return {}, fmt.tprintf("dxf_load_file: cannot stat %q: %v", path, stat_err), false
	}
	defer os.file_info_delete(fi, context.temp_allocator)
	if fi.type != .Regular {
		return {}, fmt.tprintf(
			"dxf_load_file: %q is not a regular file (%v); pass a path to an ASCII DXF file",
			path,
			fi.type,
		), false
	}
	if fi.size > i64(DXF_MAX_FILE_BYTES) {
		return {}, fmt.tprintf(
			"dxf_load_file: %q is %d bytes, above the %d byte (256 MiB) ASCII DXF cap; split the drawing or convert it to a smaller file",
			path,
			fi.size,
			DXF_MAX_FILE_BYTES,
		), false
	}
	data, read_err := os.read_entire_file_from_path(path, context.temp_allocator)
	if read_err != nil {
		return {}, fmt.tprintf("dxf_load_file: cannot read %q: %v", path, read_err), false
	}
	// Up to DXF_MAX_FILE_BYTES (256 MiB) would otherwise stay on the temp allocator.
	defer delete(data, context.temp_allocator)
	return dxf_parse_bytes(data, arc_segs, allocator)
}
