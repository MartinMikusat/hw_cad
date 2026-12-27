package sketch2d

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"

// Role: Pure-Odin AutoCAD ASCII DXF 2D importer, the inverse of `export_dxf_ascii` in
// discretize.odin. Reads `LINE`, `CIRCLE`, `ARC` and `LWPOLYLINE` (including bulge arcs and the
// closed flag) out of the ENTITIES section, honors the HEADER `$INSUNITS` variable to scale every
// coordinate to millimeters, and returns mm-space [2]f64 loops (closed or open) that feed
// triangulate_loops_mm, hw_polygon booleans, and brep extrusion directly.
// Wiring: dxf_load_file -> dxf_parse_bytes -> DXF_Import_Result. The result owns every loop and
// is released with dxf_import_destroy; every allocation goes through the caller's allocator and
// there is no global state.

// Endpoint weld tolerance for chaining loose `LINE` entities into polylines, in millimeters.
DXF_WELD_MM :: 1e-4
// Squared weld tolerance: compared directly against squared distances (no sqrt per test).
DXF_WELD_SQ_MM2 :: DXF_WELD_MM * DXF_WELD_MM
// A circle is emitted as a closed polygon with at least this many segments.
DXF_CIRCLE_MIN_SEGMENTS :: 16
// Minimum angular resolution for arc/bulge sweeps, in segments per full turn.
DXF_ARC_MIN_SEGMENTS :: 4
// Below this bulge magnitude the "arc" is a straight chord (tan(theta/4) ~ 0).
DXF_BULGE_EPS :: 1e-12
// DXF angles are degrees; geometry is radians.
DXF_DEG_TO_RAD :: math.PI / 180.0

// Summary of what a DXF import saw and produced.
DXF_Import_Stats :: struct {
	insunits:     int,
	scale_to_mm:  f64,
	lines:        int,
	circles:      int,
	arcs:         int,
	lwpolylines:  int,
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
// 0 (unitless), 3 (miles) and unknown codes keep raw units (factor 1.0) rather than guessing.
dxf_insunits_to_mm :: proc(code: int) -> f64 {
	switch code {
	case 1:
		return 25.4
	case 2:
		return 304.8
	case 4:
		return 1.0
	case 5:
		return 10.0
	case 6:
		return 1000.0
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
dxf_near :: proc(a, b: [2]f64) -> bool {
	return dxf_dist2(a, b) <= DXF_WELD_SQ_MM2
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

// Decimal integer group code / flag. Rejects empty input, stray signs and trailing junk.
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
		acc = acc * 10 + int(c - '0')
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

// Decimal floating point group value, parsed in place so no temporary string is allocated.
// Accepts `[+-]digits[.digits][(e|E)[+-]digits]`; anything else is a parse failure.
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
	digits := 0
	for i < n && text[i] >= '0' && text[i] <= '9' {
		mantissa = mantissa * 10.0 + f64(text[i] - '0')
		digits += 1
		i += 1
	}
	fraction := 0.0
	fraction_div := 1.0
	if i < n && text[i] == '.' {
		i += 1
		for i < n && text[i] >= '0' && text[i] <= '9' {
			fraction = fraction * 10.0 + f64(text[i] - '0')
			fraction_div *= 10.0
			digits += 1
			i += 1
		}
	}
	if digits == 0 {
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
			exponent = exponent * 10 + int(text[i] - '0')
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
	scale := 1.0
	magnitude := exponent
	if magnitude < 0 {
		magnitude = -magnitude
	}
	magnitude = min(magnitude, 400)
	for _ in 0 ..< magnitude {
		scale *= 10.0
	}
	value = mantissa + fraction / fraction_div
	if exponent < 0 {
		value /= scale
	} else if exponent > 0 {
		value *= scale
	}
	if negative {
		value = -value
	}
	return value, true
}

// ---------------------------------------------------------------------------------------------
// Loop assembly
// ---------------------------------------------------------------------------------------------

@(private = "file")
DXF_Build :: struct {
	loops:     [dynamic][][2]f64,
	closed:    [dynamic]bool,
	scratch:   [dynamic][2]f64,
	allocator: mem.Allocator,
}

@(private = "file")
dxf_build_destroy :: proc(b: ^DXF_Build) {
	for loop in b.loops {
		delete(loop, b.allocator)
	}
	delete(b.loops)
	delete(b.closed)
	delete(b.scratch)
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
	final := make([][2]f64, len(points), b.allocator)
	copy(final, points)
	append(&b.loops, final)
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
	loops = make([][][2]f64, n, b.allocator)
	copy(loops, b.loops[:])
	is_closed = make([]bool, n, b.allocator)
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
@(private = "file")
dxf_arc_steps :: proc(sweep_rad: f64, arc_segs: int) -> int {
	base := max(arc_segs, DXF_ARC_MIN_SEGMENTS)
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
		dxf_append_unique(out, p2, DXF_WELD_SQ_MM2)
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
		dxf_append_unique(out, p2, DXF_WELD_SQ_MM2)
		return
	}
	start := math.atan2(p1[1] - cy, p1[0] - cx)
	steps := dxf_arc_steps(theta, arc_segs)
	for i in 1 ..< steps {
		angle := start + theta * f64(i) / f64(steps)
		dxf_append_unique(
			out,
			[2]f64{cx + radius * math.cos(angle), cy + radius * math.sin(angle)},
			DXF_WELD_SQ_MM2,
		)
	}
	dxf_append_unique(out, p2, DXF_WELD_SQ_MM2)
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
}

@(private = "file")
DXF_Ent_State :: struct {
	kind:      DXF_Ent,
	closed:    bool,
	bad:       bool,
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
	steps := max(st.arc_segs, DXF_CIRCLE_MIN_SEGMENTS)
	resize(&b.scratch, 0)
	for i in 0 ..< steps {
		angle := 2.0 * math.PI * f64(i) / f64(steps)
		append(
			&b.scratch,
			[2]f64{st.center[0] + st.radius * math.cos(angle), st.center[1] + st.radius * math.sin(angle)},
		)
	}
	return dxf_build_push(b, b.scratch[:], true)
}

@(private = "file")
dxf_emit_arc :: proc(st: ^DXF_Ent_State, b: ^DXF_Build) -> bool {
	if !dxf_pt_ok(st.center) || !(st.radius > 0) || !dxf_finite(st.radius) {
		return false
	}
	// DXF arcs are always counterclockwise: an end at or below the start wraps by a full turn.
	sweep_deg := st.end_deg - st.start_deg
	if !dxf_finite(sweep_deg) {
		return false
	}
	if sweep_deg <= 0 {
		sweep_deg += 360.0
	}
	start := st.start_deg * DXF_DEG_TO_RAD
	sweep := sweep_deg * DXF_DEG_TO_RAD
	steps := dxf_arc_steps(sweep, st.arc_segs)
	resize(&b.scratch, 0)
	for i in 0 ..= steps {
		angle := start + sweep * f64(i) / f64(steps)
		append(
			&b.scratch,
			[2]f64{st.center[0] + st.radius * math.cos(angle), st.center[1] + st.radius * math.sin(angle)},
		)
	}
	return dxf_build_push(b, b.scratch[:], false)
}

@(private = "file")
dxf_emit_lwpolyline :: proc(st: ^DXF_Ent_State, b: ^DXF_Build) -> bool {
	if len(st.verts) < 2 {
		return false
	}
	for vert in st.verts {
		if !dxf_pt_ok(vert.p) || !dxf_finite(vert.bulge) {
			return false
		}
	}
	count := len(st.verts)
	segments := count - 1
	if st.closed {
		segments = count
	}
	resize(&b.scratch, 0)
	append(&b.scratch, st.verts[0].p)
	for i in 0 ..< segments {
		from := st.verts[i]
		to := st.verts[(i + 1) % count]
		if math.abs(from.bulge) > DXF_BULGE_EPS {
			dxf_bulge_arc(from.p, to.p, from.bulge, st.arc_segs, &b.scratch)
		} else {
			dxf_append_unique(&b.scratch, to.p, DXF_WELD_SQ_MM2)
		}
	}
	// A closed loop must not repeat its first vertex: the wrap segment already ends there.
	if st.closed && len(b.scratch) > 3 && dxf_near(b.scratch[len(b.scratch) - 1], b.scratch[0]) {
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
				append(segs, DXF_Seg{a = st.a, b = st.b})
				emitted = .Line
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
		}
	}
	st.kind = .None
	st.closed = false
	st.bad = false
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
	case .Circle:
		counts.circles += 1
	case .Arc:
		counts.arcs += 1
	case .LWPolyline:
		counts.lwpolylines += 1
	}
}

// Chains loose `LINE` segments end to end (welding within DXF_WELD_MM) into polylines.
// The chain grows from its tail, and flips to grow from its head when the tail stalls, so a
// reversed or unordered segment list still closes into a single loop.
@(private = "file")
dxf_chain_segments :: proc(b: ^DXF_Build, segs: []DXF_Seg) {
	n := len(segs)
	if n == 0 {
		return
	}
	used := make([]bool, n, b.allocator)
	defer delete(used, b.allocator)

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
			extended := false
			for j in 0 ..< n {
				if used[j] {
					continue
				}
				next := [2]f64{}
				if dxf_near(tail, segs[j].a) {
					next = segs[j].b
				} else if dxf_near(tail, segs[j].b) {
					next = segs[j].a
				} else {
					continue
				}
				used[j] = true
				dxf_append_unique(&b.scratch, next, DXF_WELD_SQ_MM2)
				extended = true
				break
			}
			if extended {
				continue
			}
			head := b.scratch[0]
			prev := [2]f64{}
			found := false
			for j in 0 ..< n {
				if used[j] {
					continue
				}
				if dxf_near(head, segs[j].b) {
					prev = segs[j].a
				} else if dxf_near(head, segs[j].a) {
					prev = segs[j].b
				} else {
					continue
				}
				used[j] = true
				found = true
				break
			}
			if !found {
				break
			}
			dxf_reverse(&b.scratch)
			dxf_append_unique(&b.scratch, prev, DXF_WELD_SQ_MM2)
		}

		closed := false
		if len(b.scratch) > 2 && dxf_near(b.scratch[0], b.scratch[len(b.scratch) - 1]) {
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
		arc_segs = max(arc_segs, DXF_ARC_MIN_SEGMENTS),
	}
	defer delete(state.verts)

	lexer := DXF_Lexer{data = data}
	section := DXF_Section.None
	header_var: []byte
	insunits := 0
	counts := DXF_Counts{}

	for {
		code_line, code_ok := dxf_lex_next(&lexer)
		if !code_ok {
			break
		}
		if len(code_line) == 0 {
			continue
		}
		code, code_parsed := dxf_parse_int(code_line)
		if !code_parsed {
			continue
		}
		value, value_ok := dxf_lex_next(&lexer)
		if !value_ok {
			break
		}

		if code == 0 {
			// Every entity ends at the next group code 0, so emit before opening a new record.
			dxf_tally(&counts, dxf_emit_entity(&state, &build, &segs))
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
				append(&state.verts, DXF_Vert{p = {dxf_field(&state, value), 0}})
			} else if code == 20 {
				if len(state.verts) > 0 {
					state.verts[len(state.verts) - 1].p[1] = dxf_field(&state, value)
				}
			} else if code == 42 {
				// Bulge belongs to the vertex it follows, i.e. the segment leaving that vertex.
				if len(state.verts) > 0 {
					state.verts[len(state.verts) - 1].bulge = dxf_field(&state, value)
				}
			} else if code == 70 {
				if flags, flags_ok := dxf_parse_int(value); flags_ok {
					state.closed = (flags & 1) != 0
				}
			}
		}
	}
	// Flush a trailing entity when the file ends without a 0/EOF record.
	dxf_tally(&counts, dxf_emit_entity(&state, &build, &segs))

	if len(build.loops) == 0 && len(segs) == 0 {
		return {}, "dxf_parse_bytes: no LINE/CIRCLE/ARC/LWPOLYLINE geometry found in ENTITIES; the file may be binary (DXB), 3D-only, or truncated", false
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
		loops_closed = closed_count,
		loops_open   = len(res.is_closed) - closed_count,
	}
	ok = true
	return
}

// Reads and parses an ASCII DXF file. The file bytes live in the temporary allocator; the parsed
// loops live in `allocator` and are released with dxf_import_destroy.
dxf_load_file :: proc(
	path: string,
	arc_segs := 32,
	allocator := context.allocator,
) -> (res: DXF_Import_Result, err_msg: string, ok: bool) {
	data, read_err := os.read_entire_file_from_path(path, context.temp_allocator)
	if read_err != nil {
		return {}, fmt.tprintf("dxf_load_file: cannot read %q: %v", path, read_err), false
	}
	return dxf_parse_bytes(data, arc_segs, allocator)
}
