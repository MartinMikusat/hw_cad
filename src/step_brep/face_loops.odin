package step_brep

import "core:math"
import "core:mem"
import "hwcad:nurbs"
import p21 "hwcad:step_p21"

// Role: Resolve STEP ADVANCED_FACE boundary loops into ordered 3D polyline loops.
// Wiring: Consumes step_p21 entities plus analytic.odin and curves.odin; consumed by brep/step_mesh.odin.

// Traversal caps. A corrupt or hostile Part 21 file can otherwise turn one face into
// an unbounded walk (wrapper cycles, runaway ORIENTED_EDGE lists, quadratic sampling)
// that exhausts the arena before any geometry is produced.
FACE_LOOP_MAX_BOUNDS :: 1024   // bounds honoured per ADVANCED_FACE
FACE_LOOP_MAX_EDGES  :: 4096   // ORIENTED_EDGEs honoured per EDGE_LOOP
FACE_LOOP_MAX_POINTS :: 65536  // samples emitted per resolved loop
FACE_LOOP_MAX_SEGS   :: 256    // per-edge sample count upper bound
CURVE_UNWRAP_DEPTH   :: 8      // SURFACE_CURVE/SEAM_CURVE/INTERSECTION_CURVE peel depth
FACE_LOOP_VERT_CACHE :: 4      // id -> point slots per face (tri/quad corners + neighbours)
// Generous closing-gap allowance (millimetres) used when a loop lost an ORIENTED_EDGE:
// larger than real STEP vertex drift, so a repairable gap is still published, but small
// enough that a genuinely open wire is rejected instead of bridged by a bogus chord.
LOOP_CLOSE_TOL_MM    :: 1e-2

Face_Loop_3D :: struct {
	is_outer: bool,
	pts:      [][3]f64,
}

Resolved_Face_Loops :: struct {
	face_id:         u32,
	surface_id:      u32,
	same_sense:      bool,
	has_vertex_loop: bool,
	vertex_loop_pt:  [3]f64,
	loops:           []Face_Loop_3D,
	allocator:       type_of(context.allocator),
}

resolved_face_loops_destroy :: proc(rf: ^Resolved_Face_Loops) {
	if rf.allocator.procedure == nil { return }
	for l in rf.loops {
		delete(l.pts, rf.allocator)
	}
	delete(rf.loops, rf.allocator)
	rf^ = {}
}

// `step_values` slices `pa.values` with no bounds check, so a corrupt `(...)` list
// offset/count (or a truncated arg list) would panic the importer. Clamp the span and
// validate the values buffer before handing out a slice.
step_values_bounded :: proc(pa: ^p21.Parsed_Args, span: p21.Span_U32) -> []p21.Value {
	total := len(pa.values)
	if total == 0 { return nil }
	off := int(span.offset)
	count := int(span.count)
	if off < 0 || count <= 0 || off >= total { return nil }
	if count > total - off { count = total - off }
	return pa.values[off:off + count]
}

// A zero/negative/NaN/Inf length scale would collapse or poison every resolved point.
is_finite_scale :: proc(s: f64) -> bool {
	return s > 0 && !math.is_nan(s) && !math.is_inf(s, 0)
}

// ---------------------------------------------------------------------------
// Zero-allocation argument scanners for the face-loop walk.
//
// `p21.parse_args` + `p21.parsed_args_destroy` materialise a `[]p21.Value` (plus a
// scratch stack) on the temp arena for every VERTEX_POINT, ORIENTED_EDGE, EDGE_CURVE and
// EDGE_LOOP of a file, and a sweep walks ~1.35 million edges. Those four records all have
// one fixed, trivial shape, so they are scanned straight out of `args_raw` instead.
//
// Every scanner is deliberately strict: it accepts only the exact shape it understands and
// reports ok=false for comments (`/* ... */`), `*`/`$` derived values, extra arguments,
// unterminated strings or trailing garbage. The caller then falls back to
// `p21.parse_args`, so parity with the allocating path is structural, not statistical.
// ---------------------------------------------------------------------------

Fast_Scan :: struct {
	s: string,
	i: int,
}

// Skips Part 21 whitespace (` `, `\t`, `\r`, `\n`, exactly like `p21.is_ws`). Returns
// false only when a comment starts here: the allocating parser accepts comments, so the
// caller has to fall back to it instead of guessing.
//
// Hottest leaf of the whole walk (`~1.35 million` edges x two scanners per edge), so it is
// forced inline and keeps its index in a register: one unsigned compare (`b > ' '`) settles
// the common "not whitespace" case, and only a `/*` prefix can still refuse.
fast_scan_ws :: #force_inline proc(sc: ^Fast_Scan) -> bool {
	s := sc.s
	n := len(s)
	i := sc.i
	for i < n {
		b := s[i]
		if b > ' ' {
			break
		}
		if b == ' ' || b == '\t' || b == '\r' || b == '\n' {
			i += 1
			continue
		}
		// A stray control byte is not Part 21 whitespace; `p21.parse_args` owns that
		// rejection, so stop here and let the following scanner fail on it.
		break
	}
	sc.i = i
	if i < n && s[i] == '/' && i + 1 < n && s[i + 1] == '*' {
		return false
	}
	return true
}

// Consumes one `'...'` Part 21 string at `sc.i`, honouring the doubled-quote escape.
fast_scan_string :: #force_inline proc(sc: ^Fast_Scan) -> bool {
	s := sc.s
	n := len(s)
	i := sc.i
	if i >= n || s[i] != '\'' {
		return false
	}
	i += 1
	for i < n {
		if s[i] != '\'' {
			i += 1
			continue
		}
		// `''` inside a string is an escaped quote, not the terminator.
		if i + 1 < n && s[i + 1] == '\'' {
			i += 2
			continue
		}
		i += 1
		sc.i = i
		return true
	}
	return false // unterminated: let `p21.parse_args` report it
}

// Consumes one decimal `u32` magnitude. Zero and overflow are rejected here exactly as
// `p21.parse_u32` rejects them for a `#ref`.
fast_scan_u32 :: #force_inline proc(sc: ^Fast_Scan) -> (v: u32, ok: bool) {
	s := sc.s
	n := len(s)
	i := sc.i
	start := i
	acc: u64 = 0
	for i < n {
		c := s[i]
		if c < '0' || c > '9' {
			break
		}
		acc = acc * 10 + u64(c - '0')
		if acc > 0xFFFF_FFFF {
			return 0, false
		}
		i += 1
	}
	if i == start || acc == 0 {
		return 0, false
	}
	sc.i = i
	return u32(acc), true
}

// Consumes a `,` argument separator plus the whitespace around it.
fast_scan_comma :: #force_inline proc(sc: ^Fast_Scan) -> bool {
	if !fast_scan_ws(sc) {
		return false
	}
	if sc.i >= len(sc.s) || sc.s[sc.i] != ',' {
		return false
	}
	sc.i += 1
	return fast_scan_ws(sc)
}

// Consumes a `#ref` argument.
fast_scan_ref :: #force_inline proc(sc: ^Fast_Scan) -> (id: u32, ok: bool) {
	s := sc.s
	i := sc.i
	if i >= len(s) || s[i] != '#' {
		return 0, false
	}
	sc.i = i + 1
	return fast_scan_u32(sc)
}

// Consumes a `.T.` / `.F.` enumeration only. `step_boolean` returns `valid = false` for
// every other spelling (`.TRUE.`, a non-enum, ...), so rejecting them here matches it.
fast_scan_boolean :: #force_inline proc(sc: ^Fast_Scan) -> (v: bool, ok: bool) {
	s := sc.s
	i := sc.i
	if i + 3 > len(s) || s[i] != '.' || s[i + 2] != '.' {
		return false, false
	}
	mid := s[i + 1]
	if mid != 'T' && mid != 'F' {
		return false, false
	}
	sc.i = i + 3
	return mid == 'T', true
}

// Rolls `out` back to `n` elements after a rejected scan, so the allocating fallback sees
// exactly the buffer it would have built on its own.
fast_scan_rollback :: proc(out: ^[dynamic]u32, n: int) {
	for len(out) > n {
		pop(out)
	}
}

// `VERTEX_POINT(name, point)` -> `'name',#123`. Replaces
// `p21.parse_args` + `parsed_args_destroy` on every VERTEX_POINT (two per edge).
fast_parse_vertex_point :: proc(args_raw: string) -> (pt_id: u32, ok: bool) {
	sc := Fast_Scan{s = args_raw}
	if !fast_scan_ws(&sc) || !fast_scan_string(&sc) || !fast_scan_comma(&sc) {
		return 0, false
	}
	id, ok_ref := fast_scan_ref(&sc)
	if !ok_ref {
		return 0, false
	}
	if !fast_scan_ws(&sc) || sc.i != len(args_raw) {
		return 0, false
	}
	return id, true
}

// `ORIENTED_EDGE(name, edge_start, edge_end, edge_element, orientation)` ->
// `'name',*,*,#123,.T.`. Replaces `p21.parse_args` + `parsed_args_destroy` on every
// ORIENTED_EDGE of every boundary loop.
fast_parse_oriented_edge :: proc(args_raw: string) -> (edge_id: u32, orient: bool, ok: bool) {
	sc := Fast_Scan{s = args_raw}
	if !fast_scan_ws(&sc) || !fast_scan_string(&sc) || !fast_scan_comma(&sc) {
		return 0, false, false
	}
	// A boundary ORIENTED_EDGE always carries the `*` derived value for both partial
	// vertex slots; anything else keeps the allocating path.
	for _ in 0 ..< 2 {
		if sc.i >= len(sc.s) || sc.s[sc.i] != '*' {
			return 0, false, false
		}
		sc.i += 1
		if !fast_scan_comma(&sc) {
			return 0, false, false
		}
	}
	id, ok_ref := fast_scan_ref(&sc)
	if !ok_ref || !fast_scan_comma(&sc) {
		return 0, false, false
	}
	o, ok_b := fast_scan_boolean(&sc)
	if !ok_b {
		return 0, false, false
	}
	if !fast_scan_ws(&sc) || sc.i != len(args_raw) {
		return 0, false, false
	}
	return id, o, true
}

// `EDGE_CURVE(name, edge_start, edge_end, edge_geometry, same_sense)` ->
// `'name',#v1,#v2,#crv,.T.`. Replaces `p21.parse_args` + `parsed_args_destroy` on every
// EDGE_CURVE of every boundary loop.
fast_parse_edge_curve :: proc(args_raw: string) -> (
	v_start: u32,
	v_end: u32,
	crv_id: u32,
	same_sense: bool,
	ok: bool,
) {
	sc := Fast_Scan{s = args_raw}
	if !fast_scan_ws(&sc) || !fast_scan_string(&sc) || !fast_scan_comma(&sc) {
		return 0, 0, 0, false, false
	}
	id1, ok1 := fast_scan_ref(&sc)
	if !ok1 || !fast_scan_comma(&sc) {
		return 0, 0, 0, false, false
	}
	id2, ok2 := fast_scan_ref(&sc)
	if !ok2 || !fast_scan_comma(&sc) {
		return 0, 0, 0, false, false
	}
	cid, ok3 := fast_scan_ref(&sc)
	if !ok3 || !fast_scan_comma(&sc) {
		return 0, 0, 0, false, false
	}
	ss, ok_b := fast_scan_boolean(&sc)
	if !ok_b {
		return 0, 0, 0, false, false
	}
	if !fast_scan_ws(&sc) || sc.i != len(args_raw) {
		return 0, 0, 0, false, false
	}
	return id1, id2, cid, ss, true
}

// `EDGE_LOOP(name, (edge_list))` -> `'name',(#e1,#e2,...)`. Collects the ORIENTED_EDGE
// refs into the caller's temp-allocated slice, replacing `p21.parse_args` +
// `parsed_args_destroy` on every loop. A rejected scan rolls the slice back to its entry
// length so the allocating fallback cannot see a partial list.
//
// The ref ids are staged in a 16-slot stack buffer and flushed in bulk, so a 4-edge loop
// touches the shared dynamic array once instead of paying a capacity check and length store
// per ref. A rejected scan simply drops the staged ids: `out` is rolled back to `start`.
fast_parse_ref_list :: proc(args_raw: string, out: ^[dynamic]u32) -> bool {
	if out == nil {
		return false
	}
	start := len(out)
	s := args_raw
	n := len(s)
	sc := Fast_Scan{s = args_raw}
	if !fast_scan_ws(&sc) || !fast_scan_string(&sc) || !fast_scan_comma(&sc) {
		return false
	}
	if sc.i >= n || s[sc.i] != '(' {
		return false
	}
	sc.i += 1
	if !fast_scan_ws(&sc) {
		return false // a comment inside the list: the allocating path owns it
	}
	// 64 staged ids cover virtually every real EDGE_LOOP (the fast path is per-ref-free
	// until the buffer fills), so the shared dynamic array is appended in bulk.
	buf: [64]u32
	nbuf := 0
	for {
		if sc.i >= n {
			fast_scan_rollback(out, start)
			return false // unterminated list
		}
		if s[sc.i] == ')' {
			sc.i += 1
			break // empty list `()` is legal and yields no refs
		}
		id, ok_ref := fast_scan_ref(&sc)
		// Non-ref members (a name string, `$`, nested list) and absurdly long ref runs
		// keep the allocating path, which also owns the ARGS value cap.
		if !ok_ref || len(out) + nbuf >= FACE_LOOP_MAX_EDGES {
			fast_scan_rollback(out, start)
			return false
		}
		buf[nbuf] = id
		nbuf += 1
		if nbuf == len(buf) {
			append(out, ..buf[:])
			nbuf = 0
		}
		if !fast_scan_ws(&sc) || sc.i >= n {
			fast_scan_rollback(out, start)
			return false
		}
		b := s[sc.i]
		if b == ',' {
			sc.i += 1
			if !fast_scan_ws(&sc) {
				fast_scan_rollback(out, start)
				return false
			}
			continue
		}
		if b == ')' {
			sc.i += 1
			break
		}
		fast_scan_rollback(out, start)
		return false
	}
	if !fast_scan_ws(&sc) || sc.i != n {
		fast_scan_rollback(out, start)
		return false
	}
	if nbuf > 0 {
		append(out, ..buf[:nbuf])
	}
	return true
}

resolve_vertex_point :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> ([3]f64, bool) {
	if f == nil || !is_finite_scale(scale_mm) {
		return {}, false
	}
	ent, ok := p21.file_find_entity(f, id)
	if !ok || ent.type_name != "VERTEX_POINT" {
		return {}, false
	}
	// `'name',#point` is the whole VERTEX_POINT record: scan it in place and only pay for
	// `p21.parse_args` when the shape is anything else (comment, extra args, ...).
	pt_id: u32
	if fast_id, ok_fast := fast_parse_vertex_point(ent.args_raw); ok_fast {
		pt_id = fast_id
	} else {
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&pa)
		args := step_values_bounded(&pa, pa.top)
		if len(args) < 2 || args[1].kind != .Ref {
			return {}, false
		}
		pt_id = args[1].ref_id
	}
	pt, is_2d, ok_p := resolve_cartesian_point_any(f, pt_id, scale_mm)
	if !ok_p || is_2d || !is_finite_pt(pt) {
		return {}, false
	}
	return pt, true
}

// Adjacent ORIENTED_EDGEs in a closed loop always share a VERTEX_POINT
// (`edge[i].v_end == edge[i+1].v_start`, and `edge[last].v_end == edge[0].v_start`), and a
// face's vertices are touched at least twice by its own edges. Re-resolving a shared
// vertex costs a `file_find_entity` plus two `parse_args` arena allocations
// (VERTEX_POINT + CARTESIAN_POINT), so a `FACE_LOOP_VERT_CACHE`-slot id -> point cache
// removes that duplicate work from every edge in the walk. Four round-robin slots cover a
// triangle/quad face completely, so a corner shared by its two incident edges (and by the
// neighbouring loop of the same face) is resolved once. Vertex ids are global, so the
// cache stays valid across the loops of one face (and one loop may revisit a vertex).
Vertex_Pt_Cache :: struct {
	ids:  [FACE_LOOP_VERT_CACHE]u32,
	pts:  [FACE_LOOP_VERT_CACHE][3]f64,
	have: [FACE_LOOP_VERT_CACHE]bool,
	next: int,
}

// `resolve_vertex_point` with the loop-local cache in front of it. Cached points
// already passed `is_finite_pt` inside `resolve_vertex_point`, so a hit is exactly as
// trustworthy as a fresh resolve.
resolve_vertex_point_cached :: proc(
	f: ^p21.File,
	id: u32,
	scale_mm: f64,
	cache: ^Vertex_Pt_Cache,
) -> ([3]f64, bool) {
	if cache != nil {
		for i in 0 ..< FACE_LOOP_VERT_CACHE {
			if cache.have[i] && cache.ids[i] == id {
				return cache.pts[i], true
			}
		}
	}
	pt, ok := resolve_vertex_point(f, id, scale_mm)
	if ok && cache != nil {
		slot := cache.next
		cache.ids[slot] = id
		cache.pts[slot] = pt
		cache.have[slot] = true
		cache.next = (slot + 1) % FACE_LOOP_VERT_CACHE
	}
	return pt, ok
}

dist3_sq :: proc(a, b: [3]f64) -> f64 {
	dx := a[0] - b[0]
	dy := a[1] - b[1]
	dz := a[2] - b[2]
	return dx * dx + dy * dy + dz * dz
}

// Rejects NaN/Inf coordinates so a bad curve evaluation never poisons a loop polyline.
is_finite_pt :: proc(p: [3]f64) -> bool {
	for c in p {
		if math.is_nan(c) || math.is_inf(c, 0) {
			return false
		}
	}
	return true
}

// Single append path for loop samples: enforces the per-loop point cap and drops
// non-finite samples at the source, so no later pass has to filter the buffer.
append_loop_point :: proc(out: ^[dynamic][3]f64, p: [3]f64) {
	if out == nil || len(out) >= FACE_LOOP_MAX_POINTS { return }
	if !is_finite_pt(p) { return }
	append(out, p)
}

reverse_loop_points :: proc(p: [][3]f64) {
	i := 0
	j := len(p) - 1
	for i < j {
		p[i], p[j] = p[j], p[i]
		i += 1
		j -= 1
	}
}

// Stable partition so FACE_OUTER_BOUND loops come first while file order is preserved
// inside each group: the published loop order then never depends on hash-map or
// entity-index iteration order.
order_loops_outer_first :: proc(loops: ^[dynamic]Face_Loop_3D) {
	n := len(loops)
	out_i := 0
	for i in 0 ..< n {
		// Every slot is already outer-first: nothing left to rotate.
		if out_i == n { return }
		if !loops[i].is_outer { continue }
		if out_i != i {
			moved := loops[i]
			for k := i; k > out_i; k -= 1 {
				loops[k] = loops[k - 1]
			}
			loops[out_i] = moved
		}
		out_i += 1
	}
}

// Peels SURFACE_CURVE / SEAM_CURVE / INTERSECTION_CURVE wrappers down to the 3D basis
// curve. The peel is depth-capped so a self-referencing wrapper cycle terminates.
unwrap_curve_ent :: proc(f: ^p21.File, id: u32) -> (^p21.Entity, bool) {
	if f == nil { return nil, false }
	cur_id := id
	for _ in 0 ..< CURVE_UNWRAP_DEPTH {
		ent, ok := p21.file_find_entity(f, cur_id)
		if !ok { return nil, false }
		if ent.is_complex {
			return ent, true
		}
		// A PCURVE lives in a surface's 2D parameter space and can never yield 3D edge
		// points; bail out instead of sampling garbage.
		if ent.type_name == "PCURVE" {
			return nil, false
		}
		// Filter by type name before any `parse_args` work: most entities in a STEP file
		// are not curve wrappers, so the parse is skipped entirely.
		is_wrapper := ent.type_name == "SURFACE_CURVE" ||
			ent.type_name == "SEAM_CURVE" ||
			ent.type_name == "INTERSECTION_CURVE"
		if !is_wrapper {
			return ent, true
		}
		// `args` aliases the parsed buffer, so copy the next id out before releasing it
		// (never `defer` inside a loop: the deferred pointer would outlive this scope).
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		args := step_values_bounded(&pa, pa.top)
		has_next := len(args) >= 2 && args[1].kind == .Ref
		next_id: u32
		if has_next { next_id = args[1].ref_id }
		p21.parsed_args_destroy(&pa)
		// A wrapper with a missing basis curve, or one pointing at itself, terminates here
		// instead of spinning until the depth cap.
		if !has_next || next_id == cur_id {
			return ent, true
		}
		cur_id = next_id
	}
	return nil, false
}

// Samples a STEP EDGE_CURVE into interior+endpoint points ordered from p_start -> p_end.
// Appends points excluding the final endpoint (so loops concatenate seamlessly without dupes).
append_edge_curve_samples :: proc(
	f: ^p21.File,
	curve_id: u32,
	p_start, p_end: [3]f64,
	same_sense: bool,
	edge_orient: bool,
	scale_mm: f64,
	curve_segs: int,
	out: ^[dynamic][3]f64,
	scratch: type_of(context.allocator),
) {
	if f == nil || out == nil || !is_finite_scale(scale_mm) { return }
	if !is_finite_pt(p_start) || !is_finite_pt(p_end) { return }
	ent, ok := unwrap_curve_ent(f, curve_id)
	if !ok {
		append_loop_point(out, p_start)
		return
	}
	// LINE fast path: a line carries no interior samples, so the B-spline probe and the
	// `extract_analytic_curve` frame construction (and its `parse_args` arena alloc) are
	// pure waste. Lines are the large majority of STEP edges, so this is the hottest
	// early-out in the walk. `extract_analytic_curve` already falls back to exactly this
	// single point for `.Line`, so the emitted geometry is bit-identical.
	if !ent.is_complex && ent.type_name == "LINE" {
		append_loop_point(out, p_start)
		return
	}
	segs := clamp(curve_segs, 4, FACE_LOOP_MAX_SEGS)

	// `unwrap_curve_ent` already peels SURFACE_CURVE/SEAM_CURVE/INTERSECTION_CURVE wrappers and
	// rejects PCURVE, so every entity sampled below is a 3D basis curve. Keep the pcurve exclusion
	// explicit here so the intent stays self-documenting (a PCURVE is 2D surface param space only).
	is_pcurve := ent.type_name == "PCURVE"
	if is_pcurve {
		append_loop_point(out, p_start)
		return
	}

	// Check B-spline curve first (can be complex).
	is_bs := (!ent.is_complex && ent.type_name == "B_SPLINE_CURVE_WITH_KNOTS")
	if ent.is_complex {
		base := int(ent.parts.offset)
		count := int(ent.parts.count)
		if base < 0 || count <= 0 || base >= len(f.complex_parts) {
			append_loop_point(out, p_start)
			return
		}
		if count > len(f.complex_parts) - base { count = len(f.complex_parts) - base }
		for i in base ..< base + count {
			if f.complex_parts[i].type_name == "B_SPLINE_CURVE_WITH_KNOTS" {
				is_bs = true
				break
			}
		}
	}
	if is_bs {
		// The knot vector and control points are needed for this one edge only, and the
		// walk visits up to ~1.35 million edges, so they come from the caller's per-loop
		// scratch arena (released wholesale once the loop is filled) instead of piling up
		// dead curves on the persisting temp arena.
		crv, _, ok_c := extract_bspline_curve(f, ent, scale_mm, scratch)
		// knots must hold knots[degree] and knots[len(ctrl)]; a malformed record (or a
		// truncated one) would index out of bounds otherwise.
		if ok_c && crv.degree >= 0 && len(crv.ctrl) > crv.degree && len(crv.knots) > len(crv.ctrl) {
			u0 := crv.knots[crv.degree]
			u1 := crv.knots[len(crv.ctrl)]
			if u1 > u0 {
				// Trimmed-endpoint parameters come from a bounded closest-point solve, never a
				// coarse parameter scan: on a 26.7 mm curve with domain [0,1] a 0.83 mm trimmed
				// sub-arc is shorter than one 1/32 span, so a scan misses the vertices by up to
				// half a span and can even step backward past p_start, producing self-crossing
				// bowtie loops that break `poly.triangulate`.
				// Endpoint agreement tolerance: a real Euclidean distance in millimetres,
				// chord-scaled at 5% and clamped to [1e-3, 1.0] mm. A fixed 1.0 mm bound is
				// far too loose for sub-millimetre edges, and a squared bound of
				// 0.25 * chord_sq would accept a parameter window that misses the vertex by
				// half the edge length. Degenerate/closed chords (p_start == p_end) keep a
				// tight 1e-2 mm match budget. Computed before the solves below because the
				// clamped-endpoint fast path needs it to decide what still has to be solved.
				chord_sq := dist3_sq(p_start, p_end)
				is_closed_edge := chord_sq <= 1e-12
				tol := 1e-2
				if !is_closed_edge {
					tol = clamp(math.sqrt(chord_sq) * 0.05, 1e-3, 1.0)
				}
				best_s_u := u0
				best_e_u := u1
				best_s_d := math.F64_MAX
				best_e_d := math.F64_MAX
				have_s := false
				have_e := false
				have_trim := false

				// Clamped-endpoint fast path. When a domain end carries full knot
				// multiplicity, curve_eval(that end) *is* the end control point, so a plain
				// control-point match proves the edge vertex sits exactly on that end at
				// zero distance -- no curve_eval is needed to confirm it. A 32-sample x
				// 16-iteration closest-point solve is by far the dominant cost of face-loop
				// extraction, so every endpoint this settles is skipped outright.
				last_ctrl := len(crv.ctrl) - 1
				clamped_start := crv.knots[0] == crv.knots[crv.degree]
				clamped_end := crv.knots[len(crv.ctrl)] == crv.knots[len(crv.knots) - 1]
				if is_closed_edge {
					// p_start == p_end, so a single endpoint match settles both parameters;
					// the closed branch below sweeps the whole domain and only reads best_s_d.
					if clamped_start && dist3_sq(crv.ctrl[0], p_start) <= 1e-4 {
						best_s_d = 0
						best_e_d = 0
						have_s = true
						have_e = true
					}
				} else {
					// A vertex exactly at an end control point is ambiguous only when both ends
					// coincide with it, so each end is settled independently.
					match_s0 := clamped_start && dist3_sq(crv.ctrl[0], p_start) <= 1e-10
					match_s1 := clamped_end && dist3_sq(crv.ctrl[last_ctrl], p_start) <= 1e-10
					if match_s0 && !match_s1 {
						best_s_u, best_s_d = u0, 0
						have_s = true
					} else if match_s1 && !match_s0 {
						best_s_u, best_s_d = u1, 0
						have_s = true
					}
					match_e0 := clamped_start && dist3_sq(crv.ctrl[0], p_end) <= 1e-10
					match_e1 := clamped_end && dist3_sq(crv.ctrl[last_ctrl], p_end) <= 1e-10
					// A forward window [u0, u1] needs the tail of the curve at `p_start`
					// matched against `p_end`; the reversed window is the mirror case.
					if have_s && !have_e {
						if best_s_u == u0 && match_e1 && !match_e0 {
							best_e_u, best_e_d = u1, 0
							have_e = true
						} else if best_s_u == u1 && match_e0 && !match_e1 {
							best_e_u, best_e_d = u0, 0
							have_e = true
						}
					}
				}
				have_trim = have_s && have_e

				if !have_trim {
					if !have_s {
						res_s, err_s := nurbs.curve_closest_point(&crv, p_start, 32, 16, 1e-6)
						// A start miss wider than `tol` can never take the windowed branch
						// below, so it must not authorise the end scan either.
						if err_s == .None && is_finite_pt(res_s.point) && res_s.dist < tol {
							best_s_u, best_s_d = res_s.u, res_s.dist
							have_s = true
						}
					}
					// Only scan `p_end` once the start has actually landed on the curve.
					if have_s {
						res_e, err_e := nurbs.curve_closest_point(&crv, p_end, 32, 16, 1e-6)
						if err_e == .None && is_finite_pt(res_e.point) {
							best_e_u, best_e_d = res_e.u, res_e.dist
							have_e = true
						}
					}
					have_trim = have_s && have_e
				}
				if !have_trim {
					// Ill-conditioned/non-finite curves fall back to the coarse scan; it tracks
					// squared distances here so the values become Euclidean (mm) below and every
					// later comparison is a real distance.
					probe_n :: 32
					sq_s := math.F64_MAX
					sq_e := math.F64_MAX
					for k := 0; k <= probe_n; k += 1 {
						u := u0 + (u1 - u0) * f64(k) / f64(probe_n)
						pt, ep := nurbs.curve_eval(&crv, u)
						if ep != .None { continue }
						ds := dist3_sq(pt, p_start)
						de := dist3_sq(pt, p_end)
						if ds < sq_s { sq_s = ds; best_s_u = u }
						if de < sq_e { sq_e = de; best_e_u = u }
					}
					best_s_d = math.sqrt(sq_s)
					best_e_d = math.sqrt(sq_e)
				}
				// Both parameters are exact vertex projections, so [best_s_u, best_e_u] is walked
				// p_start -> p_end with no backward step. The EDGE_CURVE sense (same_sense /
				// edge_orient, incl. `ec_sense=F`) is applied by the caller reversing the emitted
				// polyline, never by reordering samples in here.
				if is_closed_edge {
					if best_s_d < 1e-2 {
						// Closed edge (p_start == p_end): best_s_u and best_e_u collapse onto the
						// same parameter, so a windowed sweep would emit a single point. Sample the
						// whole round instead.
						//
						// The seam of a full-round closed edge need not sit at `u0` (OCCT and most
						// kernels put it wherever the original curve started), so sweeping from `u0`
						// while the vertices live elsewhere on the curve would jump from p_start to
						// the u0 end of the domain and back -- a self-crossing bowtie chord that
						// breaks `poly.triangulate`. Start at the projected parameter and wrap past
						// `u1` back to `u0`, keeping the parametrisation monotone around the round.
						span := u1 - u0
						u_start := u0
						if best_s_u > u0 + 1e-9 && best_s_u < u1 - 1e-9 {
							u_start = best_s_u
						}
						n := max(segs, 12)
						append_loop_point(out, p_start)
						for k := 1; k < n; k += 1 {
							u := u_start + span * f64(k) / f64(n)
							if u > u1 {
								u -= span
							}
							pt, ep := nurbs.curve_eval(&crv, u)
							if ep == .None {
								append_loop_point(out, pt)
							}
						}
						return
					}
				} else if best_s_d < tol && best_e_d < tol && math.abs(best_e_u - best_s_u) > 1e-9 {
					// Only emit interior samples when both curve endpoints actually agree with
					// the edge vertices (within `tol`), otherwise the caller's straight
					// p_start -> p_end fallback stays in charge.
					n := max(segs, 6)
					append_loop_point(out, p_start)
					for k := 1; k < n; k += 1 {
						u := best_s_u + (best_e_u - best_s_u) * (f64(k) / f64(n))
						pt, ep := nurbs.curve_eval(&crv, u)
						if ep == .None {
							append_loop_point(out, pt)
						}
					}
					return
				}
			}
		}
		append_loop_point(out, p_start)
		return
	}

	ac, ok_a := extract_analytic_curve(f, ent, scale_mm)
	if !ok_a || ac.is_2d || ac.kind == .Line {
		append_loop_point(out, p_start)
		return
	}

	// Circle or Ellipse in 3D frame.
	r1 := ac.r1
	r2 := ac.r1 if ac.kind == .Circle else ac.r2
	if !(r1 > 1e-12 && r2 > 1e-12) || !is_finite_pt(ac.frame.origin) {
		append_loop_point(out, p_start)
		return
	}
	if !is_finite_pt(ac.frame.x_dir) || !is_finite_pt(ac.frame.y_dir) {
		append_loop_point(out, p_start)
		return
	}
	d0 := [3]f64{p_start[0] - ac.frame.origin[0], p_start[1] - ac.frame.origin[1], p_start[2] - ac.frame.origin[2]}
	d1 := [3]f64{p_end[0] - ac.frame.origin[0], p_end[1] - ac.frame.origin[1], p_end[2] - ac.frame.origin[2]}
	a0 := math.atan2(vec3_dot(d0, ac.frame.y_dir) / r2, vec3_dot(d0, ac.frame.x_dir) / r1)
	a1 := math.atan2(vec3_dot(d1, ac.frame.y_dir) / r2, vec3_dot(d1, ac.frame.x_dir) / r1)

	// True travel direction matches edge_orient XOR !same_sense.
	ccw := (same_sense == edge_orient)
	close_tol := max(1e-4, max(r1, r2) * 1e-6)
	is_closed := dist3_sq(p_start, p_end) < close_tol * close_tol
	delta: f64
	if is_closed {
		delta = (2.0 * math.PI) if ccw else (-2.0 * math.PI)
	} else {
		// a0/a1 both live in (-pi, pi], so delta is in (-2pi, 2pi) and these normalisation
		// sweeps converge in at most two steps; they are bounded so a NaN can never spin.
		delta = a1 - a0
		if ccw {
			for _ in 0 ..< 4 {
				if delta > 1e-12 { break }
				delta += 2.0 * math.PI
			}
			for _ in 0 ..< 4 {
				if delta <= 2.0 * math.PI + 1e-12 { break }
				delta -= 2.0 * math.PI
			}
		} else {
			for _ in 0 ..< 4 {
				if delta < -1e-12 { break }
				delta -= 2.0 * math.PI
			}
			for _ in 0 ..< 4 {
				if delta >= -2.0 * math.PI - 1e-12 { break }
				delta += 2.0 * math.PI
			}
		}
	}
	// Degenerate frame (zero-length axis, non-finite radius) yields a non-finite sweep;
	// emitting a single point keeps the loop falls back to the straight chord instead of
	// converting NaN to an int below.
	if math.is_nan(delta) || math.is_inf(delta, 0) {
		append_loop_point(out, p_start)
		return
	}
	n := max(4, int(math.ceil(math.abs(delta) / (2.0 * math.PI) * f64(segs * 2))))
	// Cap at the per-edge sample budget: a hard 64 silently flattened large circles, and
	// `segs` is already clamped to [4, FACE_LOOP_MAX_SEGS] by the caller of this path.
	if n > FACE_LOOP_MAX_SEGS { n = FACE_LOOP_MAX_SEGS }
	append_loop_point(out, p_start)
	for k := 1; k < n; k += 1 {
		ang := a0 + delta * f64(k) / f64(n)
		cx := r1 * math.cos(ang)
		cy := r2 * math.sin(ang)
		pt := [3]f64{
			ac.frame.origin[0] + cx * ac.frame.x_dir[0] + cy * ac.frame.y_dir[0],
			ac.frame.origin[1] + cx * ac.frame.x_dir[1] + cy * ac.frame.y_dir[1],
			ac.frame.origin[2] + cx * ac.frame.x_dir[2] + cy * ac.frame.y_dir[2],
		}
		append_loop_point(out, pt)
	}
}

// Resolves one ORIENTED_EDGE into samples appended to `out`.
// ORIENTED_EDGE(name, edge_start, edge_end, edge_element, orientation[, same_sense]):
// `orientation = .F.` reverses which EDGE_CURVE vertex the walk starts from.
// Returns false when the edge is malformed or its vertices cannot be resolved.
append_oriented_edge :: proc(
	f: ^p21.File,
	oe: ^p21.Entity,
	scale_mm: f64,
	curve_segs: int,
	out: ^[dynamic][3]f64,
	vcache: ^Vertex_Pt_Cache,
	scratch: type_of(context.allocator),
	last_end: ^[3]f64,
) -> bool {
	if f == nil || oe == nil || out == nil {
		return false
	}
	// `'name',*,*,#edge,.T.` is the whole ORIENTED_EDGE shape, so a 1.35-million-edge sweep
	// never allocates a `p21.Parsed_Args` buffer here.
	edge_id: u32
	edge_orient := false
	if fast_edge, fast_orient, ok_fast := fast_parse_oriented_edge(oe.args_raw); ok_fast {
		edge_id = fast_edge
		edge_orient = fast_orient
	} else {
		opa := p21.parse_args(oe.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&opa)
		oargs := step_values_bounded(&opa, opa.top)
		if len(oargs) < 5 || oargs[3].kind != .Ref {
			return false
		}
		orient, ok_eo := step_boolean(oargs[4])
		if !ok_eo { return false }
		edge_id = oargs[3].ref_id
		edge_orient = orient
	}

	ec, ok_ec := p21.file_find_entity(f, edge_id)
	if !ok_ec || ec.type_name != "EDGE_CURVE" { return false }
	// `'name',#v1,#v2,#crv,.T.` (EDGE_CURVE), scanned the same way.
	// EDGE_CURVE(name, edge_start, edge_end, edge_geometry, same_sense)
	v_start_id: u32
	v_end_id: u32
	curve_id: u32
	same_sense := false
	if fast_v0, fast_v1, fast_crv, fast_ss, ok_fast := fast_parse_edge_curve(ec.args_raw); ok_fast {
		v_start_id = fast_v0
		v_end_id = fast_v1
		curve_id = fast_crv
		same_sense = fast_ss
	} else {
		epa := p21.parse_args(ec.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&epa)
		eargs := step_values_bounded(&epa, epa.top)
		if len(eargs) < 5 || eargs[1].kind != .Ref || eargs[2].kind != .Ref || eargs[3].kind != .Ref {
			return false
		}
		ss, ok_ss := step_boolean(eargs[4])
		if !ok_ss { return false }
		v_start_id = eargs[1].ref_id
		v_end_id = eargs[2].ref_id
		curve_id = eargs[3].ref_id
		same_sense = ss
	}

	v0, ok_v0 := resolve_vertex_point_cached(f, v_start_id, scale_mm, vcache)
	v1, ok_v1 := resolve_vertex_point_cached(f, v_end_id, scale_mm, vcache)
	if !ok_v0 || !ok_v1 { return false }
	// Degenerate/degenerate-numeric vertices (NaN/Inf from a malformed or zero-scale
	// CARTESIAN_POINT) would poison every point appended for this edge: skip just the edge.
	if !is_finite_pt(v0) || !is_finite_pt(v1) { return false }

	p_start := v0 if edge_orient else v1
	p_end := v1 if edge_orient else v0
	before := len(out)
	append_edge_curve_samples(f, curve_id, p_start, p_end, same_sense, edge_orient, scale_mm, curve_segs, out, scratch)
	if len(out) <= before { return false }
	if last_end != nil { last_end^ = p_end }
	return true
}

// Appends the samples of one EDGE_LOOP's ORIENTED_EDGEs to `out` (temp-allocated by the
// caller). Kept as its own procedure so the ORIENTED_EDGE ref ids are copied into a
// loop-local slice and the parsed arg buffer that backs them lives exactly as long as the
// walk (a `defer`), never leaving a dangling slice behind.
fill_edge_loop :: proc(
	f: ^p21.File,
	loop_ent: ^p21.Entity,
	scale_mm: f64,
	curve_segs: int,
	out: ^[dynamic][3]f64,
	vcache: ^Vertex_Pt_Cache,
) {
	if f == nil || loop_ent == nil || out == nil { return }
	// Hoisted before any parsing: a non-finite/zero scale makes every edge in this loop
	// fail in `resolve_vertex_point` anyway, so the loop arg parse and the whole
	// ORIENTED_EDGE walk would be pure wasted work.
	if !is_finite_scale(scale_mm) { return }
	base := len(out)
	// Per-loop scratch arena: `extract_bspline_curve` materialises a knot vector and a
	// control-point array per B-spline edge, and those curves die as soon as the edge's
	// samples are emitted. Releasing them wholesale here keeps a sweep from accumulating
	// millions of dead control points on the persisting temp arena. A line-only loop never
	// allocates from it, so this stays free for the common case.
	scratch_arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&scratch_arena)
	defer mem.dynamic_arena_destroy(&scratch_arena)
	scratch := mem.dynamic_arena_allocator(&scratch_arena)
	// Fast path: `'name',(#e1,#e2,...)` scanned straight into a caller-owned temp slice,
	// so the ~296k EDGE_LOOPs of a sweep never materialise a `p21.Parsed_Args` buffer.
	// Any comment or unexpected token falls back to `p21.parse_args` below, which then
	// fills the very same slice.
	edge_ids := make([dynamic]u32, 0, 16, context.temp_allocator)
	defer delete(edge_ids)
	if !fast_parse_ref_list(loop_ent.args_raw, &edge_ids) {
		lpa := p21.parse_args(loop_ent.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&lpa)
		largs := step_values_bounded(&lpa, lpa.top)
		if len(largs) < 2 || largs[1].kind != .List { return }
		for lref in step_values_bounded(&lpa, largs[1].list) {
			if lref.kind != .Ref { continue }
			// Same cap the fast path enforces, so a hostile ref list cannot grow the slice
			// past the traversal budget on this route either.
			if len(edge_ids) >= FACE_LOOP_MAX_EDGES { break }
			append(&edge_ids, lref.ref_id)
		}
	}
	// Every edge emits at least one sample, so the walk would otherwise regrow (and copy)
	// the arena-backed point buffer along a log2 chain of doublings. One reservation keeps
	// the append path allocation-free for the whole loop.
	if n := len(edge_ids); n > 0 && cap(out) < n {
		reserve(out, min(n, FACE_LOOP_MAX_POINTS))
	}
	n_edges := 0
	failed_edges := 0
	last_end := [3]f64{}
	have_last := false
	for oeref_id in edge_ids {
		if n_edges >= FACE_LOOP_MAX_EDGES { break }
		oe, ok_oe := p21.file_find_entity(f, oeref_id)
		if !ok_oe || oe.type_name != "ORIENTED_EDGE" {
			failed_edges += 1
			continue
		}
		if append_oriented_edge(f, oe, scale_mm, curve_segs, out, vcache, scratch, &last_end) {
			n_edges += 1
			have_last = true
		} else {
			failed_edges += 1
		}
	}
	// A dropped ORIENTED_EDGE leaves a hole in the loop, and publishing the surviving
	// points would silently bridge that hole with a chord the model does not contain (an
	// open wire published as a closed loop, which then triangulates as garbage). Reject the
	// loop instead -- but only when it really stays open: the tolerance is a generous
	// vertex-drift allowance in millimetres, so valid files whose redundant closing edge
	// was dropped for a tiny gap still publish.
	if failed_edges > 0 {
		if !have_last || len(out) - base < 3 {
			clear(out)
			return
		}
		if dist3_sq(out[base], last_end) > LOOP_CLOSE_TOL_MM * LOOP_CLOSE_TOL_MM {
			clear(out)
			return
		}
	}
}

// Extracts ordered 3D boundary loops for an ADVANCED_FACE. Returns ok=false if the face has no valid edge loops.
extract_face_loops_3d :: proc(
	f: ^p21.File,
	ent: ^p21.Entity,
	scale_mm := 1.0,
	curve_segs := 12,
	allocator := context.allocator,
) -> (rf: Resolved_Face_Loops, ok: bool) {
	if f == nil || ent == nil || !is_finite_scale(scale_mm) {
		return {}, false
	}
	// Bounds come back on the caller's allocator so they can be released with the exact
	// allocator that produced them (never the ambient temp arena).
	fi, ok_fi := extract_face_topology(f, ent, allocator)
	if !ok_fi || len(fi.bounds) == 0 {
		return {}, false
	}
	defer face_info_destroy(&fi)

	loops_dyn := make([dynamic]Face_Loop_3D, 0, len(fi.bounds), allocator)
	defer {
		if !ok {
			for l in loops_dyn {
				delete(l.pts, allocator)
			}
			delete(loops_dyn)
		}
	}

	has_vloop := false
	vloop_pt := [3]f64{}
	// One vertex cache per face: a face's edges share vertices between consecutive
	// ORIENTED_EDGEs of the same loop and often across its other loops too (inner/outer
	// boundary pairs), so this removes the duplicate `file_find_entity` + two `parse_args`
	// arena allocations per repeated VERTEX_POINT.
	vcache: Vertex_Pt_Cache
	for b in fi.bounds {
		if len(loops_dyn) >= FACE_LOOP_MAX_BOUNDS { break }
		loop_ent, ok_l := p21.file_find_entity(f, b.loop_id)
		if !ok_l { continue }
		if loop_ent.type_name == "VERTEX_LOOP" {
			lpa := p21.parse_args(loop_ent.args_raw, context.temp_allocator)
			largs := step_values_bounded(&lpa, lpa.top)
			has_vloop_ref := len(largs) >= 2 && largs[1].kind == .Ref
			vertex_id: u32
			if has_vloop_ref { vertex_id = largs[1].ref_id }
			p21.parsed_args_destroy(&lpa)
			if has_vloop_ref {
				if vpt, ok_v := resolve_vertex_point_cached(f, vertex_id, scale_mm, &vcache); ok_v {
					has_vloop = true
					vloop_pt = vpt
				}
			}
			continue
		}
		if loop_ent.type_name != "EDGE_LOOP" {
			continue
		}
		// The parsed arg buffer backs the ORIENTED_EDGE ref list, so it must outlive the
		// whole walk: `fill_edge_loop` owns that scope with a procedure-level `defer`.
		pts := make([dynamic][3]f64, 0, 32, context.temp_allocator)
		fill_edge_loop(f, loop_ent, scale_mm, curve_segs, &pts, &vcache)
		// Every appended sample already passed `is_finite_pt`, so the temp buffer holds
		// exactly the publishable points; clone it at exact size into the caller's allocator.
		if len(pts) < 3 {
			continue
		}
		out_pts := make([][3]f64, len(pts), allocator)
		copy(out_pts, pts[:])
		// FACE_BOUND / FACE_OUTER_BOUND `orientation` states whether the stored loop runs
		// with or against the face normal; `.F.` loops are reversed so every published
		// polyline winds consistently with its face.
		if !b.orientation {
			reverse_loop_points(out_pts)
		}
		append(&loops_dyn, Face_Loop_3D{is_outer = b.is_outer, pts = out_pts})
	}

	if len(loops_dyn) == 0 {
		return {}, false
	}
	order_loops_outer_first(&loops_dyn)
	rf = Resolved_Face_Loops{
		face_id         = fi.face_id,
		surface_id      = fi.surface_id,
		same_sense      = fi.same_sense,
		has_vertex_loop = has_vloop,
		vertex_loop_pt  = vloop_pt,
		loops           = loops_dyn[:],
		allocator       = allocator,
	}
	ok = true
	return
}
