package step_brep

import "core:math"
import p21 "hwcad:step_p21"

// Role: Analytic STEP surface/curve extraction and exact evaluation (plane, cylinder, cone, sphere, torus).
// Wiring: Uses src/step_p21 entity lookup; complements extract.odin NURBS extraction for full B-rep ingestion.

Axis2_Placement_3D :: struct {
	origin: [3]f64,
	z_dir:  [3]f64, // Axis direction (unit)
	x_dir:  [3]f64, // Reference direction (unit, orthogonalized)
	y_dir:  [3]f64, // z_dir x x_dir (unit)
}

Analytic_Surface_Kind :: enum u8 {
	Plane,
	Cylinder,
	Cone,
	Sphere,
	Torus,
}

Analytic_Surface :: struct {
	kind:         Analytic_Surface_Kind,
	frame:        Axis2_Placement_3D,
	radius:       f64, // Cylinder, Cone (base), Sphere, Torus (major)
	radius_minor: f64, // Torus (minor)
	semi_angle:   f64, // Cone half-angle (radians)
}

Analytic_Curve_Kind :: enum u8 {
	Line,
	Circle,
	Ellipse,
}

Analytic_Curve :: struct {
	kind:   Analytic_Curve_Kind,
	frame:  Axis2_Placement_3D, // Line uses origin + z_dir as direction
	r1:     f64,                // Circle radius / Ellipse semi_axis_1
	r2:     f64,                // Ellipse semi_axis_2
	is_2d:  bool,               // True for 2D UV pcurve entities (DEFINITIONAL_REPRESENTATION)
}

vec3_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

vec3_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return {
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

vec3_norm :: proc(v: [3]f64) -> ([3]f64, bool) {
	l := math.sqrt(vec3_dot(v, v))
	if l < 1e-18 {
		return {0, 0, 1}, false
	}
	return {v[0] / l, v[1] / l, v[2] / l}, true
}

is_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v)
}

is_finite3 :: proc(v: [3]f64) -> bool {
	return is_finite(v[0]) && is_finite(v[1]) && is_finite(v[2])
}

// Numeric payload of a parsed argument: `.Real` and `.Int` only. Every other kind
// (`$`, `*`, `#ref`, `'string'`, `.T.`, `KEYWORD(...)`, `(...)`) reports `false` so a
// list slot never silently degrades into a 0.0 coordinate.
@(private = "file")
value_f64 :: proc(v: ^p21.Value) -> (f64, bool) {
	#partial switch v.kind {
	case .Real:
		return v.real_val, true
	case .Int:
		return f64(v.int_val), true
	}
	return 0, false
}

// Read argument `i` as a strictly-positive, finite length in millimetres.
// Rejects non-numeric kinds (`$`, `*`, `#ref`, lists, strings) and non-finite or
// non-positive magnitudes, so no NaN/Inf leaks into downstream geometry math.
read_len :: proc(pa: ^p21.Parsed_Args, i: u32, scale: f64) -> (f64, bool) {
	// Bound the read to the top-level argument span: nested list elements share the
	// same `values` array, so `len(pa.values)` would let a list element be read as
	// an argument.
	if i < pa.top.offset || i >= pa.top.offset + pa.top.count { return 0, false }
	v := &pa.values[i]
	raw: f64
	#partial switch v.kind {
	case .Real:
		raw = v.real_val
	case .Int:
		raw = f64(v.int_val)
	case:
		return 0, false
	}
	if !(raw > 0) || !is_finite(raw) { return 0, false }
	out := raw * scale
	if !is_finite(out) { return 0, false }
	return out, true
}

// ---------------------------------------------------------------------------
// Zero-allocation argument fast paths.
//
// A live `sample` profile of `step_tess_sweep` showed the analytic resolvers below
// spending nearly all of their time inside `p21.parse_args`, materializing a
// `Value` array (plus temp-allocator churn) just to read two or three floats or one
// or two `#ref` ids per entity. These helpers byte-scan `Entity.args_raw` directly:
// no allocation, no value buffer, no arena traffic. Every input whose syntax they do
// not reproduce exactly (a `/* */` comment, a typed value, a nested list, a long
// mantissa, an out-of-range exponent, a trailing token, an unexpected argument
// count) makes them report `false`, so the caller falls back onto the original
// `p21.parse_args` path and keeps bit-identical results and error behavior.
// ---------------------------------------------------------------------------

// Exact powers of ten for the inline decimal parser. Stored as a package-level var
// (not a constant) so `fast_parse_f64` can index it directly at runtime without copying
// 184 bytes onto the stack on every `exp10 != 0` token.
@(private = "file")
pow10_rodata := [23]f64{
	1e0,
	1e1,
	1e2,
	1e3,
	1e4,
	1e5,
	1e6,
	1e7,
	1e8,
	1e9,
	1e10,
	1e11,
	1e12,
	1e13,
	1e14,
	1e15,
	1e16,
	1e17,
	1e18,
	1e19,
	1e20,
	1e21,
	1e22,
}

// Skips Part 21 whitespace. `false` means "syntax we do not fast-path" (a `/* ... */`
// comment, which `parse_args` skips for us), so the caller must fall back.
//
// Force-inlined into every scanner below: the overwhelmingly common case is *no*
// whitespace at all (compact `'name',(1.,2.)` args), and `' '` is `0x20` while `\t`,
// `\r` and `\n` are all `< 0x20`, so one unsigned `b > ' '` compare settles it and
// returns — the whitespace test only runs for the rare byte that is `<= ' '`.
@(private = "file")
fast_skip_ws :: #force_inline proc(s: []byte, p: ^int) -> bool {
	n := len(s)
	for p^ < n {
		b := s[p^]
		if b > ' ' {
			// Not whitespace. A `/*` here is syntax we do not fast-path.
			if b == '/' && p^ + 1 < n && s[p^ + 1] == '*' {
				return false
			}
			return true
		}
		if b == ' ' || b == '\t' || b == '\r' || b == '\n' {
			p^ += 1
			continue
		}
		return true // other control byte: neither whitespace nor a comment, stop here
	}
	return true
}

// Skips a `'...'` Part 21 string, honoring doubled `''` escapes. `false` on an
// unterminated name or an embedded comment.
//
// Force-inlined and streamlined for the two shapes that dominate STEP `args`:
// the empty name `''` (one compare for the doubled quote) and a plain ASCII name
// without any doubling — the inner loop does a single byte compare per character.
@(private = "file")
fast_skip_quoted_name :: #force_inline proc(s: []byte, p: ^int) -> bool {
	n := len(s)
	i := p^
	if i >= n || s[i] != '\'' {
		return false
	}
	i += 1
	for i < n {
		b := s[i]
		if b != '\'' {
			if b == '/' && i + 1 < n && s[i + 1] == '*' {
				return false // comment inside the name: leave it to `parse_args`
			}
			i += 1
			continue
		}
		if i + 1 < n && s[i + 1] == '\'' {
			i += 2 // doubled `''` escape
			continue
		}
		p^ = i + 1
		return true
	}
	return false
}

// Parses `#123` (`has_ref = true`) or `$` (`is_null = true`). `ok = false` means the
// token is neither (or the reference is empty/zero/overflowing), i.e. fall back.
@(private = "file")
fast_parse_ref :: #force_inline proc(s: []byte, p: ^int) -> (id: u32, has_ref: bool, is_null: bool, ok: bool) {
	n := len(s)
	if p^ >= n {
		return 0, false, false, false
	}
	if s[p^] == '$' {
		p^ += 1
		return 0, false, true, true
	}
	if s[p^] != '#' {
		return 0, false, false, false
	}
	p^ += 1
	start := p^
	val: u64
	overflow := false
	for p^ < n && s[p^] >= '0' && s[p^] <= '9' {
		if !overflow {
			val = val * 10 + u64(s[p^] - '0')
			if val > u64(max(u32)) {
				overflow = true
			}
		}
		p^ += 1
	}
	// `parse_args` rejects an empty, zero, or overflowing reference id outright.
	if p^ == start || overflow || val == 0 {
		return 0, false, false, false
	}
	return u32(val), true, false, true
}

// Inline exact decimal+optional-exponent parser for
// `[-+]?[0-9]+(\.[0-9]*)?([eE][-+]?[0-9]+)?` tokens.
//
// It only accepts inputs whose double arithmetic result provably equals the value
// `strconv.parse_f64` (used by `parse_args`) produces: with mantissa <= 2^53 and
// |decimal exponent| <= 22 the power of ten is exactly representable, so a single
// multiply/divide is correctly rounded (Clinger). Long mantissas, |exp| > 22, i64
// overflow and trailing garbage report `ok = false` so the caller falls back.
//
// `is_int` mirrors the `parse_args` value kind: a token without '.' and without a
// usable exponent becomes `.Int` (`real_val = f64(int_val)`), otherwise `.Real`.
@(private = "file")
fast_parse_f64 :: proc(s: []byte, p: ^int) -> (value: f64, is_int: bool, ok: bool) {
	n := len(s)
	i := p^
	if i >= n {
		return 0, false, false
	}
	neg := false
	if s[i] == '+' || s[i] == '-' {
		neg = s[i] == '-'
		i += 1
	}
	dig_start := i
	mant: u64
	ndigits := 0
	exact := true
	for i < n && s[i] >= '0' && s[i] <= '9' {
		if ndigits < 19 {
			mant = mant * 10 + u64(s[i] - '0')
			ndigits += 1
		} else {
			exact = false
		}
		i += 1
	}
	if i == dig_start {
		return 0, false, false
	}
	is_int = true
	exp10 := 0
	if i < n && s[i] == '.' {
		is_int = false
		i += 1
		for i < n && s[i] >= '0' && s[i] <= '9' {
			if ndigits < 19 {
				mant = mant * 10 + u64(s[i] - '0')
				ndigits += 1
				exp10 -= 1
			} else {
				exact = false
			}
			i += 1
		}
	}
	if i < n && (s[i] == 'e' || s[i] == 'E') {
		j := i + 1
		exp_neg := false
		if j < n && (s[j] == '+' || s[j] == '-') {
			exp_neg = s[j] == '-'
			j += 1
		}
		if j < n && s[j] >= '0' && s[j] <= '9' {
			e := 0
			for j < n && s[j] >= '0' && s[j] <= '9' {
				if e <= 100000 {
					e = e * 10 + int(s[j] - '0')
				} else {
					exact = false
				}
				j += 1
			}
			if exp_neg {
				e = -e
			}
			exp10 += e
			is_int = false
			i = j
		}
	}
	p^ = i
	if !exact {
		return 0, false, false
	}
	if is_int {
		// `parse_args` parses the integer first and only falls back to a real parse
		// when it overflows i64; let it do that instead of guessing here.
		if mant > u64(max(i64)) {
			return 0, false, false
		}
		iv := i64(mant)
		if neg {
			iv = -iv
		}
		return f64(iv), true, true
	}
	// Fast path: no decimal shift (`0.`, `1.`, `-1.`, `12.`, `1e0`) — the mantissa is
	// already the exact value, so skip the power-of-ten table copy and the multiply.
	if exp10 == 0 {
		if mant > (u64(1) << 53) {
			return 0, false, false
		}
		m := f64(mant)
		if neg {
			m = -m
		}
		return m, false, true
	}
	if mant > (u64(1) << 53) || exp10 > 22 || exp10 < -22 {
		return 0, false, false
	}
	m := f64(mant)
	v := m * pow10_rodata[exp10] if exp10 >= 0 else m / pow10_rodata[-exp10]
	if neg {
		v = -v
	}
	return v, false, true
}

// `'name',(x,y[,z])` — the exact shape `parse_args` decodes for DIRECTION and
// CARTESIAN_POINT args. `count` is the coordinate count (2 or 3); extra elements,
// non-numeric elements and trailing tokens all fall back.
@(private = "file")
fast_named_coords :: proc(s: []byte) -> (coords: [3]f64, count: int, ok: bool) {
	p := 0
	if !fast_skip_ws(s, &p) || !fast_skip_quoted_name(s, &p) {
		return {}, 0, false
	}
	if !fast_skip_ws(s, &p) || p >= len(s) || s[p] != ',' {
		return {}, 0, false
	}
	p += 1
	if !fast_skip_ws(s, &p) || p >= len(s) || s[p] != '(' {
		return {}, 0, false
	}
	p += 1
	for {
		if count > 0 {
			if !fast_skip_ws(s, &p) {
				return {}, 0, false
			}
			if p >= len(s) || s[p] != ',' {
				break
			}
			p += 1
		}
		if !fast_skip_ws(s, &p) {
			return {}, 0, false
		}
		v, _, ok_n := fast_parse_f64(s, &p)
		if !ok_n {
			return {}, 0, false // `$`, `#ref`, string or odd number: let `parse_args` decide
		}
		coords[count] = v
		count += 1
		if count == 3 {
			break
		}
	}
	if count < 2 {
		return {}, 0, false
	}
	if !fast_skip_ws(s, &p) || p >= len(s) || s[p] != ')' {
		return {}, 0, false
	}
	p += 1
	if !fast_skip_ws(s, &p) || p != len(s) {
		return {}, 0, false
	}
	return coords, count, true
}

// `'name',#ref[,#ref|$[,#ref|$]]` — the exact shape `parse_args` decodes for
// AXIS2_PLACEMENT_2D / AXIS2_PLACEMENT_3D args. `count` counts the reference
// arguments (the leading name is skipped), so `ids[0]` is the origin.
@(private = "file")
fast_named_refs :: proc(s: []byte, ids: ^[3]u32, has_ref: ^[3]bool) -> (count: int, ok: bool) {
	p := 0
	if !fast_skip_ws(s, &p) || !fast_skip_quoted_name(s, &p) {
		return 0, false
	}
	for {
		if !fast_skip_ws(s, &p) {
			return 0, false
		}
		if p >= len(s) || s[p] != ',' {
			break
		}
		p += 1
		if !fast_skip_ws(s, &p) {
			return 0, false
		}
		id, ref, _, ok_r := fast_parse_ref(s, &p)
		if !ok_r {
			return 0, false
		}
		ids[count] = id
		has_ref[count] = ref
		count += 1
		if count == 3 {
			break
		}
	}
	if count == 0 {
		return 0, false
	}
	if !fast_skip_ws(s, &p) || p != len(s) {
		return 0, false
	}
	return count, true
}

// `'name',#placement[,#num[,#num]]` — the argument shape of the five analytic
// surface entities. `count` counts the arguments after the leading name, so a
// cylinder/sphere has `count >= 2` and a cone/torus `count >= 3`.
@(private = "file")
fast_surface_args :: proc(s: []byte, placement: ^u32, has_placement: ^bool, nums: ^[3]f64) -> (count: int, ok: bool) {
	p := 0
	if !fast_skip_ws(s, &p) || !fast_skip_quoted_name(s, &p) {
		return 0, false
	}
	if !fast_skip_ws(s, &p) || p >= len(s) || s[p] != ',' {
		return 0, false
	}
	p += 1
	if !fast_skip_ws(s, &p) {
		return 0, false
	}
	id, ref, _, ok_r := fast_parse_ref(s, &p)
	if !ok_r {
		return 0, false
	}
	placement^ = id
	has_placement^ = ref
	count = 1
	for count < 4 {
		if !fast_skip_ws(s, &p) {
			return 0, false
		}
		if p >= len(s) || s[p] != ',' {
			break
		}
		p += 1
		if !fast_skip_ws(s, &p) {
			return 0, false
		}
		v, _, ok_n := fast_parse_f64(s, &p)
		if !ok_n {
			return 0, false
		}
		nums[count - 1] = v
		count += 1
	}
	if !fast_skip_ws(s, &p) || p != len(s) {
		return 0, false
	}
	return count, true
}

// `read_len` for an already-scanned numeric token: strictly positive, finite, and a
// finite product with `scale` (rejects NaN/Inf leaks exactly like `read_len`).
@(private = "file")
fast_len :: proc(raw, scale: f64) -> (f64, bool) {
	if !(raw > 0) || !is_finite(raw) {
		return 0, false
	}
	out := raw * scale
	if !is_finite(out) {
		return 0, false
	}
	return out, true
}

// Gram-Schmidt projection of `seed` onto the plane orthogonal to `z`, normalized.
ortho_project :: proc(seed, z: [3]f64) -> ([3]f64, bool) {
	d := vec3_dot(seed, z)
	return vec3_norm({seed[0] - d * z[0], seed[1] - d * z[1], seed[2] - d * z[2]})
}

resolve_direction_any :: proc(f: ^p21.File, id: u32) -> (dir: [3]f64, is_2d: bool, ok: bool) {
	ent, found := p21.file_find_entity(f, id)
	if !found || ent.type_name != "DIRECTION" {
		return {}, false, false
	}
	// Zero-allocation fast path: `'name',(x,y[,z])` needs no `parse_args` buffer.
	if coords, count, ok_c := fast_named_coords(transmute([]byte)ent.args_raw); ok_c {
		is_2d = count == 2
		z := coords[2] if !is_2d else 0.0
		n, ok_n := vec3_norm({coords[0], coords[1], z})
		return n, is_2d, ok_n
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	if pa.top.count < 2 { return {}, false, false }
	list := pa.values[pa.top.offset + 1]
	if list.kind != .List || list.list.count < 2 { return {}, false, false }
	is_2d = list.list.count == 2
	cx, ok_x := value_f64(&pa.values[list.list.offset + 0])
	cy, ok_y := value_f64(&pa.values[list.list.offset + 1])
	if !ok_x || !ok_y { return {}, is_2d, false }
	cz: f64
	if !is_2d {
		z_val, ok_z := value_f64(&pa.values[list.list.offset + 2])
		if !ok_z { return {}, is_2d, false }
		cz = z_val
	}
	n, ok_n := vec3_norm({cx, cy, cz})
	return n, is_2d, ok_n
}

resolve_direction :: proc(f: ^p21.File, id: u32) -> ([3]f64, bool) {
	d, _, ok := resolve_direction_any(f, id)
	return d, ok
}

resolve_cartesian_point_any :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> (pt: [3]f64, is_2d: bool, ok: bool) {
	ent, found := p21.file_find_entity(f, id)
	if !found || ent.type_name != "CARTESIAN_POINT" {
		return {}, false, false
	}
	// Zero-allocation fast path: `'name',(x,y[,z])` needs no `parse_args` buffer.
	if coords, count, ok_c := fast_named_coords(transmute([]byte)ent.args_raw); ok_c {
		is_2d = count == 2
		z := coords[2] * scale_mm if !is_2d else 0.0
		pt = {coords[0] * scale_mm, coords[1] * scale_mm, z}
		return pt, is_2d, is_finite3(pt)
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	if pa.top.count < 2 { return {}, false, false }
	list := pa.values[pa.top.offset + 1]
	if list.kind != .List || list.list.count < 2 { return {}, false, false }
	is_2d = list.list.count == 2
	cx, ok_x := value_f64(&pa.values[list.list.offset + 0])
	cy, ok_y := value_f64(&pa.values[list.list.offset + 1])
	if !ok_x || !ok_y { return {}, is_2d, false }
	cz: f64
	if !is_2d {
		z_val, ok_z := value_f64(&pa.values[list.list.offset + 2])
		if !ok_z { return {}, is_2d, false }
		cz = z_val
	}
	pt = {cx * scale_mm, cy * scale_mm, cz * scale_mm}
	return pt, is_2d, is_finite3(pt)
}

resolve_axis2_placement_any :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> (frame: Axis2_Placement_3D, is_2d: bool, ok: bool) {
	ent, found := p21.file_find_entity(f, id)
	if !found { return {}, false, false }
	if ent.type_name == "AXIS2_PLACEMENT_2D" {
		// Zero-allocation fast path: `'name',#origin[,#x|$]`.
		ids: [3]u32
		has_ref: [3]bool
		if count, ok_r := fast_named_refs(transmute([]byte)ent.args_raw, &ids, &has_ref); ok_r {
			if !has_ref[0] { return {}, true, false }
			origin, _, ok_o := resolve_cartesian_point_any(f, ids[0], 1.0)
			if !ok_o { return {}, true, false }
			x := [3]f64{1, 0, 0}
			if count >= 2 && has_ref[1] {
				dx, _, ok_x := resolve_direction_any(f, ids[1])
				if !ok_x { return {}, true, false }
				x = dx
			}
			fr, ok_b := build_ortho_frame_ok(origin, {0, 0, 1}, x, true)
			if !ok_b { return {}, true, false }
			return fr, true, true
		}
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&pa)
		if pa.top.count < 2 || pa.values[pa.top.offset + 1].kind != .Ref { return {}, true, false }
		origin, _, ok_o := resolve_cartesian_point_any(f, pa.values[pa.top.offset + 1].ref_id, 1.0)
		if !ok_o { return {}, true, false }
		x := [3]f64{1, 0, 0}
		if pa.top.count >= 3 && pa.values[pa.top.offset + 2].kind == .Ref {
			dx, _, ok_x := resolve_direction_any(f, pa.values[pa.top.offset + 2].ref_id)
			if !ok_x { return {}, true, false }
			x = dx
		}
		fr, ok_b := build_ortho_frame_ok(origin, {0, 0, 1}, x, true)
		if !ok_b { return {}, true, false }
		return fr, true, true
	}
	if ent.type_name != "AXIS2_PLACEMENT_3D" {
		return {}, false, false
	}
	// `ent` is already resolved: reuse it instead of re-hashing the id inside
	// `resolve_axis2_placement`.
	fr, ok_f := resolve_axis2_placement_entity(f, ent, scale_mm)
	return fr, false, ok_f
}

// Orthonormal frame from `origin`, axis `z_raw` and optional reference `x_opt`.
// Reports `false` instead of silently inventing a frame when the axis is degenerate,
// the origin is non-finite, or no orthogonal reference direction exists — a fabricated
// `{0, 0, 1}` axis would quietly place a surface on the wrong plane.
@(private = "file")
build_ortho_frame_ok :: proc(origin, z_raw: [3]f64, x_opt: [3]f64, has_x: bool) -> (Axis2_Placement_3D, bool) {
	if !is_finite3(origin) || !is_finite3(z_raw) { return {}, false }
	z, ok_z := vec3_norm(z_raw)
	if !ok_z { return {}, false }
	x_seed := x_opt
	if !has_x {
		x_seed = {1, 0, 0} if math.abs(z[0]) < 0.9 else {0, 1, 0}
	}
	if !is_finite3(x_seed) { return {}, false }
	// Gram-Schmidt orthogonalization against z. When x_seed is (anti)parallel to
	// z the projection collapses to ~0, so reseed from a fixed axis chosen to be
	// provably non-parallel to z instead of relying on the near-zero normalize.
	x: [3]f64
	ok_x: bool
	if math.abs(vec3_dot(x_seed, z)) > 1.0 - 1e-9 {
		alt := [3]f64{1, 0, 0} if math.abs(z[0]) < 0.9 else {0, 1, 0}
		x, ok_x = ortho_project(alt, z)
	} else {
		x, ok_x = ortho_project(x_seed, z)
	}
	if !ok_x {
		alt := [3]f64{1, 0, 0} if math.abs(z[0]) < 0.9 else {0, 1, 0}
		x, ok_x = ortho_project(alt, z)
		if !ok_x { return {}, false }
	}
	y := vec3_cross(z, x)
	return Axis2_Placement_3D{origin = origin, z_dir = z, x_dir = x, y_dir = y}, true
}

// Unchecked wrapper kept for existing callers that cannot act on a failure.
build_ortho_frame :: proc(origin, z_raw: [3]f64, x_opt: [3]f64, has_x: bool) -> Axis2_Placement_3D {
	frame, _ := build_ortho_frame_ok(origin, z_raw, x_opt, has_x)
	return frame
}

resolve_axis2_placement :: proc(f: ^p21.File, id: u32, scale_mm: f64) -> (Axis2_Placement_3D, bool) {
	ent, ok := p21.file_find_entity(f, id)
	if !ok { return {}, false }
	return resolve_axis2_placement_entity(f, ent, scale_mm)
}

// `resolve_axis2_placement` for an entity the caller has already resolved, so a
// second `file_find_entity` probe (hash/dense-table load) is skipped.
@(private = "file")
resolve_axis2_placement_entity :: proc(f: ^p21.File, ent: ^p21.Entity, scale_mm: f64) -> (Axis2_Placement_3D, bool) {
	if ent.type_name != "AXIS2_PLACEMENT_3D" {
		return {}, false
	}
	// Zero-allocation fast path: `'name',#origin[,#z|$[,#x|$]]`.
	fast_ids: [3]u32
	fast_has: [3]bool
	if fast_count, fast_ok := fast_named_refs(transmute([]byte)ent.args_raw, &fast_ids, &fast_has); fast_ok {
		// A non-reference origin is rejected exactly like the `parse_args` path.
		if !fast_has[0] { return {}, false }
		origin, _, ok_o := resolve_cartesian_point_any(f, fast_ids[0], scale_mm)
		if !ok_o { return {}, false }
		z := [3]f64{0, 0, 1}
		if fast_count >= 2 && fast_has[1] {
			dz, ok_z := resolve_direction(f, fast_ids[1])
			if !ok_z { return {}, false }
			z = dz
		}
		x := [3]f64{1, 0, 0}
		has_x_dir := false
		if fast_count >= 3 && fast_has[2] {
			dx, ok_x := resolve_direction(f, fast_ids[2])
			if !ok_x { return {}, false }
			x = dx
			has_x_dir = true
		}
		return build_ortho_frame_ok(origin, z, x, has_x_dir)
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	if pa.top.count < 2 || pa.values[pa.top.offset + 1].kind != .Ref {
		return {}, false
	}
	// `resolve_cartesian_point_any` tolerates both 2- and 3-coordinate points.
	origin, _, ok_o := resolve_cartesian_point_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
	if !ok_o { return {}, false }

	z := [3]f64{0, 0, 1}
	if pa.top.count >= 3 {
		zv := &pa.values[pa.top.offset + 2]
		if zv.kind == .Ref {
			dz, ok_z := resolve_direction(f, zv.ref_id)
			if !ok_z { return {}, false }
			z = dz
		} else if zv.kind != .Null {
			return {}, false
		}
	}
	x := [3]f64{1, 0, 0}
	has_x := false
	if pa.top.count >= 4 {
		xv := &pa.values[pa.top.offset + 3]
		if xv.kind == .Ref {
			dx, ok_x := resolve_direction(f, xv.ref_id)
			if !ok_x { return {}, false }
			x = dx
			has_x = true
		} else if xv.kind != .Null {
			return {}, false
		}
	}
	return build_ortho_frame_ok(origin, z, x, has_x)
}

extract_analytic_surface :: proc(f: ^p21.File, ent: ^p21.Entity, scale_mm := 1.0, angle_scale_rad := 1.0) -> (Analytic_Surface, bool) {
	if ent.is_complex { return {}, false }
	// Reject degenerate unit conversions up front: a zero/negative/non-finite
	// scale would silently collapse or poison every extracted parameter.
	if !(scale_mm > 0) || !is_finite(scale_mm) { return {}, false }
	if !(angle_scale_rad > 0) || !is_finite(angle_scale_rad) { return {}, false }
	// Filter entity kind BEFORE parsing arguments (skips ~97% of entities on typical STEP files).
	switch ent.type_name {
	case "PLANE", "CYLINDRICAL_SURFACE", "CONICAL_SURFACE", "SPHERICAL_SURFACE", "TOROIDAL_SURFACE":
	case:
		return {}, false
	}
	// Zero-allocation fast path: only fall back to `parse_args` when the byte scan
	// meets syntax it does not reproduce exactly (comments, typed values, a
	// non-reference placement, extra/odd arguments).
	fast_placement: u32
	fast_has_placement: bool
	fast_nums: [3]f64
	if fast_count, fast_ok := fast_surface_args(
		transmute([]byte)ent.args_raw,
		&fast_placement,
		&fast_has_placement,
		&fast_nums,
	); fast_ok {
		return extract_analytic_surface_fast(
			f,
			ent.type_name,
			fast_placement,
			fast_has_placement,
			fast_count,
			fast_nums,
			scale_mm,
			angle_scale_rad,
		)
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	if pa.top.count < 2 || pa.values[pa.top.offset + 1].kind != .Ref {
		return {}, false
	}
	frame, ok_f := resolve_axis2_placement(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
	if !ok_f { return {}, false }
	// A non-finite placement poisons every surface kind, so reject it before dispatch.
	if !is_finite3(frame.origin) { return {}, false }

	switch ent.type_name {
	case "PLANE":
		return Analytic_Surface{kind = .Plane, frame = frame}, true
	case "CYLINDRICAL_SURFACE":
		r, ok_r := read_len(&pa, pa.top.offset + 2, scale_mm)
		if !ok_r { return {}, false }
		return Analytic_Surface{kind = .Cylinder, frame = frame, radius = r}, true
	case "CONICAL_SURFACE":
		if pa.top.count < 4 { return {}, false }
		// Cone base radius may legitimately be 0 (pure cone), so validate the kind
		// and finiteness here rather than through the strictly-positive read_len.
		rv := &pa.values[pa.top.offset + 2]
		raw_r: f64
		#partial switch rv.kind {
		case .Real: raw_r = rv.real_val
		case .Int:  raw_r = f64(rv.int_val)
		case: return {}, false
		}
		r := raw_r * scale_mm
		ang, ok_a := read_len(&pa, pa.top.offset + 3, angle_scale_rad)
		if !(r >= 0 && is_finite(r)) || !ok_a || !(ang < math.PI * 0.5) {
			return {}, false
		}
		return Analytic_Surface{kind = .Cone, frame = frame, radius = r, semi_angle = ang}, true
	case "SPHERICAL_SURFACE":
		r, ok_r := read_len(&pa, pa.top.offset + 2, scale_mm)
		if !ok_r { return {}, false }
		return Analytic_Surface{kind = .Sphere, frame = frame, radius = r}, true
	case "TOROIDAL_SURFACE":
		rmaj, ok_maj := read_len(&pa, pa.top.offset + 2, scale_mm)
		rmin, ok_min := read_len(&pa, pa.top.offset + 3, scale_mm)
		if !ok_maj || !ok_min { return {}, false }
		// `rmin >= rmaj` (spindle torus) makes `analytic_surface_eval`'s r(v) negative
		// and flips its outward normal, so refuse it instead of emitting bad frames.
		if !(rmin < rmaj) { return {}, false }
		return Analytic_Surface{kind = .Torus, frame = frame, radius = rmaj, radius_minor = rmin}, true
	}
	return {}, false
}

// `extract_analytic_surface` body for arguments already scanned by
// `fast_surface_args`: `count` counts the arguments after the leading name, so
// `nums[0]` is the first numeric argument (radius / major radius / cone radius).
// All validation mirrors the `parse_args` path exactly (kind acceptance, strictly
// positive finite lengths, finite scaled values, cone half-angle bound).
@(private = "file")
extract_analytic_surface_fast :: proc(
	f: ^p21.File,
	type_name: string,
	placement_id: u32,
	has_placement: bool,
	count: int,
	nums: [3]f64,
	scale_mm: f64,
	angle_scale_rad: f64,
) -> (Analytic_Surface, bool) {
	// A non-reference placement is rejected exactly like the `parse_args` path.
	if !has_placement {
		return {}, false
	}
	frame, ok_f := resolve_axis2_placement(f, placement_id, scale_mm)
	if !ok_f { return {}, false }
	// A non-finite placement poisons every surface kind, so reject it before dispatch.
	if !is_finite3(frame.origin) { return {}, false }
	switch type_name {
	case "PLANE":
		return Analytic_Surface{kind = .Plane, frame = frame}, true
	case "CYLINDRICAL_SURFACE":
		if count < 2 { return {}, false }
		r, ok_r := fast_len(nums[0], scale_mm)
		if !ok_r { return {}, false }
		return Analytic_Surface{kind = .Cylinder, frame = frame, radius = r}, true
	case "CONICAL_SURFACE":
		if count < 3 { return {}, false }
		// Cone base radius may legitimately be 0 (pure cone), so validate finiteness
		// here rather than through the strictly-positive `fast_len`.
		r := nums[0] * scale_mm
		ang, ok_a := fast_len(nums[1], angle_scale_rad)
		if !(r >= 0 && is_finite(r)) || !ok_a || !(ang < math.PI * 0.5) {
			return {}, false
		}
		return Analytic_Surface{kind = .Cone, frame = frame, radius = r, semi_angle = ang}, true
	case "SPHERICAL_SURFACE":
		if count < 2 { return {}, false }
		r, ok_r := fast_len(nums[0], scale_mm)
		if !ok_r { return {}, false }
		return Analytic_Surface{kind = .Sphere, frame = frame, radius = r}, true
	case "TOROIDAL_SURFACE":
		if count < 3 { return {}, false }
		rmaj, ok_maj := fast_len(nums[0], scale_mm)
		rmin, ok_min := fast_len(nums[1], scale_mm)
		if !ok_maj || !ok_min { return {}, false }
		// `rmin >= rmaj` (spindle torus) makes `analytic_surface_eval`'s r(v) negative
		// and flips its outward normal, so refuse it instead of emitting bad frames.
		if !(rmin < rmaj) { return {}, false }
		return Analytic_Surface{kind = .Torus, frame = frame, radius = rmaj, radius_minor = rmin}, true
	}
	return {}, false
}

extract_analytic_curve :: proc(f: ^p21.File, ent: ^p21.Entity, scale_mm := 1.0) -> (Analytic_Curve, bool) {
	if ent.is_complex { return {}, false }
	// Reject degenerate unit conversion up front (zero/negative/non-finite scale).
	if !(scale_mm > 0) || !is_finite(scale_mm) { return {}, false }
	// Filter entity kind BEFORE parsing arguments: most entities in a STEP file
	// are not analytic curves, so skip the parse entirely for them.
	switch ent.type_name {
	case "LINE", "CIRCLE", "ELLIPSE":
	case:
		return {}, false
	}
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	switch ent.type_name {
	case "LINE":
		if pa.top.count < 3 || pa.values[pa.top.offset + 1].kind != .Ref || pa.values[pa.top.offset + 2].kind != .Ref {
			return {}, false
		}
		// Resolve the point unscaled first: 2D pcurve coordinates live in
		// parametric (UV) space and must not be converted to millimetres.
		origin, pt_2d, ok_o := resolve_cartesian_point_any(f, pa.values[pa.top.offset + 1].ref_id, 1.0)
		if !ok_o { return {}, false }
		vec_ent, ok_v := p21.file_find_entity(f, pa.values[pa.top.offset + 2].ref_id)
		if !ok_v || vec_ent.type_name != "VECTOR" { return {}, false }
		vpa := p21.parse_args(vec_ent.args_raw, context.temp_allocator)
		defer p21.parsed_args_destroy(&vpa)
		if vpa.top.count < 3 || vpa.values[vpa.top.offset + 1].kind != .Ref { return {}, false }
		dir, dir_2d, ok_d := resolve_direction_any(f, vpa.values[vpa.top.offset + 1].ref_id)
		if !ok_d { return {}, false }
		is_2d := pt_2d && dir_2d
		if !pt_2d {
			origin = {origin[0] * scale_mm, origin[1] * scale_mm, origin[2] * scale_mm}
			if !is_finite3(origin) { return {}, false }
		}
		mag, ok_m := read_len(&vpa, vpa.top.offset + 2, 1.0 if dir_2d else scale_mm)
		if !ok_m { return {}, false }
		frame, ok_b := build_ortho_frame_ok(origin, dir, {}, false)
		if !ok_b { return {}, false }
		return Analytic_Curve{kind = .Line, frame = frame, r1 = mag, is_2d = is_2d}, true
	case "CIRCLE":
		if pa.top.count < 3 || pa.values[pa.top.offset + 1].kind != .Ref { return {}, false }
		frame, is_2d, ok_f := resolve_axis2_placement_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
		if !ok_f { return {}, false }
		r1, ok_r := read_len(&pa, pa.top.offset + 2, 1.0 if is_2d else scale_mm)
		if !ok_r { return {}, false }
		return Analytic_Curve{kind = .Circle, frame = frame, r1 = r1, is_2d = is_2d}, true
	case "ELLIPSE":
		if pa.top.count < 4 || pa.values[pa.top.offset + 1].kind != .Ref { return {}, false }
		frame, is_2d, ok_f := resolve_axis2_placement_any(f, pa.values[pa.top.offset + 1].ref_id, scale_mm)
		if !ok_f { return {}, false }
		s := 1.0 if is_2d else scale_mm
		r1, ok_r1 := read_len(&pa, pa.top.offset + 2, s)
		r2, ok_r2 := read_len(&pa, pa.top.offset + 3, s)
		if !ok_r1 || !ok_r2 { return {}, false }
		return Analytic_Curve{
			kind  = .Ellipse,
			frame = frame,
			r1    = r1,
			r2    = r2,
			is_2d = is_2d,
		}, true
	}
	return {}, false
}

// Exact signed distance from point p to an analytic STEP surface (positive = outside/normal side).
analytic_surface_signed_distance :: proc(s: ^Analytic_Surface, p: [3]f64) -> f64 {
	d := [3]f64{p[0] - s.frame.origin[0], p[1] - s.frame.origin[1], p[2] - s.frame.origin[2]}
	lz := vec3_dot(d, s.frame.z_dir)
	// A plane only needs the axial projection, so return before the two in-plane dot
	// products that every other arm needs.
	if s.kind == .Plane {
		return lz
	}
	lx := vec3_dot(d, s.frame.x_dir)
	ly := vec3_dot(d, s.frame.y_dir)
	// NOTE: `rho` is only needed by the rotationally-symmetric arms, so it is
	// computed inside them instead of unconditionally before the switch.
	#partial switch s.kind {
	case .Cylinder:
		return math.sqrt(lx * lx + ly * ly) - s.radius
	case .Sphere:
		return math.sqrt(lx * lx + ly * ly + lz * lz) - s.radius
	case .Torus:
		rho := math.sqrt(lx * lx + ly * ly)
		q := rho - s.radius
		return math.sqrt(q * q + lz * lz) - s.radius_minor
	case .Cone:
		// NOTE: `v` is generator arc length, not height: r(v) = radius + v*sin(a)
		// and z(v) = v*cos(a) (see `analytic_surface_eval`). This parameterization is
		// deliberately kept in sync with src/brep/step_mesh.odin's cone tessellation.
		// Exact distance to the single positive-radius nappe (r(t) = radius + t*sa >= 0).
		rho := math.sqrt(lx * lx + ly * ly)
		ca := math.cos(s.semi_angle)
		sa := math.sin(s.semi_angle)
		dr := rho - s.radius
		// Projection along generator ray from (s.radius, 0) in the (rho, z) plane.
		s_proj := dr * sa + lz * ca
		if sa > 1e-12 {
			s_apex := -s.radius / sa
			if s_proj < s_apex {
				// Beyond the apex: the nearest point is the apex itself.
				apex_z := -s.radius * ca / sa
				dz := lz - apex_z
				return math.sqrt(rho * rho + dz * dz)
			}
		}
		return dr * ca - lz * sa
	}
	return 0
}

// Exact surface point & outward unit normal at parametric (u, v).
analytic_surface_eval :: proc(s: ^Analytic_Surface, u, v: f64) -> (pos, norm: [3]f64) {
	if s == nil || !is_finite(u) || !is_finite(v) {
		return {}, {}
	}
	f := s.frame
	local_p, local_n: [3]f64
	switch s.kind {
	case .Plane:
		local_p = {u, v, 0}
		local_n = {0, 0, 1}
	case .Cylinder:
		cu := math.cos(u); su := math.sin(u)
		local_p = {s.radius * cu, s.radius * su, v}
		local_n = {cu, su, 0}
	case .Cone:
		cu := math.cos(u); su := math.sin(u)
		ca := math.cos(s.semi_angle); sa := math.sin(s.semi_angle)
		r := s.radius + v * sa
		local_p = {r * cu, r * su, v * ca}
		local_n = {ca * cu, ca * su, -sa}
	case .Sphere:
		cu := math.cos(u); su := math.sin(u)
		cv := math.cos(v); sv := math.sin(v)
		local_n = {cv * cu, cv * su, sv}
		local_p = {s.radius * local_n[0], s.radius * local_n[1], s.radius * local_n[2]}
	case .Torus:
		cu := math.cos(u); su := math.sin(u)
		cv := math.cos(v); sv := math.sin(v)
		r := s.radius + s.radius_minor * cv
		local_p = {r * cu, r * su, s.radius_minor * sv}
		local_n = {cv * cu, cv * su, sv}
	}
	pos = {
		f.origin[0] + local_p[0] * f.x_dir[0] + local_p[1] * f.y_dir[0] + local_p[2] * f.z_dir[0],
		f.origin[1] + local_p[0] * f.x_dir[1] + local_p[1] * f.y_dir[1] + local_p[2] * f.z_dir[1],
		f.origin[2] + local_p[0] * f.x_dir[2] + local_p[1] * f.y_dir[2] + local_p[2] * f.z_dir[2],
	}
	norm = {
		local_n[0] * f.x_dir[0] + local_n[1] * f.y_dir[0] + local_n[2] * f.z_dir[0],
		local_n[0] * f.x_dir[1] + local_n[1] * f.y_dir[1] + local_n[2] * f.z_dir[1],
		local_n[0] * f.x_dir[2] + local_n[1] * f.y_dir[2] + local_n[2] * f.z_dir[2],
	}
	return pos, norm
}
