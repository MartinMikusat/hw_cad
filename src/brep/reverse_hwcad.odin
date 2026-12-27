package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"
import "hwcad:mesh"

// Role: Reverse-engineer a recognized triangle mesh back into clean, editable parametric
//       `.hwcad` text: one padded stock `box` for the mesh bounds plus one oversized
//       through-cut `cylinder` per recognized `.Cylinder_Hole`, chained with
//       `boolean_subtract`, so a dumb STL becomes a readable feature tree again.
// Wiring: Reads mesh.Tri_Mesh bounds + brep/feature_rec.odin Feature_Recognition (from
//         brep/features.odin, brep/pattern_holes.odin or the STL importer). The returned text
//         is owned by `allocator` (free with `delete(text, allocator)`) and round-trips through
//         hwcad_text.parse -> brep.evaluate_document. Only +Z-aligned holes are expressible:
//         `.hwcad` cylinders extrude along +Z with no rotation and `evaluate_document` has no
//         transform feature, so tilted holes are reported as `#` comments instead of invalid
//         syntax. The caller keeps ownership of `m` and `fr`.

Reverse_HWCAD_Options :: struct {
	doc_name:     string, // default "reversed_part"
	stock_pad_mm: f64, // optional padding around the mesh bounding box (default 0)
	emit_params:  bool, // emit top-level `param` declarations for dims and hole radii
	max_holes:    int, // cap emitted subtract holes (default 64)
}

RV_DEFAULT_DOC_NAME :: "reversed_part"

// Zero-valued options must still produce a useful document, so <= 0 means "use the default cap".
RV_DEFAULT_MAX_HOLES :: 64

// |axis.z| below this (~2.6 deg of tilt) is treated as not axis-aligned along +Z. A fitted wall
// normal is only accurate to the tessellation, so an exact 1.0 comparison would reject good holes.
RV_AXIS_ALIGN_DOT :: f64(0.999)

// A fitted axis shorter than this is numerically meaningless (see REC_MIN_RADIUS_MM).
RV_MIN_AXIS_LEN :: f64(1.0e-9)

// Unique-radii bucket width: 0.1 um, so re-tessellated bores with a 1e-7 mm radius drift still
// share one `param` instead of exploding the parameter list.
RV_RADIUS_QUANT_MM :: f64(1.0e-4)

// Through-cut overshoot past the stock faces: max(abs, rel) of the stock height, so the boolean can
// never leave a paper-thin skin (or coincide exactly with a stock face) at either end.
RV_CUT_MARGIN_ABS_MM :: f64(0.5)
RV_CUT_MARGIN_REL :: f64(0.05)

// One hole queued for emission; `radius_pi` indexes `radius_names` (or -1 without params).
Rev_Hole :: struct {
	radius:    f64,
	radius_pi: int,
	cx:        f64,
	cy:        f64,
}

rv_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Emits one double-quoted scalar with the escapes hwcad_text.unquote decodes, so any doc name
// survives the round trip instead of producing an unparsable header.
rv_write_quoted :: proc(b: ^strings.Builder, s: string) {
	strings.write_byte(b, '"')
	for i in 0 ..< len(s) {
		switch s[i] {
		case '"':  strings.write_string(b, "\\\"")
		case '\\': strings.write_string(b, "\\\\")
		case '\n': strings.write_string(b, "\\n")
		case '\t': strings.write_string(b, "\\t")
		case:      strings.write_byte(b, s[i])
		}
	}
	strings.write_byte(b, '"')
}

// `%g` is exactly what hwcad_text.write_f64 uses, so every number written here parses back to the
// same f64 through strconv.parse_f64.
rv_write_f64 :: proc(b: ^strings.Builder, v: f64) {
	fmt.sbprintf(b, "%g", v)
}

rv_write_param :: proc(b: ^strings.Builder, name: string, value: f64) {
	strings.write_string(b, "param ")
	rv_write_quoted(b, name)
	strings.write_string(b, " float ")
	rv_write_f64(b, value)
	strings.write_string(b, " unit=\"mm\"\n")
}

rv_write_deps :: proc(b: ^strings.Builder, a: string, c: string) {
	strings.write_string(b, " deps=")
	rv_write_quoted(b, a)
	strings.write_byte(b, ',')
	rv_write_quoted(b, c)
	strings.write_byte(b, '\n')
}

// Returns the index of the shared `hole_r_<n>` parameter for `r`, appending a new one only when no
// already-emitted radius falls into the same bucket. Scratch arrays live in the caller's arena.
rv_radius_param :: proc(
	radii: ^[dynamic]f64,
	names: ^[dynamic]string,
	r: f64,
	allocator: mem.Allocator,
) -> int {
	key := i64(math.round(r / RV_RADIUS_QUANT_MM))
	for v, i in radii^ {
		if i64(math.round(v / RV_RADIUS_QUANT_MM)) == key {
			return i
		}
	}
	append(radii, r)
	append(names, fmt.aprintf("hole_r_%d", len(radii^), allocator = allocator))
	return len(radii^) - 1
}

// Reverses `m` + its `fr` recognition into `.hwcad` text. Returns the emitted text (owned by
// `allocator`), the number of holes actually cut, and false for a nil/empty/degenerate mesh or an
// unusable bounding box (no text is allocated on failure, so nothing leaks).
reverse_features_to_hwcad :: proc(
	m: ^mesh.Tri_Mesh,
	fr: ^Feature_Recognition,
	opts := Reverse_HWCAD_Options{},
	allocator := context.allocator,
) -> (text: string, holes_emitted: int, ok: bool) {
	if m == nil || m.tri_count <= 0 {
		return "", 0, false
	}

	lo := [3]f64{f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}
	hi := [3]f64{f64(m.bounds_max[0]), f64(m.bounds_max[1]), f64(m.bounds_max[2])}
	for i in 0 ..< 3 {
		if !rv_finite(lo[i]) || !rv_finite(hi[i]) {
			return "", 0, false
		}
	}

	pad := opts.stock_pad_mm
	if !rv_finite(pad) || pad < 0 {
		pad = 0
	}
	for i in 0 ..< 3 {
		lo[i] -= pad
		hi[i] += pad
		if !(hi[i] - lo[i] > 0) {
			return "", 0, false
		}
	}
	ext := [3]f64{hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]}

	doc_name := opts.doc_name
	if len(doc_name) == 0 {
		doc_name = RV_DEFAULT_DOC_NAME
	}
	max_holes := opts.max_holes
	if max_holes <= 0 {
		max_holes = RV_DEFAULT_MAX_HOLES
	}

	// Every transient (hole queue, radius table, note strings) dies with this arena, so a tracking
	// allocator sees only the returned text.
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena)
	defer mem.dynamic_arena_destroy(&arena)
	scratch := mem.dynamic_arena_allocator(&arena)

	holes := make([dynamic]Rev_Hole, 0, 16, scratch)
	notes := make([dynamic]string, 0, 4, scratch)
	radii := make([dynamic]f64, 0, 8, scratch)
	radius_names := make([dynamic]string, 0, 8, scratch)

	if fr != nil {
		for f, fi in fr.features {
			if f.kind != .Cylinder_Hole {
				continue
			}
			if len(holes) >= max_holes {
				break
			}
			if !rv_finite(f.radius) || f.radius <= 0 {
				append(&notes, fmt.aprintf(
					"# skipped hole %d: fitted radius %g mm is not usable",
					fi + 1, f.radius, allocator = scratch))
				continue
			}
			n := f.normal
			nlen := math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2])
			if !rv_finite(nlen) || nlen <= RV_MIN_AXIS_LEN {
				append(&notes, fmt.aprintf(
					"# skipped hole %d: fitted cylinder axis is degenerate",
					fi + 1, allocator = scratch))
				continue
			}
			ax := [3]f64{n[0] / nlen, n[1] / nlen, n[2] / nlen}
			// `.hwcad` cylinders always extrude +Z from `origin`, and evaluate_document has no
			// transform feature, so anything tilted has no legal text form.
			if math.abs(ax[2]) < RV_AXIS_ALIGN_DOT {
				append(&notes, fmt.aprintf(
					"# skipped tilted hole %d: axis=(%g,%g,%g) is not +/-Z and .hwcad cylinders extrude +Z only",
					fi + 1, ax[0], ax[1], ax[2], allocator = scratch))
				continue
			}
			if !rv_finite(f.centroid[0]) || !rv_finite(f.centroid[1]) {
				append(&notes, fmt.aprintf(
					"# skipped hole %d: centroid is not finite",
					fi + 1, allocator = scratch))
				continue
			}
			pi := rv_radius_param(&radii, &radius_names, f.radius, scratch)
			append(&holes, Rev_Hole {
				radius = f.radius,
				radius_pi = pi,
				cx = f.centroid[0],
				cy = f.centroid[1],
			})
		}
	}

	// Through-cut span: one oversize margin past the stock on both ends.
	margin := max(RV_CUT_MARGIN_ABS_MM, RV_CUT_MARGIN_REL * ext[2])
	cut_h := ext[2] + 2.0 * margin
	cut_z0 := lo[2] - margin

	sb := strings.builder_make(allocator)
	// No failure path after this point: the buffer is handed to the caller via to_string as-is.
	strings.write_string(&sb, "# reversed part geometry: stock box + drilled holes\n")
	strings.write_string(&sb, "# generated by brep.reverse_features_to_hwcad\n")

	strings.write_string(&sb, "doc ")
	rv_write_quoted(&sb, doc_name)
	strings.write_byte(&sb, '\n')
	strings.write_string(&sb, "tolerance linear=0.0001 angular=1e-06 chordal=0.05 scale=1000000\n")

	if opts.emit_params {
		rv_write_param(&sb, "stock_w", ext[0])
		rv_write_param(&sb, "stock_d", ext[1])
		rv_write_param(&sb, "stock_h", ext[2])
		for r, i in radii {
			rv_write_param(&sb, radius_names[i], r)
		}
	}

	strings.write_string(&sb, "feature \"stock\" box p=")
	if opts.emit_params {
		strings.write_string(&sb, "$stock_w,$stock_d,$stock_h,")
	} else {
		rv_write_f64(&sb, ext[0])
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, ext[1])
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, ext[2])
		strings.write_byte(&sb, ',')
	}
	rv_write_f64(&sb, lo[0])
	strings.write_byte(&sb, ',')
	rv_write_f64(&sb, lo[1])
	strings.write_byte(&sb, ',')
	rv_write_f64(&sb, lo[2])
	strings.write_string(&sb, " sketch=0\n")

	// Unsupported features come out as comments (never as invalid syntax) before the feature list.
	for note in notes {
		strings.write_string(&sb, note)
		strings.write_byte(&sb, '\n')
	}

	for h, i in holes {
		fmt.sbprintf(&sb, "feature \"hole_%d\" cylinder p=", i + 1)
		if opts.emit_params {
			strings.write_byte(&sb, '$')
			strings.write_string(&sb, radius_names[h.radius_pi])
			strings.write_byte(&sb, ',')
		} else {
			rv_write_f64(&sb, h.radius)
			strings.write_byte(&sb, ',')
		}
		rv_write_f64(&sb, cut_h)
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, h.cx)
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, h.cy)
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, cut_z0)
		strings.write_string(&sb, ",0 sketch=0\n")

		fmt.sbprintf(&sb, "feature \"cut_%d\" boolean_subtract", i + 1)
		prev := "stock"
		if i > 0 {
			prev = fmt.aprintf("cut_%d", i, allocator = scratch)
		}
		hole_label := fmt.aprintf("hole_%d", i + 1, allocator = scratch)
		rv_write_deps(&sb, prev, hole_label)
	}
	holes_emitted = len(holes)

	final_label := "stock"
	if len(holes) > 0 {
		final_label = fmt.aprintf("cut_%d", len(holes), allocator = scratch)
	}
	strings.write_string(&sb, "node ")
	rv_write_quoted(&sb, doc_name)
	strings.write_string(&sb, " parent=0 feature=")
	rv_write_quoted(&sb, final_label)
	strings.write_string(&sb, " mat=0\n")

	return strings.to_string(sb), holes_emitted, true
}
