package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"
import "hwcad:mesh"

// Role: Reverse-engineer a recognized triangle mesh back into clean, editable parametric
//       `.hwcad` text: one padded stock `box` for the mesh bounds plus one oversized
//       through-cut `cylinder` per recognized through `.Cylinder_Hole` (and a blind cylinder
//       spanning the fitted axial range for partial-depth holes), chained with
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

// A recognized bore end within max(abs, rel) of a stock face counts as reaching that face, so a
// fitted span that is short by tessellation noise is still classified as a through hole.
RV_THROUGH_TOL_ABS_MM :: f64(0.5)
RV_THROUGH_TOL_REL :: f64(0.02)

// One hole queued for emission; `radius_pi` indexes `radius_names` (or -1 without params).
// `cut_z0` / `cut_h` are the actual cylinder origin z and height: oversized past both faces for a
// through hole, or the fitted span (overshooting only a face it reaches) for a blind hole.
Rev_Hole :: struct {
	radius:    f64,
	radius_pi: int,
	cx:        f64,
	cy:        f64,
	cut_z0:    f64,
	cut_h:     f64,
}

rv_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Returns the cached mesh bounds, recomputing them from the vertex arrays when the cached values
// are stale (both zero or inverted on a non-empty mesh). Non-finite cached bounds are rejected.
rv_mesh_bounds :: proc(m: ^mesh.Tri_Mesh) -> (lo, hi: [3]f64, ok: bool) {
	lo = [3]f64{f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}
	hi = [3]f64{f64(m.bounds_max[0]), f64(m.bounds_max[1]), f64(m.bounds_max[2])}
	for i in 0 ..< 3 {
		if !rv_finite(lo[i]) || !rv_finite(hi[i]) {
			return lo, hi, false
		}
	}
	stale := lo[0] == 0 && lo[1] == 0 && lo[2] == 0 && hi[0] == 0 && hi[1] == 0 && hi[2] == 0
	for i in 0 ..< 3 {
		if hi[i] < lo[i] {
			stale = true
		}
	}
	if !stale {
		return lo, hi, true
	}
	n := min(len(m.vx), min(len(m.vy), len(m.vz)))
	if n <= 0 {
		return lo, hi, false
	}
	have := false
	for i in 0 ..< n {
		v := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
		if !rv_finite(v[0]) || !rv_finite(v[1]) || !rv_finite(v[2]) {
			continue
		}
		if !have {
			lo = v
			hi = v
			have = true
		} else {
			for k in 0 ..< 3 {
				lo[k] = min(lo[k], v[k])
				hi[k] = max(hi[k], v[k])
			}
		}
	}
	if !have {
		return lo, hi, false
	}
	return lo, hi, true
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
// `allocator`), the number of holes actually cut, and false for a nil/empty/degenerate mesh, an
// unusable bounding box, or dimensions/coordinates outside the analytic primitive envelope
// (`PRIMITIVE_MAX_DIM_MM` / `PRIMITIVE_MAX_COORD_MM`); no text is allocated on failure, so nothing
// leaks.
reverse_features_to_hwcad :: proc(
	m: ^mesh.Tri_Mesh,
	fr: ^Feature_Recognition,
	opts := Reverse_HWCAD_Options{},
	allocator := context.allocator,
) -> (text: string, holes_emitted: int, ok: bool) {
	if m == nil {
		return "", 0, false
	}
	tri_count := m.tri_count
	if tri_count <= 0 {
		tri_count = len(m.idx) / 3
	}
	if tri_count <= 0 {
		return "", 0, false
	}
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}

	lo, hi, bounds_ok := rv_mesh_bounds(m)
	if !bounds_ok {
		return "", 0, false
	}

	mesh_lo := lo
	mesh_hi := hi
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
	mesh_ext_z := mesh_hi[2] - mesh_lo[2]
	ext := [3]f64{hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]}
	for i in 0 ..< 3 {
		if !(rv_finite(ext[i]) && ext[i] > 0 && ext[i] <= PRIMITIVE_MAX_DIM_MM) {
			return "", 0, false
		}
		if !prim_coord_ok(lo[i]) || !prim_coord_ok(hi[i]) {
			return "", 0, false
		}
	}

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

	// Through-cut span: one oversize margin past the stock on both ends.
	margin := max(RV_CUT_MARGIN_ABS_MM, RV_CUT_MARGIN_REL * ext[2])
	through_h := ext[2] + 2.0 * margin
	through_z0 := lo[2] - margin
	// Blind-hole face-reach tolerance compares against the unpadded mesh faces so stock_pad_mm > 0
	// does not turn every through-hole into a closed blind cavity.
	through_tol := max(RV_THROUGH_TOL_ABS_MM, RV_THROUGH_TOL_REL * mesh_ext_z)

	truncated_holes := 0
	skipped_bosses := 0
	skipped_other := 0
	if fr != nil {
		for f, fi in fr.features {
			if f.kind != .Cylinder_Hole {
				if f.kind == .Cylinder_Boss {
					skipped_bosses += 1
				} else {
					skipped_other += 1
				}
				continue
			}
			if len(holes) >= max_holes {
				truncated_holes += 1
				continue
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
			if !rv_finite(f.centroid[0]) || !rv_finite(f.centroid[1]) || !rv_finite(f.centroid[2]) {
				append(&notes, fmt.aprintf(
					"# skipped hole %d: centroid is not finite",
					fi + 1, allocator = scratch))
				continue
			}
			if !rv_finite(f.depth) || f.depth <= 0 {
				append(&notes, fmt.aprintf(
					"# skipped hole %d: fitted axial depth %g mm is not usable",
					fi + 1, f.depth, allocator = scratch))
				continue
			}
			// Classify the fitted axial span against the original (unpadded) mesh faces. Only a
			// hole that reaches both faces becomes a through-cut; a blind/partial-depth hole keeps
			// its own span and overshoots only the face it actually reaches so it still opens cleanly.
			z0 := f.centroid[2] - 0.5 * f.depth
			z1 := f.centroid[2] + 0.5 * f.depth
			reaches_bottom := z0 <= mesh_lo[2] + through_tol
			reaches_top := z1 >= mesh_hi[2] - through_tol
			hole_cut_z0 := through_z0
			hole_cut_h := through_h
			if !(reaches_bottom && reaches_top) {
				z_min := z0
				z_max := z1
				if reaches_bottom {
					z_min = min(z0, lo[2] - margin)
				}
				if reaches_top {
					z_max = max(z1, hi[2] + margin)
				}
				hole_cut_z0 = z_min
				hole_cut_h = z_max - z_min
				if !reaches_bottom && !reaches_top {
					append(&notes, fmt.aprintf(
						"# hole %d is a blind pocket interior to both stock faces (fitted z=%g..%g mm)",
						fi + 1, z0, z1, allocator = scratch))
				}
			}
			pi := rv_radius_param(&radii, &radius_names, f.radius, scratch)
			append(&holes, Rev_Hole {
				radius = f.radius,
				radius_pi = pi,
				cx = f.centroid[0],
				cy = f.centroid[1],
				cut_z0 = hole_cut_z0,
				cut_h = hole_cut_h,
			})
		}
	}
	if skipped_bosses > 0 {
		append(&notes, fmt.aprintf(
			"# skipped %d Cylinder_Boss features (reverse_hwcad emits subtracted holes only)",
			skipped_bosses, allocator = scratch))
	}
	if skipped_other > 0 {
		append(&notes, fmt.aprintf(
			"# skipped %d non-hole recognized features",
			skipped_other, allocator = scratch))
	}
	if truncated_holes > 0 {
		append(&notes, fmt.aprintf(
			"# truncated %d holes beyond max_holes cap (%d)",
			truncated_holes, max_holes, allocator = scratch))
	}

	// Every emitted cylinder dimension/origin must fit the analytic primitive envelope.
	for h in holes {
		if !(rv_finite(h.radius) && h.radius > 0 && h.radius <= PRIMITIVE_MAX_DIM_MM) {
			return "", 0, false
		}
		if !(rv_finite(h.cut_h) && h.cut_h > 0 && h.cut_h <= PRIMITIVE_MAX_DIM_MM) {
			return "", 0, false
		}
		if !prim_coord_ok(h.cut_z0) || !prim_coord_ok(h.cut_z0 + h.cut_h) {
			return "", 0, false
		}
		if !prim_coord_ok(h.cx) || !prim_coord_ok(h.cy) {
			return "", 0, false
		}
		if !prim_coord_ok(h.cx - h.radius) || !prim_coord_ok(h.cx + h.radius) {
			return "", 0, false
		}
		if !prim_coord_ok(h.cy - h.radius) || !prim_coord_ok(h.cy + h.radius) {
			return "", 0, false
		}
	}

	// Detect rounded vertical corners on prismatic plates (e.g. NEMA-17 mounting plates).
	// When padded, the original corner radius is only accurate with zero stock padding.
	cf := Corner_Fillet_Result{}
	if pad == 0 {
		m_norm := m^
		if m_norm.tri_count <= 0 {
			m_norm.tri_count = tri_count
		}
		cf = detect_vertical_corner_radius(&m_norm)
		if !cf.detected || !rv_finite(cf.radius_mm) || !(cf.radius_mm > 0) || !(2.0 * cf.radius_mm < min(ext[0], ext[1])) {
			cf.detected = false
		}
	}

	sb := strings.builder_make_len_cap(0, 256 + 200 * len(holes), alloc)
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
		if cf.detected {
			rv_write_param(&sb, "corner_r", cf.radius_mm)
		}
		for r, i in radii {
			rv_write_param(&sb, radius_names[i], r)
		}
	}

	if cf.detected {
		need_z_shift := math.abs(lo[2]) > 1.0e-6
		stock_name := "stock_raw" if need_z_shift else "stock"
		fmt.sbprintf(&sb, "feature \"%s\" extrude p=", stock_name)
		if opts.emit_params {
			strings.write_string(&sb, "$stock_w,$stock_d,$stock_h,$corner_r,")
		} else {
			rv_write_f64(&sb, ext[0])
			strings.write_byte(&sb, ',')
			rv_write_f64(&sb, ext[1])
			strings.write_byte(&sb, ',')
			rv_write_f64(&sb, ext[2])
			strings.write_byte(&sb, ',')
			rv_write_f64(&sb, cf.radius_mm)
			strings.write_byte(&sb, ',')
		}
		rv_write_f64(&sb, lo[0])
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, lo[1])
		strings.write_string(&sb, " sketch=0\n")
		if need_z_shift {
			strings.write_string(&sb, "feature \"stock\" transform p=0,0,")
			rv_write_f64(&sb, lo[2])
			strings.write_string(&sb, ",0,0,0 sketch=0 deps=\"stock_raw\"\n")
		}
	} else {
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
	}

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
		rv_write_f64(&sb, h.cut_h)
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, h.cx)
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, h.cy)
		strings.write_byte(&sb, ',')
		rv_write_f64(&sb, h.cut_z0)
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
