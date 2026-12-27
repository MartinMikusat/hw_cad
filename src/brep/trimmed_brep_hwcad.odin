package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"

// Role: Serialize a prismatic Z-aligned TBRep_Solid (box, plate with through-holes,
//       or rounded plate with through-holes) into clean, editable parametric `.hwcad`
//       text that round-trips through hwcad_text.parse -> brep.evaluate_document.
// Wiring: Completes the conversion triangle STL <-> .hwcad <-> TBRep_Solid <-> AP242 STEP.
//         Caller owns the returned text string (free with delete(text, allocator)).

tbrep_to_hwcad_text :: proc(
	s: ^TBRep_Solid,
	emit_params := true,
	allocator := context.allocator,
) -> (text: string, ok: bool) {
	if s == nil || len(s.faces) == 0 {
		return "", false
	}
	lo, hi, bok := tbrep_analytic_bounds(s)
	if !bok {
		return "", false
	}
	ext := [3]f64{hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]}
	for i in 0 ..< 3 {
		if !(tbrep_finite(ext[i]) && ext[i] > 0 && ext[i] <= PRIMITIVE_MAX_DIM_MM) {
			return "", false
		}
		if !prim_coord_ok(lo[i]) || !prim_coord_ok(hi[i]) {
			return "", false
		}
	}

	// Keep scratch allocations inside a scoped arena instead of leaking into caller temp_allocator.
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena)
	defer mem.dynamic_arena_destroy(&arena)
	scratch := mem.dynamic_arena_allocator(&arena)

	// Collect full-turn inward Z-aligned cylindrical bores and reject unsupported
	// face types instead of silently flattening them into a sharp AABB box.
	Hole_Entry :: struct {
		cx, cy, r: f64,
		ri:        int,
	}
	holes := make([dynamic]Hole_Entry, 0, 8, scratch)
	radii := make([dynamic]f64, 0, 8, scratch)
	radii_keys := make([dynamic]i64, 0, 8, scratch)
	for &f in s.faces {
		if f.surf_kind != .Analytic {
			return "", false
		}
		if f.analytic.kind == .Plane {
			continue
		}
		if f.analytic.kind != .Cylinder || f.same_sense {
			return "", false
		}
		ax := f.analytic.frame.z_dir
		if math.abs(ax[0]) > 1e-6 || math.abs(ax[1]) > 1e-6 || math.abs(ax[2]) < 1.0 - 1e-6 {
			continue
		}
		u_span := f.u_max - f.u_min
		if u_span < 1.99 * math.PI {
			continue
		}
		r := f.analytic.radius
		cx := f.analytic.frame.origin[0]
		cy := f.analytic.frame.origin[1]
		if !(tbrep_finite(r) && r > 0 && r <= PRIMITIVE_MAX_DIM_MM) {
			return "", false
		}
		if !prim_coord_ok(cx) || !prim_coord_ok(cy) {
			return "", false
		}
		// Deduplicate coaxial bores at the same (cx, cy, r).
		dup := false
		for existing in holes {
			if math.abs(existing.cx - cx) <= 1e-6 && math.abs(existing.cy - cy) <= 1e-6 && math.abs(existing.r - r) <= RV_RADIUS_QUANT_MM {
				dup = true
				break
			}
		}
		if dup {
			continue
		}
		key := i64(math.round(r / RV_RADIUS_QUANT_MM))
		ri := -1
		for rk, idx in radii_keys {
			if rk == key {
				ri = idx
				break
			}
		}
		if ri < 0 {
			ri = len(radii)
			append(&radii, r)
			append(&radii_keys, key)
		}
		append(&holes, Hole_Entry{
			cx = cx,
			cy = cy,
			r  = r,
			ri = ri,
		})
	}

	margin := max(RV_CUT_MARGIN_ABS_MM, RV_CUT_MARGIN_REL * ext[2])
	cut_h := ext[2] + 2.0 * margin
	cut_z0 := lo[2] - margin
	if len(holes) > 0 && (!(tbrep_finite(cut_h) && cut_h > 0 && cut_h <= PRIMITIVE_MAX_DIM_MM) || !prim_coord_ok(cut_z0) || !prim_coord_ok(cut_z0 + cut_h)) {
		return "", false
	}

	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	doc_name := s.name if len(s.name) > 0 else "tbrep_part"
	sb := strings.builder_make_len_cap(0, max(512, 256 + len(holes)*192), alloc)
	strings.write_string(&sb, "# exported from TBRep_Solid\n")
	strings.write_string(&sb, "doc ")
	rv_write_quoted(&sb, doc_name)
	strings.write_byte(&sb, '\n')
	strings.write_string(&sb, "tolerance linear=0.0001 angular=1e-06 chordal=0.05 scale=1000000\n")

	if emit_params {
		rv_write_param(&sb, "stock_w", ext[0])
		rv_write_param(&sb, "stock_d", ext[1])
		rv_write_param(&sb, "stock_h", ext[2])
		for rv, idx in radii {
			fmt.sbprintf(&sb, "param \"hole_r_%d\" float %g unit=\"mm\"\n", idx + 1, rv)
		}
	}

	strings.write_string(&sb, "feature \"stock\" box p=")
	if emit_params {
		strings.write_string(&sb, "$stock_w,$stock_d,$stock_h,")
	} else {
		fmt.sbprintf(&sb, "%g,%g,%g,", ext[0], ext[1], ext[2])
	}
	fmt.sbprintf(&sb, "%g,%g,%g sketch=0\n", lo[0], lo[1], lo[2])

	for h, i in holes {
		fmt.sbprintf(&sb, "feature \"hole_%d\" cylinder p=", i + 1)
		if emit_params {
			fmt.sbprintf(&sb, "$hole_r_%d,", h.ri + 1)
		} else {
			fmt.sbprintf(&sb, "%g,", h.r)
		}
		fmt.sbprintf(&sb, "%g,%g,%g,%g,0 sketch=0\n", cut_h, h.cx, h.cy, cut_z0)
		if i == 0 {
			fmt.sbprintf(&sb, "feature \"cut_%d\" boolean_subtract deps=\"stock\",\"hole_%d\"\n", i + 1, i + 1)
		} else {
			fmt.sbprintf(&sb, "feature \"cut_%d\" boolean_subtract deps=\"cut_%d\",\"hole_%d\"\n", i + 1, i, i + 1)
		}
	}

	final_feat := "stock"
	if len(holes) > 0 {
		final_feat = fmt.tprintf("cut_%d", len(holes))
	}
	strings.write_string(&sb, "node ")
	rv_write_quoted(&sb, doc_name)
	strings.write_string(&sb, " parent=0 feature=")
	rv_write_quoted(&sb, final_feat)
	strings.write_string(&sb, " mat=0\n")

	return strings.to_string(sb), true
}
