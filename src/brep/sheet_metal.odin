package brep

import "core:fmt"
import "core:math"
import "core:strings"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"

Sheet_Bend_Spec :: struct {
	thickness_mm, inner_radius_mm, k_factor, bend_angle_deg: f64,
}

Sheet_Bend_Result :: struct {
	bend_allowance_mm, outside_setback_mm, bend_deduction_mm: f64,
}

sheet_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

// tan(angle/2) diverges towards a full fold, so cap the half-angle tangent
// long before it can swamp every flange length. 1e6 corresponds to a bend of
// roughly 179.9999 degrees, far past any real sheet-metal form.
SHEET_MAX_TAN_HALF :: 1.0e6

// Extruded sheet coordinates are stored as f32, so keep every dimension well
// inside the range where f32 still resolves millimetres (10 km of sheet metal).
SHEET_MAX_DIM_MM :: 1.0e7

sheet_bend_calc :: proc(spec: Sheet_Bend_Spec) -> (res: Sheet_Bend_Result, ok: bool) {
	r, t := spec.inner_radius_mm, spec.thickness_mm
	if !sheet_finite(r) || !sheet_finite(t) || r <= 0 || t <= 0 ||
	   !sheet_finite(spec.k_factor) || !(spec.k_factor > 0 && spec.k_factor <= 1) ||
	   !sheet_finite(spec.bend_angle_deg) ||
	   !(spec.bend_angle_deg > 0 && spec.bend_angle_deg < 180) {
		return {}, false
	}
	rad := spec.bend_angle_deg * (math.PI / 180)
	// Hoist the single tangent evaluation and reject a degenerate angular range
	// before it can produce a non-finite outside setback.
	tan_half := math.tan(0.5 * rad)
	if !sheet_finite(tan_half) || math.abs(tan_half) > SHEET_MAX_TAN_HALF {
		return {}, false
	}
	res.bend_allowance_mm = rad * (r + spec.k_factor * t)
	res.outside_setback_mm = (r + t) * tan_half
	res.bend_deduction_mm = 2 * res.outside_setback_mm - res.bend_allowance_mm
	if !sheet_finite(res.bend_allowance_mm) ||
	   !sheet_finite(res.outside_setback_mm) ||
	   !sheet_finite(res.bend_deduction_mm) {
		return {}, false
	}
	return res, true
}

// Measure each outer flange to the virtual sharp intersection of adjacent faces.
sheet_flat_length :: proc(
	flange_lengths_mm: []f64,
	bends: []Sheet_Bend_Spec,
) -> (flat_len_mm: f64, ok: bool) {
	if len(flange_lengths_mm) != len(bends) + 1 {
		return 0, false
	}
	for length in flange_lengths_mm {
		if !sheet_finite(length) || !(length > 0) {
			return 0, false
		}
		flat_len_mm += length
		if !sheet_finite(flat_len_mm) {
			return 0, false
		}
	}
	for spec in bends {
		bend, valid := sheet_bend_calc(spec)
		if !valid {
			return 0, false
		}
		flat_len_mm -= bend.bend_deduction_mm
		if !sheet_finite(flat_len_mm) {
			return 0, false
		}
	}
	if !(flat_len_mm > 0) || !sheet_finite(flat_len_mm) {
		return 0, false
	}
	return flat_len_mm, true
}

make_sheet_l_bracket_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	width_mm, leg_a_mm, leg_b_mm, thickness_mm, inner_radius_mm: f64,
	k_factor := 0.40,
	bend_segs := 16,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, flat_len_mm: f64, flat_width_mm: f64, fid: ir.Feature_Id, err: ir.Eval_Error) {
	return sheet_section_mesh(
		doc, label, width_mm, []f64{leg_a_mm, leg_b_mm},
		{thickness_mm, inner_radius_mm, k_factor, 90}, bend_segs, allocator,
	)
}

// Both legs rise along +Z. The outside base spans X and the extrusion spans Y.
make_sheet_u_channel_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	width_mm, leg_a_mm, base_mm, leg_b_mm, thickness_mm, inner_radius_mm: f64,
	k_factor := 0.40,
	bend_segs := 16,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, flat_len_mm: f64, flat_width_mm: f64, fid: ir.Feature_Id, err: ir.Eval_Error) {
	return sheet_section_mesh(
		doc, label, width_mm, []f64{leg_a_mm, base_mm, leg_b_mm},
		{thickness_mm, inner_radius_mm, k_factor, 90}, bend_segs, allocator,
	)
}

// Walk the right bend CCW from the outside bottom tangent to the inside bottom
// tangent. Mirroring and reversing this walk gives the left side of a channel.
// Returns false (writing nothing) unless the destination is exactly the
// 2*segs+4 point layout this walk fills.
sheet_right_bend :: proc(points: [][2]f64, base, height, r, t: f64, segs: int) -> bool {
	outer := r + t
	if segs < 1 || len(points) != 2 * segs + 4 ||
	   !sheet_finite(base) || !sheet_finite(height) ||
	   !sheet_finite(r) || !sheet_finite(t) || !(outer > 0) {
		return false
	}
	cx := base - outer
	last := len(points) - 1
	step := 0.5 * math.PI / f64(segs)
	for i in 0 ..= segs {
		angle := step * f64(i)
		s, c := math.sin(angle), math.cos(angle)
		points[i] = {cx + outer * s, outer - outer * c}
		points[last - i] = {cx + r * s, outer - r * c}
	}
	points[segs + 1] = {base, height}
	points[segs + 2] = {base - t, height}
	return true
}

sheet_section_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	width: f64,
	flanges: []f64,
	spec: Sheet_Bend_Spec,
	segs: int,
	allocator: type_of(context.allocator),
) -> (m: mesh.Tri_Mesh, flat_len_mm: f64, flat_width_mm: f64, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil || !sheet_finite(width) || width <= 0 || segs < 1 || segs > 65_536 {
		return {}, 0, 0, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "supply a document, finite positive sheet width and 1 to 65536 segments per bend",
		}
	}
	// The profile walker models square bends only; reject any other angle instead
	// of publishing a flat pattern that disagrees with the extruded solid.
	if !sheet_finite(spec.bend_angle_deg) || math.abs(spec.bend_angle_deg - 90) > 1e-9 {
		return {}, 0, 0, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "sheet sections are built from 90 degree bends, pass bend_angle_deg = 90",
		}
	}
	// Two flanges give an L bracket, three give a channel; anything else would
	// index or slice the bend table out of bounds.
	if len(flanges) < 2 || len(flanges) > 3 {
		return {}, 0, 0, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "supply two flanges for an L bracket or three flanges for a U channel",
		}
	}
	bends := [2]Sheet_Bend_Spec{spec, spec}
	length, valid := sheet_flat_length(flanges, bends[:len(flanges) - 1])
	if !valid {
		return {}, 0, 0, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "use finite positive sheet dimensions, radius and thickness with K in (0, 1]",
		}
	}
	r, t := spec.inner_radius_mm, spec.thickness_mm
	channel := len(flanges) == 3
	base, right := flanges[len(flanges) - 2], flanges[len(flanges) - 1]
	outer := r + t
	if !sheet_finite(outer) || !(outer > 0) ||
	   flanges[0] <= outer || right <= outer || (channel && base <= 2 * outer) {
		return {}, 0, 0, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "extend each leg beyond the outside radius and the channel base beyond two outside radii",
		}
	}
	// Mesh coordinates are f32: reject dimensions that would lose millimetre
	// precision (or overflow) once cast, instead of shipping a corrupt solid.
	oversized := width > SHEET_MAX_DIM_MM || outer > SHEET_MAX_DIM_MM
	for flange in flanges {
		oversized = oversized || flange > SHEET_MAX_DIM_MM
	}
	if oversized {
		return {}, 0, 0, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "keep every sheet dimension at or below 1e7 mm so f32 mesh coordinates stay exact",
		}
	}
	n := 2 * segs + 4
	count := 2 * n if channel else n + 2
	loop := make([][2]f64, count, allocator)
	defer delete(loop, allocator)
	if !sheet_right_bend(loop[:n], base, right, r, t, segs) ||
	   (channel && !sheet_right_bend(loop[n:], base, flanges[0], r, t, segs)) {
		return {}, 0, 0, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			message = "bend profile rejection: check the segment count, radius, thickness and flange lengths",
		}
	}
	if channel {
		for i in 0 ..< n / 2 {
			j, k := n + i, count - 1 - i
			a, b := loop[j], loop[k]
			loop[j] = {base - b[0], b[1]}
			loop[k] = {base - a[0], a[1]}
		}
	} else {
		loop[n] = {0, t}
		loop[n + 1] = {0, 0}
	}

	// Extrusion checks closure and positive volume before publishing provenance.
	m, fid, err = extrude_profile_mesh(doc, label, [][][2]f64{loop}, width, -width, doc.tolerance, allocator)
	if err.kind != .None {
		return {}, 0, 0, 0, err
	}
	// Rotate +90 degrees about X, preserving winding and all scalar measures.
	for i in 0 ..< len(m.vy) {
		m.vy[i], m.vz[i] = -m.vz[i], m.vy[i]
	}
	for i in 0 ..< m.tri_count {
		m.ny[i], m.nz[i] = -m.nz[i], m.ny[i]
		m.cy[i], m.cz[i] = -m.cz[i], m.cy[i]
	}
	lo, hi := m.bounds_min, m.bounds_max
	m.bounds_min = {lo[0], -hi[2], lo[1]}
	m.bounds_max = {hi[0], -lo[2], hi[1]}
	return m, length, width, fid, {}
}

// The caller owns the returned DXF string.
export_sheet_flat_dxf :: proc(
	flat_len_mm, flat_width_mm: f64,
	bend_lines_x: []f64,
	allocator := context.allocator,
) -> (dxf: string, ok: bool) {
	if !sheet_finite(flat_len_mm) || !sheet_finite(flat_width_mm) || flat_len_mm <= 0 || flat_width_mm <= 0 {
		return "", false
	}
	for x in bend_lines_x {
		if !sheet_finite(x) || !(x > 0 && x < flat_len_mm) {
			return "", false
		}
	}
	rect := [][2]f64{{0, 0}, {flat_len_mm, 0}, {flat_len_mm, flat_width_mm}, {0, flat_width_mm}}
	cut := sketch2d.export_dxf_ascii([][][2]f64{rect}, "CUT", true, allocator)
	if len(bend_lines_x) == 0 {
		return cut, true
	}
	defer delete(cut, allocator)
	footer :: "0\nENDSEC\n0\nEOF\n"
	if !strings.has_suffix(cut, footer) {
		return "", false
	}
	// Reserve the whole document once: every bend line prints three coordinates
	// and appending after a reallocation copy would dominate the export cost.
	capacity := len(cut) + len(footer) + len(bend_lines_x) * 256
	b := strings.builder_make_len_cap(0, capacity, allocator)
	strings.write_string(&b, cut[:len(cut) - len(footer)])
	for x in bend_lines_x {
		fmt.sbprintf(&b, "0\nLINE\n8\nBEND\n10\n%.6f\n20\n0\n11\n%.6f\n21\n%.6f\n", x, x, flat_width_mm)
	}
	strings.write_string(&b, footer)
	return strings.to_string(b), true
}
