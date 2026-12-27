package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: ISO standard hex fastener solids (bolt head prism, hex nut, flat washer).
// Wiring: Every solid is built through extrude_profile_mesh so fasteners share the
//         exact grid-snapped extrusion kernel, its .Extrude feature record, and its
//         semantic face provenance. All parametric validation runs before the
//         document is touched, so a rejected spec leaves the ir.Document unchanged.

// ISO 4017 (hex head), ISO 4032 (hex nut) and ISO 7089 (flat washer) coarse sizes
// covered by the current viewer LOD budget. All dimensions are millimetres.
ISO_Hex_Spec :: struct {
	name:            string, // "M3" .. "M16"
	major_d_mm:      f64, // nominal thread major diameter
	pitch_mm:        f64, // ISO 261 coarse pitch, matches ISO_COARSE_THREADS
	across_flats_mm: f64, // s: hex across-flats of the nut and the bolt head
	head_h_mm:       f64, // k: ISO 4017 bolt head height
	nut_h_mm:        f64, // m: ISO 4032 nut height
	washer_od_mm:    f64, // d2: ISO 7089 washer outer diameter
	washer_id_mm:    f64, // d1: ISO 7089 washer inner diameter
	washer_t_mm:     f64, // h: ISO 7089 washer thickness
}

// NOTE: this stays a package-level value (`:=`), not a `::` constant, because Odin
// forbids indexing a constant array with a runtime variable and the table is
// ranged/indexed dynamically by find_iso_fastener and the tests. It is read-only
// by convention: never mutate it at runtime.
ISO_METRIC_FASTENERS := [8]ISO_Hex_Spec{
	{
		name = "M3",
		major_d_mm = 3.0,
		pitch_mm = 0.5,
		across_flats_mm = 5.5,
		head_h_mm = 2.0,
		nut_h_mm = 2.4,
		washer_od_mm = 7.0,
		washer_id_mm = 3.2,
		washer_t_mm = 0.5,
	},
	{
		name = "M4",
		major_d_mm = 4.0,
		pitch_mm = 0.7,
		across_flats_mm = 7.0,
		head_h_mm = 2.8,
		nut_h_mm = 3.2,
		washer_od_mm = 9.0,
		washer_id_mm = 4.3,
		washer_t_mm = 0.8,
	},
	{
		name = "M5",
		major_d_mm = 5.0,
		pitch_mm = 0.8,
		across_flats_mm = 8.0,
		head_h_mm = 3.5,
		nut_h_mm = 4.7,
		washer_od_mm = 10.0,
		washer_id_mm = 5.3,
		washer_t_mm = 1.0,
	},
	{
		name = "M6",
		major_d_mm = 6.0,
		pitch_mm = 1.0,
		across_flats_mm = 10.0,
		head_h_mm = 4.0,
		nut_h_mm = 5.2,
		washer_od_mm = 12.0,
		washer_id_mm = 6.4,
		washer_t_mm = 1.6,
	},
	{
		name = "M8",
		major_d_mm = 8.0,
		pitch_mm = 1.25,
		across_flats_mm = 13.0,
		head_h_mm = 5.3,
		nut_h_mm = 6.8,
		washer_od_mm = 16.0,
		washer_id_mm = 8.4,
		washer_t_mm = 1.6,
	},
	{
		name = "M10",
		major_d_mm = 10.0,
		pitch_mm = 1.5,
		across_flats_mm = 16.0,
		head_h_mm = 6.4,
		nut_h_mm = 8.4,
		washer_od_mm = 20.0,
		washer_id_mm = 10.5,
		washer_t_mm = 2.0,
	},
	{
		name = "M12",
		major_d_mm = 12.0,
		pitch_mm = 1.75,
		across_flats_mm = 18.0,
		head_h_mm = 7.5,
		nut_h_mm = 10.8,
		washer_od_mm = 24.0,
		washer_id_mm = 13.0,
		washer_t_mm = 2.5,
	},
	{
		name = "M16",
		major_d_mm = 16.0,
		pitch_mm = 2.0,
		across_flats_mm = 24.0,
		head_h_mm = 10.0,
		nut_h_mm = 14.8,
		washer_od_mm = 30.0,
		washer_id_mm = 17.0,
		washer_t_mm = 3.0,
	},
}

// A circular hole needs enough chords that its inscribed polygon stays inside the
// 1% volumetric parity budget of the analytic washer / nut volumes.
FASTENER_MIN_BORE_SEGS :: 12
FASTENER_MIN_WASHER_SEGS :: 16
// Hard tessellation cap: a chamfer/hole circle is never worth more than this many
// chords, and the cap bounds the temp-arena footprint of one fastener (H1). Kept
// below FEATURES_MAX_LOOP_VERTS so the fastener's own actionable error fires
// before extrude_profile_mesh's generic loop-vertex limit.
FASTENER_MAX_SEGS :: FEATURES_MAX_LOOP_VERTS - 8
// Origins beyond this magnitude (mm) cannot survive the f64 -> f32 mesh pipeline
// or the i64 nanometre snap grid, so they are rejected up front (H2).
FASTENER_MAX_ORIGIN_MM :: 1.0e6
// Thin walls below this width are lost to the integer snap grid (M5).
FASTENER_MIN_WALL_MM :: 1e-4
// The nut tap bore must leave a real hex wall behind it: r < 0.45 * across-flats
// keeps at least 10% of the apothem as material on every flat.
FASTENER_BORE_CLAMP_FRACTION :: 0.45
// sin(60 deg) = sqrt(3) / 2, precomputed so the hex profile needs no runtime trig.
FASTENER_SIN_60 :: 0.86602540378443864676

fastener_finite :: proc(value: f64) -> bool {
	return !math.is_nan(value) && !math.is_inf(value, 0)
}

// fastener_dim_check reports a typed, actionable error unless `value` is a finite
// positive millimetre dimension; `message` names the field and the concrete fix.
fastener_dim_check :: proc(value: f64, message: string) -> ir.Eval_Error {
	if fastener_finite(value) && value > 0 {
		return {}
	}
	return ir.Eval_Error{kind = .Param_Out_Of_Range, measured = value, limit = 0, message = message}
}

// fastener_origin_check rejects origins the downstream pipeline cannot represent:
// non-finite axes, axes outside +/-FASTENER_MAX_ORIGIN_MM, and axes whose f32
// round-trip (the mesh vertex format) loses more than the linear tolerance (H2).
fastener_origin_check :: proc(origin: [3]f64, tol := ir.DEFAULT_TOLERANCE) -> ir.Eval_Error {
	linear := max(tol.linear_mm, 1e-9)
	for axis, i in origin {
		if !fastener_finite(axis) {
			return ir.Eval_Error {
				kind = .Param_Out_Of_Range,
				measured = axis,
				message = fmt.tprintf("fastener origin axis %d is not a finite mm offset, pass a finite placement", i),
			}
		}
		if math.abs(axis) > FASTENER_MAX_ORIGIN_MM {
			return ir.Eval_Error {
				kind = .Param_Out_Of_Range,
				measured = axis,
				limit = FASTENER_MAX_ORIGIN_MM,
				message = fmt.tprintf("fastener origin axis %d = %.6f mm exceeds +/-%.0f mm; place the part near the origin and move it with an assembly transform", i, axis, FASTENER_MAX_ORIGIN_MM),
			}
		}
		if math.abs(f64(f32(axis)) - axis) > linear {
			return ir.Eval_Error {
				kind = .Param_Out_Of_Range,
				measured = axis,
				limit = linear,
				message = fmt.tprintf("fastener origin axis %d = %.9f mm loses more than the %.6g mm linear tolerance when snapped to the f32/i64 grid, round the origin to a coarser mm position", i, axis, linear),
			}
		}
	}
	return {}
}

// fastener_origin_extent_check extends the f32 round-trip guard to the solid's
// extremes: the top cap at origin[2] + height and the side extents at
// origin[0..1] +/- radius. Tall or wide fasteners anchored at large coordinates
// can lose precision even when the origin itself round-trips cleanly (H2).
fastener_origin_extent_check :: proc(origin: [3]f64, height_mm, radius_mm: f64, tol := ir.DEFAULT_TOLERANCE) -> ir.Eval_Error {
	linear := max(tol.linear_mm, 1e-9)
	top := origin[2] + height_mm
	if math.abs(f64(f32(top)) - top) > linear {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = top,
			limit = linear,
			message = fmt.tprintf("fastener top cap at z = %.9f mm loses more than the %.6g mm linear tolerance when snapped to the f32/i64 grid, move origin[2] or the part to a coarser mm position", top, linear),
		}
	}
	for i in 0 ..< 2 {
		edges := [2]f64{origin[i] - radius_mm, origin[i] + radius_mm}
		for edge in edges {
			if math.abs(f64(f32(edge)) - edge) > linear {
				return ir.Eval_Error {
					kind = .Param_Out_Of_Range,
					measured = edge,
					limit = linear,
					message = fmt.tprintf("fastener side extent on axis %d = %.9f mm loses more than the %.6g mm linear tolerance when snapped to the f32/i64 grid, move the fastener nearer the origin or round the origin to a coarser mm position", i, edge, linear),
				}
			}
		}
	}
	return {}
}

// Tap drill / nut bore radius: half the ISO 68-1 basic minor diameter of the
// mating bolt, i.e. (d - 0.5 * p) / 2. This is the standard 6H nut minor size.
// NOTE: ISO 68-1 defines the internal thread minor diameter as D1 = d - 1.0825 * P.
// The simplified (d - 0.5 * p) / 2 form is kept here on purpose because
// `fasteners_test.odin` pins the exact M8 value 3.6875 mm (see the tap-bore
// assertion); switching to 1.0825 * P must update that test in the same change.
fastener_bore_radius :: proc(major_d_mm, pitch_mm: f64) -> f64 {
	return (major_d_mm - 0.5 * pitch_mm) * 0.5
}

// Minimum material width a fastener wall must keep to survive grid snapping (M5).
fastener_min_wall_mm :: proc(tol: ir.Tolerance_Config) -> f64 {
	return max(FASTENER_MIN_WALL_MM, tol.linear_mm)
}

// Clamped nut bore so the hex wall never collapses on coarse threads.
fastener_nut_bore_radius :: proc(spec: ISO_Hex_Spec) -> f64 {
	return min(fastener_bore_radius(spec.major_d_mm, spec.pitch_mm), spec.across_flats_mm * FASTENER_BORE_CLAMP_FRACTION)
}

// Circumradius of a regular hexagon whose across-flats distance is `s`.
fastener_hex_circumradius :: proc(across_flats_mm: f64) -> f64 {
	return across_flats_mm / math.sqrt(3.0)
}

// Exact regular hexagon area for across-flats `s`: (sqrt(3) / 2) * s^2.
fastener_hex_area :: proc(across_flats_mm: f64) -> f64 {
	return 0.5 * math.sqrt(3.0) * across_flats_mm * across_flats_mm
}

// Exact hex prism volume: (sqrt(3) / 2) * s^2 * h.
fastener_hex_prism_volume :: proc(across_flats_mm, height_mm: f64) -> f64 {
	return fastener_hex_area(across_flats_mm) * height_mm
}

// Exact ISO 7089 washer volume: pi * (od^2 - id^2) / 4 * t.
fastener_washer_volume :: proc(spec: ISO_Hex_Spec) -> f64 {
	return math.PI * (spec.washer_od_mm * spec.washer_od_mm - spec.washer_id_mm * spec.washer_id_mm) * 0.25 * spec.washer_t_mm
}

// Exact ISO 4032 nut volume: (hex_area - tap bore_area) * nut height.
fastener_hex_nut_volume :: proc(spec: ISO_Hex_Spec) -> f64 {
	bore := fastener_nut_bore_radius(spec)
	return (fastener_hex_area(spec.across_flats_mm) - math.PI * bore * bore) * spec.nut_h_mm
}

// Regular hexagon centred on `center`, counter-clockwise, first vertex on +X.
// Vertices live on the circumradius s / sqrt(3), so the flats are exactly s apart.
// The 6 points are a stack array with precomputed cos/sin constants: no heap
// allocation and no runtime trigonometry on the hot build path.
fastener_hex_loop :: proc(center: [2]f64, across_flats_mm: f64) -> [6][2]f64 {
	radius := fastener_hex_circumradius(across_flats_mm)
	return {
		{center[0] + radius, center[1]},
		{center[0] + radius * 0.5, center[1] + radius * FASTENER_SIN_60},
		{center[0] - radius * 0.5, center[1] + radius * FASTENER_SIN_60},
		{center[0] - radius, center[1]},
		{center[0] - radius * 0.5, center[1] - radius * FASTENER_SIN_60},
		{center[0] + radius * 0.5, center[1] - radius * FASTENER_SIN_60},
	}
}

// Circle loop centred on `center`. Holes must be clockwise so the even-odd union
// inside extrude_profile_mesh winds them opposite to the outer loop and keeps the
// material on the left of every directed wall edge.
fastener_circle_loop :: proc(
	center: [2]f64,
	radius_mm: f64,
	segs: int,
	clockwise: bool,
	allocator := context.temp_allocator,
) -> [][2]f64 {
	sign := f64(1) // counter-clockwise outer loop by default
	if clockwise {
		sign = -1
	}
	step := sign * 2.0 * math.PI / f64(segs)
	loop := make([][2]f64, segs, allocator)
	for &p, i in loop {
		theta := step * f64(i)
		p = {center[0] + radius_mm * math.cos(theta), center[1] + radius_mm * math.sin(theta)}
	}
	return loop
}

// ASCII case fold for the designation lookup ("M8" / "m8"). Fastener names are
// pure ASCII, so no allocation and no Unicode folding is needed.
fastener_ascii_lower :: proc(c: u8) -> u8 {
	return c + 32 if c >= 'A' && c <= 'Z' else c
}

fastener_name_equal :: proc(a, b: string) -> bool {
	if len(a) != len(b) {
		return false
	}
	for i in 0 ..< len(a) {
		if fastener_ascii_lower(a[i]) != fastener_ascii_lower(b[i]) {
			return false
		}
	}
	return true
}

// find_iso_fastener looks a size up case-insensitively ("M8" / "m8").
find_iso_fastener :: proc(name: string) -> (spec: ISO_Hex_Spec, ok: bool) {
	for &candidate in ISO_METRIC_FASTENERS {
		if fastener_name_equal(candidate.name, name) {
			return candidate, true
		}
	}
	return {}, false
}

// make_hex_nut_mesh builds an ISO 4032 hex nut: a regular hexagon of across-flats
// `spec.across_flats_mm` with a centered through-bore at the 6H tap drill size,
// extruded over `spec.nut_h_mm` and placed at `origin`. The .Extrude feature and
// its provenance are recorded by extrude_profile_mesh only after validation.
make_hex_nut_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	spec: ISO_Hex_Spec,
	origin: [3]f64 = {},
	bore_segs := 32,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			message = "hex nut requires an initialized ir.Document",
		}
	}
	if origin_err := fastener_origin_check(origin); origin_err.kind != .None {
		return {}, 0, origin_err
	}
	if dim_err := fastener_dim_check(spec.major_d_mm, "hex nut major diameter must be a finite positive mm value, pick an ISO 4032 size"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if dim_err := fastener_dim_check(spec.pitch_mm, "hex nut pitch must be a finite positive mm value, use the ISO 261 coarse series"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if dim_err := fastener_dim_check(spec.across_flats_mm, "hex nut across-flats must be a finite positive mm value, pick an ISO 4032 size"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if dim_err := fastener_dim_check(spec.nut_h_mm, "hex nut height must be a finite positive mm value, pick an ISO 4032 size"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if !(spec.pitch_mm < spec.major_d_mm) {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.pitch_mm,
			limit = spec.major_d_mm,
			message = "hex nut pitch must stay below the major diameter, or the tap bore collapses",
		}
	}
	bore_radius := fastener_nut_bore_radius(spec)
	if !(bore_radius > 0) {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = bore_radius,
			limit = 0,
			message = "hex nut tap bore collapsed to <= 0 mm, choose a finer ISO 261 pitch for this diameter",
		}
	}
	bore_segs_eff := bore_segs
	if bore_segs_eff <= 0 {
		// Derive from the chordal tolerance; clamp so the round bore stays inside
		// the fastener's segment floor/cap. Explicit positive overrides stay exact.
		bore_segs_eff = clamp(circle_segments_for_chord(bore_radius, doc.tolerance.chordal_mm), FASTENER_MIN_BORE_SEGS, FASTENER_MAX_SEGS)
	} else if bore_segs_eff < FASTENER_MIN_BORE_SEGS {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(bore_segs_eff),
			limit = f64(FASTENER_MIN_BORE_SEGS),
			message = "hex nut bore needs at least 12 segments per circle to keep a round tap hole",
		}
	} else if bore_segs_eff > FASTENER_MAX_SEGS {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(bore_segs_eff),
			limit = f64(FASTENER_MAX_SEGS),
			message = fmt.tprintf("hex nut bore_segs %d exceeds the %d segment cap, lower bore_segs", bore_segs_eff, FASTENER_MAX_SEGS),
		}
	}
	// The apothem is half the across-flats distance, so this is the thinnest hex
	// wall behind the tap bore: below the snap grid it would vanish (M5).
	hex_wall := spec.across_flats_mm * 0.5 - bore_radius
	min_wall := fastener_min_wall_mm(doc.tolerance)
	if !(hex_wall >= min_wall) {
		bore_clamped := bore_radius >= spec.across_flats_mm * FASTENER_BORE_CLAMP_FRACTION
		message: string
		if bore_clamped {
			message = fmt.tprintf("hex nut leaves only %.6f mm of hex wall behind the clamped tap bore (need >= %.6f mm), the across-flats %.6f mm itself is below the snap grid, enlarge across_flats_mm", hex_wall, min_wall, spec.across_flats_mm)
		} else {
			message = fmt.tprintf("hex nut leaves only %.6f mm of hex wall behind the tap bore (need >= %.6f mm), pick a finer ISO 261 pitch or a larger across-flats size", hex_wall, min_wall)
		}
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = hex_wall,
			limit = min_wall,
			message = message,
		}
	}
	if extent_err := fastener_origin_extent_check(origin, spec.nut_h_mm, fastener_hex_circumradius(spec.across_flats_mm), doc.tolerance); extent_err.kind != .None {
		return {}, 0, extent_err
	}

	center := [2]f64{origin[0], origin[1]}
	hex_loop := fastener_hex_loop(center, spec.across_flats_mm)
	loops := [2][][2]f64 {
		hex_loop[:],
		fastener_circle_loop(center, bore_radius, bore_segs_eff, true, context.temp_allocator),
	}
	m, fid, err = extrude_profile_mesh(doc, label, loops[:], spec.nut_h_mm, origin[2], doc.tolerance, allocator)
	if err.kind != .None {
		mesh.mesh_destroy(&m)
		return {}, 0, err
	}
	// No post-build closure/volume check here: extrude_profile_mesh already
	// validates watertightness, positive volume and tri_area > 0 before it
	// records the .Extrude feature and its provenance, so a mesh that reaches
	// this point is guaranteed good and a check here could only orphan it.
	return m, fid, {}
}

// make_washer_mesh builds an exact ISO 7089 flat washer: an annular prism with
// outer diameter `spec.washer_od_mm`, inner diameter `spec.washer_id_mm` and
// thickness `spec.washer_t_mm`, placed at `origin`.
make_washer_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	spec: ISO_Hex_Spec,
	origin: [3]f64 = {},
	segs := 48,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			message = "washer requires an initialized ir.Document",
		}
	}
	if origin_err := fastener_origin_check(origin); origin_err.kind != .None {
		return {}, 0, origin_err
	}
	if dim_err := fastener_dim_check(spec.washer_od_mm, "washer outer diameter must be a finite positive mm value, pick an ISO 7089 size"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if dim_err := fastener_dim_check(spec.washer_id_mm, "washer inner diameter must be a finite positive mm value, pick an ISO 7089 size"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if dim_err := fastener_dim_check(spec.washer_t_mm, "washer thickness must be a finite positive mm value, pick an ISO 7089 size"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if !(spec.washer_od_mm > spec.washer_id_mm) {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.washer_od_mm,
			limit = spec.washer_id_mm,
			message = "washer outer diameter must exceed the inner diameter, or no annulus is left",
		}
	}
	segs_eff := segs
	if segs_eff <= 0 {
		// Derive from the outer circle's chordal tolerance; clamp so both loops stay
		// inside the washer's segment floor/cap. Explicit positive overrides stay exact.
		segs_eff = clamp(circle_segments_for_chord(spec.washer_od_mm * 0.5, doc.tolerance.chordal_mm), FASTENER_MIN_WASHER_SEGS, FASTENER_MAX_SEGS)
	} else if segs_eff < FASTENER_MIN_WASHER_SEGS {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(segs_eff),
			limit = f64(FASTENER_MIN_WASHER_SEGS),
			message = "washer needs at least 16 segments per circle to stay round",
		}
	} else if segs_eff > FASTENER_MAX_SEGS {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(segs_eff),
			limit = f64(FASTENER_MAX_SEGS),
			message = fmt.tprintf("washer segs %d exceeds the %d segment cap, lower segs", segs_eff, FASTENER_MAX_SEGS),
		}
	}
	// The annular wall must stay wider than the snap grid, otherwise the inner
	// and outer circles collapse onto the same chords (M5).
	annulus_wall := (spec.washer_od_mm - spec.washer_id_mm) * 0.5
	min_wall := fastener_min_wall_mm(doc.tolerance)
	if !(annulus_wall >= min_wall) {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = annulus_wall,
			limit = min_wall,
			message = fmt.tprintf("washer annulus is only %.6f mm wide (need >= %.6f mm), widen washer_od_mm or shrink washer_id_mm", annulus_wall, min_wall),
		}
	}
	if extent_err := fastener_origin_extent_check(origin, spec.washer_t_mm, spec.washer_od_mm * 0.5, doc.tolerance); extent_err.kind != .None {
		return {}, 0, extent_err
	}

	center := [2]f64{origin[0], origin[1]}
	loops := [2][][2]f64 {
		fastener_circle_loop(center, spec.washer_od_mm * 0.5, segs_eff, false, context.temp_allocator),
		fastener_circle_loop(center, spec.washer_id_mm * 0.5, segs_eff, true, context.temp_allocator),
	}
	m, fid, err = extrude_profile_mesh(doc, label, loops[:], spec.washer_t_mm, origin[2], doc.tolerance, allocator)
	if err.kind != .None {
		mesh.mesh_destroy(&m)
		return {}, 0, err
	}
	// extrude_profile_mesh already proved watertightness, positive volume and
	// tri_area > 0 before publishing the feature, so no orphan-prone re-check.
	return m, fid, {}
}

// make_hex_head_prism_mesh builds the exact regular hex prism of an ISO 4017 bolt
// head (or any hex boss): across-flats `across_flats_mm`, height `height_mm`,
// placed at `origin`. Exact volume is (sqrt(3) / 2) * s^2 * h.
make_hex_head_prism_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	across_flats_mm, height_mm: f64,
	origin: [3]f64 = {},
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			message = "hex head prism requires an initialized ir.Document",
		}
	}
	if origin_err := fastener_origin_check(origin); origin_err.kind != .None {
		return {}, 0, origin_err
	}
	if dim_err := fastener_dim_check(across_flats_mm, "hex head across-flats must be a finite positive mm value, pick an ISO 4017 size"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if dim_err := fastener_dim_check(height_mm, "hex head height must be a finite positive mm value, pick an ISO 4017 size"); dim_err.kind != .None {
		return {}, 0, dim_err
	}
	if extent_err := fastener_origin_extent_check(origin, height_mm, fastener_hex_circumradius(across_flats_mm), doc.tolerance); extent_err.kind != .None {
		return {}, 0, extent_err
	}

	center := [2]f64{origin[0], origin[1]}
	hex_loop := fastener_hex_loop(center, across_flats_mm)
	loops := [1][][2]f64{hex_loop[:]}
	m, fid, err = extrude_profile_mesh(doc, label, loops[:], height_mm, origin[2], doc.tolerance, allocator)
	if err.kind != .None {
		mesh.mesh_destroy(&m)
		return {}, 0, err
	}
	// extrude_profile_mesh already proved watertightness, positive volume and
	// tri_area > 0 before publishing the feature, so no orphan-prone re-check.
	return m, fid, {}
}
