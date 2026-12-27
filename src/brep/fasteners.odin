package brep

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
// The nut tap bore must leave a real hex wall behind it: r < 0.45 * across-flats
// keeps at least 10% of the apothem as material on every flat.
FASTENER_BORE_CLAMP_FRACTION :: 0.45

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

fastener_origin_check :: proc(origin: [3]f64) -> ir.Eval_Error {
	for axis in origin {
		if !fastener_finite(axis) {
			return ir.Eval_Error {
				kind = .Param_Out_Of_Range,
				measured = axis,
				message = "fastener origin must be a finite mm offset on every axis",
			}
		}
	}
	return {}
}

// Tap drill / nut bore radius: half the ISO 68-1 basic minor diameter of the
// mating bolt, i.e. (d - 0.5 * p) / 2. This is the standard 6H nut minor size.
fastener_bore_radius :: proc(major_d_mm, pitch_mm: f64) -> f64 {
	return (major_d_mm - 0.5 * pitch_mm) * 0.5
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
fastener_hex_loop :: proc(center: [2]f64, across_flats_mm: f64, allocator := context.temp_allocator) -> [][2]f64 {
	radius := fastener_hex_circumradius(across_flats_mm)
	loop := make([][2]f64, 6, allocator)
	for &p, i in loop {
		theta := (math.PI / 3.0) * f64(i)
		p = {center[0] + radius * math.cos(theta), center[1] + radius * math.sin(theta)}
	}
	return loop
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
	for candidate in ISO_METRIC_FASTENERS {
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
	if bore_segs < FASTENER_MIN_BORE_SEGS {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(bore_segs),
			limit = f64(FASTENER_MIN_BORE_SEGS),
			message = "hex nut bore needs at least 12 segments per circle to keep a round tap hole",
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

	center := [2]f64{origin[0], origin[1]}
	loops := [2][][2]f64 {
		fastener_hex_loop(center, spec.across_flats_mm, context.temp_allocator),
		fastener_circle_loop(center, bore_radius, bore_segs, true, context.temp_allocator),
	}
	m, fid, err = extrude_profile_mesh(doc, label, loops[:], spec.nut_h_mm, origin[2], doc.tolerance, allocator)
	if err.kind != .None {
		mesh.mesh_destroy(&m)
		return {}, 0, err
	}
	if !m.watertight || !(m.volume_mm3 > 0) {
		measured := m.volume_mm3
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error {
			kind = .Topology_Invalid,
			feature_id = fid,
			measured = measured,
			message = "hex nut failed closure or volume checks, raise bore_segs or check the across-flats size",
		}
	}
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
	if segs < FASTENER_MIN_WASHER_SEGS {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(segs),
			limit = f64(FASTENER_MIN_WASHER_SEGS),
			message = "washer needs at least 16 segments per circle to stay round",
		}
	}

	center := [2]f64{origin[0], origin[1]}
	loops := [2][][2]f64 {
		fastener_circle_loop(center, spec.washer_od_mm * 0.5, segs, false, context.temp_allocator),
		fastener_circle_loop(center, spec.washer_id_mm * 0.5, segs, true, context.temp_allocator),
	}
	m, fid, err = extrude_profile_mesh(doc, label, loops[:], spec.washer_t_mm, origin[2], doc.tolerance, allocator)
	if err.kind != .None {
		mesh.mesh_destroy(&m)
		return {}, 0, err
	}
	if !m.watertight || !(m.volume_mm3 > 0) {
		measured := m.volume_mm3
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error {
			kind = .Topology_Invalid,
			feature_id = fid,
			measured = measured,
			message = "washer failed closure or volume checks, raise segs or thin the annulus",
		}
	}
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

	center := [2]f64{origin[0], origin[1]}
	loops := [1][][2]f64{fastener_hex_loop(center, across_flats_mm, context.temp_allocator)}
	m, fid, err = extrude_profile_mesh(doc, label, loops[:], height_mm, origin[2], doc.tolerance, allocator)
	if err.kind != .None {
		mesh.mesh_destroy(&m)
		return {}, 0, err
	}
	if !m.watertight || !(m.volume_mm3 > 0) {
		measured := m.volume_mm3
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error {
			kind = .Topology_Invalid,
			feature_id = fid,
			measured = measured,
			message = "hex head prism failed closure or volume checks, check the across-flats size",
		}
	}
	return m, fid, {}
}
