package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Helical compression-spring solid builder (companion to the involute
//       spur gear in patterns.odin, the ISO 68-1 bolt in thread.odin and the
//       filleted boss in fillet_rail.odin).
// Wiring: Samples the exact circular helix centerline, sweeps a circular wire
//         profile along it with the shared double-reflection RMF transport in
//         sweep_loft.odin, closes both ends with flat caps, and records a
//         .Sweep feature plus Entity_Id provenance into ir.Document only after
//         the mesh passes closure and positive-volume checks.

SPRING_DEFAULT_SEGS_PER_TURN :: 32
SPRING_DEFAULT_WIRE_SEGS :: 16
SPRING_MIN_SEGS_PER_TURN :: 12
SPRING_MIN_WIRE_SEGS :: 8
// Helix stations = ceil(turns * segs_per_turn); keep the arena bounded so a
// mistyped turn count cannot ask for an unbounded vertex table.
SPRING_MAX_STATIONS :: 1 << 16

// Mean-line compression spring in millimetres. `mean_radius_mm` is the coil
// centerline radius R, `wire_radius_mm` the wire cross-section radius r,
// `pitch_mm` the axial rise per active turn p and `turns` the active turn count.
Spring_Spec :: struct {
	mean_radius_mm: f64,
	wire_radius_mm: f64,
	pitch_mm:       f64,
	turns:          f64,
	segs_per_turn:  int,
	wire_segs:      int,
}

// spring_spec_default fills in the default tessellation for a given mean line.
spring_spec_default :: proc(
	mean_radius_mm: f64,
	wire_radius_mm: f64,
	pitch_mm: f64,
	turns: f64,
) -> Spring_Spec {
	return Spring_Spec {
		mean_radius_mm = mean_radius_mm,
		wire_radius_mm = wire_radius_mm,
		pitch_mm = pitch_mm,
		turns = turns,
		segs_per_turn = SPRING_DEFAULT_SEGS_PER_TURN,
		wire_segs = SPRING_DEFAULT_WIRE_SEGS,
	}
}

spring_finite :: proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

// spring_spec_validate returns a typed, actionable error naming the offending
// field, or the zero Eval_Error when the spec can be built.
spring_spec_validate :: proc(spec: Spring_Spec) -> ir.Eval_Error {
	if !spring_finite(spec.mean_radius_mm) ||
	   !spring_finite(spec.wire_radius_mm) ||
	   !spring_finite(spec.pitch_mm) ||
	   !spring_finite(spec.turns) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.wire_radius_mm,
			message = "spring mean radius, wire radius, pitch and turns must all be finite mm values",
		}
	}
	if !(spec.wire_radius_mm > 0) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.wire_radius_mm,
			limit = 0,
			message = "spring wire radius must be > 0 mm, pass the half wire diameter",
		}
	}
	if !(spec.mean_radius_mm > spec.wire_radius_mm) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.mean_radius_mm,
			limit = spec.wire_radius_mm,
			message = "spring mean radius must exceed the wire radius so the coil keeps a bore, raise mean_radius_mm or thin the wire",
		}
	}
	if !(spec.pitch_mm > 2 * spec.wire_radius_mm) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.pitch_mm,
			limit = 2 * spec.wire_radius_mm,
			message = "spring pitch must exceed the wire diameter, otherwise adjacent active coils collide; raise pitch_mm or thin the wire",
		}
	}
	if !(spec.turns > 0) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.turns,
			limit = 0,
			message = "spring turns must be > 0, pass the number of active coils",
		}
	}
	if spec.segs_per_turn < SPRING_MIN_SEGS_PER_TURN {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(spec.segs_per_turn),
			limit = f64(SPRING_MIN_SEGS_PER_TURN),
			message = "spring needs at least 12 segments per turn to resolve the helix, raise segs_per_turn",
		}
	}
	if spec.wire_segs < SPRING_MIN_WIRE_SEGS {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(spec.wire_segs),
			limit = f64(SPRING_MIN_WIRE_SEGS),
			message = "spring wire cross-section needs at least 8 segments, raise wire_segs",
		}
	}
	// Keep the arena bounded so a mistyped turn count cannot ask for an
	// unbounded vertex table.
	if spec.turns * f64(spec.segs_per_turn) > f64(SPRING_MAX_STATIONS) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.turns * f64(spec.segs_per_turn),
			limit = f64(SPRING_MAX_STATIONS),
			message = "spring tessellation exceeds the helix station budget, lower turns or segs_per_turn",
		}
	}
	return {}
}

// spring_helix_length is the exact arc length of the circular helix centerline:
// one turn advances 2*pi*R around the axis and p up it.
spring_helix_length :: proc(mean_radius_mm: f64, pitch_mm: f64, turns: f64) -> f64 {
	circumference := 2 * math.PI * mean_radius_mm
	return turns * math.sqrt(circumference * circumference + pitch_mm * pitch_mm)
}

// spring_analytic_props returns the closed-form mass properties of the mean
// line: exact helix arc length, the Pappus-Guldinus volume of the swept wire
// disk V = pi*r^2*L, and the tube surface area 2*pi*r*L plus the two flat end
// caps 2*pi*r^2. `ok` is false when the spec would not build.
spring_analytic_props :: proc(spec: Spring_Spec) -> (
	wire_len_mm: f64,
	volume_mm3: f64,
	surface_area_mm2: f64,
	ok: bool,
) {
	if spring_spec_validate(spec).kind != .None {
		return 0, 0, 0, false
	}
	r := spec.wire_radius_mm
	length := spring_helix_length(spec.mean_radius_mm, spec.pitch_mm, spec.turns)
	wire_len_mm = length
	volume_mm3 = math.PI * r * r * length
	surface_area_mm2 = 2 * math.PI * r * length + 2 * math.PI * r * r
	return wire_len_mm, volume_mm3, surface_area_mm2, true
}

// make_helical_spring_mesh builds a watertight right-hand helical tube with
// flat end caps, translated to `origin`, and records the .Sweep feature plus
// provenance only after every check passes. All validation runs before the
// document is touched, so a rejected spec leaves `doc` unchanged.
make_helical_spring_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	spec: Spring_Spec,
	origin: [3]f64 = {0, 0, 0},
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			message = "helical spring requires an initialized ir.Document",
		}
	}
	for axis in origin {
		if !spring_finite(axis) {
			return {}, 0, ir.Eval_Error {
				kind = .Param_Out_Of_Range,
				measured = axis,
				message = "helical spring origin must be a finite mm offset",
			}
		}
	}
	if verr := spring_spec_validate(spec); verr.kind != .None {
		return {}, 0, verr
	}

	// Integer stations along the exact helix, so the axial end height is exactly
	// turns * pitch and the sweep parameterization stays uniform.
	steps := int(math.ceil(spec.turns * f64(spec.segs_per_turn)))
	if steps < 2 {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(steps),
			limit = 2,
			message = "spring turns * segs_per_turn must resolve at least two helix stations, raise turns or segs_per_turn",
		}
	}
	if steps > SPRING_MAX_STATIONS {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(steps),
			limit = f64(SPRING_MAX_STATIONS),
			message = "spring tessellation exceeds the station budget, lower turns or segs_per_turn",
		}
	}

	count := steps + 1
	dtheta := 2 * math.PI * spec.turns / f64(steps)
	dz := spec.turns * spec.pitch_mm / f64(steps)
	path := make([][3]f64, count, context.temp_allocator)
	for i in 0 ..< count {
		theta := dtheta * f64(i)
		path[i] = {
			origin[0] + spec.mean_radius_mm * math.cos(theta),
			origin[1] + spec.mean_radius_mm * math.sin(theta),
			origin[2] + dz * f64(i),
		}
	}
	// Counter-clockwise circular wire cross-section in the RMF (u, v) plane.
	profile := make([][2]f64, spec.wire_segs, context.temp_allocator)
	for j in 0 ..< spec.wire_segs {
		a := 2 * math.PI * f64(j) / f64(spec.wire_segs)
		profile[j] = {spec.wire_radius_mm * math.cos(a), spec.wire_radius_mm * math.sin(a)}
	}

	m, fid, err = sweep_profile_along_path_mesh(
		doc,
		label,
		profile,
		path,
		false,
		doc.tolerance,
		allocator,
	)
	if err.kind != .None {
		mesh.mesh_destroy(&m)
		return {}, 0, err
	}
	if !m.watertight || !(m.volume_mm3 > 0) {
		// Capture the measurement before the destroy zeroes the struct.
		measured := m.volume_mm3
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error {
			kind = .Topology_Invalid,
			feature_id = fid,
			measured = measured,
			message = "helical spring failed closure or volume checks, raise wire_segs or check for colliding coils",
		}
	}
	return m, fid, {}
}
