package brep

import "core:fmt"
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
// Wire cross-section resolution ceiling: the sweep stores one ring of
// wire_segs vertices per station, so an unchecked wire_segs would abort on a
// huge arena request instead of returning a typed error.
SPRING_MAX_WIRE_SEGS :: 256
// Upper bound on the derived-per-turn count, mirroring FILLET_RAIL_NU_MAX so a
// very fine doc.tolerance.chordal_mm cannot explode the station table.
SPRING_MAX_SEGS_PER_TURN :: 512
// Helix stations = ceil(turns * segs_per_turn); keep the arena bounded so a
// mistyped turn count cannot ask for an unbounded vertex table.
SPRING_MAX_STATIONS :: 1 << 16
// Hard ceiling on swept vertices (stations * wire_segs) so the two independent
// budgets above cannot multiply into an out-of-memory request.
SPRING_MAX_VERTS :: 1 << 20
// Reject origins and extents outside this window: the swept mesh is stored as
// f32, so a millimetre-scale feature must stay well inside the representable
// range. Mirrors FILLET_RAIL_COORD_LIMIT_MM.
SPRING_COORD_LIMIT_MM :: 1.0e7
// Relative floor between the wire radius and the world-space reach of the
// coil: below this the f32 mesh cannot resolve the wire against the offset.
SPRING_WIRE_RADIUS_REL_EPS :: 1.0e-7
// Absolute weld/snap resolution floor (0.05 um): under it the watertight weld
// merges the wire ring into a degenerate polyline.
SPRING_WELD_RESOLUTION_MM :: 5.0e-5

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

// spring_wire_radius_floor_mm is the smallest wire radius this build keeps
// meaningful: the exact hw_polygon snap grid (1/polygon_scale_inv mm, taken as
// 100 grid cells) and the 0.05 um watertight weld resolution.
spring_wire_radius_floor_mm :: proc(scale_inv: i64) -> f64 {
	floor := SPRING_WELD_RESOLUTION_MM
	if scale_inv > 0 {
		floor = max(floor, 100.0 / f64(scale_inv))
	}
	return floor
}

// spring_spec_validate_geometry checks only the mean line itself: the four
// mm/turn fields plus the micro-spring resolution floor. Tessellation bounds
// live in spring_spec_validate_tessellation so analytic callers and the mesher
// can report a bad geometry before a bad LOD request.
spring_spec_validate_geometry :: proc(spec: Spring_Spec) -> ir.Eval_Error {
	if !spring_finite(spec.mean_radius_mm) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.mean_radius_mm,
			message = "spring mean_radius_mm must be a finite coil centerline radius in mm",
		}
	}
	if !spring_finite(spec.wire_radius_mm) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.wire_radius_mm,
			message = "spring wire_radius_mm must be a finite wire radius in mm, pass the half wire diameter",
		}
	}
	if !spring_finite(spec.pitch_mm) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.pitch_mm,
			message = "spring pitch_mm must be a finite axial rise per active turn in mm",
		}
	}
	if !spring_finite(spec.turns) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.turns,
			message = "spring turns must be a finite active coil count",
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
	// Micro-spring guard: below the weld/snap resolution the wire ring collapses
	// to a degenerate polyline and the tube cannot stay watertight.
	floor := spring_wire_radius_floor_mm(ir.DEFAULT_TOLERANCE.polygon_scale_inv)
	if !(spec.wire_radius_mm > floor) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = spec.wire_radius_mm * 1000.0,
			limit = floor * 1000.0,
			message = fmt.tprintf(
				"spring wire radius %.6f um is below the %.6f um weld/snap resolution, raise wire_radius_mm or build the coil at a coarser grid",
				spec.wire_radius_mm * 1000.0,
				floor * 1000.0,
			),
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
	// Steep helices shrink perpendicular coil spacing by cos(alpha) = C / sqrt(C^2 + p^2).
	circ := 2 * math.PI * spec.mean_radius_mm
	perp_pitch := spec.pitch_mm * (circ / math.sqrt(circ * circ + spec.pitch_mm * spec.pitch_mm))
	if !(perp_pitch > 2 * spec.wire_radius_mm) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = perp_pitch,
			limit = 2 * spec.wire_radius_mm,
			message = "spring coil clearance (pitch * cos(helix_angle)) must exceed the wire diameter, otherwise adjacent active coils collide; raise pitch_mm, enlarge mean_radius_mm, or thin the wire",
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
	return {}
}

// spring_spec_validate_tessellation checks the level-of-detail request and the
// resulting arena size. Both budgets are bounded so an oversized request always
// returns a typed error instead of an allocation failure.
spring_spec_validate_tessellation :: proc(spec: Spring_Spec) -> ir.Eval_Error {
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
	if spec.wire_segs > SPRING_MAX_WIRE_SEGS {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(spec.wire_segs),
			limit = f64(SPRING_MAX_WIRE_SEGS),
			message = fmt.tprintf(
				"spring wire_segs %d exceeds the %d segment wire-profile budget, lower wire_segs",
				spec.wire_segs,
				SPRING_MAX_WIRE_SEGS,
			),
		}
	}
	// Keep the arena bounded so a mistyped turn count cannot ask for an
	// unbounded vertex table.
	steps := math.ceil(spec.turns * f64(spec.segs_per_turn))
	if steps > f64(SPRING_MAX_STATIONS) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = steps,
			limit = f64(SPRING_MAX_STATIONS),
			message = "spring tessellation exceeds the helix station budget, lower turns or segs_per_turn",
		}
	}
	if verts := (steps + 1) * f64(spec.wire_segs); verts > f64(SPRING_MAX_VERTS) {
		return ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = verts,
			limit = f64(SPRING_MAX_VERTS),
			message = fmt.tprintf(
				"spring sweep would allocate %.0f stations x wire_segs vertices, above the %d vertex budget; lower turns, segs_per_turn or wire_segs",
				verts,
				SPRING_MAX_VERTS,
			),
		}
	}
	return {}
}

// spring_spec_validate returns a typed, actionable error naming the offending
// field, or the zero Eval_Error when the spec can be built.
spring_spec_validate :: proc(spec: Spring_Spec) -> ir.Eval_Error {
	if verr := spring_spec_validate_geometry(spec); verr.kind != .None {
		return verr
	}
	return spring_spec_validate_tessellation(spec)
}

// spring_max_steps_for is the station budget available once the wire-profile
// resolution is fixed; both independent budgets must hold at once.
spring_max_steps_for :: proc(wire_segs: int) -> int {
	segs := max(wire_segs, 1)
	steps := min(SPRING_MAX_STATIONS, SPRING_MAX_VERTS / segs - 1)
	return max(steps, 2)
}

// spring_segs_per_turn_budget is the largest per-turn count that still fits the
// station and vertex budgets for this turn count.
spring_segs_per_turn_budget :: proc(turns: f64, wire_segs: int) -> int {
	per_turn := int(f64(spring_max_steps_for(wire_segs)) / max(turns, 1.0))
	return max(per_turn, SPRING_MIN_SEGS_PER_TURN)
}

// Chordal deflection to segments per turn: theta = 2 acos(1 - d/r) is the
// largest arc step whose sagitta stays inside d, so one turn needs 2*pi/theta.
// Returns 0 when the inputs are unusable.
spring_chordal_segs_per_turn :: proc(radius_mm, chordal_mm: f64) -> int {
	if !(radius_mm > 0) || !(chordal_mm > 0) ||
	   !spring_finite(radius_mm) || !spring_finite(chordal_mm) {
		return 0
	}
	theta := 2.0 * math.acos(clamp(1.0 - chordal_mm / radius_mm, -1.0, 1.0))
	if !(theta > 1e-4) {
		return SPRING_MAX_SEGS_PER_TURN
	}
	return int(math.ceil(2.0 * math.PI / theta))
}

// spring_helix_length is the exact arc length of the circular helix centerline:
// one turn advances 2*pi*R around the axis and p up it. Returns 0 for any
// non-finite or non-positive input so callers never propagate NaN.
spring_helix_length :: proc(mean_radius_mm: f64, pitch_mm: f64, turns: f64) -> f64 {
	if !spring_finite(mean_radius_mm) || !spring_finite(pitch_mm) ||
	   !spring_finite(turns) {
		return 0
	}
	if !(mean_radius_mm > 0) || !(pitch_mm > 0) || !(turns > 0) {
		return 0
	}
	circumference := 2 * math.PI * mean_radius_mm
	return turns * math.sqrt(circumference * circumference + pitch_mm * pitch_mm)
}

// spring_analytic_props returns the closed-form mass properties of the mean
// line: exact helix arc length, the Pappus-Guldinus volume of the swept wire
// disk V = pi*r^2*L, and the tube surface area 2*pi*r*L plus the two flat end
// caps 2*pi*r^2. `ok` is false when the spec would not build: geometry first,
// then the tessellation bounds (callers rely on `ok == false` for exactly the
// specs the mesher refuses).
spring_analytic_props :: proc(spec: Spring_Spec) -> (
	wire_len_mm: f64,
	volume_mm3: f64,
	surface_area_mm2: f64,
	ok: bool,
) {
	if spring_spec_validate_geometry(spec).kind != .None ||
	   spring_spec_validate_tessellation(spec).kind != .None {
		return 0, 0, 0, false
	}
	length := spring_helix_length(spec.mean_radius_mm, spec.pitch_mm, spec.turns)
	if !(length > 0) || !spring_finite(length) {
		return 0, 0, 0, false
	}
	r := spec.wire_radius_mm
	wire_len_mm = length
	volume_mm3 = math.PI * r * r * length
	surface_area_mm2 = 2 * math.PI * r * length + 2 * math.PI * r * r
	if !spring_finite(volume_mm3) || !spring_finite(surface_area_mm2) {
		return 0, 0, 0, false
	}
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
	if verr := spring_spec_validate(spec); verr.kind != .None {
		return {}, 0, verr
	}

	// f32 mesh + i32 weld keys: reject non-finite origins, anything that would
	// flush the millimetre detail out of the f32 mantissa, and a wire radius too
	// fine to survive the offset from the world origin (including axial height).
	extent := spec.mean_radius_mm + spec.wire_radius_mm
	height := spec.turns * spec.pitch_mm
	if !spring_finite(height) {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = height,
			message = "helical spring height (turns * pitch_mm) overflows f64; lower turns or pitch_mm",
		}
	}
	for axis, i in origin {
		if !spring_finite(axis) {
			return {}, 0, ir.Eval_Error {
				kind = .Param_Out_Of_Range,
				measured = axis,
				message = fmt.tprintf(
					"helical spring origin axis %d must be a finite mm offset",
					i,
				),
			}
		}
		reach := math.abs(axis) + extent
		if i == 2 {
			reach = max(math.abs(axis), math.abs(axis + height)) + spec.wire_radius_mm
		}
		if !spring_finite(reach) || reach > SPRING_COORD_LIMIT_MM {
			return {}, 0, ir.Eval_Error {
				kind = .Param_Out_Of_Range,
				measured = axis,
				limit = SPRING_COORD_LIMIT_MM,
				message = fmt.tprintf(
					"helical spring origin axis %d reaches %.1f mm from the world origin, above the %.0f mm f32 limit; move the coil back toward the origin",
					i,
					reach,
					SPRING_COORD_LIMIT_MM,
				),
			}
		}
		min_wire := SPRING_WIRE_RADIUS_REL_EPS * reach
		if !(spec.wire_radius_mm > min_wire) {
			return {}, 0, ir.Eval_Error {
				kind = .Param_Out_Of_Range,
				measured = spec.wire_radius_mm,
				limit = min_wire,
				message = fmt.tprintf(
					"spring wire radius %.9f mm is below the f32 resolution %.3e mm for origin axis %d (%.1f mm reach); raise wire_radius_mm or move the coil toward the origin",
					spec.wire_radius_mm,
					min_wire,
					i,
					reach,
				),
			}
		}
	}

	// Integer stations along the exact helix, so the axial end height is exactly
	// turns * pitch and the sweep parameterization stays uniform. The explicit
	// request wins; a fine doc.tolerance.chordal_mm may only add segments, and
	// only up to this spec's station/vertex budget, so a valid explicit spec is
	// never rejected by the tolerance-derived count.
	segs_per_turn := spec.segs_per_turn
	chordal := ir.DEFAULT_TOLERANCE.chordal_mm
	if doc.tolerance.chordal_mm > 0 {
		chordal = doc.tolerance.chordal_mm
	}
	if derived := spring_chordal_segs_per_turn(extent, chordal); derived > segs_per_turn {
		budget := spring_segs_per_turn_budget(spec.turns, spec.wire_segs)
		segs_per_turn = max(segs_per_turn, min(derived, budget))
	}

	steps := int(math.ceil(spec.turns * f64(segs_per_turn)))
	if steps < 2 {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(steps),
			limit = 2,
			message = "spring turns * segs_per_turn must resolve at least two helix stations, raise turns or segs_per_turn",
		}
	}
	if steps > spring_max_steps_for(spec.wire_segs) {
		return {}, 0, ir.Eval_Error {
			kind = .Param_Out_Of_Range,
			measured = f64(steps),
			limit = f64(spring_max_steps_for(spec.wire_segs)),
			message = "spring tessellation exceeds the station/vertex budget, lower turns, segs_per_turn or wire_segs",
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
