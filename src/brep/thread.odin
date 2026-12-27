package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: ISO 68-1 metric screw thread / bolt shaft solid tessellation.
// Wiring: Builds a watertight indexed helical mesh and records a .Sweep feature
//         plus Entity_Id provenance into ir.Document only after validation.

Metric_Thread_Spec :: struct {
	name:     string,
	major_mm: f64,
	pitch_mm: f64,
}

// ISO 261 / ISO 262 coarse series (the eight sizes the viewer LOD budget covers).
ISO_COARSE_THREADS := [8]Metric_Thread_Spec{
	{name = "M3", major_mm = 3.0, pitch_mm = 0.5},
	{name = "M4", major_mm = 4.0, pitch_mm = 0.7},
	{name = "M5", major_mm = 5.0, pitch_mm = 0.8},
	{name = "M6", major_mm = 6.0, pitch_mm = 1.0},
	{name = "M8", major_mm = 8.0, pitch_mm = 1.25},
	{name = "M10", major_mm = 10.0, pitch_mm = 1.5},
	{name = "M12", major_mm = 12.0, pitch_mm = 1.75},
	{name = "M16", major_mm = 16.0, pitch_mm = 2.0},
}

// Tooth geometry in units of the axial pitch (ISO 68-1 60 degree basic profile):
// flat crest 1/8 p centred on phase 0, then two flanks of 5/16 p each, then the
// flat root that fills the remaining 1/4 p. Tooth half width = 3/8 p.
THREAD_CREST_HALF :: 0.0625 // 1/16 p
THREAD_TOOTH_HALF :: 0.375 // 3/8 p
THREAD_ROWS_PER_PITCH :: 8 // axial rows per thread turn
THREAD_MIN_SEGS_PER_TURN :: 12
THREAD_DEPTH_FRACTION :: 0.625 // 5/8 H radial depth of the basic profile

// Hard budget guards: tessellation parameters arrive from scripts/MCP payloads, so
// they are capped *before* any allocation to keep a hostile request from asking for
// an OOM-sized (or int-overflowing) grid.
THREAD_MAX_SEGS_PER_TURN :: 1024
THREAD_MAX_TURNS :: 1024 // thread turns along the shaft (length / pitch)
THREAD_MAX_ROWS :: 256 * 1024 // axial rings, 4x THREAD_MAX_TURNS * THREAD_ROWS_PER_PITCH
THREAD_MAX_VERTS :: 8_000_000
THREAD_MAX_TRIS :: 16_000_000
THREAD_COORD_LIMIT_MM :: 1.0e6

// True only for finite mm values (neither NaN nor +/-Inf).
thread_finite :: #force_inline proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

// ISO 68-1 fundamental triangle height H = p * sqrt(3) / 2.
thread_fundamental_height :: proc(pitch_mm: f64) -> f64 {
	return pitch_mm * math.sqrt(3.0) * 0.5
}

// Basic minor radius: r_major - 5/8 H.
thread_minor_radius :: proc(major_d_mm, pitch_mm: f64) -> f64 {
	return major_d_mm * 0.5 - THREAD_DEPTH_FRACTION * thread_fundamental_height(pitch_mm)
}

thread_smoothstep :: proc(x: f64) -> f64 {
	t := clamp(x, 0.0, 1.0)
	return t * t * (3.0 - 2.0 * t)
}

// Radial height of the trapezoidal tooth at a normalized axial phase in
// [-0.5, 0.5]; flat crest, linear flanks, flat root (C0 continuous).
thread_tooth_radius :: proc(phase: f64, r_major, r_minor: f64) -> f64 {
	a := min(abs(phase), 0.5)
	if a <= THREAD_CREST_HALF {
		return r_major
	}
	if a >= THREAD_TOOTH_HALF {
		return r_minor
	}
	s := (a - THREAD_CREST_HALF) / (THREAD_TOOTH_HALF - THREAD_CREST_HALF)
	return r_major + (r_minor - r_major) * s
}

// Helical radius field. The tooth phase advances with (z - theta * p / 2pi) so the
// thread is right handed; both ends blend smoothly into a plain cylinder ring so
// the flat end caps share their boundary vertices exactly.
thread_radius :: proc(theta: f64, z: f64, r_major, r_minor, pitch_mm, length_mm, band_mm: f64) -> f64 {
	turns := z / pitch_mm - theta / (2.0 * math.PI)
	phase := turns - math.floor(turns)
	if phase > 0.5 {
		phase -= 1.0
	}
	tooth := thread_tooth_radius(phase, r_major, r_minor)
	blend := thread_smoothstep(z / band_mm) * thread_smoothstep((length_mm - z) / band_mm)
	return r_major + (tooth - r_major) * blend
}

// make_threaded_shaft_mesh builds an indexed cylindrical-helical grid solid
// (side wall + bottom/top center-fan caps) for a metric bolt shaft threaded
// over its full length. The mesh is outward CCW and strictly watertight.
make_threaded_shaft_mesh :: proc(
	doc: ^ir.Document,
	label: string,
	major_d_mm: f64,
	pitch_mm: f64,
	length_mm: f64,
	segs_per_turn := 32,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	if doc == nil {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, message = "threaded shaft requires an initialized ir.Document",
		}
	}
	// 1. Reject non-finite inputs before any arithmetic can turn them into NaN radii.
	if !thread_finite(major_d_mm) || !thread_finite(pitch_mm) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = major_d_mm, message = "thread major diameter and pitch must be finite mm values",
		}
	}
	if !thread_finite(length_mm) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range, measured = length_mm, message = "threaded shaft length must be a finite mm value",
		}
	}
	if !(major_d_mm > 0) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = major_d_mm,
			limit    = 0,
			message  = "thread major diameter must be > 0 mm",
		}
	}
	if !(pitch_mm > 0) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = pitch_mm,
			limit    = 0,
			message  = "thread pitch must be > 0 mm",
		}
	}
	if !(pitch_mm < major_d_mm * 0.5) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = pitch_mm,
			limit    = major_d_mm * 0.5,
			message  = "thread pitch must be < half the major diameter, pick a finer ISO 261 series",
		}
	}
	// A thread shorter than one full pitch has no resolvable tooth flank; refuse
	// rather than emitting a degenerate helix that cannot close.
	if !(length_mm >= pitch_mm) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = length_mm,
			limit    = pitch_mm,
			message  = "threaded shaft length must be at least one full pitch (partial turns are not supported)",
		}
	}
	reach := max(major_d_mm * 0.5, length_mm)
	if reach > THREAD_COORD_LIMIT_MM {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = reach,
			limit    = THREAD_COORD_LIMIT_MM,
			message  = "threaded shaft exceeds the 1e6 mm f32/quantizer limit; reduce major_d_mm or length_mm",
		}
	}
	if !(pitch_mm > 1.0e-6 * reach) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = pitch_mm,
			limit    = 1.0e-6 * reach,
			message  = "thread pitch is below f32 resolution at this shaft size; increase pitch_mm or shorten length_mm",
		}
	}
	if segs_per_turn < THREAD_MIN_SEGS_PER_TURN {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = f64(segs_per_turn),
			limit    = f64(THREAD_MIN_SEGS_PER_TURN),
			message  = "thread needs at least 12 segments per turn to resolve the helix",
		}
	}
	if segs_per_turn > THREAD_MAX_SEGS_PER_TURN {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = f64(segs_per_turn),
			limit    = f64(THREAD_MAX_SEGS_PER_TURN),
			message  = "thread segments per turn exceeds the tessellation budget, reduce segs_per_turn",
		}
	}
	r_major := major_d_mm * 0.5
	r_minor := thread_minor_radius(major_d_mm, pitch_mm)
	if !thread_finite(r_minor) || !(r_minor > 0) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = r_minor,
			limit    = 0,
			message  = "ISO 68-1 minor radius collapsed to <= 0 mm, the pitch is too coarse for this diameter",
		}
	}
	if !(r_minor < r_major) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = r_minor,
			limit    = r_major,
			message  = "thread minor radius must be smaller than the major radius, the tooth profile collapsed",
		}
	}

	// 2. Derive and budget the grid in f64 first so no int cast can overflow.
	turns := length_mm / pitch_mm
	if !(turns <= THREAD_MAX_TURNS) {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = turns,
			limit    = f64(THREAD_MAX_TURNS),
			message  = "threaded shaft spans more turns than the tessellation budget, increase the pitch or shorten the length",
		}
	}
	row_steps := max(1, int(math.ceil(turns * f64(THREAD_ROWS_PER_PITCH))))
	if row_steps > THREAD_MAX_ROWS {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = f64(row_steps),
			limit    = f64(THREAD_MAX_ROWS),
			message  = "threaded shaft needs more axial rows than the tessellation budget allows",
		}
	}

	cols := segs_per_turn
	rows := row_steps + 1
	// Exact topology counts: one ring of `cols` vertices per row plus two cap centers,
	// two triangles per wall quad plus a `cols` fan for each flat end cap.
	vertex_count := rows * cols + 2
	tri_count := 2 * (rows - 1) * cols + 2 * cols
	if vertex_count > THREAD_MAX_VERTS || tri_count > THREAD_MAX_TRIS {
		return {}, 0, ir.Eval_Error{
			kind = .Param_Out_Of_Range,
			measured = f64(vertex_count),
			limit    = f64(THREAD_MAX_VERTS),
			message  = "threaded shaft tessellation exceeds the vertex/triangle budget, reduce segs_per_turn or the length",
		}
	}

	band_mm := min(pitch_mm, length_mm * 0.5)
	dtheta := 2.0 * math.PI / f64(cols)

	// 3. Pre-size every array to its exact final length (no growth, no reallocation).
	m.allocator = allocator
	m.vx = make([]f32, vertex_count, allocator)
	m.vy = make([]f32, vertex_count, allocator)
	m.vz = make([]f32, vertex_count, allocator)
	m.idx = make([]u32, 3 * tri_count, allocator)
	if len(m.vx) != vertex_count || len(m.vy) != vertex_count || len(m.vz) != vertex_count || len(m.idx) != 3 * tri_count {
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid,
			message = "threaded shaft vertex/index buffers could not be allocated at the requested size",
		}
	}

	// 4. Per-column trig table: cos/sin are column invariants, hoisted out of the
	// row loop so each vertex costs one multiply instead of two transcendentals.
	cos_tab := make([]f64, cols, context.temp_allocator)
	sin_tab := make([]f64, cols, context.temp_allocator)
	for c in 0 ..< cols {
		t := dtheta * f64(c)
		cos_tab[c] = math.cos(t)
		sin_tab[c] = math.sin(t)
	}

	v := 0
	z_step := length_mm / f64(row_steps)
	for i in 0 ..= row_steps {
		z := z_step * f64(i)
		if i == row_steps {
			z = length_mm // land the last ring exactly on the top cap, no drift from z_step
		}
		for c in 0 ..< cols {
			theta := dtheta * f64(c)
			r := thread_radius(theta, z, r_major, r_minor, pitch_mm, length_mm, band_mm)
			m.vx[v] = f32(r * cos_tab[c])
			m.vy[v] = f32(r * sin_tab[c])
			m.vz[v] = f32(z)
			v += 1
		}
	}

	bottom_center := u32(rows * cols)
	top_center := bottom_center + 1
	m.vx[v], m.vy[v], m.vz[v] = 0, 0, 0
	v += 1
	m.vx[v], m.vy[v], m.vz[v] = 0, 0, f32(length_mm)

	// Outward CCW winding: theta grows with the column index, z grows with the row.
	k := 0
	for i in 0 ..< row_steps {
		row := i * cols
		next_row := row + cols
		for c in 0 ..< cols {
			c1 := (c + 1) % cols
			a := u32(row + c)
			b := u32(row + c1)
			d := u32(next_row + c)
			e := u32(next_row + c1)
			m.idx[k], m.idx[k + 1], m.idx[k + 2] = a, b, e
			k += 3
			m.idx[k], m.idx[k + 1], m.idx[k + 2] = a, e, d
			k += 3
		}
	}
	// Caps reuse the exact boundary ring vertices so the solid stays closed: the
	// bottom fan winds against theta (-Z) and the top fan with theta (+Z).
	top_row := (rows - 1) * cols
	for c in 0 ..< cols {
		c1 := (c + 1) % cols
		m.idx[k], m.idx[k + 1], m.idx[k + 2] = bottom_center, u32(c1), u32(c)
		k += 3
		m.idx[k], m.idx[k + 1], m.idx[k + 2] = top_center, u32(top_row + c), u32(top_row + c1)
		k += 3
	}

	mesh.mesh_compute_derived(&m)
	_ = mesh.mesh_check_watertight(&m)
	if !m.watertight || !(m.volume_mm3 > 0) || !thread_finite(m.volume_mm3) || !thread_finite(m.surface_area_mm2) {
		mesh.mesh_destroy(&m)
		return {}, 0, ir.Eval_Error{
			kind = .Topology_Invalid,
			message = "threaded shaft failed closure or volume checks, raise segments per turn or check the pitch",
		}
	}

	fid = ir.document_add_feature(doc, label, .Sweep, {
		major_d_mm,
		pitch_mm,
		length_mm,
		f64(segs_per_turn),
		0,
		0,
	})
	profile_record_faces(doc, fid, cols, true)
	return m, fid, {}
}
