package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"

import "hwcad:mesh"

// Role: Pure-Odin FDM layer toolpath length, filament/time estimator, and minimal RepRap-flavoured
//       ASCII G-code emitter driven entirely by the existing polygon slicer.
// Wiring: mesh.Tri_Mesh -> slice_stack_z (src/brep/slice.odin) -> closed Slice_Result loops ->
//         perimeter lengths + rectilinear scanline infill -> Toolpath_Stats / gcode string.
// Note:   Every transient buffer is owned by the caller-supplied allocator and freed before return,
//         so a tracking allocator sees zero leaks. Config values are validated (never patched
//         silently: out-of-range geometry, feeds, and temperatures are rejected) and only then
//         normalized (infill clamped to 0..1, perimeters to 1..TOOLPATH_MAX_PERIMETERS, heater
//         setpoints to a printable window, density to >= 0).

// Conservative inner-wall factor: inner perimeters are modelled at exactly the outer loop length
// (factor 1.0) so the estimate can only over-report material, never go negative or optimistic.
TOOLPATH_INNER_PERIMETER_SCALE :: f64(1.0)

// Lower bound for the infill spacing divisor; also keeps `nozzle_d / ratio` finite at ratio == 0.
TOOLPATH_MIN_INFILL_RATIO :: f64(0.01)

// Per-layer scanline cap. A pathological ratio/geometry pair widens the spacing instead of
// allocating millions of segments, so runtime stays bounded and deterministic.
TOOLPATH_MAX_SCANLINES_PER_LAYER :: 8192

// Hard cap on the requested layer count. A tiny `layer_height_mm` on a tall part would otherwise
// ask slice_stack_z for a multi-gigabyte Slice_Result array before any geometry is even read, so
// the request is rejected up front instead of becoming an allocation DoS.
TOOLPATH_MAX_LAYERS :: 10_000

// Straight-line bound on the emitted program: layer-change header, the Z move, and one infill stroke
// per layer (the wall passes are added separately, once per perimeter).
TOOLPATH_GCODE_BYTES_PER_LAYER :: 512
// One closed wall pass: a quantized loop is ~100 points at 3 decimals, ~35 bytes per move.
TOOLPATH_GCODE_BYTES_PER_WALL :: 3_584
TOOLPATH_GCODE_MIN_CAPACITY :: 4096
TOOLPATH_GCODE_MAX_CAPACITY :: 1 << 20

// Sane physical envelopes. Anything outside is rejected up front instead of being formatted into
// the program: a 1e300 nozzle/filament diameter squares to Inf, which would turn the filament
// cross-section, the E word, and every derived length into NaN/Inf G-code.
TOOLPATH_MAX_LAYER_HEIGHT_MM :: f64(100.0)
TOOLPATH_MAX_TOOL_MM :: f64(10.0)
TOOLPATH_MAX_SPEED_MM_S :: f64(10_000.0)
TOOLPATH_MAX_DENSITY_G_CM3 :: f64(100.0)

	// Lower bounds reject denormal/absurd geometry up front (a 1e-300 mm layer is sub-atomic, not a
	// print setting): layer height 0.01 mm, nozzle 0.05 mm, filament 0.1 mm.
	TOOLPATH_MIN_LAYER_HEIGHT_MM :: f64(0.01)
	TOOLPATH_MIN_NOZZLE_D_MM :: f64(0.05)
	TOOLPATH_MIN_FILAMENT_D_MM :: f64(0.1)

	// Z-only rapids (`G0 Z...`) are capped at 10 mm/s. Running them at the full XY travel feed (e.g.
	// 150 mm/s) makes stepper-driven Z axes skip steps on real printers, so every Z move uses at most
	// this feed while XY travels keep `travel_feed`.
	TOOLPATH_DEFAULT_Z_FEED_MMPM :: f64(600.0)

// Wall passes and heater setpoints are normalized (not rejected) into these windows so a caller
// cannot turn `perimeters = 10^9` into an effectively unbounded emit loop, or `M104 S-40` into an
// invalid program.
TOOLPATH_MAX_PERIMETERS :: 64
TOOLPATH_MAX_BED_TEMP_C :: 150
TOOLPATH_MAX_NOZZLE_TEMP_C :: 350
	// Negative heater setpoints are rejected by toolpath_config_sane; 0 is accepted (cold extrusion)
	// and flagged with a comment in the emitted program.

// Initial stroke-list capacity: kept in both modes so the measure-only pass never regrows the
// buffer on the first layer (the strokes are needed for travel parity even when nothing is written).
TOOLPATH_INFILL_SEGMENT_CAPACITY :: 256

// G-code feed rates are millimetres per minute.
TOOLPATH_SECONDS_PER_MINUTE :: f64(60.0)

Toolpath_Config :: struct {
	layer_height_mm:        f64, // Slicing plane spacing (mm), validated to [0.01, 100].
	nozzle_d_mm:            f64, // Extrusion width and nozzle diameter (mm), validated to [0.05, 10].
	filament_d_mm:          f64, // Feedstock filament diameter (mm), validated to [0.1, 10].
	material_density_g_cm3: f64, // Bulk density of the extruded plastic (g/cm3), clamped to 0 .. 100.
	infill_ratio:           f64, // 0 .. 1, clamped. 0 disables infill entirely.
	perimeters:             int, // Closed wall passes per layer, clamped to 1 .. 64.
	print_speed_mm_s:       f64, // Extrusion feed rate (mm/s), validated to (0, 10_000].
	travel_speed_mm_s:      f64, // Non-extruding feed rate (mm/s), validated to (0, 10_000].
	bed_temp_c:             int, // Heated bed setpoint (C), validated >= 0, clamped to <= 150.
	nozzle_temp_c:          int, // Hotend setpoint (C), validated >= 0, clamped to <= 350. 0 means cold.
}

DEFAULT_TOOLPATH_CONFIG :: Toolpath_Config{
	layer_height_mm        = 0.2,
	nozzle_d_mm            = 0.4,
	filament_d_mm          = 1.75,
	material_density_g_cm3 = 1.24, // PLA
	infill_ratio           = 0.20,
	perimeters             = 2,
	print_speed_mm_s       = 60.0,
	travel_speed_mm_s      = 150.0,
	bed_temp_c             = 60,
	nozzle_temp_c          = 210,
}

Toolpath_Stats :: struct {
	layer_count:      int, // Sliced layers, including layers that produced no contours.
	perimeter_len_mm: f64, // Sum of closed wall loops x perimeters.
	infill_len_mm:    f64, // Rectilinear scanline length inside the walls and outside the holes.
	travel_len_mm:    f64, // Inter-loop, inter-pass, and layer-to-layer (Z included) travel.
	extruded_vol_mm3: f64, // (perimeter + infill) * nozzle_d * layer_height.
	filament_len_mm:  f64, // extruded_vol / filament cross-section.
	filament_mass_g:  f64, // extruded_vol in cm3 * material density.
	estimated_time_s: f64, // extrusion / print speed + travel / travel speed.
}

// One rectilinear infill stroke in layer XY millimetres.
Toolpath_Segment :: struct {
	a: [2]f64,
	b: [2]f64,
}

toolpath_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

toolpath_distance3 :: proc(a, b: [3]f64) -> f64 {
	dx := b[0] - a[0]
	dy := b[1] - a[1]
	dz := b[2] - a[2]
	return math.sqrt(dx*dx + dy*dy + dz*dz)
}

// Reject caller input before any slicing so a zero feed rate can never divide into the estimate and
// an oversized tool/feed can never overflow the filament cross-section into Inf.
toolpath_config_sane :: proc(cfg: Toolpath_Config) -> bool {
	positive := [5]f64{
		cfg.layer_height_mm,
		cfg.nozzle_d_mm,
		cfg.filament_d_mm,
		cfg.print_speed_mm_s,
		cfg.travel_speed_mm_s,
	}
	lower := [5]f64{
		TOOLPATH_MIN_LAYER_HEIGHT_MM,
		TOOLPATH_MIN_NOZZLE_D_MM,
		TOOLPATH_MIN_FILAMENT_D_MM,
		0.0,
		0.0,
	}
	upper := [5]f64{
		TOOLPATH_MAX_LAYER_HEIGHT_MM,
		TOOLPATH_MAX_TOOL_MM,
		TOOLPATH_MAX_TOOL_MM,
		TOOLPATH_MAX_SPEED_MM_S,
		TOOLPATH_MAX_SPEED_MM_S,
	}
	for v, i in positive {
		if !toolpath_finite(v) || !(v > lower[i]) || v > upper[i] {
			return false
		}
	}
	if cfg.bed_temp_c < 0 || cfg.nozzle_temp_c < 0 {
		return false // Negative heater setpoints are never valid G-code.
	}
	return toolpath_finite(cfg.infill_ratio) && toolpath_finite(cfg.material_density_g_cm3)
}

// Clamp the ranges that stay meaningful instead of failing: 0..1 infill, 1..64 perimeters, a
// non-negative bounded density (a negative density would otherwise produce negative filament mass,
// an Inf one a NaN mass), and heater setpoints already validated as non-negative, capped at the
// printable maximum.
toolpath_config_normalize :: proc(cfg: Toolpath_Config) -> Toolpath_Config {
	c := cfg
	c.infill_ratio = clamp(c.infill_ratio, 0.0, 1.0)
	if c.perimeters < 1 {
		c.perimeters = 1
	}
	if c.perimeters > TOOLPATH_MAX_PERIMETERS {
		c.perimeters = TOOLPATH_MAX_PERIMETERS
	}
	c.material_density_g_cm3 = clamp(c.material_density_g_cm3, 0.0, TOOLPATH_MAX_DENSITY_G_CM3)
	c.bed_temp_c = clamp(c.bed_temp_c, 0, TOOLPATH_MAX_BED_TEMP_C)
	c.nozzle_temp_c = clamp(c.nozzle_temp_c, 0, TOOLPATH_MAX_NOZZLE_TEMP_C)
	return c
}

// Slice results own their contour memory: release each layer with the same allocator, then the stack.
toolpath_layer_stack_destroy :: proc(stack: []Slice_Result, allocator: mem.Allocator) {
	for &layer in stack {
		slice_result_destroy(&layer)
	}
	delete(stack, allocator)
}

// Slice loops repeat their first point; close defensively so a caller-shaped loop still measures.
toolpath_loop_length_mm :: proc(loop: [][2]f64) -> f64 {
	n := len(loop)
	if n < 2 {
		return 0
	}
	total: f64
	for i in 1 ..< n {
		a, b := loop[i - 1], loop[i]
		total += math.hypot(b[0] - a[0], b[1] - a[1])
	}
	first, last := loop[0], loop[n - 1]
	if first != last {
		total += math.hypot(first[0] - last[0], first[1] - last[1])
	}
	return total
}

toolpath_loops_bounds :: proc(loops: [][][2]f64) -> (lo: [2]f64, hi: [2]f64, ok: bool) {
	first := true
	for loop in loops {
		for p in loop {
			if !toolpath_finite(p[0]) || !toolpath_finite(p[1]) {
				return {}, {}, false
			}
			if first {
				lo, hi = p, p
				first = false
				continue
			}
			lo[0] = min(lo[0], p[0])
			lo[1] = min(lo[1], p[1])
			hi[0] = max(hi[0], p[0])
			hi[1] = max(hi[1], p[1])
		}
	}
	return lo, hi, !first
}

toolpath_sort_f64 :: proc(values: []f64) {
	// Shell sort with a halving gap sequence: strictly in place, allocation-free, and ~O(n^1.3) on
	// the long crossing lists a dense layer produces, where plain insertion sort degrades to O(n^2).
	// The final gap is 1, so the result is fully ordered (equal crossings are interchangeable, so the
	// output stays deterministic).
	n := len(values)
	for gap := n / 2; gap > 0; gap /= 2 {
		for i in gap ..< n {
			v := values[i]
			j := i
			for j >= gap && values[j - gap] > v {
				values[j] = values[j - gap]
				j -= gap
			}
			values[j] = v
		}
	}
}

// One loop edge projected onto the current scanline frame: `ac`/`bc` are the endpoints on the scan
// axis (the constant coordinate of each scanline) and `ap`/`bp` the crossing coordinate on the other
// axis. Precomputing this once per layer removes the modulo, loop indexing, and horizontal-edge test
// from the per-scanline inner loop.
Toolpath_Sweep_Edge :: struct {
	ac:   f64,
	bc:   f64,
	ap:   f64,
	bp:   f64,
	cmin: f64,
	cmax: f64,
}

// Even-odd scanline fill: intersect the sweep line with every loop edge, sort the crossings, and
// pair them (0-1, 2-3, ...). Parity already excludes holes, so the strokes stay inside the walls and
// out of every bore. Even layers sweep along X, odd layers along Y, and every other scanline is
// reversed so consecutive strokes zig-zag instead of jumping back to the same side.
toolpath_layer_infill :: proc(
	loops: [][][2]f64,
	layer_index: int,
	spacing_mm: f64,
	segments: ^[dynamic]Toolpath_Segment,
	crossings: ^[dynamic]f64,
	edges_buf: ^[dynamic]Toolpath_Sweep_Edge = nil,
) -> (total_mm: f64, ok: bool) {
	if crossings == nil || !(spacing_mm > 0) || !toolpath_finite(spacing_mm) {
		return 0, false
	}
	lo, hi, bounded := toolpath_loops_bounds(loops)
	if !bounded {
		return 0, false
	}
	along_x := layer_index % 2 == 0
	axis := along_x ? 1 : 0 // Constant coordinate of each scanline.
	span := hi[axis] - lo[axis]
	if !(span > 0) || !toolpath_finite(span) {
		return 0, true // Degenerate (zero-thickness) layer: no infill to place.
	}
	// One crossing per loop vertex is a hard upper bound, so the scratch buffer is sized once for the
	// whole layer instead of regrowing scanline by scanline.
	edges := 0
	for loop in loops {
		if len(loop) >= 2 {
			edges += len(loop)
		}
	}
	reserve(crossings, edges)
	// Reuse caller-supplied edge scratch across layers when available to avoid per-layer heap churn.
	local_edges: [dynamic]Toolpath_Sweep_Edge
	edge_scratch := edges_buf
	if edge_scratch == nil {
		scratch_alloc := crossings.allocator
		if scratch_alloc.procedure == nil {
			scratch_alloc = context.allocator // Caller passed a zero-initialized stack array.
		}
		local_edges = make([dynamic]Toolpath_Sweep_Edge, 0, edges, scratch_alloc)
		edge_scratch = &local_edges
	} else {
		clear(edge_scratch)
		reserve(edge_scratch, edges)
	}
	defer delete(local_edges)
	for loop in loops {
		n := len(loop)
		if n < 2 {
			continue
		}
		for i in 0 ..< n {
			a := loop[i]
			b := loop[(i + 1) % n]
			ac, bc := a[axis], b[axis]
			if ac == bc {
				continue // Horizontal edge: never crosses a scanline.
			}
			append(edge_scratch, Toolpath_Sweep_Edge{
				ac = ac, bc = bc, ap = a[1 - axis], bp = b[1 - axis],
				cmin = min(ac, bc), cmax = max(ac, bc),
			})
		}
	}
	// Stroke count: one scanline per `spacing_mm` of span, widened only when the cap is hit so a
	// pathological spacing cannot ask for millions of passes. The ratio is clamped in f64 *before*
	// the int cast: converting an infinite/out-of-range float to int is undefined.
	ratio := span / spacing_mm
	if !toolpath_finite(ratio) {
		ratio = f64(TOOLPATH_MAX_SCANLINES_PER_LAYER)
	}
	count := int(clamp(math.floor(ratio), 1.0, f64(TOOLPATH_MAX_SCANLINES_PER_LAYER)))
	// Distribute the strokes uniformly over the span: every centre stays strictly inside (lo, hi), so
	// no pass is emitted outside the part, and the far edge is still reached when the cap widens the
	// step (the final pass is never dropped).
	step := span / f64(count)
	if segments != nil {
		reserve(segments, min(count * max(1, min(edges / 2, 64)), count + 4096))
	}
	for k in 0 ..< count {
		c := lo[axis] + (f64(k) + 0.5) * step
		clear(crossings)
		for &e in edge_scratch^ {
			if c < e.cmin || c > e.cmax {
				continue
			}
			// Half-open test: a vertex lying exactly on the scanline is counted once.
			if (e.ac > c) == (e.bc > c) {
				continue
			}
			t := (c - e.ac) / (e.bc - e.ac)
			append(crossings, e.ap + t * (e.bp - e.ap))
		}
		xs := crossings^
		crossing_count := len(xs)
		if crossing_count < 2 {
			continue
		}
		toolpath_sort_f64(xs[:])
		for i := 0; i + 1 < crossing_count; i += 2 {
			s0, s1 := xs[i], xs[i + 1]
			// Serpentine: reverse every odd scanline so the head finishes where the next stroke
			// starts, and the layer is laid down as one continuous zig-zag.
			if k % 2 == 1 {
				s0, s1 = s1, s0
			}
			run := math.abs(s1 - s0)
			if !(run > 0) || !toolpath_finite(run) {
				continue
			}
			total_mm += run
			if segments != nil {
				if along_x {
					append(segments, Toolpath_Segment{a = {s0, c}, b = {s1, c}})
				} else {
					append(segments, Toolpath_Segment{a = {c, s0}, b = {c, s1}})
				}
			}
		}
	}
	return total_mm, true
}

toolpath_gcode_extrude :: proc(
	sb: ^strings.Builder,
	from: [2]f64,
	to: [2]f64,
	e_per_mm: f64,
	feed_mm_min: f64,
	e_total: ^f64,
) {
	if sb == nil || e_total == nil {
		return
	}
	run := math.hypot(to[0] - from[0], to[1] - from[1])
	if !(run > 0) || !toolpath_finite(run) {
		return // Zero-length moves would repeat E and break monotonic absolute extrusion.
	}
	// Never let an unvalidated multiplier or endpoint reach the program as `Enan` / `Xinf` / `Finf`.
	if !(e_per_mm > 0) || !toolpath_finite(e_per_mm) || !(feed_mm_min > 0) || !toolpath_finite(feed_mm_min) {
		return
	}
	if !toolpath_finite(to[0]) || !toolpath_finite(to[1]) {
		return
	}
	next_e := e_total^ + run * e_per_mm
	if !toolpath_finite(next_e) || next_e < e_total^ {
		return // Absolute extrusion must stay finite and monotonic.
	}
	e_total^ = next_e
	fmt.sbprintf(sb, "G1 X%.3f Y%.3f E%.5f F%.1f\n", to[0], to[1], e_total^, feed_mm_min)
}

// Shared engine: one slicing pass that either just measures (`sb == nil`) or also writes G-code.
toolpath_run :: proc(
	m: ^mesh.Tri_Mesh,
	c: Toolpath_Config,
	allocator: mem.Allocator,
	sb: ^strings.Builder,
) -> (stats: Toolpath_Stats, ok: bool) {
	// Reject an absurd layer request before slicing: a sub-micron layer height on a tall part would
	// otherwise allocate a multi-gigabyte Slice_Result stack in slice_stack_z.
	bottom := f64(m.bounds_min[2])
	height := f64(m.bounds_max[2]) - bottom
	if !toolpath_finite(bottom) || !toolpath_finite(height) || !(height > 0) {
		return {}, false // A NaN/Inf bounding box must not invent a layer count or a Z frame.
	}
	if height / c.layer_height_mm > f64(TOOLPATH_MAX_LAYERS) {
		return {}, false
	}
	stack := slice_stack_z(m, c.layer_height_mm, allocator)
	if stack == nil {
		return {}, false
	}
	defer toolpath_layer_stack_destroy(stack, allocator)
	stats.layer_count = len(stack)

	spacing: f64
	if c.infill_ratio > 0 {
		spacing = c.nozzle_d_mm / max(c.infill_ratio, TOOLPATH_MIN_INFILL_RATIO)
	}
	filament_area := math.PI * (c.filament_d_mm * 0.5) * (c.filament_d_mm * 0.5)
	e_per_mm: f64
	if filament_area > 0 {
		e_per_mm = c.nozzle_d_mm * c.layer_height_mm / filament_area
	}
	print_feed := c.print_speed_mm_s * TOOLPATH_SECONDS_PER_MINUTE
	travel_feed := c.travel_speed_mm_s * TOOLPATH_SECONDS_PER_MINUTE
	// Z-only rapids are capped so the Z axis never runs at the full XY travel feed.
	z_feed := min(travel_feed, TOOLPATH_DEFAULT_Z_FEED_MMPM)

	crossings := make([dynamic]f64, 0, 64, allocator)
	defer delete(crossings)
	// The stroke list is kept in both modes: measure and emit must agree on the travel between
	// consecutive infill strokes, so the endpoints have to exist even when nothing is written.
	segments := make([dynamic]Toolpath_Segment, 0, TOOLPATH_INFILL_SEGMENT_CAPACITY, allocator)
	defer delete(segments)
	edge_scratch := make([dynamic]Toolpath_Sweep_Edge, 0, 64, allocator)
	defer delete(edge_scratch)

	e_total: f64
	last: [3]f64
	have_last: bool
	// The whole program is emitted in the bed-shifted frame (lowest vertex on Z=0) and every layer is
	// half a layer above its slice plane, so both offsets are hoisted out of the layer loop.
	z_shift := -bottom
	half_layer := c.layer_height_mm * 0.5
	for layer_index in 0 ..< len(stack) {
		layer := &stack[layer_index]
		if len(layer.loops) == 0 {
			continue
		}
		// slice_stack_z cuts at mid-planes `bottom + (k + 0.5) * lh`, so layer k physically occupies
		// `[k * lh, (k + 1) * lh]` and its centre is one full layer above the slice plane.
		bed_z := layer.z_mm + z_shift + half_layer
		if !toolpath_finite(bed_z) {
			return {}, false // Never emit `G0 Znan` even if a slice plane came back non-finite.
		}
		if sb != nil {
			fmt.sbprintf(sb, ";LAYER_CHANGE\n;Z:%.3f\nG0 Z%.3f F%.1f\n", bed_z, bed_z, z_feed)
		}
		for loop in layer.loops {
			if len(loop) < 2 {
				continue // A stray single point cannot be travelled to or extruded along.
			}
			loop_len := toolpath_loop_length_mm(loop) * TOOLPATH_INNER_PERIMETER_SCALE
			stats.perimeter_len_mm += loop_len * f64(c.perimeters)
			// Repeated wall passes restart at the loop seam; the head is already there, so the
			// extra travel is exactly zero and no inflated distance is added.
			for pass := 0; pass < c.perimeters; pass += 1 {
				start := loop[0]
				if !toolpath_finite(start[0]) || !toolpath_finite(start[1]) {
					continue
				}
				seam := [3]f64{start[0], start[1], bed_z}
				needs_move := true
				if have_last {
					stats.travel_len_mm += toolpath_distance3(last, seam)
					needs_move = last[0] != seam[0] || last[1] != seam[1]
				}
				have_last = true
				last = seam
				if sb == nil {
					continue
				}
				if needs_move {
					fmt.sbprintf(sb, "G0 X%.3f Y%.3f F%.1f\n", start[0], start[1], travel_feed)
				}
				at := start
				for i in 1 ..< len(loop) {
					to := loop[i]
					toolpath_gcode_extrude(sb, at, to, e_per_mm, print_feed, &e_total)
					at = to
				}
				if at != start {
					toolpath_gcode_extrude(sb, at, start, e_per_mm, print_feed, &e_total)
					at = start
				}
				last = {at[0], at[1], bed_z}
			}
		}
		if c.infill_ratio > 0 {
			clear(&segments)
			infill, infill_ok := toolpath_layer_infill(layer.loops, layer_index, spacing, &segments, &crossings, &edge_scratch)
			if !infill_ok {
				return {}, false
			}
			stats.infill_len_mm += infill
			for &seg in segments {
				// Travel is accumulated in both modes so measure and emit report the same number.
				stroke := [3]f64{seg.a[0], seg.a[1], bed_z}
				needs_move := true
				if have_last {
					stats.travel_len_mm += toolpath_distance3(last, stroke)
					needs_move = last[0] != stroke[0] || last[1] != stroke[1]
				}
				have_last = true
				last = {seg.b[0], seg.b[1], bed_z}
				if sb == nil {
					continue
				}
				if needs_move {
					fmt.sbprintf(sb, "G0 X%.3f Y%.3f F%.1f\n", seg.a[0], seg.a[1], travel_feed)
				}
				toolpath_gcode_extrude(sb, seg.a, seg.b, e_per_mm, print_feed, &e_total)
			}
		}
	}

	extrude_len := stats.perimeter_len_mm + stats.infill_len_mm
	stats.extruded_vol_mm3 = extrude_len * c.nozzle_d_mm * c.layer_height_mm
	if filament_area > 0 {
		stats.filament_len_mm = stats.extruded_vol_mm3 / filament_area
	}
	stats.filament_mass_g = stats.extruded_vol_mm3 * 1e-3 * c.material_density_g_cm3
	stats.estimated_time_s = extrude_len / c.print_speed_mm_s + stats.travel_len_mm / c.travel_speed_mm_s
	if !toolpath_stats_finite(stats) {
		return {}, false
	}
	return stats, true
}

toolpath_stats_finite :: proc(stats: Toolpath_Stats) -> bool {
	values := [7]f64{
		stats.perimeter_len_mm,
		stats.infill_len_mm,
		stats.travel_len_mm,
		stats.extruded_vol_mm3,
		stats.filament_len_mm,
		stats.filament_mass_g,
		stats.estimated_time_s,
	}
	for v in values {
		if !toolpath_finite(v) || v < 0 {
			return false
		}
	}
	return true
}

// Measure only: one slicing pass, no string building. The numbers are byte-identical to
// toolpath_emit_gcode because both modes walk the same stroke list.
toolpath_estimate :: proc(
	m: ^mesh.Tri_Mesh,
	cfg := DEFAULT_TOOLPATH_CONFIG,
	allocator := context.allocator,
) -> (stats: Toolpath_Stats, ok: bool) {
	if m == nil || m.tri_count == 0 || !toolpath_config_sane(cfg) {
		return {}, false
	}
	c := toolpath_config_normalize(cfg)
	return toolpath_run(m, c, allocator, nil)
}

// Emit a minimal but valid Marlin/Bambu-readable program plus the same statistics.
toolpath_emit_gcode :: proc(
	m: ^mesh.Tri_Mesh,
	cfg := DEFAULT_TOOLPATH_CONFIG,
	allocator := context.allocator,
) -> (gcode: string, stats: Toolpath_Stats, ok: bool) {
	if m == nil || m.tri_count == 0 || !toolpath_config_sane(cfg) {
		return "", {}, false
	}
	c := toolpath_config_normalize(cfg)
	bottom := f64(m.bounds_min[2])
	z_shift := -bottom
	// Modest pre-size from the expected layer count and wall passes so the builder rarely regrows;
	// the exact layer count is only known after slicing, so this stays a heuristic and is clamped
	// hard (a huge pre-allocation would itself be a memory DoS).
	height := f64(m.bounds_max[2]) - bottom
	expected_layers := 1
	if toolpath_finite(height) && height > 0 {
		// Clamp before the int cast so an extreme height/layer ratio cannot overflow.
		ratio := height / c.layer_height_mm
		if toolpath_finite(ratio) && ratio > 0 {
			expected_layers = int(clamp(ratio, 1.0, f64(TOOLPATH_MAX_LAYERS))) + 1
		}
	}
	bytes_per_layer := TOOLPATH_GCODE_BYTES_PER_LAYER + c.perimeters * TOOLPATH_GCODE_BYTES_PER_WALL
	capacity := expected_layers * bytes_per_layer
	capacity = clamp(capacity, TOOLPATH_GCODE_MIN_CAPACITY, TOOLPATH_GCODE_MAX_CAPACITY)
	sb := strings.builder_make_len_cap(0, capacity, allocator)

	strings.write_string(&sb, "; hw_cad FDM toolpath\n")
	fmt.sbprintf(&sb, "; layer_height=%.4f nozzle_d=%.3f filament_d=%.3f\n", c.layer_height_mm, c.nozzle_d_mm, c.filament_d_mm)
	fmt.sbprintf(&sb, "; infill=%.3f perimeters=%d density=%.3f g_cm3\n", c.infill_ratio, c.perimeters, c.material_density_g_cm3)
	fmt.sbprintf(&sb, "; print=%.1f mm_s travel=%.1f mm_s\n", c.print_speed_mm_s, c.travel_speed_mm_s)
	if c.nozzle_temp_c == 0 {
		strings.write_string(&sb, ";WARNING: nozzle_temp_c=0 (cold extrusion) - set a hotend setpoint above 0\n")
	}
	strings.write_string(&sb, "G21\nG90\nM82\n")
	fmt.sbprintf(&sb, "M140 S%d\nM104 S%d\n", c.bed_temp_c, c.nozzle_temp_c)
	strings.write_string(&sb, "G28 X Y Z\n")
	fmt.sbprintf(&sb, "M190 S%d\nM109 S%d\n", c.bed_temp_c, c.nozzle_temp_c)
	// Reset the absolute-E origin once homing and heating are done so the first move starts at E0.
	strings.write_string(&sb, "G92 E0\n")

	run_stats, run_ok := toolpath_run(m, c, allocator, &sb)
	if !run_ok {
		strings.builder_destroy(&sb)
		return "", {}, false
	}
	stats = run_stats

	// The emitted layers live in the bed-shifted frame (lowest point on Z=0), so the final lift must
	// use the same shift or it would send the head to the original part height. It must also clear the
	// highest printed layer plane, never just the (possibly stale) bounding box.
	top_plane := f64(stats.layer_count) * c.layer_height_mm
	lift := max(f64(m.bounds_max[2]) + z_shift, top_plane) + 2.0
	if !toolpath_finite(lift) || !(lift > top_plane) {
		lift = top_plane + 2.0
	}
	// The final Z lift is Z-only too, so it uses the same capped Z feed as the layer changes.
	final_z_feed := min(c.travel_speed_mm_s * TOOLPATH_SECONDS_PER_MINUTE, TOOLPATH_DEFAULT_Z_FEED_MMPM)
	fmt.sbprintf(&sb, "G0 Z%.3f F%.1f\n", lift, final_z_feed)
	strings.write_string(&sb, "M104 S0\nM140 S0\nM84\nM30\n")
	// Ownership of the builder's buffer transfers to the caller: no clone, no double free.
	program := strings.to_string(sb)
	if len(program) == 0 {
		strings.builder_destroy(&sb)
		return "", {}, false
	}
	gcode = program
	ok = true
	return
}
