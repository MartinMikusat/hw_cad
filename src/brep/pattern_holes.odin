package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"
import poly "polygon:"

// Role: Parametric mounting plates — a bolt-circle plate and a rectangular
//       grid-hole plate — built as watertight prismatic extrusions.
// Wiring: sketch2d grid snapping plus hw_polygon union/triangulation feed
//         mesh.mesh_from_triangles directly, mirroring the cap/wall build in
//         features.odin, but without an ir.Document: the caller owns the mesh
//         and no feature or provenance record is published.

PLATE_DEFAULT_SEGS :: 24
PLATE_MIN_SEGS :: 8
PLATE_MAX_SEGS :: 128
PLATE_MAX_BOLTS :: 64
PLATE_MAX_GRID :: 32

// Beyond this the f32 vertex store and the integer polygon grid both lose
// resolution, so an oversized plate is rejected up front instead of failing with
// a misleading closure or fptosi error deep inside the extrusion.
PLATE_MAX_DIM_MM :: 1.0e4

// mesh.mesh_check_watertight quantizes vertices at 1000 per mm, so a thinner
// extrusion collapses its two caps onto the same key; keep at least two steps.
PLATE_MIN_THICK_MM :: 2.0 / 1000.0

// Both hw_polygon's triangulation and its union accept at most 65536 input
// vertices; staying at half of that leaves headroom for the union's own
// generated intersection vertices.
PLATE_MAX_VERTS :: 32768

// A clamped corner radius stays this far below half the short side so two
// corner arcs can never collapse onto the same point.
PLATE_CORNER_SLACK_MM :: 1e-3

// Mesh volume is compared against the analytic prism volume; the only drift is
// f32 vertex rounding, so 1e-4 relative is already generous.
PLATE_VOLUME_REL_TOL :: 1e-4

Bolt_Circle_Plate_Spec :: struct {
	outer_w_mm:       f64,
	outer_h_mm:       f64,
	thickness_mm:     f64,
	corner_r_mm:      f64, // 0 = sharp rectangle; clamped < min(w,h)/2
	bolt_circle_r_mm: f64,
	hole_count:       int, // 0..64
	hole_r_mm:        f64,
	center_bore_r_mm: f64, // 0 = no center bore
	start_angle_rad:  f64,
	segs:             int, // circle/corner segments (default 24, clamp 8..128)
}

Grid_Plate_Spec :: struct {
	outer_w_mm:   f64,
	outer_h_mm:   f64,
	thickness_mm: f64,
	corner_r_mm:  f64,
	cols:         int, // 1..32
	rows:         int, // 1..32
	pitch_x_mm:   f64,
	pitch_y_mm:   f64,
	hole_r_mm:    f64,
	segs:         int, // default 24, clamp 8..128
}

// plate_segs resolves the caller's segment hint: <= 0 means "use the default",
// and the result is clamped so a circle never collapses to a triangle or
// explodes the triangle count.
plate_segs :: proc(segs: int) -> int {
	requested := segs if segs > 0 else PLATE_DEFAULT_SEGS
	return min(max(requested, PLATE_MIN_SEGS), PLATE_MAX_SEGS)
}

plate_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

plate_dim_ok :: proc(v: f64) -> bool {
	return plate_finite(v) && v > 0
}

// plate_dim_bounded also rejects dimensions past PLATE_MAX_DIM_MM: those overflow
// the i64 polygon grid (and their f32 vertices lose all sub-millimetre detail).
plate_dim_bounded :: proc(v: f64) -> bool {
	return plate_dim_ok(v) && v <= PLATE_MAX_DIM_MM
}

// plate_thick_bounded keeps the extrusion tall enough for the watertightness
// quantizer to keep the two caps in separate key columns.
plate_thick_bounded :: proc(v: f64) -> bool {
	return plate_dim_bounded(v) && v >= PLATE_MIN_THICK_MM
}

// plate_ring_verts is the union input-vertex estimate for `ring_count` rings:
// the rounded outer boundary is four quarter arcs of `arc_segs` samples plus
// their tangency endpoints, so it holds 4 * (arc_segs + 1) points instead of a
// plain `segs`-gon. arc_segs is clamped to at most max(segs, 4) (see
// plate_corner_arc_segs), so its worst case is charged here.
plate_ring_verts :: proc(ring_count, segs: int) -> int {
	boundary_verts := 4 * (max(segs, 4) + 1)
	return boundary_verts + (ring_count - 1) * segs
}

// plate_vertex_budget_ok pre-flights the ring count so a plate can never trip
// hw_polygon's 65536 input-vertex limit with an opaque failure.
plate_vertex_budget_ok :: proc(ring_count, segs: int) -> bool {
	if !(ring_count > 0) || !(segs > 0) {
		return false
	}
	// Charge the real boundary ring, not a `segs`-gon: otherwise a heavily
	// filleted plate could slip past the budget and fail deep inside the union.
	return plate_ring_verts(ring_count, segs) <= PLATE_MAX_VERTS
}

// plate_corner_radius clamps a requested fillet below half the short side.
// Anything <= 0 (or a plate too small to hold a fillet) stays sharp.
plate_corner_radius :: proc(requested, w_mm, h_mm: f64) -> f64 {
	if !(requested > 0) {
		return 0
	}
	limit := min(w_mm, h_mm) * 0.5
	if !(limit > PLATE_CORNER_SLACK_MM) {
		return 0
	}
	r := min(requested, limit - PLATE_CORNER_SLACK_MM)
	// A fillet narrower than a few polygon grid cells snaps into a single column
	// and emits a degenerate quarter arc, so keep such a corner sharp.
	scale := ir.DEFAULT_TOLERANCE.polygon_scale_inv
	if scale > 0 && r < 4.0 / f64(scale) {
		return 0
	}
	return r
}

// plate_unit_circle samples the unit circle once. Every bore and bolt hole then
// only scales and translates these samples, so an N-hole plate pays for one
// sin/cos sweep instead of N (the grid pattern can hold hundreds of holes).
// Counter-clockwise samples serve material loops, clockwise ones serve holes, so
// the even-odd union keeps material on the left of every directed wall edge.
plate_unit_circle :: proc(segs: int, clockwise: bool, allocator := context.temp_allocator) -> [][2]f64 {
	sign := f64(-1) if clockwise else f64(1)
	step := sign * 2.0 * math.PI / f64(segs)
	unit := make([][2]f64, segs, allocator)
	for &p, i in unit {
		theta := step * f64(i)
		p = [2]f64{math.cos(theta), math.sin(theta)}
	}
	return unit
}

// plate_circle_loop_from_unit places the pre-sampled unit circle at `center`.
plate_circle_loop_from_unit :: proc(
	unit: [][2]f64,
	center: [2]f64,
	radius_mm: f64,
	allocator := context.temp_allocator,
) -> [][2]f64 {
	loop := make([][2]f64, len(unit), allocator)
	for &p, i in loop {
		p = [2]f64{center[0] + radius_mm * unit[i][0], center[1] + radius_mm * unit[i][1]}
	}
	return loop
}

// plate_circle_loop emits `segs` points on a circle of `radius_mm` around
// `center` for a single ring (the standoff and boss callers).
plate_circle_loop :: proc(
	center: [2]f64,
	radius_mm: f64,
	segs: int,
	clockwise: bool,
	allocator := context.temp_allocator,
) -> [][2]f64 {
	unit := plate_unit_circle(segs, clockwise, allocator)
	return plate_circle_loop_from_unit(unit, center, radius_mm, allocator)
}

// plate_rect_loop is the sharp rectangle variant: four counter-clockwise
// corners starting at the south-west one.
plate_rect_loop :: proc(hw, hh: f64, allocator := context.temp_allocator) -> [][2]f64 {
	loop := make([][2]f64, 4, allocator)
	loop[0] = [2]f64{-hw, -hh}
	loop[1] = [2]f64{hw, -hh}
	loop[2] = [2]f64{hw, hh}
	loop[3] = [2]f64{-hw, hh}
	return loop
}

// plate_corner_arc_segs picks the quarter-arc subdivision for a fillet of
// `corner` mm at the document's chordal deflection. A 90-degree arc sampled `n`
// times steps by step = pi/(2n) and sags corner * (1 - cos(step / 2)), so
// inverting that sagitta keeps a large fillet from turning into a faceted corner.
// The floor of four segments keeps even a tiny fillet visibly round, and the
// ceiling of max(segs, 4) keeps a caller's segment hint authoritative.
plate_corner_arc_segs :: proc(corner: f64, segs: int) -> int {
	max_segs := max(segs, 4)
	chord := ir.DEFAULT_TOLERANCE.chordal_mm
	if !(corner > 0) || !(chord > 0) || !plate_finite(chord) {
		return max(segs / 4, 4)
	}
	step := 2.0 * math.acos(clamp(1.0 - chord / corner, -1.0, 1.0))
	// A chord far below the corner radius can round `1 - chord/corner` onto
	// exactly 1, making the step zero; then no finite count is implied, so hand
	// the caller's hint back instead of converting an infinity to int.
	if !(step > 0) {
		return max_segs
	}
	n := (math.PI / 2.0) / step
	if !plate_finite(n) {
		return max_segs
	}
	return clamp(int(math.ceil(n)), 4, max_segs)
}

// plate_round_rect_loop walks the four corner arcs counter-clockwise from the
// +X end of the south-east corner. Each corner contributes its whole arc,
// including the tangency endpoint, so consecutive corners are joined by straight
// tangent-to-tangent flats instead of bowed chords, and the loop still touches
// exactly +/-hw and +/-hh.
plate_round_rect_loop :: proc(
	hw, hh, corner: f64,
	segs: int,
	allocator := context.temp_allocator,
) -> [][2]f64 {
	arc_segs := plate_corner_arc_segs(corner, segs)
	loop := make([][2]f64, 4 * (arc_segs + 1), allocator)
	centers := [4][2]f64{
		{hw - corner, -(hh - corner)},
		{hw - corner, hh - corner},
		{-(hw - corner), hh - corner},
		{-(hw - corner), -(hh - corner)},
	}
	// Every quarter arc spans 90 degrees and the south-east one starts at -90.
	step := (math.PI * 0.5) / f64(arc_segs)
	idx := 0
	for c, k in centers {
		base := -math.PI * 0.5 + f64(k) * math.PI * 0.5
		for j in 0 ..= arc_segs {
			theta := base + step * f64(j)
			loop[idx] = [2]f64{c[0] + corner * math.cos(theta), c[1] + corner * math.sin(theta)}
			idx += 1
		}
	}
	return loop
}

plate_point_distance :: proc(a, b: [2]f64) -> f64 {
	dx, dy := a[0] - b[0], a[1] - b[1]
	return math.sqrt(dx * dx + dy * dy)
}

// plate_hole_inside proves a circular hole stays strictly inside the rounded
// rectangle: some material must remain on all four sides, and a hole sitting
// in a corner quadrant must clear the corner arc itself. The residual wall must
// also survive the integer snap, so a near-tangent hole is rejected here — where
// the message can still name the offending field — instead of silently
// collapsing into the boundary and failing with a generic union error.
plate_hole_inside :: proc(center: [2]f64, radius, hw, hh, corner: f64) -> bool {
	// Four grid cells of wall is the thinnest sliver that still spans distinct
	// columns on both sides of the hole after rounding.
	min_wall := 4.0 / f64(max(ir.DEFAULT_TOLERANCE.polygon_scale_inv, 1))
	if !(hw - math.abs(center[0]) - radius >= min_wall) || !(hh - math.abs(center[1]) - radius >= min_wall) {
		return false
	}
	if !(corner > 0) {
		return true
	}
	for sx in ([2]f64{-1, 1}) {
		for sy in ([2]f64{-1, 1}) {
			cx := sx * (hw - corner)
			cy := sy * (hh - corner)
			if sx * center[0] <= sx * cx || sy * center[1] <= sy * cy {
				continue // beside a flat span, already covered by the rectangle test
			}
			dx := center[0] - cx
			dy := center[1] - cy
			if !(math.sqrt(dx * dx + dy * dy) - corner - radius >= min_wall) {
				return false
			}
		}
	}
	return true
}

// plate_path_area64 is the exact doubled signed area of one integer ring. A zero
// result means the ring snapped onto a line or onto repeated points, so it can
// no longer bound any material.
plate_path_area64 :: proc(path: poly.Path64) -> i128 {
	n := len(path)
	if n < 3 {
		return 0
	}
	accum: i128 = 0
	j := n - 1
	for i in 0 ..< n {
		accum += i128(path[j].x) * i128(path[i].y) - i128(path[i].x) * i128(path[j].y)
		j = i
	}
	return accum
}

plate_vertex :: proc(p: poly.Point64, scale: i64, z: f64) -> [3]f32 {
	return [3]f32{f32(sketch2d.grid_to_mm(p.x, scale)), f32(sketch2d.grid_to_mm(p.y, scale)), f32(z)}
}

// plate_mesh_from_loops extrudes mm-space loops (outer boundary first, then
// clockwise hole rings, even-odd fill) over `height_mm` with the base plane at
// z = 0. Caps and walls are both built from the *union'd* integer outline, so
// every shared vertex lands on bit-identical f32 coordinates and the result
// stays watertight instead of splitting on sub-nanometre snap drift.
plate_mesh_from_loops :: proc(
	loops_mm: [][][2]f64,
	height_mm: f64,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err_msg: string, ok: bool) {
	scale := ir.DEFAULT_TOLERANCE.polygon_scale_inv
	if scale <= 0 {
		return {}, "plate extrusion needs a positive polygon grid scale, check ir.DEFAULT_TOLERANCE.polygon_scale_inv", false
	}
	temp := context.temp_allocator
	scaled := make(poly.Paths64, len(loops_mm), temp)
	for loop, i in loops_mm {
		if len(loop) < 3 {
			return {}, "plate profile loops need three or more points, raise segs", false
		}
		path := sketch2d.loop_to_path64(loop, scale, temp)
		// The snap rounds every point onto the integer grid, so a hole or bore
		// smaller than a few grid cells can arrive with fewer than three distinct
		// vertices, or with all of them on one line. Such a ring bounds no
		// material and the even-odd union would simply drop it, so report the
		// failing ring up front instead of returning a plate that quietly lost a
		// hole.
		if len(path) < 3 {
			return {}, fmt.tprintf(
				"plate profile ring %d collapses to %d grid points at %d cells per mm, enlarge hole_r_mm or center_bore_r_mm, or lower ir.DEFAULT_TOLERANCE.polygon_scale_inv",
				i,
				len(path),
				scale,
			), false
		}
		if plate_path_area64(path) == 0 {
			return {}, fmt.tprintf(
				"plate profile ring %d encloses no grid area at %d cells per mm, enlarge hole_r_mm or center_bore_r_mm, or lower ir.DEFAULT_TOLERANCE.polygon_scale_inv",
				i,
				scale,
			), false
		}
		scaled[i] = path
	}
	// preserve_collinear = false keeps the union's vertex set identical to the one
	// poly.triangulate produces (it drops collinear ring points too), so no wall
	// edge is left dangling against a cap that skipped its midpoint.
	outline, unioned := poly.boolean(.Union, .Even_Odd, scaled, nil, temp, preserve_collinear = false)
	if !unioned || len(outline) == 0 {
		return {}, "plate outline does not union, keep every hole strictly inside the boundary and non-overlapping", false
	}
	defer poly.destroy_paths(outline, temp)
	area := sketch2d.paths_area_mm2(outline, scale)
	if area == 0 {
		return {}, "plate profile encloses no area, use positive outer dimensions and hole radii below the plate size", false
	}
	caps, capped := poly.triangulate(outline, temp, true)
	if !capped || len(caps) == 0 {
		return {}, "plate cap triangulation failed, reduce hole_count/cols/rows or enlarge the plate", false
	}
	defer poly.destroy_paths(caps, temp)

	Triangle :: [3][3]f32
	wall_pts, max_loop := 0, 0
	for path in outline {
		wall_pts += len(path)
		max_loop = max(max_loop, len(path))
	}
	tris := make([dynamic]Triangle, 0, 2 * (len(caps) + wall_pts), temp)
	z1 := height_mm
	for tri in caps {
		if len(tri) != 3 {
			return {}, "plate cap triangulation emitted a non-triangular face, reduce hole_count or segs", false
		}
		// Exact i128 cross product: coordinates at 1e6/mm exceed f64's 2^53 mantissa near PLATE_MAX_DIM_MM.
		cross := i128(tri[0].x) * i128(tri[1].y - tri[2].y) +
			i128(tri[1].x) * i128(tri[2].y - tri[0].y) +
			i128(tri[2].x) * i128(tri[0].y - tri[1].y)
		if cross == 0 {
			continue // collinear sliver surviving the snap
		}
		lo := [3][3]f32{
			plate_vertex(tri[0], scale, 0),
			plate_vertex(tri[1], scale, 0),
			plate_vertex(tri[2], scale, 0),
		}
		hi := [3][3]f32{
			plate_vertex(tri[0], scale, z1),
			plate_vertex(tri[1], scale, z1),
			plate_vertex(tri[2], scale, z1),
		}
		if cross < 0 {
			lo[1], lo[2] = lo[2], lo[1]
			hi[1], hi[2] = hi[2], hi[1]
		}
		append(&tris, Triangle{lo[2], lo[1], lo[0]}, Triangle{hi[0], hi[1], hi[2]})
	}
	// A negative net area means the union normalized the outline clockwise; walk
	// every wall edge the other way so the wall normal keeps pointing outward.
	lo_corners := make([][3]f32, max_loop, temp)
	hi_corners := make([][3]f32, max_loop, temp)
	flip := area < 0
	for path in outline {
		n := len(path)
		lo, hi := lo_corners[:n], hi_corners[:n]
		for p, i in path {
			lo[i] = plate_vertex(p, scale, 0)
			hi[i] = plate_vertex(p, scale, z1)
		}
		for i in 0 ..< n {
			ja := i
			jb := (i + 1) % n
			if flip {
				ja, jb = jb, ja
			}
			append(&tris, Triangle{lo[ja], lo[jb], hi[jb]}, Triangle{lo[ja], hi[jb], hi[ja]})
		}
	}

	m = mesh.mesh_from_triangles(tris[:], allocator, true)
	expected := math.abs(area) * height_mm
	if !m.watertight || !(m.volume_mm3 > 0) || math.abs(m.volume_mm3 - expected) > expected * PLATE_VOLUME_REL_TOL {
		mesh.mesh_destroy(&m)
		return {}, "plate extrusion failed closure or volume checks, raise segs or thin the remaining wall to keep the grid snap intact", false
	}
	for tri_area in m.tri_area {
		if !(tri_area > 0) {
			mesh.mesh_destroy(&m)
			return {}, "plate extrusion emitted a degenerate wall triangle, raise segs or enlarge hole_r_mm", false
		}
	}
	return m, "", true
}

// Builds a watertight mounting plate centered on XY with Z in [0, thickness_mm].
// Rejects non-finite, non-positive or oversized outer/thickness dimensions
// (<= PLATE_MAX_DIM_MM, thickness >= PLATE_MIN_THICK_MM), pattern counts above
// the ring/vertex budgets, overlapping holes, or holes extending past the plate
// boundary with a typed error message naming the field and the concrete fix.
make_bolt_circle_plate_mesh :: proc(
	spec: Bolt_Circle_Plate_Spec,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err_msg: string, ok: bool) {
	if !plate_dim_bounded(spec.outer_w_mm) || !plate_dim_bounded(spec.outer_h_mm) || !plate_thick_bounded(spec.thickness_mm) {
		return {}, fmt.tprintf(
			"bolt-circle plate outer_w_mm/outer_h_mm must be in (0, %g] mm and thickness_mm in [%g, %g] mm, e.g. a NEMA 17 plate at 42.3 x 42.3 x 5 mm",
			PLATE_MAX_DIM_MM,
			PLATE_MIN_THICK_MM,
			PLATE_MAX_DIM_MM,
		), false
	}
	if spec.hole_count < 0 || spec.hole_count > PLATE_MAX_BOLTS {
		return {}, fmt.tprintf(
			"bolt-circle plate hole_count must stay in 0..%d, lower hole_count",
			PLATE_MAX_BOLTS,
		), false
	}
	if !plate_finite(spec.start_angle_rad) {
		return {}, "bolt-circle plate start_angle_rad must be finite, use a value in [0, 2*pi)", false
	}
	if !plate_finite(spec.corner_r_mm) || spec.corner_r_mm < 0 {
		return {}, "bolt-circle plate corner_r_mm must be finite and >= 0, use 0 for sharp corners", false
	}
	if !plate_finite(spec.center_bore_r_mm) || spec.center_bore_r_mm < 0 {
		return {}, "bolt-circle plate center_bore_r_mm must be finite and >= 0, use 0 to omit the center bore", false
	}
	if spec.hole_count > 0 {
		if !plate_dim_bounded(spec.hole_r_mm) {
			return {}, fmt.tprintf(
				"bolt-circle plate hole_r_mm must be a finite positive radius <= %g mm, use 1.65 mm for an M3 clearance hole",
				PLATE_MAX_DIM_MM,
			), false
		}
		if !plate_dim_bounded(spec.bolt_circle_r_mm) {
			return {}, fmt.tprintf(
				"bolt-circle plate bolt_circle_r_mm must be a finite positive radius <= %g mm, e.g. 15.5 * sqrt(2) mm for a NEMA 17 square pattern",
				PLATE_MAX_DIM_MM,
			), false
		}
	}

	hw := spec.outer_w_mm * 0.5
	hh := spec.outer_h_mm * 0.5
	corner := plate_corner_radius(spec.corner_r_mm, spec.outer_w_mm, spec.outer_h_mm)
	segs := plate_segs(spec.segs)
	bore_r := spec.center_bore_r_mm
	temp := context.temp_allocator

	// Pre-flight the vertex budget before building any ring: the outer boundary
	// plus one ring per bolt hole plus the optional bore.
	ring_count := spec.hole_count + 1 + (1 if bore_r > 0 else 0)
	if !plate_vertex_budget_ok(ring_count, segs) {
		return {}, fmt.tprintf(
			"bolt-circle plate needs %d vertices (%d rings plus a %d-vertex rounded boundary), above the %d vertex budget, lower segs or hole_count",
			plate_ring_verts(ring_count, segs),
			ring_count,
			4 * (max(segs, 4) + 1),
			PLATE_MAX_VERTS,
		), false
	}

	centers := make([][2]f64, spec.hole_count, temp)
	defer delete(centers, temp)
	if spec.hole_count > 0 {
		step := 2.0 * math.PI / f64(spec.hole_count)
		base_angle := math.mod(spec.start_angle_rad, 2.0 * math.PI)
		for i in 0 ..< spec.hole_count {
			theta := base_angle + step * f64(i)
			centers[i] = [2]f64{spec.bolt_circle_r_mm * math.cos(theta), spec.bolt_circle_r_mm * math.sin(theta)}
		}
	}

	for center in centers {
		if !plate_hole_inside(center, spec.hole_r_mm, hw, hh, corner) {
			return {}, "bolt-circle plate hole escapes the outer boundary, raise outer_w_mm/outer_h_mm or lower bolt_circle_r_mm, hole_r_mm or corner_r_mm", false
		}
	}
	for i in 0 ..< spec.hole_count {
		for j in (i + 1) ..< spec.hole_count {
			if !(plate_point_distance(centers[i], centers[j]) > 2.0 * spec.hole_r_mm) {
				return {}, "bolt-circle plate holes overlap, raise bolt_circle_r_mm or lower hole_r_mm and hole_count", false
			}
		}
	}
	if bore_r > 0 {
		if !plate_hole_inside([2]f64{}, bore_r, hw, hh, corner) {
			return {}, "bolt-circle plate center bore exceeds the plate boundary (including rounded corners), lower center_bore_r_mm or corner_r_mm or raise outer_w_mm/outer_h_mm", false
		}
		for center in centers {
			if !(plate_point_distance(center, [2]f64{}) > bore_r + spec.hole_r_mm) {
				return {}, "bolt-circle plate center bore overlaps a bolt hole, lower center_bore_r_mm or hole_r_mm, or raise bolt_circle_r_mm", false
			}
		}
	}

	loops := make([dynamic][][2]f64, 0, 2 + spec.hole_count, temp)
	defer {
		for loop in loops {
			delete(loop, temp)
		}
		delete(loops)
	}
	if corner > 0 {
		append(&loops, plate_round_rect_loop(hw, hh, corner, segs, temp))
	} else {
		append(&loops, plate_rect_loop(hw, hh, temp))
	}
	// One unit circle serves every ring: each hole only scales and translates it.
	unit := plate_unit_circle(segs, true, temp)
	if bore_r > 0 {
		append(&loops, plate_circle_loop_from_unit(unit, [2]f64{}, bore_r, temp))
	}
	for center in centers {
		append(&loops, plate_circle_loop_from_unit(unit, center, spec.hole_r_mm, temp))
	}

	return plate_mesh_from_loops(loops[:], spec.thickness_mm, allocator)
}

// make_grid_plate_mesh builds a watertight rectangular mounting plate whose
// holes form a centered cols x rows grid of `pitch_x_mm` x `pitch_y_mm`.
make_grid_plate_mesh :: proc(
	spec: Grid_Plate_Spec,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err_msg: string, ok: bool) {
	if !plate_dim_bounded(spec.outer_w_mm) || !plate_dim_bounded(spec.outer_h_mm) || !plate_thick_bounded(spec.thickness_mm) {
		return {}, fmt.tprintf(
			"grid plate outer_w_mm/outer_h_mm must be in (0, %g] mm and thickness_mm in [%g, %g] mm, e.g. 100 x 60 x 6 mm",
			PLATE_MAX_DIM_MM,
			PLATE_MIN_THICK_MM,
			PLATE_MAX_DIM_MM,
		), false
	}
	if spec.cols < 1 || spec.cols > PLATE_MAX_GRID {
		return {}, fmt.tprintf(
			"grid plate cols must stay in 1..%d, lower cols",
			PLATE_MAX_GRID,
		), false
	}
	if spec.rows < 1 || spec.rows > PLATE_MAX_GRID {
		return {}, fmt.tprintf(
			"grid plate rows must stay in 1..%d, lower rows",
			PLATE_MAX_GRID,
		), false
	}
	if !plate_finite(spec.corner_r_mm) || spec.corner_r_mm < 0 {
		return {}, "grid plate corner_r_mm must be finite and >= 0, use 0 for sharp corners", false
	}
	if !plate_dim_bounded(spec.pitch_x_mm) || !plate_dim_bounded(spec.pitch_y_mm) {
		return {}, fmt.tprintf(
			"grid plate pitch_x_mm and pitch_y_mm must be finite positive spacings <= %g mm, lower pitch or hole_r_mm",
			PLATE_MAX_DIM_MM,
		), false
	}
	if !plate_dim_bounded(spec.hole_r_mm) {
		return {}, fmt.tprintf(
			"grid plate hole_r_mm must be a finite positive radius <= %g mm, lower hole_r_mm",
			PLATE_MAX_DIM_MM,
		), false
	}
	// Neighbouring holes are the closest pair in an axis-aligned grid, so the
	// pitch checks below prove the whole pattern is overlap-free.
	if spec.cols > 1 && !(spec.pitch_x_mm > 2.0 * spec.hole_r_mm) {
		return {}, "grid plate holes overlap along X, raise pitch_x_mm or lower hole_r_mm", false
	}
	if spec.rows > 1 && !(spec.pitch_y_mm > 2.0 * spec.hole_r_mm) {
		return {}, "grid plate holes overlap along Y, raise pitch_y_mm or lower hole_r_mm", false
	}

	hw := spec.outer_w_mm * 0.5
	hh := spec.outer_h_mm * 0.5
	corner := plate_corner_radius(spec.corner_r_mm, spec.outer_w_mm, spec.outer_h_mm)
	segs := plate_segs(spec.segs)
	temp := context.temp_allocator

	// Pre-flight the vertex budget before building any ring: the outer boundary
	// plus one ring per grid hole.
	ring_count := spec.cols * spec.rows + 1
	if !plate_vertex_budget_ok(ring_count, segs) {
		return {}, fmt.tprintf(
			"grid plate needs %d vertices (%d rings plus a %d-vertex rounded boundary), above the %d vertex budget, lower segs, cols or rows",
			plate_ring_verts(ring_count, segs),
			ring_count,
			4 * (max(segs, 4) + 1),
			PLATE_MAX_VERTS,
		), false
	}

	span_x := f64(spec.cols - 1) * spec.pitch_x_mm
	span_y := f64(spec.rows - 1) * spec.pitch_y_mm
	centers := make([][2]f64, spec.cols * spec.rows, temp)
	defer delete(centers, temp)
	for col in 0 ..< spec.cols {
		for row in 0 ..< spec.rows {
			cx := -span_x * 0.5 + f64(col) * spec.pitch_x_mm
			cy := -span_y * 0.5 + f64(row) * spec.pitch_y_mm
			centers[col * spec.rows + row] = [2]f64{cx, cy}
		}
	}
	for center in centers {
		if !plate_hole_inside(center, spec.hole_r_mm, hw, hh, corner) {
			return {}, "grid plate hole escapes the outer boundary, raise outer_w_mm/outer_h_mm or lower pitch_x_mm/pitch_y_mm, hole_r_mm and corner_r_mm", false
		}
	}

	loops := make([dynamic][][2]f64, 0, 1 + spec.cols * spec.rows, temp)
	defer {
		for loop in loops {
			delete(loop, temp)
		}
		delete(loops)
	}
	if corner > 0 {
		append(&loops, plate_round_rect_loop(hw, hh, corner, segs, temp))
	} else {
		append(&loops, plate_rect_loop(hw, hh, temp))
	}
	// One unit circle serves every hole: each center only scales and translates it.
	unit := plate_unit_circle(segs, true, temp)
	for center in centers {
		append(&loops, plate_circle_loop_from_unit(unit, center, spec.hole_r_mm, temp))
	}

	return plate_mesh_from_loops(loops[:], spec.thickness_mm, allocator)
}
