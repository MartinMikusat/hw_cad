package brep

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
	return min(requested, limit - PLATE_CORNER_SLACK_MM)
}

// plate_circle_loop emits `segs` points on a circle of `radius_mm` around
// `center`. Outer loops run counter-clockwise and holes clockwise, so the
// even-odd union keeps material on the left of every directed wall edge.
plate_circle_loop :: proc(
	center: [2]f64,
	radius_mm: f64,
	segs: int,
	clockwise: bool,
	allocator := context.temp_allocator,
) -> [][2]f64 {
	sign := f64(-1) if clockwise else f64(1)
	step := sign * 2.0 * math.PI / f64(segs)
	loop := make([][2]f64, segs, allocator)
	for &p, i in loop {
		theta := step * f64(i)
		p = [2]f64{center[0] + radius_mm * math.cos(theta), center[1] + radius_mm * math.sin(theta)}
	}
	return loop
}

// plate_rect_loop is the sharp rectangle variant: four counter-clockwise
// corners starting at the south-east one.
plate_rect_loop :: proc(hw, hh: f64, allocator := context.temp_allocator) -> [][2]f64 {
	loop := make([][2]f64, 4, allocator)
	loop[0] = [2]f64{-hw, -hh}
	loop[1] = [2]f64{hw, -hh}
	loop[2] = [2]f64{hw, hh}
	loop[3] = [2]f64{-hw, hh}
	return loop
}

// plate_round_rect_loop walks the four corner arcs counter-clockwise from the
// +X end of the south-east corner. Each corner contributes its start point
// only, so the loop closes by wraparound with no duplicated join vertex and
// still touches exactly +/-hw and +/-hh.
plate_round_rect_loop :: proc(
	hw, hh, corner: f64,
	segs: int,
	allocator := context.temp_allocator,
) -> [][2]f64 {
	arc_segs := max(2, segs / 4)
	loop := make([][2]f64, 4 * arc_segs, allocator)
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
		for j in 0 ..< arc_segs {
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
// in a corner quadrant must clear the corner arc itself.
plate_hole_inside :: proc(center: [2]f64, radius, hw, hh, corner: f64) -> bool {
	if !(hw - math.abs(center[0]) - radius > 0) || !(hh - math.abs(center[1]) - radius > 0) {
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
			if !(math.sqrt(dx * dx + dy * dy) > corner + radius) {
				return false
			}
		}
	}
	return true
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
		scaled[i] = sketch2d.loop_to_path64(loop, scale, temp)
	}
	outline, unioned := poly.boolean(.Union, .Even_Odd, scaled, nil, temp)
	if !unioned || len(outline) == 0 {
		return {}, "plate outline does not union, keep every hole strictly inside the boundary and non-overlapping", false
	}
	area := sketch2d.paths_area_mm2(outline, scale)
	if area == 0 {
		return {}, "plate profile encloses no area, use positive outer dimensions and hole radii below the plate size", false
	}
	caps, capped := poly.triangulate(outline, temp, true)
	if !capped || len(caps) == 0 {
		return {}, "plate cap triangulation failed, reduce hole_count/cols/rows or enlarge the plate", false
	}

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
		// Exact integer cross product: a negative sign means the cap triangle is
		// wound clockwise, which would flip its outward normal.
		cross := f64(tri[0].x) * f64(tri[1].y - tri[2].y) +
			f64(tri[1].x) * f64(tri[2].y - tri[0].y) +
			f64(tri[2].x) * f64(tri[0].y - tri[1].y)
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
// Rejects non-finite, non-positive outer/thickness dimensions, overlapping holes,
// or holes extending past the plate boundary with a static typed error message.
make_bolt_circle_plate_mesh :: proc(
	spec: Bolt_Circle_Plate_Spec,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err_msg: string, ok: bool) {
	if !plate_dim_ok(spec.outer_w_mm) || !plate_dim_ok(spec.outer_h_mm) || !plate_dim_ok(spec.thickness_mm) {
		return {}, "bolt-circle plate needs finite positive outer_w_mm, outer_h_mm and thickness_mm, e.g. a NEMA 17 plate at 42.3 x 42.3 x 5 mm", false
	}
	if spec.hole_count < 0 || spec.hole_count > PLATE_MAX_BOLTS {
		return {}, "bolt-circle plate hole_count must stay in 0..64, lower hole_count", false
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
		if !plate_dim_ok(spec.hole_r_mm) {
			return {}, "bolt-circle plate hole_r_mm must be a finite positive radius, use 1.65 mm for an M3 clearance hole", false
		}
		if !plate_dim_ok(spec.bolt_circle_r_mm) {
			return {}, "bolt-circle plate bolt_circle_r_mm must be a finite positive radius, e.g. 15.5 * sqrt(2) mm for a NEMA 17 square pattern", false
		}
	}

	hw := spec.outer_w_mm * 0.5
	hh := spec.outer_h_mm * 0.5
	corner := plate_corner_radius(spec.corner_r_mm, spec.outer_w_mm, spec.outer_h_mm)
	segs := plate_segs(spec.segs)
	bore_r := spec.center_bore_r_mm
	temp := context.temp_allocator

	centers := make([][2]f64, spec.hole_count, temp)
	defer delete(centers, temp)
	if spec.hole_count > 0 {
		step := 2.0 * math.PI / f64(spec.hole_count)
		for i in 0 ..< spec.hole_count {
			theta := spec.start_angle_rad + step * f64(i)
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
		if !(bore_r < min(hw, hh)) {
			return {}, "bolt-circle plate center bore exceeds the plate, lower center_bore_r_mm or raise outer_w_mm/outer_h_mm", false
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
	if bore_r > 0 {
		append(&loops, plate_circle_loop([2]f64{}, bore_r, segs, true, temp))
	}
	for center in centers {
		append(&loops, plate_circle_loop(center, spec.hole_r_mm, segs, true, temp))
	}

	return plate_mesh_from_loops(loops[:], spec.thickness_mm, allocator)
}

// make_grid_plate_mesh builds a watertight rectangular mounting plate whose
// holes form a centered cols x rows grid of `pitch_x_mm` x `pitch_y_mm`.
make_grid_plate_mesh :: proc(
	spec: Grid_Plate_Spec,
	allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, err_msg: string, ok: bool) {
	if !plate_dim_ok(spec.outer_w_mm) || !plate_dim_ok(spec.outer_h_mm) || !plate_dim_ok(spec.thickness_mm) {
		return {}, "grid plate needs finite positive outer_w_mm, outer_h_mm and thickness_mm, e.g. 100 x 60 x 6 mm", false
	}
	if spec.cols < 1 || spec.cols > PLATE_MAX_GRID {
		return {}, "grid plate cols must stay in 1..32, lower cols", false
	}
	if spec.rows < 1 || spec.rows > PLATE_MAX_GRID {
		return {}, "grid plate rows must stay in 1..32, lower rows", false
	}
	if !plate_finite(spec.corner_r_mm) || spec.corner_r_mm < 0 {
		return {}, "grid plate corner_r_mm must be finite and >= 0, use 0 for sharp corners", false
	}
	if !plate_dim_ok(spec.pitch_x_mm) || !plate_dim_ok(spec.pitch_y_mm) {
		return {}, "grid plate pitch_x_mm and pitch_y_mm must be finite positive spacings, lower pitch or hole_r_mm", false
	}
	if !plate_dim_ok(spec.hole_r_mm) {
		return {}, "grid plate hole_r_mm must be a finite positive radius, lower hole_r_mm", false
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
	for center in centers {
		append(&loops, plate_circle_loop(center, spec.hole_r_mm, segs, true, temp))
	}

	return plate_mesh_from_loops(loops[:], spec.thickness_mm, allocator)
}
