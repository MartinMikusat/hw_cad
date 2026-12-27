package brep

import "core:fmt"
import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"
import poly "polygon:"

// Role: Build indexed solids from parallel sections or transported path frames.
// Wiring: Share snapped ring indices across caps and walls, then publish valid solids.

// Bounds keep one hostile or accidental call from exhausting memory: rings and
// stations both scale the index buffer, so they are capped before any `make`.
SECTION_MAX_RING :: 1 << 12
SECTION_MAX_VERTICES :: 1 << 18

section_finite3 :: proc(v: [3]f64) -> bool {
	for x in v {
		if math.is_nan(x) || math.is_inf(x, 0) {
			return false
		}
	}
	return true
}

// Signed doubled area in grid units. Used to keep a snapped ring CCW without
// rounding through mm and without trusting a degenerate ring to have a sign.
section_ring_area2 :: proc(ring: poly.Path64) -> i128 {
	n := len(ring)
	area: i128
	for p, i in ring {
		q := ring[(i+1)%n]
		area += i128(p.x) * i128(q.y) - i128(q.x) * i128(p.y)
	}
	return area
}

// Cyclic reversal that pins index 0, so the seam vertex keeps its position.
section_reverse_ring :: proc(ring: poly.Path64) {
	for i := 1; i < len(ring) - i; i += 1 {
		j := len(ring) - i
		ring[i], ring[j] = ring[j], ring[i]
	}
}

section_profile :: proc(points: [][2]f64, scale: i64) -> poly.Path64 {
	if len(points) < 3 || scale <= 0 {
		return nil
	}
	for p in points {
		for x in p {
			if !(math.abs(x) * f64(scale) < f64(1<<61)) {
				return nil
			}
		}
	}
	ring := sketch2d.loop_to_path64(points, scale, context.temp_allocator)
	for p, i in ring {
		if p == ring[(i + 1) % len(ring)] {
			return nil
		}
	}
	area := section_ring_area2(ring)
	if area == 0 {
		return nil
	}
	if area < 0 {
		section_reverse_ring(ring)
	}
	return ring
}

section_between :: proc(a, p, b: poly.Point64) -> bool {
	return i128(p.x - a.x) * i128(b.y - a.y) == i128(p.y - a.y) * i128(b.x - a.x) &&
	       min(a.x, b.x) <= p.x && p.x <= max(a.x, b.x) &&
	       min(a.y, b.y) <= p.y && p.y <= max(a.y, b.y)
}

// Triangulate only corners. Restore each omitted boundary sample by splitting
// the incident triangle, including when two sides of one triangle need splits.
section_cap :: proc(ring: poly.Path64, scale: i64, dst: []u32, base: u32, reverse: bool) -> bool {
	n := len(ring)
	if n < 3 || len(dst) < 3*(n-2) {
		return false
	}
	corners := make([dynamic]poly.Point64, 0, n, context.temp_allocator)
	index := make(map[poly.Point64]int, n, context.temp_allocator)
	for p, i in ring {
		if _, exists := index[p]; exists {
			return false
		}
		index[p] = i
		if !section_between(ring[(i+n-1)%n], p, ring[(i+1)%n]) {
			append(&corners, p)
		}
	}
	if len(corners) < 3 {
		return false
	}
	caps, ok := profile_caps(poly.Paths64{corners[:]}, scale)
	if !ok || len(caps) != len(corners) - 2 {
		return false
	}
	tris := make([dynamic][3]int, 0, n - 2, context.temp_allocator)
	for cap_tri in caps {
		tri: [3]int
		for p, j in cap_tri {
			k, found := index[p]
			if !found {
				return false
			}
			tri[j] = k
		}
		append(&tris, tri)
	}
	for p, i in corners {
		a, b := index[p], index[corners[(i+1)%len(corners)]]
		if (a+1)%n == b {
			continue
		}
		found := false
		// Splitting edge (a,b) keeps (b,c) on tris[j] and moves (c,a) onto the
		// newly appended triangle, so scan the current length (break exits on match).
		for j := 0; j < len(tris); j += 1 {
			tri := tris[j]
			for k in 0 ..< 3 {
				if tri[k] != a || tri[(k+1)%3] != b {
					continue
				}
				c := tri[(k+2)%3]
				for (a+1)%n != b {
					next := (a+1)%n
					append(&tris, [3]int{a, next, c})
					a = next
				}
				tris[j] = {a, b, c}
				found = true
				break
			}
			if found {
				break
			}
		}
		if !found {
			return false
		}
	}
	// Boundary splits restore exactly the omitted samples, so any other count
	// would leave `dst` partly unwritten and only surface as a closure failure.
	if len(tris) != n - 2 {
		return false
	}
	for tri, i in tris {
		for v, j in tri {
			dst[3*i + (2-j if reverse else j)] = base + u32(v)
		}
	}
	return true
}

section_mesh :: proc(
	vertices: [][3]f32, first, last: poly.Path64, scale: i64, closed: bool, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, ok: bool) {
	count, n := len(vertices), len(first)
	// Every ring must be the same length, otherwise the wall strides below alias.
	if n < 3 || count < n || count % n != 0 || n > SECTION_MAX_RING || count > SECTION_MAX_VERTICES {
		return {}, false
	}
	spans := count / n if closed else count / n - 1
	cap_size := 0 if closed else 3 * (n - 2)
	m.allocator = allocator
	m.idx = make([]u32, 6*n*spans + 2*cap_size, allocator)
	if !closed {
		if !section_cap(first, scale, m.idx[:cap_size], 0, true) ||
		   !section_cap(last, scale, m.idx[cap_size:2*cap_size], u32(count-n), false) {
			mesh.mesh_destroy(&m)
			return {}, false
		}
	}
	k := 2 * cap_size
	for s in 0 ..< spans {
		row := s * n
		a, b := row, row + 1
		for j in 0 ..< n {
			if j == n - 1 {
				b = row
			}
			c, d := b + n, a + n
			if c >= count {
				c -= count
			}
			if d >= count {
				d -= count
			}
			m.idx[k], m.idx[k+1], m.idx[k+2] = u32(a), u32(b), u32(c)
			m.idx[k+3], m.idx[k+4], m.idx[k+5] = u32(a), u32(c), u32(d)
			k += 6
			a = b
			b += 1
		}
	}
	m.vx = make([]f32, count, allocator)
	m.vy = make([]f32, count, allocator)
	m.vz = make([]f32, count, allocator)
	for p, i in vertices {
		// Non-finite mm output would reach the normals and the volume as NaN, so
		// reject it here instead of publishing a mesh that only fails later.
		x, y, z := f64(p[0]), f64(p[1]), f64(p[2])
		if !section_finite3({x, y, z}) {
			mesh.mesh_destroy(&m)
			return {}, false
		}
		m.vx[i], m.vy[i], m.vz[i] = p[0], p[1], p[2]
	}
	mesh.mesh_compute_derived(&m)
	if m.volume_mm3 < 0 {
		for i in 0 ..< m.tri_count {
			j := 3*i
			m.idx[j+1], m.idx[j+2] = m.idx[j+2], m.idx[j+1]
			m.nx[i], m.ny[i], m.nz[i] = -m.nx[i], -m.ny[i], -m.nz[i]
		}
		m.volume_mm3 = -m.volume_mm3
	}
	if math.is_nan(m.volume_mm3) || math.is_inf(m.volume_mm3, 0) ||
	   !mesh.mesh_check_watertight(&m) || !profile_mesh_valid(&m) {
		mesh.mesh_destroy(&m)
		return {}, false
	}
	return m, true
}

loft_resample :: proc(ring: poly.Path64, n: int, scale: i64) -> poly.Path64 {
	// Emit every original corner and add only the missing samples, spread across
	// edges by length, so sized and resampled sections share one parameter grid.
	// Short-circuiting on `len(ring) == n` would leave a clustered ring on a
	// different parameterization than its resampled neighbours and twist the loft.
	m := len(ring)
	if m < 3 || n <= m || scale <= 0 {
		return ring
	}
	lengths := make([]f64, m+1, context.temp_allocator)
	for a, i in ring {
		b := ring[(i+1)%m]
		x, y := f64(b.x-a.x), f64(b.y-a.y)
		lengths[i+1] = lengths[i] + math.sqrt(x*x + y*y)
	}
	total := lengths[m]
	if !(total > 0) || math.is_nan(total) || math.is_inf(total, 0) {
		return ring
	}
	extra := n - m
	per_edge := make([]int, m, context.temp_allocator)
	acc: f64
	placed := 0
	for i in 0 ..< m {
		acc += f64(extra) * (lengths[i+1] - lengths[i]) / total
		stop := int(math.round(acc))
		per_edge[i] = stop - placed
		placed = stop
	}
	points := make([][2]f64, n, context.temp_allocator)
	at := 0
	for i in 0 ..< m {
		points[at] = {f64(ring[i].x) / f64(scale), f64(ring[i].y) / f64(scale)}
		at += 1
		a, b := ring[i], ring[(i+1)%m]
		adds := per_edge[i]
		// The per-edge split must fit the remaining grid exactly; a shortfall
		// would leave zero samples behind and skew the parameterization.
		if adds < 0 || adds > n - at {
			return nil
		}
		for k in 0 ..< adds {
			t := f64(k+1) / f64(adds+1)
			x := f64(a.x) + t * f64(b.x-a.x)
			y := f64(a.y) + t * f64(b.y-a.y)
			points[at] = {x / f64(scale), y / f64(scale)}
			at += 1
		}
	}
	resampled := section_profile(points, scale)
	if len(resampled) == n {
		return resampled
	}
	// Snapping merged samples; keep the exact grid samples so the count still matches.
	out := make(poly.Path64, n, context.temp_allocator)
	for p, i in points {
		out[i] = {x = sketch2d.mm_to_grid(p[0], scale), y = sketch2d.mm_to_grid(p[1], scale)}
	}
	for p, i in out {
		// Two samples snapped onto one grid point make a degenerate wall quad;
		// report an unusable section instead of emitting a non-manifold wall.
		if p == out[(i+1)%n] {
			return nil
		}
	}
	area := section_ring_area2(out)
	if area == 0 {
		return nil
	}
	// Snapping can flip a sliver edge, so re-assert the CCW winding the caps assume.
	if area < 0 {
		section_reverse_ring(out)
	}
	return out
}

loft_align :: proc(prev, ring: poly.Path64) -> poly.Path64 {
	n := len(ring)
	best, cost := 0, f64(0)
	for shift in 0 ..< n {
		sum: f64
		j := shift
		for a in prev {
			b := ring[j]
			x, y := f64(a.x-b.x), f64(a.y-b.y)
			sum += x*x + y*y
			j += 1
			if j == n {
				j = 0
			}
		}
		if shift == 0 || sum < cost {
			best, cost = shift, sum
		}
	}
	result := make(poly.Path64, n, context.temp_allocator)
	j := best
	for i in 0 ..< n {
		result[i] = ring[j]
		j += 1
		if j == n {
			j = 0
		}
	}
	return result
}

loft_profiles_mesh :: proc(
	doc: ^ir.Document, label: string, profiles_xy: [][][2]f64, z_levels: []f64,
	tol := ir.DEFAULT_TOLERANCE, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	scale := tol.polygon_scale_inv
	if doc == nil {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "loft requires an initialized ir.Document"}
	}
	if len(profiles_xy) < 2 || len(z_levels) != len(profiles_xy) || scale <= 0 {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "loft needs two or more profiles, matching heights and a positive grid scale"}
	}
	n := len(profiles_xy[0])
	for loop, i in profiles_xy {
		z := z_levels[i]
		if math.is_nan(z) || math.is_inf(f64(f32(z)), 0) || (i > 0 && z <= z_levels[i-1]) {
			return {}, 0, {kind = .Param_Out_Of_Range, message = "supply finite, strictly increasing loft heights"}
		}
		if len(loop) != len(profiles_xy[0]) {
			n = max(n, len(loop), 32)
		}
	}
	// Bound the vertex budget before allocating: n * sections drives the ring,
	// vertex and index buffers at once, so a dense caller must fail here.
	if n > SECTION_MAX_RING || n*len(profiles_xy) > SECTION_MAX_VERTICES {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "loft sections are too dense, reduce the points per section or the number of profiles"}
	}
	vertices := make([][3]f32, n*len(profiles_xy), context.temp_allocator)
	first, prev: poly.Path64
	for loop, i in profiles_xy {
		ring := section_profile(loop, scale)
		if len(ring) < 3 {
			return {}, 0, {kind = .Sketch_Open_Profile, message = "use loft sections with three distinct points and nonzero area on the grid"}
		}
		ring = loft_resample(ring, n, scale)
		if len(ring) == 0 {
			return {}, 0, {kind = .Topology_Invalid, message = "loft section cannot be resampled to the shared vertex count, it collapses onto the grid, space its points further apart"}
		}
		if len(ring) != n {
			return {}, 0, {kind = .Topology_Invalid, message = "loft sections must resample to a shared vertex count, check for zero-length or duplicated section edges"}
		}
		if i == 0 {
			first = ring
		} else {
			ring = loft_align(prev, ring)
		}
		for p, j in ring {
			vertices[i*n+j] = extrude_point(p, scale, z_levels[i])
		}
		prev = ring
	}
	ok: bool
	m, ok = section_mesh(vertices, first, prev, scale, false, allocator)
	if !ok {
		return {}, 0, {kind = .Topology_Invalid, message = "loft failed closure or volume checks, check section intersections and spacing"}
	}
	fid = ir.document_add_feature(doc, label, .Loft, {f64(len(z_levels)), f64(n), z_levels[0], z_levels[len(z_levels)-1], 0, 0})
	profile_record_faces(doc, fid, n, true)
	return m, fid, {}
}

rmf_unit :: proc(v: [3]f64) -> [3]f64 {
	d := math.sqrt(csg_dot(v, v))
	if !(d > 0) || math.is_inf(d, 0) {
		return {}
	}
	return v / d
}

rmf_reflect :: proc(v, normal: [3]f64) -> [3]f64 {
	d := csg_dot(normal, normal)
	if d == 0 {
		return v
	}
	return v - normal * (2 * csg_dot(v, normal) / d)
}

rmf_finite :: proc(v: [3]f64) -> bool {
	return section_finite3(v) && csg_dot(v, v) > 1e-18
}

// Stable axis perpendicular to `t`: seeds a frame and recovers one when the
// double reflection cancels to nothing (for example axis parallel to tangent).
rmf_perp_seed :: proc(t: [3]f64) -> [3]f64 {
	seed := [3]f64{1, 0, 0}
	if math.abs(t[0]) > 0.9 {
		seed = {0, 1, 0}
	}
	return rmf_unit(seed - t * csg_dot(seed, t))
}

// Wang et al. double reflection. The chord reflects both the old tangent
// and reference axis. The second plane maps the reflected tangent onto t1.
rmf_transport :: proc(axis, t0, t1, chord: [3]f64) -> [3]f64 {
	reflected := rmf_reflect(axis, chord)
	next := rmf_reflect(reflected, t1 - rmf_reflect(t0, chord))
	perp := next - t1 * csg_dot(next, t1)
	// A near-cancelling reflection leaves a tiny vector whose direction is noise.
	if !rmf_finite(perp) {
		perp = axis - t1 * csg_dot(axis, t1)
	}
	if !rmf_finite(perp) {
		// The incoming axis is itself parallel to the new tangent, so the
		// projection above has no direction left: reseed from a stable basis.
		perp = rmf_perp_seed(t1)
	}
	return rmf_unit(perp)
}

sweep_profile_along_path_mesh :: proc(
	doc: ^ir.Document, label: string, profile_2d: [][2]f64, path_3d: [][3]f64,
	closed_path := false, tol := ir.DEFAULT_TOLERANCE, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	scale, count := tol.polygon_scale_inv, len(path_3d)
	if doc == nil {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "sweep requires an initialized ir.Document"}
	}
	if count < (3 if closed_path else 2) || scale <= 0 {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "sweep needs a positive grid scale and two stations, or three for a closed path"}
	}
	for station in path_3d {
		if !section_finite3(station) {
			return {}, 0, {kind = .Param_Out_Of_Range, message = "supply finite sweep stations"}
		}
	}
	if count > SECTION_MAX_VERTICES {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "sweep path has too many stations"}
	}
	ring := section_profile(profile_2d, scale)
	if len(ring) < 3 {
		return {}, 0, {kind = .Sketch_Open_Profile, message = "use a sweep profile with three distinct points and nonzero area on the grid"}
	}
	// Both the ring and the station count multiply the vertex and index buffers.
	if len(ring) > SECTION_MAX_RING || len(ring)*count > SECTION_MAX_VERTICES {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "sweep profile is too dense for its path, reduce the section points or the stations"}
	}
	segments := count if closed_path else count - 1
	dirs := make([][3]f64, segments, context.temp_allocator)
	dist := make([]f64, segments+1, context.temp_allocator)
	for i in 0 ..< segments {
		chord := path_3d[(i+1)%count] - path_3d[i]
		length := math.sqrt(csg_dot(chord, chord))
		if !(length > 0) || math.is_nan(length) || math.is_inf(length, 0) {
			return {}, 0, {kind = .Param_Out_Of_Range, message = "use finite, distinct consecutive sweep stations and omit a repeated closing point"}
		}
		dirs[i] = chord / length
		dist[i+1] = dist[i] + length
		// Arc length drives the seam correction and its scale; keep it finite.
		if !(dist[i+1] > dist[i]) || math.is_inf(dist[i+1], 0) {
			return {}, 0, {kind = .Param_Out_Of_Range, message = "sweep path arc length is not representable, rescale the station coordinates"}
		}
	}
	tangents := make([][3]f64, count, context.temp_allocator)
	axes := make([][3]f64, count, context.temp_allocator)
	for i in 0 ..< count {
		if !closed_path && i == 0 {
			tangents[i] = dirs[0]
		} else if !closed_path && i == count-1 {
			tangents[i] = dirs[segments-1]
		} else {
			// Nearly opposite neighbours cancel the mitre direction down to
			// rounding noise, which would silently twist every later station.
			turn := dirs[(i+segments-1)%segments] + dirs[i]
			if math.sqrt(csg_dot(turn, turn)) < 1e-6 {
				return {}, 0, {kind = .Topology_Invalid, message = fmt.tprintf("sweep path folds back at station %d, round the reversal into a small arc", i)}
			}
			tangents[i] = rmf_unit(turn)
		}
		if tangents[i] == ([3]f64{}) {
			return {}, 0, {kind = .Topology_Invalid, message = "round the sweep path where it reverses direction"}
		}
		if i == 0 {
			axes[0] = rmf_perp_seed(tangents[0])
		} else {
			axes[i] = rmf_transport(axes[i-1], tangents[i-1], tangents[i], path_3d[i] - path_3d[i-1])
		}
		if !rmf_finite(axes[i]) {
			return {}, 0, {kind = .Topology_Invalid, message = fmt.tprintf("sweep frame is degenerate at station %d, widen the path turning radius there", i)}
		}
	}
	// Spread the signed closure correction over arc length, including the last span.
	correction: f64
	if closed_path {
		last := count - 1
		end_axis := rmf_transport(axes[last], tangents[last], tangents[0], path_3d[0] - path_3d[last])
		if !rmf_finite(end_axis) {
			return {}, 0, {kind = .Topology_Invalid, message = "close the sweep path without folding its transported frame back onto itself"}
		}
		// `rmf_transport` returns a unit axis perpendicular to `tangents[0]`, so this
		// signed angle is the exact seam mismatch modulo one full turn.
		correction = math.atan2(csg_dot(tangents[0], csg_cross(end_axis, axes[0])), csg_dot(end_axis, axes[0]))
	}
	n := len(ring)
	// Profile offsets in mm are station-invariant; grid_to_mm divides, so hoist it.
	px := make([]f64, n, context.temp_allocator)
	py := make([]f64, n, context.temp_allocator)
	for p, j in ring {
		px[j], py[j] = sketch2d.grid_to_mm(p.x, scale), sketch2d.grid_to_mm(p.y, scale)
	}
	vertices := make([][3]f32, n*count, context.temp_allocator)
	dist_scale := 1 / dist[segments]
	for origin, i in path_3d {
		angle := correction * dist[i] * dist_scale
		u := axes[i] * math.cos(angle) + csg_cross(tangents[i], axes[i]) * math.sin(angle)
		v := csg_cross(tangents[i], u)
		for j in 0 ..< n {
			q := origin + u * px[j] + v * py[j]
			vertices[i*n+j] = {f32(q[0]), f32(q[1]), f32(q[2])}
		}
	}
	ok: bool
	m, ok = section_mesh(vertices, ring, ring, scale, closed_path, allocator)
	if !ok {
		return {}, 0, {kind = .Topology_Invalid, message = "sweep failed closure or volume checks, check profile clearance and station spacing"}
	}
	closed_flag := f64(1) if closed_path else f64(0)
	fid = ir.document_add_feature(doc, label, .Sweep, {dist[segments], f64(count), f64(n), closed_flag, 0, 0})
	profile_record_faces(doc, fid, n, !closed_path)
	return m, fid, {}
}
