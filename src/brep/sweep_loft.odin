package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"
import poly "polygon:"

// Role: Build indexed solids from parallel sections or transported path frames.
// Wiring: Share snapped ring indices across caps and walls, then publish valid solids.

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
	area := sketch2d.paths_area_mm2(poly.Paths64{ring}, scale)
	if area == 0 {
		return nil
	}
	if area < 0 {
		for i := 1; i < len(ring) - i; i += 1 {
			j := len(ring) - i
			ring[i], ring[j] = ring[j], ring[i]
		}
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
		for tri, j in tris {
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
	n, count := len(first), len(vertices)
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
		for j in 0 ..< n {
			a := s*n + j
			b := s*n + (j+1)%n
			c, d := (b+n)%count, (a+n)%count
			m.idx[k], m.idx[k+1], m.idx[k+2] = u32(a), u32(b), u32(c)
			m.idx[k+3], m.idx[k+4], m.idx[k+5] = u32(a), u32(c), u32(d)
			k += 6
		}
	}
	m.vx = make([]f32, count, allocator)
	m.vy = make([]f32, count, allocator)
	m.vz = make([]f32, count, allocator)
	for p, i in vertices {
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
	if math.is_inf(m.volume_mm3, 0) || !mesh.mesh_check_watertight(&m) || !profile_mesh_valid(&m) {
		mesh.mesh_destroy(&m)
		return {}, false
	}
	return m, true
}

loft_resample :: proc(ring: poly.Path64, n: int, scale: i64) -> poly.Path64 {
	// Keep existing corners when no subdivision is needed.
	if len(ring) == n {
		return ring
	}
	lengths := make([]f64, len(ring)+1, context.temp_allocator)
	for a, i in ring {
		b := ring[(i+1)%len(ring)]
		x, y := f64(b.x-a.x), f64(b.y-a.y)
		lengths[i+1] = lengths[i] + math.sqrt(x*x + y*y)
	}
	points := make([][2]f64, n, context.temp_allocator)
	edge := 0
	for i in 0 ..< n {
		d := lengths[len(ring)] * f64(i) / f64(n)
		for edge+1 < len(ring) && lengths[edge+1] <= d {
			edge += 1
		}
		a, b := ring[edge], ring[(edge+1)%len(ring)]
		t := (d - lengths[edge]) / (lengths[edge+1] - lengths[edge])
		points[i] = {(f64(a.x) + t*f64(b.x-a.x))/f64(scale), (f64(a.y) + t*f64(b.y-a.y))/f64(scale)}
	}
	return section_profile(points, scale)
}

loft_align :: proc(prev, ring: poly.Path64) -> poly.Path64 {
	n := len(ring)
	best, cost := 0, f64(0)
	for shift in 0 ..< n {
		sum: f64
		for a, i in prev {
			b := ring[(i+shift)%n]
			x, y := f64(a.x-b.x), f64(a.y-b.y)
			sum += x*x + y*y
		}
		if shift == 0 || sum < cost {
			best, cost = shift, sum
		}
	}
	result := make(poly.Path64, n, context.temp_allocator)
	for i in 0 ..< n {
		result[i] = ring[(i+best)%n]
	}
	return result
}

loft_profiles_mesh :: proc(
	doc: ^ir.Document, label: string, profiles_xy: [][][2]f64, z_levels: []f64,
	tol := ir.DEFAULT_TOLERANCE, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	scale := tol.polygon_scale_inv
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
	vertices := make([][3]f32, n*len(profiles_xy), context.temp_allocator)
	first, prev: poly.Path64
	for loop, i in profiles_xy {
		ring := section_profile(loop, scale)
		if len(ring) > 0 {
			ring = loft_resample(ring, n, scale)
		}
		if len(ring) < 3 {
			return {}, 0, {kind = .Sketch_Open_Profile, message = "use loft sections with three distinct points and nonzero area on the grid"}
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

// Wang et al. double reflection. The chord reflects both the old tangent
// and reference axis. The second plane maps the reflected tangent onto t1.
rmf_transport :: proc(axis, t0, t1, chord: [3]f64) -> [3]f64 {
	reflected := rmf_reflect(axis, chord)
	next := rmf_reflect(reflected, t1 - rmf_reflect(t0, chord))
	return rmf_unit(next - t1 * csg_dot(next, t1))
}

sweep_profile_along_path_mesh :: proc(
	doc: ^ir.Document, label: string, profile_2d: [][2]f64, path_3d: [][3]f64,
	closed_path := false, tol := ir.DEFAULT_TOLERANCE, allocator := context.allocator,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	scale, count := tol.polygon_scale_inv, len(path_3d)
	if count < (3 if closed_path else 2) || scale <= 0 {
		return {}, 0, {kind = .Param_Out_Of_Range, message = "sweep needs a positive grid scale and two stations, or three for a closed path"}
	}
	ring := section_profile(profile_2d, scale)
	if len(ring) < 3 {
		return {}, 0, {kind = .Sketch_Open_Profile, message = "use a sweep profile with three distinct points and nonzero area on the grid"}
	}
	segments := count if closed_path else count - 1
	dirs := make([][3]f64, segments, context.temp_allocator)
	dist := make([]f64, segments+1, context.temp_allocator)
	for i in 0 ..< segments {
		chord := path_3d[(i+1)%count] - path_3d[i]
		dirs[i] = rmf_unit(chord)
		if dirs[i] == ([3]f64{}) {
			return {}, 0, {kind = .Param_Out_Of_Range, message = "use finite, distinct consecutive sweep stations and omit a repeated closing point"}
		}
		dist[i+1] = dist[i] + math.sqrt(csg_dot(chord, chord))
	}
	tangents := make([][3]f64, count, context.temp_allocator)
	axes := make([][3]f64, count, context.temp_allocator)
	for i in 0 ..< count {
		if !closed_path && i == 0 {
			tangents[i] = dirs[0]
		} else if !closed_path && i == count-1 {
			tangents[i] = dirs[segments-1]
		} else {
			tangents[i] = rmf_unit(dirs[(i+segments-1)%segments] + dirs[i])
		}
		if tangents[i] == ([3]f64{}) {
			return {}, 0, {kind = .Topology_Invalid, message = "round the sweep path where it reverses direction"}
		}
		if i == 0 {
			seed := [3]f64{1, 0, 0}
			if math.abs(tangents[0][0]) > 0.9 {
				seed = {0, 1, 0}
			}
			axes[0] = rmf_unit(seed - tangents[0] * csg_dot(seed, tangents[0]))
		} else {
			axes[i] = rmf_transport(axes[i-1], tangents[i-1], tangents[i], path_3d[i] - path_3d[i-1])
		}
	}
	// Spread the signed closure correction over arc length, including the last span.
	correction: f64
	if closed_path {
		last := count - 1
		end_axis := rmf_transport(axes[last], tangents[last], tangents[0], path_3d[0] - path_3d[last])
		correction = math.atan2(csg_dot(tangents[0], csg_cross(end_axis, axes[0])), csg_dot(end_axis, axes[0]))
	}
	n := len(ring)
	vertices := make([][3]f32, n*count, context.temp_allocator)
	for origin, i in path_3d {
		angle := correction * dist[i] / dist[segments]
		u := axes[i] * math.cos(angle) + csg_cross(tangents[i], axes[i]) * math.sin(angle)
		v := csg_cross(tangents[i], u)
		for p, j in ring {
			q := origin + u * sketch2d.grid_to_mm(p.x, scale) + v * sketch2d.grid_to_mm(p.y, scale)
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
