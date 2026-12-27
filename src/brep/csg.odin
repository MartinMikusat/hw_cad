package brep

import "core:math"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Split convex polygons in f64 and sew their boundaries before rounding to f32.
// Wiring: Only the output mesh and document records outlive the caller's scratch arena.

CSG_Op :: enum u8 {
	Union,
	Subtract,
	Intersect,
}

CSG_Poly :: struct {
	verts:  [][3]f64,
	normal: [3]f64,
	w:      f64,
}

CSG_Plane :: struct {
	normal: [3]f64,
	w:      f64,
}

CSG_Node :: struct {
	plane: CSG_Plane,
	polys: [dynamic]CSG_Poly,
	front: ^CSG_Node,
	back:  ^CSG_Node,
}

csg_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

csg_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return {
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

csg_input :: proc(m: ^mesh.Tri_Mesh) -> []CSG_Poly {
	if m == nil || m.tri_count <= 0 || m.tri_count != len(m.idx) / 3 ||
	   len(m.vx) != len(m.vy) || len(m.vx) != len(m.vz) {
		return nil
	}
	polys := make([]CSG_Poly, m.tri_count, context.temp_allocator)
	points := make([][3]f64, 3 * m.tri_count, context.temp_allocator)
	for &p, i in polys {
		v := points[3 * i:3 * i + 3]
		for &point, k in v {
			j := int(m.idx[3 * i + k])
			if j >= len(m.vx) {
				return nil
			}
			point = {f64(m.vx[j]), f64(m.vy[j]), f64(m.vz[j])}
		}
		n := csg_cross(v[1] - v[0], v[2] - v[0])
		size := math.sqrt(csg_dot(n, n))
		if !(size > 0) || math.is_inf(size, 0) {
			return nil
		}
		n /= size
		p = {v, n, csg_dot(n, v[0])}
	}
	return polys
}

CSG_FRONT :: 1
CSG_BACK :: 2
CSG_SPANNING :: CSG_FRONT | CSG_BACK

csg_classify :: proc(plane: CSG_Plane, p: CSG_Poly, eps: f64) -> int {
	side := 0
	for v in p.verts {
		d := csg_dot(plane.normal, v) - plane.w
		if d > eps {
			side |= CSG_FRONT
		} else if d < -eps {
			side |= CSG_BACK
		}
	}
	return side
}

csg_split_poly :: proc(
	plane: CSG_Plane, p: CSG_Poly, eps: f64,
	coplanar_front, coplanar_back, front, back: ^[dynamic]CSG_Poly,
) {
	switch csg_classify(plane, p, eps) {
	case 0:
		if csg_dot(plane.normal, p.normal) >= 0 {
			append(coplanar_front, p)
		} else {
			append(coplanar_back, p)
		}
	case CSG_FRONT:
		append(front, p)
	case CSG_BACK:
		append(back, p)
	case CSG_SPANNING:
		f := make([dynamic][3]f64, 0, len(p.verts) + 2, context.temp_allocator)
		b := make([dynamic][3]f64, 0, len(p.verts) + 2, context.temp_allocator)
		for v, i in p.verts {
			next := p.verts[(i + 1) % len(p.verts)]
			d := csg_dot(plane.normal, v) - plane.w
			e := csg_dot(plane.normal, next) - plane.w
			if d >= -eps {
				append(&f, v)
			}
			if d <= eps {
				append(&b, v)
			}
			// Always interpolate from the positive end, even on reversed edges.
			if (d > eps && e < -eps) || (d < -eps && e > eps) {
				q := v + (next - v) * (d / (d - e))
				if d < 0 {
					q = next + (v - next) * (e / (e - d))
				}
				append(&f, q)
				append(&b, q)
			}
		}
		append(front, CSG_Poly{f[:], p.normal, p.w})
		append(back, CSG_Poly{b[:], p.normal, p.w})
	}
}

// Sample a fixed number of candidates. Prefer fewer splits, then smaller subtrees.
csg_choose_plane :: proc(polys: []CSG_Poly, eps: f64) -> CSG_Plane {
	best: CSG_Plane
	score := 6 * len(polys)
	count := min(5, len(polys))
	for i in 0 ..< count {
		p := polys[i * len(polys) / count]
		plane := CSG_Plane{p.normal, p.w}
		balance, splits := 0, 0
		for q in polys {
			switch csg_classify(plane, q, eps) {
			case CSG_FRONT:
				balance += 1
			case CSG_BACK:
				balance -= 1
			case CSG_SPANNING:
				splits += 1
			}
		}
		cost := 4 * splits + max(balance, -balance)
		if cost < score {
			best, score = plane, cost
		}
	}
	return best
}

csg_build :: proc(slot: ^^CSG_Node, polys: []CSG_Poly, eps: f64, depth := 0) -> bool {
	if len(polys) == 0 {
		return true
	}
	if depth >= 256 {
		return false
	}
	n := slot^
	if n == nil {
		n = new(CSG_Node, context.temp_allocator)
		n.plane = csg_choose_plane(polys, eps)
		n.polys = make([dynamic]CSG_Poly, context.temp_allocator)
		slot^ = n
	}
	f := make([dynamic]CSG_Poly, context.temp_allocator)
	b := make([dynamic]CSG_Poly, context.temp_allocator)
	for p in polys {
		csg_split_poly(n.plane, p, eps, &n.polys, &n.polys, &f, &b)
	}
	return csg_build(&n.front, f[:], eps, depth + 1) &&
	       csg_build(&n.back, b[:], eps, depth + 1)
}

csg_invert :: proc(n: ^CSG_Node) {
	if n == nil {
		return
	}
	n.plane.normal = -n.plane.normal
	n.plane.w = -n.plane.w
	for &p in n.polys {
		p.normal = -p.normal
		p.w = -p.w
		for i in 0 ..< len(p.verts) / 2 {
			j := len(p.verts) - 1 - i
			p.verts[i], p.verts[j] = p.verts[j], p.verts[i]
		}
	}
	n.front, n.back = n.back, n.front
	csg_invert(n.front)
	csg_invert(n.back)
}

csg_clip_polys :: proc(n: ^CSG_Node, polys: []CSG_Poly, eps: f64, out: ^[dynamic]CSG_Poly) {
	if len(polys) == 0 {
		return
	}
	if n == nil {
		append(out, ..polys)
		return
	}
	f := make([dynamic]CSG_Poly, context.temp_allocator)
	b := make([dynamic]CSG_Poly, context.temp_allocator)
	for p in polys {
		csg_split_poly(n.plane, p, eps, &f, &b, &f, &b)
	}
	csg_clip_polys(n.front, f[:], eps, out)
	if n.back != nil {
		csg_clip_polys(n.back, b[:], eps, out)
	}
}

csg_clip_to :: proc(n, other: ^CSG_Node, eps: f64) {
	if n == nil {
		return
	}
	kept := make([dynamic]CSG_Poly, context.temp_allocator)
	csg_clip_polys(other, n.polys[:], eps, &kept)
	n.polys = kept
	csg_clip_to(n.front, other, eps)
	csg_clip_to(n.back, other, eps)
}

csg_all_polys :: proc(n: ^CSG_Node, out: ^[dynamic]CSG_Poly) {
	if n == nil {
		return
	}
	append(out, ..n.polys[:])
	csg_all_polys(n.front, out)
	csg_all_polys(n.back, out)
}

csg_triangulate :: proc(polys: []CSG_Poly, eps: f64) -> [][3][3]f32 {
	points := make([dynamic][3]f64, context.temp_allocator)
	for p in polys {
		for &v in p.verts {
			found := false
			for q in points {
				if csg_dot(v - q, v - q) <= eps * eps {
					v = q
					found = true
					break
				}
			}
			if !found {
				append(&points, v)
			}
		}
	}

	tris := make([dynamic][3][3]f32, context.temp_allocator)
	ring := make([dynamic][3]f64, context.temp_allocator)
	for p in polys {
		clear(&ring)
		// Insert T-junctions in edge order so both faces emit identical segments.
		for a, i in p.verts {
			b := p.verts[(i + 1) % len(p.verts)]
			if a == b {
				continue
			}
			d := b - a
			length_sq := csg_dot(d, d)
			append(&ring, a)
			first := len(ring)
			for q in points {
				if q == a || q == b {
					continue
				}
				t := csg_dot(q - a, d) / length_sq
				if t <= 0 || t >= 1 {
					continue
				}
				offset := q - (a + d * t)
				if csg_dot(offset, offset) > eps * eps {
					continue
				}
				j := len(ring)
				append(&ring, q)
				for j > first && csg_dot(ring[j - 1] - a, d) > t * length_sq {
					ring[j] = ring[j - 1]
					j -= 1
				}
				ring[j] = q
			}
		}
		if len(ring) < 3 {
			continue
		}
		// An interior fan preserves collinear boundary vertices.
		center := ring[0]
		start, end := 1, 2
		if len(ring) > 3 {
			center = {}
			for v in ring {
				center += v
			}
			center /= f64(len(ring))
			start, end = 0, len(ring)
		}
		for i in start ..< end {
			v := [3][3]f64{center, ring[i], ring[(i + 1) % len(ring)]}
			tri: [3][3]f32
			for &point, k in v {
				for &coord, axis in point {
					tri[k][axis] = f32(coord)
					coord = f64(tri[k][axis])
				}
			}
			n := csg_cross(v[1] - v[0], v[2] - v[0])
			if csg_dot(n, n) > 4e-18 && csg_dot(n, p.normal) > 0 {
				append(&tris, tri)
			}
		}
	}
	return tris[:]
}

csg_boolean_mesh :: proc(
	a, b: ^mesh.Tri_Mesh, op: CSG_Op, eps := 1e-7, allocator := context.allocator,
) -> (res: mesh.Tri_Mesh, err: ir.Eval_Error) {
	if !(eps > 0) || math.is_inf(eps, 0) {
		return {}, {kind = .Param_Out_Of_Range, message = "Use a finite positive Boolean tolerance."}
	}
	left, right := csg_input(a), csg_input(b)
	if len(left) == 0 || len(right) == 0 {
		return {}, {kind = .Topology_Invalid, message = "Supply two nonempty meshes with valid, nondegenerate triangles."}
	}
	depth_error := ir.Eval_Error{
		kind = .Topology_Invalid, message = "Boolean exceeded 256 BSP levels. Simplify the input meshes.",
	}
	x, y: ^CSG_Node
	if !csg_build(&x, left, eps) || !csg_build(&y, right, eps) {
		return {}, depth_error
	}
	if op != .Union {
		csg_invert(x)
	}
	if op == .Intersect {
		csg_clip_to(y, x, eps)
		csg_invert(y)
		csg_clip_to(x, y, eps)
		csg_clip_to(y, x, eps)
	} else {
		csg_clip_to(x, y, eps)
		csg_clip_to(y, x, eps)
		csg_invert(y)
		csg_clip_to(y, x, eps)
		csg_invert(y)
	}
	polys := make([dynamic]CSG_Poly, context.temp_allocator)
	csg_all_polys(y, &polys)
	if !csg_build(&x, polys[:], eps) {
		return {}, depth_error
	}
	if op != .Union {
		csg_invert(x)
	}
	clear(&polys)
	csg_all_polys(x, &polys)
	if len(polys) == 0 {
		return {}, {}
	}
	tris := csg_triangulate(polys[:], eps)
	res = mesh.mesh_from_triangles(tris, allocator, true)
	if !res.watertight || !(res.volume_mm3 > 0) {
		mesh.mesh_destroy(&res)
		return {}, {kind = .Boolean_Non_Manifold, message = "Boolean could not close the result. Check winding and separate near-coincident faces."}
	}
	return res, {}
}

csg_boolean_with_provenance :: proc(
	doc: ^ir.Document, label: string, a, b: ^mesh.Tri_Mesh, op: CSG_Op,
	deps: []ir.Feature_Id = nil, eps := 1e-7, allocator := context.allocator,
) -> (res: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	res, err = csg_boolean_mesh(a, b, op, eps, allocator)
	if err.kind != .None {
		return {}, 0, err
	}
	kinds := [CSG_Op]ir.Feature_Kind{
		.Union = .Boolean_Union, .Subtract = .Boolean_Subtract, .Intersect = .Boolean_Intersect,
	}
	inputs := make([]ir.Entity_Id, len(deps), context.temp_allocator)
	for dep, i in deps {
		inputs[i] = ir.derive_entity_id(dep, ir.ROLE_BODY, 0, 0)
	}
	fid = ir.document_add_feature(doc, label, kinds[op], {eps, 0, 0, 0, 0, 0}, deps)
	if res.tri_count > 0 {
		body := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
		ir.document_record_provenance(doc, fid, .Created, .Body, body, inputs, ir.ROLE_BODY)
	} else {
		ir.document_record_provenance(doc, fid, .Deleted, .Body, 0, inputs, ir.ROLE_BODY)
	}
	return res, fid, {}
}

// Translate in place. Translation preserves normals, signed volume and edge incidence.
csg_translate_mesh :: proc(m: ^mesh.Tri_Mesh, delta: [3]f32) {
	for i in 0 ..< len(m.vx) {
		m.vx[i] += delta[0]
		m.vy[i] += delta[1]
		m.vz[i] += delta[2]
	}
	for i in 0 ..< m.tri_count {
		m.cx[i] += delta[0]
		m.cy[i] += delta[1]
		m.cz[i] += delta[2]
	}
	m.bounds_min += delta
	m.bounds_max += delta
}
