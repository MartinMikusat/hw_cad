package mesh

import "core:math"
import "core:strings"
import "core:testing"

count_obj_lines :: proc(txt: string, prefix: string) -> int {
	n := 0
	rest := txt
	for len(rest) > 0 {
		nl := strings.index_byte(rest, '\n')
		line: string
		if nl < 0 {
			line = rest
			rest = ""
		} else {
			line = rest[:nl]
			rest = rest[nl + 1:]
		}
		if strings.has_prefix(line, prefix) {
			n += 1
		}
	}
	return n
}

@(test)
test_box_vertex_normals_keep_90_deg_edges_sharp :: proc(t: ^testing.T) {
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	vnx, vny, vnz := compute_vertex_normals(&m, f32(45.0))
	defer delete(vnx)
	defer delete(vny)
	defer delete(vnz)

	testing.expect_value(t, len(vnx), m.tri_count * 3)
	testing.expect_value(t, len(vny), m.tri_count * 3)
	testing.expect_value(t, len(vnz), m.tri_count * 3)

	for c := 0; c < len(vnx); c += 1 {
		ti := c / 3
		dx := math.abs(f64(vnx[c]) - f64(m.nx[ti]))
		dy := math.abs(f64(vny[c]) - f64(m.ny[ti]))
		dz := math.abs(f64(vnz[c]) - f64(m.nz[ti]))
		testing.expect(
			t,
			dx < 1e-5 && dy < 1e-5 && dz < 1e-5,
			"box corner normal must match its face normal (90 deg edges stay crisp)",
		)
	}
}

@(test)
test_box_obj_encode_counts :: proc(t: ^testing.T) {
	m := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&m)

	txt := obj_encode(&m, true)
	defer delete(txt)

	testing.expect_value(t, count_obj_lines(txt, "v "), 36)
	testing.expect_value(t, count_obj_lines(txt, "vn "), 6) // deduplicated across the 6 box face normals
	testing.expect_value(t, count_obj_lines(txt, "f "), 12)

	plain := obj_encode(&m, false)
	defer delete(plain)
	testing.expect_value(t, count_obj_lines(plain, "v "), 36)
	testing.expect_value(t, count_obj_lines(plain, "vn "), 0)
	testing.expect_value(t, count_obj_lines(plain, "f "), 12)
}

@(test)
test_curved_corner_crease_blending :: proc(t: ^testing.T) {
	tri0 := [3][3]f32{
		{f32(0.0), f32(0.0), f32(0.0)},
		{f32(1.0), f32(0.0), f32(0.0)},
		{f32(0.5), f32(1.0), f32(0.0)},
	}
	tri1 := [3][3]f32{
		{f32(0.0), f32(0.0), f32(0.0)},
		{f32(1.0), f32(0.0), f32(0.0)},
		{f32(0.5), f32(0.8660254), f32(0.5)},
	}
	tris := [2][3][3]f32{tri0, tri1}
	m := mesh_from_triangles(tris[:], context.allocator, false)
	defer mesh_destroy(&m)

	dot := f64(m.nx[0]) * f64(m.nx[1]) + f64(m.ny[0]) * f64(m.ny[1]) + f64(m.nz[0]) * f64(m.nz[1])
	testing.expect(t, math.abs(dot - 0.8660254) < 1e-4, "test setup: face normals must be 30 deg apart")

	// Crease 45 deg > 30 deg: shared-position corners blend into one smooth unit normal.
	vnx, vny, vnz := compute_vertex_normals(&m, f32(45.0))
	defer delete(vnx)
	defer delete(vny)
	defer delete(vnz)

	// Corner 0 is tri0's first vertex; corner 3 is tri1's first vertex; same position.
	testing.expect(t, math.abs(f64(vnx[0]) - f64(vnx[3])) < 1e-5, "blended normal X must match across the join")
	testing.expect(t, math.abs(f64(vny[0]) - f64(vny[3])) < 1e-5, "blended normal Y must match across the join")
	testing.expect(t, math.abs(f64(vnz[0]) - f64(vnz[3])) < 1e-5, "blended normal Z must match across the join")

	blend_len := math.sqrt(
		f64(vnx[0]) * f64(vnx[0]) + f64(vny[0]) * f64(vny[0]) + f64(vnz[0]) * f64(vnz[0]),
	)
	testing.expect(t, math.abs(blend_len - 1.0) < 1e-5, "blended normal must be unit length")

	own_dot := f64(vnx[0]) * f64(m.nx[0]) + f64(vny[0]) * f64(m.ny[0]) + f64(vnz[0]) * f64(m.nz[0])
	testing.expect(t, own_dot < 0.999, "blended normal must tilt away from its own face normal")

	// Crease 15 deg < 30 deg: sharp crease keeps each corner's own face normal.
	snx, sny, snz := compute_vertex_normals(&m, f32(15.0))
	defer delete(snx)
	defer delete(sny)
	defer delete(snz)

	sharp0 := math.abs(f64(snx[0]) - f64(m.nx[0])) < 1e-5 &&
		math.abs(f64(sny[0]) - f64(m.ny[0])) < 1e-5 &&
		math.abs(f64(snz[0]) - f64(m.nz[0])) < 1e-5
	sharp1 := math.abs(f64(snx[3]) - f64(m.nx[1])) < 1e-5 &&
		math.abs(f64(sny[3]) - f64(m.ny[1])) < 1e-5 &&
		math.abs(f64(snz[3]) - f64(m.nz[1])) < 1e-5
	testing.expect(t, sharp0, "15 deg crease must keep tri0 corner normal sharp")
	testing.expect(t, sharp1, "15 deg crease must keep tri1 corner normal sharp")
}
