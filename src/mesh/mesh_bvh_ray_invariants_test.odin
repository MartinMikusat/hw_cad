package mesh

import "core:math"
import "core:mem"
import "core:testing"

mbri_Ray :: struct {
	orig: [3]f32,
	dir:  [3]f32,
}

mbri_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, leak in track.allocation_map {
		testing.expectf(
			t,
			false,
			"mbri: leaked %v bytes at %v",
			leak.size,
			leak.location,
		)
	}
	for bad in track.bad_free_array {
		testing.expectf(
			t,
			false,
			"mbri: unmatched free of %v at %v",
			bad.memory,
			bad.location,
		)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

mbri_centered_box_tris :: proc(sx, sy, sz: f32) -> [12][3][3]f32 {
	hx := sx * 0.5
	hy := sy * 0.5
	hz := sz * 0.5
	p000 := [3]f32{-hx, -hy, -hz}
	p100 := [3]f32{hx, -hy, -hz}
	p110 := [3]f32{hx, hy, -hz}
	p010 := [3]f32{-hx, hy, -hz}
	p001 := [3]f32{-hx, -hy, hz}
	p101 := [3]f32{hx, -hy, hz}
	p111 := [3]f32{hx, hy, hz}
	p011 := [3]f32{-hx, hy, hz}
	return [12][3][3]f32{
		// -Z
		{p000, p010, p110}, {p000, p110, p100},
		// +Z
		{p001, p101, p111}, {p001, p111, p011},
		// -Y
		{p000, p100, p101}, {p000, p101, p001},
		// +Y
		{p010, p011, p111}, {p010, p111, p110},
		// -X
		{p000, p001, p011}, {p000, p011, p010},
		// +X
		{p100, p110, p111}, {p100, p111, p101},
	}
}

mbri_transform_tris :: proc(tris: [][3][3]f32, angle_deg: f64, translation: [3]f32) {
	angle := angle_deg * math.PI / 180.0
	ca := f32(math.cos(angle))
	sa := f32(math.sin(angle))
	for ti := 0; ti < len(tris); ti += 1 {
		for k := 0; k < 3; k += 1 {
			p := tris[ti][k]
			x, y := p[0], p[1]
			tris[ti][k] = [3]f32{
				x * ca - y * sa + translation[0],
				x * sa + y * ca + translation[1],
				p[2] + translation[2],
			}
		}
	}
}

mbri_append_grid_face :: proc(
	tris: [][3][3]f32,
	out_idx: ^int,
	origin, u_axis, v_axis: [3]f32,
	segs: int,
) {
	for i := 0; i < segs; i += 1 {
		u0 := f32(i) / f32(segs)
		u1 := f32(i + 1) / f32(segs)
		for j := 0; j < segs; j += 1 {
			v0 := f32(j) / f32(segs)
			v1 := f32(j + 1) / f32(segs)
			p00 := origin + u_axis * u0 + v_axis * v0
			p10 := origin + u_axis * u1 + v_axis * v0
			p01 := origin + u_axis * u0 + v_axis * v1
			p11 := origin + u_axis * u1 + v_axis * v1
			idx := out_idx^
			tris[idx] = {p00, p10, p11}
			tris[idx + 1] = {p00, p11, p01}
			out_idx^ = idx + 2
		}
	}
}

mbri_subdivided_box_mesh :: proc(sx, sy, sz: f32, segs: int, allocator := context.allocator) -> Tri_Mesh {
	hx := sx * 0.5
	hy := sy * 0.5
	hz := sz * 0.5
	tri_count := 6 * segs * segs * 2
	tris := make([][3][3]f32, tri_count, allocator)
	defer delete(tris, allocator)
	out := 0
	// Each face's U x V points outward, so {p00, p10, p11} winds CCW from outside.
	mbri_append_grid_face(tris, &out, {hx, -hy, -hz}, {0, sy, 0}, {0, 0, sz}, segs)
	mbri_append_grid_face(tris, &out, {-hx, -hy, -hz}, {0, 0, sz}, {0, sy, 0}, segs)
	mbri_append_grid_face(tris, &out, {-hx, hy, -hz}, {0, 0, sz}, {sx, 0, 0}, segs)
	mbri_append_grid_face(tris, &out, {-hx, -hy, -hz}, {sx, 0, 0}, {0, 0, sz}, segs)
	mbri_append_grid_face(tris, &out, {-hx, -hy, hz}, {sx, 0, 0}, {0, sy, 0}, segs)
	mbri_append_grid_face(tris, &out, {-hx, -hy, -hz}, {0, sy, 0}, {sx, 0, 0}, segs)
	return mesh_from_triangles(tris, allocator, true)
}

mbri_moller_trumbore :: proc(m: ^Tri_Mesh, tri: int, orig, dir: [3]f32, max_t: f32) -> (t: f32, hit: bool) {
	base := tri * 3
	i0 := int(m.idx[base + 0])
	i1 := int(m.idx[base + 1])
	i2 := int(m.idx[base + 2])
	x0, y0, z0 := m.vx[i0], m.vy[i0], m.vz[i0]
	e1x, e1y, e1z := m.vx[i1] - x0, m.vy[i1] - y0, m.vz[i1] - z0
	e2x, e2y, e2z := m.vx[i2] - x0, m.vy[i2] - y0, m.vz[i2] - z0
	hx := dir[1] * e2z - dir[2] * e2y
	hy := dir[2] * e2x - dir[0] * e2z
	hz := dir[0] * e2y - dir[1] * e2x
	a := e1x * hx + e1y * hy + e1z * hz
	if a == 0 {
		return 0, false
	}
	dir_mag := math.abs(dir[0]) + math.abs(dir[1]) + math.abs(dir[2])
	mag := (math.abs(e1x) + math.abs(e1y) + math.abs(e1z)) *
	       (math.abs(e2x) + math.abs(e2y) + math.abs(e2z)) *
	       dir_mag
	if !(math.abs(a) > 1e-9 * max(1e-12, mag)) {
		return 0, false
	}
	f := 1.0 / a
	sx := orig[0] - x0
	sy := orig[1] - y0
	sz := orig[2] - z0
	u := f * (sx * hx + sy * hy + sz * hz)
	bary_eps := f32(1e-6)
	if u < -bary_eps || u > 1.0 + bary_eps {
		return 0, false
	}
	qx := sy * e1z - sz * e1y
	qy := sz * e1x - sx * e1z
	qz := sx * e1y - sy * e1x
	v := f * (dir[0] * qx + dir[1] * qy + dir[2] * qz)
	if v < -bary_eps || u + v > 1.0 + bary_eps {
		return 0, false
	}
	t = f * (e2x * qx + e2y * qy + e2z * qz)
	if t <= 1e-5 || t >= max_t {
		return 0, false
	}
	return t, true
}

mbri_naive_scan :: proc(m: ^Tri_Mesh, orig, dir: [3]f32, max_t: f32) -> (hit: bool, t_best: f32) {
	t_best = max_t
	for tri := 0; tri < m.tri_count; tri += 1 {
		t, ok := mbri_moller_trumbore(m, tri, orig, dir, t_best)
		if ok {
			hit = true
			t_best = t
		}
	}
	return
}

@(test)
test_mbri_ray_nearest_box_six_faces :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		mbri_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	tris := mbri_centered_box_tris(20, 30, 40)
	m := mesh_from_triangles(tris[:], alloc, true)
	defer mesh_destroy(&m)
	b := bvh_build(&m, alloc)
	defer bvh_destroy(&b)

	origs := [6][3]f32{
		{100, 0, 0},
		{-100, 0, 0},
		{0, 100, 0},
		{0, -100, 0},
		{0, 0, 100},
		{0, 0, -100},
	}
	dirs := [6][3]f32{
		{-1, 0, 0},
		{1, 0, 0},
		{0, -1, 0},
		{0, 1, 0},
		{0, 0, -1},
		{0, 0, 1},
	}
	expect_t := [6]f32{90, 90, 85, 85, 80, 80}
	for i := 0; i < 6; i += 1 {
		hit := bvh_ray_nearest(&b, &m, origs[i], dirs[i], 1000.0)
		testing.expectf(t, hit.hit, "ray %d must hit box", i)
		testing.expectf(
			t,
			math.abs(hit.t - expect_t[i]) <= 1e-4,
			"ray %d expected t=%v got %v",
			i,
			expect_t[i],
			hit.t,
		)
		testing.expectf(
			t,
			bvh_ray_occluded(&b, &m, origs[i], dirs[i], 120.0),
			"ray %d must occlude within 120 mm",
			i,
		)
		testing.expectf(
			t,
			!bvh_ray_occluded(&b, &m, origs[i], dirs[i], 50.0),
			"ray %d must not occlude within 50 mm",
			i,
		)
	}
}

@(test)
test_mbri_ray_misses_and_degenerate :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		mbri_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	tris := mbri_centered_box_tris(20, 30, 40)
	m := mesh_from_triangles(tris[:], alloc, true)
	defer mesh_destroy(&m)
	b := bvh_build(&m, alloc)
	defer bvh_destroy(&b)

	// Off-axis miss: parallel to XY at z=100, far above the 40 mm tall box.
	miss := bvh_ray_nearest(&b, &m, {0, 0, 100}, {1, 0, 0}, 1000.0)
	testing.expect(t, !miss.hit, "off-axis ray must miss")
	testing.expect_value(t, miss.t, 1000.0)
	testing.expect(
		t,
		!bvh_ray_occluded(&b, &m, {0, 0, 100}, {1, 0, 0}, 1000.0),
		"off-axis ray must not occlude",
	)

	// Ray pointing away from the box.
	away := bvh_ray_nearest(&b, &m, {100, 0, 0}, {1, 0, 0}, 1000.0)
	testing.expect(t, !away.hit, "ray pointing away must miss")
	testing.expect_value(t, away.t, 1000.0)
	testing.expect(
		t,
		!bvh_ray_occluded(&b, &m, {100, 0, 0}, {1, 0, 0}, 1000.0),
		"ray pointing away must not occlude",
	)

	// Zero-length direction from inside the box must not crash or report a hit.
	zero := bvh_ray_nearest(&b, &m, {0, 0, 0}, {0, 0, 0}, 1000.0)
	testing.expect(t, !zero.hit, "zero-length direction must miss")
	testing.expect_value(t, zero.t, 1000.0)
	testing.expect(
		t,
		!bvh_ray_occluded(&b, &m, {0, 0, 0}, {0, 0, 0}, 1000.0),
		"zero-length direction must not occlude",
	)

	// Empty mesh BVH: build and query must be safe and report clean misses.
	empty: Tri_Mesh
	defer mesh_destroy(&empty)
	eb := bvh_build(&empty, alloc)
	defer bvh_destroy(&eb)
	ehit := bvh_ray_nearest(&eb, &empty, {0, 0, 100}, {0, 0, -1}, 1000.0)
	testing.expect(t, !ehit.hit, "empty mesh must miss")
	testing.expect_value(t, ehit.t, 1000.0)
	testing.expect(
		t,
		!bvh_ray_occluded(&eb, &empty, {0, 0, 100}, {0, 0, -1}, 1000.0),
		"empty mesh must not occlude",
	)
}

@(test)
test_mbri_volume_area_rigid_invariance :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		mbri_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	tris := mbri_centered_box_tris(20, 30, 40)
	mbri_transform_tris(tris[:], 37.0, {123, -456, 789})
	m := mesh_from_triangles(tris[:], alloc, true)
	defer mesh_destroy(&m)

	testing.expect(t, m.watertight, "translated and rotated box must stay watertight")
	testing.expectf(
		t,
		math.abs(m.volume_mm3 - 24000.0) < 1.0,
		"volume must stay 24000 mm^3, got %v",
		m.volume_mm3,
	)
	testing.expectf(
		t,
		math.abs(m.surface_area_mm2 - 5200.0) < 1.0,
		"surface area must stay 5200 mm^2, got %v",
		m.surface_area_mm2,
	)
}

@(test)
test_mbri_ray_matches_naive_scan :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		mbri_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	m := mbri_subdivided_box_mesh(20, 30, 40, 4, alloc)
	defer mesh_destroy(&m)
	testing.expect(t, m.tri_count > 100, "subdivided box must exceed 100 triangles")
	b := bvh_build(&m, alloc)
	defer bvh_destroy(&b)

	rays := [24]mbri_Ray{}
	offsets := [4][2]f32{
		{-3, -4},
		{2, 1},
		{-1, 5},
		{4, -2},
	}
	ray_idx := 0
	for face := 0; face < 6; face += 1 {
		for k := 0; k < 4; k += 1 {
			a := offsets[k][0]
			b_off := offsets[k][1]
			switch face {
			case 0:
				rays[ray_idx] = mbri_Ray{orig = {100, a, b_off}, dir = {-1, 0, 0}}
			case 1:
				rays[ray_idx] = mbri_Ray{orig = {-100, a, b_off}, dir = {1, 0, 0}}
			case 2:
				rays[ray_idx] = mbri_Ray{orig = {a, 100, b_off}, dir = {0, -1, 0}}
			case 3:
				rays[ray_idx] = mbri_Ray{orig = {a, -100, b_off}, dir = {0, 1, 0}}
			case 4:
				rays[ray_idx] = mbri_Ray{orig = {a, b_off, 100}, dir = {0, 0, -1}}
			case 5:
				rays[ray_idx] = mbri_Ray{orig = {a, b_off, -100}, dir = {0, 0, 1}}
			}
			ray_idx += 1
		}
	}

	for i := 0; i < 24; i += 1 {
		ray := rays[i]
		hit := bvh_ray_nearest(&b, &m, ray.orig, ray.dir, 1000.0)
		naive_hit, naive_t := mbri_naive_scan(&m, ray.orig, ray.dir, 1000.0)
		testing.expectf(t, hit.hit, "ray %d must hit subdivided box", i)
		testing.expectf(
			t,
			hit.hit == naive_hit,
			"ray %d hit mismatch: bvh=%v naive=%v",
			i,
			hit.hit,
			naive_hit,
		)
		if hit.hit && naive_hit {
			testing.expectf(
				t,
				math.abs(hit.t - naive_t) <= 1e-4,
				"ray %d distance mismatch: bvh=%v naive=%v",
				i,
				hit.t,
				naive_t,
			)
		}
	}
}
