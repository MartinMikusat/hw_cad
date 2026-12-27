package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Verify the topological feature recognizer against analytic solids — a
//       box that must yield exactly six planes, a cylinder that must yield two
//       end caps plus one boss, and the real NEMA 17 plate where every M3 hole and
//       the centre bore must come back as a cylinder hole.
// Wiring: Builds bare mesh.Tri_Mesh fixtures and feeds feature_rec.odin; the plate
//         case reuses make_bolt_circle_plate_mesh from pattern_holes.odin.

// Axis-aligned box centered on the origin, outward wound, 12 triangles.
featrec_box_mesh :: proc(sx, sy, sz: f64, allocator := context.allocator) -> mesh.Tri_Mesh {
	hx, hy, hz := sx * 0.5, sy * 0.5, sz * 0.5
	v := [8][3]f32{
		{-f32(hx), -f32(hy), -f32(hz)},
		{f32(hx), -f32(hy), -f32(hz)},
		{f32(hx), f32(hy), -f32(hz)},
		{-f32(hx), f32(hy), -f32(hz)},
		{-f32(hx), -f32(hy), f32(hz)},
		{f32(hx), -f32(hy), f32(hz)},
		{f32(hx), f32(hy), f32(hz)},
		{-f32(hx), f32(hy), f32(hz)},
	}
	temp := context.temp_allocator
	tris := make([dynamic][3][3]f32, 0, 12, temp)
	defer delete(tris)
	quad :: proc(dst: ^[dynamic][3][3]f32, a, b, c, d: [3]f32) {
		append(dst, [3][3]f32{a, b, c})
		append(dst, [3][3]f32{a, c, d})
	}
	quad(&tris, v[0], v[3], v[2], v[1]) // -z
	quad(&tris, v[4], v[5], v[6], v[7]) // +z
	quad(&tris, v[0], v[1], v[5], v[4]) // -y
	quad(&tris, v[2], v[3], v[7], v[6]) // +y
	quad(&tris, v[3], v[0], v[4], v[7]) // -x
	quad(&tris, v[1], v[2], v[6], v[5]) // +x
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// Closed vertical cylinder over z in [0, h] with fan caps, `segs` facets.
featrec_cylinder_mesh :: proc(r, h: f64, segs: int, allocator := context.allocator) -> mesh.Tri_Mesh {
	n := max(segs, 6)
	temp := context.temp_allocator
	ring := make([][3]f32, n * 2, temp)
	defer delete(ring, temp)
	step := 2.0 * math.PI / f64(n)
	for i in 0 ..< n {
		ang := step * f64(i)
		x := f32(r * math.cos(ang))
		y := f32(r * math.sin(ang))
		ring[i] = [3]f32{x, y, 0}
		ring[n + i] = [3]f32{x, y, f32(h)}
	}
	tris := make([dynamic][3][3]f32, 0, n * 4, temp)
	defer delete(tris)
	top_center := [3]f32{0, 0, f32(h)}
	bot_center := [3]f32{0, 0, 0}
	for i in 0 ..< n {
		j := (i + 1) % n
		append(&tris, [3][3]f32{ring[i], ring[j], ring[n + j]})
		append(&tris, [3][3]f32{ring[i], ring[n + j], ring[n + i]})
		append(&tris, [3][3]f32{top_center, ring[n + i], ring[n + j]})
		append(&tris, [3][3]f32{bot_center, ring[j], ring[i]})
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

featrec_count_kinds :: proc(fr: ^Feature_Recognition, planes, holes, bosses: ^int) {
	planes^ = 0
	holes^ = 0
	bosses^ = 0
	for f in fr.features {
		switch f.kind {
		case .Plane:
			planes^ += 1
		case .Cylinder_Hole:
			holes^ += 1
		case .Cylinder_Boss:
			bosses^ += 1
		case .Unknown:
		}
	}
}

@(test)
test_featrec_box_six_planes :: proc(t: ^testing.T) {
	m := featrec_box_mesh(20.0, 30.0, 40.0)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, m.tri_count == 12, "box fixture must be 12 triangles, got %d", m.tri_count)
	testing.expectf(
		t,
		m.volume_mm3 > 0 && math.abs(m.volume_mm3 - 24000.0) < 1.0,
		"box fixture must be outward wound and 24000 mm^3, got %.3f mm^3",
		m.volume_mm3,
	)

	fr := recognize_mesh_features(&m)
	defer feature_recognition_destroy(&fr)

	planes, holes, bosses := 0, 0, 0
	featrec_count_kinds(&fr, &planes, &holes, &bosses)
	testing.expectf(t, planes == 6, "box must yield exactly 6 plane features, got %d", planes)
	testing.expectf(t, holes == 0 && bosses == 0, "a box has no cylinders, got %d holes / %d bosses", holes, bosses)

	total := 0.0
	for f in fr.features {
		if f.kind == .Plane {
			total += f.area_mm2
		}
	}
	want := 2.0 * (600.0 + 800.0 + 1200.0)
	testing.expectf(
		t,
		math.abs(total - want) < want * 0.005,
		"planar area %.4f mm^2 must match the analytic %.4f mm^2 within 0.5%%",
		total,
		want,
	)

	testing.expect_value(t, len(fr.tri_to_id), m.tri_count)
	unassigned := 0
	for id in fr.tri_to_id {
		if id < 0 {
			unassigned += 1
		}
	}
	testing.expectf(t, unassigned == 0, "every box triangle must belong to a feature, %d unassigned", unassigned)

	for f in fr.features {
		label := format_rec_feature(f)
		testing.expectf(t, len(label) > 0, "feature label must not be empty")
		testing.expectf(t, f.tri_count >= 1, "feature must own at least one triangle")
	}
}

@(test)
test_featrec_cylinder_boss :: proc(t: ^testing.T) {
	m := featrec_cylinder_mesh(8.0, 20.0, 48)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, m.volume_mm3 > 0, "cylinder fixture must be outward wound, got %.3f mm^3", m.volume_mm3)

	fr := recognize_mesh_features(&m)
	defer feature_recognition_destroy(&fr)

	planes, holes, bosses := 0, 0, 0
	featrec_count_kinds(&fr, &planes, &holes, &bosses)
	testing.expectf(t, planes == 2, "cylinder must yield 2 planar end caps, got %d", planes)
	testing.expectf(t, holes == 0, "a solid cylinder has no holes, got %d", holes)
	testing.expectf(t, bosses == 1, "cylinder wall must be one boss, got %d", bosses)

	found := false
	boss: Rec_Feature
	for f in fr.features {
		if f.kind == .Cylinder_Boss {
			boss = f
			found = true
		}
	}
	testing.expect(t, found, "no cylinder boss feature was emitted")
	if found {
		testing.expectf(
			t,
			math.abs(boss.radius - 8.0) <= 0.15,
			"boss radius %.4f mm must be 8 mm +/- 0.15 mm",
			boss.radius,
		)
		testing.expectf(
			t,
			math.abs(boss.depth - 20.0) <= 0.1,
			"boss depth %.4f mm must be 20 mm +/- 0.1 mm",
			boss.depth,
		)
		testing.expectf(
			t,
			math.abs(math.abs(boss.normal[2]) - 1.0) <= 0.02,
			"boss axis must be the Z axis, got (%g, %g, %g)",
			boss.normal[0],
			boss.normal[1],
			boss.normal[2],
		)
	}
}

@(test)
test_featrec_nema17_holes :: proc(t: ^testing.T) {
	spec := pattern_holes_nema17_spec()
	m, msg, ok := make_bolt_circle_plate_mesh(spec)
	testing.expect(t, ok, msg)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	fr := recognize_mesh_features(&m)
	defer feature_recognition_destroy(&fr)

	holes := 0
	bore_found := false
	m3_found := 0
	for f in fr.features {
		if f.kind != .Cylinder_Hole {
			continue
		}
		holes += 1
		if math.abs(f.radius - 11.1) <= 0.2 {
			bore_found = true
		}
		if math.abs(f.radius - 1.65) <= 0.1 {
			m3_found += 1
		}
	}
	testing.expectf(
		t,
		holes >= 5,
		"NEMA 17 plate must yield at least 5 cylinder holes (4x M3 + centre bore), got %d",
		holes,
	)
	testing.expectf(
		t,
		bore_found,
		"the r=11.1 mm centre bore was not recognized as a cylinder hole",
	)
	testing.expectf(t, m3_found >= 4, "recognized %d of the 4 M3 r=1.65 mm holes", m3_found)
}

@(test)
test_featrec_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	cyl := featrec_cylinder_mesh(8.0, 20.0, 48, alloc)
	fr := recognize_mesh_features(&cyl, allocator = alloc)
	testing.expectf(t, len(fr.features) > 0, "cylinder must produce features")
	feature_recognition_destroy(&fr)
	testing.expect_value(t, len(fr.features), 0)
	testing.expect_value(t, len(fr.tri_to_id), 0)
	mesh.mesh_destroy(&cyl)

	plate, msg, ok := make_bolt_circle_plate_mesh(pattern_holes_nema17_spec(), alloc)
	testing.expect(t, ok, msg)
	if ok {
		fr_plate := recognize_mesh_features(&plate, allocator = alloc)
		testing.expectf(t, len(fr_plate.features) > 0, "plate must produce features")
		feature_recognition_destroy(&fr_plate)
		mesh.mesh_destroy(&plate)
	}

	// An empty mesh must not allocate anything that the caller cannot free.
	empty: mesh.Tri_Mesh
	empty_fr := recognize_mesh_features(&empty, allocator = alloc)
	feature_recognition_destroy(&empty_fr)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
