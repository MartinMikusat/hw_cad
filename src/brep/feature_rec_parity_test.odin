package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import "hwcad:mesh"

// Role: Kasa cylinder/plane feature-recognition and reverse-engineering accuracy guards for
//       feature_rec.odin and reverse_hwcad.odin. A bolt-circle plate must return every bore with
//       sub-0.05 mm centre/radius error, a solid cylinder must stay a `.Cylinder_Boss` while a
//       box-minus-cylinder bore must stay a `.Cylinder_Hole`, a 30 deg tilted hole must still be
//       recognized (and must be reported as a `#` comment by the reverse pass, never as broken
//       syntax), and empty/degenerate meshes must not panic, emit NaN/Inf, or leak.
// Wiring: pattern_holes.odin (make_bolt_circle_plate_mesh + Bolt_Circle_Plate_Spec) supplies the
//         plate fixtures, mesh.mesh_from_triangles builds the bare cylinder/degenerate fixtures, and
//         feature_rec.odin / reverse_hwcad.odin are the systems under test. Every case runs on a
//         core:mem Tracking_Allocator owned by the outer @(test), which only inspects the tracker
//         after the helper that owns all `defer`s has returned.

frp_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Analytic area of the regular `segs`-gon the tessellator actually emits for a circle of radius r,
// so plate-face area expectations are compared against the tessellated truth, not a pie-in-the-sky
// continuous circle.
frp_poly_area :: proc(r: f64, segs: int) -> f64 {
	n := f64(max(segs, 3))
	return 0.5 * n * r * r * math.sin(2.0 * math.PI / n)
}

frp_feature_finite :: proc(f: Rec_Feature) -> bool {
	if !frp_finite(f.area_mm2) || !frp_finite(f.radius) || !frp_finite(f.depth) {
		return false
	}
	for v in f.centroid {
		if !frp_finite(v) {
			return false
		}
	}
	for v in f.normal {
		if !frp_finite(v) {
			return false
		}
	}
	return true
}

// Closed vertical cylinder over z in [0, h], outward wound, fan caps, `segs` wall facets.
frp_cylinder_mesh :: proc(r, h: f64, segs: int, allocator: mem.Allocator) -> mesh.Tri_Mesh {
	n := max(segs, 8)
	temp := context.temp_allocator
	ring := make([][3]f32, n * 2, temp)
	defer delete(ring, temp)
	step := 2.0 * math.PI / f64(n)
	for i in 0 ..< n {
		ang := step * f64(i)
		x := f32(r * math.cos(ang))
		y := f32(r * math.sin(ang))
		ring[i] = [3]f32{x, y, 0.0}
		ring[n + i] = [3]f32{x, y, f32(h)}
	}
	tris := make([dynamic][3][3]f32, 0, n * 4, temp)
	defer delete(tris)
	top_center := [3]f32{0.0, 0.0, f32(h)}
	bot_center := [3]f32{0.0, 0.0, 0.0}
	for i in 0 ..< n {
		j := (i + 1) % n
		append(&tris, [3][3]f32{ring[i], ring[j], ring[n + j]})
		append(&tris, [3][3]f32{ring[i], ring[n + j], ring[n + i]})
		append(&tris, [3][3]f32{top_center, ring[n + i], ring[n + j]})
		append(&tris, [3][3]f32{bot_center, ring[j], ring[i]})
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

// Rigid rotation of every mesh vertex by `theta` about the +X axis: +Z maps to (0, -sin, cos).
frp_rotate_x_mesh :: proc(src: ^mesh.Tri_Mesh, theta: f64, allocator: mem.Allocator) -> mesh.Tri_Mesh {
	tc := len(src.idx) / 3
	temp := context.temp_allocator
	tris := make([][3][3]f32, tc, temp)
	defer delete(tris, temp)
	c := math.cos(theta)
	s := math.sin(theta)
	for t in 0 ..< tc {
		tri: [3][3]f32
		for k in 0 ..< 3 {
			i := int(src.idx[t * 3 + k])
			x := f64(src.vx[i])
			y := f64(src.vy[i])
			z := f64(src.vz[i])
			tri[k] = [3]f32{f32(x), f32(y * c - z * s), f32(y * s + z * c)}
		}
		tris[t] = tri
	}
	return mesh.mesh_from_triangles(tris[:], allocator, true)
}

frp_count_kinds :: proc(fr: ^Feature_Recognition, planes, holes, bosses: ^int) {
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

// A hole is "the same hole" only when its fitted axis point and radius both agree: a Kasa fit over
// tessellated wall vertices lands essentially on the analytic circle, so 0.05 mm is generous.
frp_hole_matches :: proc(f: Rec_Feature, cx, cy, r, tol: f64) -> bool {
	if f.kind != .Cylinder_Hole {
		return false
	}
	if math.abs(f.radius - r) > tol {
		return false
	}
	dx := f.centroid[0] - cx
	dy := f.centroid[1] - cy
	return math.sqrt(dx * dx + dy * dy) <= tol
}

// --- 1. bolt-circle plate: every bore's centre and radius, plus the end faces ---------------------

frp_multi_hole_plate_impl :: proc(t: ^testing.T, alloc: mem.Allocator) {
	spec := Bolt_Circle_Plate_Spec {
		outer_w_mm       = 42.3,
		outer_h_mm       = 42.3,
		thickness_mm     = 5.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 15.5,
		hole_count       = 4,
		hole_r_mm        = 1.65,
		center_bore_r_mm = 5.5,
		start_angle_rad  = 0.0,
		segs             = 48,
	}
	m, msg, built := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expect(t, built, msg)
	if !built {
		return
	}
	defer mesh.mesh_destroy(&m)
	testing.expectf(
		t,
		m.volume_mm3 > 0,
		"plate fixture must be outward wound, got %.3f mm^3",
		m.volume_mm3,
	)

	fr := recognize_mesh_features(&m, allocator = alloc)
	defer feature_recognition_destroy(&fr)

	planes, holes, bosses := 0, 0, 0
	frp_count_kinds(&fr, &planes, &holes, &bosses)
	testing.expectf(t, holes == 5, "plate must yield 5 cylinder holes (4x M3 + bore), got %d", holes)
	testing.expectf(t, bosses == 0, "a drilled plate has no bosses, got %d", bosses)
	testing.expectf(t, planes == 6, "plate must yield 6 planar faces (2 caps + 4 walls), got %d", planes)

	// Five holes: the r=5.5 centre bore and four r=1.65 M3 clearance holes on the R=15.5 circle.
	want_centers := [5][2]f64{{0.0, 0.0}, {15.5, 0.0}, {0.0, 15.5}, {-15.5, 0.0}, {0.0, -15.5}}
	want_radii := [5]f64{5.5, 1.65, 1.65, 1.65, 1.65}
	tol := 0.05

	used := make([]bool, len(fr.features), context.temp_allocator)
	defer delete(used, context.temp_allocator)

	for w in 0 ..< len(want_centers) {
		matched := false
		for f, fi in fr.features {
			if used[fi] {
				continue
			}
			if !frp_hole_matches(f, want_centers[w][0], want_centers[w][1], want_radii[w], tol) {
				continue
			}
			used[fi] = true
			matched = true
			testing.expectf(
				t,
				math.abs(math.abs(f.normal[2]) - 1.0) <= 1.0e-6,
				"hole %d axis must be +/-Z, got (%g, %g, %g)",
				w + 1,
				f.normal[0],
				f.normal[1],
				f.normal[2],
			)
			testing.expectf(
				t,
				math.abs(f.depth - 5.0) <= tol,
				"hole %d depth %.5f mm must be the 5 mm plate thickness +/- %.2f mm",
				w + 1,
				f.depth,
				tol,
			)
			break
		}
		if !matched {
			// Report the best candidate so a failure names the actual error, not just "not found".
			best_dr, best_dc := math.INF_F64, math.INF_F64
			for f in fr.features {
				if f.kind != .Cylinder_Hole {
					continue
				}
				dr := math.abs(f.radius - want_radii[w])
				dx := f.centroid[0] - want_centers[w][0]
				dy := f.centroid[1] - want_centers[w][1]
				dc := math.sqrt(dx * dx + dy * dy)
				best_dr = min(best_dr, dr)
				best_dc = min(best_dc, dc)
			}
			testing.expectf(
				t,
				false,
				"hole %d (center %.3f,%.3f r=%.3f) not recovered within %.2f mm; best radius err %.5f mm, best center err %.5f mm",
				w + 1,
				want_centers[w][0],
				want_centers[w][1],
				want_radii[w],
				tol,
				best_dr,
				best_dc,
			)
		}
	}

	// The two end faces must come back as the +/-Z planes with the drilled area removed.
	want_face := 42.3 * 42.3 - frp_poly_area(5.5, 48) - 4.0 * frp_poly_area(1.65, 48)
	top_area, bot_area := 0.0, 0.0
	for f in fr.features {
		if f.kind != .Plane {
			continue
		}
		if f.normal[2] > 0.99 {
			top_area = max(top_area, f.area_mm2)
		} else if f.normal[2] < -0.99 {
			bot_area = max(bot_area, f.area_mm2)
		}
	}
	testing.expectf(
		t,
		math.abs(top_area - want_face) <= want_face * 0.02,
		"top face area %.4f mm^2 must match the drilled %.4f mm^2 within 2%%",
		top_area,
		want_face,
	)
	testing.expectf(
		t,
		math.abs(bot_area - want_face) <= want_face * 0.02,
		"bottom face area %.4f mm^2 must match the drilled %.4f mm^2 within 2%%",
		bot_area,
		want_face,
	)

	testing.expect_value(t, len(fr.tri_to_id), m.tri_count)
	unassigned := 0
	for id in fr.tri_to_id {
		if id < 0 {
			unassigned += 1
		}
	}
	testing.expectf(t, unassigned == 0, "every plate triangle must belong to a feature, %d unassigned", unassigned)
	for f in fr.features {
		testing.expectf(t, frp_feature_finite(f), "recognized feature carries NaN/Inf: %#v", f)
	}
}

@(test)
test_feature_rec_multi_hole_plate_radii_and_centers :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	frp_multi_hole_plate_impl(t, alloc)

	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%d block(s) leaked by multi-hole plate recognition",
		len(tracker.allocation_map),
	)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// --- 2. boss vs hole sign classification --------------------------------------------------------

frp_boss_vs_hole_impl :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Standalone solid cylinder: outward wall normals must classify as a boss.
	boss_mesh := frp_cylinder_mesh(6.0, 18.0, 48, alloc)
	defer mesh.mesh_destroy(&boss_mesh)
	testing.expectf(
		t,
		boss_mesh.volume_mm3 > 0,
		"solid cylinder fixture must be outward wound, got %.3f mm^3",
		boss_mesh.volume_mm3,
	)

	fr_boss := recognize_mesh_features(&boss_mesh, allocator = alloc)
	defer feature_recognition_destroy(&fr_boss)

	bp, bh, bb := 0, 0, 0
	frp_count_kinds(&fr_boss, &bp, &bh, &bb)
	testing.expectf(t, bb == 1, "solid cylinder must yield exactly one boss, got %d", bb)
	testing.expectf(t, bh == 0, "solid cylinder must yield no holes, got %d", bh)
	testing.expectf(t, bp == 2, "solid cylinder must yield 2 end caps, got %d", bp)
	boss_ok := false
	for f in fr_boss.features {
		if f.kind != .Cylinder_Boss {
			continue
		}
		boss_ok = true
		testing.expectf(t, math.abs(f.radius - 6.0) <= 0.05, "boss radius %.5f mm must be 6 mm +/- 0.05", f.radius)
		testing.expectf(t, math.abs(f.depth - 18.0) <= 0.05, "boss depth %.5f mm must be 18 mm +/- 0.05", f.depth)
		testing.expectf(
			t,
			math.abs(math.abs(f.normal[2]) - 1.0) <= 1.0e-6,
			"boss axis must be +/-Z, got (%g, %g, %g)",
			f.normal[0],
			f.normal[1],
			f.normal[2],
		)
	}
	testing.expect(t, boss_ok, "solid cylinder emitted no .Cylinder_Boss feature")

	// The same cylinder subtracted from a block: inward wall normals must classify as a hole.
	spec := Bolt_Circle_Plate_Spec {
		outer_w_mm       = 30.0,
		outer_h_mm       = 30.0,
		thickness_mm     = 4.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 0.0,
		hole_count       = 0,
		hole_r_mm        = 0.0,
		center_bore_r_mm = 4.0,
		start_angle_rad  = 0.0,
		segs             = 48,
	}
	bore_mesh, msg, built := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expect(t, built, msg)
	if !built {
		return
	}
	defer mesh.mesh_destroy(&bore_mesh)
	testing.expectf(
		t,
		bore_mesh.volume_mm3 > 0,
		"box-minus-bore fixture must be outward wound, got %.3f mm^3",
		bore_mesh.volume_mm3,
	)

	fr_bore := recognize_mesh_features(&bore_mesh, allocator = alloc)
	defer feature_recognition_destroy(&fr_bore)

	hp, hh, hb := 0, 0, 0
	frp_count_kinds(&fr_bore, &hp, &hh, &hb)
	testing.expectf(t, hh == 1, "box-minus-bore must yield exactly one hole, got %d", hh)
	testing.expectf(t, hb == 0, "box-minus-bore must yield no bosses, got %d", hb)
	testing.expectf(t, hp == 6, "box-minus-bore must yield 6 planar faces, got %d", hp)
	hole_ok := false
	for f in fr_bore.features {
		if f.kind != .Cylinder_Hole {
			continue
		}
		hole_ok = true
		testing.expectf(t, math.abs(f.radius - 4.0) <= 0.05, "bore radius %.5f mm must be 4 mm +/- 0.05", f.radius)
		testing.expectf(t, math.abs(f.depth - 4.0) <= 0.05, "bore depth %.5f mm must be 4 mm +/- 0.05", f.depth)
		testing.expectf(
			t,
			math.abs(f.centroid[0]) <= 0.05 && math.abs(f.centroid[1]) <= 0.05,
			"bore centre (%.5f, %.5f) must be the block centre within 0.05 mm",
			f.centroid[0],
			f.centroid[1],
		)
		testing.expectf(
			t,
			math.abs(math.abs(f.normal[2]) - 1.0) <= 1.0e-6,
			"bore axis must be +/-Z, got (%g, %g, %g)",
			f.normal[0],
			f.normal[1],
			f.normal[2],
		)
	}
	testing.expect(t, hole_ok, "box-minus-bore emitted no .Cylinder_Hole feature")

	for f in fr_boss.features {
		testing.expectf(t, frp_feature_finite(f), "boss feature carries NaN/Inf: %#v", f)
	}
	for f in fr_bore.features {
		testing.expectf(t, frp_feature_finite(f), "bore feature carries NaN/Inf: %#v", f)
	}
}

@(test)
test_feature_rec_cylinder_boss_vs_hole_sign :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	frp_boss_vs_hole_impl(t, alloc)

	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%d block(s) leaked by boss/hole sign recognition",
		len(tracker.allocation_map),
	)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// --- 3. tilted hole axis recovery + reverse-engineer comment fallback ----------------------------

frp_tilted_hole_impl :: proc(t: ^testing.T, alloc: mem.Allocator) {
	spec := Bolt_Circle_Plate_Spec {
		outer_w_mm       = 30.0,
		outer_h_mm       = 30.0,
		thickness_mm     = 5.0,
		corner_r_mm      = 0.0,
		bolt_circle_r_mm = 10.0,
		hole_count       = 1,
		hole_r_mm        = 2.5,
		center_bore_r_mm = 0.0,
		start_angle_rad  = 0.0,
		segs             = 48,
	}
	flat, msg, built := make_bolt_circle_plate_mesh(spec, alloc)
	testing.expect(t, built, msg)
	if !built {
		return
	}
	defer mesh.mesh_destroy(&flat)

	theta := math.PI / 6.0 // 30 degrees about +X: the plate's +Z axis maps to (0, -sin, cos).
	tilted := frp_rotate_x_mesh(&flat, theta, alloc)
	defer mesh.mesh_destroy(&tilted)
	testing.expect_value(t, tilted.tri_count, flat.tri_count)

	fr := recognize_mesh_features(&tilted, allocator = alloc)
	defer feature_recognition_destroy(&fr)

	want := [3]f64{0.0, -math.sin(theta), math.cos(theta)}
	hole_found := false
	for f in fr.features {
		if f.kind != .Cylinder_Hole {
			continue
		}
		hole_found = true
		nlen := math.sqrt(f.normal[0] * f.normal[0] + f.normal[1] * f.normal[1] + f.normal[2] * f.normal[2])
		testing.expectf(t, nlen > 0.5, "tilted hole axis must be a unit vector, |axis| = %g", nlen)
		if !(nlen > 0.0) {
			continue
		}
		dot := (f.normal[0] * want[0] + f.normal[1] * want[1] + f.normal[2] * want[2]) / nlen
		dot = min(max(dot, -1.0), 1.0)
		// Up to sign: the fitted axis may come back as the hole's inward axis.
		ang := math.acos(math.abs(dot)) * 180.0 / math.PI
		testing.expectf(
			t,
			ang <= 1.0,
			"tilted hole axis (%g, %g, %g) is %.5f deg from the rotated (0, -sin 30, cos 30), must be <= 1 deg",
			f.normal[0],
			f.normal[1],
			f.normal[2],
			ang,
		)
		testing.expectf(t, math.abs(f.radius - 2.5) <= 0.05, "tilted hole radius %.5f mm must be 2.5 mm +/- 0.05", f.radius)
		testing.expectf(t, math.abs(f.depth - 5.0) <= 0.05, "tilted hole depth %.5f mm must be 5 mm +/- 0.05", f.depth)
	}
	testing.expect(t, hole_found, "the 30 deg tilted plate hole was not recognized at all")

	// `.hwcad` cylinders extrude +Z only, so a tilted bore has no legal text form: the reverse pass
	// must report it as a `#` comment and emit no cut, instead of writing broken syntax.
	text, holes_emitted, rev_ok := reverse_features_to_hwcad(
		&tilted,
		&fr,
		Reverse_HWCAD_Options{doc_name = "tilted_plate", emit_params = true},
		alloc,
	)
	testing.expect(t, rev_ok, "reverse_features_to_hwcad must accept the tilted but watertight plate")
	if !rev_ok {
		return
	}
	defer delete(text, alloc)

	testing.expectf(t, holes_emitted == 0, "a tilted hole must not be emitted as a cut, got %d holes", holes_emitted)
	testing.expectf(
		t,
		strings.contains(text, "# skipped tilted hole"),
		"the tilted hole must be reported as a `# skipped tilted hole` comment",
	)
	testing.expectf(
		t,
		!strings.contains(text, "boolean_subtract"),
		"a tilted hole must not produce a boolean_subtract node",
	)
	testing.expectf(
		t,
		strings.contains(text, "feature \"stock\" box"),
		"the reversed document must still contain the stock box feature",
	)
}

@(test)
test_feature_rec_tilted_hole_axis_recovery :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	frp_tilted_hole_impl(t, alloc)

	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%d block(s) leaked by tilted-hole recognition/reverse",
		len(tracker.allocation_map),
	)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// --- 4. empty and degenerate guards -------------------------------------------------------------

frp_empty_and_degenerate_impl :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// A zero-valued mesh: no vertices, no triangles.
	empty: mesh.Tri_Mesh
	fr_empty := recognize_mesh_features(&empty, allocator = alloc)
	testing.expect_value(t, len(fr_empty.features), 0)
	testing.expect_value(t, len(fr_empty.tri_to_id), 0)
	feature_recognition_destroy(&fr_empty)

	// An inconsistent mesh that claims triangles but owns no vertex arrays.
	bogus := mesh.Tri_Mesh{tri_count = 3}
	fr_bogus := recognize_mesh_features(&bogus, allocator = alloc)
	testing.expect_value(t, len(fr_bogus.features), 0)
	testing.expect_value(t, len(fr_bogus.tri_to_id), 0)
	feature_recognition_destroy(&fr_bogus)

	// One fully degenerate (zero-area, repeated-vertex) triangle: no plane, no cylinder, no NaN.
	tris := [1][3][3]f32{{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 2.0, 3.0}}}
	degenerate := mesh.mesh_from_triangles(tris[:], alloc, false)
	defer mesh.mesh_destroy(&degenerate)
	testing.expect_value(t, degenerate.tri_count, 1)
	testing.expectf(
		t,
		degenerate.surface_area_mm2 == 0,
		"the degenerate fixture must have zero surface area, got %g mm^2",
		degenerate.surface_area_mm2,
	)

	fr := recognize_mesh_features(&degenerate, allocator = alloc)
	defer feature_recognition_destroy(&fr)
	testing.expectf(
		t,
		len(fr.features) == 0,
		"a degenerate triangle must yield zero features, got %d",
		len(fr.features),
	)
	testing.expect_value(t, len(fr.tri_to_id), 1)
	for id in fr.tri_to_id {
		testing.expect_value(t, id, -1)
	}
	for f in fr.features {
		testing.expectf(t, frp_feature_finite(f), "degenerate recognition produced NaN/Inf: %#v", f)
	}
}

@(test)
test_feature_rec_empty_and_degenerate_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	frp_empty_and_degenerate_impl(t, alloc)

	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%d block(s) leaked by the empty/degenerate guards",
		len(tracker.allocation_map),
	)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
