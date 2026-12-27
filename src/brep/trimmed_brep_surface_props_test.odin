package brep

import "core:math"
import "core:mem"
import "core:testing"

// Role: Regression tests for the exact analytic surface area and divergence-theorem volume
//       queries on TBRep_Solid (src/brep/trimmed_brep_surface_props.odin).
// Wiring: tbrep_make_box / tbrep_cut_plane / tbrep_make_sphere / tbrep_make_torus /
//         tbrep_make_cylinder / tbrep_make_cone / tbrep_make_frustum /
//         tbrep_make_plate_with_holes / tbrep_make_rounded_plate_with_holes ->
//         tbrep_analytic_surface_area and tbrep_analytic_volume.
// Note:   Every @(test) runs under one mem.Tracking_Allocator and asserts 0 outstanding
//         allocations and 0 bad frees from a single defer, so all solids must be destroyed
//         inside the test body.

@(private = "file")
tbspt_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	leaks := 0
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbsp: leaked %v bytes allocated at %v", entry.size, entry.location)
		leaks += 1
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbsp: bad free of %v from %v", entry.memory, entry.location)
		leaks += 1
	}
	testing.expectf(t, leaks == 0, "tbsp: expected 0 leaks/bad frees, got %v", leaks)
}

@(private = "file")
tbspt_near :: proc(got, want, tol: f64) -> bool {
	return math.abs(got - want) <= tol
}

@(private = "file")
tbspt_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0.0 {
		return 0.0 if got == 0.0 else math.inf_f64(1)
	}
	return math.abs(got - want) / math.abs(want)
}

@(private = "file")
tbspt_expect_rel :: proc(t: ^testing.T, got, want, max_rel: f64, tag: string) {
	rel := tbspt_rel_err(got, want)
	testing.expectf(
		t,
		rel <= max_rel,
		"%s: got %.12f, want %.12f (rel err %.12g, limit %.12g)",
		tag,
		got,
		want,
		rel,
		max_rel,
	)
}

@(test)
test_tbsp_box_and_cut_wedge_exact :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbspt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	box, box_ok := tbrep_make_box("tbsp_box", {0, 0, 0}, {40, 20, 10}, alloc)
	testing.expect(t, box_ok, "tbrep_make_box must build the 40x20x10 box")
	if box_ok {
		defer tbrep_destroy(&box)
		area, area_ok := tbrep_analytic_surface_area(&box)
		vol, vol_ok := tbrep_analytic_volume(&box)
		testing.expect(t, area_ok, "box: tbrep_analytic_surface_area must succeed")
		testing.expect(t, vol_ok, "box: tbrep_analytic_volume must succeed")
		testing.expectf(t, tbspt_near(area, 2800.0, 1e-9), "box: area %.15f, want 2800.0 (+-1e-9)", area)
		testing.expectf(t, tbspt_near(vol, 8000.0, 1e-9), "box: volume %.15f, want 8000.0 (+-1e-9)", vol)
	}

	full, full_ok := tbrep_make_box("tbsp_wedge", {0, 0, 0}, {20, 20, 20}, alloc)
	testing.expect(t, full_ok, "tbrep_make_box must build the 20x20x20 wedge source box")
	if full_ok {
		defer tbrep_destroy(&full)
		pos, pos_ok := tbrep_cut_plane(&full, {10, 10, 0}, {1, 1, 0}, true, alloc)
		testing.expect(t, pos_ok, "tbrep_cut_plane must keep the positive x=y half")
		defer tbrep_destroy(&pos)
		neg, neg_ok := tbrep_cut_plane(&full, {10, 10, 0}, {1, 1, 0}, false, alloc)
		testing.expect(t, neg_ok, "tbrep_cut_plane must keep the negative x=y half")
		defer tbrep_destroy(&neg)
		pos_vol, pos_vol_ok := tbrep_analytic_volume(&pos)
		neg_vol, neg_vol_ok := tbrep_analytic_volume(&neg)
		testing.expect(t, pos_vol_ok, "wedge positive half: tbrep_analytic_volume must succeed")
		testing.expect(t, neg_vol_ok, "wedge negative half: tbrep_analytic_volume must succeed")
		if pos_vol_ok && neg_vol_ok {
			testing.expectf(t, tbspt_near(pos_vol, 4000.0, 1e-8), "wedge positive half: volume %.15f, want 4000.0 (+-1e-8)", pos_vol)
			testing.expectf(t, tbspt_near(neg_vol, 4000.0, 1e-8), "wedge negative half: volume %.15f, want 4000.0 (+-1e-8)", neg_vol)
			sum := pos_vol + neg_vol
			testing.expectf(t, tbspt_near(sum, 8000.0, 1e-8), "wedge halves: sum %.15f, want 8000.0 (+-1e-8)", sum)
		}
	}
}

@(test)
test_tbsp_curved_primitives_exact :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbspt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Sphere r = 10: exact closed-form area and volume.
	sphere, sphere_ok := tbrep_make_sphere("tbsp_sphere", {0, 0, 0}, 10.0, alloc)
	testing.expect(t, sphere_ok, "tbrep_make_sphere must build the r=10 sphere")
	if sphere_ok {
		defer tbrep_destroy(&sphere)
		area, area_ok := tbrep_analytic_surface_area(&sphere)
		vol, vol_ok := tbrep_analytic_volume(&sphere)
		testing.expect(t, area_ok, "sphere: tbrep_analytic_surface_area must succeed")
		testing.expect(t, vol_ok, "sphere: tbrep_analytic_volume must succeed")
		want_area := 4.0 * math.PI * 100.0
		want_vol := (4.0 / 3.0) * math.PI * 1000.0
		testing.expectf(t, tbspt_near(area, want_area, 1e-9), "sphere: area %.15f, want %.15f (+-1e-9)", area, want_area)
		testing.expectf(t, tbspt_near(vol, want_vol, 1e-9), "sphere: volume %.15f, want %.15f (+-1e-9)", vol, want_vol)
	}

	// Torus R = 20, r = 5: exact closed-form area and volume.
	torus, torus_ok := tbrep_make_torus("tbsp_torus", {0, 0, 0}, 20.0, 5.0, alloc)
	testing.expect(t, torus_ok, "tbrep_make_torus must build the R=20, r=5 torus")
	if torus_ok {
		defer tbrep_destroy(&torus)
		area, area_ok := tbrep_analytic_surface_area(&torus)
		vol, vol_ok := tbrep_analytic_volume(&torus)
		testing.expect(t, area_ok, "torus: tbrep_analytic_surface_area must succeed")
		testing.expect(t, vol_ok, "torus: tbrep_analytic_volume must succeed")
		want_area := 4.0 * math.PI * math.PI * 20.0 * 5.0
		want_vol := 2.0 * math.PI * math.PI * 20.0 * 25.0
		testing.expectf(t, tbspt_near(area, want_area, 1e-9), "torus: area %.15f, want %.15f (+-1e-9)", area, want_area)
		testing.expectf(t, tbspt_near(vol, want_vol, 1e-9), "torus: volume %.15f, want %.15f (+-1e-9)", vol, want_vol)
	}

	// Cylinder r = 8, h = 25: analytic lateral face, polygon disk caps (within 1%).
	cyl, cyl_ok := tbrep_make_cylinder("tbsp_cylinder", {0, 0, 0}, 8.0, 25.0, 32, alloc)
	testing.expect(t, cyl_ok, "tbrep_make_cylinder must build the r=8, h=25 cylinder")
	if cyl_ok {
		defer tbrep_destroy(&cyl)
		area, area_ok := tbrep_analytic_surface_area(&cyl)
		vol, vol_ok := tbrep_analytic_volume(&cyl)
		testing.expect(t, area_ok, "cylinder: tbrep_analytic_surface_area must succeed")
		testing.expect(t, vol_ok, "cylinder: tbrep_analytic_volume must succeed")
		want_area := 2.0 * math.PI * 8.0 * 25.0 + 2.0 * math.PI * 64.0
		want_vol := math.PI * 64.0 * 25.0
		tbspt_expect_rel(t, area, want_area, 0.01, "cylinder: area")
		tbspt_expect_rel(t, vol, want_vol, 0.01, "cylinder: volume")
	}

	// Cone r = 10, h = 20: exact closed-form area and volume within 1%.
	cone, cone_ok := tbrep_make_cone("tbsp_cone", {0, 0, 0}, 10.0, 20.0, 32, alloc)
	testing.expect(t, cone_ok, "tbrep_make_cone must build the r=10, h=20 cone")
	if cone_ok {
		defer tbrep_destroy(&cone)
		area, area_ok := tbrep_analytic_surface_area(&cone)
		vol, vol_ok := tbrep_analytic_volume(&cone)
		testing.expect(t, area_ok, "cone: tbrep_analytic_surface_area must succeed")
		testing.expect(t, vol_ok, "cone: tbrep_analytic_volume must succeed")
		slant := math.sqrt(10.0 * 10.0 + 20.0 * 20.0)
		want_area := math.PI * 10.0 * slant + math.PI * 100.0
		want_vol := math.PI * 100.0 * 20.0 / 3.0
		tbspt_expect_rel(t, area, want_area, 0.01, "cone: area")
		tbspt_expect_rel(t, vol, want_vol, 0.01, "cone: volume")
	}

	// Frustum r_bottom = 12, r_top = 5, h = 15: exact closed-form within 1%.
	frustum, frustum_ok := tbrep_make_frustum("tbsp_frustum", {0, 0, 0}, 12.0, 5.0, 15.0, 32, alloc)
	testing.expect(t, frustum_ok, "tbrep_make_frustum must build the 12->5, h=15 frustum")
	if frustum_ok {
		defer tbrep_destroy(&frustum)
		area, area_ok := tbrep_analytic_surface_area(&frustum)
		vol, vol_ok := tbrep_analytic_volume(&frustum)
		testing.expect(t, area_ok, "frustum: tbrep_analytic_surface_area must succeed")
		testing.expect(t, vol_ok, "frustum: tbrep_analytic_volume must succeed")
		rb := 12.0
		rt := 5.0
		h := 15.0
		slant := math.sqrt(h * h + (rb - rt) * (rb - rt))
		want_area := math.PI * (rb + rt) * slant + math.PI * (rb * rb + rt * rt)
		want_vol := math.PI * h / 3.0 * (rb * rb + rb * rt + rt * rt)
		tbspt_expect_rel(t, area, want_area, 0.01, "frustum: area")
		tbspt_expect_rel(t, vol, want_vol, 0.01, "frustum: volume")
	}
}

@(test)
test_tbsp_nema17_plate_with_holes :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbspt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	PLATE :: 42.3
	THICK :: 5.0
	HALF :: PLATE * 0.5
	OFFSET :: 15.5
	M3_R :: 1.6
	BORE_R :: 11.1

	holes := [5]TBRep_Hole{
		{center = {HALF - OFFSET, HALF - OFFSET}, radius = M3_R},
		{center = {HALF + OFFSET, HALF - OFFSET}, radius = M3_R},
		{center = {HALF + OFFSET, HALF + OFFSET}, radius = M3_R},
		{center = {HALF - OFFSET, HALF + OFFSET}, radius = M3_R},
		{center = {HALF, HALF}, radius = BORE_R},
	}

	// Square NEMA-17 plate: sharp corners (corner_r = 0).
	square, square_err, square_ok := tbrep_make_plate_with_holes(
		"tbsp_nema_square",
		{0, 0, 0},
		{PLATE, PLATE, THICK},
		holes[:],
		32,
		alloc,
	)
	testing.expectf(t, square_ok, "square NEMA-17 plate: builder rejected the plate: %v", square_err)
	if square_ok {
		defer tbrep_destroy(&square)
		got, vol_ok := tbrep_analytic_volume(&square)
		testing.expect(t, vol_ok, "square NEMA-17 plate: tbrep_analytic_volume must succeed")
		want := tbrep_rounded_plate_with_holes_volume(PLATE, PLATE, THICK, 0.0, holes[:])
		if vol_ok {
			tbspt_expect_rel(t, got, want, 0.01, "square NEMA-17 plate: volume")
		}
	}

	// Rounded NEMA-17 plate: R = 3 corner fillets.
	rounded, rounded_err, rounded_ok := tbrep_make_rounded_plate_with_holes(
		"tbsp_nema_rounded",
		{0, 0, 0},
		PLATE,
		PLATE,
		THICK,
		3.0,
		holes[:],
		12,
		32,
		alloc,
	)
	testing.expectf(t, rounded_ok, "rounded NEMA-17 plate: builder rejected the plate: %v", rounded_err)
	if rounded_ok {
		defer tbrep_destroy(&rounded)
		got, vol_ok := tbrep_analytic_volume(&rounded)
		testing.expect(t, vol_ok, "rounded NEMA-17 plate: tbrep_analytic_volume must succeed")
		want := tbrep_rounded_plate_with_holes_volume(PLATE, PLATE, THICK, 3.0, holes[:])
		if vol_ok {
			tbspt_expect_rel(t, got, want, 0.01, "rounded NEMA-17 plate: volume")
		}
	}
}

@(test)
test_tbsp_transform_invariance_and_scaling :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbspt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Rigid translation + Z rotation leaves area and volume unchanged.
	box, box_ok := tbrep_make_box("tbsp_xform", {0, 0, 0}, {10, 20, 30}, alloc)
	testing.expect(t, box_ok, "tbrep_make_box must build the 10x20x30 box")
	if box_ok {
		defer tbrep_destroy(&box)
		base_area, base_area_ok := tbrep_analytic_surface_area(&box)
		base_vol, base_vol_ok := tbrep_analytic_volume(&box)
		testing.expect(t, base_area_ok, "xform box: baseline tbrep_analytic_surface_area must succeed")
		testing.expect(t, base_vol_ok, "xform box: baseline tbrep_analytic_volume must succeed")
		testing.expectf(t, tbspt_near(base_area, 2200.0, 1e-9), "xform box: baseline area %.15f, want 2200.0 (+-1e-9)", base_area)
		testing.expectf(t, tbspt_near(base_vol, 6000.0, 1e-9), "xform box: baseline volume %.15f, want 6000.0 (+-1e-9)", base_vol)

		testing.expect(t, tbrep_translate(&box, {50, -30, 100}), "tbrep_translate must accept the box")
		testing.expect(t, tbrep_rotate_z(&box, 37.0 * math.PI / 180.0), "tbrep_rotate_z must accept the box")

		area, area_ok := tbrep_analytic_surface_area(&box)
		vol, vol_ok := tbrep_analytic_volume(&box)
		testing.expect(t, area_ok, "xform box: tbrep_analytic_surface_area must succeed after transform")
		testing.expect(t, vol_ok, "xform box: tbrep_analytic_volume must succeed after transform")
		if area_ok && base_area_ok {
			testing.expectf(
				t,
				tbspt_near(area, base_area, 1e-8),
				"xform box: area %.15f, want %.15f (+-1e-8)",
				area,
				base_area,
			)
		}
		if vol_ok && base_vol_ok {
			testing.expectf(
				t,
				tbspt_near(vol, base_vol, 1e-8),
				"xform box: volume %.15f, want %.15f (+-1e-8)",
				vol,
				base_vol,
			)
		}
	}

	// Uniform scaling by 2.5: area scales by 2.5^2 and volume by 2.5^3.
	scaled, scaled_ok := tbrep_make_box("tbsp_scale", {0, 0, 0}, {10, 20, 30}, alloc)
	testing.expect(t, scaled_ok, "tbrep_make_box must build the 10x20x30 box for scaling")
	if scaled_ok {
		defer tbrep_destroy(&scaled)
		area0, area0_ok := tbrep_analytic_surface_area(&scaled)
		vol0, vol0_ok := tbrep_analytic_volume(&scaled)
		testing.expect(t, area0_ok, "scale box: baseline tbrep_analytic_surface_area must succeed")
		testing.expect(t, vol0_ok, "scale box: baseline tbrep_analytic_volume must succeed")

		FACTOR :: 2.5
		testing.expect(t, tbrep_scale_uniform(&scaled, FACTOR), "tbrep_scale_uniform must accept factor 2.5")

		area1, area1_ok := tbrep_analytic_surface_area(&scaled)
		vol1, vol1_ok := tbrep_analytic_volume(&scaled)
		testing.expect(t, area1_ok, "scale box: tbrep_analytic_surface_area must succeed after scaling")
		testing.expect(t, vol1_ok, "scale box: tbrep_analytic_volume must succeed after scaling")
		if area0_ok && area1_ok {
			want_area := area0 * FACTOR * FACTOR
			testing.expectf(
				t,
				tbspt_near(area1, want_area, 1e-8),
				"scale box: area %.15f, want %.15f (+-1e-8)",
				area1,
				want_area,
			)
		}
		if vol0_ok && vol1_ok {
			want_vol := vol0 * FACTOR * FACTOR * FACTOR
			testing.expectf(
				t,
				tbspt_near(vol1, want_vol, 1e-8),
				"scale box: volume %.15f, want %.15f (+-1e-8)",
				vol1,
				want_vol,
			)
		}
	}
}

@(test)
test_tbsp_invalid_and_nurbs_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbspt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	// Nil solid.
	nil_area, nil_area_ok := tbrep_analytic_surface_area(nil)
	nil_vol, nil_vol_ok := tbrep_analytic_volume(nil)
	testing.expect(t, !nil_area_ok, "nil solid: tbrep_analytic_surface_area must return ok=false")
	testing.expect(t, !nil_vol_ok, "nil solid: tbrep_analytic_volume must return ok=false")
	testing.expectf(t, nil_area == 0.0, "nil solid: area %v, want 0", nil_area)
	testing.expectf(t, nil_vol == 0.0, "nil solid: volume %v, want 0", nil_vol)

	// Initialised but face-less solid.
	empty: TBRep_Solid
	tbrep_init(&empty, "tbsp_empty", alloc)
	defer tbrep_destroy(&empty)
	empty_area, empty_area_ok := tbrep_analytic_surface_area(&empty)
	empty_vol, empty_vol_ok := tbrep_analytic_volume(&empty)
	testing.expect(t, !empty_area_ok, "empty solid: tbrep_analytic_surface_area must return ok=false")
	testing.expect(t, !empty_vol_ok, "empty solid: tbrep_analytic_volume must return ok=false")
	testing.expectf(t, empty_area == 0.0, "empty solid: area %v, want 0", empty_area)
	testing.expectf(t, empty_vol == 0.0, "empty solid: volume %v, want 0", empty_vol)

	// NURBS-bearing solid: both queries speak analytic surfaces only.
	nurbs, nurbs_ok := tbrep_make_bilinear_nurbs_solid_patch(
		"tbsp_nurbs",
		{0, 0, 0},
		{10, 0, 0},
		{0, 10, 0},
		{10, 10, 0},
		alloc,
	)
	testing.expect(t, nurbs_ok, "tbrep_make_bilinear_nurbs_solid_patch must build the bilinear patch")
	if nurbs_ok {
		defer tbrep_destroy(&nurbs)
		testing.expect(t, len(nurbs.faces) == 1, "NURBS solid must carry exactly one face")
		nurbs_area, nurbs_area_ok := tbrep_analytic_surface_area(&nurbs)
		nurbs_vol, nurbs_vol_ok := tbrep_analytic_volume(&nurbs)
		testing.expect(t, !nurbs_area_ok, "NURBS solid: tbrep_analytic_surface_area must return ok=false")
		testing.expect(t, !nurbs_vol_ok, "NURBS solid: tbrep_analytic_volume must return ok=false")
		testing.expectf(t, nurbs_area == 0.0, "NURBS solid: area %v, want 0", nurbs_area)
		testing.expectf(t, nurbs_vol == 0.0, "NURBS solid: volume %v, want 0", nurbs_vol)
	}
}
