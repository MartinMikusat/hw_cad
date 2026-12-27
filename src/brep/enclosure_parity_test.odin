package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Analytical parity, geometry-invariant, guard-rail rejection and zero-leak
//       coverage for the parametric enclosure base (enclosure.odin).
// Wiring: make_enclosure_base_mesh -> mesh.Tri_Mesh, cross-checked against closed-form
//         prism/fillet volume + surface-area oracles and against slice_mesh_z
//         (slice.odin) cross-sections. Every file-private helper is prefixed `encp_`
//         so nothing collides inside package `brep`.
//
// Oracle (outer profile area A_o, inner profile area A_i, shell height H, floor F):
//   V = A_o * H - A_i * (H - F)
// Derivation: the outer prism minus the cavity that is missing above the floor,
// i.e. A_o*F + (A_o - A_i)*(H - F), which expands to the form above. The cavity opens
// through the top, so this is exact for any profile (sharp or filleted); the only
// drift is the inscribed-polygon chord area of the arcs and the f32 vertex grid.
//
// A filleted w x d rectangle with corner radius r removes r^2 * (1 - PI/4) per corner
// and shortens the perimeter by 8*r - 2*PI*r:
//   area      = w*d - 4*r^2*(1 - PI/4)
//   perimeter = 2*(w + d) - 8*r + 2*PI*r

// --- Analytical oracles ----------------------------------------------------

@(private = "file")
encp_round_rect_area :: proc(w, d, r: f64) -> f64 {
	if !(r > 0) {
		return w * d
	}
	return w * d - 4.0 * r * r * (1.0 - math.PI * 0.25)
}

@(private = "file")
encp_round_rect_perimeter :: proc(w, d, r: f64) -> f64 {
	if !(r > 0) {
		return 2.0 * (w + d)
	}
	return 2.0 * (w + d) - 8.0 * r + 2.0 * math.PI * r
}

// encp_round_rect_volume is the closed-form shell volume from the header comment.
@(private = "file")
encp_round_rect_volume :: proc(spec: Enclosure_Spec, outer_r, inner_r: f64) -> f64 {
	outer_area := encp_round_rect_area(spec.outer_w_mm, spec.outer_d_mm, outer_r)
	inner_area := encp_round_rect_area(
		spec.outer_w_mm - 2.0 * spec.wall_mm,
		spec.outer_d_mm - 2.0 * spec.wall_mm,
		inner_r,
	)
	return outer_area * spec.outer_h_mm - inner_area * (spec.outer_h_mm - spec.floor_mm)
}

// encp_round_rect_surface sums the five exposed face groups of the base: bottom,
// outer walls, top rim annulus, inner walls and cavity floor.
@(private = "file")
encp_round_rect_surface :: proc(spec: Enclosure_Spec, outer_r, inner_r: f64) -> f64 {
	iw := spec.outer_w_mm - 2.0 * spec.wall_mm
	id := spec.outer_d_mm - 2.0 * spec.wall_mm
	outer_area := encp_round_rect_area(spec.outer_w_mm, spec.outer_d_mm, outer_r)
	outer_perim := encp_round_rect_perimeter(spec.outer_w_mm, spec.outer_d_mm, outer_r)
	inner_perim := encp_round_rect_perimeter(iw, id, inner_r)
	return 2.0 * outer_area +
		outer_perim * spec.outer_h_mm +
		inner_perim * (spec.outer_h_mm - spec.floor_mm)
}

@(private = "file")
encp_abs_close :: proc(got, want, tol: f64) -> bool {
	return math.abs(got - want) <= tol
}

@(private = "file")
encp_rel_close :: proc(got, want, rel: f64) -> bool {
	if want == 0 {
		return got == 0
	}
	return math.abs(got - want) <= math.abs(want) * rel
}

// --- Shared assertions -----------------------------------------------------

// Leak assertions deliberately live in the caller, after the helper that owns the
// `defer` cleanups has returned, so a deferred free is never miscounted.
@(private = "file")
encp_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, tag: string) {
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%s: %d allocation(s) still live in the tracking allocator",
		tag,
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"%s: %d free(s) did not match the allocator that produced them",
		tag,
		len(tracker.bad_free_array),
	)
}

// encp_check_enclosure builds one enclosure on `alloc`, verifies every geometric
// invariant against the closed-form oracle, then releases the mesh before returning.
@(private = "file")
encp_check_enclosure :: proc(
	t: ^testing.T,
	tag: string,
	spec: Enclosure_Spec,
	alloc: mem.Allocator,
	want_volume_mm3: f64,
	want_surface_mm2: f64,
	rel_tol: f64,
) {
	m, msg, ok := make_enclosure_base_mesh(spec, alloc)
	testing.expectf(t, ok, "%s: enclosure build failed: %s", tag, msg)
	if !ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, m.watertight, "%s: mesh must report watertight", tag)
	testing.expectf(
		t,
		mesh.mesh_check_watertight(&m),
		"%s: mesh_check_watertight must find every undirected edge shared exactly twice",
		tag,
	)
	testing.expectf(t, m.tri_count > 0, "%s: mesh must carry triangles, got %d", tag, m.tri_count)
	testing.expectf(
		t,
		m.volume_mm3 > 0 && !math.is_nan(m.volume_mm3),
		"%s: volume %.6f must be finite and positive",
		tag,
		m.volume_mm3,
	)

	// Extents: X = outer_w_mm, Y = outer_d_mm, Z = outer_h_mm, on the f32 vertex grid.
	ex := f64(m.bounds_max[0]) - f64(m.bounds_min[0])
	ey := f64(m.bounds_max[1]) - f64(m.bounds_min[1])
	ez := f64(m.bounds_max[2]) - f64(m.bounds_min[2])
	testing.expectf(
		t,
		encp_abs_close(ex, spec.outer_w_mm, 1e-3),
		"%s: X extent %.6f mm vs outer_w_mm %.6f mm",
		tag,
		ex,
		spec.outer_w_mm,
	)
	testing.expectf(
		t,
		encp_abs_close(ey, spec.outer_d_mm, 1e-3),
		"%s: Y extent %.6f mm vs outer_d_mm %.6f mm",
		tag,
		ey,
		spec.outer_d_mm,
	)
	testing.expectf(
		t,
		encp_abs_close(ez, spec.outer_h_mm, 1e-3),
		"%s: Z extent %.6f mm vs outer_h_mm %.6f mm",
		tag,
		ez,
		spec.outer_h_mm,
	)
	// Centred on XY, with the floor plane on z = 0.
	testing.expectf(
		t,
		encp_abs_close(f64(m.bounds_min[0]) + f64(m.bounds_max[0]), 0, 1e-3),
		"%s: X span is off-centre (%g .. %g)",
		tag,
		f64(m.bounds_min[0]),
		f64(m.bounds_max[0]),
	)
	testing.expectf(
		t,
		encp_abs_close(f64(m.bounds_min[1]) + f64(m.bounds_max[1]), 0, 1e-3),
		"%s: Y span is off-centre (%g .. %g)",
		tag,
		f64(m.bounds_min[1]),
		f64(m.bounds_max[1]),
	)
	testing.expectf(
		t,
		encp_abs_close(f64(m.bounds_min[2]), 0, 1e-3),
		"%s: floor must sit on z = 0, got %.6f mm",
		tag,
		f64(m.bounds_min[2]),
	)

	testing.expectf(
		t,
		encp_rel_close(m.volume_mm3, want_volume_mm3, rel_tol),
		"%s: volume %.4f mm^3 vs analytic %.4f mm^3 (rel tol %.4f)",
		tag,
		m.volume_mm3,
		want_volume_mm3,
		rel_tol,
	)
	// Surface area is a second, independent invariant: chords shorten both wall rings
	// by a fraction of a percent, so 1% still pins the whole face topology.
	testing.expectf(
		t,
		encp_rel_close(m.surface_area_mm2, want_surface_mm2, 0.01),
		"%s: surface area %.4f mm^2 vs analytic %.4f mm^2",
		tag,
		m.surface_area_mm2,
		want_surface_mm2,
	)
}

// encp_build_volume builds, validates watertightness and returns only the volume so
// two enclosure variants can be differenced through the same allocator.
@(private = "file")
encp_build_volume :: proc(
	t: ^testing.T,
	tag: string,
	spec: Enclosure_Spec,
	alloc: mem.Allocator,
) -> (
	volume_mm3: f64,
	built: bool,
) {
	m, msg, ok := make_enclosure_base_mesh(spec, alloc)
	testing.expectf(t, ok, "%s: enclosure build failed: %s", tag, msg)
	if !ok {
		return 0, false
	}
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, m.watertight, "%s: mesh must report watertight", tag)
	testing.expectf(t, mesh.mesh_check_watertight(&m), "%s: mesh_check_watertight must pass", tag)
	testing.expectf(
		t,
		m.volume_mm3 > 0 && !math.is_nan(m.volume_mm3),
		"%s: volume %.6f must be finite and positive",
		tag,
		m.volume_mm3,
	)
	return m.volume_mm3, true
}

// encp_expect_reject proves an invalid spec is refused with a descriptive message
// instead of publishing a partial mesh.
@(private = "file")
encp_expect_reject :: proc(t: ^testing.T, tag: string, spec: Enclosure_Spec, alloc: mem.Allocator) {
	m, msg, ok := make_enclosure_base_mesh(spec, alloc)
	if ok {
		mesh.mesh_destroy(&m)
	}
	testing.expectf(t, !ok, "%s: invalid spec must be rejected", tag)
	testing.expectf(
		t,
		len(msg) > 0,
		"%s: rejection must name the failing field and the concrete fix, got an empty message",
		tag,
	)
	if !ok {
		testing.expectf(t, m.tri_count == 0, "%s: rejected build must not hand back a mesh", tag)
	}
}

// encp_check_slice cuts `m` at `z_mm` and compares the footprint area to the analytic
// wall ring (plus one annulus per corner standoff when the cut crosses them).
@(private = "file")
encp_check_slice :: proc(
	t: ^testing.T,
	tag: string,
	m: ^mesh.Tri_Mesh,
	z_mm: f64,
	alloc: mem.Allocator,
	want_loops: int,
	want_area_mm2: f64,
) {
	sr, ok := slice_mesh_z(m, z_mm, allocator = alloc)
	testing.expectf(t, ok, "%s: slice at z = %.4f mm must succeed", tag, z_mm)
	if !ok {
		return
	}
	defer slice_result_destroy(&sr)

	testing.expectf(
		t,
		len(sr.loops) == want_loops,
		"%s: slice at z = %.4f mm produced %d loop(s), want %d",
		tag,
		z_mm,
		len(sr.loops),
		want_loops,
	)
	testing.expectf(
		t,
		encp_rel_close(sr.area_mm2, want_area_mm2, 0.005),
		"%s: slice at z = %.4f mm area %.4f mm^2 vs analytic %.4f mm^2",
		tag,
		z_mm,
		sr.area_mm2,
		want_area_mm2,
	)
	testing.expectf(
		t,
		encp_abs_close(sr.z_mm, z_mm, 1e-9),
		"%s: slice recorded z %.6f mm for a cut at %.6f mm",
		tag,
		sr.z_mm,
		z_mm,
	)
	for loop, i in sr.loops {
		testing.expectf(
			t,
			len(loop) >= 4,
			"%s: loop %d carries %d point(s); a closed contour needs a repeated first point",
			tag,
			i,
			len(loop),
		)
		if len(loop) >= 2 {
			closed := encp_abs_close(loop[0][0], loop[len(loop) - 1][0], 1e-9) &&
				encp_abs_close(loop[0][1], loop[len(loop) - 1][1], 1e-9)
			testing.expectf(t, closed, "%s: loop %d is not closed", tag, i)
		}
	}
}

// --- 1. Volume / watertight / bbox parity ---------------------------------

@(test)
test_enclosure_volume_and_watertight_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	// 1a. Sharp rectangle, no standoffs: no chords, so the oracle is exact and the
	// only error left is the f32 vertex grid.
	rect := Enclosure_Spec{
		outer_w_mm = 80,
		outer_d_mm = 60,
		outer_h_mm = 25,
		wall_mm = 2.5,
		floor_mm = 3.0,
		segs = 32,
	}
	encp_check_enclosure(
		t,
		"sharp",
		rect,
		alloc,
		encp_round_rect_volume(rect, 0, 0),
		encp_round_rect_surface(rect, 0, 0),
		0.005,
	)

	// 1b. Rounded corners on both the shell and the cavity: outer_r = 4 mm,
	// inner_r = outer_r - wall = 1.5 mm, so both rings carry arcs.
	rounded := Enclosure_Spec{
		outer_w_mm = 90,
		outer_d_mm = 65,
		outer_h_mm = 30,
		wall_mm = 2.5,
		floor_mm = 3.0,
		corner_r_mm = 4.0,
		segs = 64,
	}
	encp_check_enclosure(
		t,
		"rounded",
		rounded,
		alloc,
		encp_round_rect_volume(rounded, 4.0, 1.5),
		encp_round_rect_surface(rounded, 4.0, 1.5),
		0.005,
	)

	// 1c. Corner radius thinner than the wall: the shell ring is filleted while the
	// cavity corner collapses to a sharp rectangle (inner_r clamps to 0), so the two
	// rings use different analytic forms.
	sharp_inner := Enclosure_Spec{
		outer_w_mm = 70,
		outer_d_mm = 50,
		outer_h_mm = 20,
		wall_mm = 2.5,
		floor_mm = 2.5,
		corner_r_mm = 2.0,
		segs = 32,
	}
	encp_check_enclosure(
		t,
		"fillet-with-sharp-cavity",
		sharp_inner,
		alloc,
		encp_round_rect_volume(sharp_inner, 2.0, 0),
		encp_round_rect_surface(sharp_inner, 2.0, 0),
		0.005,
	)

	encp_expect_no_leaks(t, &tracker, "volume-parity")
}

// --- 2. Corner standoff volume delta --------------------------------------

@(test)
test_enclosure_standoffs_volume_delta :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	plain := Enclosure_Spec{
		outer_w_mm = 100,
		outer_d_mm = 80,
		outer_h_mm = 25,
		wall_mm = 2.5,
		floor_mm = 3.0,
		segs = 64,
	}
	// One shared boss placement; only the pilot bore differs between variants.
	bored := plain
	bored.standoff_r_mm = 3.5
	bored.standoff_h_mm = 10.0
	bored.standoff_bore_r_mm = 1.35
	bored.standoff_inset_mm = 5.0
	solid := bored
	solid.standoff_bore_r_mm = 0

	v_plain, ok_plain := encp_build_volume(t, "plain", plain, alloc)
	v_bored, ok_bored := encp_build_volume(t, "bored", bored, alloc)
	v_solid, ok_solid := encp_build_volume(t, "solid", solid, alloc)

	// Four annular bosses grow the part by exactly 4 * PI * (r_outer^2 - r_bore^2) * h.
	// The delta cancels the shell term, so it isolates the boss geometry.
	if ok_plain && ok_bored {
		want := 4.0 * math.PI * (3.5 * 3.5 - 1.35 * 1.35) * 10.0
		got := v_bored - v_plain
		testing.expectf(t, got > 0, "bored standoffs must add volume, delta %.4f mm^3", got)
		testing.expectf(
			t,
			encp_rel_close(got, want, 0.01),
			"bored standoff delta %.4f mm^3 vs analytic %.4f mm^3",
			got,
			want,
		)
	}
	if ok_plain && ok_solid {
		want := 4.0 * math.PI * (3.5 * 3.5) * 10.0
		got := v_solid - v_plain
		testing.expectf(t, got > 0, "solid standoffs must add volume, delta %.4f mm^3", got)
		testing.expectf(
			t,
			encp_rel_close(got, want, 0.01),
			"solid standoff delta %.4f mm^3 vs analytic %.4f mm^3",
			got,
			want,
		)
	}
	if ok_bored && ok_solid {
		// Boring the bosses must remove exactly the four pilot-cylinder volumes.
		want := 4.0 * math.PI * (1.35 * 1.35) * 10.0
		got := v_solid - v_bored
		testing.expectf(t, got > 0, "pilot bores must remove volume, delta %.4f mm^3", got)
		testing.expectf(
			t,
			encp_rel_close(got, want, 0.01),
			"pilot bore removal %.4f mm^3 vs analytic %.4f mm^3",
			got,
			want,
		)
	}

	// A filleted cavity must not change the boss contract: the delta is measured
	// against the same spec with the bosses switched off, never against case 1b.
	rounded_bored := plain
	rounded_bored.corner_r_mm = 6.0
	rounded_bored.standoff_r_mm = 3.5
	rounded_bored.standoff_h_mm = 10.0
	rounded_bored.standoff_bore_r_mm = 1.35
	rounded_bored.standoff_inset_mm = 8.0
	rounded_bored.segs = 96
	rounded_plain := rounded_bored
	rounded_plain.standoff_r_mm = 0

	v_rb, ok_rb := encp_build_volume(t, "rounded-bored", rounded_bored, alloc)
	v_rp, ok_rp := encp_build_volume(t, "rounded-plain", rounded_plain, alloc)
	if ok_rb && ok_rp {
		want := 4.0 * math.PI * (3.5 * 3.5 - 1.35 * 1.35) * 10.0
		got := v_rb - v_rp
		testing.expectf(t, got > 0, "filleted standoffs must add volume, delta %.4f mm^3", got)
		testing.expectf(
			t,
			encp_rel_close(got, want, 0.01),
			"filleted standoff delta %.4f mm^3 vs analytic %.4f mm^3",
			got,
			want,
		)
	}

	encp_expect_no_leaks(t, &tracker, "standoff-delta")
}

// --- 3. Wall thickness and bounds guards ----------------------------------

@(test)
test_enclosure_wall_thickness_and_bounds_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	good := Enclosure_Spec{
		outer_w_mm = 50,
		outer_d_mm = 40,
		outer_h_mm = 18,
		wall_mm = 2,
		floor_mm = 2,
	}

	// Zero and negative extents.
	zero_w := good
	zero_w.outer_w_mm = 0
	encp_expect_reject(t, "zero-outer-w", zero_w, alloc)

	zero_h := good
	zero_h.outer_h_mm = 0
	encp_expect_reject(t, "zero-outer-h", zero_h, alloc)

	negative_d := good
	negative_d.outer_d_mm = -10
	encp_expect_reject(t, "negative-outer-d", negative_d, alloc)

	// Non-finite extents must never reach the i64 polygon grid.
	nan_w := good
	nan_w.outer_w_mm = math.nan_f64()
	encp_expect_reject(t, "nan-outer-w", nan_w, alloc)

	inf_h := good
	inf_h.outer_h_mm = math.inf_f64(1)
	encp_expect_reject(t, "inf-outer-h", inf_h, alloc)

	// Past PLATE_MAX_DIM_MM the polygon grid and the f32 vertices lose resolution.
	oversized := good
	oversized.outer_w_mm = PLATE_MAX_DIM_MM + 1.0
	encp_expect_reject(t, "oversized-outer-w", oversized, alloc)

	// 2 * wall must stay strictly inside both outer extents.
	thick_wall := Enclosure_Spec{
		outer_w_mm = 10,
		outer_d_mm = 10,
		outer_h_mm = 10,
		wall_mm = 5,
		floor_mm = 2,
	}
	encp_expect_reject(t, "wall-halves-the-extent", thick_wall, alloc)

	// Walls and floors thinner than the watertight quantizer's column height.
	thin_wall := good
	thin_wall.wall_mm = PLATE_MIN_THICK_MM * 0.5
	encp_expect_reject(t, "sub-grid-wall", thin_wall, alloc)

	thin_floor := good
	thin_floor.floor_mm = PLATE_MIN_THICK_MM * 0.5
	encp_expect_reject(t, "sub-grid-floor", thin_floor, alloc)

	// The floor must leave a cavity strictly above it.
	deep_floor := good
	deep_floor.outer_h_mm = 5
	deep_floor.floor_mm = 5
	encp_expect_reject(t, "floor-equals-height", deep_floor, alloc)

	deeper_floor := good
	deeper_floor.floor_mm = 30
	encp_expect_reject(t, "floor-above-height", deeper_floor, alloc)

	// Standoff guards: the boss must fit under the rim, the bore must be smaller than
	// the boss, the inset must clear the inner wall, and the bosses must not cross the
	// cavity centreline.
	tall_standoff := good
	tall_standoff.standoff_r_mm = 3
	tall_standoff.standoff_h_mm = 30
	tall_standoff.standoff_inset_mm = 5
	encp_expect_reject(t, "standoff-pokes-through-rim", tall_standoff, alloc)

	bore_too_big := good
	bore_too_big.standoff_r_mm = 3
	bore_too_big.standoff_h_mm = 6
	bore_too_big.standoff_bore_r_mm = 3
	bore_too_big.standoff_inset_mm = 5
	encp_expect_reject(t, "bore-equals-boss", bore_too_big, alloc)

	inset_too_small := good
	inset_too_small.standoff_r_mm = 4
	inset_too_small.standoff_h_mm = 6
	inset_too_small.standoff_inset_mm = 2
	encp_expect_reject(t, "inset-inside-boss-radius", inset_too_small, alloc)

	// 50 x 40 with 2 mm walls leaves ihw = 23 / ihd = 18, so an inset of 20 mm
	// pushes the boss pair across the centreline.
	overlapping := good
	overlapping.standoff_r_mm = 3
	overlapping.standoff_h_mm = 6
	overlapping.standoff_inset_mm = 20
	encp_expect_reject(t, "standoffs-cross-centreline", overlapping, alloc)

	// A filleted cavity corner pinches the boss: (inner_r - inset)*sqrt(2) + r > inner_r.
	piercing := Enclosure_Spec{
		outer_w_mm = 60,
		outer_d_mm = 40,
		outer_h_mm = 15,
		wall_mm = 2,
		floor_mm = 2,
		corner_r_mm = 6,
		standoff_r_mm = 3,
		standoff_h_mm = 5,
		standoff_inset_mm = 3,
	}
	encp_expect_reject(t, "standoff-pierces-rounded-corner", piercing, alloc)

	// Non-finite and negative radius knobs.
	nan_corner := good
	nan_corner.corner_r_mm = math.nan_f64()
	encp_expect_reject(t, "nan-corner-r", nan_corner, alloc)

	negative_corner := good
	negative_corner.corner_r_mm = -1
	encp_expect_reject(t, "negative-corner-r", negative_corner, alloc)

	nan_standoff := good
	nan_standoff.standoff_r_mm = math.nan_f64()
	encp_expect_reject(t, "nan-standoff-r", nan_standoff, alloc)

	nan_inset := good
	nan_inset.standoff_r_mm = 3
	nan_inset.standoff_h_mm = 6
	nan_inset.standoff_inset_mm = math.nan_f64()
	encp_expect_reject(t, "nan-standoff-inset", nan_inset, alloc)

	// A corner radius far past the short side is *clamped*, not rejected
	// (plate_corner_radius), so the shell must still close and still span the
	// requested extents. Both rings clamp to "half the short side minus the corner
	// slack", which makes the rim a uniform 2 mm annulus.
	clamped := Enclosure_Spec{
		outer_w_mm = 60,
		outer_d_mm = 40,
		outer_h_mm = 20,
		wall_mm = 2,
		floor_mm = 2,
		corner_r_mm = 200,
		segs = 128,
	}
	clamped_outer_r := 40.0 * 0.5 - PLATE_CORNER_SLACK_MM
	clamped_inner_r := (40.0 - 2.0 * 2.0) * 0.5 - PLATE_CORNER_SLACK_MM
	encp_check_enclosure(
		t,
		"clamped-corner",
		clamped,
		alloc,
		encp_round_rect_volume(clamped, clamped_outer_r, clamped_inner_r),
		encp_round_rect_surface(clamped, clamped_outer_r, clamped_inner_r),
		0.02,
	)

	// A valid spec must still build after all of those rejections: nothing above may
	// have poisoned the shared scratch state or the tracked allocator.
	m, msg, ok := make_enclosure_base_mesh(good, alloc)
	testing.expectf(t, ok, "valid spec after rejections must build: %s", msg)
	if ok {
		defer mesh.mesh_destroy(&m)
		testing.expectf(t, m.watertight, "valid spec after rejections must stay watertight")
	}

	encp_expect_no_leaks(t, &tracker, "guards")
}

// --- 4. Mid-height slice footprint parity --------------------------------

@(test)
test_enclosure_slice_footprint_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	// 4a. Sharp cavity: one outer ring and one cavity ring, area = wall ring area.
	rect := Enclosure_Spec{
		outer_w_mm = 80,
		outer_d_mm = 60,
		outer_h_mm = 25,
		wall_mm = 2.5,
		floor_mm = 3.0,
		segs = 32,
	}
	rect_m, rect_msg, rect_ok := make_enclosure_base_mesh(rect, alloc)
	testing.expectf(t, rect_ok, "slice-rect: build failed: %s", rect_msg)
	if rect_ok {
		defer mesh.mesh_destroy(&rect_m)
		ring := encp_round_rect_area(80, 60, 0) - encp_round_rect_area(80 - 2 * 2.5, 60 - 2 * 2.5, 0)
		encp_check_slice(t, "slice-rect", &rect_m, 12.5, alloc, 2, ring)
		// The floor is solid, so a cut inside it is a single filled base contour.
		encp_check_slice(t, "slice-rect-floor", &rect_m, 1.5, alloc, 1, encp_round_rect_area(80, 60, 0))
	}

	// 4b. Filleted cavity: same two rings, now with the chord deficit on both.
	rounded := Enclosure_Spec{
		outer_w_mm = 90,
		outer_d_mm = 65,
		outer_h_mm = 30,
		wall_mm = 2.5,
		floor_mm = 3.0,
		corner_r_mm = 4.0,
		segs = 64,
	}
	rounded_m, rounded_msg, rounded_ok := make_enclosure_base_mesh(rounded, alloc)
	testing.expectf(t, rounded_ok, "slice-rounded: build failed: %s", rounded_msg)
	if rounded_ok {
		defer mesh.mesh_destroy(&rounded_m)
		ring := encp_round_rect_area(90, 65, 4.0) -
			encp_round_rect_area(90 - 2 * 2.5, 65 - 2 * 2.5, 4.0 - 2.5)
		encp_check_slice(t, "slice-rounded", &rounded_m, 16.5, alloc, 2, ring)
	}

	// 4c. Corner standoffs: a cut below the boss tops adds one annulus per boss (outer
	// circle + pilot bore), while a cut above them sees only the wall ring.
	bossed := Enclosure_Spec{
		outer_w_mm = 100,
		outer_d_mm = 80,
		outer_h_mm = 25,
		wall_mm = 2.5,
		floor_mm = 3.0,
		standoff_r_mm = 3.5,
		standoff_h_mm = 10.0,
		standoff_bore_r_mm = 1.35,
		standoff_inset_mm = 5.0,
		segs = 64,
	}
	bossed_m, bossed_msg, bossed_ok := make_enclosure_base_mesh(bossed, alloc)
	testing.expectf(t, bossed_ok, "slice-bossed: build failed: %s", bossed_msg)
	if bossed_ok {
		defer mesh.mesh_destroy(&bossed_m)
		ring := encp_round_rect_area(100, 80, 0) - encp_round_rect_area(100 - 2 * 2.5, 80 - 2 * 2.5, 0)
		annuli := 4.0 * math.PI * (3.5 * 3.5 - 1.35 * 1.35)
		// z = 3 + 10/2 = 8 mm: mid-boss, so all four annuli are cut.
		encp_check_slice(t, "slice-bossed-mid-boss", &bossed_m, 8.0, alloc, 2 + 8, ring + annuli)
		// z = 20 mm: above the 13 mm boss tops, so only the two shell rings remain.
		encp_check_slice(t, "slice-bossed-above-bosses", &bossed_m, 20.0, alloc, 2, ring)
		// z = 1.5 mm: inside the solid floor, one filled outer contour.
		encp_check_slice(t, "slice-bossed-floor", &bossed_m, 1.5, alloc, 1, encp_round_rect_area(100, 80, 0))
	}

	encp_expect_no_leaks(t, &tracker, "slice-footprint")
}
