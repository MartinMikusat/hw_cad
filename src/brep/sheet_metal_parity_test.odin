package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"

// Independent closed-form oracles for the sheet-metal bend table.
// Written from first principles so a regression inside `sheet_bend_calc`
// cannot hide behind a helper it also calls:
//
//   BA   = rad * (R + K*T)
//   OSSB = (R + T) * tan(rad/2)
//   BD   = 2*OSSB - BA
//
// `rad` is derived exactly the way the implementation derives it
// (`angle * (PI / 180)`) so parity holds at 1e-12 absolute.
sheet_parity_rad :: proc(angle_deg: f64) -> f64 {
	return angle_deg * (math.PI / 180)
}

sheet_parity_ba :: proc(angle_deg, radius, thickness, k_factor: f64) -> f64 {
	return sheet_parity_rad(angle_deg) * (radius + k_factor * thickness)
}

sheet_parity_ossb :: proc(angle_deg, radius, thickness: f64) -> f64 {
	return (radius + thickness) * math.tan(0.5 * sheet_parity_rad(angle_deg))
}

sheet_parity_bd :: proc(angle_deg, radius, thickness, k_factor: f64) -> f64 {
	ba := sheet_parity_ba(angle_deg, radius, thickness, k_factor)
	ossb := sheet_parity_ossb(angle_deg, radius, thickness)
	return 2 * ossb - ba
}

// Axis-aligned bounds of a 2D loop; zero on an empty loop instead of infinities.
sheet_parity_loop_bounds :: proc(loop: [][2]f64) -> (lo, hi: [2]f64) {
	if len(loop) == 0 {
		return
	}
	lo = {math.inf_f64(1), math.inf_f64(1)}
	hi = {-math.inf_f64(1), -math.inf_f64(1)}
	for p in loop {
		lo[0] = min(lo[0], p[0])
		lo[1] = min(lo[1], p[1])
		hi[0] = max(hi[0], p[0])
		hi[1] = max(hi[1], p[1])
	}
	return
}

sheet_parity_near :: proc(a, b, tol: f64) -> bool {
	return math.abs(a - b) <= tol
}

// --- 1. Bend table parity over the full parameter grid ---------------------

@(test)
test_sheet_bend_closed_form_parity :: proc(t: ^testing.T) {
	angles := [5]f64{30, 45, 90, 120, 150}
	k_factors := [3]f64{0.33, 0.40, 0.50}
	thicknesses := [3]f64{1.0, 2.0, 3.0}
	radii := [3]f64{0.5, 2.0, 6.0}

	checked := 0
	for angle in angles {
		for k in k_factors {
			for thickness in thicknesses {
				for radius in radii {
					spec := Sheet_Bend_Spec{thickness, radius, k, angle}
					got, ok := sheet_bend_calc(spec)
					if !testing.expectf(t, ok, "sheet_bend_calc rejected valid spec %v", spec) {
						continue
					}
					want_ba := sheet_parity_ba(angle, radius, thickness, k)
					want_ossb := sheet_parity_ossb(angle, radius, thickness)
					want_bd := sheet_parity_bd(angle, radius, thickness, k)

					testing.expectf(
						t,
						sheet_parity_near(got.bend_allowance_mm, want_ba, 1e-12),
						"BA mismatch for %v: got %.17g want %.17g",
						spec,
						got.bend_allowance_mm,
						want_ba,
					)
					testing.expectf(
						t,
						sheet_parity_near(got.outside_setback_mm, want_ossb, 1e-12),
						"OSSB mismatch for %v: got %.17g want %.17g",
						spec,
						got.outside_setback_mm,
						want_ossb,
					)
					testing.expectf(
						t,
						sheet_parity_near(got.bend_deduction_mm, want_bd, 1e-12),
						"BD mismatch for %v: got %.17g want %.17g",
						spec,
						got.bend_deduction_mm,
						want_bd,
					)
					// Internal identity and physical sign of every published term.
					identity := 2 * got.outside_setback_mm - got.bend_allowance_mm
					testing.expectf(
						t,
						sheet_parity_near(got.bend_deduction_mm, identity, 1e-12),
						"BD must equal 2*OSSB - BA for %v",
						spec,
					)
					testing.expectf(
						t,
						got.bend_deduction_mm > 0,
						"BD must stay positive for %v",
						spec,
					)
					checked += 1
				}
			}
		}
	}
	testing.expect_value(t, checked, len(angles) * len(k_factors) * len(thicknesses) * len(radii))

	// K = 1 is the documented inclusive upper bound of the neutral-axis range.
	edge, edge_ok := sheet_bend_calc(Sheet_Bend_Spec{2, 2, 1, 90})
	testing.expect(t, edge_ok)
	edge_ba := sheet_parity_ba(90, 2, 2, 1)
	testing.expect(t, sheet_parity_near(edge.bend_allowance_mm, edge_ba, 1e-12))
	// A quarter turn has unit outside-setback ratio, so OSSB == R + T.
	testing.expect(t, sheet_parity_near(edge.outside_setback_mm, 4, 1e-12))

	inf := math.inf_f64(1)
	nan := math.nan_f64()
	invalid := []Sheet_Bend_Spec{
		{2, 2, 0.4, 0}, // zero sweep
		{2, 2, 0.4, 180}, // full fold
		{2, 2, 0.4, -30}, // negative sweep
		{2, 2, 0.4, 180.5}, // past a full fold
		{2, 2, 0, 90}, // K at the lower bound
		{2, 2, 1.1, 90}, // K past the upper bound
		{2, 2, -0.1, 90}, // negative K
		{0, 2, 0.4, 90}, // zero thickness
		{-2, 2, 0.4, 90}, // negative thickness
		{2, 0, 0.4, 90}, // zero inner radius
		{2, -2, 0.4, 90}, // negative inner radius
		{nan, 2, 0.4, 90},
		{2, nan, 0.4, 90},
		{2, 2, nan, 90},
		{2, 2, 0.4, nan},
		{inf, 2, 0.4, 90},
		{2, inf, 0.4, 90},
		{2, 2, inf, 90},
		{2, 2, 0.4, inf},
		{2, 2, 0.4, -inf},
		{2, 2, 0.4, 180 - 1e-9}, // tan(rad/2) blows past SHEET_MAX_TAN_HALF
	}
	for spec in invalid {
		_, ok := sheet_bend_calc(spec)
		testing.expectf(t, !ok, "sheet_bend_calc accepted invalid spec %v", spec)
	}
}

// --- 2. Flat pattern length across single and multi-bend profiles ----------

@(test)
test_sheet_flat_length_multi_bend_parity :: proc(t: ^testing.T) {
	bend_90 := Sheet_Bend_Spec{2, 2, 0.40, 90}
	bd_90 := sheet_parity_bd(90, 2, 2, 0.40)

	// A single flange and no bends is the degenerate but legal pattern.
	plain, plain_ok := sheet_flat_length([]f64{50}, nil)
	testing.expect(t, plain_ok && sheet_parity_near(plain, 50, 1e-12))

	// 1-bend L bracket: 30 + 40 with one 90 degree bend.
	l_len, l_ok := sheet_flat_length([]f64{30, 40}, []Sheet_Bend_Spec{bend_90})
	testing.expect(t, l_ok)
	l_want := 70 - bd_90
	testing.expectf(
		t,
		sheet_parity_near(l_len, l_want, 1e-12),
		"L bracket flat length: got %.17g want %.17g",
		l_len,
		l_want,
	)

	// 2-bend U channel: 20 + 30 + 40 with two identical 90 degree bends.
	u_len, u_ok := sheet_flat_length([]f64{20, 30, 40}, []Sheet_Bend_Spec{bend_90, bend_90})
	testing.expect(t, u_ok)
	u_want := 90 - 2 * bd_90
	testing.expectf(
		t,
		sheet_parity_near(u_len, u_want, 1e-12),
		"U channel flat length: got %.17g want %.17g",
		u_len,
		u_want,
	)
	// Every bend shaves its own deduction, so the channel is shorter than the
	// raw flange sum by exactly two deductions.
	testing.expect(t, u_len < 90 && sheet_parity_near(90 - u_len, 2 * bd_90, 1e-12))

	// 3-bend Z / hat channel: mixed sweeps and K factors, one deduction each.
	bend_30 := Sheet_Bend_Spec{2, 2, 0.40, 30}
	bend_90_hi := Sheet_Bend_Spec{2, 2, 0.45, 90}
	bend_120 := Sheet_Bend_Spec{2, 2, 0.50, 120}
	bd_30 := sheet_parity_bd(30, 2, 2, 0.40)
	bd_90_hi := sheet_parity_bd(90, 2, 2, 0.45)
	bd_120 := sheet_parity_bd(120, 2, 2, 0.50)
	z_len, z_ok := sheet_flat_length(
		[]f64{30, 20, 25, 40},
		[]Sheet_Bend_Spec{bend_30, bend_90_hi, bend_120},
	)
	testing.expect(t, z_ok)
	z_want := 115 - (bd_30 + bd_90_hi + bd_120)
	testing.expectf(
		t,
		sheet_parity_near(z_len, z_want, 1e-12),
		"Z channel flat length: got %.17g want %.17g",
		z_len,
		z_want,
	)
	// Larger K pushes the neutral axis outward: a bigger BA, a smaller BD and
	// therefore a longer flat pattern for identical geometry.
	lo_k, lo_ok := sheet_flat_length([]f64{30, 40}, []Sheet_Bend_Spec{{2, 2, 0.33, 90}})
	hi_k, hi_ok := sheet_flat_length([]f64{30, 40}, []Sheet_Bend_Spec{{2, 2, 0.50, 90}})
	testing.expect(t, lo_ok && hi_ok && lo_k < hi_k)

	// Each two-flange pattern must reproduce the closed-form sum.
	for pair in ([][2]f64{{30, 40}, {20, 30}}) {
		single, single_ok := sheet_flat_length(
			[]f64{pair[0], pair[1]},
			[]Sheet_Bend_Spec{bend_90},
		)
		testing.expect(t, single_ok)
		single_want := (pair[0] + pair[1]) - bd_90
		testing.expectf(
			t,
			sheet_parity_near(single, single_want, 1e-12),
			"flange pair %v: got %.17g want %.17g",
			pair,
			single,
			single_want,
		)
	}

	// Rejections: flange/bend count mismatch (len(flanges) must be len(bends)+1).
	two_flanges := [2]f64{25, 25}
	three_flanges := [3]f64{25, 25, 25}
	one_flange := [1]f64{25}
	two_bends := [2]Sheet_Bend_Spec{bend_90, bend_90}
	one_bend := [1]Sheet_Bend_Spec{bend_90}
	_, mismatch_a := sheet_flat_length(two_flanges[:], two_bends[:])
	_, mismatch_b := sheet_flat_length(three_flanges[:], one_bend[:])
	_, mismatch_c := sheet_flat_length(one_flange[:], one_bend[:])
	_, mismatch_d := sheet_flat_length([]f64{}, []Sheet_Bend_Spec{})
	flat_nil, ok_nil := sheet_flat_length(one_flange[:], nil)
	testing.expect(t, !mismatch_a, "accepted 2 flanges with 2 bends")
	testing.expect(t, !mismatch_b, "accepted 3 flanges with 1 bend")
	testing.expect(t, !mismatch_c, "accepted 1 flange with 1 bend")
	testing.expect(t, !mismatch_d, "accepted an empty pattern")
	testing.expect(t, ok_nil && math.abs(flat_nil - one_flange[0]) < 1e-12, "1 flange with nil bends must equal flange length")

	// Non-positive or non-finite flange lengths.
	bad_flanges := [][2]f64{{0, 40}, {-30, 40}, {math.nan_f64(), 40}, {math.inf_f64(1), 40}}
	for pair in bad_flanges {
		_, ok := sheet_flat_length([]f64{pair[0], pair[1]}, []Sheet_Bend_Spec{bend_90})
		testing.expectf(t, !ok, "accepted invalid flanges %v", pair)
	}
	// An invalid bend spec must poison the whole pattern.
	_, bad_bend_ok := sheet_flat_length([]f64{30, 40}, []Sheet_Bend_Spec{{2, 2, 1.5, 90}})
	testing.expect(t, !bad_bend_ok)
	// Big radius on short flanges: 20 mm of flange cannot absorb a ~35 mm deduction.
	_, folded_ok := sheet_flat_length([]f64{10, 10}, []Sheet_Bend_Spec{{10, 50, 0.40, 90}})
	testing.expect(t, !folded_ok)
}

// --- 3. L bracket solid: volume, watertightness, provenance ----------------

sheet_parity_l_bracket :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "sheet_parity_l", allocator = alloc)
	defer ir.document_destroy(&doc)

	width := 50.0
	leg_a := 30.0
	leg_b := 40.0
	thickness := 2.0
	radius := 2.0
	k_factor := 0.40

	// Degenerate requests must be rejected without publishing features or
	// provenance, and must not leak the profile scratch buffer.
	rejects := [][6]f64{
		{50, 4, 40, 2, 2, 16}, // left leg inside the outside setback
		{50, 30, 3, 2, 2, 16}, // right leg inside the outside setback
		{0, 30, 40, 2, 2, 16}, // zero width
		{50, 30, 40, 2, 2, 0}, // zero bend segments
		{50, 30, 40, 0, 2, 16}, // zero thickness
		{50, 30, 40, 2, 0, 16}, // zero inner radius
		{50, 30, 40, 2, 2, 70_000}, // far past the segmentation cap
		{2e7, 30, 40, 2, 2, 16}, // width beyond SHEET_MAX_DIM_MM
	}
	for r in rejects {
		bad, _, _, _, err := make_sheet_l_bracket_mesh(
			&doc,
			"rejected",
			r[0],
			r[1],
			r[2],
			r[3],
			r[4],
			k_factor,
			int(r[5]),
			alloc,
		)
		mesh.mesh_destroy(&bad)
		testing.expectf(t, err.kind == .Param_Out_Of_Range, "accepted degenerate L bracket %v", r)
	}
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.provenance), 0)

	m, flat_len, flat_width, fid, err := make_sheet_l_bracket_mesh(
		&doc,
		"l-bracket",
		width,
		leg_a,
		leg_b,
		thickness,
		radius,
		k_factor,
		16,
		alloc,
	)
	defer mesh.mesh_destroy(&m)
	if !testing.expectf(t, err.kind == .None, "L bracket build failed: %v", err.message) {
		return
	}

	// Closed-form cross-section: two straight flanges shortened by the outside
	// setback plus one quarter annulus of (R+T)^2 - R^2. This is exactly the
	// polygon sheet_right_bend walks: an outer arc from (base-outer, 0) up to
	// (base, outer), the right leg from z = outer to leg_b, the mirrored inside
	// arc, and the left leg spanning (leg_a - outer) along X.
	outer := radius + thickness
	ossb := outer * math.tan(0.5 * sheet_parity_rad(90))
	quarter := 0.25 * math.PI * (outer * outer - radius * radius)
	area := (leg_a - ossb) * thickness + (leg_b - ossb) * thickness + quarter
	expected_volume := width * area

	testing.expect(t, m.watertight)
	testing.expect(t, mesh.mesh_check_watertight(&m))
	testing.expect(t, m.tri_count > 0)
	testing.expectf(t, m.volume_mm3 > 0, "L bracket volume must be positive")
	testing.expectf(
		t,
		sheet_parity_near(m.volume_mm3, expected_volume, expected_volume * 0.005),
		"L bracket volume %.6f vs closed form %.6f",
		m.volume_mm3,
		expected_volume,
	)

	// Surface area: two caps plus the swept cross-section perimeter.
	perimeter := thickness +
		2 * (leg_a - ossb) +
		2 * (leg_b - ossb) +
		0.5 * math.PI * (outer + radius)
	expected_surface := 2 * area + width * perimeter
	testing.expectf(
		t,
		sheet_parity_near(m.surface_area_mm2, expected_surface, expected_surface * 0.02),
		"L bracket surface %.6f vs closed form %.6f",
		m.surface_area_mm2,
		expected_surface,
	)

	// Flat pattern: flange sum minus one 90 degree bend deduction.
	expected_flat := (leg_a + leg_b) - sheet_parity_bd(90, radius, thickness, k_factor)
	testing.expectf(
		t,
		sheet_parity_near(flat_len, expected_flat, 1e-12),
		"flat length %.17g vs closed form %.17g",
		flat_len,
		expected_flat,
	)
	testing.expect(t, sheet_parity_near(flat_width, width, 1e-12))

	// Extents: X spans the base leg, Y the extrusion width, Z the tall leg.
	expected_min := [3]f64{0, 0, 0}
	expected_max := [3]f64{leg_a, width, leg_b}
	for i in 0 ..< 3 {
		testing.expectf(
			t,
			sheet_parity_near(f64(m.bounds_min[i]), expected_min[i], 1e-3),
			"L bracket bounds_min[%d] = %.6f, want %.6f",
			i,
			f64(m.bounds_min[i]),
			expected_min[i],
		)
		testing.expectf(
			t,
			sheet_parity_near(f64(m.bounds_max[i]), expected_max[i], 1e-3),
			"L bracket bounds_max[%d] = %.6f, want %.6f",
			i,
			f64(m.bounds_max[i]),
			expected_max[i],
		)
	}

	testing.expect(t, fid != 0)
	testing.expect_value(t, len(doc.features), 1)
	testing.expect(t, len(doc.provenance) > 3)
	for entry in doc.provenance {
		testing.expect_value(t, entry.feature_id, fid)
	}

	// Volume is linear in width while every other scalar stays put.
	wide, wide_len, wide_width, wide_fid, wide_err := make_sheet_l_bracket_mesh(
		&doc,
		"l-bracket-wide",
		2 * width,
		leg_a,
		leg_b,
		thickness,
		radius,
		k_factor,
		16,
		alloc,
	)
	defer mesh.mesh_destroy(&wide)
	testing.expect(t, wide_err.kind == .None)
	testing.expect(t, mesh.mesh_check_watertight(&wide))
	testing.expectf(
		t,
		sheet_parity_near(wide.volume_mm3, 2 * m.volume_mm3, m.volume_mm3 * 0.005),
		"doubling width must double volume: %.6f vs %.6f",
		wide.volume_mm3,
		2 * m.volume_mm3,
	)
	testing.expect(t, sheet_parity_near(wide_len, flat_len, 1e-12))
	testing.expect(t, sheet_parity_near(wide_width, 2 * width, 1e-12))
	testing.expect(t, wide_fid != 0 && wide_fid != fid)
	testing.expect_value(t, len(doc.features), 2)
}

@(test)
test_sheet_l_bracket_volume_and_watertight :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	// The helper owns every defer (document and both meshes), so it has fully
	// unwound by the time it returns and the leak checks above see a clean slate.
	sheet_parity_l_bracket(t, alloc)
}

// --- 4. U channel solid + flat-pattern DXF ---------------------------------

sheet_parity_u_channel :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "sheet_parity_u", allocator = alloc)
	defer ir.document_destroy(&doc)

	width := 50.0
	leg_a := 20.0
	base := 30.0
	leg_b := 40.0
	thickness := 2.0
	radius := 2.0
	k_factor := 0.40

	m, flat_len, flat_width, fid, err := make_sheet_u_channel_mesh(
		&doc,
		"u-channel",
		width,
		leg_a,
		base,
		leg_b,
		thickness,
		radius,
		k_factor,
		16,
		alloc,
	)
	defer mesh.mesh_destroy(&m)
	if !testing.expectf(t, err.kind == .None, "U channel build failed: %v", err.message) {
		return
	}

	// Cross-section: two legs and one base span shortened by the setbacks, plus
	// two quarter annuli, one per bend.
	outer := radius + thickness
	ossb := outer * math.tan(0.5 * sheet_parity_rad(90))
	quarter := 0.25 * math.PI * (outer * outer - radius * radius)
	area := (leg_a - ossb) * thickness +
		(base - 2 * ossb) * thickness +
		(leg_b - ossb) * thickness +
		2 * quarter
	expected_volume := width * area

	testing.expect(t, m.watertight)
	testing.expect(t, mesh.mesh_check_watertight(&m))
	testing.expect(t, m.tri_count > 0)
	testing.expectf(t, m.volume_mm3 > 0, "U channel volume must be positive")
	testing.expectf(
		t,
		sheet_parity_near(m.volume_mm3, expected_volume, expected_volume * 0.005),
		"U channel volume %.6f vs closed form %.6f",
		m.volume_mm3,
		expected_volume,
	)

	// Flat pattern: three flanges minus two identical 90 degree deductions.
	expected_flat := (leg_a + base + leg_b) - 2 * sheet_parity_bd(90, radius, thickness, k_factor)
	testing.expectf(
		t,
		sheet_parity_near(flat_len, expected_flat, 1e-12),
		"flat length %.17g vs closed form %.17g",
		flat_len,
		expected_flat,
	)
	testing.expect(t, sheet_parity_near(flat_width, width, 1e-12))

	// Extents: (base, width, max(leg_a, leg_b)).
	expected_extents := [3]f64{base, width, max(leg_a, leg_b)}
	for i in 0 ..< 3 {
		testing.expectf(
			t,
			sheet_parity_near(f64(m.bounds_min[i]), 0, 1e-3),
			"U channel bounds_min[%d] = %.6f, want 0",
			i,
			f64(m.bounds_min[i]),
		)
		testing.expectf(
			t,
			sheet_parity_near(f64(m.bounds_max[i]), expected_extents[i], 1e-3),
			"U channel bounds_max[%d] = %.6f, want %.6f",
			i,
			f64(m.bounds_max[i]),
			expected_extents[i],
		)
	}
	testing.expect(t, fid != 0 && len(doc.provenance) > 3)

	// --- Flat-pattern DXF: one CUT polyline plus one BEND line per bend ------
	bend_allowance := sheet_parity_ba(90, radius, thickness, k_factor)
	// Flat space: left leg flat, half a bend allowance to the bend centre, the
	// base flat, then the second bend centre.
	bend_x: [2]f64
	bend_x[0] = (leg_a - ossb) + 0.5 * bend_allowance
	bend_x[1] = bend_x[0] + 0.5 * bend_allowance + (base - 2 * ossb) + 0.5 * bend_allowance
	testing.expect(t, bend_x[0] > 0 && bend_x[0] < flat_len)
	testing.expect(t, bend_x[1] > bend_x[0] && bend_x[1] < flat_len)

	dxf, dxf_ok := export_sheet_flat_dxf(flat_len, flat_width, bend_x[:], alloc)
	defer delete(dxf, alloc)
	if !testing.expectf(t, dxf_ok, "export_sheet_flat_dxf failed for flat %.6f", flat_len) {
		return
	}

	for token in ([]string{"AC1015", "$INSUNITS\n70\n4\n", "0\nLWPOLYLINE\n8\nCUT\n"}) {
		testing.expectf(t, strings.contains(dxf, token), "DXF is missing token %q", token)
	}
	testing.expect_value(t, strings.count(dxf, "0\nLWPOLYLINE\n8\nCUT\n"), 1)
	testing.expect_value(t, strings.count(dxf, "0\nLINE\n8\nBEND\n"), 2)
	// The CUT outline must carry the exact flat dimensions at %.6f precision.
	corner_buf: [96]u8
	far_corner := fmt.bprintf(corner_buf[:], "10\n%.6f\n20\n%.6f\n", flat_len, flat_width)
	testing.expectf(
		t,
		strings.contains(dxf, far_corner),
		"CUT outline is missing the (%.6f, %.6f) corner",
		flat_len,
		flat_width,
	)

	// Each bend line must land on its exact flat coordinate and span the width.
	block_buf: [192]u8
	for x in bend_x {
		block := fmt.bprintf(
			block_buf[:],
			"0\nLINE\n8\nBEND\n10\n%.6f\n20\n0\n11\n%.6f\n21\n%.6f\n",
			x,
			x,
			flat_width,
		)
		testing.expectf(
			t,
			strings.contains(dxf, block),
			"DXF is missing the bend line at x = %.6f over width %.6f",
			x,
			flat_width,
		)
	}

	res, msg, parsed := sketch2d.dxf_parse_bytes(transmute([]byte)dxf, allocator = alloc)
	defer sketch2d.dxf_import_destroy(&res)
	if !testing.expectf(t, parsed, "DXF failed to parse: %s", msg) {
		return
	}
	testing.expect_value(t, res.stats.insunits, 4)
	testing.expect_value(t, res.stats.lwpolylines, 1)
	testing.expect_value(t, res.stats.lines, 2)
	testing.expect_value(t, res.stats.loops_closed, 1)
	testing.expect_value(t, res.stats.loops_open, 2)
	testing.expect_value(t, len(res.loops), 3)

	closed_loops, open_loops, matched_bends := 0, 0, 0
	for i in 0 ..< len(res.loops) {
		loop := res.loops[i]
		lo, hi := sheet_parity_loop_bounds(loop)
		if res.is_closed[i] {
			closed_loops += 1
			// The CUT polyline is the exact flat rectangle, rounded by %.6f.
			testing.expectf(
				t,
				sheet_parity_near(lo[0], 0, 1e-5) &&
				sheet_parity_near(lo[1], 0, 1e-5) &&
				sheet_parity_near(hi[0], flat_len, 1e-5) &&
				sheet_parity_near(hi[1], flat_width, 1e-5),
				"CUT rectangle bounds (%v, %v) vs flat (%.6f, %.6f)",
				lo,
				hi,
				flat_len,
				flat_width,
			)
			continue
		}
		open_loops += 1
		testing.expectf(
			t,
			sheet_parity_near(lo[1], 0, 1e-5) && sheet_parity_near(hi[1], flat_width, 1e-5),
			"BEND line %d vertical span (%.6f, %.6f) vs width %.6f",
			i,
			lo[1],
			hi[1],
			flat_width,
		)
		x := loop[0][0]
		testing.expectf(
			t,
			sheet_parity_near(loop[len(loop) - 1][0], x, 1e-6),
			"BEND line %d is not vertical",
			i,
		)
		for want in bend_x {
			if sheet_parity_near(x, want, 1e-5) {
				matched_bends += 1
			}
		}
	}
	testing.expect_value(t, closed_loops, 1)
	testing.expect_value(t, open_loops, 2)
	testing.expect_value(t, matched_bends, 2)

	// Export guard rails: non-positive extents and out-of-range bend stations.
	bad_cases := [][3]f64{
		{0, 50, 2}, // zero flat length
		{80, 0, 2}, // zero flat width
		{80, -1, 2}, // negative flat width
		{80, 50, 0}, // bend station on the trim edge
		{80, 50, 80}, // bend station on the far trim edge
		{80, 50, -5}, // negative bend station
		{math.nan_f64(), 50, 2},
		{80, math.inf_f64(1), 2},
	}
	for c in bad_cases {
		out, ok := export_sheet_flat_dxf(c[0], c[1], []f64{c[2]}, alloc)
		testing.expectf(t, !ok, "export_sheet_flat_dxf accepted %v", c)
		testing.expect_value(t, len(out), 0)
	}
	// Zero bend lines is legal and yields the bare CUT outline.
	bare, bare_ok := export_sheet_flat_dxf(flat_len, flat_width, nil, alloc)
	defer delete(bare, alloc)
	testing.expect(t, bare_ok)
	testing.expect_value(t, strings.count(bare, "0\nLINE\n8\nBEND\n"), 0)
}

@(test)
test_sheet_u_channel_and_dxf_layers :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	// The helper owns the document, mesh, DXF string and DXF import; every defer
	// has executed before the leak assertions above run.
	sheet_parity_u_channel(t, alloc)
}
