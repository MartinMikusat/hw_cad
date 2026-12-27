package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:nurbs"

// Role:   Tests for the NURBS <-> trimmed B-Rep bridge. Covers the bilinear
//         patch sample bounds/area against the analytic surface integral, the
//         outer+hole UV trim clipping, `same_sense` winding reversal, a
//         degree-(2,2) curved patch, and the documented invalid-input guards.
// Wiring: `tbrep_make_bilinear_nurbs_solid_patch` / `tbrep_add_nurbs_face` ->
//         `tbrep_tessellate_nurbs_face`; every owned solid, surface and
//         triangle slice is freed under a `mem.Tracking_Allocator`.

//
// Helpers.
//

nbbt_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bad free of %v at %v", entry.memory, entry.location)
	}
	for _, leak in track.allocation_map {
		testing.expectf(t, false, "leaked %v bytes at %v", leak.size, leak)
	}
}

nbbt_flat_surface :: proc(p00: [3]f64, p10: [3]f64, p01: [3]f64, p11: [3]f64, alloc: mem.Allocator) -> nurbs.Surface {
	ctrl := make([][3]f64, 4, alloc)
	ctrl[0] = p00 // (u=0, v=0)
	ctrl[1] = p01 // (u=0, v=1)
	ctrl[2] = p10 // (u=1, v=0)
	ctrl[3] = p11 // (u=1, v=1)
	knots_u := make([]f64, 4, alloc)
	knots_v := make([]f64, 4, alloc)
	for k in 0 ..< 4 {
		value := k < 2 ? 0.0 : 1.0
		knots_u[k] = value
		knots_v[k] = value
	}
	return nurbs.Surface{
		deg_u = 1,
		deg_v = 1,
		nu = 2,
		nv = 2,
		knots_u = knots_u,
		knots_v = knots_v,
		ctrl = ctrl,
		weights = nil,
		allocator = alloc,
	}
}

// A degree-(2,2) Bezier patch over x in [0, 10], y in [0, 6] whose four corner
// control points sit at z = 0 and whose five interior control points sit at
// z = 5, giving a strictly curved arch with an apex of 3.75 (Bezier convex hull
// bound is 5.0).
nbbt_quadratic_surface :: proc(alloc: mem.Allocator) -> nurbs.Surface {
	ctrl := make([][3]f64, 9, alloc)
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			is_corner := (i == 0 || i == 2) && (j == 0 || j == 2)
			z := is_corner ? 0.0 : 5.0
			ctrl[i * 3 + j] = [3]f64{f64(i) * 5.0, f64(j) * 3.0, z}
		}
	}
	knots_u := make([]f64, 6, alloc)
	knots_v := make([]f64, 6, alloc)
	for k in 0 ..< 6 {
		value := k < 3 ? 0.0 : 1.0
		knots_u[k] = value
		knots_v[k] = value
	}
	return nurbs.Surface{
		deg_u = 2,
		deg_v = 2,
		nu = 3,
		nv = 3,
		knots_u = knots_u,
		knots_v = knots_v,
		ctrl = ctrl,
		weights = nil,
		allocator = alloc,
	}
}

// A flat square patch of side `size` in the z = 0 plane with optional trim loops.
nbbt_make_flat_solid :: proc(
	name: string,
	size: f64,
	alloc: mem.Allocator,
	outer_uv: [][2]f64,
	hole_uvs: [][][2]f64,
	same_sense: bool,
) -> (
	s: TBRep_Solid,
	ok: bool,
) {
	surf := nbbt_flat_surface({0, 0, 0}, {size, 0, 0}, {0, size, 0}, {size, size, 0}, alloc)
	defer nurbs.surface_destroy(&surf)
	tbrep_init(&s, name, alloc)
	if !tbrep_add_nurbs_face(&s, surf, outer_uv, hole_uvs, same_sense, 0) {
		tbrep_destroy(&s)
		return {}, false
	}
	return s, true
}

nbbt_tri_area :: proc(tri: [3][3]f32) -> f64 {
	ax := f64(tri[1][0] - tri[0][0])
	ay := f64(tri[1][1] - tri[0][1])
	az := f64(tri[1][2] - tri[0][2])
	bx := f64(tri[2][0] - tri[0][0])
	by := f64(tri[2][1] - tri[0][1])
	bz := f64(tri[2][2] - tri[0][2])
	cx := ay * bz - az * by
	cy := az * bx - ax * bz
	cz := ax * by - ay * bx
	return 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)
}

nbbt_total_area :: proc(tris: [][3][3]f32) -> f64 {
	total := 0.0
	for tri in tris {
		total += nbbt_tri_area(tri)
	}
	return total
}

// Analytic integral of |S_u x S_v| over the unit square for a bilinear patch
// S(u, v) = p00 + u*(p10-p00) + v*(p01-p00) + u*v*C, evaluated by midpoint
// quadrature on an `n x n` grid.
nbbt_bilinear_area_ref :: proc(p00: [3]f64, p10: [3]f64, p01: [3]f64, p11: [3]f64, n: int) -> f64 {
	ea := [3]f64{p10[0] - p00[0], p10[1] - p00[1], p10[2] - p00[2]}
	eb := [3]f64{p01[0] - p00[0], p01[1] - p00[1], p01[2] - p00[2]}
	ec := [3]f64{
		p11[0] - p10[0] - p01[0] + p00[0],
		p11[1] - p10[1] - p01[1] + p00[1],
		p11[2] - p10[2] - p01[2] + p00[2],
	}
	step := 1.0 / f64(n)
	total := 0.0
	for i in 0 ..< n {
		u := (f64(i) + 0.5) * step
		for j in 0 ..< n {
			v := (f64(j) + 0.5) * step
			su := [3]f64{ea[0] + v * ec[0], ea[1] + v * ec[1], ea[2] + v * ec[2]}
			sv := [3]f64{eb[0] + u * ec[0], eb[1] + u * ec[1], eb[2] + u * ec[2]}
			cx := su[1] * sv[2] - su[2] * sv[1]
			cy := su[2] * sv[0] - su[0] * sv[2]
			cz := su[0] * sv[1] - su[1] * sv[0]
			total += math.sqrt(cx * cx + cy * cy + cz * cz)
		}
	}
	return total * step * step
}

// Area-weighted mean of the unit triangle normals' Z component.
nbbt_avg_normal_z :: proc(tris: [][3][3]f32) -> f64 {
	sum_z := 0.0
	sum_area := 0.0
	for tri in tris {
		area := nbbt_tri_area(tri)
		if !(area > 1e-18) {
			continue
		}
		ax := f64(tri[1][0] - tri[0][0])
		ay := f64(tri[1][1] - tri[0][1])
		az := f64(tri[1][2] - tri[0][2])
		bx := f64(tri[2][0] - tri[0][0])
		by := f64(tri[2][1] - tri[0][1])
		bz := f64(tri[2][2] - tri[0][2])
		cx := ay * bz - az * by
		cy := az * bx - ax * bz
		cz := ax * by - ay * bx
		length := math.sqrt(cx * cx + cy * cy + cz * cz)
		if !(length > 1e-18) {
			continue
		}
		sum_z += (cz / length) * area
		sum_area += area
	}
	if !(sum_area > 1e-18) {
		return 0.0
	}
	return sum_z / sum_area
}

nbbt_all_finite :: proc(tris: [][3][3]f32) -> bool {
	for tri in tris {
		for vertex in tri {
			for c in 0 ..< 3 {
				if math.is_nan(f64(vertex[c])) || math.is_inf(f64(vertex[c]), 0) {
					return false
				}
			}
		}
	}
	return true
}

nbbt_tri_bounds :: proc(tris: [][3][3]f32) -> (mn: [3]f64, mx: [3]f64) {
	if len(tris) == 0 {
		return {0, 0, 0}, {0, 0, 0}
	}
	mn = [3]f64{math.INF_F64, math.INF_F64, math.INF_F64}
	mx = [3]f64{-math.INF_F64, -math.INF_F64, -math.INF_F64}
	for tri in tris {
		for vertex in tri {
			for c in 0 ..< 3 {
				v := f64(vertex[c])
				mn[c] = math.min(mn[c], v)
				mx[c] = math.max(mx[c], v)
			}
		}
	}
	return mn, mx
}

//
// Tests.
//

@(test)
test_nbb_bilinear_patch_area_and_normal :: proc(t: ^testing.T) {
	track := mem.Tracking_Allocator{}
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nbbt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	p00 := [3]f64{0, 0, 0}
	p10 := [3]f64{10, 0, 0}
	p01 := [3]f64{0, 6, 0}
	p11 := [3]f64{10, 6, 2}

	s, s_ok := tbrep_make_bilinear_nurbs_solid_patch("nbb_quad", p00, p10, p01, p11, alloc)
	testing.expect(t, s_ok, "bilinear patch must build")
	if !s_ok {
		return
	}
	defer tbrep_destroy(&s)

	tris, t_ok := tbrep_tessellate_nurbs_face(&s, 0, 12, 12, alloc)
	testing.expect(t, t_ok, "12x12 tessellation must succeed")
	if !t_ok {
		return
	}
	defer delete(tris, alloc)

	testing.expect_value(t, len(tris), 288)
	testing.expect(t, nbbt_all_finite(tris), "all tessellated vertices must be finite")

	mn, mx := nbbt_tri_bounds(tris)
	expect_mn := [3]f64{0, 0, 0}
	expect_mx := [3]f64{10, 6, 2}
	for c in 0 ..< 3 {
		testing.expectf(
			t,
			math.abs(mn[c] - expect_mn[c]) <= 1e-5,
			"bounds min[%d] = %v, want %v",
			c,
			mn[c],
			expect_mn[c],
		)
		testing.expectf(
			t,
			math.abs(mx[c] - expect_mx[c]) <= 1e-5,
			"bounds max[%d] = %v, want %v",
			c,
			mx[c],
			expect_mx[c],
		)
	}

	area := nbbt_total_area(tris)
	area_ref := nbbt_bilinear_area_ref(p00, p10, p01, p11, 256)
	rel := math.abs(area - area_ref) / area_ref
	testing.expectf(t, rel <= 0.01, "triangle area %v vs analytic %v (rel err %v)", area, area_ref, rel)
	testing.expect(t, area > 0.0, "bilinear patch area must be positive")

}

@(test)
test_nbb_trimmed_outer_and_hole :: proc(t: ^testing.T) {
	track := mem.Tracking_Allocator{}
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nbbt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	outer := [4][2]f64{{0, 0}, {1, 0}, {1, 1}, {0, 1}}
	hole := [4][2]f64{{0.3, 0.3}, {0.7, 0.3}, {0.7, 0.7}, {0.3, 0.7}}
	holes := [1][][2]f64{hole[:]}

	s, s_ok := nbbt_make_flat_solid("nbb_trim_hole", 10, alloc, outer[:], holes[:], true)
	testing.expect(t, s_ok, "trimmed flat patch must build")
	if !s_ok {
		return
	}
	defer tbrep_destroy(&s)

	tris, t_ok := tbrep_tessellate_nurbs_face(&s, 0, 20, 20, alloc)
	testing.expect(t, t_ok, "20x20 trimmed tessellation must succeed")
	if !t_ok {
		return
	}
	defer delete(tris, alloc)

	area := nbbt_total_area(tris)
	expect_area := 84.0 // 100 (outer) - 16 (0.4 x 0.4 hole) in world units.
	rel := math.abs(area - expect_area) / expect_area
	testing.expectf(t, rel <= 0.10, "trimmed area %v vs expected %v (rel err %v)", area, expect_area, rel)
	testing.expectf(t, area < 96.0, "trimmed area %v must be strictly below the untrimmed-bound value 96.0", area)
	testing.expect(t, nbbt_all_finite(tris), "trimmed vertices must be finite")

}

@(test)
test_nbb_same_sense_flips_normal :: proc(t: ^testing.T) {
	track := mem.Tracking_Allocator{}
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nbbt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	outer := [4][2]f64{{0, 0}, {1, 0}, {1, 1}, {0, 1}}

	pos_solid, pos_ok := nbbt_make_flat_solid("nbb_sense_pos", 10, alloc, outer[:], nil, true)
	testing.expect(t, pos_ok, "same_sense=true patch must build")
	if !pos_ok {
		return
	}
	defer tbrep_destroy(&pos_solid)

	pos_tris, pos_t_ok := tbrep_tessellate_nurbs_face(&pos_solid, 0, 6, 6, alloc)
	testing.expect(t, pos_t_ok, "same_sense=true tessellation must succeed")
	if !pos_t_ok {
		return
	}
	defer delete(pos_tris, alloc)

	neg_solid, neg_ok := nbbt_make_flat_solid("nbb_sense_neg", 10, alloc, outer[:], nil, false)
	testing.expect(t, neg_ok, "same_sense=false patch must build")
	if !neg_ok {
		return
	}
	defer tbrep_destroy(&neg_solid)

	neg_tris, neg_t_ok := tbrep_tessellate_nurbs_face(&neg_solid, 0, 6, 6, alloc)
	testing.expect(t, neg_t_ok, "same_sense=false tessellation must succeed")
	if !neg_t_ok {
		return
	}
	defer delete(neg_tris, alloc)

	pos_z := nbbt_avg_normal_z(pos_tris)
	neg_z := nbbt_avg_normal_z(neg_tris)
	testing.expectf(t, math.abs(pos_z) > 0.99, "same_sense=true average normal Z = %v, want |Z| > 0.99", pos_z)
	testing.expectf(t, math.abs(neg_z) > 0.99, "same_sense=false average normal Z = %v, want |Z| > 0.99", neg_z)
	testing.expectf(t, pos_z * neg_z < 0.0, "same_sense must flip the winding: %v vs %v", pos_z, neg_z)
	testing.expect(t, pos_z > 0.99 || neg_z > 0.99, "one orientation must face +Z")
	testing.expect(t, pos_z < -0.99 || neg_z < -0.99, "the other orientation must face -Z")

}

@(test)
test_nbb_quadratic_curved_patch :: proc(t: ^testing.T) {
	track := mem.Tracking_Allocator{}
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nbbt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	surf := nbbt_quadratic_surface(alloc)
	defer nurbs.surface_destroy(&surf)

	s: TBRep_Solid
	tbrep_init(&s, "nbb_arch", alloc)
	defer tbrep_destroy(&s)

	added := tbrep_add_nurbs_face(&s, surf, nil, nil, true, 0)
	testing.expect(t, added, "degree-(2,2) patch must be accepted")
	if !added {
		return
	}

	tris, t_ok := tbrep_tessellate_nurbs_face(&s, 0, 16, 16, alloc)
	testing.expect(t, t_ok, "curved tessellation must succeed")
	if !t_ok {
		return
	}
	defer delete(tris, alloc)

	testing.expect(t, len(tris) > 0, "curved patch must emit triangles")
	testing.expect(t, nbbt_all_finite(tris), "curved vertices must be finite")

	mn, mx := nbbt_tri_bounds(tris)
	z_min := mn[2]
	z_max := mx[2]
	testing.expectf(t, z_max >= 2.0 && z_max <= 5.0, "peak Z = %v, want within [2.0, 5.0]", z_max)
	testing.expectf(t, (z_max - z_min) > 1.0, "patch must be strictly curved: z_max=%v z_min=%v", z_max, z_min)
	testing.expect(t, z_min >= -1e-9, "corner control points keep the arch above z = 0")

}

@(test)
test_nbb_invalid_guards :: proc(t: ^testing.T) {
	track := mem.Tracking_Allocator{}
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		nbbt_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	// 1. Nil solid is rejected by both entry points without allocating.
	nil_tris, nil_ok := tbrep_tessellate_nurbs_face(nil, 0, 4, 4, alloc)
	testing.expect(t, !nil_ok, "nil solid tessellation must fail")
	testing.expect_value(t, len(nil_tris), 0)

	probe := nbbt_flat_surface({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, alloc)
	testing.expect(t, !tbrep_add_nurbs_face(nil, probe, nil, nil, true, 0), "nil solid must reject a NURBS face")
	nurbs.surface_destroy(&probe)

	// 2. Out-of-range (and negative) face indices are rejected.
	flat, flat_ok := tbrep_make_bilinear_nurbs_solid_patch(
		"nbb_guards",
		{0, 0, 0},
		{4, 0, 0},
		{0, 4, 0},
		{4, 4, 0},
		alloc,
	)
	testing.expect(t, flat_ok, "guard fixture patch must build")
	if flat_ok {
		bad_tris, bad_ok := tbrep_tessellate_nurbs_face(&flat, 7, 4, 4, alloc)
		testing.expect(t, !bad_ok, "face index past the end must fail")
		testing.expect_value(t, len(bad_tris), 0)

		neg_tris, neg_ok := tbrep_tessellate_nurbs_face(&flat, -1, 4, 4, alloc)
		testing.expect(t, !neg_ok, "negative face index must fail")
		testing.expect_value(t, len(neg_tris), 0)

		seg_tris, seg_ok := tbrep_tessellate_nurbs_face(&flat, 0, 0, 4, alloc)
		testing.expect(t, !seg_ok, "zero u_segs must fail")
		testing.expect_value(t, len(seg_tris), 0)

		tbrep_destroy(&flat)
	}

	// 3. Degenerate collinear corners cannot form an orientable patch.
	degen, degen_ok := tbrep_make_bilinear_nurbs_solid_patch(
		"nbb_degenerate",
		{0, 0, 0},
		{1, 0, 0},
		{2, 0, 0},
		{3, 0, 0},
		alloc,
	)
	testing.expect(t, !degen_ok, "collinear corners must be rejected")
	testing.expect(t, len(degen.faces) == 0, "rejected degenerate patch must stay empty")

	// 4. A UV trim ring with fewer than 3 points is rejected.
	short_ring := [2][2]f64{{0, 0}, {1, 0}}
	surf := nbbt_flat_surface({0, 0, 0}, {2, 0, 0}, {0, 2, 0}, {2, 2, 0}, alloc)
	defer nurbs.surface_destroy(&surf)

	s: TBRep_Solid
	tbrep_init(&s, "nbb_short_ring", alloc)
	defer tbrep_destroy(&s)
	testing.expect(
		t,
		!tbrep_add_nurbs_face(&s, surf, short_ring[:], nil, true, 0),
		"2-point outer UV ring must be rejected",
	)

}
