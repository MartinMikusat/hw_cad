package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:nurbs"

// Role: Analytical parity, hole-nesting, invalid-input guard and
//       allocator-ownership coverage for conformal_trim_tessellate_nurbs in
//       curve_trim.odin. The oracles below are closed-form / high-resolution
//       f64 quadrature and never read the mesh, so they cannot drift through a
//       shared code path.
// Wiring: conformal_trim_tessellate_nurbs -> [][3][3]f32, audited for
//         finiteness, degenerate triangles, unit normals and total area, with a
//         core:mem Tracking_Allocator guarding every byte handed to the caller.
//
// Accuracy expectations: both regions are trimmed over a uniform UV grid, so the
// remaining error is (a) the chordal deficit of the inscribed loop polygons and
// (b) the flat-triangle deficit of a bilinear patch. For >= 40 loop segments and
// a 20x20 grid both stay two orders of magnitude below the 1% band asserted here.

// Euclidean length of an f64 3-vector.
ctp_len3 :: proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
}

// Area and unit normal of one f32 triangle, widened to f64 exactly as the
// emitter's own degeneracy test does. `area == 0` means the triangle collapsed.
ctp_tri_stats :: proc(tri: [3][3]f32) -> (area: f64, unit_n: [3]f64) {
	ax := f64(tri[1][0]) - f64(tri[0][0])
	ay := f64(tri[1][1]) - f64(tri[0][1])
	az := f64(tri[1][2]) - f64(tri[0][2])
	bx := f64(tri[2][0]) - f64(tri[0][0])
	by := f64(tri[2][1]) - f64(tri[0][1])
	bz := f64(tri[2][2]) - f64(tri[0][2])
	nx := ay * bz - az * by
	ny := az * bx - ax * bz
	nz := ax * by - ay * bx
	n := [3]f64{nx, ny, nz}
	length := ctp_len3(n)
	if !(length > 0) {
		return 0, n
	}
	return length * 0.5, n / length
}

// Area of one f64 triangle, used by the reference quadrature only.
ctp_area3 :: proc(a, b, c: [3]f64) -> f64 {
	ax, ay, az := b[0] - a[0], b[1] - a[1], b[2] - a[2]
	bx, by, bz := c[0] - a[0], c[1] - a[1], c[2] - a[2]
	nx := ay * bz - az * by
	ny := az * bx - ax * bz
	nz := ax * by - ay * bx
	return 0.5 * math.sqrt(nx * nx + ny * ny + nz * nz)
}

// Shared mesh audit: every coordinate finite, every triangle non-degenerate,
// every triangle normal finite and unit length. Returns the summed area so the
// caller can compare it against its analytic oracle.
ctp_audit_tris :: proc(t: ^testing.T, label: string, tris: [][3][3]f32) -> (area: f64) {
	if !testing.expectf(t, len(tris) > 0, "%s: expected a non-empty mesh", label) {
		return 0
	}
	bad_vert := 0
	degenerate := 0
	bad_norm := 0
	for tri in tris {
		for v in tri {
			finite := true
			for x in v {
				if math.is_nan(x) || math.is_inf(x, 0) {
					finite = false
				}
			}
			if !finite {
				bad_vert += 1
			}
		}
		tri_area, unit_n := ctp_tri_stats(tri)
		if !(tri_area > 0) {
			degenerate += 1
			continue
		}
		n_ok := true
		for x in unit_n {
			if math.is_nan(x) || math.is_inf(x, 0) {
				n_ok = false
			}
		}
		if !n_ok || !(math.abs(ctp_len3(unit_n) - 1) < 1e-6) {
			bad_norm += 1
		}
		area += tri_area
	}
	testing.expectf(t, bad_vert == 0, "%s: %d non-finite vertex coordinates", label, bad_vert)
	testing.expectf(t, degenerate == 0, "%s: %d degenerate (zero-area) triangles", label, degenerate)
	testing.expectf(t, bad_norm == 0, "%s: %d non-finite or non-unit normals", label, bad_norm)
	return area
}

// Fills `out` with a counterclockwise inscribed polygon approximation of one
// circle in UV parameter space.
ctp_circle :: proc(out: [][2]f64, center: [2]f64, radius: f64) {
	n := len(out)
	for &p, i in out {
		angle := 2.0 * math.PI * f64(i) / f64(n)
		p = {center[0] + radius * math.cos(angle), center[1] + radius * math.sin(angle)}
	}
}

// Sample point of the bilinear hyperbolic paraboloid z = a * u * v.
ctp_saddle_point :: proc(a, u, v: f64) -> [3]f64 {
	return {u, v, a * u * v}
}

// Reference surface area of the saddle patch over the disk (u^2 + v^2 <= r^2),
// integrated in polar coordinates at a resolution far finer than the trim grid.
// The polar cells are exact in theta up to their chordal sagitta, so the
// remaining error is ~(2*pi/n_t)^2 / 6 relative to the disk area.
ctp_disk_ref_area :: proc(a, radius: f64, n_r, n_t: int) -> f64 {
	area: f64
	dtheta := 2.0 * math.PI / f64(n_t)
	for j in 0 ..< n_t {
		t0 := f64(j) * dtheta
		t1 := f64(j + 1) * dtheta
		cos0, sin0 := math.cos(t0), math.sin(t0)
		cos1, sin1 := math.cos(t1), math.sin(t1)
		for i in 0 ..< n_r {
			r0 := radius * f64(i) / f64(n_r)
			r1 := radius * f64(i + 1) / f64(n_r)
			p00 := ctp_saddle_point(a, r0 * cos0, r0 * sin0)
			p10 := ctp_saddle_point(a, r1 * cos0, r1 * sin0)
			p11 := ctp_saddle_point(a, r1 * cos1, r1 * sin1)
			p01 := ctp_saddle_point(a, r0 * cos1, r0 * sin1)
			area += ctp_area3(p00, p10, p11) + ctp_area3(p00, p11, p01)
		}
	}
	return area
}

// Case 1: planar [0,20]x[0,20] domain with two disjoint circular holes (R=2 and
// R=3). Analytical area = 400 - pi * (4 + 9).
ctp_multi_hole_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Row-major ctrl [u * nv + v]; the plane carries position (u, v, 0), so the
	// loop parameters are the world XY coordinates as well.
	s := nurbs.Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 20, 20}, knots_v = {0, 0, 20, 20},
		ctrl = {{0, 0, 0}, {0, 20, 0}, {20, 0, 0}, {20, 20, 0}},
	}
	hole_a: [48][2]f64
	hole_b: [64][2]f64
	ctp_circle(hole_a[:], {6, 6}, 2)
	ctp_circle(hole_b[:], {14, 13}, 3)
	outer := [4][2]f64{{0, 0}, {20, 0}, {20, 20}, {0, 20}}
	loops := [3][][2]f64{outer[:], hole_a[:], hole_b[:]}
	radius_a: f64 = 2
	radius_b: f64 = 3

	{
		// Internal temp scratch is owned by the same tracked allocator so any
		// missed temp release shows up in the outer leak check too.
		context.temp_allocator = alloc
		count := 24
		tris, stats, ok := conformal_trim_tessellate_nurbs(&s, loops[:], count, count, true, alloc)
		defer delete(tris, alloc)

		testing.expectf(t, ok, "two-hole plane trim should succeed")
		if !ok {
			return
		}
		testing.expectf(t, stats.tris == len(tris), "two-hole: stats.tris=%d len(tris)=%d", stats.tris, len(tris))
		testing.expectf(
			t,
			stats.full_cells + stats.clipped_cells + stats.skipped_cells == count * count,
			"two-hole: cell accounting %d + %d + %d != %d",
			stats.full_cells,
			stats.clipped_cells,
			stats.skipped_cells,
			count * count,
		)
		testing.expectf(t, stats.full_cells > 0, "two-hole: expected interior (full) cells")
		testing.expectf(t, stats.clipped_cells > 0, "two-hole: expected hole-boundary (clipped) cells")

		area := ctp_audit_tris(t, "two-hole", tris)
		expected := 400.0 - math.PI * (radius_a * radius_a + radius_b * radius_b)
		testing.expectf(
			t,
			math.abs(area - expected) < expected * 0.01,
			"two-hole area %.6f vs expected %.6f (rel err %.4f%%, band 1%%)",
			area,
			expected,
			math.abs(area - expected) / expected * 100.0,
		)

		// Uniform CCW winding over a planar patch: the projection is never flipped.
		centers := [2][2]f64{{6, 6}, {14, 13}}
		radii := [2]f64{radius_a, radius_b}
		// Inscribed hole polygons sit at most one sagitta inside the circle.
		tol := 0.05
		bad_wind := 0
		bad_plane := 0
		bad_hole := 0
		bad_box := 0
		for tri in tris {
			a := [2]f64{f64(tri[1][0]) - f64(tri[0][0]), f64(tri[1][1]) - f64(tri[0][1])}
			b := [2]f64{f64(tri[2][0]) - f64(tri[0][0]), f64(tri[2][1]) - f64(tri[0][1])}
			if !(a[0] * b[1] - a[1] * b[0] > 0) {
				bad_wind += 1
			}
			for v in tri {
				if !(math.abs(f64(v[2])) < 1e-5) {
					bad_plane += 1
				}
				if !(f64(v[0]) >= -1e-4 && f64(v[0]) <= 20.0 + 1e-4) ||
				   !(f64(v[1]) >= -1e-4 && f64(v[1]) <= 20.0 + 1e-4) {
					bad_box += 1
				}
			}
			cx := (f64(tri[0][0]) + f64(tri[1][0]) + f64(tri[2][0])) / 3.0
			cy := (f64(tri[0][1]) + f64(tri[1][1]) + f64(tri[2][1])) / 3.0
			for c, i in centers {
				dx := cx - c[0]
				dy := cy - c[1]
				r := math.sqrt(dx * dx + dy * dy)
				if !(r >= radii[i] - tol) {
					bad_hole += 1
				}
			}
		}
		testing.expectf(t, bad_wind == 0, "two-hole: %d triangles wound against the surface normal", bad_wind)
		testing.expectf(t, bad_plane == 0, "two-hole: %d vertices lifted off the z=0 plane", bad_plane)
		testing.expectf(t, bad_box == 0, "two-hole: %d vertices outside the [0,20]^2 domain", bad_box)
		testing.expectf(t, bad_hole == 0, "two-hole: %d triangle centroids fell inside a hole", bad_hole)

		// A 24x24 grid over a 20-unit domain leaves ~1000 triangles, far above the
		// 3 * (loop vertices) floor: a mesh that lost a hole would halve this.
		testing.expectf(t, len(tris) > 3 * (len(hole_a) + len(hole_b)), "two-hole: suspiciously few triangles (%d)", len(tris))
	}
}

// Case 2: bilinear hyperbolic paraboloid z = a*u*v trimmed to the UV disk
// u^2 + v^2 <= r^2. Vertices must lie exactly on the surface (f32 rounding),
// and the triangulated area must match polar quadrature within 1%.
ctp_saddle_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	a: f64 = 0.25
	radius: f64 = 0.8
	// Bilinear interpolation of the corner heights a*u*v reproduces a*u*v
	// exactly, so this deg-1 x deg-1 patch is the requested saddle.
	s := nurbs.Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {-1, -1, 1, 1}, knots_v = {-1, -1, 1, 1},
		ctrl = {
			{-1, -1, a},
			{-1, 1, -a},
			{1, -1, -a},
			{1, 1, a},
		},
	}
	ring: [128][2]f64
	ctp_circle(ring[:], {0, 0}, radius)
	loops := [1][][2]f64{ring[:]}

	{
		context.temp_allocator = alloc
		count := 20
		tris, stats, ok := conformal_trim_tessellate_nurbs(&s, loops[:], count, count, true, alloc)
		defer delete(tris, alloc)

		testing.expectf(t, ok, "saddle disk trim should succeed")
		if !ok {
			return
		}
		testing.expectf(t, stats.tris == len(tris), "saddle: stats.tris=%d len(tris)=%d", stats.tris, len(tris))
		testing.expectf(t, stats.clipped_cells > 0, "saddle: expected the disk boundary to clip cells")
		testing.expectf(t, stats.skipped_cells > 0, "saddle: expected the box corners outside the disk to be skipped")

		area := ctp_audit_tris(t, "saddle", tris)
		expected := ctp_disk_ref_area(a, radius, 120, 240)
		testing.expectf(
			t,
			math.abs(area - expected) < expected * 0.01,
			"saddle area %.9f vs quadrature %.9f (rel err %.4f%%, band 1%%)",
			area,
			expected,
			math.abs(area - expected) / expected * 100.0,
		)

		worst_z: f64
		worst_r: f64
		for tri in tris {
			for v in tri {
				u := f64(v[0])
				vp := f64(v[1])
				z := f64(v[2])
				residual := math.abs(z - a * u * vp)
				if residual > worst_z {
					worst_z = residual
				}
				r := math.sqrt(u * u + vp * vp)
				dev := r - radius
				if dev > worst_r {
					worst_r = dev
				}
			}
		}
		testing.expectf(t, worst_z < 1e-6, "saddle: |z - a*u*v| reached %.3e (band 1e-6)", worst_z)
		testing.expectf(t, worst_r < 1e-5, "saddle: vertex strayed %.3e outside the UV disk", worst_r)
	}
}

// Case 3: degenerate and out-of-domain inputs are rejected (or at worst clamped
// into the domain) without a crash, an allocation, or a leak; a valid trim still
// works after every failure.
ctp_guard_case :: proc(t: ^testing.T, alloc: mem.Allocator) {
	s := nurbs.Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 1, 1}, knots_v = {0, 0, 1, 1},
		ctrl = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {1, 1, 0}},
	}
	good := [1][][2]f64{{{0, 0}, {1, 0}, {1, 1}, {0, 1}}}
	// No outer loop at all: the region is empty.
	empty_ring: [0][2]f64
	no_vertex := [1][][2]f64{empty_ring[:]}
	// Fewer than three vertices cannot bound a region.
	two_verts := [1][][2]f64{{{0, 0}, {1, 1}}}
	// Zero doubled area: all three vertices are collinear.
	collinear := [1][][2]f64{{{0, 0}, {0.5, 0}, {1, 0}}}
	// A single repeated point: no span on either axis.
	pinched := [1][][2]f64{{{0.5, 0.5}, {0.5, 0.5}, {0.5, 0.5}}}
	// Non-finite loop parameters must never reach the surface evaluator.
	nan_loop := [1][][2]f64{{{0, 0}, {math.nan_f64(), 0}, {0, 1}}}
	inf_loop := [1][][2]f64{{{0, 0}, {math.inf_f64(+1), 0}, {0, 1}}}
	// Far outside the knot domain: every sample clamps onto the same corner, so
	// the mesh collapses to zero area and the call must fail instead of shipping
	// a degenerate face.
	far_loop := [1][][2]f64{{{1e9, 1e9}, {1e9 + 1.0, 1e9}, {1e9, 1e9 + 1.0}}}
	// Clamped (only slightly out of domain) input must stay finite if accepted.
	clamp_loop := [1][][2]f64{{{-0.5, -0.5}, {1.5, -0.5}, {1.5, 1.5}, {-0.5, 1.5}}}
	// Structurally invalid surface: ctrl count does not match nu * nv.
	bad_surf := s
	bad_surf.ctrl = s.ctrl[:2]

	context.temp_allocator = alloc

	_, _, nil_ok := conformal_trim_tessellate_nurbs(nil, good[:], 4, 4, true, alloc)
	testing.expect(t, !nil_ok, "nil surface must be rejected")

	_, _, no_loop_ok := conformal_trim_tessellate_nurbs(&s, nil, 4, 4, true, alloc)
	testing.expect(t, !no_loop_ok, "nil loop list must be rejected")

	_, _, empty_ok := conformal_trim_tessellate_nurbs(&s, no_vertex[:], 4, 4, true, alloc)
	testing.expect(t, !empty_ok, "loop with no vertices must be rejected")

	_, _, short_ok := conformal_trim_tessellate_nurbs(&s, two_verts[:], 4, 4, true, alloc)
	testing.expect(t, !short_ok, "two-vertex loop must be rejected")

	_, _, collinear_ok := conformal_trim_tessellate_nurbs(&s, collinear[:], 4, 4, true, alloc)
	testing.expect(t, !collinear_ok, "collinear loop must be rejected")

	_, _, pinched_ok := conformal_trim_tessellate_nurbs(&s, pinched[:], 4, 4, true, alloc)
	testing.expect(t, !pinched_ok, "zero-span loop must be rejected")

	_, _, nan_ok := conformal_trim_tessellate_nurbs(&s, nan_loop[:], 4, 4, true, alloc)
	testing.expect(t, !nan_ok, "NaN loop parameter must be rejected")

	_, _, inf_ok := conformal_trim_tessellate_nurbs(&s, inf_loop[:], 4, 4, true, alloc)
	testing.expect(t, !inf_ok, "infinite loop parameter must be rejected")

	_, _, far_ok := conformal_trim_tessellate_nurbs(&s, far_loop[:], 4, 4, true, alloc)
	testing.expect(t, !far_ok, "loop far outside the knot domain must be rejected")

	_, _, bad_surf_ok := conformal_trim_tessellate_nurbs(&bad_surf, good[:], 4, 4, true, alloc)
	testing.expect(t, !bad_surf_ok, "surface with mismatched ctrl count must be rejected")

	// Grid guards: nu above the span cap, and nu * nv above the cell cap.
	_, _, span_ok := conformal_trim_tessellate_nurbs(&s, good[:], CONFORMAL_TRIM_SPAN + 1, 1, true, alloc)
	testing.expect(t, !span_ok, "nu above CONFORMAL_TRIM_SPAN must be rejected")

	_, _, zero_u_ok := conformal_trim_tessellate_nurbs(&s, good[:], 0, 4, true, alloc)
	testing.expect(t, !zero_u_ok, "nu == 0 must be rejected")

	_, _, cells_ok := conformal_trim_tessellate_nurbs(&s, good[:], 2048, 2048, true, alloc)
	testing.expect(t, !cells_ok, "nu * nv above CONFORMAL_TRIM_MAX_CELLS must be rejected")

	// Out-of-domain but finite parameters: either rejected or clamped into the
	// domain, never NaN/Inf and never a hole in the allocator.
	clamp_tris, clamp_stats, clamp_ok := conformal_trim_tessellate_nurbs(&s, clamp_loop[:], 8, 8, true, alloc)
	if clamp_ok {
		clamp_area := ctp_audit_tris(t, "clamped", clamp_tris)
		testing.expectf(t, clamp_area > 0, "clamped: empty mesh accepted with a positive triangle count")
		testing.expectf(
			t,
			clamp_stats.full_cells + clamp_stats.clipped_cells + clamp_stats.skipped_cells == 64,
			"clamped: cell accounting %d + %d + %d != 64",
			clamp_stats.full_cells,
			clamp_stats.clipped_cells,
			clamp_stats.skipped_cells,
		)
		bad_domain := 0
		for tri in clamp_tris {
			for v in tri {
				if !(f64(v[0]) >= -1e-4 && f64(v[0]) <= 1.0 + 1e-4) ||
				   !(f64(v[1]) >= -1e-4 && f64(v[1]) <= 1.0 + 1e-4) {
					bad_domain += 1
				}
			}
		}
		testing.expectf(t, bad_domain == 0, "clamped: %d vertices escaped the surface domain", bad_domain)
	}
	delete(clamp_tris, alloc)

	// The happy path must still work after every rejection above.
	tris, stats, ok := conformal_trim_tessellate_nurbs(&s, good[:], 6, 6, true, alloc)
	if ok {
		testing.expectf(t, stats.tris == len(tris), "valid: stats.tris=%d len(tris)=%d", stats.tris, len(tris))
		area := ctp_audit_tris(t, "valid", tris)
		testing.expectf(t, math.abs(area - 1.0) < 1e-3, "valid: unit-square area %.9f deviates from 1", area)
	}
	testing.expect(t, ok, "valid unit-square trim must still succeed after the guard cases")
	delete(tris, alloc)
}

@(test)
test_curve_trim_multi_hole_flat_area_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	ctp_multi_hole_case(t, alloc)

	// The helper owns every defer, so a non-empty map here is a real leak.
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"two-hole parity leaked %d allocations",
		len(tracker.allocation_map),
	)
	testing.expectf(t, len(tracker.bad_free_array) == 0, "two-hole parity made %d mismatched frees", len(tracker.bad_free_array))
}

@(test)
test_curve_trim_curved_saddle_area_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	ctp_saddle_case(t, alloc)

	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"saddle parity leaked %d allocations",
		len(tracker.allocation_map),
	)
	testing.expectf(t, len(tracker.bad_free_array) == 0, "saddle parity made %d mismatched frees", len(tracker.bad_free_array))
}

@(test)
test_curve_trim_degenerate_and_empty_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	ctp_guard_case(t, alloc)

	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"degenerate-input guards leaked %d allocations",
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"degenerate-input guards made %d mismatched frees",
		len(tracker.bad_free_array),
	)
}
