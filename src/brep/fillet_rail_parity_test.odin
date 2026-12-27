package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: closed-form differential parity for the cylindrical blend rail builder.
// Every expectation below is derived independently of the builder, from Pappus-
// Guldinus (the volume of a revolved plane region is 2*pi*integral(x dA)) and
// from the exact frustum formula, so the tessellated rails are compared against
// analytic geometry instead of against the same tessellation twice.

// Exact volume of a coaxial frustum, used for the 45-degree bevel band.
frp_frustum_volume :: proc(r_bottom, r_top, h: f64) -> f64 {
	return math.PI*h*(r_bottom*r_bottom + r_bottom*r_top + r_top*r_top)/3.0
}

// Exact volume of the revolved rolling-ball band that fillet_rail_mesh builds.
// In the (radius, z) half-plane the band is the square [r_inner, r_inner + r] x
// [0, r] minus the quarter disc of radius r rolled out of the outer corner, so
// its first moment about the axis is
//   integral(x dA) = r^2*(r_inner + r/2) - (pi*r^2/4)*(r_inner + r - 4r/(3*pi)).
// The 4r/(3*pi) offset is the quarter-disc centroid measured back from the outer
// rail at radius r_inner + r.
frp_pappus_band_volume :: proc(r_inner, r_blend: f64) -> f64 {
	r := r_blend
	square := r*r*(r_inner + r/2.0)
	disc := (math.PI*r*r/4.0)*(r_inner + r - 4.0*r/(3.0*math.PI))
	return 2.0*math.PI*(square - disc)
}

// Relative-difference guard; rejects non-finite or non-positive expectations so
// a silently degenerate mesh can never pass the comparison.
frp_within :: proc(actual, expected, rel_tol: f64) -> bool {
	if !(expected > 0) || math.is_nan(actual) || math.is_inf(actual, 0) {
		return false
	}
	return math.abs(actual/expected - 1.0) <= rel_tol
}

// A 45-degree bevel on a cylinder: the base rim is pushed out to R + c at z = 0
// and the shoulder closes back onto R at z = c, so the body is a cylinder of
// height H - c stacked on a frustum that runs from R + c up to R.
@(test)
test_fillet_rail_parity_chamfer_cylinder :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "chamfer parity")
	defer ir.document_destroy(&doc)
	R, H, c := f64(10), f64(20), f64(2)
	// fillet_rail_mesh carries no defaults, so the allocator is passed last.
	m, fid, err := fillet_rail_mesh(&doc, "chamfer cylinder", R, H, c, .Chamfer_45, {}, 128, 0, context.allocator)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, err.kind == .None, "chamfer rail build failed: %v", err)
	testing.expect(t, fid != 0 && m.watertight)
	testing.expect(t, m.volume_mm3 > 0)
	exact := math.PI*R*R*(H - c) + frp_frustum_volume(R + c, R, c)
	// Closed form agrees with the rolling-ball oracle the builder itself checks.
	props, ok := cyl_plane_fillet_analytic_props(R, c, .Chamfer_45)
	testing.expect(t, ok && frp_within(props.volume_mm3, math.PI*c*c*(R + c/3.0), 1e-12))
	testing.expectf(t, frp_within(m.volume_mm3, exact, 0.01),
		"chamfer volume %.6f mm^3 vs exact %.6f mm^3", m.volume_mm3, exact)
}

// A convex rolling-ball band on the outer edge of an R = 10 cylinder cap: the
// rail turns a quarter circle of radius r = 2 from the R = 10 rim at z = 0 up
// into the R - r = 8 foot, removing the quarter disc from the outer corner.
@(test)
test_fillet_rail_parity_convex_fillet_cylinder :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "convex fillet parity")
	defer ir.document_destroy(&doc)
	R, r := f64(10), f64(2)
	m, fid, err := make_cyl_plane_fillet_ring_mesh(&doc, "convex band", R - r, r, .Fillet_Concave, {}, 128, 32)
	defer mesh.mesh_destroy(&m)
	testing.expectf(t, err.kind == .None, "convex fillet rail build failed: %v", err)
	testing.expect(t, fid != 0 && m.watertight && m.volume_mm3 > 0)
	exact := frp_pappus_band_volume(R - r, r)
	props, ok := cyl_plane_fillet_analytic_props(R - r, r, .Fillet_Concave)
	testing.expect(t, ok && frp_within(props.volume_mm3, exact, 1e-12))
	testing.expectf(t, frp_within(m.volume_mm3, exact, 0.01),
		"convex band volume %.6f mm^3 vs exact %.6f mm^3", m.volume_mm3, exact)
}

// Concave base fillet under a cylinder: the rolling-ball band fills the corner
// outside the plain cylinder, so the body is watertight, strictly heavier than
// the bare cylinder, and must not leak a single tracked allocation.
@(test)
test_fillet_rail_parity_concave_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	R, H, r := f64(10), f64(20), f64(2)
	plain := math.PI*R*R*H
	exact := plain + frp_pappus_band_volume(R, r)
	{
		doc: ir.Document
		ir.document_init(&doc, "concave parity", allocator = alloc)
		defer ir.document_destroy(&doc)
		m, fid, err := make_filleted_boss_mesh(&doc, "concave boss", R, H, r, {}, 128, 32, alloc)
		defer mesh.mesh_destroy(&m)
		testing.expectf(t, err.kind == .None, "concave fillet rail build failed: %v", err)
		testing.expect(t, fid != 0 && m.watertight)
		testing.expectf(t, m.volume_mm3 > plain,
			"concave fillet volume %.6f mm^3 must exceed the bare cylinder %.6f mm^3", m.volume_mm3, plain)
		props, ok := cyl_plane_fillet_analytic_props(R, r, .Fillet_Concave)
		testing.expect(t, ok && frp_within(props.volume_mm3, frp_pappus_band_volume(R, r), 1e-12))
		testing.expectf(t, frp_within(m.volume_mm3, exact, 0.01),
			"concave boss volume %.6f mm^3 vs exact %.6f mm^3", m.volume_mm3, exact)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
