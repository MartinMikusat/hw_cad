package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

@(test)
test_cyl_plane_fillet_exact_volume :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "transition rings")
	defer ir.document_destroy(&doc)
	r, radius := f64(12), f64(2)
	for profile in ([2]Blend_Profile{.Fillet_Concave, .Chamfer_45}) {
		label := "fillet" if profile == .Fillet_Concave else "chamfer"
		m, fid, err := make_cyl_plane_fillet_ring_mesh(&doc, label, r, radius, profile, {3, -4, 1}, 64, 16)
		defer mesh.mesh_destroy(&m)
		testing.expect(t, err.kind == .None && fid != 0 && m.watertight)
		// Subtract a quarter disk from the square using their centroid radii.
		square := radius*radius*(r + radius/2)
		disk := math.PI*radius*radius/4*(r + radius - 4*radius/(3*math.PI))
		exact := 2*math.PI*(square - disk)
		if profile == .Chamfer_45 {
			exact = math.PI*radius*radius*(r + radius/3)
		}
		props, ok := cyl_plane_fillet_analytic_props(r, radius, profile)
		testing.expect(t, ok && math.abs(props.volume_mm3/exact - 1) < 1e-12)
		testing.expect(t, math.abs(m.volume_mm3/exact - 1) < 0.005)
	}
	testing.expect_value(t, len(doc.provenance), 8)
}

@(test)
test_filleted_boss_exact_volume :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "boss")
	defer ir.document_destroy(&doc)
	r, h, radius := f64(10), f64(15), f64(2)
	m, fid, err := make_filleted_boss_mesh(&doc, "foot", r, h, radius, {}, 64, 16)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, err.kind == .None && fid != 0 && m.watertight)
	testing.expect_value(t, m.bounds_min[2], f32(0))
	testing.expect_value(t, m.bounds_max[2], f32(h))
	max_radius: f64
	for x, i in m.vx {
		y := f64(m.vy[i])
		max_radius = max(max_radius, math.sqrt(f64(x)*f64(x) + y*y))
	}
	testing.expect(t, math.abs(max_radius - (r + radius)) < 1e-6)
	props, ok := cyl_plane_fillet_analytic_props(r, radius, .Fillet_Concave)
	exact := math.PI*r*r*h + props.volume_mm3
	testing.expect(t, ok && math.abs(m.volume_mm3/exact - 1) < 0.005)
	testing.expect_value(t, len(doc.provenance), 5)
}

@(test)
test_fillet_rail_rejects_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	{
		doc: ir.Document
		ir.document_init(&doc, "validation", allocator = alloc)
		defer ir.document_destroy(&doc)
		zero := f64(0)
		nan := zero/zero
		for r in ([3]f64{0, -1, nan}) {
			m, fid, err := make_cyl_plane_fillet_ring_mesh(&doc, "bad ring", r, 1, .Fillet_Concave, allocator = alloc)
			testing.expect(t, err.kind == .Param_Out_Of_Range && fid == 0 && len(m.idx) == 0)
		}
		for radius in ([4]f64{0, 4, 5, nan}) {
			m, fid, err := make_filleted_boss_mesh(&doc, "bad boss", 8, 4, radius, allocator = alloc)
			testing.expect(t, err.kind == .Param_Out_Of_Range && fid == 0 && len(m.idx) == 0)
		}
		testing.expect_value(t, len(doc.features), 0)
		testing.expect_value(t, len(doc.provenance), 0)
		testing.expect_value(t, len(doc.feature_deps), 0)
		ring, _, ring_err := make_cyl_plane_fillet_ring_mesh(&doc, "ring", 8, 1, .Fillet_Concave, allocator = alloc)
		defer mesh.mesh_destroy(&ring)
		boss, _, boss_err := make_filleted_boss_mesh(&doc, "boss", 8, 4, 1, allocator = alloc)
		defer mesh.mesh_destroy(&boss)
		testing.expect(t, ring_err.kind == .None && boss_err.kind == .None)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
