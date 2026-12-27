package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Exercise recognize_mesh_features on real parametric CAD parts produced
//       by the native brep generators — a NEMA 17 stepper face plate, a flanged
//       GT2 pulley with a center bore, and a rounded electronics enclosure with
//       PCB standoffs — with zero external file I/O.
// Wiring: Builds every fixture through pattern_holes.odin, pulley.odin and
//         enclosure.odin, then feeds the resulting mesh.Tri_Mesh to
//         feature_rec.odin and destroys both the features and the mesh.

frr_count_kinds :: proc(fr: ^Feature_Recognition, planes, holes, bosses: ^int) {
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
test_feat_rec_nema17_plate :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	// Real NEMA 17 face plate: 42.3 x 42.3 x 5 mm with four M3 clearance holes
	// on the 31 mm bolt square and the 22.2 mm pilot bore.
	frr_m, frr_msg, frr_ok := make_bolt_circle_plate_mesh(pattern_holes_nema17_spec())
	testing.expectf(t, frr_ok, "the NEMA 17 plate must build, got %q", frr_msg)
	if !frr_ok {
		return
	}
	defer mesh.mesh_destroy(&frr_m)

	frr_fr := recognize_mesh_features(&frr_m)
	defer feature_recognition_destroy(&frr_fr)

	frr_planes, frr_holes, frr_bosses := 0, 0, 0
	frr_count_kinds(&frr_fr, &frr_planes, &frr_holes, &frr_bosses)
	testing.expectf(
		t,
		frr_holes >= 5,
		"NEMA 17 plate must yield at least 5 cylinder holes (centre pilot + 4x M3), got %d (planes %d, bosses %d)",
		frr_holes,
		frr_planes,
		frr_bosses,
	)
	testing.expectf(
		t,
		frr_planes >= 2,
		"NEMA 17 plate must yield at least 2 plane features (top and bottom caps), got %d",
		frr_planes,
	)
}

@(test)
test_feat_rec_gt2_pulley :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	frr_bore_r := 2.5
	frr_spec := GT2_Pulley_Spec{
		teeth          = 20,
		pitch_mm       = 2.0,
		belt_width_mm  = 6.0,
		bore_r_mm      = frr_bore_r,
		flange_t_mm    = 1.2,
		flange_add_mm  = 1.5,
		tooth_depth_mm = 0.75,
		pts_per_tooth  = 8,
	}
	frr_m, frr_msg, frr_ok := make_gt2_pulley_mesh(frr_spec)
	testing.expectf(t, frr_ok, "the flanged GT2 pulley must build, got %q", frr_msg)
	if !frr_ok {
		return
	}
	defer mesh.mesh_destroy(&frr_m)

	frr_fr := recognize_mesh_features(&frr_m)
	defer feature_recognition_destroy(&frr_fr)

	frr_holes := 0
	frr_bore_found := false
	for f in frr_fr.features {
		if f.kind != .Cylinder_Hole {
			continue
		}
		frr_holes += 1
		if math.abs(f.radius - frr_bore_r) <= frr_bore_r * 0.05 {
			frr_bore_found = true
		}
	}
	testing.expectf(
		t,
		frr_holes >= 1,
		"flanged GT2 pulley must yield at least 1 cylinder hole (central bore), got %d",
		frr_holes,
	)
	testing.expectf(
		t,
		frr_bore_found,
		"pulley central bore r=%.3f mm must be recognized within 5%% as a cylinder hole",
		frr_bore_r,
	)
}

@(test)
test_feat_rec_enclosure_and_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	frr_tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&frr_tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&frr_tracker)
	frr_alloc := mem.tracking_allocator(&frr_tracker)

	frr_spec := Enclosure_Spec{
		outer_w_mm         = 50,
		outer_d_mm         = 40,
		outer_h_mm         = 18,
		wall_mm            = 2,
		floor_mm           = 2,
		corner_r_mm        = 3,
		standoff_r_mm      = 3,
		standoff_h_mm      = 6,
		standoff_bore_r_mm = 1.2,
		standoff_inset_mm  = 5,
		segs               = 24,
	}
	frr_m, frr_msg, frr_ok := make_enclosure_base_mesh(frr_spec, frr_alloc)
	testing.expectf(t, frr_ok, "the rounded enclosure with PCB standoffs must build, got %q", frr_msg)
	if !frr_ok {
		testing.expect_value(t, len(frr_tracker.allocation_map), 0)
		testing.expect_value(t, len(frr_tracker.bad_free_array), 0)
		return
	}

	frr_fr := recognize_mesh_features(&frr_m, allocator = frr_alloc)
	testing.expectf(t, len(frr_fr.features) > 0, "enclosure must produce at least one feature")
	feature_recognition_destroy(&frr_fr)
	testing.expect_value(t, len(frr_fr.features), 0)
	testing.expect_value(t, len(frr_fr.tri_to_id), 0)
	mesh.mesh_destroy(&frr_m)

	testing.expect_value(t, len(frr_tracker.allocation_map), 0)
	testing.expect_value(t, len(frr_tracker.bad_free_array), 0)
}
