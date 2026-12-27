package brep

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

@(test)
test_extrude_centered_hole :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "extrusion")
	defer ir.document_destroy(&doc)

	// Both loops deliberately use the same winding.
	loops := [][][2]f64{
		{{0, 0}, {40, 0}, {40, 20}, {0, 20}},
		{{10, 5}, {30, 5}, {30, 15}, {10, 15}},
	}
	m, fid, err := extrude_profile_mesh(&doc, "frame", loops, 12, -3)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	testing.expect(t, math.abs(m.volume_mm3 - 7200.0) < 1e-2)
	testing.expect_value(t, m.bounds_min[2], f32(-3))
	testing.expect_value(t, m.bounds_max[2], f32(9))
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Extrude)
	testing.expect_value(t, len(doc.provenance), 11)
	for entry, i in doc.provenance {
		testing.expect_value(t, entry.feature_id, fid)
		role := ir.ROLE_SIDE_WALL
		if i < 3 {
			roles := [3]u16{ir.ROLE_BODY, ir.ROLE_CAP_START, ir.ROLE_CAP_END}
			role = roles[i]
		}
		testing.expect_value(t, entry.role_tag, role)
		occ := u32(i - 3) if i >= 3 else 0
		testing.expect_value(t, entry.out_id, ir.derive_entity_id(fid, role, 0, occ))
	}
}

@(test)
test_revolve_hollow_tube :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "tube")
	defer ir.document_destroy(&doc)
	profile := [][2]f64{{5, 0}, {15, 0}, {15, 10}, {5, 10}}
	m, fid, err := revolve_profile_mesh(&doc, "tube", profile)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	expected := math.PI * (15.0 * 15.0 - 5.0 * 5.0) * 10.0
	testing.expect(t, m.watertight)
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.005)
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Revolve)
	testing.expect_value(t, doc.features[0].id, fid)
	testing.expect_value(t, len(doc.provenance), 5)
}

@(test)
test_revolve_cone_poles :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "cone")
	defer ir.document_destroy(&doc)
	profile := [][2]f64{{0, 0}, {10, 0}, {0, 15}}
	m, _, err := revolve_profile_mesh(&doc, "cone", profile)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	expected := math.PI * 10.0 * 10.0 * 15.0 / 3.0
	testing.expect(t, m.watertight)
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.005)
	poles := 0
	for x, i in m.vx {
		if x == 0 && m.vy[i] == 0 {
			poles += 1
		}
	}
	testing.expect_value(t, poles, 2)
	for area in m.tri_area {
		testing.expect(t, area > 0)
	}
	testing.expect_value(t, len(doc.provenance), 3)
}

@(test)
test_revolve_clockwise_quarter_cylinder :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "sector")
	defer ir.document_destroy(&doc)
	profile := [][2]f64{{0, 0}, {0, 8}, {10, 8}, {10, 0}, {0, 0}}
	m, _, err := revolve_profile_mesh(&doc, "sector", profile, 90)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	expected := math.PI * 100.0 * 8.0 / 4.0
	testing.expect(t, m.watertight)
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.005)
	testing.expect_value(t, len(doc.provenance), 6)
	testing.expect_value(t, doc.provenance[1].role_tag, ir.ROLE_CAP_START)
	testing.expect_value(t, doc.provenance[2].role_tag, ir.ROLE_CAP_END)
}

@(test)
test_extrude_rejects_non_finite :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "non_finite")
	defer ir.document_destroy(&doc)

	zero := f64(0)
	pos_inf := 1.0 / zero
	loops := [][][2]f64{{{0, 0}, {10, 0}, {10, 10}, {0, 10}}}
	_, _, inf_height := extrude_profile_mesh(&doc, "inf_height", loops, pos_inf)
	testing.expect_value(t, inf_height.kind, ir.Error_Kind.Param_Out_Of_Range)
	_, _, nan_z0 := extrude_profile_mesh(&doc, "nan_z0", loops, 10, math.nan_f64())
	testing.expect_value(t, nan_z0.kind, ir.Error_Kind.Param_Out_Of_Range)
	dirty := [][][2]f64{{{0, 0}, {10, math.nan_f64()}, {10, 10}, {0, 10}}}
	_, _, bad_loop := extrude_profile_mesh(&doc, "bad_loop", dirty, 10)
	testing.expect_value(t, bad_loop.kind, ir.Error_Kind.Param_Out_Of_Range)
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.provenance), 0)
}

@(test)
test_revolve_pappus_offaxis_volume :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "ring")
	defer ir.document_destroy(&doc)

	// Square section swept a full turn: Pappus gives 2*pi*A*r_c with A = 200 mm^2
	// and r_c = 25 mm, i.e. the volume of the analytic solid of revolution.
	profile := [][2]f64{{20, 0}, {30, 0}, {30, 20}, {20, 20}}
	m, _, err := revolve_profile_mesh(&doc, "ring", profile)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	expected := 2.0 * math.PI * 200.0 * 25.0
	testing.expect(t, m.watertight)
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.005)
}

@(test)
test_revolve_axis_snap_tiny_radius :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "snap")
	defer ir.document_destroy(&doc)

	// Radii below the linear tolerance must snap onto the axis so the sweep
	// keeps real poles instead of slivers around the rotation axis.
	profile := [][2]f64{{1e-7, 0}, {10, 0}, {1e-7, 10}}
	m, _, err := revolve_profile_mesh(&doc, "snap", profile)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	expected := math.PI * 100.0 * 10.0 / 3.0
	testing.expect(t, m.watertight)
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.005)
}

@(test)
test_profile_errors_leave_document_unchanged :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "invalid")
	defer ir.document_destroy(&doc)
	profile := [][2]f64{{-1, 0}, {2, 0}, {0, 1}}
	_, _, radius_err := revolve_profile_mesh(&doc, "negative_radius", profile)
	testing.expect_value(t, radius_err.kind, ir.Error_Kind.Param_Out_Of_Range)
	_, _, height_err := extrude_profile_mesh(&doc, "flat", [][][2]f64{profile}, 0)
	testing.expect_value(t, height_err.kind, ir.Error_Kind.Param_Out_Of_Range)
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.provenance), 0)
}
