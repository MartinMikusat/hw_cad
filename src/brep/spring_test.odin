package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Verify helical compression-spring closure, exact-volume agreement,
//       axial span, provenance and ownership.
// Wiring: Exercises spring.odin against real ir.Document + mesh.Tri_Mesh plumbing.

spring_check_allocations :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

@(test)
test_spring_exact_volume_and_watertight :: proc(t: ^testing.T) {
	doc: ir.Document
	defer ir.document_destroy(&doc)
	ir.document_init(&doc, "spring")

	// Defaults from spring_spec_default must match the documented LOD budget.
	defaults := spring_spec_default(10.0, 1.5, 6.0, 4.0)
	testing.expect_value(t, defaults.segs_per_turn, SPRING_DEFAULT_SEGS_PER_TURN)
	testing.expect_value(t, defaults.wire_segs, SPRING_DEFAULT_WIRE_SEGS)
	testing.expect_value(t, defaults.segs_per_turn, 32)
	testing.expect_value(t, defaults.wire_segs, 16)

	spec := Spring_Spec {
		mean_radius_mm = 10.0,
		wire_radius_mm = 1.5,
		pitch_mm       = 6.0,
		turns          = 4.0,
		segs_per_turn  = 40,
		wire_segs      = 20,
	}
	m, fid, err := make_helical_spring_mesh(&doc, "compression spring", spec)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		testing.expectf(t, false, "unexpected spring error: %s", err.message)
		return
	}
	testing.expect(t, m.watertight, "helical spring must build a watertight tube")
	testing.expect(t, m.tri_count > 0)
	testing.expect(t, m.volume_mm3 > 0)

	wire_len, exact_volume, exact_area, ok := spring_analytic_props(spec)
	testing.expect(t, ok)
	circumference := 2 * math.PI * spec.mean_radius_mm
	expected_len := spec.turns * math.sqrt(circumference * circumference + spec.pitch_mm * spec.pitch_mm)
	testing.expectf(t, math.abs(wire_len - expected_len) <= 1e-9,
		"helix arc length %.12f != exact %.12f", wire_len, expected_len)
	r := spec.wire_radius_mm
	testing.expectf(t, math.abs(exact_volume - math.PI * r * r * expected_len) <= 1e-9,
		"Pappus volume %.12f is not pi*r^2*L", exact_volume)
	testing.expectf(t, math.abs(exact_area - (2 * math.PI * r * expected_len + 2 * math.PI * r * r)) <= 1e-9,
		"tube surface area %.12f is not 2*pi*r*L + 2*pi*r^2", exact_area)

	// The meshed tube is slightly under the analytic disk volume (inscribed wire
	// polygon plus chordal helix), but must stay inside the 2.5% parity budget.
	rel := math.abs(m.volume_mm3 - exact_volume) / exact_volume
	testing.expectf(t, rel <= 0.025,
		"meshed volume %.4f mm3 vs exact %.4f mm3 is %.2f%% off", m.volume_mm3, exact_volume, rel * 100)
	area_rel := math.abs(m.surface_area_mm2 - exact_area) / exact_area
	testing.expectf(t, area_rel <= 0.05,
		"meshed surface %.4f mm2 vs exact %.4f mm2 is %.2f%% off", m.surface_area_mm2, exact_area, area_rel * 100)

	// Axial span: turns * pitch plus the two wire radii, shortened only by the
	// wire tilt (the caps are perpendicular to the helix tangent).
	axial := spec.turns * spec.pitch_mm
	ideal_span := axial + 2 * spec.wire_radius_mm
	span := f64(m.bounds_max[2]) - f64(m.bounds_min[2])
	testing.expectf(t, span <= ideal_span + 1e-3,
		"spring span %.4f exceeds turns*pitch + 2r = %.4f", span, ideal_span)
	testing.expectf(t, math.abs(span - ideal_span) <= 0.15,
		"spring span %.4f is far from turns*pitch + 2r = %.4f", span, ideal_span)
	testing.expectf(t, f64(m.bounds_max[2]) > axial && f64(m.bounds_max[2]) <= axial + spec.wire_radius_mm,
		"spring top %.4f must clear turns*pitch = %.4f by at most one wire radius", f64(m.bounds_max[2]), axial)
	testing.expectf(t, f64(m.bounds_min[2]) <= 0 && f64(m.bounds_min[2]) >= -spec.wire_radius_mm,
		"spring bottom %.4f must sit within one wire radius below 0", f64(m.bounds_min[2]))

	// Feature + provenance land only after the mesh passes its checks.
	testing.expect_value(t, len(doc.features), 1)
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Sweep)
	testing.expect_value(t, doc.features[0].id, fid)
	testing.expect_value(t, doc.features[0].label, "compression spring")
	testing.expect_value(t, len(doc.provenance), 3 + spec.wire_segs)
	body := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
	testing.expect_value(t, doc.provenance[0].out_id, body)
	testing.expect_value(t, doc.provenance[0].role_tag, ir.ROLE_BODY)
	testing.expect_value(t, doc.provenance[1].role_tag, ir.ROLE_CAP_START)
	testing.expect_value(t, doc.provenance[2].role_tag, ir.ROLE_CAP_END)
	testing.expect_value(t, doc.provenance[3].role_tag, ir.ROLE_SIDE_WALL)
	testing.expect_value(t, doc.provenance[3].out_id, ir.derive_entity_id(fid, ir.ROLE_SIDE_WALL, 0, 0))
	for entry in doc.provenance {
		testing.expect_value(t, entry.feature_id, fid)
		testing.expect_value(t, entry.op, ir.Prov_Op.Created)
		testing.expect_value(t, entry.in_ids.count, u32(0))
	}
}

@(test)
test_spring_rejects_bad_params :: proc(t: ^testing.T) {
	doc: ir.Document
	defer ir.document_destroy(&doc)
	ir.document_init(&doc, "rejects")

	Case :: struct {
		mean_radius, wire_radius, pitch, turns: f64,
		segs_per_turn, wire_segs:               int,
	}
	cases := [?]Case{
		{1.5, 1.5, 6.0, 4.0, 40, 20}, // wire radius == mean radius: no bore
		{1.0, 1.5, 6.0, 4.0, 40, 20}, // wire radius > mean radius
		{10.0, 1.5, 3.0, 4.0, 40, 20}, // pitch == wire diameter: coils touch
		{10.0, 1.5, 2.0, 4.0, 40, 20}, // pitch < wire diameter: coils collide
		{10.0, 1.5, 6.0, 0.0, 40, 20}, // zero turns
		{10.0, 1.5, 6.0, -4.0, 40, 20}, // negative turns
		{10.0, 1.5, 6.0, 4.0, 8, 20}, // too few helix segments per turn
		{10.0, 1.5, 6.0, 4.0, 40, 4}, // too few wire segments
		{10.0, 0.0, 6.0, 4.0, 40, 20}, // zero wire radius
		{10.0, -1.5, 6.0, 4.0, 40, 20}, // negative wire radius
		{math.nan_f64(), 1.5, 6.0, 4.0, 40, 20}, // NaN mean radius
		{10.0, math.nan_f64(), 6.0, 4.0, 40, 20}, // NaN wire radius
		{10.0, 1.5, math.nan_f64(), 4.0, 40, 20}, // NaN pitch
		{10.0, 1.5, 6.0, math.nan_f64(), 40, 20}, // NaN turns
	}
	for c in cases {
		spec := Spring_Spec {
			mean_radius_mm = c.mean_radius,
			wire_radius_mm = c.wire_radius,
			pitch_mm       = c.pitch,
			turns          = c.turns,
			segs_per_turn  = c.segs_per_turn,
			wire_segs      = c.wire_segs,
		}
		m, fid, err := make_helical_spring_mesh(&doc, "bad spring", spec)
		testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
		testing.expect(t, err.message != "", "rejected spring must explain the bad field")
		testing.expect(t, fid == 0)
		testing.expect_value(t, len(m.vx), 0)
		testing.expect_value(t, len(m.idx), 0)
		_, _, _, analytic_ok := spring_analytic_props(spec)
		testing.expect(t, !analytic_ok, "analytic props must reject the same spec")
	}
	// A rejected build must not touch the document.
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.provenance), 0)
	testing.expect_value(t, len(doc.feature_deps), 0)
}

@(test)
test_spring_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer spring_check_allocations(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	defer ir.document_destroy(&doc)
	ir.document_init(&doc, "spring leaks", allocator = alloc)

	spec := Spring_Spec {
		mean_radius_mm = 6.0,
		wire_radius_mm = 0.8,
		pitch_mm       = 3.0,
		turns          = 5.0,
		segs_per_turn  = 16,
		wire_segs      = 8,
	}
	m, fid, err := make_helical_spring_mesh(&doc, "leak spring", spec, {1.0, -2.0, 0.5}, alloc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, fid != 0)
	testing.expect(t, m.watertight)
	testing.expect(t, m.volume_mm3 > 0)
	// The nonzero origin only shifts the tube, it never changes the solid.
	testing.expectf(t, f64(m.bounds_min[2]) > 0.5 - spec.wire_radius_mm - 1e-3,
		"spring bottom %.4f must stay above the origin-offset helix start", f64(m.bounds_min[2]))
	mesh.mesh_destroy(&m)
}
