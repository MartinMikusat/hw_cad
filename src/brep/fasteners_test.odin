package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Verify the ISO 4017 / ISO 4032 / ISO 7089 fastener library: table
//       integrity, case-insensitive lookup, exact analytic volumes, watertight
//       closure, axial span, provenance, rejection and allocator ownership.
// Wiring: Exercises fasteners.odin against real ir.Document + mesh.Tri_Mesh plumbing.

fasteners_check_allocations :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

fasteners_expect_rejected_nut :: proc(t: ^testing.T, doc: ^ir.Document, spec: ISO_Hex_Spec, bore_segs: int) {
	m, fid, err := make_hex_nut_mesh(doc, "reject nut", spec, {}, bore_segs)
	testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
	testing.expect(t, err.message != "", "a rejected hex nut must name the bad field and the fix")
	testing.expect(t, fid == 0, "a rejected hex nut must not publish a feature")
	testing.expect_value(t, len(m.vx), 0)
	testing.expect_value(t, len(m.idx), 0)
	mesh.mesh_destroy(&m)
}

fasteners_expect_rejected_washer :: proc(t: ^testing.T, doc: ^ir.Document, spec: ISO_Hex_Spec, segs: int) {
	m, fid, err := make_washer_mesh(doc, "reject washer", spec, {}, segs)
	testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
	testing.expect(t, err.message != "", "a rejected washer must name the bad field and the fix")
	testing.expect(t, fid == 0, "a rejected washer must not publish a feature")
	testing.expect_value(t, len(m.vx), 0)
	testing.expect_value(t, len(m.idx), 0)
	mesh.mesh_destroy(&m)
}

fasteners_expect_rejected_head :: proc(t: ^testing.T, doc: ^ir.Document, across_flats_mm, height_mm: f64) {
	m, fid, err := make_hex_head_prism_mesh(doc, "reject head", across_flats_mm, height_mm)
	testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
	testing.expect(t, err.message != "", "a rejected hex head must name the bad field and the fix")
	testing.expect(t, fid == 0, "a rejected hex head must not publish a feature")
	testing.expect_value(t, len(m.vx), 0)
	testing.expect_value(t, len(m.idx), 0)
	mesh.mesh_destroy(&m)
}

@(test)
test_fasteners_iso_table_and_lookup :: proc(t: ^testing.T) {
	names := [8]string{"M3", "M4", "M5", "M6", "M8", "M10", "M12", "M16"}
	folded_names := [8]string{"m3", "m4", "m5", "m6", "m8", "m10", "m12", "m16"}
	// major_d, pitch, across_flats, head_h, nut_h, washer_od, washer_id, washer_t
	expected := [8][8]f64 {
		{3.0, 0.5, 5.5, 2.0, 2.4, 7.0, 3.2, 0.5},
		{4.0, 0.7, 7.0, 2.8, 3.2, 9.0, 4.3, 0.8},
		{5.0, 0.8, 8.0, 3.5, 4.7, 10.0, 5.3, 1.0},
		{6.0, 1.0, 10.0, 4.0, 5.2, 12.0, 6.4, 1.6},
		{8.0, 1.25, 13.0, 5.3, 6.8, 16.0, 8.4, 1.6},
		{10.0, 1.5, 16.0, 6.4, 8.4, 20.0, 10.5, 2.0},
		{12.0, 1.75, 18.0, 7.5, 10.8, 24.0, 13.0, 2.5},
		{16.0, 2.0, 24.0, 10.0, 14.8, 30.0, 17.0, 3.0},
	}
	for spec, i in ISO_METRIC_FASTENERS {
		testing.expect_value(t, spec.name, names[i])
		testing.expect_value(t, spec.major_d_mm, expected[i][0])
		testing.expect_value(t, spec.pitch_mm, expected[i][1])
		testing.expect_value(t, spec.across_flats_mm, expected[i][2])
		testing.expect_value(t, spec.head_h_mm, expected[i][3])
		testing.expect_value(t, spec.nut_h_mm, expected[i][4])
		testing.expect_value(t, spec.washer_od_mm, expected[i][5])
		testing.expect_value(t, spec.washer_id_mm, expected[i][6])
		testing.expect_value(t, spec.washer_t_mm, expected[i][7])

		// The fastener table must track the ISO 261 coarse thread table exactly.
		testing.expect_value(t, ISO_COARSE_THREADS[i].name, spec.name)
		testing.expect_value(t, ISO_COARSE_THREADS[i].major_mm, spec.major_d_mm)
		testing.expect_value(t, ISO_COARSE_THREADS[i].pitch_mm, spec.pitch_mm)

		// Real hardware constraints: the bore keeps a hex wall, the washer a ring.
		bore := fastener_nut_bore_radius(spec)
		testing.expectf(t, bore > 0 && bore < spec.across_flats_mm * 0.45,
			"%s tap bore %.4f mm must stay inside 0.45 * s", spec.name, bore)
		testing.expectf(t, spec.washer_id_mm > spec.major_d_mm && spec.washer_id_mm < spec.washer_od_mm,
			"%s washer id %.3f mm must clear the %s thread and stay inside od %.3f mm",
			spec.name, spec.washer_id_mm, spec.name, spec.washer_od_mm)
		testing.expect(t, spec.head_h_mm > 0 && spec.nut_h_mm > spec.head_h_mm)

		// Every table entry resolves through the case-insensitive lookup.
		found, ok := find_iso_fastener(spec.name)
		testing.expectf(t, ok, "%s must be found by its canonical name", spec.name)
		testing.expect_value(t, found, spec)
		folded, folded_ok := find_iso_fastener(folded_names[i])
		testing.expectf(t, folded_ok, "%s must be found case-insensitively", spec.name)
		testing.expect_value(t, folded, spec)
	}

	// "M8" == "m8" and lands on the fifth ISO 4017 / 4032 / 7089 row.
	m8, m8_ok := find_iso_fastener("m8")
	testing.expect(t, m8_ok)
	testing.expect_value(t, m8.major_d_mm, 8.0)
	testing.expect_value(t, m8.across_flats_mm, 13.0)
	testing.expect_value(t, m8.nut_h_mm, 6.8)

	_, unknown_ok := find_iso_fastener("M7")
	testing.expect(t, !unknown_ok, "M7 is not an ISO 4017 coarse size in this table")
	_, empty_ok := find_iso_fastener("")
	testing.expect(t, !empty_ok, "an empty name must not resolve to a fastener")
	_, junk_ok := find_iso_fastener("M8x20")
	testing.expect(t, !junk_ok, "a bolt designation must not resolve to a bare size")
}

@(test)
test_fasteners_hex_nut_exact_volume :: proc(t: ^testing.T) {
	doc: ir.Document
	defer ir.document_destroy(&doc)
	ir.document_init(&doc, "fastener nut")

	spec, ok := find_iso_fastener("M8")
	testing.expect(t, ok)
	m, fid, err := make_hex_nut_mesh(&doc, "M8 hex nut", spec)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		testing.expectf(t, false, "unexpected hex nut error: %s", err.message)
		return
	}
	testing.expect(t, m.watertight, "hex nut must build a watertight solid")
	testing.expect(t, m.tri_count > 0)
	testing.expect(t, m.volume_mm3 > 0)

	// Exact 6H tap bore and closed-form nut volume.
	bore := fastener_bore_radius(spec.major_d_mm, spec.pitch_mm)
	testing.expectf(t, math.abs(bore - 3.6875) <= 1e-12, "M8 tap bore radius %.12f != 3.6875 mm", bore)
	hex_area := 0.5 * math.sqrt(3.0) * spec.across_flats_mm * spec.across_flats_mm
	exact := (hex_area - math.PI * bore * bore) * spec.nut_h_mm
	testing.expectf(t, math.abs(fastener_hex_nut_volume(spec) - exact) <= 1e-9,
		"nut analytic volume helper %.12f != closed form %.12f", fastener_hex_nut_volume(spec), exact)
	rel := math.abs(m.volume_mm3 - exact) / exact
	testing.expectf(t, rel <= 0.01,
		"hex nut volume %.4f mm3 vs exact %.4f mm3 is %.3f%% off", m.volume_mm3, exact, rel * 100)

	// Axial span is exactly [0, nut_h_mm] on the default origin.
	testing.expectf(t, math.abs(f64(m.bounds_min[2]) - 0) <= 1e-6,
		"hex nut bottom %.6f must sit on z = 0", f64(m.bounds_min[2]))
	testing.expectf(t, math.abs(f64(m.bounds_max[2]) - spec.nut_h_mm) <= 1e-4,
		"hex nut top %.6f must reach nut_h_mm %.4f", f64(m.bounds_max[2]), spec.nut_h_mm)

	// Feature + provenance land only after the mesh passes its checks.
	testing.expect_value(t, len(doc.features), 1)
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Extrude)
	testing.expect_value(t, doc.features[0].id, fid)
	testing.expect_value(t, doc.features[0].label, "M8 hex nut")
	testing.expect(t, len(doc.provenance) >= 4, "hex nut must record body, caps and side walls")
	body := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
	testing.expect_value(t, doc.provenance[0].out_id, body)
	testing.expect_value(t, doc.provenance[0].role_tag, ir.ROLE_BODY)
	testing.expect_value(t, doc.provenance[0].kind, ir.Entity_Kind.Body)
	testing.expect_value(t, doc.provenance[1].role_tag, ir.ROLE_CAP_START)
	testing.expect_value(t, doc.provenance[2].role_tag, ir.ROLE_CAP_END)
	for entry in doc.provenance {
		testing.expect_value(t, entry.feature_id, fid)
		testing.expect_value(t, entry.op, ir.Prov_Op.Created)
		testing.expect_value(t, entry.in_ids.count, u32(0))
	}
}

@(test)
test_fasteners_washer_exact_volume :: proc(t: ^testing.T) {
	doc: ir.Document
	defer ir.document_destroy(&doc)
	ir.document_init(&doc, "fastener washer")

	spec, ok := find_iso_fastener("M10")
	testing.expect(t, ok)
	m, fid, err := make_washer_mesh(&doc, "M10 washer", spec)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		testing.expectf(t, false, "unexpected washer error: %s", err.message)
		return
	}
	testing.expect(t, m.watertight, "washer must build a watertight annulus")
	testing.expect(t, m.tri_count > 0)

	outer := spec.washer_od_mm * 0.5
	inner := spec.washer_id_mm * 0.5
	testing.expectf(t, math.abs(inner - 5.25) <= 1e-12, "M10 washer inner radius %.12f != 5.25 mm", inner)
	exact := math.PI * (outer * outer - inner * inner) * spec.washer_t_mm
	testing.expectf(t, math.abs(fastener_washer_volume(spec) - exact) <= 1e-9,
		"washer analytic volume helper %.12f != closed form %.12f", fastener_washer_volume(spec), exact)
	rel := math.abs(m.volume_mm3 - exact) / exact
	testing.expectf(t, rel <= 0.01,
		"washer volume %.4f mm3 vs exact %.4f mm3 is %.3f%% off", m.volume_mm3, exact, rel * 100)

	testing.expectf(t, math.abs(f64(m.bounds_min[2]) - 0) <= 1e-6,
		"washer bottom %.6f must sit on z = 0", f64(m.bounds_min[2]))
	testing.expectf(t, math.abs(f64(m.bounds_max[2]) - spec.washer_t_mm) <= 1e-6,
		"washer top %.6f must reach thickness %.4f", f64(m.bounds_max[2]), spec.washer_t_mm)
	// Radial span is the exact od / 2 on both sides of the hole.
	testing.expectf(t, math.abs(f64(m.bounds_max[0]) - outer) <= 1e-4,
		"washer outer radius %.6f must reach od / 2 = %.4f", f64(m.bounds_max[0]), outer)

	testing.expect_value(t, len(doc.features), 1)
	testing.expect_value(t, doc.features[0].id, fid)
	testing.expect_value(t, doc.features[0].label, "M10 washer")
	testing.expect(t, len(doc.provenance) >= 4, "washer must record body, caps and the two walls")
	testing.expect_value(t, doc.provenance[0].out_id, ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0))
	testing.expect_value(t, doc.provenance[0].role_tag, ir.ROLE_BODY)
}

@(test)
test_fasteners_hex_head_exact_volume :: proc(t: ^testing.T) {
	doc: ir.Document
	defer ir.document_destroy(&doc)
	ir.document_init(&doc, "fastener head")

	spec, ok := find_iso_fastener("M6")
	testing.expect(t, ok)
	m, fid, err := make_hex_head_prism_mesh(&doc, "M6 hex head", spec.across_flats_mm, spec.head_h_mm)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		testing.expectf(t, false, "unexpected hex head error: %s", err.message)
		return
	}
	testing.expect(t, m.watertight, "hex head prism must build a watertight solid")

	exact := (math.sqrt(3.0) * 0.5) * spec.across_flats_mm * spec.across_flats_mm * spec.head_h_mm
	testing.expectf(t, math.abs(fastener_hex_prism_volume(spec.across_flats_mm, spec.head_h_mm) - exact) <= 1e-9,
		"hex prism analytic volume helper disagrees with (sqrt(3)/2) * s^2 * h")
	rel := math.abs(m.volume_mm3 - exact) / exact
	testing.expectf(t, rel <= 0.001,
		"hex head volume %.6f mm3 vs exact %.6f mm3 is %.4f%% off", m.volume_mm3, exact, rel * 100)

	// Across-flats distance is exactly s in the two opposed flat directions.
	circumradius := fastener_hex_circumradius(spec.across_flats_mm)
	testing.expectf(t, math.abs(f64(m.bounds_max[0]) - circumradius) <= 1e-4,
		"hex head corner %.6f must reach the circumradius %.6f", f64(m.bounds_max[0]), circumradius)
	testing.expectf(t, math.abs(f64(m.bounds_max[2]) - spec.head_h_mm) <= 1e-4,
		"hex head top %.6f must reach head_h_mm %.4f", f64(m.bounds_max[2]), spec.head_h_mm)

	testing.expect_value(t, len(doc.features), 1)
	testing.expect_value(t, doc.features[0].id, fid)
	testing.expect(t, len(doc.provenance) >= 3, "hex head must record body, caps and side walls")
}

@(test)
test_fasteners_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer fasteners_check_allocations(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	defer ir.document_destroy(&doc)
	ir.document_init(&doc, "fastener rejects", allocator = alloc)

	m8, ok := find_iso_fastener("M8")
	testing.expect(t, ok)

	// A nil document is rejected before anything else.
	m, nil_fid, nil_err := make_hex_nut_mesh(nil, "no document", m8)
	testing.expect_value(t, nil_err.kind, ir.Error_Kind.Param_Out_Of_Range)
	testing.expect(t, nil_err.message != "")
	testing.expect_value(t, nil_fid, ir.Feature_Id(0))
	testing.expect_value(t, len(m.vx), 0)
	mesh.mesh_destroy(&m)

	// Hex nut: every bad field is rejected without touching the document.
	bad := m8
	bad.across_flats_mm = 0
	fasteners_expect_rejected_nut(t, &doc, bad, 32)

	bad = m8
	bad.nut_h_mm = -6.8
	fasteners_expect_rejected_nut(t, &doc, bad, 32)

	bad = m8
	bad.major_d_mm = math.nan_f64()
	fasteners_expect_rejected_nut(t, &doc, bad, 32)

	bad = m8
	bad.pitch_mm = 9.0 // coarser than the major diameter: no remaining wall
	fasteners_expect_rejected_nut(t, &doc, bad, 32)

	fasteners_expect_rejected_nut(t, &doc, m8, 4) // too few bore segments

	// Washer: the annulus must exist and stay resolved.
	bad = m8
	bad.washer_id_mm = bad.washer_od_mm
	fasteners_expect_rejected_washer(t, &doc, bad, 48)

	bad = m8
	bad.washer_t_mm = 0
	fasteners_expect_rejected_washer(t, &doc, bad, 48)

	bad = m8
	bad.washer_od_mm = math.inf_f64(+1)
	fasteners_expect_rejected_washer(t, &doc, bad, 48)

	fasteners_expect_rejected_washer(t, &doc, m8, 4)

	// Hex head prism: simple dimension guards.
	fasteners_expect_rejected_head(t, &doc, -13.0, 5.3)
	fasteners_expect_rejected_head(t, &doc, 13.0, 0.0)
	fasteners_expect_rejected_head(t, &doc, math.nan_f64(), 5.3)

	// Nothing was published and nothing leaked on the reject paths.
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.provenance), 0)
	testing.expect_value(t, len(doc.prov_in_ids), 0)
	testing.expect_value(t, len(doc.feature_deps), 0)

	// Successful builds own exactly the memory they hand back.
	nut, nut_fid, nut_err := make_hex_nut_mesh(&doc, "leak nut", m8, {0, 0, 0}, 24, alloc)
	testing.expect_value(t, nut_err.kind, ir.Error_Kind.None)
	testing.expect(t, nut_fid != 0)
	testing.expect(t, nut.watertight && nut.volume_mm3 > 0)
	mesh.mesh_destroy(&nut)

	washer, washer_fid, washer_err := make_washer_mesh(&doc, "leak washer", m8, {4.0, -2.0, 1.5}, 24, alloc)
	testing.expect_value(t, washer_err.kind, ir.Error_Kind.None)
	testing.expect(t, washer_fid != 0)
	testing.expect(t, washer.watertight && washer.volume_mm3 > 0)
	// A nonzero origin only shifts the solid, it never changes its volume.
	testing.expectf(t, math.abs(f64(washer.bounds_min[2]) - 1.5) <= 1e-6,
		"washer bottom %.6f must sit on the origin plane 1.5", f64(washer.bounds_min[2]))
	testing.expectf(t, math.abs(f64(washer.bounds_max[2]) - (1.5 + m8.washer_t_mm)) <= 1e-6,
		"washer top %.6f must reach origin + thickness", f64(washer.bounds_max[2]))
	mesh.mesh_destroy(&washer)

	head, head_fid, head_err := make_hex_head_prism_mesh(&doc, "leak head", m8.across_flats_mm, m8.head_h_mm, {2.5, -1.0, 0.5}, alloc)
	testing.expect_value(t, head_err.kind, ir.Error_Kind.None)
	testing.expect(t, head_fid != 0)
	testing.expect(t, head.watertight && head.volume_mm3 > 0)
	testing.expectf(t, math.abs(f64(head.bounds_min[2]) - 0.5) <= 1e-4,
		"hex head bottom %.6f must sit on the origin plane 0.5", f64(head.bounds_min[2]))
	testing.expectf(t, math.abs(f64(head.bounds_max[2]) - 0.5 - m8.head_h_mm) <= 1e-4,
		"hex head top %.6f must reach origin + head_h_mm", f64(head.bounds_max[2]))
	mesh.mesh_destroy(&head)

	testing.expect_value(t, len(doc.features), 3)
}
