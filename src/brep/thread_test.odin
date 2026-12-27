package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Verify ISO 68-1 threaded shaft closure, volume bounds, provenance and ownership.
// Wiring: Exercises thread.odin against real ir.Document + mesh.Tri_Mesh plumbing.

thread_check_allocations :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

thread_max_radial :: proc(m: ^mesh.Tri_Mesh) -> f64 {
	max_r: f64
	for i in 0 ..< len(m.vx) {
		x := f64(m.vx[i])
		y := f64(m.vy[i])
		max_r = max(max_r, math.sqrt(x * x + y * y))
	}
	return max_r
}

@(test)
test_thread_spec_table :: proc(t: ^testing.T) {
	Spec :: struct {
		name:  string,
		major: f64,
		pitch: f64,
	}
	testing.expect_value(t, len(ISO_COARSE_THREADS), 8)
	expect := [8]Spec{
		{"M3", 3.0, 0.5},
		{"M4", 4.0, 0.7},
		{"M5", 5.0, 0.8},
		{"M6", 6.0, 1.0},
		{"M8", 8.0, 1.25},
		{"M10", 10.0, 1.5},
		{"M12", 12.0, 1.75},
		{"M16", 16.0, 2.0},
	}
	for spec, i in ISO_COARSE_THREADS {
		testing.expect_value(t, spec.name, expect[i].name)
		testing.expect_value(t, spec.major_mm, expect[i].major)
		testing.expect_value(t, spec.pitch_mm, expect[i].pitch)
	}
	h := thread_fundamental_height(1.25)
	testing.expect(t, math.abs(h - 1.25 * math.sqrt(3.0) * 0.5) < 1e-12)
	testing.expect(t, math.abs(thread_minor_radius(8.0, 1.25) - (4.0 - 0.625 * h)) < 1e-12)
	// Tooth profile: flat crest at phase 0, flat root at half pitch.
	testing.expect_value(t, thread_tooth_radius(0, 4.0, 3.0), 4.0)
	testing.expect_value(t, thread_tooth_radius(0.5, 4.0, 3.0), 3.0)
	testing.expect_value(t, thread_tooth_radius(-0.4, 4.0, 3.0), 3.0)
}

@(test)
test_threaded_shaft_m8_watertight :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "bolt m8")
	defer ir.document_destroy(&doc)

	spec := ISO_COARSE_THREADS[4]
	length := 16.0
	m, fid, err := make_threaded_shaft_mesh(&doc, "M8x1.25 shaft", spec.major_mm, spec.pitch_mm, length)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	testing.expect(t, m.tri_count > 0)

	r_major := spec.major_mm * 0.5
	r_minor := thread_minor_radius(spec.major_mm, spec.pitch_mm)
	minor_cylinder := math.PI * r_minor * r_minor * length
	major_cylinder := math.PI * r_major * r_major * length
	testing.expect(t, m.volume_mm3 > minor_cylinder)
	testing.expect(t, m.volume_mm3 < major_cylinder)
	// The thread must stay near the real thread volume, not just inside the bounds.
	testing.expect(t, math.abs(m.volume_mm3 - 0.5 * (minor_cylinder + major_cylinder)) < 0.5 * (major_cylinder - minor_cylinder))

	testing.expect_value(t, m.bounds_min[2], f32(0))
	testing.expect_value(t, m.bounds_max[2], f32(length))
	testing.expect(t, math.abs(thread_max_radial(&m) - r_major) < 1e-2)

	testing.expect_value(t, len(doc.features), 1)
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Sweep)
	testing.expect_value(t, doc.features[0].id, fid)
	testing.expect_value(t, doc.features[0].label, "M8x1.25 shaft")
	testing.expect_value(t, doc.features[0].params[0], spec.major_mm)
	testing.expect_value(t, doc.features[0].params[1], spec.pitch_mm)
	testing.expect_value(t, doc.features[0].params[2], length)
	testing.expect_value(t, len(doc.provenance), 3 + 32)
	body := ir.derive_entity_id(fid, ir.ROLE_BODY, 0, 0)
	testing.expect_value(t, doc.provenance[0].out_id, body)
	testing.expect_value(t, doc.provenance[0].role_tag, ir.ROLE_BODY)
	testing.expect_value(t, doc.provenance[1].role_tag, ir.ROLE_CAP_START)
	testing.expect_value(t, doc.provenance[2].role_tag, ir.ROLE_CAP_END)
	testing.expect_value(t, doc.provenance[3].role_tag, ir.ROLE_SIDE_WALL)
	testing.expect_value(t, doc.provenance[3].out_id, ir.derive_entity_id(fid, ir.ROLE_SIDE_WALL, 0, 0))
}

@(test)
test_threaded_shaft_m6_provenance :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "bolt m6")
	defer ir.document_destroy(&doc)

	m, fid, err := make_threaded_shaft_mesh(&doc, "M6x1.0 shaft", 6.0, 1.0, 10.0, 24)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	testing.expect(t, m.volume_mm3 > 0)
	testing.expect_value(t, m.bounds_max[2], f32(10))
	testing.expect(t, thread_max_radial(&m) <= 3.0 + 1e-2)
	testing.expect_value(t, len(doc.features), 1)
	testing.expect_value(t, doc.features[0].id, fid)
	testing.expect_value(t, len(doc.provenance), 3 + 24)
	for entry in doc.provenance {
		testing.expect_value(t, entry.feature_id, fid)
		testing.expect_value(t, entry.op, ir.Prov_Op.Created)
		testing.expect_value(t, entry.in_ids.count, u32(0))
	}
}

@(test)
test_threaded_shaft_rejects_bad_params :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "rejects")
	defer ir.document_destroy(&doc)

	Case :: struct {
		major, pitch, length: f64,
		segs:                 int,
	}
	cases := [?]Case{
		{-8.0, 1.25, 16.0, 32}, // negative diameter
		{0.0, 1.25, 16.0, 32}, // zero diameter
		{8.0, 0.0, 16.0, 32}, // zero pitch
		{8.0, 5.0, 16.0, 32}, // pitch >= half major diameter
		{8.0, 1.25, 1.0, 32}, // length shorter than one pitch
		{8.0, 1.25, 16.0, 8}, // too few segments per turn
	}
	for c in cases {
		m, fid, err := make_threaded_shaft_mesh(&doc, "bad", c.major, c.pitch, c.length, c.segs)
		testing.expect_value(t, err.kind, ir.Error_Kind.Param_Out_Of_Range)
		testing.expect(t, err.message != "")
		testing.expect(t, fid == 0)
		testing.expect_value(t, len(m.vx), 0)
		testing.expect_value(t, len(m.idx), 0)
	}
	// A failed build must not touch the document.
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.provenance), 0)
	testing.expect_value(t, len(doc.feature_deps), 0)
}

@(test)
test_threaded_shaft_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer thread_check_allocations(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "bolt m5", allocator = alloc)
	defer ir.document_destroy(&doc)

	m, _, err := make_threaded_shaft_mesh(&doc, "M5x0.8 shaft", 5.0, 0.8, 6.0, 24, alloc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, m.watertight)
	mesh.mesh_destroy(&m)
}
