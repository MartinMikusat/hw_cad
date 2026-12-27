package brep

import "core:mem"
import "core:strings"
import "core:testing"

import ir "hwcad:ir"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Verifies the AP242 FACETED_BREP writer emits a well-formed ISO-10303-21 document that
//       round-trips through hwcad:step_p21 with zero leaked allocations.
// Wiring: Exercises step_export.export_step_ap242_faceted over primitives.solid_tessellate meshes.

step_export_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

step_export_count_type :: proc(f: ^p21.File, type_name: string) -> int {
	n := 0
	for e in f.entities {
		if e.type_name == type_name {
			n += 1
		}
	}
	return n
}

@(test)
test_step_ap242_faceted_export_roundtrip :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "step_ap242_export")
	defer ir.document_destroy(&doc)

	box, box_err := make_box(&doc, "box", 10, 20, 30)
	defer solid_destroy(&box)
	testing.expect_value(t, box_err.kind, ir.Error_Kind.None)

	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, m.tri_count > 0, "box tessellation must emit triangles")

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer step_export_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	txt := export_step_ap242_faceted(&m, "hw_cad_box", alloc)
	defer delete(txt, alloc)

	testing.expect(t, len(txt) > 0, "export must produce a non-empty document")
	testing.expect(t, strings.contains(txt, "ISO-10303-21;"), "missing Part 21 prologue")
	testing.expect(t, strings.contains(txt, "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"), "missing AP242 schema id")
	testing.expect(t, strings.contains(txt, "FACETED_BREP"), "missing FACETED_BREP")
	testing.expect(t, strings.contains(txt, "CLOSED_SHELL"), "missing CLOSED_SHELL")
	testing.expect(t, strings.contains(txt, "POLY_LOOP"), "missing POLY_LOOP facets")
	testing.expect(t, strings.contains(txt, "FACE_OUTER_BOUND"), "missing FACE_OUTER_BOUND")
	testing.expect(t, strings.contains(txt, "CARTESIAN_POINT"), "missing CARTESIAN_POINT")
	testing.expect(t, strings.contains(txt, "VERTEX_POINT"), "missing VERTEX_POINT")
	testing.expect(t, strings.contains(txt, "SI_UNIT(.MILLI.,.METRE.)"), "missing millimetre unit context")
	testing.expect(t, strings.contains(txt, "SHAPE_DEFINITION_REPRESENTATION"), "missing representation link")
	testing.expect(t, strings.contains(txt, "END-ISO-10303-21;"), "missing Part 21 epilogue")

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	testing.expect_value(t, f.schema, p21.Schema_Kind.AP242)
	testing.expect(t, len(f.entities) > 0, "round-tripped document must hold entities")
	testing.expect_value(t, step_export_count_type(&f, "POLY_LOOP"), m.tri_count)
	testing.expect_value(t, step_export_count_type(&f, "FACE_OUTER_BOUND"), m.tri_count)
	testing.expect_value(t, step_export_count_type(&f, "FACETED_BREP"), 1)
	testing.expect_value(t, step_export_count_type(&f, "CLOSED_SHELL"), 1)
	testing.expect(t, step_export_count_type(&f, "VERTEX_POINT") == 8, "box must deduplicate to 8 unique VERTEX_POINTs")
	testing.expect(t, step_export_count_type(&f, "CARTESIAN_POINT") >= 8, "every unique vertex needs a point")
}

@(test)
test_step_ap242_faceted_export_empty_mesh :: proc(t: ^testing.T) {
	m: mesh.Tri_Mesh

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer step_export_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	txt := export_step_ap242_faceted(&m, "empty", alloc)
	defer delete(txt, alloc)

	testing.expect(t, strings.contains(txt, "FACETED_BREP"), "empty mesh must still emit a brep shell")
	testing.expect(t, !strings.contains(txt, "POLY_LOOP"), "empty mesh must not emit facets")

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	testing.expect_value(t, f.schema, p21.Schema_Kind.AP242)
	testing.expect_value(t, step_export_count_type(&f, "POLY_LOOP"), 0)
}

@(test)
test_step_ap242_faceted_export_dedupes_and_skips_degenerates :: proc(t: ^testing.T) {
	// Two coincident triangles sharing vertices, plus one fully degenerate (zero-area) triangle
	// and one triangle referencing an out-of-range vertex index.
	xs := [5]f32{0, 1, 0, 0, 5}
	ys := [5]f32{0, 0, 1, 0, 5}
	zs := [5]f32{0, 0, 0, 0, 5}
	verts := [12]u32{0, 1, 2, 0, 1, 2, 3, 3, 3, 0, 1, 9}
	m := mesh.Tri_Mesh{
		vx        = xs[:],
		vy        = ys[:],
		vz        = zs[:],
		idx       = verts[:],
		tri_count = 4,
	}

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer step_export_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	txt := export_step_ap242_faceted(&m, "dedupe", alloc)
	defer delete(txt, alloc)

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	// The two coincident triangles are both kept as facets but share one point/plane set:
	// 3 unique vertices -> 3 CARTESIAN_POINT + 3 VERTEX_POINT, plus 1 plane placement origin.
	testing.expect_value(t, step_export_count_type(&f, "POLY_LOOP"), 2)
	testing.expect_value(t, step_export_count_type(&f, "CARTESIAN_POINT"), 4)
	testing.expect_value(t, step_export_count_type(&f, "VERTEX_POINT"), 3)
	// Coincident facets share the same plane placement.
	testing.expect_value(t, step_export_count_type(&f, "PLANE"), 1)
}
