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

// Expected escaping of the test part name "Ø'\\😀" (ISO 10303-21 6.4.3): U+00D8 -> \X2\00D8\X0\,
// apostrophe -> '', backslash -> \\, U+1F600 -> one \X2\...\X0\ holding the surrogate pair
// D83D DE00. Constants so the expectations are built at compile time (no runtime string +).
STEP_EXPORT_TEST_ESCAPED_NAME :: "\\X2\\00D8\\X0\\''\\\\\\X2\\D83DDE00\\X0\\"
STEP_EXPORT_TEST_FILE_NAME :: "FILE_NAME('" + STEP_EXPORT_TEST_ESCAPED_NAME + ".step',"
STEP_EXPORT_TEST_SHAPE_REP :: "SHAPE_REPRESENTATION('" + STEP_EXPORT_TEST_ESCAPED_NAME + "',"
// PRODUCT carries four attributes (identification, name, description, frame_of_reference); the
// identification slot is the sanitized identifier — four non-identifier runes (Ø, ', \, 😀) each
// collapse to one '_' — and the description stays empty.
STEP_EXPORT_TEST_PRODUCT :: "PRODUCT('____','" + STEP_EXPORT_TEST_ESCAPED_NAME + "','',(#3));"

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
	// HEADER regressions: the ".step" extension must sit inside the escaped string literal, and
	// PRODUCT must carry exactly four arguments (id, name, description, frame_of_reference).
	testing.expect(t, strings.contains(txt, "FILE_NAME('hw_cad_box.step',"), "FILE_NAME must quote name plus .step extension")
	testing.expect(t, strings.contains(txt, "PRODUCT('hw_cad_box','hw_cad_box','',(#3));"), "PRODUCT must carry exactly four arguments")
	testing.expect(t, !strings.contains(txt, "FILE_NAME('hw_cad_box,'.step"), "extension must not leak outside the quoted FILE_NAME")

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

	// An empty mesh cannot back a shell: CLOSED_SHELL('',()) / FACETED_BREP over an empty shell is
	// schema-invalid, so the document must stay product/context-only.
	testing.expect(t, !strings.contains(txt, "FACETED_BREP"), "empty mesh must not emit a FACETED_BREP")
	testing.expect(t, !strings.contains(txt, "CLOSED_SHELL"), "empty mesh must not emit a CLOSED_SHELL")
	testing.expect(t, !strings.contains(txt, "OPEN_SHELL"), "empty mesh must not emit an OPEN_SHELL")
	testing.expect(t, !strings.contains(txt, "POLY_LOOP"), "empty mesh must not emit facets")
	testing.expect(t, strings.contains(txt, "FILE_NAME('empty.step',"), "empty document must still carry a quoted FILE_NAME")
	testing.expect(t, strings.contains(txt, "PRODUCT_DEFINITION_SHAPE"), "empty document must keep the product preamble")
	testing.expect(t, strings.contains(txt, "SHAPE_REPRESENTATION"), "empty document must keep a shape representation")
	testing.expect(t, strings.contains(txt, "SHAPE_DEFINITION_REPRESENTATION"), "empty document must link product and representation")
	testing.expect(t, strings.contains(txt, "END-ISO-10303-21;"), "empty document must be terminated")

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	testing.expect_value(t, f.schema, p21.Schema_Kind.AP242)
	testing.expect_value(t, step_export_count_type(&f, "POLY_LOOP"), 0)
	testing.expect_value(t, step_export_count_type(&f, "FACETED_BREP"), 0)
	testing.expect_value(t, step_export_count_type(&f, "CLOSED_SHELL"), 0)
	// Exactly one placeholder geometric item keeps SHAPE_REPRESENTATION's item set non-empty.
	testing.expect_value(t, step_export_count_type(&f, "CARTESIAN_POINT"), 1)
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
	// Two coincident facets are neither watertight nor consistently wound, so the topology must
	// degrade to OPEN_SHELL + SHELL_BASED_SURFACE_MODEL instead of a schema-invalid FACETED_BREP.
	testing.expect_value(t, step_export_count_type(&f, "OPEN_SHELL"), 1)
	testing.expect_value(t, step_export_count_type(&f, "CLOSED_SHELL"), 0)
	testing.expect_value(t, step_export_count_type(&f, "FACETED_BREP"), 0)
	testing.expect_value(t, step_export_count_type(&f, "SHELL_BASED_SURFACE_MODEL"), 1)
}

@(test)
test_step_ap242_faceted_export_escapes_strings :: proc(t: ^testing.T) {
	xs := [3]f32{0, 1, 0}
	ys := [3]f32{0, 0, 1}
	zs := [3]f32{0, 0, 0}
	idx := [3]u32{0, 1, 2}
	m := mesh.Tri_Mesh{vx = xs[:], vy = ys[:], vz = zs[:], idx = idx[:], tri_count = 1}

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer step_export_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	// U+00D8 (BMP), apostrophe, backslash, U+1F600 (astral -> UTF-16 surrogate pair).
	name := "Ø'\\😀"
	txt := export_step_ap242_faceted(&m, name, alloc)
	defer delete(txt, alloc)

	testing.expect(t, strings.contains(txt, STEP_EXPORT_TEST_FILE_NAME), "FILE_NAME must escape apostrophe, backslash and non-ASCII")
	testing.expect(t, strings.contains(txt, STEP_EXPORT_TEST_SHAPE_REP), "SHAPE_REPRESENTATION must use the same escaping")
	testing.expect(t, strings.contains(txt, STEP_EXPORT_TEST_PRODUCT), "PRODUCT must carry exactly four arguments")
	// No raw non-ASCII byte may leak into the document, and backslashes must be doubled.
	testing.expect(t, !strings.contains(txt, "Ø"), "non-ASCII runes must be \\X2\\ escaped")
	testing.expect(t, !strings.contains(txt, "'\\😀'"), "raw astral rune must not survive")
	testing.expect(t, strings.contains(txt, "\\\\\\X2\\"), "backslash must be doubled before an escape directive")

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	testing.expect_value(t, f.schema, p21.Schema_Kind.AP242)
}

@(test)
test_step_ap242_faceted_export_rejects_lone_surrogates :: proc(t: ^testing.T) {
	xs := [3]f32{0, 1, 0}
	ys := [3]f32{0, 0, 1}
	zs := [3]f32{0, 0, 0}
	idx := [3]u32{0, 1, 2}
	m := mesh.Tri_Mesh{vx = xs[:], vy = ys[:], vz = zs[:], idx = idx[:], tri_count = 1}

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer step_export_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	// ED A0 80 is the (illegal) UTF-8 encoding of the lone high surrogate U+D800. It must never
	// surface as \X2\D800\X0\, which every consumer would decode into an unpaired UTF-16 code unit.
	txt := export_step_ap242_faceted(&m, "bad\xED\xA0\x80name", alloc)
	defer delete(txt, alloc)

	testing.expect(t, len(txt) > 0, "a lone surrogate in the name must not abort the export")
	testing.expect(t, !strings.contains(txt, "D800"), "a lone surrogate must never be emitted as a \\X2\\ escape")
	testing.expect(t, strings.contains(txt, "PRODUCT('bad"), "PRODUCT identifier must stay a plain ASCII identifier")

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	testing.expect_value(t, f.schema, p21.Schema_Kind.AP242)
}

@(test)
test_step_ap242_faceted_export_real_formatting :: proc(t: ^testing.T) {
	neg_zero := -f32(0)
	xs := [6]f32{0, 1, 0, 0, 2, 0}
	ys := [6]f32{0, 0, 1, 0, 0, 2}
	zs := [6]f32{0, 0, 0, neg_zero, 0, 1e-12}
	idx := [6]u32{0, 1, 2, 3, 4, 5}
	m := mesh.Tri_Mesh{vx = xs[:], vy = ys[:], vz = zs[:], idx = idx[:], tri_count = 2}

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer step_export_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	txt := export_step_ap242_faceted(&m, "reals", alloc)
	defer delete(txt, alloc)

	// %.9g + explicit decimal point: tiny magnitudes keep their exponent instead of collapsing to
	// a fixed-point zero, and every REAL stays grammatically legal.
	testing.expect(t, strings.contains(txt, "9.99999996E-13") || strings.contains(txt, "1.0E-12"), "tiny coordinate must keep its exponent")
	testing.expect(t, !strings.contains(txt, "0.000000000"), "tiny coordinates must not collapse to 0.000000000")
	testing.expect(t, !strings.contains(txt, "1e-"), "exponent marker must be an uppercase E")

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	// (0,0,-0.0) and (0,0,+0.0) are the same position: 5 unique vertices, not 6.
	testing.expect_value(t, step_export_count_type(&f, "VERTEX_POINT"), 5)
	// ... and the two facets are coplanar (normal +z, distance 0), so they share one PLANE.
	testing.expect_value(t, step_export_count_type(&f, "PLANE"), 1)
	testing.expect_value(t, step_export_count_type(&f, "POLY_LOOP"), 2)
}

@(test)
test_step_ap242_coplanar_facets_share_plane :: proc(t: ^testing.T) {
	// Two triangles on the tilted plane x + 2y + 3z = 0, reached through different vertex
	// arithmetic. Their computed plane distances differ only in the last bits, so the quantized
	// dedup key must still collapse them onto a single PLANE.
	xs := [6]f32{0, 2, 3, 1.9, 5, 4}
	ys := [6]f32{0, -1, 0, -0.5, -1, 1}
	zs := [6]f32{0, 0, -1, -0.3, -1, -2}
	idx := [6]u32{0, 1, 2, 3, 4, 5}
	m := mesh.Tri_Mesh{vx = xs[:], vy = ys[:], vz = zs[:], idx = idx[:], tri_count = 2}

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer step_export_check_tracker(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	txt := export_step_ap242_faceted(&m, "coplanar", alloc)
	defer delete(txt, alloc)

	f: p21.File
	perr := p21.parse(transmute([]byte)txt, &f)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	testing.expect_value(t, step_export_count_type(&f, "POLY_LOOP"), 2)
	testing.expect_value(t, step_export_count_type(&f, "PLANE"), 1)
	// Two disconnected facets are an open shell, not a FACETED_BREP.
	testing.expect_value(t, step_export_count_type(&f, "OPEN_SHELL"), 1)
	testing.expect_value(t, step_export_count_type(&f, "SHELL_BASED_SURFACE_MODEL"), 1)
	testing.expect_value(t, step_export_count_type(&f, "FACETED_BREP"), 0)
}
