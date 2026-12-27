package brep

import "core:encoding/json"
import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Unit coverage for the mesh-diff evaluator (compute_mesh_diff) and its JSON
//       serializer (format_mesh_diff_json).
// Wiring: Builds real tessellated primitives, so the numbers under test are the same ones
//         the diff/repair call sites consume. The third test runs the whole path under a
//         tracking allocator to prove nothing outlives a diff, a rejection, or a format.

// Tessellates a `sx × sy × sz` box at `origin` so the tests exercise the shipped mesh
// shape (derived volume/area/bounds included) instead of a hand-rolled triangle soup.
mdr_box_mesh :: proc(
	t: ^testing.T,
	doc: ^ir.Document,
	label: string,
	sx, sy, sz: f64,
	allocator := context.allocator,
) -> mesh.Tri_Mesh {
	box, err := make_box(doc, label, sx, sy, sz, allocator = allocator)
	defer solid_destroy(&box)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	return solid_tessellate(&box, 0.05, allocator)
}

// Both counters must be zero: `allocation_map` catches leaks, `bad_free_array` catches a
// free through the wrong allocator (the usual symptom of freeing a borrowed string).
mdr_check_allocations :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// JSON numbers arrive as Integer or Float depending on the payload; both are acceptable
// for a metric written with "%g".
@(private = "file")
mdr_json_number :: proc(v: json.Value) -> (f64, bool) {
	#partial switch x in v {
	case json.Float:
		return f64(x), true
	case json.Integer:
		return f64(x), true
	}
	return 0, false
}

// Same geometry must diff to exactly zero: no volume drift, no area drift, no deviation
// beyond the sampling epsilon, and a passing tolerance verdict in both directions.
@(test)
test_mesh_diff_identical_boxes :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	doc: ir.Document
	ir.document_init(&doc, "diff identical")
	defer ir.document_destroy(&doc)

	a := mdr_box_mesh(t, &doc, "candidate", 10, 10, 10)
	defer mesh.mesh_destroy(&a)
	b := mdr_box_mesh(t, &doc, "reference", 10, 10, 10)
	defer mesh.mesh_destroy(&b)

	res, ok := compute_mesh_diff(&a, &b)
	if !testing.expect(t, ok, "identical meshes must diff cleanly") {
		return
	}

	testing.expect_value(t, res.tri_a, res.tri_b)
	testing.expect(t, res.tri_a > 0, "a tessellated box must have triangles")
	testing.expect_value(t, res.vol_delta_pct, f64(0))
	testing.expect_value(t, res.area_delta_pct, f64(0))
	for axis in 0 ..< 3 {
		testing.expect_value(t, res.bbox_delta_mm[axis], f64(0))
	}
	testing.expect(t, res.hausdorff_mm <= 1e-4, "identical surfaces must be ~0 mm apart")
	testing.expect(t, res.rms_mm <= 1e-4, "identical surfaces must have ~0 rms")
	testing.expect(t, res.max_a_to_b_mm <= 1e-4 && res.max_b_to_a_mm <= 1e-4)
	testing.expect(t, res.pass_tol, "identical meshes must pass the tolerance")
	testing.expect(t, res.wt_a && res.wt_b, "tessellated boxes must be watertight")
}

// Translation and scaling are the two failure modes volume/area alone can hide:
// (a) a 2 mm shift keeps volume while pushing the surfaces apart, and
// (b) a taller box grows 20 % in volume and 2 mm on the Z extent.
@(test)
test_mesh_diff_shifted_and_scaled :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	doc: ir.Document
	ir.document_init(&doc, "diff delta")
	defer ir.document_destroy(&doc)

	base := mdr_box_mesh(t, &doc, "base", 10, 10, 10)
	defer mesh.mesh_destroy(&base)

	// ---- (a) rigid shift must show up as pure deviation ----
	shifted := mdr_box_mesh(t, &doc, "shifted", 10, 10, 10)
	defer mesh.mesh_destroy(&shifted)
	csg_translate_mesh(&shifted, {2, 0, 0})

	shift_res, shift_ok := compute_mesh_diff(&base, &shifted, tol_mm = 0.1)
	if !testing.expect(t, shift_ok, "shifted boxes must diff cleanly") {
		return
	}
	testing.expect(
		t,
		math.abs(shift_res.hausdorff_mm - 2.0) <= 0.2,
		"a 2 mm shift must report ~2 mm hausdorff",
	)
	testing.expect(t, !shift_res.pass_tol, "2 mm apart must fail a 0.1 mm tolerance")
	testing.expect(
		t,
		math.abs(shift_res.vol_delta_pct) <= 1e-12,
		"a rigid shift must not change the volume delta",
	)
	testing.expect(
		t,
		math.abs(shift_res.bbox_delta_mm[0]) <= 1e-4 &&
		math.abs(shift_res.bbox_delta_mm[1]) <= 1e-4 &&
		math.abs(shift_res.bbox_delta_mm[2]) <= 1e-4,
		"a rigid shift must not change any extent",
	)

	// ---- (b) a Z stretch must show up as volume and bbox growth ----
	taller := mdr_box_mesh(t, &doc, "taller", 10, 10, 12)
	defer mesh.mesh_destroy(&taller)

	scale_res, scale_ok := compute_mesh_diff(&base, &taller)
	if !testing.expect(t, scale_ok, "scaled boxes must diff cleanly") {
		return
	}
	testing.expect(
		t,
		math.abs(scale_res.vol_delta_pct - 20.0) <= 0.1,
		"10x10x12 is 20 % larger than 10x10x10",
	)
	testing.expect(
		t,
		math.abs(scale_res.bbox_delta_mm[2] - 2.0) <= 1e-4,
		"the Z extent must grow by exactly 2 mm",
	)
	testing.expect(
		t,
		math.abs(scale_res.bbox_delta_mm[0]) <= 1e-4 &&
		math.abs(scale_res.bbox_delta_mm[1]) <= 1e-4,
		"an axial stretch must not change the other extents",
	)
}

// The whole cycle — diff, serialize, parse — plus every rejection path must leave the
// tracking allocator clean, and the payload must stay valid JSON.
@(test)
test_mesh_diff_json_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mdr_check_allocations(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)
	defer free_all(context.temp_allocator)

	doc: ir.Document
	ir.document_init(&doc, "diff json", allocator = alloc)
	defer ir.document_destroy(&doc)

	a := mdr_box_mesh(t, &doc, "a", 10, 10, 10, alloc)
	defer mesh.mesh_destroy(&a)
	b := mdr_box_mesh(t, &doc, "b", 10, 10, 10, alloc)
	defer mesh.mesh_destroy(&b)

	summary, ok := compute_mesh_diff(&a, &b, allocator = alloc)
	if !testing.expect(t, ok, "identical meshes must diff cleanly") {
		return
	}

	text := format_mesh_diff_json(&summary, alloc)
	defer delete(text, alloc)
	testing.expect(t, len(text) > 0, "the summary must serialize to a non-empty payload")

	// Rejections must return before any BVH or scratch allocation happens.
	_, nil_a_ok := compute_mesh_diff(nil, &b, allocator = alloc)
	testing.expect(t, !nil_a_ok, "a nil candidate must be rejected")
	_, nil_b_ok := compute_mesh_diff(&a, nil, allocator = alloc)
	testing.expect(t, !nil_b_ok, "a nil reference must be rejected")
	zero: mesh.Tri_Mesh
	_, empty_ok := compute_mesh_diff(&zero, &b, allocator = alloc)
	testing.expect(t, !empty_ok, "an empty mesh must be rejected")
	_, tol_ok := compute_mesh_diff(&a, &b, tol_mm = 0, allocator = alloc)
	testing.expect(t, !tol_ok, "a zero tolerance must be rejected")

	// A nil summary returns an allocated "{}": still parseable and always safe to delete.
	empty_text := format_mesh_diff_json(nil, alloc)
	defer delete(empty_text, alloc)
	testing.expect_value(t, empty_text, "{}")

	val, perr := json.parse_string(text, .JSON, true, context.temp_allocator)
	if !testing.expect(t, perr == .None, "mesh diff payload must be valid JSON") {
		return
	}
	root, is_obj := val.(json.Object)
	if !testing.expect(t, is_obj, "mesh diff payload must be a JSON object") {
		return
	}

	haus_v, has_haus := root["hausdorff_mm"]
	haus, haus_num := mdr_json_number(haus_v)
	testing.expect(t, has_haus && haus_num, "hausdorff_mm must be present and numeric")
	testing.expect(t, math.abs(haus) <= 1e-4, "identical meshes must report ~0 hausdorff")

	pass_v, has_pass := root["pass_tol"]
	pass_val, pass_bool := pass_v.(json.Boolean)
	testing.expect(t, has_pass && pass_bool, "pass_tol must be present and boolean")
	testing.expect(t, has_pass && pass_bool && bool(pass_val), "identical meshes must pass")

	bounds_v, has_bounds := root["bbox_delta_mm"]
	bounds, bounds_ok := bounds_v.(json.Array)
	testing.expect(
		t,
		has_bounds && bounds_ok && len(bounds) == 3,
		"bbox_delta_mm must be a three element array",
	)
}
