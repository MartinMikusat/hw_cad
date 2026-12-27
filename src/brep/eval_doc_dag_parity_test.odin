package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: End-to-end multi-feature DAG parity and error-guard suite for the parametric Document
//       evaluator (eval_doc.odin). It drives `evaluate_document` over realistic authoring graphs
//       (all five primitives, linear/circular patterns, mirror, and a fillet/chamfer/shell/CSG
//       chain) and scores every produced body against closed-form analytical volume, watertightness
//       and outward winding, all under a mem.Tracking_Allocator so no evaluation path can leak.
// Wiring: evaluate_document / eval_result_destroy / eval_find_body (eval_doc.odin) plus the
//         make_box / make_cylinder / make_cone / make_sphere / make_torus feature kinds it wires.
//         Oracle constants are inlined, so the suite stays hermetic and never reads generated or
//         gitignored artifacts.

// Chordal deflection used by the parity cases. 0.02 mm puts the inscribed facet deficit at roughly
// 0.2-0.6% for the curved primitives below, so the 2.5% closed-form band only has to absorb
// tessellation loss, never modelling error.
EDP_CHORDAL_MM :: 0.02

// Band demanded of every primitive volume: the tessellation is inscribed, so measured volume is
// always slightly *below* the analytic value.
EDP_PRIM_REL_TOL :: 0.025

// A patterned or mirrored body is a rigid instantiation of an already-tessellated source, so the
// only error left is f32 rotation noise.
EDP_INSTANCE_REL_TOL :: 1e-4

// A polyhedral body (box / CSG of boxes) is exact up to f32 rounding of its own vertices.
EDP_EXACT_REL_TOL :: 1e-6

// Boolean chains forward the tessellated operand's chordal deficit into the result.
EDP_CHAIN_REL_TOL :: 0.01

// Edge length of the cube every repetition feature in case 2 instantiates, and its exact volume.
EDP_PATTERN_SIDE :: 4.0
EDP_PATTERN_CUBE_VOL :: EDP_PATTERN_SIDE * EDP_PATTERN_SIDE * EDP_PATTERN_SIDE

// ---------------------------------------------------------------------------------------------
// Helpers (all prefixed edp_ so they cannot collide with the other brep suites).
// ---------------------------------------------------------------------------------------------

// Relative error of `got` against `want`; a zero target degrades to an absolute difference.
edp_rel_err :: proc(got, want: f64) -> f64 {
	if math.abs(want) <= 1e-12 {
		return math.abs(got)
	}
	return math.abs(got / want - 1.0)
}

// `got vs want` assertion that always names the case and both numbers.
edp_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, what: string) {
	rel := edp_rel_err(got, want)
	testing.expectf(
		t,
		rel <= tol,
		"%s: got %.9f, want %.9f (rel err %.3e > %.3e)",
		what,
		got,
		want,
		rel,
		tol,
	)
}

// An evaluated body must be non-empty, closed (no topological leaks), outward wound and carry a
// real surface. `evaluate_document` already rejects the opposite, so a failure here means the
// validation or the compaction pass regressed.
edp_expect_sealed :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, what: string) {
	testing.expectf(t, m.tri_count > 0, "%s: body must carry at least one triangle", what)
	testing.expectf(
		t,
		m.watertight,
		"%s: body must be watertight (no leaks); it has %d triangles",
		what,
		m.tri_count,
	)
	testing.expectf(
		t,
		m.volume_mm3 > 0,
		"%s: body must be outward wound (signed volume %.6f)",
		what,
		m.volume_mm3,
	)
	testing.expectf(
		t,
		m.surface_area_mm2 > 0,
		"%s: body must expose a positive surface area (got %.6f)",
		what,
		m.surface_area_mm2,
	)
	// An indexed SoA must stay rectangular for every triangle to be exportable.
	testing.expectf(
		t,
		len(m.idx) >= m.tri_count * 3,
		"%s: index array (%d) cannot address %d triangles",
		what,
		len(m.idx),
		m.tri_count,
	)
}

// Report allocator-level leaks/bad frees, then tear the tracker down. Called by the outer @(test)
// after the case helper (which owns every document/mesh defer) has returned.
edp_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, what: string) {
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%s: leaked %d allocations",
		what,
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"%s: saw %d bad frees",
		what,
		len(tracker.bad_free_array),
	)
	mem.tracking_allocator_destroy(tracker)
}

// Body lookup by feature id, exactly as an exporter would resolve a document feature.
edp_body :: proc(res: ^Eval_Result, id: ir.Feature_Id) -> (^mesh.Tri_Mesh, bool) {
	idx, ok := eval_find_body(res.bodies, id)
	if !ok {
		return nil, false
	}
	return &res.bodies[idx].mesh_data, true
}

// Fetch, then fully validate, the body that `id` evaluated into.
edp_expect_body :: proc(
	t: ^testing.T,
	res: ^Eval_Result,
	id: ir.Feature_Id,
	what: string,
) -> (^mesh.Tri_Mesh, bool) {
	m, ok := edp_body(res, id)
	testing.expectf(t, ok, "%s: evaluated document has no body for feature id %v", what, u64(id))
	if !ok {
		return nil, false
	}
	edp_expect_sealed(t, m, what)
	return m, true
}

// A trimmed body must hold strictly less material than the raw box it was derived from, while still
// keeping at least `min_frac` of it: an operation that removes everything is as wrong as one that
// removes nothing.
edp_expect_shrunk :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, raw_vol, min_frac: f64, what: string) {
	testing.expectf(
		t,
		m.volume_mm3 < raw_vol,
		"%s: trimmed volume %.6f must be below the raw box %.6f",
		what,
		m.volume_mm3,
		raw_vol,
	)
	testing.expectf(
		t,
		m.volume_mm3 > raw_vol * min_frac,
		"%s: trimmed volume %.6f is implausibly small against the raw box %.6f (kept < %.0f%%)",
		what,
		m.volume_mm3,
		raw_vol,
		min_frac * 100.0,
	)
}

// ---------------------------------------------------------------------------------------------
// 1. Every primitive feature kind, evaluated through the DAG, against its closed-form volume.
// ---------------------------------------------------------------------------------------------
edp_case_primitives :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "edp_all_primitives", allocator = alloc)
	defer ir.document_destroy(&doc)
	// Tighten the deflection so the inscribed facets stay well inside the 2.5% band even for the
	// torus, whose minor circle is the smallest curvature radius in the set.
	doc.tolerance.chordal_mm = EDP_CHORDAL_MM

	f_box := ir.document_add_feature(&doc, "edp_box", .Box, {30, 20, 10, 0, 0, 0})
	f_cyl := ir.document_add_feature(&doc, "edp_cylinder", .Cylinder, {12, 20, 0, 0, 0, 0})
	f_cone := ir.document_add_feature(&doc, "edp_cone", .Cone, {12, 4, 20, 0, 0, 0})
	f_sphere := ir.document_add_feature(&doc, "edp_sphere", .Sphere, {15, 0, 0, 0, 0, 0})
	f_torus := ir.document_add_feature(&doc, "edp_torus", .Torus, {20, 6, 0, 0, 0, 0})

	res, err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		testing.expectf(t, false, "all_primitives: %s", err.message)
		return
	}
	// No feature consumes another: every primitive stays a live top-level body.
	testing.expect_value(t, len(res.bodies), 5)

	want_box := 30.0 * 20.0 * 10.0
	want_cyl := math.PI * 12.0 * 12.0 * 20.0
	// Frustum: V = pi h / 3 * (r1^2 + r1 r2 + r2^2).
	want_cone := math.PI * 20.0 / 3.0 * (12.0 * 12.0 + 12.0 * 4.0 + 4.0 * 4.0)
	want_sphere := 4.0 / 3.0 * math.PI * 15.0 * 15.0 * 15.0
	// Torus: V = 2 pi^2 R r^2.
	want_torus := 2.0 * math.PI * math.PI * 20.0 * 6.0 * 6.0

	if m, ok := edp_expect_body(t, &res, f_box, "box"); ok {
		edp_expect_rel(t, m.volume_mm3, want_box, EDP_EXACT_REL_TOL, "box volume")
	}
	if m, ok := edp_expect_body(t, &res, f_cyl, "cylinder"); ok {
		edp_expect_rel(t, m.volume_mm3, want_cyl, EDP_PRIM_REL_TOL, "cylinder volume")
		// The cap circle is inscribed, so the tessellated solid can never exceed the analytic one.
		testing.expectf(
			t,
			m.volume_mm3 <= want_cyl,
			"cylinder: inscribed volume %.6f must not exceed the analytic %.6f",
			m.volume_mm3,
			want_cyl,
		)
	}
	if m, ok := edp_expect_body(t, &res, f_cone, "cone frustum"); ok {
		edp_expect_rel(t, m.volume_mm3, want_cone, EDP_PRIM_REL_TOL, "cone frustum volume")
	}
	if m, ok := edp_expect_body(t, &res, f_sphere, "sphere"); ok {
		edp_expect_rel(t, m.volume_mm3, want_sphere, EDP_PRIM_REL_TOL, "sphere volume")
	}
	if m, ok := edp_expect_body(t, &res, f_torus, "torus"); ok {
		edp_expect_rel(t, m.volume_mm3, want_torus, EDP_PRIM_REL_TOL, "torus volume")
	}

	// `total_vol` must be exactly the sum of the surviving bodies, never a double count.
	want_total := want_box + want_cyl + want_cone + want_sphere + want_torus
	edp_expect_rel(t, res.total_vol, want_total, EDP_PRIM_REL_TOL, "all primitives total volume")

	sum := 0.0
	for &b in res.bodies {
		sum += b.mesh_data.volume_mm3
	}
	edp_expect_rel(t, res.total_vol, sum, EDP_EXACT_REL_TOL, "total volume vs body sum")
}

@(test)
test_eval_doc_all_primitives_volume_parity :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	edp_case_primitives(t, alloc)

	edp_expect_no_leaks(t, &tracker, "all_primitives")
}

// ---------------------------------------------------------------------------------------------
// 2. Linear pattern, circular pattern and mirror: exact volume multiplication.
// ---------------------------------------------------------------------------------------------
edp_case_patterns :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "edp_patterns", allocator = alloc)
	defer ir.document_destroy(&doc)
	doc.tolerance.chordal_mm = EDP_CHORDAL_MM

	// Three identical 4 mm cubes; each is consumed by exactly one repetition feature, so the
	// surviving top-level bodies are the patterns themselves.

	// Linear: four copies 10 mm apart along +X, all disjoint.
	f_lin_src := ir.document_add_feature(&doc, "edp_lin_src", .Box, {EDP_PATTERN_SIDE, EDP_PATTERN_SIDE, EDP_PATTERN_SIDE, 0, 0, 0})
	f_lin := ir.document_add_feature(&doc, "edp_lin", .Linear_Pattern, {10, 0, 0, 4, 0, 0}, {f_lin_src})

	// Circular: six copies on a 60 deg ring about +Z through the origin; the cube sits 20 mm off
	// the axis so consecutive copies (arc length ~21 mm) stay disjoint.
	f_circ_src := ir.document_add_feature(
		&doc,
		"edp_circ_src",
		.Box,
		{EDP_PATTERN_SIDE, EDP_PATTERN_SIDE, EDP_PATTERN_SIDE, 18, -2, -2},
	)
	f_circ := ir.document_add_feature(
		&doc,
		"edp_circ",
		.Circular_Pattern,
		{0, 0, 0, 6, 360, 0},
		{f_circ_src},
	)

	// Mirror: plane x = 0 with normal +X. `evaluate_document` keeps the original and its
	// reflection (include_original = true), so the body carries two disjoint cubes.
	f_mir_src := ir.document_add_feature(
		&doc,
		"edp_mir_src",
		.Box,
		{EDP_PATTERN_SIDE, EDP_PATTERN_SIDE, EDP_PATTERN_SIDE, 10, 2, 2},
	)
	f_mir := ir.document_add_feature(&doc, "edp_mir", .Mirror, {0, 0, 0, 1, 0, 0}, {f_mir_src})

	res, err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		testing.expectf(t, false, "patterns: %s", err.message)
		return
	}
	// Every source cube was consumed by its repetition feature.
	testing.expect_value(t, len(res.bodies), 3)

	if m, ok := edp_expect_body(t, &res, f_lin, "linear_pattern"); ok {
		edp_expect_rel(t, m.volume_mm3, 4.0 * EDP_PATTERN_CUBE_VOL, EDP_INSTANCE_REL_TOL, "linear_pattern volume (4x)")
	}
	if m, ok := edp_expect_body(t, &res, f_circ, "circular_pattern"); ok {
		edp_expect_rel(t, m.volume_mm3, 6.0 * EDP_PATTERN_CUBE_VOL, EDP_INSTANCE_REL_TOL, "circular_pattern volume (6x)")
	}
	if m, ok := edp_expect_body(t, &res, f_mir, "mirror"); ok {
		// A mirror keeps the source and adds its reflection, so an off-plane source doubles; every
		// copy stays positively (outward) wound.
		edp_expect_rel(t, m.volume_mm3, 2.0 * EDP_PATTERN_CUBE_VOL, EDP_INSTANCE_REL_TOL, "mirror volume (original + reflection)")
	}

	want_total := (4.0 + 6.0 + 2.0) * EDP_PATTERN_CUBE_VOL
	edp_expect_rel(t, res.total_vol, want_total, EDP_INSTANCE_REL_TOL, "patterns total volume")
}

@(test)
test_eval_doc_patterns_and_mirror_volume :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	edp_case_patterns(t, alloc)

	edp_expect_no_leaks(t, &tracker, "patterns_and_mirror")
}

// ---------------------------------------------------------------------------------------------
// 3. Chained DAG: Box -> Boolean_Subtract(Cylinder), plus standalone Fillet / Chamfer / Shell.
// ---------------------------------------------------------------------------------------------
edp_case_chain :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "edp_chain", allocator = alloc)
	defer ir.document_destroy(&doc)
	doc.tolerance.chordal_mm = EDP_CHORDAL_MM

	// Through hole: r = 5, h = 60 so it overhangs the 40 mm block on both Z faces.
	f_base := ir.document_add_feature(&doc, "edp_base", .Box, {40, 40, 40, 0, 0, 0})
	f_hole := ir.document_add_feature(&doc, "edp_hole", .Cylinder, {5, 60, 20, 20, -10, 0})
	f_cut := ir.document_add_feature(&doc, "edp_cut", .Boolean_Subtract, {}, {f_base, f_hole})

	// Standalone trims: all-edge fillet, all-edge chamfer, and an open-top shell.
	f_fillet := ir.document_add_feature(&doc, "edp_fillet", .Fillet, {30, 30, 30, 3, 0, 0})
	f_chamfer := ir.document_add_feature(&doc, "edp_chamfer", .Chamfer, {20, 20, 20, 2, 50, 0})
	f_shell := ir.document_add_feature(&doc, "edp_shell", .Shell, {50, 50, 50, 2, 1, 0})

	res, err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		testing.expectf(t, false, "chain: %s", err.message)
		return
	}
	// The box and the hole cylinder were consumed by the boolean, leaving four live bodies.
	testing.expect_value(t, len(res.bodies), 4)

	raw_box := 40.0 * 40.0 * 40.0
	bore_vol := math.PI * 5.0 * 5.0 * 40.0

	if m, ok := edp_expect_body(t, &res, f_cut, "boolean_subtract"); ok {
		// Removing a 5 mm bore keeps ~95% of the block.
		edp_expect_shrunk(t, m, raw_box, 0.9, "boolean_subtract")
		edp_expect_rel(t, m.volume_mm3, raw_box - bore_vol, EDP_CHAIN_REL_TOL, "boolean_subtract volume (block minus bore)")
	}
	if m, ok := edp_expect_body(t, &res, f_fillet, "fillet"); ok {
		// Twelve edge prisms plus eight corner octants: a few percent of the cube.
		edp_expect_shrunk(t, m, 30.0 * 30.0 * 30.0, 0.9, "fillet")
	}
	if m, ok := edp_expect_body(t, &res, f_chamfer, "chamfer"); ok {
		edp_expect_shrunk(t, m, 20.0 * 20.0 * 20.0, 0.9, "chamfer")
	}
	if m, ok := edp_expect_body(t, &res, f_shell, "shell"); ok {
		// Open-top shelling hollows the body out, so it keeps well under half of the raw cube but
		// must still be a real wall (2 mm of 50 mm leaves a shell, not a sliver).
		edp_expect_shrunk(t, m, 50.0 * 50.0 * 50.0, 0.1, "shell")
	}

	sum := 0.0
	for &b in res.bodies {
		sum += b.mesh_data.volume_mm3
	}
	edp_expect_rel(t, res.total_vol, sum, EDP_EXACT_REL_TOL, "chain total volume vs body sum")
}

@(test)
test_eval_doc_fillet_chamfer_shell_csg_chain :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	edp_case_chain(t, alloc)

	edp_expect_no_leaks(t, &tracker, "fillet_chamfer_shell_csg_chain")
}

// ---------------------------------------------------------------------------------------------
// 4. Typed error guards: bad parameters and broken dependencies must fail loudly, not silently.
// ---------------------------------------------------------------------------------------------

// Builds a throwaway document with `build`, evaluates it, and asserts the evaluator returned the
// expected typed error with an actionable message. Owns every defer of the failing case.
edp_expect_build_error :: proc(
	t: ^testing.T,
	alloc: mem.Allocator,
	what: string,
	want_kind: ir.Error_Kind,
	build: proc(doc: ^ir.Document),
) {
	doc: ir.Document
	ir.document_init(&doc, "edp_error_guard", allocator = alloc)
	defer ir.document_destroy(&doc)

	build(&doc)

	res, err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)

	testing.expectf(
		t,
		err.kind != .None,
		"%s: expected a typed Eval_Error, got kind %v (%d bodies)",
		what,
		err.kind,
		len(res.bodies),
	)
	testing.expectf(
		t,
		err.kind == want_kind,
		"%s: expected error kind %v, got %v",
		what,
		want_kind,
		err.kind,
	)
	// The message must name the failure well enough to act on (never empty, never a bare code).
	testing.expectf(t, len(err.message) > 0, "%s: error must carry a descriptive message", what)
	// A rejected document must not hand back a half-built result.
	testing.expectf(t, len(res.bodies) == 0, "%s: rejected document must not return bodies", what)
}

edp_case_error_guards :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Zero box dimension: `make_box` must reject it before a degenerate mesh exists.
	edp_expect_build_error(
		t,
		alloc,
		"box with a zero dimension",
		.Param_Out_Of_Range,
		proc(doc: ^ir.Document) {
			ir.document_add_feature(doc, "edp_zero_box", .Box, {0, 10, 10, 0, 0, 0})
		},
	)
	// Negative box dimension.
	edp_expect_build_error(
		t,
		alloc,
		"box with a negative dimension",
		.Param_Out_Of_Range,
		proc(doc: ^ir.Document) {
			ir.document_add_feature(doc, "edp_negative_box", .Box, {-5, 10, 10, 0, 0, 0})
		},
	)
	// Zero cylinder radius (a zero-volume solid is not a solid).
	edp_expect_build_error(
		t,
		alloc,
		"cylinder with a zero radius",
		.Param_Out_Of_Range,
		proc(doc: ^ir.Document) {
			ir.document_add_feature(doc, "edp_zero_cylinder", .Cylinder, {0, 10, 0, 0, 0, 0})
		},
	)
	// Fillet radius that eats more than half the smallest box dimension.
	edp_expect_build_error(
		t,
		alloc,
		"fillet radius above half the box dimension",
		.Param_Out_Of_Range,
		proc(doc: ^ir.Document) {
			ir.document_add_feature(doc, "edp_fat_fillet", .Fillet, {20, 20, 20, 12, 0, 0})
		},
	)
	// Missing dependency id: must be caught by span validation, not by a dangling body lookup.
	edp_expect_build_error(
		t,
		alloc,
		"mirror referencing an unknown feature id",
		.Topology_Invalid,
		proc(doc: ^ir.Document) {
			ir.document_add_feature(doc, "edp_missing_dep", .Mirror, {0, 0, 0, 1, 0, 0}, {ir.Feature_Id(0xDEAD_BEEF)})
		},
	)
	// Self-dependency: the feature names its own deterministic id, which the topological sort must
	// report as a cycle instead of evaluating it.
	edp_expect_build_error(
		t,
		alloc,
		"feature depending on itself",
		.Topology_Invalid,
		proc(doc: ^ir.Document) {
			self := ir.derive_feature_id(0, "edp_self_cut")
			ir.document_add_feature(doc, "edp_self_cut", .Mirror, {0, 0, 0, 1, 0, 0}, {self})
		},
	)
	// Boolean with a single operand.
	edp_expect_build_error(
		t,
		alloc,
		"boolean_subtract with one operand",
		.Topology_Invalid,
		proc(doc: ^ir.Document) {
			box := ir.document_add_feature(doc, "edp_lonely_box", .Box, {10, 10, 10, 0, 0, 0})
			ir.document_add_feature(doc, "edp_lonely_cut", .Boolean_Subtract, {}, {box})
		},
	)
	// Boolean reusing the same body twice.
	edp_expect_build_error(
		t,
		alloc,
		"boolean_subtract reusing one body twice",
		.Topology_Invalid,
		proc(doc: ^ir.Document) {
			box := ir.document_add_feature(doc, "edp_twice_box", .Box, {10, 10, 10, 0, 0, 0})
			ir.document_add_feature(doc, "edp_twice_cut", .Boolean_Subtract, {}, {box, box})
		},
	)
	// Pattern count outside the sanity bound, rejected while still an f64.
	edp_expect_build_error(
		t,
		alloc,
		"linear_pattern count above the repetition cap",
		.Param_Out_Of_Range,
		proc(doc: ^ir.Document) {
			box := ir.document_add_feature(doc, "edp_overshoot_src", .Box, {4, 4, 4, 0, 0, 0})
			ir.document_add_feature(doc, "edp_overshoot", .Linear_Pattern, {10, 0, 0, 9000, 0, 0}, {box})
		},
	)
	// Feature kind the evaluator does not wire yet must still fail with a typed error.
	edp_expect_build_error(
		t,
		alloc,
		"feature kind with no evaluation branch",
		.Topology_Invalid,
		proc(doc: ^ir.Document) {
			ir.document_add_feature(doc, "edp_extrude_only", .Extrude, {10, 10, 10, 0, 0, 0})
		},
	)
}

@(test)
test_eval_doc_error_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	edp_case_error_guards(t, alloc)

	edp_expect_no_leaks(t, &tracker, "error_guards")
}
