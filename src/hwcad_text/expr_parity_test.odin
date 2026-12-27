package hwcad_text

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"

// Role: Parity + adversarial guard tests for the .hwcad text parser, `$param` substitution,
//       recursive-descent expression evaluator, and format -> parse round-trip.
// Wiring: Owns its own `core:mem` Tracking_Allocator checks; every helper (htp_*) releases what it
//         allocates before returning so the outer test proc sees a zero-leak snapshot.

// Zero-leak gate. Must be called from the outer @(test) proc AFTER the helper procs (which own all
// `defer` cleanups) have returned.
htp_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

htp_expect_f64_eq :: proc(t: ^testing.T, got, want: f64, label: string) {
	if math.is_nan(want) || math.is_nan(got) {
		testing.expectf(t, math.is_nan(got) && math.is_nan(want), "%s: got %v want unset (NaN)", label, got)
		return
	}
	testing.expectf(t, abs(got - want) < 1e-12, "%s: got %v want %v", label, got, want)
}

// Bounds-checked view of one feature's dependency ids (never panics on a malformed span).
htp_dep_span :: proc(doc: ^ir.Document, feature_index: int) -> []ir.Feature_Id {
	if feature_index < 0 || feature_index >= len(doc.features) {
		return nil
	}
	deps := doc.features[feature_index].deps
	lo := int(deps.offset)
	hi := lo + int(deps.count)
	if lo < 0 || hi < lo || hi > len(doc.feature_deps) {
		return nil
	}
	return doc.feature_deps[lo:hi]
}

// `((((1))))`-style source used to probe the evaluator's 32-level nesting guard.
htp_nested_parens :: proc(depth: int, allocator: mem.Allocator) -> string {
	b := strings.builder_make(allocator)
	for _ in 0..<depth {
		strings.write_byte(&b, '(')
	}
	strings.write_byte(&b, '1')
	for _ in 0..<depth {
		strings.write_byte(&b, ')')
	}
	return strings.to_string(b)
}

// ---------------------------------------------------------------------------------------------
// 1. Arithmetic precedence, unary minus, float literals, and chained derived `$param` values.
// ---------------------------------------------------------------------------------------------

htp_check_arithmetic :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	src := `# derived-parameter chain: precedence, nesting, unary minus, float literals
doc "arith_chain"
tolerance linear=0.0001 angular=1e-06 chordal=0.05 scale=1000000
param "w" float 40
param "wall" float 2.5
param "inner" float $w - 2 * $wall
param "half" float -($inner / 2)
param "mix" float 2 + 3 * 4 - 6 / 3
param "frac" float .5 * 2 + 1e-3 * 1000
feature "body" box p=$inner, $half, ($w - $wall) / 2, 0, 0, 0 sketch=0
`
	doc: ir.Document
	err := parse(src, &doc, alloc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	defer ir.document_destroy(&doc)

	testing.expect_value(t, doc.name, "arith_chain")
	testing.expect_value(t, len(doc.params), 6)
	if len(doc.params) != 6 || len(doc.features) != 1 {
		return
	}

	// Derived values resolve left-to-right against already-declared params only.
	htp_expect_f64_eq(t, doc.params[0].float_val, 40.0, "w")
	htp_expect_f64_eq(t, doc.params[1].float_val, 2.5, "wall")
	htp_expect_f64_eq(t, doc.params[2].float_val, 35.0, "inner = w - 2*wall")
	htp_expect_f64_eq(t, doc.params[3].float_val, -17.5, "half = -(inner/2)")
	htp_expect_f64_eq(t, doc.params[4].float_val, 12.0, "mix = 2+3*4-6/3")
	htp_expect_f64_eq(t, doc.params[5].float_val, 2.0, "frac = .5*2 + 1e-3*1000")

	// Same chain substituted into a feature argument list, including a parenthesised quotient.
	htp_expect_f64_eq(t, doc.features[0].params[0], 35.0, "feature arg inner")
	htp_expect_f64_eq(t, doc.features[0].params[1], -17.5, "feature arg half")
	htp_expect_f64_eq(t, doc.features[0].params[2], 18.75, "feature arg (w-wall)/2")
	htp_expect_f64_eq(t, doc.features[0].params[3], 0.0, "feature arg pad0")
	htp_expect_f64_eq(t, doc.features[0].params[4], 0.0, "feature arg pad1")
	htp_expect_f64_eq(t, doc.features[0].params[5], 0.0, "feature arg pad2")

	// A pure expression does not depend on the document: the shared evaluator must agree.
	value, msg := eval_expr(&doc, "-(($w - $wall) * (2 + 1)) / 5")
	testing.expect_value(t, msg, "")
	htp_expect_f64_eq(t, value, -22.5, "eval_expr chain")
}

@(test)
test_hwcad_text_arithmetic_precedence_and_derived_params :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	htp_check_arithmetic(t, mem.tracking_allocator(&tracker))

	htp_expect_no_leaks(t, &tracker)
}

// ---------------------------------------------------------------------------------------------
// 2. Multi-feature document: format(doc) -> parse(src) must reproduce the whole document.
// ---------------------------------------------------------------------------------------------

htp_check_roundtrip :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	src := `doc "multi_rt"
tolerance linear=0.0005 angular=1e-06 chordal=0.02 scale=1000000
param "pw" float 40 min=10 max=200 unit="mm"
param "ph" float 12.5 min=1 max=50 unit="mm"
param "bore_r" float 5 unit="mm"
material "pla" color=0.9,0.91,0.89,1 density=1240 process="fdm"
feature "base" box p=$pw,$ph,6,0,0,0 sketch=0
feature "bore" cylinder p=$bore_r,10,0,0,0,0 sketch=0 deps="base"
feature "cut" boolean_subtract p=0,0,0,0,0,0 deps="base","bore"
feature "round" fillet p=1.5,0,0,0,0,0 sketch=0 deps="cut"
feature "row" linear_pattern p=3,20,0,0,0,0 sketch=0 deps="round"
node "root_inst" parent=0 feature="row" mat=0
`
	doc: ir.Document
	err := parse(src, &doc, alloc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	defer ir.document_destroy(&doc)

	// Shape of the authored document before the round-trip.
	testing.expect_value(t, doc.name, "multi_rt")
	testing.expect_value(t, len(doc.params), 3)
	testing.expect_value(t, len(doc.materials), 1)
	testing.expect_value(t, len(doc.features), 5)
	testing.expect_value(t, len(doc.nodes), 1)
	if len(doc.features) != 5 || len(doc.params) != 3 {
		return
	}
	expected_kinds := [5]ir.Feature_Kind{.Box, .Cylinder, .Boolean_Subtract, .Fillet, .Linear_Pattern}
	for want_kind, fi in expected_kinds {
		testing.expect_value(t, doc.features[fi].kind, want_kind)
	}
	testing.expect_value(t, len(htp_dep_span(&doc, 0)), 0)
	testing.expect_value(t, len(htp_dep_span(&doc, 1)), 1)
	testing.expect_value(t, len(htp_dep_span(&doc, 2)), 2)
	testing.expect_value(t, len(htp_dep_span(&doc, 3)), 1)
	testing.expect_value(t, len(htp_dep_span(&doc, 4)), 1)

	formatted := format(&doc, alloc)
	defer delete(formatted, alloc)
	testing.expect(t, len(formatted) > 0, "format must emit a document")
	testing.expect(t, !strings.contains(formatted, "$"), "format must inline $param substitution")

	doc2: ir.Document
	err2 := parse(formatted, &doc2, alloc)
	testing.expect_value(t, err2.kind, ir.Error_Kind.None)
	if err2.kind != .None {
		return
	}
	defer ir.document_destroy(&doc2)

	testing.expect_value(t, doc2.name, doc.name)
	htp_expect_f64_eq(t, doc2.tolerance.linear_mm, doc.tolerance.linear_mm, "tolerance linear")
	htp_expect_f64_eq(t, doc2.tolerance.angular_rad, doc.tolerance.angular_rad, "tolerance angular")
	htp_expect_f64_eq(t, doc2.tolerance.chordal_mm, doc.tolerance.chordal_mm, "tolerance chordal")
	testing.expect_value(t, doc2.tolerance.polygon_scale_inv, doc.tolerance.polygon_scale_inv)

	testing.expect_value(t, len(doc2.params), len(doc.params))
	for pi in 0..<min(len(doc.params), len(doc2.params)) {
		pa := doc.params[pi]
		pb := doc2.params[pi]
		testing.expect_value(t, pb.key, pa.key)
		testing.expect_value(t, pb.kind, pa.kind)
		htp_expect_f64_eq(t, pb.float_val, pa.float_val, "param value")
		htp_expect_f64_eq(t, pb.min_val, pa.min_val, "param min")
		htp_expect_f64_eq(t, pb.max_val, pa.max_val, "param max")
		testing.expect_value(t, pb.unit, pa.unit)
	}

	testing.expect_value(t, len(doc2.materials), len(doc.materials))
	for mi in 0..<min(len(doc.materials), len(doc2.materials)) {
		ma := doc.materials[mi]
		mb := doc2.materials[mi]
		testing.expect_value(t, mb.key, ma.key)
		testing.expect_value(t, mb.color_rgba, ma.color_rgba)
		htp_expect_f64_eq(t, mb.density_kg_m3, ma.density_kg_m3, "material density")
		testing.expect_value(t, mb.process_hint, ma.process_hint)
	}

	testing.expect_value(t, len(doc2.features), len(doc.features))
	for fi in 0..<min(len(doc.features), len(doc2.features)) {
		fa := doc.features[fi]
		fb := doc2.features[fi]
		testing.expect_value(t, fb.label, fa.label)
		testing.expect_value(t, fb.kind, fa.kind)
		testing.expect_value(t, fb.params, fa.params)
		testing.expect_value(t, fb.sketch, fa.sketch)
		testing.expect_value(t, fb.ref_path, fa.ref_path)
		testing.expect_value(t, fb.id, fa.id)
		testing.expect_value(t, fb.cache_key, fa.cache_key)
		deps_a := htp_dep_span(&doc, fi)
		deps_b := htp_dep_span(&doc2, fi)
		testing.expect_value(t, len(deps_b), len(deps_a))
		for di in 0..<min(len(deps_a), len(deps_b)) {
			testing.expect_value(t, deps_b[di], deps_a[di])
		}
	}

	testing.expect_value(t, len(doc2.nodes), len(doc.nodes))
	for ni in 0..<min(len(doc.nodes), len(doc2.nodes)) {
		na := doc.nodes[ni]
		nb := doc2.nodes[ni]
		testing.expect_value(t, nb.label, na.label)
		testing.expect_value(t, nb.parent, na.parent)
		testing.expect_value(t, nb.body_feature, na.body_feature)
		testing.expect_value(t, nb.material_idx, na.material_idx)
		testing.expect_value(t, nb.transform, na.transform)
	}
}

@(test)
test_hwcad_text_roundtrip_multi_feature_doc :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	htp_check_roundtrip(t, mem.tracking_allocator(&tracker))

	htp_expect_no_leaks(t, &tracker)
}

// ---------------------------------------------------------------------------------------------
// 3. Adversarial expression guards: every bad input must fail cleanly, with a reason, no leak.
// ---------------------------------------------------------------------------------------------

htp_check_adversarial :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	cases := []struct {
		src:  string,
		want: string,
	}{
		{`doc "div_zero"
param "x" float 10 / (5 - 5)
`, "division by zero"},
		{`doc "div_zero_arg"
feature "a" box p=10 / (5 - 5),1,2,0,0,0 sketch=0
`, "division by zero"},
		{`doc "tiny_denominator"
param "x" float 1 / -1e-16
`, "division by zero"},
		{`doc "empty_parens"
param "x" float ()
`, "expected a number"},
		{`doc "trailing"
param "x" float 1 + 2 junk
`, "trailing"},
		{`doc "unknown_param"
param "x" float $ghost + 1
`, "unknown parameter"},
		{`doc "unknown_param_arg"
feature "a" box p=$ghost,1,2,0,0,0 sketch=0
`, "unknown parameter"},
		{`doc "self_ref"
param "self" float $self + 1
`, "unknown parameter"},
		{`doc "forward_ref"
param "a" float $b + 1
param "b" float 2
`, "unknown parameter"},
	}

	for c in cases {
		bad_doc: ir.Document
		err := parse(c.src, &bad_doc, alloc)
		if err.kind == .None {
			ir.document_destroy(&bad_doc)
		}
		testing.expectf(t, err.kind != .None, "must reject: %q", c.src)
		testing.expectf(t, len(err.message) > 0, "must explain: %q", c.src)
		testing.expectf(t, strings.contains(err.message, c.want), "message %q must mention %q", err.message, c.want)
	}

	// Nesting guard: exactly the limit still evaluates, one level past it is rejected.
	deep_ok_src := strings.concatenate({
		"doc \"deep_ok\"\nparam \"v\" float ",
		htp_nested_parens(32, context.temp_allocator),
		"\n",
	}, context.temp_allocator)
	deep_ok: ir.Document
	deep_ok_err := parse(deep_ok_src, &deep_ok, alloc)
	testing.expect_value(t, deep_ok_err.kind, ir.Error_Kind.None)
	if deep_ok_err.kind == .None {
		htp_expect_f64_eq(t, deep_ok.params[0].float_val, 1.0, "32 nested parens")
		ir.document_destroy(&deep_ok)
	}

	deep_bad_src := strings.concatenate({
		"doc \"deep_bad\"\nparam \"v\" float ",
		htp_nested_parens(40, context.temp_allocator),
		"\n",
	}, context.temp_allocator)
	deep_bad: ir.Document
	deep_bad_err := parse(deep_bad_src, &deep_bad, alloc)
	testing.expect_value(t, deep_bad_err.kind, ir.Error_Kind.Parse_Failed)
	if deep_bad_err.kind == .None {
		ir.document_destroy(&deep_bad)
	}
	testing.expect(t, strings.contains(deep_bad_err.message, "nested"), "deep parens must name the nesting limit")

	// A parameter may not be used before it is declared, so a cycle cannot even be authored.
	cycle: ir.Document
	cycle_err := parse(`doc "cycle"
param "a" float $b
param "b" float $a
`, &cycle, alloc)
	testing.expect_value(t, cycle_err.kind, ir.Error_Kind.Parse_Failed)
	if cycle_err.kind == .None {
		ir.document_destroy(&cycle)
	}
	testing.expect_value(t, cycle_err.line, u32(2))

	// Direct evaluator probes: no document mutation, still a typed error string.
	for bad_expr in ([]string{
		"1 / (2 - 2)",
		"(((1)",
		"1)",
		"$",
		"()",
		"3 4",
		"-",
		"2 * * 3",
		"1e+",
	}) {
		empty: ir.Document
		_, expr_msg := eval_expr(&empty, bad_expr)
		testing.expectf(t, len(expr_msg) > 0, "eval_expr must reject %q", bad_expr)
	}
}

@(test)
test_hwcad_text_expression_adversarial_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	htp_check_adversarial(t, mem.tracking_allocator(&tracker))

	htp_expect_no_leaks(t, &tracker)
}

// ---------------------------------------------------------------------------------------------
// 4. Quoted-scalar escapes round-trip byte-exactly; malformed lines fail with actionable text.
// ---------------------------------------------------------------------------------------------

htp_check_escapes_and_malformed :: proc(t: ^testing.T, alloc: mem.Allocator) {
	defer free_all(context.temp_allocator)

	// Raw source: every escape below is the two-byte sequence the writer emits and the reader decodes.
	src := `doc "quote\"and\\back\nnew\ttab"
material "mat\"x\\y" color=0.4,0.5,0.6,1 density=1240 process="fdm\tfast\\ok"
feature "lab\"el" box p=1,2,3,0,0,0 sketch=0 ref="my file.step"
node "n\t1" parent=0 feature="lab\"el" mat=0
`
	doc: ir.Document
	err := parse(src, &doc, alloc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	defer ir.document_destroy(&doc)

	expect_name := "quote\"and\\back\nnew\ttab"
	expect_mat_key := "mat\"x\\y"
	expect_process := "fdm\tfast\\ok"
	expect_label := "lab\"el"
	expect_node := "n\t1"

	testing.expect_value(t, doc.name, expect_name)
	testing.expect_value(t, len(doc.materials), 1)
	testing.expect_value(t, len(doc.features), 1)
	testing.expect_value(t, len(doc.nodes), 1)
	if len(doc.materials) != 1 || len(doc.features) != 1 || len(doc.nodes) != 1 {
		return
	}
	testing.expect_value(t, doc.materials[0].key, expect_mat_key)
	testing.expect_value(t, doc.materials[0].process_hint, expect_process)
	testing.expect_value(t, doc.features[0].label, expect_label)
	testing.expect_value(t, doc.features[0].ref_path, "my file.step")
	testing.expect_value(t, doc.nodes[0].label, expect_node)

	// The formatter must re-escape so the decoded strings survive a second pass intact.
	formatted := format(&doc, alloc)
	defer delete(formatted, alloc)
	doc2: ir.Document
	err2 := parse(formatted, &doc2, alloc)
	testing.expect_value(t, err2.kind, ir.Error_Kind.None)
	if err2.kind != .None {
		return
	}
	defer ir.document_destroy(&doc2)

	testing.expect_value(t, doc2.name, expect_name)
	testing.expect_value(t, len(doc2.materials), 1)
	testing.expect_value(t, len(doc2.features), 1)
	testing.expect_value(t, len(doc2.nodes), 1)
	if len(doc2.materials) != 1 || len(doc2.features) != 1 || len(doc2.nodes) != 1 {
		return
	}
	testing.expect_value(t, doc2.materials[0].key, expect_mat_key)
	testing.expect_value(t, doc2.materials[0].process_hint, expect_process)
	testing.expect_value(t, doc2.features[0].label, expect_label)
	testing.expect_value(t, doc2.features[0].ref_path, "my file.step")
	testing.expect_value(t, doc2.nodes[0].label, expect_node)

	// Malformed documents: each must report a typed error whose message names the concrete fix.
	bad := []struct {
		src:  string,
		want: string,
	}{
		{`doc
`, "requires a name"},
		{`doc "a" extra
`, "unexpected field"},
		{`bogus "x"
`, "unknown directive"},
		{`feature "a box p=1,2,3
`, "requires label and kind"},
		{`doc "dup"
feature "a" box p=1,2,3,0,0,0 sketch=0
feature "a" cylinder p=1,2,3,0,0,0 sketch=0
`, "duplicate feature label"},
		{`doc "dup_param"
param "w" float 1
param "w" float 2
`, "already defined"},
		{`doc "bad_min"
param "w" float 1 min=
`, "invalid min bound"},
		{`doc "bad_color"
material "m" color=0.5,0.5,0.5
`, "requires r,g,b,a"},
		{`doc "bad_tol"
tolerance linear=0
`, "must be finite and > 0"},
		{`doc "bad_sketch"
feature "a" box p=1,2,3,0,0,0 sketch=abc
`, "invalid sketch index"},
		{`doc "bad_kind"
feature "a" gizmo p=1,2,3,0,0,0 sketch=0
`, "unknown feature kind"},
		{`doc "missing_dep"
feature "a" box p=1,2,3,0,0,0 sketch=0 deps="ghost"
`, "declare it first"},
	}

	for b in bad {
		bad_doc: ir.Document
		bad_err := parse(b.src, &bad_doc, alloc)
		if bad_err.kind == .None {
			ir.document_destroy(&bad_doc)
		}
		testing.expectf(t, bad_err.kind != .None, "must reject: %q", b.src)
		testing.expectf(t, len(bad_err.message) > 0, "must explain: %q", b.src)
		testing.expectf(t, strings.contains(bad_err.message, b.want), "message %q must mention %q", bad_err.message, b.want)
	}
}

@(test)
test_hwcad_text_escaping_and_malformed_lines :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	htp_check_escapes_and_malformed(t, mem.tracking_allocator(&tracker))

	htp_expect_no_leaks(t, &tracker)
}
