package ir

import "core:math"
import "core:mem"
import "core:testing"

// Role: Suite-local invariants for deterministic IR entity IDs, cache-key sensitivity,
//       RPN expression evaluation, and empty/safe document destruction.
// Wiring: Test-only (package ir); helpers own their defers so leak checks run after frees.

Idi_Build :: struct {
	base:  Feature_Id,
	lug:   Feature_Id,
	cut:   Feature_Id,
	root:  Node_Id,
	child: Node_Id,
}

Idi_Chain_Keys :: struct {
	base: u64,
	mid:  u64,
	cut:  u64,
}

idi_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, leak in track.allocation_map {
		testing.expectf(t, false, "idi leak: %v bytes at %v", leak.size, leak.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "idi bad free: %v at %v", entry.memory, entry.location)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

idi_build_document :: proc(doc: ^Document, name: string) -> Idi_Build {
	document_init(doc, name)
	document_add_param_float(doc, "idi_width", 40.0, 1.0, 1000.0, "mm")
	document_add_param_float(doc, "idi_height", 23.6, 1.0, 1000.0, "mm")
	document_add_param_float(doc, "idi_depth", 4.0, 0.1, 1000.0, "mm")
	base := document_add_feature(doc, "idi_base", .Box, {40, 23.6, 4, 0, 0, 0}, nil, 0, "", 7)
	lug := document_add_feature(doc, "idi_lug", .Extrude, {9, 7.5, 5.9, 0, 0, 0}, {base}, 0, "", 7)
	cut := document_add_feature(doc, "idi_cut", .Boolean_Subtract, {3, 3, 8, 0, 0, 0}, {base, lug}, 0, "", 7)
	root := document_add_node(doc, "idi_root", 0, base)
	child := document_add_node(doc, "idi_child", 1, cut)
	return Idi_Build{base = base, lug = lug, cut = cut, root = root, child = child}
}

idi_cache_key_of :: proc(doc: ^Document, id: Feature_Id) -> u64 {
	if idx, ok := document_find_feature(doc, id); ok {
		return doc.features[idx].cache_key
	}
	return 0
}

idi_chain_keys :: proc(base_kind: Feature_Kind, base_param0: f64, swap_deps: bool) -> Idi_Chain_Keys {
	doc: Document
	document_init(&doc, "idi_chain")
	defer document_destroy(&doc)

	base := document_add_feature(&doc, "idi_chain_base", base_kind, {base_param0, 10, 10, 0, 0, 0})
	mid := document_add_feature(&doc, "idi_chain_mid", .Extrude, {5, 5, 5, 0, 0, 0}, {base})
	deps: [2]Feature_Id
	if swap_deps {
		deps = {mid, base}
	} else {
		deps = {base, mid}
	}
	cut := document_add_feature(&doc, "idi_chain_cut", .Boolean_Subtract, {2, 2, 4, 0, 0, 0}, deps[:])
	return Idi_Chain_Keys{
		base = idi_cache_key_of(&doc, base),
		mid  = idi_cache_key_of(&doc, mid),
		cut  = idi_cache_key_of(&doc, cut),
	}
}

idi_eval_ops :: proc(doc: ^Document, ops: []Expr_Op) -> (f64, Eval_Error) {
	span := document_push_expr_ops(doc, ops)
	return document_eval_expr(doc, span)
}

idi_expect_eval :: proc(t: ^testing.T, doc: ^Document, ops: []Expr_Op, want: f64, what: string) {
	got, err := idi_eval_ops(doc, ops)
	testing.expectf(t, err.kind == Error_Kind.None, "%s: unexpected error '%s'", what, err.message)
	if err.kind != Error_Kind.None {
		return
	}
	testing.expectf(t, math.abs(got - want) <= 1e-12, "%s: got %.17g, want %.17g", what, got, want)
}

@(test)
test_idi_deterministic_entity_ids_and_cache_keys :: proc(t: ^testing.T) {
	prev_alloc := context.allocator
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	defer {
		idi_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	defer context.allocator = prev_alloc
	context.allocator = mem.tracking_allocator(&track)

	doc_a: Document
	doc_b: Document
	defer document_destroy(&doc_a)
	defer document_destroy(&doc_b)

	build_a := idi_build_document(&doc_a, "idi_doc")
	build_b := idi_build_document(&doc_b, "idi_doc")

	testing.expect(t, build_a.base != 0, "base Feature_Id must be non-zero")
	testing.expect(t, build_a.lug != 0, "lug Feature_Id must be non-zero")
	testing.expect(t, build_a.cut != 0, "cut Feature_Id must be non-zero")
	testing.expect(t, build_a.root != 0, "root Node_Id must be non-zero")
	testing.expect(t, build_a.child != 0, "child Node_Id must be non-zero")

	// Feature_Id is derived from (scope_id, authored_key), so both builds must agree.
	testing.expect_value(t, build_a.base, build_b.base)
	testing.expect_value(t, build_a.lug, build_b.lug)
	testing.expect_value(t, build_a.cut, build_b.cut)
	testing.expect_value(t, build_a.root, build_b.root)
	testing.expect_value(t, build_a.child, build_b.child)
	testing.expect_value(t, derive_feature_id(7, "idi_base"), build_a.base)
	testing.expect_value(t, derive_feature_id(7, "idi_lug"), build_a.lug)
	testing.expect_value(t, derive_feature_id(7, "idi_cut"), build_a.cut)

	// hash64_mix must agree bit-for-bit for identical Feature_Id inputs.
	testing.expect_value(t, hash64_mix(u64(build_a.base)), hash64_mix(u64(build_b.base)))
	testing.expect_value(t, hash64_mix(u64(build_a.lug)), hash64_mix(u64(build_b.lug)))
	testing.expect_value(t, hash64_mix(u64(build_a.cut)), hash64_mix(u64(build_b.cut)))
	testing.expect_value(t, hash64_mix(u64(build_a.root)), hash64_mix(u64(build_b.root)))
	testing.expect_value(t, hash64_mix(u64(build_a.child)), hash64_mix(u64(build_b.child)))

	// Every feature cache key and every dependency slot must match across builds.
	testing.expect_value(t, len(doc_a.features), len(doc_b.features))
	testing.expect_value(t, len(doc_a.feature_deps), len(doc_b.feature_deps))
	testing.expect_value(t, len(doc_a.nodes), len(doc_b.nodes))
	testing.expect_value(t, len(doc_a.params), len(doc_b.params))

	for i in 0 ..< min(len(doc_a.features), len(doc_b.features)) {
		testing.expect_value(t, doc_a.features[i].id, doc_b.features[i].id)
		testing.expect_value(t, doc_a.features[i].cache_key, doc_b.features[i].cache_key)
		testing.expect_value(t, doc_a.features[i].kind, doc_b.features[i].kind)
	}
	for i in 0 ..< min(len(doc_a.feature_deps), len(doc_b.feature_deps)) {
		testing.expect_value(t, doc_a.feature_deps[i], doc_b.feature_deps[i])
	}
	for i in 0 ..< min(len(doc_a.nodes), len(doc_b.nodes)) {
		testing.expect_value(t, doc_a.nodes[i].id, doc_b.nodes[i].id)
		testing.expect_value(t, doc_a.nodes[i].body_feature, doc_b.nodes[i].body_feature)
	}

	testing.expect_value(t, document_validate_spans(&doc_a).kind, Error_Kind.None)
	testing.expect_value(t, document_validate_spans(&doc_b).kind, Error_Kind.None)
}

@(test)
test_idi_cache_key_sensitivity :: proc(t: ^testing.T) {
	prev_alloc := context.allocator
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	defer {
		idi_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	defer context.allocator = prev_alloc
	context.allocator = mem.tracking_allocator(&track)

	baseline := idi_chain_keys(.Box, 40.0, false)
	repeat := idi_chain_keys(.Box, 40.0, false)
	testing.expect_value(t, baseline.base, repeat.base)
	testing.expect_value(t, baseline.mid, repeat.mid)
	testing.expect_value(t, baseline.cut, repeat.cut)

	// Changing one numeric payload value must change the feature's own key and every downstream key.
	param_changed := idi_chain_keys(.Box, 41.0, false)
	testing.expect(t, param_changed.base != baseline.base, "param value change must alter base cache_key")
	testing.expect(t, param_changed.mid != baseline.mid, "param value change must propagate to dependent cache_key")
	testing.expect(t, param_changed.cut != baseline.cut, "param value change must reach downstream cache_key")

	// Changing a feature kind must change that key and all dependent cache keys.
	kind_changed := idi_chain_keys(.Cylinder, 40.0, false)
	testing.expect(t, kind_changed.base != baseline.base, "feature kind change must alter base cache_key")
	testing.expect(t, kind_changed.mid != baseline.mid, "feature kind change must propagate to dependent cache_key")
	testing.expect(t, kind_changed.cut != baseline.cut, "feature kind change must reach downstream cache_key")

	// Reordering dependency references must change only the dependent feature's cache key.
	order_changed := idi_chain_keys(.Box, 40.0, true)
	testing.expect_value(t, order_changed.base, baseline.base)
	testing.expect_value(t, order_changed.mid, baseline.mid)
	testing.expect(t, order_changed.cut != baseline.cut, "dependency order change must alter downstream cache_key")
}

@(test)
test_idi_expr_eval_arithmetic_and_trig :: proc(t: ^testing.T) {
	prev_alloc := context.allocator
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	defer {
		idi_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	defer context.allocator = prev_alloc
	context.allocator = mem.tracking_allocator(&track)

	doc: Document
	document_init(&doc, "idi_expr")
	defer document_destroy(&doc)

	p_width, param_err := document_add_param_float(&doc, "idi_expr_width", 40.0, 1.0, 1000.0, "mm")
	testing.expect_value(t, param_err.kind, Error_Kind.None)

	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 2.0},
		{kind = .Push_Lit, lit = 3.0},
		{kind = .Add},
	}, 5.0, "add")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 7.0},
		{kind = .Push_Lit, lit = 2.5},
		{kind = .Sub},
	}, 4.5, "sub")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 4.0},
		{kind = .Push_Lit, lit = 2.5},
		{kind = .Mul},
	}, 10.0, "mul")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 9.0},
		{kind = .Push_Lit, lit = 4.0},
		{kind = .Div},
	}, 2.25, "div")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 3.5},
		{kind = .Neg},
	}, -3.5, "neg")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = -4.25},
		{kind = .Abs},
	}, 4.25, "abs")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 2.0},
		{kind = .Push_Lit, lit = 5.0},
		{kind = .Min},
	}, 2.0, "min")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 2.0},
		{kind = .Push_Lit, lit = 5.0},
		{kind = .Max},
	}, 5.0, "max")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 9.0},
		{kind = .Sqrt},
	}, 3.0, "sqrt")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Param, param_id = p_width},
		{kind = .Push_Lit, lit = 2.0},
		{kind = .Div},
	}, 20.0, "param div")

	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 0.0},
		{kind = .Sin},
	}, 0.0, "sin zero")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = math.PI * 0.5},
		{kind = .Sin},
	}, math.sin(math.PI * 0.5), "sin half pi")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 0.0},
		{kind = .Cos},
	}, 1.0, "cos zero")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = math.PI},
		{kind = .Cos},
	}, math.cos(math.PI), "cos pi")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 0.0},
		{kind = .Tan},
	}, 0.0, "tan zero")
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = math.PI * 0.25},
		{kind = .Tan},
	}, math.tan(math.PI * 0.25), "tan quarter pi")

	// Divide-by-zero guard: must return Expr_Invalid instead of Inf/NaN.
	_, div_zero_err := idi_eval_ops(&doc, {
		{kind = .Push_Lit, lit = 1.0},
		{kind = .Push_Lit, lit = 0.0},
		{kind = .Div},
	})
	testing.expect_value(t, div_zero_err.kind, Error_Kind.Expr_Invalid)

	// Negative sqrt guard: must return Expr_Invalid.
	_, neg_sqrt_err := idi_eval_ops(&doc, {
		{kind = .Push_Lit, lit = -1.0},
		{kind = .Sqrt},
	})
	testing.expect_value(t, neg_sqrt_err.kind, Error_Kind.Expr_Invalid)

	// Boundary: sqrt(0) remains a valid finite result.
	idi_expect_eval(t, &doc, {
		{kind = .Push_Lit, lit = 0.0},
		{kind = .Sqrt},
	}, 0.0, "sqrt zero")
}

@(test)
test_idi_document_destroy_empty_safe :: proc(t: ^testing.T) {
	prev_alloc := context.allocator
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	defer {
		idi_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	defer context.allocator = prev_alloc
	context.allocator = mem.tracking_allocator(&track)

	// A zero-initialized Document has nil allocators on every dynamic array; destroy must skip them.
	zeroed: Document
	document_destroy(&zeroed)
	document_destroy(&zeroed)
	testing.expect_value(t, zeroed.name, "")
	testing.expect_value(t, len(zeroed.params), 0)
	testing.expect_value(t, len(zeroed.features), 0)
	testing.expect_value(t, len(zeroed.nodes), 0)

	// A freshly initialized, empty Document must release all its allocations and accept a second destroy.
	empty: Document
	document_init(&empty, "idi_empty")
	testing.expect_value(t, empty.tolerance.linear_mm, DEFAULT_TOLERANCE.linear_mm)
	testing.expect_value(t, len(empty.features), 0)
	document_destroy(&empty)
	document_destroy(&empty)
	testing.expect_value(t, len(empty.features), 0)
	testing.expect_value(t, len(empty.nodes), 0)
}
