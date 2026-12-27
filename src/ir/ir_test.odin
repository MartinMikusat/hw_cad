package ir

import "core:testing"

@(test)
test_deterministic_ids_and_cache_keys :: proc(t: ^testing.T) {
	id_a := derive_feature_id(0, "wall_cleat_base")
	id_b := derive_feature_id(0, "wall_cleat_base")
	id_c := derive_feature_id(0, "wall_cleat_lug")
	testing.expect_value(t, id_a, id_b)
	testing.expect(t, id_a != id_c, "distinct feature labels must produce distinct IDs")

	e1 := derive_entity_id(id_a, ROLE_CAP_END, 1, 0)
	e2 := derive_entity_id(id_a, ROLE_CAP_END, 1, 0)
	e3 := derive_entity_id(id_a, ROLE_CAP_END, 1, 1)
	testing.expect_value(t, e1, e2)
	testing.expect(t, e1 != e3, "split occurrence index must disambiguate Entity_Id")

	h_pos := hash64_f64(HASH_TAG_CACHE, +0.0)
	h_neg := hash64_f64(HASH_TAG_CACHE, -0.0)
	testing.expect_value(t, h_pos, h_neg)
}

@(test)
test_param_bounds_and_rpn_eval :: proc(t: ^testing.T) {
	doc: Document
	document_init(&doc, "test_params")
	defer document_destroy(&doc)

	p_w, err := document_add_param_float(&doc, "width", 40.0, 10.0, 100.0, "mm")
	testing.expect_value(t, err.kind, Error_Kind.None)

	_, err_bad := document_add_param_float(&doc, "too_small", 2.0, 10.0, 100.0, "mm")
	testing.expect_value(t, err_bad.kind, Error_Kind.Param_Out_Of_Range)

	span := document_push_expr_ops(&doc, {
		{kind = .Push_Param, param_id = p_w},
		{kind = .Push_Lit, lit = 2.0},
		{kind = .Div},
		{kind = .Push_Lit, lit = 3.5},
		{kind = .Add},
	})
	val, eval_err := document_eval_expr(&doc, span)
	testing.expect_value(t, eval_err.kind, Error_Kind.None)
	testing.expect_value(t, val, 23.5)
}

@(test)
test_param_bounds_reject_non_finite_and_duplicates :: proc(t: ^testing.T) {
	doc: Document
	document_init(&doc, "test_param_guards")
	defer document_destroy(&doc)

	// Runtime-derived +Inf (not a compile-time constant fold).
	huge := f64(1e308)
	inf := huge * 10.0
	testing.expect(t, inf > huge, "test must build +Inf at runtime")

	_, err_inf_val := document_add_param_float(&doc, "inf_val", inf)
	testing.expect_value(t, err_inf_val.kind, Error_Kind.Param_Out_Of_Range)

	_, err_inf_max := document_add_param_float(&doc, "inf_max", 5.0, 0.0, inf)
	testing.expect_value(t, err_inf_max.kind, Error_Kind.Param_Out_Of_Range)

	_, err_inf_min := document_add_param_float(&doc, "inf_min", 5.0, -inf, 10.0)
	testing.expect_value(t, err_inf_min.kind, Error_Kind.Param_Out_Of_Range)

	_, err_swapped := document_add_param_float(&doc, "swapped", 5.0, 20.0, 10.0)
	testing.expect_value(t, err_swapped.kind, Error_Kind.Param_Out_Of_Range)

	_, err_first := document_add_param_float(&doc, "dup", 5.0, 0.0, 10.0)
	testing.expect_value(t, err_first.kind, Error_Kind.None)
	_, err_dup := document_add_param_float(&doc, "dup", 6.0, 0.0, 10.0)
	testing.expect_value(t, err_dup.kind, Error_Kind.Param_Out_Of_Range)
	testing.expect_value(t, len(doc.params), 1)
}

@(test)
test_rpn_eval_rejects_non_finite :: proc(t: ^testing.T) {
	doc: Document
	document_init(&doc, "test_rpn_guards")
	defer document_destroy(&doc)

	huge := f64(1e308)
	inf := huge * 10.0

	span_lit := document_push_expr_ops(&doc, {
		{kind = .Push_Lit, lit = inf},
	})
	_, err_lit := document_eval_expr(&doc, span_lit)
	testing.expect_value(t, err_lit.kind, Error_Kind.Expr_Invalid)

	span_mul := document_push_expr_ops(&doc, {
		{kind = .Push_Lit, lit = huge},
		{kind = .Push_Lit, lit = huge},
		{kind = .Mul},
	})
	_, err_mul := document_eval_expr(&doc, span_mul)
	testing.expect_value(t, err_mul.kind, Error_Kind.Expr_Invalid)

	span_ok := document_push_expr_ops(&doc, {
		{kind = .Push_Lit, lit = 9.0},
		{kind = .Push_Lit, lit = 3.0},
		{kind = .Div},
	})
	val, err_ok := document_eval_expr(&doc, span_ok)
	testing.expect_value(t, err_ok.kind, Error_Kind.None)
	testing.expect_value(t, val, 3.0)
}

@(test)
test_validate_spans_tolerance_and_dep_guards :: proc(t: ^testing.T) {
	// Zero/negative tolerance must be rejected instead of producing silently degenerate geometry.
	bad_tol: Document
	document_init(&bad_tol, "bad_tol", Tolerance_Config{linear_mm = 0, angular_rad = 1e-6, chordal_mm = 0.05, polygon_scale_inv = 1_000_000})
	defer document_destroy(&bad_tol)
	testing.expect_value(t, document_validate_spans(&bad_tol).kind, Error_Kind.Topology_Invalid)

	bad_scale: Document
	document_init(&bad_scale, "bad_scale", Tolerance_Config{linear_mm = 1e-4, angular_rad = 1e-6, chordal_mm = 0.05, polygon_scale_inv = 0})
	defer document_destroy(&bad_scale)
	testing.expect_value(t, document_validate_spans(&bad_scale).kind, Error_Kind.Topology_Invalid)

	// Zero / dangling feature dependency must be reported, not hashed away.
	doc: Document
	document_init(&doc, "dep_guards")
	defer document_destroy(&doc)
	f_base := document_add_feature(&doc, "base", .Box, {10, 10, 10, 0, 0, 0})
	testing.expect(t, f_base != 0, "base feature must be recorded")
	document_add_feature(&doc, "dangling", .Boolean_Union, {}, {Feature_Id(0xDEAD_BEEF)})
	testing.expect_value(t, document_validate_spans(&doc).kind, Error_Kind.Topology_Invalid)

	doc2: Document
	document_init(&doc2, "dep_zero")
	defer document_destroy(&doc2)
	document_add_feature(&doc2, "base", .Box, {10, 10, 10, 0, 0, 0})
	document_add_feature(&doc2, "zero_dep", .Boolean_Union, {}, {Feature_Id(0)})
	testing.expect_value(t, document_validate_spans(&doc2).kind, Error_Kind.Topology_Invalid)

	// A well-formed document still validates, including a resolvable dependency chain.
	doc3: Document
	document_init(&doc3, "dep_ok")
	defer document_destroy(&doc3)
	f_ok := document_add_feature(&doc3, "base", .Box, {10, 10, 10, 0, 0, 0})
	document_add_feature(&doc3, "child", .Boolean_Union, {}, {f_ok})
	testing.expect_value(t, document_validate_spans(&doc3).kind, Error_Kind.None)
}

@(test)
test_provenance_and_selector_resolution :: proc(t: ^testing.T) {
	doc: Document
	document_init(&doc, "cleat_doc")
	defer document_destroy(&doc)

	f1 := document_add_feature(&doc, "base", .Box, {40, 23.6, 4, 0, 0, 0})
	f2 := document_add_feature(&doc, "lug_l", .Extrude, {9, 7.5, 5.9, 0, 0, 0}, {f1})
	testing.expect(t, f1 != f2, "features must have distinct ids")

	cap_id := derive_entity_id(f1, ROLE_CAP_END, 0, 0)
	wall0 := derive_entity_id(f1, ROLE_SIDE_WALL, 0, 0)
	wall1 := derive_entity_id(f1, ROLE_SIDE_WALL, 0, 1)
	document_record_provenance(&doc, f1, .Created, .Face, cap_id, nil, ROLE_CAP_END)
	document_record_provenance(&doc, f1, .Created, .Face, wall0, nil, ROLE_SIDE_WALL)
	document_record_provenance(&doc, f1, .Created, .Face, wall1, nil, ROLE_SIDE_WALL)

	sel_one, err_one := document_resolve_selector(&doc, Selector{
		kind       = .By_Provenance,
		feature_id = f1,
		role_tag   = ROLE_CAP_END,
		expect_one = true,
	})
	testing.expect_value(t, err_one.kind, Error_Kind.None)
	testing.expect_value(t, len(sel_one), 1)
	testing.expect_value(t, sel_one[0], cap_id)

	_, err_ambig := document_resolve_selector(&doc, Selector{
		kind       = .By_Provenance,
		feature_id = f1,
		role_tag   = ROLE_SIDE_WALL,
		expect_one = true,
	})
	testing.expect_value(t, err_ambig.kind, Error_Kind.Selector_Ambiguous)
	testing.expect_value(t, document_validate_spans(&doc).kind, Error_Kind.None)
}
