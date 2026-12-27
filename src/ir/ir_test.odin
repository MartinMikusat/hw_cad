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
