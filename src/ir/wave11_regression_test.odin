package ir

import "core:testing"

// Wave 11 regression: a non-matching provenance entry after .Deleted must NOT revive the dead id,
// whereas a matching feature_id + role_tag entry MUST revive it.
@(test)
test_selector_deleted_only_revived_by_matching_provenance :: proc(t: ^testing.T) {
	doc: Document
	document_init(&doc, "sel_recreate")
	defer document_destroy(&doc)

	f1 := document_add_feature(&doc, "base", .Extrude, {1, 0, 0, 0, 0, 0}, nil, 0)
	f2 := document_add_feature(&doc, "other", .Extrude, {1, 0, 0, 0, 0, 0}, nil, 0)
	eid := derive_entity_id(f1, ROLE_CAP_END, 0, 0)

	document_record_provenance(&doc, f1, .Created, .Face, eid, nil, ROLE_CAP_END)
	document_record_provenance(&doc, f1, .Deleted, .Face, eid, nil, ROLE_CAP_END)
	// Different feature/role touches the same Entity_Id; must not resurrect selector (f1, ROLE_CAP_END).
	document_record_provenance(&doc, f2, .Modified, .Face, eid, nil, ROLE_SIDE_WALL)

	sel := Selector{kind = .By_Provenance, feature_id = f1, role_tag = ROLE_CAP_END}
	ids1, err1 := document_resolve_selector(&doc, sel, context.allocator)
	defer delete(ids1, context.allocator)
	testing.expect_value(t, err1.kind, Error_Kind.Selector_Empty)
	testing.expect_value(t, len(ids1), 0)

	// Matching entry revives it cleanly.
	document_record_provenance(&doc, f1, .Created, .Face, eid, nil, ROLE_CAP_END)
	ids2, err2 := document_resolve_selector(&doc, sel, context.allocator)
	defer delete(ids2, context.allocator)
	testing.expect_value(t, err2.kind, Error_Kind.None)
	testing.expect_value(t, len(ids2), 1)
	testing.expect_value(t, ids2[0], eid)
}
