package hwcad_text

import "core:mem"
import "core:testing"
import ir "hwcad:ir"

htr_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	if len(track.allocation_map) != 0 {
		testing.expectf(t, false, "expected 0 leaked allocations, got %d", len(track.allocation_map))
		for ptr, alloc in track.allocation_map {
			testing.expectf(t, false, "leaked %d bytes at %p", alloc.size, ptr)
		}
	}
	if len(track.bad_free_array) != 0 {
		testing.expectf(t, false, "expected 0 bad frees, got %d", len(track.bad_free_array))
		for bad in track.bad_free_array {
			testing.expectf(t, false, "bad free at %p (%v)", bad.memory, bad.location)
		}
	}
}

@(test)
test_htr_rounded_plate_extrude_transform_idempotent :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		htr_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	allocator := mem.tracking_allocator(&track)

	src := `# rounded mounting plate, parameterized
doc "rounded_plate"
tolerance linear=0.001 angular=1e-06 chordal=0.05 scale=1000000
param "stock_w" float 40 min=1 max=200 unit="mm"
param "stock_d" float 25 min=1 max=200 unit="mm"
param "stock_h" float 6 min=0.1 max=100 unit="mm"
param "corner_r" float 3 min=0.1 max=20 unit="mm"
param "hole_r_1" float 2.5 min=0.1 max=10 unit="mm"
feature "plate_profile" extrude p=$stock_w,$stock_d,0,0,$stock_h,0 sketch=0
feature "plate_orient" transform p=0,0,0,0,0,0 sketch=0 deps="plate_profile"
feature "mount_hole" cylinder p=2*$hole_r_1,0,$stock_h+2,0,0,0 sketch=0
feature "plate_bored" boolean_subtract deps="plate_orient","mount_hole"
node "plate_inst" parent=0 feature="plate_bored" mat=0
`

	doc1: ir.Document
	err1 := parse(src, &doc1, allocator)
	testing.expect_value(t, err1.kind, ir.Error_Kind.None)
	if err1.kind != ir.Error_Kind.None {
		testing.expectf(t, false, "initial parse failed: %s", err1.message)
		return
	}
	defer ir.document_destroy(&doc1)

	testing.expect_value(t, len(doc1.params), 5)
	testing.expect_value(t, len(doc1.features), 4)
	testing.expect_value(t, len(doc1.nodes), 1)
	testing.expect_value(t, doc1.features[0].kind, ir.Feature_Kind.Extrude)
	testing.expect_value(t, doc1.features[1].kind, ir.Feature_Kind.Transform)
	testing.expect_value(t, doc1.features[2].kind, ir.Feature_Kind.Cylinder)
	testing.expect_value(t, doc1.features[3].kind, ir.Feature_Kind.Boolean_Subtract)

	first := format(&doc1, allocator)
	defer delete(first, allocator)

	doc2: ir.Document
	err2 := parse(first, &doc2, allocator)
	testing.expect_value(t, err2.kind, ir.Error_Kind.None)
	if err2.kind != ir.Error_Kind.None {
		testing.expectf(t, false, "reparse of formatted document failed: %s", err2.message)
		return
	}
	defer ir.document_destroy(&doc2)

	second := format(&doc2, allocator)
	defer delete(second, allocator)

	testing.expect_value(t, len(doc2.params), len(doc1.params))
	testing.expect_value(t, len(doc2.features), len(doc1.features))
	testing.expect_value(t, len(doc2.nodes), len(doc1.nodes))
	testing.expectf(t, second == first, "second format must be byte-identical to first")
}

@(test)
test_htr_escaped_quotes_and_spaces :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		htr_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	allocator := mem.tracking_allocator(&track)

	src := `doc "round \"plate\" \\ assembly"
feature "plate \"outer\" \\ profile" extrude p=40,25,6,0,0,0 sketch=0
`
	expected_doc_name := `round "plate" \ assembly`
	expected_feature_label := `plate "outer" \ profile`

	doc1: ir.Document
	err1 := parse(src, &doc1, allocator)
	testing.expect_value(t, err1.kind, ir.Error_Kind.None)
	if err1.kind != ir.Error_Kind.None {
		testing.expectf(t, false, "initial parse failed: %s", err1.message)
		return
	}
	defer ir.document_destroy(&doc1)

	testing.expect_value(t, doc1.name, expected_doc_name)
	testing.expect_value(t, len(doc1.features), 1)
	testing.expect_value(t, doc1.features[0].label, expected_feature_label)

	formatted := format(&doc1, allocator)
	defer delete(formatted, allocator)

	doc2: ir.Document
	err2 := parse(formatted, &doc2, allocator)
	testing.expect_value(t, err2.kind, ir.Error_Kind.None)
	if err2.kind != ir.Error_Kind.None {
		testing.expectf(t, false, "reparse failed: %s", err2.message)
		return
	}
	defer ir.document_destroy(&doc2)

	testing.expect_value(t, doc2.name, expected_doc_name)
	testing.expect_value(t, len(doc2.features), 1)
	testing.expect_value(t, doc2.features[0].label, expected_feature_label)
}

@(test)
test_htr_comments_and_blank_lines :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		htr_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	allocator := mem.tracking_allocator(&track)

	clean := `doc "commented"
feature "base" box p=10,10,10,0,0,0 sketch=0
feature "boss" cylinder p=5,12,0,0,0,0 sketch=0
node "inst" parent=0 feature="boss" mat=0
`
	commented := `# leading full-line comment

   # indented full-line comment
doc "commented"

feature "base" box p=10,10,10,0,0,0 sketch=0

	
# comment before second feature
feature "boss" cylinder p=5,12,0,0,0,0 sketch=0

node "inst" parent=0 feature="boss" mat=0
# trailing full-line comment
`

	doc_clean: ir.Document
	err_clean := parse(clean, &doc_clean, allocator)
	testing.expect_value(t, err_clean.kind, ir.Error_Kind.None)
	if err_clean.kind != ir.Error_Kind.None {
		testing.expectf(t, false, "clean parse failed: %s", err_clean.message)
		return
	}
	defer ir.document_destroy(&doc_clean)

	doc_commented: ir.Document
	err_commented := parse(commented, &doc_commented, allocator)
	testing.expect_value(t, err_commented.kind, ir.Error_Kind.None)
	if err_commented.kind != ir.Error_Kind.None {
		testing.expectf(t, false, "commented parse failed: %s", err_commented.message)
		return
	}
	defer ir.document_destroy(&doc_commented)

	testing.expect_value(t, len(doc_commented.features), len(doc_clean.features))
	testing.expect_value(t, len(doc_commented.features), 2)
	testing.expect_value(t, len(doc_commented.nodes), len(doc_clean.nodes))
	testing.expect_value(t, doc_commented.name, doc_clean.name)
	for f, i in doc_commented.features {
		testing.expect_value(t, f.label, doc_clean.features[i].label)
		testing.expect_value(t, f.kind, doc_clean.features[i].kind)
	}

	formatted_clean := format(&doc_clean, allocator)
	defer delete(formatted_clean, allocator)
	formatted_commented := format(&doc_commented, allocator)
	defer delete(formatted_commented, allocator)
	testing.expectf(t, formatted_commented == formatted_clean, "comments and blank lines must not alter formatted output")
}

@(test)
test_htr_malformed_inputs_report_errors :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		htr_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	allocator := mem.tracking_allocator(&track)

	cases := [?]string{
		`feature "bad" noodle p=1,2,3,4,5,6 sketch=0`,
		`feature "bad" box sketch=0`,
		`param "bad" float NaN`,
		`doc "unterminated`,
	}

	for src, i in cases {
		doc: ir.Document
		err := parse(src, &doc, allocator)
		if err.kind == ir.Error_Kind.None {
			ir.document_destroy(&doc)
			testing.expectf(t, false, "case %d: expected a parse error for: %s", i, src)
			continue
		}
		testing.expectf(t, err.kind != ir.Error_Kind.None, "case %d: expected error kind != None", i)
		testing.expectf(t, len(err.message) > 0, "case %d: expected a non-empty error message", i)
	}
}
