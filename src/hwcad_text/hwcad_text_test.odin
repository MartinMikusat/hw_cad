package hwcad_text

import "core:testing"
import ir "hwcad:ir"

@(test)
test_hwcad_text_round_trip :: proc(t: ^testing.T) {
	src := `# Sample native hw_cad document
doc "bracket"
tolerance linear=0.0001 angular=1e-06 chordal=0.05 scale=1000000
param "width" float 40 min=10 max=100 unit="mm"
material "al_6061" color=0.75,0.77,0.8,1 density=2700 process="cnc"
feature "body" box p=40,25,6,0,0,0 sketch=0
feature "pocket" cylinder p=10,12,0,0,0,0 sketch=0 deps=body
node "bracket_inst" parent=0 feature="pocket" mat=0
`
	doc: ir.Document
	err := parse(src, &doc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	defer ir.document_destroy(&doc)

	testing.expect_value(t, doc.name, "bracket")
	testing.expect_value(t, len(doc.params), 1)
	testing.expect_value(t, len(doc.materials), 1)
	testing.expect_value(t, len(doc.features), 2)
	testing.expect_value(t, doc.features[1].deps.count, u32(1))
	testing.expect_value(t, len(doc.nodes), 1)

	formatted := format(&doc)
	defer delete(formatted)

	doc2: ir.Document
	err2 := parse(formatted, &doc2)
	testing.expect_value(t, err2.kind, ir.Error_Kind.None)
	defer ir.document_destroy(&doc2)

	testing.expect_value(t, doc2.name, doc.name)
	testing.expect_value(t, len(doc2.features), len(doc.features))
	testing.expect_value(t, doc2.features[0].id, doc.features[0].id)
	testing.expect_value(t, doc2.features[1].cache_key, doc.features[1].cache_key)
}

@(test)
test_hwcad_text_param_substitution :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	src := `doc "param_box"
param "w" float 45 min=10 max=100 unit="mm"
param "h" float 12 min=1 max=50 unit="mm"
feature "body" box p=$w,20,$h,0,0,0 sketch=0
`
	doc: ir.Document
	err := parse(src, &doc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	defer ir.document_destroy(&doc)
	testing.expect_value(t, doc.features[0].params[0], 45.0)
	testing.expect_value(t, doc.features[0].params[1], 20.0)
	testing.expect_value(t, doc.features[0].params[2], 12.0)

	bad_src := `doc "bad"
feature "body" box p=$missing,10,5,0,0,0 sketch=0
`
	bad_doc: ir.Document
	berr := parse(bad_src, &bad_doc)
	testing.expect(t, berr.kind != .None, "unknown $param must return typed error")
}
