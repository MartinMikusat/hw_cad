package hwcad_text

import "core:mem"
import "core:strings"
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

@(test)
test_expression_values :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	src := `param "w" float 40
param "h" float 12
param "r" float 1.5
param "half_w" float $w/2 min=10 max=30 unit="mm"
feature "body" box p=$half_w,($h+2)*2,-$r
feature "ops" box p=2+3*4,(2+3)*4,10-3-2,24/6/2,-$w*0.5,-(-3)
feature "numbers" box p=1e-3*1000, +.25, 2E+2, --3, 1 + 2 * 3, 6/-2 sketch=0
`
	doc: ir.Document
	err := parse(src, &doc)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None { return }
	defer ir.document_destroy(&doc)
	testing.expect_value(t, doc.params[3].float_val, 20.0)
	testing.expect_value(t, doc.features[0].params, [6]f64{20, 28, -1.5, 0, 0, 0})
	testing.expect_value(t, doc.features[1].params, [6]f64{14, 20, 5, 2, -20, 3})
	testing.expect_value(t, doc.features[2].params, [6]f64{1, 0.25, 200, 3, 7, -3})
	testing.expect_value(t, doc.features[2].sketch, ir.Sketch_Id(0))

	dangling_doc: ir.Document
	dangling_err := parse(`feature "dangling" box p=1,2,3 sketch=4`, &dangling_doc)
	if dangling_err.kind == .None { ir.document_destroy(&dangling_doc) }
	testing.expect_value(t, dangling_err.kind, ir.Error_Kind.Topology_Invalid)

	numeric := format(&doc)
	defer delete(numeric)
	testing.expect(t, !strings.contains(numeric, "$"))
	copy_doc: ir.Document
	copy_err := parse(numeric, &copy_doc)
	testing.expect_value(t, copy_err.kind, ir.Error_Kind.None)
	if copy_err.kind != .None { return }
	defer ir.document_destroy(&copy_doc)
	for f, i in doc.features {
		testing.expect_value(t, copy_doc.features[i].params, f.params)
	}
}

@(test)
test_expression_errors :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	for bad in ([]string{
		`param "x" float 1/(2-2)`,
		`param "x" float $later/2`,
		`param "x" float 2 junk`,
		`param "x" float 1e+`,
		`feature "a" box p=1,2/(-1e-16),3`,
		`feature "a" box p=$w+$missing`,
		`feature "a" box p=($w+1`,
		`feature "a" box p=3)`,
		`feature "a" box p=1,2xyz`,
		`feature "a" box p=1 2`,
		`feature "a" box p=1,,3`,
		`feature "a" box p=1,`,
		`feature "a" box p=$`,
		`feature "a" box p=1e308*10`,
		`feature "a" box p=NaN`,
		`feature "a" box p=Inf`,
		`feature "a" box p=(((((((((((((((((((((((((((((((((1)))))))))))))))))))))))))))))))))`,
	}) {
		src := strings.concatenate({"param \"w\" float 4\n", bad}, context.temp_allocator)
		doc: ir.Document
		err := parse(src, &doc, alloc)
		if err.kind == .None { ir.document_destroy(&doc) }
		testing.expect(t, err.kind == .Parse_Failed, bad)
		testing.expect_value(t, err.line, u32(2))
		testing.expect(t, len(err.message) > 0, bad)
		testing.expect_value(t, len(tracker.allocation_map), 0)
	}
}

@(test)
test_expression_depth_limit :: proc(t: ^testing.T) {
	doc: ir.Document
	value, msg := eval_expr(&doc, "((((((((((((((((((((((((((((((((1))))))))))))))))))))))))))))))))")
	testing.expect_value(t, msg, "")
	testing.expect_value(t, value, 1.0)
}
