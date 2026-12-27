package brep

import "core:strings"
import "core:testing"
import p21 "hwcad:step_p21"

// Wave 15 regression: 63 BMP code units + pending high surrogate + BMP code unit inside \X2\...\X0\
// previously wrote runes[64] past the fixed [64]rune array and aborted.
@(test)
test_bom_unescape_x2_surrogate_boundary_no_panic :: proc(t: ^testing.T) {
	sb := strings.builder_make(context.temp_allocator)
	defer strings.builder_destroy(&sb)
	strings.write_string(&sb, "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('x.stp','',(''),(''),'','','');\nFILE_SCHEMA(('AP214_AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n#1=PRODUCT('p','\\X2\\")
	for _ in 0 ..< 63 {
		strings.write_string(&sb, "0041") // 'A'
	}
	strings.write_string(&sb, "D83D") // pending high surrogate
	strings.write_string(&sb, "0042") // BMP unit triggers 2 writes (U+FFFD + 'B')
	strings.write_string(&sb, "\\X0\\','',#90);\n#2=PRODUCT('root','root','',#90);\n#10=PRODUCT_DEFINITION_FORMATION('','',#1);\n#11=PRODUCT_DEFINITION_FORMATION('','',#2);\n#20=PRODUCT_DEFINITION('d','',#10,#90);\n#21=PRODUCT_DEFINITION('d','',#11,#90);\n#30=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#21,#20,$);\n#90=GEOMETRIC_REPRESENTATION_CONTEXT(3);\nENDSEC;\nEND-ISO-10303-21;\n")

	f: p21.File
	perr := p21.parse(transmute([]u8)strings.to_string(sb), &f, context.temp_allocator)
	testing.expect_value(t, perr.message, "")
	defer p21.file_destroy(&f)

	rep := build_step_bom(&f)
	defer bom_destroy(&rep)
	testing.expect_value(t, len(rep.entries), 1)
	testing.expectf(t, strings.has_prefix(rep.entries[0].part_name, `\X2\`), "overflowed \\X2\\ group must stay verbatim, got %q", rep.entries[0].part_name)
}

// Wave 15 regression: toolpath_layer_infill with caller-reused edge_scratch must match standalone call.
@(test)
test_toolpath_layer_infill_reused_edge_scratch_parity :: proc(t: ^testing.T) {
	outer := [][2]f64{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}}
	loops := [][][2]f64{outer}

	seg1 := make([dynamic]Toolpath_Segment, 0, 16)
	defer delete(seg1)
	cr1 := make([dynamic]f64, 0, 16)
	defer delete(cr1)
	len1, ok1 := toolpath_layer_infill(loops, 0, 2.0, &seg1, &cr1)
	testing.expect(t, ok1)

	seg2 := make([dynamic]Toolpath_Segment, 0, 16)
	defer delete(seg2)
	cr2 := make([dynamic]f64, 0, 16)
	defer delete(cr2)
	edges := make([dynamic]Toolpath_Sweep_Edge, 0, 16)
	defer delete(edges)
	len2, ok2 := toolpath_layer_infill(loops, 0, 2.0, &seg2, &cr2, &edges)
	testing.expect(t, ok2)
	testing.expect_value(t, len2, len1)
	testing.expect_value(t, len(seg2), len(seg1))
}
