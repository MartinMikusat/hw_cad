package brep

import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

import p21 "hwcad:step_p21"

// Role: Verify STEP assembly BOM aggregation, deterministic ordering, RFC-4180/Markdown escaping,
//       and that BOM_Report owns (and releases) every string it clones.
// Wiring: Drives build_step_bom + bom_format_* against synthetic Part-21 assemblies and, when the
//         gitignored corpus is present, the real Honda B16A1 engine assembly.

// Synthetic inline-4-ish assembly: 3x bolt, 1x bracket, 1x cover under one engine_block parent.
// `bolt` carries padded whitespace so the trim path is exercised; the parent PRODUCT is never a
// BOM line, only the 5 NAUO children are.
@(private = "file")
BOM_AGGREGATE_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('synthetic_bom_assembly.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP214_AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=PRODUCT('bolt','  bolt  ','',#90);
#2=PRODUCT('bracket','bracket','',#90);
#3=PRODUCT('cover','cover','',#90);
#4=PRODUCT('engine_block','engine_block','',#90);
#10=PRODUCT_DEFINITION_FORMATION('','',#1);
#11=PRODUCT_DEFINITION_FORMATION('','',#2);
#12=PRODUCT_DEFINITION_FORMATION('','',#3);
#13=PRODUCT_DEFINITION_FORMATION('','',#4);
#20=PRODUCT_DEFINITION('design','',#10,#90);
#21=PRODUCT_DEFINITION('design','',#11,#90);
#22=PRODUCT_DEFINITION('design','',#12,#90);
#23=PRODUCT_DEFINITION('design','',#13,#90);
#30=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#23,#20,$);
#31=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','','',#23,#20,$);
#32=NEXT_ASSEMBLY_USAGE_OCCURRENCE('3','','',#23,#20,$);
#33=NEXT_ASSEMBLY_USAGE_OCCURRENCE('4','','',#23,#21,$);
#34=NEXT_ASSEMBLY_USAGE_OCCURRENCE('5','','',#23,#22,$);
#90=GEOMETRIC_REPRESENTATION_CONTEXT(3);
ENDSEC;
END-ISO-10303-21;
`

// Names that force CSV quoting (comma + embedded double quotes) and Markdown cell escaping (pipe).
@(private = "file")
BOM_QUOTING_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('synthetic_bom_quoting.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP214_AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=PRODUCT('pan_screw','brass, "pan" head | M6','',#90);
#2=PRODUCT('plain','plain','',#90);
#3=PRODUCT('engine_block','engine_block','',#90);
#10=PRODUCT_DEFINITION_FORMATION('','',#1);
#11=PRODUCT_DEFINITION_FORMATION('','',#2);
#12=PRODUCT_DEFINITION_FORMATION('','',#3);
#20=PRODUCT_DEFINITION('design','',#10,#90);
#21=PRODUCT_DEFINITION('design','',#11,#90);
#22=PRODUCT_DEFINITION('design','',#12,#90);
#30=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#22,#20,$);
#31=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','','',#22,#21,$);
#90=GEOMETRIC_REPRESENTATION_CONTEXT(3);
ENDSEC;
END-ISO-10303-21;
`

@(private = "file")
bom_test_parse :: proc(t: ^testing.T, src: string, f: ^p21.File, allocator := context.allocator) -> bool {
	perr := p21.parse(transmute([]byte)src, f, allocator)
	if len(perr.message) != 0 {
		testing.expectf(t, false, "bom fixture parse failed at line %d: %s", perr.line, perr.message)
		return false
	}
	return true
}

@(private = "file")
bom_test_check_allocations :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

@(test)
test_bom_aggregate_and_sort :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	f: p21.File
	if !bom_test_parse(t, BOM_AGGREGATE_STEP, &f) {
		return
	}
	defer p21.file_destroy(&f)

	report := build_step_bom(&f, context.allocator)
	defer bom_destroy(&report)

	testing.expect_value(t, report.unique_parts, 3)
	testing.expect_value(t, report.total_instances, 5)
	if len(report.entries) != 3 {
		testing.expectf(t, false, "expected 3 BOM entries, got %d", len(report.entries))
		return
	}
	// qty desc first, then part_name asc: bolt(3) then bracket(1) then cover(1).
	testing.expect_value(t, report.entries[0].part_name, "bolt")
	testing.expect_value(t, report.entries[0].qty, 3)
	// First occurrence's related PRODUCT_DEFINITION id is preserved as provenance.
	testing.expect_value(t, report.entries[0].ref_id, u32(20))
	testing.expect_value(t, report.entries[1].part_name, "bracket")
	testing.expect_value(t, report.entries[1].qty, 1)
	testing.expect_value(t, report.entries[2].part_name, "cover")
	testing.expect_value(t, report.entries[2].qty, 1)
	testing.expect_value(t, report.entries[2].ref_id, u32(22))
}

@(test)
test_bom_csv_and_markdown_quoting :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	f: p21.File
	if !bom_test_parse(t, BOM_QUOTING_STEP, &f) {
		return
	}
	defer p21.file_destroy(&f)

	report := build_step_bom(&f, context.allocator)
	defer bom_destroy(&report)

	csv := bom_format_csv(&report, context.allocator)
	defer delete(csv, context.allocator)
	testing.expect(t, strings.has_prefix(csv, "part_name,qty,ref_id\n"), "CSV must emit the header row")
	// RFC-4180: the whole field is quoted and inner quotes are doubled.
	testing.expect(t, strings.contains(csv, `"brass, ""pan"" head | M6",1,`), "CSV must quote comma/quote names")
	// A plain name stays unquoted.
	testing.expect(t, strings.contains(csv, "\nplain,1,"), "CSV must not quote plain names")

	markdown := bom_format_markdown(&report, context.allocator)
	defer delete(markdown, context.allocator)
	testing.expect(t, strings.has_prefix(markdown, "| Part | Qty | Ref |\n"), "Markdown must emit the table header")
	// Pipes escape, double quotes and commas stay readable, so the table keeps its column count.
	testing.expect(
		t,
		strings.contains(markdown, `| brass, "pan" head \| M6 | 1 | 20 |`),
		"Markdown must escape pipe characters and keep quotes readable",
	)
	testing.expect(t, strings.contains(markdown, "| plain | 1 | 21 |"), "Markdown must render plain names verbatim")
	testing.expect(t, strings.contains(markdown, "2 instances across 2 unique parts"), "Markdown must summarise totals")
}

@(test)
test_bom_real_honda_optional :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	// Corpus files are gitignored, so the test is skipped when none of the candidate roots exist.
	candidates := [?]string {
		"../../references/corpus/honda-b16a1/B16A1.step",
		"references/corpus/honda-b16a1/B16A1.step",
	}
	path := ""
	for candidate in candidates {
		if os.exists(candidate) {
			path = candidate
			break
		}
	}
	if len(path) == 0 {
		return
	}

	f: p21.File
	if !bom_test_parse_file(t, path, &f) {
		return
	}
	defer p21.file_destroy(&f)

	report := build_step_bom(&f, context.allocator)
	defer bom_destroy(&report)

	testing.expectf(t, report.total_instances >= 40, "B16A1 BOM total_instances %d, expected >= 40", report.total_instances)
	testing.expectf(t, report.unique_parts >= 5, "B16A1 BOM unique_parts %d, expected >= 5", report.unique_parts)
	// Aggregation must add up: every unique part appears at least once.
	sum := 0
	for entry in report.entries {
		testing.expect(t, entry.qty >= 1, "every BOM entry must carry qty >= 1")
		sum += entry.qty
	}
	testing.expect_value(t, sum, report.total_instances)
}

// Reads and parses a real STEP file with caller-owned bytes; the buffer is freed by the caller.
@(private = "file")
bom_test_parse_file :: proc(t: ^testing.T, path: string, f: ^p21.File) -> bool {
	data, read_err := os.read_entire_file_from_path(path, context.allocator)
	defer delete(data)
	if read_err != nil {
		testing.expectf(t, false, "read failed for %s: %v", path, read_err)
		return false
	}
	perr := p21.parse(data, f)
	if len(perr.message) != 0 {
		testing.expectf(t, false, "parse failed for %s line %d: %s", path, perr.line, perr.message)
		return false
	}
	return true
}

@(test)
test_bom_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer bom_test_check_allocations(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	f: p21.File
	if !bom_test_parse(t, BOM_QUOTING_STEP, &f) {
		return
	}
	defer p21.file_destroy(&f)

	// Every string clone and the entry slice must come back through bom_destroy alone.
	report := build_step_bom(&f, alloc)
	defer bom_destroy(&report)
	testing.expect_value(t, report.unique_parts, 2)

	csv := bom_format_csv(&report, alloc)
	defer delete(csv, alloc)
	markdown := bom_format_markdown(&report, alloc)
	defer delete(markdown, alloc)
	testing.expect(t, len(csv) > 0 && len(markdown) > 0, "renderers must produce output")

	// A destroyed report must release its slice so a second destroy cannot double free.
	bom_destroy(&report)
	testing.expect_value(t, len(report.entries), 0)
	testing.expect_value(t, report.total_instances, 0)
}
