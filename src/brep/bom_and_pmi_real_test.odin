package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Real-corpus integration suite for the STEP BOM reporter (src/brep/bom.odin) and the
//       AP242 GD&T/PMI extractor (src/step_brep/pmi.odin): multi-part assembly aggregation rendered
//       as RFC-4180 CSV + Markdown, hostile-name escaping on a synthetic report, and NIST PMI part
//       extraction. Every allocation goes through a mem.Tracking_Allocator so the pipeline is
//       proven leak-free, and every fixture is optional so a checkout without the gitignored
//       `references/` tree skips instead of failing.
// Wiring: step_p21 parse -> build_step_bom / step_brep.extract_pmi_summary -> bom_format_* ->
//         bom_destroy / pmi_summary_destroy / p21.file_destroy.

// Corpus fixture paths, most detailed multi-part assembly first. Identical to the fixtures driven by
// step_assembly_real_test.odin so the same clone satisfies both suites.
@(private = "file")
BPR_ASSEMBLY_FIXTURES :: [2]string{"radial-engine/Radial Engine.STEP", "honda-b16a1/B16A1.step"}

// NIST AP242 PMI part: datums A..D plus runout/perpendicularity/straightness/roundness and diameter
// dimensions, the canonical GD&T extraction fixture.
@(private = "file")
BPR_NIST_PMI_REL :: "nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp"

// Part name that forces every escaping path at once: a comma and doubled quotes (RFC-4180 quoting)
// and an embedded newline (control bytes must collapse to a space, never break a record).
@(private = "file")
BPR_TRICKY_NAME :: `gear, "sun"
counterbore`

// Degenerate assembly: a PRODUCT chain exists but nothing instances it, so the BOM must come back
// empty instead of inventing a line for the parent.
@(private = "file")
BPR_NO_NAUO_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('synthetic_no_nauo.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP214_AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=PRODUCT('housing','housing','',#90);
#10=PRODUCT_DEFINITION_FORMATION('','',#1);
#20=PRODUCT_DEFINITION('design','',#10,#90);
#90=GEOMETRIC_REPRESENTATION_CONTEXT(3);
ENDSEC;
END-ISO-10303-21;
`

// ---------------------------------------------------------------------------------------------
// Corpus plumbing (mirrors sart_fixture_path so both suites resolve the same gitignored tree).
// ---------------------------------------------------------------------------------------------

// Joins one search prefix with the corpus-relative path. Heap-allocated on purpose: the STEP
// pipelines below free_all(context.temp_allocator) internally, so fixture paths must not live in
// temp storage.
@(private = "file")
bpr_candidate_path :: proc(prefix, rel: string) -> string {
	return strings.concatenate({prefix, "references/corpus/", rel}, context.allocator)
}

// First existing path for `rel` among the repo root, one level up (test binaries that run from a
// subdirectory) and the main checkout. Returns "" when the gitignored corpus is absent so callers
// skip cleanly.
@(private = "file")
bpr_fixture_path :: proc(rel: string) -> string {
	prefixes := [3]string{"", "../../", "/Users/martin/projects/hw_cad/"}
	found := ""
	for prefix in prefixes {
		candidate := bpr_candidate_path(prefix, rel)
		if found == "" && os.exists(candidate) {
			found = candidate
		} else {
			delete(candidate)
		}
	}
	return found
}

// Parses `path` into `f` with `alloc`, returning the owned file bytes (nil after reporting why).
// The caller frees the bytes with the same allocator and destroys `f` first, so the zero-copy
// spans inside the file never outlive the buffer.
@(private = "file")
bpr_parse_file :: proc(t: ^testing.T, path: string, f: ^p21.File, alloc := context.allocator) -> ([]byte, bool) {
	data, err := os.read_entire_file_from_path(path, alloc)
	if err != nil {
		testing.expectf(t, false, "%s: read failed: %v", path, err)
		return nil, false
	}
	perr := p21.parse(data, f, alloc)
	if len(perr.message) != 0 {
		testing.expectf(t, false, "%s: parse failed on line %d: %s", path, perr.line, perr.message)
		delete(data, alloc)
		return nil, false
	}
	return data, true
}

// Verifies the tracked pipeline released everything it allocated and never double-freed. Called
// from the outer test proc only, after the helper that owns all the defers has returned.
@(private = "file")
bpr_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(tracker.allocation_map) == 0, "BOM/PMI pipeline leaked %d allocations", len(tracker.allocation_map))
	testing.expectf(t, len(tracker.bad_free_array) == 0, "BOM/PMI pipeline made %d bad frees", len(tracker.bad_free_array))
	mem.tracking_allocator_destroy(tracker)
}

// ---------------------------------------------------------------------------------------------
// Text validators for the rendered reports.
// ---------------------------------------------------------------------------------------------

// Number of RFC-4180 fields on `line`, honoring quoted fields and `""` doubling. `ok` is false for
// an unterminated quote, which is exactly the corruption a bad writer would produce.
@(private = "file")
bpr_csv_field_count :: proc(line: string) -> (count: int, ok: bool) {
	if len(line) == 0 {
		return 0, false
	}
	i := 0
	for i <= len(line) {
		count += 1
		if i < len(line) && line[i] == '"' {
			i += 1
			closed := false
			for i < len(line) {
				if line[i] == '"' {
					if i + 1 < len(line) && line[i + 1] == '"' {
						i += 2
						continue
					}
					i += 1
					closed = true
					break
				}
				i += 1
			}
			if !closed {
				return count, false
			}
		} else {
			for i < len(line) && line[i] != ',' {
				i += 1
			}
		}
		if i >= len(line) {
			return count, true
		}
		if line[i] != ',' {
			return count, false
		}
		i += 1
		if i == len(line) {
			// Trailing comma: one final empty field.
			return count + 1, true
		}
	}
	return count, false
}

@(private = "file")
bpr_all_digits :: proc(s: string) -> bool {
	if len(s) == 0 {
		return false
	}
	for i := 0; i < len(s); i += 1 {
		if s[i] < '0' || s[i] > '9' {
			return false
		}
	}
	return true
}

// Index of the last comma in `s`, or -1. Hand-rolled because the numeric columns of a rendered row
// are always the trailing ones.
@(private = "file")
bpr_last_comma :: proc(s: string) -> int {
	for i := len(s) - 1; i >= 0; i -= 1 {
		if s[i] == ',' {
			return i
		}
	}
	return -1
}

// True when the trailing `qty,ref_id` columns of a CSV row are bare integers. The two trailing
// fields never contain commas or quotes (even when the part name does), so scanning from the end is
// exact, and it also rejects any NaN/Inf spelling that reached the numeric columns.
@(private = "file")
bpr_row_numeric_tail_ok :: proc(line: string) -> bool {
	last := bpr_last_comma(line)
	if last < 0 {
		return false
	}
	if !bpr_all_digits(line[last + 1:]) {
		return false
	}
	prev := bpr_last_comma(line[:last])
	if prev < 0 {
		return false
	}
	return bpr_all_digits(line[prev + 1:last])
}

// Exact, case-insensitive match against a non-finite magnitude spelling, after stripping the spaces
// and CSV formula prefix a field may carry around it. Whole-token equality (not a substring test)
// keeps a legitimate part name such as "info panel" from being read as a leaked `inf`.
@(private = "file")
bpr_is_nonfinite_word :: proc(word: string) -> bool {
	w := strings.trim_space(word)
	for len(w) > 0 && w[0] == '\'' {
		w = strings.trim_space(w[1:])
	}
	if len(w) == 0 || len(w) > 9 {
		return false
	}
	buf: [9]u8
	n := 0
	for i := 0; i < len(w); i += 1 {
		c := w[i]
		if c >= 'A' && c <= 'Z' {
			c += 'a' - 'A'
		}
		buf[n] = c
		n += 1
	}
	lower := string(buf[:n])
	switch lower {
	case "nan", "-nan", "+nan", "inf", "-inf", "+inf", "infinity", "-infinity", "+infinity":
		return true
	}
	return false
}

// True when any comma/pipe/quote-delimited token of a rendered report is a non-finite spelling, i.e.
// a NaN or an infinity escaped into the output.
@(private = "file")
bpr_has_nonfinite_token :: proc(s: string) -> bool {
	start := -1
	for i := 0; i <= len(s); i += 1 {
		if i == len(s) {
			if start >= 0 && bpr_is_nonfinite_word(s[start:i]) {
				return true
			}
			break
		}
		c := s[i]
		if c == ',' || c == '|' || c == '\n' || c == '\r' || c == '\t' || c == '"' {
			if start >= 0 {
				if bpr_is_nonfinite_word(s[start:i]) {
					return true
				}
				start = -1
			}
			continue
		}
		if start < 0 {
			start = i
		}
	}
	return false
}

// Unescaped pipe count of one Markdown table line: a `|` preceded by a backslash is cell content,
// so a data row must still expose exactly the four grid pipes.
@(private = "file")
bpr_markdown_pipes :: proc(line: string) -> int {
	pipes := 0
	for i := 0; i < len(line); i += 1 {
		if line[i] != '|' {
			continue
		}
		if i > 0 && line[i - 1] == '\\' {
			continue
		}
		pipes += 1
	}
	return pipes
}

// ---------------------------------------------------------------------------------------------
// (1) Real multi-part assembly -> CSV + Markdown.
// ---------------------------------------------------------------------------------------------

// Aggregates `path` into a BOM and validates both renderings against the report itself: the CSV
// keeps exactly three columns per row with integer qty/ref, and the Markdown table keeps its grid.
@(private = "file")
bpr_real_bom_csv_md :: proc(t: ^testing.T, rel, path: string, alloc: mem.Allocator) {
	f: p21.File
	data, loaded := bpr_parse_file(t, path, &f, alloc)
	if !loaded {
		return
	}
	defer delete(data, alloc)
	defer p21.file_destroy(&f)

	report := build_step_bom(&f, alloc)
	defer bom_destroy(&report)

	testing.expectf(t, report.total_instances > 10, "%s: total_instances %d, expected > 10", rel, report.total_instances)
	testing.expectf(t, report.unique_parts > 1, "%s: unique_parts %d, expected > 1", rel, report.unique_parts)
	testing.expectf(t, len(report.entries) == report.unique_parts, "%s: entry count disagrees with unique_parts", rel)
	if report.unique_parts <= 1 {
		return
	}

	// Aggregation must add up and every line must carry usable provenance.
	sum := 0
	for entry in report.entries {
		testing.expectf(t, entry.qty >= 1, "%s: part %q carries qty %d", rel, entry.part_name, entry.qty)
		testing.expectf(t, entry.ref_id > 0, "%s: part %q carries ref_id 0", rel, entry.part_name)
		testing.expectf(t, len(entry.part_name) > 0, "%s: empty part name for ref_id %d", rel, entry.ref_id)
		sum += entry.qty
	}
	testing.expect_value(t, sum, report.total_instances)

	// RFC-4180 CSV: header, one row per unique part, and a single trailing newline.
	csv := bom_format_csv(&report, alloc)
	defer delete(csv, alloc)
	testing.expectf(t, strings.has_prefix(csv, "part_name,qty,ref_id\n"), "%s: missing CSV header", rel)
	testing.expectf(t, !bpr_has_nonfinite_token(csv), "%s: CSV contains a NaN/Inf magnitude", rel)

	lines := strings.split(csv, "\n", alloc)
	defer delete(lines, alloc)
	testing.expectf(t, len(lines) == report.unique_parts + 2, "%s: %d CSV lines for %d parts", rel, len(lines), report.unique_parts)
	if len(lines) != report.unique_parts + 2 {
		return
	}
	testing.expect_value(t, lines[0], "part_name,qty,ref_id")
	testing.expect_value(t, lines[len(lines) - 1], "")
	for line, row in lines[1:len(lines) - 1] {
		columns, balanced := bpr_csv_field_count(line)
		testing.expectf(t, balanced, "%s: CSV row %d has an unterminated quote: %q", rel, row, line)
		testing.expectf(t, columns == 3, "%s: CSV row %d has %d columns, expected 3: %q", rel, row, columns, line)
		testing.expectf(t, bpr_row_numeric_tail_ok(line), "%s: CSV row %d has a non-integer qty/ref: %q", rel, row, line)
	}

	// Markdown: header + alignment row, one row per part, and a summary footer of the same totals.
	markdown := bom_format_markdown(&report, alloc)
	defer delete(markdown, alloc)
	testing.expectf(
		t,
		strings.has_prefix(markdown, "| Part | Qty | Ref |\n| --- | ---: | ---: |\n"),
		"%s: missing Markdown table header",
		rel,
	)
	testing.expectf(t, !bpr_has_nonfinite_token(markdown), "%s: Markdown contains a NaN/Inf magnitude", rel)
	footer := fmt.tprintf("\n**Total:** %d instances across %d unique parts.\n", report.total_instances, report.unique_parts)
	testing.expectf(t, strings.has_suffix(markdown, footer), "%s: Markdown summary %q missing", rel, footer)

	md_lines := strings.split(markdown, "\n", alloc)
	defer delete(md_lines, alloc)
	data_rows := 0
	for line, row in md_lines {
		if !strings.has_prefix(line, "| ") || row < 2 {
			continue
		}
		testing.expectf(t, bpr_markdown_pipes(line) == 4, "%s: Markdown row %d breaks the grid: %q", rel, row, line)
		data_rows += 1
	}
	testing.expectf(t, data_rows == report.unique_parts, "%s: %d Markdown rows for %d parts", rel, data_rows, report.unique_parts)
}

@(test)
test_bom_real_radial_engine_csv_and_md :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer bpr_expect_no_leaks(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	checked := 0
	for rel in BPR_ASSEMBLY_FIXTURES {
		path := bpr_fixture_path(rel)
		if path == "" {
			continue
		}
		bpr_real_bom_csv_md(t, rel, path, alloc)
		delete(path)
		checked += 1
	}
	if checked == 0 {
		fmt.printfln("bpr: skipping %v, gitignored corpus is absent", BPR_ASSEMBLY_FIXTURES)
	}
}

// ---------------------------------------------------------------------------------------------
// (2) Hostile part names + degenerate assemblies.
// ---------------------------------------------------------------------------------------------

// Builds a BOM_Report by hand (the API level the renderers consume) so names Step-21 cannot carry
// verbatim — embedded newlines — still reach the CSV/Markdown writers.
@(private = "file")
bpr_synthetic_report_escaping :: proc(t: ^testing.T, alloc: mem.Allocator) {
	report := BOM_Report {
		entries   = make([]BOM_Entry, 4, alloc),
		allocator = alloc,
	}
	defer bom_destroy(&report)

	names := [4]string{BPR_TRICKY_NAME, "-lead", "plain", "pipe|bar"}
	quantities := [4]int{3, 1, 1, 1}
	refs := [4]u32{20, 21, 22, 23}
	for name, i in names {
		report.entries[i] = BOM_Entry {
			part_name = strings.clone(name, alloc),
			qty       = quantities[i],
			ref_id    = refs[i],
		}
		report.total_instances += quantities[i]
	}
	report.unique_parts = len(report.entries)

	csv := bom_format_csv(&report, alloc)
	defer delete(csv, alloc)
	testing.expect(t, strings.has_prefix(csv, "part_name,qty,ref_id\n"), "CSV must emit the header row")
	// Comma + embedded newline force quoting, embedded quotes double, and the newline becomes a
	// space so the record never gains a line break.
	testing.expect(
		t,
		strings.contains(csv, "\n\"gear, \"\"sun\"\" counterbore\",3,20\n"),
		"CSV must RFC-4180 quote comma/quote/newline names and collapse the newline",
	)
	// A formula-leading byte is quoted and neutralized with a single-quote prefix.
	testing.expect(t, strings.contains(csv, "\n\"'-lead\",1,21\n"), "CSV must neutralize formula-leading names")
	testing.expect(t, strings.contains(csv, "\nplain,1,22\n"), "CSV must not quote plain names")
	testing.expect(t, strings.contains(csv, "\npipe|bar,1,23\n"), "CSV must leave pipes unquoted")
	testing.expect_value(t, bpr_has_nonfinite_token(csv), false)

	csv_lines := strings.split(csv, "\n", alloc)
	defer delete(csv_lines, alloc)
	testing.expect_value(t, len(csv_lines), 6)
	for line, row in csv_lines[1:len(csv_lines) - 1] {
		columns, balanced := bpr_csv_field_count(line)
		testing.expectf(t, balanced, "CSV row %d has an unterminated quote: %q", row, line)
		testing.expectf(t, columns == 3, "CSV row %d has %d columns, expected 3: %q", row, columns, line)
		testing.expectf(t, bpr_row_numeric_tail_ok(line), "CSV row %d has a non-integer qty/ref: %q", row, line)
	}

	markdown := bom_format_markdown(&report, alloc)
	defer delete(markdown, alloc)
	testing.expect(t, strings.has_prefix(markdown, "| Part | Qty | Ref |\n"), "Markdown must emit the table header")
	// Control bytes become spaces, pipes escape, quotes and commas stay readable.
	testing.expect(
		t,
		strings.contains(markdown, "| gear, \"sun\" counterbore | 3 | 20 |"),
		"Markdown must collapse the newline and keep quotes readable",
	)
	testing.expect(t, strings.contains(markdown, `| pipe\|bar | 1 | 23 |`), "Markdown must escape pipes")
	testing.expect(t, strings.contains(markdown, "| -lead | 1 | 21 |"), "Markdown must render a leading dash verbatim")
	testing.expect(t, strings.contains(markdown, "6 instances across 4 unique parts."), "Markdown must summarise totals")

	md_lines := strings.split(markdown, "\n", alloc)
	defer delete(md_lines, alloc)
	for line, row in md_lines {
		if !strings.has_prefix(line, "| ") || row < 2 {
			continue
		}
		testing.expectf(t, bpr_markdown_pipes(line) == 4, "Markdown row %d breaks the grid: %q", row, line)
	}
}

// Degenerate inputs: a nil file, a nil report, and a STEP part with no NEXT_ASSEMBLY_USAGE_OCCURRENCE
// must all produce empty reports instead of fabricated BOM lines.
@(private = "file")
bpr_degenerate_step_rejected :: proc(t: ^testing.T, alloc: mem.Allocator) {
	from_nil := build_step_bom(nil, alloc)
	defer bom_destroy(&from_nil)
	testing.expect_value(t, from_nil.total_instances, 0)
	testing.expect_value(t, from_nil.unique_parts, 0)
	testing.expect_value(t, len(from_nil.entries), 0)

	nil_csv := bom_format_csv(nil, alloc)
	defer delete(nil_csv, alloc)
	nil_markdown := bom_format_markdown(nil, alloc)
	defer delete(nil_markdown, alloc)
	testing.expect_value(t, nil_csv, "")
	testing.expect_value(t, nil_markdown, "")

	f: p21.File
	perr := p21.parse(transmute([]byte)string(BPR_NO_NAUO_STEP), &f, alloc)
	defer p21.file_destroy(&f)
	testing.expect_value(t, perr.message, "")
	if len(perr.message) != 0 {
		return
	}

	report := build_step_bom(&f, alloc)
	defer bom_destroy(&report)
	testing.expect_value(t, report.unique_parts, 0)
	testing.expect_value(t, report.total_instances, 0)
	testing.expect_value(t, len(report.entries), 0)

	csv := bom_format_csv(&report, alloc)
	defer delete(csv, alloc)
	testing.expect_value(t, csv, "part_name,qty,ref_id\n")
	markdown := bom_format_markdown(&report, alloc)
	defer delete(markdown, alloc)
	testing.expect(
		t,
		strings.contains(markdown, "**Total:** 0 instances across 0 unique parts."),
		"degenerate assembly must render a zero summary",
	)

	// A destroyed report releases its slice, so a second destroy stays a no-op.
	bom_destroy(&report)
	testing.expect_value(t, len(report.entries), 0)
	testing.expect_value(t, report.total_instances, 0)
}

@(test)
test_bom_csv_rfc4180_escaping_and_empty :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer bpr_expect_no_leaks(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	bpr_synthetic_report_escaping(t, alloc)
	bpr_degenerate_step_rejected(t, alloc)
}

// ---------------------------------------------------------------------------------------------
// (3) Real NIST AP242 PMI extraction.
// ---------------------------------------------------------------------------------------------

@(private = "file")
bpr_nist_pmi_extraction :: proc(t: ^testing.T, rel, path: string, alloc: mem.Allocator) {
	f: p21.File
	data, loaded := bpr_parse_file(t, path, &f, alloc)
	if !loaded {
		return
	}
	// PMI labels borrow the Part-21 buffer, so the bytes outlive the summary: LIFO order destroys
	// the summary before the buffer is freed.
	defer delete(data, alloc)
	defer p21.file_destroy(&f)

	scale := step_brep.detect_length_scale_mm(&f)
	testing.expectf(t, scale > 0 && !math.is_nan(scale), "%s: unusable length scale %v", rel, scale)

	summary := step_brep.extract_pmi_summary(&f, scale, alloc)
	defer step_brep.pmi_summary_destroy(&summary)

	testing.expectf(t, len(summary.entries) > 0, "%s: no PMI entries extracted", rel)
	testing.expectf(t, summary.gdt_count > 0, "%s: no GD&T tolerances extracted", rel)
	testing.expectf(t, summary.dim_count > 0, "%s: no dimensional PMI extracted", rel)
	testing.expectf(t, summary.datum_count > 0, "%s: no DATUM entries extracted", rel)
	testing.expectf(
		t,
		summary.gdt_count + summary.dim_count + summary.datum_count <= len(summary.entries),
		"%s: kind counts exceed the entry list",
		rel,
	)
	testing.expectf(
		t,
		summary.tightest_mm > 0 && summary.tightest_mm < 1e6,
		"%s: tightest_mm %v is not a plausible positive tolerance",
		rel,
		summary.tightest_mm,
	)

	named := 0
	for entry in summary.entries {
		testing.expectf(t, !math.is_nan(entry.value_mm) && !math.is_inf(entry.value_mm, 0), "%s: non-finite PMI magnitude", rel)
		testing.expectf(t, entry.value_mm >= 0, "%s: negative PMI magnitude %v", rel, entry.value_mm)
		testing.expectf(t, entry.has_value == (entry.value_mm != 0), "%s: has_value disagrees with value_mm", rel)
		testing.expectf(t, entry.entity_id > 0, "%s: PMI entry without an entity id", rel)
		if len(strings.trim_space(entry.name)) > 0 {
			named += 1
		}
	}
	testing.expectf(t, named > 0, "%s: expected at least one non-empty PMI label", rel)
}

@(test)
test_pmi_real_nist_ap242_extraction :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	path := bpr_fixture_path(BPR_NIST_PMI_REL)
	if path == "" {
		fmt.printfln("bpr: skipping %s, gitignored corpus fixture is absent", BPR_NIST_PMI_REL)
		return
	}
	defer delete(path)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer bpr_expect_no_leaks(t, &tracker)
	alloc := mem.tracking_allocator(&tracker)

	bpr_nist_pmi_extraction(t, BPR_NIST_PMI_REL, path, alloc)
}
