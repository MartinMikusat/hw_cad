package brep

import "core:fmt"
import "core:mem"
import "core:slice"
import "core:strings"

import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Pure-Odin STEP assembly Bill-of-Materials (BOM) reporter. Aggregates the
//       NEXT_ASSEMBLY_USAGE_OCCURRENCE links of an ISO 10303-21 assembly into a deterministic
//       part -> quantity table and renders it as RFC-4180 CSV or a Markdown table.
// Wiring: Consumes step_p21.File (zero-copy spans) + step_brep.extract_assembly_transforms.
//         Every part name is cloned into BOM_Report.allocator, so bom_destroy releases all of it
//         and the report owns nothing borrowed from the Part 21 source buffer.

// One aggregated part line. `ref_id` is the related PRODUCT_DEFINITION entity id of the first
// occurrence that introduced the part, kept as human-traceable provenance in the exported report.
BOM_Entry :: struct {
	part_name: string,
	qty:       int,
	ref_id:    u32,
}

// Owned report. `entries` is sorted by qty desc, then part_name asc; `allocator` is the allocator
// that owns `entries` and every `part_name`, and is the one bom_destroy hands back to mem.free.
BOM_Report :: struct {
	entries:         []BOM_Entry,
	total_instances: int,
	unique_parts:    int,
	allocator:       mem.Allocator,
}

// Releases every cloned part name and the entry slice, then clears the report so a double destroy
// is a no-op instead of a bad free. A zero BOM_Report (never built) destroys cleanly.
bom_destroy :: proc(r: ^BOM_Report) {
	if r == nil {
		return
	}
	alloc := r.allocator
	if r.entries != nil {
		for &entry in r.entries {
			if len(entry.part_name) > 0 {
				delete(entry.part_name, alloc)
			}
		}
		delete(r.entries, alloc)
	}
	r^ = {}
}

// Aggregates one assembly file into a BOM. Duplicate part names merge by exact (trimmed) name and
// keep the first occurrence's ref_id; names never borrowed from the file survive as clones in
// `allocator`. Sorting happens before the owned copy is taken, so the report is byte-deterministic
// for a given file regardless of entity order changes upstream.
build_step_bom :: proc(f: ^p21.File, allocator := context.allocator) -> BOM_Report {
	report := BOM_Report {
		allocator = allocator,
	}
	if f == nil {
		return report
	}

	// Occurrence names borrow temp storage from the file; the map keys below are the owned clones,
	// so no name outlives the temp arena.
	occurrences := step_brep.extract_assembly_transforms(f, 1.0, context.temp_allocator)
	if len(occurrences) == 0 {
		return report
	}
	counts := make(map[string]int, len(occurrences), context.temp_allocator)
	entries := make([dynamic]BOM_Entry, 0, len(occurrences), context.temp_allocator)

	for occ in occurrences {
		// A real exporter writes the instance label into the NAUO name field and the real part name
		// on the referenced PRODUCT, so resolve the product chain first and only fall back to the
		// occurrence label (then to a stable synthetic id) when the chain is broken or blank.
		name := bom_product_name(f, occ.related_pd)
		if len(strings.trim_space(name)) == 0 {
			name = occ.name
		}
		name = strings.trim_space(name)
		if len(name) == 0 {
			name = fmt.tprintf("product_%d", occ.related_pd)
		}

		if index, exists := counts[name]; exists {
			entries[index].qty += 1
			continue
		}
		owned := strings.clone(name, allocator)
		counts[owned] = len(entries)
		append(&entries, BOM_Entry{part_name = owned, qty = 1, ref_id = occ.related_pd})
	}

	slice.sort_by(entries[:], bom_entry_less)
	report.entries = make([]BOM_Entry, len(entries), allocator)
	copy(report.entries, entries[:])
	report.unique_parts = len(report.entries)
	for entry in report.entries {
		report.total_instances += entry.qty
	}
	delete(entries)
	return report
}

// RFC-4180 CSV: header row, then `part_name,qty,ref_id`. Fields are quoted only when the name
// contains a comma, a double quote or a line break, and inner quotes are doubled.
bom_format_csv :: proc(r: ^BOM_Report, allocator := context.allocator) -> string {
	if r == nil {
		return ""
	}
	sb := strings.builder_make(allocator)
	strings.write_string(&sb, "part_name,qty,ref_id\n")
	for entry in r.entries {
		bom_csv_field(&sb, entry.part_name)
		fmt.sbprintf(&sb, ",%d,%d\n", entry.qty, entry.ref_id)
	}
	return strings.to_string(sb)
}

// Markdown table: `| Part | Qty | Ref |` plus a summary footer line. Cell text escapes `|` so a
// part name can never break the table grid, and line breaks collapse to spaces.
bom_format_markdown :: proc(r: ^BOM_Report, allocator := context.allocator) -> string {
	if r == nil {
		return ""
	}
	sb := strings.builder_make(allocator)
	strings.write_string(&sb, "| Part | Qty | Ref |\n")
	strings.write_string(&sb, "| --- | ---: | ---: |\n")
	for entry in r.entries {
		strings.write_string(&sb, "| ")
		bom_markdown_cell(&sb, entry.part_name)
		fmt.sbprintf(&sb, " | %d | %d |\n", entry.qty, entry.ref_id)
	}
	fmt.sbprintf(
		&sb,
		"\n**Total:** %d instances across %d unique parts.\n",
		r.total_instances,
		r.unique_parts,
	)
	return strings.to_string(sb)
}

// `slice.sort_by` predicate: quantity descending, then part name ascending (byte order), which is
// total and file-order independent.
@(private = "file")
bom_entry_less :: proc(a, b: BOM_Entry) -> bool {
	if a.qty != b.qty {
		return a.qty > b.qty
	}
	return a.part_name < b.part_name
}

@(private = "file")
bom_args :: proc(pa: ^p21.Parsed_Args, span: p21.Span_U32) -> []p21.Value {
	return pa.values[span.offset:span.offset + span.count]
}

// Walks PRODUCT_DEFINITION -> PRODUCT_DEFINITION_FORMATION -> PRODUCT to recover the human part
// name. Returns "" (empty) when any hop is missing, complex, or carries no name string, so the
// caller can fall back to the occurrence label.
@(private = "file")
bom_product_name :: proc(f: ^p21.File, pd_id: u32) -> string {
	pd, pd_ok := p21.file_find_entity(f, pd_id)
	if !pd_ok {
		return ""
	}
	if pd.is_complex {
		return ""
	}
	if pd.type_name != "PRODUCT_DEFINITION" && pd.type_name != "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS" {
		return ""
	}
	formation_id, formation_ok := bom_entity_ref_at(pd, 2)
	if !formation_ok {
		return ""
	}
	formation, formation_ent_ok := p21.file_find_entity(f, formation_id)
	if !formation_ent_ok || formation.is_complex {
		return ""
	}
	if formation.type_name != "PRODUCT_DEFINITION_FORMATION" && formation.type_name != "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE" {
		return ""
	}
	product_id, product_ref_ok := bom_entity_ref_at(formation, 2)
	if !product_ref_ok {
		return ""
	}
	product, product_ok := p21.file_find_entity(f, product_id)
	if !product_ok || product.is_complex || product.type_name != "PRODUCT" {
		return ""
	}
	pa := p21.parse_args(product.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	args := bom_args(&pa, pa.top)
	// PRODUCT(id, name, description, frame_of_reference): the display name is field 1.
	if len(args) < 2 || args[1].kind != .String {
		return ""
	}
	return args[1].str_val
}

// Resolves a reference-valued argument at `index`, tolerating short or non-reference argument lists.
@(private = "file")
bom_entity_ref_at :: proc(ent: ^p21.Entity, index: int) -> (u32, bool) {
	pa := p21.parse_args(ent.args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	args := bom_args(&pa, pa.top)
	if index < 0 || index >= len(args) || args[index].kind != .Ref {
		return 0, false
	}
	return args[index].ref_id, true
}

@(private = "file")
bom_csv_field :: proc(sb: ^strings.Builder, s: string) {
	if !bom_csv_needs_quotes(s) {
		strings.write_string(sb, s)
		return
	}
	strings.write_byte(sb, '"')
	for i := 0; i < len(s); i += 1 {
		c := s[i]
		if c == '"' {
			strings.write_string(sb, `""`)
		} else {
			strings.write_byte(sb, c)
		}
	}
	strings.write_byte(sb, '"')
}

@(private = "file")
bom_csv_needs_quotes :: proc(s: string) -> bool {
	for i := 0; i < len(s); i += 1 {
		switch s[i] {
		case ',', '"', '\n', '\r':
			return true
		}
	}
	return false
}

@(private = "file")
bom_markdown_cell :: proc(sb: ^strings.Builder, s: string) {
	for i := 0; i < len(s); i += 1 {
		c := s[i]
		switch c {
		case '|':
			strings.write_string(sb, `\|`)
		case '\n', '\r':
			strings.write_byte(sb, ' ')
		case:
			strings.write_byte(sb, c)
		}
	}
}
