package brep

import "core:mem"
import "core:slice"
import "core:strings"
import "core:unicode/utf8"

import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Pure-Odin STEP assembly Bill-of-Materials (BOM) reporter. Aggregates the
//       NEXT_ASSEMBLY_USAGE_OCCURRENCE links of an ISO 10303-21 assembly into a deterministic
//       part -> quantity table and renders it as RFC-4180 CSV or a Markdown table.
// Wiring: Consumes step_p21.File (zero-copy spans) + step_brep.extract_assembly_transforms.
//         Every part name is cloned into BOM_Report.allocator, so bom_destroy releases all of it
//         and the report owns nothing borrowed from the Part 21 source buffer.

// Deeper nesting than this is treated as a malformed or hostile (cyclic) assembly: the quantity
// walk stops multiplying instead of unbounded recursion on a corrupt NAUO graph.
@(private = "file")
BOM_MAX_HIERARCHY_DEPTH :: 16

// Ceiling for every quantity the BOM aggregates. A hostile or deeply replicated assembly (thousands
// of nested NAUO paths, each multiplying the level above) would otherwise wrap `int` to a negative
// quantity in a release build, where overflow is silent and unchecks: the counts saturate here
// instead, so a report can never claim a negative or nonsensical instance count.
@(private = "file")
BOM_MAX_QTY :: 1_000_000_000

// One aggregated part line. `ref_id` is the lowest related PRODUCT_DEFINITION entity id among the
// occurrences that introduced the part, so it is a stable, entity-order independent provenance
// anchor for the exported report.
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

// Occurrence hierarchy index: `parents` maps a child PRODUCT_DEFINITION to every parent
// PRODUCT_DEFINITION that instances it, and `memo` caches the resulting instance multiplicity.
@(private = "file")
BOM_Hierarchy :: struct {
	parents: map[u32][dynamic]u32,
	memo:    map[u32]int,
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

// Aggregates one assembly file into a BOM. Duplicate part names merge on a normalized key
// (ASCII-lowercased with collapsed whitespace) while the first occurrence keeps its display
// spelling; names never borrowed from the file survive as UTF-8-validated clones in `allocator`.
// Sorting happens before the owned copy is taken, so the report is byte-deterministic for a given
// file regardless of entity order changes upstream.
build_step_bom :: proc(f: ^p21.File, allocator := context.allocator) -> BOM_Report {
	report := BOM_Report {
		allocator = allocator,
	}
	if f == nil {
		return report
	}

	// Every transient (occurrence list, hierarchy index, memo tables, merge keys) dies with this
	// arena instead of accumulating monotonic temp-allocator growth on a huge assembly.
	arena: mem.Dynamic_Arena
	mem.dynamic_arena_init(&arena, allocator)
	defer mem.dynamic_arena_destroy(&arena)
	scratch := mem.dynamic_arena_allocator(&arena)

	// Occurrence names borrow temp storage from the file; the map keys below are the owned clones,
	// so no name outlives the temp arena.
	occurrences := step_brep.extract_assembly_transforms(f, 1.0, scratch)
	if len(occurrences) == 0 {
		return report
	}

	hierarchy := BOM_Hierarchy {
		parents = make(map[u32][dynamic]u32, len(occurrences), scratch),
		memo    = make(map[u32]int, len(occurrences), scratch),
	}
	for occ in occurrences {
		direct, has := hierarchy.parents[occ.related_pd]
		if !has {
			direct = make([dynamic]u32, 0, 4, scratch)
		}
		append(&direct, occ.relating_pd)
		hierarchy.parents[occ.related_pd] = direct
	}

	BOM_Cached_Part :: struct {
		display: string,
		key:     string,
		is_name: bool,
	}
	part_cache := make(map[u32]BOM_Cached_Part, len(occurrences), scratch)
	index_of := make(map[string]int, len(occurrences), scratch)
	entries := make([dynamic]BOM_Entry, 0, len(occurrences), scratch)

	for occ in occurrences {
		// A real exporter writes the instance label into the NAUO name field and the real part name
		// on the referenced PRODUCT, so resolve the product chain first and only fall back to the
		// occurrence label (then to a stable synthetic id) when the chain is broken or blank.
		// Memoized per related PRODUCT_DEFINITION: chain parsing and merge-key normalization run
		// once per unique part instead of once per occurrence.
		cached_part, cached := part_cache[occ.related_pd]
		if !cached {
			raw := bom_product_name(f, occ.related_pd, scratch)
			product_name := strings.trim_space(bom_unescape(raw, scratch))
			mkey := bom_merge_key(product_name, scratch) if len(product_name) > 0 else ""
			if len(mkey) > 0 {
				cached_part = BOM_Cached_Part{display = product_name, key = mkey, is_name = true}
			} else {
				// Broken product chain or control-char-only name: fall back to instance label /
				// synthetic id for display while keying by stable PRODUCT_DEFINITION identity.
				cached_part = BOM_Cached_Part{
					display = "",
					key     = bom_identity_key(occ.related_pd, scratch),
					is_name = false,
				}
			}
			part_cache[occ.related_pd] = cached_part
		}
		display := cached_part.display
		key := cached_part.key
		if !cached_part.is_name {
			label := strings.trim_space(bom_unescape(occ.name, scratch))
			if len(label) > 0 {
				display = label
			} else {
				display = bom_synthetic_label(occ.related_pd, scratch)
			}
		}

		// Multi-level assemblies multiply parent quantities down: one bolt under a sub-assembly that
		// is instanced twice contributes two bolts, not one.
		qty := bom_multiplicity(&hierarchy, occ.relating_pd, 0)
		if index, exists := index_of[key]; exists {
			entries[index].qty = bom_saturate_add(entries[index].qty, qty)
			if occ.related_pd < entries[index].ref_id {
				entries[index].ref_id = occ.related_pd
			}
			// Keep the byte-wise smallest display spelling across case-folded merges so output
			// never depends on entity iteration order.
			if cached_part.is_name {
				cand := bom_sanitize_clone(display, allocator)
				if cand < entries[index].part_name {
					delete(entries[index].part_name, allocator)
					entries[index].part_name = cand
				} else {
					delete(cand, allocator)
				}
			}
			continue
		}
		owned := bom_sanitize_clone(display, allocator)
		index_of[key] = len(entries)
		append(&entries, BOM_Entry{part_name = owned, qty = qty, ref_id = occ.related_pd})
	}

	slice.sort_by(entries[:], bom_entry_less)
	report.entries = make([]BOM_Entry, len(entries), allocator)
	copy(report.entries, entries[:])
	report.unique_parts = len(report.entries)
	for entry in report.entries {
		report.total_instances = bom_saturate_add(report.total_instances, entry.qty)
	}
	return report
}

// Saturating `int` addition for every aggregated quantity: the result never exceeds BOM_MAX_QTY and
// never wraps negative, so a hostile assembly that replicates one part past `int` range reports the
// cap instead of a corrupt (and silently negative) count in a release build.
@(private = "file")
bom_saturate_add :: proc(a, b: int) -> int {
	if a >= BOM_MAX_QTY || b >= BOM_MAX_QTY {
		return BOM_MAX_QTY
	}
	sum := a + b
	if sum < a || sum > BOM_MAX_QTY {
		return BOM_MAX_QTY
	}
	return sum
}

// Instance multiplicity of `pd` inside the assembly: the number of NAUO paths that reach it, i.e.
// the sum of the multiplicities of every parent that instances it. A root (no incoming NAUO) is 1.
// The `-1` memo marker breaks cycles and the depth cap bounds a pathological graph.
@(private = "file")
bom_multiplicity :: proc(h: ^BOM_Hierarchy, pd: u32, depth: int) -> int {
	if h == nil || depth >= BOM_MAX_HIERARCHY_DEPTH {
		return 1
	}
	if cached, ok := h.memo[pd]; ok {
		if cached > 0 {
			return cached
		}
		// Still being computed deeper in this walk: a cycle contributes one instance, not infinite.
		return 1
	}
	h.memo[pd] = -1
	total := 0
	if direct, has := h.parents[pd]; has {
		for parent in direct {
			// Saturating: a fan-in of thousands of replicated parents must pin at the cap instead of
			// wrapping the instance count negative.
			total = bom_saturate_add(total, bom_multiplicity(h, parent, depth + 1))
		}
	}
	if total <= 0 {
		total = 1
	}
	h.memo[pd] = total
	return total
}

// RFC-4180 CSV: header row, then `part_name,qty,ref_id`. The field writer is pre-sized from the
// actual name lengths (+8 for the separators, quantity and reference) so a large assembly renders in
// one pass without builder regrowth.
bom_format_csv :: proc(r: ^BOM_Report, allocator := context.allocator) -> string {
	if r == nil {
		return ""
	}
	capacity := 64
	for entry in r.entries {
		capacity += len(entry.part_name) * 2 + 12
	}
	sb := strings.builder_make_len_cap(0, capacity, allocator)
	strings.write_string(&sb, "part_name,qty,ref_id\n")
	for entry in r.entries {
		bom_csv_field(&sb, entry.part_name)
		strings.write_byte(&sb, ',')
		strings.write_int(&sb, entry.qty)
		strings.write_byte(&sb, ',')
		strings.write_uint(&sb, uint(entry.ref_id))
		strings.write_byte(&sb, '\n')
	}
	return strings.to_string(sb)
}

// Markdown table: `| Part | Qty | Ref |` plus a summary footer line. Cell text is HTML-escaped and
// pipe-escaped so a part name can never break the table grid, and control bytes become spaces.
bom_format_markdown :: proc(r: ^BOM_Report, allocator := context.allocator) -> string {
	if r == nil {
		return ""
	}
	capacity := 96
	for entry in r.entries {
		capacity += len(entry.part_name) * 2 + 12
	}
	sb := strings.builder_make_len_cap(0, capacity, allocator)
	strings.write_string(&sb, "| Part | Qty | Ref |\n")
	strings.write_string(&sb, "| --- | ---: | ---: |\n")
	for entry in r.entries {
		strings.write_string(&sb, "| ")
		bom_markdown_cell(&sb, entry.part_name)
		strings.write_string(&sb, " | ")
		strings.write_int(&sb, entry.qty)
		strings.write_string(&sb, " | ")
		strings.write_uint(&sb, uint(entry.ref_id))
		strings.write_string(&sb, " |\n")
	}
	strings.write_string(&sb, "\n**Total:** ")
	strings.write_int(&sb, r.total_instances)
	strings.write_string(&sb, " instances across ")
	strings.write_int(&sb, r.unique_parts)
	strings.write_string(&sb, " unique parts.\n")
	return strings.to_string(sb)
}

// `slice.sort_by` predicate: quantity descending, then part name ascending (byte order), which is
// total and file-order independent.
@(private = "file")
bom_entry_less :: proc(a, b: BOM_Entry) -> bool {
	if a.qty != b.qty {
		return a.qty > b.qty
	}
	if a.part_name != b.part_name {
		return a.part_name < b.part_name
	}
	return a.ref_id < b.ref_id
}

// Zero-copy window into a parsed argument buffer. A span that runs past the buffer (corrupt or
// hostile input) yields nil instead of an out-of-bounds slice.
@(private = "file")
bom_args :: proc(pa: ^p21.Parsed_Args, span: p21.Span_U32) -> []p21.Value {
	if pa == nil {
		return nil
	}
	if u64(span.offset) + u64(span.count) > u64(len(pa.values)) {
		return nil
	}
	offset := int(span.offset)
	return pa.values[offset:offset + int(span.count)]
}

// Walks PRODUCT_DEFINITION -> PRODUCT_DEFINITION_FORMATION -> PRODUCT to recover the human part
// name. Any hop may be an AND-composed complex entity, so every step scans the complex parts.
// Returns "" (empty) when any hop is missing or carries no name/id string, so the caller can fall
// back to the occurrence label.
@(private = "file")
bom_product_name :: proc(f: ^p21.File, pd_id: u32, allocator: mem.Allocator) -> string {
	pd, pd_ok := p21.file_find_entity(f, pd_id)
	if !pd_ok {
		return ""
	}
	pd_args, pd_has := bom_type_args(
		f,
		pd,
		[]string{"PRODUCT_DEFINITION", "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS"},
	)
	if !pd_has {
		return ""
	}
	formation_id, formation_ok := bom_entity_ref_at(pd_args, 2, allocator)
	if !formation_ok {
		return ""
	}
	formation, formation_ent_ok := p21.file_find_entity(f, formation_id)
	if !formation_ent_ok {
		return ""
	}
	formation_args, formation_has := bom_type_args(
		f,
		formation,
		[]string{"PRODUCT_DEFINITION_FORMATION", "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"},
	)
	if !formation_has {
		return ""
	}
	product_id, product_ref_ok := bom_entity_ref_at(formation_args, 2, allocator)
	if !product_ref_ok {
		return ""
	}
	product, product_ok := p21.file_find_entity(f, product_id)
	if !product_ok {
		return ""
	}
	product_args, product_has := bom_type_args(f, product, []string{"PRODUCT"})
	if !product_has {
		return ""
	}
	pa := p21.parse_args(product_args, allocator)
	defer p21.parsed_args_destroy(&pa)
	args := bom_args(&pa, pa.top)
	// PRODUCT(id, name, description, frame_of_reference): the display name is field 1, with the
	// part id in field 0 as the fallback when an exporter leaves the name blank.
	if len(args) >= 2 && args[1].kind == .String && len(strings.trim_space(args[1].str_val)) > 0 {
		return args[1].str_val
	}
	if len(args) >= 1 && args[0].kind == .String && len(strings.trim_space(args[0].str_val)) > 0 {
		return args[0].str_val
	}
	return ""
}

// Returns the raw Part-21 argument text of `ent` when it — or, for an AND-composed complex entity,
// one of its parts — matches one of `wanted`; ("", false) when no hop matches.
@(private = "file")
bom_type_args :: proc(f: ^p21.File, ent: ^p21.Entity, wanted: []string) -> (string, bool) {
	if ent == nil || f == nil {
		return "", false
	}
	if !ent.is_complex {
		for name in wanted {
			if ent.type_name == name {
				return ent.args_raw, true
			}
		}
		return "", false
	}
	for i := 0; i < int(ent.parts.count); i += 1 {
		// `parts.offset + u32(i)` would wrap for a crafted span near the u32 ceiling and silently
		// index an unrelated complex part, so the sum is widened to u64 before the bounds test.
		offset := u64(ent.parts.offset) + u64(i)
		if offset >= u64(len(f.complex_parts)) {
			break
		}
		part := f.complex_parts[int(offset)]
		for name in wanted {
			if part.type_name == name {
				return part.args_raw, true
			}
		}
	}
	return "", false
}

// Resolves a reference-valued argument at `index` from raw argument text, tolerating short or
// non-reference argument lists.
@(private = "file")
bom_entity_ref_at :: proc(args_raw: string, index: int, allocator: mem.Allocator) -> (u32, bool) {
	if index < 0 {
		return 0, false
	}
	pa := p21.parse_args(args_raw, allocator)
	defer p21.parsed_args_destroy(&pa)
	args := bom_args(&pa, pa.top)
	if index >= len(args) || args[index].kind != .Ref {
		return 0, false
	}
	return args[index].ref_id, true
}

// Display name for a part whose PRODUCT chain is broken and whose NAUO label is blank. Built on the
// caller's arena (`scratch`), not the temp allocator, so no map key can outlive its storage.
@(private = "file")
bom_synthetic_label :: proc(pd: u32, allocator: mem.Allocator) -> string {
	sb := strings.builder_make_len_cap(0, 16, allocator)
	strings.write_string(&sb, "product_")
	strings.write_uint(&sb, uint(pd))
	return strings.to_string(sb)
}

// Merge key for a part identified only by its related PRODUCT_DEFINITION, used when the PRODUCT chain
// yields no name: per-instance NAUO labels (`Bolt-1`, `Bolt-2`) must not split one part into several
// BOM lines. The leading 0x01 byte can never survive bom_merge_key (which drops every byte <= ' '),
// so this key cannot collide with a real normalized part name. Arena-allocated for the same reason
// as bom_synthetic_label.
@(private = "file")
bom_identity_key :: proc(pd: u32, allocator: mem.Allocator) -> string {
	sb := strings.builder_make_len_cap(0, 16, allocator)
	strings.write_byte(&sb, 0x01)
	strings.write_string(&sb, "product_def_")
	strings.write_uint(&sb, uint(pd))
	return strings.to_string(sb)
}

// Normalized duplicate-merge key: ASCII-lowercased with every whitespace run collapsed to a single
// space. " Hex  Bolt " and "hex bolt" therefore aggregate into one line while the first spelling is
// kept as the display name.
@(private = "file")
bom_merge_key :: proc(s: string, allocator: mem.Allocator) -> string {
	sb := strings.builder_make_len_cap(0, len(s), allocator)
	pending_space := false
	for i := 0; i < len(s); i += 1 {
		c := s[i]
		// Every C0 byte and the space itself act as a separator, so control bytes never leak into
		// the key and no two spellings of the same part stay apart.
		if c <= ' ' {
			pending_space = len(sb.buf) > 0
			continue
		}
		if pending_space {
			strings.write_byte(&sb, ' ')
			pending_space = false
		}
		if c >= 'A' && c <= 'Z' {
			c += 'a' - 'A'
		}
		strings.write_byte(&sb, c)
	}
	return strings.to_string(sb)
}

// ISO 10303-21 escape delimiters. Raw-string literals keep the backslashes verbatim.
@(private = "file")
BOM_P21_X2_OPEN :: `\X2\`
@(private = "file")
BOM_P21_X0_CLOSE :: `\X0\`

// Writes one code point as UTF-8 without trusting `utf8.encode_rune` for surrogate inputs.
@(private = "file")
bom_write_rune_utf8 :: proc(sb: ^strings.Builder, r: rune) {
	v := u32(r)
	encoded: [4]byte
	n := 0
	switch {
	case v < 0x80:
		encoded[0] = byte(v)
		n = 1
	case v < 0x800:
		encoded[0] = 0xC0 | byte(v >> 6)
		encoded[1] = 0x80 | byte(v & 0x3F)
		n = 2
	case v < 0x10000:
		encoded[0] = 0xE0 | byte(v >> 12)
		encoded[1] = 0x80 | byte((v >> 6) & 0x3F)
		encoded[2] = 0x80 | byte(v & 0x3F)
		n = 3
	case:
		encoded[0] = 0xF0 | byte(v >> 18)
		encoded[1] = 0x80 | byte((v >> 12) & 0x3F)
		encoded[2] = 0x80 | byte((v >> 6) & 0x3F)
		encoded[3] = 0x80 | byte(v & 0x3F)
		n = 4
	}
	for i := 0; i < n; i += 1 {
		strings.write_byte(sb, encoded[i])
	}
}

// Parses four hex digits of one UTF-16 code unit at `pos` (either case, as the standard allows).
@(private = "file")
bom_x2_hex4 :: proc(s: string, pos: int) -> (u16, bool) {
	if pos < 0 || pos + 4 > len(s) {
		return 0, false
	}
	value: u16 = 0
	for i := 0; i < 4; i += 1 {
		c := s[pos + i]
		digit: u16
		switch {
		case c >= '0' && c <= '9':
			digit = u16(c - '0')
		case c >= 'A' && c <= 'F':
			digit = u16(c - 'A') + 10
		case c >= 'a' && c <= 'f':
			digit = u16(c - 'a') + 10
		case:
			return 0, false
		}
		value = (value << 4) | digit
	}
	return value, true
}

// Decodes exactly one `\X2\<hex>\X0\` group at the head of `s` (one code unit, a high/low surrogate
// pair written as two adjacent units, or a run of units) and appends the UTF-8 text to `sb`. Returns
// the bytes consumed, or 0 when this is not a well-formed group — in which case nothing has been
// written, so the caller can copy the backslash verbatim. Lone surrogates and malformed pairs decode
// to U+FFFD instead of producing invalid UTF-8.
@(private = "file")
bom_unescape_x2 :: proc(sb: ^strings.Builder, s: string) -> int {
	if !strings.has_prefix(s, BOM_P21_X2_OPEN) {
		return 0
	}
	runes: [64]rune
	count := 0
	high := -1 // pending high surrogate code unit, or -1
	pos := len(BOM_P21_X2_OPEN)
	for {
		if pos > len(s) {
			return 0
		}
		if strings.has_prefix(s[pos:], BOM_P21_X0_CLOSE) {
			pos += len(BOM_P21_X0_CLOSE)
			break
		}
		unit, ok := bom_x2_hex4(s, pos)
		if !ok || count >= len(runes) {
			return 0
		}
		pos += 4
		if unit >= 0xD800 && unit <= 0xDBFF {
			if high >= 0 {
				// Two high surrogates in a row: the pending one is unpaired.
				runes[count] = utf8.RUNE_ERROR
				count += 1
			}
			high = int(unit)
			continue
		}
		if unit >= 0xDC00 && unit <= 0xDFFF {
			if high >= 0 {
				combined := 0x10000 + ((high - 0xD800) << 10) + (int(unit) - 0xDC00)
				runes[count] = rune(combined)
				high = -1
			} else {
				runes[count] = utf8.RUNE_ERROR // unpaired low surrogate
			}
			count += 1
			continue
		}
		if high >= 0 {
			if count + 2 > len(runes) {
				return 0
			}
			runes[count] = utf8.RUNE_ERROR
			count += 1
			high = -1
		}
		if count >= len(runes) {
			return 0
		}
		runes[count] = rune(unit)
		count += 1
	}
	if high >= 0 {
		if count >= len(runes) {
			return 0
		}
		runes[count] = utf8.RUNE_ERROR
		count += 1
	}
	if count == 0 {
		// `\X2\\X0\`: an empty group carries no text, so it is left verbatim rather than erased.
		return 0
	}
	for i := 0; i < count; i += 1 {
		bom_write_rune_utf8(sb, runes[i])
	}
	return pos
}

// Decodes the Part-21 string escapes of raw argument text: `''` -> `'`, `\\` -> `\`, and every
// well-formed `\X2\...\X0\` group -> UTF-8 (surrogate pairs combined). Every other directive
// (`\S\`, `\X4\`, `\P?\`...) and every malformed group is copied verbatim, so a hostile name can
// neither be truncated nor turned into bytes the caller did not ask for. Input without an apostrophe
// or backslash is returned as the same borrowed slice; otherwise the result lives in `allocator`.
@(private = "file")
bom_unescape :: proc(s: string, allocator: mem.Allocator) -> string {
	needs_decoding := false
	for i := 0; i < len(s); i += 1 {
		if s[i] == '\'' || s[i] == '\\' {
			needs_decoding = true
			break
		}
	}
	if !needs_decoding {
		return s
	}
	sb := strings.builder_make_len_cap(0, len(s), allocator)
	i := 0
	for i < len(s) {
		c := s[i]
		switch {
		case c == '\'':
			// `''` is the only legal apostrophe production inside a literal; a lone one cannot come
			// out of the parser, and is copied verbatim when it does.
			if i + 1 < len(s) && s[i + 1] == '\'' {
				strings.write_byte(&sb, '\'')
				i += 2
			} else {
				strings.write_byte(&sb, '\'')
				i += 1
			}
		case c == '\\':
			if consumed := bom_unescape_x2(&sb, s[i:]); consumed > 0 {
				i += consumed
				continue
			}
			if i + 1 < len(s) && s[i + 1] == '\\' {
				strings.write_byte(&sb, '\\')
				i += 2
				continue
			}
			// Unsupported directive: keep the backslash so the text stays readable and lossless.
			strings.write_byte(&sb, '\\')
			i += 1
		case:
			strings.write_byte(&sb, c)
			i += 1
		}
	}
	return strings.to_string(sb)
}

// Clones `s` into `allocator`, replacing every invalid UTF-8 byte with '?' so no downstream
// consumer (JSON, CSV, Markdown) can ever see a broken code unit. Valid input clones verbatim.
@(private = "file")
bom_sanitize_clone :: proc(s: string, allocator: mem.Allocator) -> string {
	if utf8.valid_string(s) {
		return strings.clone(s, allocator)
	}
	sb := strings.builder_make_len_cap(0, len(s), allocator)
	for i := 0; i < len(s); {
		r, size := utf8.decode_rune(s[i:])
		if size <= 0 {
			strings.write_byte(&sb, '?')
			i += 1
			continue
		}
		if r == utf8.RUNE_ERROR && size == 1 {
			strings.write_byte(&sb, '?')
			i += 1
			continue
		}
		strings.write_string(&sb, s[i:i + size])
		i += size
	}
	return strings.to_string(sb)
}

// True when the byte can start a spreadsheet formula (or a quote-prefixed one), which a CSV writer
// must neutralize. Tab and CR count because some importers strip them before evaluating the cell.
@(private = "file")
bom_csv_formula_prefix :: proc(c: byte) -> bool {
	switch c {
	case '=', '+', '-', '@', '\'', '\t', '\r':
		return true
	}
	return false
}

// RFC-4180 field writer hardened against spreadsheet formula injection: a field whose first byte can
// start a formula is always quoted and prefixed with a single quote, inner quotes are doubled, and
// control bytes other than tab collapse to spaces so a record never gains a stray line break. A
// field that already starts with a single quote is left alone, so re-rendering a report never grows
// another prefix on each pass.
@(private = "file")
bom_csv_field :: proc(sb: ^strings.Builder, s: string) {
	if !bom_csv_needs_quotes(s) {
		strings.write_string(sb, s)
		return
	}
	strings.write_byte(sb, '"')
	if len(s) > 0 && s[0] != '\'' && bom_csv_formula_prefix(s[0]) {
		strings.write_byte(sb, '\'')
	}
	for i := 0; i < len(s); i += 1 {
		c := s[i]
		switch {
		case c == '"':
			strings.write_string(sb, `""`)
		case c < 0x20 && c != '\t':
			strings.write_byte(sb, ' ')
		case:
			strings.write_byte(sb, c)
		}
	}
	strings.write_byte(sb, '"')
}

// Any C0 control byte, comma or double quote forces quoting; a formula-leading byte forces it too
// so bom_csv_field can inject the neutralizing prefix.
@(private = "file")
bom_csv_needs_quotes :: proc(s: string) -> bool {
	if len(s) > 0 && bom_csv_formula_prefix(s[0]) {
		return true
	}
	for i := 0; i < len(s); i += 1 {
		c := s[i]
		if c < 0x20 {
			return true
		}
		switch c {
		case ',', '"':
			return true
		}
	}
	return false
}

// Markdown cell writer: backslashes escape first (`\` -> `\\`) so an existing escape cannot absorb
// the pipe escape, then pipes, `<`, `>` and `&` are escaped, and control bytes become spaces.
@(private = "file")
bom_markdown_cell :: proc(sb: ^strings.Builder, s: string) {
	for i := 0; i < len(s); i += 1 {
		c := s[i]
		switch {
		case c == '\\':
			strings.write_string(sb, `\\`)
		case c == '|':
			strings.write_string(sb, `\|`)
		case c == '<':
			strings.write_string(sb, "&lt;")
		case c == '>':
			strings.write_string(sb, "&gt;")
		case c == '&':
			strings.write_string(sb, "&amp;")
		case c < 0x20:
			strings.write_byte(sb, ' ')
		case:
			strings.write_byte(sb, c)
		}
	}
}
