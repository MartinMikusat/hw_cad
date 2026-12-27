package step_brep

import "core:math"
import p21 "hwcad:step_p21"

// Role: Semantic STEP AP203/AP214/AP242 GD&T / PMI extractor.
// Wiring: Walks src/step_p21 entities (standalone and complex), maps tolerance/datum/dimension
// type names to PMI_Kind, and resolves LENGTH_MEASURE_WITH_UNIT magnitudes to millimeters.

PMI_Kind :: enum u8 {
	Flatness,
	Straightness,
	Circularity,
	Cylindricity,
	Perpendicularity,
	Parallelism,
	Angularity,
	Position,
	Concentricity,
	Symmetry,
	Profile_Surface,
	Profile_Line,
	Runout_Circular,
	Runout_Total,
	Dimensional_Size,
	Dimensional_Location,
	Datum,
}

PMI_Entry :: struct {
	entity_id: u32,
	kind:      PMI_Kind,
	name:      string, // Borrows the Part-21 source buffer owned by p21.File
	value_mm:  f64,    // Tolerance/dimension magnitude scaled to mm; 0 when has_value is false
	has_value: bool,
}

PMI_Summary :: struct {
	entries:     []PMI_Entry,
	gdt_count:   int,
	dim_count:   int,
	datum_count: int,
	tightest_mm: f64, // Smallest positive tolerance value found (0 when none)
	allocator:   type_of(context.allocator),
}

// Deepest #ref chain followed while resolving one measurement (tolerance -> measure -> unit).
PMI_MAX_RESOLVE_DEPTH :: 6

// Deepest nested typed/list value unwrapped while reading a single measure literal.
PMI_MAX_VALUE_DEPTH :: 4

// Complex-entity part slots walked per entity; a malformed entity may claim an absurd part count.
PMI_MAX_PARTS :: 4096

// PMI entries retained by one summary; bounds the growth of the output list.
PMI_MAX_ENTRIES :: 1 << 20

// Up-front capacity for the output list. PMI entities are a small fraction of a STEP file, so the
// reserve is a hint capped well below the entry cap.
PMI_RESERVE_HINT :: 1024

pmi_summary_destroy :: proc(ps: ^PMI_Summary) {
	if ps.allocator.procedure == nil {
		return
	}
	delete(ps.entries, ps.allocator)
	ps^ = {}
}

// Maps an AP203/AP214/AP242 (sub)type name onto a PMI_Kind.
pmi_kind_from_name :: proc(type_name: string) -> (kind: PMI_Kind, ok: bool) {
	switch type_name {
	case "FLATNESS_TOLERANCE":               return .Flatness, true
	case "STRAIGHTNESS_TOLERANCE":           return .Straightness, true
	case "ROUNDNESS_TOLERANCE", "CIRCULARITY_TOLERANCE":
		return .Circularity, true
	case "CYLINDRICITY_TOLERANCE":           return .Cylindricity, true
	case "PERPENDICULARITY_TOLERANCE":       return .Perpendicularity, true
	case "PARALLELISM_TOLERANCE":            return .Parallelism, true
	case "ANGULARITY_TOLERANCE":             return .Angularity, true
	case "POSITION_TOLERANCE":               return .Position, true
	case "CONCENTRICITY_TOLERANCE", "COAXIALITY_TOLERANCE":
		return .Concentricity, true
	case "SYMMETRY_TOLERANCE":               return .Symmetry, true
	case "SURFACE_PROFILE_TOLERANCE":        return .Profile_Surface, true
	case "LINE_PROFILE_TOLERANCE":           return .Profile_Line, true
	case "CIRCULAR_RUNOUT_TOLERANCE":        return .Runout_Circular, true
	case "TOTAL_RUNOUT_TOLERANCE":           return .Runout_Total, true
	case "DIMENSIONAL_SIZE":                 return .Dimensional_Size, true
	case "DIMENSIONAL_LOCATION":             return .Dimensional_Location, true
	case "DATUM", "DATUM_FEATURE":           return .Datum, true
	}
	return .Flatness, false
}

pmi_is_measure_name :: proc(type_name: string) -> bool {
	return type_name == "LENGTH_MEASURE_WITH_UNIT" ||
		type_name == "POSITIVE_LENGTH_MEASURE_WITH_UNIT" ||
		type_name == "MEASURE_WITH_UNIT"
}

// Strict length-unit entities carry a bare magnitude at argument 0. Generic MEASURE_WITH_UNIT also
// wraps angles, masses, and counts, so it only resolves through a typed LENGTH_MEASURE(...) /
// POSITIVE_LENGTH_MEASURE(...) value and is never scaled blindly by the length scale.
pmi_is_strict_length_unit_name :: proc(type_name: string) -> bool {
	return type_name == "LENGTH_MEASURE_WITH_UNIT" || type_name == "POSITIVE_LENGTH_MEASURE_WITH_UNIT"
}

// Typed value wrappers that unambiguously denote a length magnitude.
pmi_is_length_measure_keyword :: proc(keyword: string) -> bool {
	return keyword == "LENGTH_MEASURE" || keyword == "POSITIVE_LENGTH_MEASURE"
}

pmi_is_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

// Bounds-checked view over `count` parsed values starting at `offset`. parse_args can hand back a
// truncated value table for a malformed source, so every index into it is validated first.
pmi_args_span_ok :: proc(pa: ^p21.Parsed_Args, offset: u32, count: u32) -> bool {
	if pa == nil {
		return false
	}
	return u64(offset) + u64(count) <= u64(len(pa.values))
}

// Bounds-checked access into f.complex_parts for part `i` of one complex entity.
pmi_part_index_ok :: proc(f: ^p21.File, offset: u32, i: u32) -> bool {
	if f == nil {
		return false
	}
	return u64(offset) + u64(i) < u64(len(f.complex_parts))
}

// Scales one magnitude to millimeters, rejecting NaN/Inf inputs, overflow products, and negative
// magnitudes so no bogus number reaches an entry or tightest_mm.
pmi_scaled_finite :: proc(magnitude: f64, scale_mm: f64) -> (f64, bool) {
	if !pmi_is_finite(magnitude) || !pmi_is_finite(scale_mm) {
		return 0, false
	}
	mm := magnitude * scale_mm
	if !pmi_is_finite(mm) || mm < 0 {
		return 0, false
	}
	return mm, true
}

// Unwraps one argument value into a scaled magnitude. A typed wrapper must be LENGTH_MEASURE /
// POSITIVE_LENGTH_MEASURE, and `allow_bare` admits an unwrapped Real/Int only for argument slots
// known to hold a length, never for arbitrary scalars in unrelated argument positions.
pmi_value_mm :: proc(
	pa: ^p21.Parsed_Args,
	v: p21.Value,
	scale_mm: f64,
	allow_bare: bool,
	depth: int,
) -> (f64, bool) {
	if depth > PMI_MAX_VALUE_DEPTH || pa == nil {
		return 0, false
	}
	#partial switch v.kind {
	case .Real:
		if !allow_bare {
			return 0, false
		}
		return pmi_scaled_finite(v.real_val, scale_mm)
	case .Int:
		if !allow_bare {
			return 0, false
		}
		return pmi_scaled_finite(f64(v.int_val), scale_mm)
	case .Typed:
		// PLANE_ANGLE_MEASURE(0.5), COUNT_MEASURE(3), MASS_MEASURE(...), ... are not lengths.
		if !pmi_is_length_measure_keyword(v.str_val) || v.list.count < 1 {
			return 0, false
		}
		if !pmi_args_span_ok(pa, v.list.offset, 1) {
			return 0, false
		}
		return pmi_value_mm(pa, pa.values[v.list.offset], scale_mm, true, depth + 1)
	case .List:
		if v.list.count < 1 || !pmi_args_span_ok(pa, v.list.offset, 1) {
			return 0, false
		}
		return pmi_value_mm(pa, pa.values[v.list.offset], scale_mm, allow_bare, depth + 1)
	case .Null, .Derived, .String, .Enum, .Ref:
		return 0, false
	}
	return 0, false
}

// Resolves the magnitude stored at argument 0 of one measure-with-unit entity or complex part.
// Arguments are parsed into context.temp_allocator and released before returning, so nothing
// leaks into the summary's allocator.
pmi_measure_args_mm :: proc(
	args_raw: string,
	scale_mm: f64,
	allow_bare: bool,
	depth := 0,
) -> (f64, bool) {
	if depth > PMI_MAX_RESOLVE_DEPTH {
		return 0, false
	}
	pa := p21.parse_args(args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	if pa.top.count < 1 || !pmi_args_span_ok(&pa, pa.top.offset, pa.top.count) {
		return 0, false
	}
	return pmi_value_mm(&pa, pa.values[pa.top.offset], scale_mm, allow_bare, depth)
}

// Resolves the magnitude of the entity `id` when it is a length measure with unit (standalone or
// as one part of a complex entity).
pmi_measure_mm_from_entity :: proc(
	f: ^p21.File,
	id: u32,
	scale_mm: f64,
	depth := 0,
	visited: ^[PMI_MAX_RESOLVE_DEPTH + 1]u32 = nil,
) -> (f64, bool) {
	if f == nil || depth > PMI_MAX_RESOLVE_DEPTH {
		return 0, false
	}
	// Reject cycles in #ref chains so self/mutual references cannot fan out to k^6 parses.
	local_visited: [PMI_MAX_RESOLVE_DEPTH + 1]u32
	vbuf := visited
	if vbuf == nil {
		vbuf = &local_visited
	}
	for i in 0 ..< depth {
		if vbuf[i] == id {
			return 0, false
		}
	}
	vbuf[depth] = id
	ent, found := p21.file_find_entity(f, id)
	if !found {
		return 0, false
	}
	if ent.is_complex {
		parts := min(ent.parts.count, u32(PMI_MAX_PARTS))
		for i := u32(0); i < parts; i += 1 {
			if !pmi_part_index_ok(f, ent.parts.offset, i) {
				continue
			}
			part := f.complex_parts[ent.parts.offset + i]
			if !pmi_is_measure_name(part.type_name) {
				continue
			}
			allow_bare := pmi_is_strict_length_unit_name(part.type_name)
			if v, ok := pmi_measure_args_mm(part.args_raw, scale_mm, allow_bare, depth + 1); ok {
				return v, true
			}
		}
		return 0, false
	}
	if !pmi_is_measure_name(ent.type_name) {
		return 0, false
	}
	allow_bare := pmi_is_strict_length_unit_name(ent.type_name)
	return pmi_measure_args_mm(ent.args_raw, scale_mm, allow_bare, depth + 1)
}

// Scans one raw argument list of a tolerance/dimension entity for a length magnitude: a #ref to a
// length measure-with-unit entity, or an inline typed LENGTH_MEASURE(...) /
// POSITIVE_LENGTH_MEASURE(...) literal. Bare numbers in unrelated argument positions (indexes,
// angle magnitudes, counts) are deliberately ignored.
pmi_scan_args_measure_mm :: proc(
	f: ^p21.File,
	args_raw: string,
	scale_mm: f64,
	depth := 0,
	visited: ^[PMI_MAX_RESOLVE_DEPTH + 1]u32 = nil,
) -> (f64, bool) {
	if depth > PMI_MAX_RESOLVE_DEPTH {
		return 0, false
	}
	pa := p21.parse_args(args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	if !pmi_args_span_ok(&pa, pa.top.offset, pa.top.count) {
		return 0, false
	}

	base := pa.top.offset
	for i := u32(0); i < pa.top.count; i += 1 {
		v := pa.values[base + i]
		#partial switch v.kind {
		case .Ref:
			if mv, ok := pmi_measure_mm_from_entity(f, v.ref_id, scale_mm, depth + 1, visited); ok {
				return mv, true
			}
		case .Typed, .List:
			if mv, ok := pmi_value_mm(&pa, v, scale_mm, false, 0); ok {
				return mv, true
			}
		case .Real, .Int, .Null, .Derived, .String, .Enum:
			continue
		}
	}
	return 0, false
}

// First non-empty string literal in an argument list; slices the Part-21 source buffer.
pmi_first_name :: proc(args_raw: string) -> string {
	pa := p21.parse_args(args_raw, context.temp_allocator)
	defer p21.parsed_args_destroy(&pa)
	if !pmi_args_span_ok(&pa, pa.top.offset, pa.top.count) {
		return ""
	}

	base := pa.top.offset
	for i := u32(0); i < pa.top.count; i += 1 {
		v := pa.values[base + i]
		if v.kind == .String && len(v.str_val) > 0 {
			return v.str_val
		}
	}
	return ""
}

pmi_entity_kind :: proc(
	f: ^p21.File,
	ent: p21.Entity,
) -> (kind: PMI_Kind, name: string, ok: bool) {
	kind = .Flatness
	if !ent.is_complex {
		// Type-name test happens before any argument parsing: non-PMI entities, which are the vast
		// majority of a STEP file, never touch the argument parser.
		k, k_ok := pmi_kind_from_name(ent.type_name)
		if !k_ok {
			return .Flatness, "", false
		}
		return k, pmi_first_name(ent.args_raw), true
	}
	if f == nil {
		return kind, "", false
	}
	name_found := false
	parts := min(ent.parts.count, u32(PMI_MAX_PARTS))
	for i := u32(0); i < parts; i += 1 {
		if !pmi_part_index_ok(f, ent.parts.offset, i) {
			continue
		}
		part := f.complex_parts[ent.parts.offset + i]
		k, k_ok := pmi_kind_from_name(part.type_name)
		if !k_ok {
			continue
		}
		if !ok {
			kind = k
			ok = true
		}
		if !name_found {
			name = pmi_first_name(part.args_raw)
			name_found = len(name) > 0
		}
	}
	return kind, name, ok
}

pmi_entity_measure_mm :: proc(
	f: ^p21.File,
	ent: p21.Entity,
	scale_mm: f64,
	depth := 0,
) -> (f64, bool) {
	if f == nil || depth > PMI_MAX_RESOLVE_DEPTH {
		return 0, false
	}
	if !ent.is_complex {
		visited: [PMI_MAX_RESOLVE_DEPTH + 1]u32
		visited[0] = ent.id
		return pmi_scan_args_measure_mm(f, ent.args_raw, scale_mm, depth + 1, &visited)
	}
	// Complex tolerance entities may carry the magnitude in their own part args or in a sibling
	// LENGTH_MEASURE_WITH_UNIT part, so every part is scanned in declaration order.
	visited: [PMI_MAX_RESOLVE_DEPTH + 1]u32
	visited[0] = ent.id
	parts := min(ent.parts.count, u32(PMI_MAX_PARTS))
	for i := u32(0); i < parts; i += 1 {
		if !pmi_part_index_ok(f, ent.parts.offset, i) {
			continue
		}
		part := f.complex_parts[ent.parts.offset + i]
		if pmi_is_strict_length_unit_name(part.type_name) {
			if v, ok := pmi_measure_args_mm(part.args_raw, scale_mm, true, depth + 1); ok {
				return v, true
			}
		}
		if v, ok := pmi_scan_args_measure_mm(f, part.args_raw, scale_mm, depth + 1, &visited); ok {
			return v, true
		}
	}
	return 0, false
}

// Extracts every GD&T, datum, and dimensional PMI entity reachable from `f.entities`.
// `scale_mm` converts file length units to millimeters (see detect_length_scale_mm). A scale that is
// not strictly positive and finite yields an empty summary: scaling by it would report bogus
// magnitudes instead of a diagnosable failure.
extract_pmi_summary :: proc(
	f: ^p21.File,
	scale_mm := 1.0,
	allocator := context.allocator,
) -> PMI_Summary {
	res := PMI_Summary{allocator = allocator}
	if f == nil {
		return res
	}
	if !(scale_mm > 0 && pmi_is_finite(scale_mm)) {
		return res
	}

	list := make([dynamic]PMI_Entry, 0, min(len(f.entities), PMI_RESERVE_HINT), allocator)
	defer delete(list)

	for ent in f.entities {
		// Cheap type-name filter runs before any argument parsing, and only PMI entities are parsed.
		kind, name, is_pmi := pmi_entity_kind(f, ent)
		if !is_pmi {
			continue
		}
		if len(list) >= PMI_MAX_ENTRIES {
			break
		}

		value_mm: f64 = 0
		has_value := false
		if kind != .Datum {
			value_mm, has_value = pmi_entity_measure_mm(f, ent, scale_mm, 0)
			// Never publish a NaN/Inf/negative magnitude: it would poison tightest_mm and any
			// consumer math.
			if has_value && (!pmi_is_finite(value_mm) || value_mm < 0) {
				value_mm = 0
				has_value = false
			}
		}

		append(&list, PMI_Entry {
			entity_id = ent.id,
			kind      = kind,
			name      = name,
			value_mm  = value_mm,
			has_value = has_value,
		})

		switch kind {
		case .Dimensional_Size, .Dimensional_Location:
			res.dim_count += 1
		case .Datum:
			res.datum_count += 1
		case .Flatness,
		     .Straightness,
		     .Circularity,
		     .Cylindricity,
		     .Perpendicularity,
		     .Parallelism,
		     .Angularity,
		     .Position,
		     .Concentricity,
		     .Symmetry,
		     .Profile_Surface,
		     .Profile_Line,
		     .Runout_Circular,
		     .Runout_Total:
			res.gdt_count += 1
		}

		if has_value && value_mm > 0 {
			if res.tightest_mm == 0 || value_mm < res.tightest_mm {
				res.tightest_mm = value_mm
			}
		}
	}

	if len(list) > 0 {
		res.entries = make([]PMI_Entry, len(list), allocator)
		copy(res.entries, list[:])
	}
	return res
}
