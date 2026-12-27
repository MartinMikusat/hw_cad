package step_brep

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

// Unwraps one argument value into a scaled magnitude. Handles bare reals, typed measures such as
// LENGTH_MEASURE(0.05) / POSITIVE_LENGTH_MEASURE(1.), and nested lists.
pmi_value_mm :: proc(
	pa: ^p21.Parsed_Args,
	v: p21.Value,
	scale_mm: f64,
	depth: int,
) -> (f64, bool) {
	if depth > PMI_MAX_VALUE_DEPTH {
		return 0, false
	}
	switch v.kind {
	case .Real:
		return v.real_val * scale_mm, true
	case .Int:
		return f64(v.int_val) * scale_mm, true
	case .Typed, .List:
		if v.list.count >= 1 {
			return pmi_value_mm(pa, pa.values[v.list.offset], scale_mm, depth + 1)
		}
	case .Null, .Derived, .String, .Enum, .Ref:
		return 0, false
	}
	return 0, false
}

// Resolves the magnitude of the entity `id` when it is a length measure with unit (standalone or
// as one part of a complex entity).
pmi_measure_mm_from_entity :: proc(
	f: ^p21.File,
	id: u32,
	scale_mm: f64,
	allocator := context.allocator,
	depth := 0,
) -> (f64, bool) {
	if depth > PMI_MAX_RESOLVE_DEPTH {
		return 0, false
	}
	ent, found := p21.file_find_entity(f, id)
	if !found {
		return 0, false
	}
	if ent.is_complex {
		for i := u32(0); i < ent.parts.count; i += 1 {
			part := f.complex_parts[ent.parts.offset + i]
			if !pmi_is_measure_name(part.type_name) {
				continue
			}
			if v, ok := pmi_scan_args_measure_mm(f, part.args_raw, scale_mm, allocator, depth + 1); ok {
				return v, true
			}
		}
		return 0, false
	}
	if !pmi_is_measure_name(ent.type_name) {
		return 0, false
	}
	return pmi_scan_args_measure_mm(f, ent.args_raw, scale_mm, allocator, depth + 1)
}

// Scans one raw argument list in order for the first magnitude it can resolve: either an inline
// measure literal or a #ref to a LENGTH_MEASURE_WITH_UNIT (direct or complex).
pmi_scan_args_measure_mm :: proc(
	f: ^p21.File,
	args_raw: string,
	scale_mm: f64,
	allocator := context.allocator,
	depth := 0,
) -> (f64, bool) {
	if depth > PMI_MAX_RESOLVE_DEPTH {
		return 0, false
	}
	pa := p21.parse_args(args_raw, allocator)
	defer p21.parsed_args_destroy(&pa)

	for i := u32(0); i < pa.top.count; i += 1 {
		v := pa.values[pa.top.offset + i]
		switch v.kind {
		case .Ref:
			if mv, ok := pmi_measure_mm_from_entity(f, v.ref_id, scale_mm, allocator, depth + 1); ok {
				return mv, true
			}
		case .Real, .Int, .Typed, .List:
			if mv, ok := pmi_value_mm(&pa, v, scale_mm, 0); ok {
				return mv, true
			}
		case .Null, .Derived, .String, .Enum:
			continue
		}
	}
	return 0, false
}

// First non-empty string literal in an argument list; slices the Part-21 source buffer.
pmi_first_name :: proc(args_raw: string, allocator := context.allocator) -> string {
	pa := p21.parse_args(args_raw, allocator)
	defer p21.parsed_args_destroy(&pa)

	for i := u32(0); i < pa.top.count; i += 1 {
		v := pa.values[pa.top.offset + i]
		if v.kind == .String && len(v.str_val) > 0 {
			return v.str_val
		}
	}
	return ""
}

pmi_entity_kind :: proc(
	f: ^p21.File,
	ent: p21.Entity,
	allocator := context.allocator,
) -> (kind: PMI_Kind, name: string, ok: bool) {
	kind = .Flatness
	if !ent.is_complex {
		k, k_ok := pmi_kind_from_name(ent.type_name)
		if !k_ok {
			return kind, "", false
		}
		return k, pmi_first_name(ent.args_raw, allocator), true
	}
	for i := u32(0); i < ent.parts.count; i += 1 {
		part := f.complex_parts[ent.parts.offset + i]
		k, k_ok := pmi_kind_from_name(part.type_name)
		if !k_ok {
			continue
		}
		if !ok {
			kind = k
			ok = true
		}
		if len(name) == 0 {
			name = pmi_first_name(part.args_raw, allocator)
		}
	}
	return kind, name, ok
}

pmi_entity_measure_mm :: proc(
	f: ^p21.File,
	ent: p21.Entity,
	scale_mm: f64,
	allocator := context.allocator,
) -> (f64, bool) {
	if !ent.is_complex {
		return pmi_scan_args_measure_mm(f, ent.args_raw, scale_mm, allocator, 0)
	}
	// Complex tolerance entities may carry the magnitude in their own part args or in a sibling
	// LENGTH_MEASURE_WITH_UNIT part, so every part is scanned in declaration order.
	for i := u32(0); i < ent.parts.count; i += 1 {
		part := f.complex_parts[ent.parts.offset + i]
		if v, ok := pmi_scan_args_measure_mm(f, part.args_raw, scale_mm, allocator, 0); ok {
			return v, true
		}
	}
	return 0, false
}

// Extracts every GD&T, datum, and dimensional PMI entity reachable from `f.entities`.
// `scale_mm` converts file length units to millimeters (see detect_length_scale_mm).
extract_pmi_summary :: proc(
	f: ^p21.File,
	scale_mm := 1.0,
	allocator := context.allocator,
) -> PMI_Summary {
	res := PMI_Summary{allocator = allocator}
	if f == nil {
		return res
	}

	list := make([dynamic]PMI_Entry, allocator)
	defer delete(list)

	for ent in f.entities {
		kind, name, is_pmi := pmi_entity_kind(f, ent, allocator)
		if !is_pmi {
			continue
		}

		value_mm: f64 = 0
		has_value := false
		if kind != .Datum {
			value_mm, has_value = pmi_entity_measure_mm(f, ent, scale_mm, allocator)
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
