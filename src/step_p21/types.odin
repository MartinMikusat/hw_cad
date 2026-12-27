package step_p21

// Role: Zero-copy arena-backed ISO-10303-21 (STEP Part 21) document and typed value types.
// Wiring: Populated by parser.odin, swept by tools/p21_sweep, consumed by future B-rep STEP importer.

Schema_Kind :: enum u8 {
	Unknown,
	AP203,
	AP214,
	AP242,
}

Span_U32 :: struct {
	offset: u32,
	count:  u32,
}

Entity :: struct {
	id:         u32,
	type_name:  string,   // Empty for complex entities (see parts span)
	args_raw:   string,   // Raw slice inside outer (...) for lazy zero-copy parsing
	parts:      Span_U32, // Non-empty when is_complex == true (indices into File.complex_parts)
	is_complex: bool,
}

Complex_Part :: struct {
	type_name: string,
	args_raw:  string,
}

File :: struct {
	source:             []byte, // Borrowed caller buffer (must outlive File unless owned)
	schema:             Schema_Kind,
	raw_schema:         string,
	file_name:          string,
	originating_system: string,
	entities:           [dynamic]Entity,
	complex_parts:      [dynamic]Complex_Part,
	id_to_index:        map[u32]u32,
	// Flat dense id -> entity index table, sized `max_id + 1` when ids are dense enough that a
	// hash table would cost more than the array itself. `max(u32)` marks an absent id. When this
	// slice is non-empty it is authoritative and `id_to_index` stays empty.
	dense_index:        []u32,
	max_id:             u32,
	allocator:          type_of(context.allocator),
}

Value_Kind :: enum u8 {
	Null,       // $
	Derived,    // *
	Int,
	Real,
	String,
	Enum,       // .T., .F., .CURVE_FONT., ...
	Ref,        // #123
	Typed,      // KEYWORD(inner)
	List,       // (...)
}

Value :: struct {
	kind:     Value_Kind,
	int_val:  i64,
	real_val: f64,
	str_val:  string, // Slice into source (for String: excludes outer quotes; for Enum: excludes dots)
	ref_id:   u32,
	list:     Span_U32, // Slice into Parsed_Args.values
}

Parsed_Args :: struct {
	values: [dynamic]Value,
	top:    Span_U32,
}

Parse_Error :: struct {
	byte_offset: int,
	line:        u32,
	message:     string,
}

file_destroy :: proc(f: ^File) {
	if f.allocator.procedure == nil {
		return
	}
	delete(f.entities)
	delete(f.complex_parts)
	delete(f.id_to_index)
	if len(f.dense_index) > 0 {
		delete(f.dense_index, f.allocator)
	}
	f^ = {}
}

DENSE_ABSENT :: max(u32)

// Two loads (bounds test + array read) on the dense path instead of a ~15-cycle hash probe,
// which dominates reference resolution on multi-million-entity STEP files.
file_find_entity :: #force_inline proc(f: ^File, id: u32) -> (^Entity, bool) {
	n := len(f.dense_index)
	if n > 0 {
		if u64(id) >= u64(n) {
			return nil, false
		}
		idx := f.dense_index[id]
		if idx == DENSE_ABSENT {
			return nil, false
		}
		if int(idx) >= len(f.entities) {
			return nil, false
		}
		return &f.entities[idx], true
	}
	idx, ok := f.id_to_index[id]
	if !ok {
		return nil, false
	}
	return &f.entities[idx], true
}

parsed_args_destroy :: proc(pa: ^Parsed_Args) {
	delete(pa.values)
	pa^ = {}
}
