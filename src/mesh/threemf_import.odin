package mesh

import "core:compress/deflate"
import "core:fmt"
import "core:math"
import "core:os"
import "core:strconv"
import "core:strings"

// Role: Pure-Odin 3MF (`.3mf`) OPC/ZIP archive importer for Tri_Mesh.
// Wiring: Inverse of threemf_encode in threemf_export.odin. The archive is walked entry by
//         entry through its local file headers, the `3D/3dmodel.model` part is accepted when
//         it is STORED (method 0) or DEFLATE (method 8) and its uncompressed payload matches
//         the recorded IEEE CRC-32 exactly, and the `<vertex>` / `<triangle>` elements are
//         parsed into a triangle soup handed to mesh_from_triangles (one explicit allocator,
//         no globals). Every offset, length, count, and vertex index is bounds-checked.
// Scope: geometry is collected from every `<object>` in object-local coordinates and merged;
//        `<build>` `<item transform>` / `<components>` `<component transform>` placement is not
//        composed yet, so multi-part assemblies import as a superposition of their parts at the
//        origin rather than in their placed positions.

THREEMF_ZIP_METHOD_DEFLATE :: u16(8)
THREEMF_ZIP_CD_FILE_HDR    :: u32(0x02014b50)
THREEMF_ZIP64_EOCD_LOC     :: u32(0x07064b50)
THREEMF_ZIP64_EOCD         :: u32(0x06064b50)
MAX_THREEMF_MODEL_BYTES    :: 256 * 1024 * 1024
// Whole-archive cap for the path entry point: a hostile `.3mf` on disk must not be slurped into
// memory only to discover that its model part is oversized.
MAX_THREEMF_ARCHIVE_BYTES  :: i64(512 * 1024 * 1024)
// Upper bound on the speculative inflate reservation, so a ZIP-bomb header cannot force a
// 256 MB up-front allocation before a single byte has been inflated.
THREEMF_INFLATE_PREALLOC   :: 8 * 1024 * 1024
// Largest coordinate magnitude accepted after unit scaling. 1e12 mm is 1e9 m, far beyond any
// printable part, so this only rejects hostile payloads that would poison bounds/volume math.
MAX_THREEMF_COORD          :: f64(1.0e12)
// Hard element caps: the model payload is attacker-controlled, so counts are bounded before
// any append so a tiny archive cannot drive unbounded allocation.
MAX_THREEMF_VERTS          :: 16_000_000
MAX_THREEMF_TRIS           :: 32_000_000

@(private = "file")
threemf_import_u64 :: proc(b: []byte, off: int) -> u64 {
	lo := u64(threemf_import_u32(b, off))
	hi := u64(threemf_import_u32(b, off + 4))
	return lo | (hi << 32)
}

@(private = "file")
ThreeMf_CD_Entry :: struct {
	found:       bool,
	method:      u16,
	crc:         u32,
	csize:       int,
	usize:       int,
	local_off:   int,
	err_msg:     string,
}

// Locate `3D/3dmodel.model` via the ZIP Central Directory (handles streaming flag 0x0008 & ZIP64).
@(private = "file")
threemf_find_model_via_cd :: proc(data: []byte) -> ThreeMf_CD_Entry {
	n := len(data)
	if n < 22 {
		return {}
	}
	min_off := max(0, n - 22 - 65535)
	eocd := -1
	for i := n - 22; i >= min_off; i -= 1 {
		if threemf_import_u32(data, i) == THREEMF_ZIP_EOCD {
			comment_len := int(threemf_import_u16(data, i + 20))
			if i + 22 + comment_len == n {
				eocd = i
				break
			}
		}
	}
	if eocd < 0 {
		return {}
	}
	cd_size := u64(threemf_import_u32(data, eocd + 12))
	cd_off := u64(threemf_import_u32(data, eocd + 16))
	cd_entries := u64(threemf_import_u16(data, eocd + 10))

	// Check for ZIP64 End of Central Directory Locator right before EOCD.
	if eocd >= 20 && threemf_import_u32(data, eocd - 20) == THREEMF_ZIP64_EOCD_LOC {
		z64_off := threemf_import_u64(data, eocd - 12)
		// Reject via subtraction so an attacker-chosen u64 offset cannot wrap the bounds test.
		if u64(n) >= 56 && z64_off <= u64(n) - 56 && threemf_import_u32(data, int(z64_off)) == THREEMF_ZIP64_EOCD {
			cd_entries = threemf_import_u64(data, int(z64_off) + 32)
			cd_size = threemf_import_u64(data, int(z64_off) + 40)
			cd_off = threemf_import_u64(data, int(z64_off) + 48)
		}
	}
	if cd_off >= u64(n) || cd_size > u64(n) - cd_off {
		return {}
	}

	p := int(cd_off)
	cd_end := int(cd_off + cd_size)
	for idx := u64(0); idx < cd_entries && p + 46 <= cd_end; idx += 1 {
		if threemf_import_u32(data, p) != THREEMF_ZIP_CD_FILE_HDR {
			break
		}
		method := threemf_import_u16(data, p + 10)
		crc := threemf_import_u32(data, p + 16)
		csize := u64(threemf_import_u32(data, p + 20))
		usize := u64(threemf_import_u32(data, p + 24))
		name_len := int(threemf_import_u16(data, p + 28))
		extra_len := int(threemf_import_u16(data, p + 30))
		comment_len := int(threemf_import_u16(data, p + 32))
		local_off := u64(threemf_import_u32(data, p + 42))

		name_off := p + 46
		extra_off := name_off + name_len
		next_p := extra_off + extra_len + comment_len
		if next_p > cd_end || next_p > n {
			break
		}
		if threemf_import_is_model_part(data[name_off:name_off + name_len]) {
			// Parse ZIP64 extended information extra field (header ID 0x0001) when sentinel values appear.
			ep := extra_off
			ep_end := extra_off + extra_len
			for ep + 4 <= ep_end {
				eid := threemf_import_u16(data, ep)
				elen := int(threemf_import_u16(data, ep + 2))
				ep += 4
				if ep + elen > ep_end { break }
				if eid == 0x0001 {
					fp := ep
					if usize == 0xffff_ffff && fp + 8 <= ep + elen {
						usize = threemf_import_u64(data, fp); fp += 8
					}
					if csize == 0xffff_ffff && fp + 8 <= ep + elen {
						csize = threemf_import_u64(data, fp); fp += 8
					}
					if local_off == 0xffff_ffff && fp + 8 <= ep + elen {
						local_off = threemf_import_u64(data, fp); fp += 8
					}
				}
				ep += elen
			}
			if usize > u64(MAX_THREEMF_MODEL_BYTES) {
				return ThreeMf_CD_Entry{err_msg = fmt.tprintf("threemf_load_bytes: part %q declares %d bytes, exceeding safety limit", THREEMF_PART_MODEL, usize)}
			}
			// Subtraction-only bounds so a hostile ZIP64 local offset cannot wrap past the check.
			if u64(n) < u64(THREEMF_LOCAL_HEADER_BYTES) ||
			   local_off > u64(n) - u64(THREEMF_LOCAL_HEADER_BYTES) ||
			   csize > u64(n) - local_off {
				return ThreeMf_CD_Entry{err_msg = fmt.tprintf("threemf_load_bytes: central directory entry for %q runs past archive end", THREEMF_PART_MODEL)}
			}
			// The local header must agree with the central directory on the compression method;
			// a mismatch means one of the two records was rewritten and the payload is unusable.
			if local_method := threemf_import_u16(data, int(local_off) + 8); local_method != method {
				return ThreeMf_CD_Entry{err_msg = fmt.tprintf(
					"threemf_load_bytes: part %q declares ZIP compression method %d (%s) in its central directory but %d (%s) in its local header; the archive is corrupt",
					THREEMF_PART_MODEL,
					method,
					threemf_import_method_name(method),
					local_method,
					threemf_import_method_name(local_method),
				)}
			}
			// The local header must also name the same part: a central directory entry that
			// points at another member's payload would otherwise be inflated and CRC-checked as
			// if it were the model payload.
			local_name_len := int(threemf_import_u16(data, int(local_off) + 26))
			if u64(local_name_len) > u64(n) - local_off - u64(THREEMF_LOCAL_HEADER_BYTES) {
				return ThreeMf_CD_Entry{err_msg = fmt.tprintf(
					"threemf_load_bytes: local header for %q declares a %d-byte name that runs past the %d-byte archive end",
					THREEMF_PART_MODEL,
					local_name_len,
					n,
				)}
			}
			local_name_off := int(local_off) + THREEMF_LOCAL_HEADER_BYTES
			if !threemf_import_is_model_part(data[local_name_off:local_name_off + local_name_len]) {
				return ThreeMf_CD_Entry{err_msg = fmt.tprintf(
					"threemf_load_bytes: central directory lists %q but its local header names a different archive member; the archive is corrupt",
					THREEMF_PART_MODEL,
				)}
			}
			return ThreeMf_CD_Entry{
				found     = true,
				method    = method,
				crc       = crc,
				csize     = int(csize),
				usize     = int(usize),
				local_off = int(local_off),
			}
		}
		p = next_p
	}
	return {}
}

// Read a little-endian u16. Callers guarantee off + 2 <= len(b).
@(private = "file")
threemf_import_u16 :: proc(b: []byte, off: int) -> u16 {
	return u16(b[off]) | u16(b[off + 1]) << 8
}

// Read a little-endian u32. Callers guarantee off + 4 <= len(b).
@(private = "file")
threemf_import_u32 :: proc(b: []byte, off: int) -> u32 {
	lo := u32(b[off + 0]) | u32(b[off + 1]) << 8
	hi := u32(b[off + 2]) | u32(b[off + 3]) << 8
	return lo | hi << 16
}

// ASCII lowercase of one byte (locale-free, no allocation).
@(private = "file")
threemf_import_lower :: proc(c: byte) -> byte {
	if c >= 'A' && c <= 'Z' {
		return c + 32
	}
	return c
}

// Case-insensitive ASCII string equality.
@(private = "file")
threemf_import_eq_ci :: proc(a, b: string) -> bool {
	if len(a) != len(b) {
		return false
	}
	for i := 0; i < len(a); i += 1 {
		if threemf_import_lower(a[i]) != threemf_import_lower(b[i]) {
			return false
		}
	}
	return true
}

// Case-insensitive ASCII substring test (no allocation, used for DTD/entity screening).
@(private = "file")
threemf_import_contains_ci :: proc(s: string, lit: string) -> bool {
	if len(lit) == 0 || len(s) < len(lit) {
		return false
	}
	for i := 0; i + len(lit) <= len(s); i += 1 {
		match := true
		for k := 0; k < len(lit); k += 1 {
			if threemf_import_lower(s[i + k]) != threemf_import_lower(lit[k]) {
				match = false
				break
			}
		}
		if match {
			return true
		}
	}
	return false
}

// Case-insensitive ASCII comparison of a raw ZIP entry name against a literal path.
// `\` and `/` are treated as the same separator so Windows-produced archives still load.
@(private = "file")
threemf_import_name_eq :: proc(name: []byte, want: string) -> bool {
	if len(name) != len(want) {
		return false
	}
	for i := 0; i < len(name); i += 1 {
		c := name[i]
		if c == '\\' {
			c = '/'
		}
		if threemf_import_lower(c) != threemf_import_lower(want[i]) {
			return false
		}
	}
	return true
}

// True when a ZIP entry name addresses the 3D model part (`3D/3dmodel.model`, any case).
@(private = "file")
threemf_import_is_model_part :: proc(name: []byte) -> bool {
	if threemf_import_name_eq(name, THREEMF_PART_MODEL) {
		return true
	}
	// Some producers prefix the part with a package root (`/3D/3dmodel.model`); accept any path
	// that ends in the model part name, but only at a real path boundary so entries such as
	// `not3dmodel.model` or `evil3dmodel.model` are not mistaken for the model part.
	suffix := "3dmodel.model"
	if len(name) <= len(suffix) {
		return false
	}
	if !threemf_import_name_eq(name[len(name) - len(suffix):], suffix) {
		return false
	}
	sep := name[len(name) - len(suffix) - 1]
	return sep == '/' || sep == '\\'
}

// Human-readable ZIP compression method, so "not STORED" errors name what was found.
@(private = "file")
threemf_import_method_name :: proc(method: u16) -> string {
	switch method {
	case 0:
		return "STORED"
	case 1:
		return "SHRUNK"
	case 6:
		return "IMPLODED"
	case 8:
		return "DEFLATE"
	case 9:
		return "DEFLATE64"
	case 12:
		return "BZIP2"
	case 14:
		return "LZMA"
	case 93:
		return "ZSTD"
	case 95:
		return "XZ"
	case 98:
		return "PPMD"
	}
	return "UNKNOWN"
}

// Index of `needle` in s at or after `from`, or -1.
@(private = "file")
threemf_import_index_from :: proc(s: string, from: int, needle: string) -> int {
	if from >= len(s) {
		return -1
	}
	k := strings.index(s[from:], needle)
	if k < 0 {
		return -1
	}
	return from + k
}

// True for ASCII XML whitespace.
@(private = "file")
threemf_import_ws :: proc(c: byte) -> bool {
	return c == ' ' || c == '\t' || c == '\r' || c == '\n'
}

// Strip an XML namespace prefix (`ns:name` -> `name`).
@(private = "file")
threemf_import_local_name :: proc(name: string) -> string {
	for i := len(name) - 1; i >= 0; i -= 1 {
		if name[i] == ':' {
			return name[i + 1:]
		}
	}
	return name
}

// Look up one attribute value inside a tag body (everything after the element name).
// Handles arbitrary attribute order, single or double quotes, and namespace prefixes.
@(private = "file")
threemf_import_attr :: proc(attrs, want: string) -> (val: string, found: bool) {
	i := 0
	for i < len(attrs) {
		for i < len(attrs) && (threemf_import_ws(attrs[i]) || attrs[i] == '/') {
			i += 1
		}
		if i >= len(attrs) {
			break
		}

		name_start := i
		for i < len(attrs) && !threemf_import_ws(attrs[i]) && attrs[i] != '=' && attrs[i] != '/' {
			i += 1
		}
		name_end := i
		name := threemf_import_local_name(attrs[name_start:name_end])

		for i < len(attrs) && threemf_import_ws(attrs[i]) {
			i += 1
		}
		if i >= len(attrs) || attrs[i] != '=' {
			// Not a `name=value` pair; resume at the next whitespace-delimited token.
			for i < len(attrs) && !threemf_import_ws(attrs[i]) {
				i += 1
			}
			continue
		}
		i += 1 // '='
		for i < len(attrs) && threemf_import_ws(attrs[i]) {
			i += 1
		}
		if i >= len(attrs) {
			break
		}

		quote := attrs[i]
		if quote == '"' || quote == '\'' {
			i += 1
			val_start := i
			for i < len(attrs) && attrs[i] != quote {
				i += 1
			}
			val_end := i
			if i < len(attrs) {
				i += 1 // closing quote
			}
			if threemf_import_eq_ci(name, want) {
				return attrs[val_start:val_end], true
			}
		} else {
			// Tolerate unquoted values produced by hand-written fixtures.
			val_start := i
			for i < len(attrs) && !threemf_import_ws(attrs[i]) && attrs[i] != '/' {
				i += 1
			}
			if threemf_import_eq_ci(name, want) {
				return attrs[val_start:i], true
			}
		}
	}
	return "", false
}

// Look up three attribute values inside a tag body in a single forward scan. Matching is
// case-insensitive and namespace prefixes are stripped, exactly like `threemf_import_attr`.
@(private = "file")
threemf_import_attr3 :: proc(
	attrs: string,
	want0, want1, want2: string,
) -> (
	val0: string,
	ok0: bool,
	val1: string,
	ok1: bool,
	val2: string,
	ok2: bool,
) {
	i := 0
	for i < len(attrs) && (!ok0 || !ok1 || !ok2) {
		for i < len(attrs) && (threemf_import_ws(attrs[i]) || attrs[i] == '/') {
			i += 1
		}
		if i >= len(attrs) {
			break
		}

		name_start := i
		for i < len(attrs) && !threemf_import_ws(attrs[i]) && attrs[i] != '=' && attrs[i] != '/' {
			i += 1
		}
		name_end := i
		name := threemf_import_local_name(attrs[name_start:name_end])

		for i < len(attrs) && threemf_import_ws(attrs[i]) {
			i += 1
		}
		if i >= len(attrs) || attrs[i] != '=' {
			// Not a `name=value` pair; resume at the next whitespace-delimited token.
			for i < len(attrs) && !threemf_import_ws(attrs[i]) {
				i += 1
			}
			continue
		}
		i += 1 // '='
		for i < len(attrs) && threemf_import_ws(attrs[i]) {
			i += 1
		}
		if i >= len(attrs) {
			break
		}

		val: string
		quote := attrs[i]
		if quote == '"' || quote == '\'' {
			i += 1
			val_start := i
			for i < len(attrs) && attrs[i] != quote {
				i += 1
			}
			val = attrs[val_start:i]
			if i < len(attrs) {
				i += 1 // closing quote
			}
		} else {
			// Tolerate unquoted values produced by hand-written fixtures.
			val_start := i
			for i < len(attrs) && !threemf_import_ws(attrs[i]) && attrs[i] != '/' {
				i += 1
			}
			val = attrs[val_start:i]
		}

		if !ok0 && threemf_import_eq_ci(name, want0) {
			val0 = val
			ok0 = true
		} else if !ok1 && threemf_import_eq_ci(name, want1) {
			val1 = val
			ok1 = true
		} else if !ok2 && threemf_import_eq_ci(name, want2) {
			val2 = val
			ok2 = true
		}
	}
	return val0, ok0, val1, ok1, val2, ok2
}

// Map a `<model unit="...">` attribute to a millimetre scale factor. Unknown units are rejected
// rather than silently treated as millimetres, so a mis-scaled part never reaches the kernel.
@(private = "file")
threemf_import_unit_scale :: proc(unit: string) -> (scale: f64, ok: bool) {
	switch {
	case threemf_import_eq_ci(unit, "micron"):
		return 0.001, true
	case threemf_import_eq_ci(unit, "millimeter"):
		return 1.0, true
	case threemf_import_eq_ci(unit, "centimeter"):
		return 10.0, true
	case threemf_import_eq_ci(unit, "inch"):
		return 25.4, true
	case threemf_import_eq_ci(unit, "foot"):
		return 304.8, true
	case threemf_import_eq_ci(unit, "meter"):
		return 1000.0, true
	}
	return 0, false
}

// Scratch state for one model-part parse: indexed vertices and triangle indices, both owned
// by the caller and always backed by an explicit allocator.
ThreeMf_Import_Scratch :: struct {
	verts: [dynamic][3]f32,
	tris:  [dynamic][3]int,
}

@(private = "file")
threemf_import_scratch_destroy :: proc(s: ^ThreeMf_Import_Scratch) {
	delete(s.verts)
	delete(s.tris)
	s^ = {}
}

// Parse the model part XML into indexed vertex/triangle scratch arrays.
// Vertex indices are object-local, so each `<object>` re-anchors a base offset that every
// `<triangle>` reference is lifted by; `<vertex>`/`<triangle>` tags outside `<vertices>` /
// `<triangles>` are ignored. Returns a descriptive error instead of panicking on malformed
// input.
@(private = "file")
threemf_import_parse_model :: proc(
	xml: string,
	s: ^ThreeMf_Import_Scratch,
) -> (
	err_msg: string,
	ok: bool,
) {
	// Per-object parse state. 3MF vertex indices are local to the enclosing `<object>`, so every
	// triangle reference is lifted by `obj_base_v` into the shared vertex array. `obj_v_count` is
	// frozen when `</vertices>` closes so triangles validate against the object's final vertex
	// list rather than whatever the shared array happens to hold. `in_vertices` / `in_triangles`
	// make stray `<vertex>` / `<triangle>` tags outside the mesh body inert.
	obj_base_v := 0
	obj_v_count := 0
	in_object := false
	in_vertices := false
	in_triangles := false
	has_vertices := false
	has_triangles := false
	unit_scale := f64(1.0) // `<model unit="millimeter">` is the 3MF default
	i := 0
	for i < len(xml) {
		if xml[i] != '<' {
			i += 1
			continue
		}

		// Comments may carry `<vertex ...>` look-alikes, so skip them wholesale.
		if strings.has_prefix(xml[i:], "<!--") {
			end := threemf_import_index_from(xml, i + 4, "-->")
			if end < 0 {
				return fmt.tprintf(
					"threemf_load_bytes: part %q has an unterminated XML comment at payload byte %d",
					THREEMF_PART_MODEL,
					i,
				), false
			}
			i = end + 3
			continue
		}

		// XML declaration or processing instruction.
		if strings.has_prefix(xml[i:], "<?") {
			end := threemf_import_index_from(xml, i + 2, "?>")
			if end < 0 {
				return fmt.tprintf(
					"threemf_load_bytes: part %q has an unterminated processing instruction at payload byte %d",
					THREEMF_PART_MODEL,
					i,
				), false
			}
			i = end + 2
			continue
		}

		// `<![CDATA[...]]>` can hide `<vertex ...>` look-alikes; skip the whole block wholesale.
		if strings.has_prefix(xml[i:], "<![CDATA[") {
			end := threemf_import_index_from(xml, i + 9, "]]>")
			if end < 0 {
				return fmt.tprintf(
					"threemf_load_bytes: part %q has an unterminated CDATA section at payload byte %d",
					THREEMF_PART_MODEL,
					i,
				), false
			}
			i = end + 3
			continue
		}

		// Locate the end of this tag, ignoring `>` inside quoted attribute values.
		j := i + 1
		quote := byte(0)
		found := false
		for j < len(xml) {
			c := xml[j]
			if quote != 0 {
				if c == quote {
					quote = 0
				}
			} else if c == '"' || c == '\'' {
				quote = c
			} else if c == '>' {
				found = true
				break
			}
			j += 1
		}
		if !found {
			return fmt.tprintf(
				"threemf_load_bytes: part %q has an unterminated XML element at payload byte %d",
				THREEMF_PART_MODEL,
				i,
			), false
		}

		tag_start := i
		body := xml[i + 1:j]
		i = j + 1
		if len(body) == 0 || body[0] == '!' {
			// Declaration, DOCTYPE or CDATA trailer: no geometry to collect. Entity declarations
			// are refused outright so the parser has no expansion path to be tricked into.
			// Gate on the declaration head so a hostile non-DOCTYPE <!...> body avoids a full scan.
			head := strings.trim_space(body[1:]) if len(body) > 1 else ""
			is_dtd := (len(head) >= 7 && threemf_import_eq_ci(head[:7], "DOCTYPE")) ||
				(len(head) >= 6 && threemf_import_eq_ci(head[:6], "ENTITY"))
			if is_dtd && threemf_import_contains_ci(body, "ENTITY") {
				return fmt.tprintf(
					"threemf_load_bytes: part %q declares an XML entity at payload byte %d; 3MF forbids DTD entity declarations, so the payload is not a supported model part",
					THREEMF_PART_MODEL,
					tag_start,
				), false
			}
			continue
		}
		if body[0] == '/' {
			closing := threemf_import_local_name(strings.trim_space(body[1:]))
			if threemf_import_eq_ci(closing, "vertices") {
				if in_vertices {
					in_vertices = false
					has_vertices = true
					obj_v_count = len(s.verts) - obj_base_v
				}
			} else if threemf_import_eq_ci(closing, "triangles") {
				in_triangles = false
			} else if threemf_import_eq_ci(closing, "mesh") || threemf_import_eq_ci(closing, "object") {
				if in_vertices {
					return fmt.tprintf(
						"threemf_load_bytes: part %q: </%s> at payload byte %d appears before </vertices> has closed the object's vertex list",
						THREEMF_PART_MODEL,
						closing,
						tag_start,
					), false
				}
				if threemf_import_eq_ci(closing, "object") {
					in_object = false
					in_triangles = false
					has_vertices = false
					has_triangles = false
					obj_v_count = 0
				}
			}
			continue
		}

		name_end := 0
		for name_end < len(body) && !threemf_import_ws(body[name_end]) && body[name_end] != '/' {
			name_end += 1
		}
		name := threemf_import_local_name(body[:name_end])
		attrs := body[name_end:]

		switch {
		case threemf_import_eq_ci(name, "model"):
			// `<model unit="inch" ...>`: parse the declared length unit once. An unknown unit is a
			// typed error so geometry is never silently interpreted as millimetres.
			if raw_unit, has_unit := threemf_import_attr(attrs, "unit"); has_unit {
				scale, unit_ok := threemf_import_unit_scale(raw_unit)
				if !unit_ok {
					return fmt.tprintf(
						"threemf_load_bytes: part %q declares the unsupported model unit %q; supported units are micron, millimeter, centimeter, inch, foot and meter",
						THREEMF_PART_MODEL,
						raw_unit,
					), false
				}
				unit_scale = scale
			}

		case threemf_import_eq_ci(name, "object"):
			// Every `<object>` owns its own vertex numbering: re-anchor the base at the current
			// shared vertex count so the triangles below lift into absolute indices.
			obj_base_v = len(s.verts)
			obj_v_count = 0
			in_object = true
			in_vertices = false
			in_triangles = false
			has_vertices = false
			has_triangles = false

		case threemf_import_eq_ci(name, "vertices"):
			if in_vertices || has_vertices || has_triangles {
				return fmt.tprintf(
					"threemf_load_bytes: part %q: <vertices> at payload byte %d is a second vertex block (or follows <triangles>); a 3MF <object> must declare <vertices> exactly once before <triangles>",
					THREEMF_PART_MODEL,
					tag_start,
				), false
			}
			in_vertices = true
			in_triangles = false
			obj_base_v = len(s.verts)

		case threemf_import_eq_ci(name, "triangles"):
			in_triangles = true
			has_triangles = true

		case threemf_import_eq_ci(name, "vertex"):
			if in_vertices {
				v_idx := len(s.verts)
				if v_idx >= MAX_THREEMF_VERTS {
					return fmt.tprintf(
						"threemf_load_bytes: part %q declares more than the %d supported <vertex> elements",
						THREEMF_PART_MODEL,
						MAX_THREEMF_VERTS,
					), false
				}
				xs, okx, ys, oky, zs, okz := threemf_import_attr3(attrs, "x", "y", "z")
				if !okx || !oky || !okz {
					return fmt.tprintf(
						"threemf_load_bytes: part %q: vertex #%d is missing a coordinate attribute (need x, y and z)",
						THREEMF_PART_MODEL,
						v_idx,
					), false
				}
				vx, px := strconv.parse_f32(xs)
				vy, py := strconv.parse_f32(ys)
				vz, pz := strconv.parse_f32(zs)
				if !px || !py || !pz {
					return fmt.tprintf(
						"threemf_load_bytes: part %q: vertex #%d has a non-numeric coordinate (x=%q y=%q z=%q)",
						THREEMF_PART_MODEL,
						v_idx,
						xs,
						ys,
						zs,
					), false
				}
				// NaN/Inf would poison bounds, volume and every downstream kernel operation.
				if math.is_nan(f64(vx)) || math.is_inf(f64(vx), 0) ||
				   math.is_nan(f64(vy)) || math.is_inf(f64(vy), 0) ||
				   math.is_nan(f64(vz)) || math.is_inf(f64(vz), 0) {
					return fmt.tprintf(
						"threemf_load_bytes: part %q: vertex #%d has a non-finite coordinate (x=%v y=%v z=%v); 3MF coordinates must be finite",
						THREEMF_PART_MODEL,
						v_idx,
						vx,
						vy,
						vz,
					), false
				}
				// Unit scaling happens once after the scan, so a `<model>` unit attribute is
				// honoured even if it is written after the first `<vertex>`.
				append(&s.verts, [3]f32{vx, vy, vz})
			}

		case threemf_import_eq_ci(name, "triangle"):
			if !in_object {
				return fmt.tprintf(
					"threemf_load_bytes: part %q: <triangle> at payload byte %d appears outside an <object>",
					THREEMF_PART_MODEL,
					tag_start,
				), false
			}
			if in_vertices || !has_vertices {
				return fmt.tprintf(
					"threemf_load_bytes: part %q: <triangle> at payload byte %d appears before </vertices> has closed the object's vertex list",
					THREEMF_PART_MODEL,
					tag_start,
				), false
			}
			if in_triangles {
				t_idx := len(s.tris)
				if t_idx >= MAX_THREEMF_TRIS {
					return fmt.tprintf(
						"threemf_load_bytes: part %q declares more than the %d supported <triangle> elements",
						THREEMF_PART_MODEL,
						MAX_THREEMF_TRIS,
					), false
				}
				v1s, ok1, v2s, ok2, v3s, ok3 := threemf_import_attr3(attrs, "v1", "v2", "v3")
				if !ok1 || !ok2 || !ok3 {
					return fmt.tprintf(
						"threemf_load_bytes: part %q: triangle #%d is missing a vertex reference (need v1, v2 and v3)",
						THREEMF_PART_MODEL,
						t_idx,
					), false
				}
				v1, pi1 := strconv.parse_int(v1s, 10)
				v2, pi2 := strconv.parse_int(v2s, 10)
				v3, pi3 := strconv.parse_int(v3s, 10)
				if !pi1 || !pi2 || !pi3 {
					return fmt.tprintf(
						"threemf_load_bytes: part %q: triangle #%d has a non-integer vertex reference (v1=%q v2=%q v3=%q)",
						THREEMF_PART_MODEL,
						t_idx,
						v1s,
						v2s,
						v3s,
					), false
				}
				if v1 < 0 || v2 < 0 || v3 < 0 {
					return fmt.tprintf(
						"threemf_load_bytes: part %q: triangle #%d uses a negative vertex index (v1=%d v2=%d v3=%d); 3MF indices are 0-based and non-negative",
						THREEMF_PART_MODEL,
						t_idx,
						v1,
						v2,
						v3,
					), false
				}
				// Indices are local to the enclosing `<object>`: validate them against the
				// object-local vertex count frozen at `</vertices>` *before* adding the base.
				// Comparing the parsed index (never `base + idx`) keeps a hostile near-max index
				// from overflowing into a negative shared-array index that every later bounds test
				// would pass. `obj_base_v + obj_v_count` is exactly `len(s.verts)` at `</vertices>`,
				// and no further `<vertex>` can be accepted before `</object>` closes, so every
				// lifted index is guaranteed in range without a second validation pass.
				if v1 >= obj_v_count || v2 >= obj_v_count || v3 >= obj_v_count {
					return fmt.tprintf(
						"threemf_load_bytes: part %q: triangle #%d references object-local vertices (v1=%d v2=%d v3=%d) but that object only defines %d vertices",
						THREEMF_PART_MODEL,
						t_idx,
						v1,
						v2,
						v3,
						obj_v_count,
					), false
				}
				i1 := obj_base_v + v1
				i2 := obj_base_v + v2
				i3 := obj_base_v + v3
				// Degenerate triangles (a repeated index) have no area; dropping them keeps
				// zero-length edges out of the half-edge and simplifier passes.
				if i1 != i2 && i2 != i3 && i1 != i3 {
					append(&s.tris, [3]int{i1, i2, i3})
				}
			}

		case:
			// `<mesh>`, `<build>`, `<components>`, `<metadata>`, ...: structural elements carry
			// no geometry of their own.
		}
	}

	// Apply the `<model unit="...">` scale once the whole part has been scanned, so the result is
	// independent of where the unit attribute appeared in the payload, and re-validate every
	// coordinate in the final millimetre domain: a hostile unit/coordinate pair (e.g. `foot` with
	// 3e38) overflows f32 to Inf even though every parsed coordinate was finite, and an
	// out-of-range magnitude would poison every downstream bounds/volume computation.
	for &v, v_idx in s.verts {
		for k := 0; k < 3; k += 1 {
			scaled := f64(v[k]) * unit_scale
			if math.is_nan(scaled) || math.is_inf(scaled, 0) || math.abs(scaled) > MAX_THREEMF_COORD {
				return fmt.tprintf(
					"threemf_load_bytes: part %q: vertex #%d coordinate %v scaled by the model unit factor %v is %v, outside the supported range +/-%v",
					THREEMF_PART_MODEL,
					v_idx,
					v[k],
					unit_scale,
					scaled,
					MAX_THREEMF_COORD,
				), false
			}
			v[k] = f32(scaled)
		}
	}

	if len(s.verts) == 0 {
		return fmt.tprintf(
			"threemf_load_bytes: part %q contains no <vertex> elements; the mesh is empty",
			THREEMF_PART_MODEL,
		), false
	}
	if len(s.tris) == 0 {
		return fmt.tprintf(
			"threemf_load_bytes: part %q contains no <triangle> elements (%d vertices parsed); a mesh needs at least one triangle",
			THREEMF_PART_MODEL,
			len(s.verts),
		), false
	}

	return "", true
}

// Parse a 3MF (`.3mf`) archive held in `data` into a Tri_Mesh.
// The `3D/3dmodel.model` entry must be STORED (ZIP method 0) and its payload must match the
// CRC-32 recorded in its local file header. On failure returns a zero mesh, a descriptive
// `err_msg`, and ok == false; `allocator` backs every allocation the returned mesh owns.
threemf_load_bytes :: proc(
	data: []byte,
	allocator := context.allocator,
	compute_watertight := false,
) -> (
	m: Tri_Mesh,
	err_msg: string,
	ok: bool,
) {
	if len(data) == 0 {
		err_msg = "threemf_load_bytes: archive is empty (0 bytes); expected a ZIP local file header signature 0x04034b50"
		return {}, err_msg, false
	}
	// Enforce the archive cap here too: callers may hand over a slice read straight from disk, and
	// every later walk is linear in this length.
	if i64(len(data)) > MAX_THREEMF_ARCHIVE_BYTES {
		return {}, fmt.tprintf(
			"threemf_load_bytes: archive is %d bytes, exceeding the %d-byte safety limit",
			len(data),
			MAX_THREEMF_ARCHIVE_BYTES,
		), false
	}

	model_data_off := -1
	model_csize := 0
	model_usize := 0
	model_method := u16(0)
	model_crc := u32(0)
	entries := 0

	// Prefer the ZIP Central Directory so ZIP64 sentinels (0xFFFFFFFF) and streaming flag 0x0008 work.
	if cd := threemf_find_model_via_cd(data); cd.err_msg != "" {
		return {}, cd.err_msg, false
	} else if cd.found {
		if cd.method != THREEMF_ZIP_METHOD_STORED && cd.method != THREEMF_ZIP_METHOD_DEFLATE {
			return {}, fmt.tprintf(
				"threemf_load_bytes: part %q uses ZIP compression method %d (%s) but only method 0 (STORED) and method 8 (DEFLATE) are supported",
				THREEMF_PART_MODEL,
				cd.method,
				threemf_import_method_name(cd.method),
			), false
		}
		if threemf_import_u32(data, cd.local_off) != THREEMF_ZIP_LOCAL {
			return {}, fmt.tprintf("threemf_load_bytes: invalid local header signature at offset %d", cd.local_off), false
		}
		lname_len := int(threemf_import_u16(data, cd.local_off + 26))
		lextra_len := int(threemf_import_u16(data, cd.local_off + 28))
		data_off := cd.local_off + THREEMF_LOCAL_HEADER_BYTES + lname_len + lextra_len
		if data_off > len(data) || cd.csize > len(data) - data_off {
			return {}, fmt.tprintf("threemf_load_bytes: payload for %q runs past archive end", THREEMF_PART_MODEL), false
		}
		if cd.method == THREEMF_ZIP_METHOD_STORED && cd.usize != cd.csize {
			return {}, fmt.tprintf("threemf_load_bytes: STORED entry %q size mismatch (%d vs %d)", THREEMF_PART_MODEL, cd.usize, cd.csize), false
		}
		model_data_off = data_off
		model_csize = cd.csize
		model_usize = cd.usize
		model_method = cd.method
		model_crc = cd.crc
	}

	p := 0
	for model_data_off < 0 {
		if p + THREEMF_LOCAL_HEADER_BYTES > len(data) {
			break
		}
		if threemf_import_u32(data, p) != THREEMF_ZIP_LOCAL {
			if entries == 0 {
				return {}, fmt.tprintf(
					"threemf_load_bytes: byte %d carries signature 0x%08x, not the ZIP local file header 0x%08x; the input is not a ZIP/3MF archive",
					p,
					threemf_import_u32(data, p),
					THREEMF_ZIP_LOCAL,
				), false
			}
			// The central directory starts here; every local entry has been visited.
			break
		}

		flags := threemf_import_u16(data, p + 6)
		method := threemf_import_u16(data, p + 8)
		crc := threemf_import_u32(data, p + 14)
		csize := int(threemf_import_u32(data, p + 18))
		usize := int(threemf_import_u32(data, p + 22))
		name_len := int(threemf_import_u16(data, p + 26))
		extra_len := int(threemf_import_u16(data, p + 28))

		name_off := p + THREEMF_LOCAL_HEADER_BYTES
		name_end := name_off + name_len
		data_off := name_end + extra_len
		if name_end > len(data) || data_off > len(data) {
			return {}, fmt.tprintf(
				"threemf_load_bytes: local header at byte %d declares a %d-byte name and %d-byte extra field that run past the end of the %d-byte archive (truncated or corrupt ZIP)",
				p,
				name_len,
				extra_len,
				len(data),
			), false
		}
		if csize > len(data) - data_off {
			return {}, fmt.tprintf(
				"threemf_load_bytes: local header at byte %d declares a %d-byte payload but only %d bytes remain in the archive (truncated ZIP)",
				p,
				csize,
				len(data) - data_off,
			), false
		}

		name := data[name_off:name_end]
		if threemf_import_is_model_part(name) {
			if method != THREEMF_ZIP_METHOD_STORED && method != THREEMF_ZIP_METHOD_DEFLATE {
				return {}, fmt.tprintf(
					"threemf_load_bytes: part %q uses ZIP compression method %d (%s) but only method 0 (STORED) and method 8 (DEFLATE) are supported",
					THREEMF_PART_MODEL,
					method,
					threemf_import_method_name(method),
				), false
			}
			if flags & 0x0008 != 0 {
				return {}, fmt.tprintf(
					"threemf_load_bytes: part %q uses a streaming data descriptor (general purpose flag 0x0008), which is unsupported; re-save the .3mf with sizes written in the local header",
					THREEMF_PART_MODEL,
				), false
			}
			if method == THREEMF_ZIP_METHOD_STORED && usize != csize {
				return {}, fmt.tprintf(
					"threemf_load_bytes: part %q declares an uncompressed size of %d bytes but stores %d bytes; STORED entries must agree",
					THREEMF_PART_MODEL,
					usize,
					csize,
				), false
			}
			if usize < 0 || usize > MAX_THREEMF_MODEL_BYTES {
				return {}, fmt.tprintf(
					"threemf_load_bytes: part %q declares an uncompressed size of %d bytes, exceeding the %d-byte safety limit",
					THREEMF_PART_MODEL,
					usize,
					MAX_THREEMF_MODEL_BYTES,
				), false
			}
			model_data_off = data_off
			model_csize = csize
			model_usize = usize
			model_method = method
			model_crc = crc
			break
		}

		entries += 1
		p = data_off + csize
	}

	if model_data_off < 0 {
		return {}, fmt.tprintf(
			"threemf_load_bytes: no %q part found after walking %d local ZIP entries; a .3mf archive must contain that 3D model part",
			THREEMF_PART_MODEL,
			entries,
		), false
	}

	inflated: [dynamic]byte
	defer delete(inflated)

	model_xml: string
	if model_method == THREEMF_ZIP_METHOD_DEFLATE {
		// The declared uncompressed size comes from an untrusted header, so never eagerly reserve
		// it (up to 256 MB); pre-allocate a bounded estimate and let `model_usize` stay the hard
		// inflate cap enforced by deflate.decompress_raw. The estimate is derived from the
		// *compressed* length with subtraction-free arithmetic and then clamped, so a bomb header
		// cannot turn into a giant up-front reservation.
		prealloc := min(model_usize, max(4096, model_csize))
		prealloc = min(prealloc, THREEMF_INFLATE_PREALLOC)
		inflated = make([dynamic]byte, 0, prealloc, context.allocator)
		d_err := deflate.decompress_raw(&inflated, data[model_data_off:model_data_off + model_csize], model_usize)
		if d_err != nil {
			return {}, fmt.tprintf(
				"threemf_load_bytes: DEFLATE inflate failed for part %q: %v",
				THREEMF_PART_MODEL,
				d_err,
			), false
		}
		if len(inflated) != model_usize {
			return {}, fmt.tprintf(
				"threemf_load_bytes: part %q inflated to %d bytes, expected %d bytes",
				THREEMF_PART_MODEL,
				len(inflated),
				model_usize,
			), false
		}
		// `string([]byte)` is a zero-copy header view, so `model_xml` aliases `inflated`; the
		// owning `inflated` buffer is freed by the `defer delete(inflated)` above only after
		// parsing has finished.
		model_xml = string(inflated[:])
	} else {
		model_xml = string(data[model_data_off:model_data_off + model_csize])
	}

	actual_crc := threemf_crc32(model_xml)
	if actual_crc != model_crc {
		return {}, fmt.tprintf(
			"threemf_load_bytes: CRC-32 mismatch in part %q: the ZIP local header declares 0x%08x but the %d payload bytes hash to 0x%08x; the archive is corrupt",
			THREEMF_PART_MODEL,
			model_crc,
			len(model_xml),
			actual_crc,
		), false
	}

	// Reserve from a payload-size estimate so the common case never regrows: a `<vertex>` element
	// takes at least ~30 bytes of XML and a `<triangle>` at least ~40, so the payload length is a
	// sound upper bound. The estimate is capped so a bomb-shaped part cannot drive a huge
	// up-front allocation; it is only ever a starting capacity, never a limit.
	scratch: ThreeMf_Import_Scratch
	est_v := min(max(len(model_xml) / 30, 256), 1 << 16)
	est_t := min(max(len(model_xml) / 40, 512), 1 << 17)
	scratch.verts = make([dynamic][3]f32, 0, est_v, context.temp_allocator)
	// Allocate the index scratch on a freeing allocator so the early delete below releases RSS before mesh_from_triangles.
	scratch.tris = make([dynamic][3]int, 0, est_t, allocator)
	defer threemf_import_scratch_destroy(&scratch)

	parse_err, parse_ok := threemf_import_parse_model(model_xml, &scratch)
	if !parse_ok {
		return {}, parse_err, false
	}

	// `flat` is a plain slice, so it must be freed through the very allocator that produced it
	// (a default `delete(flat)` would report the temp-arena block to `context.allocator`).
	flat := make([][3][3]f32, len(scratch.tris), context.temp_allocator)
	defer delete(flat, context.temp_allocator)
	for tri, t in scratch.tris {
		flat[t] = [3][3]f32{scratch.verts[tri[0]], scratch.verts[tri[1]], scratch.verts[tri[2]]}
	}
	// Release the index scratch before building the mesh: on large parts it holds hundreds of
	// megabytes that `flat` no longer needs, and keeping it alive only inflates peak RSS.
	delete(scratch.tris)
	scratch.tris = nil

	m = mesh_from_triangles(flat[:], allocator, compute_watertight)
	return m, "", true
}

// Read and parse a 3MF archive from path.
// The file bytes are owned locally and freed before returning; the mesh owns `allocator`.
threemf_load_file :: proc(
	path: string,
	allocator := context.allocator,
	compute_watertight := false,
) -> (
	m: Tri_Mesh,
	err_msg: string,
	ok: bool,
) {
	// Stat first: refuse directories, FIFOs and device nodes (reading them can block forever or
	// stream unbounded data) and reject an oversized archive before a byte is loaded.
	fi, stat_err := os.stat(path, context.temp_allocator)
	if stat_err != nil {
		return {}, fmt.tprintf("threemf_load_file: cannot stat %q: %v", path, stat_err), false
	}
	defer os.file_info_delete(fi, context.temp_allocator)
	if fi.type != .Regular {
		return {}, fmt.tprintf("threemf_load_file: %q is not a regular file", path), false
	}
	if fi.size > MAX_THREEMF_ARCHIVE_BYTES {
		return {}, fmt.tprintf(
			"threemf_load_file: %q is %d bytes, exceeding the %d-byte archive safety limit",
			path,
			fi.size,
			MAX_THREEMF_ARCHIVE_BYTES,
		), false
	}
	data, read_err := os.read_entire_file_from_path(path, context.allocator)
	if read_err != nil {
		return {}, fmt.tprintf("threemf_load_file: cannot read %q: %v", path, read_err), false
	}
	defer delete(data)
	// Re-check after the read: the file may have grown between stat and read.
	if i64(len(data)) > MAX_THREEMF_ARCHIVE_BYTES {
		return {}, fmt.tprintf(
			"threemf_load_file: %q grew to %d bytes during the read, exceeding the %d-byte archive safety limit",
			path,
			len(data),
			MAX_THREEMF_ARCHIVE_BYTES,
		), false
	}

	m, err_msg, ok = threemf_load_bytes(data, allocator, compute_watertight)
	return
}
