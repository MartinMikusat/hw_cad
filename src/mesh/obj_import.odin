package mesh

import "core:fmt"
import "core:math"
import "core:os"
import "core:strconv"
import "core:strings"

// Role: Pure-Odin Wavefront ASCII OBJ importer (geometry only) for Tri_Mesh.
// Wiring: Inverse of obj_encode in obj_export.odin. Vertex positions (`v`) and faces (`f`)
//         are consumed; `vn`, `vt`, `g`, `o`, `s`, `usemtl`, `mtllib` and `#` comments are
//         skipped. Faces are fan-triangulated and emitted through mesh_from_triangles so the
//         resulting mesh owns a single explicit allocator and no hidden globals.

// Split one whitespace-delimited token off the front of s using the byte separator table
// (avoids per-byte UTF-8 rune decoding and keeps trim/tokenize predicates identical).
@(private = "file")
obj_import_trim_left :: proc(s: string) -> string {
	i := 0
	for i < len(s) && obj_import_is_separator(s[i]) {
		i += 1
	}
	return s[i:]
}

@(private = "file")
obj_import_trim :: proc(s: string) -> string {
	lo := 0
	for lo < len(s) && obj_import_is_separator(s[lo]) {
		lo += 1
	}
	hi := len(s)
	for hi > lo && obj_import_is_separator(s[hi - 1]) {
		hi -= 1
	}
	return s[lo:hi]
}

// Cap echoed tokens in error messages so a hostile multi-MB token cannot clone itself
// into context.temp_allocator during fmt.tprintf.
@(private = "file")
obj_import_snippet :: proc(tok: string) -> string {
	if len(tok) <= 32 {
		return tok
	}
	return tok[:32]
}

@(private = "file")
obj_import_next_token :: proc(s: string) -> (tok: string, rest: string) {
	t := obj_import_trim_left(s)
	i := 0
	for i < len(t) && !obj_import_is_separator(t[i]) {
		i += 1
	}
	return t[:i], t[i:]
}

// Whitespace bytes that separate OBJ tokens. `\r`, `\v` and `\f` appear when exporters emit
// bare-CR line breaks or exotic padding; treating them as separators keeps tokenization honest.
@(private = "file")
obj_import_is_separator :: proc(c: byte) -> bool {
	return c == ' ' || c == '\t' || c == '\r' || c == '\v' || c == '\f'
}

// Parse the vertex index from one face token, accepting all OBJ corner forms:
// `v`, `v/vt`, `v//vn`, `v/vt/vn`. Only the position component is returned.
@(private = "file")
obj_import_face_index :: proc(tok: string) -> (raw: int, ok: bool) {
	slash := strings.index_byte(tok, '/')
	head := tok
	if slash >= 0 {
		head = tok[:slash]
	}
	if len(head) == 0 {
		return 0, false
	}
	v, pok := strconv.parse_int(head, 10)
	if !pok {
		return 0, false
	}
	return v, true
}

// Resolve an OBJ 1-based or negative-relative index against the current vertex count.
// Returns -1 when the index cannot address a parsed vertex.
@(private = "file")
obj_import_resolve_index :: proc(raw: int, vertex_count: int) -> int {
	if raw == 0 {
		// OBJ indices are 1-based; 0 is never valid.
		return -1
	}
	vi := raw - 1
	if raw < 0 {
		vi = vertex_count + raw
	}
	if vi < 0 || vi >= vertex_count {
		return -1
	}
	return vi
}

// Upper bound on the OBJ filesize we are willing to slurp, matching the MCP tool-read guard.
OBJ_IMPORT_MAX_FILE_BYTES :: 512 << 20

// Hard caps on parsed topology. A hostile OBJ can otherwise drive the fan triangulation's
// `len(tris) + len(face_idx)` arithmetic past int range and commit unbounded host memory
// (one 8-byte `f` line can add a megabyte of corners). 32 Mi vertices / 32 Mi triangles is
// already far beyond anything the mesh kernel or viewer can display.
OBJ_IMPORT_MAX_VERTICES :: 32 << 20
OBJ_IMPORT_MAX_TRIANGLES :: 32 << 20
OBJ_IMPORT_MAX_FACE_CORNERS :: 1 << 20

// Hard cap on initial speculative reservations so a huge non-OBJ blob cannot pre-commit
// hundreds of MiB before the first real record is parsed.
OBJ_IMPORT_MAX_INITIAL_RESERVE :: 16384

// Cheap up-front capacity hint derived from the byte count: a textual OBJ `v` line is at least
// ~8 bytes and a triangulated corner at least ~2 bytes, but real exporters use ~24-32 bytes per
// record, so these divisors deliberately under-hint to keep the speculative allocation modest.
// The result is clamped both ways so a tiny file still gets usable slack and a huge-but-sparse
// or non-OBJ payload cannot demand a gigantic allocation before the first real record is seen.
@(private = "file")
obj_import_reserve_hint :: proc(byte_count: int, per_item: int, cap_limit: int) -> int {
	hint := byte_count / per_item
	if hint < 64 {
		hint = 64
	}
	limit := min(cap_limit, OBJ_IMPORT_MAX_INITIAL_RESERVE)
	if hint > limit {
		hint = limit
	}
	return hint
}

// Parse Wavefront ASCII OBJ bytes into a Tri_Mesh.
// On failure returns a zero mesh, a descriptive `err_msg` naming the offending line, and
// ok == false. Never panics: every index is range-checked before use.
obj_load_bytes :: proc(
	data: []byte,
	allocator := context.allocator,
	compute_watertight := false,
) -> (m: Tri_Mesh, err_msg: string, ok: bool) {
	if len(data) > OBJ_IMPORT_MAX_FILE_BYTES {
		// Post-read guard: `obj_load_file` stats before slurping, but a file can grow between
		// stat and read, and callers may hand us arbitrary bytes from IPC/network buffers.
		return {}, fmt.tprintf(
			"obj_load_bytes: input is too large (%d bytes, limit %d bytes); split the mesh or raise OBJ_IMPORT_MAX_FILE_BYTES",
			len(data),
			OBJ_IMPORT_MAX_FILE_BYTES,
		), false
	}

	// Scratch buffers use `context.allocator` (never the temp allocator) so the `defer delete`
	// below really releases them on every call; a looping loader would otherwise grow temp memory.
	// Capacities come from the payload size so a big file does not pay for repeated regrowth.
	verts := make(
		[dynamic][3]f32,
		0,
		obj_import_reserve_hint(len(data), 64, OBJ_IMPORT_MAX_VERTICES),
		context.allocator,
	)
	defer delete(verts)

	tris := make(
		[dynamic][3][3]f32,
		0,
		obj_import_reserve_hint(len(data), 96, OBJ_IMPORT_MAX_TRIANGLES),
		context.allocator,
	)
	defer delete(tris)

	face_idx := make([dynamic]int, 0, 16, context.allocator)
	defer delete(face_idx)

	// One []byte -> string view for the whole parse (no per-line conversion).
	text := string(data)

	// Some legacy exporters emit bare-CR line breaks. Only treat '\r' as the record separator
	// when the payload has no '\n' at all, so CRLF files keep exact 1-based line numbers in
	// the error messages below.
	line_break: byte = '\n'
	if strings.index_byte(text, '\n') < 0 && strings.index_byte(text, '\r') >= 0 {
		line_break = '\r'
	}

	line_no := 0
	rest := text
	for len(rest) > 0 {
		line_no += 1

		nl := strings.index_byte(rest, line_break)
		line: string
		if nl < 0 {
			line = rest
			rest = ""
		} else {
			line = rest[:nl]
			rest = rest[nl + 1:]
		}
		// CRLF files arrive with a trailing '\r' on every logical line.
		line = strings.trim_right(line, "\r")

		txt := obj_import_trim(line)
		if len(txt) == 0 || txt[0] == '#' {
			continue
		}

		sp := 0
		for sp < len(txt) && !obj_import_is_separator(txt[sp]) {
			sp += 1
		}
		keyword := txt[:sp]
		args := obj_import_trim_left(txt[sp:])

		switch keyword {
		case "v":
			coord: [3]f32
			have := 0
			rem := args
			for have < 3 {
				tok, next := obj_import_next_token(rem)
				rem = next
				if len(tok) == 0 || tok[0] == '#' {
					break
				}
				val, pok := strconv.parse_f32(tok)
				if !pok {
					return {}, fmt.tprintf(
						"obj_load_bytes: line %d: malformed `v` coordinate %q",
						line_no,
						obj_import_snippet(tok),
					), false
				}
				// `nan`/`inf` parse successfully but poison every later bounds/volume/boolean op.
				// `parse_f32` yields ±Inf when the magnitude overflows f32, so this single
				// finiteness test also rejects out-of-range coordinates.
				if math.is_nan(val) || math.is_inf(val, 0) {
					return {}, fmt.tprintf(
						"obj_load_bytes: line %d: non-finite or out-of-range `v` coordinate %q (NaN/Inf cannot be modeled; fix the exporter or filter the vertex)",
						line_no,
						obj_import_snippet(tok),
					), false
				}
				coord[have] = val
				have += 1
			}
			if have < 3 {
				return {}, fmt.tprintf(
					"obj_load_bytes: line %d: `v` needs 3 coordinates, found %d",
					line_no,
					have,
				), false
			}
			if len(verts) >= OBJ_IMPORT_MAX_VERTICES {
				return {}, fmt.tprintf(
					"obj_load_bytes: line %d: vertex count exceeds the %d vertex cap; simplify or split the mesh",
					line_no,
					OBJ_IMPORT_MAX_VERTICES,
				), false
			}
			// A trailing 4th component (`w`) is permitted and ignored.
			append(&verts, coord)

		case "f":
			clear(&face_idx)
			rem := args
			for {
				tok, next := obj_import_next_token(rem)
				rem = next
				if len(tok) == 0 {
					break
				}
				// An inline `#` starts a comment that runs to end of line: stop reading corners.
				if tok[0] == '#' {
					break
				}
				raw, pok := obj_import_face_index(tok)
				if !pok {
					return {}, fmt.tprintf(
						"obj_load_bytes: line %d: malformed face vertex reference %q",
						line_no,
						obj_import_snippet(tok),
					), false
				}
				n := len(verts)
				vi := obj_import_resolve_index(raw, n)
				if vi < 0 {
					return {}, fmt.tprintf(
						"obj_load_bytes: line %d: face vertex index %d is out of range (mesh has %d vertices; OBJ indices are 1-based, negative counts back from the last vertex)",
						line_no,
						raw,
						n,
					), false
				}
				append(&face_idx, vi)
				if len(face_idx) >= OBJ_IMPORT_MAX_FACE_CORNERS {
					return {}, fmt.tprintf(
						"obj_load_bytes: line %d: face exceeds the %d corner cap; a single polygon that large is a pathological or malformed n-gon",
						line_no,
						OBJ_IMPORT_MAX_FACE_CORNERS,
					), false
				}
			}
			if len(face_idx) < 3 {
				return {}, fmt.tprintf(
					"obj_load_bytes: line %d: face needs at least 3 vertices, found %d",
					line_no,
					len(face_idx),
				), false
			}
			// i64 arithmetic keeps `len(tris) + corners - 2` from overflowing int on a hostile file.
			tris_after := i64(len(tris)) + i64(len(face_idx)) - 2
			if tris_after > i64(OBJ_IMPORT_MAX_TRIANGLES) {
				return {}, fmt.tprintf(
					"obj_load_bytes: line %d: face triangulation would reach %d triangles (cap %d); simplify or split the mesh",
					line_no,
					tris_after,
					OBJ_IMPORT_MAX_TRIANGLES,
				), false
			}
			// Fan triangulation: valid for the convex n-gons OBJ files carry in practice.
			// Corners that repeat an index produce zero-area slivers that break winding/repair, so
			// degenerate fan triangles are skipped instead of emitted.
			v0 := verts[face_idx[0]]
			first := face_idx[0]
			for i := 1; i + 1 < len(face_idx); i += 1 {
				a := face_idx[i]
				b := face_idx[i + 1]
				if first == a || a == b || first == b {
					continue
				}
				append(&tris, [3][3]f32{v0, verts[a], verts[b]})
			}

		case:
			// `vn`, `vt`, `g`, `o`, `s`, `usemtl`, `mtllib`, and unknown keywords carry no
			// geometry we consume; ignore them so foreign exporters still load.
		}
	}

	if len(tris) == 0 {
		return {}, fmt.tprintf(
			"obj_load_bytes: no faces found (%d vertices parsed); an OBJ mesh needs at least one `f` line",
			len(verts),
		), false
	}

	m = mesh_from_triangles(tris[:], allocator, compute_watertight)
	return m, "", true
}

// Read and parse a Wavefront ASCII OBJ file from path.
// The file bytes are owned locally and freed before returning; the mesh owns `allocator`.
obj_load_file :: proc(
	path: string,
	allocator := context.allocator,
	compute_watertight := false,
) -> (m: Tri_Mesh, err_msg: string, ok: bool) {
	// Stat-guard the path before slurping: reject missing paths, non-regular files (e.g.
	// /dev/zero, FIFOs) and oversized inputs so a hostile OBJ cannot exhaust memory.
	fi, stat_err := os.stat(path, context.temp_allocator)
	if stat_err != nil {
		return {}, fmt.tprintf("obj_load_file: cannot stat %q: %v", path, stat_err), false
	}
	defer os.file_info_delete(fi, context.temp_allocator)
	if fi.type != .Regular {
		return {}, fmt.tprintf(
			"obj_load_file: %q is not a regular file (%v); pass a path to an OBJ file",
			path,
			fi.type,
		), false
	}
	if fi.size > i64(OBJ_IMPORT_MAX_FILE_BYTES) {
		return {}, fmt.tprintf(
			"obj_load_file: %q is too large (%d bytes, limit %d bytes); split the mesh or raise OBJ_IMPORT_MAX_FILE_BYTES",
			path,
			fi.size,
			i64(OBJ_IMPORT_MAX_FILE_BYTES),
		), false
	}

	data, read_err := os.read_entire_file_from_path(path, context.allocator)
	if read_err != nil {
		return {}, fmt.tprintf("obj_load_file: cannot read %q: %v", path, read_err), false
	}
	defer delete(data)

	// Re-check after the read: the file may have grown or been swapped between stat and read.
	if len(data) > OBJ_IMPORT_MAX_FILE_BYTES {
		return {}, fmt.tprintf(
			"obj_load_file: %q grew past the %d byte limit while reading (%d bytes read); split the mesh or raise OBJ_IMPORT_MAX_FILE_BYTES",
			path,
			OBJ_IMPORT_MAX_FILE_BYTES,
			len(data),
		), false
	}

	m, err_msg, ok = obj_load_bytes(data, allocator, compute_watertight)
	return
}
