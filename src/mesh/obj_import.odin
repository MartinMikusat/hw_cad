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

// Split one whitespace-delimited token off the front of s.
// Returns the token (empty when only whitespace remains) and the unconsumed tail.
@(private = "file")
obj_import_next_token :: proc(s: string) -> (tok: string, rest: string) {
	t := strings.trim_left_space(s)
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

// Parse Wavefront ASCII OBJ bytes into a Tri_Mesh.
// On failure returns a zero mesh, a descriptive `err_msg` naming the offending line, and
// ok == false. Never panics: every index is range-checked before use.
obj_load_bytes :: proc(
	data: []byte,
	allocator := context.allocator,
	compute_watertight := false,
) -> (m: Tri_Mesh, err_msg: string, ok: bool) {
	// Scratch buffers use `context.allocator` (never the temp allocator) so the `defer delete`
	// below really releases them on every call; a looping loader would otherwise grow temp memory.
	verts := make([dynamic][3]f32, 0, 1024, context.allocator)
	defer delete(verts)

	tris := make([dynamic][3][3]f32, 0, 2048, context.allocator)
	defer delete(tris)

	face_idx := make([dynamic]int, 0, 16, context.allocator)
	defer delete(face_idx)

	line_no := 0
	rest := string(data)
	for len(rest) > 0 {
		line_no += 1

		nl := strings.index_byte(rest, '\n')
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

		txt := strings.trim_space(line)
		if len(txt) == 0 || txt[0] == '#' {
			continue
		}

		sp := 0
		for sp < len(txt) && !obj_import_is_separator(txt[sp]) {
			sp += 1
		}
		keyword := txt[:sp]
		args := strings.trim_space(txt[sp:])

		switch keyword {
		case "v":
			coord: [3]f32
			have := 0
			rem := args
			for have < 3 {
				tok, next := obj_import_next_token(rem)
				rem = next
				if len(tok) == 0 {
					return {}, fmt.tprintf(
						"obj_load_bytes: line %d: `v` needs 3 coordinates, found %d",
						line_no,
						have,
					), false
				}
				val, pok := strconv.parse_f32(tok)
				if !pok {
					return {}, fmt.tprintf(
						"obj_load_bytes: line %d: malformed `v` coordinate %q",
						line_no,
						tok,
					), false
				}
				// `nan`/`inf` parse successfully but poison every later bounds/volume/boolean op.
				if math.is_nan(f64(val)) || math.is_inf(f64(val), 0) {
					return {}, fmt.tprintf(
						"obj_load_bytes: line %d: non-finite `v` coordinate %q (NaN/Inf cannot be modeled; fix the exporter or filter the vertex)",
						line_no,
						tok,
					), false
				}
				coord[have] = val
				have += 1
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
						tok,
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
			}
			if len(face_idx) < 3 {
				return {}, fmt.tprintf(
					"obj_load_bytes: line %d: face needs at least 3 vertices, found %d",
					line_no,
					len(face_idx),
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

	m, err_msg, ok = obj_load_bytes(data, allocator, compute_watertight)
	return
}
