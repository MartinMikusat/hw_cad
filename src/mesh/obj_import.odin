package mesh

import "core:fmt"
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
	for i < len(t) && t[i] != ' ' && t[i] != '\t' {
		i += 1
	}
	return t[:i], t[i:]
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

// Parse Wavefront ASCII OBJ bytes into a Tri_Mesh.
// On failure returns a zero mesh, a descriptive `err_msg` naming the offending line, and
// ok == false. Never panics: every index is range-checked before use.
obj_load_bytes :: proc(
	data: []byte,
	allocator := context.allocator,
	compute_watertight := false,
) -> (m: Tri_Mesh, err_msg: string, ok: bool) {
	verts := make([dynamic][3]f32, 0, 1024, context.temp_allocator)
	defer delete(verts)

	tris := make([dynamic][3][3]f32, 0, 2048, context.temp_allocator)
	defer delete(tris)

	face_idx := make([dynamic]int, 0, 16, context.temp_allocator)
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
		for sp < len(txt) && txt[sp] != ' ' && txt[sp] != '\t' {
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
			v0 := verts[face_idx[0]]
			for i := 1; i + 1 < len(face_idx); i += 1 {
				append(&tris, [3][3]f32{v0, verts[face_idx[i]], verts[face_idx[i + 1]]})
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
	data, read_err := os.read_entire_file_from_path(path, context.allocator)
	if read_err != nil {
		return {}, fmt.tprintf("obj_load_file: cannot read %q: %v", path, read_err), false
	}
	defer delete(data)

	m, err_msg, ok = obj_load_bytes(data, allocator, compute_watertight)
	return
}
