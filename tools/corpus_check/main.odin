package corpus_check

import "base:intrinsics"
import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:slice"
import "core:strconv"
import "core:strings"
import "core:thread"
import "core:time"

// Role: Parallel offline STEP/P21 corpus validator and non-STEP fixture counter in pure Odin.
// Wiring: Reads tests/corpus/manifest.json, scans external/local roots, writes references/corpus/index.json.

Manifest :: struct {
	schema_version:   int               `json:"schema_version"`,
	external_sources: []External_Source `json:"external_sources"`,
	local_sources:    []Local_Source    `json:"local_sources"`,
}

External_Source :: struct {
	id:             string   `json:"id"`,
	dest:           string   `json:"dest"`,
	scan_subdir:    string   `json:"scan_subdir"`,
	license:        string   `json:"license"`,
	category:       string   `json:"category"`,
	tier:           string   `json:"tier"`,
	min_step_files: int      `json:"min_step_files"`,
	scan_globs:     []string `json:"scan_globs"`,
	min_files:      int      `json:"min_files"`,
}

Local_Source :: struct {
	id:             string `json:"id"`,
	path:           string `json:"path"`,
	category:       string `json:"category"`,
	tier:           string `json:"tier"`,
	min_step_files: int    `json:"min_step_files"`,
}

Entity_Counts :: struct {
	advanced_face:  i64 `json:"advanced_face"`,
	closed_shell:   i64 `json:"closed_shell"`,
	open_shell:     i64 `json:"open_shell"`,
	plane:          i64 `json:"plane"`,
	cylinder:       i64 `json:"cylinder"`,
	cone:           i64 `json:"cone"`,
	sphere:         i64 `json:"sphere"`,
	torus:          i64 `json:"torus"`,
	bspline_surf:   i64 `json:"bspline_surf"`,
	bspline_curve:  i64 `json:"bspline_curve"`,
	occurrence:     i64 `json:"occurrence"`,
	manifold_solid: i64 `json:"manifold_solid"`,
}

Index_Entry :: struct {
	source:     string        `json:"source"`,
	kind:       string        `json:"kind"`,
	category:   string        `json:"category"`,
	tier:       string        `json:"tier"`,
	license:    string        `json:"license"`,
	path:       string        `json:"path"`,
	bytes:      i64           `json:"bytes"`,
	valid_p21:  bool          `json:"valid_p21"`,
	has_header: bool          `json:"has_header"`,
	has_end:    bool          `json:"has_end"`,
	is_lfs:     bool          `json:"is_lfs"`,
	schema:     string        `json:"schema"`,
	counts:     Entity_Counts `json:"counts"`,
}

Corpus_Index :: struct {
	schema_totals:              map[string]int `json:"schema_totals"`,
	total_step_files:           int            `json:"total_step_files"`,
	total_valid_p21:            int            `json:"total_valid_p21"`,
	total_mb:                   f64            `json:"total_mb"`,
	total_faces:                i64            `json:"total_faces"`,
	total_bspline_entities:     i64            `json:"total_bspline_entities"`,
	total_assembly_occurrences: i64            `json:"total_assembly_occurrences"`,
	entries:                    []Index_Entry  `json:"entries"`,
}

Source_Spec :: struct {
	kind:       string,
	id:         string,
	root:       string,
	category:   string,
	tier:       string,
	license:    string,
	min_steps:  int,
	scan_globs: []string,
	min_files:  int,
}

Scan_Job :: struct {
	source_idx: int,
	path:       string,
}

Scan_Result :: struct {
	ok:               bool,
	bytes:            i64,
	valid_p21:        bool,
	has_header:       bool,
	has_end:          bool,
	has_data_section: bool,
	has_endsec:       bool,
	is_lfs:           bool,
	schema_buf:       [24]u8,
	schema_len:       u8,
	counts:           Entity_Counts,
}

// Lexer state carried across chunk boundaries so strings, comments, split tokens,
// and complex P21 B-spline entity instances are never miscounted.
Scan_State :: struct {
	in_string:         bool,
	pending_quote:     bool,
	in_comment:        bool,
	prev_slash:        bool,
	prev_star:         bool,
	prev_ident:        bool,
	saw_bspline_surf:  bool,
	saw_bspline_curve: bool,
	saw_data_sec:      bool,
	endsec_count:      int,
}

Worker_Ctx :: struct {
	jobs:     []Scan_Job,
	results:  []Scan_Result,
	next_idx: ^int,
	work_buf: []byte,
	head_buf: []byte,
	tail_buf: []byte,
}

HEAD_SIZE       :: 16 * 1024
TAIL_SIZE       :: 4 * 1024
CHUNK_SIZE      :: 2 * 1024 * 1024
CARRY_SIZE      :: 256
DEFAULT_WORKERS :: 6

// Byte classes for single-lookup fast scanning.
CLS_OTHER  : u8 : 0
CLS_IDENT  : u8 : 1
CLS_TRACK  : u8 : 2 // Starting letter of a tracked P21 entity/section token
CLS_QUOTE  : u8 : 3 // '\''
CLS_SLASH  : u8 : 4 // '/'
CLS_SEMI   : u8 : 5 // ';'

@(rodata)
BYTE_CLASS := [256]u8{
	'\'' = CLS_QUOTE,
	'/'  = CLS_SLASH,
	';'  = CLS_SEMI,
	'_'  = CLS_IDENT,
	'0' = CLS_IDENT, '1' = CLS_IDENT, '2' = CLS_IDENT, '3' = CLS_IDENT, '4' = CLS_IDENT,
	'5' = CLS_IDENT, '6' = CLS_IDENT, '7' = CLS_IDENT, '8' = CLS_IDENT, '9' = CLS_IDENT,
	'A' = CLS_TRACK, 'B' = CLS_TRACK, 'C' = CLS_TRACK, 'D' = CLS_TRACK, 'E' = CLS_TRACK,
	'F' = CLS_IDENT, 'G' = CLS_IDENT, 'H' = CLS_IDENT, 'I' = CLS_IDENT, 'J' = CLS_IDENT,
	'K' = CLS_IDENT, 'L' = CLS_IDENT, 'M' = CLS_TRACK, 'N' = CLS_TRACK, 'O' = CLS_TRACK,
	'P' = CLS_TRACK, 'Q' = CLS_IDENT, 'R' = CLS_TRACK, 'S' = CLS_TRACK, 'T' = CLS_TRACK,
	'U' = CLS_IDENT, 'V' = CLS_IDENT, 'W' = CLS_IDENT, 'X' = CLS_IDENT, 'Y' = CLS_IDENT,
	'Z' = CLS_IDENT,
	'a' = CLS_IDENT, 'b' = CLS_IDENT, 'c' = CLS_IDENT, 'd' = CLS_IDENT, 'e' = CLS_IDENT,
	'f' = CLS_IDENT, 'g' = CLS_IDENT, 'h' = CLS_IDENT, 'i' = CLS_IDENT, 'j' = CLS_IDENT,
	'k' = CLS_IDENT, 'l' = CLS_IDENT, 'm' = CLS_IDENT, 'n' = CLS_IDENT, 'o' = CLS_IDENT,
	'p' = CLS_IDENT, 'q' = CLS_IDENT, 'r' = CLS_IDENT, 's' = CLS_IDENT, 't' = CLS_IDENT,
	'u' = CLS_IDENT, 'v' = CLS_IDENT, 'w' = CLS_IDENT, 'x' = CLS_IDENT, 'y' = CLS_IDENT,
	'z' = CLS_IDENT,
}

@(rodata)
IS_IDENT := [256]bool{
	'_' = true,
	'0' = true, '1' = true, '2' = true, '3' = true, '4' = true,
	'5' = true, '6' = true, '7' = true, '8' = true, '9' = true,
	'A' = true, 'B' = true, 'C' = true, 'D' = true, 'E' = true,
	'F' = true, 'G' = true, 'H' = true, 'I' = true, 'J' = true,
	'K' = true, 'L' = true, 'M' = true, 'N' = true, 'O' = true,
	'P' = true, 'Q' = true, 'R' = true, 'S' = true, 'T' = true,
	'U' = true, 'V' = true, 'W' = true, 'X' = true, 'Y' = true,
	'Z' = true,
	'a' = true, 'b' = true, 'c' = true, 'd' = true, 'e' = true,
	'f' = true, 'g' = true, 'h' = true, 'i' = true, 'j' = true,
	'k' = true, 'l' = true, 'm' = true, 'n' = true, 'o' = true,
	'p' = true, 'q' = true, 'r' = true, 's' = true, 't' = true,
	'u' = true, 'v' = true, 'w' = true, 'x' = true, 'y' = true,
	'z' = true,
}

ascii_lower :: #force_inline proc(b: byte) -> byte {
	if b >= 'A' && b <= 'Z' {
		return b + 32
	}
	return b
}

has_suffix_ci :: proc(name, suffix: string) -> bool {
	if len(name) < len(suffix) {
		return false
	}
	off := len(name) - len(suffix)
	for i := 0; i < len(suffix); i += 1 {
		if ascii_lower(name[off + i]) != ascii_lower(suffix[i]) {
			return false
		}
	}
	return true
}

has_step_ext :: proc(name: string) -> bool {
	return has_suffix_ci(name, ".step") || has_suffix_ci(name, ".stp")
}

matches_any_glob :: proc(name: string, globs: []string) -> bool {
	for g in globs {
		ext := g
		if strings.has_prefix(ext, "*") {
			ext = ext[1:]
		}
		if len(ext) > 0 && has_suffix_ci(name, ext) {
			return true
		}
	}
	return false
}

contains_ci :: proc(hay, needle: string) -> bool {
	if len(needle) == 0 { return true }
	if len(hay) < len(needle) { return false }
	limit := len(hay) - len(needle)
	first := ascii_lower(needle[0])
	for i := 0; i <= limit; i += 1 {
		if ascii_lower(hay[i]) != first { continue }
		match := true
		for j := 1; j < len(needle); j += 1 {
			if ascii_lower(hay[i + j]) != ascii_lower(needle[j]) {
				match = false
				break
			}
		}
		if match { return true }
	}
	return false
}

set_schema_buf :: proc(res: ^Scan_Result, s: string) {
	n := min(len(s), len(res.schema_buf))
	copy(res.schema_buf[:n], transmute([]byte)s[:n])
	res.schema_len = u8(n)
}

classify_schema_into :: proc(raw: string, res: ^Scan_Result) {
	if contains_ci(raw, "AP242") || contains_ci(raw, "MANAGED_MODEL_BASED_3D_ENGINEERING") {
		set_schema_buf(res, "AP242")
		return
	}
	if contains_ci(raw, "AUTOMOTIVE_DESIGN") || contains_ci(raw, "AP214") {
		set_schema_buf(res, "AP214")
		return
	}
	if contains_ci(raw, "CONFIG_CONTROL_DESIGN") || contains_ci(raw, "AP203") {
		set_schema_buf(res, "AP203")
		return
	}
	if len(raw) == 0 {
		set_schema_buf(res, "UNKNOWN")
		return
	}
	set_schema_buf(res, raw)
}

// Finds FILE_SCHEMA outside comments and quoted strings inside the header slice.
extract_schema_into :: proc(head: []byte, res: ^Scan_Result) {
	in_str := false
	in_cmt := false
	prev_slash := false
	prev_star := false
	i := 0
	n := len(head)
	marker := "FILE_SCHEMA"
	for i < n {
		c := head[i]
		if in_cmt {
			if prev_star && c == '/' {
				in_cmt = false
				prev_star = false
			} else {
				prev_star = (c == '*')
			}
			i += 1
			continue
		}
		if in_str {
			if c == '\'' {
				if i + 1 < n && head[i + 1] == '\'' {
					i += 2
					continue
				}
				in_str = false
			}
			i += 1
			continue
		}
		if prev_slash && c == '*' {
			in_cmt = true
			prev_slash = false
			prev_star = false
			i += 1
			continue
		}
		prev_slash = (c == '/')
		if c == '\'' {
			in_str = true
			i += 1
			continue
		}
		if c == 'F' && i + len(marker) <= n && (i == 0 || !IS_IDENT[head[i - 1]]) {
			if string(head[i:i + len(marker)]) == marker && (i + len(marker) == n || !IS_IDENT[head[i + len(marker)]]) {
				j := i + len(marker)
				// Skip whitespace/comments until '(' then first quoted schema string.
				found_paren := false
				c2 := false
				pstar := false
				pslash := false
				for j < n {
					ch := head[j]
					if c2 {
						if pstar && ch == '/' {
							c2 = false
							pstar = false
						} else {
							pstar = (ch == '*')
						}
						j += 1
						continue
					}
					if pslash && ch == '*' {
						c2 = true
						pslash = false
						pstar = false
						j += 1
						continue
					}
					pslash = (ch == '/')
					if !found_paren {
						if ch == '(' {
							found_paren = true
						} else if ch == ';' {
							break
						}
					} else if ch == '\'' {
						j += 1
						start := j
						for j < n {
							if head[j] == '\'' {
								if j + 1 < n && head[j + 1] == '\'' {
									j += 2
									continue
								}
								break
							}
							j += 1
						}
						classify_schema_into(string(head[start:j]), res)
						return
					} else if ch == ';' {
						break
					}
					j += 1
				}
			}
		}
		i += 1
	}
	set_schema_buf(res, "UNKNOWN")
}

// Fast lexer-aware P21 entity scanner.
// Skips '...' strings (with '' escapes) and /* ... */ comments across chunk boundaries.
// Counts B_SPLINE_SURFACE / B_SPLINE_CURVE at most once per entity instance (reset on ';').
scan_chunk_entities :: proc(buf: []byte, counts: ^Entity_Counts, st: ^Scan_State) {
	in_string := st.in_string
	pending_quote := st.pending_quote
	in_comment := st.in_comment
	prev_slash := st.prev_slash
	prev_star := st.prev_star
	prev_ident := st.prev_ident
	saw_bspline_surf := st.saw_bspline_surf
	saw_bspline_curve := st.saw_bspline_curve
	saw_data_sec := st.saw_data_sec
	endsec_count := st.endsec_count

	i := 0
	n := len(buf)
	for i < n {
		if in_comment {
			for i < n {
				c := buf[i]
				i += 1
				if prev_star && c == '/' {
					in_comment = false
					prev_star = false
					prev_slash = false
					prev_ident = false
					break
				}
				prev_star = (c == '*')
			}
			continue
		}
		if in_string {
			if pending_quote {
				pending_quote = false
				if buf[i] == '\'' {
					i += 1
					continue
				}
				in_string = false
				prev_ident = false
				continue
			}
			for i < n {
				if buf[i] == '\'' {
					if i + 1 < n {
						if buf[i + 1] == '\'' {
							i += 2
							continue
						}
						i += 1
						in_string = false
						prev_ident = false
						break
					}
					pending_quote = true
					i += 1
					break
				}
				i += 1
			}
			continue
		}

		// Tight zero-branch skip loop over non-interesting bytes (digits, spaces, punctuation, commas).
		if !prev_slash {
			start_skip := i
			for i < n && BYTE_CLASS[buf[i]] == CLS_OTHER {
				i += 1
			}
			if i > start_skip {
				prev_ident = false
				if i >= n { break }
			}
		}

		c := buf[i]
		if prev_slash {
			prev_slash = false
			if c == '*' {
				in_comment = true
				prev_star = false
				prev_ident = false
				i += 1
				continue
			}
		}

		cls := BYTE_CLASS[c]
		switch cls {
		case CLS_OTHER:
			prev_ident = false
			i += 1
			continue
		case CLS_QUOTE:
			in_string = true
			pending_quote = false
			prev_ident = false
			i += 1
			continue
		case CLS_SLASH:
			prev_slash = true
			prev_ident = false
			i += 1
			continue
		case CLS_SEMI:
			saw_bspline_surf = false
			saw_bspline_curve = false
			prev_ident = false
			i += 1
			continue
		case CLS_IDENT:
			prev_ident = true
			i += 1
			for i < n && IS_IDENT[buf[i]] {
				i += 1
			}
			continue
		}

		// cls == CLS_TRACK
		if prev_ident {
			i += 1
			for i < n && IS_IDENT[buf[i]] {
				i += 1
			}
			continue
		}

		start := i
		i += 1
		for i < n && IS_IDENT[buf[i]] {
			i += 1
		}
		prev_ident = true
		tok := string(buf[start:i])
		// Dispatch on first byte so no length collision can ever shadow B_SPLINE_* prefixes.
		switch tok[0] {
		case 'A':
			if tok == "ADVANCED_FACE" {
				counts.advanced_face += 1
			}
		case 'B':
			if len(tok) >= 16 && strings.has_prefix(tok, "B_SPLINE_SURFACE") {
				if !saw_bspline_surf {
					counts.bspline_surf += 1
					saw_bspline_surf = true
				}
			} else if len(tok) >= 14 && strings.has_prefix(tok, "B_SPLINE_CURVE") {
				if !saw_bspline_curve {
					counts.bspline_curve += 1
					saw_bspline_curve = true
				}
			}
		case 'C':
			if tok == "CLOSED_SHELL" {
				counts.closed_shell += 1
			} else if tok == "CYLINDRICAL_SURFACE" {
				counts.cylinder += 1
			} else if tok == "CONICAL_SURFACE" {
				counts.cone += 1
			}
		case 'D':
			if tok == "DATA" && i < n && buf[i] == ';' {
				saw_data_sec = true
			}
		case 'E':
			if tok == "ENDSEC" && i < n && buf[i] == ';' {
				endsec_count += 1
			}
		case 'M':
			if tok == "MANIFOLD_SOLID_BREP" {
				counts.manifold_solid += 1
			}
		case 'N':
			if tok == "NEXT_ASSEMBLY_USAGE_OCCURRENCE" {
				counts.occurrence += 1
			}
		case 'O':
			if tok == "OPEN_SHELL" {
				counts.open_shell += 1
			}
		case 'P':
			if tok == "PLANE" {
				counts.plane += 1
			}
		case 'R':
			if tok == "RATIONAL_B_SPLINE_SURFACE" {
				if !saw_bspline_surf {
					counts.bspline_surf += 1
					saw_bspline_surf = true
				}
			} else if tok == "RATIONAL_B_SPLINE_CURVE" {
				if !saw_bspline_curve {
					counts.bspline_curve += 1
					saw_bspline_curve = true
				}
			}
		case 'S':
			if tok == "SPHERICAL_SURFACE" {
				counts.sphere += 1
			}
		case 'T':
			if tok == "TOROIDAL_SURFACE" {
				counts.torus += 1
			}
		}
	}

	st.in_string = in_string
	st.pending_quote = pending_quote
	st.in_comment = in_comment
	st.prev_slash = prev_slash
	st.prev_star = prev_star
	st.prev_ident = prev_ident
	st.saw_bspline_surf = saw_bspline_surf
	st.saw_bspline_curve = saw_bspline_curve
	st.saw_data_sec = saw_data_sec
	st.endsec_count = endsec_count
}

inspect_step :: proc(path: string, work_buf, head_buf, tail_buf: []byte) -> Scan_Result {
	res: Scan_Result
	f, err := os.open(path)
	if err != nil {
		return res
	}
	defer os.close(f)

	sz, sz_err := os.file_size(f)
	if sz_err != nil {
		return res
	}
	res.bytes = sz

	if sz <= i64(len(head_buf)) {
		whole := head_buf[:int(sz)]
		if len(whole) > 0 {
			if _, r_err := os.read_at(f, whole, 0); r_err != nil && r_err != .EOF {
				return res
			}
		}
		head_s := string(whole)
		trimmed := strings.trim_left_space(head_s)
		res.is_lfs = strings.has_prefix(trimmed, "version https://git-lfs.github.com/spec/v1")
		res.has_header = strings.contains(head_s, "ISO-10303-21;") && strings.contains(head_s, "HEADER;")
		res.has_end = strings.contains(head_s, "END-ISO-10303-21;")
		extract_schema_into(whole, &res)

		st: Scan_State
		scan_chunk_entities(whole, &res.counts, &st)
		res.has_data_section = st.saw_data_sec
		res.has_endsec = st.endsec_count >= 2
		res.valid_p21 = res.has_header && res.has_end && res.has_data_section && res.has_endsec && !res.is_lfs
		res.ok = true
		return res
	}

	head_slice := head_buf[:len(head_buf)]
	if _, r_err := os.read_at(f, head_slice, 0); r_err != nil && r_err != .EOF {
		return res
	}
	head_s := string(head_slice)
	trimmed := strings.trim_left_space(head_s)
	res.is_lfs = strings.has_prefix(trimmed, "version https://git-lfs.github.com/spec/v1")
	res.has_header = strings.contains(head_s, "ISO-10303-21;") && strings.contains(head_s, "HEADER;")
	extract_schema_into(head_slice, &res)

	tail_off := max(i64(0), sz - i64(len(tail_buf)))
	tail_len := int(sz - tail_off)
	tail_slice := tail_buf[:tail_len]
	if _, r_err := os.read_at(f, tail_slice, tail_off); r_err != nil && r_err != .EOF {
		return res
	}
	res.has_end = strings.contains(string(tail_slice), "END-ISO-10303-21;")

	// Scan the already-loaded head up to a clean token boundary, carrying the trailing
	// slice into work_buf so identifiers straddling HEAD_SIZE are scanned intact.
	st: Scan_State
	head_split := len(head_slice) - CARRY_SIZE
	for head_split < len(head_slice) && IS_IDENT[head_slice[head_split]] {
		head_split += 1
	}
	if head_split >= len(head_slice) {
		head_split = len(head_slice) - 1
	}
	scan_chunk_entities(head_slice[:head_split], &res.counts, &st)
	carry_len := len(head_slice) - head_split
	copy(work_buf[:carry_len], head_slice[head_split:])

	off := i64(len(head_slice))
	for off < sz {
		want := min(len(work_buf) - carry_len, int(sz - off))
		dst := work_buf[carry_len:carry_len + want]
		n, r_err := os.read_at(f, dst, off)
		if n == 0 {
			if r_err == .EOF || r_err == nil {
				break
			}
			return {}
		}
		off += i64(n)
		total := carry_len + n
		if off < sz && total > CARRY_SIZE {
			split := total - CARRY_SIZE
			for split < total && IS_IDENT[work_buf[split]] {
				split += 1
			}
			if split == total {
				// Fallback if an identifier spans the entire carry window.
				split = total - 1
			}
			scan_chunk_entities(work_buf[:split], &res.counts, &st)
			carry_len = total - split
			copy(work_buf[:carry_len], work_buf[split:total])
		} else {
			scan_chunk_entities(work_buf[:total], &res.counts, &st)
			carry_len = 0
		}
		if r_err == .EOF {
			break
		}
		if r_err != nil {
			return {}
		}
	}
	res.has_data_section = st.saw_data_sec
	res.has_endsec = st.endsec_count >= 2
	res.valid_p21 = res.has_header && res.has_end && res.has_data_section && res.has_endsec && !res.is_lfs
	res.ok = true
	return res
}

worker_proc :: proc(t: ^thread.Thread) {
	ctx := (^Worker_Ctx)(t.data)
	for {
		idx := intrinsics.atomic_add(ctx.next_idx, 1)
		if idx >= len(ctx.jobs) {
			break
		}
		ctx.results[idx] = inspect_step(ctx.jobs[idx].path, ctx.work_buf, ctx.head_buf, ctx.tail_buf)
	}
}

collect_matching_files :: proc(root: string, globs: []string, want_step: bool, allocator := context.allocator) -> []string {
	files := make([dynamic]string, allocator)
	w := os.walker_create_path(root)
	defer os.walker_destroy(&w)
	for fi in os.walker_walk(&w) {
		if fi.type != .Regular {
			continue
		}
		matched := has_step_ext(fi.name) if want_step else matches_any_glob(fi.name, globs)
		if matched {
			append(&files, strings.clone(fi.fullpath, allocator))
		}
	}
	slice.sort(files[:])
	return files[:]
}

parse_workers_flag :: proc(args: []string) -> (workers: int, write_index: bool, ok: bool) {
	workers = DEFAULT_WORKERS
	write_index = true
	ok = true
	for i := 0; i < len(args); i += 1 {
		arg := args[i]
		if arg == "--no-index" {
			write_index = false
		} else if arg == "--workers" {
			if i + 1 >= len(args) {
				fmt.eprintln("error: --workers requires an integer value")
				return 0, false, false
			}
			i += 1
			v, parse_ok := strconv.parse_int(args[i])
			if !parse_ok || v < 1 || v > 32 {
				fmt.eprintln("error: --workers must be in 1..32, got:", args[i])
				return 0, false, false
			}
			workers = v
		} else if arg == "--help" || arg == "-h" {
			fmt.println("usage: corpus_check [--no-index] [--workers N]")
			os.exit(0)
		} else {
			fmt.eprintln("error: unknown argument:", arg)
			return 0, false, false
		}
	}
	return workers, write_index, ok
}

rel_or_abs :: proc(cwd, path: string, allocator := context.allocator) -> string {
	if strings.has_prefix(path, cwd) && len(path) > len(cwd) && path[len(cwd)] == '/' {
		return strings.clone(path[len(cwd) + 1:], allocator)
	}
	return strings.clone(path, allocator)
}

main :: proc() {
	t_total := time.now()
	workers, write_index, args_ok := parse_workers_flag(os.args[1:])
	if !args_ok {
		os.exit(2)
	}

	cwd, cwd_err := os.get_working_directory(context.allocator)
	if cwd_err != nil {
		fmt.eprintln("error: failed to get working directory:", cwd_err)
		os.exit(1)
	}
	defer delete(cwd)

	manifest_path, mp_err := os.join_path({cwd, "tests", "corpus", "manifest.json"}, context.temp_allocator)
	if mp_err != nil {
		fmt.eprintln("error: failed to build manifest path:", mp_err)
		os.exit(1)
	}
	raw_manifest, m_err := os.read_entire_file_from_path(manifest_path, context.allocator)
	if m_err != nil {
		fmt.eprintln("error: failed to read manifest:", manifest_path, m_err)
		os.exit(1)
	}
	defer delete(raw_manifest)

	manifest: Manifest
	if u_err := json.unmarshal(raw_manifest, &manifest); u_err != nil {
		fmt.eprintln("error: failed to parse manifest:", u_err)
		os.exit(1)
	}

	specs := make([dynamic]Source_Spec, context.allocator)
	defer delete(specs)

	for &s in manifest.external_sources {
		root, j_err := os.join_path({cwd, s.dest}, context.allocator)
		if j_err != nil {
			fmt.eprintln("error: invalid dest for", s.id, s.dest, j_err)
			os.exit(1)
		}
		if len(s.scan_subdir) > 0 {
			sub, s_err := os.join_path({root, s.scan_subdir}, context.allocator)
			delete(root)
			if s_err != nil {
				fmt.eprintln("error: invalid scan_subdir for", s.id, s.scan_subdir, s_err)
				os.exit(1)
			}
			root = sub
		}
		append(&specs, Source_Spec{
			kind       = "external",
			id         = s.id,
			root       = root,
			category   = s.category,
			tier       = s.tier,
			license    = s.license,
			min_steps  = s.min_step_files,
			scan_globs = s.scan_globs,
			min_files  = s.min_files,
		})
	}
	for &s in manifest.local_sources {
		joined, j_err := os.join_path({cwd, s.path}, context.temp_allocator)
		if j_err != nil {
			fmt.eprintln("error: invalid path for", s.id, s.path, j_err)
			os.exit(1)
		}
		abs, abs_err := os.get_absolute_path(joined, context.allocator)
		root := abs if abs_err == nil else strings.clone(joined, context.allocator)
		append(&specs, Source_Spec{
			kind      = "local",
			id        = s.id,
			root      = root,
			category  = s.category,
			tier      = s.tier,
			license   = "local",
			min_steps = s.min_step_files,
		})
	}
	defer {
		for &sp in specs { delete(sp.root) }
	}

	// Phase 1: Walk all sources and collect scan jobs + non-STEP fixture counts.
	t_walk := time.now()
	jobs := make([dynamic]Scan_Job, context.allocator)
	defer {
		for &j in jobs { delete(j.path) }
		delete(jobs)
	}
	src_exists := make([]bool, len(specs))
	defer delete(src_exists)
	src_job_start := make([]int, len(specs))
	defer delete(src_job_start)
	src_job_count := make([]int, len(specs))
	defer delete(src_job_count)
	src_other_count := make([]int, len(specs))
	defer delete(src_other_count)

	for &sp, si in specs {
		free_all(context.temp_allocator)
		if !os.exists(sp.root) {
			continue
		}
		src_exists[si] = true
		src_job_start[si] = len(jobs)
		step_files := collect_matching_files(sp.root, nil, true, context.allocator)
		for path in step_files {
			append(&jobs, Scan_Job{source_idx = si, path = path})
		}
		delete(step_files)
		src_job_count[si] = len(jobs) - src_job_start[si]
		if len(sp.scan_globs) > 0 {
			other_files := collect_matching_files(sp.root, sp.scan_globs, false, context.temp_allocator)
			src_other_count[si] = len(other_files)
		}
	}
	walk_ms := time.duration_milliseconds(time.since(t_walk))

	// Phase 2: Scan all STEP files in parallel using per-worker buffers.
	t_scan := time.now()
	results := make([]Scan_Result, len(jobs))
	defer delete(results)

	nworkers := min(workers, max(1, len(jobs)))
	next_idx := 0
	if nworkers <= 1 {
		work_buf := make([]byte, CHUNK_SIZE + CARRY_SIZE)
		head_buf := make([]byte, HEAD_SIZE)
		tail_buf := make([]byte, TAIL_SIZE)
		defer delete(work_buf)
		defer delete(head_buf)
		defer delete(tail_buf)
		for i := 0; i < len(jobs); i += 1 {
			results[i] = inspect_step(jobs[i].path, work_buf, head_buf, tail_buf)
		}
	} else {
		ctxs := make([]Worker_Ctx, nworkers)
		threads := make([]^thread.Thread, nworkers)
		defer delete(ctxs)
		defer delete(threads)
		for w := 0; w < nworkers; w += 1 {
			ctxs[w] = Worker_Ctx{
				jobs     = jobs[:],
				results  = results,
				next_idx = &next_idx,
				work_buf = make([]byte, CHUNK_SIZE + CARRY_SIZE),
				head_buf = make([]byte, HEAD_SIZE),
				tail_buf = make([]byte, TAIL_SIZE),
			}
			t := thread.create(worker_proc)
			t.data = &ctxs[w]
			threads[w] = t
			thread.start(t)
		}
		for w := 0; w < nworkers; w += 1 {
			thread.join(threads[w])
			thread.destroy(threads[w])
			delete(ctxs[w].work_buf)
			delete(ctxs[w].head_buf)
			delete(ctxs[w].tail_buf)
		}
	}
	scan_ms := time.duration_milliseconds(time.since(t_scan))

	// Phase 3: Deterministic ordered merge and summary output.
	entries := make([dynamic]Index_Entry, 0, len(jobs), context.allocator)
	defer {
		for &e in entries {
			delete(e.path)
			delete(e.schema)
		}
		delete(entries)
	}
	schema_totals := make(map[string]int)
	defer {
		for k in schema_totals { delete(k) }
		delete(schema_totals)
	}

	total_steps := 0
	total_valid := 0
	total_bytes: i64 = 0
	total_faces: i64 = 0
	total_bspline: i64 = 0
	total_occ: i64 = 0
	invalid_count := 0
	missing_count := 0

	fmt.printf("%-24s %-8s %-11s %5s %5s %7s %8s %8s %7s\n",
		"Source", "Kind", "Tier", "STEP", "Valid", "MB", "Faces", "BSpline", "AsmOcc")
	fmt.println("--------------------------------------------------------------------------------------------")

	for &sp, si in specs {
		if !src_exists[si] {
			if sp.kind == "external" || sp.min_steps > 0 || sp.min_files > 0 {
				missing_count += 1
			}
			fmt.printf("%-24s %-8s %-11s %5s %5s %7s %8s %8s %7s\n",
				sp.id, sp.kind, sp.tier, "MISS", "-", "-", "-", "-", "-")
			continue
		}

		start_i := src_job_start[si]
		count_i := src_job_count[si]
		src_valid := 0
		src_bytes: i64 = 0
		src_faces: i64 = 0
		src_bspline: i64 = 0
		src_occ: i64 = 0

		for k := 0; k < count_i; k += 1 {
			ji := start_i + k
			path := jobs[ji].path
			res := &results[ji]
			if !res.ok {
				invalid_count += 1
				fmt.eprintln("INVALID (unreadable):", path)
				continue
			}
			src_bytes += res.bytes
			if res.valid_p21 {
				src_valid += 1
			} else {
				invalid_count += 1
				fmt.eprintf("INVALID P21: %s (header=%v data=%v endsec=%v end=%v lfs=%v)\n",
					path, res.has_header, res.has_data_section, res.has_endsec, res.has_end, res.is_lfs)
			}
			schema_str := string(res.schema_buf[:int(res.schema_len)])
			if existing, has := schema_totals[schema_str]; has {
				schema_totals[schema_str] = existing + 1
			} else {
				schema_totals[strings.clone(schema_str)] = 1
			}
			src_faces += res.counts.advanced_face
			src_bspline += res.counts.bspline_surf + res.counts.bspline_curve
			src_occ += res.counts.occurrence
			append(&entries, Index_Entry{
				source     = sp.id,
				kind       = sp.kind,
				category   = sp.category,
				tier       = sp.tier,
				license    = sp.license,
				path       = rel_or_abs(cwd, path, context.allocator),
				bytes      = res.bytes,
				valid_p21  = res.valid_p21,
				has_header = res.has_header,
				has_end    = res.has_end,
				is_lfs     = res.is_lfs,
				schema     = strings.clone(schema_str),
				counts     = res.counts,
			})
		}

		if count_i < sp.min_steps {
			missing_count += 1
			fmt.eprintf("SHORT: %s found %d STEP files, expected >= %d\n", sp.id, count_i, sp.min_steps)
		}
		if len(sp.scan_globs) > 0 && src_other_count[si] < sp.min_files {
			missing_count += 1
			fmt.eprintf("SHORT: %s found %d matching non-STEP files, expected >= %d\n",
				sp.id, src_other_count[si], sp.min_files)
		}

		total_steps += count_i
		total_valid += src_valid
		total_bytes += src_bytes
		total_faces += src_faces
		total_bspline += src_bspline
		total_occ += src_occ

		fmt.printf("%-24s %-8s %-11s %5d %5d %7.1f %8d %8d %7d",
			sp.id, sp.kind, sp.tier, count_i, src_valid, f64(src_bytes) / 1e6, src_faces, src_bspline, src_occ)
		if len(sp.scan_globs) > 0 {
			fmt.printf("  [fixtures=%d]", src_other_count[si])
		}
		fmt.println()
	}

	fmt.println("--------------------------------------------------------------------------------------------")
	fmt.printf("%-24s %-8s %-11s %5d %5d %7.1f %8d %8d %7d\n",
		"TOTAL", "", "", total_steps, total_valid, f64(total_bytes) / 1e6, total_faces, total_bspline, total_occ)

	schema_keys := make([dynamic]string, 0, len(schema_totals), context.temp_allocator)
	for k in schema_totals {
		append(&schema_keys, k)
	}
	slice.sort(schema_keys[:])
	fmt.print("\nSchemas: ")
	for k, i in schema_keys {
		if i > 0 { fmt.print(", ") }
		fmt.printf("%s=%d", k, schema_totals[k])
	}

	json_ms: f64 = 0
	if write_index {
		t_json := time.now()
		index_dir, id_err := os.join_path({cwd, "references", "corpus"}, context.temp_allocator)
		if id_err != nil {
			fmt.eprintln("error: failed to build index dir:", id_err)
			os.exit(1)
		}
		if mk_err := os.make_directory_all(index_dir); mk_err != nil {
			fmt.eprintln("error: failed to create index dir:", index_dir, mk_err)
			os.exit(1)
		}
		index_path, ip_err := os.join_path({index_dir, "index.json"}, context.temp_allocator)
		if ip_err != nil {
			fmt.eprintln("error: failed to build index path:", ip_err)
			os.exit(1)
		}
		idx := Corpus_Index{
			schema_totals              = schema_totals,
			total_step_files           = total_steps,
			total_valid_p21            = total_valid,
			total_mb                   = f64(total_bytes) / 1e6,
			total_faces                = total_faces,
			total_bspline_entities     = total_bspline,
			total_assembly_occurrences = total_occ,
			entries                    = entries[:],
		}
		data, j_err := json.marshal(idx, {pretty = true, use_spaces = true, spaces = 2})
		if j_err != nil {
			fmt.eprintln("error: failed to marshal index.json:", j_err)
			os.exit(1)
		}
		defer delete(data)
		if w_err := os.write_entire_file_from_bytes(index_path, data); w_err != nil {
			fmt.eprintln("error: failed to write index.json:", w_err)
			os.exit(1)
		}
		json_ms = time.duration_milliseconds(time.since(t_json))
		fmt.println("\nWrote references/corpus/index.json")
	} else {
		fmt.println()
	}

	total_ms := time.duration_milliseconds(time.since(t_total))
	mb_s := (f64(total_bytes) / 1e6) / max(scan_ms / 1000.0, 1e-6)
	fmt.printf("Invalid/truncated P21: %d | Workers: %d | walk=%.0f ms scan=%.0f ms (%.0f MB/s) json=%.0f ms | Elapsed: %.0f ms\n",
		invalid_count, nworkers, walk_ms, scan_ms, mb_s, json_ms, total_ms)

	if invalid_count > 0 || missing_count > 0 {
		os.exit(1)
	}
}
