package corpus_check

import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:slice"
import "core:strings"
import "core:time"

// Role: Offline STEP/P21 corpus validator and entity indexer written in pure Odin.
// Wiring: Reads tests/corpus/manifest.json, walks external/local corpus roots, writes references/corpus/index.json.

Manifest :: struct {
	external_sources: []External_Source `json:"external_sources"`,
	local_sources:    []Local_Source    `json:"local_sources"`,
}

External_Source :: struct {
	id:             string `json:"id"`,
	dest:           string `json:"dest"`,
	scan_subdir:    string `json:"scan_subdir"`,
	license:        string `json:"license"`,
	category:       string `json:"category"`,
	tier:           string `json:"tier"`,
	min_step_files: int    `json:"min_step_files"`,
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
	kind:      string,
	id:        string,
	root:      string,
	category:  string,
	tier:      string,
	license:   string,
	min_steps: int,
}

Scan_Result :: struct {
	bytes:      i64,
	valid_p21:  bool,
	has_header: bool,
	has_end:    bool,
	is_lfs:     bool,
	schema:     string,
	counts:     Entity_Counts,
}

CHUNK_SIZE :: 4 * 1024 * 1024
CARRY_SIZE :: 64

is_ident_char :: proc(b: byte) -> bool {
	return (b >= 'A' && b <= 'Z') || (b >= 'a' && b <= 'z') || (b >= '0' && b <= '9') || b == '_'
}

has_step_ext :: proc(name: string) -> bool {
	if len(name) < 4 {
		return false
	}
	lower := strings.to_lower(name, context.temp_allocator)
	return strings.has_suffix(lower, ".step") || strings.has_suffix(lower, ".stp")
}

classify_schema :: proc(raw: string) -> string {
	u := strings.to_upper(raw, context.temp_allocator)
	if strings.contains(u, "AP242") || strings.contains(u, "MANAGED_MODEL_BASED_3D_ENGINEERING") {
		return "AP242"
	}
	if strings.contains(u, "AUTOMOTIVE_DESIGN") || strings.contains(u, "AP214") {
		return "AP214"
	}
	if strings.contains(u, "CONFIG_CONTROL_DESIGN") || strings.contains(u, "AP203") {
		return "AP203"
	}
	if len(raw) == 0 {
		return "UNKNOWN"
	}
	limit := min(len(raw), 24)
	return strings.clone(raw[:limit])
}

extract_schema :: proc(head: []byte) -> string {
	marker := "FILE_SCHEMA"
	s := string(head)
	idx := strings.index(s, marker)
	if idx < 0 {
		return "UNKNOWN"
	}
	rest := s[idx + len(marker):]
	q1 := strings.index_byte(rest, '\'')
	if q1 < 0 {
		return "UNKNOWN"
	}
	rest = rest[q1 + 1:]
	q2 := strings.index_byte(rest, '\'')
	if q2 < 0 {
		return "UNKNOWN"
	}
	return classify_schema(rest[:q2])
}

// Single-pass token scanner over an uppercase identifier run.
// Handles both `NAME(` and SolidWorks `NAME (` with zero regex overhead.
scan_chunk_entities :: proc(buf: []byte, counts: ^Entity_Counts) {
	i := 0
	n := len(buf)
	for i < n {
		c := buf[i]
		// Fast skip until a starting letter of a tracked entity name.
		if c != 'A' && c != 'B' && c != 'C' && c != 'M' && c != 'N' && c != 'O' && c != 'P' && c != 'S' && c != 'T' {
			i += 1
			continue
		}
		if i > 0 && is_ident_char(buf[i - 1]) {
			i += 1
			continue
		}
		start := i
		for i < n && is_ident_char(buf[i]) {
			i += 1
		}
		tok := string(buf[start:i])
		switch tok {
		case "ADVANCED_FACE":
			counts.advanced_face += 1
		case "CLOSED_SHELL":
			counts.closed_shell += 1
		case "OPEN_SHELL":
			counts.open_shell += 1
		case "PLANE":
			counts.plane += 1
		case "CYLINDRICAL_SURFACE":
			counts.cylinder += 1
		case "CONICAL_SURFACE":
			counts.cone += 1
		case "SPHERICAL_SURFACE":
			counts.sphere += 1
		case "TOROIDAL_SURFACE":
			counts.torus += 1
		case "NEXT_ASSEMBLY_USAGE_OCCURRENCE":
			counts.occurrence += 1
		case "MANIFOLD_SOLID_BREP":
			counts.manifold_solid += 1
		case:
			if strings.has_prefix(tok, "B_SPLINE_SURFACE") {
				counts.bspline_surf += 1
			} else if strings.has_prefix(tok, "B_SPLINE_CURVE") {
				counts.bspline_curve += 1
			}
		}
	}
}

inspect_step :: proc(path: string, work_buf: []byte) -> (res: Scan_Result, ok: bool) {
	f, err := os.open(path)
	if err != nil {
		return {}, false
	}
	defer os.close(f)

	sz, sz_err := os.file_size(f)
	if sz_err != nil {
		return {}, false
	}
	res.bytes = sz

	head_len := int(min(sz, 4096))
	head_buf := work_buf[:head_len]
	if head_len > 0 {
		if _, r_err := os.read_at(f, head_buf, 0); r_err != nil && r_err != .EOF {
			return {}, false
		}
	}
	res.has_header = strings.contains(string(head_buf), "ISO-10303-21;")
	res.is_lfs = strings.contains(string(head_buf), "git-lfs")
	res.schema = extract_schema(head_buf)

	tail_off := max(i64(0), sz - 1024)
	tail_len := int(sz - tail_off)
	tail_buf := work_buf[:tail_len]
	if tail_len > 0 {
		if _, r_err := os.read_at(f, tail_buf, tail_off); r_err != nil && r_err != .EOF {
			return {}, false
		}
	}
	res.has_end = strings.contains(string(tail_buf), "END-ISO-10303-21;")
	res.valid_p21 = res.has_header && res.has_end && !res.is_lfs

	carry_len := 0
	for {
		n, r_err := os.read(f, work_buf[carry_len:])
		if n == 0 {
			if r_err == .EOF || r_err == nil {
				break
			}
			return {}, false
		}
		total := carry_len + n
		if n == len(work_buf) - carry_len && total > CARRY_SIZE {
			// Split at a non-identifier boundary near the end to avoid double/split tokens.
			split := total - CARRY_SIZE
			for split < total && is_ident_char(work_buf[split]) {
				split += 1
			}
			scan_chunk_entities(work_buf[:split], &res.counts)
			carry_len = total - split
			copy(work_buf[:carry_len], work_buf[split:total])
		} else {
			scan_chunk_entities(work_buf[:total], &res.counts)
			carry_len = 0
		}
		if r_err == .EOF {
			break
		}
		if r_err != nil {
			return {}, false
		}
	}
	return res, true
}

collect_step_files :: proc(root: string, allocator := context.allocator) -> []string {
	files := make([dynamic]string, allocator)
	w := os.walker_create_path(root)
	defer os.walker_destroy(&w)
	for fi in os.walker_walk(&w) {
		if fi.type == .Regular && has_step_ext(fi.name) {
			append(&files, strings.clone(fi.fullpath, allocator))
		}
	}
	slice.sort(files[:])
	return files[:]
}

main :: proc() {
	start := time.now()
	write_index := true
	for arg in os.args[1:] {
		if arg == "--no-index" {
			write_index = false
		}
	}

	cwd, cwd_err := os.get_working_directory(context.allocator)
	if cwd_err != nil {
		fmt.eprintln("error: failed to get working directory:", cwd_err)
		os.exit(1)
	}
	defer delete(cwd)

	manifest_path, _ := os.join_path({cwd, "tests", "corpus", "manifest.json"}, context.temp_allocator)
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

	specs := make([dynamic]Source_Spec, context.temp_allocator)
	for s in manifest.external_sources {
		parts := []string{cwd, s.dest}
		root, _ := os.join_path(parts, context.temp_allocator)
		if len(s.scan_subdir) > 0 {
			root, _ = os.join_path({root, s.scan_subdir}, context.temp_allocator)
		}
		append(&specs, Source_Spec{
			kind      = "external",
			id        = s.id,
			root      = root,
			category  = s.category,
			tier      = s.tier,
			license   = s.license,
			min_steps = s.min_step_files,
		})
	}
	for s in manifest.local_sources {
		joined, _ := os.join_path({cwd, s.path}, context.temp_allocator)
		abs, abs_err := os.get_absolute_path(joined, context.temp_allocator)
		root := abs if abs_err == nil else joined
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

	work_buf := make([]byte, CHUNK_SIZE + CARRY_SIZE)
	defer delete(work_buf)

	entries := make([dynamic]Index_Entry)
	defer delete(entries)

	schema_totals := make(map[string]int)
	defer delete(schema_totals)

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

	for sp in specs {
		if !os.exists(sp.root) {
			if sp.kind == "external" {
				missing_count += 1
			}
			fmt.printf("%-24s %-8s %-11s %5s %5s %7s %8s %8s %7s\n",
				sp.id, sp.kind, sp.tier, "MISS", "-", "-", "-", "-", "-")
			continue
		}

		files := collect_step_files(sp.root, context.temp_allocator)
		src_valid := 0
		src_bytes: i64 = 0
		src_faces: i64 = 0
		src_bspline: i64 = 0
		src_occ: i64 = 0

		for path in files {
			res, ok := inspect_step(path, work_buf)
			if !ok {
				invalid_count += 1
				fmt.eprintln("INVALID (unreadable):", path)
				continue
			}
			src_bytes += res.bytes
			if res.valid_p21 {
				src_valid += 1
			} else {
				invalid_count += 1
				fmt.eprintf("INVALID P21: %s (header=%v end=%v lfs=%v)\n", path, res.has_header, res.has_end, res.is_lfs)
			}
			schema_totals[res.schema] += 1
			src_faces += res.counts.advanced_face
			src_bspline += res.counts.bspline_surf + res.counts.bspline_curve
			src_occ += res.counts.occurrence
			append(&entries, Index_Entry{
				source     = sp.id,
				kind       = sp.kind,
				category   = sp.category,
				tier       = sp.tier,
				license    = sp.license,
				path       = strings.clone(path),
				bytes      = res.bytes,
				valid_p21  = res.valid_p21,
				has_header = res.has_header,
				has_end    = res.has_end,
				is_lfs     = res.is_lfs,
				schema     = res.schema,
				counts     = res.counts,
			})
		}

		if len(files) < sp.min_steps {
			missing_count += 1
			fmt.eprintf("SHORT: %s found %d STEP files, expected >= %d\n", sp.id, len(files), sp.min_steps)
		}

		total_steps += len(files)
		total_valid += src_valid
		total_bytes += src_bytes
		total_faces += src_faces
		total_bspline += src_bspline
		total_occ += src_occ

		fmt.printf("%-24s %-8s %-11s %5d %5d %7.1f %8d %8d %7d\n",
			sp.id, sp.kind, sp.tier, len(files), src_valid, f64(src_bytes) / 1e6, src_faces, src_bspline, src_occ)
	}

	elapsed_ms := time.duration_milliseconds(time.since(start))
	fmt.println("--------------------------------------------------------------------------------------------")
	fmt.printf("%-24s %-8s %-11s %5d %5d %7.1f %8d %8d %7d\n",
		"TOTAL", "", "", total_steps, total_valid, f64(total_bytes) / 1e6, total_faces, total_bspline, total_occ)
	fmt.printf("\nSchemas: ")
	first := true
	for k, v in schema_totals {
		if !first {
			fmt.print(", ")
		}
		fmt.printf("%s=%d", k, v)
		first = false
	}
	fmt.printf("\nInvalid/truncated P21: %d | Elapsed: %.0f ms\n", invalid_count, elapsed_ms)

	if write_index {
		index_dir, _ := os.join_path({cwd, "references", "corpus"}, context.temp_allocator)
		_ = os.make_directory_all(index_dir)
		index_path, _ := os.join_path({index_dir, "index.json"}, context.temp_allocator)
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
		fmt.println("Wrote references/corpus/index.json")
	}

	if invalid_count > 0 || missing_count > 0 {
		os.exit(1)
	}
}
