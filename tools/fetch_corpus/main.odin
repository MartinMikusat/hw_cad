package fetch_corpus

import "core:crypto/hash"
import "core:encoding/hex"
import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:strings"

// Role: Idempotent, verifying external CAD test-corpus fetcher written in pure Odin.
// Wiring: Parses tests/corpus/manifest.json, stages pinned git/zip assets into gitignored references/,
//         verifies git HEAD / archive SHA-256 before swapping into place, and reports local sources.

SHA256_MARKER :: ".hwcad_sha256"
STAGE_SUFFIX :: ".tmp_fetch"
ARCHIVE_SUFFIX :: ".tmp_archive"

Manifest :: struct {
	schema_version:   int               `json:"schema_version"`,
	external_sources: []External_Source `json:"external_sources"`,
	local_sources:    []Local_Source    `json:"local_sources"`,
}

External_Source :: struct {
	id:     string `json:"id"`,
	kind:   string `json:"kind"`,
	url:    string `json:"url"`,
	commit: string `json:"commit"`,
	sha256: string `json:"sha256"`,
	dest:   string `json:"dest"`,
}

Local_Source :: struct {
	id:             string `json:"id"`,
	path:           string `json:"path"`,
	min_step_files: int    `json:"min_step_files"`,
}

Options :: struct {
	verify:   bool,
	only_ids: [dynamic]string,
}

print_usage :: proc() {
	fmt.println("usage: fetch_corpus [--verify] [--only <id>]... [--help]")
	fmt.println("")
	fmt.println("Stages the pinned external CAD corpus sources declared in tests/corpus/manifest.json")
	fmt.println("into gitignored references/ and reports every local source.")
	fmt.println("")
	fmt.println("  --verify      Read-only check of checkouts, archive hashes and local sources;")
	fmt.println("                exit 1 on any missing or mismatched source.")
	fmt.println("  --only <id>   Restrict work to the given source id (repeatable).")
	fmt.println("  -h, --help    Print this help and exit without fetching anything.")
}

run_cmd :: proc(args: []string) -> bool {
	state, stdout, stderr, err := os.process_exec({command = args}, context.temp_allocator)
	if err != nil {
		fmt.eprintln("error: failed to exec", args[0], ":", err)
		return false
	}
	if len(stdout) > 0 {
		fmt.print(string(stdout))
	}
	if len(stderr) > 0 {
		fmt.eprint(string(stderr))
	}
	return state.success
}

// Prefixes git invocations so a missing credential helper can never block on an interactive prompt.
run_git :: proc(args: []string) -> bool {
	cmd := make([]string, len(args) + 3, context.temp_allocator)
	cmd[0] = "env"
	cmd[1] = "GIT_TERMINAL_PROMPT=0"
	cmd[2] = "git"
	copy(cmd[3:], args)
	return run_cmd(cmd)
}

git_head :: proc(dir: string) -> (string, bool) {
	state, out, _, err := os.process_exec(
		{command = {"env", "GIT_TERMINAL_PROMPT=0", "git", "-C", dir, "rev-parse", "HEAD"}},
		context.temp_allocator,
	)
	if err != nil || !state.success {
		return "", false
	}
	head := strings.trim_space(string(out))
	if len(head) == 0 {
		return "", false
	}
	return strings.to_lower(head, context.temp_allocator), true
}

dir_non_empty :: proc(path: string) -> bool {
	f, err := os.open(path)
	if err != nil {
		return false
	}
	defer os.close(f)
	entries, r_err := os.read_directory(f, 1, context.temp_allocator)
	if r_err != nil && r_err != .EOF {
		return false
	}
	return len(entries) > 0
}

parent_dir :: proc(path: string) -> string {
	dir, _ := os.split_path(path)
	return dir
}

read_sha_marker :: proc(path: string) -> (string, bool) {
	raw, err := os.read_entire_file_from_path(path, context.temp_allocator)
	if err != nil {
		return "", false
	}
	trimmed := strings.trim_space(string(raw))
	if len(trimmed) == 0 {
		return "", false
	}
	return strings.to_lower(trimmed, context.temp_allocator), true
}

write_sha_marker :: proc(path: string, sha256_lower: string) -> bool {
	line := strings.concatenate({sha256_lower, "\n"}, context.temp_allocator)
	buf := make([]u8, len(line), context.temp_allocator)
	for i in 0 ..< len(line) {
		buf[i] = line[i]
	}
	if w_err := os.write_entire_file_from_bytes(path, buf); w_err != nil {
		fmt.eprintln("error: cannot write hash marker", path, ":", w_err)
		return false
	}
	return true
}

sha256_file_hex :: proc(path: string) -> (string, bool) {
	digest, err := hash.hash_file_by_name(.SHA256, path, false, context.temp_allocator)
	if err != nil {
		fmt.eprintln("error: sha256 failed for", path, ":", err)
		return "", false
	}
	encoded := hex.encode(digest, context.temp_allocator)
	return strings.to_lower(string(encoded), context.temp_allocator), true
}

is_hex_sha :: proc(s: string, digits: int) -> bool {
	if len(s) != digits {
		return false
	}
	for i in 0 ..< len(s) {
		c := s[i]
		hex_digit := (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')
		if !hex_digit {
			return false
		}
	}
	return true
}

has_parent_segment :: proc(path: string) -> bool {
	rest := path
	for len(rest) > 0 {
		idx := strings.index_byte(rest, '/')
		seg := rest
		if idx >= 0 {
			seg = rest[:idx]
			rest = rest[idx + 1:]
		} else {
			rest = ""
		}
		if seg == ".." {
			return true
		}
	}
	return false
}

// Renders a value that may be unavailable (missing repo, missing hash marker) without a bare ternary in arg lists.
text_or :: proc(value: string, ok: bool, fallback: string) -> string {
	if ok {
		return value
	}
	return fallback
}

matches_only :: proc(only_ids: []string, id: string) -> bool {
	if len(only_ids) == 0 {
		return true
	}
	for &want in only_ids {
		if want == id {
			return true
		}
	}
	return false
}

validate_external :: proc(src: External_Source) -> bool {
	if len(src.id) == 0 || len(src.kind) == 0 || len(src.url) == 0 || len(src.dest) == 0 {
		fmt.eprintln("error: manifest source is missing one of id/kind/url/dest")
		return false
	}
	if strings.has_prefix(src.dest, "/") {
		fmt.eprintf("error: source %s dest %s must be a relative path\n", src.id, src.dest)
		return false
	}
	if has_parent_segment(src.dest) {
		fmt.eprintf("error: source %s dest %s must not contain a '..' segment\n", src.id, src.dest)
		return false
	}
	if !strings.has_prefix(src.dest, "references/") {
		fmt.eprintf("error: source %s dest %s must live under references/\n", src.id, src.dest)
		return false
	}
	if strings.has_prefix(src.url, "-") {
		fmt.eprintf("error: source %s url %s must not start with '-'\n", src.id, src.url)
		return false
	}
	url_allowed := strings.has_prefix(src.url, "https://") ||
		strings.has_prefix(src.url, "http://") ||
		strings.has_prefix(src.url, "file://")
	if !url_allowed {
		fmt.eprintf("error: source %s url %s must use https://, http:// or file://\n", src.id, src.url)
		return false
	}
	switch src.kind {
	case "git":
		if !is_hex_sha(src.commit, 40) {
			fmt.eprintf("error: git source %s needs a full 40-char hex commit, got '%s'\n", src.id, src.commit)
			return false
		}
	case "zip":
		if !is_hex_sha(src.sha256, 64) {
			fmt.eprintf("error: zip source %s needs a 64-char hex sha256, got '%s'\n", src.id, src.sha256)
			return false
		}
	case:
		fmt.eprintf("error: source %s has unsupported kind '%s'\n", src.id, src.kind)
		return false
	}
	return true
}

validate_manifest :: proc(manifest: Manifest) -> bool {
	if manifest.schema_version != 1 {
		fmt.eprintf("error: unsupported manifest schema_version %d (expected 1)\n", manifest.schema_version)
		return false
	}
	for &src in manifest.external_sources {
		if !validate_external(src) {
			return false
		}
	}
	for &loc in manifest.local_sources {
		if len(loc.id) == 0 || len(loc.path) == 0 {
			fmt.eprintln("error: local source is missing one of id/path")
			return false
		}
	}
	return true
}

fetch_git :: proc(src: External_Source, dest: string) -> bool {
	want := strings.to_lower(src.commit, context.temp_allocator)
	staging := strings.concatenate({dest, STAGE_SUFFIX}, context.temp_allocator)

	parent := parent_dir(dest)
	if len(parent) > 0 && parent != "." {
		if mk_err := os.make_directory_all(parent); mk_err != nil {
			fmt.eprintln("error: cannot create", parent, "for", src.id, ":", mk_err)
			return false
		}
	}

	_ = os.remove_all(staging)

	fetched := run_git({"init", staging}) &&
		run_git({"-C", staging, "remote", "add", "origin", "--", src.url}) &&
		run_git({"-C", staging, "fetch", "--depth", "1", "origin", src.commit})
	if !fetched {
		// Shallow init+fetch can be refused (uploadpack.allowReachableSHA1InWant off); fall back to a clone.
		_ = os.remove_all(staging)
		fmt.printf("[clone] %s -> %s (depth 1)\n", src.id, src.dest)
		if !run_git({"clone", "--depth", "1", "--", src.url, staging}) {
			_ = os.remove_all(staging)
			return false
		}
		if !run_git({"-C", staging, "fetch", "--depth", "1", "origin", src.commit}) {
			_ = os.remove_all(staging)
			return false
		}
	}

	if !run_git({"-C", staging, "checkout", "--detach", "FETCH_HEAD"}) {
		_ = os.remove_all(staging)
		return false
	}

	have, have_ok := git_head(staging)
	if !have_ok || have != want {
		fmt.eprintf(
			"error: %s staged HEAD %s does not match pinned commit %s\n",
			src.id,
			text_or(have, have_ok, "<unknown>"),
			want,
		)
		_ = os.remove_all(staging)
		return false
	}

	if os.exists(dest) {
		if rm_err := os.remove_all(dest); rm_err != nil {
			fmt.eprintln("error: cannot replace existing", dest, "for", src.id, ":", rm_err)
			_ = os.remove_all(staging)
			return false
		}
	}
	if rn_err := os.rename(staging, dest); rn_err != nil {
		fmt.eprintln("error: cannot move", staging, "->", dest, "for", src.id, ":", rn_err)
		_ = os.remove_all(staging)
		return false
	}
	fmt.printf("[ok] %s checked out at %s (HEAD %s)\n", src.id, src.dest, want)
	return true
}

fetch_zip :: proc(src: External_Source, dest: string) -> bool {
	want := strings.to_lower(src.sha256, context.temp_allocator)
	archive := strings.concatenate({dest, ARCHIVE_SUFFIX}, context.temp_allocator)
	staging := strings.concatenate({dest, STAGE_SUFFIX}, context.temp_allocator)

	parent := parent_dir(dest)
	if len(parent) > 0 && parent != "." {
		if mk_err := os.make_directory_all(parent); mk_err != nil {
			fmt.eprintln("error: cannot create", parent, "for", src.id, ":", mk_err)
			return false
		}
	}
	_ = os.remove(archive)
	_ = os.remove_all(staging)

	fmt.printf("[download] %s -> %s\n", src.id, src.dest)
	if !run_cmd({"curl", "-sfL", "--max-time", "120", "-o", archive, "--", src.url}) {
		fmt.eprintf("error: download failed for %s (%s)\n", src.id, src.url)
		_ = os.remove(archive)
		return false
	}
	got, hashed := sha256_file_hex(archive)
	if !hashed {
		_ = os.remove(archive)
		return false
	}
	if got != want {
		fmt.eprintf("error: SHA-256 mismatch for %s: expected %s, got %s\n", src.id, want, got)
		_ = os.remove(archive)
		return false
	}
	if mk_err := os.make_directory_all(staging); mk_err != nil {
		fmt.eprintln("error: cannot create staging dir", staging, "for", src.id, ":", mk_err)
		_ = os.remove(archive)
		return false
	}
	if !run_cmd({"unzip", "-qo", archive, "-d", staging}) {
		fmt.eprintf("error: unzip failed for %s (%s)\n", src.id, archive)
		_ = os.remove(archive)
		_ = os.remove_all(staging)
		return false
	}
	staged_marker, staged_err := os.join_path({staging, SHA256_MARKER}, context.temp_allocator)
	if staged_err != nil {
		fmt.eprintln("error: cannot build staged hash marker path for", src.id, ":", staged_err)
		_ = os.remove(archive)
		_ = os.remove_all(staging)
		return false
	}
	if !write_sha_marker(staged_marker, want) {
		_ = os.remove(archive)
		_ = os.remove_all(staging)
		return false
	}
	_ = os.remove(archive)

	if os.exists(dest) {
		if rm_err := os.remove_all(dest); rm_err != nil {
			fmt.eprintln("error: cannot replace existing", dest, "for", src.id, ":", rm_err)
			_ = os.remove_all(staging)
			return false
		}
	}
	if rn_err := os.rename(staging, dest); rn_err != nil {
		fmt.eprintln("error: cannot move", staging, "->", dest, "for", src.id, ":", rn_err)
		_ = os.remove_all(staging)
		return false
	}
	fmt.printf("[ok] %s unpacked at %s (sha256 verified)\n", src.id, src.dest)
	return true
}

check_external :: proc(cwd: string, src: External_Source, verify: bool) -> bool {
	dest, dest_err := os.join_path({cwd, src.dest}, context.temp_allocator)
	if dest_err != nil {
		fmt.eprintln("error: cannot build destination path for", src.id, "(", src.dest, "):", dest_err)
		return false
	}
	present := os.exists(dest) && dir_non_empty(dest)

	switch src.kind {
	case "git":
		want := strings.to_lower(src.commit, context.temp_allocator)
		if present {
			have, have_ok := git_head(dest)
			if have_ok && have == want {
				fmt.printf("[ok] %s present at %s (HEAD %s)\n", src.id, src.dest, want)
				return true
			}
			have_text := text_or(have, have_ok, "<unknown>")
			if verify {
				fmt.eprintf(
					"error: %s at %s has HEAD %s, expected %s\n",
					src.id,
					src.dest,
					have_text,
					want,
				)
				return false
			}
			fmt.printf("[update] %s at %s (%s -> %s)\n", src.id, src.dest, have_text, want)
		} else if verify {
			fmt.eprintf("error: %s missing at %s (expected HEAD %s)\n", src.id, src.dest, want)
			return false
		}
		return fetch_git(src, dest)

	case "zip":
		want := strings.to_lower(src.sha256, context.temp_allocator)
		if present {
			marker, marker_err := os.join_path({dest, SHA256_MARKER}, context.temp_allocator)
			if marker_err != nil {
				fmt.eprintln("error: cannot build hash marker path for", src.id, ":", marker_err)
				return false
			}
			have, have_ok := read_sha_marker(marker)
			if have_ok && have == want {
				fmt.printf("[ok] %s present at %s (sha256 verified)\n", src.id, src.dest)
				return true
			}
			have_text := text_or(have, have_ok, "<missing marker>")
			if verify {
				fmt.eprintf(
					"error: %s at %s has sha256 %s, expected %s\n",
					src.id,
					src.dest,
					have_text,
					want,
				)
				return false
			}
			fmt.printf("[update] %s at %s (%s -> %s)\n", src.id, src.dest, have_text, want)
		} else if verify {
			fmt.eprintf("error: %s missing at %s (expected sha256 %s)\n", src.id, src.dest, want)
			return false
		}
		return fetch_zip(src, dest)
	}

	fmt.eprintf("error: source %s has unsupported kind '%s'\n", src.id, src.kind)
	return false
}

check_local :: proc(cwd: string, loc: Local_Source, verify: bool) -> bool {
	path, join_err := os.join_path({cwd, loc.path}, context.temp_allocator)
	if join_err != nil {
		fmt.eprintln("error: cannot build path for local source", loc.id, "(", loc.path, "):", join_err)
		return false
	}
	if os.exists(path) && dir_non_empty(path) {
		fmt.printf("[ok] %s local source present at %s\n", loc.id, loc.path)
		return true
	}
	if verify {
		fmt.eprintf("error: local source %s missing at %s\n", loc.id, loc.path)
		return false
	}
	fmt.printf("[miss] %s local source absent at %s\n", loc.id, loc.path)
	return true
}

main :: proc() {
	opts: Options
	args := os.args
	i := 1
	for i < len(args) {
		arg := args[i]
		switch {
		case arg == "--help" || arg == "-h":
			print_usage()
			os.exit(0)
		case arg == "--verify":
			opts.verify = true
		case arg == "--only":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --only requires a source id operand")
				os.exit(2)
			}
			i += 1
			append(&opts.only_ids, args[i])
		case len(arg) > 0 && strings.has_prefix(arg, "-"):
			fmt.eprintln("error: unknown flag", arg)
			print_usage()
			os.exit(2)
		case:
			fmt.eprintln("error: unexpected argument", arg)
			print_usage()
			os.exit(2)
		}
		i += 1
	}
	defer delete(opts.only_ids)

	mode := "fetch"
	if opts.verify {
		mode = "verification"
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
	raw, r_err := os.read_entire_file_from_path(manifest_path, context.allocator)
	if r_err != nil {
		fmt.eprintln("error: failed to read manifest:", manifest_path, r_err)
		os.exit(1)
	}
	defer delete(raw)

	manifest: Manifest
	if u_err := json.unmarshal(raw, &manifest); u_err != nil {
		fmt.eprintln("error: failed to parse manifest:", u_err)
		os.exit(1)
	}
	if !validate_manifest(manifest) {
		os.exit(1)
	}

	failed := false
	checked := 0

	for &src in manifest.external_sources {
		if !matches_only(opts.only_ids[:], src.id) {
			continue
		}
		checked += 1
		if !check_external(cwd, src, opts.verify) {
			failed = true
		}
		free_all(context.temp_allocator)
	}

	for &loc in manifest.local_sources {
		if !matches_only(opts.only_ids[:], loc.id) {
			continue
		}
		checked += 1
		if !check_local(cwd, loc, opts.verify) {
			failed = true
		}
		free_all(context.temp_allocator)
	}

	if len(opts.only_ids) > 0 && checked == 0 {
		fmt.eprintln("error: --only filter matched no manifest sources")
		os.exit(1)
	}
	if failed {
		fmt.eprintf("error: corpus %s failed for at least one source\n", mode)
		os.exit(1)
	}

	fmt.printf("Corpus %s complete (%d sources checked).\n", mode, checked)
}
