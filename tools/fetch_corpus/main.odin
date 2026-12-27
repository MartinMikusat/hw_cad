package fetch_corpus

import "core:crypto/hash"
import "core:encoding/hex"
import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:strings"

// Role: Idempotent external CAD test-corpus fetcher written in pure Odin.
// Wiring: Parses tests/corpus/manifest.json and clones/downloads pinned assets into gitignored references/.

Manifest :: struct {
	external_sources: []External_Source `json:"external_sources"`,
}

External_Source :: struct {
	id:     string `json:"id"`,
	kind:   string `json:"kind"`,
	url:    string `json:"url"`,
	commit: string `json:"commit"`,
	sha256: string `json:"sha256"`,
	dest:   string `json:"dest"`,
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
	if !state.success {
		if len(stderr) > 0 {
			fmt.eprint(string(stderr))
		}
		return false
	}
	return true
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

url_basename :: proc(url: string) -> string {
	idx := strings.last_index_byte(url, '/')
	if idx < 0 || idx + 1 >= len(url) {
		return "archive.zip"
	}
	return url[idx + 1:]
}

sha256_file_hex :: proc(path: string) -> (string, bool) {
	digest, err := hash.hash_file_by_name(.SHA256, path, false, context.temp_allocator)
	if err != nil {
		fmt.eprintln("error: sha256 failed for", path, ":", err)
		return "", false
	}
	encoded := hex.encode(digest, context.temp_allocator)
	return string(encoded), true
}

main :: proc() {
	cwd, cwd_err := os.get_working_directory(context.allocator)
	if cwd_err != nil {
		fmt.eprintln("error: failed to get working directory:", cwd_err)
		os.exit(1)
	}
	defer delete(cwd)

	manifest_path, _ := os.join_path({cwd, "tests", "corpus", "manifest.json"}, context.temp_allocator)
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

	for src in manifest.external_sources {
		dest, _ := os.join_path({cwd, src.dest}, context.temp_allocator)
		if os.exists(dest) && dir_non_empty(dest) {
			fmt.printf("[skip] %s already present at %s\n", src.id, src.dest)
			continue
		}
		parent, _ := os.split_path(dest)
		if len(parent) > 0 {
			_ = os.make_directory_all(parent)
		}

		switch src.kind {
		case "git":
			short := src.commit[:min(len(src.commit), 10)] if len(src.commit) > 0 else "HEAD"
			fmt.printf("[clone] %s -> %s (%s)\n", src.id, src.dest, short)
			if !run_cmd({"git", "clone", "--depth", "1", src.url, dest}) {
				os.exit(1)
			}
			if len(src.commit) > 0 {
				state, out, _, err := os.process_exec({command = {"git", "-C", dest, "rev-parse", "HEAD"}}, context.temp_allocator)
				cur := strings.trim_space(string(out)) if (err == nil && state.success) else ""
				if !strings.has_prefix(cur, src.commit) {
					if !run_cmd({"git", "-C", dest, "fetch", "--depth", "1", "origin", src.commit}) ||
					   !run_cmd({"git", "-C", dest, "checkout", "--detach", src.commit}) {
						os.exit(1)
					}
				}
			}
		case "zip":
			if err := os.make_directory_all(dest); err != nil {
				fmt.eprintln("error: mkdir failed:", dest, err)
				os.exit(1)
			}
			archive, _ := os.join_path({dest, url_basename(src.url)}, context.temp_allocator)
			fmt.printf("[download] %s -> %s\n", src.id, archive)
			if !run_cmd({"curl", "-sfL", "--max-time", "120", "-o", archive, src.url}) {
				os.exit(1)
			}
			got, ok := sha256_file_hex(archive)
			if !ok {
				os.exit(1)
			}
			expected := strings.to_lower(src.sha256, context.temp_allocator)
			if got != expected {
				fmt.eprintf("error: SHA-256 mismatch for %s: expected %s, got %s\n", src.id, expected, got)
				os.exit(1)
			}
			if !run_cmd({"unzip", "-qo", archive, "-d", dest}) {
				os.exit(1)
			}
			fmt.printf("[ok] %s unpacked (sha256 verified)\n", src.id)
		case:
			fmt.eprintln("error: unsupported source kind:", src.kind)
			os.exit(1)
		}
	}

	fmt.println("Corpus fetch complete.")
}
