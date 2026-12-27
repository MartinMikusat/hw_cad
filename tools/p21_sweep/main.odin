package p21_sweep

import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:time"
import p21 "hwcad:step_p21"

// Role: Full-corpus STEP Part-21 entity-graph parser stress sweep (pure Odin).
// Wiring: Reads references/corpus/index.json and parses every STEP file with src/step_p21.

Index_Entry :: struct {
	source: string `json:"source"`,
	path:   string `json:"path"`,
	bytes:  i64    `json:"bytes"`,
}

Corpus_Index :: struct {
	entries: []Index_Entry `json:"entries"`,
}

main :: proc() {
	cwd, err := os.get_working_directory(context.allocator)
	if err != nil {
		fmt.eprintln("error: getwd:", err)
		os.exit(1)
	}
	defer delete(cwd)

	idx_path, _ := os.join_path({cwd, "references", "corpus", "index.json"}, context.temp_allocator)
	raw_idx, r_err := os.read_entire_file_from_path(idx_path, context.allocator)
	if r_err != nil {
		fmt.eprintln("error: run ./scripts/corpus-check.sh first:", idx_path, r_err)
		os.exit(1)
	}
	defer delete(raw_idx)

	idx: Corpus_Index
	if u_err := json.unmarshal(raw_idx, &idx); u_err != nil {
		fmt.eprintln("error: failed to parse index.json:", u_err)
		os.exit(1)
	}

	ok_count := 0
	fail_count := 0
	total_bytes: i64 = 0
	total_entities: i64 = 0
	total_complex: i64 = 0
	max_ms: f64 = 0
	slowest := ""

	t_all := time.now()
	for entry in idx.entries {
		data, f_err := os.read_entire_file_from_path(entry.path, context.allocator)
		if f_err != nil {
			fail_count += 1
			fmt.eprintf("READ FAIL: %s (%v)\n", entry.path, f_err)
			continue
		}
		t0 := time.now()
		f: p21.File
		perr := p21.parse(data, &f, context.allocator, false)
		ms := time.duration_milliseconds(time.since(t0))
		if perr.message != "" {
			fail_count += 1
			if fail_count <= 20 {
				fmt.eprintf("PARSE FAIL [%s] line %d: %s :: %s\n", entry.source, perr.line, perr.message, entry.path)
			}
			delete(data)
			free_all(context.temp_allocator)
			continue
		}
		ok_count += 1
		total_bytes += i64(len(data))
		total_entities += i64(len(f.entities))
		for ent in f.entities {
			if ent.is_complex { total_complex += 1 }
		}
		if ms > max_ms {
			max_ms = ms
			slowest = entry.path
		}
		p21.file_destroy(&f)
		delete(data)
		free_all(context.temp_allocator)
	}

	elapsed_s := time.duration_seconds(time.since(t_all))
	mb := f64(total_bytes) / 1e6
	fmt.printf("STEP P21 sweep complete: %d/%d parsed OK, %d failed\n", ok_count, ok_count + fail_count, fail_count)
	fmt.printf("Volume: %.1f MB | Entities: %d | Complex: %d\n", mb, total_entities, total_complex)
	fmt.printf("Time: %.2f s (%.1f MB/s) | Slowest: %.1f ms (%s)\n", elapsed_s, mb / max(elapsed_s, 1e-6), max_ms, slowest)

	if fail_count > 0 {
		os.exit(1)
	}
}
