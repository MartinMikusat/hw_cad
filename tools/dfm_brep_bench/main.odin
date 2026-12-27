package dfm_brep_bench

import "core:fmt"
import "core:os"
import "core:slice"
import "core:strconv"
import "core:strings"
import "core:time"

import "hwcad:brep"
import p21 "hwcad:step_p21"

// Role: Pure-Odin exact B-rep DFM corpus benchmark CLI (zero tessellation error).
// Wiring: Walks --root directories for .step/.stp files (smallest first up to --limit),
//         parses via step_p21, analyzes exact analytic surfaces via brep.analyze_step_brep_dfm,
//         and summarizes timings, surface census, holes, failures, and top finding codes.
//         --show-errors prints one ERROR line per failing file with its first error code.

Step_Entry :: struct {
	path: string,
	size: i64,
}

Rule_Count :: struct {
	code:  string,
	count: int,
}

has_step_ext :: proc(name: string) -> bool {
	lower := strings.to_lower(name, context.temp_allocator)
	return strings.has_suffix(lower, ".step") || strings.has_suffix(lower, ".stp")
}

collect_steps :: proc(roots: []string, max_bytes: i64, limit: int, allocator := context.allocator) -> []Step_Entry {
	entries := make([dynamic]Step_Entry, 0, 128, allocator)
	seen := make(map[string]bool, 128, context.temp_allocator)
	for root in roots {
		if !os.exists(root) {
			continue
		}
		w := os.walker_create_path(root)
		defer os.walker_destroy(&w)
		for fi in os.walker_walk(&w) {
			if fi.type != .Regular || !has_step_ext(fi.name) {
				continue
			}
			if max_bytes > 0 && fi.size > max_bytes {
				continue
			}
			if seen[fi.fullpath] {
				continue
			}
			seen[strings.clone(fi.fullpath, context.temp_allocator)] = true
			append(&entries, Step_Entry{
				path = strings.clone(fi.fullpath, allocator),
				size = fi.size,
			})
		}
	}
	slice.sort_by(entries[:], proc(a, b: Step_Entry) -> bool {
		if a.size != b.size {
			return a.size < b.size
		}
		return a.path < b.path
	})
	if limit > 0 && len(entries) > limit {
		for i := limit; i < len(entries); i += 1 {
			delete(entries[i].path, allocator)
		}
		resize(&entries, limit)
	}
	return entries[:]
}

pct_sorted :: proc(xs: []f64, p: f64) -> f64 {
	if len(xs) == 0 {
		return 0
	}
	idx := int(p * f64(len(xs) - 1) + 0.5)
	if idx < 0 { idx = 0 }
	if idx >= len(xs) { idx = len(xs) - 1 }
	return xs[idx]
}

main :: proc() {
	roots := make([dynamic]string, 0, 4, context.temp_allocator)
	limit := 0
	max_mb := 16.0
	top_limit := 10
	show_errors := false

	args := os.args[1:]
	for i := 0; i < len(args); i += 1 {
		switch args[i] {
		case "--show-errors":
			show_errors = true
		case "--root":
			if i + 1 < len(args) {
				append(&roots, args[i + 1])
				i += 1
			}
		case "--limit":
			if i + 1 < len(args) {
				if v, ok := strconv.parse_int(args[i + 1]); ok && v >= 0 {
					limit = v
				}
				i += 1
			}
		case "--max-mb":
			if i + 1 < len(args) {
				if v, ok := strconv.parse_f64(args[i + 1]); ok && v > 0 {
					max_mb = v
				}
				i += 1
			}
		case "--top":
			if i + 1 < len(args) {
				if v, ok := strconv.parse_int(args[i + 1]); ok && v >= 0 {
					top_limit = v
				}
				i += 1
			}
		}
	}

	if len(roots) == 0 {
		append(&roots, "references/corpus")
	}

	max_bytes := i64(max_mb * 1024.0 * 1024.0)
	entries := collect_steps(roots[:], max_bytes, limit, context.allocator)
	defer {
		for e in entries {
			delete(e.path, context.allocator)
		}
		delete(entries)
	}
	if len(entries) == 0 {
		fmt.eprintln("error: no STEP files found under provided roots")
		os.exit(1)
	}

	parse_times := make([dynamic]f64, 0, len(entries), context.allocator)
	analyze_times := make([dynamic]f64, 0, len(entries), context.allocator)
	rule_counts := make(map[string]int, 32, context.allocator)
	defer {
		delete(parse_times)
		delete(analyze_times)
		for k in rule_counts {
			delete(k, context.allocator)
		}
		delete(rule_counts)
	}

	total_t0 := time.now()
	scanned := 0
	skipped := 0
	faces_total := 0
	faces_plane := 0
	faces_cyl := 0
	faces_cone := 0
	faces_sphere := 0
	faces_torus := 0
	faces_bspline := 0
	faces_swept: i64 = 0
	holes_total := 0
	files_with_findings := 0
	files_failed := 0

	for e in entries {
		t_parse := time.now()
		raw, rerr := os.read_entire_file_from_path(e.path, context.allocator)
		if rerr != nil {
			fmt.eprintln("SKIP read:", e.path, rerr)
			skipped += 1
			free_all(context.temp_allocator)
			continue
		}
		f: p21.File
		perr := p21.parse(raw, &f, context.allocator)
		parse_ms := f64(time.diff(t_parse, time.now())) / 1e6
		if perr.message != "" {
			fmt.eprintln("SKIP p21:", e.path, perr.message)
			p21.file_destroy(&f)
			delete(raw)
			skipped += 1
			free_all(context.temp_allocator)
			continue
		}

		scanned += 1
		t_analyze := time.now()
		rep := brep.analyze_step_brep_dfm(&f, {0, 0, 1}, context.allocator)
		analyze_ms := f64(time.diff(t_analyze, time.now())) / 1e6
		append(&parse_times, parse_ms)
		append(&analyze_times, analyze_ms)

		if !rep.ok {
			files_failed += 1
			if show_errors {
				code := "-"
				msg := ""
				for fn in rep.findings {
					if fn.is_error {
						code = fn.code
						msg = fn.message
						break
					}
				}
				fmt.printf("ERROR %s: min_hole_mm=%.4f holes=%d faces=%d code=%s msg=%s\n",
					e.path, rep.min_hole_diam_mm, rep.hole_count, rep.faces_total, code, msg)
			}
		}
		if len(rep.findings) > 0 {
			files_with_findings += 1
		}
		faces_total += rep.faces_total
		faces_plane += rep.faces_plane
		faces_cyl += rep.faces_cyl
		faces_cone += rep.faces_cone
		faces_sphere += rep.faces_sphere
		faces_torus += rep.faces_torus
		faces_bspline += rep.faces_bspline
		faces_swept += i64(rep.faces_swept)
		holes_total += rep.hole_count
		for fn in rep.findings {
			if fn.code in rule_counts {
				rule_counts[fn.code] += 1
			} else {
				rule_counts[strings.clone(fn.code, context.allocator)] = 1
			}
		}

		brep.brep_dfm_report_destroy(&rep)
		p21.file_destroy(&f)
		delete(raw)
		free_all(context.temp_allocator)
	}

	total_ms := f64(time.diff(total_t0, time.now())) / 1e6
	slice.sort(parse_times[:])
	slice.sort(analyze_times[:])
	parse_med := pct_sorted(parse_times[:], 0.50)
	parse_p95 := pct_sorted(parse_times[:], 0.95)
	parse_max := parse_times[len(parse_times) - 1] if len(parse_times) > 0 else 0
	analyze_med := pct_sorted(analyze_times[:], 0.50)
	analyze_p95 := pct_sorted(analyze_times[:], 0.95)
	analyze_max := analyze_times[len(analyze_times) - 1] if len(analyze_times) > 0 else 0

	rcs := make([dynamic]Rule_Count, 0, len(rule_counts), context.temp_allocator)
	for k, v in rule_counts {
		append(&rcs, Rule_Count{code = k, count = v})
	}
	slice.sort_by(rcs[:], proc(a, b: Rule_Count) -> bool {
		if a.count != b.count {
			return a.count > b.count
		}
		return a.code < b.code
	})
	sb := strings.builder_make(context.temp_allocator)
	top_n := min(len(rcs), top_limit)
	for ri in 0 ..< top_n {
		if ri > 0 {
			strings.write_string(&sb, ", ")
		}
		fmt.sbprintf(&sb, "%s (%d)", rcs[ri].code, rcs[ri].count)
	}
	if top_n == 0 {
		strings.write_string(&sb, "-")
	}

	fmt.printf("DFM B-rep STEP benchmark: scanned=%d skipped=%d total_ms=%.1f | parse_ms median=%.2f p95=%.2f max=%.2f | analyze_ms median=%.2f p95=%.2f max=%.2f | faces total=%d plane=%d cyl=%d cone=%d sphere=%d torus=%d bspline=%d swept=%d | holes_total=%d files_with_findings=%d files_failed=%d | top_codes: %s\n",
		scanned, skipped, total_ms,
		parse_med, parse_p95, parse_max,
		analyze_med, analyze_p95, analyze_max,
		faces_total, faces_plane, faces_cyl, faces_cone, faces_sphere, faces_torus, faces_bspline, faces_swept,
		holes_total, files_with_findings, files_failed, strings.to_string(sb))
}
