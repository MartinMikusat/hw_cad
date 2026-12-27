package dfm_bench_v2

import "core:fmt"
import "core:os"
import "core:slice"
import "core:strconv"
import "core:strings"
import "core:time"

import "hwcad:brep"
import "hwcad:dfm"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Pure-Odin 40-part real STEP DFM v2 benchmark CLI (mirrors text-to-cad's dfm_bench.py).
// Wiring: Walks --root directories for .step/.stp files (smallest first up to --limit),
//         parses via step_p21, tessellates natively via brep, builds flat BVH, shares
//         thickness + V1 metrics across all 4 DFM v2 processes, and summarizes median/p95/max
//         timings and most frequent failing rule codes.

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

parse_tech :: proc(name: string) -> (dfm.V2_Print_Tech, bool) {
	lower := strings.to_lower(name, context.temp_allocator)
	switch lower {
	case "fdm": return .FDM, true
	case "sla", "dlp", "resin": return .SLA, true
	case "sls": return .SLS, true
	case "mjf": return .MJF, true
	case "pbf", "dmls", "slm": return .PBF, true
	}
	return .FDM, false
}

proc_label :: proc(p: dfm.Process) -> string {
	switch p {
	case .CNC:      return "cnc"
	case .Sheet:    return "sheet"
	case .Molding:  return "molding"
	case .Printing: return "printing"
	}
	return "?"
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
			seen[fi.fullpath] = true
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
	limit := 40
	max_mb := 20.0
	res := 12
	resin := "abs"
	tech_str := "fdm"

	args := os.args[1:]
	for i := 0; i < len(args); i += 1 {
		switch args[i] {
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
		case "--res":
			if i + 1 < len(args) {
				if v, ok := strconv.parse_int(args[i + 1]); ok && v >= 4 {
					res = v
				}
				i += 1
			}
		case "--resin":
			if i + 1 < len(args) {
				resin = args[i + 1]
				i += 1
			}
		case "--tech":
			if i + 1 < len(args) {
				tech_str = args[i + 1]
				i += 1
			}
		}
	}

	tech, tech_ok := parse_tech(tech_str)
	if !tech_ok {
		fmt.eprintln("error: unknown --tech:", tech_str)
		os.exit(2)
	}

	if len(roots) == 0 {
		append(&roots, "references/corpus")
		append(&roots, "../text-to-CAD/projects")
	}

	max_bytes := i64(max_mb * 1e6)
	entries := collect_steps(roots[:], max_bytes, limit, context.allocator)
	defer {
		for e in entries {
			delete(e.path)
		}
		delete(entries)
	}
	if len(entries) == 0 {
		fmt.eprintln("error: no STEP files found under provided roots")
		os.exit(1)
	}

	cfg := dfm.DEFAULT_V2_CONFIG
	cfg.resin = resin
	cfg.tech = tech

	procs := [4]dfm.Process{.CNC, .Sheet, .Molding, .Printing}
	times_ms: [4][dynamic]f64
	ok_counts: [4]int
	rule_counts: [4]map[string]int
	for pi in 0 ..< 4 {
		times_ms[pi] = make([dynamic]f64, 0, len(entries), context.allocator)
		rule_counts[pi] = make(map[string]int, 32, context.allocator)
	}
	defer {
		for pi in 0 ..< 4 {
			delete(times_ms[pi])
			for k in rule_counts[pi] {
				delete(k)
			}
			delete(rule_counts[pi])
		}
	}

	total_t0 := time.now()
	scanned := 0
	skipped := 0

	for e in entries {
		raw, rerr := os.read_entire_file_from_path(e.path, context.allocator)
		if rerr != nil {
			fmt.eprintln("SKIP read:", e.path, rerr)
			skipped += 1
			continue
		}
		f: p21.File
		perr := p21.parse(raw, &f, context.allocator)
		if perr.message != "" {
			fmt.eprintln("SKIP p21:", e.path, perr.message)
			p21.file_destroy(&f)
			delete(raw)
			skipped += 1
			continue
		}
		m, _, _, used_asm, ok_m := brep.tessellate_step_assembly(&f, res, context.allocator)
		if !used_asm {
			mesh.mesh_destroy(&m)
			m, _, ok_m = brep.tessellate_step_file(&f, res, context.allocator)
		}
		p21.file_destroy(&f)
		delete(raw)
		if !ok_m || m.tri_count == 0 {
			fmt.eprintln("SKIP tess:", e.path, "asm=", used_asm, "ok=", ok_m, "tris=", m.tri_count)
			mesh.mesh_destroy(&m)
			skipped += 1
			continue
		}
		scanned += 1
		b := mesh.bvh_build(&m, context.allocator)
		thick := dfm.sample_wall_thickness_stats(&m, &b, dfm.DEFAULT_CONFIG.max_thickness_rays, context.allocator)
		v1_rep, v1_metrics := dfm.check_v1_metrics(&m, &b, .Printing, dfm.DEFAULT_CONFIG, dfm.DEFAULT_V1_CONFIG, context.allocator)

		for p, pi in procs {
			t0 := time.now()
			rep := dfm.check_v2(&m, &b, p, thick, v1_metrics, cfg, context.allocator)
			ms := f64(time.diff(t0, time.now())) / 1e6
			append(&times_ms[pi], ms)
			if rep.ok {
				ok_counts[pi] += 1
			}
			for fn in rep.findings {
				if fn.severity == .Error || fn.severity == .Warning {
					if fn.code in rule_counts[pi] {
						rule_counts[pi][fn.code] += 1
					} else {
						rule_counts[pi][strings.clone(fn.code, context.allocator)] = 1
					}
				}
			}
			dfm.v2_report_destroy(&rep)
		}

		dfm.destroy_v1_report(&v1_rep)
		delete(thick.samples)
		mesh.bvh_destroy(&b)
		mesh.mesh_destroy(&m)
		free_all(context.temp_allocator)
	}

	total_ms := f64(time.diff(total_t0, time.now())) / 1e6
	fmt.printf("DFM v2 STEP benchmark: %d scanned | %d skipped | resin=%s tech=%s | %.1f ms total\n\n",
		scanned, skipped, resin, tech_str, total_ms)
	fmt.println("| process | parts | ok | median ms | p95 ms | max ms | top rules |")
	fmt.println("| --- | ---: | ---: | ---: | ---: | ---: | --- |")
	for p, pi in procs {
		ts := times_ms[pi][:]
		slice.sort(ts)
		med := pct_sorted(ts, 0.50)
		p95 := pct_sorted(ts, 0.95)
		mx := ts[len(ts) - 1] if len(ts) > 0 else 0
		rcs := make([dynamic]Rule_Count, 0, len(rule_counts[pi]), context.temp_allocator)
		for k, v in rule_counts[pi] {
			append(&rcs, Rule_Count{code = k, count = v})
		}
		slice.sort_by(rcs[:], proc(a, b: Rule_Count) -> bool {
			if a.count != b.count {
				return a.count > b.count
			}
			return a.code < b.code
		})
		sb := strings.builder_make(context.temp_allocator)
		top_n := min(len(rcs), 4)
		for ri in 0 ..< top_n {
			if ri > 0 {
				strings.write_string(&sb, ", ")
			}
			fmt.sbprintf(&sb, "%s (%d)", rcs[ri].code, rcs[ri].count)
		}
		if top_n == 0 {
			strings.write_byte(&sb, '-')
		}
		fmt.printf("| %s | %d | %d | %.2f | %.2f | %.2f | %s |\n",
			proc_label(p), len(ts), ok_counts[pi], med, p95, mx, strings.to_string(sb))
	}
}
