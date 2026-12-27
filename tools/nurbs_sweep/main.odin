package nurbs_sweep

import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:strconv"
import "core:time"
import nurbs "hwcad:nurbs"
import p21 "hwcad:step_p21"
import step_brep "hwcad:step_brep"

// Role: Full-corpus STEP NURBS surface extraction + evaluation sweep (pure Odin).
// Wiring: Reads references/corpus/index.json, extracts every B_SPLINE_SURFACE_WITH_KNOTS via
//         src/step_brep, then evaluates a 3x3 parameter grid with src/nurbs to surface real-world
//         STEP/NURBS edge cases (ragged control nets, degenerate knots, bad rational weights, ...).

Index_Entry :: struct {
	source: string `json:"source"`,
	path:   string `json:"path"`,
	bytes:  i64    `json:"bytes"`,
}

Corpus_Index :: struct {
	entries: []Index_Entry `json:"entries"`,
}

// Normalized parameter samples mapped onto the valid knot domain of each direction.
SAMPLE_TS :: [?]f64{0.1, 0.5, 0.9}

// Cap on printed failure messages so one pathological file cannot flood the log.
MAX_FAIL_MSGS :: 15

// Finite check without extra imports: NaN fails self-comparison, ±Inf collapses to NaN under *0.
is_finite :: proc(x: f64) -> bool {
	if x != x {
		return false
	}
	if x * 0.0 != 0.0 {
		return false
	}
	return true
}

has_bspline_knots_part :: proc(f: ^p21.File, ent: ^p21.Entity) -> bool {
	for i := u32(0); i < ent.parts.count; i += 1 {
		if f.complex_parts[ent.parts.offset + i].type_name == "B_SPLINE_SURFACE_WITH_KNOTS" {
			return true
		}
	}
	return false
}

log_sample_failure :: proc(count: ^int, file_path: string, ent_id: u32, msg: string) {
	if count^ >= MAX_FAIL_MSGS {
		return
	}
	count^ += 1
	_, base := os.split_path(file_path)
	fmt.eprintf("SURF FAIL [%s] #%d: %s\n", base, ent_id, msg)
}

main :: proc() {
	limit := 0
	argi := 1
	for argi < len(os.args) {
		switch os.args[argi] {
		case "--limit":
			if argi + 1 >= len(os.args) {
				fmt.eprintln("error: --limit requires a value")
				os.exit(1)
			}
			n, ok_n := strconv.parse_int(os.args[argi + 1])
			if !ok_n || n < 0 {
				fmt.eprintln("error: invalid --limit value:", os.args[argi + 1])
				os.exit(1)
			}
			limit = n
			argi += 1
		case:
			fmt.eprintln("warning: ignoring unknown argument:", os.args[argi])
		}
		argi += 1
	}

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

	files_scanned := 0
	total_files_with_bspline := 0
	total_surfs_found := 0
	total_extracted_ok := 0
	total_extract_fail := 0
	total_eval_ok := 0
	total_eval_fail := 0
	total_nan := 0
	read_fail := 0
	parse_fail := 0
	fail_logged := 0

	t_all := time.now()
	for entry, i in idx.entries {
		if limit > 0 && i >= limit {
			break
		}
		files_scanned += 1

		data, f_err := os.read_entire_file_from_path(entry.path, context.allocator)
		if f_err != nil {
			read_fail += 1
			fmt.eprintf("READ FAIL [%s]: %v\n", entry.source, f_err)
			free_all(context.temp_allocator)
			continue
		}

		f: p21.File
		perr := p21.parse(data, &f, context.allocator, true)
		if perr.message != "" {
			parse_fail += 1
			fmt.eprintf("PARSE FAIL [%s] line %d: %s :: %s\n", entry.source, perr.line, perr.message, entry.path)
			delete(data)
			free_all(context.temp_allocator)
			continue
		}

		sum := step_brep.summarize(&f)
		if sum.bspline_surfs == 0 {
			p21.file_destroy(&f)
			delete(data)
			free_all(context.temp_allocator)
			continue
		}
		total_files_with_bspline += 1

		for ei := 0; ei < len(f.entities); ei += 1 {
			ent := &f.entities[ei]
			is_target := false
			if ent.is_complex {
				is_target = has_bspline_knots_part(&f, ent)
			} else {
				is_target = ent.type_name == "B_SPLINE_SURFACE_WITH_KNOTS"
			}
			if !is_target {
				continue
			}
			total_surfs_found += 1
			free_all(context.temp_allocator)

			surf, ex_err, ex_ok := step_brep.extract_bspline_surface(
				&f,
				ent,
				sum.length_scale_mm,
				context.allocator,
			)
			if !ex_ok {
				total_extract_fail += 1
				log_sample_failure(&fail_logged, entry.path, ent.id, fmt.tprintf("extract: %s", ex_err))
				continue
			}
			total_extracted_ok += 1

			// Guard the knot domain indexing before touching the valid parameter range.
			if len(surf.knots_u) < 2 * surf.deg_u + 2 || len(surf.knots_v) < 2 * surf.deg_v + 2 {
				total_eval_fail += 1
				log_sample_failure(
					&fail_logged,
					entry.path,
					ent.id,
					fmt.tprintf(
						"degenerate knot vectors (nu=%d nv=%d deg_u=%d deg_v=%d)",
						surf.nu,
						surf.nv,
						surf.deg_u,
						surf.deg_v,
					),
				)
				nurbs.surface_destroy(&surf)
				continue
			}

			umin := surf.knots_u[surf.deg_u]
			umax := surf.knots_u[len(surf.knots_u) - 1 - surf.deg_u]
			vmin := surf.knots_v[surf.deg_v]
			vmax := surf.knots_v[len(surf.knots_v) - 1 - surf.deg_v]
			if !(umax > umin) || !(vmax > vmin) {
				total_eval_fail += 1
				log_sample_failure(
					&fail_logged,
					entry.path,
					ent.id,
					fmt.tprintf("empty parameter domain u=[%f,%f] v=[%f,%f]", umin, umax, vmin, vmax),
				)
				nurbs.surface_destroy(&surf)
				continue
			}

			for tu in SAMPLE_TS {
				for tv in SAMPLE_TS {
					uu := umin + (umax - umin) * tu
					vv := vmin + (vmax - vmin) * tv
					samp, ev_err := nurbs.surface_eval_sample(&surf, uu, vv)
					if ev_err != .None {
						total_eval_fail += 1
						log_sample_failure(
							&fail_logged,
							entry.path,
							ent.id,
							fmt.tprintf("eval u=%.4f v=%.4f: %v", uu, vv, ev_err),
						)
						continue
					}
					total_eval_ok += 1
					if !is_finite(samp.pos[0]) || !is_finite(samp.pos[1]) || !is_finite(samp.pos[2]) {
						total_nan += 1
						log_sample_failure(
							&fail_logged,
							entry.path,
							ent.id,
							fmt.tprintf(
								"non-finite position u=%.4f v=%.4f -> (%f, %f, %f)",
								uu,
								vv,
								samp.pos[0],
								samp.pos[1],
								samp.pos[2],
							),
						)
					}
				}
			}

			nurbs.surface_destroy(&surf)
			free_all(context.temp_allocator)
		}

		p21.file_destroy(&f)
		delete(data)
		free_all(context.temp_allocator)
	}
	elapsed_ms := time.duration_milliseconds(time.since(t_all))

	eval_total := total_eval_ok + total_eval_fail
	extract_total := total_extracted_ok + total_extract_fail
	fmt.printf("STEP NURBS sweep: %d scanned, %d with B_SPLINE_SURFACE_WITH_KNOTS\n", files_scanned, total_files_with_bspline)
	if limit > 0 {
		fmt.printf("Limit: first %d corpus entries\n", limit)
	}
	fmt.printf("Surfaces: %d found | %d extracted OK | %d extract failures\n", total_surfs_found, total_extracted_ok, total_extract_fail)
	fmt.printf("Samples:  %d evaluated OK | %d eval failures | %d non-finite positions\n", total_eval_ok, total_eval_fail, total_nan)
	fmt.printf("Failures: %d surf extract (%d/%d), %d eval (%d/%d) | read %d, parse %d\n",
		total_extract_fail, total_extracted_ok, extract_total,
		total_eval_fail, total_eval_ok, eval_total,
		read_fail, parse_fail)
	fmt.printf("Time: %.1f ms\n", elapsed_ms)
}
