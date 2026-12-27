package curve_sweep

import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:strconv"
import "core:time"
import nurbs "hwcad:nurbs"
import p21 "hwcad:step_p21"
import step_brep "hwcad:step_brep"

// Role: Full-corpus STEP B-spline curve, face-topology, and assembly extraction sweep (pure Odin).
// Wiring: Reads references/corpus/index.json, extracts every standalone/complex
//         B_SPLINE_CURVE_WITH_KNOTS and evaluates it with src/nurbs, resolves every ADVANCED_FACE
//         via src/step_brep, and counts NEXT_ASSEMBLY_USAGE_OCCURRENCE instances.

Index_Entry :: struct {
	source: string `json:"source"`,
	path:   string `json:"path"`,
	bytes:  i64    `json:"bytes"`,
}

Corpus_Index :: struct {
	entries: []Index_Entry `json:"entries"`,
}

// Normalized parameter samples mapped onto the valid knot domain of each curve.
@(rodata)
SAMPLE_TS := [?]f64{0.1, 0.5, 0.9}

// Cap on printed failure messages so one pathological file cannot flood the log.
MAX_FAIL_MSGS :: 10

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
		if f.complex_parts[ent.parts.offset + i].type_name == "B_SPLINE_CURVE_WITH_KNOTS" {
			return true
		}
	}
	return false
}

log_sample_failure :: proc(count: ^int, label: string, file_path: string, ent_id: u32, msg: string) {
	if count^ >= MAX_FAIL_MSGS {
		return
	}
	count^ += 1
	_, base := os.split_path(file_path)
	fmt.eprintf("%s FAIL [%s] #%d: %s\n", label, base, ent_id, msg)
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
	files_with_curves := 0
	files_with_assembly := 0
	total_curves_found := 0
	total_curves_ok := 0
	total_curve_extract_fail := 0
	total_evals_ok := 0
	total_eval_fail := 0
	total_non_finite := 0
	total_faces := 0
	total_faces_ok := 0
	total_face_fail := 0
	total_faces_with_bounds := 0
	total_bounds := 0
	total_edges := 0
	total_assembly_occurrences := 0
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
			fmt.eprintf(
				"PARSE FAIL [%s] line %d: %s :: %s\n",
				entry.source,
				perr.line,
				perr.message,
				entry.path,
			)
			delete(data)
			free_all(context.temp_allocator)
			continue
		}

		sum := step_brep.summarize(&f)
		scale_mm := sum.length_scale_mm
		file_curves_found := 0

		for &ent in f.entities {
			is_curve_target := false
			if ent.is_complex {
				is_curve_target = has_bspline_knots_part(&f, &ent)
			} else {
				is_curve_target = ent.type_name == "B_SPLINE_CURVE_WITH_KNOTS"
			}

			if is_curve_target {
				file_curves_found += 1
				total_curves_found += 1

				crv, ex_err, ex_ok := step_brep.extract_bspline_curve(
					&f,
					&ent,
					scale_mm,
					context.allocator,
				)
				if !ex_ok {
					total_curve_extract_fail += 1
					log_sample_failure(
						&fail_logged,
						"CURVE",
						entry.path,
						ent.id,
						fmt.tprintf("extract: %s", ex_err),
					)
					continue
				}
				total_curves_ok += 1

				if len(crv.knots) < 2 * crv.degree + 2 {
					total_eval_fail += 1
					log_sample_failure(
						&fail_logged,
						"CURVE",
						entry.path,
						ent.id,
						fmt.tprintf(
							"degenerate knot vector (knots=%d deg=%d)",
							len(crv.knots),
							crv.degree,
						),
					)
					nurbs.curve_destroy(&crv)
					continue
				}

				umin := crv.knots[crv.degree]
				umax := crv.knots[len(crv.knots) - 1 - crv.degree]
				if !(umax > umin) {
					total_eval_fail += 1
					log_sample_failure(
						&fail_logged,
						"CURVE",
						entry.path,
						ent.id,
						fmt.tprintf("empty parameter domain [%f,%f]", umin, umax),
					)
					nurbs.curve_destroy(&crv)
					continue
				}

				for ts in SAMPLE_TS {
					u := umin + (umax - umin) * ts
					pt, ev_err := nurbs.curve_eval(&crv, u)
					if ev_err != .None {
						total_eval_fail += 1
						log_sample_failure(
							&fail_logged,
							"CURVE",
							entry.path,
							ent.id,
							fmt.tprintf("eval u=%.4f: %v", u, ev_err),
						)
						continue
					}
					total_evals_ok += 1
					if !is_finite(pt[0]) || !is_finite(pt[1]) || !is_finite(pt[2]) {
						total_non_finite += 1
						log_sample_failure(
							&fail_logged,
							"CURVE",
							entry.path,
							ent.id,
							fmt.tprintf(
								"non-finite point u=%.4f -> (%f, %f, %f)",
								u,
								pt[0],
								pt[1],
								pt[2],
							),
						)
					}
				}

				nurbs.curve_destroy(&crv)
				free_all(context.temp_allocator)
				continue
			}

			if ent.type_name == "ADVANCED_FACE" {
				total_faces += 1

				fi, face_ok := step_brep.extract_face_topology(&f, &ent, context.allocator)
				if !face_ok {
					total_face_fail += 1
					log_sample_failure(
						&fail_logged,
						"FACE",
						entry.path,
						ent.id,
						"extract_face_topology returned false",
					)
					continue
				}
				total_faces_ok += 1

				bound_count := len(fi.bounds)
				if bound_count > 0 {
					total_faces_with_bounds += 1
				}
				total_bounds += bound_count
				for bound in fi.bounds {
					total_edges += bound.edge_count
				}
				step_brep.face_info_destroy(&fi)
				free_all(context.temp_allocator)
			}
		}

		if file_curves_found > 0 {
			files_with_curves += 1
		}

		instances := step_brep.extract_assembly_transforms(&f, scale_mm, context.allocator)
		total_assembly_occurrences += len(instances)
		if len(instances) > 0 {
			files_with_assembly += 1
		}
		delete(instances)

		p21.file_destroy(&f)
		delete(data)
		free_all(context.temp_allocator)
	}
	elapsed_ms := time.duration_milliseconds(time.since(t_all))

	fmt.printf(
		"STEP curve sweep: %d scanned, %d with B_SPLINE_CURVE_WITH_KNOTS, %d with assembly occurrences\n",
		files_scanned,
		files_with_curves,
		files_with_assembly,
	)
	if limit > 0 {
		fmt.printf("Limit: first %d corpus entries\n", limit)
	}
	fmt.printf(
		"Curves:   %d found | %d extracted OK | %d extract failures\n",
		total_curves_found,
		total_curves_ok,
		total_curve_extract_fail,
	)
	fmt.printf(
		"Samples:  %d evaluated OK | %d eval failures | %d non-finite positions\n",
		total_evals_ok,
		total_eval_fail,
		total_non_finite,
	)
	fmt.printf(
		"Faces:    %d found | %d ok | %d failures | %d with bounds | %d bounds | %d edges\n",
		total_faces,
		total_faces_ok,
		total_face_fail,
		total_faces_with_bounds,
		total_bounds,
		total_edges,
	)
	fmt.printf("Assembly: %d occurrences across %d files\n", total_assembly_occurrences, files_with_assembly)
	fmt.printf(
		"I/O:      %d read failures | %d parse failures | failure messages %d/%d\n",
		read_fail,
		parse_fail,
		fail_logged,
		MAX_FAIL_MSGS,
	)
	fmt.printf("Time: %.1f ms\n", elapsed_ms)
}
