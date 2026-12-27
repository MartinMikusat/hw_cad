package analytic_sweep

import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:os"
import "core:strconv"
import "core:time"
import p21 "hwcad:step_p21"
import step_brep "hwcad:step_brep"

// Role: Full-corpus STEP analytic surface/curve extraction + evaluation sweep (pure Odin).
// Wiring: Reads references/corpus/index.json, extracts every PLANE / CYLINDRICAL_SURFACE /
//         CONICAL_SURFACE / SPHERICAL_SURFACE / TOROIDAL_SURFACE and LINE / CIRCLE / ELLIPSE via
//         src/step_brep, then evaluates one interior parameter pair per surface and checks
//         finite positions, unit normals, and signed-distance self-consistency to surface
//         real-world STEP/B-rep edge cases (bad axis placements, degenerate radii, ...).

Index_Entry :: struct {
	source: string `json:"source"`,
	path:   string `json:"path"`,
	bytes:  i64    `json:"bytes"`,
}

Corpus_Index :: struct {
	entries: []Index_Entry `json:"entries"`,
}

// Cap on printed failure messages so one pathological file cannot flood the log.
MAX_FAIL_MSGS :: 15

// Interior parameter sample used for every analytic surface (well away from the seams).
SAMPLE_U :: 0.7
SAMPLE_V :: 0.4

// Unit-normal acceptance window (|len - 1|).
UNIT_NORM_TOL :: 1e-6

// Signed-distance self-consistency window in millimetres.
SDF_TOL_MM :: 1e-5

@(rodata)
SURF_KIND_NAMES := [?]string {
	"PLANE",
	"CYLINDRICAL_SURFACE",
	"CONICAL_SURFACE",
	"SPHERICAL_SURFACE",
	"TOROIDAL_SURFACE",
}

@(rodata)
CURVE_KIND_NAMES := [?]string{"LINE", "CIRCLE", "ELLIPSE"}

Surf_Stats :: struct {
	found:        int,
	extracted_ok: int,
	extract_fail: int,
	eval_fail:    int,
	non_finite:   int,
}

Curve_Stats :: struct {
	found:        int,
	extracted_ok: int,
	extract_fail: int,
	non_finite:   int,
}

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

vec3_length :: proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
}

// Maps an entity type name onto its slot in SURF_KIND_NAMES.
surf_kind_slot :: proc(type_name: string) -> (int, bool) {
	switch type_name {
	case "PLANE":
		return 0, true
	case "CYLINDRICAL_SURFACE":
		return 1, true
	case "CONICAL_SURFACE":
		return 2, true
	case "SPHERICAL_SURFACE":
		return 3, true
	case "TOROIDAL_SURFACE":
		return 4, true
	}
	return -1, false
}

// Maps an entity type name onto its slot in CURVE_KIND_NAMES.
curve_kind_slot :: proc(type_name: string) -> (int, bool) {
	switch type_name {
	case "LINE":
		return 0, true
	case "CIRCLE":
		return 1, true
	case "ELLIPSE":
		return 2, true
	}
	return -1, false
}

log_sample_failure :: proc(
	count: ^int,
	label: string,
	file_path: string,
	ent_id: u32,
	msg: string,
) {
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

	idx_path, _ := os.join_path(
		{cwd, "references", "corpus", "index.json"},
		context.temp_allocator,
	)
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
	files_with_analytic := 0
	read_fail := 0
	parse_fail := 0
	fail_logged := 0

	surf_stats: [len(SURF_KIND_NAMES)]Surf_Stats
	curve_stats: [len(CURVE_KIND_NAMES)]Curve_Stats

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
		angle_rad := sum.angle_scale_rad

		file_surfs := 0
		file_curves := 0
		for &ent in f.entities {
			if ent.is_complex {
				continue
			}

			if slot, is_surf := surf_kind_slot(ent.type_name); is_surf {
				file_surfs += 1
				st := &surf_stats[slot]
				st.found += 1

				surf, ex_ok := step_brep.extract_analytic_surface(&f, &ent, scale_mm, angle_rad)
				if !ex_ok {
					st.extract_fail += 1
					log_sample_failure(
						&fail_logged,
						SURF_KIND_NAMES[slot],
						entry.path,
						ent.id,
						"analytic extraction returned false",
					)
					free_all(context.temp_allocator)
					continue
				}
				st.extracted_ok += 1

				pos, norm := step_brep.analytic_surface_eval(&surf, SAMPLE_U, SAMPLE_V)
				if !is_finite(pos[0]) || !is_finite(pos[1]) || !is_finite(pos[2]) {
					st.non_finite += 1
					log_sample_failure(
						&fail_logged,
						SURF_KIND_NAMES[slot],
						entry.path,
						ent.id,
						fmt.tprintf(
							"non-finite position u=%.2f v=%.2f -> (%f, %f, %f)",
							SAMPLE_U,
							SAMPLE_V,
							pos[0],
							pos[1],
							pos[2],
						),
					)
					continue
				}
				if !is_finite(norm[0]) || !is_finite(norm[1]) || !is_finite(norm[2]) {
					st.non_finite += 1
					log_sample_failure(
						&fail_logged,
						SURF_KIND_NAMES[slot],
						entry.path,
						ent.id,
						fmt.tprintf(
							"non-finite normal u=%.2f v=%.2f -> (%f, %f, %f)",
							SAMPLE_U,
							SAMPLE_V,
							norm[0],
							norm[1],
							norm[2],
						),
					)
					continue
				}

				n_len := vec3_length(norm)
				if math.abs(n_len - 1.0) >= UNIT_NORM_TOL {
					st.eval_fail += 1
					log_sample_failure(
						&fail_logged,
						SURF_KIND_NAMES[slot],
						entry.path,
						ent.id,
						fmt.tprintf(
							"non-unit normal |n|=%.12f (kind=%v radius=%f)",
							n_len,
							surf.kind,
							surf.radius,
						),
					)
					continue
				}

				sd := step_brep.analytic_surface_signed_distance(&surf, pos)
				if !is_finite(sd) {
					st.non_finite += 1
					log_sample_failure(
						&fail_logged,
						SURF_KIND_NAMES[slot],
						entry.path,
						ent.id,
						fmt.tprintf("non-finite signed distance (kind=%v)", surf.kind),
					)
					continue
				}
				if math.abs(sd) >= SDF_TOL_MM {
					st.eval_fail += 1
					log_sample_failure(
						&fail_logged,
						SURF_KIND_NAMES[slot],
						entry.path,
						ent.id,
						fmt.tprintf(
							"eval residual |sd|=%.12f mm > %v (kind=%v radius=%f)",
							math.abs(sd),
							SDF_TOL_MM,
							surf.kind,
							surf.radius,
						),
					)
				}
				free_all(context.temp_allocator)
				continue
			}

			if slot, is_curve := curve_kind_slot(ent.type_name); is_curve {
				file_curves += 1
				st := &curve_stats[slot]
				st.found += 1

				curve, ex_ok := step_brep.extract_analytic_curve(&f, &ent, scale_mm)
				if !ex_ok {
					st.extract_fail += 1
					log_sample_failure(
						&fail_logged,
						CURVE_KIND_NAMES[slot],
						entry.path,
						ent.id,
						"analytic curve extraction returned false",
					)
					continue
				}
				st.extracted_ok += 1

				if !is_finite(curve.r1) || !is_finite(curve.r2) {
					st.non_finite += 1
					log_sample_failure(
						&fail_logged,
						CURVE_KIND_NAMES[slot],
						entry.path,
						ent.id,
						fmt.tprintf("non-finite radii r1=%f r2=%f", curve.r1, curve.r2),
					)
				}
				free_all(context.temp_allocator)
			}
		}

		if file_surfs > 0 || file_curves > 0 {
			files_with_analytic += 1
		}

		p21.file_destroy(&f)
		delete(data)
		free_all(context.temp_allocator)
	}
	elapsed_ms := time.duration_milliseconds(time.since(t_all))

	fmt.printf(
		"STEP analytic sweep: %d scanned, %d with analytic surfaces/curves\n",
		files_scanned,
		files_with_analytic,
	)
	if limit > 0 {
		fmt.printf("Limit: first %d corpus entries\n", limit)
	}

	surf_found := 0
	surf_ok := 0
	surf_exfail := 0
	surf_evalfail := 0
	surf_nan := 0
	fmt.printf("Surfaces:\n")
	for name, k in SURF_KIND_NAMES {
		st := surf_stats[k]
		surf_found += st.found
		surf_ok += st.extracted_ok
		surf_exfail += st.extract_fail
		surf_evalfail += st.eval_fail
		surf_nan += st.non_finite
		fmt.printf(
			"  %-20s found %6d | ok %6d | extract-fail %5d | eval-fail %5d | non-finite %5d\n",
			name,
			st.found,
			st.extracted_ok,
			st.extract_fail,
			st.eval_fail,
			st.non_finite,
		)
	}
	fmt.printf(
		"  %-20s found %6d | ok %6d | extract-fail %5d | eval-fail %5d | non-finite %5d\n",
		"TOTAL",
		surf_found,
		surf_ok,
		surf_exfail,
		surf_evalfail,
		surf_nan,
	)

	curve_found := 0
	curve_ok := 0
	curve_exfail := 0
	curve_nan := 0
	fmt.printf("Curves:\n")
	for name, k in CURVE_KIND_NAMES {
		st := curve_stats[k]
		curve_found += st.found
		curve_ok += st.extracted_ok
		curve_exfail += st.extract_fail
		curve_nan += st.non_finite
		fmt.printf(
			"  %-20s found %6d | ok %6d | extract-fail %5d | non-finite %5d\n",
			name,
			st.found,
			st.extracted_ok,
			st.extract_fail,
			st.non_finite,
		)
	}
	fmt.printf(
		"  %-20s found %6d | ok %6d | extract-fail %5d | non-finite %5d\n",
		"TOTAL",
		curve_found,
		curve_ok,
		curve_exfail,
		curve_nan,
	)

	fmt.printf(
		"I/O: read %d failures, parse %d failures | failure messages logged %d/%d\n",
		read_fail,
		parse_fail,
		fail_logged,
		MAX_FAIL_MSGS,
	)
	fmt.printf("Time: %.1f ms\n", elapsed_ms)
}
