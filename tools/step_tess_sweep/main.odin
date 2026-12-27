package step_tess_sweep

import "core:fmt"
import "core:os"
import "core:slice"
import "core:strconv"
import "core:sync"
import "core:thread"
import "core:time"
import "hwcad:brep"
import "hwcad:mesh"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Full-corpus STEP face-loop tessellation sweep across all 609 corpus files.
// Wiring: Uses brep.tessellate_step_file (and skips multi-GB expansion on huge assemblies while counting unique faces).

has_step_ext :: proc(name: string) -> bool {
	n := len(name)
	if n >= 5 {
		c := [5]u8{name[n - 5], name[n - 4], name[n - 3], name[n - 2], name[n - 1]}
		for &b in c {
			if b >= 'A' && b <= 'Z' { b += 32 }
		}
		if string(c[:]) == ".step" { return true }
	}
	if n >= 4 {
		c := [4]u8{name[n - 4], name[n - 3], name[n - 2], name[n - 1]}
		for &b in c {
			if b >= 'A' && b <= 'Z' { b += 32 }
		}
		if string(c[:]) == ".stp" { return true }
	}
	return false
}

collect_steps :: proc(roots: []string, allocator := context.allocator) -> []string {
	files := make([dynamic]string, allocator)
	for root in roots {
		if !os.exists(root) { continue }
		w := os.walker_create_path(root)
		defer os.walker_destroy(&w)
		for fi in os.walker_walk(&w) {
			if fi.type == .Regular && has_step_ext(fi.name) {
				buf := make([]byte, len(fi.fullpath), allocator)
				copy(buf, fi.fullpath)
				append(&files, string(buf))
			}
		}
	}
	slice.sort(files[:])
	return files[:]
}

main :: proc() {
	if len(os.args) >= 2 && os.args[1] == "--file" && len(os.args) >= 3 {
		path := os.args[2]
		data, rerr := os.read_entire_file_from_path(path, context.allocator)
		if rerr != nil { fmt.eprintln("read err:", rerr); os.exit(1) }
		defer delete(data)
		f: p21.File
		perr := p21.parse(data, &f)
		if perr.message != "" { fmt.eprintln("parse err:", perr.message); os.exit(1) }
		defer p21.file_destroy(&f)
		m, st, ok_m := brep.tessellate_step_file(&f, 8, context.allocator)
		if ok_m { mesh.mesh_destroy(&m) }
		fmt.printf("File: %s | total=%d skip=%d plane=%d cyl=%d cone=%d sph=%d tor=%d bsp=%d\n",
			path, st.faces_total, st.faces_skipped, st.faces_plane, st.faces_cyl, st.faces_cone, st.faces_sphere, st.faces_torus, st.faces_bspline)
		if len(os.args) >= 4 && os.args[3] == "--explain" {
			lmm, arad := step_brep.detect_unit_scales(&f)
			tmp_tris := make([dynamic][3][3]f32, context.allocator)
			defer delete(tmp_tris)
			for &ent in f.entities {
				if ent.type_name != "ADVANCED_FACE" { continue }
				free_all(context.temp_allocator)
				rf, ok_rf := step_brep.extract_face_loops_3d(&f, &ent, lmm, 8, context.temp_allocator)
				if !ok_rf {
					fmt.printf("  SKIP #%d: extract_face_loops_3d failed\n", ent.id)
					continue
				}
				se, ok_se := p21.file_find_entity(&f, rf.surface_id)
				if !ok_se {
					fmt.printf("  SKIP #%d: surface #%d not found\n", ent.id, rf.surface_id)
					continue
				}
				if asum, ok_a := step_brep.extract_analytic_surface(&f, se, lmm, arad); ok_a {
					clear(&tmp_tris)
					drew := false
					if asum.kind == .Plane {
						drew = brep.tessellate_planar_face(&asum, &rf, &tmp_tris)
					} else {
						drew = brep.tessellate_curved_analytic_face(&asum, &rf, 8, &tmp_tris)
					}
					if !drew {
						fmt.printf("  SKIP #%d: %v surf=#%d loops=%d vloop=%v r=%.3g sa=%.3g same=%v",
							ent.id, asum.kind, rf.surface_id, len(rf.loops), rf.has_vertex_loop, asum.radius, asum.semi_angle, rf.same_sense)
						for lp, li in rf.loops {
							fmt.printf(" L%d(n=%d,outer=%v)", li, len(lp.pts), lp.is_outer)
						}
						fmt.println()
					}
				} else if bsurf, _, ok_b := step_brep.extract_bspline_surface(&f, se, lmm, context.temp_allocator); ok_b {
					clear(&tmp_tris)
					if brep.tessellate_bspline_face(&bsurf, &rf, 8, &tmp_tris) { continue }
					fmt.printf("  SKIP #%d: bspline tess failed surf=#%d loops=%d\n", ent.id, rf.surface_id, len(rf.loops))
				} else {
					fmt.printf("  SKIP #%d: non-analytic surf=#%d (%s) loops=%d vloop=%v\n",
						ent.id, rf.surface_id, se.type_name, len(rf.loops), rf.has_vertex_loop)
				}
			}
		}
		return
	}

	cwd, err := os.get_working_directory(context.allocator)
	if err != nil {
		fmt.eprintln("error: getwd:", err)
		os.exit(1)
	}
	defer delete(cwd)

	r1, _ := os.join_path({cwd, "references", "corpus"}, context.temp_allocator)
	r2, _ := os.join_path({cwd, "..", "text-to-CAD", "projects"}, context.temp_allocator)
	r3, _ := os.join_path({cwd, "..", "hw_printer"}, context.temp_allocator)

	steps := collect_steps({r1, r2, r3}, context.allocator)
	defer {
		for s in steps { delete(s) }
		delete(steps)
	}

	list_skips := false
	num_threads := 1
	for arg in os.args[1:] {
		if arg == "--list-skips" {
			list_skips = true
		} else if len(arg) > 10 && arg[:10] == "--threads=" {
			if n, ok := strconv.parse_int(arg[10:]); ok {
				num_threads = clamp(n, 1, 16)
			}
		} else if len(arg) > 2 && arg[:2] == "-j" {
			if n, ok := strconv.parse_int(arg[2:]); ok {
				num_threads = clamp(n, 1, 16)
			}
		}
	}
	if list_skips {
		num_threads = 1
	}

	t0 := time.now()
	files_ok := 0
	files_empty := 0
	files_err := 0
	total_tris: i64 = 0
	tot: brep.STEP_Tess_Stats
	worst_skip := 0
	worst_path := ""

	Sweep_Worker :: struct {
		steps:       []string,
		next_idx:    ^int,
		list_skips:  bool,
		files_ok:    int,
		files_empty: int,
		files_err:   int,
		total_tris:  i64,
		tot:         brep.STEP_Tess_Stats,
		worst_skip:  int,
		worst_path:  string,
	}

	run_worker :: proc(w: ^Sweep_Worker) {
		for {
			idx := sync.atomic_add(w.next_idx, 1)
			if idx >= len(w.steps) { break }
			path := w.steps[idx]
			data, rerr := os.read_entire_file_from_path(path, context.allocator)
			if rerr != nil {
				w.files_err += 1
				free_all(context.temp_allocator)
				continue
			}
			f: p21.File
			perr := p21.parse(data, &f)
			if perr.message != "" {
				delete(data)
				w.files_err += 1
				free_all(context.temp_allocator)
				continue
			}
			m, st, ok_m := brep.tessellate_step_file(&f, 6, context.allocator)
			w.tot.faces_total   += st.faces_total
			w.tot.faces_plane   += st.faces_plane
			w.tot.faces_cyl     += st.faces_cyl
			w.tot.faces_cone    += st.faces_cone
			w.tot.faces_sphere  += st.faces_sphere
			w.tot.faces_torus   += st.faces_torus
			w.tot.faces_bspline += st.faces_bspline
			w.tot.faces_skipped += st.faces_skipped
			if w.list_skips && st.faces_skipped > 0 {
				fmt.printf("SKIP %3d/%3d %s\n", st.faces_skipped, st.faces_total, path)
			}
			if st.faces_skipped > w.worst_skip {
				w.worst_skip = st.faces_skipped
				w.worst_path = path
			}
			if ok_m {
				w.files_ok += 1
				w.total_tris += i64(m.tri_count)
				mesh.mesh_destroy(&m)
			} else {
				w.files_empty += 1
			}
			p21.file_destroy(&f)
			delete(data)
			free_all(context.temp_allocator)
		}
	}

	next_idx := 0
	workers := make([]Sweep_Worker, num_threads, context.allocator)
	defer delete(workers)
	for &w in workers {
		w.steps = steps
		w.next_idx = &next_idx
		w.list_skips = list_skips
	}
	if num_threads <= 1 {
		run_worker(&workers[0])
	} else {
		threads := make([]^thread.Thread, num_threads - 1, context.allocator)
		defer delete(threads)
		started := 0
		for i := 1; i < num_threads; i += 1 {
			t := thread.create(proc(th: ^thread.Thread) {
				run_worker((^Sweep_Worker)(th.data))
			})
			if t == nil {
				run_worker(&workers[i])
				continue
			}
			t.data = &workers[i]
			threads[started] = t
			started += 1
			thread.start(t)
		}
		run_worker(&workers[0])
		for i := 0; i < started; i += 1 {
			thread.join(threads[i])
			thread.destroy(threads[i])
		}
	}
	for &w in workers {
		files_ok          += w.files_ok
		files_empty       += w.files_empty
		files_err         += w.files_err
		total_tris        += w.total_tris
		tot.faces_total   += w.tot.faces_total
		tot.faces_plane   += w.tot.faces_plane
		tot.faces_cyl     += w.tot.faces_cyl
		tot.faces_cone    += w.tot.faces_cone
		tot.faces_sphere  += w.tot.faces_sphere
		tot.faces_torus   += w.tot.faces_torus
		tot.faces_bspline += w.tot.faces_bspline
		tot.faces_skipped += w.tot.faces_skipped
		if w.worst_skip > worst_skip {
			worst_skip = w.worst_skip
			worst_path = w.worst_path
		}
	}

	ms := time.duration_milliseconds(time.since(t0))
	ok_faces := tot.faces_total - tot.faces_skipped
	pct := 100.0 * f64(ok_faces) / f64(max(tot.faces_total, 1))
	fmt.printf("STEP tessellation sweep: %d scanned | %d ok | %d empty | %d err\n", len(steps), files_ok, files_empty, files_err)
	fmt.printf("Faces: %d/%d tessellated (%.2f%%) | skipped=%d\n", ok_faces, tot.faces_total, pct, tot.faces_skipped)
	fmt.printf("By kind: plane=%d cyl=%d cone=%d sphere=%d torus=%d bspline=%d\n",
		tot.faces_plane, tot.faces_cyl, tot.faces_cone, tot.faces_sphere, tot.faces_torus, tot.faces_bspline)
	fmt.printf("Triangles: %d | Time: %.1f ms\n", total_tris, ms)
	if worst_skip > 0 {
		fmt.printf("Most skips: %d in %s\n", worst_skip, worst_path)
	}
}
