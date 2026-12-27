package step_tess_sweep

import "core:fmt"
import "core:os"
import "core:slice"
import "core:time"
import "hwcad:brep"
import "hwcad:mesh"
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

	list_skips := len(os.args) >= 2 && os.args[1] == "--list-skips"
	t0 := time.now()
	files_ok := 0
	files_empty := 0
	files_err := 0
	total_tris: i64 = 0
	tot: brep.STEP_Tess_Stats
	worst_skip := 0
	worst_path := ""

	for path in steps {
		data, rerr := os.read_entire_file_from_path(path, context.allocator)
		if rerr != nil {
			files_err += 1
			free_all(context.temp_allocator)
			continue
		}
		f: p21.File
		perr := p21.parse(data, &f)
		if perr.message != "" {
			delete(data)
			files_err += 1
			free_all(context.temp_allocator)
			continue
		}
		m, st, ok_m := brep.tessellate_step_file(&f, 6, context.allocator)
		tot.faces_total   += st.faces_total
		tot.faces_plane   += st.faces_plane
		tot.faces_cyl     += st.faces_cyl
		tot.faces_cone    += st.faces_cone
		tot.faces_sphere  += st.faces_sphere
		tot.faces_torus   += st.faces_torus
		tot.faces_bspline += st.faces_bspline
		tot.faces_skipped += st.faces_skipped
		if list_skips && st.faces_skipped > 0 {
			fmt.printf("SKIP %3d/%3d %s\n", st.faces_skipped, st.faces_total, path)
		}
		if st.faces_skipped > worst_skip {
			worst_skip = st.faces_skipped
			worst_path = path
		}
		if ok_m {
			files_ok += 1
			total_tris += i64(m.tri_count)
			mesh.mesh_destroy(&m)
		} else {
			files_empty += 1
		}
		p21.file_destroy(&f)
		delete(data)
		free_all(context.temp_allocator)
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
