package dfm_bench

import "core:fmt"
import "core:os"
import "core:slice"
import "core:time"
import "hwcad:dfm"
import "hwcad:mesh"

// Role: Pure-Odin DFM benchmark CLI across real STL fixtures (hw_printer + planetary-nema17).
// Wiring: Loads STLs into SoA Tri_Mesh, builds flat BVH, shares wall-thickness rays across all 4 DFM processes.

has_stl_ext :: proc(name: string) -> bool {
	if len(name) < 4 { return false }
	off := len(name) - 4
	c0, c1, c2, c3 := name[off], name[off + 1], name[off + 2], name[off + 3]
	if c1 >= 'A' && c1 <= 'Z' { c1 += 32 }
	if c2 >= 'A' && c2 <= 'Z' { c2 += 32 }
	if c3 >= 'A' && c3 <= 'Z' { c3 += 32 }
	return c0 == '.' && c1 == 's' && c2 == 't' && c3 == 'l'
}

collect_stls :: proc(roots: []string, allocator := context.allocator) -> []string {
	files := make([dynamic]string, allocator)
	for root in roots {
		if !os.exists(root) { continue }
		w := os.walker_create_path(root)
		defer os.walker_destroy(&w)
		for fi in os.walker_walk(&w) {
			if fi.type == .Regular && has_stl_ext(fi.name) {
				buf := make([]byte, len(fi.fullpath), allocator)
				copy(buf, fi.fullpath)
				append(&files, string(buf))
			}
		}
	}
	slice.sort(files[:])
	return files[:]
}

process_name :: proc(p: dfm.Process) -> string {
	switch p {
	case .Printing: return "printing"
	case .Molding:  return "molding"
	case .CNC:      return "cnc"
	case .Sheet:    return "sheet"
	}
	return "?"
}

main :: proc() {
	cwd, err := os.get_working_directory(context.allocator)
	if err != nil {
		fmt.eprintln("error: getwd:", err)
		os.exit(1)
	}
	defer delete(cwd)

	r1, _ := os.join_path({cwd, "references", "corpus", "planetary-nema17"}, context.temp_allocator)
	r2, _ := os.join_path({cwd, "..", "hw_printer", "slicer", "resources", "models"}, context.temp_allocator)
	r3, _ := os.join_path({cwd, "..", "hw_printer", "slicer", ".hw-slicer-runtime", "ab-fixtures"}, context.temp_allocator)

	stls := collect_stls({r1, r2, r3}, context.allocator)
	defer {
		for s in stls { delete(s) }
		delete(stls)
	}
	if len(stls) == 0 {
		fmt.eprintln("no STL fixtures found")
		os.exit(1)
	}

	procs := [4]dfm.Process{.CNC, .Sheet, .Molding, .Printing}
	proc_times: [4][dynamic]f64
	for &arr in proc_times {
		arr = make([dynamic]f64)
	}
	defer {
		for &arr in proc_times { delete(arr) }
	}
	thick_times := make([dynamic]f64, 0, len(stls))
	defer delete(thick_times)
	all_1t_times := make([dynamic]f64, 0, len(stls))
	defer delete(all_1t_times)
	all_4t_times := make([dynamic]f64, 0, len(stls))
	defer delete(all_4t_times)

	fmt.printf("%-34s %8s %6s %7s %7s %7s %7s %7s %7s %7s\n",
		"Model", "Tris", "WT", "Loadms", "BVHms", "Thkms", "cnc", "sheet", "molding", "print")
	fmt.println("------------------------------------------------------------------------------------------------------------")

	total_start := time.now()
	for path in stls {
		_, base := os.split_path(path)
		if len(base) > 34 { base = base[:34] }

		t0 := time.now()
		m, err_msg, ok := mesh.stl_load_file(path, context.allocator, true)
		load_ms := time.duration_milliseconds(time.since(t0))
		if !ok {
			fmt.eprintln("skip:", path, err_msg)
			continue
		}

		t1 := time.now()
		b := mesh.bvh_build(&m, context.allocator)
		bvh_ms := time.duration_milliseconds(time.since(t1))

		tt := time.now()
		ts := dfm.sample_wall_thickness_stats(&m, &b, dfm.DEFAULT_CONFIG.max_thickness_rays, context.temp_allocator)
		thk_ms := time.duration_milliseconds(time.since(tt))
		append(&thick_times, thk_ms)

		ms: [4]f64
		for p, pi in procs {
			tp := time.now()
			r := dfm.check_with_thickness(&m, &b, p, ts)
			ms[pi] = time.duration_milliseconds(time.since(tp))
			append(&proc_times[pi], ms[pi])
			dfm.report_destroy(&r)
		}

		fmt.printf("%-34s %8d %6v %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f\n",
			base, m.tri_count, m.watertight, load_ms, bvh_ms, thk_ms, ms[0], ms[1], ms[2], ms[3])

		// Also accumulate 4T check_all vs 1T check_all delta (use thread-safe context.allocator!).
		t_4t := time.now()
		ar := dfm.check_all(&m, &b, dfm.DEFAULT_CONFIG, 4, context.allocator)
		d_4t := time.duration_milliseconds(time.since(t_4t))
		dfm.all_reports_destroy(&ar)
		t_1t := time.now()
		ar1 := dfm.check_all(&m, &b, dfm.DEFAULT_CONFIG, 1, context.allocator)
		d_1t := time.duration_milliseconds(time.since(t_1t))
		dfm.all_reports_destroy(&ar1)
		append(&all_1t_times, d_1t)
		append(&all_4t_times, d_4t)

		mesh.bvh_destroy(&b)
		mesh.mesh_destroy(&m)
		free_all(context.temp_allocator)
	}

	total_ms := time.duration_milliseconds(time.since(total_start))
	fmt.println("------------------------------------------------------------------------------------------------------------")
	fmt.printf("Summary (%d STL parts, %.1f ms total):\n", len(stls), total_ms)
	if len(thick_times) > 0 {
		slice.sort(thick_times[:])
		fmt.printf("  %-9s median=%6.2f ms  p95=%6.2f ms  max=%6.2f ms\n",
			"thickness", thick_times[len(thick_times) / 2],
			thick_times[min(len(thick_times) - 1, int(f64(len(thick_times) - 1) * 0.95))],
			thick_times[len(thick_times) - 1])
	}
	for p, pi in procs {
		ts := proc_times[pi][:]
		slice.sort(ts)
		if len(ts) == 0 { continue }
		med := ts[len(ts) / 2]
		p95 := ts[min(len(ts) - 1, int(f64(len(ts) - 1) * 0.95))]
		mx := ts[len(ts) - 1]
		fmt.printf("  %-9s median=%6.2f ms  p95=%6.2f ms  max=%6.2f ms\n", process_name(p), med, p95, mx)
	}
	if len(all_1t_times) > 0 && len(all_4t_times) > 0 {
		slice.sort(all_1t_times[:])
		slice.sort(all_4t_times[:])
		idx95 := min(len(all_1t_times) - 1, int(f64(len(all_1t_times) - 1) * 0.95))
		fmt.printf("  %-9s median=%6.2f ms  p95=%6.2f ms  max=%6.2f ms\n",
			"all-1T", all_1t_times[len(all_1t_times) / 2], all_1t_times[idx95], all_1t_times[len(all_1t_times) - 1])
		fmt.printf("  %-9s median=%6.2f ms  p95=%6.2f ms  max=%6.2f ms\n",
			"all-4T", all_4t_times[len(all_4t_times) / 2], all_4t_times[idx95], all_4t_times[len(all_4t_times) - 1])
	}
}
