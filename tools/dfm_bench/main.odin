package dfm_bench

import "core:fmt"
import "core:os"
import "core:slice"
import "core:strings"
import "core:time"
import "hwcad:dfm"
import "hwcad:mesh"

// Role: Pure-Odin DFM benchmark CLI across real STL fixtures (hw_printer + planetary-nema17).
// Wiring: Loads STLs into SoA Tri_Mesh, builds flat BVH, times all 4 DFM processes per part.

collect_stls :: proc(roots: []string, allocator := context.allocator) -> []string {
	files := make([dynamic]string, allocator)
	for root in roots {
		if !os.exists(root) { continue }
		w := os.walker_create_path(root)
		defer os.walker_destroy(&w)
		for fi in os.walker_walk(&w) {
			if fi.type == .Regular {
				lower := strings.to_lower(fi.name, context.temp_allocator)
				if strings.has_suffix(lower, ".stl") {
					append(&files, strings.clone(fi.fullpath, allocator))
				}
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

	fmt.printf("%-34s %8s %6s %7s %7s %7s %7s %7s %7s\n",
		"Model", "Tris", "WT", "Loadms", "BVHms", "cnc", "sheet", "molding", "print")
	fmt.println("----------------------------------------------------------------------------------------------------")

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

		ms: [4]f64
		for p, pi in procs {
			tp := time.now()
			r := dfm.check(&m, &b, p)
			ms[pi] = time.duration_milliseconds(time.since(tp))
			append(&proc_times[pi], ms[pi])
			dfm.report_destroy(&r)
		}

		fmt.printf("%-34s %8d %6v %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f\n",
			base, m.tri_count, m.watertight, load_ms, bvh_ms, ms[0], ms[1], ms[2], ms[3])

		mesh.bvh_destroy(&b)
		mesh.mesh_destroy(&m)
		free_all(context.temp_allocator)
	}

	total_ms := time.duration_milliseconds(time.since(total_start))
	fmt.println("----------------------------------------------------------------------------------------------------")
	fmt.printf("Summary (%d STL parts, %.1f ms total):\n", len(stls), total_ms)
	for p, pi in procs {
		ts := proc_times[pi][:]
		slice.sort(ts)
		if len(ts) == 0 { continue }
		med := ts[len(ts) / 2]
		p95 := ts[min(len(ts) - 1, int(f64(len(ts) - 1) * 0.95))]
		mx := ts[len(ts) - 1]
		fmt.printf("  %-9s median=%6.2f ms  p95=%6.2f ms  max=%6.2f ms\n", process_name(p), med, p95, mx)
	}
}
