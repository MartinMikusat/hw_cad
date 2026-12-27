package hw_cad_cli

import "core:fmt"
import "core:os"
import "core:strconv"
import "core:strings"
import "core:time"
import "hwcad:brep"
import "hwcad:dfm"
import "hwcad:hwcad_text"
import "hwcad:hwcb"
import "hwcad:ir"
import "hwcad:mcp"
import "hwcad:mesh"
import "hwcad:render"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Unified native hw_cad CLI (zero Python).
// Wiring: Dispatches info, dfm, snapshot, convert, and primitive commands across all hw_cad core packages.

print_usage :: proc() {
	fmt.println("hw_cad — Apple Silicon-native CAD CLI (Odin)")
	fmt.println("usage:")
	fmt.println("  hw_cad info <file.step|file.stl|file.hwcad|file.hwcb>")
	fmt.println("  hw_cad dfm <file.stl> [--process printing|molding|cnc|sheet]")
	fmt.println("  hw_cad interference <a.stl> <b.stl> [--dx N] [--dy N] [--dz N]")
	fmt.println("  hw_cad snapshot <file.stl> <out.png> [--width N] [--height N] [--mode studio|normal|overhang] [--az DEG] [--el DEG]")
	fmt.println("  hw_cad convert <in.hwcad|in.hwcb> <out.hwcb|out.hwcad>")
	fmt.println("  hw_cad primitive box <sx> <sy> <sz> <out.stl>")
	fmt.println("  hw_cad primitive cylinder <r> <h> <out.stl>")
	fmt.println("  hw_cad primitive sphere <r> <out.stl>")
	fmt.println("  hw_cad primitive torus <R> <r> <out.stl>")
	fmt.println("  hw_cad mcp   (run stdio JSON-RPC 2.0 MCP server)")
}

cmd_info :: proc(path: string) -> int {
	lower := strings.to_lower(path, context.temp_allocator)
	t0 := time.now()
	data, err := os.read_entire_file_from_path(path, context.allocator)
	if err != nil {
		fmt.eprintln("error: read failed:", path, err)
		return 1
	}
	defer delete(data)

	switch {
	case strings.has_suffix(lower, ".step") || strings.has_suffix(lower, ".stp"):
		f: p21.File
		perr := p21.parse(data, &f)
		if perr.message != "" {
			fmt.eprintf("error: line %d: %s\n", perr.line, perr.message)
			return 1
		}
		defer p21.file_destroy(&f)
		s := step_brep.summarize(&f)
		ms := time.duration_milliseconds(time.since(t0))
		fmt.printf("STEP: %s (%.1f ms)\n", path, ms)
		fmt.printf("  schema=%v raw=%q origin=%q scale_mm=%g\n", f.schema, f.raw_schema, f.originating_system, s.length_scale_mm)
		fmt.printf("  entities=%d max_id=%d solids=%d closed_shells=%d open_shells=%d faces=%d asm_occ=%d\n",
			len(f.entities), f.max_id, s.manifold_solids, s.closed_shells, s.open_shells, s.advanced_faces, s.occurrences)
		fmt.printf("  surfaces: plane=%d cyl=%d cone=%d sphere=%d torus=%d bspline=%d (bspline_curves=%d)\n",
			s.planes, s.cylinders, s.cones, s.spheres, s.tori, s.bspline_surfs, s.bspline_curves)
	case strings.has_suffix(lower, ".stl"):
		m, msg, ok := mesh.stl_load_bytes(data, context.allocator, true)
		if !ok {
			fmt.eprintln("error:", msg)
			return 1
		}
		defer mesh.mesh_destroy(&m)
		ms := time.duration_milliseconds(time.since(t0))
		fmt.printf("STL: %s (%.1f ms)\n", path, ms)
		fmt.printf("  tris=%d watertight=%v vol=%.3f mm^3 area=%.3f mm^2\n",
			m.tri_count, m.watertight, m.volume_mm3, m.surface_area_mm2)
		fmt.printf("  bounds: [%.3f, %.3f, %.3f] .. [%.3f, %.3f, %.3f] mm\n",
			m.bounds_min[0], m.bounds_min[1], m.bounds_min[2],
			m.bounds_max[0], m.bounds_max[1], m.bounds_max[2])
	case strings.has_suffix(lower, ".hwcb"):
		doc: ir.Document
		derr := hwcb.decode(data, &doc)
		if derr.kind != .None {
			fmt.eprintln("error:", derr.message)
			return 1
		}
		defer ir.document_destroy(&doc)
		fmt.printf("HWCB: %s name=%q params=%d sketches=%d features=%d prov=%d nodes=%d\n",
			path, doc.name, len(doc.params), len(doc.sketches), len(doc.features), len(doc.provenance), len(doc.nodes))
	case strings.has_suffix(lower, ".hwcad"):
		doc: ir.Document
		perr := hwcad_text.parse(string(data), &doc)
		if perr.kind != .None {
			fmt.eprintln("error:", perr.message)
			return 1
		}
		defer ir.document_destroy(&doc)
		fmt.printf("HWCAD: %s name=%q params=%d features=%d materials=%d nodes=%d\n",
			path, doc.name, len(doc.params), len(doc.features), len(doc.materials), len(doc.nodes))
	case:
		fmt.eprintln("error: unsupported file extension:", path)
		return 1
	}
	return 0
}

cmd_dfm :: proc(args: []string) -> int {
	if len(args) < 1 {
		fmt.eprintln("usage: hw_cad dfm <file.stl> [--process printing|molding|cnc|sheet]")
		return 2
	}
	path := args[0]
	proc_kind := dfm.Process.Printing
	for i := 1; i + 1 < len(args); i += 1 {
		if args[i] == "--process" {
			switch args[i + 1] {
			case "printing": proc_kind = .Printing
			case "molding":  proc_kind = .Molding
			case "cnc":      proc_kind = .CNC
			case "sheet":    proc_kind = .Sheet
			case:
				fmt.eprintln("error: unknown process:", args[i + 1])
				return 2
			}
			i += 1
		}
	}
	t0 := time.now()
	m, msg, ok := mesh.stl_load_file(path, context.allocator, true)
	if !ok {
		fmt.eprintln("error:", msg)
		return 1
	}
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)
	rep := dfm.check(&m, &b, proc_kind)
	defer dfm.report_destroy(&rep)
	ms := time.duration_milliseconds(time.since(t0))

	fmt.printf("DFM [%v] %s: ok=%v tris=%d wt=%v elapsed=%.2f ms\n",
		rep.process, path, rep.ok, rep.tri_count, rep.watertight, ms)
	fmt.printf("  thickness mm: min=%.2f med=%.2f p95=%.2f max=%.2f (samples=%d thin=%d)\n",
		rep.thickness_min_mm, rep.thickness_med_mm, rep.thickness_p95_mm, rep.thickness_max_mm,
		rep.thickness_samples, rep.thin_wall_hits)
	if rep.process == .Printing {
		fmt.printf("  overhang: %d tris (%.1f mm^2)\n", rep.overhang_tris, rep.overhang_area_mm2)
	}
	if rep.process == .Molding {
		fmt.printf("  draft: zero=%d low=%d | undercuts=%d\n", rep.zero_draft_tris, rep.low_draft_tris, rep.undercut_tris)
	}
	for f in rep.findings {
		fmt.printf("  [%v] %s: %s\n", f.severity, f.code, f.message)
	}
	return 0 if rep.ok else 1
}

cmd_interference :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad interference <a.stl> <b.stl> [--dx N] [--dy N] [--dz N]")
		return 2
	}
	path_a := args[0]
	path_b := args[1]
	offset := [3]f32{0, 0, 0}
	for i := 2; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--dx": v, _ := strconv.parse_f32(args[i + 1]); offset[0] = v; i += 1
		case "--dy": v, _ := strconv.parse_f32(args[i + 1]); offset[1] = v; i += 1
		case "--dz": v, _ := strconv.parse_f32(args[i + 1]); offset[2] = v; i += 1
		}
	}
	t0 := time.now()
	ma, msga, oka := mesh.stl_load_file(path_a, context.allocator, false)
	if !oka { fmt.eprintln("error:", msga); return 1 }
	defer mesh.mesh_destroy(&ma)
	mb, msgb, okb := mesh.stl_load_file(path_b, context.allocator, false)
	if !okb { fmt.eprintln("error:", msgb); return 1 }
	defer mesh.mesh_destroy(&mb)
	ba := mesh.bvh_build(&ma)
	defer mesh.bvh_destroy(&ba)
	bb := mesh.bvh_build(&mb)
	defer mesh.bvh_destroy(&bb)
	res := mesh.bvh_interference(&ba, &ma, &bb, &mb, offset, 128)
	defer mesh.interference_destroy(&res)
	ms := time.duration_milliseconds(time.since(t0))
	fmt.printf("Interference: intersects=%v pairs=%d (offset=%.2f,%.2f,%.2f, %.2f ms)\n",
		res.intersects, len(res.pairs), offset[0], offset[1], offset[2], ms)
	return 0 if !res.intersects else 1
}

cmd_snapshot :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad snapshot <file.stl> <out.png> [options]")
		return 2
	}
	in_path := args[0]
	out_path := args[1]
	cfg := render.DEFAULT_SNAPSHOT
	for i := 2; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--width":
			v, _ := strconv.parse_int(args[i + 1]); cfg.width = v; i += 1
		case "--height":
			v, _ := strconv.parse_int(args[i + 1]); cfg.height = v; i += 1
		case "--az":
			v, _ := strconv.parse_f32(args[i + 1]); cfg.azimuth_deg = v; i += 1
		case "--el":
			v, _ := strconv.parse_f32(args[i + 1]); cfg.elevation_deg = v; i += 1
		case "--mode":
			switch args[i + 1] {
			case "studio":   cfg.mode = .Studio
			case "normal":   cfg.mode = .Normal
			case "overhang": cfg.mode = .DFM_Overhang
			case:
				fmt.eprintln("error: unknown mode:", args[i + 1]); return 2
			}
			i += 1
		}
	}
	t0 := time.now()
	m, msg, ok := mesh.stl_load_file(in_path, context.allocator, false)
	if !ok {
		fmt.eprintln("error:", msg)
		return 1
	}
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)
	img_err := render.save_png(out_path, &m, &b, cfg)
	if img_err != nil {
		fmt.eprintln("error: failed to save PNG:", img_err)
		return 1
	}
	ms := time.duration_milliseconds(time.since(t0))
	fmt.printf("Snapshot saved: %s (%dx%d, %d tris, %.1f ms)\n", out_path, cfg.width, cfg.height, m.tri_count, ms)
	return 0
}

cmd_convert :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad convert <in.hwcad|in.hwcb> <out.hwcb|out.hwcad>")
		return 2
	}
	in_path := args[0]
	out_path := args[1]
	data, err := os.read_entire_file_from_path(in_path, context.allocator)
	if err != nil {
		fmt.eprintln("error: read failed:", err)
		return 1
	}
	defer delete(data)

	doc: ir.Document
	if strings.has_suffix(strings.to_lower(in_path, context.temp_allocator), ".hwcb") {
		derr := hwcb.decode(data, &doc)
		if derr.kind != .None { fmt.eprintln("error:", derr.message); return 1 }
	} else {
		perr := hwcad_text.parse(string(data), &doc)
		if perr.kind != .None { fmt.eprintln("error:", perr.message); return 1 }
	}
	defer ir.document_destroy(&doc)

	if strings.has_suffix(strings.to_lower(out_path, context.temp_allocator), ".hwcb") {
		blob := hwcb.encode(&doc)
		defer delete(blob)
		if w_err := os.write_entire_file_from_bytes(out_path, blob); w_err != nil {
			fmt.eprintln("error: write failed:", w_err)
			return 1
		}
		fmt.printf("Converted %s -> %s (%d bytes)\n", in_path, out_path, len(blob))
	} else {
		txt := hwcad_text.format(&doc)
		defer delete(txt)
		if w_err := os.write_entire_file_from_string(out_path, txt); w_err != nil {
			fmt.eprintln("error: write failed:", w_err)
			return 1
		}
		fmt.printf("Converted %s -> %s (%d bytes)\n", in_path, out_path, len(txt))
	}
	return 0
}

cmd_primitive :: proc(args: []string) -> int {
	if len(args) < 3 {
		fmt.eprintln("usage: hw_cad primitive <box|cylinder|sphere|torus> <dims...> <out.stl>")
		return 2
	}
	doc: ir.Document
	ir.document_init(&doc, "primitive")
	defer ir.document_destroy(&doc)

	solid: brep.Solid
	err: ir.Eval_Error
	out_path: string
	switch args[0] {
	case "box":
		if len(args) < 5 { fmt.eprintln("usage: primitive box <sx> <sy> <sz> <out.stl>"); return 2 }
		sx, _ := strconv.parse_f64(args[1])
		sy, _ := strconv.parse_f64(args[2])
		sz, _ := strconv.parse_f64(args[3])
		out_path = args[4]
		solid, err = brep.make_box(&doc, "box", sx, sy, sz)
	case "cylinder":
		if len(args) < 4 { fmt.eprintln("usage: primitive cylinder <r> <h> <out.stl>"); return 2 }
		r, _ := strconv.parse_f64(args[1])
		h, _ := strconv.parse_f64(args[2])
		out_path = args[3]
		solid, err = brep.make_cylinder(&doc, "cylinder", r, h)
	case "sphere":
		if len(args) < 3 { fmt.eprintln("usage: primitive sphere <r> <out.stl>"); return 2 }
		r, _ := strconv.parse_f64(args[1])
		out_path = args[2]
		solid, err = brep.make_sphere(&doc, "sphere", r)
	case "torus":
		if len(args) < 4 { fmt.eprintln("usage: primitive torus <R> <r> <out.stl>"); return 2 }
		R, _ := strconv.parse_f64(args[1])
		r, _ := strconv.parse_f64(args[2])
		out_path = args[3]
		solid, err = brep.make_torus(&doc, "torus", R, r)
	case:
		fmt.eprintln("error: unknown primitive:", args[0])
		return 2
	}
	if err.kind != .None {
		fmt.eprintln("error:", err.message)
		return 1
	}
	defer brep.solid_destroy(&solid)

	mp := brep.solid_analytic_mass_props(&solid)
	m := brep.solid_tessellate(&solid, 0.05)
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if w_err := os.write_entire_file_from_bytes(out_path, bin); w_err != nil {
		fmt.eprintln("error: write failed:", w_err)
		return 1
	}
	fmt.printf("Wrote %s: tris=%d wt=%v analytic_vol=%.2f mesh_vol=%.2f mm^3\n",
		out_path, m.tri_count, m.watertight, mp.volume_mm3, m.volume_mm3)
	return 0
}

main :: proc() {
	if len(os.args) < 2 {
		print_usage()
		os.exit(2)
	}
	code := 0
	switch os.args[1] {
	case "info":
		if len(os.args) < 3 { print_usage(); os.exit(2) }
		code = cmd_info(os.args[2])
	case "dfm":
		code = cmd_dfm(os.args[2:])
	case "interference":
		code = cmd_interference(os.args[2:])
	case "mcp":
		mcp.serve_stdio()
	case "snapshot":
		code = cmd_snapshot(os.args[2:])
	case "convert":
		code = cmd_convert(os.args[2:])
	case "primitive":
		code = cmd_primitive(os.args[2:])
	case "-h", "--help", "help":
		print_usage()
	case:
		fmt.eprintln("error: unknown command:", os.args[1])
		print_usage()
		code = 2
	}
	os.exit(code)
}
