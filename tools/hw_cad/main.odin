package hw_cad_cli

import "core:fmt"
import "core:math"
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
import "hwcad:nurbs"
import "hwcad:render"
import "hwcad:sketch2d"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Unified native hw_cad CLI (zero Python).
// Wiring: Dispatches info, dfm, batch-dfm, step-to-stl, nurbs-info, asm-tree, eval, interference, snapshot, convert, primitive, bolt-plate, grid-plate, heal, split, reverse, solve-sketch, extrude-sketch, gcode-sketch, dxf-sketch, dxf-gcode, revolve-sketch, diff, and mcp.

print_usage :: proc() {
	fmt.println("hw_cad — Apple Silicon-native CAD CLI (Odin)")
	fmt.println("usage:")
	fmt.println("  hw_cad info <file.step|file.stl|file.obj|file.3mf|file.hwcad|file.hwcb>")
	fmt.println("  hw_cad dfm <file.stl|file.obj|file.3mf|file.step> [--process printing|molding|cnc|sheet] [--v2] [--resin NAME] [--tech fdm|sla|sls|mjf|pbf] [--cavities N] [--nozzle MM] [--brep] [--pull-axis x,y,z] [--svg out.svg]")
	fmt.println("  hw_cad batch-dfm <file.stl> [--gpu] [--svg out.svg]")
	fmt.println("  hw_cad step-to-stl <in.step> <out.stl> [--res N]")
	fmt.println("  hw_cad nurbs-info <file.step>")
	fmt.println("  hw_cad asm-tree <file.step> [--limit N]")
	fmt.println("  hw_cad pmi <file.step>")
	fmt.println("  hw_cad eval <in.hwcad> [--stl out.stl] [--obj out.obj] [--glb out.glb] [--3mf out.3mf] [--step out.step] [--svg out.svg] [--hwcb out.hwcb]")
	fmt.println("  hw_cad export-step <in.stl> <out.step> [--name PART]")
	fmt.println("  hw_cad export-brep <box sx sy sz | cylinder r h | sphere r | cone r h | frustum rb rt h | torus R r | rounded-plate w d h r | chamfered-plate w d h c | box-hole sx sy sz hx hy hr | tube outer_r inner_r h | flange-bushing flange_r boss_r bore_r flange_h boss_h | l-bracket width leg_x leg_z t | u-channel length width height t | pocket-plate w d h px py pw pd pdepth | tslot-plate length width height mouth_w neck_h slot_w slot_h | dovetail-plate length width height top_w bot_w slot_depth | rib-plate w d base_h rib_t rib_h | counterbore-plate w d h hx hy hole_r cb_r cb_depth | boss-plate w d h bx by boss_r boss_h bore_r | stair-block width run_x rise_z steps | rect-tube w d h wall | hex-prism across_flats h | hex-standoff across_flats bore_r h | stepped-shaft r1 h1 r2 h2 r3 h3 | slotted-plate w d h sx sy sw sd | c-channel length width height lip t | angle-gusset thickness leg_x leg_z | hollow-sphere outer_r inner_r | multi-slot-plate w d h count slot_w slot_d | bolt-circle-plate w d h bolt_count pcd_r bolt_r center_bore_r | mounting-plate w d h inset corner_r center_bore_r | pipe-flange outer_r bore_r thickness bolt_count pcd_r bolt_r | bolted-flange-hub flange_r hub_r bore_r flange_h hub_h bolt_count pcd_r bolt_r | bearing-housing outer_r seat_r bore_r seat_depth web_h | flange-spool flange_r barrel_r bore_r flange_h barrel_h | u-clevis width depth base_h ear_h wall_t pin_r> <out.step> [--name PART]")
	fmt.println("  hw_cad reverse-brep <in.stl|in.obj|in.3mf> <out.step> [--name PART]")
	fmt.println("  hw_cad export-glb <in.stl|in.obj> <out.glb> [--flat]")
	fmt.println("  hw_cad export-3mf <in.stl|in.obj> <out.3mf> [--name PART]")
	fmt.println("  hw_cad gear <teeth> <module_mm> <width_mm> <bore_r_mm> <out.stl>")
	fmt.println("  hw_cad thread <major_d_mm> <pitch_mm> <length_mm> <out.stl> [--segs N]")
	fmt.println("  hw_cad voxelize <in.stl|in.obj> [--pitch MM] [--max-dim N] [--supports] [--out out.stl]")
	fmt.println("  hw_cad simplify <in.stl|in.obj|in.3mf> <out.stl> [--target N] [--cell MM]")
	fmt.println("  hw_cad print-est <in.stl|in.obj|in.3mf> [--layer-height MM] [--infill R] [--perimeters N] [--gcode out.gcode]")
	fmt.println("  hw_cad dxf-extrude <in.dxf> <height_mm> <out.stl>")
	fmt.println("  hw_cad dxf-sketch <spec.txt> <out.dxf> [--tol E] [--layer NAME]")
	fmt.println("  hw_cad dxf-gcode <in.dxf> <out.nc> [--depth MM] [--step MM] [--feed-xy F] [--feed-z F] [--rpm R] [--safe-z Z] [--arc-segs N]")
	fmt.println("  hw_cad extrude-sketch <spec.txt> <height_mm> <out.stl|out.obj|out.step> [--tol E] [--chord MM]")
	fmt.println("  hw_cad gcode-sketch <spec.txt> <out.nc> [--depth MM] [--step MM] [--feed-xy F] [--feed-z F] [--rpm R] [--safe-z Z] [--tol E]")
	fmt.println("  hw_cad revolve-sketch <spec.txt> <out.stl|out.obj|out.step> [--angle DEG] [--segs N] [--tol E]")
	fmt.println("  hw_cad bom <file.step> [--csv | --md]")
	fmt.println("  hw_cad deviation <a.stl|obj|3mf> <b.stl|obj|3mf> [--samples N]")
	fmt.println("  hw_cad diff <a.stl|obj|3mf> <b.stl|obj|3mf> [--samples N] [--tol MM] [--json] [--svg out.svg]")
	fmt.println("  hw_cad gyroid <size_mm> <cell_mm> <wall_mm> <out.stl> [--res N]")
	fmt.println("  hw_cad spring <mean_r> <wire_r> <pitch> <turns> <out.stl> [--segs N] [--wire-segs N]")
	fmt.println("  hw_cad orient <in.stl|in.obj|in.3mf> [--overhang-deg DEG]")
	fmt.println("  hw_cad fastener <M3|M4|M5|M6|M8|M10|M12|M16> <nut|washer|head> <out.stl>")
	fmt.println("  hw_cad sheet-bracket <width> <leg_a> <leg_b> <t> <R_in> <out.stl> [--k K] [--dxf flat.dxf]")
	fmt.println("  hw_cad bolt-plate <w> <h> <t> <bc_r> <count> <hole_r> <out.stl> [--corner R] [--bore R] [--start-deg D] [--segs N]")
	fmt.println("  hw_cad grid-plate <w> <h> <t> <cols> <rows> <pitch_x> <pitch_y> <hole_r> <out.stl> [--corner R] [--segs N]")
	fmt.println("  hw_cad enclosure <w> <d> <h> <wall> <floor> <out.stl> [--corner R] [--standoff-r R] [--standoff-h H] [--bore-r R] [--inset M] [--segs N]")
	fmt.println("  hw_cad gt2-pulley <teeth> <belt_w> <bore_r> <out.stl> [--pitch P] [--flange-t T] [--flange-add A]")
	fmt.println("  hw_cad heal <in.stl|in.obj|in.3mf> [out.stl] [--tol MM]")
	fmt.println("  hw_cad split <in.stl|in.obj|in.3mf> --origin x,y,z --normal nx,ny,nz [--pos pos.stl] [--neg neg.stl] [--eps E]")
	fmt.println("  hw_cad reverse <in.stl|in.obj|in.3mf> <out.hwcad> [--name N] [--pad MM] [--no-params]")
	fmt.println("  hw_cad solve-sketch <spec.txt> [--svg out.svg] [--tol E] [--max-iters N]")
	fmt.println("  hw_cad csg <union|subtract|intersect> <a.stl> <b.stl> <out.stl> [--bvh] [--eps E]")
	fmt.println("  hw_cad repair <in.stl|in.obj> [out.stl]")
	fmt.println("  hw_cad mass <in.stl|in.obj> [--material pla|petg|abs|pa12|al6061|steel|brass|ti]")
	fmt.println("  hw_cad drawing <in.stl|in.obj> <out.svg> [--title T] [--part P]")
	fmt.println("  hw_cad slice <in.stl|in.obj|in.3mf> --z MM [--dxf out.dxf] [--svg out.svg] [--gcode out.nc] | --layer-height MM")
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
	case strings.has_suffix(lower, ".obj"):
		m, msg, ok := mesh.obj_load_bytes(data, context.allocator, true)
		if !ok {
			fmt.eprintln("error:", msg)
			return 1
		}
		defer mesh.mesh_destroy(&m)
		ms := time.duration_milliseconds(time.since(t0))
		fmt.printf("OBJ: %s (%.1f ms)\n", path, ms)
		fmt.printf("  tris=%d watertight=%v vol=%.3f mm^3 area=%.3f mm^2\n",
			m.tri_count, m.watertight, m.volume_mm3, m.surface_area_mm2)
		fmt.printf("  bounds: [%.3f, %.3f, %.3f] .. [%.3f, %.3f, %.3f] mm\n",
			m.bounds_min[0], m.bounds_min[1], m.bounds_min[2],
			m.bounds_max[0], m.bounds_max[1], m.bounds_max[2])
	case strings.has_suffix(lower, ".3mf"):
		m, msg, ok := mesh.threemf_load_bytes(data, context.allocator, true)
		if !ok {
			fmt.eprintln("error:", msg)
			return 1
		}
		defer mesh.mesh_destroy(&m)
		ms := time.duration_milliseconds(time.since(t0))
		fmt.printf("3MF: %s (%.1f ms)\n", path, ms)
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
		fmt.eprintln("usage: hw_cad dfm <file.stl|file.obj|file.3mf|file.step> [--process printing|molding|cnc|sheet] [--v2] [--resin NAME] [--tech fdm|sla|sls|mjf|pbf] [--cavities N] [--nozzle MM] [--brep] [--pull-axis x,y,z] [--svg out.svg]")
		return 2
	}
	path := args[0]
	proc_kind := dfm.Process.Printing
	use_v2 := false
	svg_out := ""
	has_svg := false
	resin := ""
	tech := dfm.V2_Print_Tech.FDM
	has_resin := false
	has_tech := false
	cavities := 1
	has_cavities := false
	nozzle_mm := 0.0
	has_nozzle := false
	use_brep := false
	pull_axis := [3]f64{0, 0, 1}
	has_pull_axis := false
	for i := 1; i < len(args); i += 1 {
		switch args[i] {
		case "--process":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --process needs a value")
				return 2
			}
			switch strings.to_lower(args[i + 1], context.temp_allocator) {
			case "printing": proc_kind = .Printing
			case "molding":  proc_kind = .Molding
			case "cnc":      proc_kind = .CNC
			case "sheet":    proc_kind = .Sheet
			case:
				fmt.eprintln("error: unknown process:", args[i + 1])
				return 2
			}
			i += 1
		case "--v2":
			use_v2 = true
		case "--svg":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --svg needs an output path")
				return 2
			}
			if len(args[i + 1]) == 0 {
				fmt.eprintln("error: --svg needs a non-empty output path")
				return 2
			}
			svg_out = args[i + 1]
			has_svg = true
			i += 1
		case "--resin":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --resin needs a value")
				return 2
			}
			resin = args[i + 1]
			has_resin = true
			i += 1
		case "--tech":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --tech needs a value")
				return 2
			}
			switch strings.to_lower(args[i + 1], context.temp_allocator) {
			case "fdm": tech = .FDM
			case "sla": tech = .SLA
			case "sls": tech = .SLS
			case "mjf": tech = .MJF
			case "pbf": tech = .PBF
			case:
				fmt.eprintln("error: unknown tech (expected fdm|sla|sls|mjf|pbf):", args[i + 1])
				return 2
			}
			has_tech = true
			i += 1
		case "--cavities":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --cavities needs a value")
				return 2
			}
			n, nok := strconv.parse_int(args[i + 1])
			if !nok || n <= 0 || n > dfm.DFM_CLAMP_MAX_CAVITIES {
				fmt.eprintln("error: --cavities must be an integer in 1..4096:", args[i + 1])
				return 2
			}
			cavities = n
			has_cavities = true
			i += 1
		case "--nozzle":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --nozzle needs a value")
				return 2
			}
			v, vok := strconv.parse_f64(args[i + 1])
			if !vok || math.is_nan(v) || math.is_inf(v, 0) || v <= 0 {
				fmt.eprintln("error: --nozzle must be a positive finite number:", args[i + 1])
				return 2
			}
			nozzle_mm = v
			has_nozzle = true
			i += 1
		case "--brep":
			use_brep = true
		case "--pull-axis":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --pull-axis needs a value (x,y,z)")
				return 2
			}
			comps := strings.split(args[i + 1], ",", context.temp_allocator)
			if len(comps) != 3 {
				fmt.eprintln("error: --pull-axis needs exactly 3 comma-separated numbers (x,y,z):", args[i + 1])
				return 2
			}
			for comp, k in comps {
				v, vok := strconv.parse_f64(comp)
				if !vok || math.is_nan(v) || math.is_inf(v, 0) {
					fmt.eprintln("error: --pull-axis components must be finite numbers (x,y,z):", args[i + 1])
					return 2
				}
				pull_axis[k] = v
			}
			if math.sqrt(pull_axis[0] * pull_axis[0] + pull_axis[1] * pull_axis[1] + pull_axis[2] * pull_axis[2]) <= 1e-12 {
				fmt.eprintln("error: --pull-axis must not be a zero-length vector:", args[i + 1])
				return 2
			}
			has_pull_axis = true
			i += 1
		case:
			fmt.eprintln("error: unknown dfm option:", args[i])
			return 2
		}
	}
	if !use_v2 && (has_resin || has_tech || has_cavities || has_nozzle || (has_svg && !use_brep)) {
		fmt.eprintln("error: --resin, --tech, --cavities, and --nozzle require --v2; --svg requires --v2 or --brep")
		return 2
	}
	if has_pull_axis && !use_brep {
		fmt.eprintln("error: --pull-axis requires --brep")
		return 2
	}
	if use_brep {
		if use_v2 || has_resin || has_tech || has_cavities || has_nozzle {
			fmt.eprintln("error: --brep cannot be combined with --v2, --resin, --tech, --cavities, or --nozzle")
			return 2
		}
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".step") && !strings.has_suffix(lower, ".stp") {
			fmt.eprintln("error: --brep requires an analytic .step/.stp input:", path)
			return 2
		}
		tb := time.now()
		raw, rerr := os.read_entire_file_from_path(path, context.allocator)
		if rerr != nil {
			fmt.eprintln("error: read failed:", path, rerr)
			return 1
		}
		// p21.File borrows `raw` as zero-copy slices, so the buffer must outlive file_destroy:
		// this defer is registered first, so the later file_destroy defer runs before it (LIFO).
		defer delete(raw)
		f: p21.File
		perr := p21.parse(raw, &f, context.allocator)
		defer p21.file_destroy(&f)
		if perr.message != "" {
			fmt.eprintf("error: line %d: %s\n", perr.line, perr.message)
			return 1
		}
		rep := brep.analyze_step_brep_dfm(&f, pull_axis, context.allocator)
		defer brep.brep_dfm_report_destroy(&rep)
		bms := time.duration_milliseconds(time.since(tb))
		fmt.printf("DFM-BREP %s: ok=%v faces=%d (plane=%d cyl=%d cone=%d sphere=%d torus=%d bspline=%d swept=%d ratio=%.3f) holes=%d min_hole_mm=%.4f max_hole_mm=%.4f deep_holes=%d max_ld=%.2f min_fillet_mm=%.4f zero_draft=%d low_draft=%d min_cone_deg=%.2f best_pull=(%.0f,%.0f,%.0f) best_zero_draft=%d elapsed=%.2f ms\n",
			path, rep.ok, rep.faces_total, rep.faces_plane, rep.faces_cyl, rep.faces_cone, rep.faces_sphere,
			rep.faces_torus, rep.faces_bspline, rep.faces_swept, rep.bspline_ratio, rep.hole_count,
			rep.min_hole_diam_mm, rep.max_hole_diam_mm, rep.deep_hole_count, rep.max_hole_ld_ratio, rep.min_fillet_r_mm,
			rep.zero_draft_planes, rep.low_draft_planes, rep.min_cone_draft_deg,
			rep.best_pull_axis.x, rep.best_pull_axis.y, rep.best_pull_axis.z,
			rep.best_zero_draft_planes, bms)
		for fn in rep.findings {
			fmt.printf("  [%s] %s: %s (measured=%g limit=%g)\n",
				"ERROR" if fn.is_error else "WARN", fn.code, fn.message, fn.measured, fn.limit)
		}
		if has_svg {
			// SVG findings borrow `rep.findings` strings, so the report outlives the render call.
			svg_findings := make([]render.DFM_BRep_Finding_SVG, len(rep.findings), context.temp_allocator)
			for fn, idx in rep.findings {
				svg_findings[idx] = render.DFM_BRep_Finding_SVG{
					is_error = fn.is_error,
					code     = fn.code,
					measured = fn.measured,
					limit    = fn.limit,
					message  = fn.message,
				}
			}
			_, base := os.split_path(path)
			inp := render.DFM_BRep_Report_SVG_Input{
				part_name              = base,
				ok                     = rep.ok,
				pull_axis              = pull_axis,
				best_pull_axis         = rep.best_pull_axis,
				best_zero_draft_planes = rep.best_zero_draft_planes,
				faces_total            = rep.faces_total,
				faces_plane            = rep.faces_plane,
				faces_cyl              = rep.faces_cyl,
				faces_cone             = rep.faces_cone,
				faces_sphere           = rep.faces_sphere,
				faces_torus            = rep.faces_torus,
				faces_bspline          = rep.faces_bspline,
				faces_swept            = rep.faces_swept,
				bspline_ratio          = rep.bspline_ratio,
				hole_count             = rep.hole_count,
				min_hole_diam_mm       = rep.min_hole_diam_mm,
				max_hole_diam_mm       = rep.max_hole_diam_mm,
				min_fillet_r_mm        = rep.min_fillet_r_mm,
				zero_draft_planes      = rep.zero_draft_planes,
				low_draft_planes       = rep.low_draft_planes,
				min_cone_draft_deg     = rep.min_cone_draft_deg,
				elapsed_ms             = bms,
				findings               = svg_findings,
			}
			svg_txt := render.render_dfm_brep_report_svg(inp, context.allocator)
			defer delete(svg_txt)
			if werr := os.write_entire_file_from_string(svg_out, svg_txt); werr != nil {
				fmt.eprintln("error: B-rep DFM SVG export failed:", svg_out, werr)
				return 1
			}
			fmt.printf("Wrote B-rep DFM SVG: %s (%d bytes)\n", svg_out, len(svg_txt))
		}
		return 0 if rep.ok else 1
	}
	t0 := time.now()
	m, msg, ok := cli_load_mesh_any(path)
	if !ok {
		fmt.eprintln("error:", msg)
		return 1
	}
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)
	if use_v2 {
		thick := dfm.sample_wall_thickness_stats(&m, &b, dfm.DEFAULT_CONFIG.max_thickness_rays, context.allocator)
		defer delete(thick.samples, context.allocator)
		v1_rep, v1_metrics := dfm.check_v1_metrics(&m, &b, proc_kind)
		defer dfm.destroy_v1_report(&v1_rep)
		cfg := dfm.DEFAULT_V2_CONFIG
		if has_resin {
			cfg.resin = resin
		}
		if has_tech {
			cfg.tech = tech
		}
		if has_cavities {
			cfg.cavities = cavities
		}
		if has_nozzle {
			cfg.nozzle_mm = nozzle_mm
		}
		rep := dfm.check_v2(&m, &b, proc_kind, thick, v1_metrics, cfg)
		defer dfm.v2_report_destroy(&rep)
		ms := time.duration_milliseconds(time.since(t0))
		fmt.printf("DFM v2 [%v] %s: ok=%v tris=%d wt=%v clamp_tons=%.2f clamp_kn=%.1f pull_axis=(%.0f,%.0f,%.0f) undercut_mm2=%.2f cnc_setups=%d warp_diag_mm=%.2f wall_transition=%.2f elapsed=%.2f ms\n",
			rep.process, path, rep.ok, m.tri_count, m.watertight, rep.est_clamp_tons, rep.est_clamp_kn,
			rep.pull.best_axis[0], rep.pull.best_axis[1], rep.pull.best_axis[2],
			rep.pull.best_undercut_area_mm2, rep.cnc_setups_needed,
			rep.warp_diag_xy_mm, rep.wall_transition_ratio, ms)
		for f in rep.findings {
			fmt.printf("  [%s] %s: %s (measured=%g limit=%g)\n",
				dfm_severity_label(f.severity), f.code, f.message, f.measured, f.limit)
		}
		if has_svg {
			// Run all four v2 processes on the shared BVH, thickness stats, and v1 metrics so
			// the scorecard shows every process regardless of the selected --process.
			cnc_rep := dfm.check_v2(&m, &b, .CNC, thick, v1_metrics, cfg)
			defer dfm.v2_report_destroy(&cnc_rep)
			sheet_rep := dfm.check_v2(&m, &b, .Sheet, thick, v1_metrics, cfg)
			defer dfm.v2_report_destroy(&sheet_rep)
			molding_rep := dfm.check_v2(&m, &b, .Molding, thick, v1_metrics, cfg)
			defer dfm.v2_report_destroy(&molding_rep)
			printing_rep := dfm.check_v2(&m, &b, .Printing, thick, v1_metrics, cfg)
			defer dfm.v2_report_destroy(&printing_rep)
			v2_axis_label :: proc(pull: dfm.Pull_Axis_Result) -> string {
				switch pull.best_axis_index {
				case 0: return "+X"
				case 1: return "-X"
				case 2: return "+Y"
				case 3: return "-Y"
				case 4: return "+Z"
				case 5: return "-Z"
				}
				return "+Z"
			}
			v2_tech_label :: proc(t: dfm.V2_Print_Tech) -> string {
				switch t {
				case .FDM: return "fdm"
				case .SLA: return "sla"
				case .SLS: return "sls"
				case .MJF: return "mjf"
				case .PBF: return "pbf"
				}
				return "fdm"
			}
			// codes_buf points into a caller-owned fixed array so the returned slice stays
			// valid through render_dfm_v2_scorecard_svg.
			v2_summary :: proc(name: string, r: ^dfm.V2_Report, metric: string, codes_buf: []string) -> render.DFM_V2_Process_Summary {
				errors := 0
				warnings := 0
				for f in r.findings {
					switch f.severity {
					case .Error:   errors += 1
					case .Warning: warnings += 1
					case .Info:
					}
				}
				cn := 0
				for f in r.findings {
					if cn >= len(codes_buf) { break }
					if len(f.code) == 0 { continue }
					dup := false
					for j in 0 ..< cn {
						if codes_buf[j] == f.code { dup = true; break }
					}
					if !dup {
						codes_buf[cn] = f.code
						cn += 1
					}
				}
				return render.DFM_V2_Process_Summary{
					name     = name,
					ok       = r.ok,
					errors   = errors,
					warnings = warnings,
					metric   = metric,
					codes    = codes_buf[:cn],
				}
			}
			cnc_codes: [4]string
			sheet_codes: [4]string
			molding_codes: [4]string
			printing_codes: [4]string
			_, base := os.split_path(path)
			sc := render.DFM_V2_Scorecard_Input{
				part_name  = base,
				resin      = cfg.resin,
				tech       = v2_tech_label(cfg.tech),
				tri_count  = m.tri_count,
				volume_mm3 = rep.volume_mm3,
				cnc        = v2_summary("CNC", &cnc_rep, fmt.tprintf("SETUPS %d", cnc_rep.cnc_setups_needed), cnc_codes[:]),
				sheet      = v2_summary("SHEET", &sheet_rep, fmt.tprintf("THICK %.1f mm", f64(thick.med_mm)), sheet_codes[:]),
				molding    = v2_summary("MOLDING", &molding_rep, fmt.tprintf("CLAMP %.1f t (%s)", molding_rep.est_clamp_tons, v2_axis_label(molding_rep.pull)), molding_codes[:]),
				printing   = v2_summary("PRINTING", &printing_rep, fmt.tprintf("WARP %.0f mm", printing_rep.warp_diag_xy_mm), printing_codes[:]),
			}
			svg_txt := render.render_dfm_v2_scorecard_svg(sc)
			defer delete(svg_txt)
			if werr := os.write_entire_file_from_string(svg_out, svg_txt); werr != nil {
				fmt.eprintln("error: SVG scorecard export failed:", svg_out, werr)
				return 1
			}
			fmt.printf("  wrote SVG: %s\n", svg_out)
		}
		return 0 if rep.ok else 1
	}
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

cmd_batch_dfm :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad batch-dfm <file.stl> [--gpu] [--svg out.svg]"); return 2 }
	use_gpu := false
	svg_out := ""
	for i := 1; i < len(args); i += 1 {
		if args[i] == "--gpu" {
			use_gpu = true
		} else if args[i] == "--svg" && i + 1 < len(args) {
			i += 1
			svg_out = args[i]
		}
	}
	t0 := time.now()
	m, msg, ok := mesh.stl_load_file(args[0], context.allocator, true)
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)
	ar := dfm.check_all(&m, &b)
	defer dfm.all_reports_destroy(&ar)
	_, v1 := dfm.check_v1_metrics(&m, &b, .CNC, dfm.DEFAULT_CONFIG, dfm.DEFAULT_V1_CONFIG, context.temp_allocator)
	ms := time.duration_milliseconds(time.since(t0))
	fmt.printf("batch-dfm: %s (%d tris, wt=%v, vol=%.2f mm^3, %.1f ms)\n", args[0], m.tri_count, m.watertight, m.volume_mm3, ms)
	fmt.printf("  printing=%d molding=%d cnc=%d sheet=%d findings\n",
		len(ar.printing.findings), len(ar.molding.findings), len(ar.cnc.findings), len(ar.sheet.findings))
	fmt.printf("  metrics: sharp_concave=%d bends=%d sheet_thk=%.2f mm bed_area=%.1f mm^2 aspect=%.2f overhang_ratio=%.2f\n",
		v1.sharp_concave_edges, v1.bend_edge_count, v1.sheet_nominal_thickness_mm, v1.bed_contact_area_mm2, v1.bbox_aspect_ratio, v1.overhang_area_ratio)
	if use_gpu {
		if gs, gok := dfm.gpu_dfm_classify(&m); gok {
			fmt.printf("  gpu-dfm: overhang=%d (%.1f mm^2) zero_draft=%d bed=%d (%.1f mm^2) | %.2f ms\n",
				gs.overhang_tris, gs.overhang_area_mm2, gs.zero_draft_tris, gs.bed_contact_tris, gs.bed_area_mm2, gs.gpu_ms)
		} else {
			fmt.println("  gpu-dfm: unavailable")
		}
	}
	if svg_out != "" {
		card_status :: proc(r: ^dfm.Report) -> render.DFM_Scorecard_Status {
			for f in r.findings {
				if f.severity == .Error { return .Fail }
			}
			for f in r.findings {
				if f.severity == .Warning { return .Warn }
			}
			return .Pass
		}
		card_detail :: proc(r: ^dfm.Report) -> string {
			if len(r.findings) == 0 { return "No issues detected" }
			return r.findings[0].message
		}
		// Reuse wall-thickness stats already computed by dfm.check_all instead of
		// re-running the full ray-cast sweep.
		_, base := os.split_path(args[0])
		sc := render.DFM_Scorecard_Data{
			part_name        = base,
			tri_count        = m.tri_count,
			watertight       = m.watertight,
			volume_mm3       = m.volume_mm3,
			thickness_min_mm = f64(ar.printing.thickness_min_mm),
			thickness_med_mm = f64(ar.printing.thickness_med_mm),
			thickness_p95_mm = f64(ar.printing.thickness_p95_mm),
			overhang_ratio   = v1.overhang_area_ratio,
			bed_area_mm2     = v1.bed_contact_area_mm2,
			processes = {
				{name = "PRINTING", status = card_status(&ar.printing), finding_count = len(ar.printing.findings), detail = card_detail(&ar.printing)},
				{name = "MOLDING",  status = card_status(&ar.molding),  finding_count = len(ar.molding.findings),  detail = card_detail(&ar.molding)},
				{name = "CNC",      status = card_status(&ar.cnc),      finding_count = len(ar.cnc.findings),      detail = card_detail(&ar.cnc)},
				{name = "SHEET",    status = card_status(&ar.sheet),    finding_count = len(ar.sheet.findings),    detail = card_detail(&ar.sheet)},
			},
		}
		if !render.write_dfm_scorecard_svg(svg_out, sc) {
			fmt.eprintln("error: failed to write DFM scorecard SVG:", svg_out)
			return 1
		}
		fmt.printf("  wrote SVG: %s\n", svg_out)
	}
	return 0
}

cmd_enclosure :: proc(args: []string) -> int {
	if len(args) < 6 {
		fmt.eprintln("usage: hw_cad enclosure <w> <d> <h> <wall> <floor> <out.stl> [--corner R] [--standoff-r R] [--standoff-h H] [--bore-r R] [--inset M] [--segs N]")
		return 2
	}
	spec: brep.Enclosure_Spec
	if !plate_set_f64(args[0], "w", &spec.outer_w_mm) ||
	   !plate_set_f64(args[1], "d", &spec.outer_d_mm) ||
	   !plate_set_f64(args[2], "h", &spec.outer_h_mm) ||
	   !plate_set_f64(args[3], "wall", &spec.wall_mm) ||
	   !plate_set_f64(args[4], "floor", &spec.floor_mm) {
		return 2
	}
	out_path := args[5]
	for i := 6; i < len(args); i += 1 {
		switch args[i] {
		case "--corner":
			if i + 1 >= len(args) { fmt.eprintln("error: --corner requires a value"); return 2 }
			i += 1
			if !plate_set_f64(args[i], "--corner", &spec.corner_r_mm) { return 2 }
		case "--standoff-r":
			if i + 1 >= len(args) { fmt.eprintln("error: --standoff-r requires a value"); return 2 }
			i += 1
			if !plate_set_f64(args[i], "--standoff-r", &spec.standoff_r_mm) { return 2 }
		case "--standoff-h":
			if i + 1 >= len(args) { fmt.eprintln("error: --standoff-h requires a value"); return 2 }
			i += 1
			if !plate_set_f64(args[i], "--standoff-h", &spec.standoff_h_mm) { return 2 }
		case "--bore-r":
			if i + 1 >= len(args) { fmt.eprintln("error: --bore-r requires a value"); return 2 }
			i += 1
			if !plate_set_f64(args[i], "--bore-r", &spec.standoff_bore_r_mm) { return 2 }
		case "--inset":
			if i + 1 >= len(args) { fmt.eprintln("error: --inset requires a value"); return 2 }
			i += 1
			if !plate_set_f64(args[i], "--inset", &spec.standoff_inset_mm) { return 2 }
		case "--segs":
			if i + 1 >= len(args) { fmt.eprintln("error: --segs requires a value"); return 2 }
			i += 1
			if !plate_set_int(args[i], "--segs", &spec.segs) { return 2 }
		case:
			fmt.eprintln("error: unknown option:", args[i])
			return 2
		}
	}
	m, err_msg, ok := brep.make_enclosure_base_mesh(spec)
	if !ok { fmt.eprintln("error:", err_msg); return 1 }
	defer mesh.mesh_destroy(&m)
	buf := mesh.stl_encode_binary(&m, "hw_cad_enclosure", context.temp_allocator)
	if os.write_entire_file_from_bytes(out_path, buf) != nil {
		fmt.eprintln("error: failed to write STL:", out_path)
		return 1
	}
	fmt.printf("enclosure: %s | %.1fx%.1fx%.1f wall=%.2f floor=%.2f -> tris=%d wt=%v vol=%.2f mm^3\n",
		out_path, spec.outer_w_mm, spec.outer_d_mm, spec.outer_h_mm, spec.wall_mm, spec.floor_mm, m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

cmd_gt2_pulley :: proc(args: []string) -> int {
	if len(args) < 4 {
		fmt.eprintln("usage: hw_cad gt2-pulley <teeth> <belt_w> <bore_r> <out.stl> [--pitch P] [--flange-t T] [--flange-add A]")
		return 2
	}
	spec := brep.GT2_Pulley_Spec{pitch_mm = 2.0, tooth_depth_mm = 0.75, pts_per_tooth = 8}
	if !plate_set_int(args[0], "teeth", &spec.teeth) ||
	   !plate_set_f64(args[1], "belt_w", &spec.belt_width_mm) ||
	   !plate_set_f64(args[2], "bore_r", &spec.bore_r_mm) {
		return 2
	}
	out_path := args[3]
	for i := 4; i < len(args); i += 1 {
		switch args[i] {
		case "--pitch":
			if i + 1 >= len(args) { fmt.eprintln("error: --pitch requires a value"); return 2 }
			i += 1
			if !plate_set_f64(args[i], "--pitch", &spec.pitch_mm) { return 2 }
		case "--flange-t":
			if i + 1 >= len(args) { fmt.eprintln("error: --flange-t requires a value"); return 2 }
			i += 1
			if !plate_set_f64(args[i], "--flange-t", &spec.flange_t_mm) { return 2 }
		case "--flange-add":
			if i + 1 >= len(args) { fmt.eprintln("error: --flange-add requires a value"); return 2 }
			i += 1
			if !plate_set_f64(args[i], "--flange-add", &spec.flange_add_mm) { return 2 }
		case:
			fmt.eprintln("error: unknown option:", args[i])
			return 2
		}
	}
	m, err_msg, ok := brep.make_gt2_pulley_mesh(spec)
	if !ok { fmt.eprintln("error:", err_msg); return 1 }
	defer mesh.mesh_destroy(&m)
	buf := mesh.stl_encode_binary(&m, "hw_cad_gt2_pulley", context.temp_allocator)
	if os.write_entire_file_from_bytes(out_path, buf) != nil {
		fmt.eprintln("error: failed to write STL:", out_path)
		return 1
	}
	fmt.printf("gt2-pulley: %s | %dT pitch=%.2f w=%.2f bore_r=%.2f flange_t=%.2f -> tris=%d wt=%v vol=%.2f mm^3\n",
		out_path, spec.teeth, spec.pitch_mm, spec.belt_width_mm, spec.bore_r_mm, spec.flange_t_mm, m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

// sketch_svg_status_of maps the solver verdict onto the render sheet's own chip
// enum; the render layer deliberately knows nothing about `sketch2d`, so a
// solver-only status (`Invalid_Input`) degrades to `Inconsistent` (the sheet
// can never claim a sketch was solved when the system was rejected outright).
sketch_svg_status_of :: proc(status: sketch2d.Solver_Status) -> render.Sketch_SVG_Status {
	switch status {
	case .Solved:
		return .Solved
	case .Underconstrained:
		return .Underconstrained
	case .Overconstrained:
		return .Overconstrained
	case .Inconsistent, .Invalid_Input:
		return .Inconsistent
	}
	return .Inconsistent
}

// cmd_solve_sketch reads a line-oriented 2D constraint sketch, solves it with the
// LM solver and prints the verdict plus the solved configuration; `--svg` also
// renders the Swiss-Grid Dark constraint sheet.
// Wiring: os.read_entire_file_from_path -> sketch2d.parse_sketch_spec ->
// sketch2d.solver_solve -> render.write_sketch_svg.
cmd_solve_sketch :: proc(args: []string) -> int {
	if len(args) < 1 {
		fmt.eprintln("usage: hw_cad solve-sketch <spec.txt> [--svg out.svg] [--tol E] [--max-iters N]")
		return 2
	}
	spec_path := args[0]
	svg_path := ""
	opts := sketch2d.DEFAULT_SOLVER_OPTIONS
	for i := 1; i < len(args); i += 1 {
		switch args[i] {
		case "--svg":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --svg needs an output path")
				return 2
			}
			svg_path = args[i + 1]
			i += 1
		case "--tol":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --tol needs a residual tolerance, e.g. --tol 1e-8")
				return 2
			}
			if !plate_set_f64(args[i + 1], "--tol", &opts.tol) { return 2 }
			// `!(tol > 0)` alone lets +Inf through, so reject non-finite tolerances explicitly.
			if math.is_nan(opts.tol) || math.is_inf(opts.tol, 0) {
				fmt.eprintln("error: --tol must be a finite number, got", args[i + 1])
				return 2
			}
			i += 1
		case "--max-iters":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --max-iters needs an integer, e.g. --max-iters 80")
				return 2
			}
			if !plate_set_int(args[i + 1], "--max-iters", &opts.max_iters) { return 2 }
			i += 1
		case:
			fmt.eprintln("error: unknown solve-sketch option:", args[i])
			return 2
		}
	}
	if !(opts.tol > 0) {
		fmt.eprintln("error: --tol must be > 0")
		return 2
	}
	if opts.max_iters < 1 {
		fmt.eprintln("error: --max-iters must be >= 1")
		return 2
	}

	raw, rerr := os.read_entire_file_from_path(spec_path, context.allocator)
	if rerr != nil {
		fmt.eprintln("error: read failed:", spec_path, rerr)
		return 1
	}
	defer delete(raw)

	sys: sketch2d.Solver_System
	sketch2d.solver_init(&sys)
	defer sketch2d.solver_destroy(&sys)

	perr, pok := sketch2d.parse_sketch_spec(string(raw), &sys)
	if !pok {
		fmt.eprintf("error line %d: %s\n", perr.line, perr.message)
		// The parse error message is owned by the parser's allocator (`sys` may hold
		// entities built before the failing line, which solver_destroy already frees).
		if len(perr.message) > 0 { delete(perr.message) }
		return 1
	}

	res := sketch2d.solver_solve(&sys, opts)
	// res.err_msg is a solver-owned static literal (never allocator memory), so it
	// must not be deleted here.
	fmt.printf("solve-sketch: status=%v dof=%d residual=%.3e iters=%d points=%d lines=%d circles=%d\n",
		res.status, res.dof, res.residual_norm, res.iters, len(sys.points), len(sys.lines), len(sys.circles))
	for p, i in sys.points {
		if p.fixed {
			fmt.printf("  p[%d]: (%.6g, %.6g) fixed\n", i, p.x, p.y)
		} else {
			fmt.printf("  p[%d]: (%.6g, %.6g)\n", i, p.x, p.y)
		}
	}
	for c, i in sys.circles {
		fmt.printf("  c[%d]: center=p[%d] r=%.6g\n", i, c.center, c.radius)
	}
	if len(res.err_msg) > 0 {
		fmt.eprintln("note:", res.err_msg)
	}

	if len(svg_path) > 0 {
		points := make([]render.Sketch_SVG_Point, len(sys.points), context.temp_allocator)
		for p, i in sys.points {
			points[i] = render.Sketch_SVG_Point{x = p.x, y = p.y, fixed = p.fixed, label = fmt.tprintf("p%d", i)}
		}
		lines := make([]render.Sketch_SVG_Line, len(sys.lines), context.temp_allocator)
		for l, i in sys.lines {
			lines[i] = render.Sketch_SVG_Line{p0 = l.p0, p1 = l.p1}
		}
		circles := make([]render.Sketch_SVG_Circle, len(sys.circles), context.temp_allocator)
		for c, i in sys.circles {
			circles[i] = render.Sketch_SVG_Circle{center = c.center, radius = c.radius}
		}
		sheet := render.Sketch_SVG_Data {
			title         = "Constraint Sketch",
			status        = sketch_svg_status_of(res.status),
			dof           = res.dof,
			residual_norm = res.residual_norm,
			iters         = res.iters,
			points        = points[:],
			lines         = lines[:],
			circles       = circles[:],
		}
		if !render.write_sketch_svg(svg_path, sheet) {
			fmt.eprintln("error: SVG write failed:", svg_path)
			return 1
		}
		fmt.printf("  wrote SVG: %s\n", svg_path)
	}

	status_code := 0
	switch res.status {
	case .Solved:
	case .Underconstrained:
		fmt.eprintf("note: sketch is underconstrained — %d DOF remain\n", res.dof)
	case .Overconstrained:
		fmt.eprintln("error: sketch is overconstrained — constraints exceed the free variables")
		status_code = 1
	case .Inconsistent, .Invalid_Input:
		status_code = 1
	}
	return status_code
}

cmd_heal :: proc(args: []string) -> int {
	if len(args) < 1 {
		fmt.eprintln("usage: hw_cad heal <in.stl|in.obj|in.3mf> [out.stl] [--tol MM]")
		return 2
	}
	in_path := args[0]
	out_path := ""
	tol_mm := 0.05
	for i := 1; i < len(args); i += 1 {
		switch args[i] {
		case "--tol":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --tol needs a gap tolerance in mm, e.g. --tol 0.05")
				return 2
			}
			if !plate_set_f64(args[i + 1], "--tol", &tol_mm) { return 2 }
			i += 1
		case:
			// A flag must never be mistaken for the optional positional out path.
			if strings.has_prefix(args[i], "--") {
				fmt.eprintln("error: unknown heal option:", args[i])
				return 2
			}
			if out_path != "" {
				fmt.eprintln("error: unexpected extra argument:", args[i])
				return 2
			}
			out_path = args[i]
		}
	}
	if math.is_nan(tol_mm) || math.is_inf(tol_mm, 0) || !(tol_mm > 0) {
		fmt.eprintln("error: --tol must be a finite number > 0 mm")
		return 2
	}
	lower := strings.to_lower(in_path, context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	if strings.has_suffix(lower, ".obj") {
		m, msg, ok = mesh.obj_load_file(in_path, context.allocator, true)
	} else if strings.has_suffix(lower, ".3mf") {
		m, msg, ok = mesh.threemf_load_file(in_path, context.allocator, true)
	} else {
		m, msg, ok = mesh.stl_load_file(in_path, context.allocator, true)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	res, err_msg, hok := brep.heal_mesh_gaps(&m, tol_mm)
	if !hok { fmt.eprintln("error:", err_msg); return 1 }
	defer mesh.mesh_destroy(&res.mesh_data)
	fmt.printf("heal: %s (tol=%.4f mm) | open %d->%d | wt %v->%v | merged=%d slivers=%d | max_gap=%.4f mm | healed=%v\n",
		in_path, tol_mm, res.before.open_edges, res.after.open_edges,
		res.before.watertight, res.after.watertight, res.vertices_merged, res.dropped_slivers,
		res.before.max_gap_mm, res.healed)
	if out_path != "" {
		buf := mesh.stl_encode_binary(&res.mesh_data, "hw_cad_healed", context.temp_allocator)
		if os.write_entire_file_from_bytes(out_path, buf) != nil {
			fmt.eprintln("error: failed to write STL:", out_path)
			return 1
		}
		fmt.printf("  wrote STL: %s (%d tris)\n", out_path, res.mesh_data.tri_count)
	}
	return 0
}

// cli_load_mesh_any dispatches on the extension exactly like cmd_heal, so every mesh-taking
// subcommand accepts the same `.stl` / `.obj` / `.3mf` / `.step` / `.stp` inputs. STEP files are
// tessellated with the shared native reader. The caller owns the returned mesh.
cli_load_mesh_any :: proc(path: string) -> (m: mesh.Tri_Mesh, msg: string, ok: bool) {
	lower := strings.to_lower(path, context.temp_allocator)
	if strings.has_suffix(lower, ".obj") {
		return mesh.obj_load_file(path, context.allocator, true)
	}
	if strings.has_suffix(lower, ".3mf") {
		return mesh.threemf_load_file(path, context.allocator, true)
	}
	if strings.has_suffix(lower, ".step") || strings.has_suffix(lower, ".stp") {
		data, err := os.read_entire_file_from_path(path, context.allocator)
		if err != nil {
			return {}, fmt.tprintf("read failed: %v", err), false
		}
		defer delete(data)
		f: p21.File
		perr := p21.parse(data, &f)
		if perr.message != "" {
			return {}, fmt.tprintf("line %d: %s", perr.line, perr.message), false
		}
		defer p21.file_destroy(&f)
		tm, _, _, used_asm, ok_m := brep.tessellate_step_assembly(&f, 10)
		if !used_asm {
			tm, _, ok_m = brep.tessellate_step_file(&f, 10)
		}
		if !ok_m {
			return {}, "STEP produced 0 triangles", false
		}
		tm.watertight = mesh.mesh_check_watertight(&tm)
		return tm, "", true
	}
	return mesh.stl_load_file(path, context.allocator, true)
}

// dfm_severity_label prints finding severities in uppercase for the CLI summary.
dfm_severity_label :: proc(sev: dfm.Severity) -> string {
	switch sev {
	case .Info:
		return "INFO"
	case .Warning:
		return "WARNING"
	case .Error:
		return "ERROR"
	}
	return "INFO"
}

// split_parse_vec3 parses an "x,y,z" f64 triple. A rejected token names the offending argument,
// so a typo can never silently split on a zero vector or a wrong plane origin.
split_parse_vec3 :: proc(token, label: string) -> (v: [3]f64, ok: bool) {
	comps: [3]string
	n := 0
	start := 0
	for i in 0 ..= len(token) {
		if i < len(token) && token[i] != ',' {
			continue
		}
		if n >= 3 {
			fmt.eprintln("error:", label, "must be x,y,z, got", token)
			return {}, false
		}
		comps[n] = token[start:i]
		n += 1
		start = i + 1
	}
	if n != 3 {
		fmt.eprintln("error:", label, "must be x,y,z, got", token)
		return {}, false
	}
	for k in 0 ..< 3 {
		num, num_ok := strconv.parse_f64(strings.trim_space(comps[k]))
		if !num_ok {
			fmt.eprintln("error:", label, "component must be a number, got", comps[k])
			return {}, false
		}
		v[k] = num
	}
	return v, true
}

SPLIT_DEFAULT_EPS :: 1e-7

// reverse defaults mirror the MCP `cad_recognize_features` tool so CLI and MCP agree on which
// tessellated faces count as planar vs. smooth.
REVERSE_PLANAR_DEG :: 2.0
REVERSE_SMOOTH_DEG :: 30.0

cmd_split :: proc(args: []string) -> int {
	if len(args) < 1 {
		fmt.eprintln("usage: hw_cad split <in.stl|in.obj|in.3mf> --origin x,y,z --normal nx,ny,nz [--pos pos.stl] [--neg neg.stl] [--eps E]")
		return 2
	}
	in_path := args[0]
	origin := [3]f64{}
	normal := [3]f64{}
	pos_out := ""
	neg_out := ""
	eps := SPLIT_DEFAULT_EPS
	for i := 1; i < len(args); i += 1 {
		switch args[i] {
		case "--origin":
			if i + 1 >= len(args) { fmt.eprintln("error: --origin requires x,y,z"); return 2 }
			v, vok := split_parse_vec3(args[i + 1], "--origin")
			if !vok { return 2 }
			origin = v
			i += 1
		case "--normal":
			if i + 1 >= len(args) { fmt.eprintln("error: --normal requires nx,ny,nz"); return 2 }
			v, vok := split_parse_vec3(args[i + 1], "--normal")
			if !vok { return 2 }
			normal = v
			i += 1
		case "--pos":
			if i + 1 >= len(args) { fmt.eprintln("error: --pos requires a path"); return 2 }
			pos_out = args[i + 1]
			i += 1
		case "--neg":
			if i + 1 >= len(args) { fmt.eprintln("error: --neg requires a path"); return 2 }
			neg_out = args[i + 1]
			i += 1
		case "--eps":
			if i + 1 >= len(args) { fmt.eprintln("error: --eps requires a number"); return 2 }
			if !plate_set_f64(args[i + 1], "--eps", &eps) { return 2 }
			if math.is_nan(eps) || math.is_inf(eps, 0) || !(eps > 0) {
				fmt.eprintln("error: --eps must be a finite number > 0, got", args[i + 1])
				return 2
			}
			i += 1
		case:
			fmt.eprintln("error: unknown option:", args[i])
			return 2
		}
	}
	if normal == ([3]f64{}) {
		fmt.eprintln("error: --normal nx,ny,nz is required (a zero normal has no plane)")
		return 2
	}
	m, msg, lok := cli_load_mesh_any(in_path)
	if !lok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)

	res, sok := brep.split_mesh_by_plane(&m, origin, normal, eps)
	if !sok {
		fmt.eprintln("error: plane split failed: empty mesh, degenerate normal, or non-finite plane")
		return 1
	}
	defer brep.plane_split_result_destroy(&res)

	fmt.printf("split: cut_area=%.3f mm^2 cut_segs=%d cap_loops=%d | pos: tris=%d wt=%v vol=%.3f | neg: tris=%d wt=%v vol=%.3f\n",
		res.cut_area, res.cut_segs, res.cap_loops,
		res.pos.tri_count, res.pos.watertight, res.pos.volume_mm3,
		res.neg.tri_count, res.neg.watertight, res.neg.volume_mm3)

	if len(pos_out) > 0 {
		buf := mesh.stl_encode_binary(&res.pos, "hw_cad_split_pos", context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(pos_out, buf); werr != nil {
			fmt.eprintln("error: failed to write pos STL:", pos_out)
			return 1
		}
		fmt.printf("  wrote pos STL: %s (%d tris)\n", pos_out, res.pos.tri_count)
	}
	if len(neg_out) > 0 {
		buf := mesh.stl_encode_binary(&res.neg, "hw_cad_split_neg", context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(neg_out, buf); werr != nil {
			fmt.eprintln("error: failed to write neg STL:", neg_out)
			return 1
		}
		fmt.printf("  wrote neg STL: %s (%d tris)\n", neg_out, res.neg.tri_count)
	}
	return 0
}

cmd_reverse :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad reverse <in.stl|in.obj|in.3mf> <out.hwcad> [--name N] [--pad MM] [--no-params]")
		return 2
	}
	in_path := args[0]
	out_path := args[1]
	opts := brep.Reverse_HWCAD_Options{emit_params = true}
	for i := 2; i < len(args); i += 1 {
		switch args[i] {
		case "--name":
			if i + 1 >= len(args) { fmt.eprintln("error: --name requires a value"); return 2 }
			opts.doc_name = args[i + 1]
			i += 1
		case "--pad":
			if i + 1 >= len(args) { fmt.eprintln("error: --pad requires a number"); return 2 }
			if !plate_set_f64(args[i + 1], "--pad", &opts.stock_pad_mm) { return 2 }
			// Reject bad stock padding instead of letting the reverse step silently clamp it to 0.
			if math.is_nan(opts.stock_pad_mm) || math.is_inf(opts.stock_pad_mm, 0) || opts.stock_pad_mm < 0 {
				fmt.eprintln("error: --pad must be a finite number >= 0 mm, got", args[i + 1])
				return 2
			}
			i += 1
		case "--no-params":
			opts.emit_params = false
		case:
			fmt.eprintln("error: unknown option:", args[i])
			return 2
		}
	}

	m, msg, lok := cli_load_mesh_any(in_path)
	if !lok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)

	fr := brep.recognize_mesh_features(&m, REVERSE_PLANAR_DEG, REVERSE_SMOOTH_DEG, context.allocator)
	defer brep.feature_recognition_destroy(&fr)

	text, holes, rok := brep.reverse_features_to_hwcad(&m, &fr, opts, context.allocator)
	if !rok {
		fmt.eprintln("error: reverse failed: empty mesh or unusable (degenerate) bounding box")
		return 1
	}
	defer delete(text)

	if werr := os.write_entire_file_from_string(out_path, text); werr != nil {
		fmt.eprintln("error: failed to write:", out_path)
		return 1
	}
	fmt.printf("reverse: %s (holes=%d, features=%d, bytes=%d)\n", out_path, holes, len(fr.features), len(text))
	return 0
}

cmd_step_to_stl :: proc(args: []string) -> int {
	if len(args) < 2 { fmt.eprintln("usage: hw_cad step-to-stl <in.step> <out.stl> [--res N]"); return 2 }
	res := 10
	for i := 2; i + 1 < len(args); i += 1 {
		if args[i] == "--res" {
			res, _ = strconv.parse_int(args[i + 1])
			i += 1
		}
	}
	t0 := time.now()
	data, err := os.read_entire_file_from_path(args[0], context.allocator)
	if err != nil { fmt.eprintln("error: read failed:", err); return 1 }
	defer delete(data)
	f: p21.File
	perr := p21.parse(data, &f)
	if perr.message != "" { fmt.eprintf("error: line %d: %s\n", perr.line, perr.message); return 1 }
	defer p21.file_destroy(&f)

	m, stats, inst, used_asm, ok_m := brep.tessellate_step_assembly(&f, max(res, 6))
	if !used_asm {
		m, stats, ok_m = brep.tessellate_step_file(&f, max(res, 6))
	}
	if !ok_m { fmt.eprintln("error: STEP produced 0 triangles"); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[1], bin); werr != nil {
		fmt.eprintln("error: write failed:", werr)
		return 1
	}
	ms := time.duration_milliseconds(time.since(t0))
	fmt.printf("Wrote %s: %d tris | %d/%d unique faces | %d asm inst | %.1f ms\n",
		args[1], m.tri_count, stats.faces_total - stats.faces_skipped, stats.faces_total, inst, ms)
	return 0
}

cmd_nurbs_info :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad nurbs-info <file.step>"); return 2 }
	data, err := os.read_entire_file_from_path(args[0], context.allocator)
	if err != nil { fmt.eprintln("error: read failed:", err); return 1 }
	defer delete(data)
	f: p21.File
	perr := p21.parse(data, &f)
	if perr.message != "" { fmt.eprintf("error: line %d: %s\n", perr.line, perr.message); return 1 }
	defer p21.file_destroy(&f)
	sum := step_brep.summarize(&f)
	s_ok, s_fail, s_rat, s_maxd := 0, 0, 0, 0
	c_ok, c_fail, c_rat, c_maxd := 0, 0, 0, 0
	for &ent in f.entities {
		has_s := (!ent.is_complex && ent.type_name == "B_SPLINE_SURFACE_WITH_KNOTS")
		has_c := (!ent.is_complex && ent.type_name == "B_SPLINE_CURVE_WITH_KNOTS")
		if ent.is_complex {
			for i := u32(0); i < ent.parts.count; i += 1 {
				tn := f.complex_parts[ent.parts.offset + i].type_name
				if tn == "B_SPLINE_SURFACE_WITH_KNOTS" { has_s = true }
				if tn == "B_SPLINE_CURVE_WITH_KNOTS" { has_c = true }
			}
		}
		if has_s {
			s, _, ok_s := step_brep.extract_bspline_surface(&f, &ent, sum.length_scale_mm, context.temp_allocator)
			if ok_s {
				s_ok += 1
				if len(s.weights) > 0 { s_rat += 1 }
				s_maxd = max(s_maxd, max(s.deg_u, s.deg_v))
				nurbs.surface_destroy(&s)
			} else { s_fail += 1 }
		}
		if has_c {
			c, _, ok_c := step_brep.extract_bspline_curve(&f, &ent, sum.length_scale_mm, context.temp_allocator)
			if ok_c {
				c_ok += 1
				if len(c.weights) > 0 { c_rat += 1 }
				c_maxd = max(c_maxd, c.degree)
				nurbs.curve_destroy(&c)
			} else { c_fail += 1 }
		}
	}
	fmt.printf("NURBS: %s\n", args[0])
	fmt.printf("  surfaces: ok=%d fail=%d rational=%d max_deg=%d\n", s_ok, s_fail, s_rat, s_maxd)
	fmt.printf("  curves:   ok=%d fail=%d rational=%d max_deg=%d\n", c_ok, c_fail, c_rat, c_maxd)
	return 0
}

cmd_pmi :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad pmi <file.step>"); return 2 }
	data, err := os.read_entire_file_from_path(args[0], context.allocator)
	if err != nil { fmt.eprintln("error: read failed:", err); return 1 }
	defer delete(data)
	f: p21.File
	perr := p21.parse(data, &f)
	if perr.message != "" { fmt.eprintf("error: line %d: %s\n", perr.line, perr.message); return 1 }
	defer p21.file_destroy(&f)
	sum := step_brep.summarize(&f)
	ps := step_brep.extract_pmi_summary(&f, sum.length_scale_mm)
	defer step_brep.pmi_summary_destroy(&ps)
	fmt.printf("PMI: %s (scale_mm=%g)\n", args[0], sum.length_scale_mm)
	fmt.printf("  total=%d gdt=%d dim=%d datums=%d tightest_mm=%.4f\n",
		len(ps.entries), ps.gdt_count, ps.dim_count, ps.datum_count, ps.tightest_mm)
	for i := 0; i < len(ps.entries) && i < 12; i += 1 {
		e := ps.entries[i]
		if e.has_value {
			fmt.printf("  #%d %v %q = %.4f mm\n", e.entity_id, e.kind, e.name, e.value_mm)
		} else {
			fmt.printf("  #%d %v %q\n", e.entity_id, e.kind, e.name)
		}
	}
	return 0
}

cmd_asm_tree :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad asm-tree <file.step> [--limit N]"); return 2 }
	limit := 50
	for i := 1; i + 1 < len(args); i += 1 {
		if args[i] == "--limit" {
			limit, _ = strconv.parse_int(args[i + 1])
			i += 1
		}
	}
	data, err := os.read_entire_file_from_path(args[0], context.allocator)
	if err != nil { fmt.eprintln("error: read failed:", err); return 1 }
	defer delete(data)
	f: p21.File
	perr := p21.parse(data, &f)
	if perr.message != "" { fmt.eprintf("error: line %d: %s\n", perr.line, perr.message); return 1 }
	defer p21.file_destroy(&f)
	insts := step_brep.extract_assembly_transforms(&f, 1.0, context.temp_allocator)
	fmt.printf("Assembly occurrences: %d (showing up to %d)\n", len(insts), limit)
	for i := 0; i < len(insts) && i < limit; i += 1 {
		fmt.printf("  #%d %q relating=#%d related=#%d\n", insts[i].occ_id, insts[i].name, insts[i].relating_pd, insts[i].related_pd)
	}
	return 0
}

cmd_slice :: proc(args: []string) -> int {
	if len(args) < 1 {
		fmt.eprintln("usage: hw_cad slice <in.stl|in.obj|in.3mf> --z MM [--dxf out.dxf] [--svg out.svg] [--gcode out.nc [--depth MM] [--step MM] [--feed-xy F] [--feed-z F] [--rpm R] [--safe-z Z]] | --layer-height MM")
		return 2
	}
	has_z := false
	z_mm := 0.0
	layer_h := 0.0
	dxf_out := ""
	svg_out := ""
	gcode_out := ""
	gcode_opts := brep.DEFAULT_GCODE_OPTIONS
	for i := 1; i < len(args); i += 1 {
		flag := args[i]
		if i + 1 >= len(args) {
			fmt.eprintln("error: unknown or incomplete slice option:", flag)
			return 2
		}
		switch flag {
		case "--z":
			if !plate_set_f64(args[i + 1], "--z", &z_mm) { return 2 }
			has_z = true
			i += 1
		case "--layer-height":
			if !plate_set_f64(args[i + 1], "--layer-height", &layer_h) { return 2 }
			i += 1
		case "--dxf":          dxf_out = args[i + 1]; i += 1
		case "--svg":          svg_out = args[i + 1]; i += 1
		case "--gcode":        gcode_out = args[i + 1]; i += 1
		case "--depth":
			if !plate_set_f64(args[i + 1], "--depth", &gcode_opts.cut_depth_mm) { return 2 }
			i += 1
		case "--step":
			if !plate_set_f64(args[i + 1], "--step", &gcode_opts.step_down_mm) { return 2 }
			i += 1
		case "--feed-xy":
			if !plate_set_f64(args[i + 1], "--feed-xy", &gcode_opts.feed_xy_mmpm) { return 2 }
			i += 1
		case "--feed-z":
			if !plate_set_f64(args[i + 1], "--feed-z", &gcode_opts.feed_z_mmpm) { return 2 }
			i += 1
		case "--safe-z":
			if !plate_set_f64(args[i + 1], "--safe-z", &gcode_opts.safe_z_mm) { return 2 }
			i += 1
		case "--rpm":
			if !plate_set_int(args[i + 1], "--rpm", &gcode_opts.spindle_rpm) { return 2 }
			i += 1
		case:
			fmt.eprintln("error: unknown slice option:", flag)
			return 2
		}
	}
	if layer_h > 0 && (len(dxf_out) > 0 || len(svg_out) > 0 || len(gcode_out) > 0) {
		fmt.eprintln("error: --layer-height cannot be combined with --dxf/--svg/--gcode (use a single --z plane)")
		return 2
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	switch {
	case strings.has_suffix(lower, ".obj"): m, msg, ok = mesh.obj_load_file(args[0], context.allocator, false)
	case strings.has_suffix(lower, ".3mf"): m, msg, ok = mesh.threemf_load_file(args[0], context.allocator, false)
	case:                                   m, msg, ok = mesh.stl_load_file(args[0], context.allocator, false)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	if layer_h > 0 {
		layers := brep.slice_stack_z(&m, layer_h)
		defer {
			for &sr in layers { brep.slice_result_destroy(&sr) }
			delete(layers)
		}
		max_area := 0.0
		for &sr in layers {
			if sr.area_mm2 > max_area { max_area = sr.area_mm2 }
		}
		fmt.printf("slice-stack: %s -> %d layers at %.3f mm (max_area=%.2f mm^2)\n", args[0], len(layers), layer_h, max_area)
		return 0
	}
	if !has_z { z_mm = f64(m.bounds_min[2] + m.bounds_max[2]) * 0.5 }
	sr, sok := brep.slice_mesh_z(&m, z_mm)
	if !sok { fmt.eprintln("error: plane did not intersect mesh"); return 1 }
	defer brep.slice_result_destroy(&sr)
	fmt.printf("slice: %s at z=%.3f mm -> %d loops, area=%.3f mm^2\n", args[0], z_mm, len(sr.loops), sr.area_mm2)
	if len(dxf_out) > 0 {
		dxf := sketch2d.export_dxf_ascii(sr.loops, "SLICE", true)
		defer delete(dxf)
		if werr := os.write_entire_file_from_string(dxf_out, dxf); werr != nil { fmt.eprintln("error:", werr); return 1 }
		fmt.printf("  wrote DXF: %s\n", dxf_out)
	}
	if len(svg_out) > 0 {
		opts := render.DEFAULT_SECTION_SVG_OPTIONS
		_, base := os.split_path(args[0])
		opts.title = base
		opts.z_mm = z_mm
		if !render.write_section_svg_file(svg_out, sr.loops, opts) { fmt.eprintln("error: SVG section write failed"); return 1 }
		fmt.printf("  wrote SVG: %s\n", svg_out)
	}
	if len(gcode_out) > 0 {
		_, base := os.split_path(args[0])
		gcode_opts.program_name = base
		gcode, gerr, gok := brep.emit_contour_gcode(sr.loops, gcode_opts)
		if !gok { fmt.eprintln("error:", gerr); return 1 }
		defer delete(gcode)
		if werr := os.write_entire_file_from_string(gcode_out, gcode); werr != nil { fmt.eprintln("error:", werr); return 1 }
		fmt.printf("  wrote G-code: %s (%d bytes, depth=%.3f mm, step=%.3f mm)\n", gcode_out, len(gcode), gcode_opts.cut_depth_mm, gcode_opts.step_down_mm)
	}
	return 0
}

cmd_drawing :: proc(args: []string) -> int {
	if len(args) < 2 { fmt.eprintln("usage: hw_cad drawing <in.stl|in.obj> <out.svg> [--title T] [--part P]"); return 2 }
	opts := render.DEFAULT_DRAWING_OPTIONS
	for i := 2; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--title": opts.title = args[i + 1]; i += 1
		case "--part":  opts.part_number = args[i + 1]; i += 1
		}
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	if strings.has_suffix(lower, ".obj") {
		m, msg, ok = mesh.obj_load_file(args[0], context.allocator, true)
	} else {
		m, msg, ok = mesh.stl_load_file(args[0], context.allocator, true)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)
	if !render.write_engineering_drawing_svg(args[1], &m, &b, opts) {
		fmt.eprintln("error: SVG drawing export failed")
		return 1
	}
	fmt.printf("Wrote drawing: %s (%d tris, %.1fx%.1f mm sheet)\n", args[1], m.tri_count, opts.width_mm, opts.height_mm)
	return 0
}

cmd_mass :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad mass <in.stl|in.obj> [--material pla|petg|abs|pa12|al6061|steel|brass|ti]"); return 2 }
	preset := mesh.Material_Preset.PLA
	for i := 1; i + 1 < len(args); i += 1 {
		if args[i] == "--material" {
			switch strings.to_lower(args[i + 1], context.temp_allocator) {
			case "pla":    preset = .PLA
			case "petg":   preset = .PETG
			case "abs":    preset = .ABS
			case "pa12":   preset = .PA12
			case "al6061": preset = .Al6061
			case "steel":  preset = .Steel_304
			case "brass":  preset = .Brass
			case "ti":     preset = .Ti6Al4V
			case: fmt.eprintln("error: unknown material:", args[i + 1]); return 2
			}
			i += 1
		}
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	if strings.has_suffix(lower, ".obj") {
		m, msg, ok = mesh.obj_load_file(args[0], context.allocator, true)
	} else {
		m, msg, ok = mesh.stl_load_file(args[0], context.allocator, true)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	mp := mesh.compute_mass_properties(&m)
	est := mesh.estimate_material(mp, preset)
	info := mesh.material_info(preset)
	fmt.printf("mass: %s (material=%s, rho=%.2f g/cm^3)\n", args[0], info.name, info.density_g_cm3)
	fmt.printf("  vol=%.3f mm^3  area=%.3f mm^2  mass=%.2f g (%.4f kg)  est_cost=$%.2f\n",
		mp.volume_mm3, mp.surface_area_mm2, est.mass_g, est.mass_kg, est.est_cost_usd)
	fmt.printf("  centroid=(%.3f, %.3f, %.3f) mm\n", mp.centroid_mm[0], mp.centroid_mm[1], mp.centroid_mm[2])
	fmt.printf("  I_com (g*mm^2): Ixx=%.2f Iyy=%.2f Izz=%.2f\n", est.inertia_g_mm2[0][0], est.inertia_g_mm2[1][1], est.inertia_g_mm2[2][2])
	return 0
}

cmd_repair :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad repair <in.stl|in.obj> [out.stl]"); return 2 }
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	if strings.has_suffix(lower, ".obj") {
		m, msg, ok = mesh.obj_load_file(args[0], context.allocator, true)
	} else {
		m, msg, ok = mesh.stl_load_file(args[0], context.allocator, true)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	topo := mesh.mesh_analyze_topology(&m)
	fmt.printf("topology: %s\n", args[0])
	fmt.printf("  V=%d E=%d F=%d euler=%d components=%d closed_manifold=%v\n",
		topo.vertex_count, topo.unique_edge_count, topo.face_count, topo.euler_chi, topo.components, topo.is_closed_manifold)
	fmt.printf("  boundary_edges=%d non_manifold_edges=%d degenerate_tris=%d vol=%.3f mm^3\n",
		topo.boundary_edges, topo.non_manifold_edges, topo.degenerate_tris, m.volume_mm3)
	if len(args) >= 2 {
		w := mesh.mesh_weld_vertices(&m)
		defer mesh.mesh_destroy(&w)
		flipped := mesh.mesh_ensure_outward_winding(&w)
		bin := mesh.stl_encode_binary(&w)
		defer delete(bin)
		if strings.has_prefix(args[1], "--") {
			fmt.eprintln("error: repair does not accept option:", args[1])
			return 2
		}
		if werr := os.write_entire_file_from_bytes(args[1], bin); werr != nil {
			fmt.eprintln("error: write failed:", werr)
			return 1
		}
		fmt.printf("wrote repaired %s: verts=%d tris=%d wt=%v flipped=%v vol=%.3f mm^3\n",
			args[1], len(w.vx), w.tri_count, w.watertight, flipped, w.volume_mm3)
	}
	return 0
}

cmd_csg :: proc(args: []string) -> int {
	if len(args) < 4 {
		fmt.eprintln("usage: hw_cad csg <union|subtract|intersect> <a.stl> <b.stl> <out.stl> [--bvh] [--eps E]")
		return 2
	}
	op: brep.CSG_Op
	switch args[0] {
	case "union":     op = .Union
	case "subtract":  op = .Subtract
	case "intersect": op = .Intersect
	case: fmt.eprintln("error: unknown csg op:", args[0]); return 2
	}
	use_bvh := false
	eps := 1e-7
	for i := 4; i < len(args); i += 1 {
		switch args[i] {
		case "--bvh":
			use_bvh = true
		case "--eps":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --eps needs a number, e.g. --eps 1e-7")
				return 2
			}
			v, vok := strconv.parse_f64(args[i + 1])
			if !vok || math.is_nan(v) || math.is_inf(v, 0) || !(v > 0) {
				fmt.eprintln("error: --eps must be a finite number > 0, got", args[i + 1])
				return 2
			}
			eps = v
			i += 1
		case:
			fmt.eprintln("error: unknown csg option:", args[i])
			return 2
		}
	}
	t0 := time.now()
	ma, msga, oka := mesh.stl_load_file(args[1], context.allocator, false)
	if !oka { fmt.eprintln("error:", msga); return 1 }
	defer mesh.mesh_destroy(&ma)
	mb, msgb, okb := mesh.stl_load_file(args[2], context.allocator, false)
	if !okb { fmt.eprintln("error:", msgb); return 1 }
	defer mesh.mesh_destroy(&mb)

	res: mesh.Tri_Mesh
	if use_bvh {
		bvh_ok: bool
		res, bvh_ok = brep.bvh_csg_boolean(&ma, &mb, op, eps)
		if !bvh_ok {
			fmt.eprintln("error: bvh_csg_boolean returned empty mesh")
			mesh.mesh_destroy(&res)
			return 1
		}
	} else {
		err: ir.Eval_Error
		res, err = brep.csg_boolean_mesh(&ma, &mb, op)
		if err.kind != .None { fmt.eprintln("error:", err.message); return 1 }
	}
	defer mesh.mesh_destroy(&res)
	bin := mesh.stl_encode_binary(&res)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[3], bin); werr != nil {
		fmt.eprintln("error: write failed:", werr)
		return 1
	}
	ms := time.duration_milliseconds(time.since(t0))
	engine := "bvh" if use_bvh else "bsp"
	fmt.printf("csg[%s] %s -> %s: tris=%d wt=%v vol=%.3f mm^3 (%.1f ms)\n",
		engine, args[0], args[3], res.tri_count, res.watertight, res.volume_mm3, ms)
	return 0
}

cmd_gear :: proc(args: []string) -> int {
	if len(args) < 5 { fmt.eprintln("usage: hw_cad gear <teeth> <module_mm> <width_mm> <bore_r_mm> <out.stl>"); return 2 }
	teeth, _ := strconv.parse_int(args[0])
	mod_mm, _ := strconv.parse_f64(args[1])
	width_mm, _ := strconv.parse_f64(args[2])
	bore_r, _ := strconv.parse_f64(args[3])
	doc: ir.Document
	ir.document_init(&doc, "gear")
	defer ir.document_destroy(&doc)
	m, _, err := brep.make_involute_spur_gear_mesh(&doc, "spur_gear", teeth, mod_mm, width_mm, 20.0, bore_r)
	if err.kind != .None { fmt.eprintln("error:", err.message); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[4], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("Wrote gear %s: Z=%d m=%.2f w=%.2f tris=%d wt=%v vol=%.2f mm^3\n", args[4], teeth, mod_mm, width_mm, m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

cmd_thread :: proc(args: []string) -> int {
	if len(args) < 4 { fmt.eprintln("usage: hw_cad thread <major_d_mm> <pitch_mm> <length_mm> <out.stl> [--segs N]"); return 2 }
	major_d, _ := strconv.parse_f64(args[0])
	pitch, _ := strconv.parse_f64(args[1])
	length, _ := strconv.parse_f64(args[2])
	segs := 32
	for i := 4; i + 1 < len(args); i += 1 {
		if args[i] == "--segs" {
			v, _ := strconv.parse_int(args[i + 1])
			segs = v
			i += 1
		}
	}
	doc: ir.Document
	ir.document_init(&doc, "thread")
	defer ir.document_destroy(&doc)
	m, _, err := brep.make_threaded_shaft_mesh(&doc, "threaded_shaft", major_d, pitch, length, segs)
	if err.kind != .None { fmt.eprintln("error:", err.message); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[3], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("Wrote thread %s: D=%.2f P=%.2f L=%.2f segs=%d tris=%d wt=%v vol=%.2f mm^3\n", args[3], major_d, pitch, length, segs, m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

cmd_voxelize :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad voxelize <in.stl|in.obj> [--pitch MM] [--max-dim N] [--supports] [--out out.stl]"); return 2 }
	pitch: f32 = 1.0
	max_dim := 96
	include_supports := false
	out_path := ""
	for i := 1; i < len(args); i += 1 {
		switch args[i] {
		case "--pitch":
			if i + 1 < len(args) { v, _ := strconv.parse_f32(args[i + 1]); pitch = v; i += 1 }
		case "--max-dim":
			if i + 1 < len(args) { v, _ := strconv.parse_int(args[i + 1]); max_dim = v; i += 1 }
		case "--supports":
			include_supports = true
		case "--out":
			if i + 1 < len(args) { out_path = args[i + 1]; i += 1 }
		}
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	if strings.has_suffix(lower, ".obj") {
		m, msg, ok = mesh.obj_load_file(args[0], context.allocator, false)
	} else {
		m, msg, ok = mesh.stl_load_file(args[0], context.allocator, false)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)
	vg, vok := mesh.voxelize_solid_bvh(&m, &b, pitch, max_dim)
	if !vok { fmt.eprintln("error: voxelization failed (empty mesh or invalid pitch/max-dim)"); return 1 }
	defer mesh.voxel_grid_destroy(&vg)
	sup_vol := mesh.voxel_mark_fdm_supports(&vg)
	p := f64(vg.pitch_mm)
	solid_vol := f64(vg.solid_count) * p * p * p
	fmt.printf("voxelize: %s -> %dx%dx%d grid (pitch=%.3f mm) solid=%d (%.1f mm^3) support=%d (%.1f mm^3)\n",
		args[0], vg.nx, vg.ny, vg.nz, vg.pitch_mm, vg.solid_count, solid_vol, vg.support_count, sup_vol)
	if len(out_path) > 0 {
		vm := mesh.voxel_to_mesh(&vg, include_supports)
		defer mesh.mesh_destroy(&vm)
		bin := mesh.stl_encode_binary(&vm)
		defer delete(bin)
		if werr := os.write_entire_file_from_bytes(out_path, bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
		fmt.printf("  wrote STL: %s (%d tris, wt=%v)\n", out_path, vm.tri_count, vm.watertight)
	}
	return 0
}

cmd_simplify :: proc(args: []string) -> int {
	if len(args) < 2 { fmt.eprintln("usage: hw_cad simplify <in.stl|in.obj|in.3mf> <out.stl> [--target N] [--cell MM]"); return 2 }
	target := 0
	cell: f32 = 0
	for i := 2; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--target": v, _ := strconv.parse_int(args[i + 1]); target = v; i += 1
		case "--cell":   v, _ := strconv.parse_f32(args[i + 1]); cell = v; i += 1
		}
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	switch {
	case strings.has_suffix(lower, ".obj"): m, msg, ok = mesh.obj_load_file(args[0], context.allocator, false)
	case strings.has_suffix(lower, ".3mf"): m, msg, ok = mesh.threemf_load_file(args[0], context.allocator, false)
	case:                                   m, msg, ok = mesh.stl_load_file(args[0], context.allocator, false)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)

	sr: mesh.Simplify_Result
	sok := false
	if cell > 0 {
		sr, sok = mesh.mesh_simplify_cluster(&m, cell)
	} else if target > 0 {
		sr, sok = mesh.mesh_simplify_target(&m, target)
	} else {
		sr, sok = mesh.mesh_simplify_target(&m, max(m.tri_count / 4, 100))
	}
	if !sok { fmt.eprintln("error: simplify failed (check cell size / target count)"); return 1 }
	defer mesh.mesh_destroy(&sr.mesh)
	bin := mesh.stl_encode_binary(&sr.mesh)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[1], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("simplify: %s -> %s (%d -> %d tris, %.1f%%, cell=%.3f mm)\n",
		args[0], args[1], sr.src_tris, sr.dst_tris, sr.reduction_ratio * 100.0, sr.cell_mm)
	return 0
}

cmd_print_est :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad print-est <in.stl|in.obj|in.3mf> [--layer-height MM] [--infill R] [--perimeters N] [--gcode out.gcode]"); return 2 }
	cfg := brep.DEFAULT_TOOLPATH_CONFIG
	gcode_out := ""
	for i := 1; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--layer-height": v, _ := strconv.parse_f64(args[i + 1]); cfg.layer_height_mm = v; i += 1
		case "--infill":       v, _ := strconv.parse_f64(args[i + 1]); cfg.infill_ratio = v; i += 1
		case "--perimeters":   v, _ := strconv.parse_int(args[i + 1]); cfg.perimeters = v; i += 1
		case "--gcode":        gcode_out = args[i + 1]; i += 1
		}
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	switch {
	case strings.has_suffix(lower, ".obj"): m, msg, ok = mesh.obj_load_file(args[0], context.allocator, false)
	case strings.has_suffix(lower, ".3mf"): m, msg, ok = mesh.threemf_load_file(args[0], context.allocator, false)
	case:                                   m, msg, ok = mesh.stl_load_file(args[0], context.allocator, false)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)

	if len(gcode_out) > 0 {
		gcode, st, gok := brep.toolpath_emit_gcode(&m, cfg)
		if !gok { fmt.eprintln("error: toolpath generation failed"); return 1 }
		defer delete(gcode)
		if werr := os.write_entire_file_from_string(gcode_out, gcode); werr != nil { fmt.eprintln("error:", werr); return 1 }
		fmt.printf("print-est: %s | layers=%d perim=%.1f mm infill=%.1f mm travel=%.1f mm | fil=%.1f mm (%.2f g) | time=%.1f s (%.1f min)\n",
			args[0], st.layer_count, st.perimeter_len_mm, st.infill_len_mm, st.travel_len_mm,
			st.filament_len_mm, st.filament_mass_g, st.estimated_time_s, st.estimated_time_s / 60.0)
		fmt.printf("  wrote G-code: %s (%d bytes)\n", gcode_out, len(gcode))
	} else {
		st, gok := brep.toolpath_estimate(&m, cfg)
		if !gok { fmt.eprintln("error: toolpath estimate failed"); return 1 }
		fmt.printf("print-est: %s | layers=%d perim=%.1f mm infill=%.1f mm travel=%.1f mm | fil=%.1f mm (%.2f g) | time=%.1f s (%.1f min)\n",
			args[0], st.layer_count, st.perimeter_len_mm, st.infill_len_mm, st.travel_len_mm,
			st.filament_len_mm, st.filament_mass_g, st.estimated_time_s, st.estimated_time_s / 60.0)
	}
	return 0
}

cmd_dxf_extrude :: proc(args: []string) -> int {
	if len(args) < 3 { fmt.eprintln("usage: hw_cad dxf-extrude <in.dxf> <height_mm> <out.stl>"); return 2 }
	h_mm, hok := strconv.parse_f64(args[1])
	if !hok || !(h_mm > 0) { fmt.eprintln("error: height_mm must be > 0"); return 2 }
	res, msg, ok := sketch2d.dxf_load_file(args[0], 32, context.allocator)
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer sketch2d.dxf_import_destroy(&res)

	closed := make([dynamic][][2]f64, context.temp_allocator)
	for loop, i in res.loops {
		if res.is_closed[i] && len(loop) >= 3 {
			append(&closed, loop)
		}
	}
	if len(closed) == 0 {
		fmt.eprintln("error: DXF contains no closed 2D loops to extrude")
		return 1
	}
	doc: ir.Document
	ir.document_init(&doc, "dxf_extrude")
	defer ir.document_destroy(&doc)
	m, _, eerr := brep.extrude_profile_mesh(&doc, "dxf_part", closed[:], h_mm, 10000)
	if eerr.kind != .None { fmt.eprintln("error:", eerr.message); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[2], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("dxf-extrude: %s (scale=%g, loops=%d) -> %s (h=%.2f mm, tris=%d, wt=%v, vol=%.2f mm^3)\n",
		args[0], res.stats.scale_to_mm, len(closed), args[2], h_mm, m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

// cmd_dxf_gcode imports closed contours from an AutoCAD ASCII DXF (auto-scaled
// via $INSUNITS) and post-processes them into a 2.5D RS-274 CNC contour program.
cmd_dxf_gcode :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad dxf-gcode <in.dxf> <out.nc> [--depth MM] [--step MM] [--feed-xy F] [--feed-z F] [--rpm R] [--safe-z Z] [--arc-segs N]")
		return 2
	}
	in_path := args[0]
	out_path := args[1]
	opts := brep.DEFAULT_GCODE_OPTIONS
	arc_segs := 32
	for i := 2; i < len(args); i += 1 {
		flag := args[i]
		if i + 1 >= len(args) {
			fmt.eprintln("error:", flag, "needs a value")
			return 2
		}
		value := args[i + 1]
		switch flag {
		case "--depth":
			if !plate_set_f64(value, "--depth", &opts.cut_depth_mm) { return 2 }
		case "--step":
			if !plate_set_f64(value, "--step", &opts.step_down_mm) { return 2 }
		case "--feed-xy":
			if !plate_set_f64(value, "--feed-xy", &opts.feed_xy_mmpm) { return 2 }
		case "--feed-z":
			if !plate_set_f64(value, "--feed-z", &opts.feed_z_mmpm) { return 2 }
		case "--safe-z":
			if !plate_set_f64(value, "--safe-z", &opts.safe_z_mm) { return 2 }
		case "--rpm":
			if !plate_set_int(value, "--rpm", &opts.spindle_rpm) { return 2 }
		case "--arc-segs":
			if !plate_set_int(value, "--arc-segs", &arc_segs) { return 2 }
		case:
			fmt.eprintln("error: unknown dxf-gcode option:", flag)
			return 2
		}
		i += 1
	}
	if arc_segs < 4 || arc_segs > 1024 {
		fmt.eprintln("error: --arc-segs must be in [4, 1024]")
		return 2
	}
	res, msg, ok := sketch2d.dxf_load_file(in_path, arc_segs, context.allocator)
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer sketch2d.dxf_import_destroy(&res)

	closed := make([dynamic][][2]f64, context.temp_allocator)
	for loop, i in res.loops {
		if res.is_closed[i] && len(loop) >= 3 {
			append(&closed, loop)
		}
	}
	if len(closed) == 0 {
		fmt.eprintln("error: DXF contains no closed 2D loops to mill")
		return 1
	}
	_, base := os.split_path(in_path)
	opts.program_name = base
	gcode, gerr, gok := brep.emit_contour_gcode(closed[:], opts)
	if !gok { fmt.eprintln("error:", gerr); return 1 }
	defer delete(gcode)
	if werr := os.write_entire_file_from_string(out_path, gcode); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("dxf-gcode: %s (scale=%g, loops=%d) -> %s (%d bytes, depth=%.3f mm, step=%.3f mm)\n",
		in_path, res.stats.scale_to_mm, len(closed), out_path, len(gcode), opts.cut_depth_mm, opts.step_down_mm)
	return 0
}

// cmd_dxf_sketch solves a parametric 2D constraint sketch DSL file, welds outer
// and hole contours, and exports an AutoCAD AC1015 millimeter DXF.
cmd_dxf_sketch :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad dxf-sketch <spec.txt> <out.dxf> [--tol E] [--layer NAME]")
		return 2
	}
	spec_path := args[0]
	out_path := args[1]
	layer := "SKETCH"
	solver_opts := sketch2d.DEFAULT_SOLVER_OPTIONS
	for i := 2; i < len(args); i += 1 {
		flag := args[i]
		if i + 1 >= len(args) {
			fmt.eprintln("error:", flag, "needs a value")
			return 2
		}
		value := args[i + 1]
		switch flag {
		case "--tol":
			if !plate_set_f64(value, "--tol", &solver_opts.tol) { return 2 }
		case "--layer":
			layer = value
		case:
			fmt.eprintln("error: unknown dxf-sketch option:", flag)
			return 2
		}
		i += 1
	}
	if !(solver_opts.tol > 0) || math.is_nan(solver_opts.tol) || math.is_inf(solver_opts.tol, 0) {
		fmt.eprintln("error: --tol must be a finite number > 0")
		return 2
	}
	raw, rerr := os.read_entire_file_from_path(spec_path, context.allocator)
	if rerr != nil { fmt.eprintln("error: read failed:", spec_path, rerr); return 1 }
	defer delete(raw)

	sys: sketch2d.Solver_System
	sketch2d.solver_init(&sys)
	defer sketch2d.solver_destroy(&sys)
	perr, pok := sketch2d.parse_sketch_spec(string(raw), &sys)
	if !pok {
		fmt.eprintf("error line %d: %s\n", perr.line, perr.message)
		if len(perr.message) > 0 { delete(perr.message) }
		return 1
	}
	res := sketch2d.solver_solve(&sys, solver_opts)
	switch res.status {
	case .Solved:
	case .Underconstrained:
		fmt.eprintf("note: sketch is underconstrained — %d DOF remain\n", res.dof)
	case .Overconstrained:
		fmt.eprintln("error: sketch is overconstrained")
		return 1
	case .Inconsistent:
		fmt.eprintln("error: sketch is inconsistent (conflicting constraints)")
		return 1
	case .Invalid_Input:
		fmt.eprintln("error: sketch is invalid:", res.err_msg)
		return 1
	}
	ml, mmsg, mlok := sketch2d.extract_multi_loop(&sys, 1e-6, 32)
	if !mlok { fmt.eprintln("error:", mmsg); return 1 }
	defer sketch2d.multi_loop_destroy(&ml)

	loops := make([][][2]f64, 1 + ml.hole_count, context.temp_allocator)
	loops[0] = ml.outer
	for hole, hi in ml.holes {
		loops[1 + hi] = hole
	}
	dxf := sketch2d.export_dxf_ascii(loops[:], layer, true)
	defer delete(dxf)
	if werr := os.write_entire_file_from_string(out_path, dxf); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("dxf-sketch: %s (DOF=%d, loops=%d, area=%.3f mm^2) -> %s (%d bytes)\n",
		spec_path, res.dof, len(loops), ml.net_area, out_path, len(dxf))
	return 0
}

// Default chordal tolerance (mm) of the extruded solid's tessellation.
EXTRUDE_SKETCH_DEFAULT_CHORD_MM :: 0.05

// cmd_extrude_sketch is the end-to-end 2D -> 3D pipeline: parse a line-oriented
// parametric constraint sketch, solve it, extract its outer closed CCW contour plus
// every inner hole contour and extrude that perforated section into a watertight
// solid written as STL, OBJ or STEP AP242.
// The chordal tolerance also sets the endpoint weld distance of the contour walk, so
// a coarse `--chord` intentionally merges near-coincident sketch vertices.
// Wiring: os.read_entire_file_from_path -> sketch2d.parse_sketch_spec ->
// sketch2d.solver_solve -> sketch2d.extract_multi_loop -> brep.extrude_profile_mesh ->
// mesh.stl_encode_binary | mesh.obj_write_file | brep.write_step_ap242_file.
cmd_extrude_sketch :: proc(args: []string) -> int {
	if len(args) < 3 {
		fmt.eprintln("usage: hw_cad extrude-sketch <spec.txt> <height_mm> <out.stl|out.obj|out.step> [--tol E] [--chord MM]")
		return 2
	}
	spec_path := args[0]
	out_path := args[2]
	h_mm, hok := strconv.parse_f64(args[1])
	if !hok || math.is_nan(h_mm) || math.is_inf(h_mm, 0) || !(h_mm > 0) {
		fmt.eprintln("error: height_mm must be a finite number > 0, got", args[1])
		return 2
	}
	opts := sketch2d.DEFAULT_SOLVER_OPTIONS
	chord_mm := EXTRUDE_SKETCH_DEFAULT_CHORD_MM
	for i := 3; i < len(args); i += 1 {
		switch args[i] {
		case "--tol":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --tol needs a residual tolerance, e.g. --tol 1e-8")
				return 2
			}
			if !plate_set_f64(args[i + 1], "--tol", &opts.tol) { return 2 }
			// `!(tol > 0)` alone lets +Inf through, so reject non-finite tolerances explicitly.
			if math.is_nan(opts.tol) || math.is_inf(opts.tol, 0) {
				fmt.eprintln("error: --tol must be a finite number, got", args[i + 1])
				return 2
			}
			i += 1
		case "--chord":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --chord needs a chordal tolerance in mm, e.g. --chord 0.05")
				return 2
			}
			if !plate_set_f64(args[i + 1], "--chord", &chord_mm) { return 2 }
			i += 1
		case:
			fmt.eprintln("error: unknown extrude-sketch option:", args[i])
			return 2
		}
	}
	if !(opts.tol > 0) {
		fmt.eprintln("error: --tol must be > 0")
		return 2
	}
	if !(chord_mm > 0) || math.is_nan(chord_mm) || math.is_inf(chord_mm, 0) {
		fmt.eprintln("error: --chord must be a finite number > 0")
		return 2
	}

	// Pick the writer from the lowercased suffix so `OUT.STL` behaves like `out.stl`.
	lower := strings.to_lower(out_path, context.temp_allocator)
	as_stl := strings.has_suffix(lower, ".stl")
	as_obj := strings.has_suffix(lower, ".obj")
	as_step := strings.has_suffix(lower, ".step")
	if !as_stl && !as_obj && !as_step {
		fmt.eprintln("error: output path must end in .stl, .obj or .step:", out_path)
		return 2
	}

	raw, rerr := os.read_entire_file_from_path(spec_path, context.allocator)
	if rerr != nil {
		fmt.eprintln("error: read failed:", spec_path, rerr)
		return 1
	}
	defer delete(raw)

	sys: sketch2d.Solver_System
	sketch2d.solver_init(&sys)
	defer sketch2d.solver_destroy(&sys)

	perr, pok := sketch2d.parse_sketch_spec(string(raw), &sys)
	if !pok {
		fmt.eprintf("error line %d: %s\n", perr.line, perr.message)
		// The parse error message is owned by the parser's allocator (`sys` may hold
		// entities built before the failing line, which solver_destroy already frees).
		if len(perr.message) > 0 { delete(perr.message) }
		return 1
	}

	res := sketch2d.solver_solve(&sys, opts)
	// res.err_msg is a solver-owned static literal (never allocator memory), so it
	// must not be deleted here.
	switch res.status {
	case .Solved:
	case .Underconstrained:
		fmt.eprintf("note: sketch is underconstrained — %d DOF remain\n", res.dof)
	case .Overconstrained:
		fmt.eprintln("error: sketch is overconstrained — constraints exceed the free variables")
		return 1
	case .Inconsistent, .Invalid_Input:
		fmt.eprintln("error: sketch cannot be solved:", res.err_msg)
		return 1
	}

	// `extract_multi_loop` keeps the largest closed ring as the CCW outer contour and
	// emits every smaller inner ring plus every constrained circle as a CW hole, so a
	// single `.sketch` file extrudes straight into a perforated plate. A plain
	// single-loop sketch yields `hole_count == 0` and extrudes exactly as before.
	section, lerr, lok := sketch2d.extract_multi_loop(&sys, chord_mm)
	if !lok {
		fmt.eprintln("error:", lerr)
		// `lerr` is caller-owned: free it on the failure path only.
		if len(lerr) > 0 { delete(lerr) }
		return 1
	}
	defer sketch2d.multi_loop_destroy(&section)
	if len(section.outer) < 3 || !(section.net_area > 0) {
		fmt.eprintln("error: extracted section is not a closed CCW outer contour with positive net area; simplify the sketch")
		return 1
	}

	// Loop 0 is the CCW outer contour, loops 1..n are the CW holes: `extrude_profile_mesh`
	// resolves the section with an even-odd union, so winding plus containment define the
	// perforation instead of any particular loop order.
	loops := make([][][2]f64, 1 + len(section.holes), context.temp_allocator)
	loops[0] = section.outer
	for hole, i in section.holes {
		loops[i + 1] = hole
	}

	doc: ir.Document
	ir.document_init(&doc, "extrude_sketch")
	defer ir.document_destroy(&doc)

	m, _, eerr := brep.extrude_profile_mesh(&doc, "sketch_part", loops, h_mm)
	if eerr.kind != .None {
		fmt.eprintln("error:", eerr.message)
		return 1
	}
	defer mesh.mesh_destroy(&m)

	switch {
	case as_stl:
		bin := mesh.stl_encode_binary(&m)
		defer delete(bin)
		if werr := os.write_entire_file_from_bytes(out_path, bin); werr != nil {
			fmt.eprintln("error: STL write failed:", out_path, werr)
			return 1
		}
	case as_obj:
		if !mesh.obj_write_file(out_path, &m) {
			fmt.eprintln("error: OBJ write failed:", out_path)
			return 1
		}
	case as_step:
		if !brep.write_step_ap242_file(out_path, &m, "sketch_part") {
			fmt.eprintln("error: STEP write failed:", out_path)
			return 1
		}
	}

	fmt.printf("extrude-sketch: %s -> %s (dof=%d holes=%d profile_area=%.3f mm^2 h=%.3f mm tris=%d wt=%v vol=%.3f mm^3)\n",
		spec_path, out_path, res.dof, section.hole_count, section.net_area, h_mm, m.tri_count, m.watertight, m.volume_mm3)
	if !m.watertight {
		fmt.eprintln("note: extruded mesh is not watertight; check the sketch profile for self-intersections")
	}
	return 0
}

// Endpoint weld distance (mm) of the `gcode-sketch` contour walk. Deliberately fixed (not a flag):
// the G-code emitter machines the contour as-is, so a coarse weld would silently move cutting moves.
GCODE_SKETCH_WELD_TOL :: 1e-4

// cmd_gcode_sketch is the end-to-end 2D -> machine pipeline: parse a line-oriented parametric
// constraint sketch, solve it, extract its outer closed CCW contour plus every inner hole contour
// (circular and polygonal) and post-process that perforated section straight into a 2.5D CNC
// program (GRBL / LinuxCNC / Haas compatible ISO RS-274).
// Wiring: os.read_entire_file_from_path -> sketch2d.parse_sketch_spec -> sketch2d.solver_solve ->
// sketch2d.extract_multi_loop -> brep.write_contour_gcode.
cmd_gcode_sketch :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad gcode-sketch <spec.txt> <out.nc> [--depth MM] [--step MM] [--feed-xy F] [--feed-z F] [--rpm R] [--safe-z Z] [--tol E]")
		return 2
	}
	spec_path := args[0]
	out_path := args[1]

	// Machine options start from the post-processor defaults so every flag is optional.
	opts := brep.DEFAULT_GCODE_OPTIONS
	solver_opts := sketch2d.DEFAULT_SOLVER_OPTIONS
	for i := 2; i < len(args); i += 1 {
		flag := args[i]
		if i + 1 >= len(args) {
			fmt.eprintln("error:", flag, "needs a value")
			return 2
		}
		value := args[i + 1]
		switch flag {
		case "--depth":
			if !plate_set_f64(value, "--depth", &opts.cut_depth_mm) { return 2 }
		case "--step":
			if !plate_set_f64(value, "--step", &opts.step_down_mm) { return 2 }
		case "--feed-xy":
			if !plate_set_f64(value, "--feed-xy", &opts.feed_xy_mmpm) { return 2 }
		case "--feed-z":
			if !plate_set_f64(value, "--feed-z", &opts.feed_z_mmpm) { return 2 }
		case "--safe-z":
			if !plate_set_f64(value, "--safe-z", &opts.safe_z_mm) { return 2 }
		case "--rpm":
			if !plate_set_int(value, "--rpm", &opts.spindle_rpm) { return 2 }
		case "--tol":
			if !plate_set_f64(value, "--tol", &solver_opts.tol) { return 2 }
		case:
			fmt.eprintln("error: unknown gcode-sketch option:", flag)
			return 2
		}
		i += 1
	}
	// `!(x > 0)` lets +Inf through, so non-finite values are rejected explicitly; the remaining
	// machine limits (feed, depth, step, safe plane) are named by the emitter's own validation.
	if !(solver_opts.tol > 0) || math.is_nan(solver_opts.tol) || math.is_inf(solver_opts.tol, 0) {
		fmt.eprintln("error: --tol must be a finite number > 0")
		return 2
	}

	raw, rerr := os.read_entire_file_from_path(spec_path, context.allocator)
	if rerr != nil {
		fmt.eprintln("error: read failed:", spec_path, rerr)
		return 1
	}
	defer delete(raw)

	sys: sketch2d.Solver_System
	sketch2d.solver_init(&sys)
	defer sketch2d.solver_destroy(&sys)

	perr, pok := sketch2d.parse_sketch_spec(string(raw), &sys)
	if !pok {
		fmt.eprintf("error line %d: %s\n", perr.line, perr.message)
		// The parse error message is owned by the parser's allocator, unlike the solver's literals.
		if len(perr.message) > 0 { delete(perr.message) }
		return 1
	}

	res := sketch2d.solver_solve(&sys, solver_opts)
	// res.err_msg is a solver-owned static literal (never allocator memory), so it is not freed.
	switch res.status {
	case .Solved:
	case .Underconstrained:
		fmt.eprintf("note: sketch is underconstrained — %d DOF remain\n", res.dof)
	case .Overconstrained:
		fmt.eprintln("error: sketch is overconstrained — constraints exceed the free variables")
		return 1
	case .Inconsistent, .Invalid_Input:
		fmt.eprintln("error: sketch cannot be solved:", res.err_msg)
		return 1
	}

	// `extract_multi_loop` keeps the largest closed ring as the CCW outer contour and emits every
	// smaller inner ring plus every constrained circle as a CW hole, so one `.sketch` file becomes a
	// perforated pocket program instead of a single outline.
	section, lerr, lok := sketch2d.extract_multi_loop(&sys, GCODE_SKETCH_WELD_TOL)
	if !lok {
		fmt.eprintln("error:", lerr)
		// `lerr` is caller-owned: free it on the failure path only.
		if len(lerr) > 0 { delete(lerr) }
		return 1
	}
	defer sketch2d.multi_loop_destroy(&section)
	if len(section.outer) < 3 || !(section.net_area > 0) {
		fmt.eprintln("error: extracted section is not a closed CCW outer contour with positive net area; simplify the sketch")
		return 1
	}

	// Loop 0 is the CCW outer contour, loops 1..n are the holes: the emitter cuts every loop at the
	// same Z passes, so the section outline and each hole become separate contour cycles.
	loops := make([][][2]f64, 1 + len(section.holes), context.temp_allocator)
	loops[0] = section.outer
	for hole, i in section.holes {
		loops[i + 1] = hole
	}

	gerr, gok := brep.write_contour_gcode(out_path, loops, opts)
	if !gok {
		// `gerr` is a post-processor static literal, never allocator memory.
		fmt.eprintln("error:", gerr)
		return 1
	}

	fmt.printf("gcode-sketch: %s -> %s (dof=%d loops=%d depth=%.2f mm step=%.2f mm rpm=%d)\n",
		spec_path, out_path, res.dof, len(loops), opts.cut_depth_mm, opts.step_down_mm, opts.spindle_rpm)
	return 0
}

// Default sweep of a `revolve-sketch` run: a full closed lathe body.
REVOLVE_SKETCH_DEFAULT_ANGLE_DEG :: 360.0

// Endpoint weld distance (mm) of the contour walk. It is deliberately independent of
// the tessellation chord so `--segs` cannot silently merge sketch vertices.
REVOLVE_SKETCH_WELD_TOL :: 1e-4

// cmd_revolve_sketch is the end-to-end 2D -> lathe pipeline: parse a line-oriented
// parametric constraint sketch, solve it, extract its single closed CCW contour,
// project that contour onto the (radius, axial) revolve frame (`prepare_revolve_profile`
// validates it and reports the exact Pappus volume) and sweep it into a watertight
// solid written as STL, OBJ or STEP AP242.
// Wiring: os.read_entire_file_from_path -> sketch2d.parse_sketch_spec ->
// sketch2d.solver_solve -> sketch2d.extract_closed_loop -> sketch2d.prepare_revolve_profile ->
// brep.revolve_profile_mesh -> mesh.stl_encode_binary | mesh.obj_write_file |
// brep.write_step_ap242_file.
cmd_revolve_sketch :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad revolve-sketch <spec.txt> <out.stl|out.obj|out.step> [--angle DEG] [--segs N] [--tol E]")
		return 2
	}
	spec_path := args[0]
	out_path := args[1]
	opts := sketch2d.DEFAULT_SOLVER_OPTIONS
	angle_deg := REVOLVE_SKETCH_DEFAULT_ANGLE_DEG
	// `segs == 0` keeps the default chordal tessellation; a positive value asks for an
	// exact facet count per full turn.
	segs := 0
	for i := 2; i < len(args); i += 1 {
		switch args[i] {
		case "--angle":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --angle needs a sweep in degrees, e.g. --angle 270")
				return 2
			}
			if !plate_set_f64(args[i + 1], "--angle", &angle_deg) { return 2 }
			i += 1
		case "--segs":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --segs needs a facet count per full turn, e.g. --segs 96")
				return 2
			}
			if !plate_set_int(args[i + 1], "--segs", &segs) { return 2 }
			i += 1
		case "--tol":
			if i + 1 >= len(args) {
				fmt.eprintln("error: --tol needs a residual tolerance, e.g. --tol 1e-8")
				return 2
			}
			if !plate_set_f64(args[i + 1], "--tol", &opts.tol) { return 2 }
			// `!(tol > 0)` alone lets +Inf through, so reject non-finite tolerances explicitly.
			if math.is_nan(opts.tol) || math.is_inf(opts.tol, 0) {
				fmt.eprintln("error: --tol must be a finite number, got", args[i + 1])
				return 2
			}
			i += 1
		case:
			fmt.eprintln("error: unknown revolve-sketch option:", args[i])
			return 2
		}
	}
	if !(opts.tol > 0) {
		fmt.eprintln("error: --tol must be > 0")
		return 2
	}
	if math.is_nan(angle_deg) || math.is_inf(angle_deg, 0) || !(angle_deg > 0) || angle_deg > 360 {
		fmt.eprintln("error: --angle must be a finite sweep in (0, 360] degrees, got", angle_deg)
		return 2
	}
	if segs != 0 && (segs < 3 || segs > 4096) {
		fmt.eprintln("error: --segs must be between 3 and 4096 facets, got", segs)
		return 2
	}

	// Pick the writer from the lowercased suffix so `OUT.STL` behaves like `out.stl`.
	lower := strings.to_lower(out_path, context.temp_allocator)
	as_stl := strings.has_suffix(lower, ".stl")
	as_obj := strings.has_suffix(lower, ".obj")
	as_step := strings.has_suffix(lower, ".step")
	if !as_stl && !as_obj && !as_step {
		fmt.eprintln("error: output path must end in .stl, .obj or .step:", out_path)
		return 2
	}

	raw, rerr := os.read_entire_file_from_path(spec_path, context.allocator)
	if rerr != nil {
		fmt.eprintln("error: read failed:", spec_path, rerr)
		return 1
	}
	defer delete(raw)

	sys: sketch2d.Solver_System
	sketch2d.solver_init(&sys)
	defer sketch2d.solver_destroy(&sys)

	perr, pok := sketch2d.parse_sketch_spec(string(raw), &sys)
	if !pok {
		fmt.eprintf("error line %d: %s\n", perr.line, perr.message)
		if len(perr.message) > 0 { delete(perr.message) }
		return 1
	}

	res := sketch2d.solver_solve(&sys, opts)
	switch res.status {
	case .Solved:
	case .Underconstrained:
		fmt.eprintf("note: sketch is underconstrained — %d DOF remain\n", res.dof)
	case .Overconstrained:
		fmt.eprintln("error: sketch is overconstrained — constraints exceed the free variables")
		return 1
	case .Inconsistent, .Invalid_Input:
		fmt.eprintln("error: sketch cannot be solved:", res.err_msg)
		return 1
	}

	loop, lerr, lok := sketch2d.extract_closed_loop(&sys, REVOLVE_SKETCH_WELD_TOL)
	if !lok {
		fmt.eprintln("error:", lerr)
		if len(lerr) > 0 { delete(lerr) }
		return 1
	}
	defer sketch2d.loop_extract_destroy(&loop)

	// The sketch lives in (radius, axial) coordinates: axis origin {0, 0}, axis dir {0, 1},
	// so `r = x` and `z = y`. A contour straddling the axis is rejected by name here.
	prof, perr_msg, profok := sketch2d.prepare_revolve_profile(&loop, {0, 0}, {0, 1})
	if !profok {
		fmt.eprintln("error:", perr_msg)
		if len(perr_msg) > 0 { delete(perr_msg) }
		return 1
	}
	defer sketch2d.revolve_profile_destroy(&prof)

	tol := ir.DEFAULT_TOLERANCE
	if segs != 0 {
		// `--segs` names the facet count of the largest ring: invert the sagitta relation
		// chord = r*(1 - cos(pi/segs)) so the chord-driven tessellator emits about `segs`
		// steps per full turn on `max_r`.
		if prof.max_r > 0 {
			tol.chordal_mm = prof.max_r * (1.0 - math.cos(math.PI / f64(segs)))
		}
		if math.is_nan(tol.chordal_mm) || math.is_inf(tol.chordal_mm, 0) || !(tol.chordal_mm > 0) {
			fmt.eprintln("error: --segs produced a degenerate chord for this profile; pass a larger facet count or drop --segs")
			return 2
		}
	}

	doc: ir.Document
	ir.document_init(&doc, "revolve_sketch")
	defer ir.document_destroy(&doc)

	m, _, eerr := brep.revolve_profile_mesh(&doc, "revolve_part", prof.pts_rz, angle_deg, tol)
	if eerr.kind != .None {
		fmt.eprintln("error:", eerr.message)
		return 1
	}
	defer mesh.mesh_destroy(&m)

	switch {
	case as_stl:
		bin := mesh.stl_encode_binary(&m)
		defer delete(bin)
		if werr := os.write_entire_file_from_bytes(out_path, bin); werr != nil {
			fmt.eprintln("error: STL write failed:", out_path, werr)
			return 1
		}
	case as_obj:
		if !mesh.obj_write_file(out_path, &m) {
			fmt.eprintln("error: OBJ write failed:", out_path)
			return 1
		}
	case as_step:
		if !brep.write_step_ap242_file(out_path, &m, "revolve_part") {
			fmt.eprintln("error: STEP write failed:", out_path)
			return 1
		}
	}

	fmt.printf("revolve-sketch: %s -> %s (dof=%d pappus_vol=%.3f mm^3 angle=%.1f deg tris=%d wt=%v vol=%.3f mm^3)\n",
		spec_path, out_path, res.dof, prof.pappus_volume, angle_deg, m.tri_count, m.watertight, m.volume_mm3)
	if !m.watertight {
		fmt.eprintln("note: revolved mesh is not watertight; check the sketch profile for axis crossings or self-intersections")
	}
	return 0
}

cmd_bom :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad bom <file.step> [--csv | --md]"); return 2 }
	as_csv := false
	for i := 1; i < len(args); i += 1 {
		if args[i] == "--csv" { as_csv = true }
	}
	data, err := os.read_entire_file_from_path(args[0], context.allocator)
	if err != nil { fmt.eprintln("error: read failed:", err); return 1 }
	defer delete(data)
	f: p21.File
	perr := p21.parse(data, &f)
	if perr.message != "" { fmt.eprintf("error: line %d: %s\n", perr.line, perr.message); return 1 }
	defer p21.file_destroy(&f)

	rep := brep.build_step_bom(&f)
	defer brep.bom_destroy(&rep)
	if as_csv {
		txt := brep.bom_format_csv(&rep)
		defer delete(txt)
		fmt.print(txt)
	} else {
		txt := brep.bom_format_markdown(&rep)
		defer delete(txt)
		fmt.print(txt)
	}
	return 0
}

cmd_deviation :: proc(args: []string) -> int {
	if len(args) < 2 { fmt.eprintln("usage: hw_cad deviation <a.stl|obj|3mf> <b.stl|obj|3mf> [--samples N]"); return 2 }
	samples := 2048
	for i := 2; i + 1 < len(args); i += 1 {
		if args[i] == "--samples" { v, _ := strconv.parse_int(args[i + 1]); samples = max(v, 16); i += 1 }
	}
	load_any :: proc(p: string) -> (mesh.Tri_Mesh, string, bool) {
		lw := strings.to_lower(p, context.temp_allocator)
		switch {
		case strings.has_suffix(lw, ".obj"): return mesh.obj_load_file(p, context.allocator, false)
		case strings.has_suffix(lw, ".3mf"): return mesh.threemf_load_file(p, context.allocator, false)
		case:                                return mesh.stl_load_file(p, context.allocator, false)
		}
	}
	ma, msga, oka := load_any(args[0])
	if !oka { fmt.eprintln("error:", msga); return 1 }
	defer mesh.mesh_destroy(&ma)
	mb, msgb, okb := load_any(args[1])
	if !okb { fmt.eprintln("error:", msgb); return 1 }
	defer mesh.mesh_destroy(&mb)
	ba := mesh.bvh_build(&ma)
	defer mesh.bvh_destroy(&ba)
	bb := mesh.bvh_build(&mb)
	defer mesh.bvh_destroy(&bb)
	rep, ok := mesh.mesh_hausdorff_deviation(&ma, &ba, &mb, &bb, samples)
	if !ok { fmt.eprintln("error: deviation computation failed"); return 1 }
	fmt.printf("deviation: %s vs %s | max=%.4f mm (a->b=%.4f, b->a=%.4f) rms=%.4f mm mean=%.4f mm samples=%d\n",
		args[0], args[1], rep.max_dist_mm, rep.a_to_b_max, rep.b_to_a_max, rep.rms_dist_mm, rep.mean_dist_mm, rep.samples)
	return 0
}

// cmd_diff reports the full candidate-vs-reference geometry diff (census, volume/area deltas,
// sampled symmetric deviation) and doubles as a gate: the exit code is 0 only when the sampled
// Hausdorff distance is within --tol, so a differential-test loop can test the status directly.
cmd_diff :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad diff <a.stl|obj|3mf> <b.stl|obj|3mf> [--samples N] [--tol MM] [--json] [--svg out.svg]")
		return 2
	}
	a_path := args[0]
	b_path := args[1]
	samples := 1024
	tol_mm := 0.1
	as_json := false
	svg_out := ""
	for i := 2; i < len(args); i += 1 {
		switch args[i] {
		case "--samples":
			if i + 1 >= len(args) { fmt.eprintln("error: --samples requires a count"); return 2 }
			v, vok := strconv.parse_int(args[i + 1])
			if !vok || v < 1 { fmt.eprintln("error: --samples must be a positive integer, got", args[i + 1]); return 2 }
			samples = v
			i += 1
		case "--tol":
			if i + 1 >= len(args) { fmt.eprintln("error: --tol requires a number"); return 2 }
			if !plate_set_f64(args[i + 1], "--tol", &tol_mm) { return 2 }
			i += 1
		case "--json":
			as_json = true
		case "--svg":
			if i + 1 >= len(args) { fmt.eprintln("error: --svg requires an output path"); return 2 }
			svg_out = args[i + 1]
			i += 1
		case:
			fmt.eprintln("error: unknown option:", args[i])
			return 2
		}
	}

	// Both meshes stay alive for the whole diff: the BVHs built inside compute_mesh_diff
	// borrow their positions, so nothing may be destroyed early.
	ma, msga, oka := cli_load_mesh_any(a_path)
	if !oka { fmt.eprintln("error:", msga); return 1 }
	defer mesh.mesh_destroy(&ma)
	mb, msgb, okb := cli_load_mesh_any(b_path)
	if !okb { fmt.eprintln("error:", msgb); return 1 }
	defer mesh.mesh_destroy(&mb)

	diff, dok := brep.compute_mesh_diff(&ma, &mb, samples, tol_mm)
	if !dok {
		fmt.eprintln("error: diff failed: empty or malformed mesh, non-positive --tol, or BVH build failure")
		return 1
	}

	if len(svg_out) > 0 {
		_, base_a := os.split_path(a_path)
		_, base_b := os.split_path(b_path)
		sheet := render.Diff_SVG_Data{
			title          = "MESH DIFF SCORECARD",
			label_a        = base_a,
			label_b        = base_b,
			tri_a          = diff.tri_a,
			tri_b          = diff.tri_b,
			wt_a           = diff.wt_a,
			wt_b           = diff.wt_b,
			vol_a          = diff.vol_a,
			vol_b          = diff.vol_b,
			vol_delta_pct  = diff.vol_delta_pct,
			area_a         = diff.area_a,
			area_b         = diff.area_b,
			area_delta_pct = diff.area_delta_pct,
			bbox_delta_mm  = diff.bbox_delta_mm,
			hausdorff_mm   = diff.hausdorff_mm,
			rms_mm         = diff.rms_mm,
			mean_mm        = diff.mean_mm,
			max_a_to_b_mm  = diff.max_a_to_b_mm,
			max_b_to_a_mm  = diff.max_b_to_a_mm,
			tol_mm         = tol_mm,
			pass_tol       = diff.pass_tol,
		}
		if !render.write_diff_report_svg(svg_out, sheet) {
			fmt.eprintln("error: SVG diff scorecard export failed:", svg_out)
			return 1
		}
		if !as_json {
			fmt.printf("  wrote SVG: %s\n", svg_out)
		}
	}

	if as_json {
		js := brep.format_mesh_diff_json(&diff, context.allocator)
		defer delete(js)
		fmt.println(js)
	} else {
		fmt.printf("diff: tris=%d->%d wt=%v->%v vol_delta=%+.3f%% area_delta=%+.3f%% hausdorff=%.4f mm rms=%.4f mm (tol=%.4f mm, pass=%v)\n",
			diff.tri_a, diff.tri_b, diff.wt_a, diff.wt_b, diff.vol_delta_pct, diff.area_delta_pct,
			diff.hausdorff_mm, diff.rms_mm, tol_mm, diff.pass_tol)
	}
	return diff.pass_tol ? 0 : 1
}

cmd_gyroid :: proc(args: []string) -> int {
	if len(args) < 4 { fmt.eprintln("usage: hw_cad gyroid <size_mm> <cell_mm> <wall_mm> <out.stl> [--res N]"); return 2 }
	size_mm, _ := strconv.parse_f64(args[0])
	cell_mm, _ := strconv.parse_f64(args[1])
	wall_mm, _ := strconv.parse_f64(args[2])
	res := 40
	for i := 4; i + 1 < len(args); i += 1 {
		if args[i] == "--res" { v, _ := strconv.parse_int(args[i + 1]); res = clamp(v, 8, 96); i += 1 }
	}
	if !(size_mm > 0 && cell_mm > 0 && wall_mm > 0) {
		fmt.eprintln("error: size_mm, cell_mm, and wall_mm must be > 0")
		return 2
	}
	Params :: struct { half, cell, wall: f64 }
	params := Params{half = size_mm * 0.5, cell = cell_mm, wall = wall_mm}
	sdf_fn :: proc(p: [3]f64, user: rawptr) -> f64 {
		pr := (^Params)(user)
		return max(mesh.sdf_gyroid_shell(p, pr.cell, pr.wall), mesh.sdf_box(p, {0, 0, 0}, {pr.half, pr.half, pr.half}))
	}
	pad := size_mm * 0.5 + size_mm / f64(res)
	m, ok := mesh.marching_tet_isosurface(sdf_fn, &params, {-pad, -pad, -pad}, {pad, pad, pad}, res, res, res)
	if !ok { fmt.eprintln("error: gyroid isosurface extraction failed"); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[3], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("gyroid: %s | size=%.1f cell=%.1f wall=%.2f res=%d -> tris=%d wt=%v vol=%.1f mm^3\n",
		args[3], size_mm, cell_mm, wall_mm, res, m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

cmd_spring :: proc(args: []string) -> int {
	if len(args) < 5 { fmt.eprintln("usage: hw_cad spring <mean_r> <wire_r> <pitch> <turns> <out.stl> [--segs N] [--wire-segs N]"); return 2 }
	r_mean, _ := strconv.parse_f64(args[0])
	r_wire, _ := strconv.parse_f64(args[1])
	pitch, _ := strconv.parse_f64(args[2])
	turns, _ := strconv.parse_f64(args[3])
	spec := brep.spring_spec_default(r_mean, r_wire, pitch, turns)
	for i := 5; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--segs":      v, _ := strconv.parse_int(args[i + 1]); spec.segs_per_turn = v; i += 1
		case "--wire-segs": v, _ := strconv.parse_int(args[i + 1]); spec.wire_segs = v; i += 1
		}
	}
	doc: ir.Document
	ir.document_init(&doc, "spring")
	defer ir.document_destroy(&doc)
	m, _, err := brep.make_helical_spring_mesh(&doc, "spring", spec)
	if err.kind != .None { fmt.eprintln("error:", err.message); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[4], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("spring: %s | R=%.2f r=%.2f p=%.2f turns=%.2f -> tris=%d wt=%v vol=%.2f mm^3\n",
		args[4], spec.mean_radius_mm, spec.wire_radius_mm, spec.pitch_mm, spec.turns, m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

cmd_orient :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad orient <in.stl|in.obj|in.3mf> [--overhang-deg DEG]"); return 2 }
	oh_deg := 45.0
	for i := 1; i + 1 < len(args); i += 1 {
		if args[i] == "--overhang-deg" { v, _ := strconv.parse_f64(args[i + 1]); oh_deg = clamp(v, 5.0, 85.0); i += 1 }
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	switch {
	case strings.has_suffix(lower, ".obj"): m, msg, ok = mesh.obj_load_file(args[0], context.allocator, false)
	case strings.has_suffix(lower, ".3mf"): m, msg, ok = mesh.threemf_load_file(args[0], context.allocator, false)
	case:                                   m, msg, ok = mesh.stl_load_file(args[0], context.allocator, false)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)

	if obb, ook := mesh.mesh_compute_obb(&m); ook {
		fmt.printf("OBB: %.2f x %.2f x %.2f mm (vol=%.1f mm^3)\n",
			obb.half_ext[0] * 2.0, obb.half_ext[1] * 2.0, obb.half_ext[2] * 2.0, obb.volume)
	}
	rep, rok := mesh.mesh_suggest_fdm_orientation(&m, oh_deg)
	if !rok { fmt.eprintln("error: orient failed"); return 1 }
	fmt.printf("Best FDM orientation: %s up\n", rep.candidates[rep.best_idx].name)
	for c, i in rep.candidates {
		mark := "*" if i == rep.best_idx else " "
		fmt.printf(" %s %-3s | bed=%.1f mm^2  overhang=%.1f mm^2  h=%.1f mm  score=%.1f\n",
			mark, c.name, c.bed_contact_area, c.overhang_area, c.support_height, c.score)
	}
	return 0
}

cmd_fastener :: proc(args: []string) -> int {
	if len(args) < 3 { fmt.eprintln("usage: hw_cad fastener <M3..M16> <nut|washer|head> <out.stl>"); return 2 }
	spec, found := brep.find_iso_fastener(args[0])
	if !found { fmt.eprintln("error: unknown ISO fastener size (use M3, M4, M5, M6, M8, M10, M12, M16):", args[0]); return 2 }
	doc: ir.Document
	ir.document_init(&doc, "fastener")
	defer ir.document_destroy(&doc)
	m: mesh.Tri_Mesh
	err: ir.Eval_Error
	switch args[1] {
	case "nut":    m, _, err = brep.make_hex_nut_mesh(&doc, spec.name, spec)
	case "washer": m, _, err = brep.make_washer_mesh(&doc, spec.name, spec)
	case "head":   m, _, err = brep.make_hex_head_prism_mesh(&doc, spec.name, spec.across_flats_mm, spec.head_h_mm)
	case:
		fmt.eprintln("error: kind must be nut, washer, or head")
		return 2
	}
	if err.kind != .None { fmt.eprintln("error:", err.message); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[2], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("fastener: %s %s -> %s (tris=%d wt=%v vol=%.2f mm^3)\n", spec.name, args[1], args[2], m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

cmd_sheet_bracket :: proc(args: []string) -> int {
	if len(args) < 6 { fmt.eprintln("usage: hw_cad sheet-bracket <width> <leg_a> <leg_b> <t> <R_in> <out.stl> [--k K] [--dxf flat.dxf]"); return 2 }
	w_mm, _ := strconv.parse_f64(args[0])
	leg_a, _ := strconv.parse_f64(args[1])
	leg_b, _ := strconv.parse_f64(args[2])
	t_mm, _ := strconv.parse_f64(args[3])
	r_in, _ := strconv.parse_f64(args[4])
	k_fac := 0.40
	dxf_out := ""
	for i := 6; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--k":   v, _ := strconv.parse_f64(args[i + 1]); k_fac = v; i += 1
		case "--dxf": dxf_out = args[i + 1]; i += 1
		}
	}
	doc: ir.Document
	ir.document_init(&doc, "sheet_bracket")
	defer ir.document_destroy(&doc)
	m, flat_len, flat_w, _, err := brep.make_sheet_l_bracket_mesh(&doc, "l_bracket", w_mm, leg_a, leg_b, t_mm, r_in, k_fac)
	if err.kind != .None { fmt.eprintln("error:", err.message); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[5], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("sheet-bracket: %s | %.1fx%.1fx%.1f t=%.2f R=%.2f K=%.2f -> flat=%.2fx%.2f mm tris=%d wt=%v vol=%.1f mm^3\n",
		args[5], w_mm, leg_a, leg_b, t_mm, r_in, k_fac, flat_len, flat_w, m.tri_count, m.watertight, m.volume_mm3)
	if len(dxf_out) > 0 {
		bend_res, bok := brep.sheet_bend_calc({thickness_mm = t_mm, inner_radius_mm = r_in, k_factor = k_fac, bend_angle_deg = 90.0})
		if !bok {
			fmt.eprintln("error: flat DXF export failed: sheet_bend_calc rejected parameters")
			return 1
		}
		bend_x := [1]f64{leg_a - bend_res.outside_setback_mm + bend_res.bend_allowance_mm * 0.5}
		dxf, dok := brep.export_sheet_flat_dxf(flat_len, flat_w, bend_x[:])
		if !dok {
			fmt.eprintln("error: flat DXF export failed: export_sheet_flat_dxf rejected geometry")
			return 1
		}
		defer delete(dxf)
		if derr := os.write_entire_file_from_string(dxf_out, dxf); derr != nil {
			fmt.eprintln("error: flat DXF write failed:", dxf_out, derr)
			return 1
		}
		fmt.printf("  wrote flat DXF: %s (%d bytes)\n", dxf_out, len(dxf))
	}
	return 0
}

// plate_set_f64 parses `token` as an f64 into `dst`. A rejected token names the
// offending argument so a typo never silently models a 0 mm feature.
plate_set_f64 :: proc(token, label: string, dst: ^f64) -> bool {
	v, ok := strconv.parse_f64(token)
	if !ok || math.is_nan(v) || math.is_inf(v, 0) {
		fmt.eprintln("error:", label, "must be a finite number, got", token)
		return false
	}
	dst^ = v
	return true
}

// plate_set_int is the integer counterpart of plate_set_f64.
plate_set_int :: proc(token, label: string, dst: ^int) -> bool {
	v, ok := strconv.parse_int(token)
	if !ok {
		fmt.eprintln("error:", label, "must be an integer, got", token)
		return false
	}
	dst^ = v
	return true
}

cmd_bolt_plate :: proc(args: []string) -> int {
	if len(args) < 7 { fmt.eprintln("usage: hw_cad bolt-plate <w> <h> <t> <bc_r> <count> <hole_r> <out.stl> [--corner R] [--bore R] [--start-deg D] [--segs N]"); return 2 }
	spec := brep.Bolt_Circle_Plate_Spec{}
	if !plate_set_f64(args[0], "outer width w", &spec.outer_w_mm) { return 2 }
	if !plate_set_f64(args[1], "outer height h", &spec.outer_h_mm) { return 2 }
	if !plate_set_f64(args[2], "thickness t", &spec.thickness_mm) { return 2 }
	if !plate_set_f64(args[3], "bolt circle radius bc_r", &spec.bolt_circle_r_mm) { return 2 }
	if !plate_set_int(args[4], "hole count", &spec.hole_count) { return 2 }
	if !plate_set_f64(args[5], "hole radius hole_r", &spec.hole_r_mm) { return 2 }
	start_deg := 0.0
	for i := 7; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--corner":
			if !plate_set_f64(args[i + 1], "--corner", &spec.corner_r_mm) { return 2 }
			i += 1
		case "--bore":
			if !plate_set_f64(args[i + 1], "--bore", &spec.center_bore_r_mm) { return 2 }
			i += 1
		case "--start-deg":
			if !plate_set_f64(args[i + 1], "--start-deg", &start_deg) { return 2 }
			i += 1
		case "--segs":
			if !plate_set_int(args[i + 1], "--segs", &spec.segs) { return 2 }
			i += 1
		case:
			fmt.eprintln("error: unknown bolt-plate option:", args[i])
			return 2
		}
	}
	spec.start_angle_rad = start_deg * math.PI / 180.0
	m, err_msg, ok := brep.make_bolt_circle_plate_mesh(spec)
	if !ok { fmt.eprintln("error:", err_msg); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[6], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("bolt-plate: %s | %.1fx%.1fx%.1f bc_r=%.2f n=%d -> tris=%d wt=%v vol=%.2f mm^3\n",
		args[6], spec.outer_w_mm, spec.outer_h_mm, spec.thickness_mm, spec.bolt_circle_r_mm, spec.hole_count,
		m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

cmd_grid_plate :: proc(args: []string) -> int {
	if len(args) < 9 { fmt.eprintln("usage: hw_cad grid-plate <w> <h> <t> <cols> <rows> <pitch_x> <pitch_y> <hole_r> <out.stl> [--corner R] [--segs N]"); return 2 }
	spec := brep.Grid_Plate_Spec{}
	if !plate_set_f64(args[0], "outer width w", &spec.outer_w_mm) { return 2 }
	if !plate_set_f64(args[1], "outer height h", &spec.outer_h_mm) { return 2 }
	if !plate_set_f64(args[2], "thickness t", &spec.thickness_mm) { return 2 }
	if !plate_set_int(args[3], "cols", &spec.cols) { return 2 }
	if !plate_set_int(args[4], "rows", &spec.rows) { return 2 }
	if !plate_set_f64(args[5], "pitch_x", &spec.pitch_x_mm) { return 2 }
	if !plate_set_f64(args[6], "pitch_y", &spec.pitch_y_mm) { return 2 }
	if !plate_set_f64(args[7], "hole radius hole_r", &spec.hole_r_mm) { return 2 }
	for i := 9; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--corner":
			if !plate_set_f64(args[i + 1], "--corner", &spec.corner_r_mm) { return 2 }
			i += 1
		case "--segs":
			if !plate_set_int(args[i + 1], "--segs", &spec.segs) { return 2 }
			i += 1
		case:
			fmt.eprintln("error: unknown grid-plate option:", args[i])
			return 2
		}
	}
	m, err_msg, ok := brep.make_grid_plate_mesh(spec)
	if !ok { fmt.eprintln("error:", err_msg); return 1 }
	defer mesh.mesh_destroy(&m)
	bin := mesh.stl_encode_binary(&m)
	defer delete(bin)
	if werr := os.write_entire_file_from_bytes(args[8], bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
	fmt.printf("grid-plate: %s | %.1fx%.1fx%.1f %dx%d pitch=%.2fx%.2f -> tris=%d wt=%v vol=%.2f mm^3\n",
		args[8], spec.outer_w_mm, spec.outer_h_mm, spec.thickness_mm, spec.cols, spec.rows,
		spec.pitch_x_mm, spec.pitch_y_mm, m.tri_count, m.watertight, m.volume_mm3)
	return 0
}

cmd_export_3mf :: proc(args: []string) -> int {
	if len(args) < 2 { fmt.eprintln("usage: hw_cad export-3mf <in.stl|in.obj> <out.3mf> [--name PART]"); return 2 }
	part_name := "hw_cad_part"
	for i := 2; i + 1 < len(args); i += 1 {
		if args[i] == "--name" { part_name = args[i + 1]; i += 1 }
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	if strings.has_suffix(lower, ".obj") {
		m, msg, ok = mesh.obj_load_file(args[0], context.allocator, false)
	} else {
		m, msg, ok = mesh.stl_load_file(args[0], context.allocator, false)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	if !mesh.threemf_write_file(args[1], &m, part_name) {
		fmt.eprintln("error: 3MF export failed")
		return 1
	}
	fmt.printf("Wrote 3MF: %s (%d tris)\n", args[1], m.tri_count)
	return 0
}

cmd_export_glb :: proc(args: []string) -> int {
	if len(args) < 2 { fmt.eprintln("usage: hw_cad export-glb <in.stl|in.obj> <out.glb> [--flat]"); return 2 }
	smooth := true
	for i := 2; i < len(args); i += 1 {
		if args[i] == "--flat" { smooth = false }
	}
	lower := strings.to_lower(args[0], context.temp_allocator)
	m: mesh.Tri_Mesh
	msg: string
	ok: bool
	if strings.has_suffix(lower, ".obj") {
		m, msg, ok = mesh.obj_load_file(args[0], context.allocator, false)
	} else {
		m, msg, ok = mesh.stl_load_file(args[0], context.allocator, false)
	}
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	if !mesh.glb_write_file(args[1], &m, "hw_cad_mesh", {0.72, 0.71, 0.68, 1.0}, smooth, 45.0) {
		fmt.eprintln("error: GLB export failed")
		return 1
	}
	fmt.printf("Wrote GLB: %s (%d tris, smooth=%v)\n", args[1], m.tri_count, smooth)
	return 0
}

cmd_export_step :: proc(args: []string) -> int {
	if len(args) < 2 { fmt.eprintln("usage: hw_cad export-step <in.stl> <out.step> [--name PART]"); return 2 }
	part_name := "hw_cad_part"
	for i := 2; i + 1 < len(args); i += 1 {
		if args[i] == "--name" { part_name = args[i + 1]; i += 1 }
	}
	m, msg, ok := mesh.stl_load_file(args[0], context.allocator, true)
	if !ok { fmt.eprintln("error:", msg); return 1 }
	defer mesh.mesh_destroy(&m)
	if !brep.write_step_ap242_file(args[1], &m, part_name) {
		fmt.eprintln("error: STEP export failed")
		return 1
	}
	fmt.printf("Wrote STEP AP242: %s (%d facets)\n", args[1], m.tri_count)
	return 0
}

cmd_reverse_brep :: proc(args: []string) -> int {
	if len(args) < 2 {
		fmt.eprintln("usage: hw_cad reverse-brep <in.stl|in.obj|in.3mf> <out.step> [--name PART]")
		return 2
	}
	in_path := args[0]
	out_path := args[1]
	part_name := "reversed_brep"
	for i := 2; i < len(args); i += 1 {
		if args[i] == "--name" && i + 1 < len(args) {
			part_name = args[i + 1]
			i += 1
		}
	}
	m, lmsg, lok := cli_load_mesh_any(in_path)
	if !lok {
		fmt.eprintln("error:", lmsg)
		return 1
	}
	defer mesh.mesh_destroy(&m)
	lo := [3]f64{f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}
	w := f64(m.bounds_max[0] - m.bounds_min[0])
	d := f64(m.bounds_max[1] - m.bounds_min[1])
	h := f64(m.bounds_max[2] - m.bounds_min[2])
	corner := brep.detect_vertical_corner_radius(&m)
	chamfer := brep.Corner_Chamfer_Result{}
	if !corner.detected {
		chamfer = brep.detect_vertical_corner_chamfer(&m)
	}
	fr := brep.recognize_mesh_features(&m)
	defer brep.feature_recognition_destroy(&fr)
	holes := make([dynamic]brep.TBRep_Hole, 0, 8, context.temp_allocator)
	for f in fr.features {
		if f.kind != .Cylinder_Hole { continue }
		if math.abs(f.normal[2]) < 0.999 { continue }
		append(&holes, brep.TBRep_Hole{center = {f.centroid[0], f.centroid[1]}, radius = f.radius})
	}
	solid: brep.TBRep_Solid
	berr := ""
	bok := false
	if corner.detected {
		solid, berr, bok = brep.tbrep_make_rounded_plate_with_holes(part_name, lo, w, d, h, corner.radius_mm, holes[:], 12, 32)
	} else if chamfer.detected {
		solid, berr, bok = brep.tbrep_make_chamfered_plate_with_holes(part_name, lo, w, d, h, chamfer.chamfer_mm, holes[:], 32)
	} else {
		solid, berr, bok = brep.tbrep_make_plate_with_holes(part_name, lo, {w, d, h}, holes[:], 32)
	}
	if !bok {
		fmt.eprintln("error: reverse-brep solid build failed:", berr)
		return 1
	}
	defer brep.tbrep_destroy(&solid)
	step_txt, eok := brep.export_tbrep_solid_step(&solid)
	if !eok {
		fmt.eprintln("error: AP242 ADVANCED_FACE export failed")
		return 1
	}
	defer delete(step_txt)
	werr, wok := brep.write_analytic_step_file(out_path, step_txt)
	if !wok {
		fmt.eprintln("error:", werr)
		return 1
	}
	fmt.printf("Wrote reversed AP242 B-rep: %s (%d faces, corner_r=%.2f mm, chamfer=%.2f mm, holes=%d, %d bytes)\n",
		out_path, len(solid.faces), corner.radius_mm if corner.detected else 0.0, chamfer.chamfer_mm if chamfer.detected else 0.0, len(holes), len(step_txt))
	return 0
}

cmd_export_brep :: proc(args: []string) -> int {
	if len(args) < 3 {
		fmt.eprintln("usage: hw_cad export-brep <box sx sy sz | cylinder r h | sphere r | cone r h | frustum rb rt h | torus R r | rounded-plate w d h r | chamfered-plate w d h c | box-hole sx sy sz hx hy hr | tube outer_r inner_r h | flange-bushing flange_r boss_r bore_r flange_h boss_h | l-bracket width leg_x leg_z t | u-channel length width height t | pocket-plate w d h px py pw pd pdepth | tslot-plate length width height mouth_w neck_h slot_w slot_h | dovetail-plate length width height top_w bot_w slot_depth | rib-plate w d base_h rib_t rib_h | counterbore-plate w d h hx hy hole_r cb_r cb_depth | boss-plate w d h bx by boss_r boss_h bore_r | stair-block width run_x rise_z steps | rect-tube w d h wall | hex-prism across_flats h | hex-standoff across_flats bore_r h | stepped-shaft r1 h1 r2 h2 r3 h3 | slotted-plate w d h sx sy sw sd | c-channel length width height lip t | angle-gusset thickness leg_x leg_z | hollow-sphere outer_r inner_r | multi-slot-plate w d h count slot_w slot_d | bolt-circle-plate w d h bolt_count pcd_r bolt_r center_bore_r | mounting-plate w d h inset corner_r center_bore_r | pipe-flange outer_r bore_r thickness bolt_count pcd_r bolt_r | bolted-flange-hub flange_r hub_r bore_r flange_h hub_h bolt_count pcd_r bolt_r | bearing-housing outer_r seat_r bore_r seat_depth web_h | flange-spool flange_r barrel_r bore_r flange_h barrel_h | u-clevis width depth base_h ear_h wall_t pin_r> <out.step> [--name PART]")
		return 2
	}
	shape := args[0]
	part_name := "hw_cad_brep"
	clean := make([dynamic]string, 0, len(args) - 1, context.temp_allocator)
	for i := 1; i < len(args); i += 1 {
		if args[i] == "--name" {
			if i + 1 >= len(args) {
				fmt.eprintln("error: --name needs a value")
				return 2
			}
			part_name = args[i + 1]
			i += 1
			continue
		}
		append(&clean, args[i])
	}
	parse_arg :: proc(s: string) -> (v: f64, ok: bool) {
		val, pok := strconv.parse_f64(s)
		return val, pok && !math.is_nan(val) && !math.is_inf(val, 0)
	}
	step_txt := ""
	ok := false
	out_path := ""
	switch shape {
	case "box":
		if len(clean) != 4 {
			fmt.eprintln("usage: hw_cad export-brep box <sx> <sy> <sz> <out.step> [--name PART]")
			return 2
		}
		sx, ok1 := parse_arg(clean[0])
		sy, ok2 := parse_arg(clean[1])
		sz, ok3 := parse_arg(clean[2])
		out_path = clean[3]
		if !ok1 || !ok2 || !ok3 { fmt.eprintln("error: box dimensions must be finite numbers"); return 2 }
		step_txt, ok = brep.export_analytic_box_step(part_name, {0, 0, 0}, {sx, sy, sz})
	case "cylinder":
		if len(clean) != 3 {
			fmt.eprintln("usage: hw_cad export-brep cylinder <r> <h> <out.step> [--name PART]")
			return 2
		}
		r, ok1 := parse_arg(clean[0])
		h, ok2 := parse_arg(clean[1])
		out_path = clean[2]
		if !ok1 || !ok2 { fmt.eprintln("error: cylinder dimensions must be finite numbers"); return 2 }
		step_txt, ok = brep.export_analytic_cylinder_step(part_name, {0, 0, 0}, r, h)
	case "sphere":
		if len(clean) != 2 {
			fmt.eprintln("usage: hw_cad export-brep sphere <r> <out.step> [--name PART]")
			return 2
		}
		r, ok1 := parse_arg(clean[0])
		out_path = clean[1]
		if !ok1 { fmt.eprintln("error: sphere radius must be a finite number"); return 2 }
		step_txt, ok = brep.export_analytic_sphere_step(part_name, {0, 0, 0}, r)
	case "box-hole":
		if len(clean) != 7 {
			fmt.eprintln("usage: hw_cad export-brep box-hole <sx> <sy> <sz> <hx> <hy> <hr> <out.step> [--name PART]")
			return 2
		}
		sx, ok1 := parse_arg(clean[0])
		sy, ok2 := parse_arg(clean[1])
		sz, ok3 := parse_arg(clean[2])
		hx, ok4 := parse_arg(clean[3])
		hy, ok5 := parse_arg(clean[4])
		hr, ok6 := parse_arg(clean[5])
		out_path = clean[6]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 { fmt.eprintln("error: box-hole parameters must be finite numbers"); return 2 }
		step_txt, ok = brep.export_analytic_box_with_hole_step(part_name, {0, 0, 0}, {sx, sy, sz}, {hx, hy}, hr)
	case "cone":
		if len(clean) != 3 {
			fmt.eprintln("usage: hw_cad export-brep cone <r> <h> <out.step> [--name PART]")
			return 2
		}
		r, ok1 := parse_arg(clean[0])
		h, ok2 := parse_arg(clean[1])
		out_path = clean[2]
		if !ok1 || !ok2 { fmt.eprintln("error: cone dimensions must be finite numbers"); return 2 }
		step_txt, ok = brep.export_analytic_cone_step(part_name, {0, 0, 0}, r, h)
	case "frustum":
		if len(clean) != 4 {
			fmt.eprintln("usage: hw_cad export-brep frustum <r_bot> <r_top> <h> <out.step> [--name PART]")
			return 2
		}
		rb, ok1 := parse_arg(clean[0])
		rt, ok2 := parse_arg(clean[1])
		h, ok3 := parse_arg(clean[2])
		out_path = clean[3]
		if !ok1 || !ok2 || !ok3 { fmt.eprintln("error: frustum dimensions must be finite numbers"); return 2 }
		step_txt, ok = brep.export_analytic_frustum_step(part_name, {0, 0, 0}, rb, rt, h)
	case "torus":
		if len(clean) != 3 {
			fmt.eprintln("usage: hw_cad export-brep torus <major_r> <minor_r> <out.step> [--name PART]")
			return 2
		}
		mr, ok1 := parse_arg(clean[0])
		nr, ok2 := parse_arg(clean[1])
		out_path = clean[2]
		if !ok1 || !ok2 { fmt.eprintln("error: torus radii must be finite numbers"); return 2 }
		step_txt, ok = brep.export_analytic_torus_step(part_name, {0, 0, 0}, mr, nr)
	case "rounded-plate":
		if len(clean) != 5 {
			fmt.eprintln("usage: hw_cad export-brep rounded-plate <w> <d> <h> <corner_r> <out.step> [--name PART]")
			return 2
		}
		rw, ok1 := parse_arg(clean[0])
		rd, ok2 := parse_arg(clean[1])
		rh, ok3 := parse_arg(clean[2])
		rr, ok4 := parse_arg(clean[3])
		out_path = clean[4]
		if !ok1 || !ok2 || !ok3 || !ok4 { fmt.eprintln("error: rounded-plate dimensions must be finite numbers"); return 2 }
		rp_solid, rp_ok := brep.tbrep_make_rounded_plate(part_name, {0, 0, 0}, rw, rd, rh, rr, 12)
		if rp_ok {
			defer brep.tbrep_destroy(&rp_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&rp_solid)
		}
	case "chamfered-plate":
		if len(clean) != 5 {
			fmt.eprintln("usage: hw_cad export-brep chamfered-plate <w> <d> <h> <chamfer> <out.step> [--name PART]")
			return 2
		}
		cw, ok1 := parse_arg(clean[0])
		cd, ok2 := parse_arg(clean[1])
		ch, ok3 := parse_arg(clean[2])
		cc, ok4 := parse_arg(clean[3])
		out_path = clean[4]
		if !ok1 || !ok2 || !ok3 || !ok4 { fmt.eprintln("error: chamfered-plate dimensions must be finite numbers"); return 2 }
		cp_solid, cp_ok := brep.tbrep_make_chamfered_plate(part_name, {0, 0, 0}, cw, cd, ch, cc)
		if cp_ok {
			defer brep.tbrep_destroy(&cp_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&cp_solid)
		}
	case "tube":
		if len(clean) != 4 {
			fmt.eprintln("usage: hw_cad export-brep tube <outer_r> <inner_r> <h> <out.step> [--name PART]")
			return 2
		}
		outer_r, ok1 := parse_arg(clean[0])
		inner_r, ok2 := parse_arg(clean[1])
		h, ok3 := parse_arg(clean[2])
		out_path = clean[3]
		if !ok1 || !ok2 || !ok3 { fmt.eprintln("error: tube dimensions must be finite numbers"); return 2 }
		tube_solid, tube_ok := brep.tbrep_make_tube(part_name, {0, 0, 0}, outer_r, inner_r, h)
		if tube_ok {
			defer brep.tbrep_destroy(&tube_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&tube_solid)
		}
	case "flange-bushing":
		if len(clean) != 6 {
			fmt.eprintln("usage: hw_cad export-brep flange-bushing <flange_r> <boss_r> <bore_r> <flange_h> <boss_h> <out.step> [--name PART]")
			return 2
		}
		flange_r, ok1 := parse_arg(clean[0])
		boss_r, ok2 := parse_arg(clean[1])
		bore_r, ok3 := parse_arg(clean[2])
		flange_h, ok4 := parse_arg(clean[3])
		boss_h, ok5 := parse_arg(clean[4])
		out_path = clean[5]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 { fmt.eprintln("error: flange-bushing dimensions must be finite numbers"); return 2 }
		fb_solid, fb_ok := brep.tbrep_make_flange_bushing(part_name, {0, 0, 0}, flange_r, boss_r, bore_r, flange_h, boss_h)
		if fb_ok {
			defer brep.tbrep_destroy(&fb_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&fb_solid)
		}
	case "l-bracket":
		if len(clean) != 5 {
			fmt.eprintln("usage: hw_cad export-brep l-bracket <width> <leg_x> <leg_z> <t> <out.step> [--name PART]")
			return 2
		}
		lw, ok1 := parse_arg(clean[0])
		lx, ok2 := parse_arg(clean[1])
		lz, ok3 := parse_arg(clean[2])
		lt, ok4 := parse_arg(clean[3])
		out_path = clean[4]
		if !ok1 || !ok2 || !ok3 || !ok4 { fmt.eprintln("error: l-bracket dimensions must be finite numbers"); return 2 }
		lb_solid, lb_ok := brep.tbrep_make_l_bracket(part_name, {0, 0, 0}, lw, lx, lz, lt)
		if lb_ok {
			defer brep.tbrep_destroy(&lb_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&lb_solid)
		}
	case "u-channel":
		if len(clean) != 5 {
			fmt.eprintln("usage: hw_cad export-brep u-channel <length> <width> <height> <t> <out.step> [--name PART]")
			return 2
		}
		ul, ok1 := parse_arg(clean[0])
		uw, ok2 := parse_arg(clean[1])
		uh, ok3 := parse_arg(clean[2])
		ut, ok4 := parse_arg(clean[3])
		out_path = clean[4]
		if !ok1 || !ok2 || !ok3 || !ok4 { fmt.eprintln("error: u-channel dimensions must be finite numbers"); return 2 }
		uc_solid, uc_ok := brep.tbrep_make_u_channel(part_name, {0, 0, 0}, ul, uw, uh, ut)
		if uc_ok {
			defer brep.tbrep_destroy(&uc_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&uc_solid)
		}
	case "pocket-plate":
		if len(clean) != 9 {
			fmt.eprintln("usage: hw_cad export-brep pocket-plate <w> <d> <h> <px> <py> <pw> <pd> <pdepth> <out.step> [--name PART]")
			return 2
		}
		pw_plate, ok1 := parse_arg(clean[0])
		pd_plate, ok2 := parse_arg(clean[1])
		ph_plate, ok3 := parse_arg(clean[2])
		ppx, ok4 := parse_arg(clean[3])
		ppy, ok5 := parse_arg(clean[4])
		ppw, ok6 := parse_arg(clean[5])
		ppd, ok7 := parse_arg(clean[6])
		ppdepth, ok8 := parse_arg(clean[7])
		out_path = clean[8]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 || !ok7 || !ok8 { fmt.eprintln("error: pocket-plate dimensions must be finite numbers"); return 2 }
		pp_solid, pp_err, pp_ok := brep.tbrep_make_pocket_plate(part_name, {0, 0, 0}, {pw_plate, pd_plate, ph_plate}, {ppx, ppy}, {ppw, ppd}, ppdepth)
		if pp_ok {
			defer brep.tbrep_destroy(&pp_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&pp_solid)
		} else if len(pp_err) > 0 {
			fmt.eprintln("error:", pp_err)
			return 1
		}
	case "tslot-plate":
		if len(clean) != 8 {
			fmt.eprintln("usage: hw_cad export-brep tslot-plate <length> <width> <height> <mouth_w> <neck_h> <slot_w> <slot_h> <out.step> [--name PART]")
			return 2
		}
		ts_length, ok1 := parse_arg(clean[0])
		ts_width, ok2 := parse_arg(clean[1])
		ts_height, ok3 := parse_arg(clean[2])
		ts_mouth_w, ok4 := parse_arg(clean[3])
		ts_neck_h, ok5 := parse_arg(clean[4])
		ts_slot_w, ok6 := parse_arg(clean[5])
		ts_slot_h, ok7 := parse_arg(clean[6])
		out_path = clean[7]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 || !ok7 { fmt.eprintln("error: tslot-plate dimensions must be finite numbers"); return 2 }
		ts_solid, ts_ok := brep.tbrep_make_tslot_plate(part_name, {0, 0, 0}, ts_length, ts_width, ts_height, ts_mouth_w, ts_neck_h, ts_slot_w, ts_slot_h)
		if ts_ok {
			defer brep.tbrep_destroy(&ts_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&ts_solid)
		}
	case "dovetail-plate":
		if len(clean) != 7 {
			fmt.eprintln("usage: hw_cad export-brep dovetail-plate <length> <width> <height> <top_w> <bot_w> <slot_depth> <out.step> [--name PART]")
			return 2
		}
		dt_length, ok1 := parse_arg(clean[0])
		dt_width, ok2 := parse_arg(clean[1])
		dt_height, ok3 := parse_arg(clean[2])
		dt_top_w, ok4 := parse_arg(clean[3])
		dt_bot_w, ok5 := parse_arg(clean[4])
		dt_slot_depth, ok6 := parse_arg(clean[5])
		out_path = clean[6]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 { fmt.eprintln("error: dovetail-plate dimensions must be finite numbers"); return 2 }
		dt_solid, dt_ok := brep.tbrep_make_dovetail_plate(part_name, {0, 0, 0}, dt_length, dt_width, dt_height, dt_top_w, dt_bot_w, dt_slot_depth)
		if dt_ok {
			defer brep.tbrep_destroy(&dt_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&dt_solid)
		}
	case "rib-plate":
		if len(clean) != 6 {
			fmt.eprintln("usage: hw_cad export-brep rib-plate <w> <d> <base_h> <rib_t> <rib_h> <out.step> [--name PART]")
			return 2
		}
		rb_w, ok1 := parse_arg(clean[0])
		rb_d, ok2 := parse_arg(clean[1])
		rb_base_h, ok3 := parse_arg(clean[2])
		rb_rib_t, ok4 := parse_arg(clean[3])
		rb_rib_h, ok5 := parse_arg(clean[4])
		out_path = clean[5]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 { fmt.eprintln("error: rib-plate dimensions must be finite numbers"); return 2 }
		rb_solid, rb_ok := brep.tbrep_make_rib_plate(part_name, {0, 0, 0}, rb_w, rb_d, rb_base_h, rb_rib_t, rb_rib_h)
		if rb_ok {
			defer brep.tbrep_destroy(&rb_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&rb_solid)
		}
	case "counterbore-plate":
		if len(clean) != 9 {
			fmt.eprintln("usage: hw_cad export-brep counterbore-plate <w> <d> <h> <hx> <hy> <hole_r> <cb_r> <cb_depth> <out.step> [--name PART]")
			return 2
		}
		cb_w, ok1 := parse_arg(clean[0])
		cb_d, ok2 := parse_arg(clean[1])
		cb_h, ok3 := parse_arg(clean[2])
		cb_hx, ok4 := parse_arg(clean[3])
		cb_hy, ok5 := parse_arg(clean[4])
		cb_hole_r, ok6 := parse_arg(clean[5])
		cb_cb_r, ok7 := parse_arg(clean[6])
		cb_cb_depth, ok8 := parse_arg(clean[7])
		out_path = clean[8]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 || !ok7 || !ok8 { fmt.eprintln("error: counterbore-plate dimensions must be finite numbers"); return 2 }
		cb_cbores := [1]brep.TBRep_Counterbore{{center = {cb_hx, cb_hy}, hole_r = cb_hole_r, cb_r = cb_cb_r, cb_depth = cb_cb_depth}}
		cb_solid, cb_err, cb_ok := brep.tbrep_make_counterbore_plate(part_name, {0, 0, 0}, {cb_w, cb_d, cb_h}, cb_cbores[:])
		if cb_ok {
			defer brep.tbrep_destroy(&cb_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&cb_solid)
		} else if len(cb_err) > 0 {
			fmt.eprintln("error:", cb_err)
			return 1
		}
	case "boss-plate":
		if len(clean) != 9 {
			fmt.eprintln("usage: hw_cad export-brep boss-plate <w> <d> <h> <bx> <by> <boss_r> <boss_h> <bore_r> <out.step> [--name PART]")
			return 2
		}
		bs_w, ok1 := parse_arg(clean[0])
		bs_d, ok2 := parse_arg(clean[1])
		bs_h, ok3 := parse_arg(clean[2])
		bs_bx, ok4 := parse_arg(clean[3])
		bs_by, ok5 := parse_arg(clean[4])
		bs_boss_r, ok6 := parse_arg(clean[5])
		bs_boss_h, ok7 := parse_arg(clean[6])
		bs_bore_r, ok8 := parse_arg(clean[7])
		out_path = clean[8]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 || !ok7 || !ok8 { fmt.eprintln("error: boss-plate dimensions must be finite numbers"); return 2 }
		bs_solid, bs_err, bs_ok := brep.tbrep_make_boss_plate(part_name, {0, 0, 0}, {bs_w, bs_d, bs_h}, {bs_bx, bs_by}, bs_boss_r, bs_boss_h, bs_bore_r)
		if bs_ok {
			defer brep.tbrep_destroy(&bs_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&bs_solid)
		} else if len(bs_err) > 0 {
			fmt.eprintln("error:", bs_err)
			return 1
		}
	case "stair-block":
		if len(clean) != 5 {
			fmt.eprintln("usage: hw_cad export-brep stair-block <width> <run_x> <rise_z> <steps> <out.step> [--name PART]")
			return 2
		}
		sb_width, ok1 := parse_arg(clean[0])
		sb_run_x, ok2 := parse_arg(clean[1])
		sb_rise_z, ok3 := parse_arg(clean[2])
		sb_steps, sb_steps_ok := strconv.parse_int(clean[3])
		out_path = clean[4]
		if !ok1 || !ok2 || !ok3 { fmt.eprintln("error: stair-block dimensions must be finite numbers"); return 2 }
		if !sb_steps_ok { fmt.eprintln("error: stair-block steps must be an integer"); return 2 }
		sb_solid, sb_ok := brep.tbrep_make_stair_block(part_name, {0, 0, 0}, sb_width, sb_run_x, sb_rise_z, int(sb_steps))
		if sb_ok {
			defer brep.tbrep_destroy(&sb_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&sb_solid)
		}
	case "rect-tube":
		if len(clean) != 5 {
			fmt.eprintln("usage: hw_cad export-brep rect-tube <w> <d> <h> <wall> <out.step> [--name PART]")
			return 2
		}
		rt_w, ok1 := parse_arg(clean[0])
		rt_d, ok2 := parse_arg(clean[1])
		rt_h, ok3 := parse_arg(clean[2])
		rt_wall, ok4 := parse_arg(clean[3])
		out_path = clean[4]
		if !ok1 || !ok2 || !ok3 || !ok4 { fmt.eprintln("error: rect-tube dimensions must be finite numbers"); return 2 }
		rt_solid, rt_ok := brep.tbrep_make_rect_tube(part_name, {0, 0, 0}, rt_w, rt_d, rt_h, rt_wall)
		if rt_ok {
			defer brep.tbrep_destroy(&rt_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&rt_solid)
		}
	case "hex-prism":
		if len(clean) != 3 {
			fmt.eprintln("usage: hw_cad export-brep hex-prism <across_flats> <h> <out.step> [--name PART]")
			return 2
		}
		hp_af, ok1 := parse_arg(clean[0])
		hp_h, ok2 := parse_arg(clean[1])
		out_path = clean[2]
		if !ok1 || !ok2 { fmt.eprintln("error: hex-prism dimensions must be finite numbers"); return 2 }
		hp_solid, hp_ok := brep.tbrep_make_hex_prism(part_name, {0, 0}, 0, hp_af, hp_h)
		if hp_ok {
			defer brep.tbrep_destroy(&hp_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&hp_solid)
		}
	case "hex-standoff":
		if len(clean) != 4 {
			fmt.eprintln("usage: hw_cad export-brep hex-standoff <across_flats> <bore_r> <h> <out.step> [--name PART]")
			return 2
		}
		hs_af, ok1 := parse_arg(clean[0])
		hs_bore_r, ok2 := parse_arg(clean[1])
		hs_h, ok3 := parse_arg(clean[2])
		out_path = clean[3]
		if !ok1 || !ok2 || !ok3 { fmt.eprintln("error: hex-standoff dimensions must be finite numbers"); return 2 }
		hs_solid, hs_ok := brep.tbrep_make_hex_standoff(part_name, {0, 0}, 0, hs_af, hs_bore_r, hs_h, 32)
		if hs_ok {
			defer brep.tbrep_destroy(&hs_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&hs_solid)
		}
	case "stepped-shaft":
		if len(clean) != 7 {
			fmt.eprintln("usage: hw_cad export-brep stepped-shaft <r1> <h1> <r2> <h2> <r3> <h3> <out.step> [--name PART]")
			return 2
		}
		ss_r1, ok1 := parse_arg(clean[0])
		ss_h1, ok2 := parse_arg(clean[1])
		ss_r2, ok3 := parse_arg(clean[2])
		ss_h2, ok4 := parse_arg(clean[3])
		ss_r3, ok5 := parse_arg(clean[4])
		ss_h3, ok6 := parse_arg(clean[5])
		out_path = clean[6]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 { fmt.eprintln("error: stepped-shaft dimensions must be finite numbers"); return 2 }
		ss_solid, ss_ok := brep.tbrep_make_stepped_shaft(part_name, {0, 0, 0}, ss_r1, ss_h1, ss_r2, ss_h2, ss_r3, ss_h3)
		if ss_ok {
			defer brep.tbrep_destroy(&ss_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&ss_solid)
		}
	case "slotted-plate":
		if len(clean) != 8 {
			fmt.eprintln("usage: hw_cad export-brep slotted-plate <w> <d> <h> <sx> <sy> <sw> <sd> <out.step> [--name PART]")
			return 2
		}
		sp_w, ok1 := parse_arg(clean[0])
		sp_d, ok2 := parse_arg(clean[1])
		sp_h, ok3 := parse_arg(clean[2])
		sp_sx, ok4 := parse_arg(clean[3])
		sp_sy, ok5 := parse_arg(clean[4])
		sp_sw, ok6 := parse_arg(clean[5])
		sp_sd, ok7 := parse_arg(clean[6])
		out_path = clean[7]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 || !ok7 { fmt.eprintln("error: slotted-plate dimensions must be finite numbers"); return 2 }
		sp_solid, sp_ok := brep.tbrep_make_slotted_plate(part_name, {0, 0, 0}, sp_w, sp_d, sp_h, sp_sx, sp_sy, sp_sw, sp_sd)
		if sp_ok {
			defer brep.tbrep_destroy(&sp_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&sp_solid)
		}
	case "c-channel":
		if len(clean) != 6 {
			fmt.eprintln("usage: hw_cad export-brep c-channel <length> <width> <height> <lip> <t> <out.step> [--name PART]")
			return 2
		}
		cc_length, ok1 := parse_arg(clean[0])
		cc_width, ok2 := parse_arg(clean[1])
		cc_height, ok3 := parse_arg(clean[2])
		cc_lip, ok4 := parse_arg(clean[3])
		cc_t, ok5 := parse_arg(clean[4])
		out_path = clean[5]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 { fmt.eprintln("error: c-channel dimensions must be finite numbers"); return 2 }
		cc_solid, cc_ok := brep.tbrep_make_c_channel(part_name, {0, 0, 0}, cc_length, cc_width, cc_height, cc_lip, cc_t)
		if cc_ok {
			defer brep.tbrep_destroy(&cc_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&cc_solid)
		}
	case "angle-gusset":
		if len(clean) != 4 {
			fmt.eprintln("usage: hw_cad export-brep angle-gusset <thickness> <leg_x> <leg_z> <out.step> [--name PART]")
			return 2
		}
		ag_thickness, ok1 := parse_arg(clean[0])
		ag_leg_x, ok2 := parse_arg(clean[1])
		ag_leg_z, ok3 := parse_arg(clean[2])
		out_path = clean[3]
		if !ok1 || !ok2 || !ok3 { fmt.eprintln("error: angle-gusset dimensions must be finite numbers"); return 2 }
		ag_solid, ag_ok := brep.tbrep_make_angle_gusset(part_name, {0, 0, 0}, ag_thickness, ag_leg_x, ag_leg_z)
		if ag_ok {
			defer brep.tbrep_destroy(&ag_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&ag_solid)
		}
	case "hollow-sphere":
		if len(clean) != 3 {
			fmt.eprintln("usage: hw_cad export-brep hollow-sphere <outer_r> <inner_r> <out.step> [--name PART]")
			return 2
		}
		hsp_outer_r, ok1 := parse_arg(clean[0])
		hsp_inner_r, ok2 := parse_arg(clean[1])
		out_path = clean[2]
		if !ok1 || !ok2 { fmt.eprintln("error: hollow-sphere radii must be finite numbers"); return 2 }
		hsp_solid, hsp_ok := brep.tbrep_make_hollow_sphere(part_name, {0, 0, 0}, hsp_outer_r, hsp_inner_r, context.allocator)
		if hsp_ok {
			defer brep.tbrep_destroy(&hsp_solid)
			step_txt, ok = brep.export_tbrep_solid_step(&hsp_solid)
		}
	case "multi-slot-plate":
		if len(clean) != 7 {
			fmt.eprintln("usage: hw_cad export-brep multi-slot-plate <w> <d> <h> <count> <slot_w> <slot_d> <out.step> [--name PART]")
			return 2
		}
		msl_w, ok1 := parse_arg(clean[0])
		msl_d, ok2 := parse_arg(clean[1])
		msl_h, ok3 := parse_arg(clean[2])
		msl_count, msl_count_ok := strconv.parse_int(clean[3])
		msl_slot_w, ok5 := parse_arg(clean[4])
		msl_slot_d, ok6 := parse_arg(clean[5])
		out_path = clean[6]
		if !ok1 || !ok2 || !ok3 || !ok5 || !ok6 { fmt.eprintln("error: multi-slot-plate dimensions must be finite numbers"); return 2 }
		if !msl_count_ok || msl_count < 0 || msl_count > 16 {
			fmt.eprintln("error: multi-slot-plate count must be an integer in 0..16:", clean[3])
			return 2
		}
		// count evenly spaced slots centered along X with equal margins on both sides.
		msl_n := int(msl_count)
		slots := make([]brep.TBRep_Slot, msl_n)
		defer delete(slots)
		msl_margin := (msl_w - f64(msl_n) * msl_slot_w) / f64(msl_n + 1)
		for k in 0 ..< msl_n {
			slots[k] = brep.TBRep_Slot{
				x = msl_margin * f64(k + 1) + msl_slot_w * f64(k),
				y = (msl_d - msl_slot_d) * 0.5,
				w = msl_slot_w,
				d = msl_slot_d,
			}
		}
		msl_solid, msl_err, msl_ok := brep.tbrep_make_multi_slot_plate(part_name, {0, 0, 0}, msl_w, msl_d, msl_h, slots, context.allocator)
		if !msl_ok {
			fmt.eprintln("error:", msl_err)
			return 1
		}
		defer brep.tbrep_destroy(&msl_solid)
		step_txt, ok = brep.export_tbrep_solid_step(&msl_solid)
	case "bolt-circle-plate":
		if len(clean) != 8 {
			fmt.eprintln("usage: hw_cad export-brep bolt-circle-plate <w> <d> <h> <bolt_count> <pcd_r> <bolt_r> <center_bore_r> <out.step> [--name PART]")
			return 2
		}
		bcp_w, ok1 := parse_arg(clean[0])
		bcp_d, ok2 := parse_arg(clean[1])
		bcp_h, ok3 := parse_arg(clean[2])
		bcp_count, bcp_count_ok := strconv.parse_int(clean[3])
		bcp_pcd_r, ok5 := parse_arg(clean[4])
		bcp_bolt_r, ok6 := parse_arg(clean[5])
		bcp_bore_r, ok7 := parse_arg(clean[6])
		out_path = clean[7]
		if !ok1 || !ok2 || !ok3 || !ok5 || !ok6 || !ok7 { fmt.eprintln("error: bolt-circle-plate dimensions must be finite numbers"); return 2 }
		if !bcp_count_ok {
			fmt.eprintln("error: bolt-circle-plate bolt_count must be an integer:", clean[3])
			return 2
		}
		bcp_solid, bcp_err, bcp_ok := brep.tbrep_make_bolt_circle_plate(part_name, {0, 0, 0}, {bcp_w, bcp_d, bcp_h}, int(bcp_count), bcp_pcd_r, bcp_bolt_r, bcp_bore_r, 32, context.allocator)
		if !bcp_ok {
			fmt.eprintln("error:", bcp_err)
			return 1
		}
		defer brep.tbrep_destroy(&bcp_solid)
		step_txt, ok = brep.export_tbrep_solid_step(&bcp_solid)
	case "mounting-plate":
		if len(clean) != 7 {
			fmt.eprintln("usage: hw_cad export-brep mounting-plate <w> <d> <h> <inset> <corner_r> <center_bore_r> <out.step> [--name PART]")
			return 2
		}
		mp_w, ok1 := parse_arg(clean[0])
		mp_d, ok2 := parse_arg(clean[1])
		mp_h, ok3 := parse_arg(clean[2])
		mp_inset, ok4 := parse_arg(clean[3])
		mp_corner_r, ok5 := parse_arg(clean[4])
		mp_bore_r, ok6 := parse_arg(clean[5])
		out_path = clean[6]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 { fmt.eprintln("error: mounting-plate dimensions must be finite numbers"); return 2 }
		mp_solid, mp_err, mp_ok := brep.tbrep_make_mounting_plate(part_name, {0, 0, 0}, {mp_w, mp_d, mp_h}, mp_inset, mp_corner_r, mp_bore_r, 32, context.allocator)
		if !mp_ok {
			fmt.eprintln("error:", mp_err)
			return 1
		}
		defer brep.tbrep_destroy(&mp_solid)
		step_txt, ok = brep.export_tbrep_solid_step(&mp_solid)
	case "pipe-flange":
		if len(clean) != 7 {
			fmt.eprintln("usage: hw_cad export-brep pipe-flange <outer_r> <bore_r> <thickness> <bolt_count> <pcd_r> <bolt_r> <out.step> [--name PART]")
			return 2
		}
		pf_outer_r, ok1 := parse_arg(clean[0])
		pf_bore_r, ok2 := parse_arg(clean[1])
		pf_thick, ok3 := parse_arg(clean[2])
		pf_count, pf_count_ok := strconv.parse_int(clean[3])
		pf_pcd_r, ok5 := parse_arg(clean[4])
		pf_bolt_r, ok6 := parse_arg(clean[5])
		out_path = clean[6]
		if !ok1 || !ok2 || !ok3 || !ok5 || !ok6 { fmt.eprintln("error: pipe-flange dimensions must be finite numbers"); return 2 }
		if !pf_count_ok { fmt.eprintln("error: pipe-flange bolt_count must be an integer:", clean[3]); return 2 }
		pf_solid, pf_err, pf_ok := brep.tbrep_make_pipe_flange(part_name, {0, 0, 0}, pf_outer_r, pf_bore_r, pf_thick, int(pf_count), pf_pcd_r, pf_bolt_r, 32, context.allocator)
		if !pf_ok {
			fmt.eprintln("error:", pf_err)
			return 1
		}
		defer brep.tbrep_destroy(&pf_solid)
		step_txt, ok = brep.export_tbrep_solid_step(&pf_solid)
	case "bolted-flange-hub":
		if len(clean) != 9 {
			fmt.eprintln("usage: hw_cad export-brep bolted-flange-hub <flange_r> <hub_r> <bore_r> <flange_h> <hub_h> <bolt_count> <pcd_r> <bolt_r> <out.step> [--name PART]")
			return 2
		}
		bfh_flange_r, ok1 := parse_arg(clean[0])
		bfh_hub_r, ok2 := parse_arg(clean[1])
		bfh_bore_r, ok3 := parse_arg(clean[2])
		bfh_flange_h, ok4 := parse_arg(clean[3])
		bfh_hub_h, ok5 := parse_arg(clean[4])
		bfh_count, bfh_count_ok := strconv.parse_int(clean[5])
		bfh_pcd_r, ok7 := parse_arg(clean[6])
		bfh_bolt_r, ok8 := parse_arg(clean[7])
		out_path = clean[8]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok7 || !ok8 { fmt.eprintln("error: bolted-flange-hub dimensions must be finite numbers"); return 2 }
		if !bfh_count_ok { fmt.eprintln("error: bolted-flange-hub bolt_count must be an integer:", clean[5]); return 2 }
		bfh_solid, bfh_err, bfh_ok := brep.tbrep_make_bolted_flange_hub(part_name, {0, 0, 0}, bfh_flange_r, bfh_hub_r, bfh_bore_r, bfh_flange_h, bfh_hub_h, int(bfh_count), bfh_pcd_r, bfh_bolt_r, 32, context.allocator)
		if !bfh_ok {
			fmt.eprintln("error:", bfh_err)
			return 1
		}
		defer brep.tbrep_destroy(&bfh_solid)
		step_txt, ok = brep.export_tbrep_solid_step(&bfh_solid)
	case "bearing-housing":
		if len(clean) != 6 {
			fmt.eprintln("usage: hw_cad export-brep bearing-housing <outer_r> <seat_r> <bore_r> <seat_depth> <web_h> <out.step> [--name PART]")
			return 2
		}
		bh_outer_r, ok1 := parse_arg(clean[0])
		bh_seat_r, ok2 := parse_arg(clean[1])
		bh_bore_r, ok3 := parse_arg(clean[2])
		bh_seat_depth, ok4 := parse_arg(clean[3])
		bh_web_h, ok5 := parse_arg(clean[4])
		out_path = clean[5]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 { fmt.eprintln("error: bearing-housing dimensions must be finite numbers"); return 2 }
		bh_solid, bh_err, bh_ok := brep.tbrep_make_bearing_housing(part_name, {0, 0, 0}, bh_outer_r, bh_seat_r, bh_bore_r, bh_seat_depth, bh_web_h, 32, context.allocator)
		if !bh_ok {
			fmt.eprintln("error:", bh_err)
			return 1
		}
		defer brep.tbrep_destroy(&bh_solid)
		step_txt, ok = brep.export_tbrep_solid_step(&bh_solid)
	case "flange-spool":
		if len(clean) != 6 {
			fmt.eprintln("usage: hw_cad export-brep flange-spool <flange_r> <barrel_r> <bore_r> <flange_h> <barrel_h> <out.step> [--name PART]")
			return 2
		}
		fs_flange_r, ok1 := parse_arg(clean[0])
		fs_barrel_r, ok2 := parse_arg(clean[1])
		fs_bore_r, ok3 := parse_arg(clean[2])
		fs_flange_h, ok4 := parse_arg(clean[3])
		fs_barrel_h, ok5 := parse_arg(clean[4])
		out_path = clean[5]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 { fmt.eprintln("error: flange-spool dimensions must be finite numbers"); return 2 }
		fs_solid, fs_err, fs_ok := brep.tbrep_make_flange_spool(part_name, {0, 0, 0}, fs_flange_r, fs_barrel_r, fs_bore_r, fs_flange_h, fs_barrel_h, 32, context.allocator)
		if !fs_ok {
			fmt.eprintln("error:", fs_err)
			return 1
		}
		defer brep.tbrep_destroy(&fs_solid)
		step_txt, ok = brep.export_tbrep_solid_step(&fs_solid)
	case "u-clevis":
		if len(clean) != 7 {
			fmt.eprintln("usage: hw_cad export-brep u-clevis <width> <depth> <base_h> <ear_h> <wall_t> <pin_r> <out.step> [--name PART]")
			return 2
		}
		ucv_width, ok1 := parse_arg(clean[0])
		ucv_depth, ok2 := parse_arg(clean[1])
		ucv_base_h, ok3 := parse_arg(clean[2])
		ucv_ear_h, ok4 := parse_arg(clean[3])
		ucv_wall_t, ok5 := parse_arg(clean[4])
		ucv_pin_r, ok6 := parse_arg(clean[5])
		out_path = clean[6]
		if !ok1 || !ok2 || !ok3 || !ok4 || !ok5 || !ok6 { fmt.eprintln("error: u-clevis dimensions must be finite numbers"); return 2 }
		ucv_solid, ucv_err, ucv_ok := brep.tbrep_make_clevis(part_name, {0, 0, 0}, ucv_width, ucv_depth, ucv_base_h, ucv_ear_h, ucv_wall_t, ucv_pin_r, 32, context.allocator)
		if !ucv_ok {
			fmt.eprintln("error:", ucv_err)
			return 1
		}
		defer brep.tbrep_destroy(&ucv_solid)
		step_txt, ok = brep.export_tbrep_solid_step(&ucv_solid)
	case:
		fmt.eprintln("error: unknown export-brep shape (expected box|cylinder|sphere|cone|frustum|torus|rounded-plate|chamfered-plate|box-hole|tube|flange-bushing|l-bracket|u-channel|pocket-plate|tslot-plate|dovetail-plate|rib-plate|counterbore-plate|boss-plate|stair-block|rect-tube|hex-prism|hex-standoff|stepped-shaft|slotted-plate|c-channel|angle-gusset|hollow-sphere|multi-slot-plate|bolt-circle-plate|mounting-plate|pipe-flange|bolted-flange-hub|bearing-housing|flange-spool|u-clevis):", shape)
		return 2
	}
	if !ok {
		fmt.eprintln("error: analytic AP242 B-rep export rejected invalid geometry parameters")
		return 1
	}
	defer delete(step_txt)
	if !strings.has_suffix(strings.to_lower(out_path, context.temp_allocator), ".step") {
		fmt.eprintln("error: export-brep output path must end in .step:", out_path)
		return 2
	}
	werr, wok := brep.write_analytic_step_file(out_path, step_txt)
	if !wok {
		fmt.eprintln("error:", werr)
		return 1
	}
	fmt.printf("Wrote AP242 ADVANCED_FACE STEP (%s): %s (%d bytes)\n", shape, out_path, len(step_txt))
	return 0
}

cmd_eval :: proc(args: []string) -> int {
	if len(args) < 1 { fmt.eprintln("usage: hw_cad eval <in.hwcad> [--stl out.stl] [--obj out.obj] [--glb out.glb] [--3mf out.3mf] [--step out.step] [--svg out.svg] [--hwcb out.hwcb]"); return 2 }
	stl_out, obj_out, glb_out, tmf_out, hwcb_out, step_out, svg_out := "", "", "", "", "", "", ""
	for i := 1; i + 1 < len(args); i += 1 {
		switch args[i] {
		case "--stl":  stl_out = args[i + 1]; i += 1
		case "--obj":  obj_out = args[i + 1]; i += 1
		case "--glb":  glb_out = args[i + 1]; i += 1
		case "--3mf":  tmf_out = args[i + 1]; i += 1
		case "--hwcb": hwcb_out = args[i + 1]; i += 1
		case "--step": step_out = args[i + 1]; i += 1
		case "--svg":  svg_out = args[i + 1]; i += 1
		}
	}
	data, err := os.read_entire_file_from_path(args[0], context.allocator)
	if err != nil { fmt.eprintln("error: read failed:", err); return 1 }
	defer delete(data)
	doc: ir.Document
	perr := hwcad_text.parse(string(data), &doc)
	if perr.kind != .None { fmt.eprintln("error:", perr.message); return 1 }
	defer ir.document_destroy(&doc)

	res, eerr := brep.evaluate_document(&doc)
	if eerr.kind != .None { fmt.eprintln("error:", eerr.message); return 1 }
	defer brep.eval_result_destroy(&res)
	merged := brep.eval_result_merge_mesh(&res)
	defer mesh.mesh_destroy(&merged)
	fmt.printf("eval: %s -> %d bodies, %d tris, total_vol=%.3f mm^3\n", doc.name, len(res.bodies), merged.tri_count, res.total_vol)
	if len(stl_out) > 0 {
		bin := mesh.stl_encode_binary(&merged)
		defer delete(bin)
		if werr := os.write_entire_file_from_bytes(stl_out, bin); werr != nil { fmt.eprintln("error:", werr); return 1 }
		fmt.printf("  wrote STL: %s\n", stl_out)
	}
	if len(obj_out) > 0 {
		if !mesh.obj_write_file(obj_out, &merged, true, 45.0) { fmt.eprintln("error: OBJ save failed"); return 1 }
		fmt.printf("  wrote OBJ: %s\n", obj_out)
	}
	if len(hwcb_out) > 0 {
		snap := hwcb.encode(&doc)
		defer delete(snap)
		if werr := os.write_entire_file_from_bytes(hwcb_out, snap); werr != nil { fmt.eprintln("error:", werr); return 1 }
		fmt.printf("  wrote HWCB: %s\n", hwcb_out)
	}
	if len(step_out) > 0 {
		if !brep.write_step_ap242_file(step_out, &merged, doc.name) { fmt.eprintln("error: STEP export failed"); return 1 }
		fmt.printf("  wrote STEP: %s\n", step_out)
	}
	if len(glb_out) > 0 {
		if !mesh.glb_write_file(glb_out, &merged, doc.name) { fmt.eprintln("error: GLB export failed"); return 1 }
		fmt.printf("  wrote GLB: %s\n", glb_out)
	}
	if len(tmf_out) > 0 {
		if !mesh.threemf_write_file(tmf_out, &merged, doc.name) { fmt.eprintln("error: 3MF export failed"); return 1 }
		fmt.printf("  wrote 3MF: %s\n", tmf_out)
	}
	if len(svg_out) > 0 {
		b := mesh.bvh_build(&merged)
		defer mesh.bvh_destroy(&b)
		opts := render.DEFAULT_DRAWING_OPTIONS
		opts.title = doc.name
		if !render.write_engineering_drawing_svg(svg_out, &merged, &b, opts) { fmt.eprintln("error: SVG drawing export failed"); return 1 }
		fmt.printf("  wrote SVG: %s\n", svg_out)
	}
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
	case "batch-dfm":
		code = cmd_batch_dfm(os.args[2:])
	case "step-to-stl":
		code = cmd_step_to_stl(os.args[2:])
	case "nurbs-info":
		code = cmd_nurbs_info(os.args[2:])
	case "asm-tree":
		code = cmd_asm_tree(os.args[2:])
	case "pmi":
		code = cmd_pmi(os.args[2:])
	case "eval":
		code = cmd_eval(os.args[2:])
	case "export-step":
		code = cmd_export_step(os.args[2:])
	case "export-brep":
		code = cmd_export_brep(os.args[2:])
	case "reverse-brep":
		code = cmd_reverse_brep(os.args[2:])
	case "export-glb":
		code = cmd_export_glb(os.args[2:])
	case "export-3mf":
		code = cmd_export_3mf(os.args[2:])
	case "gear":
		code = cmd_gear(os.args[2:])
	case "thread":
		code = cmd_thread(os.args[2:])
	case "voxelize":
		code = cmd_voxelize(os.args[2:])
	case "simplify":
		code = cmd_simplify(os.args[2:])
	case "print-est":
		code = cmd_print_est(os.args[2:])
	case "dxf-extrude":
		code = cmd_dxf_extrude(os.args[2:])
	case "dxf-gcode":
		code = cmd_dxf_gcode(os.args[2:])
	case "dxf-sketch":
		code = cmd_dxf_sketch(os.args[2:])
	case "extrude-sketch":
		code = cmd_extrude_sketch(os.args[2:])
	case "gcode-sketch":
		code = cmd_gcode_sketch(os.args[2:])
	case "revolve-sketch":
		code = cmd_revolve_sketch(os.args[2:])
	case "bom":
		code = cmd_bom(os.args[2:])
	case "deviation":
		code = cmd_deviation(os.args[2:])
	case "diff":
		code = cmd_diff(os.args[2:])
	case "gyroid":
		code = cmd_gyroid(os.args[2:])
	case "spring":
		code = cmd_spring(os.args[2:])
	case "orient":
		code = cmd_orient(os.args[2:])
	case "fastener":
		code = cmd_fastener(os.args[2:])
	case "sheet-bracket":
		code = cmd_sheet_bracket(os.args[2:])
	case "bolt-plate":
		code = cmd_bolt_plate(os.args[2:])
	case "grid-plate":
		code = cmd_grid_plate(os.args[2:])
	case "enclosure":
		code = cmd_enclosure(os.args[2:])
	case "gt2-pulley":
		code = cmd_gt2_pulley(os.args[2:])
	case "heal":
		code = cmd_heal(os.args[2:])
	case "split":
		code = cmd_split(os.args[2:])
	case "reverse":
		code = cmd_reverse(os.args[2:])
	case "solve-sketch":
		code = cmd_solve_sketch(os.args[2:])
	case "csg":
		code = cmd_csg(os.args[2:])
	case "repair":
		code = cmd_repair(os.args[2:])
	case "mass":
		code = cmd_mass(os.args[2:])
	case "drawing":
		code = cmd_drawing(os.args[2:])
	case "slice":
		code = cmd_slice(os.args[2:])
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
