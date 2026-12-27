package mcp

import "core:bufio"
import "core:encoding/json"
import "core:fmt"
import "core:io"
import "core:os"
import "core:strings"
import "hwcad:brep"
import "hwcad:dfm"
import "hwcad:ir"
import "hwcad:mesh"
import "hwcad:nurbs"
import "hwcad:render"
import "hwcad:step_brep"
import p21 "hwcad:step_p21"

// Role: Native Odin stdio MCP server (JSON-RPC 2.0) exposing hw_cad inspection, DFM, interference, and snapshot tools.
// Wiring: Zero Python, zero Node.js; reads newline-delimited JSON-RPC from stdin and replies on stdout.

SERVER_NAME    :: "hw_cad"
SERVER_VERSION :: "0.1.0"
PROTOCOL_VER   :: "2024-11-05"

Tool_Def :: struct {
	name:        string `json:"name"`,
	description: string `json:"description"`,
	inputSchema: Schema `json:"inputSchema"`,
}

Schema :: struct {
	type:       string              `json:"type"`,
	properties: map[string]Prop_Def `json:"properties"`,
	required:   []string            `json:"required"`,
}

Prop_Def :: struct {
	type:        string `json:"type"`,
	description: string `json:"description"`,
}

Text_Content :: struct {
	type: string `json:"type"`,
	text: string `json:"text"`,
}

Tool_Result :: struct {
	content: []Text_Content `json:"content"`,
	isError: bool           `json:"isError"`,
}

make_error_json :: proc(id_raw: string, code: int, msg: string, allocator := context.temp_allocator) -> string {
	esc, _ := json.marshal(msg, allocator = allocator)
	return fmt.aprintf("{{\"jsonrpc\":\"2.0\",\"id\":%s,\"error\":{{\"code\":%d,\"message\":%s}}}}", id_raw, code, string(esc), allocator = allocator)
}

make_result_json :: proc(id_raw: string, result_json: string, allocator := context.temp_allocator) -> string {
	return fmt.aprintf("{{\"jsonrpc\":\"2.0\",\"id\":%s,\"result\":%s}}", id_raw, result_json, allocator = allocator)
}

extract_raw_id :: proc(obj: json.Object, allocator := context.temp_allocator) -> string {
	id_val, has_id := obj["id"]
	if !has_id {
		return "null"
	}
	b, err := json.marshal(id_val, allocator = allocator)
	if err != nil {
		return "null"
	}
	return string(b)
}

get_str_arg :: proc(args: json.Object, key: string, default_val := "") -> string {
	v, ok := args[key]
	if !ok { return default_val }
	#partial switch x in v {
	case json.String:
		return x
	}
	return default_val
}

get_f64_arg :: proc(args: json.Object, key: string, default_val := 0.0) -> f64 {
	v, ok := args[key]
	if !ok { return default_val }
	#partial switch x in v {
	case json.Float:
		return x
	case json.Integer:
		return f64(x)
	}
	return default_val
}

// Escapes a string into a JSON string literal (quotes included) for hand-built JSON payloads.
json_quote :: proc(s: string, allocator := context.temp_allocator) -> string {
	b, err := json.marshal(s, allocator = allocator)
	if err != nil { return `""` }
	return string(b)
}

// Maps a DFM severity to its wire name; ranks compare severities monotonically.
dfm_sev_rank :: proc(s: dfm.Severity) -> int {
	switch s {
	case .Info:    return 0
	case .Warning: return 1
	case .Error:   return 2
	}
	return 0
}

// Severity name for an aggregate rank (-1 means "no findings").
dfm_worst_name :: proc(rank: int) -> string {
	switch rank {
	case 0: return "info"
	case 1: return "warning"
	case 2: return "error"
	}
	return "none"
}

// Highest severity rank in one report, or -1 when it produced no findings.
dfm_report_worst_rank :: proc(rep: ^dfm.Report) -> int {
	worst := -1
	for fnd in rep.findings {
		r := dfm_sev_rank(fnd.severity)
		if r > worst { worst = r }
	}
	return worst
}

// True when the entity is a standalone or complex-part carrier of `want`.
p21_entity_has_type :: proc(f: ^p21.File, ent: ^p21.Entity, want: string) -> bool {
	if !ent.is_complex {
		return ent.type_name == want
	}
	for i := u32(0); i < ent.parts.count; i += 1 {
		if f.complex_parts[ent.parts.offset + i].type_name == want {
			return true
		}
	}
	return false
}

// Resolves a product-definition reference chain down to the PRODUCT name ("" when absent).
product_name_of :: proc(f: ^p21.File, start_id: u32) -> string {
	stack: [16]u32
	sp := 0
	stack[sp] = start_id
	sp += 1
	visited := 0
	for sp > 0 && visited < 32 {
		sp -= 1
		id := stack[sp]
		visited += 1
		ent, found := p21.file_find_entity(f, id)
		if !found { continue }
		pa := p21.parse_args(ent.args_raw, context.temp_allocator)
		if ent.type_name == "PRODUCT" {
			if pa.top.count >= 2 {
				v := pa.values[pa.top.offset + 1]
				if v.kind == .String && len(v.str_val) > 0 { return v.str_val }
			}
			continue
		}
		for i := u32(0); i < pa.top.count && sp < len(stack); i += 1 {
			v := pa.values[pa.top.offset + i]
			if v.kind == .Ref {
				stack[sp] = v.ref_id
				sp += 1
			}
		}
	}
	return ""
}

tools_list_json :: proc(allocator := context.temp_allocator) -> string {
	_ = allocator
	return `{"tools":[` +
		`{"name":"cad_batch_dfm","description":"Run all four native DFM processes (printing, molding, cnc, sheet) on one STL mesh in a single shared-thickness pass and return JSON finding counts plus max severity per process.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STL file"}},"required":["path"]}},` +
		`{"name":"cad_nurbs_info","description":"Parse a STEP file and report B-spline surface and curve counts, extraction success and failure counts, degree histogram, max degree, and rational counts.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STEP (.step/.stp) file"}},"required":["path"]}},` +
		`{"name":"cad_assembly_tree","description":"Parse a STEP file and list NEXT_ASSEMBLY_USAGE_OCCURRENCE assembly occurrences with resolved product names.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STEP (.step/.stp) file"},"limit":{"type":"integer","description":"Max occurrences to report (default 100)"}},"required":["path"]}},` +
		`{"name":"cad_csg","description":"Run a deterministic 3D f64 BSP CSG boolean (union, subtract, intersect) on two STL meshes and write the resulting STL.","inputSchema":{"type":"object","properties":{"op":{"type":"string","description":"union | subtract | intersect"},"path_a":{"type":"string","description":"First STL path"},"path_b":{"type":"string","description":"Second STL path"},"out":{"type":"string","description":"Output STL path"}},"required":["op","path_a","path_b","out"]}},` +
		`{"name":"cad_export_step","description":"Export an STL mesh as an ISO 10303-21 STEP AP242 FACETED_BREP file.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL path"},"out":{"type":"string","description":"Output STEP path"},"name":{"type":"string","description":"Optional part name"}},"required":["path","out"]}},` +
		`{"name":"cad_info","description":"Inspect a STEP (.step/.stp) or STL (.stl) file and return schema, entity/face counts, bounds, volume, and watertightness.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STEP or STL file"}},"required":["path"]}},` +
		`{"name":"cad_dfm","description":"Run native DFM checks (printing, molding, cnc, sheet) on an STL mesh using SoA BVH ray-casting.","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Path to STL file"},"process":{"type":"string","description":"printing | molding | cnc | sheet"}},"required":["path"]}},` +
		`{"name":"cad_interference","description":"Check two STL meshes for exact triangle-triangle interference using dual-BVH SAT traversal.","inputSchema":{"type":"object","properties":{"path_a":{"type":"string","description":"First STL path"},"path_b":{"type":"string","description":"Second STL path"},"dx":{"type":"number","description":"Optional X offset for mesh B (mm)"},"dy":{"type":"number","description":"Optional Y offset for mesh B (mm)"},"dz":{"type":"number","description":"Optional Z offset for mesh B (mm)"}},"required":["path_a","path_b"]}},` +
		`{"name":"cad_snapshot","description":"Render a headless BVH ray-traced PNG snapshot of an STL mesh (studio, normal, or overhang heatmap mode).","inputSchema":{"type":"object","properties":{"path":{"type":"string","description":"Input STL path"},"out":{"type":"string","description":"Output PNG path"},"width":{"type":"integer","description":"Image width (default 640)"},"height":{"type":"integer","description":"Image height (default 480)"},"mode":{"type":"string","description":"studio | normal | overhang"}},"required":["path","out"]}},` +
		`{"name":"cad_primitive","description":"Generate a watertight analytic B-rep primitive (box, cylinder, sphere, torus) as binary STL and report exact vs mesh mass properties.","inputSchema":{"type":"object","properties":{"kind":{"type":"string","description":"box | cylinder | sphere | torus"},"out":{"type":"string","description":"Output STL path"},"a":{"type":"number","description":"sx / radius / R"},"b":{"type":"number","description":"sy / height / r"},"c":{"type":"number","description":"sz (box only)"}},"required":["kind","out","a"]}}` +
	`]}`
}

exec_tool :: proc(name: string, args: json.Object, allocator := context.temp_allocator) -> Tool_Result {
	wrap :: proc(text: string, is_err := false, allocator := context.temp_allocator) -> Tool_Result {
		c := make([]Text_Content, 1, allocator)
		c[0] = Text_Content{type = "text", text = text}
		return Tool_Result{content = c, isError = is_err}
	}

	switch name {
	case "cad_info":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		data, err := os.read_entire_file_from_path(path, context.temp_allocator)
		if err != nil { return wrap(fmt.tprintf("read failed for '%s': %v", path, err), true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if strings.has_suffix(lower, ".step") || strings.has_suffix(lower, ".stp") {
			f: p21.File
			perr := p21.parse(data, &f, context.temp_allocator)
			if perr.message != "" {
				return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
			}
			s := step_brep.summarize(&f)
			return wrap(fmt.tprintf(
				"STEP %s | schema=%v | origin=%q | scale_mm=%g | entities=%d | solids=%d | faces=%d | asm_occ=%d | plane=%d cyl=%d cone=%d sphere=%d torus=%d bspline_s=%d bspline_c=%d",
				path, f.schema, f.originating_system, s.length_scale_mm, len(f.entities),
				s.manifold_solids, s.advanced_faces, s.occurrences,
				s.planes, s.cylinders, s.cones, s.spheres, s.tori, s.bspline_surfs, s.bspline_curves,
			), false, allocator)
		}
		if strings.has_suffix(lower, ".stl") {
			m, msg, ok := mesh.stl_load_bytes(data, context.temp_allocator, true)
			if !ok { return wrap(msg, true, allocator) }
			return wrap(fmt.tprintf(
				"STL %s | tris=%d | watertight=%v | vol=%.3f mm^3 | area=%.3f mm^2 | bounds=[%.2f,%.2f,%.2f]..[%.2f,%.2f,%.2f]",
				path, m.tri_count, m.watertight, m.volume_mm3, m.surface_area_mm2,
				m.bounds_min[0], m.bounds_min[1], m.bounds_min[2],
				m.bounds_max[0], m.bounds_max[1], m.bounds_max[2],
			), false, allocator)
		}
		return wrap("unsupported extension (expected .step, .stp, or .stl)", true, allocator)

	case "cad_dfm":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		p_str := get_str_arg(args, "process", "printing")
		pk := dfm.Process.Printing
		switch p_str {
		case "printing": pk = .Printing
		case "molding":  pk = .Molding
		case "cnc":      pk = .CNC
		case "sheet":    pk = .Sheet
		case: return wrap(fmt.tprintf("unknown process '%s' (expected printing|molding|cnc|sheet)", p_str), true, allocator)
		}
		m, msg, ok := mesh.stl_load_file(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		b := mesh.bvh_build(&m, context.temp_allocator)
		rep := dfm.check(&m, &b, pk, dfm.DEFAULT_CONFIG, context.temp_allocator)
		sb := strings.builder_make(allocator)
		fmt.sbprintf(&sb, "DFM [%v] ok=%v tris=%d wt=%v thick_mm=[min=%.2f med=%.2f p95=%.2f max=%.2f] overhang_tris=%d zero_draft=%d undercuts=%d findings=%d",
			rep.process, rep.ok, rep.tri_count, rep.watertight,
			rep.thickness_min_mm, rep.thickness_med_mm, rep.thickness_p95_mm, rep.thickness_max_mm,
			rep.overhang_tris, rep.zero_draft_tris, rep.undercut_tris, len(rep.findings))
		for f in rep.findings {
			fmt.sbprintf(&sb, "\n- [%v] %s: %s", f.severity, f.code, f.message)
		}
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_interference":
		pa := get_str_arg(args, "path_a")
		pb := get_str_arg(args, "path_b")
		if len(pa) == 0 || len(pb) == 0 { return wrap("missing path_a or path_b", true, allocator) }
		ma, ma_msg, oka := mesh.stl_load_file(pa, context.temp_allocator, false)
		if !oka { return wrap(ma_msg, true, allocator) }
		mb, mb_msg, okb := mesh.stl_load_file(pb, context.temp_allocator, false)
		if !okb { return wrap(mb_msg, true, allocator) }
		ba := mesh.bvh_build(&ma, context.temp_allocator)
		bb := mesh.bvh_build(&mb, context.temp_allocator)
		off := [3]f32{f32(get_f64_arg(args, "dx")), f32(get_f64_arg(args, "dy")), f32(get_f64_arg(args, "dz"))}
		res := mesh.bvh_interference(&ba, &ma, &bb, &mb, off, 64, 0.0, context.temp_allocator)
		return wrap(fmt.tprintf("interference=%v colliding_pairs=%d (capped at 64)", res.intersects, len(res.pairs)), false, allocator)

	case "cad_snapshot":
		in_p := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out")
		if len(in_p) == 0 || len(out_p) == 0 { return wrap("missing path or out", true, allocator) }
		cfg := render.DEFAULT_SNAPSHOT
		w := int(get_f64_arg(args, "width", 640))
		h := int(get_f64_arg(args, "height", 480))
		cfg.width = clamp(w, 64, 2048)
		cfg.height = clamp(h, 64, 2048)
		switch get_str_arg(args, "mode", "studio") {
		case "studio":   cfg.mode = .Studio
		case "normal":   cfg.mode = .Normal
		case "overhang": cfg.mode = .DFM_Overhang
		}
		m, msg, ok := mesh.stl_load_file(in_p, context.temp_allocator, false)
		if !ok { return wrap(msg, true, allocator) }
		b := mesh.bvh_build(&m, context.temp_allocator)
		ierr := render.save_png(out_p, &m, &b, cfg)
		if ierr != nil { return wrap(fmt.tprintf("PNG save failed: %v", ierr), true, allocator) }
		return wrap(fmt.tprintf("saved %s (%dx%d, %d tris, mode=%v)", out_p, cfg.width, cfg.height, m.tri_count, cfg.mode), false, allocator)

	case "cad_primitive":
		kind := get_str_arg(args, "kind")
		out_p := get_str_arg(args, "out")
		a := get_f64_arg(args, "a")
		b := get_f64_arg(args, "b")
		c := get_f64_arg(args, "c")
		if len(kind) == 0 || len(out_p) == 0 { return wrap("missing kind or out", true, allocator) }
		doc: ir.Document
		ir.document_init(&doc, "mcp_prim", ir.DEFAULT_TOLERANCE, context.temp_allocator)
		s: brep.Solid
		err: ir.Eval_Error
		switch kind {
		case "box":      s, err = brep.make_box(&doc, "box", a, b, c, {0, 0, 0}, context.temp_allocator)
		case "cylinder": s, err = brep.make_cylinder(&doc, "cyl", a, b, {0, 0, 0}, context.temp_allocator)
		case "sphere":   s, err = brep.make_sphere(&doc, "sph", a, {0, 0, 0}, context.temp_allocator)
		case "torus":    s, err = brep.make_torus(&doc, "tor", a, b, {0, 0, 0}, context.temp_allocator)
		case: return wrap(fmt.tprintf("unknown primitive '%s'", kind), true, allocator)
		}
		if err.kind != .None { return wrap(err.message, true, allocator) }
		mp := brep.solid_analytic_mass_props(&s)
		m := brep.solid_tessellate(&s, 0.05, context.temp_allocator)
		bin := mesh.stl_encode_binary(&m, "hw_cad mcp", context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed: %v", werr), true, allocator)
		}
		return wrap(fmt.tprintf("wrote %s | tris=%d wt=%v analytic_vol=%.3f mesh_vol=%.3f mm^3", out_p, m.tri_count, m.watertight, mp.volume_mm3, m.volume_mm3), false, allocator)

	case "cad_batch_dfm":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		m, load_msg, ok := mesh.stl_load_file(path, context.temp_allocator, true)
		if !ok { return wrap(load_msg, true, allocator) }
		b := mesh.bvh_build(&m, context.temp_allocator)
		ar := dfm.check_all(&m, &b, dfm.DEFAULT_CONFIG, 0, context.temp_allocator)
		defer dfm.all_reports_destroy(&ar)
		names := [4]string{"printing", "molding", "cnc", "sheet"}
		reps := [4]^dfm.Report{&ar.printing, &ar.molding, &ar.cnc, &ar.sheet}
		worst_all := -1
		finding_total := 0
		for rep in reps {
			finding_total += len(rep.findings)
			r := dfm_report_worst_rank(rep)
			if r > worst_all { worst_all = r }
		}
		sb := strings.builder_make(allocator)
		fmt.sbprintf(&sb, `{"path":%s,"tri_count":%d,"watertight":%v,"volume_mm3":%.3f,"finding_count":%d,"max_severity":%s,"processes":{`,
			json_quote(path, allocator), m.tri_count, m.watertight, m.volume_mm3, finding_total, json_quote(dfm_worst_name(worst_all), allocator))
		for rep, i in reps {
			if i > 0 { strings.write_byte(&sb, ',') }
			fmt.sbprintf(&sb, `%s:{"ok":%v,"finding_count":%d,"max_severity":%s,"thickness_min_mm":%.3f,"thickness_med_mm":%.3f,"thickness_p95_mm":%.3f,"overhang_tris":%d,"zero_draft_tris":%d,"undercut_tris":%d}`,
				json_quote(names[i], allocator), rep.ok, len(rep.findings),
				json_quote(dfm_worst_name(dfm_report_worst_rank(rep)), allocator),
				rep.thickness_min_mm, rep.thickness_med_mm, rep.thickness_p95_mm,
				rep.overhang_tris, rep.zero_draft_tris, rep.undercut_tris)
		}
		strings.write_string(&sb, "}}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_nurbs_info":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".step") && !strings.has_suffix(lower, ".stp") {
			return wrap("cad_nurbs_info expects a .step or .stp file", true, allocator)
		}
		data, rerr := os.read_entire_file_from_path(path, context.temp_allocator)
		if rerr != nil { return wrap(fmt.tprintf("read failed for '%s': %v", path, rerr), true, allocator) }
		f: p21.File
		perr := p21.parse(data, &f, context.temp_allocator)
		if perr.message != "" {
			return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
		}
		scale := step_brep.summarize(&f).length_scale_mm
		crv_total, crv_ok, crv_fail, crv_rational: int
		srf_total, srf_ok, srf_fail, srf_rational: int
		max_degree: int
		deg_hist: [16]int
		for ei := 0; ei < len(f.entities); ei += 1 {
			ent := &f.entities[ei]
			if p21_entity_has_type(&f, ent, "B_SPLINE_CURVE_WITH_KNOTS") {
				crv_total += 1
				crv, _, cok := step_brep.extract_bspline_curve(&f, ent, scale, context.temp_allocator)
				if !cok {
					crv_fail += 1
					continue
				}
				crv_ok += 1
				if len(crv.weights) > 0 { crv_rational += 1 }
				if crv.degree > max_degree { max_degree = crv.degree }
				if crv.degree >= 0 && crv.degree < len(deg_hist) { deg_hist[crv.degree] += 1 }
				nurbs.curve_destroy(&crv)
				continue
			}
			if p21_entity_has_type(&f, ent, "B_SPLINE_SURFACE_WITH_KNOTS") {
				srf_total += 1
				srf, _, sok := step_brep.extract_bspline_surface(&f, ent, scale, context.temp_allocator)
				if !sok {
					srf_fail += 1
					continue
				}
				srf_ok += 1
				if len(srf.weights) > 0 { srf_rational += 1 }
				if srf.deg_u > max_degree { max_degree = srf.deg_u }
				if srf.deg_v > max_degree { max_degree = srf.deg_v }
				if srf.deg_u >= 0 && srf.deg_u < len(deg_hist) { deg_hist[srf.deg_u] += 1 }
				nurbs.surface_destroy(&srf)
				continue
			}
		}
		sb := strings.builder_make(allocator)
		fmt.sbprintf(&sb, `{"path":%s,"scale_mm":%g,"curves":{"total":%d,"extracted_ok":%d,"failed":%d,"rational":%d},"surfaces":{"total":%d,"extracted_ok":%d,"failed":%d,"rational":%d},"max_degree":%d,"degree_histogram":{`,
			json_quote(path, allocator), scale, crv_total, crv_ok, crv_fail, crv_rational, srf_total, srf_ok, srf_fail, srf_rational, max_degree)
		first_deg := true
		for d := 0; d < len(deg_hist); d += 1 {
			if deg_hist[d] == 0 { continue }
			if !first_deg { strings.write_byte(&sb, ',') }
			first_deg = false
			fmt.sbprintf(&sb, `"%d":%d`, d, deg_hist[d])
		}
		strings.write_string(&sb, "}}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_assembly_tree":
		path := get_str_arg(args, "path")
		if len(path) == 0 { return wrap("missing required parameter 'path'", true, allocator) }
		lower := strings.to_lower(path, context.temp_allocator)
		if !strings.has_suffix(lower, ".step") && !strings.has_suffix(lower, ".stp") {
			return wrap("cad_assembly_tree expects a .step or .stp file", true, allocator)
		}
		limit := int(get_f64_arg(args, "limit", 100))
		if limit < 0 { limit = 0 }
		data, rerr := os.read_entire_file_from_path(path, context.temp_allocator)
		if rerr != nil { return wrap(fmt.tprintf("read failed for '%s': %v", path, rerr), true, allocator) }
		f: p21.File
		perr := p21.parse(data, &f, context.temp_allocator)
		if perr.message != "" {
			return wrap(fmt.tprintf("STEP parse error line %d: %s", perr.line, perr.message), true, allocator)
		}
		scale := step_brep.summarize(&f).length_scale_mm
		instances := step_brep.extract_assembly_transforms(&f, scale, context.temp_allocator)
		defer delete(instances, context.temp_allocator)
		total := len(instances)
		reported := limit
		if reported > total { reported = total }
		sb := strings.builder_make(allocator)
		fmt.sbprintf(&sb, `{"path":%s,"total_occurrences":%d,"reported":%d,"occurrences":[`, json_quote(path, allocator), total, reported)
		for i := 0; i < reported; i += 1 {
			inst := instances[i]
			if i > 0 { strings.write_byte(&sb, ',') }
			fmt.sbprintf(&sb, `{"occ_id":%d,"label":%s,"relating_product":%s,"related_product":%s}`,
				inst.occ_id, json_quote(inst.name, allocator),
				json_quote(product_name_of(&f, inst.relating_pd), allocator),
				json_quote(product_name_of(&f, inst.related_pd), allocator))
		}
		strings.write_string(&sb, "]}")
		return wrap(strings.to_string(sb), false, allocator)

	case "cad_csg":
		op_s := get_str_arg(args, "op")
		pa := get_str_arg(args, "path_a")
		pb := get_str_arg(args, "path_b")
		out_p := get_str_arg(args, "out")
		if len(op_s) == 0 || len(pa) == 0 || len(pb) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (op, path_a, path_b, out)", true, allocator)
		}
		op: brep.CSG_Op
		switch op_s {
		case "union":     op = .Union
		case "subtract":  op = .Subtract
		case "intersect": op = .Intersect
		case: return wrap(fmt.tprintf("unknown csg op '%s'", op_s), true, allocator)
		}
		ma, msga, oka := mesh.stl_load_file(pa, context.temp_allocator, false)
		if !oka { return wrap(msga, true, allocator) }
		mb, msgb, okb := mesh.stl_load_file(pb, context.temp_allocator, false)
		if !okb { return wrap(msgb, true, allocator) }
		res, cerr := brep.csg_boolean_mesh(&ma, &mb, op, 1e-7, context.temp_allocator)
		if cerr.kind != .None { return wrap(cerr.message, true, allocator) }
		bin := mesh.stl_encode_binary(&res, "hw_cad csg", context.temp_allocator)
		if werr := os.write_entire_file_from_bytes(out_p, bin); werr != nil {
			return wrap(fmt.tprintf("write failed: %v", werr), true, allocator)
		}
		return wrap(fmt.tprintf("wrote %s | op=%s tris=%d wt=%v vol=%.3f mm^3", out_p, op_s, res.tri_count, res.watertight, res.volume_mm3), false, allocator)

	case "cad_export_step":
		path := get_str_arg(args, "path")
		out_p := get_str_arg(args, "out")
		name_p := get_str_arg(args, "name", "hw_cad_part")
		if len(path) == 0 || len(out_p) == 0 {
			return wrap("missing required parameter (path, out)", true, allocator)
		}
		m, msg, ok := mesh.stl_load_file(path, context.temp_allocator, true)
		if !ok { return wrap(msg, true, allocator) }
		if !brep.write_step_ap242_file(out_p, &m, name_p) {
			return wrap("STEP AP242 export failed", true, allocator)
		}
		return wrap(fmt.tprintf("wrote STEP AP242 %s (%d facets)", out_p, m.tri_count), false, allocator)
	}

	return wrap(fmt.tprintf("unknown tool '%s'", name), true, allocator)
}

// Handles one JSON-RPC 2.0 line. Returns empty string for notifications (no reply expected).
handle_request :: proc(line: string, allocator := context.temp_allocator) -> string {
	val, perr := json.parse_string(line, .JSON, true, allocator)
	if perr != .None {
		return make_error_json("null", -32700, "parse error", allocator)
	}
	obj, is_obj := val.(json.Object)
	if !is_obj {
		return make_error_json("null", -32600, "invalid request", allocator)
	}
	_, has_id := obj["id"]
	id_raw := extract_raw_id(obj, allocator)
	method := get_str_arg(obj, "method")

	switch method {
	case "initialize":
		res := fmt.aprintf(
			"{{\"protocolVersion\":\"%s\",\"capabilities\":{{\"tools\":{{}}}},\"serverInfo\":{{\"name\":\"%s\",\"version\":\"%s\"}}}}",
			PROTOCOL_VER, SERVER_NAME, SERVER_VERSION, allocator = allocator,
		)
		return make_result_json(id_raw, res, allocator)
	case "notifications/initialized", "notifications/cancelled":
		return ""
	case "ping":
		return make_result_json(id_raw, "{}", allocator)
	case "tools/list":
		return make_result_json(id_raw, tools_list_json(allocator), allocator)
	case "tools/call":
		params_v, has_p := obj["params"]
		if !has_p {
			return make_error_json(id_raw, -32602, "missing params", allocator)
		}
		params, ok_p := params_v.(json.Object)
		if !ok_p {
			return make_error_json(id_raw, -32602, "params must be an object", allocator)
		}
		tname := get_str_arg(params, "name")
		args_obj: json.Object
		if av, has_a := params["arguments"]; has_a {
			if ao, ok_a := av.(json.Object); ok_a {
				args_obj = ao
			}
		}
		tr := exec_tool(tname, args_obj, allocator)
		tr_bytes, _ := json.marshal(tr, allocator = allocator)
		return make_result_json(id_raw, string(tr_bytes), allocator)
	}
	if !has_id {
		return ""
	}
	return make_error_json(id_raw, -32601, fmt.tprintf("method not found: %s", method), allocator)
}

serve_stdio :: proc() {
	r: bufio.Reader
	buf: [1 << 20]byte
	bufio.reader_init_with_buf(&r, os.to_stream(os.stdin), buf[:])
	out_stream := os.to_stream(os.stdout)
	for {
		line, err := bufio.reader_read_string(&r, '\n', context.temp_allocator)
		if err != nil && len(line) == 0 {
			break
		}
		trimmed := strings.trim_space(line)
		if len(trimmed) > 0 {
			reply := handle_request(trimmed, context.temp_allocator)
			if len(reply) > 0 {
				io.write_string(out_stream, reply)
				io.write_byte(out_stream, '\n')
				io.flush(out_stream)
			}
		}
		free_all(context.temp_allocator)
		if err != nil {
			break
		}
	}
}
