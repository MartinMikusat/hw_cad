package viewer

import "core:fmt"
import "core:image"
import "core:image/png"
import "core:math"
import "core:math/linalg"
import "core:os"
import "core:strconv"
import "core:strings"
import "core:time"
import CF "core:sys/darwin/CoreFoundation"
import NS "core:sys/darwin/Foundation"
import MTL "vendor:darwin/Metal"
import "hwcad:brep"
import "hwcad:hwcad_text"
import "hwcad:ir"
import "hwcad:mesh"
import p21 "hwcad:step_p21"
import "rune:platform"

// Role: Apple Silicon-native Metal 3D CAD viewer (live CAMetalLayer + headless --png offscreen capture).
// Wiring: Uploads SoA Tri_Mesh or tessellated STEP NURBS directly to Metal unified memory; zero browser/Python.

METALLIB_BYTES :: #load("../../build/viewer.metallib")

GPU_Vertex :: struct {
	pos:    [3]f32,
	normal: [3]f32,
	color:  [3]f32,
}

Uniforms :: struct #align(16) {
	mvp:          matrix[4, 4]f32,
	key_overhang: [4]f32,
	fill_zfloor:  [4]f32,
	rim_mode:     [4]f32,
	cam_pos:      [4]f32,
	base_color:   [4]f32,
	clip_params:  [4]f32,
}
#assert(size_of(Uniforms) == 160)

VIEWER_CLIP_FRAC_MIN :: f32(0.05)

App :: struct {
	mesh_data:    mesh.Tri_Mesh,
	bvh_data:     mesh.BVH,
	feat_rec:     brep.Feature_Recognition,
	verts:        []GPU_Vertex,
	center:       [3]f32,
	radius:       f32,
	azimuth_deg:  f32,
	elevation_deg: f32,
	zoom:         f32,
	pan:          [2]f32,
	mode:         u32, // 0=studio, 1=normal, 2=overhang
	material_idx: int,
	smooth:       bool,
	wireframe:    bool,
	show_grid:    bool,
	show_hud:     bool,
	color_parts:  bool,
	hud_params:   [dynamic]string,
	clip_frac:    f32, // 1.0 = disabled, < 1.0 = slice at bounds_min.z + frac * extent_z
	step_res:     int,
	dragging:        bool,
	dragging_slider: bool,
	slider_rect:     [4]f32, // x, y, w, h in drawable pixels (valid when show_hud)
	hud_card_rect:   [4]f32, // x, y, w, h of the HUD card (blocks click-through to 3D scene)
	slider_drag_x:   f32,    // snapshot on Mouse_Down so value changes cannot shift the drag track
	slider_drag_w:   f32,
	panning:         bool,
	down_pos:     [2]f32,
	last_mouse:   [2]f32,
	title:        string,
	in_path:      string,
	watch:        bool,
	last_mtime:   time.Time,
	last_poll:    time.Time,
	caliper_mode: bool,
	has_pick_a:   bool,
	pick_a:       [3]f32,
	pick_b:       [3]f32,
	has_pick_b:   bool,
	picked_feat_idx: int, // -1 = nothing highlighted
	view_w:       int,
	view_h:       int,
	view_scale:   f32, // frame backing scale (backing points -> drawable pixels, 2.0 on Retina)

	device:       ^MTL.Device,
	pipeline:     ^MTL.RenderPipelineState,
	grid_pipe:    ^MTL.RenderPipelineState,
	overlay_pipe: ^MTL.RenderPipelineState,
	hud_pipe:     ^MTL.RenderPipelineState,
	depth_state:  ^MTL.DepthStencilState,
	grid_depth:   ^MTL.DepthStencilState,
	overlay_depth: ^MTL.DepthStencilState,
	hud_depth:    ^MTL.DepthStencilState,
	depth_tex:    ^MTL.Texture,
	depth_w:      int,
	depth_h:      int,
	vbuf_flat:    ^MTL.Buffer,
	vbuf_smooth:  ^MTL.Buffer,
	vert_count:   int,
	overlay_tri_buf:    ^MTL.Buffer,
	overlay_tri_count:  int,
	overlay_line_buf:   ^MTL.Buffer,
	overlay_line_count: int,
}

PART_PALETTE := [8][3]f32{
	{0.70, 0.72, 0.74}, // brushed aluminum
	{0.44, 0.53, 0.62}, // anodized steel-blue
	{0.76, 0.61, 0.31}, // machined brass
	{0.52, 0.55, 0.58}, // titanium
	{0.35, 0.58, 0.54}, // muted teal
	{0.70, 0.45, 0.35}, // bronze-copper
	{0.58, 0.52, 0.64}, // muted slate-violet
	{0.62, 0.66, 0.54}, // olive-pewter
}

// Fast welded-vertex Union-Find labeling connected parts/sub-assemblies for multi-color shading.
compute_part_colors :: proc(m: ^mesh.Tri_Mesh, allocator := context.temp_allocator) -> [][3]f32 {
	tc := m.tri_count
	colors := make([][3]f32, tc, allocator)
	if tc == 0 { return colors }

	parent := make([]int, tc, allocator)
	for i in 0 ..< tc { parent[i] = i }

	find_root :: proc(parent: []int, x: int) -> int {
		r := x
		for parent[r] != r { r = parent[r] }
		cur := x
		for parent[cur] != r {
			nxt := parent[cur]
			parent[cur] = r
			cur = nxt
		}
		return r
	}

	QKey :: struct { x, y, z: i32 }
	span := max(
		max(m.bounds_max[0] - m.bounds_min[0], m.bounds_max[1] - m.bounds_min[1]),
		max(m.bounds_max[2] - m.bounds_min[2], 1.0),
	)
	inv := min(200.0, 1.0e8 / f64(span))
	first_tri := make(map[QKey]int, len(m.vx), allocator)
	for t := 0; t < tc; t += 1 {
		for k := 0; k < 3; k += 1 {
			vi := m.idx[t * 3 + k]
			key := QKey{
				x = i32(math.round((f64(m.vx[vi]) - f64(m.bounds_min[0])) * inv)),
				y = i32(math.round((f64(m.vy[vi]) - f64(m.bounds_min[1])) * inv)),
				z = i32(math.round((f64(m.vz[vi]) - f64(m.bounds_min[2])) * inv)),
			}
			if other, ok := first_tri[key]; ok {
				ra := find_root(parent, t)
				rb := find_root(parent, other)
				if ra != rb { parent[ra] = rb }
			} else {
				first_tri[key] = t
			}
		}
	}

	root_slot := make(map[int]int, 64, allocator)
	next_slot := 0
	for t := 0; t < tc; t += 1 {
		r := find_root(parent, t)
		slot, ok := root_slot[r]
		if !ok {
			slot = next_slot
			root_slot[r] = slot
			next_slot += 1
		}
		colors[t] = PART_PALETTE[slot % len(PART_PALETTE)]
	}
	return colors
}

build_gpu_verts :: proc(m: ^mesh.Tri_Mesh, smooth: bool, allocator := context.allocator) -> []GPU_Vertex {
	n := m.tri_count * 3
	out := make([]GPU_Vertex, n, allocator)
	part_cols := compute_part_colors(m, context.temp_allocator)
	if smooth && m.tri_count > 0 {
		vnx, vny, vnz := mesh.compute_vertex_normals(m, 45.0, context.temp_allocator)
		for t := 0; t < m.tri_count; t += 1 {
			col := part_cols[t]
			for k := 0; k < 3; k += 1 {
				c := t * 3 + k
				vi := m.idx[c]
				out[c] = GPU_Vertex{
					pos    = {m.vx[vi], m.vy[vi], m.vz[vi]},
					normal = {vnx[c], vny[c], vnz[c]},
					color  = col,
				}
			}
		}
		return out
	}
	for t := 0; t < m.tri_count; t += 1 {
		norm := [3]f32{m.nx[t], m.ny[t], m.nz[t]}
		col := part_cols[t]
		for k := 0; k < 3; k += 1 {
			vi := m.idx[t * 3 + k]
			out[t * 3 + k] = GPU_Vertex{
				pos    = {m.vx[vi], m.vy[vi], m.vz[vi]},
				normal = norm,
				color  = col,
			}
		}
	}
	return out
}

load_cad_file :: proc(path: string, app: ^App) -> bool {
	lower := strings.to_lower(path, context.temp_allocator)
	if strings.has_suffix(lower, ".stl") {
		m, msg, ok := mesh.stl_load_file(path, context.allocator, false)
		if !ok {
			fmt.eprintln("viewer: STL load failed:", msg)
			return false
		}
		if m.tri_count <= 200_000 {
			_ = mesh.mesh_check_watertight(&m)
		}
		app.mesh_data = m
	} else if strings.has_suffix(lower, ".obj") {
		m, msg, ok := mesh.obj_load_file(path, context.allocator, false)
		if !ok {
			fmt.eprintln("viewer: OBJ load failed:", msg)
			return false
		}
		if m.tri_count <= 200_000 {
			_ = mesh.mesh_check_watertight(&m)
		}
		app.mesh_data = m
	} else if strings.has_suffix(lower, ".3mf") {
		m, msg, ok := mesh.threemf_load_file(path, context.allocator, false)
		if !ok {
			fmt.eprintln("viewer: 3MF load failed:", msg)
			return false
		}
		if m.tri_count <= 200_000 {
			_ = mesh.mesh_check_watertight(&m)
		}
		app.mesh_data = m
	} else if strings.has_suffix(lower, ".step") || strings.has_suffix(lower, ".stp") {
		data, err := os.read_entire_file_from_path(path, context.allocator)
		if err != nil {
			fmt.eprintln("viewer: STEP read failed:", err)
			return false
		}
		defer delete(data)
		f: p21.File
		perr := p21.parse(data, &f)
		if perr.message != "" {
			fmt.eprintf("viewer: STEP parse line %d: %s\n", perr.line, perr.message)
			return false
		}
		defer p21.file_destroy(&f)
		m, stats, inst_count, used_asm, ok_m := brep.tessellate_step_assembly(&f, max(app.step_res, 6), context.allocator)
		if !used_asm {
			m, stats, ok_m = brep.tessellate_step_file(&f, max(app.step_res, 6), context.allocator)
		}
		if !ok_m {
			mesh.mesh_destroy(&m)
			fmt.eprintln("viewer: STEP file produced 0 triangles (skipped:", stats.faces_skipped, "/", stats.faces_total, ")")
			return false
		}
		if used_asm {
			fmt.printf("STEP asm: %d instances | %d/%d unique faces (plane=%d cyl=%d cone=%d sph=%d tor=%d bsp=%d skip=%d) -> %d tris\n",
				inst_count, stats.faces_total - stats.faces_skipped, stats.faces_total,
				stats.faces_plane, stats.faces_cyl, stats.faces_cone, stats.faces_sphere, stats.faces_torus,
				stats.faces_bspline, stats.faces_skipped, m.tri_count)
		} else {
			fmt.printf("STEP tess: %d/%d faces (plane=%d cyl=%d cone=%d sph=%d tor=%d bsp=%d skip=%d) -> %d tris\n",
				stats.faces_total - stats.faces_skipped, stats.faces_total,
				stats.faces_plane, stats.faces_cyl, stats.faces_cone, stats.faces_sphere, stats.faces_torus,
				stats.faces_bspline, stats.faces_skipped, m.tri_count)
		}
		if m.tri_count <= 200_000 {
			// Guard against 10 nm f32 rounding cliffs straddling the 1 um grid on
			// irrational/concentric STEP rims (verified bnd=0 via Euler weld check).
			if !mesh.mesh_check_watertight(&m, 1000.0) {
				_ = mesh.mesh_check_watertight(&m, 100.0)
			}
		}
		app.mesh_data = m
	} else if strings.has_suffix(lower, ".hwcad") {
		raw, rerr := os.read_entire_file_from_path(path, context.allocator)
		if rerr != nil {
			fmt.eprintln("viewer: .hwcad read failed:", rerr)
			return false
		}
		defer delete(raw)
		doc: ir.Document
		perr := hwcad_text.parse(string(raw), &doc, context.allocator)
		if perr.kind != .None {
			fmt.eprintf("viewer: .hwcad parse error: %s\n", perr.message)
			return false
		}
		defer ir.document_destroy(&doc)
		res, eerr := brep.evaluate_document(&doc, context.allocator)
		if eerr.kind != .None {
			fmt.eprintf("viewer: .hwcad eval error: %s\n", eerr.message)
			return false
		}
		defer brep.eval_result_destroy(&res)
		m := brep.eval_result_merge_mesh(&res, context.allocator)
		if m.tri_count == 0 {
			mesh.mesh_destroy(&m)
			fmt.eprintln("viewer: .hwcad document produced 0 triangles")
			return false
		}
		fmt.printf(".hwcad eval: %d bodies | %d tris | vol=%.2f mm^3\n", len(res.bodies), m.tri_count, res.total_vol)
		for hp in app.hud_params {
			delete(hp)
		}
		clear(&app.hud_params)
		for param in doc.params {
			if len(app.hud_params) >= 8 {
				break
			}
			#partial switch param.kind {
			case .Float:
				unit := param.unit if len(param.unit) > 0 else "mm"
				append(&app.hud_params, fmt.aprintf("%s: %.2f %s", param.key, param.float_val, unit))
			case .Int:
				append(&app.hud_params, fmt.aprintf("%s: %d", param.key, param.int_val))
			case .Bool:
				append(&app.hud_params, fmt.aprintf("%s: %v", param.key, param.bool_val))
			}
		}
		if m.tri_count <= 200_000 {
			_ = mesh.mesh_check_watertight(&m)
		}
		app.mesh_data = m
	} else {
		fmt.eprintln("viewer: unsupported format (expected .stl, .obj, .3mf, .hwcad, .step, or .stp):", path)
		return false
	}

	if app.bvh_data.nodes != nil {
		mesh.bvh_destroy(&app.bvh_data)
	}
	app.bvh_data = mesh.bvh_build(&app.mesh_data, context.allocator)
	brep.feature_recognition_destroy(&app.feat_rec)
	if app.mesh_data.tri_count > 0 && app.mesh_data.tri_count <= 20000 {
		app.feat_rec = brep.recognize_mesh_features(&app.mesh_data, 2.0, 30.0, context.allocator)
	}
	app.verts = build_gpu_verts(&app.mesh_data, false, context.allocator)
	app.vert_count = len(app.verts)
	app.center = {
		(app.mesh_data.bounds_min[0] + app.mesh_data.bounds_max[0]) * 0.5,
		(app.mesh_data.bounds_min[1] + app.mesh_data.bounds_max[1]) * 0.5,
		(app.mesh_data.bounds_min[2] + app.mesh_data.bounds_max[2]) * 0.5,
	}
	ext := [3]f32{
		app.mesh_data.bounds_max[0] - app.mesh_data.bounds_min[0],
		app.mesh_data.bounds_max[1] - app.mesh_data.bounds_min[1],
		app.mesh_data.bounds_max[2] - app.mesh_data.bounds_min[2],
	}
	app.radius = max(math.sqrt(ext[0]*ext[0] + ext[1]*ext[1] + ext[2]*ext[2]) * 0.5, 1.0)
	_, base := os.split_path(path)
	app.title = fmt.aprintf("hw_cad — %s (%d tris)", base, app.mesh_data.tri_count)
	app.in_path = path
	if fi, serr := os.stat(path, context.temp_allocator); serr == nil {
		app.last_mtime = fi.modification_time
	}
	return true
}

reupload_gpu_buffers :: proc(app: ^App) {
	if app.device == nil || app.vert_count == 0 { return }
	if app.vbuf_flat != nil { app.vbuf_flat->release(); app.vbuf_flat = nil }
	if app.vbuf_smooth != nil { app.vbuf_smooth->release(); app.vbuf_smooth = nil }
	byte_len := NS.UInteger(len(app.verts) * size_of(GPU_Vertex))
	app.vbuf_flat = app.device->newBufferWithBytes(raw_data(app.verts), byte_len, MTL.ResourceOptions{})
	sverts := build_gpu_verts(&app.mesh_data, true, context.temp_allocator)
	app.vbuf_smooth = app.device->newBufferWithBytes(raw_data(sverts), byte_len, MTL.ResourceOptions{})
}

maybe_hot_reload :: proc(app: ^App) {
	if !app.watch || app.in_path == "" { return }
	now := time.now()
	if time.duration_milliseconds(time.diff(app.last_poll, now)) < 250.0 { return }
	app.last_poll = now
	fi, serr := os.stat(app.in_path, context.temp_allocator)
	if serr != nil || fi.modification_time == app.last_mtime { return }

	old_mesh := app.mesh_data
	old_bvh := app.bvh_data
	old_feat := app.feat_rec
	old_verts := app.verts
	old_title := app.title
	app.mesh_data = {}
	app.bvh_data = {}
	app.feat_rec = {}
	app.verts = nil
	app.title = ""
	if !load_cad_file(app.in_path, app) {
		app.mesh_data = old_mesh
		app.bvh_data = old_bvh
		app.feat_rec = old_feat
		app.verts = old_verts
		app.title = old_title
		app.last_mtime = fi.modification_time
		return
	}
	mesh.bvh_destroy(&old_bvh)
	brep.feature_recognition_destroy(&old_feat)
	mesh.mesh_destroy(&old_mesh)
	delete(old_verts)
	delete(old_title)
	reupload_gpu_buffers(app)
	app.picked_feat_idx = -1
	app.has_pick_a = false
	app.has_pick_b = false
	rebuild_overlay_buffers(app)
	fmt.printf("viewer: hot-reloaded %s (%d tris)\n", app.in_path, app.mesh_data.tri_count)
}

pick_at_uv :: proc(app: ^App, u, v: f32, w, h: int) -> (hit: mesh.Ray_Hit, pt: [3]f32, norm: [3]f32, ok: bool) {
	if app.mesh_data.tri_count == 0 || app.bvh_data.nodes_used == 0 { return {}, {}, {}, false }
	fov := f32(35.0 * math.PI / 180.0)
	dist := app.radius / math.sin(fov * 0.5) * 1.25 * max(app.zoom, 0.15)
	cam_dir, cam_right, cam_up := camera_basis(app)
	target := app.center + cam_right * app.pan[0] + cam_up * app.pan[1]
	cam_pos := target + cam_dir * dist
	fwd := linalg.normalize(target - cam_pos)
	aspect := f32(max(w, 1)) / f32(max(h, 1))
	half_h := math.tan(fov * 0.5)
	half_w := half_h * aspect
	ndc_x := u * 2.0 - 1.0
	ndc_y := 1.0 - v * 2.0
	ray_dir := linalg.normalize(fwd + cam_right * (ndc_x * half_w) + cam_up * (ndc_y * half_h))
	rh := mesh.bvh_ray_nearest(&app.bvh_data, &app.mesh_data, cam_pos, ray_dir)
	if !rh.hit { return rh, {}, {}, false }
	pt = cam_pos + ray_dir * rh.t
	ti := int(rh.tri)
	norm = {app.mesh_data.nx[ti], app.mesh_data.ny[ti], app.mesh_data.nz[ti]}
	return rh, pt, norm, true
}

init_metal :: proc(device: ^MTL.Device, format: MTL.PixelFormat, user: rawptr) -> bool {
	app := (^App)(user)
	app.device = device

	lib_bytes := METALLIB_BYTES
	lib_data := CF.dispatch_data_create(raw_data(lib_bytes), len(lib_bytes), nil, nil)
	lib, l_err := device->newLibraryWithData(lib_data)
	if lib == nil {
		fmt.eprintln("viewer: failed to load viewer.metallib:", l_err)
		return false
	}
	defer lib->release()

	vs_fn := lib->newFunctionWithName(NS.AT("cad_vs"))
	fs_fn := lib->newFunctionWithName(NS.AT("cad_fs"))
	if vs_fn == nil || fs_fn == nil {
		fmt.eprintln("viewer: missing cad_vs or cad_fs shader function")
		return false
	}
	defer vs_fn->release()
	defer fs_fn->release()

	pdesc := MTL.RenderPipelineDescriptor.alloc()->init()
	defer pdesc->release()
	pdesc->setVertexFunction(vs_fn)
	pdesc->setFragmentFunction(fs_fn)
	pdesc->colorAttachments()->object(0)->setPixelFormat(format)
	pdesc->setDepthAttachmentPixelFormat(.Depth32Float)

	pso, p_err := device->newRenderPipelineStateWithDescriptor(pdesc)
	if pso == nil {
		fmt.eprintln("viewer: pipeline creation failed:", p_err)
		return false
	}
	app.pipeline = pso

	dsdesc := MTL.DepthStencilDescriptor.alloc()->init()
	defer dsdesc->release()
	dsdesc->setDepthCompareFunction(.Less)
	dsdesc->setDepthWriteEnabled(true)
	app.depth_state = device->newDepthStencilStateWithDescriptor(dsdesc)

	gds := MTL.DepthStencilDescriptor.alloc()->init()
	defer gds->release()
	gds->setDepthCompareFunction(.Less)
	gds->setDepthWriteEnabled(false)
	app.grid_depth = device->newDepthStencilStateWithDescriptor(gds)

	gvs := lib->newFunctionWithName(NS.AT("grid_vs"))
	gfs := lib->newFunctionWithName(NS.AT("grid_fs"))
	if gvs != nil && gfs != nil {
		defer gvs->release()
		defer gfs->release()
		gpdesc := MTL.RenderPipelineDescriptor.alloc()->init()
		defer gpdesc->release()
		gpdesc->setVertexFunction(gvs)
		gpdesc->setFragmentFunction(gfs)
		gca := gpdesc->colorAttachments()->object(0)
		gca->setPixelFormat(format)
		gca->setBlendingEnabled(true)
		gca->setSourceRGBBlendFactor(.SourceAlpha)
		gca->setDestinationRGBBlendFactor(.OneMinusSourceAlpha)
		gca->setSourceAlphaBlendFactor(.One)
		gca->setDestinationAlphaBlendFactor(.OneMinusSourceAlpha)
		gpdesc->setDepthAttachmentPixelFormat(.Depth32Float)
		gpso, _ := device->newRenderPipelineStateWithDescriptor(gpdesc)
		app.grid_pipe = gpso
	}

	ods := MTL.DepthStencilDescriptor.alloc()->init()
	defer ods->release()
	ods->setDepthCompareFunction(.LessEqual)
	ods->setDepthWriteEnabled(false)
	app.overlay_depth = device->newDepthStencilStateWithDescriptor(ods)

	ovs := lib->newFunctionWithName(NS.AT("overlay_vs"))
	ofs := lib->newFunctionWithName(NS.AT("overlay_fs"))
	if ovs != nil && ofs != nil {
		defer ovs->release()
		defer ofs->release()
		opdesc := MTL.RenderPipelineDescriptor.alloc()->init()
		defer opdesc->release()
		opdesc->setVertexFunction(ovs)
		opdesc->setFragmentFunction(ofs)
		oca := opdesc->colorAttachments()->object(0)
		oca->setPixelFormat(format)
		oca->setBlendingEnabled(true)
		oca->setSourceRGBBlendFactor(.SourceAlpha)
		oca->setDestinationRGBBlendFactor(.OneMinusSourceAlpha)
		oca->setSourceAlphaBlendFactor(.One)
		oca->setDestinationAlphaBlendFactor(.OneMinusSourceAlpha)
		opdesc->setDepthAttachmentPixelFormat(.Depth32Float)
		opso, _ := device->newRenderPipelineStateWithDescriptor(opdesc)
		app.overlay_pipe = opso
	}

	hds := MTL.DepthStencilDescriptor.alloc()->init()
	defer hds->release()
	hds->setDepthCompareFunction(.Always)
	hds->setDepthWriteEnabled(false)
	app.hud_depth = device->newDepthStencilStateWithDescriptor(hds)

	hvs := lib->newFunctionWithName(NS.AT("hud_vs"))
	hfs := lib->newFunctionWithName(NS.AT("hud_fs"))
	if hvs != nil && hfs != nil {
		defer hvs->release()
		defer hfs->release()
		hpdesc := MTL.RenderPipelineDescriptor.alloc()->init()
		defer hpdesc->release()
		hpdesc->setVertexFunction(hvs)
		hpdesc->setFragmentFunction(hfs)
		hca := hpdesc->colorAttachments()->object(0)
		hca->setPixelFormat(format)
		hca->setBlendingEnabled(true)
		hca->setSourceRGBBlendFactor(.SourceAlpha)
		hca->setDestinationRGBBlendFactor(.OneMinusSourceAlpha)
		hca->setSourceAlphaBlendFactor(.One)
		hca->setDestinationAlphaBlendFactor(.OneMinusSourceAlpha)
		hpdesc->setDepthAttachmentPixelFormat(.Depth32Float)
		hpso, _ := device->newRenderPipelineStateWithDescriptor(hpdesc)
		app.hud_pipe = hpso
	}

	if app.vert_count > 0 {
		byte_len := NS.UInteger(len(app.verts) * size_of(GPU_Vertex))
		app.vbuf_flat = device->newBufferWithBytes(raw_data(app.verts), byte_len, MTL.ResourceOptions{})
		sverts := build_gpu_verts(&app.mesh_data, true, context.temp_allocator)
		app.vbuf_smooth = device->newBufferWithBytes(raw_data(sverts), byte_len, MTL.ResourceOptions{})
	}
	rebuild_overlay_buffers(app)
	return true
}

ensure_depth :: proc(app: ^App, w, h: int) {
	if app.depth_tex != nil && app.depth_w == w && app.depth_h == h {
		return
	}
	if app.depth_tex != nil {
		app.depth_tex->release()
	}
	tdesc := MTL.TextureDescriptor.texture2DDescriptorWithPixelFormat(.Depth32Float, NS.UInteger(w), NS.UInteger(h), false)
	tdesc->setUsage({.RenderTarget})
	tdesc->setStorageMode(.Private)
	app.depth_tex = app.device->newTextureWithDescriptor(tdesc)
	app.depth_w = w
	app.depth_h = h
}

Material_Preset :: struct {
	name: string,
	rgb:  [3]f32,
}

MATERIAL_PRESETS := [7]Material_Preset{
	{"aluminum", {0.72, 0.71, 0.68}},
	{"titanium", {0.58, 0.60, 0.63}},
	{"steel",    {0.48, 0.50, 0.54}},
	{"brass",    {0.78, 0.63, 0.30}},
	{"copper",   {0.76, 0.45, 0.32}},
	{"pla",      {0.86, 0.85, 0.82}},
	{"slate",    {0.28, 0.32, 0.38}},
}

apply_view_preset :: proc(app: ^App, name: string) -> bool {
	switch name {
	case "iso":    app.azimuth_deg = 42.0;   app.elevation_deg = 24.0
	case "front":  app.azimuth_deg = 0.0;    app.elevation_deg = 0.0
	case "back":   app.azimuth_deg = 180.0;  app.elevation_deg = 0.0
	case "right":  app.azimuth_deg = 90.0;   app.elevation_deg = 0.0
	case "left":   app.azimuth_deg = -90.0;  app.elevation_deg = 0.0
	case "top":    app.azimuth_deg = 0.0;    app.elevation_deg = 85.0
	case "bottom": app.azimuth_deg = 0.0;    app.elevation_deg = -85.0
	case:
		return false
	}
	return true
}

apply_material_preset :: proc(app: ^App, name: string) -> bool {
	lower := strings.to_lower(name, context.temp_allocator)
	for preset, i in MATERIAL_PRESETS {
		if preset.name == lower {
			app.material_idx = i
			return true
		}
	}
	return false
}

camera_basis :: proc(app: ^App) -> (cam_dir, right, up: [3]f32) {
	az := app.azimuth_deg * math.PI / 180.0
	el := clamp(app.elevation_deg, -85.0, 85.0) * math.PI / 180.0
	cam_dir = {math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)}
	fwd := -cam_dir
	right = linalg.normalize(linalg.cross(fwd, [3]f32{0, 0, 1}))
	up = linalg.cross(right, fwd)
	return
}

make_uniforms :: proc(app: ^App, w, h: int) -> Uniforms {
	fov := f32(35.0 * math.PI / 180.0)
	dist := app.radius / math.sin(fov * 0.5) * 1.25 * max(app.zoom, 0.15)
	cam_dir, cam_right, cam_up := camera_basis(app)
	target := app.center + cam_right * app.pan[0] + cam_up * app.pan[1]
	cam_pos := target + cam_dir * dist

	aspect := f32(max(w, 1)) / f32(max(h, 1))
	near_p := max(dist - app.radius * 3.0, 0.05)
	far_p := dist + app.radius * 4.0

	// Right-handed Metal perspective matrix mapping eye-space z in [-near, -far] -> clip z/w in [0, 1].
	fov_tan := math.tan(fov * 0.5)
	focal := f32(1.0) / fov_tan
	proj: matrix[4, 4]f32
	proj[0, 0] = focal / aspect
	proj[1, 1] = focal
	proj[2, 2] = -far_p / (far_p - near_p)
	proj[3, 2] = -1.0
	proj[2, 3] = -(far_p * near_p) / (far_p - near_p)
	// Explicit right-handed look-at matrix (avoids empty rows observed with linalg.matrix4_look_at_f32 on -o:speed).
	fwd := linalg.normalize(target - cam_pos)
	right := linalg.normalize(linalg.cross(fwd, [3]f32{0, 0, 1}))
	up := linalg.cross(right, fwd)
	view := matrix[4, 4]f32{
		 right.x,  right.y,  right.z, -linalg.dot(right, cam_pos),
		    up.x,     up.y,     up.z, -linalg.dot(up, cam_pos),
		  -fwd.x,   -fwd.y,   -fwd.z,  linalg.dot(fwd, cam_pos),
		       0,        0,        0,  1,
	}
	mvp := proj * view

	kdir := linalg.normalize(right * 0.55 + up * 0.65 - fwd * 0.55)
	fdir := linalg.normalize(-right * 0.7 + up * 0.25 - fwd * 0.4)
	rdir := linalg.normalize(fwd * 0.6 + up * 0.7)

	// Choose a clean metric grid spacing (1, 2, 5, 10, 20, 50 mm) from part radius.
	grid_rad := max(app.radius * 3.0, 25.0)
	raw_step := grid_rad / 15.0
	grid_step := f32(10.0)
	switch {
	case raw_step <= 1.5:  grid_step = 1.0
	case raw_step <= 3.5:  grid_step = 2.0
	case raw_step <= 7.5:  grid_step = 5.0
	case raw_step <= 15.0: grid_step = 10.0
	case raw_step <= 35.0: grid_step = 20.0
	case:                  grid_step = 50.0
	}

	z_min := app.mesh_data.bounds_min[2]
	z_ext := max(app.mesh_data.bounds_max[2] - z_min, 0.001)
	clip_on := f32(1.0) if app.clip_frac < 0.999 else f32(0.0)
	clip_z := z_min + clamp(app.clip_frac, VIEWER_CLIP_FRAC_MIN, 1.0) * z_ext
	band_mm := max(z_ext * 0.015, 0.12)

	mat_rgb := MATERIAL_PRESETS[clamp(app.material_idx, 0, len(MATERIAL_PRESETS) - 1)].rgb
	return Uniforms{
		mvp          = mvp,
		key_overhang = {kdir.x, kdir.y, kdir.z, -math.sin(f32(45.0 * math.PI / 180.0))},
		fill_zfloor  = {fdir.x, fdir.y, fdir.z, app.mesh_data.bounds_min[2] + 0.05},
		rim_mode     = {rdir.x, rdir.y, rdir.z, f32(app.mode)},
		cam_pos      = {cam_pos.x, cam_pos.y, cam_pos.z, grid_step},
		base_color   = {mat_rgb[0], mat_rgb[1], mat_rgb[2], grid_rad},
		clip_params  = {clip_z, clip_on, band_mm, f32(1.0) if app.color_parts else f32(0.0)},
	}
}

// Matches Metal's `struct OverlayVertex { packed_float3 pos; packed_float4 color; }` (28 bytes).
Overlay_Vertex :: struct #packed {
	pos:   [3]f32,
	color: [4]f32,
}

OVERLAY_TRI_COLOR :: [4]f32{1.0, 0.58, 0.14, 0.35} // semi-transparent amber
OVERLAY_LINE_COLOR :: [4]f32{1.0, 0.85, 0.22, 0.95} // crisp amber-yellow caliper

overlay_append_cross :: proc(dst: ^[dynamic]Overlay_Vertex, p: [3]f32, s: f32, col: [4]f32) {
	axes := [3][3]f32{{s, 0, 0}, {0, s, 0}, {0, 0, s}}
	for a in axes {
		append(dst, Overlay_Vertex{pos = p - a, color = col}, Overlay_Vertex{pos = p + a, color = col})
	}
}

// Rebuilds the selection-highlight triangle list and the caliper line list from
// current viewer state, then uploads them to shared-memory Metal buffers.
rebuild_overlay_buffers :: proc(app: ^App) {
	if app.overlay_tri_buf != nil { app.overlay_tri_buf->release(); app.overlay_tri_buf = nil }
	if app.overlay_line_buf != nil { app.overlay_line_buf->release(); app.overlay_line_buf = nil }
	app.overlay_tri_count = 0
	app.overlay_line_count = 0
	if app.device == nil { return }

	tris := make([dynamic]Overlay_Vertex, 0, 512, context.temp_allocator)
	defer delete(tris)
	lines := make([dynamic]Overlay_Vertex, 0, 16, context.temp_allocator)
	defer delete(lines)

	if app.picked_feat_idx >= 0 && app.picked_feat_idx < len(app.feat_rec.features) {
		m := &app.mesh_data
		limit := min(m.tri_count, len(app.feat_rec.tri_to_id))
		for t := 0; t < limit; t += 1 {
			if app.feat_rec.tri_to_id[t] != app.picked_feat_idx { continue }
			for k := 0; k < 3; k += 1 {
				vi := m.idx[t * 3 + k]
				append(&tris, Overlay_Vertex{pos = {m.vx[vi], m.vy[vi], m.vz[vi]}, color = OVERLAY_TRI_COLOR})
			}
		}
	}

	if app.has_pick_a {
		tick := max(app.radius * 0.03, 0.05)
		overlay_append_cross(&lines, app.pick_a, tick, OVERLAY_LINE_COLOR)
		if app.has_pick_b {
			append(&lines, Overlay_Vertex{pos = app.pick_a, color = OVERLAY_LINE_COLOR})
			append(&lines, Overlay_Vertex{pos = app.pick_b, color = OVERLAY_LINE_COLOR})
			overlay_append_cross(&lines, app.pick_b, tick, OVERLAY_LINE_COLOR)
		}
	}

	if len(tris) > 0 {
		app.overlay_tri_buf = app.device->newBufferWithBytes(raw_data(tris), NS.UInteger(len(tris) * size_of(Overlay_Vertex)), MTL.ResourceOptions{})
		app.overlay_tri_count = len(tris)
	}
	if len(lines) > 0 {
		app.overlay_line_buf = app.device->newBufferWithBytes(raw_data(lines), NS.UInteger(len(lines) * size_of(Overlay_Vertex)), MTL.ResourceOptions{})
		app.overlay_line_count = len(lines)
	}
}

encode_frame :: proc(app: ^App, cmd: ^MTL.CommandBuffer, target: ^MTL.Texture) {
	w := int(target->width())
	h := int(target->height())
	ensure_depth(app, w, h)

	rpass := MTL.RenderPassDescriptor.renderPassDescriptor()
	ca := rpass->colorAttachments()->object(0)
	ca->setTexture(target)
	ca->setLoadAction(.Clear)
	ca->setStoreAction(.Store)
	ca->setClearColor(MTL.ClearColor{0.016, 0.019, 0.024, 1.0})

	da := rpass->depthAttachment()
	da->setTexture(app.depth_tex)
	da->setLoadAction(.Clear)
	da->setStoreAction(.DontCare)
	da->setClearDepth(1.0)

	enc := cmd->renderCommandEncoderWithDescriptor(rpass)
	u := make_uniforms(app, w, h)
	vbuf := app.vbuf_smooth if app.smooth else app.vbuf_flat
	if vbuf != nil && app.vert_count > 0 {
		enc->setRenderPipelineState(app.pipeline)
		enc->setDepthStencilState(app.depth_state)
		enc->setTriangleFillMode(.Lines if app.wireframe else .Fill)
		enc->setVertexBuffer(vbuf, 0, 0)
		enc->setVertexBytes(&u, size_of(u), 1)
		enc->setFragmentBytes(&u, size_of(u), 1)
		enc->drawPrimitives(.Triangle, 0, NS.UInteger(app.vert_count))
	}
	if app.show_grid && app.grid_pipe != nil && app.grid_depth != nil {
		enc->setTriangleFillMode(.Fill)
		enc->setRenderPipelineState(app.grid_pipe)
		enc->setDepthStencilState(app.grid_depth)
		enc->setVertexBytes(&u, size_of(u), 1)
		enc->setFragmentBytes(&u, size_of(u), 1)
		enc->drawPrimitives(.Triangle, 0, 6)
	}
	if app.overlay_pipe != nil && app.overlay_depth != nil {
		enc->setTriangleFillMode(.Fill)
		enc->setRenderPipelineState(app.overlay_pipe)
		enc->setDepthStencilState(app.overlay_depth)
		enc->setVertexBytes(&u, size_of(u), 1)
		enc->setFragmentBytes(&u, size_of(u), 1)
		if app.overlay_tri_buf != nil && app.overlay_tri_count > 0 {
			enc->setVertexBuffer(app.overlay_tri_buf, 0, 0)
			enc->drawPrimitives(.Triangle, 0, NS.UInteger(app.overlay_tri_count))
		}
		if app.overlay_line_buf != nil && app.overlay_line_count > 0 {
			enc->setVertexBuffer(app.overlay_line_buf, 0, 0)
			enc->drawPrimitives(.Line, 0, NS.UInteger(app.overlay_line_count))
		}
	}
	if app.show_hud && app.hud_pipe != nil && app.hud_depth != nil {
		hud_verts := build_hud_verts(app, w, h, context.temp_allocator)
		if len(hud_verts) > 0 {
			enc->setTriangleFillMode(.Fill)
			enc->setCullMode(.None)
			enc->setRenderPipelineState(app.hud_pipe)
			enc->setDepthStencilState(app.hud_depth)
			hbuf := app.device->newBufferWithBytes(raw_data(hud_verts), NS.UInteger(len(hud_verts) * size_of(HUD_Vertex)), MTL.ResourceOptions{})
			if hbuf != nil {
				defer hbuf->release()
				enc->setVertexBuffer(hbuf, 0, 0)
				enc->drawPrimitives(.Triangle, 0, NS.UInteger(len(hud_verts)))
			}
		}
	}
	enc->endEncoding()
}

hud_basename :: proc(path: string) -> string {
	idx := strings.last_index_byte(path, '/')
	if idx >= 0 && idx + 1 < len(path) {
		return path[idx + 1:]
	}
	return path
}

build_hud_verts :: proc(app: ^App, w, h: int, allocator := context.temp_allocator) -> []HUD_Vertex {
	app.slider_rect = {}
	app.hud_card_rect = {}
	if w < 220 || h < 160 {
		return nil
	}
	fw := f32(w)
	fh := f32(h)
	// Scale glyph size gently for Retina vs 1x headless PNGs.
	scale: f32 = 2.0 if w >= 1200 else 1.5
	pad: f32 = 12.0 * (scale / 1.5)
	lh: f32 = HUD_LINE_ADV * scale
	margin: f32 = 16.0

	name := hud_basename(app.in_path)
	if len(name) > 28 {
		name = name[:28]
	}
	ext_x := app.mesh_data.bounds_max[0] - app.mesh_data.bounds_min[0]
	ext_y := app.mesh_data.bounds_max[1] - app.mesh_data.bounds_min[1]
	ext_z := app.mesh_data.bounds_max[2] - app.mesh_data.bounds_min[2]
	mode_str := "STUDIO"
	if app.mode == 1 {
		mode_str = "NORMAL"
	} else if app.mode == 2 {
		mode_str = "OVERHANG"
	}
	wt_str := "WT" if app.mesh_data.watertight else "OPEN"

	line_tris := fmt.tprintf("TRIS %d  [%s]", app.mesh_data.tri_count, wt_str)
	line_dims := fmt.tprintf("DIM  %.1f x %.1f x %.1f mm", ext_x, ext_y, ext_z)
	line_mode := fmt.tprintf("MODE %s  |  CLIP %.0f%%", mode_str, app.clip_frac * 100.0)

	lines_n := 4 + len(app.hud_params)
	if len(app.hud_params) > 0 {
		lines_n += 1 // section divider spacer
	}
	card_w := max(hud_text_width(line_dims, scale), hud_text_width(name, scale))
	card_w = max(card_w, hud_text_width(line_mode, scale))
	card_w = max(card_w, hud_text_width(line_tris, scale))
	for p in app.hud_params {
		card_w = max(card_w, hud_text_width(p, scale))
	}
	card_w = clamp(card_w + pad * 2.0, 220.0, fw * 0.44)
	card_h := pad * 2.0 + f32(lines_n) * lh + 18.0

	app.hud_card_rect = {margin, margin, card_w, card_h}
	verts := make([dynamic]HUD_Vertex, 0, 1024, allocator)
	hud_push_rect(&verts, margin, margin, card_w, card_h, fw, fh, HUD_BG)
	hud_push_border(&verts, margin, margin, card_w, card_h, 1.0, fw, fh, HUD_BORDER)
	// Crisp amber Swiss-Grid top accent stripe.
	hud_push_rect(&verts, margin, margin, card_w, 2.0, fw, fh, HUD_ACCENT)

	tx := margin + pad
	ty := margin + pad + 2.0
	hud_push_text(&verts, name, tx, ty, scale, fw, fh, HUD_TEXT)
	ty += lh + 2.0
	hud_push_text(&verts, line_tris, tx, ty, scale, fw, fh, HUD_ACCENT if app.mesh_data.watertight else HUD_DIM)
	ty += lh
	hud_push_text(&verts, line_dims, tx, ty, scale, fw, fh, HUD_DIM)
	ty += lh
	hud_push_text(&verts, line_mode, tx, ty, scale, fw, fh, HUD_DIM)
	ty += lh + 4.0

	// Compact Z-clip slider track inside the HUD card (record pixel rect for drag hit-testing).
	sx := tx
	sy := ty
	sw := card_w - pad * 2.0
	sh: f32 = 6.0
	app.slider_rect = {sx, sy - 6.0, sw, sh + 12.0}
	hud_push_slider(&verts, sx, sy, sw, sh, app.clip_frac, fw, fh, HUD_BORDER, HUD_ACCENT, HUD_TEXT)
	ty += 12.0

	if len(app.hud_params) > 0 {
		hud_push_rect(&verts, tx, ty - 2.0, card_w - pad * 2.0, 1.0, fw, fh, HUD_BORDER)
		ty += lh * 0.65
		for p in app.hud_params {
			hud_push_text(&verts, p, tx, ty, scale, fw, fh, HUD_TEXT)
			ty += lh
		}
	}

	// Bottom-left caliper readout pill when 2 points are picked.
	if app.has_pick_a && app.has_pick_b {
		dist := linalg.length(app.pick_b - app.pick_a)
		cal_txt := fmt.tprintf("CALIPER  %.3f mm", dist)
		cw := hud_text_width(cal_txt, scale) + pad * 2.0
		ch := lh + 10.0
		cy := fh - margin - ch
		hud_push_rect(&verts, margin, cy, cw, ch, fw, fh, HUD_BG)
		hud_push_border(&verts, margin, cy, cw, ch, 1.0, fw, fh, HUD_ACCENT)
		hud_push_text(&verts, cal_txt, margin + pad, cy + 6.0, scale, fw, fh, HUD_ACCENT)
	}

	// Bottom-right subtle key legend pill.
	hint := "1-3 MODE  S SMOOTH  W WIRE  G GRID  C CALIPER  [ ] CLIP  H HUD  R RESET"
	hw := hud_text_width(hint, 1.0) + 18.0
	if hw + margin * 2.0 < fw * 0.72 {
		hh: f32 = 20.0
		hx := fw - margin - hw
		hy := fh - margin - hh
		hud_push_rect(&verts, hx, hy, hw, hh, fw, fh, HUD_BG)
		hud_push_border(&verts, hx, hy, hw, hh, 1.0, fw, fh, HUD_BORDER)
		hud_push_text(&verts, hint, hx + 9.0, hy + 7.0, 1.0, fw, fh, HUD_DIM)
	}
	return verts[:]
}

on_frame :: proc(f: ^platform.Frame) -> bool {
	app := (^App)(f.user)
	if f.target != nil {
		app.view_w = int(f.target->width())
		app.view_h = int(f.target->height())
	}
	// Event positions arrive in backing points while the drawable (and the pick buffer) are in
	// device pixels, so remember the frame scale to map clicks on Retina displays.
	app.view_scale = f.scale if f.scale > 0.0 else 1.0
	maybe_hot_reload(app)
	for ev in f.events {
		switch ev.kind {
		case .Mouse_Down:
			if ev.button == .Left {
				px := ev.pos.x * app.view_scale
				py := ev.pos.y * app.view_scale
				sr := app.slider_rect
				cr := app.hud_card_rect
				if app.show_hud && sr[2] > 0 && px >= sr[0] && px <= sr[0] + sr[2] && py >= sr[1] && py <= sr[1] + sr[3] {
					app.dragging_slider = true
					app.slider_drag_x = sr[0]
					app.slider_drag_w = sr[2]
					app.clip_frac = clamp((px - sr[0]) / sr[2], VIEWER_CLIP_FRAC_MIN, 1.0)
				} else if app.show_hud && cr[2] > 0 && px >= cr[0] && px <= cr[0] + cr[2] && py >= cr[1] && py <= cr[1] + cr[3] {
					// Absorb clicks on the HUD card so they never orbit or pick hidden geometry.
					continue
				} else {
					app.dragging = true
					app.down_pos = ev.pos
					app.last_mouse = ev.pos
				}
			} else if ev.button == .Right {
				app.panning = true
				app.last_mouse = ev.pos
			}
		case .Mouse_Up:
			if ev.button == .Left {
				if app.dragging_slider {
					app.dragging_slider = false
					continue
				}
				moved := linalg.length(ev.pos - app.down_pos)
				app.dragging = false
				if moved < 4.0 && app.view_w > 0 && app.view_h > 0 {
					// C1: ev.pos is in backing points, view_w/view_h are drawable pixels.
					u := (ev.pos.x * app.view_scale) / f32(app.view_w)
					v := (ev.pos.y * app.view_scale) / f32(app.view_h)
					if rh, pt, norm, hit := pick_at_uv(app, u, v, app.view_w, app.view_h); hit {
						feat_label := ""
						feat_idx := -1
						ti := int(rh.tri)
						if ti >= 0 && ti < len(app.feat_rec.tri_to_id) {
							fi := app.feat_rec.tri_to_id[ti]
							if fi >= 0 && fi < len(app.feat_rec.features) {
								feat_label = brep.format_rec_feature(app.feat_rec.features[fi], context.temp_allocator)
								feat_idx = fi
							}
						}
						if feat_label != "" {
							fmt.printf("pick: tri=%d pt=[%.3f, %.3f, %.3f] mm | %s\n", rh.tri, pt[0], pt[1], pt[2], feat_label)
						} else {
							fmt.printf("pick: tri=%d pt=[%.3f, %.3f, %.3f] mm n=[%.3f, %.3f, %.3f]\n",
								rh.tri, pt[0], pt[1], pt[2], norm[0], norm[1], norm[2])
						}
						app.picked_feat_idx = feat_idx
						if app.caliper_mode {
							if !app.has_pick_a {
								app.pick_a = pt
								app.has_pick_a = true
								app.has_pick_b = false
								fmt.printf("caliper A set: [%.3f, %.3f, %.3f] mm (click point B)\n", pt[0], pt[1], pt[2])
							} else if !app.has_pick_b {
								d := pt - app.pick_a
								app.pick_b = pt
								app.has_pick_b = true
								fmt.printf("caliper: dist=%.3f mm (dx=%.3f dy=%.3f dz=%.3f)\n",
									linalg.length(d), d[0], d[1], d[2])
							} else {
								app.pick_a = pt
								app.has_pick_b = false
								fmt.printf("caliper A set: [%.3f, %.3f, %.3f] mm (click point B)\n", pt[0], pt[1], pt[2])
							}
						}
						rebuild_overlay_buffers(app)
					} else {
						fmt.println("pick: miss")
						app.picked_feat_idx = -1
						app.has_pick_a = false
						app.has_pick_b = false
						rebuild_overlay_buffers(app)
					}
				}
			} else if ev.button == .Right {
				app.panning = false
			}
		case .Mouse_Move:
			if app.dragging_slider && app.slider_drag_w > 0 {
				px := ev.pos.x * app.view_scale
				app.clip_frac = clamp((px - app.slider_drag_x) / app.slider_drag_w, VIEWER_CLIP_FRAC_MIN, 1.0)
			} else if app.dragging {
				d := ev.pos - app.last_mouse
				app.last_mouse = ev.pos
				app.azimuth_deg -= d.x * 0.45
				app.elevation_deg = clamp(app.elevation_deg + d.y * 0.45, -85.0, 85.0)
			} else if app.panning {
				d := ev.pos - app.last_mouse
				app.last_mouse = ev.pos
				scale := app.radius * app.zoom * 0.0025
				app.pan[0] -= d.x * scale
				app.pan[1] += d.y * scale
			}
		case .Scroll:
			factor := f32(math.exp(f64(-ev.delta.y * 0.01)))
			app.zoom = clamp(app.zoom * factor, 0.15, 8.0)
		case .Key_Down:
			#partial switch ev.key {
			case .N1: app.mode = 0
			case .N2: app.mode = 1
			case .N3, .O: app.mode = 2
			case .S: app.smooth = !app.smooth
			case .W: app.wireframe = !app.wireframe
			case .G: app.show_grid = !app.show_grid
			case .H: app.show_hud = !app.show_hud
			case .P: app.color_parts = !app.color_parts
			case .C:
				app.caliper_mode = !app.caliper_mode
				app.has_pick_a = false
				app.has_pick_b = false
				rebuild_overlay_buffers(app)
				fmt.printf("viewer: caliper mode %v\n", app.caliper_mode)
			case .M: app.material_idx = (app.material_idx + 1) % len(MATERIAL_PRESETS)
			case .F: _ = apply_view_preset(app, "front")
			case .B: _ = apply_view_preset(app, "back")
			case .T: _ = apply_view_preset(app, "top")
			case .L: _ = apply_view_preset(app, "left")
			case .I: _ = apply_view_preset(app, "iso")
			case .Left_Bracket:  app.clip_frac = clamp(app.clip_frac - 0.05, VIEWER_CLIP_FRAC_MIN, 1.0)
			case .Right_Bracket: app.clip_frac = clamp(app.clip_frac + 0.05, VIEWER_CLIP_FRAC_MIN, 1.0)
			case .R:
				app.azimuth_deg = 42.0
				app.elevation_deg = 24.0
				app.zoom = 1.0
				app.pan = {0, 0}
				app.clip_frac = 1.0
			case .Escape:
				os.exit(0)
			case:
			}
		case .Mouse_Exit:
			// Clear latch flags so a lost Mouse_Up cannot leave orbit/slider stuck on hover.
			app.dragging = false
			app.panning = false
			app.dragging_slider = false
		case .Key_Up, .Text, .Marked_Text:
		}
	}
	encode_frame(app, f.command, f.target)
	return false
}

render_headless_png :: proc(app: ^App, out_path: string, w, h: int) -> bool {
	t0 := time.now()
	device := MTL.CreateSystemDefaultDevice()
	if device == nil {
		fmt.eprintln("viewer: no Metal device available")
		return false
	}
	queue := device->newCommandQueue()
	if queue == nil {
		fmt.eprintln("viewer: failed to create Metal command queue")
		return false
	}
	defer queue->release()
	if !init_metal(device, .RGBA8Unorm_sRGB, app) {
		return false
	}

	tdesc := MTL.TextureDescriptor.texture2DDescriptorWithPixelFormat(.RGBA8Unorm_sRGB, NS.UInteger(w), NS.UInteger(h), false)
	tdesc->setUsage({.RenderTarget})
	tdesc->setStorageMode(.Shared)
	tex := device->newTextureWithDescriptor(tdesc)
	if tex == nil {
		fmt.eprintf("viewer: failed to create %dx%d Metal render target texture\n", w, h)
		return false
	}
	defer tex->release()

	cmd := queue->commandBuffer()
	encode_frame(app, cmd, tex)
	cmd->commit()
	cmd->waitUntilCompleted()
	if cmd->status() == .Error {
		fmt.eprintln("viewer: GPU command buffer error:", cmd->error() != nil ? cmd->error()->localizedDescription()->odinString() : "unknown")
	}

	rgba := make([]u8, w * h * 4, context.allocator)
	defer delete(rgba)
	region := MTL.Region{origin = {0, 0, 0}, size = {NS.UInteger(w), NS.UInteger(h), 1}}
	tex->getBytes(raw_data(rgba), NS.UInteger(w * 4), region, 0)

	pixels := (cast([^][4]u8)raw_data(rgba))[:w * h]
	img, ok := image.pixels_to_image(pixels, w, h)
	if !ok {
		fmt.eprintln("viewer: failed to wrap RGBA pixels")
		return false
	}
	if err := png.save_to_file(out_path, &img); err != nil {
		fmt.eprintln("viewer: PNG save failed:", err)
		return false
	}
	ms := time.duration_milliseconds(time.since(t0))
	fmt.printf("Metal snapshot saved: %s (%dx%d, %d tris, %.1f ms)\n", out_path, w, h, app.mesh_data.tri_count, ms)
	return true
}

// Prints an actionable CLI diagnostic and exits with the usage status (2).
cli_fail :: proc(msg: string) {
	fmt.eprintln("viewer:", msg)
	os.exit(2)
}

main :: proc() {
	if len(os.args) < 2 {
		fmt.eprintln("usage: viewer <file.stl|file.obj|file.3mf|file.hwcad|file.step|file.stp> [--png out.png] [--width W] [--height H] [--mode studio|normal|overhang] [--view iso|front|back|left|right|top|bottom] [--material aluminum|titanium|steel|brass|copper|pla|slate] [--az DEG] [--el DEG] [--clip-z FRAC] [--step-res N] [--watch] [--pick U,V] [--caliper U1,V1,U2,V2]")
		os.exit(2)
	}
	in_path := os.args[1]
	png_path := ""
	pick_spec := ""
	caliper_spec := ""
	width := 960
	height := 720
	app := App{
		azimuth_deg     = 42.0,
		elevation_deg   = 24.0,
		zoom            = 1.0,
		smooth          = true,
		show_grid       = true,
		show_hud        = true,
		clip_frac       = 1.0,
		step_res        = 16,
		picked_feat_idx = -1,
	}
	for i := 2; i < len(os.args); i += 1 {
		switch os.args[i] {
		case "--smooth":   app.smooth = true
		case "--flat":     app.smooth = false
		case "--wire":        app.wireframe = true
		case "--no-grid":     app.show_grid = false
		case "--no-hud":      app.show_hud = false
		case "--color-parts": app.color_parts = true
		case "--watch":       app.watch = true
		case "--pick":
			if i + 1 >= len(os.args) {
				cli_fail("--pick needs a U,V value")
			}
			pick_spec = os.args[i + 1]
			i += 1
		case "--caliper":
			if i + 1 >= len(os.args) {
				cli_fail("--caliper needs a U1,V1,U2,V2 value")
			}
			caliper_spec = os.args[i + 1]
			i += 1
		case "--clip-z":
			if i + 1 >= len(os.args) {
				cli_fail("--clip-z needs a fraction of the model height (0..1)")
			}
			cv, ok_c := strconv.parse_f32(os.args[i + 1])
			if !ok_c || !(cv >= 0.0 && cv <= 1.0) {
				cli_fail(fmt.tprintf("--clip-z expects a finite fraction in [0, 1], got \"%s\"", os.args[i + 1]))
			}
			app.clip_frac = cv
			i += 1
		case "--png":
			if i + 1 >= len(os.args) {
				cli_fail("--png needs an output path")
			}
			png_path = os.args[i + 1]
			i += 1
		case "--width":
			if i + 1 >= len(os.args) {
				cli_fail("--width needs a pixel count")
			}
			wv, ok_w := strconv.parse_int(os.args[i + 1])
			if !ok_w || wv <= 0 {
				cli_fail(fmt.tprintf("--width expects a positive integer, got \"%s\"", os.args[i + 1]))
			}
			width = int(wv)
			i += 1
		case "--height":
			if i + 1 >= len(os.args) {
				cli_fail("--height needs a pixel count")
			}
			hv, ok_h := strconv.parse_int(os.args[i + 1])
			if !ok_h || hv <= 0 {
				cli_fail(fmt.tprintf("--height expects a positive integer, got \"%s\"", os.args[i + 1]))
			}
			height = int(hv)
			i += 1
		case "--step-res":
			if i + 1 >= len(os.args) {
				cli_fail("--step-res needs a NURBS tessellation resolution")
			}
			sv, ok_s := strconv.parse_int(os.args[i + 1])
			if !ok_s || sv <= 0 {
				cli_fail(fmt.tprintf("--step-res expects a positive integer, got \"%s\"", os.args[i + 1]))
			}
			app.step_res = int(sv)
			i += 1
		case "--az":
			if i + 1 >= len(os.args) {
				cli_fail("--az needs a camera azimuth in degrees")
			}
			zv, ok_z := strconv.parse_f32(os.args[i + 1])
			if !ok_z {
				cli_fail(fmt.tprintf("--az expects a number, got \"%s\"", os.args[i + 1]))
			}
			app.azimuth_deg = zv
			i += 1
		case "--el":
			if i + 1 >= len(os.args) {
				cli_fail("--el needs a camera elevation in degrees")
			}
			lv, ok_l := strconv.parse_f32(os.args[i + 1])
			if !ok_l {
				cli_fail(fmt.tprintf("--el expects a number, got \"%s\"", os.args[i + 1]))
			}
			app.elevation_deg = lv
			i += 1
		case "--view":
			if i + 1 >= len(os.args) {
				cli_fail("--view needs iso|front|back|left|right|top|bottom")
			}
			if !apply_view_preset(&app, strings.to_lower(os.args[i + 1], context.temp_allocator)) {
				cli_fail(fmt.tprintf("unknown --view \"%s\" (expected iso|front|back|left|right|top|bottom)", os.args[i + 1]))
			}
			i += 1
		case "--material":
			if i + 1 >= len(os.args) {
				cli_fail("--material needs aluminum|titanium|steel|brass|copper|pla|slate")
			}
			if !apply_material_preset(&app, os.args[i + 1]) {
				cli_fail(fmt.tprintf("unknown --material \"%s\" (expected aluminum|titanium|steel|brass|copper|pla|slate)", os.args[i + 1]))
			}
			i += 1
		case "--mode":
			if i + 1 >= len(os.args) {
				cli_fail("--mode needs studio|normal|overhang")
			}
			mode_name := strings.to_lower(os.args[i + 1], context.temp_allocator)
			switch mode_name {
			case "studio":   app.mode = 0
			case "normal":   app.mode = 1
			case "overhang": app.mode = 2
			case:
				cli_fail(fmt.tprintf("unknown --mode \"%s\" (expected studio|normal|overhang)", os.args[i + 1]))
			}
			i += 1
		case:
			cli_fail(fmt.tprintf("unknown argument \"%s\"", os.args[i]))
		}
	}
	if !load_cad_file(in_path, &app) {
		os.exit(1)
	}
	defer delete(app.verts)
	defer mesh.bvh_destroy(&app.bvh_data)
	defer brep.feature_recognition_destroy(&app.feat_rec)
	defer mesh.mesh_destroy(&app.mesh_data)
	defer delete(app.title)

	// Runs before --png so an offscreen capture also contains the amber feature
	// highlight (init_metal uploads the overlay buffers when the pick is known).
	if pick_spec != "" {
		comma := strings.index_byte(pick_spec, ',')
		if comma > 0 {
			pu, ok_u := strconv.parse_f32(pick_spec[:comma])
			pv, ok_v := strconv.parse_f32(pick_spec[comma + 1:])
			if ok_u && ok_v {
				if rh, pt, norm, hit := pick_at_uv(&app, pu, pv, max(width, 64), max(height, 64)); hit {
					feat_label := ""
					feat_idx := -1
					ti := int(rh.tri)
					if ti >= 0 && ti < len(app.feat_rec.tri_to_id) {
						fi := app.feat_rec.tri_to_id[ti]
						if fi >= 0 && fi < len(app.feat_rec.features) {
							feat_label = brep.format_rec_feature(app.feat_rec.features[fi], context.temp_allocator)
							feat_idx = fi
						}
					}
					app.picked_feat_idx = feat_idx
					if feat_label != "" {
						fmt.printf("pick(%.2f,%.2f): tri=%d pt=[%.3f, %.3f, %.3f] mm | %s\n",
							pu, pv, rh.tri, pt[0], pt[1], pt[2], feat_label)
					} else {
						fmt.printf("pick(%.2f,%.2f): tri=%d pt=[%.3f, %.3f, %.3f] mm n=[%.3f, %.3f, %.3f]\n",
							pu, pv, rh.tri, pt[0], pt[1], pt[2], norm[0], norm[1], norm[2])
					}
				} else {
					fmt.printf("pick(%.2f,%.2f): miss\n", pu, pv)
				}
			}
		}
	}

	// Runs after --pick and before --png so a headless capture also contains the
	// crisp amber caliper line plus its endpoint cross ticks.
	if caliper_spec != "" {
		parts := strings.split(caliper_spec, ",", context.temp_allocator)
		vals: [4]f32
		parsed := len(parts) == 4
		if !parsed {
			fmt.eprintln("caliper: expected U1,V1,U2,V2 (4 comma-separated UV fields), got %d field(s) in %q", len(parts), caliper_spec)
		} else {
			for p, k in parts {
				v, ok_num := strconv.parse_f32(strings.trim_space(p))
				if !ok_num {
					fmt.eprintln("caliper: field %d (%q) is not a float; pass UV pairs normalized to 0..1", k + 1, p)
					parsed = false
					break
				}
				vals[k] = v
			}
		}
		if parsed {
			cw := max(width, 64)
			ch := max(height, 64)
			_, ca, _, hit_a := pick_at_uv(&app, vals[0], vals[1], cw, ch)
			_, cb, _, hit_b := pick_at_uv(&app, vals[2], vals[3], cw, ch)
			switch {
			case !hit_a:
				fmt.eprintln("caliper: first endpoint (%.2f,%.2f) missed the model; pick a UV that lands on a visible surface", vals[0], vals[1])
			case !hit_b:
				fmt.eprintln("caliper: second endpoint (%.2f,%.2f) missed the model; pick a UV that lands on a visible surface", vals[2], vals[3])
			case:
				app.caliper_mode = true
				app.pick_a = ca
				app.has_pick_a = true
				app.pick_b = cb
				app.has_pick_b = true
				if pick_spec == "" {
					// No --pick: highlight neither feature, so only the amber
					// caliper line and crosses are drawn.
					app.picked_feat_idx = -1
				}
				rebuild_overlay_buffers(&app)
				dx := cb[0] - ca[0]
				dy := cb[1] - ca[1]
				dz := cb[2] - ca[2]
				dist := math.sqrt(dx * dx + dy * dy + dz * dz)
				fmt.printf("caliper(%.2f,%.2f -> %.2f,%.2f): dist=%.3f mm (dx=%.3f dy=%.3f dz=%.3f)\n",
					vals[0], vals[1], vals[2], vals[3], dist, dx, dy, dz)
			}
		}
	}

	if png_path != "" {
		ok := render_headless_png(&app, png_path, max(width, 64), max(height, 64))
		os.exit(0 if ok else 1)
	}

	ok := platform.run(platform.Config{
		title    = app.title,
		size     = {f32(width), f32(height)},
		min_size = {480, 360},
		init     = init_metal,
		frame    = on_frame,
		user     = &app,
	})
	os.exit(0 if ok else 1)
}
