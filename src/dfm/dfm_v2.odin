package dfm

import "core:math"
import "hwcad:mesh"

// Role: DFM v2 rule engine (CNC, molding, additive, sheet) over Tri_Mesh + BVH.
// Wiring: Consumes Thickness_Stats and V1_Metrics from dfm.odin/dfm_v1.odin plus the
//   zero-allocation lookup tables in dfm_v2_materials.odin. Report messages are cloned into
//   the caller-provided allocator and released with v2_report_destroy.

V2_Print_Tech :: enum u8 {
	FDM,
	SLA,
	SLS,
	MJF,
	PBF,
}

V2_Config :: struct {
	tech:                     V2_Print_Tech,
	resin:                    string,
	nozzle_mm:                f64,
	resin_wall_min_mm:        f64,
	resin_wall_max_mm:        f64,
	clamp_factor_tons_in2:    f64,
	cavities:                 int,
	warp_length_mm:           f64,
	cnc_max_part_mm:          [3]f64,
	cnc_min_wall_mm:          f64,
	cnc_error_wall_mm:        f64,
	sheet_max_bend_mm:        f64,
	sheet_max_laser_mm:       f64,
	sheet_plate_mm:           f64,
	sheet_flat_max_mm:        [2]f64,
	max_access_rays:          int,
}

DEFAULT_V2_CONFIG :: V2_Config{
	tech                  = .FDM,
	nozzle_mm             = 0.4,
	resin_wall_min_mm     = 1.143,
	resin_wall_max_mm     = 3.556,
	clamp_factor_tons_in2 = 3.25,
	cavities              = 1,
	warp_length_mm        = 150.0,
	cnc_max_part_mm       = {1000, 500, 500},
	cnc_min_wall_mm       = 0.8,
	cnc_error_wall_mm     = 0.5,
	sheet_max_bend_mm     = 6.0,
	sheet_max_laser_mm    = 10.0,
	sheet_plate_mm        = 25.4,
	sheet_flat_max_mm     = {3048.0, 1524.0},
	max_access_rays       = 512,
}

Pull_Axis_Result :: struct {
	best_axis:                 [3]f64,
	best_axis_index:           int,
	undercut_area_mm2:         [6]f64,
	best_undercut_area_mm2:    f64,
	best_projected_area_mm2:   f64,
}

V2_Report :: struct {
	process:                      Process,
	ok:                           bool,
	tri_count:                    int,
	volume_mm3:                   f64,
	bbox_mm:                      [3]f64,
	wall_transition_ratio:        f64,
	warp_diag_xy_mm:              f64,
	est_clamp_tons:               f64,
	est_clamp_kn:                 f64,
	cnc_unreachable_area_mm2:     f64,
	cnc_setups_needed:            int,
	pull:                         Pull_Axis_Result,
	findings:                     []Finding,
	allocator:                    type_of(context.allocator),
}

@(private = "file")
@(rodata)
V2_CARDINAL_AXES := [6][3]f64{
	{1, 0, 0},
	{-1, 0, 0},
	{0, 1, 0},
	{0, -1, 0},
	{0, 0, 1},
	{0, 0, -1},
}

@(private = "file")
v2_tech_name :: proc(tech: V2_Print_Tech) -> string {
	switch tech {
	case .FDM:
		return "fdm"
	case .SLA:
		return "sla"
	case .SLS:
		return "sls"
	case .MJF:
		return "mjf"
	case .PBF:
		return "pbf"
	}
	return "fdm"
}

@(private = "file")
v2_sane_f64 :: #force_inline proc(x, fallback: f64) -> f64 {
	if dfm_non_finite(x) {
		return fallback
	}
	return x
}

@(private = "file")
v2_sanitize_config :: proc(cfg: V2_Config) -> V2_Config {
	c := cfg
	d := DEFAULT_V2_CONFIG

	if dfm_non_finite(c.nozzle_mm) || c.nozzle_mm <= 0 {
		c.nozzle_mm = d.nozzle_mm
	}
	if dfm_non_finite(c.resin_wall_min_mm) || c.resin_wall_min_mm < 0 {
		c.resin_wall_min_mm = d.resin_wall_min_mm
	}
	if dfm_non_finite(c.resin_wall_max_mm) || c.resin_wall_max_mm < 0 {
		c.resin_wall_max_mm = d.resin_wall_max_mm
	}
	if c.resin_wall_max_mm < c.resin_wall_min_mm {
		c.resin_wall_max_mm = c.resin_wall_min_mm
	}
	if dfm_non_finite(c.clamp_factor_tons_in2) || c.clamp_factor_tons_in2 <= 0 {
		c.clamp_factor_tons_in2 = d.clamp_factor_tons_in2
	}
	if c.cavities <= 0 {
		c.cavities = d.cavities
	}
	if dfm_non_finite(c.warp_length_mm) || c.warp_length_mm <= 0 {
		c.warp_length_mm = d.warp_length_mm
	}
	for i in 0 ..< 3 {
		if dfm_non_finite(c.cnc_max_part_mm[i]) || c.cnc_max_part_mm[i] <= 0 {
			c.cnc_max_part_mm[i] = d.cnc_max_part_mm[i]
		}
	}
	if dfm_non_finite(c.cnc_min_wall_mm) || c.cnc_min_wall_mm < 0 {
		c.cnc_min_wall_mm = d.cnc_min_wall_mm
	}
	if dfm_non_finite(c.cnc_error_wall_mm) || c.cnc_error_wall_mm < 0 {
		c.cnc_error_wall_mm = d.cnc_error_wall_mm
	}
	if c.cnc_error_wall_mm > c.cnc_min_wall_mm {
		c.cnc_error_wall_mm = c.cnc_min_wall_mm
	}
	if dfm_non_finite(c.sheet_max_bend_mm) || c.sheet_max_bend_mm <= 0 {
		c.sheet_max_bend_mm = d.sheet_max_bend_mm
	}
	if dfm_non_finite(c.sheet_max_laser_mm) || c.sheet_max_laser_mm <= 0 {
		c.sheet_max_laser_mm = d.sheet_max_laser_mm
	}
	if dfm_non_finite(c.sheet_plate_mm) || c.sheet_plate_mm <= 0 {
		c.sheet_plate_mm = d.sheet_plate_mm
	}
	for i in 0 ..< 2 {
		if dfm_non_finite(c.sheet_flat_max_mm[i]) || c.sheet_flat_max_mm[i] <= 0 {
			c.sheet_flat_max_mm[i] = d.sheet_flat_max_mm[i]
		}
	}
	if c.max_access_rays <= 0 {
		c.max_access_rays = d.max_access_rays
	}
	return c
}

@(private = "file")
v2_add_finding :: proc(
	findings: ^[dynamic]Finding,
	allocator: type_of(context.allocator),
	severity: Severity,
	code: string,
	measured: f64,
	limit: f64,
	format: string,
	args: ..any,
) {
	append(findings, Finding{
		severity = severity,
		code     = code,
		measured = measured,
		limit    = limit,
		message  = v1_clone_message(format, ..args, allocator = allocator),
	})
}

v2_report_destroy :: proc(r: ^V2_Report) {
	if r == nil {
		return
	}
	a := r.allocator
	if a.procedure != nil {
		for &f in r.findings {
			if len(f.message) > 0 {
				delete(f.message, a)
			}
		}
		delete(r.findings, a)
	}
	r^ = {}
}

dfm_optimal_pull_axis :: proc(m: ^mesh.Tri_Mesh, b: ^mesh.BVH, max_rays := 512) -> Pull_Axis_Result {
	res := Pull_Axis_Result{
		best_axis       = [3]f64{1, 0, 0},
		best_axis_index = 0,
	}
	if m == nil {
		return res
	}
	tri_n := dfm_tri_attr_count(m)
	if tri_n <= 0 {
		return res
	}

	ext := mesh_extent(m)
	eps, diag := part_ray_eps(ext)
	max_dist := UNBOUNDED_RAY_T
	if !dfm_non_finite(f64(diag)) && diag > 0 {
		max_dist = f32(f64(diag) + f64(eps) * 2.0)
	}
	have_bvh := b != nil && b.nodes_used > 0 && len(b.nodes) > 0

	step, _ := thickness_ray_plan(tri_n, max_rays)
	for t := 0; t < tri_n; t += step {
		area := f64(m.tri_area[t])
		if dfm_non_finite(area) || area <= f64(MIN_TRI_AREA_MM2) || !dfm_tri_finite(m, t) {
			continue
		}
		n := [3]f64{f64(m.nx[t]), f64(m.ny[t]), f64(m.nz[t])}
		cx := f64(m.cx[t])
		cy := f64(m.cy[t])
		cz := f64(m.cz[t])
		if dfm_non_finite(cx) || dfm_non_finite(cy) || dfm_non_finite(cz) {
			continue
		}
		orig := [3]f32{
			f32(cx + f64(eps) * n[0]),
			f32(cy + f64(eps) * n[1]),
			f32(cz + f64(eps) * n[2]),
		}
		if !dfm_vec3_finite(orig) {
			continue
		}
		for a in 0 ..< 6 {
			d := V2_CARDINAL_AXES[a]
			if n[0] * d[0] + n[1] * d[1] + n[2] * d[2] <= 0.05 {
				continue
			}
			if !have_bvh {
				continue
			}
			dir := [3]f32{f32(d[0]), f32(d[1]), f32(d[2])}
			frac, _ := v2_tri_occluded_frac(m, b, t, tri_n, orig, cx, cy, cz, n, eps, dir, max_dist)
			if frac > 0 {
				res.undercut_area_mm2[a] += area * frac
			}
		}
	}

	proj_scale := 0.5 if m.watertight else 1.0
	proj_x, proj_y, proj_z: f64
	for t := 0; t < tri_n; t += 1 {
		area := f64(m.tri_area[t])
		if dfm_non_finite(area) || area <= f64(MIN_TRI_AREA_MM2) || !dfm_tri_finite(m, t) {
			continue
		}
		proj_x += area * math.abs(f64(m.nx[t]))
		proj_y += area * math.abs(f64(m.ny[t]))
		proj_z += area * math.abs(f64(m.nz[t]))
	}
	projected := [6]f64{
		proj_scale * proj_x, proj_scale * proj_x,
		proj_scale * proj_y, proj_scale * proj_y,
		proj_scale * proj_z, proj_scale * proj_z,
	}

	for a in 0 ..< 6 {
		if dfm_non_finite(res.undercut_area_mm2[a]) || res.undercut_area_mm2[a] < 0 {
			res.undercut_area_mm2[a] = 0
		}
		if dfm_non_finite(projected[a]) || projected[a] < 0 {
			projected[a] = 0
		}
	}

	best := 0
	for a in 1 ..< 6 {
		tol := 1e-9 * max(1.0, res.undercut_area_mm2[best])
		diff := res.undercut_area_mm2[a] - res.undercut_area_mm2[best]
		if diff < -tol {
			best = a
		} else if math.abs(diff) <= tol && projected[a] > projected[best] {
			// Equal undercut is common on symmetric parts; the larger projected area is the
			// conservative clamp-force reading and keeps the choice deterministic.
			best = a
		}
	}
	res.best_axis_index = best
	res.best_axis = V2_CARDINAL_AXES[best]
	res.best_undercut_area_mm2 = res.undercut_area_mm2[best]
	res.best_projected_area_mm2 = projected[best]
	return res
}

// Combined 6-axis ray scan: returns both Pull_Axis_Result and CNC access metrics in one pass.
@(private = "file")
v2_tri_occluded_frac :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	t: int,
	tri_n: int,
	orig: [3]f32,
	cx, cy, cz: f64,
	n: [3]f64,
	eps: f32,
	dir: [3]f32,
	max_dist: f32,
) -> (frac: f64, any_open: bool) {
	hits := 0
	probes := 1
	if mesh.bvh_ray_occluded(b, m, orig, dir, max_dist, u32(t)) {
		hits += 1
	}
	if tri_n <= 512 && 3 * t + 2 < len(m.idx) {
		// On coarse CAD meshes (e.g. T-slot/dovetail floors), a single centroid ray can
		// slip out the narrow opening while the corners stay shadowed under the lips.
		for k in 0 ..< 3 {
			vi := int(m.idx[3 * t + k])
			if vi < 0 || vi >= len(m.vx) || vi >= len(m.vy) || vi >= len(m.vz) {
				continue
			}
			px := 0.75 * f64(m.vx[vi]) + 0.25 * cx + f64(eps) * n[0]
			py := 0.75 * f64(m.vy[vi]) + 0.25 * cy + f64(eps) * n[1]
			pz := 0.75 * f64(m.vz[vi]) + 0.25 * cz + f64(eps) * n[2]
			po := [3]f32{f32(px), f32(py), f32(pz)}
			if dfm_vec3_finite(po) {
				probes += 1
				if mesh.bvh_ray_occluded(b, m, po, dir, max_dist, u32(t)) {
					hits += 1
				}
			}
		}
	}
	return f64(hits) / f64(probes), hits < probes
}

@(private = "file")
v2_pull_and_access :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	max_rays: int,
	want_access: bool,
) -> (pull: Pull_Axis_Result, unreachable: f64, sampled: f64, setups: int) {
	pull = Pull_Axis_Result{
		best_axis       = [3]f64{1, 0, 0},
		best_axis_index = 0,
	}
	if m == nil {
		return
	}
	tri_n := dfm_tri_attr_count(m)
	if tri_n <= 0 {
		return
	}

	ext := mesh_extent(m)
	eps, diag := part_ray_eps(ext)
	max_dist := UNBOUNDED_RAY_T
	if !dfm_non_finite(f64(diag)) && diag > 0 {
		max_dist = f32(f64(diag) + f64(eps) * 2.0)
	}
	have_bvh := b != nil && b.nodes_used > 0 && len(b.nodes) > 0
	visible: [6]bool

	step, _ := thickness_ray_plan(tri_n, max_rays)
	for t := 0; t < tri_n; t += step {
		area := f64(m.tri_area[t])
		if dfm_non_finite(area) || area <= f64(MIN_TRI_AREA_MM2) || !dfm_tri_finite(m, t) {
			continue
		}
		n := [3]f64{f64(m.nx[t]), f64(m.ny[t]), f64(m.nz[t])}
		cx := f64(m.cx[t])
		cy := f64(m.cy[t])
		cz := f64(m.cz[t])
		if dfm_non_finite(cx) || dfm_non_finite(cy) || dfm_non_finite(cz) {
			continue
		}
		// Offset along the outward surface normal (not the cardinal ray direction) so grazing
		// rays do not step sideways into neighboring triangles and trigger false self-occlusion.
		orig := [3]f32{
			f32(cx + f64(eps) * n[0]),
			f32(cy + f64(eps) * n[1]),
			f32(cz + f64(eps) * n[2]),
		}
		if !dfm_vec3_finite(orig) {
			continue
		}
		sampled += area
		reachable := false
		for a in 0 ..< 6 {
			d := V2_CARDINAL_AXES[a]
			if n[0] * d[0] + n[1] * d[1] + n[2] * d[2] <= 0.05 {
				continue
			}
			if !have_bvh {
				reachable = true
				visible[a] = true
				continue
			}
			dir := [3]f32{f32(d[0]), f32(d[1]), f32(d[2])}
			frac, any_open := v2_tri_occluded_frac(m, b, t, tri_n, orig, cx, cy, cz, n, eps, dir, max_dist)
			if frac > 0 {
				pull.undercut_area_mm2[a] += area * frac
			}
			if any_open {
				reachable = true
				visible[a] = true
			}
		}
		if !reachable {
			unreachable += area
		}
	}

	proj_scale := 0.5 if m.watertight else 1.0
	proj_x, proj_y, proj_z: f64
	for t := 0; t < tri_n; t += 1 {
		area := f64(m.tri_area[t])
		if dfm_non_finite(area) || area <= f64(MIN_TRI_AREA_MM2) || !dfm_tri_finite(m, t) {
			continue
		}
		proj_x += area * math.abs(f64(m.nx[t]))
		proj_y += area * math.abs(f64(m.ny[t]))
		proj_z += area * math.abs(f64(m.nz[t]))
	}
	projected := [6]f64{
		proj_scale * proj_x, proj_scale * proj_x,
		proj_scale * proj_y, proj_scale * proj_y,
		proj_scale * proj_z, proj_scale * proj_z,
	}
	for a in 0 ..< 6 {
		if dfm_non_finite(pull.undercut_area_mm2[a]) || pull.undercut_area_mm2[a] < 0 {
			pull.undercut_area_mm2[a] = 0
		}
		if dfm_non_finite(projected[a]) || projected[a] < 0 {
			projected[a] = 0
		}
	}
	best := 0
	for a in 1 ..< 6 {
		tol := 1e-9 * max(1.0, pull.undercut_area_mm2[best])
		diff := pull.undercut_area_mm2[a] - pull.undercut_area_mm2[best]
		if diff < -tol {
			best = a
		} else if math.abs(diff) <= tol && projected[a] > projected[best] {
			best = a
		}
	}
	pull.best_axis_index = best
	pull.best_axis = V2_CARDINAL_AXES[best]
	pull.best_undercut_area_mm2 = pull.undercut_area_mm2[best]
	pull.best_projected_area_mm2 = projected[best]

	if want_access {
		for a in 0 ..< 6 {
			if visible[a] {
				setups += 1
			}
		}
		if setups == 0 && sampled > 0 {
			setups = 1
		}
	}
	return
}

check_v2 :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	process: Process,
	thick: Thickness_Stats,
	v1: V1_Metrics,
	cfg := DEFAULT_V2_CONFIG,
	allocator := context.allocator,
) -> V2_Report {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	report := V2_Report{
		process   = process,
		ok        = true,
		allocator = alloc,
	}
	if m == nil {
		return report
	}

	report.tri_count = m.tri_count
	vol := m.volume_mm3
	if dfm_non_finite(vol) {
		vol = 0
	}
	report.volume_mm3 = vol

	c := v2_sanitize_config(cfg)
	ext := mesh_extent(m)
	report.bbox_mm = [3]f64{f64(ext[0]), f64(ext[1]), f64(ext[2])}

	tri_n := dfm_tri_attr_count(m)
	if m.tri_count <= 0 || tri_n <= 0 {
		return report
	}

	dx := report.bbox_mm[0]
	dy := report.bbox_mm[1]
	warp_sq := dx * dx + dy * dy
	if dfm_non_finite(warp_sq) || warp_sq < 0 {
		warp_sq = 0
	}
	report.warp_diag_xy_mm = math.sqrt(warp_sq)
	if dfm_non_finite(report.warp_diag_xy_mm) {
		report.warp_diag_xy_mm = 0
	}

	resin_min := c.resin_wall_min_mm
	resin_max := c.resin_wall_max_mm
	clamp_factor := c.clamp_factor_tons_in2
	if len(c.resin) > 0 {
		spec, ok := dfm_lookup_resin(c.resin)
		if ok {
			if !dfm_non_finite(spec.wall_min_mm) && spec.wall_min_mm >= 0 {
				resin_min = spec.wall_min_mm
			}
			if !dfm_non_finite(spec.wall_max_mm) && spec.wall_max_mm >= 0 {
				resin_max = spec.wall_max_mm
			}
			if !dfm_non_finite(spec.clamp_factor_tons_in2) && spec.clamp_factor_tons_in2 > 0 {
				clamp_factor = spec.clamp_factor_tons_in2
			}
		}
	}

	tech_name := v2_tech_name(c.tech)
	tech_spec, tech_ok := dfm_lookup_print_tech(tech_name)
	build_vol := tech_spec.build_vol_mm if tech_ok else [3]f64{200, 200, 200}
	overhang_deg := tech_spec.overhang_deg if tech_ok else 45.0
	tech_min_wall := tech_spec.min_wall_mm if tech_ok else 0.8
	tech_needs_supports := tech_spec.needs_supports if tech_ok else (c.tech != .SLS && c.tech != .MJF)
	for i in 0 ..< 3 {
		if dfm_non_finite(build_vol[i]) || build_vol[i] <= 0 {
			build_vol[i] = 200
		}
	}
	if dfm_non_finite(overhang_deg) {
		overhang_deg = 45.0
	}

	t_min := max(v2_sane_f64(f64(thick.min_mm), 0), 0)
	t_p25 := max(v2_sane_f64(f64(thick.p25_mm), 0), 0)
	t_med := max(v2_sane_f64(f64(thick.med_mm), 0), 0)
	t_p75 := max(v2_sane_f64(f64(thick.p75_mm), 0), 0)
	t_p95 := max(v2_sane_f64(f64(thick.p95_mm), 0), 0)
	t_max := max(v2_sane_f64(f64(thick.max_mm), 0), 0)
	have_wall_stats := len(thick.samples) > 0 || t_min > 0 || t_p25 > 0 || t_med > 0 || t_p75 > 0 || t_p95 > 0 || t_max > 0
	have_med_thickness := have_wall_stats

	sharp_edges := v1.sharp_concave_edges
	if sharp_edges < 0 {
		sharp_edges = 0
	}
	aspect := v2_sane_f64(v1.bbox_aspect_ratio, 0)
	if aspect < 0 {
		aspect = 0
	}
	planar_ratio := v2_sane_f64(v1.sheet_planar_area_ratio, 0)
	if planar_ratio < 0 {
		planar_ratio = 0
	}
	if planar_ratio > 1 {
		planar_ratio = 1
	}
	bed_area := max(v2_sane_f64(v1.bed_contact_area_mm2, 0), 0)
	overhang_ratio := max(v2_sane_f64(v1.overhang_area_ratio, 0), 0)

	// Nominal sheet thickness populates median thickness only; never let it leave t_min/t_max == 0
	// as a phantom "0.00 mm wall" error on wall-stats rules.
	if !have_med_thickness {
		nominal := v2_sane_f64(v1.sheet_nominal_thickness_mm, 0)
		if nominal > 0 {
			t_med = nominal
			have_med_thickness = true
		}
	}

	transition := 0.0
	if have_wall_stats && t_p95 > 0 {
		transition = t_p95 / max(t_p25, max(1e-6, t_p95 * 1e-6))
		if dfm_non_finite(transition) || transition < 0 {
			transition = 0
		}
	}
	report.wall_transition_ratio = transition

	unreachable: f64
	sampled: f64
	setups: int
	if process == .CNC || process == .Molding {
		pull: Pull_Axis_Result
		pull, unreachable, sampled, setups = v2_pull_and_access(m, b, c.max_access_rays, process == .CNC)
		report.pull = pull
		clamp_tons, clamp_kn, clamp_ok := dfm_clamp_force_tons(report.pull.best_projected_area_mm2, clamp_factor, c.cavities, 0.15)
		if !clamp_ok {
			clamp_tons = 0
			clamp_kn = 0
		}
		report.est_clamp_tons = clamp_tons
		report.est_clamp_kn = clamp_kn
		if process == .CNC {
			if dfm_non_finite(unreachable) || unreachable < 0 {
				unreachable = 0
			}
			if dfm_non_finite(sampled) || sampled < 0 {
				sampled = 0
			}
			report.cnc_unreachable_area_mm2 = unreachable
			report.cnc_setups_needed = setups
		}
	}

	findings := make([dynamic]Finding, 0, 16, alloc)

	switch process {
	case .CNC:
		for i in 0 ..< 3 {
			if report.bbox_mm[i] > c.cnc_max_part_mm[i] {
				v2_add_finding(&findings, alloc, .Error, "cnc.part_size",
					report.bbox_mm[i], c.cnc_max_part_mm[i],
					"part extent %.1f mm along axis %d exceeds the %.1f mm CNC envelope; split the part or choose a larger machine",
					report.bbox_mm[i], i, c.cnc_max_part_mm[i])
			}
		}
		if have_wall_stats {
			if t_min < c.cnc_error_wall_mm {
				v2_add_finding(&findings, alloc, .Error, "cnc.wall_thickness",
					t_min, c.cnc_error_wall_mm,
					"minimum wall %.2f mm is below the %.2f mm CNC error threshold; thicken the wall or change process",
					t_min, c.cnc_error_wall_mm)
			} else if t_min < c.cnc_min_wall_mm {
				v2_add_finding(&findings, alloc, .Warning, "cnc.wall_thickness",
					t_min, c.cnc_min_wall_mm,
					"minimum wall %.2f mm is below the %.2f mm CNC recommended minimum; thicken the wall or expect deflection",
					t_min, c.cnc_min_wall_mm)
			}
		}
		if sharp_edges > 0 {
			v2_add_finding(&findings, alloc, .Warning, "cnc.internal_corner_sharp",
				f64(sharp_edges), 0.0,
				"%d sharp concave interior edge(s); add internal corner fillets or use a smaller-radius cutter",
				sharp_edges)
		}
		min_ext := min(report.bbox_mm[0], min(report.bbox_mm[1], report.bbox_mm[2]))
		if min_ext >= 1e-2 && aspect > 4.0 {
			v2_add_finding(&findings, alloc, .Warning, "cnc.tall_feature",
				aspect, 4.0,
				"part aspect ratio %.2f exceeds 4.0; shorten the tall feature or use a taller-reach tool",
				aspect)
		}
		if sampled > 0 && unreachable > 0.02 * sampled {
			v2_add_finding(&findings, alloc, .Error, "cnc.undercut",
				unreachable, 0.02 * sampled,
				"%.1f mm^2 (%.1f%% of sampled area) is unreachable from all 6 axis directions; add access openings or redesign the feature",
				unreachable, 100.0 * unreachable / sampled)
		}

	case .Molding:
		if have_wall_stats {
			thin_limit := 0.5 * resin_min
			if t_min < thin_limit {
				v2_add_finding(&findings, alloc, .Error, "molding.wall_too_thin",
					t_min, thin_limit,
					"minimum wall %.2f mm is below half the %.2f mm resin minimum (%.2f mm); thicken the wall",
					t_min, resin_min, thin_limit)
			}
			thick_limit := 2.0 * resin_max
			if t_max > thick_limit {
				v2_add_finding(&findings, alloc, .Warning, "molding.wall_too_thick",
					t_max, thick_limit,
					"maximum wall %.2f mm exceeds twice the %.2f mm resin maximum (%.2f mm); core out thick sections to avoid sink marks",
					t_max, resin_max, thick_limit)
			}
		}
		if report.wall_transition_ratio > 2.0 {
			v2_add_finding(&findings, alloc, .Warning, "molding.wall_transition",
				report.wall_transition_ratio, 2.0,
				"wall thickness p95/p25 ratio %.2f exceeds 2.0; smooth thickness transitions to avoid warpage and sink",
				report.wall_transition_ratio)
		}
		if report.est_clamp_tons > 1000.0 {
			v2_add_finding(&findings, alloc, .Warning, "molding.clamp_large_press",
				report.est_clamp_tons, 1000.0,
				"estimated clamp force %.1f tons exceeds 1000 tons; reduce projected area, cavities, or use a larger press",
				report.est_clamp_tons)
		}
		beyond_tons, _, beyond_ok := dfm_clamp_force_tons(report.pull.best_projected_area_mm2, 1.0, c.cavities, 0.0)
		if beyond_ok && beyond_tons > 10000.0 {
			v2_add_finding(&findings, alloc, .Error, "molding.clamp_beyond_press",
				beyond_tons, 10000.0,
				"unfactored 1.0 ton/in^2 clamp requirement %.1f tons exceeds the 10000 ton press ceiling; reduce part size or cavities",
				beyond_tons)
		}
		if report.pull.best_undercut_area_mm2 > 0 {
			v2_add_finding(&findings, alloc, .Warning, "molding.undercut",
				report.pull.best_undercut_area_mm2, 0.0,
				"best pull axis still has %.1f mm^2 of undercut area; add side actions or redesign to eliminate undercuts",
				report.pull.best_undercut_area_mm2)
		}

	case .Printing:
		for i in 0 ..< 3 {
			if report.bbox_mm[i] > build_vol[i] {
				v2_add_finding(&findings, alloc, .Error, "printing.build_volume",
					report.bbox_mm[i], build_vol[i],
					"part extent %.1f mm along axis %d exceeds the %.1f mm %s build volume; scale, split, or orient the part",
					report.bbox_mm[i], i, build_vol[i], tech_name)
			}
		}
		if tech_needs_supports {
			if overhang_ratio > 0 {
				v2_add_finding(&findings, alloc, .Warning, "printing.overhang_angle",
					overhang_ratio, 0.0,
					"overhang area is %.1f%% of the surface (%.1f deg limit for %s); add supports or reorient the part",
					100.0 * overhang_ratio, overhang_deg, tech_name)
			}
		}
		if have_wall_stats {
			wall_limit := max(tech_min_wall, 2.0 * c.nozzle_mm) if c.tech == .FDM else tech_min_wall
			if t_min < wall_limit {
				v2_add_finding(&findings, alloc, .Error, "printing.wall",
					t_min, wall_limit,
					"minimum wall %.2f mm is below the %.2f mm %s minimum; thicken the wall",
					t_min, wall_limit, tech_name)
			}
		}
		if c.tech == .FDM && report.warp_diag_xy_mm > c.warp_length_mm {
			v2_add_finding(&findings, alloc, .Warning, "printing.warp_length",
				report.warp_diag_xy_mm, c.warp_length_mm,
				"XY diagonal %.1f mm exceeds the %.1f mm FDM warp threshold; add ribs, split the part, or use a higher-temperature material",
				report.warp_diag_xy_mm, c.warp_length_mm)
		}
		if bed_area < 25.0 {
			v2_add_finding(&findings, alloc, .Warning, "printing.bed_contact_area",
				bed_area, 25.0,
				"first-layer bed contact area %.2f mm^2 is below 25.0 mm^2; add a brim/raft or orient a larger flat face onto the bed",
				bed_area)
		}
		if have_wall_stats && t_p95 > 20.0 {
			v2_add_finding(&findings, alloc, .Warning, "printing.section_thickness",
				t_p95, 20.0,
				"p95 section thickness %.2f mm exceeds 20.0 mm; print cored or reduce solid volume",
				t_p95)
		}

	case .Sheet:
		if have_med_thickness && t_med > c.sheet_plate_mm {
			v2_add_finding(&findings, alloc, .Error, "sheet.not_sheet",
				t_med, c.sheet_plate_mm,
				"median thickness %.2f mm exceeds the %.2f mm sheet plate limit; use a plate or machining process",
				t_med, c.sheet_plate_mm)
		}
		if planar_ratio < 0.5 {
			v2_add_finding(&findings, alloc, .Warning, "sheet.not_sheet",
				planar_ratio, 0.5,
				"only %.1f%% of surface area is axis-aligned planar (below 50%%); part does not look like formed sheet",
				100.0 * planar_ratio)
		}
		if have_med_thickness {
			if t_med > c.sheet_max_laser_mm {
				v2_add_finding(&findings, alloc, .Error, "sheet.thickness_max",
					t_med, c.sheet_max_laser_mm,
					"sheet thickness %.2f mm exceeds the %.2f mm laser-cutting maximum; reduce thickness or pick another process",
					t_med, c.sheet_max_laser_mm)
			} else if t_med > c.sheet_max_bend_mm {
				v2_add_finding(&findings, alloc, .Warning, "sheet.thickness_max",
					t_med, c.sheet_max_bend_mm,
					"sheet thickness %.2f mm exceeds the %.2f mm bendable maximum; reduce thickness, add relief cuts, or machine instead",
					t_med, c.sheet_max_bend_mm)
			}
		}
		flat0 := max(c.sheet_flat_max_mm[0], c.sheet_flat_max_mm[1])
		flat1 := min(c.sheet_flat_max_mm[0], c.sheet_flat_max_mm[1])
		dims := [3]f64{report.bbox_mm[0], report.bbox_mm[1], report.bbox_mm[2]}
		for i in 0 ..< 3 {
			for j in i + 1 ..< 3 {
				if dims[j] > dims[i] {
					dims[i], dims[j] = dims[j], dims[i]
				}
			}
		}
		if dims[0] > flat0 {
			v2_add_finding(&findings, alloc, .Error, "sheet.flat_size",
				dims[0], flat0,
				"sheet flat length %.1f mm exceeds the %.1f mm maximum; split the part or choose a larger sheet",
				dims[0], flat0)
		} else if dims[1] > flat1 {
			v2_add_finding(&findings, alloc, .Error, "sheet.flat_size",
				dims[1], flat1,
				"sheet flat width %.1f mm exceeds the %.1f mm maximum; split the part or choose a larger sheet",
				dims[1], flat1)
		}
		if len(thick.samples) >= 8 {
			iqr := t_p75 - t_p25
			if dfm_non_finite(iqr) || iqr < 0 {
				iqr = 0
			}
			spread := iqr / max(t_med, 1e-6)
			if dfm_non_finite(spread) || spread < 0 {
				spread = 0
			}
			if spread > 0.20 {
				v2_add_finding(&findings, alloc, .Warning, "sheet.thickness_unknown",
					spread, 0.20,
					"sheet thickness IQR/median ratio %.2f exceeds 0.20; thickness may be non-uniform or measurement unreliable",
					spread)
			}
		}
	}

	report.findings = findings[:]
	report.ok = true
	for f in report.findings {
		if f.severity == .Error {
			report.ok = false
			break
		}
	}
	return report
}
