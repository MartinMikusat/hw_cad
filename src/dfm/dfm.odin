package dfm

import "core:fmt"
import "core:math"
import "core:slice"
import "hwcad:mesh"

// Role: Deterministic geometry-based DFM checks (printing, molding, cnc, sheet) over Tri_Mesh + BVH.
// Wiring: Consumes mesh.Tri_Mesh + mesh.BVH; shares precomputed Thickness_Stats across processes with fast Z-occlusion.

Process :: enum u8 {
	Printing,
	Molding,
	CNC,
	Sheet,
}

Severity :: enum u8 {
	Info,
	Warning,
	Error,
}

Config :: struct {
	build_volume_mm:    [3]f32, // FDM build envelope (default 256 x 256 x 256)
	overhang_max_deg:   f32,    // Max overhang angle from vertical before warning (default 45 deg)
	min_wall_mm:        f32,    // Min wall thickness threshold (default 0.8 mm)
	max_wall_mm:        f32,    // Max thick section threshold for molding (default 6.0 mm)
	min_draft_deg:      f32,    // Min molding draft angle along pull axis (default 1.0 deg)
	max_aspect_ratio:   f32,    // Max tall-feature aspect ratio for CNC (default 4.0)
	sheet_spread_limit: f32,    // Max IQR/median ratio for sheet uniform-thickness (default 0.20)
	max_thickness_rays: int,    // Cap on sampled triangles for inward wall-thickness rays (0 = all)
}

DEFAULT_CONFIG :: Config{
	build_volume_mm    = {256, 256, 256},
	overhang_max_deg   = 45.0,
	min_wall_mm        = 0.8,
	max_wall_mm        = 6.0,
	min_draft_deg      = 1.0,
	max_aspect_ratio   = 4.0,
	sheet_spread_limit = 0.20,
	max_thickness_rays = 4096,
}

Finding :: struct {
	severity: Severity,
	code:     string,
	measured: f64,
	limit:    f64,
	message:  string,
}

Thickness_Stats :: struct {
	min_mm:  f32,
	p25_mm:  f32,
	med_mm:  f32,
	p75_mm:  f32,
	p95_mm:  f32,
	max_mm:  f32,
	samples: []f32,
}

Report :: struct {
	process:           Process,
	ok:                bool,
	watertight:        bool,
	tri_count:         int,
	volume_mm3:        f64,
	overhang_area_mm2: f64,
	overhang_tris:     int,
	low_draft_tris:    int,
	zero_draft_tris:   int,
	undercut_tris:     int,
	thin_wall_hits:    int,
	thickness_samples: int,
	thickness_min_mm:  f32,
	thickness_med_mm:  f32,
	thickness_p95_mm:  f32,
	thickness_max_mm:  f32,
	findings:          []Finding,
	allocator:         type_of(context.allocator),
}

report_destroy :: proc(r: ^Report) {
	if r.allocator.procedure == nil {
		return
	}
	delete(r.findings, r.allocator)
	r^ = {}
}

percentile_sorted :: proc(s: []f32, p: f32) -> f32 {
	if len(s) == 0 { return 0 }
	idx := int(math.round(p * f32(len(s) - 1)))
	idx = clamp(idx, 0, len(s) - 1)
	return s[idx]
}

part_ray_eps :: #force_inline proc(ext: [3]f32) -> (eps: f32, diag: f32) {
	diag = math.sqrt(ext[0] * ext[0] + ext[1] * ext[1] + ext[2] * ext[2])
	eps = clamp(diag * f32(1e-5), f32(1e-4), f32(1e-2))
	return eps, diag
}

sample_wall_thickness_stats :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	max_rays: int,
	allocator := context.temp_allocator,
) -> Thickness_Stats {
	if m.tri_count == 0 {
		return {}
	}
	step := 1
	if max_rays > 0 && m.tri_count > max_rays {
		step = (m.tri_count + max_rays - 1) / max_rays
	}
	out := make([dynamic]f32, 0, min(m.tri_count, max_rays if max_rays > 0 else m.tri_count), allocator)
	ext := [3]f32{
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}
	eps, diag := part_ray_eps(ext)
	max_dist := diag + 1.0

	for t := 0; t < m.tri_count; t += step {
		if m.tri_area[t] < 1e-6 { continue }
		dir := [3]f32{-m.nx[t], -m.ny[t], -m.nz[t]}
		orig := [3]f32{
			m.cx[t] + dir[0] * eps,
			m.cy[t] + dir[1] * eps,
			m.cz[t] + dir[2] * eps,
		}
		hit := mesh.bvh_ray_nearest(b, m, orig, dir, max_dist, u32(t))
		if hit.hit {
			// Require hit normal to point back along the inward ray (opposing exit face),
			// rejecting perpendicular/grazing side-wall hits.
			dot_n := m.nx[hit.tri] * (-dir[0]) + m.ny[hit.tri] * (-dir[1]) + m.nz[hit.tri] * (-dir[2])
			if dot_n < -0.1 {
				append(&out, hit.t + eps)
			}
		}
	}
	if len(out) == 0 {
		return {}
	}
	slice.sort(out[:])
	s := out[:]
	return Thickness_Stats{
		min_mm  = s[0],
		p25_mm  = percentile_sorted(s, 0.25),
		med_mm  = percentile_sorted(s, 0.5),
		p75_mm  = percentile_sorted(s, 0.75),
		p95_mm  = percentile_sorted(s, 0.95),
		max_mm  = s[len(s) - 1],
		samples = s,
	}
}

sample_wall_thickness :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	max_rays: int,
	allocator := context.temp_allocator,
) -> (min_mm, med_mm, p95_mm, max_mm: f32, samples: []f32) {
	ts := sample_wall_thickness_stats(m, b, max_rays, allocator)
	return ts.min_mm, ts.med_mm, ts.p95_mm, ts.max_mm, ts.samples
}

count_z_undercuts :: proc(m: ^mesh.Tri_Mesh, b: ^mesh.BVH, max_rays: int, ext: [3]f32) -> int {
	eps, _ := part_ray_eps(ext)
	max_dist := ext[2] + 2.0
	step := 1
	if max_rays > 0 && m.tri_count > max_rays {
		step = (m.tri_count + max_rays - 1) / max_rays
	}
	undercut := 0
	for t := 0; t < m.tri_count; t += step {
		if m.tri_area[t] < 1e-6 { continue }
		n := [3]f32{m.nx[t], m.ny[t], m.nz[t]}
		orig := [3]f32{m.cx[t] + n[0] * eps, m.cy[t] + n[1] * eps, m.cz[t] + n[2] * eps}
		// Short-circuit -Z ray whenever +Z is unoccluded (cuts occlusion ray count nearly in half).
		occ_pos := n[2] < -0.05 || mesh.bvh_ray_occluded_z(b, m, orig, 1.0, max_dist, u32(t))
		if !occ_pos {
			continue
		}
		occ_neg := n[2] > 0.05 || mesh.bvh_ray_occluded_z(b, m, orig, -1.0, max_dist, u32(t))
		if occ_neg {
			undercut += 1
		}
	}
	return undercut
}

check :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	process: Process,
	cfg := DEFAULT_CONFIG,
	allocator := context.allocator,
) -> Report {
	ts := sample_wall_thickness_stats(m, b, cfg.max_thickness_rays, context.temp_allocator)
	return check_with_thickness(m, b, process, ts, cfg, allocator)
}

check_with_thickness :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	process: Process,
	ts: Thickness_Stats,
	cfg := DEFAULT_CONFIG,
	allocator := context.allocator,
	undercut_override := -1,
) -> Report {
	r := Report{
		process           = process,
		watertight        = m.watertight,
		tri_count         = m.tri_count,
		volume_mm3        = m.volume_mm3,
		thickness_samples = len(ts.samples),
		thickness_min_mm  = ts.min_mm,
		thickness_med_mm  = ts.med_mm,
		thickness_p95_mm  = ts.p95_mm,
		thickness_max_mm  = ts.max_mm,
		allocator         = allocator,
	}
	findings := make([dynamic]Finding, allocator)

	if !m.watertight {
		append(&findings, Finding{
			severity = .Warning,
			code     = "mesh.non_watertight",
			message  = "mesh has open or non-manifold edges; volume and thickness checks may be inaccurate",
		})
	}

	for s in ts.samples {
		if s < cfg.min_wall_mm {
			r.thin_wall_hits += 1
		}
	}

	ext := [3]f32{
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}

	switch process {
	case .Printing:
		if ext[0] > cfg.build_volume_mm[0] || ext[1] > cfg.build_volume_mm[1] || ext[2] > cfg.build_volume_mm[2] {
			append(&findings, Finding{
				severity = .Error,
				code     = "printing.build_volume",
				measured = f64(max(ext[0], max(ext[1], ext[2]))),
				limit    = f64(max(cfg.build_volume_mm[0], max(cfg.build_volume_mm[1], cfg.build_volume_mm[2]))),
				message  = fmt.tprintf("part extent %.1fx%.1fx%.1f mm exceeds build volume %.0fx%.0fx%.0f mm",
					ext[0], ext[1], ext[2], cfg.build_volume_mm[0], cfg.build_volume_mm[1], cfg.build_volume_mm[2]),
			})
		}
		thresh := -math.sin(cfg.overhang_max_deg * math.PI / 180.0)
		z_floor := m.bounds_min[2] + 0.05
		for t := 0; t < m.tri_count; t += 1 {
			if m.cz[t] > z_floor && m.nz[t] < thresh {
				r.overhang_tris += 1
				r.overhang_area_mm2 += f64(m.tri_area[t])
			}
		}
		if r.overhang_tris > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "printing.overhang_angle",
				measured = r.overhang_area_mm2,
				limit    = f64(cfg.overhang_max_deg),
				message  = fmt.tprintf("%d triangles (%.1f mm^2) exceed %.0f deg overhang limit",
					r.overhang_tris, r.overhang_area_mm2, cfg.overhang_max_deg),
			})
		}
		if r.thin_wall_hits > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "printing.wall_thickness",
				measured = f64(ts.min_mm),
				limit    = f64(cfg.min_wall_mm),
				message  = fmt.tprintf("%d/%d wall samples below %.2f mm (min %.2f mm)",
					r.thin_wall_hits, len(ts.samples), cfg.min_wall_mm, ts.min_mm),
			})
		}

	case .Molding:
		sin_draft := math.sin(cfg.min_draft_deg * math.PI / 180.0)
		for t := 0; t < m.tri_count; t += 1 {
			abs_nz := math.abs(m.nz[t])
			if abs_nz < 0.005 {
				r.zero_draft_tris += 1
			} else if abs_nz < sin_draft {
				r.low_draft_tris += 1
			}
		}
		r.undercut_tris = undercut_override if undercut_override >= 0 else count_z_undercuts(m, b, cfg.max_thickness_rays, ext)
		if r.zero_draft_tris > 0 || r.low_draft_tris > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "molding.draft_min",
				measured = f64(r.zero_draft_tris + r.low_draft_tris),
				limit    = f64(cfg.min_draft_deg),
				message  = fmt.tprintf("%d zero-draft and %d low-draft triangles (< %.1f deg)",
					r.zero_draft_tris, r.low_draft_tris, cfg.min_draft_deg),
			})
		}
		if r.undercut_tris > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "molding.undercut",
				measured = f64(r.undercut_tris),
				message  = fmt.tprintf("%d sampled triangles occluded from both +Z and -Z pull directions", r.undercut_tris),
			})
		}
		if ts.p95_mm > cfg.max_wall_mm {
			append(&findings, Finding{
				severity = .Warning,
				code     = "molding.thick_section",
				measured = f64(ts.p95_mm),
				limit    = f64(cfg.max_wall_mm),
				message  = fmt.tprintf("p95 section thickness %.2f mm exceeds %.2f mm molding limit", ts.p95_mm, cfg.max_wall_mm),
			})
		}

	case .CNC:
		r.undercut_tris = undercut_override if undercut_override >= 0 else count_z_undercuts(m, b, cfg.max_thickness_rays, ext)
		if r.undercut_tris > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "cnc.undercut",
				measured = f64(r.undercut_tris),
				message  = fmt.tprintf("%d sampled triangles require side/5-axis access (occluded along +/-Z)", r.undercut_tris),
			})
		}
		min_xy := max(min(ext[0], ext[1]), 1e-3)
		aspect := ext[2] / min_xy
		if aspect > cfg.max_aspect_ratio {
			append(&findings, Finding{
				severity = .Warning,
				code     = "cnc.tall_feature",
				measured = f64(aspect),
				limit    = f64(cfg.max_aspect_ratio),
				message  = fmt.tprintf("part height/width ratio %.2f exceeds %.2f", aspect, cfg.max_aspect_ratio),
			})
		}
		if r.thin_wall_hits > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "cnc.wall_thickness",
				measured = f64(ts.min_mm),
				limit    = f64(cfg.min_wall_mm),
				message  = fmt.tprintf("%d/%d wall samples below %.2f mm", r.thin_wall_hits, len(ts.samples), cfg.min_wall_mm),
			})
		}

	case .Sheet:
		if len(ts.samples) >= 4 && ts.med_mm > 1e-4 {
			spread := (ts.p75_mm - ts.p25_mm) / ts.med_mm
			if spread > cfg.sheet_spread_limit {
				append(&findings, Finding{
					severity = .Error,
					code     = "sheet.uniform_thickness",
					measured = f64(spread),
					limit    = f64(cfg.sheet_spread_limit),
					message  = fmt.tprintf("thickness IQR/median ratio %.2f exceeds %.2f (median %.2f mm)",
						spread, cfg.sheet_spread_limit, ts.med_mm),
				})
			}
		} else {
			append(&findings, Finding{
				severity = .Info,
				code     = "sheet.insufficient_samples",
				message  = "fewer than 4 thickness samples available for sheet uniformity check",
			})
		}
	}

	ok := true
	for f in findings {
		if f.severity == .Error {
			ok = false
			break
		}
	}
	r.ok = ok
	r.findings = findings[:]
	return r
}
