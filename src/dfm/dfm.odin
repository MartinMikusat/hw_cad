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

// Area below which a triangle is treated as degenerate: it contributes no area, no
// overhang/draft evidence and no valid inward ray.
MIN_TRI_AREA_MM2 :: f32(1e-6)
// |nz| below which a face is exactly vertical (zero draft) rather than low draft.
ZERO_DRAFT_NZ_EPS :: f32(0.005)
// Faces whose centroid sits this close above the bed plane are bed contact, not overhangs.
BED_PLANE_CLEARANCE_MM :: f32(0.05)
// Upper bound for a ray length when the input bounds are unusable (matches BVH default).
UNBOUNDED_RAY_T :: f32(1e30)

// Non-finite guard (NaN or +-Inf); core:math has no is_finite.
dfm_non_finite :: #force_inline proc(x: f64) -> bool {
	return math.is_nan(x) || math.is_inf(x, 0)
}

// Clamps a percentile argument into [0, 1] and rejects NaN so the index cast stays defined. A
// non-finite percentile has no meaningful ordering, so it reads as the median rather than as the
// extreme of a set the caller never asked to see.
percentile_sorted :: proc(s: []f32, p: f32) -> f32 {
	n := len(s)
	if n == 0 { return 0 }
	if dfm_non_finite(f64(p)) { return s[n / 2] }
	idx := int(math.round(clamp(p, f32(0), f32(1)) * f32(n - 1)))
	return s[clamp(idx, 0, n - 1)]
}

// Per-triangle attribute slices must cover every triangle a scan reads; a mesh whose derived
// arrays were not rebuilt (or was truncated) would otherwise be indexed out of bounds.
dfm_tri_attr_count :: #force_inline proc(m: ^mesh.Tri_Mesh) -> int {
	if m == nil || m.tri_count <= 0 {
		return 0
	}
	n := min(len(m.nx), len(m.ny))
	n = min(n, min(len(m.nz), len(m.tri_area)))
	n = min(n, min(len(m.cx), min(len(m.cy), len(m.cz))))
	// A truncated index buffer cannot describe triangles past its own end either.
	n = min(n, len(m.idx) / 3)
	return min(n, m.tri_count)
}

// Finite-attribute guard for triangles feeding the normal/centroid comparisons.
dfm_tri_finite :: #force_inline proc(m: ^mesh.Tri_Mesh, t: int) -> bool {
	return !dfm_non_finite(f64(m.nx[t])) &&
		!dfm_non_finite(f64(m.ny[t])) &&
		!dfm_non_finite(f64(m.nz[t])) &&
		!dfm_non_finite(f64(m.cx[t])) &&
		!dfm_non_finite(f64(m.cy[t])) &&
		!dfm_non_finite(f64(m.cz[t]))
}

// Finite guard for one triangle's normal/centroid triple, taking already-hoisted values.
dfm_vec3_finite :: #force_inline proc(v: [3]f32) -> bool {
	return !dfm_non_finite(f64(v[0])) && !dfm_non_finite(f64(v[1])) && !dfm_non_finite(f64(v[2]))
}

// True for a triangle that is worth scanning: usable area and finite attributes.
dfm_tri_usable :: #force_inline proc(m: ^mesh.Tri_Mesh, t: int) -> bool {
	area := m.tri_area[t]
	if dfm_non_finite(f64(area)) || area < MIN_TRI_AREA_MM2 {
		return false
	}
	return dfm_tri_finite(m, t)
}

// Finite, non-negative extent for one axis; a poisoned or inverted bounds pair reads as 0.
dfm_extent_axis :: #force_inline proc(lo, hi: f32) -> f32 {
	d := hi - lo
	if dfm_non_finite(f64(d)) || d <= 0 {
		return 0
	}
	return d
}

mesh_extent :: #force_inline proc(m: ^mesh.Tri_Mesh) -> [3]f32 {
	if m == nil {
		return {}
	}
	ext := [3]f32{
		dfm_extent_axis(m.bounds_min[0], m.bounds_max[0]),
		dfm_extent_axis(m.bounds_min[1], m.bounds_max[1]),
		dfm_extent_axis(m.bounds_min[2], m.bounds_max[2]),
	}
	return ext
}

// Millimetre reading that can never leak a NaN/Inf/negative value into a report or finding.
dfm_sane_mm :: #force_inline proc(x: f32) -> f32 {
	if dfm_non_finite(f64(x)) || x < 0 {
		return 0
	}
	return x
}

// Threshold that must be strictly positive; NaN/Inf/<=0 falls back to the documented default.
dfm_cfg_positive :: #force_inline proc(v, fallback: f32) -> f32 {
	if dfm_non_finite(f64(v)) || v <= 0 {
		return fallback
	}
	return v
}

// Angle in degrees, clamped to the [0, 90] window where sin/cos stay monotonic and finite.
dfm_cfg_angle_deg :: #force_inline proc(v, fallback: f32) -> f32 {
	if dfm_non_finite(f64(v)) {
		return fallback
	}
	return clamp(v, 0, 90)
}

// Normalizes a caller-supplied config once, so no scan has to re-test NaN/Inf/negative limits.
sanitize_config :: proc(cfg: Config) -> Config {
	c := cfg
	c.build_volume_mm[0] = dfm_cfg_positive(c.build_volume_mm[0], DEFAULT_CONFIG.build_volume_mm[0])
	c.build_volume_mm[1] = dfm_cfg_positive(c.build_volume_mm[1], DEFAULT_CONFIG.build_volume_mm[1])
	c.build_volume_mm[2] = dfm_cfg_positive(c.build_volume_mm[2], DEFAULT_CONFIG.build_volume_mm[2])
	c.overhang_max_deg = dfm_cfg_angle_deg(c.overhang_max_deg, DEFAULT_CONFIG.overhang_max_deg)
	c.min_wall_mm = dfm_cfg_positive(c.min_wall_mm, DEFAULT_CONFIG.min_wall_mm)
	c.max_wall_mm = dfm_cfg_positive(c.max_wall_mm, DEFAULT_CONFIG.max_wall_mm)
	c.min_draft_deg = dfm_cfg_angle_deg(c.min_draft_deg, DEFAULT_CONFIG.min_draft_deg)
	c.max_aspect_ratio = dfm_cfg_positive(c.max_aspect_ratio, DEFAULT_CONFIG.max_aspect_ratio)
	c.sheet_spread_limit = dfm_cfg_positive(c.sheet_spread_limit, DEFAULT_CONFIG.sheet_spread_limit)
	return c
}

part_ray_eps :: #force_inline proc(ext: [3]f32) -> (eps: f32, diag: f32) {
	d2 := ext[0] * ext[0] + ext[1] * ext[1] + ext[2] * ext[2]
	if !dfm_non_finite(f64(d2)) && d2 > 0 {
		diag = math.sqrt(d2)
	}
	eps = clamp(diag * f32(1e-5), f32(1e-4), f32(1e-2))
	return eps, diag
}

// Shared ray-sampling plan for the thickness/undercut passes: sample index `idx` maps to triangle
// `t = idx * step`, so a caller can split `[0, n_samples)` across threads without changing which
// triangles get sampled. `max_rays <= 0` (or a mesh smaller than the cap) samples every triangle.
thickness_ray_plan :: proc(tri_n, max_rays: int) -> (step: int, reserve_n: int) {
	step = 1
	reserve_n = max(tri_n, 0)
	if max_rays > 0 && tri_n > max_rays {
		step = (tri_n + max_rays - 1) / max_rays
		// Return the exact count of `t = idx * step < tri_n` samples (never over-estimates).
		reserve_n = (tri_n + step - 1) / step
	}
	return
}

// Sorts `samples` in place and derives the percentile summary from that single ordering; an empty
// slice yields a zero value (nil samples), matching an all-rejected sampling pass.
build_thickness_stats :: proc(samples: []f32) -> Thickness_Stats {
	if len(samples) == 0 {
		return {}
	}
	slice.sort(samples)
	return Thickness_Stats{
		min_mm  = samples[0],
		p25_mm  = percentile_sorted(samples, 0.25),
		med_mm  = percentile_sorted(samples, 0.5),
		p75_mm  = percentile_sorted(samples, 0.75),
		p95_mm  = percentile_sorted(samples, 0.95),
		max_mm  = samples[len(samples) - 1],
		samples = samples,
	}
}

// Inward wall-thickness pass over sample indices [start_idx, end_idx) with `t = idx * step`.
// Appends `hit.t + eps` for every opposing exit face; writes only to `out`, so disjoint index
// ranges can run concurrently and concatenate into the same multiset a serial pass would build.
sample_wall_thickness_range :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	start_idx: int,
	end_idx: int,
	step: int,
	eps: f32,
	max_dist: f32,
	tri_n: int,
	out: ^[dynamic]f32,
) {
	if m == nil || b == nil || out == nil || step <= 0 || tri_n <= 0 {
		return
	}
	// Hoist the seven per-triangle slice headers: reloading them once per triangle dominated
	// this pass.
	nx, ny, nz := m.nx, m.ny, m.nz
	cx, cy, cz := m.cx, m.cy, m.cz
	area := m.tri_area
	lo := clamp(start_idx, 0, tri_n)
	hi := clamp(end_idx, 0, tri_n)
	for idx := lo; idx < hi; idx += 1 {
		t := idx * step
		if t >= tri_n { break }
		// Inlined `dfm_tri_usable` against the hoisted headers.
		if dfm_non_finite(f64(area[t])) || area[t] < MIN_TRI_AREA_MM2 { continue }
		n := [3]f32{nx[t], ny[t], nz[t]}
		c := [3]f32{cx[t], cy[t], cz[t]}
		if !dfm_vec3_finite(n) || !dfm_vec3_finite(c) { continue }
		dir := [3]f32{-n[0], -n[1], -n[2]}
		orig := [3]f32{
			c[0] + dir[0] * eps,
			c[1] + dir[1] * eps,
			c[2] + dir[2] * eps,
		}
		hit := mesh.bvh_ray_nearest(b, m, orig, dir, max_dist, u32(t))
		if !hit.hit { continue }
		// A non-finite/negative/zero distance would poison the percentile math.
		if dfm_non_finite(f64(hit.t)) || !(hit.t > 0) { continue }
		ht := int(hit.tri)
		if ht < 0 || ht >= tri_n { continue }
		// Require hit normal to point back along the inward ray (opposing exit face),
		// rejecting perpendicular/grazing side-wall hits.
		dot_n := nx[ht] * (-dir[0]) + ny[ht] * (-dir[1]) + nz[ht] * (-dir[2])
		if dot_n < -0.1 {
			append(out, hit.t + eps)
		}
	}
}

sample_wall_thickness_stats :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	max_rays: int,
	allocator := context.temp_allocator,
) -> Thickness_Stats {
	tri_n := dfm_tri_attr_count(m)
	if tri_n == 0 || b == nil {
		return {}
	}
	step, reserve_n := thickness_ray_plan(tri_n, max_rays)
	out := make([dynamic]f32, 0, max(reserve_n, 1), allocator)
	ext := mesh_extent(m)
	eps, diag := part_ray_eps(ext)
	// A zero/NaN-derived diagonal would collapse the ray length to 1 mm and silently hide every
	// wall: fall back to the unbounded length in that case.
	max_dist := diag > 0 ? diag + 1.0 : UNBOUNDED_RAY_T

	n_samples := (tri_n + step - 1) / step
	sample_wall_thickness_range(m, b, 0, n_samples, step, eps, max_dist, tri_n, &out)
	if len(out) == 0 {
		delete(out)
		return {}
	}
	return build_thickness_stats(out[:])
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

// ±Z occlusion pass over sample indices [start_idx, end_idx) with `t = idx * step`. The counter is
// purely local, so disjoint ranges can be summed in any order with bit-exact parity.
count_z_undercuts_range :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	start_idx: int,
	end_idx: int,
	step: int,
	eps: f32,
	max_dist: f32,
	tri_n: int,
) -> int {
	if m == nil || b == nil || step <= 0 || tri_n <= 0 {
		return 0
	}
	undercut := 0
	lo := clamp(start_idx, 0, tri_n)
	hi := clamp(end_idx, 0, tri_n)
	for idx := lo; idx < hi; idx += 1 {
		t := idx * step
		if t >= tri_n { break }
		if !dfm_tri_usable(m, t) { continue }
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

count_z_undercuts :: proc(m: ^mesh.Tri_Mesh, b: ^mesh.BVH, max_rays: int, ext: [3]f32) -> int {
	tri_n := dfm_tri_attr_count(m)
	if tri_n == 0 || b == nil {
		return 0
	}
	eps, _ := part_ray_eps(ext)
	// Bounds may arrive unsanitized (callers build `ext` themselves); a NaN/zero height would
	// collapse max_dist and silently hide every undercut.
	max_dist := UNBOUNDED_RAY_T
	if !dfm_non_finite(f64(ext[2])) && ext[2] > 0 {
		max_dist = ext[2] + 2.0
	}
	step, _ := thickness_ray_plan(tri_n, max_rays)
	n_samples := (tri_n + step - 1) / step
	return count_z_undercuts_range(m, b, 0, n_samples, step, eps, max_dist, tri_n)
}

check :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	process: Process,
	cfg := DEFAULT_CONFIG,
	allocator := context.allocator,
) -> Report {
	// Sanitize once: the thickness sampler reads cfg.max_thickness_rays and the scans read the
	// angle/distance limits, so a NaN/Inf/negative field must never reach them.
	c := sanitize_config(cfg)
	ts := sample_wall_thickness_stats(m, b, c.max_thickness_rays, context.temp_allocator)
	return check_with_thickness(m, b, process, ts, c, allocator)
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
	// A nil mesh has no geometry to inspect: report the refusal instead of dereferencing it.
	if m == nil {
		findings := make([dynamic]Finding, 0, 1, allocator)
		append(&findings, Finding{
			severity = .Error,
			code     = "mesh.nil_input",
			message  = "mesh pointer is nil; nothing to check",
		})
		return Report{process = process, findings = findings[:], allocator = allocator}
	}

	c := sanitize_config(cfg)
	tri_n := dfm_tri_attr_count(m)
	min_mm := dfm_sane_mm(ts.min_mm)
	med_mm := dfm_sane_mm(ts.med_mm)
	p95_mm := dfm_sane_mm(ts.p95_mm)
	max_mm := dfm_sane_mm(ts.max_mm)
	volume := m.volume_mm3
	// A non-finite or negative volume is not a measurement: clamp it instead of leaking it.
	if dfm_non_finite(volume) || volume < 0 {
		volume = 0
	}

	r := Report{
		process           = process,
		watertight        = m.watertight,
		tri_count         = m.tri_count,
		volume_mm3        = volume,
		thickness_samples = len(ts.samples),
		thickness_min_mm  = min_mm,
		thickness_med_mm  = med_mm,
		thickness_p95_mm  = p95_mm,
		thickness_max_mm  = max_mm,
		allocator         = allocator,
	}
	// 8 covers the worst case of one build-volume error plus two findings per process path.
	findings := make([dynamic]Finding, 0, 8, allocator)

	if !m.watertight {
		append(&findings, Finding{
			severity = .Warning,
			code     = "mesh.non_watertight",
			message  = "mesh has open or non-manifold edges; volume and thickness checks may be inaccurate",
		})
	}

	if tri_n == 0 {
		append(&findings, Finding{
			severity = .Error,
			code     = "mesh.no_triangles",
			message  = "mesh exposes no usable triangles; rebuild derived arrays with mesh_compute_derived",
		})
	}

	// Without a usable BVH every thickness/undercut ray returns no hit, so the report would read
	// as "clean". Refuse instead of reporting a pass the geometry was never sampled for.
	if b == nil || b.nodes_used == 0 {
		append(&findings, Finding{
			severity = .Error,
			code     = "mesh.no_bvh",
			message  = "BVH is missing or empty; call mesh.bvh_build before DFM checks, otherwise wall-thickness and undercut rays cannot be sampled",
		})
	}

	for s in ts.samples {
		// NaN/Inf/negative samples are not measurable walls; counting them would inflate hits.
		if dfm_non_finite(f64(s)) || s < 0 { continue }
		if s < c.min_wall_mm {
			r.thin_wall_hits += 1
		}
	}

	ext := mesh_extent(m)
	build_vol := c.build_volume_mm

	switch process {
	case .Printing:
		if ext[0] > build_vol[0] || ext[1] > build_vol[1] || ext[2] > build_vol[2] {
			append(&findings, Finding{
				severity = .Error,
				code     = "printing.build_volume",
				measured = f64(max(ext[0], max(ext[1], ext[2]))),
				limit    = f64(max(build_vol[0], max(build_vol[1], build_vol[2]))),
				message  = fmt.tprintf("part extent %.1fx%.1fx%.1f mm exceeds build volume %.0fx%.0fx%.0f mm",
					ext[0], ext[1], ext[2], build_vol[0], build_vol[1], build_vol[2]),
			})
		}
		// Convention (repo-wide): overhang_max_deg is measured from vertical, so a face
		// overhangs when its downward normal component beats -sin(angle).
		thresh := -math.sin(c.overhang_max_deg * math.PI / 180.0)
		z_floor := m.bounds_min[2] + BED_PLANE_CLEARANCE_MM
		if dfm_non_finite(f64(z_floor)) {
			// Unusable bed plane: drop the exclusion so every face stays a candidate.
			z_floor = -UNBOUNDED_RAY_T
		}
		for t := 0; t < tri_n; t += 1 {
			cz := m.cz[t]
			if !(cz > z_floor) { continue } // also rejects NaN centroids
			if !dfm_tri_usable(m, t) { continue }
			if m.nz[t] < thresh {
				r.overhang_tris += 1
				r.overhang_area_mm2 += f64(m.tri_area[t])
			}
		}
		if r.overhang_tris > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "printing.overhang_angle",
				measured = r.overhang_area_mm2,
				limit    = f64(c.overhang_max_deg),
				message  = fmt.tprintf("%d triangles (%.1f mm^2) exceed %.0f deg overhang limit",
					r.overhang_tris, r.overhang_area_mm2, c.overhang_max_deg),
			})
		}
		if r.thin_wall_hits > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "printing.wall_thickness",
				measured = f64(min_mm),
				limit    = f64(c.min_wall_mm),
				message  = fmt.tprintf("%d/%d wall samples below %.2f mm (min %.2f mm)",
					r.thin_wall_hits, len(ts.samples), c.min_wall_mm, min_mm),
			})
		}

	case .Molding:
		// min_draft_deg == 0 disables the draft scan outright instead of still flagging faces that
		// are exactly vertical.
		if c.min_draft_deg > 0 {
			// Hoisted trig threshold: one sin() for the whole scan, clamped to the [0, 90] window.
			sin_draft := math.sin(c.min_draft_deg * math.PI / 180.0)
			for t := 0; t < tri_n; t += 1 {
				if !dfm_tri_usable(m, t) { continue }
				abs_nz := math.abs(m.nz[t])
				if abs_nz < ZERO_DRAFT_NZ_EPS {
					r.zero_draft_tris += 1
				} else if abs_nz < sin_draft {
					r.low_draft_tris += 1
				}
			}
		}
		r.undercut_tris = undercut_override if undercut_override >= 0 else count_z_undercuts(m, b, c.max_thickness_rays, ext)
		if r.zero_draft_tris > 0 || r.low_draft_tris > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "molding.draft_min",
				measured = f64(r.zero_draft_tris + r.low_draft_tris),
				limit    = f64(c.min_draft_deg),
				message  = fmt.tprintf("%d zero-draft and %d low-draft triangles (< %.1f deg)",
					r.zero_draft_tris, r.low_draft_tris, c.min_draft_deg),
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
		if p95_mm > c.max_wall_mm {
			append(&findings, Finding{
				severity = .Warning,
				code     = "molding.thick_section",
				measured = f64(p95_mm),
				limit    = f64(c.max_wall_mm),
				message  = fmt.tprintf("p95 section thickness %.2f mm exceeds %.2f mm molding limit", p95_mm, c.max_wall_mm),
			})
		}

	case .CNC:
		r.undercut_tris = undercut_override if undercut_override >= 0 else count_z_undercuts(m, b, c.max_thickness_rays, ext)
		if r.undercut_tris > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "cnc.undercut",
				measured = f64(r.undercut_tris),
				message  = fmt.tprintf("%d sampled triangles require side/5-axis access (occluded along +/-Z)", r.undercut_tris),
			})
		}
		// ext is finite and non-negative, so the divisor is only bounded away from zero.
		min_xy := max(min(ext[0], ext[1]), f32(1e-3))
		aspect := ext[2] / min_xy
		if aspect > c.max_aspect_ratio {
			append(&findings, Finding{
				severity = .Warning,
				code     = "cnc.tall_feature",
				measured = f64(aspect),
				limit    = f64(c.max_aspect_ratio),
				message  = fmt.tprintf("part height/width ratio %.2f exceeds %.2f", aspect, c.max_aspect_ratio),
			})
		}
		if r.thin_wall_hits > 0 {
			append(&findings, Finding{
				severity = .Warning,
				code     = "cnc.wall_thickness",
				measured = f64(min_mm),
				limit    = f64(c.min_wall_mm),
				message  = fmt.tprintf("%d/%d wall samples below %.2f mm", r.thin_wall_hits, len(ts.samples), c.min_wall_mm),
			})
		}

	case .Sheet:
		p25 := dfm_sane_mm(ts.p25_mm)
		p75 := dfm_sane_mm(ts.p75_mm)
		iqr := max(p75 - p25, 0)
		if len(ts.samples) >= 4 && med_mm > 1e-4 {
			// med_mm is finite and > 1e-4 here, so the ratio cannot divide by zero.
			spread := iqr / med_mm
			if spread > c.sheet_spread_limit {
				append(&findings, Finding{
					severity = .Error,
					code     = "sheet.uniform_thickness",
					measured = f64(spread),
					limit    = f64(c.sheet_spread_limit),
					message  = fmt.tprintf("thickness IQR/median ratio %.2f exceeds %.2f (median %.2f mm)",
						spread, c.sheet_spread_limit, med_mm),
				})
			}
		} else {
			append(&findings, Finding{
				severity = .Info,
				code     = "sheet.insufficient_samples",
				message  = "fewer than 4 thickness samples available for sheet uniformity check",
			})
		}

	case:
		// Defensive: an out-of-range Process value (deserialized or corrupt) must not pass silently.
		append(&findings, Finding{
			severity = .Error,
			code     = "dfm.unknown_process",
			message  = fmt.tprintf("unknown DFM process value %d", u8(process)),
		})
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
