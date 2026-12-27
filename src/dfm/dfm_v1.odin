package dfm

import "core:fmt"
import "core:math"
import "core:slice"
import "core:strings"
import "hwcad:mesh"

// Role: Additive DFM v1 geometry checks (sharp concave corners, sheet thickness/bends,
//   bed contact, overhang ratio, bounding-box aspect) over Tri_Mesh + BVH.
// Wiring: Reuses Finding/Severity/Process/Report/Config from dfm.odin; does not modify
//   dfm.odin or parallel.odin. All report-owned finding messages are cloned into the
//   report allocator and must be released with destroy_v1_report (NOT report_destroy).

// Explicit thresholds for the v1 geometry checks. No hidden magic numbers in the scan.
V1_Config :: struct {
	// CNC: minimum angle between adjacent triangle normals on a concave interior edge
	// that is treated as a sharp internal corner (default 45 deg).
	cnc_sharp_concave_deg: f64,
	// CNC: sharp concave edges imply a corner radius below this value (default R1.5 mm).
	cnc_min_internal_radius_mm: f64,
	// CNC: warning when bounding-box z-extent / min XY-extent exceeds this (default 4.0).
	cnc_max_depth_to_width: f64,
	// Sheet: clustering tolerance for parallel opposing planar faces (default 0.3 mm).
	sheet_thickness_tol_mm: f64,
	// Sheet: minimum acceptable nominal thickness (default 0.5 mm).
	sheet_min_thickness_mm: f64,
	// Sheet: maximum acceptable nominal thickness (default 6.0 mm).
	sheet_max_thickness_mm: f64,
	// Sheet: minimum dihedral angle between triangle normals counted as a bend (default 15 deg).
	sheet_bend_min_deg: f64,
	// Molding: maximum bounding-box aspect ratio (max extent / min extent) (default 8.0).
	molding_max_aspect_ratio: f64,
	// Printing: minimum first-layer contact area at bounds_min.z (default 25.0 mm^2).
	printing_min_bed_area_mm2: f64,
}

DEFAULT_V1_CONFIG :: V1_Config{
	cnc_sharp_concave_deg        = 45.0,
	cnc_min_internal_radius_mm   = 1.5,
	cnc_max_depth_to_width       = 4.0,
	sheet_thickness_tol_mm       = 0.3,
	sheet_min_thickness_mm       = 0.5,
	sheet_max_thickness_mm       = 6.0,
	sheet_bend_min_deg           = 15.0,
	molding_max_aspect_ratio     = 8.0,
	printing_min_bed_area_mm2    = 25.0,
}

V1_Metrics :: struct {
	sharp_concave_edges:        int,
	bend_edge_count:            int,
	sheet_nominal_thickness_mm: f64,
	sheet_planar_area_ratio:    f64,
	bed_contact_area_mm2:       f64,
	overhang_area_ratio:        f64,
	bbox_aspect_ratio:          f64,
}

// Scan / classification constants (named so the scan contains no magic numbers).
V1_MAX_EDGE_TRIS :: 100_000 // cap on triangles fed into the half-edge map
V1_QUANT_INV :: 1000.0 // vertex quantization scale for shared-edge keys
V1_CONCAVE_EPS :: 1e-4 // side-of-plane epsilon for concave/convex classification
V1_FLAT_DIHEDRAL_DEG :: 165.0 // upper bound for counting an interior edge as a sheet bend
V1_AXIS_ALIGN_TOL :: 0.9 // |normal component| treated as axis-aligned planar area
V1_BED_CONTACT_Z_MM :: 0.25 // centroid z tolerance above bounds_min.z for bed contact
V1_BED_NORMAL_Z_MAX :: -0.9 // downward-facing normal threshold for bed contact
V1_OPPOSING_NORMAL_DOT :: -0.9 // opposing planar face normal threshold for thickness rays
V1_MAX_THICKNESS_SAMPLES :: 4096 // cap on inward thickness rays for sheet nominal thickness
V1_MIN_EXTENT_MM :: 1e-3 // denominator floor for bbox aspect / depth ratios
V1_MIN_TRI_AREA :: 1e-6 // ignore degenerate triangles during thickness sampling
V1_MIN_ASPECT_EXTENT_MM :: 1e-2 // below this min extent the bbox aspect ratio is meaningless
V1_THICKNESS_SELF_HITS :: 4.0 // multiples of eps below which a ray hit counts as self/grazing

V1_QPt :: struct {
	x, y, z: i32,
}

V1_Edge :: struct {
	a, b: V1_QPt,
}

V1_Edge_Ref :: struct {
	tri:     int, // -1 marks an edge already evaluated
	forward: bool,
}

V1_Thickness_Sample :: struct {
	thick: f64,
	area:  f64,
}

v1_qpt_less :: proc(a, b: V1_QPt) -> bool {
	if a.x != b.x { return a.x < b.x }
	if a.y != b.y { return a.y < b.y }
	return a.z < b.z
}

v1_quantize :: proc(x, y, z: f32, s: f64) -> V1_QPt {
	return V1_QPt{
		x = i32(math.round(f64(x) * s)),
		y = i32(math.round(f64(y) * s)),
		z = i32(math.round(f64(z) * s)),
	}
}

v1_sample_less :: proc(a, b: V1_Thickness_Sample) -> bool {
	return a.thick < b.thick
}

// Non-finite guard (NaN or +-Inf) used by the thickness sampler so a poisoned mesh or a
// degenerate ray can never feed NaN distances into the percentile math.
v1_non_finite :: #force_inline proc(x: f64) -> bool {
	return math.is_nan(x) || math.is_inf(x, 0)
}

// Clone a formatted message into the report allocator.
// Ownership: the returned string is owned by the report allocator and is freed by destroy_v1_report.
v1_clone_message :: proc(format: string, args: ..any, allocator := context.allocator) -> string {
	tmp := fmt.aprintf(format, ..args)
	out := strings.clone(tmp, allocator)
	delete(tmp)
	return out
}

v1_add_finding :: proc(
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

// Estimate sheet nominal thickness with area-weighted inward ray samples against opposing
// planar faces. Returns (nominal, min, max, p95) area-weighted percentiles. Samples are
// appended to `out` in ascending thickness order.
// Sub-micron / grazing hits and degenerate (sub-`V1_MIN_TRI_AREA`) faces are rejected so a
// self- or neighbour-hit can never collapse the distribution down to ~eps.
v1_sample_sheet_thickness :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	out: ^[dynamic]V1_Thickness_Sample,
) -> (nominal: f64, min_mm: f64, max_mm: f64, p95_mm: f64) {
	if b == nil || m.tri_count == 0 {
		return 0, 0, 0, 0
	}
	step := 1
	if m.tri_count > V1_MAX_THICKNESS_SAMPLES {
		step = (m.tri_count + V1_MAX_THICKNESS_SAMPLES - 1) / V1_MAX_THICKNESS_SAMPLES
	}
	ext := [3]f32{
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}
	eps, diag := part_ray_eps(ext)
	eps_f := f64(eps)
	if v1_non_finite(eps_f) || v1_non_finite(f64(diag)) || eps_f <= 0 {
		return 0, 0, 0, 0
	}
	max_dist := diag + 1.0
	min_hit := V1_THICKNESS_SELF_HITS * eps_f
	for t := 0; t < m.tri_count; t += step {
		area_t := f64(m.tri_area[t])
		if v1_non_finite(area_t) || area_t < V1_MIN_TRI_AREA { continue }
		nz_t := f64(m.nz[t])
		if v1_non_finite(nz_t) { continue }
		dir := [3]f32{-m.nx[t], -m.ny[t], -m.nz[t]}
		orig := [3]f32{
			m.cx[t] + dir[0] * eps,
			m.cy[t] + dir[1] * eps,
			m.cz[t] + dir[2] * eps,
		}
		hit := mesh.bvh_ray_nearest(b, m, orig, dir, max_dist, u32(t))
		if !hit.hit { continue }
		if int(hit.tri) >= m.tri_count { continue }
		hit_t := f64(hit.t)
		if v1_non_finite(hit_t) { continue }
		// Reject self / grazing neighbour hits: they measure the ray epsilon, not a wall.
		if hit_t <= min_hit { continue }
		hit_area := f64(m.tri_area[hit.tri])
		if v1_non_finite(hit_area) || hit_area < V1_MIN_TRI_AREA { continue }
		// Require the hit face to be nearly parallel and opposing (same normal magnitude
		// as the ray direction, opposite to the originating triangle normal).
		dot_n := f64(m.nx[hit.tri]) * f64(m.nx[t]) + f64(m.ny[hit.tri]) * f64(m.ny[t]) + f64(m.nz[hit.tri]) * f64(m.nz[t])
		if v1_non_finite(dot_n) { continue }
		if dot_n > V1_OPPOSING_NORMAL_DOT { continue }
		append(out, V1_Thickness_Sample{thick = hit_t + eps_f, area = area_t})
	}
	if len(out) == 0 {
		return 0, 0, 0, 0
	}
	slice.sort_by(out[:], v1_sample_less)
	min_mm = out[0].thick
	max_mm = out[len(out) - 1].thick
	total_w: f64 = 0
	for s in out {
		total_w += s.area
	}
	if v1_non_finite(total_w) || total_w <= 0 {
		return 0, min_mm, max_mm, max_mm
	}
	half_w := total_w * 0.5
	p95_w := total_w * 0.95
	cum: f64 = 0
	have_nominal := false
	for s in out {
		cum += s.area
		if !have_nominal && cum >= half_w {
			nominal = s.thick
			have_nominal = true
		}
		if cum >= p95_w {
			p95_mm = s.thick
			break
		}
	}
	if p95_mm <= 0 {
		p95_mm = max_mm
	}
	return nominal, min_mm, max_mm, p95_mm
}

// check_v1_metrics runs the v1 geometry checks for a single process.
// Ownership: the returned Report owns its finding messages in `allocator`; free it with
//   destroy_v1_report(&report). The returned metrics value is plain data.
check_v1_metrics :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	process: Process,
	cfg := DEFAULT_CONFIG,
	v1 := DEFAULT_V1_CONFIG,
	allocator := context.allocator,
) -> (report: Report, metrics: V1_Metrics) {
	report = Report{
		process    = process,
		watertight = m.watertight,
		tri_count  = m.tri_count,
		volume_mm3 = m.volume_mm3,
		allocator  = allocator,
		ok         = true,
	}
	if m.tri_count == 0 {
		return report, metrics
	}

	ext := [3]f32{
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}

	total_area: f64 = 0
	for t := 0; t < m.tri_count; t += 1 {
		total_area += f64(m.tri_area[t])
	}
	if total_area <= 0 {
		total_area = m.surface_area_mm2
	}

	// --- Bounding-box aspect ratio and CNC depth/width ratio ---
	max_ext := f64(max(ext[0], max(ext[1], ext[2])))
	min_ext := f64(min(ext[0], min(ext[1], ext[2])))
	metrics.bbox_aspect_ratio = max_ext / max(min_ext, V1_MIN_EXTENT_MM)
	min_xy := f64(min(ext[0], ext[1]))
	depth_to_width := f64(ext[2]) / max(min_xy, V1_MIN_EXTENT_MM)

	// --- Half-edge scan: sharp concave edges (CNC) and bend edges (Sheet) ---
	edge_step := 1
	if m.tri_count > V1_MAX_EDGE_TRIS {
		edge_step = (m.tri_count + V1_MAX_EDGE_TRIS - 1) / V1_MAX_EDGE_TRIS
	}
	scan_tris := min(m.tri_count, V1_MAX_EDGE_TRIS)
	// Every scanned triangle contributes at most 3 distinct edges; pre-size so the map does
	// not rehash while the half-edge scan runs.
	edge_map := make(map[V1_Edge]V1_Edge_Ref, max(scan_tris * 3 + 16, 16), allocator)
	defer delete(edge_map)

	max_sharp_concave_deg := 0.0
	for t := 0; t < m.tri_count; t += edge_step {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		p := [3]V1_QPt{
			v1_quantize(m.vx[i0], m.vy[i0], m.vz[i0], V1_QUANT_INV),
			v1_quantize(m.vx[i1], m.vy[i1], m.vz[i1], V1_QUANT_INV),
			v1_quantize(m.vx[i2], m.vy[i2], m.vz[i2], V1_QUANT_INV),
		}
		pairs := [3][2]V1_QPt{{p[0], p[1]}, {p[1], p[2]}, {p[2], p[0]}}
		for k in 0 ..< 3 {
			u, w := pairs[k][0], pairs[k][1]
			if u == w { continue }
			forward := v1_qpt_less(u, w)
			e := V1_Edge{a = u, b = w} if forward else V1_Edge{a = w, b = u}
			prev, found := edge_map[e]
			if !found {
				edge_map[e] = V1_Edge_Ref{tri = t, forward = forward}
				continue
			}
			if prev.tri < 0 || prev.tri == t {
				continue
			}
			t0 := prev.tri
			t1 := t
			// Mark evaluated so a third non-manifold triangle on this edge does not double count.
			edge_map[e] = V1_Edge_Ref{tri = -1, forward = prev.forward}

			n0 := [3]f64{f64(m.nx[t0]), f64(m.ny[t0]), f64(m.nz[t0])}
			n1 := [3]f64{f64(m.nx[t1]), f64(m.ny[t1]), f64(m.nz[t1])}
			dot_n := n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]
			dihedral_deg := math.acos(clamp(dot_n, -1.0, 1.0)) * 180.0 / math.PI

			// Concave interior edge: the neighboring centroid lies on the positive
			// (outward-normal) side of this triangle's plane, and vice versa.
			d0 := [3]f64{
				f64(m.cx[t1]) - f64(m.cx[t0]),
				f64(m.cy[t1]) - f64(m.cy[t0]),
				f64(m.cz[t1]) - f64(m.cz[t0]),
			}
			side0 := d0[0] * n0[0] + d0[1] * n0[1] + d0[2] * n0[2]
			side1 := -(d0[0] * n1[0] + d0[1] * n1[1] + d0[2] * n1[2])
			concave := side0 > V1_CONCAVE_EPS && side1 > V1_CONCAVE_EPS

			if concave && dihedral_deg >= v1.cnc_sharp_concave_deg {
				metrics.sharp_concave_edges += 1
				if dihedral_deg > max_sharp_concave_deg {
					max_sharp_concave_deg = dihedral_deg
				}
			}
			if dihedral_deg >= v1.sheet_bend_min_deg && dihedral_deg <= V1_FLAT_DIHEDRAL_DEG {
				metrics.bend_edge_count += 1
			}
		}
	}

	// --- Sheet nominal thickness via area-weighted opposing planar face rays ---
	// The ray + sort pass only informs Sheet/CNC findings and metrics; Printing and Molding
	// never read the thickness distribution, so skip the expensive scan for them.
	if process == .Sheet || process == .CNC {
		samples := make([dynamic]V1_Thickness_Sample, 0, min(m.tri_count, V1_MAX_THICKNESS_SAMPLES), allocator)
		defer delete(samples)
		nominal, t_min, t_max, t_p95 := v1_sample_sheet_thickness(m, b, &samples)
		metrics.sheet_nominal_thickness_mm = nominal
		if len(samples) > 0 {
			report.thickness_samples = len(samples)
			report.thickness_min_mm = f32(t_min)
			report.thickness_med_mm = f32(nominal)
			report.thickness_p95_mm = f32(t_p95)
			report.thickness_max_mm = f32(t_max)
		}
	}

	// --- Planar area ratio, bed contact area, overhang area ratio ---
	overhang_cos := math.cos(f64(cfg.overhang_max_deg) * math.PI / 180.0)
	overhang_thresh := -overhang_cos
	bed_z_limit := f64(m.bounds_min[2]) + V1_BED_CONTACT_Z_MM
	aligned_area: f64 = 0
	overhang_area: f64 = 0
	for t := 0; t < m.tri_count; t += 1 {
		area := f64(m.tri_area[t])
		if area <= 0 { continue }
		ax := math.abs(f64(m.nx[t]))
		ay := math.abs(f64(m.ny[t]))
		az := math.abs(f64(m.nz[t]))
		if max(ax, max(ay, az)) >= V1_AXIS_ALIGN_TOL {
			aligned_area += area
		}
		nz := f64(m.nz[t])
		cz := f64(m.cz[t])
		if nz < V1_BED_NORMAL_Z_MAX && cz <= bed_z_limit {
			metrics.bed_contact_area_mm2 += area
			continue // bed-supported faces are contact, not overhangs
		}
		if nz < overhang_thresh {
			overhang_area += area
		}
	}
	if total_area > 0 {
		metrics.sheet_planar_area_ratio = aligned_area / total_area
		metrics.overhang_area_ratio = overhang_area / total_area
	}

	// --- Findings for the requested process ---
	findings := make([dynamic]Finding, allocator)
	switch process {
	case .CNC:
		if metrics.sharp_concave_edges > 0 {
			v1_add_finding(&findings, allocator, .Warning, "cnc.sharp_concave_corner",
				max_sharp_concave_deg, v1.cnc_sharp_concave_deg,
				"%d sharp concave interior edge(s), steepest %.1f deg (limit %.1f deg); add internal corner fillets or use a smaller-radius cutter",
				metrics.sharp_concave_edges, max_sharp_concave_deg, v1.cnc_sharp_concave_deg)
			if v1.cnc_min_internal_radius_mm > 0 {
				v1_add_finding(&findings, allocator, .Warning, "cnc.internal_radius",
					0.0, v1.cnc_min_internal_radius_mm,
					"sharp internal edges imply a corner radius of 0.0 mm, below the R%.1f mm endmill minimum; model internal fillets >= R%.1f mm or switch to a ball/bull-nose cutter",
					v1.cnc_min_internal_radius_mm, v1.cnc_min_internal_radius_mm)
			}
		}
		if depth_to_width > v1.cnc_max_depth_to_width {
			v1_add_finding(&findings, allocator, .Warning, "cnc.depth_to_width",
				depth_to_width, v1.cnc_max_depth_to_width,
				"part z-extent / min XY-extent is %.2f (limit %.2f; z %.1f mm, min XY %.1f mm); reduce pocket depth, widen the opening, or allow stepped/ball-nose tool access",
				depth_to_width, v1.cnc_max_depth_to_width, f64(ext[2]), min_xy)
		}

	case .Sheet:
		if metrics.bend_edge_count > 0 || metrics.sheet_nominal_thickness_mm > 0 {
			nom := metrics.sheet_nominal_thickness_mm
			if nom > 0 && nom < v1.sheet_min_thickness_mm {
				v1_add_finding(&findings, allocator, .Warning, "sheet.thickness_min",
					nom, v1.sheet_min_thickness_mm,
					"sheet nominal thickness %.2f mm is below the %.2f mm minimum; thicken the sheet or choose a thinner-gauge process",
					nom, v1.sheet_min_thickness_mm)
			}
			if nom > v1.sheet_max_thickness_mm {
				v1_add_finding(&findings, allocator, .Warning, "sheet.thickness_max",
					nom, v1.sheet_max_thickness_mm,
					"sheet nominal thickness %.2f mm exceeds the %.2f mm bendable maximum; reduce thickness, add relief cuts, or machine instead of bending",
					nom, v1.sheet_max_thickness_mm)
			}
		}

	case .Molding:
		// A flat / near-degenerate part has no meaningful aspect ratio (max_ext / 1e-3 would
		// report 100_000x), so only warn when the minimum extent is physically resolvable.
		if min_ext >= V1_MIN_ASPECT_EXTENT_MM && metrics.bbox_aspect_ratio > v1.molding_max_aspect_ratio {
			v1_add_finding(&findings, allocator, .Warning, "molding.aspect_ratio",
				metrics.bbox_aspect_ratio, v1.molding_max_aspect_ratio,
				"part aspect ratio %.2f exceeds %.2f (extent %.1f mm / min extent %.1f mm); shorten the thin deep feature or split the part to improve moldability",
				metrics.bbox_aspect_ratio, v1.molding_max_aspect_ratio, max_ext, min_ext)
		}

	case .Printing:
		if metrics.bed_contact_area_mm2 < v1.printing_min_bed_area_mm2 {
			v1_add_finding(&findings, allocator, .Warning, "printing.bed_contact",
				metrics.bed_contact_area_mm2, v1.printing_min_bed_area_mm2,
				"first-layer bed contact area %.2f mm^2 is below %.2f mm^2; add a brim/raft, orient a larger flat face onto the bed, or split the part",
				metrics.bed_contact_area_mm2, v1.printing_min_bed_area_mm2)
		}
	}

	ok := true
	for f in findings {
		if f.severity == .Error {
			ok = false
			break
		}
	}
	report.ok = ok
	report.findings = findings[:]
	return report, metrics
}

// destroy_v1_report frees the cloned finding messages owned by a report returned from
// check_v1_metrics and then releases the findings slice via report_destroy.
// Safe on zero-value / already-destroyed reports: the report is cleared even when it holds
// no allocator, so a double call cannot free stale pointers.
destroy_v1_report :: proc(r: ^Report) {
	if r == nil { return }
	if r.allocator.procedure != nil {
		a := r.allocator
		for f in r.findings {
			if len(f.message) > 0 {
				delete(f.message, a)
			}
		}
		report_destroy(r)
	}
	r^ = {}
}
