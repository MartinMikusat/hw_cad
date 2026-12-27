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

// v1_sanitize_config replaces non-finite / out-of-range thresholds with their documented
// defaults. A NaN threshold silently disables a check (every comparison is false) and an angle
// above the flat-dihedral bound would invert the bend window, so the scan must never see them.
v1_sanitize_config :: proc(v: V1_Config) -> V1_Config {
	out := v
	if v1_non_finite(out.cnc_sharp_concave_deg) || out.cnc_sharp_concave_deg < 0 || out.cnc_sharp_concave_deg > 180 {
		out.cnc_sharp_concave_deg = DEFAULT_V1_CONFIG.cnc_sharp_concave_deg
	}
	if v1_non_finite(out.cnc_min_internal_radius_mm) || out.cnc_min_internal_radius_mm < 0 {
		out.cnc_min_internal_radius_mm = DEFAULT_V1_CONFIG.cnc_min_internal_radius_mm
	}
	if v1_non_finite(out.cnc_max_depth_to_width) || out.cnc_max_depth_to_width <= 0 {
		out.cnc_max_depth_to_width = DEFAULT_V1_CONFIG.cnc_max_depth_to_width
	}
	if v1_non_finite(out.sheet_thickness_tol_mm) || out.sheet_thickness_tol_mm < 0 {
		out.sheet_thickness_tol_mm = DEFAULT_V1_CONFIG.sheet_thickness_tol_mm
	}
	if v1_non_finite(out.sheet_min_thickness_mm) || out.sheet_min_thickness_mm < 0 {
		out.sheet_min_thickness_mm = DEFAULT_V1_CONFIG.sheet_min_thickness_mm
	}
	if v1_non_finite(out.sheet_max_thickness_mm) || out.sheet_max_thickness_mm <= 0 {
		out.sheet_max_thickness_mm = DEFAULT_V1_CONFIG.sheet_max_thickness_mm
	}
	if out.sheet_max_thickness_mm < out.sheet_min_thickness_mm {
		out.sheet_min_thickness_mm, out.sheet_max_thickness_mm = out.sheet_max_thickness_mm, out.sheet_min_thickness_mm
	}
	if v1_non_finite(out.sheet_bend_min_deg) || out.sheet_bend_min_deg < 0 || out.sheet_bend_min_deg > V1_FLAT_DIHEDRAL_DEG {
		out.sheet_bend_min_deg = DEFAULT_V1_CONFIG.sheet_bend_min_deg
	}
	if v1_non_finite(out.molding_max_aspect_ratio) || out.molding_max_aspect_ratio <= 0 {
		out.molding_max_aspect_ratio = DEFAULT_V1_CONFIG.molding_max_aspect_ratio
	}
	if v1_non_finite(out.printing_min_bed_area_mm2) || out.printing_min_bed_area_mm2 < 0 {
		out.printing_min_bed_area_mm2 = DEFAULT_V1_CONFIG.printing_min_bed_area_mm2
	}
	return out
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
// The half-edge scan is a contiguous prefix scan (`t += 1`): striding would skip the partner
// triangle of a shared edge and silently lose concave/bend edges on dense meshes.
V1_MAX_EDGE_TRIS :: 100_000 // cap on triangles fed into the half-edge map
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
V1_DIR_MIN_LEN :: 1e-12 // |normal| below this is degenerate; the thickness ray is skipped

// Quantization and side-of-plane tolerances are scale-aware (relative to the bbox diagonal), so
// micro-parts do not collapse their edges onto one grid cell and large fixtures do not lose
// every concave edge to an absolute micron epsilon. The *_FALLBACK values apply only when the
// bbox diagonal is non-finite or degenerate.
V1_QUANT_REL_EPS :: 1e-6 // quantization grid spacing = bbox diagonal * this
V1_QUANT_INV_MIN :: 1.0 // lowest quantization scale (parts with a kilometre-scale diagonal)
V1_QUANT_INV_MAX :: 1e6 // highest quantization scale (sub-micron parts)
V1_QUANT_INV_FALLBACK :: 1000.0 // quantization scale when the bbox diagonal is unusable
V1_CONCAVE_REL_EPS :: 1e-6 // concave/convex side epsilon = bbox diagonal * this
V1_CONCAVE_EPS_FALLBACK :: 1e-4 // side epsilon when the bbox diagonal is unusable
V1_QPT_SAT :: 4_600_000_000_000_000_000 // saturation guard for |coord| * quant_inv -> i64

// Quantized vertex key. i64 fields: with a bbox-relative quantization scale up to 1e6/mm the
// scaled coordinate can exceed the i32 range on large parts, which would alias distinct
// vertices onto one key and fabricate shared edges.
V1_QPt :: struct {
	x, y, z: i64,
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

// Quantize one coordinate onto the shared-edge grid. Non-finite inputs and scaled values that
// would overflow i64 saturate instead of wrapping, so a poisoned vertex can never produce a
// key that collides with a legitimate neighbour.
v1_quant_axis :: #force_inline proc(v: f64, s: f64) -> i64 {
	if v1_non_finite(v) || v1_non_finite(s) {
		return 0
	}
	scaled := v * s
	if v1_non_finite(scaled) {
		return 0
	}
	if scaled >= f64(V1_QPT_SAT) {
		return V1_QPT_SAT
	}
	if scaled <= -f64(V1_QPT_SAT) {
		return -V1_QPT_SAT
	}
	return i64(math.round(scaled))
}

v1_quantize :: proc(x, y, z: f32, s: f64) -> V1_QPt {
	return V1_QPt{
		x = v1_quant_axis(f64(x), s),
		y = v1_quant_axis(f64(y), s),
		z = v1_quant_axis(f64(z), s),
	}
}

// Per-triangle attribute slices must cover every triangle read by a scan; a mesh whose derived
// arrays were not rebuilt would otherwise be read out of bounds.
v1_tri_attr_count :: #force_inline proc(m: ^mesh.Tri_Mesh) -> int {
	if m.tri_count <= 0 {
		return 0
	}
	n := min(len(m.nx), len(m.ny))
	n = min(n, min(len(m.nz), len(m.tri_area)))
	n = min(n, min(len(m.cx), min(len(m.cy), len(m.cz))))
	return min(n, m.tri_count)
}

// Finite-attribute guard for triangles feeding the concavity math.
v1_tri_finite :: #force_inline proc(m: ^mesh.Tri_Mesh, t: int) -> bool {
	if t < 0 || t >= m.tri_count {
		return false
	}
	return !v1_non_finite(f64(m.nx[t])) &&
		!v1_non_finite(f64(m.ny[t])) &&
		!v1_non_finite(f64(m.nz[t])) &&
		!v1_non_finite(f64(m.cx[t])) &&
		!v1_non_finite(f64(m.cy[t])) &&
		!v1_non_finite(f64(m.cz[t]))
}

// Finite-vertex guard for the half-edge map. v1_quant_axis falls back to 0 for a non-finite
// coordinate, which would land on the quantization origin and fabricate a shared edge with a
// legitimate vertex there; skip such triangles instead.
v1_vertex_finite :: #force_inline proc(m: ^mesh.Tri_Mesh, i: u32) -> bool {
	return !v1_non_finite(f64(m.vx[i])) &&
		!v1_non_finite(f64(m.vy[i])) &&
		!v1_non_finite(f64(m.vz[i]))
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
	if out == nil || b == nil || m == nil || m.tri_count <= 0 {
		return 0, 0, 0, 0
	}
	// Every sample reads tri_area/nx/ny/nz/cx/cy/cz[t]; bail out instead of reading past a
	// derived array that does not cover tri_count.
	if v1_tri_attr_count(m) < m.tri_count {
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
	if v1_non_finite(eps_f) || v1_non_finite(f64(diag)) || !(diag > 0) || eps_f <= 0 {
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
		// bvh_ray_nearest reports `t` in units of |dir|, so a hand-built unnormalized normal
		// would scale the measured wall thickness; normalize (and reject a degenerate normal)
		// so hit_t is a real distance in mm.
		dir_len := math.sqrt(f64(dir[0]) * f64(dir[0]) + f64(dir[1]) * f64(dir[1]) + f64(dir[2]) * f64(dir[2]))
		if v1_non_finite(dir_len) || dir_len <= V1_DIR_MIN_LEN {
			continue
		}
		inv_len := f32(1.0 / dir_len)
		dir = [3]f32{dir[0] * inv_len, dir[1] * inv_len, dir[2] * inv_len}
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
	// A nil mesh (failed build, empty assembly) must report "nothing checked" instead of
	// dereferencing the pointer to seed the report header.
	if m == nil {
		report.process = process
		report.allocator = allocator
		report.ok = true
		return report, metrics
	}
	report = Report{
		process    = process,
		watertight = m.watertight,
		tri_count  = m.tri_count,
		volume_mm3 = m.volume_mm3,
		allocator  = allocator,
		ok         = true,
	}
	if m.tri_count <= 0 {
		return report, metrics
	}

	// Every threshold is used in a comparison, so sanitize once up front instead of letting a
	// NaN/negative config value disarm a check.
	thr := v1_sanitize_config(v1)

	ext := [3]f32{
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}
	// An inverted or poisoned bounding box would push NaN through the aspect / depth ratios and
	// the bed-contact band; clamp each extent to a usable non-negative value first.
	for i in 0 ..< 3 {
		e := ext[i]
		if v1_non_finite(f64(e)) || e < 0 {
			ext[i] = 0
		}
	}
	diag := math.sqrt(f64(ext[0]) * f64(ext[0]) + f64(ext[1]) * f64(ext[1]) + f64(ext[2]) * f64(ext[2]))

	// Scale-aware tolerances derived from the bbox diagonal, with documented fallbacks for a
	// non-finite/degenerate bbox. Fixed values misclassify micro-parts (quantized keys collide)
	// and large fixtures (the side epsilon vanishes next to the part size).
	quant_inv := V1_QUANT_INV_FALLBACK
	concave_eps := V1_CONCAVE_EPS_FALLBACK
	if !v1_non_finite(diag) && diag > 0 {
		quant_inv = clamp(1.0 / max(diag * V1_QUANT_REL_EPS, V1_QUANT_REL_EPS), V1_QUANT_INV_MIN, V1_QUANT_INV_MAX)
		concave_eps = max(diag * V1_CONCAVE_REL_EPS, V1_CONCAVE_REL_EPS)
	}

	// Cap every per-triangle read by the shortest derived SoA slice (mismatch-safe).
	tri_n := v1_tri_attr_count(m)

	// --- Planar area ratio, bed contact area, overhang area ratio ---
	// Match dfm.odin / metal_gpu.odin convention: overhang_max_deg measured from vertical.
	// The angle is validated once here (non-finite / outside [0,90] falls back to the default)
	// so sin() cannot feed a NaN threshold into the per-triangle comparison.
	overhang_deg := f64(cfg.overhang_max_deg)
	if v1_non_finite(overhang_deg) || overhang_deg < 0 || overhang_deg > 90 {
		overhang_deg = f64(DEFAULT_CONFIG.overhang_max_deg)
	}
	overhang_thresh := -math.sin(overhang_deg * math.PI / 180.0)
	// A poisoned bounds_min.z would make every face "near the bed" or none; only trust a finite
	// bed plane, otherwise skip the contact band entirely.
	bed_z := f64(m.bounds_min[2])
	have_bed_plane := !v1_non_finite(bed_z)
	bed_z_limit := bed_z + V1_BED_CONTACT_Z_MM

	// One pass feeds the total surface area, the planar/bed/overhang areas and the overhang
	// triangle count: the sums are independent, so folding them keeps the exact same math while
	// scanning the per-triangle attributes once instead of twice.
	aligned_area: f64 = 0
	overhang_area: f64 = 0
	overhang_tris := 0
	total_area: f64 = 0
	for t := 0; t < tri_n; t += 1 {
		// A single NaN/Inf triangle area would poison the sum and then the area ratios.
		a := f64(m.tri_area[t])
		if v1_non_finite(a) || a <= 0 { continue }
		total_area += a
		ax := math.abs(f64(m.nx[t]))
		ay := math.abs(f64(m.ny[t]))
		az := math.abs(f64(m.nz[t]))
		if v1_non_finite(ax) || v1_non_finite(ay) || v1_non_finite(az) { continue }
		if max(ax, max(ay, az)) >= V1_AXIS_ALIGN_TOL {
			aligned_area += a
		}
		nz := f64(m.nz[t])
		cz := f64(m.cz[t])
		if v1_non_finite(nz) || v1_non_finite(cz) { continue }
		if have_bed_plane && nz < V1_BED_NORMAL_Z_MAX && cz <= bed_z_limit {
			// The bed carries the projected footprint of a sloped bottom face, not its area
			// (nz is negative here, so -nz is the cosine of the tilt off vertical).
			metrics.bed_contact_area_mm2 += a * -nz
			continue // bed-supported faces are contact, not overhangs
		}
		if nz < overhang_thresh {
			overhang_area += a
			overhang_tris += 1
		}
	}
	if v1_non_finite(total_area) || total_area <= 0 {
		total_area = f64(m.surface_area_mm2)
		if v1_non_finite(total_area) || total_area < 0 {
			total_area = 0
		}
	}

	// --- Bounding-box aspect ratio and CNC depth/width ratio ---
	max_ext := f64(max(ext[0], max(ext[1], ext[2])))
	min_ext := f64(min(ext[0], min(ext[1], ext[2])))
	metrics.bbox_aspect_ratio = max_ext / max(min_ext, V1_MIN_EXTENT_MM)
	min_xy := f64(min(ext[0], ext[1]))
	depth_to_width := f64(ext[2]) / max(min_xy, V1_MIN_EXTENT_MM)

	// --- Half-edge scan: sharp concave edges (CNC) and bend edges (Sheet) ---
	// The scan must be contiguous (`t += 1`): a stride would drop the partner triangle of a
	// shared edge and silently lose concave/bend edges on meshes above V1_MAX_EDGE_TRIS.
	// Indices and vertex positions are read for every scanned triangle; cap the scan by all
	// three arrays so a stale/partial mesh is skipped rather than read out of bounds.
	idx_tris := len(m.idx) / 3
	vtx_n := min(len(m.vx), min(len(m.vy), len(m.vz)))
	scan_tris := min(tri_n, min(V1_MAX_EDGE_TRIS, idx_tris))
	if scan_tris < 0 {
		scan_tris = 0
	}
	// Every scanned triangle contributes at most 3 distinct edges; pre-size so the map does
	// not rehash while the half-edge scan runs.
	// A closed mesh keeps every edge shared by two triangles, so ~3/2 distinct edges per
	// triangle is the real occupancy; over-reserving 3x wasted 2x the buckets.
	edge_map := make(map[V1_Edge]V1_Edge_Ref, max(scan_tris + scan_tris / 2 + 16, 16), allocator)
	defer delete(edge_map)

	// Trig thresholds hoisted out of the scan: the dihedral angle is compared as a normal dot
	// product (monotonically decreasing in the angle), so no acos runs per shared edge.
	cos_sharp_concave := math.cos(clamp(thr.cnc_sharp_concave_deg, 0.0, 180.0) * math.PI / 180.0)
	cos_bend_min := math.cos(clamp(thr.sheet_bend_min_deg, 0.0, 180.0) * math.PI / 180.0)
	cos_flat_dihedral := math.cos(V1_FLAT_DIHEDRAL_DEG * math.PI / 180.0)

	min_sharp_concave_dot := 1.0
	max_sharp_concave_deg := 0.0
	for t := 0; t < scan_tris; t += 1 {
		i0 := m.idx[t * 3 + 0]
		i1 := m.idx[t * 3 + 1]
		i2 := m.idx[t * 3 + 2]
		if int(max(i0, max(i1, i2))) >= vtx_n {
			continue
		}
		if !v1_vertex_finite(m, i0) || !v1_vertex_finite(m, i1) || !v1_vertex_finite(m, i2) {
			continue
		}
		p := [3]V1_QPt{
			v1_quantize(m.vx[i0], m.vy[i0], m.vz[i0], quant_inv),
			v1_quantize(m.vx[i1], m.vy[i1], m.vz[i1], quant_inv),
			v1_quantize(m.vx[i2], m.vy[i2], m.vz[i2], quant_inv),
		}
		pairs := [3][2]V1_QPt{{p[0], p[1]}, {p[1], p[2]}, {p[2], p[0]}}
		for k in 0 ..< 3 {
			u, w := pairs[k][0], pairs[k][1]
			if u == w { continue }
			forward := v1_qpt_less(u, w)
			e := V1_Edge{a = u, b = w} if forward else V1_Edge{a = w, b = u}
			ref, found := &edge_map[e]
			if !found {
				edge_map[e] = V1_Edge_Ref{tri = t, forward = forward}
				continue
			}
			if ref.tri < 0 || ref.tri == t {
				continue
			}
			t0 := ref.tri
			t1 := t
			// Mark evaluated so a third non-manifold triangle on this edge does not double count.
			ref.tri = -1

			// NaN/Inf normals or centroids would poison acos/side tests into bogus bends.
			if !v1_tri_finite(m, t0) || !v1_tri_finite(m, t1) {
				continue
			}

			n0 := [3]f64{f64(m.nx[t0]), f64(m.ny[t0]), f64(m.nz[t0])}
			n1 := [3]f64{f64(m.nx[t1]), f64(m.ny[t1]), f64(m.nz[t1])}
			dot_n := n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]
			if v1_non_finite(dot_n) {
				continue
			}
			dot_n = clamp(dot_n, -1.0, 1.0)

			// Concave interior edge: the neighboring centroid lies on the positive
			// (outward-normal) side of this triangle's plane, and vice versa.
			d0 := [3]f64{
				f64(m.cx[t1]) - f64(m.cx[t0]),
				f64(m.cy[t1]) - f64(m.cy[t0]),
				f64(m.cz[t1]) - f64(m.cz[t0]),
			}
			side0 := d0[0] * n0[0] + d0[1] * n0[1] + d0[2] * n0[2]
			side1 := -(d0[0] * n1[0] + d0[1] * n1[1] + d0[2] * n1[2])
			concave := side0 > concave_eps && side1 > concave_eps

			// dot_n falls monotonically as the dihedral angle grows, so the angle tests are
			// plain dot comparisons; the steepest angle is recovered once after the scan.
			if concave && dot_n <= cos_sharp_concave {
				metrics.sharp_concave_edges += 1
				if dot_n < min_sharp_concave_dot {
					min_sharp_concave_dot = dot_n
				}
			}
			// Sheet metal bends are real bends in the convex AND the concave direction, so the
			// count deliberately does not filter on `concave` (only the dihedral window).
			if dot_n <= cos_bend_min && dot_n >= cos_flat_dihedral {
				metrics.bend_edge_count += 1
			}
		}
	}

	// Steepest sharp concave dihedral, recovered from the extremal dot product (acos once).
	if metrics.sharp_concave_edges > 0 {
		max_sharp_concave_deg = math.acos(clamp(min_sharp_concave_dot, -1.0, 1.0)) * 180.0 / math.PI
		if v1_non_finite(max_sharp_concave_deg) || max_sharp_concave_deg < 0 {
			max_sharp_concave_deg = 0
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

	// --- Area ratios and overhang totals from the merged pass above ---
	if total_area > 0 {
		metrics.sheet_planar_area_ratio = aligned_area / total_area
		metrics.overhang_area_ratio = overhang_area / total_area
	}
	// Consumers (MCP JSON, report printers) read the overhang totals off the Report, so publish
	// them here instead of leaving them at 0.
	report.overhang_area_mm2 = overhang_area
	report.overhang_tris = overhang_tris

	// --- Findings for the requested process ---
	// At most three findings are emitted for any process; reserve so the buffer never grows.
	findings := make([dynamic]Finding, 0, 3, allocator)
	switch process {
	case .CNC:
		if metrics.sharp_concave_edges > 0 {
			v1_add_finding(&findings, allocator, .Warning, "cnc.sharp_concave_corner",
				max_sharp_concave_deg, thr.cnc_sharp_concave_deg,
				"%d sharp concave interior edge(s), steepest %.1f deg (limit %.1f deg); add internal corner fillets or use a smaller-radius cutter",
				metrics.sharp_concave_edges, max_sharp_concave_deg, thr.cnc_sharp_concave_deg)
			if thr.cnc_min_internal_radius_mm > 0 {
				v1_add_finding(&findings, allocator, .Warning, "cnc.internal_radius",
					0.0, thr.cnc_min_internal_radius_mm,
					"sharp internal edges imply a corner radius of 0.0 mm, below the R%.1f mm endmill minimum; model internal fillets >= R%.1f mm or switch to a ball/bull-nose cutter",
					thr.cnc_min_internal_radius_mm, thr.cnc_min_internal_radius_mm)
			}
		}
		if min_xy >= V1_MIN_ASPECT_EXTENT_MM && depth_to_width > thr.cnc_max_depth_to_width {
			v1_add_finding(&findings, allocator, .Warning, "cnc.depth_to_width",
				depth_to_width, thr.cnc_max_depth_to_width,
				"part z-extent / min XY-extent is %.2f (limit %.2f; z %.1f mm, min XY %.1f mm); reduce pocket depth, widen the opening, or allow stepped/ball-nose tool access",
				depth_to_width, thr.cnc_max_depth_to_width, f64(ext[2]), min_xy)
		}

	case .Sheet:
		if metrics.bend_edge_count > 0 || metrics.sheet_nominal_thickness_mm > 0 {
			nom := metrics.sheet_nominal_thickness_mm
			if nom > 0 && nom < thr.sheet_min_thickness_mm {
				v1_add_finding(&findings, allocator, .Warning, "sheet.thickness_min",
					nom, thr.sheet_min_thickness_mm,
					"sheet nominal thickness %.2f mm is below the %.2f mm minimum; thicken the sheet or choose a thinner-gauge process",
					nom, thr.sheet_min_thickness_mm)
			}
			if nom > thr.sheet_max_thickness_mm {
				v1_add_finding(&findings, allocator, .Warning, "sheet.thickness_max",
					nom, thr.sheet_max_thickness_mm,
					"sheet nominal thickness %.2f mm exceeds the %.2f mm bendable maximum; reduce thickness, add relief cuts, or machine instead of bending",
					nom, thr.sheet_max_thickness_mm)
			}
		}

	case .Molding:
		// A flat / near-degenerate part has no meaningful aspect ratio (max_ext / 1e-3 would
		// report 100_000x), so only warn when the minimum extent is physically resolvable.
		if min_ext >= V1_MIN_ASPECT_EXTENT_MM && metrics.bbox_aspect_ratio > thr.molding_max_aspect_ratio {
			v1_add_finding(&findings, allocator, .Warning, "molding.aspect_ratio",
				metrics.bbox_aspect_ratio, thr.molding_max_aspect_ratio,
				"part aspect ratio %.2f exceeds %.2f (extent %.1f mm / min extent %.1f mm); shorten the thin deep feature or split the part to improve moldability",
				metrics.bbox_aspect_ratio, thr.molding_max_aspect_ratio, max_ext, min_ext)
		}

	case .Printing:
		if metrics.bed_contact_area_mm2 < thr.printing_min_bed_area_mm2 {
			v1_add_finding(&findings, allocator, .Warning, "printing.bed_contact",
				metrics.bed_contact_area_mm2, thr.printing_min_bed_area_mm2,
				"first-layer bed contact area %.2f mm^2 is below %.2f mm^2; add a brim/raft, orient a larger flat face onto the bed, or split the part",
				metrics.bed_contact_area_mm2, thr.printing_min_bed_area_mm2)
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
