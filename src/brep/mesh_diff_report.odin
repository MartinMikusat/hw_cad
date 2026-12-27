package brep

import "core:fmt"
import "core:math"
import "core:strings"

import "hwcad:mesh"

// Role: Quantitative geometry-diff evaluator for two triangle meshes (candidate vs
//       reference): triangle/watertight census, signed volume and surface-area deltas,
//       per-axis bbox growth, and the sampled symmetric surface deviation
//       (Hausdorff / RMS / mean, both directions) with a tolerance verdict.
// Wiring: Pure consumer of mesh.Tri_Mesh + mesh.bvh_build/mesh.mesh_hausdorff_deviation,
//         so the numbers are directly comparable with `cad_deviation` and with the
//         diff/repair call sites (native .hwcad vs OCCT STEP, original vs healed,
//         original vs simplified). Both BVHs are built and destroyed inside
//         `compute_mesh_diff`: nothing outlives the call, and no scratch state is
//         retained on success or on failure.

// Fewer samples than this cannot cover both meshes' vertices and face centers, and the
// reported maxima would say more about the sampling stride than about the surfaces.
MESH_DIFF_MIN_SAMPLES :: 16

// Upper bound on the sample budget: keeps a hostile `samples` argument from turning one
// diff into an unbounded number of BVH traversals. The budget is *per direction*: the
// same sample count is spent on candidate -> reference and again on reference ->
// candidate, so the worst case is 2x this many BVH queries per diff.
MESH_DIFF_MAX_SAMPLES :: 1 << 20

// Denominator floor for the relative volume delta so a zero-volume reference (open shell
// or flat sheet) reports a huge-but-finite percentage instead of Inf/NaN.
MESH_DIFF_VOL_EPS :: 1e-12

// Everything a reviewer needs to accept or reject `candidate` against `reference`.
// `a` is always the candidate, `b` the reference; the signed deltas are `b - a` based.
Mesh_Diff_Summary :: struct {
	tri_a, tri_b:  int, // Triangle counts, so a topology change is visible without the meshes.
	wt_a, wt_b:    bool, // Watertight flags as computed by mesh.mesh_compute_derived.
	vol_a, vol_b:  f64, // Signed enclosed volume (mm^3).
	vol_delta_pct: f64, // (vol_b - vol_a) / max(|vol_a|, 1e-12) * 100
	area_a, area_b: f64, // Total surface area (mm^2).
	area_delta_pct: f64, // (area_b - area_a) / max(|area_a|, 1e-12) * 100
	bbox_delta_mm:  [3]f64, // |extent_b - extent_a| per axis; growth and shrink are both > 0.
	hausdorff_mm:   f64, // max(max_a_to_b_mm, max_b_to_a_mm); a sampled lower bound.
	rms_mm:         f64, // Root-mean-square of all sampled distances (both directions).
	mean_mm:        f64, // Arithmetic mean of all sampled distances.
	max_a_to_b_mm:  f64, // Worst candidate -> reference distance.
	max_b_to_a_mm:  f64, // Worst reference -> candidate distance (catches missed features).
	pass_tol:       bool, // true when hausdorff_mm <= tol_mm.
}

// Non-finite values would poison every downstream comparison, so both the tolerance and
// the inputs are gated on this.
@(private = "file")
mesh_diff_finite :: #force_inline proc(x: f64) -> bool {
	return !math.is_nan(x) && !math.is_inf(x, 0)
}

// Shape check up front: a mesh whose positions, indices, or cached centroids disagree
// would make bvh_build return a query-safe empty BVH and every deviation query would fail
// for a reason the caller cannot see, so reject it as a plain `ok == false` instead.
@(private = "file")
mesh_diff_ready :: proc(m: ^mesh.Tri_Mesh) -> bool {
	if m == nil || m.tri_count <= 0 {
		return false
	}
	tc := m.tri_count
	if len(m.vx) == 0 || len(m.vy) != len(m.vx) || len(m.vz) != len(m.vx) {
		return false
	}
	return len(m.idx) == 3 * tc && len(m.cx) >= tc && len(m.cy) >= tc && len(m.cz) >= tc
}

// Relative change against `ref`, floored so a degenerate reference stays finite.
@(private = "file")
mesh_diff_delta_pct :: #force_inline proc(value, ref: f64) -> f64 {
	return (value - ref) / max(math.abs(ref), MESH_DIFF_VOL_EPS) * 100.0
}

// A mesh that has triangles but whose derived mass properties were never computed still
// carries a zero volume, a zero area *and* zero bounds, so diffing it against another
// underived mesh would report a perfect match out of two empty summaries. Reject it as
// `ok == false` instead of silently claiming a pass.
@(private = "file")
mesh_diff_underived :: proc(m: ^mesh.Tri_Mesh) -> bool {
	if m.tri_count <= 0 {
		return false
	}
	if m.volume_mm3 != 0 || m.surface_area_mm2 != 0 {
		return false
	}
	zero_bounds := [3]f32{}
	return m.bounds_min == zero_bounds && m.bounds_max == zero_bounds
}

// Compares `a` (candidate) against `b` (reference). Returns `ok == false` for nil
// pointers, empty/malformed meshes, non-finite or underived mass properties, non-finite
// bounds, a non-finite or non-positive `tol_mm`, or a failed BVH build / deviation pass;
// in every one of those cases `res` is the zero summary.
compute_mesh_diff :: proc(
	a, b: ^mesh.Tri_Mesh,
	// `samples` is the budget **per direction**: candidate -> reference gets up to
	// `samples` picks and reference -> candidate gets up to `samples` more, so one call
	// costs at most 2 * samples BVH queries (clamped to
	// [MESH_DIFF_MIN_SAMPLES, MESH_DIFF_MAX_SAMPLES] on each side).
	samples := 1024,
	tol_mm := 0.1,
	allocator := context.allocator,
) -> (
	res: Mesh_Diff_Summary,
	ok: bool,
) {
	if !mesh_diff_finite(tol_mm) || tol_mm <= 0 {
		return {}, false
	}
	if !mesh_diff_ready(a) || !mesh_diff_ready(b) {
		return {}, false
	}

	budget := samples
	if budget < MESH_DIFF_MIN_SAMPLES {
		budget = MESH_DIFF_MIN_SAMPLES
	}
	if budget > MESH_DIFF_MAX_SAMPLES {
		budget = MESH_DIFF_MAX_SAMPLES
	}

	// Census + mass properties come straight from the derived mesh fields, so they cost
	// nothing and stay bit-identical to what the loaders already reported.
	res.tri_a, res.tri_b = a.tri_count, b.tri_count
	res.wt_a, res.wt_b = a.watertight, b.watertight
	res.vol_a, res.vol_b = a.volume_mm3, b.volume_mm3
	res.area_a, res.area_b = a.surface_area_mm2, b.surface_area_mm2
	if !mesh_diff_finite(res.vol_a) || !mesh_diff_finite(res.vol_b) ||
	   !mesh_diff_finite(res.area_a) || !mesh_diff_finite(res.area_b) {
		return {}, false
	}
	// Triangles with all-zero volume, area and bounds mean `mesh_compute_derived` never
	// ran: the census below would compare two empty summaries and report a clean diff.
	if mesh_diff_underived(a) || mesh_diff_underived(b) {
		return {}, false
	}
	res.vol_delta_pct = mesh_diff_delta_pct(res.vol_b, res.vol_a)
	res.area_delta_pct = mesh_diff_delta_pct(res.area_b, res.area_a)
	if !mesh_diff_finite(res.vol_delta_pct) || !mesh_diff_finite(res.area_delta_pct) {
		return {}, false
	}

	// Per-axis extent growth: catches a candidate that is the right size overall but
	// stretched on one axis, which both volume and area can hide. The extents come from
	// the f32 bounds, so a poisoned or never-derived bound would hand `bbox_delta_mm` an
	// Inf/NaN that no later comparison can recover from: gate every axis before use.
	ext_a := [3]f64 {
		f64(a.bounds_max[0]) - f64(a.bounds_min[0]),
		f64(a.bounds_max[1]) - f64(a.bounds_min[1]),
		f64(a.bounds_max[2]) - f64(a.bounds_min[2]),
	}
	ext_b := [3]f64 {
		f64(b.bounds_max[0]) - f64(b.bounds_min[0]),
		f64(b.bounds_max[1]) - f64(b.bounds_min[1]),
		f64(b.bounds_max[2]) - f64(b.bounds_min[2]),
	}
	for axis in 0 ..< 3 {
		if !mesh_diff_finite(ext_a[axis]) || !mesh_diff_finite(ext_b[axis]) {
			return {}, false
		}
		delta := math.abs(ext_b[axis] - ext_a[axis])
		if !mesh_diff_finite(delta) {
			return {}, false
		}
		res.bbox_delta_mm[axis] = delta
	}

	// Both trees live exactly as long as this call; `defer` runs on the failure paths too.
	ba := mesh.bvh_build(a, allocator)
	defer mesh.bvh_destroy(&ba)
	bb := mesh.bvh_build(b, allocator)
	defer mesh.bvh_destroy(&bb)

	rep, dev_ok := mesh.mesh_hausdorff_deviation(a, &ba, b, &bb, budget)
	if !dev_ok || rep.samples <= 0 {
		return {}, false
	}
	if !mesh_diff_finite(rep.max_dist_mm) || !mesh_diff_finite(rep.rms_dist_mm) ||
	   !mesh_diff_finite(rep.mean_dist_mm) || !mesh_diff_finite(rep.a_to_b_max) ||
	   !mesh_diff_finite(rep.b_to_a_max) {
		return {}, false
	}

	res.hausdorff_mm = rep.max_dist_mm
	res.rms_mm = rep.rms_dist_mm
	res.mean_mm = rep.mean_dist_mm
	res.max_a_to_b_mm = rep.a_to_b_max
	res.max_b_to_a_mm = rep.b_to_a_max
	res.pass_tol = res.hausdorff_mm <= tol_mm
	return res, true
}

// JSON has no NaN/Infinity literal, so a non-finite metric is emitted as `null` (the shape
// of the object stays stable and the payload stays parseable).
@(private = "file")
mesh_diff_write_f64 :: proc(sb: ^strings.Builder, v: f64) {
	if !mesh_diff_finite(v) {
		strings.write_string(sb, "null")
		return
	}
	fmt.sbprintf(sb, "%g", v)
}

@(private = "file")
mesh_diff_write_bool :: proc(sb: ^strings.Builder, v: bool) {
	strings.write_string(sb, v ? "true" : "false")
}

// Single-line JSON object with one key per summary field, in declaration order.
//
// Ownership: the returned string is always allocated with `allocator` — including the
// nil-`d` `"{}"` fallback, which is cloned for exactly that reason — so the caller can
// `delete(text, allocator)` unconditionally, with no special case for the empty summary
// and no bad-free when the allocator is a tracking or arena allocator.
format_mesh_diff_json :: proc(d: ^Mesh_Diff_Summary, allocator := context.allocator) -> string {
	if d == nil {
		return strings.clone("{}", allocator)
	}
	// ~40 bytes per scalar key/value pair; sized once so the builder never regrows.
	sb := strings.builder_make_len_cap(0, 640, allocator)
	strings.write_byte(&sb, '{')

	strings.write_string(&sb, `"tri_a":`)
	strings.write_int(&sb, d.tri_a)
	strings.write_string(&sb, `,"tri_b":`)
	strings.write_int(&sb, d.tri_b)
	strings.write_string(&sb, `,"wt_a":`)
	mesh_diff_write_bool(&sb, d.wt_a)
	strings.write_string(&sb, `,"wt_b":`)
	mesh_diff_write_bool(&sb, d.wt_b)

	strings.write_string(&sb, `,"vol_a":`)
	mesh_diff_write_f64(&sb, d.vol_a)
	strings.write_string(&sb, `,"vol_b":`)
	mesh_diff_write_f64(&sb, d.vol_b)
	strings.write_string(&sb, `,"vol_delta_pct":`)
	mesh_diff_write_f64(&sb, d.vol_delta_pct)
	strings.write_string(&sb, `,"area_a":`)
	mesh_diff_write_f64(&sb, d.area_a)
	strings.write_string(&sb, `,"area_b":`)
	mesh_diff_write_f64(&sb, d.area_b)
	strings.write_string(&sb, `,"area_delta_pct":`)
	mesh_diff_write_f64(&sb, d.area_delta_pct)

	strings.write_string(&sb, `,"bbox_delta_mm":[`)
	for delta, axis in d.bbox_delta_mm {
		if axis > 0 {
			strings.write_byte(&sb, ',')
		}
		mesh_diff_write_f64(&sb, delta)
	}
	strings.write_byte(&sb, ']')

	strings.write_string(&sb, `,"hausdorff_mm":`)
	mesh_diff_write_f64(&sb, d.hausdorff_mm)
	strings.write_string(&sb, `,"rms_mm":`)
	mesh_diff_write_f64(&sb, d.rms_mm)
	strings.write_string(&sb, `,"mean_mm":`)
	mesh_diff_write_f64(&sb, d.mean_mm)
	strings.write_string(&sb, `,"max_a_to_b_mm":`)
	mesh_diff_write_f64(&sb, d.max_a_to_b_mm)
	strings.write_string(&sb, `,"max_b_to_a_mm":`)
	mesh_diff_write_f64(&sb, d.max_b_to_a_mm)
	strings.write_string(&sb, `,"pass_tol":`)
	mesh_diff_write_bool(&sb, d.pass_tol)

	strings.write_byte(&sb, '}')
	return strings.to_string(sb)
}
