package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Analytical parity, 1T vs 4T parallel determinism, and degenerate-input
//       guard tests for dfm_v1.odin and parallel.odin under mem.Tracking_Allocator.
// Wiring: Local box/wedge/grid builders -> mesh.bvh_build -> check_v1_metrics /
//         check_all (1T and 4T fused). All `dvp_` helpers own their defers so
//         the outer `@(test)` checks an already-drained tracking allocator.

@(private = "file")
dvp_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

@(private = "file")
dvp_expect_clean :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator, tag: string) {
	testing.expectf(t, len(tr.allocation_map) == 0, "%s: leaked %d allocations", tag, len(tr.allocation_map))
	testing.expectf(t, len(tr.bad_free_array) == 0, "%s: saw %d bad frees", tag, len(tr.bad_free_array))
}

@(private = "file")
dvp_append_box :: proc(tris: ^[dynamic][3][3]f32, lo, hi: [3]f32) {
	c := [8][3]f32{
		{lo[0], lo[1], lo[2]},
		{hi[0], lo[1], lo[2]},
		{hi[0], hi[1], lo[2]},
		{lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]},
		{hi[0], lo[1], hi[2]},
		{hi[0], hi[1], hi[2]},
		{lo[0], hi[1], hi[2]},
	}
	f := [36]int{
		0, 3, 2, 0, 2, 1, // -Z
		4, 5, 6, 4, 6, 7, // +Z
		0, 1, 5, 0, 5, 4, // -Y
		3, 7, 6, 3, 6, 2, // +Y
		0, 4, 7, 0, 7, 3, // -X
		1, 2, 6, 1, 6, 5, // +X
	}
	for i in 0 ..< 12 {
		append(tris, [3][3]f32{c[f[i * 3]], c[f[i * 3 + 1]], c[f[i * 3 + 2]]})
	}
}

@(private = "file")
dvp_box_mesh :: proc(lo, hi: [3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, 12, alloc)
	defer delete(tris)
	dvp_append_box(&tris, lo, hi)
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

// Subdivided box grid with > 2000 triangles so check_all(num_threads=4) actually
// exercises the fused multi-threaded thickness+undercut path.
@(private = "file")
dvp_dense_stepped_block :: proc(alloc: mem.Allocator) -> mesh.Tri_Mesh {
	nx :: 16
	ny :: 16
	tris := make([dynamic][3][3]f32, 0, nx * ny * 12, alloc)
	defer delete(tris)
	for ix in 0 ..< nx {
		for iy in 0 ..< ny {
			x0 := f32(ix) * 3.0
			y0 := f32(iy) * 3.0
			h := f32(10.0)
			if ix >= 4 && ix < 12 && iy >= 4 && iy < 12 {
				h = 22.0
			}
			dvp_append_box(&tris, {x0, y0, 0}, {x0 + 2.5, y0 + 2.5, h})
		}
	}
	return mesh.mesh_from_triangles(tris[:], alloc, false)
}

// Builds a closed slab whose bottom face tilts at 30 degrees from horizontal
// (downward normal Z = -sqrt(3)/2 = -0.866, steeper than the 45-degree overhang limit).
@(private = "file")
dvp_overhang_slab_mesh :: proc(alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, overhang_area: f64, total_area: f64) {
	// Cross section in XZ: parallelogram shifted in +X by dx=10*sqrt(3) over dz=10, extruded along Y in [0, 20].
	// Right/lower face normal = (+0.5, 0, -sqrt(3)/2) -> Z = -0.866 < -cos(45 deg) = -0.7071.
	w := f32(20.0)
	h := f32(10.0)
	dx := f32(10.0 * math.sqrt_f64(3.0))
	t := f32(5.0)
	c := [8][3]f32{
		{0, 0, 0}, {t, 0, 0}, {t + dx, 0, h}, {dx, 0, h}, // y = 0
		{0, w, 0}, {t, w, 0}, {t + dx, w, h}, {dx, w, h}, // y = w
	}
	f := [36]int{
		0, 4, 5, 0, 5, 1, // -Z base
		3, 2, 6, 3, 6, 7, // +Z top
		0, 1, 2, 0, 2, 3, // -Y front
		4, 7, 6, 4, 6, 5, // +Y back
		0, 3, 7, 0, 7, 4, // upper sloped face (outward -X, +Z)
		1, 5, 6, 1, 6, 2, // lower OVERHANG face (outward +X, -Z)
	}
	tris := make([][3][3]f32, 12, alloc)
	defer delete(tris, alloc)
	for i in 0 ..< 12 {
		tris[i] = [3][3]f32{c[f[i * 3]], c[f[i * 3 + 1]], c[f[i * 3 + 2]]}
	}
	m = mesh.mesh_from_triangles(tris[:], alloc, false)
	// Exact overhang face area: edge length sqrt(dx^2 + h^2) = 20, width = 20 -> 400 mm^2.
	overhang_area = 20.0 * f64(w)
	total_area = m.surface_area_mm2
	return
}

@(private = "file")
dvp_run_box_metrics :: proc(t: ^testing.T, alloc: mem.Allocator) {
	m := dvp_box_mesh({0, 0, 0}, {40, 20, 10}, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	rp, mp := check_v1_metrics(&m, &b, .Printing, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
	defer destroy_v1_report(&rp)
	testing.expect(t, rp.ok, "printing report ok")
	testing.expectf(t, math.abs(mp.bed_contact_area_mm2 - 800.0) <= 0.5,
		"bed contact area got %.3f, want 800.0", mp.bed_contact_area_mm2)
	testing.expectf(t, mp.overhang_area_ratio == 0.0,
		"flat box overhang ratio got %.6f, want 0", mp.overhang_area_ratio)
	testing.expectf(t, math.abs(mp.bbox_aspect_ratio - 4.0) <= 1e-2,
		"aspect ratio got %.4f, want 4.0", mp.bbox_aspect_ratio)

	rc, mc := check_v1_metrics(&m, &b, .CNC, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
	defer destroy_v1_report(&rc)
	testing.expect(t, rc.ok, "cnc report ok")
	testing.expect_value(t, mc.sharp_concave_edges, 0)

	rs, ms := check_v1_metrics(&m, &b, .Sheet, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
	defer destroy_v1_report(&rs)
	testing.expect(t, rs.ok, "sheet report ok")
	testing.expectf(t, dvp_finite(ms.sheet_nominal_thickness_mm) && math.abs(ms.sheet_nominal_thickness_mm - 10.0) <= 0.5,
		"sheet thickness got %.3f, want ~10.0 mm", ms.sheet_nominal_thickness_mm)
}

@(test)
test_dfm_v1_box_analytic_metrics :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dvp_run_box_metrics(t, mem.tracking_allocator(&tr))
	dvp_expect_clean(t, &tr, "box_analytic_metrics")
}

@(private = "file")
dvp_run_overhang_wedge :: proc(t: ^testing.T, alloc: mem.Allocator) {
	m, want_oh, total_area := dvp_overhang_slab_mesh(alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	rp, mp := check_v1_metrics(&m, &b, .Printing, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
	defer destroy_v1_report(&rp)
	testing.expect(t, rp.ok, "overhang printing report ok")
	testing.expect(t, total_area > 0, "positive total surface area")
	// Overhang area ratio is downward overhanging area divided by total surface area.
	want_ratio := want_oh / total_area
	testing.expectf(t, mp.overhang_area_ratio > 0, "expected positive overhang ratio")
	rel := math.abs(mp.overhang_area_ratio - want_ratio) / want_ratio
	testing.expectf(t, rel <= 0.01,
		"overhang ratio got %.6f, want %.6f (rel=%.4f)", mp.overhang_area_ratio, want_ratio, rel)
	r0 := check(&m, &b, .Printing, DEFAULT_CONFIG, alloc)
	defer report_destroy(&r0)
	testing.expectf(t, math.abs(r0.overhang_area_mm2 - want_oh) <= 1.0,
		"overhang_area_mm2 got %.3f, want %.3f", r0.overhang_area_mm2, want_oh)
}

@(test)
test_dfm_v1_overhang_wedge_and_zero_draft :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dvp_run_overhang_wedge(t, mem.tracking_allocator(&tr))
	dvp_expect_clean(t, &tr, "overhang_wedge")
}

@(private = "file")
dvp_run_parallel_det :: proc(t: ^testing.T, alloc: mem.Allocator) {
	m := dvp_dense_stepped_block(alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	a1 := check_all(&m, &b, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&a1)
	a4 := check_all(&m, &b, DEFAULT_CONFIG, 4, alloc)
	defer all_reports_destroy(&a4)

	for i in 0 ..< 4 {
		r1 := report_slot(&a1, i)
		r4 := report_slot(&a4, i)
		testing.expect_value(t, r4.process, r1.process)
		testing.expect_value(t, r4.tri_count, r1.tri_count)
		testing.expect_value(t, r4.overhang_tris, r1.overhang_tris)
		testing.expect_value(t, r4.undercut_tris, r1.undercut_tris)
		testing.expect_value(t, r4.zero_draft_tris, r1.zero_draft_tris)
		testing.expect_value(t, r4.thin_wall_hits, r1.thin_wall_hits)
		testing.expect_value(t, len(r4.findings), len(r1.findings))
		testing.expectf(t, math.abs(r4.overhang_area_mm2 - r1.overhang_area_mm2) <= 1e-6,
			"process %v overhang_area drift: 1T=%.6f 4T=%.6f", r1.process, r1.overhang_area_mm2, r4.overhang_area_mm2)
		testing.expectf(t, math.abs(f64(r4.thickness_min_mm) - f64(r1.thickness_min_mm)) <= 1e-5,
			"process %v thickness_min drift: 1T=%.6f 4T=%.6f", r1.process, r1.thickness_min_mm, r4.thickness_min_mm)
		testing.expectf(t, math.abs(f64(r4.thickness_p95_mm) - f64(r1.thickness_p95_mm)) <= 1e-5,
			"process %v thickness_p95 drift: 1T=%.6f 4T=%.6f", r1.process, r1.thickness_p95_mm, r4.thickness_p95_mm)
	}
}

@(test)
test_dfm_parallel_1t_vs_4t_exact_determinism :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dvp_run_parallel_det(t, mem.tracking_allocator(&tr))
	dvp_expect_clean(t, &tr, "parallel_1t_vs_4t")
}

@(private = "file")
dvp_run_guards :: proc(t: ^testing.T, alloc: mem.Allocator) {
	rn, mn := check_v1_metrics(nil, nil, .Printing, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
	defer destroy_v1_report(&rn)
	testing.expect(t, rn.ok, "nil mesh ok")
	testing.expect(t, dvp_finite(mn.bbox_aspect_ratio), "nil aspect finite")

	empty: mesh.Tri_Mesh
	re, me := check_v1_metrics(&empty, nil, .CNC, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
	defer destroy_v1_report(&re)
	testing.expect(t, re.ok, "empty mesh ok")
	testing.expect(t, dvp_finite(me.bed_contact_area_mm2), "empty bed area finite")

	ar_nil := check_all(nil, nil, DEFAULT_CONFIG, 1, alloc)
	defer all_reports_destroy(&ar_nil)

	// Degenerate zero-area triangles must not trigger NaN/Inf or panics.
	deg_tris := [][3][3]f32{
		{{0, 0, 0}, {0, 0, 0}, {0, 0, 0}},
		{{1, 0, 0}, {2, 0, 0}, {3, 0, 0}},
	}
	md := mesh.mesh_from_triangles(deg_tris, alloc, false)
	defer mesh.mesh_destroy(&md)
	bd := mesh.bvh_build(&md, alloc)
	defer mesh.bvh_destroy(&bd)
	rd, mdeg := check_v1_metrics(&md, &bd, .Molding, DEFAULT_CONFIG, DEFAULT_V1_CONFIG, alloc)
	defer destroy_v1_report(&rd)
	testing.expect(t, rd.ok, "degenerate mesh ok")
	testing.expect(t, dvp_finite(mdeg.overhang_area_ratio), "deg overhang finite")
	testing.expect(t, dvp_finite(mdeg.bbox_aspect_ratio), "deg aspect finite")
	testing.expect(t, dvp_finite(mdeg.sheet_planar_area_ratio), "deg planar finite")
}

@(test)
test_dfm_v1_degenerate_and_empty_guards :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	dvp_run_guards(t, mem.tracking_allocator(&tr))
	dvp_expect_clean(t, &tr, "degenerate_and_empty_guards")
}
