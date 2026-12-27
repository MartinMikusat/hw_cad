package dfm

import "core:math"
import "core:testing"
import "hwcad:mesh"

@(test)
test_gpu_dfm_empty :: proc(t: ^testing.T) {
	m: mesh.Tri_Mesh
	_, ok := gpu_dfm_classify(&m)
	testing.expect(t, !ok)
}

@(test)
test_gpu_dfm_rejects_non_finite_inputs :: proc(t: ^testing.T) {
	box := make_plate(10, 8, 6)
	defer mesh.mesh_destroy(&box)
	// Build NaN/Inf at run time so the checks are not constant folded away.
	zero: f32 = 0
	nan := zero / zero
	inf := 1 / zero
	// Non-finite or out-of-range overhang angles must be rejected before dispatch.
	for bad in ([8]f32{nan, inf, -inf, -1, 90.5, 180, 360, -0.5}) {
		cfg := DEFAULT_CONFIG
		cfg.overhang_max_deg = bad
		_, ok := gpu_dfm_classify(&box, cfg)
		testing.expectf(t, !ok, "overhang_max_deg %v must be rejected", bad)
	}
	when ODIN_OS == .Darwin {
		// The closed interval [0, 90] stays accepted.
		for good in ([3]f32{0, 45, 90}) {
			cfg := DEFAULT_CONFIG
			cfg.overhang_max_deg = good
			_, ok := gpu_dfm_classify(&box, cfg)
			testing.expectf(t, ok, "overhang_max_deg %v should be accepted", good)
		}
	}
	// A non-finite bounds_min.z would poison the shader thresholds.
	saved := box.bounds_min[2]
	box.bounds_min[2] = nan
	_, nan_ok := gpu_dfm_classify(&box)
	testing.expect(t, !nan_ok, "NaN bounds_min.z must be rejected")
	box.bounds_min[2] = inf
	_, inf_ok := gpu_dfm_classify(&box)
	testing.expect(t, !inf_ok, "Inf bounds_min.z must be rejected")
	box.bounds_min[2] = saved
}

@(test)
test_gpu_dfm_cached_repeat_parity :: proc(t: ^testing.T) {
	box := make_plate(10, 8, 6)
	defer mesh.mesh_destroy(&box)
	defer gpu_dfm_release_cache()
	// Repeated calls must reuse the cached pipeline and stay bit-identical.
	first, first_ok := gpu_dfm_classify(&box)
	second, second_ok := gpu_dfm_classify(&box)
	third, third_ok := gpu_dfm_classify(&box)
	testing.expect_value(t, second_ok, first_ok)
	testing.expect_value(t, third_ok, first_ok)
	when ODIN_OS == .Darwin {
		testing.expect(t, first_ok, "Metal DFM classification failed on the first call")
	} else {
		testing.expect(t, !first_ok, "Metal DFM classification is Darwin only")
	}
	testing.expect_value(t, second.overhang_tris, first.overhang_tris)
	testing.expect_value(t, second.zero_draft_tris, first.zero_draft_tris)
	testing.expect_value(t, second.bed_contact_tris, first.bed_contact_tris)
	testing.expect_value(t, third.overhang_tris, second.overhang_tris)
	testing.expect_value(t, third.zero_draft_tris, second.zero_draft_tris)
	testing.expect_value(t, third.bed_contact_tris, second.bed_contact_tris)
	// Areas are reduced in a fixed grid order, so cached calls are exactly equal.
	testing.expect(t, second.overhang_area_mm2 == first.overhang_area_mm2)
	testing.expect(t, second.bed_area_mm2 == first.bed_area_mm2)
	testing.expect(t, third.overhang_area_mm2 == first.overhang_area_mm2)
	testing.expect(t, third.bed_area_mm2 == first.bed_area_mm2)

	// Releasing the cache is idempotent and the next call rebuilds it transparently.
	gpu_dfm_release_cache()
	gpu_dfm_release_cache()
	rebuilt, rebuilt_ok := gpu_dfm_classify(&box)
	testing.expect_value(t, rebuilt_ok, first_ok)
	testing.expect_value(t, rebuilt.overhang_tris, first.overhang_tris)
	testing.expect_value(t, rebuilt.zero_draft_tris, first.zero_draft_tris)
	testing.expect_value(t, rebuilt.bed_contact_tris, first.bed_contact_tris)
	testing.expect(t, rebuilt.overhang_area_mm2 == first.overhang_area_mm2)
	testing.expect(t, rebuilt.bed_area_mm2 == first.bed_area_mm2)
}

@(test)
test_gpu_dfm_box_and_wedge :: proc(t: ^testing.T) {
	// Repeat the pair across a full threadgroup and a partially filled one.
	box := make_plate(10, 8, 6)
	defer mesh.mesh_destroy(&box)
	a := [3]f32{10, 0, 2}
	b := [3]f32{18, 0, 5}
	c := [3]f32{10, 0, 5}
	d := [3]f32{10, 8, 2}
	e := [3]f32{18, 8, 5}
	f := [3]f32{10, 8, 5}
	wedge := [8][3][3]f32{
		{a, d, e}, {a, e, b}, // Sloped underside.
		{c, b, e}, {c, e, f},
		{a, b, c}, {d, f, e},
		{a, c, f}, {a, f, d},
	}
	tris: [14 * 20][3][3]f32
	for pair in 0 ..< 14 {
		base := pair * 20
		for i in 0 ..< box.tri_count {
			for j in 0 ..< 3 {
				k := box.idx[3 * i + j]
				tris[base + i][j] = {box.vx[k], box.vy[k], box.vz[k]}
			}
		}
		copy(tris[base + 12:base + 20], wedge[:])
		for i in base ..< base + 20 {
			for j in 0 ..< 3 {
				tris[i][j][0] += f32(pair * 20)
				tris[i][j][2] += 3
			}
		}
	}
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	when ODIN_OS == .Darwin {
		for angle in ([2]f32{DEFAULT_CONFIG.overhang_max_deg, 80}) {
			cfg := DEFAULT_CONFIG
			cfg.overhang_max_deg = angle
			threshold := -math.sin(angle * math.PI / 180.0)
			floor := m.bounds_min[2] + 0.05
			bed := m.bounds_min[2] + V1_BED_CONTACT_Z_MM
			want: GPU_DFM_Stats
			for i in 0 ..< m.tri_count {
				if m.cz[i] > floor && m.nz[i] < threshold {
					want.overhang_tris += 1
					want.overhang_area_mm2 += f64(m.tri_area[i])
				}
				if math.abs(m.nz[i]) < 0.005 {
					want.zero_draft_tris += 1
				}
				if m.cz[i] <= bed && m.nz[i] < -0.9 {
					want.bed_contact_tris += 1
					want.bed_area_mm2 += f64(m.tri_area[i])
				}
			}
			got, ok := gpu_dfm_classify(&m, cfg)
			testing.expect(t, ok, "Metal DFM classification failed")
			testing.expect_value(t, got.overhang_tris, want.overhang_tris)
			testing.expect_value(t, got.zero_draft_tris, want.zero_draft_tris)
			testing.expect_value(t, got.bed_contact_tris, want.bed_contact_tris)
			testing.expect(t, math.abs(got.overhang_area_mm2 - want.overhang_area_mm2) <= 1e-2)
			testing.expect(t, math.abs(got.bed_area_mm2 - want.bed_area_mm2) <= 1e-2)
		}
	} else {
		_, ok := gpu_dfm_classify(&m)
		testing.expect(t, !ok)
	}
}
