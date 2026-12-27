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
