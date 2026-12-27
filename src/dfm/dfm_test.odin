package dfm

import "core:math"
import "core:testing"
import "hwcad:mesh"

make_plate :: proc(sx, sy, sz: f32) -> mesh.Tri_Mesh {
	p000 := [3]f32{0, 0, 0}; p100 := [3]f32{sx, 0, 0}; p110 := [3]f32{sx, sy, 0}; p010 := [3]f32{0, sy, 0}
	p001 := [3]f32{0, 0, sz}; p101 := [3]f32{sx, 0, sz}; p111 := [3]f32{sx, sy, sz}; p011 := [3]f32{0, sy, sz}
	tris := [12][3][3]f32{
		{p000, p010, p110}, {p000, p110, p100},
		{p001, p101, p111}, {p001, p111, p011},
		{p000, p100, p101}, {p000, p101, p001},
		{p010, p011, p111}, {p010, p111, p110},
		{p000, p001, p011}, {p000, p011, p010},
		{p100, p110, p111}, {p100, p111, p101},
	}
	return mesh.mesh_from_triangles(tris[:], context.allocator, true)
}

@(test)
test_dfm_four_processes_on_box_plate :: proc(t: ^testing.T) {
	m := make_plate(40, 20, 4)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	// Printing: no overhangs above build plate, fits envelope.
	rp := check(&m, &b, .Printing)
	defer report_destroy(&rp)
	testing.expect(t, rp.ok, "40x20x4 box must pass printing check")
	testing.expect_value(t, rp.overhang_tris, 0)
	testing.expect(t, math.abs(rp.thickness_min_mm - 4.0) < 0.05, "min thickness must be 4.0 mm")

	// Molding: 8 vertical side triangles have zero draft.
	rm := check(&m, &b, .Molding)
	defer report_destroy(&rm)
	testing.expect(t, rm.zero_draft_tris == 8, "box must report 8 zero-draft side triangles")
	testing.expect(t, rm.undercut_tris == 0, "convex box has zero undercuts")

	// CNC: zero undercuts, low aspect ratio.
	rc := check(&m, &b, .CNC)
	defer report_destroy(&rc)
	testing.expect(t, rc.ok, "box must pass CNC check")
	testing.expect_value(t, rc.undercut_tris, 0)

	// Sheet: non-uniform across X/Y/Z box -> catches spread unless thin plate.
	rs := check(&m, &b, .Sheet)
	defer report_destroy(&rs)
	testing.expect(t, rs.thickness_samples == 12, "all 12 triangles should produce thickness samples")
}

@(test)
test_printing_catches_build_volume_overflow :: proc(t: ^testing.T) {
	m := make_plate(300, 20, 4)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	rp := check(&m, &b, .Printing)
	defer report_destroy(&rp)
	testing.expect(t, !rp.ok, "300 mm part must fail 256 mm build volume check")
}

@(test)
test_check_with_thickness_matches_check :: proc(t: ^testing.T) {
	m := make_plate(40, 20, 4)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m)
	defer mesh.bvh_destroy(&b)

	ts := sample_wall_thickness_stats(&m, &b, DEFAULT_CONFIG.max_thickness_rays, context.temp_allocator)
	for p in ([4]Process{.Printing, .Molding, .CNC, .Sheet}) {
		a := check(&m, &b, p)
		defer report_destroy(&a)
		c := check_with_thickness(&m, &b, p, ts)
		defer report_destroy(&c)
		testing.expect_value(t, c.ok, a.ok)
		testing.expect_value(t, c.thickness_samples, a.thickness_samples)
		testing.expect_value(t, c.undercut_tris, a.undercut_tris)
		testing.expect_value(t, c.thin_wall_hits, a.thin_wall_hits)
	}
}
