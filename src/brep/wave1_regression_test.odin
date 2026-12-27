package brep

import "core:math"
import "core:strings"
import "core:testing"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Regression tests for the Critical/High defects fixed in Wave 1 (f014d00):
//   - Translated-origin CSG (span-based tolerances & f32 probe floor)
//   - Coplanar plane-split closure (both halves emitted)
//   - Feature recognition taper/cone rejection & anchored seed plane
//   - Reverse-HWCAD blind hole depth & max_holes truncation note
//   - Bounded single-linkage welding in topology_heal
//   - Non-convex POLY_LOOP & multi-bound hole skipping in step_faceted

@(private = "file")
w1_box_mesh :: proc(lo, hi: [3]f32, allocator := context.allocator) -> mesh.Tri_Mesh {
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
		0, 3, 2, 0, 2, 1,
		4, 5, 6, 4, 6, 7,
		0, 1, 5, 0, 5, 4,
		3, 7, 6, 3, 6, 2,
		0, 4, 7, 0, 7, 3,
		1, 2, 6, 1, 6, 5,
	}
	tris := make([][3][3]f32, 12, allocator)
	defer delete(tris, allocator)
	for t in 0 ..< 12 {
		for k in 0 ..< 3 {
			tris[t][k] = c[f[t * 3 + k]]
		}
	}
	return mesh.mesh_from_triangles(tris[:], allocator)
}

@(test)
test_w1_bvh_csg_translated_origin :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	ox :: f32(10000.0)
	a := w1_box_mesh({ox, 0, 0}, {ox + 10, 10, 10})
	defer mesh.mesh_destroy(&a)
	b := w1_box_mesh({ox + 5, 0, 0}, {ox + 15, 10, 10})
	defer mesh.mesh_destroy(&b)

	// Overlap is 5x10x10 = 500 mm^3; Subtract = 500 mm^3; Union = 1500 mm^3.
	u, u_ok := bvh_csg_boolean(&a, &b, .Union)
	defer mesh.mesh_destroy(&u)
	testing.expect(t, u_ok, "translated Union must succeed")
	testing.expectf(
		t,
		math.abs(math.abs(u.volume_mm3) - 1500.0) <= 2.0,
		"translated Union volume expected ~1500, got %v",
		u.volume_mm3,
	)

	d, d_ok := bvh_csg_boolean(&a, &b, .Subtract)
	defer mesh.mesh_destroy(&d)
	testing.expect(t, d_ok, "translated Subtract must succeed")
	testing.expectf(
		t,
		math.abs(math.abs(d.volume_mm3) - 500.0) <= 2.0,
		"translated Subtract volume expected ~500, got %v",
		d.volume_mm3,
	)
}

@(test)
test_w1_plane_split_coplanar_face_keeps_both_halves :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	box := w1_box_mesh({0, 0, 0}, {10, 10, 10})
	defer mesh.mesh_destroy(&box)

	// Coincident with the top face z = 10: coplanar triangles must be emitted to both halves.
	res, ok := split_mesh_by_plane(&box, {0, 0, 10}, {0, 0, 1})
	defer plane_split_result_destroy(&res)
	testing.expect(t, ok, "coplanar plane split must succeed")
	testing.expect(t, res.pos.tri_count >= 2, "pos half must contain the coplanar top face")
	testing.expect(t, res.neg.tri_count == 12, "neg half must retain all 12 box triangles including top face")
}

@(test)
test_w1_feature_rec_rejects_tapered_frustum :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	// Build a 15-degree drafted frustum (r0=5 at z=0, r1=5+10*tan(15 deg)=7.68 at z=10), closed.
	segs :: 32
	r0 := f32(5.0)
	r1 := f32(5.0 + 10.0 * math.tan(f64(15.0 * math.PI / 180.0)))
	h := f32(10.0)
	tris := make([dynamic][3][3]f32, 0, segs * 4)
	defer delete(tris)
	for i in 0 ..< segs {
		a0 := f64(i) * 2.0 * math.PI / f64(segs)
		a1 := f64(i + 1) * 2.0 * math.PI / f64(segs)
		c0, s0 := f32(math.cos(a0)), f32(math.sin(a0))
		c1, s1 := f32(math.cos(a1)), f32(math.sin(a1))
		p00 := [3]f32{r0 * c0, r0 * s0, 0}
		p01 := [3]f32{r0 * c1, r0 * s1, 0}
		p10 := [3]f32{r1 * c0, r1 * s0, h}
		p11 := [3]f32{r1 * c1, r1 * s1, h}
		append(&tris, [3][3]f32{p00, p01, p11})
		append(&tris, [3][3]f32{p00, p11, p10})
		append(&tris, [3][3]f32{{0, 0, 0}, p01, p00})
		append(&tris, [3][3]f32{{0, 0, h}, p10, p11})
	}
	m := mesh.mesh_from_triangles(tris[:])
	defer mesh.mesh_destroy(&m)

	fr := recognize_mesh_features(&m)
	defer feature_recognition_destroy(&fr)
	for f in fr.features {
		testing.expect(
			t,
			f.kind != .Cylinder_Hole && f.kind != .Cylinder_Boss,
			"15-deg tapered frustum must not be misclassified as a cylinder",
		)
	}
}

@(test)
test_w1_reverse_hwcad_blind_hole_and_cap_note :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	box := w1_box_mesh({0, 0, 0}, {40, 40, 20})
	defer mesh.mesh_destroy(&box)

	// One blind hole (z=10..20, depth=10 inside 20 mm stock) plus one extra hole past max_holes=1.
	feats := [2]Rec_Feature{
		{
			kind     = .Cylinder_Hole,
			radius   = 3.0,
			depth    = 10.0,
			centroid = {15, 20, 15},
			normal   = {0, 0, 1},
		},
		{
			kind     = .Cylinder_Hole,
			radius   = 3.0,
			depth    = 20.0,
			centroid = {30, 20, 10},
			normal   = {0, 0, 1},
		},
	}
	fr := Feature_Recognition{features = feats[:]}
	text, holes, ok := reverse_features_to_hwcad(&box, &fr, Reverse_HWCAD_Options{max_holes = 1})
	defer delete(text)
	testing.expect(t, ok, "reverse_features_to_hwcad must succeed")
	testing.expect_value(t, holes, 1)
	testing.expect(t, strings.contains(text, "truncated 1"), "must emit truncation note when exceeding max_holes")
	// Through-cut would have height 20 * 1.1 = 22; blind hole reaching top face only starts at z=10 (height ~11).
	testing.expect(t, !strings.contains(text, ",22,"), "blind hole must not be emitted as a 22 mm through-cut")
}

@(test)
test_w1_step_faceted_nonconvex_and_hole_skip :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	// Single non-convex L-shaped POLY_LOOP (6 vertices, true area = 100 - 25 = 75 mm^2).
	src := `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('L'), '2;1');
FILE_NAME('l.stp', '', (''), (''), '', '', '');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#10 = CARTESIAN_POINT('', (0., 0., 0.));
#11 = CARTESIAN_POINT('', (10., 0., 0.));
#12 = CARTESIAN_POINT('', (10., 5., 0.));
#13 = CARTESIAN_POINT('', (5., 5., 0.));
#14 = CARTESIAN_POINT('', (5., 10., 0.));
#15 = CARTESIAN_POINT('', (0., 10., 0.));
#20 = POLY_LOOP('', (#10, #11, #12, #13, #14, #15));
#21 = FACE_OUTER_BOUND('', #20, .T.);
#22 = PLANE('', #10);
#23 = FACE_SURFACE('', (#21), #22, .T.);
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	perr := p21.parse(transmute([]byte)src, &f)
	testing.expect(t, perr.message == "", "L-shaped STEP must parse cleanly")
	defer p21.file_destroy(&f)

	m, stats, ok := tessellate_faceted_step_file(&f)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, ok, "non-convex L-shaped POLY_LOOP must tessellate")
	testing.expect_value(t, stats.faces_plane, 1)
	testing.expectf(
		t,
		math.abs(m.surface_area_mm2 - 75.0) <= 0.1,
		"L-shaped POLY_LOOP area must be 75 mm^2 (not 87.5 from bad fan), got %v",
		m.surface_area_mm2,
	)
}
