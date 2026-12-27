package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Synthetic + adversarial parity suite for the STEP Part-21 FACETED_BREP reader
//       (tessellate_faceted_step_file in step_faceted.odin): FACE_SURFACE / FACE_OUTER_BOUND /
//       POLY_LOOP / VERTEX_POINT / CARTESIAN_POINT walking, same_sense winding, unit scaling and
//       rejection of malformed input without panics, non-finite geometry or leaked allocations.
// Wiring: p21.parse (src/step_p21) -> tessellate_faceted_step_file -> mesh.mesh_from_triangles;
//         the AP242 writer round trip lives in step_roundtrip_test.odin / step_export_roundtrip_test.odin,
//         so this file only feeds hand-authored documents.

// Cube edge in millimetres for the synthetic fixture (10 mm => 1000 mm^3, 600 mm^2).
SFP_CUBE_MM :: 10.0

// Analytic expectations for the 10 mm cube.
SFP_CUBE_VOL_MM3 :: 1000.0
SFP_CUBE_AREA_MM2 :: 600.0
SFP_CUBE_TRIS :: 12

// Unit box in metres (SI_UNIT($,.METRE.)): 1 m^3 = 1e9 mm^3, 6 m^2 = 6e6 mm^2.
SFP_METRE_BOX_VOL_MM3 :: 1.0e9
SFP_METRE_BOX_AREA_MM2 :: 6.0e6
SFP_METRE_BOX_SPAN_MM :: 1000.0

// Regular pentagonal prism, circumradius 10 mm, height 10 mm.
//   volume = (5/2) R^2 sin(72 deg) * H   = 2377.641290737875 mm^3
//   area   = 2 * (5/2) R^2 sin(72 deg) + 5 * (2 R sin(36 deg)) * H = 1063.313510 mm^2
//   triangles = 2 caps * (5 - 2) + 5 sides * 2 = 16
SFP_PENTAGON_VOL_MM3 :: 2377.641290737875
SFP_PENTAGON_AREA_MM2 :: 1063.313510
SFP_PENTAGON_TRIS :: 16

// Relative tolerances. Coordinates are f32 facets, so an exact analytic match is only expected for
// axis-aligned fixtures; the rotated pentagon gets the full 0.1% budget.
SFP_VOL_TOL :: 1e-3
SFP_AREA_TOL :: 1e-3

// |got - want| / |want| <= tol, sign-aware (a flipped winding must fail, not pass by magnitude).
@(private = "file")
sfp_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, label: string) {
	if math.abs(want) <= 1e-12 {
		testing.expectf(t, math.abs(got) <= tol, "%s: got %.9f, want ~0", label, got)
		return
	}
	rel := math.abs(got / want - 1.0)
	testing.expectf(t, rel <= tol, "%s: got %.9f, want %.9f (rel err %.3e > %.3e)", label, got, want, rel, tol)
}

@(private = "file")
sfp_expect_vec3 :: proc(t: ^testing.T, got, want: [3]f32, tol: f64, label: string) {
	for k in 0 ..< 3 {
		testing.expectf(
			t,
			math.abs(f64(got[k]) - f64(want[k])) <= tol,
			"%s[%d]: got %v, want %v (tol %v)",
			label,
			k,
			got[k],
			want[k],
			tol,
		)
	}
}

// A rejected or empty document must yield zero geometry, never NaN/Inf bounds or metrics.
@(private = "file")
sfp_expect_finite :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, tag: string) {
	testing.expectf(
		t,
		!math.is_nan(m.volume_mm3) && !math.is_inf(m.volume_mm3, 0),
		"%s: non-finite volume %v",
		tag,
		m.volume_mm3,
	)
	testing.expectf(
		t,
		!math.is_nan(m.surface_area_mm2) && !math.is_inf(m.surface_area_mm2, 0),
		"%s: non-finite area %v",
		tag,
		m.surface_area_mm2,
	)
	for k in 0 ..< 3 {
		testing.expectf(
			t,
			!math.is_nan(m.bounds_min[k]) && !math.is_inf(m.bounds_min[k], 0),
			"%s: non-finite bounds_min[%d] = %v",
			tag,
			k,
			m.bounds_min[k],
		)
		testing.expectf(
			t,
			!math.is_nan(m.bounds_max[k]) && !math.is_inf(m.bounds_max[k], 0),
			"%s: non-finite bounds_max[%d] = %v",
			tag,
			k,
			m.bounds_max[k],
		)
	}
}

// Leak gate. Only ever called from the outer @(test), after every helper that owns resources
// (parsed File, Tri_Mesh) has returned and released them with the same allocator.
@(private = "file")
sfp_check_tracker :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"leaked %d allocation(s) across the FACETED_BREP parity case",
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"recorded %d free(s) with a mismatched allocator",
		len(tracker.bad_free_array),
	)
	mem.tracking_allocator_destroy(tracker)
}

// Parse `src` with `allocator` and run the FACETED_BREP tessellator. The returned mesh owns its
// arrays with `allocator`; the caller must mesh_destroy it (safe on a zero mesh).
@(private = "file")
sfp_tess :: proc(
	t: ^testing.T,
	src: string,
	allocator: type_of(context.allocator),
	tag: string,
) -> (
	m: mesh.Tri_Mesh,
	stats: STEP_Tess_Stats,
	ok: bool,
) {
	f: p21.File
	perr := p21.parse(transmute([]byte)src, &f, allocator)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed line %d: %s", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, {}, false
	}
	defer p21.file_destroy(&f)
	return tessellate_faceted_step_file(&f, allocator)
}

// Malformed input: parse must succeed (the documents are well-formed Part 21, only the topology is
// broken), the tessellator must reject the file cleanly, and the skip counter must match `want_skipped`.
@(private = "file")
sfp_expect_rejected :: proc(
	t: ^testing.T,
	allocator: type_of(context.allocator),
	src: string,
	tag: string,
	want_skipped: int,
) {
	m, stats, ok := sfp_tess(t, src, allocator, tag)
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, !ok, "%s: adversarial document must be rejected, not tessellated", tag)
	testing.expectf(t, m.tri_count == 0, "%s: rejected document must not fabricate triangles, got %d", tag, m.tri_count)
	testing.expectf(t, stats.faces_plane == 0, "%s: rejected document must emit no plane faces, got %d", tag, stats.faces_plane)
	testing.expectf(
		t,
		stats.faces_skipped == want_skipped,
		"%s: expected %d skipped face(s), got %d (of %d total)",
		tag,
		want_skipped,
		stats.faces_skipped,
		stats.faces_total,
	)
	sfp_expect_finite(t, &m, tag)
}

// ---------------------------------------------------------------------------
// Fixture documents
// ---------------------------------------------------------------------------

// 10 mm cube: 8 shared VERTEX_POINTs, 6 quad POLY_LOOPs (one per CLOSED_SHELL face) and a mix of
// `.T.`/`.F.` same_sense + bound orientations so that `flip = same_sense != bound_orientation`
// exercises all four combinations while every emitted triangle stays outward wound.
SFP_CUBE_MM_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('faceted brep cube'),'2;1');
FILE_NAME('sfp_cube_mm','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=CARTESIAN_POINT('c0',(0.,0.,0.));
#11=CARTESIAN_POINT('c1',(10.,0.,0.));
#12=CARTESIAN_POINT('c2',(10.,10.,0.));
#13=CARTESIAN_POINT('c3',(0.,10.,0.));
#14=CARTESIAN_POINT('c4',(0.,0.,10.));
#15=CARTESIAN_POINT('c5',(10.,0.,10.));
#16=CARTESIAN_POINT('c6',(10.,10.,10.));
#17=CARTESIAN_POINT('c7',(0.,10.,10.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#23=VERTEX_POINT('',#13);
#24=VERTEX_POINT('',#14);
#25=VERTEX_POINT('',#15);
#26=VERTEX_POINT('',#16);
#27=VERTEX_POINT('',#17);
#90=CARTESIAN_POINT('o',(0.,0.,0.));
#91=DIRECTION('n',(0.,0.,1.));
#92=DIRECTION('x',(1.,0.,0.));
#93=AXIS2_PLACEMENT_3D('',#90,#91,#92);
#94=PLANE('',#93);
#30=POLY_LOOP('bottom',(#20,#23,#22,#21));
#31=POLY_LOOP('top',(#24,#25,#26,#27));
#32=POLY_LOOP('front',(#24,#25,#21,#20));
#33=POLY_LOOP('back',(#22,#26,#27,#23));
#34=POLY_LOOP('left',(#20,#24,#27,#23));
#35=POLY_LOOP('right',(#21,#22,#26,#25));
#40=FACE_OUTER_BOUND('',#30,.T.);
#41=FACE_OUTER_BOUND('',#31,.F.);
#42=FACE_OUTER_BOUND('',#32,.F.);
#43=FACE_OUTER_BOUND('',#33,.T.);
#44=FACE_OUTER_BOUND('',#34,.T.);
#45=FACE_OUTER_BOUND('',#35,.F.);
#50=FACE_SURFACE('bottom',(#40),#94,.T.);
#51=FACE_SURFACE('top',(#41),#94,.F.);
#52=FACE_SURFACE('front',(#42),#94,.T.);
#53=FACE_SURFACE('back',(#43),#94,.F.);
#54=FACE_SURFACE('left',(#44),#94,.T.);
#55=FACE_SURFACE('right',(#45),#94,.F.);
#60=FACETED_BREP('sfp_cube_mm',#61);
#61=CLOSED_SHELL('',(#50,#51,#52,#53,#54,#55));
ENDSEC;
END-ISO-10303-21;
`

// The same cube authored in metres: SI_UNIT($,.METRE.) is the unprefixed base unit, i.e. a
// 1000 mm length scale, so the reader must widen the unit box to [0, 1000] mm.
SFP_CUBE_M_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('faceted brep metre cube'),'2;1');
FILE_NAME('sfp_cube_m','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));
#10=CARTESIAN_POINT('c0',(0.,0.,0.));
#11=CARTESIAN_POINT('c1',(1.,0.,0.));
#12=CARTESIAN_POINT('c2',(1.,1.,0.));
#13=CARTESIAN_POINT('c3',(0.,1.,0.));
#14=CARTESIAN_POINT('c4',(0.,0.,1.));
#15=CARTESIAN_POINT('c5',(1.,0.,1.));
#16=CARTESIAN_POINT('c6',(1.,1.,1.));
#17=CARTESIAN_POINT('c7',(0.,1.,1.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#23=VERTEX_POINT('',#13);
#24=VERTEX_POINT('',#14);
#25=VERTEX_POINT('',#15);
#26=VERTEX_POINT('',#16);
#27=VERTEX_POINT('',#17);
#30=POLY_LOOP('bottom',(#20,#23,#22,#21));
#31=POLY_LOOP('top',(#24,#25,#26,#27));
#32=POLY_LOOP('front',(#20,#21,#25,#24));
#33=POLY_LOOP('back',(#23,#27,#26,#22));
#34=POLY_LOOP('left',(#20,#24,#27,#23));
#35=POLY_LOOP('right',(#21,#22,#26,#25));
#40=FACE_OUTER_BOUND('',#30,.T.);
#41=FACE_OUTER_BOUND('',#31,.T.);
#42=FACE_OUTER_BOUND('',#32,.T.);
#43=FACE_OUTER_BOUND('',#33,.T.);
#44=FACE_OUTER_BOUND('',#34,.T.);
#45=FACE_OUTER_BOUND('',#35,.T.);
#50=FACE_SURFACE('bottom',(#40),$,.T.);
#51=FACE_SURFACE('top',(#41),$,.T.);
#52=FACE_SURFACE('front',(#42),$,.T.);
#53=FACE_SURFACE('back',(#43),$,.T.);
#54=FACE_SURFACE('left',(#44),$,.T.);
#55=FACE_SURFACE('right',(#45),$,.T.);
#60=FACETED_BREP('sfp_cube_m',#61);
#61=CLOSED_SHELL('',(#50,#51,#52,#53,#54,#55));
ENDSEC;
END-ISO-10303-21;
`

// Pentagonal prism (R = 10 mm, H = 10 mm): two convex 5-gon caps (fan-triangulated, 3 tris each)
// plus five quad side walls. Exercises the `n > 4` loop path and a rotated (non-axis-aligned) solid.
SFP_PENTAGON_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('faceted brep pentagon prism'),'2;1');
FILE_NAME('sfp_pentagon','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=CARTESIAN_POINT('b0',(0.,10.,0.));
#11=CARTESIAN_POINT('b1',(-9.510565,3.09017,0.));
#12=CARTESIAN_POINT('b2',(-5.877853,-8.09017,0.));
#13=CARTESIAN_POINT('b3',(5.877853,-8.09017,0.));
#14=CARTESIAN_POINT('b4',(9.510565,3.09017,0.));
#15=CARTESIAN_POINT('t0',(0.,10.,10.));
#16=CARTESIAN_POINT('t1',(-9.510565,3.09017,10.));
#17=CARTESIAN_POINT('t2',(-5.877853,-8.09017,10.));
#18=CARTESIAN_POINT('t3',(5.877853,-8.09017,10.));
#19=CARTESIAN_POINT('t4',(9.510565,3.09017,10.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#23=VERTEX_POINT('',#13);
#24=VERTEX_POINT('',#14);
#25=VERTEX_POINT('',#15);
#26=VERTEX_POINT('',#16);
#27=VERTEX_POINT('',#17);
#28=VERTEX_POINT('',#18);
#29=VERTEX_POINT('',#19);
#30=POLY_LOOP('bottom',(#24,#23,#22,#21,#20));
#31=POLY_LOOP('top',(#25,#26,#27,#28,#29));
#32=POLY_LOOP('side0',(#20,#21,#26,#25));
#33=POLY_LOOP('side1',(#21,#22,#27,#26));
#34=POLY_LOOP('side2',(#22,#23,#28,#27));
#35=POLY_LOOP('side3',(#23,#24,#29,#28));
#36=POLY_LOOP('side4',(#24,#20,#25,#29));
#40=FACE_OUTER_BOUND('',#30,.T.);
#41=FACE_OUTER_BOUND('',#31,.F.);
#42=FACE_OUTER_BOUND('',#32,.F.);
#43=FACE_OUTER_BOUND('',#33,.T.);
#44=FACE_OUTER_BOUND('',#34,.T.);
#45=FACE_OUTER_BOUND('',#35,.T.);
#46=FACE_OUTER_BOUND('',#36,.T.);
#50=FACE_SURFACE('bottom',(#40),$,.T.);
#51=FACE_SURFACE('top',(#41),$,.F.);
#52=FACE_SURFACE('side0',(#42),$,.F.);
#53=FACE_SURFACE('side1',(#43),$,.T.);
#54=FACE_SURFACE('side2',(#44),$,.T.);
#55=FACE_SURFACE('side3',(#45),$,.T.);
#56=FACE_SURFACE('side4',(#46),$,.T.);
#60=FACETED_BREP('sfp_pentagon',#61);
#61=CLOSED_SHELL('',(#50,#51,#52,#53,#54,#55,#56));
ENDSEC;
END-ISO-10303-21;
`

// One 10x10 mm quad lying in the z = 10 mm plane, authored twice with an identical loop and only
// `same_sense` flipped. The quad avoids the origin so its triangles have a well-defined normal
// (0, 0, +1); the flipped reading must emit the mirrored winding (0, 0, -1) at identical area.
SFP_FLIP_FORWARD_STEP :: `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=CARTESIAN_POINT('q0',(0.,0.,10.));
#11=CARTESIAN_POINT('q1',(10.,0.,10.));
#12=CARTESIAN_POINT('q2',(10.,10.,10.));
#13=CARTESIAN_POINT('q3',(0.,10.,10.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#23=VERTEX_POINT('',#13);
#30=POLY_LOOP('quad',(#20,#21,#22,#23));
#40=FACE_OUTER_BOUND('',#30,.T.);
#50=FACE_SURFACE('quad',(#40),$,.T.);
ENDSEC;
END-ISO-10303-21;
`

SFP_FLIP_REVERSED_STEP :: `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=CARTESIAN_POINT('q0',(0.,0.,10.));
#11=CARTESIAN_POINT('q1',(10.,0.,10.));
#12=CARTESIAN_POINT('q2',(10.,10.,10.));
#13=CARTESIAN_POINT('q3',(0.,10.,10.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#23=VERTEX_POINT('',#13);
#30=POLY_LOOP('quad',(#20,#21,#22,#23));
#40=FACE_OUTER_BOUND('',#30,.T.);
#50=FACE_SURFACE('quad',(#40),$,.F.);
ENDSEC;
END-ISO-10303-21;
`

// A geometry-free Part 21 document: real STEP entities, but no FACETED_BREP, no FACE_SURFACE and no
// POLY_LOOP. The reader must report "nothing to do" instead of inventing facets.
SFP_NON_FACETED_STEP :: `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('analytic solid only'),'2;1');
FILE_NAME('sfp_non_faceted','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=CARTESIAN_POINT('p',(0.,0.,0.));
#11=DIRECTION('',(0.,0.,1.));
#12=DIRECTION('',(1.,0.,0.));
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);
#20=PLANE('',#13);
#30=ADVANCED_FACE('',(),#20,.T.);
#40=CLOSED_SHELL('',(#30));
#50=MANIFOLD_SOLID_BREP('block',#40);
ENDSEC;
END-ISO-10303-21;
`

// Header-only document: not even one entity in the DATA section.
SFP_EMPTY_STEP :: `ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
ENDSEC;
END-ISO-10303-21;
`

// ---------------------------------------------------------------------------
// Bodies (every `defer` that owns a resource lives here, so the outer @(test) may check the
// tracking allocator as soon as the body returns)
// ---------------------------------------------------------------------------

@(private = "file")
sfp_run_quad_cube :: proc(t: ^testing.T, allocator: type_of(context.allocator)) {
	m, stats, ok := sfp_tess(t, SFP_CUBE_MM_STEP, allocator, "mm cube")
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, ok, "mm cube: FACETED_BREP cube must tessellate")
	testing.expectf(t, stats.faces_total == 6, "mm cube: expected 6 FACE_SURFACE records, got %d", stats.faces_total)
	testing.expectf(t, stats.faces_skipped == 0, "mm cube: expected 0 skipped faces, got %d", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 6, "mm cube: expected 6 plane faces, got %d", stats.faces_plane)
	testing.expectf(t, m.tri_count == SFP_CUBE_TRIS, "mm cube: expected %d triangles, got %d", SFP_CUBE_TRIS, m.tri_count)

	// Positive signed volume proves the per-face winding (including the `.F.` same_sense faces) is
	// outward, not merely equal in magnitude.
	testing.expectf(t, m.volume_mm3 > 0, "mm cube: signed volume must be positive, got %.6f", m.volume_mm3)
	sfp_expect_rel(t, m.volume_mm3, SFP_CUBE_VOL_MM3, SFP_VOL_TOL, "mm cube volume")
	sfp_expect_rel(t, m.surface_area_mm2, SFP_CUBE_AREA_MM2, SFP_AREA_TOL, "mm cube area")

	sfp_expect_vec3(t, m.bounds_min, {0, 0, 0}, 1e-4, "mm cube bounds_min")
	sfp_expect_vec3(t, m.bounds_max, {SFP_CUBE_MM, SFP_CUBE_MM, SFP_CUBE_MM}, 1e-4, "mm cube bounds_max")
	sfp_expect_finite(t, &m, "mm cube")
}

@(private = "file")
sfp_run_pentagon_prism :: proc(t: ^testing.T, allocator: type_of(context.allocator)) {
	m, stats, ok := sfp_tess(t, SFP_PENTAGON_STEP, allocator, "pentagon prism")
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, ok, "pentagon prism: must tessellate")
	testing.expectf(t, stats.faces_total == 7, "pentagon prism: expected 7 faces, got %d", stats.faces_total)
	testing.expectf(t, stats.faces_skipped == 0, "pentagon prism: expected 0 skipped faces, got %d", stats.faces_skipped)
	testing.expectf(
		t,
		m.tri_count == SFP_PENTAGON_TRIS,
		"pentagon prism: expected %d triangles (2 caps * 3 + 5 sides * 2), got %d",
		SFP_PENTAGON_TRIS,
		m.tri_count,
	)

	testing.expectf(t, m.volume_mm3 > 0, "pentagon prism: signed volume must be positive, got %.6f", m.volume_mm3)
	sfp_expect_rel(t, m.volume_mm3, SFP_PENTAGON_VOL_MM3, SFP_VOL_TOL, "pentagon prism volume")
	sfp_expect_rel(t, m.surface_area_mm2, SFP_PENTAGON_AREA_MM2, SFP_AREA_TOL, "pentagon prism area")

	sfp_expect_vec3(t, m.bounds_min, {-9.510565, -8.09017, 0}, 1e-3, "pentagon prism bounds_min")
	sfp_expect_vec3(t, m.bounds_max, {9.510565, 10, 10}, 1e-3, "pentagon prism bounds_max")
	sfp_expect_finite(t, &m, "pentagon prism")
}

@(private = "file")
sfp_run_metre_box :: proc(t: ^testing.T, allocator: type_of(context.allocator)) {
	m, stats, ok := sfp_tess(t, SFP_CUBE_M_STEP, allocator, "metre box")
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, ok, "metre box: FACETED_BREP unit box must tessellate")
	testing.expectf(t, stats.faces_skipped == 0, "metre box: expected 0 skipped faces, got %d", stats.faces_skipped)
	testing.expectf(t, m.tri_count == SFP_CUBE_TRIS, "metre box: expected %d triangles, got %d", SFP_CUBE_TRIS, m.tri_count)

	// SI_UNIT($,.METRE.) is the unprefixed base unit: every coordinate is scaled by 1000 mm/m.
	sfp_expect_vec3(t, m.bounds_min, {0, 0, 0}, 1e-3, "metre box bounds_min")
	sfp_expect_vec3(
		t,
		m.bounds_max,
		{SFP_METRE_BOX_SPAN_MM, SFP_METRE_BOX_SPAN_MM, SFP_METRE_BOX_SPAN_MM},
		1e-3,
		"metre box bounds_max",
	)
	testing.expectf(t, m.volume_mm3 > 0, "metre box: signed volume must be positive, got %.6f", m.volume_mm3)
	sfp_expect_rel(t, m.volume_mm3, SFP_METRE_BOX_VOL_MM3, SFP_VOL_TOL, "metre box volume")
	sfp_expect_rel(t, m.surface_area_mm2, SFP_METRE_BOX_AREA_MM2, SFP_AREA_TOL, "metre box area")
	sfp_expect_finite(t, &m, "metre box")
}

@(private = "file")
sfp_run_flip_pair :: proc(t: ^testing.T, allocator: type_of(context.allocator)) {
	m_fwd, fwd_stats, fwd_ok := sfp_tess(t, SFP_FLIP_FORWARD_STEP, allocator, "flip forward")
	defer mesh.mesh_destroy(&m_fwd)
	m_rev, rev_stats, rev_ok := sfp_tess(t, SFP_FLIP_REVERSED_STEP, allocator, "flip reversed")
	defer mesh.mesh_destroy(&m_rev)

	testing.expectf(t, fwd_ok, "flip forward: same_sense .T. quad must tessellate")
	testing.expectf(t, rev_ok, "flip reversed: same_sense .F. quad must tessellate")
	testing.expectf(t, fwd_stats.faces_skipped == 0, "flip forward: expected 0 skipped faces, got %d", fwd_stats.faces_skipped)
	testing.expectf(t, rev_stats.faces_skipped == 0, "flip reversed: expected 0 skipped faces, got %d", rev_stats.faces_skipped)
	testing.expectf(t, m_fwd.tri_count == 2, "flip forward: quad must fan into 2 triangles, got %d", m_fwd.tri_count)
	testing.expectf(t, m_rev.tri_count == 2, "flip reversed: quad must fan into 2 triangles, got %d", m_rev.tri_count)

	// A planar open quad encloses no volume (the tetrahedron origin is one of its own vertices, hence
	// in its plane), so the winding is checked directly through the emitted triangle normals: the
	// `same_sense = .T.` face must point at +z and the `.F.` face at -z, with identical area.
	for i in 0 ..< m_fwd.tri_count {
		testing.expectf(t, m_fwd.nz[i] > 0.99, "flip forward: triangle %d normal must point +z, got nz %.6f", i, m_fwd.nz[i])
		testing.expectf(t, math.abs(m_fwd.nx[i]) < 1e-5 && math.abs(m_fwd.ny[i]) < 1e-5, "flip forward: triangle %d normal must be exactly +z, got (%v, %v)", i, m_fwd.nx[i], m_fwd.ny[i])
	}
	for i in 0 ..< m_rev.tri_count {
		testing.expectf(t, m_rev.nz[i] < -0.99, "flip reversed: triangle %d normal must point -z, got nz %.6f", i, m_rev.nz[i])
		testing.expectf(t, math.abs(m_rev.nx[i]) < 1e-5 && math.abs(m_rev.ny[i]) < 1e-5, "flip reversed: triangle %d normal must be exactly -z, got (%v, %v)", i, m_rev.nx[i], m_rev.ny[i])
	}
	sfp_expect_rel(t, m_fwd.surface_area_mm2, 100.0, SFP_AREA_TOL, "flip forward area")
	sfp_expect_rel(t, m_rev.surface_area_mm2, 100.0, SFP_AREA_TOL, "flip reversed area")
	sfp_expect_rel(t, m_fwd.surface_area_mm2, m_rev.surface_area_mm2, 1e-9, "flip area parity")
	sfp_expect_vec3(t, m_fwd.bounds_min, m_rev.bounds_min, 0.0, "flip bounds_min parity")
	sfp_expect_vec3(t, m_fwd.bounds_max, m_rev.bounds_max, 0.0, "flip bounds_max parity")
	sfp_expect_finite(t, &m_fwd, "flip forward")
	sfp_expect_finite(t, &m_rev, "flip reversed")
}

@(private = "file")
sfp_run_adversarial :: proc(t: ^testing.T, allocator: type_of(context.allocator)) {
	// (a) POLY_LOOP whose third VERTEX_POINT id does not exist in the file.
	sfp_expect_rejected(
		t,
		allocator,
		`ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=CARTESIAN_POINT('c0',(0.,0.,0.));
#11=CARTESIAN_POINT('c1',(10.,0.,0.));
#12=CARTESIAN_POINT('c2',(0.,10.,0.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#30=POLY_LOOP('missing_ref',(#20,#21,#999));
#40=FACE_OUTER_BOUND('',#30,.T.);
#50=FACE_SURFACE('missing_ref',(#40),$,.T.);
#60=FACETED_BREP('sfp_missing_ref',#61);
#61=CLOSED_SHELL('',(#50));
ENDSEC;
END-ISO-10303-21;
`,
		"missing VERTEX_POINT ref",
		1,
	)

	// (b) POLY_LOOP with fewer than 3 points: no polygon exists, so the face must be skipped.
	sfp_expect_rejected(
		t,
		allocator,
		`ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#10=CARTESIAN_POINT('c0',(0.,0.,0.));
#11=CARTESIAN_POINT('c1',(10.,0.,0.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#30=POLY_LOOP('two_points',(#20,#21));
#40=FACE_OUTER_BOUND('',#30,.T.);
#50=FACE_SURFACE('two_points',(#40),$,.T.);
ENDSEC;
END-ISO-10303-21;
`,
		"two-point POLY_LOOP",
		1,
	)

	// (c) FACETED_BREP over an empty CLOSED_SHELL: structurally valid, geometrically empty.
	sfp_expect_rejected(
		t,
		allocator,
		`ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#60=FACETED_BREP('sfp_empty_shell',#61);
#61=CLOSED_SHELL('',());
ENDSEC;
END-ISO-10303-21;
`,
		"empty CLOSED_SHELL",
		0,
	)

	// (d) Degenerate (collinear) loop: zero Newell normal, zero-area triangles must be dropped.
	sfp_expect_rejected(
		t,
		allocator,
		`ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#10=CARTESIAN_POINT('c0',(0.,0.,0.));
#11=CARTESIAN_POINT('c1',(10.,0.,0.));
#12=CARTESIAN_POINT('c2',(20.,0.,0.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#30=POLY_LOOP('collinear',(#20,#21,#22));
#40=FACE_OUTER_BOUND('',#30,.T.);
#50=FACE_SURFACE('collinear',(#40),$,.F.);
ENDSEC;
END-ISO-10303-21;
`,
		"zero-area collinear loop",
		1,
	)

	// (e) Standalone POLY_LOOP (no FACE_SURFACE wrapper) with too few points: the fallback pass must
	// reject it too, not rescue it.
	sfp_expect_rejected(
		t,
		allocator,
		`ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#10=CARTESIAN_POINT('c0',(0.,0.,0.));
#11=CARTESIAN_POINT('c1',(10.,0.,0.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#30=POLY_LOOP('standalone_two',(#20,#21));
ENDSEC;
END-ISO-10303-21;
`,
		"standalone two-point POLY_LOOP",
		1,
	)

	// (f) Coordinate that overflows f32 (1e39 -> +Inf): the point resolver must reject the face
	// rather than emit infinite vertices.
	sfp_expect_rejected(
		t,
		allocator,
		`ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#10=CARTESIAN_POINT('c0',(1.E39,0.,0.));
#11=CARTESIAN_POINT('c1',(10.,0.,0.));
#12=CARTESIAN_POINT('c2',(0.,10.,0.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#30=POLY_LOOP('overflow',(#20,#21,#22));
#40=FACE_OUTER_BOUND('',#30,.T.);
#50=FACE_SURFACE('overflow',(#40),$,.T.);
ENDSEC;
END-ISO-10303-21;
`,
		"f32-overflow coordinate",
		1,
	)

	// (g) VERTEX_POINT whose second argument is not a reference: schema-invalid, must not be resolved
	// by falling back to the parent entity.
	sfp_expect_rejected(
		t,
		allocator,
		`ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#10=CARTESIAN_POINT('c1',(10.,0.,0.));
#11=CARTESIAN_POINT('c2',(0.,10.,0.));
#20=VERTEX_POINT('',(0.,0.,0.));
#21=VERTEX_POINT('',#10);
#22=VERTEX_POINT('',#11);
#30=POLY_LOOP('bad_vertex',(#20,#21,#22));
#40=FACE_OUTER_BOUND('',#30,.T.);
#50=FACE_SURFACE('bad_vertex',(#40),$,.T.);
ENDSEC;
END-ISO-10303-21;
`,
		"VERTEX_POINT with inline point args",
		1,
	)

	// (h) Point whose coordinate list is short (2 of 3 components) must be rejected, not zero-filled.
	sfp_expect_rejected(
		t,
		allocator,
		`ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#10=CARTESIAN_POINT('c0',(0.,0.));
#11=CARTESIAN_POINT('c1',(10.,0.,0.));
#12=CARTESIAN_POINT('c2',(0.,10.,0.));
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#30=POLY_LOOP('short_point',(#20,#21,#22));
#40=FACE_OUTER_BOUND('',#30,.T.);
#50=FACE_SURFACE('short_point',(#40),$,.T.);
ENDSEC;
END-ISO-10303-21;
`,
		"two-component CARTESIAN_POINT",
		1,
	)
}

@(private = "file")
sfp_run_passthrough :: proc(t: ^testing.T, allocator: type_of(context.allocator)) {
	// Non-faceted AP242 solid: nothing for this reader to do.
	m_an, an_stats, an_ok := sfp_tess(t, SFP_NON_FACETED_STEP, allocator, "non-faceted")
	defer mesh.mesh_destroy(&m_an)

	testing.expectf(t, !an_ok, "non-faceted: document without FACETED_BREP must not tessellate")
	testing.expectf(t, m_an.tri_count == 0, "non-faceted: must not fabricate geometry, got %d triangles", m_an.tri_count)
	testing.expectf(t, an_stats.faces_total == 0, "non-faceted: expected 0 candidate faces, got %d", an_stats.faces_total)
	testing.expectf(t, an_stats.faces_plane == 0, "non-faceted: expected 0 plane faces, got %d", an_stats.faces_plane)
	testing.expectf(t, an_stats.faces_skipped == 0, "non-faceted: expected 0 skipped faces, got %d", an_stats.faces_skipped)
	sfp_expect_finite(t, &m_an, "non-faceted")

	// Entity-free document: `len(f.entities) == 0` short-circuits before any traversal.
	m_empty, empty_stats, empty_ok := sfp_tess(t, SFP_EMPTY_STEP, allocator, "empty document")
	defer mesh.mesh_destroy(&m_empty)

	testing.expectf(t, !empty_ok, "empty document: header-only Part 21 file must not tessellate")
	testing.expectf(t, m_empty.tri_count == 0, "empty document: must not fabricate geometry, got %d triangles", m_empty.tri_count)
	testing.expectf(t, empty_stats.faces_total == 0, "empty document: expected 0 candidate faces, got %d", empty_stats.faces_total)
	testing.expectf(t, empty_stats.faces_skipped == 0, "empty document: expected 0 skipped faces, got %d", empty_stats.faces_skipped)
	sfp_expect_finite(t, &m_empty, "empty document")
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

// Six quad POLY_LOOP faces (mixed `.T.`/`.F.` same_sense and bound orientations) plus the pentagon
// cap path: exact +1000 mm^3 / 600 mm^2 for the cube and analytic parity for the prism.
@(test)
test_sfp_faceted_quad_and_pentagon_cube :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)

	sfp_run_quad_cube(t, mem.tracking_allocator(&tracker))
	sfp_run_pentagon_prism(t, mem.tracking_allocator(&tracker))

	sfp_check_tracker(t, &tracker)
}

// SI_UNIT($,.METRE.) => 1000 mm length scale, so a 1 m cube must come back at [0, 1000] mm and 1e9 mm^3.
@(test)
test_sfp_faceted_unit_scale_metre :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)

	sfp_run_metre_box(t, mem.tracking_allocator(&tracker))

	sfp_check_tracker(t, &tracker)
}

// Adversarial topology (missing refs, short loops, empty shell, degenerate face, overflow, bad
// VERTEX_POINT) must be rejected cleanly, and same_sense flipping must negate the winding.
@(test)
test_sfp_faceted_flipped_sense_and_missing_refs :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)

	sfp_run_flip_pair(t, mem.tracking_allocator(&tracker))
	sfp_run_adversarial(t, mem.tracking_allocator(&tracker))

	sfp_check_tracker(t, &tracker)
}

// A document with no FACETED_BREP (or no entities at all) must return cleanly with zero geometry
// and zero leaks instead of falling back to invented facets.
@(test)
test_sfp_faceted_empty_and_non_faceted_passthrough :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)

	sfp_run_passthrough(t, mem.tracking_allocator(&tracker))

	sfp_check_tracker(t, &tracker)
}
