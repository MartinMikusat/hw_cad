package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: CAD-acid-style geometry and topology acceptance suite: exact closed-form analytics,
//       topology invariants, multi-feature CSG compositions, and zero-leak ownership tracking.
// Wiring: Exercises primitives.odin, csg.odin, patterns.odin, thread.odin, sweep_loft.odin,
//         shell.odin and eval_doc.odin against mesh.compute_mass_properties, mesh.bvh_interference,
//         mesh.mesh_analyze_topology and a mem.Tracking_Allocator.

// Relative error against a closed-form target; zero targets degrade to an absolute difference.
acid_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0 {
		return math.abs(got)
	}
	return math.abs(got - want) / math.abs(want)
}

// Tessellate a box into a watertight Tri_Mesh and hand back the recorded ir.Feature_Id.
acid_tess_box :: proc(
	doc: ^ir.Document,
	label: string,
	sx, sy, sz: f64,
	origin: [3]f64,
	chordal_mm: f64,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	s, serr := make_box(doc, label, sx, sy, sz, origin)
	if serr.kind != .None {
		return {}, 0, serr
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, chordal_mm), s.feature_id, {}
}

// Tessellate a cylinder (axis +Z, base at `origin`) into a watertight Tri_Mesh.
acid_tess_cylinder :: proc(
	doc: ^ir.Document,
	label: string,
	radius, height: f64,
	origin: [3]f64,
	chordal_mm: f64,
) -> (m: mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) {
	s, serr := make_cylinder(doc, label, radius, height, origin)
	if serr.kind != .None {
		return {}, 0, serr
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, chordal_mm), s.feature_id, {}
}

// Unit-agnostic assertion helper: reports the offending value on failure.
acid_expect_rel :: proc(t: ^testing.T, got, want, rel_tol: f64, what: string) {
	rel := acid_rel_err(got, want)
	testing.expectf(t, rel <= rel_tol, "%s: got %.9f expected %.9f (rel err %.3e > %.3e)", what, got, want, rel, rel_tol)
}

// 1. Every analytic primitive must match its closed-form volume/area AND tessellate watertight
//    with a signed mesh volume inside the chordal-error envelope.
@(test)
test_acid_primitives_exact_analytics :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "acid_primitives")
	defer ir.document_destroy(&doc)

	// Box 40 x 20 x 10: the only primitive with an exact polygonal tessellation.
	box, box_err := make_box(&doc, "acid_box", 40, 20, 10)
	defer solid_destroy(&box)
	testing.expect_value(t, box_err.kind, ir.Error_Kind.None)
	box_mp := solid_analytic_mass_props(&box)
	testing.expect_value(t, box_mp.euler_chi, 2)
	acid_expect_rel(t, box_mp.volume_mm3, 40.0 * 20.0 * 10.0, 1e-9, "box analytic volume")
	acid_expect_rel(t, box_mp.surface_area_mm2, 2.0 * (40.0 * 20.0 + 20.0 * 10.0 + 10.0 * 40.0), 1e-9, "box analytic area")
	box_m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&box_m)
	testing.expect(t, box_m.watertight, "box tessellation must be watertight")
	acid_expect_rel(t, box_m.volume_mm3, box_mp.volume_mm3, 1e-4, "box tessellated volume")

	// Cylinder r=10 h=25.
	cyl, cyl_err := make_cylinder(&doc, "acid_cylinder", 10, 25)
	defer solid_destroy(&cyl)
	testing.expect_value(t, cyl_err.kind, ir.Error_Kind.None)
	cyl_mp := solid_analytic_mass_props(&cyl)
	testing.expect_value(t, cyl_mp.euler_chi, 2)
	acid_expect_rel(t, cyl_mp.volume_mm3, math.PI * 10.0 * 10.0 * 25.0, 1e-9, "cylinder analytic volume")
	acid_expect_rel(t, cyl_mp.surface_area_mm2, 2.0 * math.PI * 10.0 * (10.0 + 25.0), 1e-9, "cylinder analytic area")
	cyl_m := solid_tessellate(&cyl, 0.02)
	defer mesh.mesh_destroy(&cyl_m)
	testing.expect(t, cyl_m.watertight, "cylinder tessellation must be watertight")
	testing.expect(t, cyl_m.volume_mm3 > 0, "cylinder tessellation must be outward wound")
	acid_expect_rel(t, cyl_m.volume_mm3, cyl_mp.volume_mm3, 0.005, "cylinder tessellated volume")
	// Two fans plus the side wall weld into one closed genus-0 surface: chi = 2 - 2*0.
	testing.expect_value(t, mesh.mesh_analyze_topology(&cyl_m).euler_chi, 2)

	// Cone frustum rb=10 rt=4 h=15.
	cone, cone_err := make_cone(&doc, "acid_cone", 10, 4, 15)
	defer solid_destroy(&cone)
	testing.expect_value(t, cone_err.kind, ir.Error_Kind.None)
	cone_mp := solid_analytic_mass_props(&cone)
	cone_denom := 10.0 * 10.0 + 10.0 * 4.0 + 4.0 * 4.0
	cone_slant := math.sqrt((10.0 - 4.0) * (10.0 - 4.0) + 15.0 * 15.0)
	acid_expect_rel(t, cone_mp.volume_mm3, (math.PI * 15.0 / 3.0) * cone_denom, 1e-9, "cone analytic volume")
	acid_expect_rel(t, cone_mp.surface_area_mm2, math.PI * (100.0 + 16.0 + 14.0 * cone_slant), 1e-9, "cone analytic area")
	cone_m := solid_tessellate(&cone, 0.02)
	defer mesh.mesh_destroy(&cone_m)
	testing.expect(t, cone_m.watertight, "cone tessellation must be watertight")
	testing.expect(t, cone_m.volume_mm3 > 0, "cone tessellation must be outward wound")
	acid_expect_rel(t, cone_m.volume_mm3, cone_mp.volume_mm3, 0.005, "cone tessellated volume")
	testing.expect_value(t, mesh.mesh_analyze_topology(&cone_m).euler_chi, 2)

	// Sphere r=12.
	sph, sph_err := make_sphere(&doc, "acid_sphere", 12)
	defer solid_destroy(&sph)
	testing.expect_value(t, sph_err.kind, ir.Error_Kind.None)
	sph_mp := solid_analytic_mass_props(&sph)
	testing.expect_value(t, sph_mp.euler_chi, 2)
	acid_expect_rel(t, sph_mp.volume_mm3, (4.0 / 3.0) * math.PI * 12.0 * 12.0 * 12.0, 1e-9, "sphere analytic volume")
	acid_expect_rel(t, sph_mp.surface_area_mm2, 4.0 * math.PI * 144.0, 1e-9, "sphere analytic area")
	sph_m := solid_tessellate(&sph, 0.02)
	defer mesh.mesh_destroy(&sph_m)
	testing.expect(t, sph_m.watertight, "sphere tessellation must be watertight")
	acid_expect_rel(t, sph_m.volume_mm3, sph_mp.volume_mm3, 0.01, "sphere tessellated volume")
	// Stack ring fans collapse onto the two poles, so the ball stays one genus-0 surface.
	testing.expect_value(t, mesh.mesh_analyze_topology(&sph_m).euler_chi, 2)

	// Torus R=20 r=5.
	tor, tor_err := make_torus(&doc, "acid_torus", 20, 5)
	defer solid_destroy(&tor)
	testing.expect_value(t, tor_err.kind, ir.Error_Kind.None)
	tor_mp := solid_analytic_mass_props(&tor)
	acid_expect_rel(t, tor_mp.volume_mm3, 2.0 * math.PI * math.PI * 20.0 * 5.0 * 5.0, 1e-9, "torus analytic volume")
	acid_expect_rel(t, tor_mp.surface_area_mm2, 4.0 * math.PI * math.PI * 20.0 * 5.0, 1e-9, "torus analytic area")
	tor_m := solid_tessellate(&tor, 0.02)
	defer mesh.mesh_destroy(&tor_m)
	testing.expect(t, tor_m.watertight, "torus tessellation must be watertight")
	acid_expect_rel(t, tor_m.volume_mm3, tor_mp.volume_mm3, 0.015, "torus tessellated volume")
	// Doubly periodic tube grid: genus 1, so V - E + F = 2 - 2*1 = 0.
	testing.expect_value(t, mesh.mesh_analyze_topology(&tor_m).euler_chi, 0)

	// Provenance: exactly one body record plus every face record per primitive.
	// box 7 (body + 6 faces) + cylinder 4 (body + 2 caps + side wall) + cone 2 +
	// sphere 2 + torus 2 = 17.
	testing.expect_value(t, len(doc.features), 5)
	testing.expect_value(t, len(doc.provenance), 17)
}

// 2. Multi-feature CSG: a drilled mounting block (center bore + two corner holes) must stay
//    watertight, land within 0.5% of the exact removed volume at every stage, and keep its
//    solid centroid.
@(test)
test_acid_csg_drilled_mounting_block :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "acid_drilled_block")
	defer ir.document_destroy(&doc)

	// Test at chordal tolerance 0.05 mm (matches default hw_cad tolerance).
	CHORDAL :: 0.05
	block, block_fid, block_err := acid_tess_box(&doc, "acid_plate", 40, 30, 10, {0, 0, 0}, CHORDAL)
	defer mesh.mesh_destroy(&block)
	testing.expect_value(t, block_err.kind, ir.Error_Kind.None)

	// Centered Ø10 mm through-bore, z = -2 .. 12 so it clears both faces.
	bore, bore_fid, bore_err := acid_tess_cylinder(&doc, "acid_bore", 5, 14, {20, 15, -2}, CHORDAL)
	defer mesh.mesh_destroy(&bore)
	testing.expect_value(t, bore_err.kind, ir.Error_Kind.None)

	drilled, drill_fid, drill_err := csg_boolean_with_provenance(
		&doc, "acid_drill_bore", &block, &bore, .Subtract, []ir.Feature_Id{block_fid, bore_fid},
	)
	defer mesh.mesh_destroy(&drilled)
	testing.expect_value(t, drill_err.kind, ir.Error_Kind.None)
	testing.expect(t, drill_fid != 0, "boolean subtract must record a feature")

	// Two corner Ø4 mm mounting holes, point-symmetric about (20, 15) so the centroid survives.
	// Note: extended z = -2 .. 12 to clear top/bottom faces (exact coplanar flush CSG logged in TODO.md).
	corner_a, _, corner_a_err := acid_tess_cylinder(&doc, "acid_hole_a", 2, 14, {6, 6, -2}, CHORDAL)
	defer mesh.mesh_destroy(&corner_a)
	testing.expect_value(t, corner_a_err.kind, ir.Error_Kind.None)
	step_a, _, step_a_err := csg_boolean_with_provenance(&doc, "acid_drill_a", &drilled, &corner_a, .Subtract)
	defer mesh.mesh_destroy(&step_a)
	testing.expectf(t, step_a_err.kind == .None, "step_a err: %v %s (drilled tris=%d wt=%v)", step_a_err.kind, step_a_err.message, drilled.tri_count, drilled.watertight)

	corner_b, _, corner_b_err := acid_tess_cylinder(&doc, "acid_hole_b", 2, 14, {34, 24, -2}, CHORDAL)
	defer mesh.mesh_destroy(&corner_b)
	testing.expect_value(t, corner_b_err.kind, ir.Error_Kind.None)
	final, _, final_err := csg_boolean_with_provenance(&doc, "acid_drill_b", &step_a, &corner_b, .Subtract)
	defer mesh.mesh_destroy(&final)
	testing.expect_value(t, final_err.kind, ir.Error_Kind.None)

	testing.expect(t, final.watertight, "drilled block must be watertight")
	testing.expect(t, final.volume_mm3 > 0, "drilled block must stay outward wound")

	// Exact closed form for EVERY boolean stage, each hole running the full 10 mm thickness:
	//   drilled = 40*30*10 - pi*5^2*10                 = 12000 - pi*25*10
	//   step_a  = drilled  - pi*2^2*10                 = 12000 - pi*29*10
	//   final   = step_a   - pi*2^2*10                 = 12000 - pi*33*10
	// The bores are inscribed polygonal prisms (chordal 0.05 -> 23 and 15 segments), which can
	// only shave a little extra material off the wall, i.e. ~0.08 % / 0.16 % of the stage
	// total - an order of magnitude inside the 0.5 % envelope.
	plate := 40.0 * 30.0 * 10.0
	exact_drilled := plate - math.PI * 5.0 * 5.0 * 10.0
	exact_step := plate - math.PI * 29.0 * 10.0
	exact_final := plate - math.PI * 33.0 * 10.0
	acid_expect_rel(t, drilled.volume_mm3, exact_drilled, 0.005, "drilled volume (12000 - pi*25*10)")
	acid_expect_rel(t, step_a.volume_mm3, exact_step, 0.005, "step_a volume (12000 - pi*29*10)")
	acid_expect_rel(t, final.volume_mm3, exact_final, 0.005, "final volume (12000 - pi*33*10)")

	// Three through-holes -> genus 3 -> chi = 2 - 2*3 = -4, with no cracks, T-junctions or
	// collapsed slivers anywhere in the welded boolean result.
	final_topo := mesh.mesh_analyze_topology(&final)
	testing.expect_value(t, final_topo.components, 1)
	testing.expect_value(t, final_topo.boundary_edges, 0)
	testing.expect_value(t, final_topo.non_manifold_edges, 0)
	testing.expect_value(t, final_topo.degenerate_tris, 0)
	testing.expect_value(t, final_topo.euler_chi, -4)
	testing.expect(t, final_topo.is_closed_manifold, "3-hole drilled block must be a closed manifold")

	// Center of mass must land on the geometric mid-plane; the hole pattern is symmetric
	// about (20, 15) and every bore is a prism, so all three coordinates are exact.
	mp := mesh.compute_mass_properties(&final)
	testing.expect(t, mp.valid, "drilled block mass properties must be valid")
	want_com := [3]f64{20.0, 15.0, 5.0}
	for v, i in mp.centroid_mm {
		testing.expectf(t, math.abs(v - want_com[i]) <= 0.05,
			"centroid[%d] = %.6f, expected %.6f (+-0.05 mm)", i, v, want_com[i])
	}
	testing.expectf(t, math.abs(mp.centroid_mm[2] - 5.0) <= 0.05,
		"centroid z = %.6f, expected 5.0 (+-0.05 mm)", mp.centroid_mm[2])
	acid_expect_rel(t, mp.volume_mm3, final.volume_mm3, 1e-6, "drilled mesh/analytic volume parity")
}

// 3. Set algebra identity: vol(A u B) + vol(A n B) == vol(A) + vol(B) for overlapping boxes.
@(test)
test_acid_csg_union_intersect_identities :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "acid_boolean_identities")
	defer ir.document_destroy(&doc)

	a, _, a_err := acid_tess_box(&doc, "acid_box_a", 20, 20, 20, {0, 0, 0}, 0.05)
	defer mesh.mesh_destroy(&a)
	testing.expect_value(t, a_err.kind, ir.Error_Kind.None)
	b, _, b_err := acid_tess_box(&doc, "acid_box_b", 20, 20, 20, {10, 0, 0}, 0.05)
	defer mesh.mesh_destroy(&b)
	testing.expect_value(t, b_err.kind, ir.Error_Kind.None)

	union_m, union_err := csg_boolean_mesh(&a, &b, .Union, 1e-7, context.temp_allocator)
	defer mesh.mesh_destroy(&union_m)
	testing.expect_value(t, union_err.kind, ir.Error_Kind.None)
	intersect_m, intersect_err := csg_boolean_mesh(&a, &b, .Intersect, 1e-7, context.temp_allocator)
	defer mesh.mesh_destroy(&intersect_m)
	testing.expect_value(t, intersect_err.kind, ir.Error_Kind.None)

	testing.expect(t, union_m.watertight, "box union must be watertight")
	testing.expect(t, intersect_m.watertight, "box intersection must be watertight")

	// A spans x 0..20, B spans x 10..30: union 2*8000 - 10*20*20, intersection 10*20*20.
	acid_expect_rel(t, union_m.volume_mm3, 12000.0, 0.01, "boolean union volume")
	acid_expect_rel(t, intersect_m.volume_mm3, 4000.0, 0.01, "boolean intersection volume")

	// The identity itself is what an acid test enforces: no volume leaks through the boolean kernel.
	lhs := union_m.volume_mm3 + intersect_m.volume_mm3
	rhs := a.volume_mm3 + b.volume_mm3
	acid_expect_rel(t, lhs, rhs, 0.01, "vol(A u B) + vol(A n B) vs vol(A) + vol(B)")
}

// 4. Assembly: 20T m=1.0 involute spur gear + M8x1.25x12 threaded shaft. Both watertight with
//    exact Z spans, and bvh_interference must flag the concentric clash versus clean clearance.
@(test)
test_acid_gear_and_thread_assembly :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "acid_gear_thread")
	defer ir.document_destroy(&doc)

	gear, gear_fid, gear_err := make_involute_spur_gear_mesh(
		&doc, "acid_spur_20t", 20, 1.0, 8.0, pressure_angle_deg = 20.0, bore_radius_mm = 3.0,
	)
	defer mesh.mesh_destroy(&gear)
	testing.expect_value(t, gear_err.kind, ir.Error_Kind.None)
	testing.expect(t, gear_fid != 0, "gear must record a feature")
	testing.expect(t, gear.watertight, "spur gear must be watertight")
	testing.expect(t, gear.volume_mm3 > 0, "spur gear must be outward wound")
	// Exact Z span: extruded from z = 0 to z = width.
	testing.expect_value(t, gear.bounds_min[2], f32(0))
	testing.expect_value(t, gear.bounds_max[2], f32(8))
	// Bounded by the root annulus and the tip cylinder.
	root_r := 0.5 * 1.0 * 20.0 - 1.25 * 1.0
	tip_r := 0.5 * 1.0 * 20.0 + 1.0
	testing.expect(t, gear.volume_mm3 > math.PI * (root_r * root_r - 3.0 * 3.0) * 8.0)
	testing.expect(t, gear.volume_mm3 < math.PI * (tip_r * tip_r - 3.0 * 3.0) * 8.0)
	// The centre bore makes the extruded gear one genus-1 surface: chi = 2 - 2*1 = 0.
	testing.expect_value(t, mesh.mesh_analyze_topology(&gear).euler_chi, 0)

	shaft, shaft_fid, shaft_err := make_threaded_shaft_mesh(&doc, "acid_M8x1.25x12", 8.0, 1.25, 12.0)
	defer mesh.mesh_destroy(&shaft)
	testing.expect_value(t, shaft_err.kind, ir.Error_Kind.None)
	testing.expect(t, shaft_fid != 0, "threaded shaft must record a feature")
	testing.expect(t, shaft.watertight, "M8x1.25x12 threaded shaft must be watertight")
	testing.expect(t, shaft.volume_mm3 > 0, "threaded shaft must be outward wound")
	testing.expect_value(t, shaft.bounds_min[2], f32(0))
	testing.expect_value(t, shaft.bounds_max[2], f32(12))
	r_minor := thread_minor_radius(8.0, 1.25)
	testing.expect(t, shaft.volume_mm3 > math.PI * r_minor * r_minor * 12.0)
	testing.expect(t, shaft.volume_mm3 < math.PI * 4.0 * 4.0 * 12.0)
	// A plain unthreaded r = 4 cylinder would sit at the full 603.19 mm^3. The basic ISO 68-1
	// profile removes ~18 % of it, so anything above 90 % of the bare cylinder means the helix
	// was flattened away.
	testing.expectf(t, shaft.volume_mm3 < 0.90 * math.PI * 16.0 * 12.0,
		"threaded shaft volume %.4f mm^3 must stay under 90 percent of the plain cylinder %.4f",
		shaft.volume_mm3, math.PI * 16.0 * 12.0)
	// The crest ring is sampled at exactly +/-x, so the radial extent must reach the 4.0 mm
	// major radius on both sides (an under-sampled helix would fall short).
	testing.expectf(t, math.abs(f64(shaft.bounds_min[0]) + 4.0) <= 1e-4,
		"shaft bounds_min[0] = %.6f, expected -4.0 (major radius)", f64(shaft.bounds_min[0]))
	testing.expectf(t, math.abs(f64(shaft.bounds_max[0]) - 4.0) <= 1e-4,
		"shaft bounds_max[0] = %.6f, expected +4.0 (major radius)", f64(shaft.bounds_max[0]))

	// Concentric assembly: bore_r = 3.0 < thread major_r = 4.0 -> real interference.
	gear_bvh := mesh.bvh_build(&gear, context.temp_allocator)
	defer mesh.bvh_destroy(&gear_bvh)
	shaft_bvh := mesh.bvh_build(&shaft, context.temp_allocator)
	defer mesh.bvh_destroy(&shaft_bvh)

	clash := mesh.bvh_interference(&gear_bvh, &gear, &shaft_bvh, &shaft, [3]f32{0, 0, 0}, 4096, 0.0, context.temp_allocator)
	defer mesh.interference_destroy(&clash)
	testing.expect(t, gear.tri_count > 0, "spur gear must contain triangles")
	testing.expect(t, len(gear_bvh.nodes) > 0, "spur gear BVH must contain nodes")
	testing.expect(t, clash.intersects, "bore_r 3.0 mm must interfere with the 4.0 mm thread major radius")
	testing.expect(t, len(clash.pairs) > 0, "interfering assembly must report triangle pairs")
	testing.expect(t, !clash.truncated, "clash report must not hit the 4096 pair cap")

	// Clearance variant: bore_r = 4.2 mm leaves 0.2 mm of radial air.
	clear_gear, _, clear_err := make_involute_spur_gear_mesh(
		&doc, "acid_spur_20t_clear", 20, 1.0, 8.0, pressure_angle_deg = 20.0, bore_radius_mm = 4.2,
	)
	defer mesh.mesh_destroy(&clear_gear)
	testing.expect_value(t, clear_err.kind, ir.Error_Kind.None)
	testing.expect(t, clear_gear.watertight, "clearance gear must be watertight")
	testing.expect(t, clear_gear.tri_count > 0, "clearance gear must contain triangles")
	clear_bvh := mesh.bvh_build(&clear_gear, context.temp_allocator)
	defer mesh.bvh_destroy(&clear_bvh)
	clears := mesh.bvh_interference(&clear_bvh, &clear_gear, &shaft_bvh, &shaft, [3]f32{0, 0, 0}, 4096, 0.0, context.temp_allocator)
	defer mesh.interference_destroy(&clears)
	testing.expect(t, !clears.intersects, "bore_r 4.2 mm must clear the threaded shaft")
	testing.expect_value(t, len(clears.pairs), 0)
	testing.expect(t, !clears.truncated, "clearance report must not hit the 4096 pair cap")
}

// 5. Lofted square->circle transition plus analytic hollow shells: watertight topology with
//    volumes pinned to closed-form bounds / exact differences.
@(test)
test_acid_loft_and_shell_topology :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "acid_loft_shell")
	defer ir.document_destroy(&doc)

	// Loft: 20x20 square at z=0 into r=8 circle at z=12.
	square := [][2]f64{{-10, -10}, {10, -10}, {10, 10}, {-10, 10}}
	circle := make([][2]f64, 32, context.temp_allocator)
	for i in 0 ..< len(circle) {
		theta := 2.0 * math.PI * f64(i) / f64(len(circle))
		circle[i] = {8.0 * math.cos(theta), 8.0 * math.sin(theta)}
	}
	loft, loft_fid, loft_err := loft_profiles_mesh(
		&doc, "acid_transition", [][][2]f64{square, circle}, []f64{0, 12},
	)
	defer mesh.mesh_destroy(&loft)
	testing.expect_value(t, loft_err.kind, ir.Error_Kind.None)
	testing.expect(t, loft_fid != 0, "loft must record a feature")
	testing.expect(t, loft.watertight, "lofted transition must be watertight")
	testing.expect(t, loft.volume_mm3 > 0, "lofted transition must be outward wound")
	loft_height := 12.0
	inner_prism := math.PI * 8.0 * 8.0 * loft_height // circle-only prism (lower bound)
	outer_prism := 20.0 * 20.0 * loft_height // square-only prism (upper bound)
	testing.expectf(t, loft.volume_mm3 > 0.98 * inner_prism,
		"loft volume %.4f must exceed the circle prism bound %.4f", loft.volume_mm3, inner_prism)
	testing.expectf(t, loft.volume_mm3 < 1.02 * outer_prism,
		"loft volume %.4f must stay under the square prism bound %.4f", loft.volume_mm3, outer_prism)

	// Closed hollow box: 20x20x10 with a 2 mm wall -> exact outer minus inner.
	hollow, hollow_fid, hollow_err := make_box_shell_mesh(&doc, "acid_hollow", 20, 20, 10, 2, false)
	defer mesh.mesh_destroy(&hollow)
	testing.expect_value(t, hollow_err.kind, ir.Error_Kind.None)
	testing.expect(t, hollow_fid != 0, "box shell must record a feature")
	testing.expect(t, hollow.watertight, "closed hollow box must be watertight")
	exact_hollow := 20.0 * 20.0 * 10.0 - 16.0 * 16.0 * 6.0
	testing.expectf(t, math.abs(hollow.volume_mm3 - exact_hollow) <= 1e-3,
		"hollow box volume %.6f must equal outer minus inner %.6f", hollow.volume_mm3, exact_hollow)
	hollow_topo := mesh.mesh_analyze_topology(&hollow)
	// A closed hollow box welds into two nested closed genus-0 shells: chi = 2 + 2 = 4.
	testing.expect_value(t, hollow_topo.components, 2)
	testing.expect_value(t, hollow_topo.euler_chi, 4)
	testing.expect_value(t, hollow_topo.boundary_edges, 0)
	testing.expect_value(t, hollow_topo.non_manifold_edges, 0)
	testing.expect_value(t, hollow_topo.degenerate_tris, 0)
	testing.expect(t, hollow_topo.is_closed_manifold, "hollow box must weld into closed manifolds")

	// acid-1 "Seamstress" geometry: periodic half-torus shell.
	half, half_fid, half_err := make_half_torus_shell_mesh(&doc, "acid_half_torus", 20, 6, 2, 64, 24)
	defer mesh.mesh_destroy(&half)
	testing.expect_value(t, half_err.kind, ir.Error_Kind.None)
	testing.expect(t, half_fid != 0, "half-torus shell must record a feature")
	testing.expect(t, half.watertight, "half-torus shell must be watertight")
	testing.expect(t, half.volume_mm3 > 0, "half-torus shell must have positive volume")
	// Analytic half-torus shell: pi^2 * R * (r_out^2 - r_in^2) for R=20, r_out=6, r_in=4.
	half_exact := math.PI * math.PI * 20.0 * (6.0 * 6.0 - 4.0 * 4.0)
	acid_expect_rel(t, half.volume_mm3, half_exact, 0.01, "half-torus shell volume")
	half_topo := mesh.mesh_analyze_topology(&half)
	testing.expect_value(t, half_topo.components, 1)
	testing.expect_value(t, half_topo.boundary_edges, 0)
	testing.expect_value(t, half_topo.non_manifold_edges, 0)
	// The upper half-tube revolved a full turn still encloses the central through-hole:
	// one genus-1 closed surface, so chi = 2 - 2*1 = 0.
	testing.expect_value(t, half_topo.euler_chi, 0)
	testing.expect(t, half_topo.is_closed_manifold, "half-torus shell must be one closed manifold")
}

// 6. Ownership: a multi-op Document (box + cylinder + boolean subtract + fillet) under a
//    mem.Tracking_Allocator must free everything it allocates, with zero bad frees.
@(test)
test_acid_no_leaks :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "acid_leaks", allocator = alloc)
	defer ir.document_destroy(&doc)

	f_box := ir.document_add_feature(&doc, "acid_base", .Box, {60, 40, 10, 0, 0, 0})
	f_cyl := ir.document_add_feature(&doc, "acid_hole", .Cylinder, {5, 16, 30, 20, -3, 0})
	f_cut := ir.document_add_feature(&doc, "acid_drilled", .Boolean_Subtract, {}, {f_box, f_cyl})
	testing.expect(t, f_cut != 0, "boolean feature must be recorded")
	// Independent rounded boss: params are sx, sy, sz, radius, origin x, origin y.
	_ = ir.document_add_feature(&doc, "acid_boss", .Fillet, {50, 30, 10, 3, 0, 0})

	res, err := evaluate_document(&doc, alloc)
	defer eval_result_destroy(&res)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	// The boolean consumed both operands; the fillet body survives independently.
	testing.expect_value(t, len(res.bodies), 2)
	testing.expect(t, res.total_vol > 0, "evaluated document must have positive volume")
	// Every surviving body must come out of the DAG as a closed, outward-wound solid.
	for &body in res.bodies {
		testing.expectf(t, body.mesh_data.watertight, "evaluated body '%s' must be watertight", body.label)
		testing.expectf(t, body.mesh_data.volume_mm3 > 0, "evaluated body '%s' must be outward wound", body.label)
	}

	// The merged export is a deliberately unwelded triangle soup, so only its payload is checked.
	merged := eval_result_merge_mesh(&res, alloc)
	defer mesh.mesh_destroy(&merged)
	testing.expect(t, merged.tri_count > 0, "merged output must contain triangles")

	// The surviving boolean body must come out of the DAG as one closed manifold.
	cut_idx, found := eval_find_body(res.bodies, f_cut)
	testing.expect(t, found, "boolean subtract body must survive document evaluation")
	if found {
		topo := mesh.mesh_analyze_topology(&res.bodies[cut_idx].mesh_data)
		testing.expect_value(t, topo.components, 1)
		testing.expect_value(t, topo.boundary_edges, 0)
		testing.expect_value(t, topo.non_manifold_edges, 0)
		testing.expect(t, topo.is_closed_manifold, "evaluated boolean body must be a closed manifold")
	}
}
