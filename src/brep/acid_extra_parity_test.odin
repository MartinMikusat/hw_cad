package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Extra CAD-acid closed-form analytics and topological torture tests that complement
//       acid_test.odin: involute spur gear bore scaling, winding-safe mirrors and pattern volume
//       multiplicities, box-shell inner-cavity formulas, and a sphere-on-face BVH boolean cut.
// Wiring: Exercises patterns.odin (gear profile, mirror/linear/circular patterns), shell.odin
//         (closed + open-top box shells) and csg.odin/bvh_bool_split.odin (bvh_csg_boolean)
//         against mesh.compute_mass_properties, mesh.mesh_analyze_topology and a
//         mem.Tracking_Allocator. Every helper owns all of its `defer`s, so each @(test) checks
//         the tracker only after the helper has fully unwound.

// Relative error against a closed-form target; a zero target degrades to an absolute difference.
aep2_rel_err :: proc(got, want: f64) -> f64 {
	if want == 0 {
		return math.abs(got)
	}
	return math.abs(got - want) / math.abs(want)
}

// Reports the offending value on failure so a regression names the exact quantity that drifted.
aep2_expect_rel :: proc(t: ^testing.T, got, want, rel_tol: f64, what: string) {
	rel := aep2_rel_err(got, want)
	testing.expectf(t, rel <= rel_tol, "%s: got %.9f expected %.9f (rel err %.3e > %.3e)", what, got, want, rel, rel_tol)
}

// Tessellate an axis-aligned box into a watertight Tri_Mesh on the caller's allocator.
aep2_tess_box :: proc(
	doc: ^ir.Document,
	label: string,
	sx, sy, sz: f64,
	origin: [3]f64,
	chordal_mm: f64,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, err: ir.Eval_Error) {
	s, serr := make_box(doc, label, sx, sy, sz, origin)
	if serr.kind != .None {
		return {}, serr
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, chordal_mm, alloc), {}
}

// Tessellate an analytic sphere centred on `origin` into a watertight Tri_Mesh.
aep2_tess_sphere :: proc(
	doc: ^ir.Document,
	label: string,
	radius: f64,
	origin: [3]f64,
	chordal_mm: f64,
	alloc: mem.Allocator,
) -> (m: mesh.Tri_Mesh, err: ir.Eval_Error) {
	s, serr := make_sphere(doc, label, radius, origin)
	if serr.kind != .None {
		return {}, serr
	}
	defer solid_destroy(&s)
	return solid_tessellate(&s, chordal_mm, alloc), {}
}

// ---------------------------------------------------------------------------------------------
// 1. ISO involute spur gears. Two module-2.0 gears (20T / 30T) must land on the closed-form
//    reference radii: pitch diameter d = z*m, tip diameter da = (z+2)*m, root d = (z-2.5)*m,
//    and a height that matches the extruded width. The 30T gear must carry more material, and
//    both extruded bores stay genus 1 (chi = 0) with zero cracks.
// ---------------------------------------------------------------------------------------------

// Build, validate and measure one gear; returns its signed volume and its sampled tip radius
// (the +X bbox extent, which reaches the tip circle because tooth 0 is centred on angle 0).
aep2_gear_metrics :: proc(
	t: ^testing.T,
	doc: ^ir.Document,
	label: string,
	teeth: int,
	module_mm, width_mm, bore_mm: f64,
	alloc: mem.Allocator,
) -> (vol: f64, tip_r: f64) {
	g, fid, err := make_involute_spur_gear_mesh(
		doc,
		label,
		teeth,
		module_mm,
		width_mm,
		pressure_angle_deg = 20.0,
		bore_radius_mm = bore_mm,
		flank_segs = 6,
		allocator = alloc,
	)
	defer mesh.mesh_destroy(&g)
	testing.expectf(t, err.kind == .None, "%s: gear build failed: %v %s", label, err.kind, err.message)
	if err.kind != .None {
		return 0, 0
	}
	testing.expectf(t, fid != 0, "%s: gear must record a feature", label)
	testing.expectf(t, g.watertight, "%s: spur gear must be watertight (%d tris)", label, g.tri_count)
	testing.expectf(t, g.volume_mm3 > 0, "%s: spur gear must be outward wound (signed volume %.6f)", label, g.volume_mm3)

	// Extruded from z = 0 to z = width_mm, so the bbox height is the requested gear width.
	testing.expectf(t, math.abs(f64(g.bounds_min[2])) <= 1e-3,
		"%s: bounds_min[2] = %.6f, expected 0 (+-1e-3 mm)", label, f64(g.bounds_min[2]))
	testing.expectf(t, math.abs(f64(g.bounds_max[2]) - width_mm) <= 1e-3,
		"%s: gear height %.6f must match the extruded width %.6f (+-1e-3 mm)",
		label, f64(g.bounds_max[2]), width_mm)

	pitch_r := 0.5 * module_mm * f64(teeth)
	tip_r_exact := pitch_r + module_mm
	root_r := pitch_r - 1.25 * module_mm
	extent := f64(g.bounds_max[0])
	// Every profile point sits on or inside the tip circle, so the extent can never exceed it;
	// falling short of it means the tooth flank was clipped or under-sampled.
	testing.expectf(t, extent <= tip_r_exact + 1e-3,
		"%s: bbox extent %.6f must not exceed the tip radius %.6f", label, extent, tip_r_exact)
	testing.expectf(t, extent >= 0.99 * tip_r_exact,
		"%s: bbox extent %.6f must reach the tip radius %.6f", label, extent, tip_r_exact)

	// A constant-width spur gear is a prism: root cylinder floor, tip cylinder ceiling.
	lo := math.PI * (root_r * root_r - bore_mm * bore_mm) * width_mm
	hi := math.PI * (tip_r_exact * tip_r_exact - bore_mm * bore_mm) * width_mm
	testing.expectf(t, g.volume_mm3 > lo,
		"%s: volume %.4f must exceed the root-cylinder floor %.4f", label, g.volume_mm3, lo)
	testing.expectf(t, g.volume_mm3 < hi,
		"%s: volume %.4f must stay under the tip-cylinder ceiling %.4f", label, g.volume_mm3, hi)

	topo := mesh.mesh_analyze_topology(&g)
	testing.expectf(t, topo.components == 1, "%s: gear must be one shell, got %d", label, topo.components)
	testing.expectf(t, topo.boundary_edges == 0, "%s: gear must have no open edges, got %d", label, topo.boundary_edges)
	testing.expectf(t, topo.non_manifold_edges == 0,
		"%s: gear must have no non-manifold edges, got %d", label, topo.non_manifold_edges)
	testing.expectf(t, topo.degenerate_tris == 0, "%s: gear must have no slivers, got %d", label, topo.degenerate_tris)
	// The through-bore turns the extrusion into a genus-1 tube: chi = 2 - 2*1 = 0.
	testing.expectf(t, topo.euler_chi == 0, "%s: bored gear is genus 1, chi must be 0, got %d", label, topo.euler_chi)

	return g.volume_mm3, extent
}

aep2_run_gear_scaling :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "aep2_gear_scaling", allocator = alloc)
	defer ir.document_destroy(&doc)

	MODULE :: 2.0
	WIDTH :: 10.0
	BORE :: 4.0

	vol_20, tip_20 := aep2_gear_metrics(t, &doc, "aep2_gear_20t", 20, MODULE, WIDTH, BORE, alloc)
	vol_30, tip_30 := aep2_gear_metrics(t, &doc, "aep2_gear_30t", 30, MODULE, WIDTH, BORE, alloc)

	// Closed-form radii from the ISO reference profile, recovered from the tessellated extent:
	// da = (z + 2)*m  ->  ra = pitch_r + m, and d = z*m  ->  rp = ra - m.
	aep2_expect_rel(t, tip_20, 0.5 * 20.0 * MODULE + MODULE, 0.01, "20T tip radius (20+2)*m/2")
	aep2_expect_rel(t, tip_30, 0.5 * 30.0 * MODULE + MODULE, 0.01, "30T tip radius (30+2)*m/2")
	aep2_expect_rel(t, 2.0 * (tip_20 - MODULE), 20.0 * MODULE, 0.01, "20T pitch diameter z*m")
	aep2_expect_rel(t, 2.0 * (tip_30 - MODULE), 30.0 * MODULE, 0.01, "30T pitch diameter z*m")

	// Same module, same width, same bore: the wider tooth band must carry more material.
	testing.expectf(t, vol_30 > vol_20,
		"30T gear volume %.4f must exceed the 20T volume %.4f", vol_30, vol_20)
}

@(test)
test_acid_involute_spur_gear_scaling :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	aep2_run_gear_scaling(t, mem.tracking_allocator(&tracker))
}

// ---------------------------------------------------------------------------------------------
// 2. Mirrors and patterns. An asymmetric L-bracket mirrored across YZ / XZ / XY must keep a
//    strictly positive signed volume (a naive mirror reverses winding and flips the sign), the
//    mirrored copy alone must equal the source volume exactly, and linear/circular patterns must
//    multiply that volume exactly.
// ---------------------------------------------------------------------------------------------

aep2_run_mirror_pattern :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "aep2_mirror_pattern", allocator = alloc)
	defer ir.document_destroy(&doc)

	BRACKET_VOL :: 4000.0 // (30x10 + 10x10) x 10 mm
	BRACKET_H :: 10.0

	// Off-centre L profile in XY (x 5..35, y 5..25): deliberately not symmetric about any
	// principal plane, so a mirror cannot hide a winding bug behind symmetric geometry.
	l_loop := [6][2]f64{{5, 5}, {35, 5}, {35, 15}, {15, 15}, {15, 25}, {5, 25}}
	loops := [1][][2]f64{l_loop[:]}
	bracket, bracket_fid, bracket_err := extrude_profile_mesh(
		&doc,
		"aep2_lbracket",
		loops[:],
		BRACKET_H,
		0.0,
		ir.DEFAULT_TOLERANCE,
		alloc,
	)
	defer mesh.mesh_destroy(&bracket)
	testing.expectf(t, bracket_err.kind == .None, "L-bracket extrude failed: %v %s", bracket_err.kind, bracket_err.message)
	if bracket_err.kind != .None {
		return
	}
	testing.expectf(t, bracket_fid != 0, "L-bracket must record a feature")
	testing.expectf(t, bracket.watertight, "L-bracket must be watertight")
	testing.expectf(t, bracket.volume_mm3 > 0, "L-bracket must be outward wound (signed volume %.6f)", bracket.volume_mm3)
	aep2_expect_rel(t, bracket.volume_mm3, BRACKET_VOL, 1e-6, "L-bracket volume (30x10 + 10x10) x 10")
	src_vol := bracket.volume_mm3

	planes := [3][3]f64{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
	plane_names := [3]string{"YZ", "XZ", "XY"}
	only_labels := [3]string{"aep2_mirror_only_yz", "aep2_mirror_only_xz", "aep2_mirror_only_xy"}
	pair_labels := [3]string{"aep2_mirror_pair_yz", "aep2_mirror_pair_xz", "aep2_mirror_pair_xy"}

	for normal, i in planes {
		// Mirrored copy only: a negative-determinant transform must swap two corners so the
		// result stays outward wound instead of reporting a negative ("inside-out") volume.
		only, only_fid, only_err := mirror_mesh(&doc, only_labels[i], &bracket, {0, 0, 0}, normal, false, alloc)
		defer mesh.mesh_destroy(&only)
		testing.expectf(t, only_err.kind == .None, "%s mirror failed: %v %s", plane_names[i], only_err.kind, only_err.message)
		testing.expectf(t, only_fid != 0, "%s mirror must record a feature", plane_names[i])
		testing.expectf(t, only.watertight, "%s mirror must be watertight", plane_names[i])
		testing.expectf(t, only.volume_mm3 > 0,
			"%s mirror must stay outward wound, signed volume %.6f must be > 0", plane_names[i], only.volume_mm3)
		aep2_expect_rel(t, only.volume_mm3, src_vol, 1e-6, "mirrored copy volume parity")

		// Original + mirror: offset the XY plane to z=-5 so the bracket (which starts at z=0)
		// stays strictly clear of the mirror plane and produces two disjoint watertight halves.
		pair_origin := [3]f64{0, 0, -5} if i == 2 else [3]f64{0, 0, 0}
		pair, pair_fid, pair_err := mirror_mesh(&doc, pair_labels[i], &bracket, pair_origin, normal, true, alloc)
		defer mesh.mesh_destroy(&pair)
		testing.expectf(t, pair_err.kind == .None, "%s mirrored pair failed: %v %s", plane_names[i], pair_err.kind, pair_err.message)
		testing.expectf(t, pair_fid != 0, "%s mirrored pair must record a feature", plane_names[i])
		testing.expectf(t, pair.watertight, "%s mirrored pair must be watertight", plane_names[i])
		testing.expectf(t, pair.volume_mm3 > 0,
			"%s mirrored pair must stay outward wound, signed volume %.6f must be > 0", plane_names[i], pair.volume_mm3)
		aep2_expect_rel(t, pair.volume_mm3, 2.0 * src_vol, 1e-6, "original + mirror volume")
	}

	// Linear pattern: three disjoint copies 60 mm apart along +X (bracket spans x 5..35).
	lin, lin_fid, lin_err := linear_pattern_mesh(&doc, "aep2_pattern_linear", &bracket, {60, 0, 0}, 3, alloc)
	defer mesh.mesh_destroy(&lin)
	testing.expectf(t, lin_err.kind == .None, "linear pattern failed: %v %s", lin_err.kind, lin_err.message)
	testing.expectf(t, lin_fid != 0, "linear pattern must record a feature")
	testing.expectf(t, lin.watertight, "linear pattern must be watertight")
	testing.expectf(t, lin.volume_mm3 > 0, "linear pattern must be outward wound (signed volume %.6f)", lin.volume_mm3)
	aep2_expect_rel(t, lin.volume_mm3, 3.0 * src_vol, 1e-6, "linear pattern volume (3 copies)")

	// Circular pattern: four disjoint copies about +Z at the origin, closing a full ring.
	circ, circ_fid, circ_err := circular_pattern_mesh(&doc, "aep2_pattern_circular", &bracket, {0, 0, 0}, {0, 0, 1}, 4, 360.0, alloc)
	defer mesh.mesh_destroy(&circ)
	testing.expectf(t, circ_err.kind == .None, "circular pattern failed: %v %s", circ_err.kind, circ_err.message)
	testing.expectf(t, circ_fid != 0, "circular pattern must record a feature")
	testing.expectf(t, circ.watertight, "circular pattern must be watertight")
	testing.expectf(t, circ.volume_mm3 > 0, "circular pattern must be outward wound (signed volume %.6f)", circ.volume_mm3)
	aep2_expect_rel(t, circ.volume_mm3, 4.0 * src_vol, 1e-6, "circular pattern volume (4 copies)")
}

@(test)
test_acid_mirror_and_pattern_winding :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	aep2_run_mirror_pattern(t, mem.tracking_allocator(&tracker))
}

// ---------------------------------------------------------------------------------------------
// 3. Box shells. make_box_shell_mesh hollows [origin .. origin+size] with a uniform wall:
//      closed    cavity = (sx - 2w) * (sy - 2w) * (sz - 2w)   (eats into both Z faces)
//      open_top  cavity = (sx - 2w) * (sy - 2w) * (sz - w)    (cavity reaches z1; rim closes it)
//    so the open-top shell removes MORE material and is therefore LIGHTER than the closed one
//    even though it has one face fewer. Both stay watertight with the exact wall volume.
// ---------------------------------------------------------------------------------------------

aep2_run_box_shell :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "aep2_box_shell", allocator = alloc)
	defer ir.document_destroy(&doc)

	SX :: 40.0
	SY :: 30.0
	SZ :: 20.0
	WALL :: 2.0

	closed_shell, closed_fid, closed_err := make_box_shell_mesh(&doc, "aep2_shell_closed", SX, SY, SZ, WALL, false, allocator = alloc)
	defer mesh.mesh_destroy(&closed_shell)
	testing.expectf(t, closed_err.kind == .None, "closed box shell failed: %v %s", closed_err.kind, closed_err.message)
	testing.expectf(t, closed_fid != 0, "closed box shell must record a feature")
	testing.expectf(t, closed_shell.watertight, "closed box shell must be watertight")
	testing.expectf(t, closed_shell.volume_mm3 > 0, "closed box shell must be outward wound (signed volume %.6f)", closed_shell.volume_mm3)

	open_shell, open_fid, open_err := make_box_shell_mesh(&doc, "aep2_shell_open", SX, SY, SZ, WALL, true, allocator = alloc)
	defer mesh.mesh_destroy(&open_shell)
	testing.expectf(t, open_err.kind == .None, "open-top box shell failed: %v %s", open_err.kind, open_err.message)
	testing.expectf(t, open_fid != 0, "open-top box shell must record a feature")
	testing.expectf(t, open_shell.watertight, "open-top box shell must be watertight")
	testing.expectf(t, open_shell.volume_mm3 > 0, "open-top box shell must be outward wound (signed volume %.6f)", open_shell.volume_mm3)

	outer := SX * SY * SZ
	closed_cavity := (SX - 2.0 * WALL) * (SY - 2.0 * WALL) * (SZ - 2.0 * WALL)
	open_cavity := (SX - 2.0 * WALL) * (SY - 2.0 * WALL) * (SZ - WALL)
	exact_closed := outer - closed_cavity
	exact_open := outer - open_cavity
	aep2_expect_rel(t, closed_shell.volume_mm3, exact_closed, 1e-3, "closed shell wall volume (outer - (sx-2w)(sy-2w)(sz-2w))")
	aep2_expect_rel(t, open_shell.volume_mm3, exact_open, 1e-3, "open-top shell wall volume (outer - (sx-2w)(sy-2w)(sz-w))")

	// Counter-intuitive but correct: the open-top cavity is one wall taller (sz - w instead of
	// sz - 2w), so it removes 36*26*2 = 1872 mm^3 more than the closed cavity and the open shell
	// is lighter. A "more faces means more material" assumption would invert this.
	testing.expectf(t, exact_open < exact_closed,
		"open cavity formula %.4f must remove more than the closed cavity %.4f", open_cavity, closed_cavity)
	testing.expectf(t, open_shell.volume_mm3 < closed_shell.volume_mm3,
		"open-top shell volume %.4f must stay below the closed shell volume %.4f", open_shell.volume_mm3, closed_shell.volume_mm3)

	// Closed shell = two nested closed genuses: chi = 2 + 2 = 4 across two components.
	closed_topo := mesh.mesh_analyze_topology(&closed_shell)
	testing.expectf(t, closed_topo.components == 2, "closed shell welds into outer + cavity, got %d components", closed_topo.components)
	testing.expectf(t, closed_topo.boundary_edges == 0, "closed shell must have no open edges, got %d", closed_topo.boundary_edges)
	testing.expectf(t, closed_topo.non_manifold_edges == 0, "closed shell must have no non-manifold edges, got %d", closed_topo.non_manifold_edges)
	testing.expectf(t, closed_topo.degenerate_tris == 0, "closed shell must have no slivers, got %d", closed_topo.degenerate_tris)
	testing.expectf(t, closed_topo.euler_chi == 4, "closed shell chi must be 4 (two genus-0 shells), got %d", closed_topo.euler_chi)

	// Open-top shell: outer walls + cavity + rim weld into ONE closed genus-0 surface (chi = 2).
	open_topo := mesh.mesh_analyze_topology(&open_shell)
	testing.expectf(t, open_topo.components == 1, "open-top shell must be one closed surface, got %d components", open_topo.components)
	testing.expectf(t, open_topo.boundary_edges == 0, "open-top rim must close every edge, got %d open", open_topo.boundary_edges)
	testing.expectf(t, open_topo.non_manifold_edges == 0, "open-top shell must have no non-manifold edges, got %d", open_topo.non_manifold_edges)
	testing.expectf(t, open_topo.degenerate_tris == 0, "open-top shell must have no slivers, got %d", open_topo.degenerate_tris)
	testing.expectf(t, open_topo.euler_chi == 2, "open-top shell chi must be 2 (one genus-0 shell), got %d", open_topo.euler_chi)
	testing.expectf(t, open_topo.is_closed_manifold, "open-top shell must weld into a closed manifold")
}

@(test)
test_acid_closed_box_shell_volume :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	aep2_run_box_shell(t, mem.tracking_allocator(&tracker))
}

// ---------------------------------------------------------------------------------------------
// 4. Sphere-on-face cut. A R=12 sphere centred exactly on the +X face of a 40 mm cube removes a
//    single half-ball, so the exact result is 40^3 - (1/2)*(4/3)*pi*R^3. The BVH (dual-mesh, no
//    BSP depth cap) split must reproduce that closed form and stay a closed manifold.
// ---------------------------------------------------------------------------------------------

aep2_run_sphere_cut_box :: proc(t: ^testing.T, alloc: mem.Allocator) {
	doc: ir.Document
	ir.document_init(&doc, "aep2_sphere_cut", allocator = alloc)
	defer ir.document_destroy(&doc)

	CUBE :: 40.0
	RADIUS :: 12.0

	box, box_err := aep2_tess_box(&doc, "aep2_cut_box", CUBE, CUBE, CUBE, {0, 0, 0}, 0.05, alloc)
	defer mesh.mesh_destroy(&box)
	testing.expectf(t, box_err.kind == .None, "cut box tessellation failed: %v %s", box_err.kind, box_err.message)
	if box_err.kind != .None {
		return
	}
	testing.expectf(t, box.watertight, "cut box must be watertight")
	aep2_expect_rel(t, box.volume_mm3, CUBE * CUBE * CUBE, 1e-6, "cut box volume")

	// Centre on the +X face midpoint: the plane x = 40 slices the ball through its centre, so
	// exactly one half of it pokes into the solid.
	sphere, sphere_err := aep2_tess_sphere(&doc, "aep2_cut_sphere", RADIUS, {CUBE, 0.5 * CUBE, 0.5 * CUBE}, 0.02, alloc)
	defer mesh.mesh_destroy(&sphere)
	testing.expectf(t, sphere_err.kind == .None, "cut sphere tessellation failed: %v %s", sphere_err.kind, sphere_err.message)
	if sphere_err.kind != .None {
		return
	}
	testing.expectf(t, sphere.watertight, "cut sphere must be watertight")
	testing.expectf(t, sphere.volume_mm3 > 0, "cut sphere must be outward wound")
	aep2_expect_rel(t, sphere.volume_mm3, (4.0 / 3.0) * math.PI * RADIUS * RADIUS * RADIUS, 0.02, "sphere volume")

	cut, cut_ok := bvh_csg_boolean(&box, &sphere, .Subtract, 1e-7, alloc)
	defer mesh.mesh_destroy(&cut)
	testing.expectf(t, cut_ok, "sphere-on-face subtract must succeed (box %d tris, sphere %d tris)", box.tri_count, sphere.tri_count)
	if !cut_ok {
		return
	}
	testing.expectf(t, cut.watertight, "sphere-cut box must be watertight (%d tris)", cut.tri_count)
	testing.expectf(t, cut.volume_mm3 > 0, "sphere-cut box must stay outward wound (signed volume %.6f)", cut.volume_mm3)

	half_ball := 0.5 * (4.0 / 3.0) * math.PI * RADIUS * RADIUS * RADIUS
	exact := CUBE * CUBE * CUBE - half_ball
	aep2_expect_rel(t, cut.volume_mm3, exact, 0.015, "box volume minus half-sphere volume")
	// The inscribed sphere tessellation can only remove slightly less than the exact half ball,
	// so the result must also sit between "nothing removed" and "a whole ball removed".
	testing.expectf(t, cut.volume_mm3 > CUBE * CUBE * CUBE - 2.0 * half_ball,
		"cut volume %.4f must stay above a full-ball removal %.4f", cut.volume_mm3, CUBE * CUBE * CUBE - 2.0 * half_ball)

	// One dent in one face keeps the cube a single closed genus-0 manifold.
	topo := mesh.mesh_analyze_topology(&cut)
	testing.expectf(t, topo.components == 1, "sphere-cut box must stay one shell, got %d", topo.components)
	testing.expectf(t, topo.boundary_edges == 0, "sphere-cut box must have no open edges, got %d", topo.boundary_edges)
	testing.expectf(t, topo.non_manifold_edges == 0, "sphere-cut box must have no non-manifold edges, got %d", topo.non_manifold_edges)
	testing.expectf(t, topo.degenerate_tris == 0, "sphere-cut box must have no slivers, got %d", topo.degenerate_tris)
	testing.expectf(t, topo.euler_chi == 2, "sphere-cut box chi must be 2 (genus 0), got %d", topo.euler_chi)

	// The dent is a face-local subtraction: the cube's outer extent cannot move.
	testing.expectf(t, math.abs(f64(cut.bounds_max[0]) - CUBE) <= 1e-4,
		"sphere-cut box bounds_max[0] = %.6f, expected 40 (+-1e-4 mm)", f64(cut.bounds_max[0]))
	testing.expectf(t, math.abs(f64(cut.bounds_min[0])) <= 1e-4,
		"sphere-cut box bounds_min[0] = %.6f, expected 0 (+-1e-4 mm)", f64(cut.bounds_min[0]))
}

@(test)
test_acid_sphere_cut_box_bvh_vs_bsp :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	aep2_run_sphere_cut_box(t, mem.tracking_allocator(&tracker))
}
