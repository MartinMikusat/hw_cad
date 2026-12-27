package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: OCCT 8.0.1 differential parity suite for the native hollow-box shell (shell.odin) and the
//       all-edge box fillet (blend.odin). Every case drives the real native builder and compares
//       volume / surface area / closure against the exact closed-form oracle transcribed from
//       references/corpus/arris/tests/fixtures/shell/* and .../blend/*.
// Wiring: make_box_shell_mesh (shell.odin) and box_all_edges_fillet_mesh (blend.odin), scored
//         through mesh.Tri_Mesh volume_mm3 / surface_area_mm2 / watertight under a
//         mem.Tracking_Allocator. The oracle constants are inlined, so the suite stays hermetic:
//         it never reads the gitignored corpus.

// ---------------------------------------------------------------------------------------------
// Oracle constants (arris/tests/fixtures/shell/* and blend/*, OCCT 8.0.1).
// ---------------------------------------------------------------------------------------------

// shell/box-closed-in: 10-cube [0,10]^3, t = 2, inward, closed on all six faces. The 6-cube cavity
// is subtracted from the solid, so volume = 1000 - 6^3, and the surface is the outer 600 plus the
// cavity's six 6^2 squares.
ASB_SHELL_CLOSED_VOLUME :: 784.0
ASB_SHELL_CLOSED_AREA :: 816.0

// shell/box-top-in: the same cube and wall with the +Z face removed. The cavity keeps the full
// height, so volume = 1000 - 6^2 * 8; the surface is the outer walls/bottom 500, the 100 - 36 rim
// and the four 6 x 8 cavity walls, i.e. 600 + 4*6*8 = 792 once the rim is folded in.
ASB_SHELL_TOP_VOLUME :: 712.0
ASB_SHELL_TOP_AREA :: 792.0

// blend/box-all-edges-fillet: 2-cube [0,2]^3, r = 0.2, all twelve edges. Twelve (1 - pi/4) edge
// prisms of length 2 - 2r plus eight (1 - pi/6) corner octants are cut from the 8-unit cube.
ASB_BLEND_SIDE :: 2.0
ASB_BLEND_RADIUS :: 0.2
// Local pi keeps the oracle a pure compile-time constant expression.
ASB_PI :: 3.14159265358979323846
// 8 - 0.1648142105... - 0.0304896783... = 7.8046961111..., the fixture volume.
ASB_BLEND_VOLUME :: ASB_BLEND_SIDE*ASB_BLEND_SIDE*ASB_BLEND_SIDE -
	12*(1 - ASB_PI/4)*ASB_BLEND_RADIUS*ASB_BLEND_RADIUS*(ASB_BLEND_SIDE - 2*ASB_BLEND_RADIUS) -
	8*(1 - ASB_PI/6)*ASB_BLEND_RADIUS*ASB_BLEND_RADIUS*ASB_BLEND_RADIUS
// OCCT 8.0.1 exact area of the same solid.
ASB_BLEND_AREA :: 21.89451271946677
// 32 chords per quadrant put the corner/edge chordal sagitta at r*(1 - cos(pi/(4*32))) ~ 6.0e-5 mm,
// so the inscribed tessellation loses ~0.03% of the true volume: far inside the 1% band.
ASB_BLEND_ARC_SEGS :: 32

// Tessellation-independent comparisons: the shell cases are exactly representable polyhedra, the
// filleted box is analytic with a small inscribed-chord bias, so it gets the wider band.
ASB_SHELL_REL_TOL :: 0.005
ASB_BLEND_REL_TOL :: 0.01
ASB_EXACT_TOL :: 1e-4

// ---------------------------------------------------------------------------------------------
// Helpers (all prefixed asb_ so they cannot collide with the other brep suites).
// ---------------------------------------------------------------------------------------------

// Relative error of `got` against `want`; a zero target degrades to an absolute difference.
asb_rel_err :: proc(got, want: f64) -> f64 {
	if math.abs(want) <= 1e-12 {
		return math.abs(got)
	}
	return math.abs(got/want - 1.0)
}

// `got vs want` assertion that always names the case and both numbers.
asb_expect_rel :: proc(t: ^testing.T, got, want, tol: f64, what: string) {
	rel := asb_rel_err(got, want)
	testing.expectf(
		t,
		rel <= tol,
		"%s: got %.9f, want %.9f (rel err %.3e > %.3e)",
		what,
		got,
		want,
		rel,
		tol,
	)
}

// A shelled or filleted body must be non-empty, watertight (no mesh-level leaks) and outward
// wound; both builders return an empty mesh when their own closure check fails.
asb_expect_sealed :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, what: string) {
	testing.expectf(t, m.tri_count > 0, "%s: builder returned an empty mesh", what)
	testing.expectf(t, m.watertight, "%s: mesh must be watertight (tris=%d)", what, m.tri_count)
	testing.expectf(
		t,
		m.volume_mm3 > 0,
		"%s: mesh must be outward wound (signed vol=%.6f)",
		what,
		m.volume_mm3,
	)
}

// Report allocator-level leaks/bad frees, then tear the tracker down. Registered as the first
// defer of a test so it runs last, after every mesh/document defer has freed its memory.
asb_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, what: string) {
	testing.expectf(
		t,
		len(tracker.allocation_map) == 0,
		"%s: leaked %d allocations",
		what,
		len(tracker.allocation_map),
	)
	testing.expectf(
		t,
		len(tracker.bad_free_array) == 0,
		"%s: saw %d bad frees",
		what,
		len(tracker.bad_free_array),
	)
	mem.tracking_allocator_destroy(tracker)
}

// Outer bounds of an axis-aligned body, checked against the untouched [lo, hi] box.
asb_expect_bounds :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, lo, hi: [3]f64, what: string) {
	for i in 0 ..< 3 {
		got_lo, got_hi := f64(m.bounds_min[i]), f64(m.bounds_max[i])
		testing.expectf(
			t,
			math.abs(got_lo - lo[i]) <= ASB_EXACT_TOL,
			"%s: bounds_min[%d] = %.9f, want %.9f",
			what,
			i,
			got_lo,
			lo[i],
		)
		testing.expectf(
			t,
			math.abs(got_hi - hi[i]) <= ASB_EXACT_TOL,
			"%s: bounds_max[%d] = %.9f, want %.9f",
			what,
			i,
			got_hi,
			hi[i],
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 1. shell/box-closed-in: shell.odin's `open_top = false` path closes the cavity on all six sides,
//    so the closed fixture is asserted directly rather than falling back to open-top shelling.
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_parity_shell_box_closed_in :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer asb_expect_no_leaks(t, &tracker, "shell/box-closed-in")
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "arris_shell_closed_in", allocator = alloc)
	defer ir.document_destroy(&doc)

	m, _, err := make_box_shell_mesh(
		&doc,
		"arris_shell_box_closed_in",
		10,
		10,
		10,
		2,
		false,
		allocator = alloc,
	)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}

	asb_expect_sealed(t, &m, "shell/box-closed-in")
	asb_expect_rel(
		t,
		m.volume_mm3,
		ASB_SHELL_CLOSED_VOLUME,
		ASB_SHELL_REL_TOL,
		"shell/box-closed-in volume",
	)
	asb_expect_rel(
		t,
		m.surface_area_mm2,
		ASB_SHELL_CLOSED_AREA,
		ASB_SHELL_REL_TOL,
		"shell/box-closed-in area",
	)
	// A closed inward shell eats into both Z faces, so the outer skin keeps the full 10-cube
	// envelope and nothing pokes through it.
	asb_expect_bounds(t, &m, {0, 0, 0}, {10, 10, 10}, "shell/box-closed-in")
}

// ---------------------------------------------------------------------------------------------
// 2. shell/box-top-in: the +Z face is removed, so the cavity opens to the outside while the rim
//    keeps the body closed and therefore still watertight.
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_parity_shell_box_top_in :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer asb_expect_no_leaks(t, &tracker, "shell/box-top-in")
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "arris_shell_top_in", allocator = alloc)
	defer ir.document_destroy(&doc)

	m, _, err := make_box_shell_mesh(
		&doc,
		"arris_shell_box_top_in",
		10,
		10,
		10,
		2,
		true,
		allocator = alloc,
	)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}

	// Watertight plus a zero-leak allocator: the open-top rim is a real wall, not a hole.
	asb_expect_sealed(t, &m, "shell/box-top-in")
	asb_expect_rel(
		t,
		m.volume_mm3,
		ASB_SHELL_TOP_VOLUME,
		ASB_SHELL_REL_TOL,
		"shell/box-top-in volume",
	)
	asb_expect_rel(
		t,
		m.surface_area_mm2,
		ASB_SHELL_TOP_AREA,
		ASB_SHELL_REL_TOL,
		"shell/box-top-in area",
	)
	// The cavity runs the full height, but the outer envelope is unchanged: the rim sits at z = 10.
	asb_expect_bounds(t, &m, {0, 0, 0}, {10, 10, 10}, "shell/box-top-in")
}

// ---------------------------------------------------------------------------------------------
// 3. blend/box-all-edges-fillet: all twelve edges of the 2-cube rolled with r = 0.2, compared
//    against the exact OCCT volume/area of the rounded solid.
// ---------------------------------------------------------------------------------------------
@(test)
test_arris_parity_blend_box_all_edges_fillet :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer asb_expect_no_leaks(t, &tracker, "blend/box-all-edges-fillet")
	alloc := mem.tracking_allocator(&tracker)

	// 32 chords per quadrant: the sagitta r*(1 - cos(pi/(4*32))) ~ 6.0e-5 mm is negligible next to
	// the r = 0.2 mm blend radius, so the inscribed lattice tracks the analytic solid closely.
	m := box_all_edges_fillet_mesh(
		ASB_BLEND_SIDE,
		ASB_BLEND_SIDE,
		ASB_BLEND_SIDE,
		ASB_BLEND_RADIUS,
		arc_segs = ASB_BLEND_ARC_SEGS,
		allocator = alloc,
	)
	defer mesh.mesh_destroy(&m)

	// The builder already rejects non-watertight lattices by returning {}, so a non-empty sealed
	// mesh with zero leaks and zero bad frees is the ownership contract of this case.
	asb_expect_sealed(t, &m, "blend/box-all-edges-fillet")
	asb_expect_rel(
		t,
		m.volume_mm3,
		ASB_BLEND_VOLUME,
		ASB_BLEND_REL_TOL,
		"blend/box-all-edges-fillet volume",
	)
	asb_expect_rel(
		t,
		m.surface_area_mm2,
		ASB_BLEND_AREA,
		ASB_BLEND_REL_TOL,
		"blend/box-all-edges-fillet area",
	)
	// Filleting removes volume from the cube but never moves the six flat faces' planes.
	asb_expect_bounds(
		t,
		&m,
		{0, 0, 0},
		{ASB_BLEND_SIDE, ASB_BLEND_SIDE, ASB_BLEND_SIDE},
		"blend/box-all-edges-fillet",
	)
}
