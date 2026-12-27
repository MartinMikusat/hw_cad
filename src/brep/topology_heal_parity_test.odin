package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Adversarial parity / idempotency / zero-leak coverage for topology_heal.odin.
//       Where topology_heal_test.odin proves the happy path, this file pins the
//       contract edges: a 0.005 mm seam split across the four top corners of a closed
//       box, healing twice (on a clean mesh and on a freshly healed one) must be a
//       structural no-op, the weld radius must not silently bridge a 0.5 mm gap, and
//       empty / single-triangle / NaN-vertex / out-of-range-index inputs must return
//       safely instead of looping, panicking, or leaking.
// Wiring: Every mesh is built with mesh.mesh_from_triangles (or an explicit indexed
//         Tri_Mesh) on a mem.Tracking_Allocator; helpers own all `defer`s and report
//         scalars only, so the outer @(test) checks the tracker strictly after the
//         last allocation owner has been released.

// One captured observation of a Tri_Mesh + its Heal_Result, reduced to plain values so
// no slice/allocator ownership escapes the helper that produced it.
thp_snap :: struct {
	ok:           bool,
	tri_count:    int,
	volume:       f64,
	bmin:         [3]f32,
	bmax:         [3]f32,
	open_edges:   int,
	non_manifold: int,
	merged:       int,
	dropped:      int,
	watertight:   bool,
	healed:       bool,
}

// Reduces a healed mesh plus its result record into a readable snapshot.
thp_snap_from :: proc(m: ^mesh.Tri_Mesh, res: ^Heal_Result, ok: bool) -> thp_snap {
	return thp_snap{
		ok           = ok,
		tri_count    = m.tri_count,
		volume       = m.volume_mm3,
		bmin         = m.bounds_min,
		bmax         = m.bounds_max,
		open_edges   = res.after.open_edges,
		non_manifold = res.after.non_manifold_edges,
		merged       = res.vertices_merged,
		dropped      = res.dropped_slivers,
		watertight   = m.watertight,
		healed       = res.healed,
	}
}

// A 20 mm box as a triangle soup where only the +z face's own two triangles are lifted
// by `crack_mm`. Every one of the four top corners therefore separates from the side
// faces that share it, opening four hairline seams (8 open directed edges) without
// moving the rest of the solid.
thp_hairline_box_tris :: proc(w, h, d, crack_mm: f32) -> [12][3][3]f32 {
	corners := [8][3]f32{
		{0, 0, 0},
		{w, 0, 0},
		{w, h, 0},
		{0, h, 0},
		{0, 0, d},
		{w, 0, d},
		{w, h, d},
		{0, h, d},
	}
	// Outward CCW winding for every face, so the box has a positive signed volume.
	quads := [12][3]int{
		{0, 3, 2},
		{0, 2, 1}, // z = 0
		{4, 5, 6},
		{4, 6, 7}, // z = d  (the only displaced pair)
		{0, 1, 5},
		{0, 5, 4}, // y = 0
		{3, 7, 6},
		{3, 6, 2}, // y = h
		{0, 4, 7},
		{0, 7, 3}, // x = 0
		{1, 2, 6},
		{1, 6, 5}, // x = w
	}
	out: [12][3][3]f32
	for tri, t in quads {
		dz := crack_mm if (t == 2 || t == 3) else f32(0)
		for k in 0 ..< 3 {
			c := corners[tri[k]]
			out[t][k] = [3]f32{c[0], c[1], c[2] + dz}
		}
	}
	return out
}

// Builds an indexed Tri_Mesh from explicit vertices/indices so tests can forge inputs
// (NaN coordinates, out-of-range indices) that mesh_from_triangles would never emit.
thp_indexed_mesh :: proc(alloc: mem.Allocator, verts: [][3]f32, tris: []u32) -> mesh.Tri_Mesh {
	nv := len(verts)
	m := mesh.Tri_Mesh{
		vx        = make([]f32, nv, alloc),
		vy        = make([]f32, nv, alloc),
		vz        = make([]f32, nv, alloc),
		idx       = make([]u32, len(tris), alloc),
		tri_count = len(tris) / 3,
		allocator = alloc,
	}
	for v, i in verts {
		m.vx[i] = v[0]
		m.vy[i] = v[1]
		m.vz[i] = v[2]
	}
	copy(m.idx, tris)
	return m
}

// --- 1: hairline seam split ---------------------------------------------------------

thp_hairline_report :: struct {
	before:          Gap_Diagnostics,
	after:           Gap_Diagnostics,
	vertices_merged: int,
	dropped_slivers: int,
	healed:          bool,
	ok:              bool,
	err:             string,
	tri_count:       int,
	volume:          f64,
	mesh_watertight: bool,
}

// Owns every allocation for the hairline case and returns plain values only.
thp_run_hairline :: proc(alloc: mem.Allocator) -> thp_hairline_report {
	out: thp_hairline_report
	tris := thp_hairline_box_tris(20, 20, 20, 0.005)
	source := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&source)

	out.before = diagnose_mesh_gaps(&source, 1.0, alloc)

	res, err, ok := heal_mesh_gaps(&source, 0.02, alloc)
	defer mesh.mesh_destroy(&res.mesh_data)
	out.after = res.after
	out.vertices_merged = res.vertices_merged
	out.dropped_slivers = res.dropped_slivers
	out.healed = res.healed
	out.ok = ok
	out.err = err
	out.tri_count = res.mesh_data.tri_count
	out.volume = res.mesh_data.volume_mm3
	out.mesh_watertight = res.mesh_data.watertight
	return out
}

@(test)
test_heal_hairline_split_box_restores_watertight :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	// The helper owns every `defer`, so nothing may still be live once it returns.
	r := thp_run_hairline(mem.tracking_allocator(&tracker))
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)

	testing.expect(t, r.ok, r.err)
	testing.expect(t, !r.before.watertight, "a split seam must not read as watertight")
	testing.expect_value(t, r.before.open_edges, 8)
	testing.expect_value(t, r.before.non_manifold_edges, 0)
	testing.expect_value(t, r.before.paired_gaps, 4)
	testing.expect(t, r.before.max_gap_mm > 0.0)
	testing.expect(t, r.before.max_gap_mm < 0.006, "the paired crack must measure ~0.005 mm")

	testing.expect_value(t, r.after.open_edges, 0)
	testing.expect_value(t, r.after.non_manifold_edges, 0)
	testing.expect(t, r.after.watertight, "healed box must be watertight")
	testing.expect(t, r.mesh_watertight)
	testing.expect(t, r.vertices_merged > 0)
	testing.expect_value(t, r.dropped_slivers, 0)
	testing.expect(t, r.healed)
	testing.expect_value(t, r.tri_count, 12)
	testing.expect(t, math.abs(r.volume - 8000.0) / 8000.0 < 0.005)
}

// --- 2: double-heal idempotency -----------------------------------------------------

// Heals a box twice (clean or pre-torn) and reports both passes.
thp_heal_chain :: proc(alloc: mem.Allocator, torn: bool) -> (first, second: thp_snap) {
	tris := th_box_tris(20, 20, 20, 0.02) if torn else th_box_tris(20, 20, 20, 0)
	source := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&source)

	r1, _, ok1 := heal_mesh_gaps(&source, 0.05, alloc)
	defer mesh.mesh_destroy(&r1.mesh_data)
	first = thp_snap_from(&r1.mesh_data, &r1, ok1)

	r2, _, ok2 := heal_mesh_gaps(&r1.mesh_data, 0.05, alloc)
	defer mesh.mesh_destroy(&r2.mesh_data)
	second = thp_snap_from(&r2.mesh_data, &r2, ok2)
	return
}

@(test)
test_heal_double_heal_idempotency :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)
	clean_first, clean_second := thp_heal_chain(alloc, false)
	torn_first, torn_second := thp_heal_chain(alloc, true)
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)

	// A clean, already-watertight box heals into itself.
	testing.expect(t, clean_first.ok && clean_second.ok)
	testing.expect(t, clean_first.watertight && clean_second.watertight)
	testing.expect_value(t, clean_first.open_edges, 0)
	testing.expect_value(t, clean_second.open_edges, 0)
	testing.expect_value(t, clean_first.merged, 0)
	testing.expect_value(t, clean_second.merged, 0)
	testing.expect_value(t, clean_first.dropped, 0)
	testing.expect_value(t, clean_second.dropped, 0)
	testing.expect_value(t, clean_second.tri_count, clean_first.tri_count)
	testing.expect_value(t, clean_second.volume, clean_first.volume)
	testing.expect_value(t, clean_second.bmin, clean_first.bmin)
	testing.expect_value(t, clean_second.bmax, clean_first.bmax)
	testing.expect_value(t, clean_first.tri_count, 12)

	// A torn box welds on the first pass and then has nothing left to do.
	testing.expect(t, torn_first.ok && torn_second.ok)
	testing.expect(t, torn_first.watertight && torn_second.watertight)
	testing.expect(t, torn_first.merged > 0, "the first pass must weld the seam")
	testing.expect_value(t, torn_first.open_edges, 0)
	testing.expect_value(t, torn_second.open_edges, 0)
	testing.expect_value(t, torn_second.merged, 0)
	testing.expect_value(t, torn_first.dropped, 0)
	testing.expect_value(t, torn_second.dropped, 0)
	testing.expect_value(t, torn_first.tri_count, 12)
	testing.expect_value(t, torn_second.tri_count, torn_first.tri_count)
	testing.expect_value(t, torn_second.volume, torn_first.volume)
	testing.expect_value(t, torn_second.bmin, torn_first.bmin)
	testing.expect_value(t, torn_second.bmax, torn_first.bmax)
}

// --- 3: tolerance threshold respect -------------------------------------------------

thp_tol_report :: struct {
	before_open:     int,
	before_paired:   int,
	before_max_gap:  f64,
	narrow:          thp_snap, // healed with tol = 0.05 mm against a 0.5 mm gap
	wide:            thp_snap, // healed with tol = 1.0 mm against the same 0.5 mm gap
}

// Owns every allocation for the tolerance case; the same torn mesh is healed twice with
// different tolerances, so both results are captured as plain values.
thp_run_tol_case :: proc(alloc: mem.Allocator) -> thp_tol_report {
	out: thp_tol_report
	tris := th_box_tris(20, 20, 20, 0.5)
	source := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&source)

	before := diagnose_mesh_gaps(&source, 1.0, alloc)
	out.before_open = before.open_edges
	out.before_paired = before.paired_gaps
	out.before_max_gap = before.max_gap_mm

	narrow, _, narrow_ok := heal_mesh_gaps(&source, 0.05, alloc)
	defer mesh.mesh_destroy(&narrow.mesh_data)
	out.narrow = thp_snap_from(&narrow.mesh_data, &narrow, narrow_ok)

	wide, _, wide_ok := heal_mesh_gaps(&source, 1.0, alloc)
	defer mesh.mesh_destroy(&wide.mesh_data)
	out.wide = thp_snap_from(&wide.mesh_data, &wide, wide_ok)
	return out
}

@(test)
test_heal_tolerance_threshold_respect :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	r := thp_run_tol_case(mem.tracking_allocator(&tracker))
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)

	testing.expect_value(t, r.before_open, 8)
	testing.expect_value(t, r.before_paired, 4)
	testing.expect(t, r.before_max_gap > 0.4 && r.before_max_gap <= 0.55)

	// tol = 0.05 mm must not creep a 0.5 mm gap shut.
	testing.expect(t, r.narrow.ok)
	testing.expect(t, !r.narrow.watertight, "a 0.5 mm gap must survive a 0.05 mm weld")
	testing.expect(t, r.narrow.open_edges > 0)
	testing.expect_value(t, r.narrow.open_edges, r.before_open)
	// Coincident unshared corners may be welded, but the 0.5 mm crack stays strictly open.
	testing.expect(t, r.wide.merged > r.narrow.merged, "wider tol must merge the crack vertices that narrow tol skipped")
	testing.expect_value(t, r.narrow.dropped, 0)
	testing.expect(t, !r.narrow.healed)
	testing.expect_value(t, r.narrow.tri_count, 12)

	// tol = 1.0 mm is wide enough to sew it.
	testing.expect(t, r.wide.ok)
	testing.expect(t, r.wide.watertight, "a 1.0 mm weld must close a 0.5 mm gap")
	testing.expect_value(t, r.wide.open_edges, 0)
	testing.expect_value(t, r.wide.non_manifold, 0)
	testing.expect(t, r.wide.merged > 0)
	testing.expect_value(t, r.wide.dropped, 0)
	testing.expect(t, r.wide.healed)
	testing.expect_value(t, r.wide.tri_count, 12)
	// Welding averages each torn corner with its two stationary copies, so the seam face
	// lands ~0.167 mm outside the nominal 20 mm extent.
	testing.expect(t, r.wide.volume > 8000.0 && r.wide.volume < 8200.0)
}

// --- 4: degenerate / non-finite input guards -----------------------------------------

thp_guard_report :: struct {
	empty_ok:            bool,
	empty_tris:          int,
	empty_open:          int,
	empty_watertight:    bool,
	single_ok:           bool,
	single_tris:         int,
	single_open:         int,
	single_watertight:   bool,
	nan_ok:              bool,
	nan_tris:            int,
	nan_open:            int,
	nan_dropped:         int,
	nan_watertight:      bool,
	nan_diag_open:       int,
	nan_diag_watertight: bool,
	oob_ok:              bool,
	oob_tris:            int,
	oob_dropped:         int,
	oob_watertight:      bool,
}

// Feeds empty, single-triangle, NaN-vertex and out-of-range-index meshes through both
// entry points. Everything allocated here is released here.
thp_run_guards :: proc(alloc: mem.Allocator) -> thp_guard_report {
	out: thp_guard_report

	// Empty mesh: no vertices, no triangles.
	{
		empty: mesh.Tri_Mesh
		res, _, ok := heal_mesh_gaps(&empty, 0.05, alloc)
		defer mesh.mesh_destroy(&res.mesh_data)
		out.empty_ok = ok
		out.empty_tris = res.mesh_data.tri_count
		out.empty_open = res.after.open_edges
		out.empty_watertight = res.after.watertight
	}

	// A lone triangle: every edge is open, nothing may collapse or loop.
	{
		one := [1][3][3]f32{{{0, 0, 0}, {20, 0, 0}, {0, 20, 0}}}
		m := mesh.mesh_from_triangles(one[:], alloc, true)
		defer mesh.mesh_destroy(&m)
		res, _, ok := heal_mesh_gaps(&m, 0.05, alloc)
		defer mesh.mesh_destroy(&res.mesh_data)
		out.single_ok = ok
		out.single_tris = res.mesh_data.tri_count
		out.single_open = res.after.open_edges
		out.single_watertight = res.after.watertight
	}

	// One finite triangle plus one triangle holding a NaN vertex: the NaN triangle is
	// unquantizable, so it must be dropped rather than welded or trusted.
	{
		nan32 := f32(math.nan_f64())
		verts := [5][3]f32{{0, 0, 0}, {20, 0, 0}, {0, 20, 0}, {20, 20, 0}, {nan32, 0, 5}}
		tris := [6]u32{0, 1, 2, 0, 1, 4}
		m := thp_indexed_mesh(alloc, verts[:], tris[:])
		defer mesh.mesh_destroy(&m)
		diag := diagnose_mesh_gaps(&m, 1.0, alloc)
		out.nan_diag_open = diag.open_edges
		out.nan_diag_watertight = diag.watertight
		res, _, ok := heal_mesh_gaps(&m, 0.05, alloc)
		defer mesh.mesh_destroy(&res.mesh_data)
		out.nan_ok = ok
		out.nan_tris = res.mesh_data.tri_count
		out.nan_open = res.after.open_edges
		out.nan_dropped = res.dropped_slivers
		out.nan_watertight = res.after.watertight
	}

	// An index pointing past the vertex array must be dropped, never dereferenced.
	{
		verts := [4][3]f32{{0, 0, 0}, {20, 0, 0}, {0, 20, 0}, {20, 20, 0}}
		tris := [6]u32{0, 1, 2, 0, 1, 9}
		m := thp_indexed_mesh(alloc, verts[:], tris[:])
		defer mesh.mesh_destroy(&m)
		res, _, ok := heal_mesh_gaps(&m, 0.05, alloc)
		defer mesh.mesh_destroy(&res.mesh_data)
		out.oob_ok = ok
		out.oob_tris = res.mesh_data.tri_count
		out.oob_dropped = res.dropped_slivers
		out.oob_watertight = res.after.watertight
	}

	return out
}

@(test)
test_heal_empty_and_nonfinite_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	r := thp_run_guards(mem.tracking_allocator(&tracker))
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)

	// Empty input: an empty, destroyable result that claims nothing.
	testing.expect(t, r.empty_ok)
	testing.expect_value(t, r.empty_tris, 0)
	testing.expect_value(t, r.empty_open, 0)
	testing.expect(t, !r.empty_watertight)

	// Single triangle: untouched, still open, never watertight.
	testing.expect(t, r.single_ok)
	testing.expect_value(t, r.single_tris, 1)
	testing.expect_value(t, r.single_open, 3)
	testing.expect(t, !r.single_watertight)

	// NaN vertex: the suspect triangle is dropped, the finite one survives.
	testing.expect(t, r.nan_ok)
	testing.expect(t, !r.nan_diag_watertight)
	testing.expect_value(t, r.nan_diag_open, 3)
	testing.expect_value(t, r.nan_tris, 1)
	testing.expect_value(t, r.nan_dropped, 1)
	testing.expect_value(t, r.nan_open, 3)
	testing.expect(t, !r.nan_watertight)

	// Out-of-range index: dropped as a sliver, no panic, no bogus seal.
	testing.expect(t, r.oob_ok)
	testing.expect_value(t, r.oob_tris, 1)
	testing.expect_value(t, r.oob_dropped, 1)
	testing.expect(t, !r.oob_watertight)
}

// --- 5: adversarial flipped winding -------------------------------------------------

// One triangle of a closed box wound backwards: the solid keeps 12 triangles and no open
// edges, but three edges now carry two uses in the same direction.
thp_run_flipped :: proc(alloc: mem.Allocator) -> (before: Gap_Diagnostics, res_snap: thp_snap) {
	tris := th_box_tris(20, 20, 20, 0)
	tris[0][0], tris[0][1] = tris[0][1], tris[0][0]
	m := mesh.mesh_from_triangles(tris[:], alloc, true)
	defer mesh.mesh_destroy(&m)

	before = diagnose_mesh_gaps(&m, 1.0, alloc)

	res, _, ok := heal_mesh_gaps(&m, 0.05, alloc)
	defer mesh.mesh_destroy(&res.mesh_data)
	res_snap = thp_snap_from(&res.mesh_data, &res, ok)
	return
}

@(test)
test_heal_flipped_winding_no_false_seal :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	before, snap := thp_run_flipped(mem.tracking_allocator(&tracker))
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(&tracker)

	// No cracks, but three same-direction double uses: not watertight, and the welder
	// must not "fix" it by silently sealing the mesh.
	testing.expect_value(t, before.open_edges, 0)
	testing.expect_value(t, before.non_manifold_edges, 3)
	testing.expect(t, !before.watertight)

	testing.expect(t, snap.ok)
	testing.expect_value(t, snap.merged, 0)
	testing.expect_value(t, snap.dropped, 0)
	testing.expect_value(t, snap.tri_count, 12)
	testing.expect_value(t, snap.open_edges, 0)
	testing.expect_value(t, snap.non_manifold, 3)
	testing.expect(t, !snap.watertight, "a flipped triangle must not be reported watertight")
	testing.expect(t, !snap.healed)
}
